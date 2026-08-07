import cv2
import numpy as np
import subprocess
import struct
import sys
import threading
from pathlib import Path

import mediapipe as mp
from mediapipe.tasks import python
from mediapipe.tasks.python import vision
from mediapipe.tasks.python.components.containers import keypoint as keypoint_module

# ── Paths ────────────────────────────────────────────────────────────────────
# Resolved against this file, not the cwd, so the script runs from anywhere.
SEGMENTER_MODEL_PATH = str(Path(__file__).with_name('magic_touch.tflite'))

# The C++ capture backend that feeds length-prefixed JPEG frames over stdout.
STREAM_APP_PATH = "/home/cinewave/CineWave/camera-stream/build/stream_app"

# ── MediaPipe Interactive Segmenter setup ────────────────────────────────────
_segmenter = vision.InteractiveSegmenter.create_from_options(
    vision.InteractiveSegmenterOptions(
        base_options=python.BaseOptions(model_asset_path=SEGMENTER_MODEL_PATH),
        output_category_mask=False,
        output_confidence_masks=True,
    )
)

# ── Segmentation tuning ──────────────────────────────────────────────────────
SEG_SCALE = 0.5           # downscale factor for inference (0.5 = half res)
CONFIDENCE_THRESH = 0.55  # foreground probability threshold
MASK_BLUR_K = 7           # Gaussian kernel for mask edge smoothing (odd int)
BG_DIM = 0.35             # background brightness multiplier (lower = darker)
BBOX_PAD = 20             # pixels to pad the mask-derived bounding box

# ── Tracking interval ────────────────────────────────────────────────────────
seg_interval = 15          # re-segment every N frames (adjustable at runtime)
SEG_INTERVAL_MIN = 1
SEG_INTERVAL_MAX = 120
SEG_INTERVAL_STEP = 5

# ── Shared state ─────────────────────────────────────────────────────────────
_lock = threading.Lock()

# Segmentation state
_segmentation_mask = None       # float32 mask, 0.0=bg 1.0=fg
_seg_busy = False
_frame_counter = 0

# Tracking state
_tracker = None                # cv2.TrackerKCF instance
_tracker_bbox = None           # (x, y, w, h) current tracked bbox
_track_point = None            # (norm_x, norm_y) current seed — follows the object
_pending_bbox = None           # bbox from latest segmentation, waiting to reinit tracker
_tracking_active = False       # True once first segmentation + tracker init completes


def _read_exactly(stream, size):
    data = bytearray()
    while len(data) < size:
        chunk = stream.read(size - len(data))
        if not chunk:
            return None
        data.extend(chunk)
    return bytes(data)


def _bbox_from_mask(mask, frame_shape):
    """Derive a bounding box (x, y, w, h) from a float32 mask. Returns None if empty."""
    binary = (mask > 0.5).astype(np.uint8)
    coords = cv2.findNonZero(binary)
    if coords is None:
        return None
    x, y, w, h = cv2.boundingRect(coords)
    # Pad the bbox a bit so the tracker has context around the object
    fh, fw = frame_shape[:2]
    x = max(0, x - BBOX_PAD)
    y = max(0, y - BBOX_PAD)
    w = min(fw - x, w + 2 * BBOX_PAD)
    h = min(fh - y, h + 2 * BBOX_PAD)
    return (x, y, w, h)


def _bbox_center_norm(bbox, frame_shape):
    """Return normalized (0-1) center of a bbox."""
    x, y, w, h = bbox
    fh, fw = frame_shape[:2]
    cx = (x + w / 2.0) / fw
    cy = (y + h / 2.0) / fh
    return (cx, cy)


def _mouse_callback(event, x, y, flags, param):
    """Left-click: set seed point, clear old tracker, trigger segmentation."""
    global _track_point, _segmentation_mask, _frame_counter
    global _tracker, _tracker_bbox, _tracking_active, _pending_bbox

    if event == cv2.EVENT_LBUTTONDOWN:
        h, w = param["frame_shape"]
        with _lock:
            _track_point = (x / w, y / h)
            _segmentation_mask = None
            _tracker = None
            _tracker_bbox = None
            _tracking_active = False
            _pending_bbox = None
            _frame_counter = seg_interval  # force immediate segmentation
        print(f"Click → pixel ({x}, {y})  norm ({_track_point[0]:.3f}, {_track_point[1]:.3f})")


def _run_segmentation_worker(frame, point):
    """Background: run segmenter, update mask, compute bbox for tracker reinit."""
    global _segmentation_mask, _seg_busy, _pending_bbox

    try:
        h_orig, w_orig = frame.shape[:2]

        if SEG_SCALE < 1.0:
            small = cv2.resize(frame, None, fx=SEG_SCALE, fy=SEG_SCALE,
                               interpolation=cv2.INTER_AREA)
        else:
            small = frame

        rgb = cv2.cvtColor(small, cv2.COLOR_BGR2RGB)
        mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)

        roi = vision.InteractiveSegmenterRegionOfInterest(
            format=vision.InteractiveSegmenterRegionOfInterest.Format.KEYPOINT,
            keypoint=keypoint_module.NormalizedKeypoint(
                x=float(point[0]),
                y=float(point[1]),
            ),
        )

        result = _segmenter.segment(mp_image, roi)
        conf = result.confidence_masks[0].numpy_view().copy()

        mask = (conf >= CONFIDENCE_THRESH).astype(np.float32)

        if SEG_SCALE < 1.0:
            mask = cv2.resize(mask, (w_orig, h_orig),
                              interpolation=cv2.INTER_LINEAR)

        if MASK_BLUR_K > 1:
            mask = cv2.GaussianBlur(mask, (MASK_BLUR_K, MASK_BLUR_K), 0)
            mask = np.clip(mask, 0.0, 1.0)

        # Derive bounding box from mask for tracker (re)init
        bbox = _bbox_from_mask(mask, (h_orig, w_orig))

        with _lock:
            _segmentation_mask = mask
            if bbox is not None:
                _pending_bbox = bbox
    finally:
        _seg_busy = False


def _request_segmentation(frame):
    """Kick off background segmentation if interval has elapsed."""
    global _frame_counter, _seg_busy

    with _lock:
        if _track_point is None:
            return
        point = _track_point

    _frame_counter += 1
    if _frame_counter < seg_interval:
        return

    if _seg_busy:
        return

    _frame_counter = 0
    _seg_busy = True

    t = threading.Thread(
        target=_run_segmentation_worker,
        args=(frame.copy(), point),
        daemon=True,
    )
    t.start()


def _update_tracker(frame):
    """Per-frame: update KCF tracker, move seed point to follow the object.
    Also (re)initializes the tracker when a new bbox arrives from segmentation."""
    global _tracker, _tracker_bbox, _track_point, _tracking_active, _pending_bbox

    with _lock:
        # If segmentation produced a new bbox, (re)init the tracker
        if _pending_bbox is not None:
            bbox = _pending_bbox
            _pending_bbox = None
            _tracker = cv2.TrackerKCF.create()
            _tracker.init(frame, bbox)
            _tracker_bbox = bbox
            _track_point = _bbox_center_norm(bbox, frame.shape)
            _tracking_active = True
            return

        if _tracker is None or not _tracking_active:
            return

    # Update tracker (outside lock — tracker isn't shared with other threads)
    ok, bbox = _tracker.update(frame)

    with _lock:
        if ok:
            _tracker_bbox = tuple(int(v) for v in bbox)
            _track_point = _bbox_center_norm(_tracker_bbox, frame.shape)
        else:
            # Tracker lost the object — keep last known point, let next
            # segmentation cycle attempt to re-acquire
            print("Tracker: object lost, waiting for re-segmentation...")


def _overlay_mask(frame):
    """Dim background, keep selected object bright."""
    with _lock:
        mask = _segmentation_mask
        point = _track_point
        bbox = _tracker_bbox if _tracking_active else None

    if mask is None:
        return frame

    if mask.shape[:2] != frame.shape[:2]:
        mask = cv2.resize(mask, (frame.shape[1], frame.shape[0]),
                          interpolation=cv2.INTER_LINEAR)

    scale = BG_DIM + mask[..., None] * (1.0 - BG_DIM)
    display = (frame.astype(np.float32) * scale).astype(np.uint8)

    # Draw crosshair at current tracked point
    if point is not None:
        h, w = frame.shape[:2]
        cx, cy = int(point[0] * w), int(point[1] * h)
        cv2.drawMarker(display, (cx, cy), (255, 255, 255),
                        cv2.MARKER_CROSS, 20, 2)

    # Draw tracker bounding box
    if bbox is not None:
        x, y, bw, bh = [int(v) for v in bbox]
        cv2.rectangle(display, (x, y), (x + bw, y + bh), (255, 255, 255), 1)

    return display


def _draw_hud(display, is_recording):
    """Draw recording indicator, tracking status, and interval on frame."""
    h, w = display.shape[:2]

    if is_recording:
        cv2.circle(display, (30, 40), 10, (0, 0, 255), -1)
        cv2.putText(display, "REC", (50, 48),
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)

    if _track_point is not None:
        status = "TRACKING" if _tracking_active else "SEGMENTING..."
        label = f"{status}  |  Reseg: {seg_interval}f  [+/-]"
        cv2.putText(display, label, (10, h - 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1,
                    cv2.LINE_AA)

    return display


def main():
    global _track_point, _segmentation_mask, _frame_counter, seg_interval
    global _tracker, _tracker_bbox, _tracking_active, _pending_bbox

    cmd = [STREAM_APP_PATH]

    print(f"Starting C++ backend: {' '.join(cmd)}")
    try:
        process = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=sys.stderr,
            bufsize=0,
        )
    except FileNotFoundError:
        print("Error: Could not find the C++ executable. "
              "Make sure to compile main.cpp first.")
        return

    print("Listening for video stream...")
    print("Controls:  click = select object  |  c = clear  |  r = record")
    print("           +/- = adjust reseg interval  |  q = quit")
    print(f"Re-segmentation interval: every {seg_interval} frames")

    is_recording = False

    window_name = "Sony Camera Stream"
    cv2.namedWindow(window_name)
    cb_param = {"frame_shape": (720, 1280)}
    cv2.setMouseCallback(window_name, _mouse_callback, cb_param)

    try:
        while True:
            # ── Read frame from C++ backend ──────────────────────────────
            # Must be an exact read: a short read of the length header would
            # desync the framing permanently, not just drop one frame.
            size_bytes = _read_exactly(process.stdout, 4)
            if size_bytes is None:
                print("Stream ended or process crashed.")
                break

            image_size = struct.unpack('<I', size_bytes)[0]
            image_data = _read_exactly(process.stdout, image_size)
            if image_data is None:
                print("Warning: Failed to read complete frame.")
                break

            np_arr = np.frombuffer(image_data, np.uint8)
            frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)

            if frame is None:
                print("Failed to decode frame.")
                continue

            cb_param["frame_shape"] = frame.shape[:2]

            # ── Tracking + Segmentation ──────────────────────────────────
            _update_tracker(frame)             # per-frame: cheap KCF update
            _request_segmentation(frame)       # periodic: async segmenter
            display = _overlay_mask(frame)
            display = _draw_hud(display, is_recording)

            cv2.imshow(window_name, display)

            # ── Key handling ─────────────────────────────────────────────
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                if process.stdin:
                    process.stdin.write(b'q\n')
                    process.stdin.flush()
                break
            elif key == ord('r'):
                if process.stdin:
                    process.stdin.write(b'r\n')
                    process.stdin.flush()
                    is_recording = not is_recording
                    print(f"Recording: {'ON' if is_recording else 'OFF'}")
            elif key == ord('c'):
                with _lock:
                    _track_point = None
                    _segmentation_mask = None
                    _tracker = None
                    _tracker_bbox = None
                    _tracking_active = False
                    _pending_bbox = None
                _frame_counter = 0
                print("Tracking cleared.")
            elif key in (ord('+'), ord('=')):
                seg_interval = min(seg_interval + SEG_INTERVAL_STEP,
                                   SEG_INTERVAL_MAX)
                print(f"Re-segmentation interval: every {seg_interval} frames")
            elif key in (ord('-'), ord('_')):
                seg_interval = max(seg_interval - SEG_INTERVAL_STEP,
                                   SEG_INTERVAL_MIN)
                print(f"Re-segmentation interval: every {seg_interval} frames")

    except KeyboardInterrupt:
        print("Interrupted by user.")
    finally:
        if process and process.stdin:
            try:
                process.stdin.write(b'q\n')
                process.stdin.flush()
            except Exception:
                pass
        process.terminate()
        _segmenter.close()
        cv2.destroyAllWindows()
        print("Cleanup complete.")


if __name__ == "__main__":
    main()
