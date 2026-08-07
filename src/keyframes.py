"""
keyframes.py — Easing functions, Keyframe data class, and KeyframeStore.

KeyframeStore is thread-safe and handles recording, timeline editing,
interpolation with per-keyframe easing, and wall-clock playback.
"""

from __future__ import annotations

import json
import threading
import time
from dataclasses import dataclass
from enum import Enum

from config import JOINT_DEFS


# ─── Easing Functions ────────────────────────────────────────────────────────

class EaseType(Enum):
    LINEAR = "Linear"
    EASE_IN = "Ease In"
    EASE_OUT = "Ease Out"
    EASE_IN_OUT = "Ease In/Out"
    EASE_IN_CUBIC = "Ease In (Cubic)"
    EASE_OUT_CUBIC = "Ease Out (Cubic)"
    EASE_IN_OUT_CUBIC = "Ease In/Out (Cubic)"


def ease(t: float, ease_type: EaseType) -> float:
    """Map t in [0,1] through an easing curve. Returns [0,1]."""
    t = max(0.0, min(1.0, t))
    if ease_type == EaseType.LINEAR:
        return t
    elif ease_type == EaseType.EASE_IN:
        return t * t
    elif ease_type == EaseType.EASE_OUT:
        return 1.0 - (1.0 - t) ** 2
    elif ease_type == EaseType.EASE_IN_OUT:
        return 2 * t * t if t < 0.5 else 1 - (-2 * t + 2) ** 2 / 2
    elif ease_type == EaseType.EASE_IN_CUBIC:
        return t * t * t
    elif ease_type == EaseType.EASE_OUT_CUBIC:
        return 1.0 - (1.0 - t) ** 3
    elif ease_type == EaseType.EASE_IN_OUT_CUBIC:
        return 4 * t * t * t if t < 0.5 else 1 - (-2 * t + 2) ** 3 / 2
    return t


# ─── Keyframe Data ───────────────────────────────────────────────────────────

@dataclass
class Keyframe:
    time: float                    # seconds from start
    positions: dict[int, float]    # motor_id → rev
    ease_type: EaseType = EaseType.EASE_IN_OUT

    def to_dict(self) -> dict:
        return {
            "time": self.time,
            "positions": {str(k): v for k, v in self.positions.items()},
            "ease_type": self.ease_type.name,
        }

    @staticmethod
    def from_dict(d: dict) -> Keyframe:
        return Keyframe(
            time=d["time"],
            positions={int(k): v for k, v in d["positions"].items()},
            ease_type=EaseType[d.get("ease_type", "EASE_IN_OUT")],
        )


# ─── Keyframe Store ──────────────────────────────────────────────────────────

class KeyframeStore:
    """Thread-safe keyframe storage with interpolation and playback state."""

    def __init__(self):
        self._lock = threading.Lock()
        self.keyframes: list[Keyframe] = []
        self.playing: bool = False
        self.looping: bool = False
        self.playback_time: float = 0.0
        self._play_start_wall: float = 0.0
        self._play_start_offset: float = 0.0

    # ── CRUD ─────────────────────────────────────────────────────────────

    def add(self, kf: Keyframe):
        with self._lock:
            self.keyframes.append(kf)
            self.keyframes.sort(key=lambda k: k.time)

    def remove(self, index: int):
        with self._lock:
            if 0 <= index < len(self.keyframes):
                self.keyframes.pop(index)

    def clear(self):
        with self._lock:
            self.keyframes.clear()
            self.playing = False

    def get_all(self) -> list[Keyframe]:
        with self._lock:
            return list(self.keyframes)

    def count(self) -> int:
        with self._lock:
            return len(self.keyframes)

    def duration(self) -> float:
        with self._lock:
            if not self.keyframes:
                return 0.0
            return self.keyframes[-1].time

    # ── Editing ──────────────────────────────────────────────────────────

    def update_keyframe_time(self, index: int, new_time: float):
        with self._lock:
            if 0 <= index < len(self.keyframes):
                self.keyframes[index].time = max(0.0, new_time)
                self.keyframes.sort(key=lambda k: k.time)

    def update_keyframe_ease(self, index: int, ease_type: EaseType):
        with self._lock:
            if 0 <= index < len(self.keyframes):
                self.keyframes[index].ease_type = ease_type

    def update_keyframe_position(self, index: int, motor_id: int, value: float):
        with self._lock:
            if 0 <= index < len(self.keyframes):
                self.keyframes[index].positions[motor_id] = value

    # ── Playback ─────────────────────────────────────────────────────────

    def start_playback(self, from_time: float = 0.0):
        with self._lock:
            self.playing = True
            self._play_start_wall = time.monotonic()
            self._play_start_offset = from_time

    def stop_playback(self):
        with self._lock:
            self.playing = False

    def is_playing(self) -> bool:
        with self._lock:
            return self.playing

    def get_playback_time(self) -> float:
        with self._lock:
            if not self.playing:
                return self.playback_time
            t = (time.monotonic() - self._play_start_wall) + self._play_start_offset
            dur = self.keyframes[-1].time if self.keyframes else 0.0
            if dur > 0 and t > dur:
                if self.looping:
                    self._play_start_wall = time.monotonic()
                    self._play_start_offset = 0.0
                    t = 0.0
                else:
                    self.playing = False
                    t = dur
            self.playback_time = t
            return t

    # ── Interpolation ────────────────────────────────────────────────────

    def interpolate(self, t: float) -> dict[int, float]:
        """Return interpolated positions at time t using per-keyframe easing."""
        with self._lock:
            if not self.keyframes:
                return {}
            if t <= self.keyframes[0].time:
                return dict(self.keyframes[0].positions)
            if t >= self.keyframes[-1].time:
                return dict(self.keyframes[-1].positions)

            # Find surrounding keyframes
            kf_from = self.keyframes[0]
            kf_to = self.keyframes[-1]
            for i in range(len(self.keyframes) - 1):
                if self.keyframes[i].time <= t <= self.keyframes[i + 1].time:
                    kf_from = self.keyframes[i]
                    kf_to = self.keyframes[i + 1]
                    break

            seg_dur = kf_to.time - kf_from.time
            if seg_dur <= 0:
                return dict(kf_to.positions)

            raw_t = (t - kf_from.time) / seg_dur
            eased_t = ease(raw_t, kf_to.ease_type)  # easing belongs to destination kf

            result = {}
            all_ids = set(kf_from.positions) | set(kf_to.positions)
            for motor_id in all_ids:
                p0 = kf_from.positions.get(motor_id, 0.0)
                p1 = kf_to.positions.get(motor_id, 0.0)
                result[motor_id] = p0 + (p1 - p0) * eased_t
            return result

    # ── File I/O ─────────────────────────────────────────────────────────

    def save_to_file(self, path: str):
        data = [kf.to_dict() for kf in self.get_all()]
        with open(path, "w") as f:
            json.dump(data, f, indent=2)

    def load_from_file(self, path: str):
        with open(path, "r") as f:
            data = json.load(f)
        with self._lock:
            self.keyframes = [Keyframe.from_dict(d) for d in data]
            self.keyframes.sort(key=lambda k: k.time)
            self.playing = False


# ─── Recording Helper ────────────────────────────────────────────────────────

def record_keyframe_from_state(state) -> Keyframe:
    """Capture a keyframe from the current joint targets. Safe from any thread.

    Shared by the GUI Record button and the gamepad Y button so both append
    with identical spacing rules.
    """
    snap = state.get_joint_snapshot()
    t = state.keyframes.duration() + 1.0 if state.keyframes.count() > 0 else 0.0

    positions = {
        jdef["motor_id"]: round(snap[jdef["motor_id"]].target_rev, 4)
        for jdef in JOINT_DEFS
        if jdef["motor_id"] in snap
    }

    kf = Keyframe(time=round(t, 2), positions=positions)
    state.keyframes.add(kf)
    print(f"[KF] Recorded keyframe at t={t:.2f}s  pos={positions}")
    return kf