#!/usr/bin/env python3
"""
cinewave_wrist_gui.py — Home J4 & J5, then control J4/J5/J6 via GUI sliders
AND/OR Xbox Elite controller over Bluetooth.
WITH keyframe recording, timeline editing, easing, and playback.

Two input modes:
    SLIDERS  — GUI sliders set absolute motor position (rev)
    GAMEPAD  — Joystick deflection = velocity; position integrates over time

Toggle between modes with the A button on the controller, or the mode
button in the GUI. Both display live at all times.

Requires:  pip install evdev

Architecture:
    Main thread        → tkinter GUI
    Control thread     → asyncio moteus loop at 50 Hz
    Gamepad thread     → evdev polling, writes to shared state
"""

from __future__ import annotations

import asyncio
import json
import math
import threading
import time
import tkinter as tk
from dataclasses import dataclass, field
from enum import Enum
from tkinter import filedialog, messagebox
from typing import Optional

import moteus

from cinewave_homing import (
    home_joint,
    JointHomingConfig,
    HomingError,
)

# evdev is optional — GUI-only mode still works without it
try:
    import evdev
    from evdev import ecodes
    HAS_EVDEV = True
except ImportError:
    HAS_EVDEV = False


# ─── Joint Definitions ───────────────────────────────────────────────────────

JOINT_DEFS = [
    {
        "label": "J4 · Yaw",
        "motor_id": 4,
        "hard_stop_to_center": 1.1,
        "position_limit": 0.875,
        "homing_velocity": -0.5,
        "homing_max_torque": 0.4,
        "stall_torque_threshold": 0.10,
        "needs_homing": True,
    },
    {
        "label": "J5 · Pitch",
        "motor_id": 5,
        "hard_stop_to_center": -1.15,
        "position_limit": 0.875,
        "homing_velocity": 0.5,
        "homing_max_torque": 0.15,
        "stall_torque_threshold": 0.10,
        "needs_homing": True,
    },
    {
        "label": "J6 · Roll",
        "motor_id": 6,
        "hard_stop_to_center": 0.5,
        "position_limit": 3.0,
        "needs_homing": False,
    },
]

# Control limits
GUI_MAX_TORQUE = 1.0
GUI_VELOCITY_LIMIT = 4.0
GUI_ACCEL_LIMIT = 8.0
CONTROL_RATE_HZ = 50

# Gamepad velocity scaling
GAMEPAD_MAX_VELOCITY = {
    4: 1.5,
    5: 1.5,
    6: 2.0,
}
GAMEPAD_DEADZONE = 0.12


# ─── Input Mode ──────────────────────────────────────────────────────────────

class InputMode(Enum):
    SLIDERS = "SLIDERS"
    GAMEPAD = "GAMEPAD"


# ─── Easing Functions ────────────────────────────────────────────────────────

class EaseType(Enum):
    LINEAR = "Linear"
    EASE_IN = "Ease In"
    EASE_OUT = "Ease Out"
    EASE_IN_OUT = "Ease In/Out"
    EASE_IN_CUBIC = "Ease In (Cubic)"
    EASE_OUT_CUBIC = "Ease Out (Cubic)"
    EASE_IN_OUT_CUBIC = "Ease In/Out (Cubic)"

EASE_ORDER = list(EaseType)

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
    time: float  # seconds from start
    positions: dict[int, float]  # motor_id → rev
    ease_type: EaseType = EaseType.EASE_IN_OUT

    def to_dict(self) -> dict:
        return {
            "time": self.time,
            "positions": {str(k): v for k, v in self.positions.items()},
            "ease_type": self.ease_type.name,
        }

    @staticmethod
    def from_dict(d: dict) -> "Keyframe":
        return Keyframe(
            time=d["time"],
            positions={int(k): v for k, v in d["positions"].items()},
            ease_type=EaseType[d.get("ease_type", "EASE_IN_OUT")],
        )


class KeyframeStore:
    """Thread-safe keyframe storage with playback state."""

    def __init__(self):
        self._lock = threading.Lock()
        self.keyframes: list[Keyframe] = []
        self.playing: bool = False
        self.looping: bool = False
        self.playback_time: float = 0.0
        self._play_start_wall: float = 0.0
        self._play_start_offset: float = 0.0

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
            kf_b = self.keyframes[0]
            kf_a = self.keyframes[-1]
            for i in range(len(self.keyframes) - 1):
                if self.keyframes[i].time <= t <= self.keyframes[i + 1].time:
                    kf_b = self.keyframes[i]
                    kf_a = self.keyframes[i + 1]
                    break

            seg_dur = kf_a.time - kf_b.time
            if seg_dur <= 0:
                return dict(kf_a.positions)

            raw_t = (t - kf_b.time) / seg_dur
            eased_t = ease(raw_t, kf_a.ease_type)  # easing belongs to destination kf

            result = {}
            all_ids = set(kf_b.positions) | set(kf_a.positions)
            for mid in all_ids:
                p0 = kf_b.positions.get(mid, 0.0)
                p1 = kf_a.positions.get(mid, 0.0)
                result[mid] = p0 + (p1 - p0) * eased_t
            return result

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


# ─── Gamepad Axis Mapping ────────────────────────────────────────────────────

class GamepadAxes:
    LEFT_X = ecodes.ABS_X if HAS_EVDEV else 0
    LEFT_Y = ecodes.ABS_Y if HAS_EVDEV else 1
    RIGHT_X = ecodes.ABS_RZ if HAS_EVDEV else 3
    RIGHT_Y = ecodes.ABS_Z if HAS_EVDEV else 4
    LEFT_TRIGGER = ecodes.ABS_Z if HAS_EVDEV else 2
    RIGHT_TRIGGER = ecodes.ABS_RZ if HAS_EVDEV else 5

class GamepadButtons:
    A = ecodes.BTN_SOUTH if HAS_EVDEV else 304
    B = ecodes.BTN_EAST if HAS_EVDEV else 305
    X = ecodes.BTN_WEST if HAS_EVDEV else 308
    Y = ecodes.BTN_NORTH if HAS_EVDEV else 307
    LB = ecodes.BTN_TL if HAS_EVDEV else 310
    RB = ecodes.BTN_TR if HAS_EVDEV else 311
    START = ecodes.BTN_START if HAS_EVDEV else 315


# ─── Shared State ────────────────────────────────────────────────────────────

@dataclass
class JointState:
    target_rev: float = 0.0
    actual_rev: float = 0.0
    actual_vel: float = 0.0
    actual_torque: float = 0.0
    mode: int = 0
    enabled: bool = False
    homed: bool = False


@dataclass
class GamepadState:
    left_x: float = 0.0
    left_y: float = 0.0
    right_x: float = 0.0
    right_y: float = 0.0
    left_trigger: float = 0.0
    right_trigger: float = 0.0
    connected: bool = False
    device_name: str = ""


class SharedState:
    def __init__(self):
        self._lock = threading.Lock()
        self.joints: dict[int, JointState] = {}
        self.gamepad = GamepadState()
        self.input_mode: InputMode = InputMode.SLIDERS
        self.speed_multiplier: float = 1.0
        self.estop: bool = False
        self.status_message: str = "Initializing..."
        self.homing_complete: bool = False
        self.shutdown: bool = False
        self.keyframes = KeyframeStore()

    def set_target(self, motor_id: int, rev: float):
        with self._lock:
            if motor_id in self.joints:
                self.joints[motor_id].target_rev = rev

    def get_target(self, motor_id: int) -> float:
        with self._lock:
            if motor_id in self.joints:
                return self.joints[motor_id].target_rev
            return 0.0

    def get_joint_snapshot(self) -> dict[int, JointState]:
        with self._lock:
            return {
                mid: JointState(
                    target_rev=js.target_rev,
                    actual_rev=js.actual_rev,
                    actual_vel=js.actual_vel,
                    actual_torque=js.actual_torque,
                    mode=js.mode,
                    enabled=js.enabled,
                    homed=js.homed,
                )
                for mid, js in self.joints.items()
            }

    def update_joint(self, motor_id: int, **kwargs):
        with self._lock:
            if motor_id in self.joints:
                for k, v in kwargs.items():
                    setattr(self.joints[motor_id], k, v)

    def update_gamepad(self, **kwargs):
        with self._lock:
            for k, v in kwargs.items():
                setattr(self.gamepad, k, v)

    def get_gamepad(self) -> GamepadState:
        with self._lock:
            return GamepadState(
                left_x=self.gamepad.left_x,
                left_y=self.gamepad.left_y,
                right_x=self.gamepad.right_x,
                right_y=self.gamepad.right_y,
                left_trigger=self.gamepad.left_trigger,
                right_trigger=self.gamepad.right_trigger,
                connected=self.gamepad.connected,
                device_name=self.gamepad.device_name,
            )

    def toggle_mode(self):
        with self._lock:
            if self.input_mode == InputMode.SLIDERS:
                self.input_mode = InputMode.GAMEPAD
            else:
                self.input_mode = InputMode.SLIDERS
            return self.input_mode

    def get_mode(self) -> InputMode:
        with self._lock:
            return self.input_mode

    def set_mode(self, mode: InputMode):
        with self._lock:
            self.input_mode = mode

    def adjust_speed(self, delta: float):
        with self._lock:
            self.speed_multiplier = max(0.1, min(3.0, self.speed_multiplier + delta))

    def get_speed(self) -> float:
        with self._lock:
            return self.speed_multiplier

    def set_status(self, msg: str):
        with self._lock:
            self.status_message = msg

    def get_status(self) -> str:
        with self._lock:
            return self.status_message

    def trigger_estop(self):
        with self._lock:
            self.estop = True

    def clear_estop(self):
        with self._lock:
            self.estop = False

    def is_estopped(self) -> bool:
        with self._lock:
            return self.estop

    def request_shutdown(self):
        with self._lock:
            self.shutdown = True

    def should_shutdown(self) -> bool:
        with self._lock:
            return self.shutdown


# ─── Gamepad Thread (evdev) ──────────────────────────────────────────────────

def find_xbox_controller() -> Optional[evdev.InputDevice]:
    if not HAS_EVDEV:
        return None
    for path in evdev.list_devices():
        try:
            dev = evdev.InputDevice(path)
            name = dev.name.lower()
            if any(kw in name for kw in ("xbox", "x-box", "microsoft", "gamepad")):
                return dev
        except Exception:
            continue
    return None


def normalize_stick(value: int, center: int = 32768, range_: int = 32768) -> float:
    norm = (value - center) / range_
    norm = max(-1.0, min(1.0, norm))
    if abs(norm) < GAMEPAD_DEADZONE:
        return 0.0
    sign = 1.0 if norm > 0 else -1.0
    return sign * (abs(norm) - GAMEPAD_DEADZONE) / (1.0 - GAMEPAD_DEADZONE)


def normalize_trigger(value: int, max_val: int = 1023) -> float:
    return max(0.0, min(1.0, value / max_val))


def gamepad_thread(state: SharedState):
    if not HAS_EVDEV:
        print("[GAMEPAD] evdev not installed — gamepad disabled")
        return

    print("[GAMEPAD] Searching for Xbox controller...")
    dev = None
    while not state.should_shutdown():
        dev = find_xbox_controller()
        if dev is not None:
            break
        time.sleep(2.0)

    if dev is None:
        return

    print(f"[GAMEPAD] Found: {dev.name} ({dev.path})")
    state.update_gamepad(connected=True, device_name=dev.name)

    try:
        for event in dev.read_loop():
            if state.should_shutdown():
                break

            if event.type == ecodes.EV_ABS:
                code, val = event.code, event.value
                if code == GamepadAxes.LEFT_X:
                    state.update_gamepad(left_x=normalize_stick(val))
                elif code == GamepadAxes.LEFT_Y:
                    state.update_gamepad(left_y=-normalize_stick(val))
                elif code == GamepadAxes.RIGHT_X:
                    state.update_gamepad(right_x=normalize_stick(val))
                elif code == GamepadAxes.RIGHT_Y:
                    state.update_gamepad(right_y=-normalize_stick(val))
                elif code == GamepadAxes.LEFT_TRIGGER:
                    state.update_gamepad(left_trigger=normalize_trigger(val))
                elif code == GamepadAxes.RIGHT_TRIGGER:
                    state.update_gamepad(right_trigger=normalize_trigger(val))

            elif event.type == ecodes.EV_KEY and event.value == 1:
                code = event.code
                if code == GamepadButtons.A:
                    new_mode = state.toggle_mode()
                    print(f"[GAMEPAD] Mode → {new_mode.value}")
                elif code == GamepadButtons.B:
                    if state.is_estopped():
                        state.clear_estop()
                    else:
                        state.trigger_estop()
                elif code == GamepadButtons.X:
                    for jdef in JOINT_DEFS:
                        state.set_target(jdef["motor_id"], 0.0)
                elif code == GamepadButtons.LB:
                    state.adjust_speed(-0.25)
                elif code == GamepadButtons.RB:
                    state.adjust_speed(0.25)
                elif code == GamepadButtons.Y:
                    # Y button = record keyframe from gamepad
                    _record_keyframe_from_state(state)

    except OSError:
        print("[GAMEPAD] Controller disconnected")
        state.update_gamepad(connected=False)
    except Exception as e:
        print(f"[GAMEPAD] Error: {e}")
        state.update_gamepad(connected=False)


def _record_keyframe_from_state(state: SharedState):
    """Capture a keyframe from current joint positions (called from any thread)."""
    snap = state.get_joint_snapshot()
    dur = state.keyframes.duration()
    t = dur + 1.0 if state.keyframes.count() > 0 else 0.0

    positions = {}
    for jdef in JOINT_DEFS:
        mid = jdef["motor_id"]
        js = snap.get(mid)
        if js is not None:
            positions[mid] = round(js.target_rev, 4)

    kf = Keyframe(time=round(t, 2), positions=positions)
    state.keyframes.add(kf)
    print(f"[KF] Recorded keyframe at t={t:.2f}s  pos={positions}")


# ─── Async Control Loop ─────────────────────────────────────────────────────

def build_homing_config(jdef: dict) -> JointHomingConfig:
    return JointHomingConfig(
        motor_id=jdef["motor_id"],
        hard_stop_to_center=jdef["hard_stop_to_center"],
        label=jdef["label"],
        homing_velocity=jdef.get("homing_velocity", -0.5),
        homing_max_torque=jdef.get("homing_max_torque", 0.15),
        stall_torque_threshold=jdef.get("stall_torque_threshold", 0.10),
        position_limit=jdef.get("position_limit", None),
    )


def get_gamepad_velocity(gp: GamepadState, motor_id: int, speed: float) -> float:
    max_vel = GAMEPAD_MAX_VELOCITY.get(motor_id, 1.0) * speed
    if motor_id == 4:
        return -gp.left_x * max_vel
    elif motor_id == 5:
        return -gp.left_y * max_vel
    elif motor_id == 6:
        return -gp.right_x * max_vel
    return 0.0


async def control_loop(state: SharedState):
    period = 1.0 / CONTROL_RATE_HZ

    for jdef in JOINT_DEFS:
        with state._lock:
            state.joints[jdef["motor_id"]] = JointState()

    transport = None
    controllers: dict[int, moteus.Controller] = {}

    # ── Phase 1: Home joints ──
    for jdef in JOINT_DEFS:
        mid = jdef["motor_id"]
        label = jdef["label"]
        if not jdef.get("needs_homing", False):
            continue
        state.set_status(f"Homing {label}...")
        try:
            cfg = build_homing_config(jdef)
            c = await home_joint(cfg, transport=transport, verbose=True)
            controllers[mid] = c
            state.update_joint(mid, homed=True, enabled=True)
            state.set_status(f"{label} homed")
        except HomingError as e:
            state.set_status(f"HOMING FAILED: {e}")
        except Exception as e:
            state.set_status(f"ERROR: {e}")

    # ── Phase 2: Init non-homed joints ──
    for jdef in JOINT_DEFS:
        mid = jdef["motor_id"]
        if jdef.get("needs_homing", False) or mid in controllers:
            continue
        state.set_status(f"Initializing {jdef['label']}...")
        qr = moteus.QueryResolution()
        qr.mode = moteus.INT8
        qr.position = moteus.F32
        qr.velocity = moteus.F32
        qr.torque = moteus.F32
        c = moteus.Controller(id=mid, query_resolution=qr, transport=transport)
        await c.set_stop()
        await asyncio.sleep(0.1)
        stream = moteus.Stream(c)
        await stream.command(b"conf set servopos.position_min NaN\n")
        await asyncio.sleep(0.02)
        await stream.command(b"conf set servopos.position_max NaN\n")
        await asyncio.sleep(0.02)
        await stream.command(b"d rezero 0\n")
        await asyncio.sleep(0.05)
        controllers[mid] = c
        state.update_joint(mid, homed=True, enabled=True)

    with state._lock:
        state.homing_complete = True
    state.set_status("Ready")
    print("[CTRL] All joints initialized. Entering control loop.")

    # ── Phase 3: Main control loop ──
    while not state.should_shutdown():
        loop_start = time.monotonic()

        if state.is_estopped():
            state.keyframes.stop_playback()
            for mid, c in controllers.items():
                try:
                    await c.set_stop()
                except Exception:
                    pass
                state.update_joint(mid, enabled=False)
            state.set_status("E-STOP ACTIVE")
            await asyncio.sleep(period)
            continue

        mode = state.get_mode()
        gp = state.get_gamepad()
        speed = state.get_speed()
        is_playing = state.keyframes.is_playing()

        for jdef in JOINT_DEFS:
            mid = jdef["motor_id"]
            if mid not in controllers:
                continue
            js_snap = state.get_joint_snapshot().get(mid)
            if js_snap is None or not js_snap.homed:
                continue

            c = controllers[mid]
            limit = jdef.get("position_limit", 999.0)

            # ── Playback overrides manual input ──
            if is_playing:
                pb_time = state.keyframes.get_playback_time()
                positions = state.keyframes.interpolate(pb_time)
                target_rev = positions.get(mid, state.get_target(mid))
                target_rev = max(-limit, min(limit, target_rev))
                state.set_target(mid, target_rev)

            elif mode == InputMode.GAMEPAD and gp.connected:
                vel = get_gamepad_velocity(gp, mid, speed)
                current_target = state.get_target(mid)
                new_target = current_target + vel * period
                new_target = max(-limit, min(limit, new_target))
                state.set_target(mid, new_target)
                target_rev = new_target
            else:
                target_rev = state.get_target(mid)

            try:
                result = await c.set_position(
                    position=target_rev,
                    velocity=0.0,
                    velocity_limit=GUI_VELOCITY_LIMIT,
                    accel_limit=GUI_ACCEL_LIMIT,
                    maximum_torque=GUI_MAX_TORQUE,
                    query=True,
                )
                state.update_joint(
                    mid,
                    actual_rev=result.values.get(moteus.Register.POSITION, 0),
                    actual_vel=result.values.get(moteus.Register.VELOCITY, 0),
                    actual_torque=result.values.get(moteus.Register.TORQUE, 0),
                    mode=result.values.get(moteus.Register.MODE, 0),
                    enabled=True,
                )
                if result.values.get(moteus.Register.MODE, 0) == 1:
                    state.update_joint(mid, enabled=False)
                    state.set_status(f"{jdef['label']} FAULTED")
            except Exception as e:
                print(f"[CTRL] Error commanding {jdef['label']}: {e}")

        if not state.is_estopped():
            gp_status = "connected" if gp.connected else "not found"
            play_tag = " · ▶ PLAYING" if is_playing else ""
            state.set_status(
                f"Ready · Mode: {mode.value} · "
                f"Gamepad: {gp_status} · "
                f"Speed: {speed:.1f}x{play_tag}"
            )

        dt = time.monotonic() - loop_start
        await asyncio.sleep(max(0, period - dt))

    print("[CTRL] Shutting down motors...")
    for c in controllers.values():
        try:
            await c.set_stop()
        except Exception:
            pass


def start_control_thread(state: SharedState):
    def run():
        asyncio.run(control_loop(state))
    t = threading.Thread(target=run, daemon=True, name="moteus-control")
    t.start()
    return t


def start_gamepad_thread(state: SharedState):
    t = threading.Thread(target=gamepad_thread, args=(state,), daemon=True, name="gamepad")
    t.start()
    return t


# ─── Tkinter GUI ─────────────────────────────────────────────────────────────

class CineWaveGUI:
    BG = "#0d1117"
    BG_CARD = "#161b22"
    BG_TIMELINE = "#0d1117"
    FG = "#c9d1d9"
    FG_DIM = "#484f58"
    ACCENT = "#58a6ff"
    RED = "#f85149"
    GREEN = "#3fb950"
    ORANGE = "#d29922"
    PURPLE = "#bc8cff"
    YELLOW = "#e3b341"
    CYAN = "#39d2c0"

    # Per-joint track colors for the timeline
    TRACK_COLORS = {4: "#58a6ff", 5: "#3fb950", 6: "#bc8cff"}

    FONT = ("Consolas", 11)
    FONT_SM = ("Consolas", 9)
    FONT_LG = ("Consolas", 14, "bold")
    FONT_TITLE = ("Consolas", 18, "bold")
    FONT_XS = ("Consolas", 8)

    # Timeline geometry
    TL_TRACK_H = 28       # height per joint track
    TL_HEADER_H = 24      # header row with time labels
    TL_PAD_LEFT = 72      # space for joint labels
    TL_PAD_RIGHT = 16
    TL_DOT_R = 6          # keyframe dot radius
    TL_PIXELS_PER_SEC = 80 # zoom level

    def __init__(self, state: SharedState):
        self.state = state
        self.root = tk.Tk()
        self.root.title("CineWave Wrist Control")
        self.root.configure(bg=self.BG)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.minsize(900, 740)

        self.sliders: dict[int, tk.Scale] = {}
        self.readouts: dict[int, dict[str, tk.Label]] = {}
        self.status_label: Optional[tk.Label] = None
        self.estop_btn: Optional[tk.Button] = None
        self.mode_btn: Optional[tk.Button] = None
        self.gamepad_indicator: Optional[tk.Label] = None
        self.speed_label: Optional[tk.Label] = None
        self.gp_bars: dict[str, tk.Canvas] = {}

        # Timeline state
        self.tl_canvas: Optional[tk.Canvas] = None
        self.tl_selected_kf: Optional[int] = None  # index of selected keyframe
        self.tl_drag_kf: Optional[int] = None
        self.tl_drag_start_x: float = 0
        self.tl_drag_start_time: float = 0
        self.tl_scroll_offset: float = 0.0  # horizontal scroll in seconds

        # Keyframe editor widgets
        self.kf_time_var = tk.StringVar(value="")
        self.kf_ease_var = tk.StringVar(value=EaseType.EASE_IN_OUT.value)
        self.kf_pos_vars: dict[int, tk.StringVar] = {}
        self.kf_editor_frame: Optional[tk.Frame] = None

        self.play_btn: Optional[tk.Button] = None
        self.loop_var = tk.BooleanVar(value=False)

        self._build_ui()
        self._poll_state()

    # ── UI Construction ──────────────────────────────────────────────────

    def _build_ui(self):
        root = self.root

        # ── Header ──
        header = tk.Frame(root, bg=self.BG)
        header.pack(fill="x", padx=20, pady=(16, 4))

        tk.Label(
            header, text="CineWave", font=self.FONT_TITLE,
            bg=self.BG, fg=self.ACCENT,
        ).pack(side="left")
        tk.Label(
            header, text="  Wrist Control", font=("Consolas", 14),
            bg=self.BG, fg=self.FG_DIM,
        ).pack(side="left", pady=(4, 0))

        btn_frame = tk.Frame(header, bg=self.BG)
        btn_frame.pack(side="right")

        self.estop_btn = tk.Button(
            btn_frame, text="E-STOP", font=("Consolas", 12, "bold"),
            bg=self.RED, fg="#ffffff", activebackground="#da3633",
            relief="flat", padx=16, pady=4, command=self._toggle_estop,
        )
        self.estop_btn.pack(side="right", padx=(8, 0))

        self.mode_btn = tk.Button(
            btn_frame, text="Mode: SLIDERS", font=self.FONT,
            bg=self.BG_CARD, fg=self.ACCENT, activebackground="#21262d",
            relief="flat", padx=12, pady=4, command=self._toggle_mode,
        )
        self.mode_btn.pack(side="right", padx=(8, 0))

        tk.Button(
            btn_frame, text="Zero All", font=self.FONT,
            bg=self.BG_CARD, fg=self.FG, activebackground="#21262d",
            relief="flat", padx=12, pady=4, command=self._zero_all,
        ).pack(side="right")

        # ── Status bar ──
        status_frame = tk.Frame(root, bg=self.BG)
        status_frame.pack(fill="x", padx=24, pady=(4, 2))
        self.status_label = tk.Label(
            status_frame, text="Initializing...", font=self.FONT_SM,
            bg=self.BG, fg=self.ORANGE, anchor="w",
        )
        self.status_label.pack(side="left")

        # ── Gamepad info bar ──
        gp_frame = tk.Frame(root, bg=self.BG)
        gp_frame.pack(fill="x", padx=24, pady=(0, 8))
        self.gamepad_indicator = tk.Label(
            gp_frame, text="Gamepad: searching...", font=self.FONT_SM,
            bg=self.BG, fg=self.FG_DIM, anchor="w",
        )
        self.gamepad_indicator.pack(side="left")
        self.speed_label = tk.Label(
            gp_frame, text="Speed: 1.0x", font=self.FONT_SM,
            bg=self.BG, fg=self.FG_DIM, anchor="w",
        )
        self.speed_label.pack(side="left", padx=(20, 0))
        for axis_name in ("LX", "LY", "RX"):
            tk.Label(
                gp_frame, text=f" {axis_name}:", font=self.FONT_SM,
                bg=self.BG, fg=self.FG_DIM,
            ).pack(side="left", padx=(12, 0))
            canvas = tk.Canvas(gp_frame, width=60, height=12,
                               bg="#21262d", highlightthickness=0)
            canvas.pack(side="left", padx=(2, 0))
            self.gp_bars[axis_name] = canvas

        # ── Joint cards ──
        slider_frame = tk.Frame(root, bg=self.BG)
        slider_frame.pack(fill="x", padx=20, pady=(0, 4))

        for jdef in JOINT_DEFS:
            mid = jdef["motor_id"]
            label = jdef["label"]
            limit = jdef.get("position_limit", 1.0)

            card = tk.Frame(slider_frame, bg=self.BG_CARD,
                            highlightthickness=1, highlightbackground="#21262d")
            card.pack(fill="x", pady=3)

            left = tk.Frame(card, bg=self.BG_CARD, width=200)
            left.pack(side="left", fill="y", padx=(12, 0), pady=6)
            left.pack_propagate(False)

            tk.Label(left, text=label, font=self.FONT_LG,
                     bg=self.BG_CARD, fg=self.ACCENT).pack(anchor="w")

            if jdef.get("needs_homing", False):
                offset = jdef["hard_stop_to_center"]
                tk.Label(left, text=f"offset: {offset} rev", font=self.FONT_SM,
                         bg=self.BG_CARD, fg=self.FG_DIM).pack(anchor="w")

            readouts = {}
            for key, lbl in [("pos", "Pos"), ("vel", "Vel"),
                             ("torque", "Trq"), ("target", "Tgt")]:
                row = tk.Frame(left, bg=self.BG_CARD)
                row.pack(anchor="w", pady=1)
                tk.Label(row, text=f"{lbl}:", font=self.FONT_SM,
                         bg=self.BG_CARD, fg=self.FG_DIM, width=4, anchor="e").pack(side="left")
                val_label = tk.Label(row, text="---", font=self.FONT_SM,
                                     bg=self.BG_CARD, fg=self.FG, anchor="w")
                val_label.pack(side="left", padx=(4, 0))
                readouts[key] = val_label
            self.readouts[mid] = readouts

            slider = tk.Scale(
                card, from_=-limit, to=limit, orient="horizontal",
                resolution=0.01, length=380, sliderlength=20,
                font=self.FONT_SM, bg=self.BG_CARD, fg=self.FG,
                troughcolor="#21262d", activebackground=self.ACCENT,
                highlightthickness=0, borderwidth=0, label="motor rev",
                command=lambda val, m=mid: self._on_slider(m, float(val)),
            )
            slider.set(0.0)
            slider.pack(side="right", fill="x", expand=True, padx=(8, 12), pady=6)
            self.sliders[mid] = slider

        # ── Keyframe Transport & Timeline ────────────────────────────────

        sep = tk.Frame(root, bg="#21262d", height=1)
        sep.pack(fill="x", padx=20, pady=(6, 0))

        tl_header = tk.Frame(root, bg=self.BG)
        tl_header.pack(fill="x", padx=20, pady=(8, 2))

        tk.Label(tl_header, text="Keyframe Timeline", font=self.FONT_LG,
                 bg=self.BG, fg=self.YELLOW).pack(side="left")

        # Transport buttons (right-aligned)
        transport = tk.Frame(tl_header, bg=self.BG)
        transport.pack(side="right")

        tk.Button(transport, text="Load", font=self.FONT_SM,
                  bg=self.BG_CARD, fg=self.FG, relief="flat", padx=8,
                  command=self._load_keyframes).pack(side="right", padx=2)
        tk.Button(transport, text="Save", font=self.FONT_SM,
                  bg=self.BG_CARD, fg=self.FG, relief="flat", padx=8,
                  command=self._save_keyframes).pack(side="right", padx=2)
        tk.Button(transport, text="Clear", font=self.FONT_SM,
                  bg=self.BG_CARD, fg=self.RED, relief="flat", padx=8,
                  command=self._clear_keyframes).pack(side="right", padx=2)
        tk.Button(transport, text="Delete KF", font=self.FONT_SM,
                  bg=self.BG_CARD, fg=self.ORANGE, relief="flat", padx=8,
                  command=self._delete_selected_kf).pack(side="right", padx=2)

        tk.Checkbutton(transport, text="Loop", font=self.FONT_SM,
                       bg=self.BG, fg=self.FG, selectcolor=self.BG_CARD,
                       activebackground=self.BG, activeforeground=self.FG,
                       variable=self.loop_var,
                       command=self._on_loop_toggle).pack(side="right", padx=6)

        self.play_btn = tk.Button(
            transport, text="▶ Play", font=("Consolas", 11, "bold"),
            bg=self.GREEN, fg="#000000", relief="flat", padx=14,
            command=self._toggle_playback,
        )
        self.play_btn.pack(side="right", padx=(0, 8))

        tk.Button(transport, text="⏺ Record", font=self.FONT,
                  bg=self.BG_CARD, fg=self.RED, activebackground="#21262d",
                  relief="flat", padx=10,
                  command=self._record_keyframe).pack(side="right", padx=2)

        # ── Timeline canvas ──
        tl_container = tk.Frame(root, bg=self.BG_TIMELINE)
        tl_container.pack(fill="both", expand=True, padx=20, pady=(0, 2))

        n_tracks = len(JOINT_DEFS)
        tl_h = self.TL_HEADER_H + n_tracks * self.TL_TRACK_H + 8

        self.tl_canvas = tk.Canvas(
            tl_container, bg=self.BG_TIMELINE, highlightthickness=0,
            height=tl_h,
        )
        self.tl_canvas.pack(fill="both", expand=True)

        self.tl_canvas.bind("<Button-1>", self._tl_click)
        self.tl_canvas.bind("<B1-Motion>", self._tl_drag)
        self.tl_canvas.bind("<ButtonRelease-1>", self._tl_release)
        self.tl_canvas.bind("<Button-3>", self._tl_right_click)
        self.tl_canvas.bind("<MouseWheel>", self._tl_scroll)
        self.tl_canvas.bind("<Button-4>", self._tl_scroll)
        self.tl_canvas.bind("<Button-5>", self._tl_scroll)

        # ── Keyframe Editor (below timeline) ──
        self.kf_editor_frame = tk.Frame(root, bg=self.BG_CARD)
        self.kf_editor_frame.pack(fill="x", padx=20, pady=(2, 4))
        self._build_kf_editor()

        # ── Legend ──
        legend = tk.Frame(root, bg=self.BG)
        legend.pack(fill="x", padx=24, pady=(0, 10))
        legend_text = (
            "Keyboard: Esc=E-Stop  Space=Zero  Tab=Mode  R=Record KF  P=Play   |   "
            "Gamepad: A=Mode  B=E-Stop  X=Zero  Y=Record KF  LB/RB=Speed   |   "
            "Timeline: Click=Select  Drag=Move  Right-Click=Delete  Scroll=Pan"
        )
        tk.Label(legend, text=legend_text, font=("Consolas", 8),
                 bg=self.BG, fg=self.FG_DIM).pack(anchor="w")

        # ── Extra keyboard shortcuts ──
        root.bind("<Escape>", lambda e: self._toggle_estop())
        root.bind("<space>", lambda e: self._zero_all())
        root.bind("<Tab>", lambda e: self._toggle_mode())
        root.bind("r", lambda e: self._record_keyframe())
        root.bind("R", lambda e: self._record_keyframe())
        root.bind("p", lambda e: self._toggle_playback())
        root.bind("P", lambda e: self._toggle_playback())

    def _build_kf_editor(self):
        """Build the keyframe property editor row."""
        f = self.kf_editor_frame
        for w in f.winfo_children():
            w.destroy()

        tk.Label(f, text="Selected KF:", font=self.FONT_SM,
                 bg=self.BG_CARD, fg=self.FG_DIM).pack(side="left", padx=(8, 4))

        tk.Label(f, text="t=", font=self.FONT_SM,
                 bg=self.BG_CARD, fg=self.FG_DIM).pack(side="left")
        time_entry = tk.Entry(f, textvariable=self.kf_time_var, width=6,
                              font=self.FONT_SM, bg="#21262d", fg=self.FG,
                              insertbackground=self.FG, relief="flat")
        time_entry.pack(side="left", padx=(0, 8))
        time_entry.bind("<Return>", self._on_kf_time_edit)

        tk.Label(f, text="Ease:", font=self.FONT_SM,
                 bg=self.BG_CARD, fg=self.FG_DIM).pack(side="left", padx=(4, 2))

        ease_menu = tk.OptionMenu(
            f, self.kf_ease_var,
            *[e.value for e in EaseType],
            command=self._on_kf_ease_change,
        )
        ease_menu.configure(font=self.FONT_XS, bg="#21262d", fg=self.FG,
                            activebackground="#30363d", highlightthickness=0,
                            relief="flat")
        ease_menu["menu"].configure(font=self.FONT_XS, bg="#21262d", fg=self.FG)
        ease_menu.pack(side="left", padx=(0, 12))

        # Per-joint position entries
        for jdef in JOINT_DEFS:
            mid = jdef["motor_id"]
            color = self.TRACK_COLORS.get(mid, self.FG)
            if mid not in self.kf_pos_vars:
                self.kf_pos_vars[mid] = tk.StringVar(value="")

            tk.Label(f, text=f"J{mid}:", font=self.FONT_SM,
                     bg=self.BG_CARD, fg=color).pack(side="left", padx=(4, 0))
            ent = tk.Entry(f, textvariable=self.kf_pos_vars[mid], width=7,
                           font=self.FONT_SM, bg="#21262d", fg=self.FG,
                           insertbackground=self.FG, relief="flat")
            ent.pack(side="left", padx=(0, 6))
            ent.bind("<Return>", lambda e, m=mid: self._on_kf_pos_edit(m))

    # ── Keyframe Actions ─────────────────────────────────────────────────

    def _record_keyframe(self):
        _record_keyframe_from_state(self.state)
        # Auto-select the newest one
        self.tl_selected_kf = self.state.keyframes.count() - 1
        self._update_kf_editor()

    def _toggle_playback(self):
        ks = self.state.keyframes
        if ks.is_playing():
            ks.stop_playback()
        else:
            if ks.count() < 2:
                return
            ks.looping = self.loop_var.get()
            ks.start_playback(from_time=0.0)

    def _on_loop_toggle(self):
        self.state.keyframes.looping = self.loop_var.get()

    def _clear_keyframes(self):
        self.state.keyframes.clear()
        self.tl_selected_kf = None
        self._update_kf_editor()

    def _delete_selected_kf(self):
        if self.tl_selected_kf is not None:
            self.state.keyframes.remove(self.tl_selected_kf)
            self.tl_selected_kf = None
            self._update_kf_editor()

    def _save_keyframes(self):
        path = filedialog.asksaveasfilename(
            defaultextension=".json",
            filetypes=[("JSON", "*.json")],
            title="Save Keyframes",
        )
        if path:
            self.state.keyframes.save_to_file(path)

    def _load_keyframes(self):
        path = filedialog.askopenfilename(
            filetypes=[("JSON", "*.json")],
            title="Load Keyframes",
        )
        if path:
            try:
                self.state.keyframes.load_from_file(path)
                self.tl_selected_kf = None
                self._update_kf_editor()
            except Exception as e:
                messagebox.showerror("Load Error", str(e))

    # ── Keyframe Editor Callbacks ────────────────────────────────────────

    def _update_kf_editor(self):
        """Sync editor fields to the currently selected keyframe."""
        kfs = self.state.keyframes.get_all()
        idx = self.tl_selected_kf
        if idx is None or idx < 0 or idx >= len(kfs):
            self.kf_time_var.set("")
            self.kf_ease_var.set(EaseType.EASE_IN_OUT.value)
            for v in self.kf_pos_vars.values():
                v.set("")
            return

        kf = kfs[idx]
        self.kf_time_var.set(f"{kf.time:.2f}")
        self.kf_ease_var.set(kf.ease_type.value)
        for jdef in JOINT_DEFS:
            mid = jdef["motor_id"]
            val = kf.positions.get(mid, 0.0)
            self.kf_pos_vars[mid].set(f"{val:.3f}")

    def _on_kf_time_edit(self, event=None):
        idx = self.tl_selected_kf
        if idx is None:
            return
        try:
            new_t = float(self.kf_time_var.get())
            self.state.keyframes.update_keyframe_time(idx, new_t)
            # Re-find the keyframe after sort
            kfs = self.state.keyframes.get_all()
            for i, kf in enumerate(kfs):
                if abs(kf.time - max(0.0, new_t)) < 0.001:
                    self.tl_selected_kf = i
                    break
            self._update_kf_editor()
        except ValueError:
            pass

    def _on_kf_ease_change(self, value):
        idx = self.tl_selected_kf
        if idx is None:
            return
        for et in EaseType:
            if et.value == value:
                self.state.keyframes.update_keyframe_ease(idx, et)
                break

    def _on_kf_pos_edit(self, motor_id: int, event=None):
        idx = self.tl_selected_kf
        if idx is None:
            return
        try:
            val = float(self.kf_pos_vars[motor_id].get())
            self.state.keyframes.update_keyframe_position(idx, motor_id, val)
        except ValueError:
            pass

    # ── Timeline Canvas Drawing ──────────────────────────────────────────

    def _time_to_x(self, t: float) -> float:
        return self.TL_PAD_LEFT + (t - self.tl_scroll_offset) * self.TL_PIXELS_PER_SEC

    def _x_to_time(self, x: float) -> float:
        return (x - self.TL_PAD_LEFT) / self.TL_PIXELS_PER_SEC + self.tl_scroll_offset

    def _draw_timeline(self):
        c = self.tl_canvas
        c.delete("all")
        w = c.winfo_width()
        h = c.winfo_height()
        if w < 10:
            return

        kfs = self.state.keyframes.get_all()
        n_tracks = len(JOINT_DEFS)
        header_y = self.TL_HEADER_H
        track_h = self.TL_TRACK_H

        # Visible time range
        t_min = self.tl_scroll_offset
        t_max = self._x_to_time(w)

        # ── Time ruler ──
        # Draw tick marks every 0.5s, labels every 1s
        tick_start = max(0.0, math.floor(t_min * 2) / 2)
        t = tick_start
        while t <= t_max + 0.5:
            x = self._time_to_x(t)
            if self.TL_PAD_LEFT <= x <= w:
                is_major = abs(t - round(t)) < 0.01
                tick_h = header_y - 4 if is_major else 8
                color = self.FG_DIM if is_major else "#30363d"
                c.create_line(x, header_y - tick_h, x, header_y, fill=color, width=1)
                if is_major:
                    c.create_text(x, 4, text=f"{t:.0f}s", anchor="n",
                                  fill=self.FG_DIM, font=self.FONT_XS)
            t += 0.5

        # ── Track backgrounds & labels ──
        for i, jdef in enumerate(JOINT_DEFS):
            mid = jdef["motor_id"]
            y0 = header_y + i * track_h
            y1 = y0 + track_h
            ymid = (y0 + y1) / 2

            # Alternating bg
            bg = "#0f1319" if i % 2 == 0 else "#12171e"
            c.create_rectangle(0, y0, w, y1, fill=bg, outline="")

            # Joint label
            color = self.TRACK_COLORS.get(mid, self.FG)
            c.create_text(8, ymid, text=f"J{mid}", anchor="w",
                          fill=color, font=self.FONT_SM)

            # Horizontal guide line
            c.create_line(self.TL_PAD_LEFT, ymid, w, ymid,
                          fill="#21262d", width=1, dash=(2, 4))

        # ── Keyframe dots & connecting lines ──
        for i, jdef in enumerate(JOINT_DEFS):
            mid = jdef["motor_id"]
            y0 = header_y + i * track_h
            y1 = y0 + track_h
            ymid = (y0 + y1) / 2
            color = self.TRACK_COLORS.get(mid, self.FG)

            prev_x = None
            for ki, kf in enumerate(kfs):
                if mid not in kf.positions:
                    continue
                x = self._time_to_x(kf.time)
                # Connecting segment with easing hint
                if prev_x is not None and self.TL_PAD_LEFT <= x:
                    seg_color = "#21262d"
                    # Draw a subtle easing curve preview
                    if kf.ease_type in (EaseType.LINEAR,):
                        c.create_line(prev_x, ymid, x, ymid,
                                      fill=seg_color, width=1)
                    else:
                        # Draw a small curve hint
                        c.create_line(prev_x, ymid, x, ymid,
                                      fill=seg_color, width=1, dash=(4, 2))

                prev_x = x

                if x < self.TL_PAD_LEFT - 10 or x > w + 10:
                    continue

                r = self.TL_DOT_R
                is_selected = (ki == self.tl_selected_kf)
                outline = self.YELLOW if is_selected else ""
                outline_w = 2 if is_selected else 0
                c.create_oval(x - r, ymid - r, x + r, ymid + r,
                              fill=color, outline=outline, width=outline_w,
                              tags=f"kf_{ki}")

        # ── Playback cursor ──
        if self.state.keyframes.is_playing():
            pb_t = self.state.keyframes.get_playback_time()
            px = self._time_to_x(pb_t)
            if self.TL_PAD_LEFT <= px <= w:
                c.create_line(px, 0, px, h, fill=self.RED, width=2)

        # ── Selection highlight bar ──
        if self.tl_selected_kf is not None:
            kfs_now = kfs
            if 0 <= self.tl_selected_kf < len(kfs_now):
                kf = kfs_now[self.tl_selected_kf]
                sx = self._time_to_x(kf.time)
                c.create_line(sx, 0, sx, h, fill=self.YELLOW, width=1, dash=(3, 3))

    # ── Timeline Mouse Events ────────────────────────────────────────────

    def _find_kf_at(self, x: float, y: float) -> Optional[int]:
        """Return index of keyframe near (x, y) or None."""
        kfs = self.state.keyframes.get_all()
        header_y = self.TL_HEADER_H
        track_h = self.TL_TRACK_H
        hit_r = self.TL_DOT_R + 4

        for ki, kf in enumerate(kfs):
            kx = self._time_to_x(kf.time)
            # Check each track
            for i, jdef in enumerate(JOINT_DEFS):
                mid = jdef["motor_id"]
                if mid not in kf.positions:
                    continue
                ymid = header_y + i * track_h + track_h / 2
                if abs(x - kx) < hit_r and abs(y - ymid) < hit_r:
                    return ki
        return None

    def _tl_click(self, event):
        idx = self._find_kf_at(event.x, event.y)
        if idx is not None:
            self.tl_selected_kf = idx
            self.tl_drag_kf = idx
            kfs = self.state.keyframes.get_all()
            self.tl_drag_start_x = event.x
            self.tl_drag_start_time = kfs[idx].time
        else:
            self.tl_selected_kf = None
            self.tl_drag_kf = None
        self._update_kf_editor()

    def _tl_drag(self, event):
        if self.tl_drag_kf is None:
            return
        dx = event.x - self.tl_drag_start_x
        dt = dx / self.TL_PIXELS_PER_SEC
        new_t = max(0.0, self.tl_drag_start_time + dt)
        self.state.keyframes.update_keyframe_time(self.tl_drag_kf, new_t)
        # After sort, find new index
        kfs = self.state.keyframes.get_all()
        for i, kf in enumerate(kfs):
            if abs(kf.time - new_t) < 0.001:
                self.tl_selected_kf = i
                self.tl_drag_kf = i
                break
        self._update_kf_editor()

    def _tl_release(self, event):
        self.tl_drag_kf = None

    def _tl_right_click(self, event):
        idx = self._find_kf_at(event.x, event.y)
        if idx is not None:
            self.state.keyframes.remove(idx)
            if self.tl_selected_kf == idx:
                self.tl_selected_kf = None
            elif self.tl_selected_kf is not None and self.tl_selected_kf > idx:
                self.tl_selected_kf -= 1
            self._update_kf_editor()

    def _tl_scroll(self, event):
        # Horizontal pan
        if event.num == 4 or event.delta > 0:
            self.tl_scroll_offset = max(0.0, self.tl_scroll_offset - 0.5)
        elif event.num == 5 or event.delta < 0:
            self.tl_scroll_offset += 0.5

    # ── Slider / Mode callbacks (unchanged logic) ────────────────────────

    def _on_slider(self, motor_id: int, value: float):
        if self.state.get_mode() == InputMode.SLIDERS:
            if not self.state.keyframes.is_playing():
                self.state.set_target(motor_id, value)

    def _zero_all(self):
        for mid, slider in self.sliders.items():
            slider.set(0.0)
            self.state.set_target(mid, 0.0)

    def _toggle_estop(self):
        if self.state.is_estopped():
            self.state.clear_estop()
            self.estop_btn.configure(text="E-STOP", bg=self.RED)
        else:
            self.state.trigger_estop()
            self.estop_btn.configure(text="RESET", bg=self.ORANGE)
            self._zero_all()

    def _toggle_mode(self):
        new_mode = self.state.toggle_mode()
        if new_mode == InputMode.SLIDERS:
            for mid, slider in self.sliders.items():
                slider.set(self.state.get_target(mid))

    def _draw_axis_bar(self, canvas: tk.Canvas, value: float):
        canvas.delete("all")
        w = int(canvas.cget("width"))
        h = int(canvas.cget("height"))
        mid = w // 2
        canvas.create_line(mid, 0, mid, h, fill="#484f58", width=1)
        if abs(value) > 0.01:
            bar_w = int(abs(value) * (w // 2))
            if value > 0:
                canvas.create_rectangle(mid, 1, mid + bar_w, h - 1,
                                        fill=self.ACCENT, outline="")
            else:
                canvas.create_rectangle(mid - bar_w, 1, mid, h - 1,
                                        fill=self.ACCENT, outline="")

    # ── Poll Loop ────────────────────────────────────────────────────────

    def _poll_state(self):
        snapshot = self.state.get_joint_snapshot()
        mode = self.state.get_mode()
        gp = self.state.get_gamepad()
        speed = self.state.get_speed()
        is_playing = self.state.keyframes.is_playing()

        for mid, labels in self.readouts.items():
            js = snapshot.get(mid)
            if js is None:
                continue
            labels["pos"].configure(
                text=f"{js.actual_rev:+.3f} rev",
                fg=self.GREEN if js.enabled else self.RED)
            labels["vel"].configure(text=f"{js.actual_vel:+.3f} rev/s")
            labels["torque"].configure(text=f"{js.actual_torque:+.3f} Nm")
            color = self.RED if is_playing else (self.PURPLE if mode == InputMode.GAMEPAD else self.FG)
            labels["target"].configure(
                text=f"{js.target_rev:+.3f} rev", fg=color)

        # Sync sliders in gamepad / playback mode
        if mode == InputMode.GAMEPAD or is_playing:
            for mid, slider in self.sliders.items():
                js = snapshot.get(mid)
                if js is not None:
                    slider.set(js.target_rev)

        if mode == InputMode.GAMEPAD:
            self.mode_btn.configure(text="Mode: GAMEPAD", fg=self.PURPLE)
        else:
            self.mode_btn.configure(text="Mode: SLIDERS", fg=self.ACCENT)

        if gp.connected:
            self.gamepad_indicator.configure(text=f"Gamepad: {gp.device_name}", fg=self.GREEN)
        else:
            self.gamepad_indicator.configure(text="Gamepad: searching...", fg=self.FG_DIM)

        self.speed_label.configure(text=f"Speed: {speed:.1f}x")

        self._draw_axis_bar(self.gp_bars["LX"], gp.left_x)
        self._draw_axis_bar(self.gp_bars["LY"], gp.left_y)
        self._draw_axis_bar(self.gp_bars["RX"], gp.right_x)

        status = self.state.get_status()
        if self.state.is_estopped():
            color = self.RED
        elif is_playing:
            color = self.CYAN
        elif "Ready" in status:
            color = self.GREEN
        elif "Homing" in status or "Initializing" in status:
            color = self.ORANGE
        else:
            color = self.FG
        self.status_label.configure(text=status, fg=color)

        if self.state.is_estopped():
            self.estop_btn.configure(text="RESET", bg=self.ORANGE)
        else:
            self.estop_btn.configure(text="E-STOP", bg=self.RED)

        # Play button state
        if is_playing:
            self.play_btn.configure(text="⏹ Stop", bg=self.RED)
        else:
            self.play_btn.configure(text="▶ Play", bg=self.GREEN)

        # Redraw timeline
        self._draw_timeline()

        self.root.after(40, self._poll_state)

    def _on_close(self):
        self.state.keyframes.stop_playback()
        self.state.request_shutdown()
        self.root.after(300, self.root.destroy)

    def run(self):
        self.root.mainloop()


# ─── Entry Point ─────────────────────────────────────────────────────────────

def main():
    state = SharedState()
    control_thread = start_control_thread(state)
    gp_thread = start_gamepad_thread(state)
    gui = CineWaveGUI(state)
    gui.run()
    state.request_shutdown()
    control_thread.join(timeout=2.0)
    print("Exited cleanly.")


if __name__ == "__main__":
    main()