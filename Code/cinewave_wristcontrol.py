#!/usr/bin/env python3
"""
cinewave_wrist_gui.py — Home J4 & J5, then control J4/J5/J6 via GUI sliders
AND/OR Xbox Elite controller over Bluetooth.
 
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
import math
import threading
import time
import tkinter as tk
from dataclasses import dataclass, field
from enum import Enum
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
# Each joint gets a config dict. Sliders range from -position_limit to
# +position_limit in motor revolutions (centered after homing).

JOINT_DEFS = [
    {
        "label": "J4 · Yaw",
        "motor_id": 4,
        "hard_stop_to_center": 1.1,     
        "position_limit": 0.875,         # motor revs ± from center
        "homing_velocity": -0.5,
        "homing_max_torque": 0.4,
        "stall_torque_threshold": 0.10,
        "needs_homing": True,
    },
    {
        "label": "J5 · Pitch",
        "motor_id": 5,
        "hard_stop_to_center": 1.2,
        "position_limit": 0.875,
        "homing_velocity": -0.5,
        "homing_max_torque": 0.15,
        "stall_torque_threshold": 0.10,
        "needs_homing": True,
    },
    {
        "label": "J6 · Roll",
        "motor_id": 6,
        "hard_stop_to_center": 0.0,      # not used — continuous joint
        "position_limit": 3.0,            # generous range for continuous axis
        "needs_homing": False,
    },
]

# Control limits
GUI_MAX_TORQUE = 1.0
GUI_VELOCITY_LIMIT = 4.0
GUI_ACCEL_LIMIT = 8.0
CONTROL_RATE_HZ = 50
 
# Gamepad velocity scaling: max joystick deflection = this many rev/s
GAMEPAD_MAX_VELOCITY = {
    4: 1.5,   # J4 yaw
    5: 1.5,   # J5 pitch
    6: 2.0,   # J6 roll — faster for continuous axis
}
 
# Deadzone: ignore joystick values below this (0.0–1.0)
GAMEPAD_DEADZONE = 0.12
 
 
# ─── Input Mode ──────────────────────────────────────────────────────────────
 
class InputMode(Enum):
    SLIDERS = "SLIDERS"
    GAMEPAD = "GAMEPAD"
 
 
# ─── Gamepad Axis Mapping ────────────────────────────────────────────────────
# Xbox Elite over Bluetooth (xpadneo / xpad driver) evdev codes.
# Sticks: 0–65535 center 32768.  Triggers: 0–1023.
# If your controller differs, run `evtest` and adjust these constants.
 
class GamepadAxes:
    LEFT_X = ecodes.ABS_X if HAS_EVDEV else 0       # J4 yaw
    LEFT_Y = ecodes.ABS_Y if HAS_EVDEV else 1       # J5 pitch
    RIGHT_X = ecodes.ABS_RZ if HAS_EVDEV else 3     # J6 roll
    RIGHT_Y = ecodes.ABS_Z if HAS_EVDEV else 4     # (unused)
    LEFT_TRIGGER = ecodes.ABS_Z if HAS_EVDEV else 2
    RIGHT_TRIGGER = ecodes.ABS_RZ if HAS_EVDEV else 5
 
class GamepadButtons:
    A = ecodes.BTN_SOUTH if HAS_EVDEV else 304       # toggle mode
    B = ecodes.BTN_EAST if HAS_EVDEV else 305         # e-stop
    X = ecodes.BTN_WEST if HAS_EVDEV else 308         # zero all
    Y = ecodes.BTN_NORTH if HAS_EVDEV else 307        # (unused)
    LB = ecodes.BTN_TL if HAS_EVDEV else 310          # speed down
    RB = ecodes.BTN_TR if HAS_EVDEV else 311           # speed up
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
    """Raw normalized axes: -1.0 to +1.0 for sticks, 0.0 to 1.0 for triggers."""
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
 
    # ── Joint state ──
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
 
    # ── Gamepad state ──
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
 
    # ── Mode ──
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
 
    # ── Speed multiplier (gamepad LB/RB) ──
    def adjust_speed(self, delta: float):
        with self._lock:
            self.speed_multiplier = max(0.1, min(3.0, self.speed_multiplier + delta))
 
    def get_speed(self) -> float:
        with self._lock:
            return self.speed_multiplier
 
    # ── Status / E-stop / Shutdown ──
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
    """Scan /dev/input for an Xbox-like controller."""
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
    """Normalize a stick axis from raw int to -1.0..+1.0 with deadzone."""
    norm = (value - center) / range_
    norm = max(-1.0, min(1.0, norm))
    if abs(norm) < GAMEPAD_DEADZONE:
        return 0.0
    # Rescale so the usable range starts right after the deadzone
    sign = 1.0 if norm > 0 else -1.0
    return sign * (abs(norm) - GAMEPAD_DEADZONE) / (1.0 - GAMEPAD_DEADZONE)
 
 
def normalize_trigger(value: int, max_val: int = 1023) -> float:
    """Normalize a trigger from raw int to 0.0..1.0."""
    return max(0.0, min(1.0, value / max_val))
 
 
def gamepad_thread(state: SharedState):
    """
    Polls the Xbox controller via evdev. Writes normalized axes to shared
    state and handles button presses for mode toggle, e-stop, etc.
    """
    if not HAS_EVDEV:
        print("[GAMEPAD] evdev not installed — gamepad disabled")
        print("[GAMEPAD] Install with: pip install evdev")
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
 
            # ── Axis events ──
            if event.type == ecodes.EV_ABS:
                code = event.code
                val = event.value
 
                if code == GamepadAxes.LEFT_X:
                    state.update_gamepad(left_x=normalize_stick(val))
                elif code == GamepadAxes.LEFT_Y:
                    # Invert Y: stick up = negative raw, we want positive = up
                    state.update_gamepad(left_y=-normalize_stick(val))
                elif code == GamepadAxes.RIGHT_X:
                    state.update_gamepad(right_x=normalize_stick(val))
                elif code == GamepadAxes.RIGHT_Y:
                    state.update_gamepad(right_y=-normalize_stick(val))
                elif code == GamepadAxes.LEFT_TRIGGER:
                    state.update_gamepad(left_trigger=normalize_trigger(val))
                elif code == GamepadAxes.RIGHT_TRIGGER:
                    state.update_gamepad(right_trigger=normalize_trigger(val))
 
            # ── Button events (press only, value=1) ──
            elif event.type == ecodes.EV_KEY and event.value == 1:
                code = event.code
 
                if code == GamepadButtons.A:
                    new_mode = state.toggle_mode()
                    print(f"[GAMEPAD] Mode → {new_mode.value}")
 
                elif code == GamepadButtons.B:
                    if state.is_estopped():
                        state.clear_estop()
                        print("[GAMEPAD] E-stop cleared")
                    else:
                        state.trigger_estop()
                        print("[GAMEPAD] E-STOP triggered")
 
                elif code == GamepadButtons.X:
                    # Zero all targets
                    for jdef in JOINT_DEFS:
                        state.set_target(jdef["motor_id"], 0.0)
                    print("[GAMEPAD] Zeroed all targets")
 
                elif code == GamepadButtons.LB:
                    state.adjust_speed(-0.25)
                    print(f"[GAMEPAD] Speed: {state.get_speed():.2f}x")
 
                elif code == GamepadButtons.RB:
                    state.adjust_speed(0.25)
                    print(f"[GAMEPAD] Speed: {state.get_speed():.2f}x")
 
    except OSError:
        print("[GAMEPAD] Controller disconnected")
        state.update_gamepad(connected=False)
    except Exception as e:
        print(f"[GAMEPAD] Error: {e}")
        state.update_gamepad(connected=False)
 
 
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
    """
    Map gamepad axes to a velocity for the given motor.
    Returns rev/s to integrate into position.
    """
    max_vel = GAMEPAD_MAX_VELOCITY.get(motor_id, 1.0) * speed
 
    if motor_id == 4:
        return gp.left_x * max_vel
    elif motor_id == 5:
        return gp.left_y * max_vel
    elif motor_id == 6:
        return gp.right_x * max_vel
    return 0.0
 
 
async def control_loop(state: SharedState):
    period = 1.0 / CONTROL_RATE_HZ
 
    for jdef in JOINT_DEFS:
        with state._lock:
            state.joints[jdef["motor_id"]] = JointState()
 
    transport = None
    controllers: dict[int, moteus.Controller] = {}
 
    # ── Phase 1: Home joints that need it ──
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
            print(f"[CTRL] Homing failed for {label}: {e}")
        except Exception as e:
            state.set_status(f"ERROR: {e}")
            print(f"[CTRL] Error homing {label}: {e}")
 
    # ── Phase 2: Initialize non-homed joints ──
    for jdef in JOINT_DEFS:
        mid = jdef["motor_id"]
        label = jdef["label"]
        if jdef.get("needs_homing", False) or mid in controllers:
            continue
 
        state.set_status(f"Initializing {label}...")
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
 
        for jdef in JOINT_DEFS:
            mid = jdef["motor_id"]
            if mid not in controllers:
                continue
            js_snap = state.get_joint_snapshot().get(mid)
            if js_snap is None or not js_snap.homed:
                continue
 
            c = controllers[mid]
            limit = jdef.get("position_limit", 999.0)
 
            # ── Compute target based on input mode ──
            if mode == InputMode.GAMEPAD and gp.connected:
                # Velocity integration: target += vel * dt
                vel = get_gamepad_velocity(gp, mid, speed)
                current_target = state.get_target(mid)
                new_target = current_target + vel * period
                # Clamp to limits
                new_target = max(-limit, min(limit, new_target))
                state.set_target(mid, new_target)
                target_rev = new_target
            else:
                # Slider mode: target set directly by GUI callback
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
 
        # Update status with mode info
        if not state.is_estopped():
            gp_status = "connected" if gp.connected else "not found"
            state.set_status(
                f"Ready · Mode: {mode.value} · "
                f"Gamepad: {gp_status} · "
                f"Speed: {speed:.1f}x"
            )
 
        dt = time.monotonic() - loop_start
        await asyncio.sleep(max(0, period - dt))
 
    # Shutdown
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
    FG = "#c9d1d9"
    FG_DIM = "#484f58"
    ACCENT = "#58a6ff"
    RED = "#f85149"
    GREEN = "#3fb950"
    ORANGE = "#d29922"
    PURPLE = "#bc8cff"
    FONT = ("Consolas", 11)
    FONT_SM = ("Consolas", 9)
    FONT_LG = ("Consolas", 14, "bold")
    FONT_TITLE = ("Consolas", 18, "bold")
 
    def __init__(self, state: SharedState):
        self.state = state
        self.root = tk.Tk()
        self.root.title("CineWave Wrist Control")
        self.root.configure(bg=self.BG)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.minsize(780, 600)
 
        self.sliders: dict[int, tk.Scale] = {}
        self.readouts: dict[int, dict[str, tk.Label]] = {}
        self.status_label: Optional[tk.Label] = None
        self.estop_btn: Optional[tk.Button] = None
        self.mode_btn: Optional[tk.Button] = None
        self.mode_indicator: Optional[tk.Label] = None
        self.gamepad_indicator: Optional[tk.Label] = None
        self.speed_label: Optional[tk.Label] = None
        self.gp_bars: dict[str, tk.Canvas] = {}
 
        self._build_ui()
        self._poll_state()
 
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
 
        # Buttons (right side)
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
 
        # Small axis activity bars
        for axis_name in ("LX", "LY", "RX"):
            tk.Label(
                gp_frame, text=f" {axis_name}:", font=self.FONT_SM,
                bg=self.BG, fg=self.FG_DIM,
            ).pack(side="left", padx=(12, 0))
            canvas = tk.Canvas(
                gp_frame, width=60, height=12,
                bg="#21262d", highlightthickness=0,
            )
            canvas.pack(side="left", padx=(2, 0))
            self.gp_bars[axis_name] = canvas
 
        # ── Joint cards ──
        slider_frame = tk.Frame(root, bg=self.BG)
        slider_frame.pack(fill="both", expand=True, padx=20, pady=(0, 8))
 
        for jdef in JOINT_DEFS:
            mid = jdef["motor_id"]
            label = jdef["label"]
            limit = jdef.get("position_limit", 1.0)
 
            card = tk.Frame(
                slider_frame, bg=self.BG_CARD,
                highlightthickness=1, highlightbackground="#21262d",
            )
            card.pack(fill="x", pady=4)
 
            # Left: label + readouts
            left = tk.Frame(card, bg=self.BG_CARD, width=200)
            left.pack(side="left", fill="y", padx=(12, 0), pady=8)
            left.pack_propagate(False)
 
            tk.Label(
                left, text=label, font=self.FONT_LG,
                bg=self.BG_CARD, fg=self.ACCENT,
            ).pack(anchor="w")
 
            if jdef.get("needs_homing", False):
                offset = jdef["hard_stop_to_center"]
                tk.Label(
                    left, text=f"offset: {offset} rev", font=self.FONT_SM,
                    bg=self.BG_CARD, fg=self.FG_DIM,
                ).pack(anchor="w")
 
            readouts = {}
            for key, lbl in [("pos", "Pos"), ("vel", "Vel"),
                             ("torque", "Trq"), ("target", "Tgt")]:
                row = tk.Frame(left, bg=self.BG_CARD)
                row.pack(anchor="w", pady=1)
                tk.Label(
                    row, text=f"{lbl}:", font=self.FONT_SM,
                    bg=self.BG_CARD, fg=self.FG_DIM, width=4, anchor="e",
                ).pack(side="left")
                val_label = tk.Label(
                    row, text="---", font=self.FONT_SM,
                    bg=self.BG_CARD, fg=self.FG, anchor="w",
                )
                val_label.pack(side="left", padx=(4, 0))
                readouts[key] = val_label
 
            self.readouts[mid] = readouts
 
            # Right: slider
            slider = tk.Scale(
                card, from_=-limit, to=limit,
                orient="horizontal", resolution=0.01,
                length=420, sliderlength=20,
                font=self.FONT_SM,
                bg=self.BG_CARD, fg=self.FG,
                troughcolor="#21262d", activebackground=self.ACCENT,
                highlightthickness=0, borderwidth=0,
                label="motor rev",
                command=lambda val, m=mid: self._on_slider(m, float(val)),
            )
            slider.set(0.0)
            slider.pack(side="right", fill="x", expand=True, padx=(8, 12), pady=8)
            self.sliders[mid] = slider
 
        # ── Controls legend ──
        legend = tk.Frame(root, bg=self.BG)
        legend.pack(fill="x", padx=24, pady=(0, 12))
 
        legend_text = (
            "Keyboard: Esc=E-Stop  Space=Zero  Tab=Mode   |   "
            "Gamepad: A=Mode  B=E-Stop  X=Zero  LB/RB=Speed   |   "
            "Left Stick=J4/J5  Right Stick X=J6"
        )
        tk.Label(
            legend, text=legend_text, font=("Consolas", 8),
            bg=self.BG, fg=self.FG_DIM,
        ).pack(anchor="w")
 
        # ── Keyboard shortcuts ──
        root.bind("<Escape>", lambda e: self._toggle_estop())
        root.bind("<space>", lambda e: self._zero_all())
        root.bind("<Tab>", lambda e: self._toggle_mode())
 
    def _on_slider(self, motor_id: int, value: float):
        # Only update target from sliders if in SLIDERS mode
        if self.state.get_mode() == InputMode.SLIDERS:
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
        # When switching to sliders, sync slider positions to current targets
        if new_mode == InputMode.SLIDERS:
            for mid, slider in self.sliders.items():
                slider.set(self.state.get_target(mid))
 
    def _draw_axis_bar(self, canvas: tk.Canvas, value: float):
        """Draw a small horizontal bar showing axis deflection."""
        canvas.delete("all")
        w = int(canvas.cget("width"))
        h = int(canvas.cget("height"))
        mid = w // 2
 
        # Center tick
        canvas.create_line(mid, 0, mid, h, fill="#484f58", width=1)
 
        # Value bar
        if abs(value) > 0.01:
            bar_w = int(abs(value) * (w // 2))
            if value > 0:
                canvas.create_rectangle(mid, 1, mid + bar_w, h - 1,
                                        fill=self.ACCENT, outline="")
            else:
                canvas.create_rectangle(mid - bar_w, 1, mid, h - 1,
                                        fill=self.ACCENT, outline="")
 
    def _poll_state(self):
        snapshot = self.state.get_joint_snapshot()
        mode = self.state.get_mode()
        gp = self.state.get_gamepad()
        speed = self.state.get_speed()
 
        # ── Update joint readouts ──
        for mid, labels in self.readouts.items():
            js = snapshot.get(mid)
            if js is None:
                continue
 
            labels["pos"].configure(
                text=f"{js.actual_rev:+.3f} rev",
                fg=self.GREEN if js.enabled else self.RED,
            )
            labels["vel"].configure(text=f"{js.actual_vel:+.3f} rev/s")
            labels["torque"].configure(text=f"{js.actual_torque:+.3f} Nm")
            labels["target"].configure(
                text=f"{js.target_rev:+.3f} rev",
                fg=self.PURPLE if mode == InputMode.GAMEPAD else self.FG,
            )
 
        # ── Sync sliders to gamepad targets (visual feedback) ──
        if mode == InputMode.GAMEPAD:
            for mid, slider in self.sliders.items():
                js = snapshot.get(mid)
                if js is not None:
                    slider.set(js.target_rev)
 
        # ── Mode button ──
        if mode == InputMode.GAMEPAD:
            self.mode_btn.configure(text="Mode: GAMEPAD", fg=self.PURPLE)
        else:
            self.mode_btn.configure(text="Mode: SLIDERS", fg=self.ACCENT)
 
        # ── Gamepad indicator ──
        if gp.connected:
            self.gamepad_indicator.configure(
                text=f"Gamepad: {gp.device_name}",
                fg=self.GREEN,
            )
        else:
            self.gamepad_indicator.configure(
                text="Gamepad: searching...",
                fg=self.FG_DIM,
            )
 
        # ── Speed ──
        self.speed_label.configure(text=f"Speed: {speed:.1f}x")
 
        # ── Axis bars ──
        self._draw_axis_bar(self.gp_bars["LX"], gp.left_x)
        self._draw_axis_bar(self.gp_bars["LY"], gp.left_y)
        self._draw_axis_bar(self.gp_bars["RX"], gp.right_x)
 
        # ── Status ──
        status = self.state.get_status()
        if self.state.is_estopped():
            color = self.RED
        elif "Ready" in status:
            color = self.GREEN
        elif "Homing" in status or "Initializing" in status:
            color = self.ORANGE
        else:
            color = self.FG
        self.status_label.configure(text=status, fg=color)
 
        # ── E-stop button state (gamepad may have toggled it) ──
        if self.state.is_estopped():
            self.estop_btn.configure(text="RESET", bg=self.ORANGE)
        else:
            self.estop_btn.configure(text="E-STOP", bg=self.RED)
 
        self.root.after(40, self._poll_state)
 
    def _on_close(self):
        self.state.request_shutdown()
        self.root.after(300, self.root.destroy)
 
    def run(self):
        self.root.mainloop()
 
 
# ─── Entry Point ─────────────────────────────────────────────────────────────
 
def main():
    state = SharedState()
 
    # Start threads
    control_thread = start_control_thread(state)
    gp_thread = start_gamepad_thread(state)
 
    # GUI on main thread
    gui = CineWaveGUI(state)
    gui.run()
 
    state.request_shutdown()
    control_thread.join(timeout=2.0)
    print("Exited cleanly.")
 
 
if __name__ == "__main__":
    main()