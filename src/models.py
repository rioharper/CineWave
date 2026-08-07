"""
models.py — Enums, dataclasses, and the SharedState thread-safe container.

SharedState is the single hub that the GUI, control loop, and gamepad thread
all read/write through. Every public method acquires the lock.
"""

from __future__ import annotations

import threading
from dataclasses import dataclass, replace
from enum import Enum

from keyframes import KeyframeStore


# ─── Input Mode ──────────────────────────────────────────────────────────────

class InputMode(Enum):
    SLIDERS = "SLIDERS"
    GAMEPAD = "GAMEPAD"


# ─── Per-Joint Snapshot ──────────────────────────────────────────────────────

@dataclass
class JointState:
    target_rev: float = 0.0
    actual_rev: float = 0.0
    actual_vel: float = 0.0
    actual_torque: float = 0.0
    motor_mode: int = 0        # moteus mode register — not InputMode
    enabled: bool = False
    homed: bool = False


# ─── Gamepad Snapshot ────────────────────────────────────────────────────────

@dataclass
class GamepadState:
    # Analog sticks (normalized −1 to +1, deadzone applied)
    left_x: float = 0.0
    left_y: float = 0.0
    right_x: float = 0.0
    right_y: float = 0.0
    # Analog triggers (normalized 0 to 1)
    left_trigger: float = 0.0
    right_trigger: float = 0.0
    # Digital bumper held-state (drives J6 roll)
    lb_held: bool = False
    rb_held: bool = False
    # Connection
    connected: bool = False
    device_name: str = ""


# ─── Shared State ────────────────────────────────────────────────────────────

class SharedState:
    """Thread-safe central state accessed by GUI, control loop, and gamepad."""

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
        self.manual_home_confirmed: bool = False
        self.keyframes: KeyframeStore = KeyframeStore()

    # ── Joint targets ────────────────────────────────────────────────────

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
        """Detached copies — callers may read them without holding the lock."""
        with self._lock:
            return {motor_id: replace(joint)
                    for motor_id, joint in self.joints.items()}

    def update_joint(self, motor_id: int, **fields):
        with self._lock:
            joint = self.joints.get(motor_id)
            if joint is None:
                return
            for name, value in fields.items():
                # A typo'd field would otherwise vanish silently: it would set
                # an attribute that snapshots never copy.
                if not hasattr(joint, name):
                    raise AttributeError(f"JointState has no field {name!r}")
                setattr(joint, name, value)

    # ── Gamepad state ────────────────────────────────────────────────────

    def update_gamepad(self, **fields):
        with self._lock:
            for name, value in fields.items():
                if not hasattr(self.gamepad, name):
                    raise AttributeError(f"GamepadState has no field {name!r}")
                setattr(self.gamepad, name, value)

    def get_gamepad(self) -> GamepadState:
        """Detached copy — see get_joint_snapshot()."""
        with self._lock:
            return replace(self.gamepad)

    # ── Input mode ───────────────────────────────────────────────────────

    def toggle_mode(self) -> InputMode:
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

    # ── Speed ────────────────────────────────────────────────────────────

    def adjust_speed(self, delta: float):
        with self._lock:
            self.speed_multiplier = max(0.1, min(3.0, self.speed_multiplier + delta))

    def get_speed(self) -> float:
        with self._lock:
            return self.speed_multiplier

    # ── Status ───────────────────────────────────────────────────────────

    def set_status(self, msg: str):
        with self._lock:
            self.status_message = msg

    def get_status(self) -> str:
        with self._lock:
            return self.status_message

    # ── E-Stop ───────────────────────────────────────────────────────────

    def trigger_estop(self):
        with self._lock:
            self.estop = True

    def clear_estop(self):
        with self._lock:
            self.estop = False

    def is_estopped(self) -> bool:
        with self._lock:
            return self.estop

    # ── Shutdown ─────────────────────────────────────────────────────────

    def request_shutdown(self):
        with self._lock:
            self.shutdown = True

    def should_shutdown(self) -> bool:
        with self._lock:
            return self.shutdown

    # ── Manual pre-position handshake ────────────────────────────────────
    # The joint named by MANUAL_HOME_MOTOR_ID has no hard stop, so the
    # operator places it by hand and confirms before homing continues.

    def confirm_manual_home(self):
        with self._lock:
            self.manual_home_confirmed = True

    def is_manual_home_confirmed(self) -> bool:
        with self._lock:
            return self.manual_home_confirmed

    def is_homing_complete(self) -> bool:
        with self._lock:
            return self.homing_complete