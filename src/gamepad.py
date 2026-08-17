"""
gamepad.py — evdev Xbox controller polling thread and axis→joint mapping.

evdev is Linux-only and optional. Without it the module imports fine and the
thread exits immediately, leaving the GUI in slider-only mode.

Axis assignment (6 joints, 4 stick axes — triggers and bumpers cover the rest):

    left stick  X  → J1 base        right stick X  → J4 yaw
    left stick  Y  → J2 shoulder    right stick Y  → J3 elbow
    triggers RT−LT → J5 pitch       bumpers  RB−LB → J6 roll

Buttons: A = input mode, B = E-Stop toggle, X = zero all targets,
Y = record keyframe, D-pad up/down = speed multiplier.  Speed lives on the
D-pad rather than the bumpers because the bumpers drive J6.
"""

from __future__ import annotations

import threading
import time
from typing import Optional

from config import (
    JOINT_DEFS,
    GAMEPAD_MAX_VELOCITY,
    GAMEPAD_DEADZONE,
    GAMEPAD_BUMPER_VELOCITY_FRAC,
)
from keyframes import record_keyframe_from_state
from models import GamepadState, SharedState

# evdev is optional — GUI-only mode still works without it
try:
    import evdev
    from evdev import ecodes
    HAS_EVDEV = True
except ImportError:
    HAS_EVDEV = False


# ─── Axis / Button Codes ─────────────────────────────────────────────────────

class GamepadAxes:
    LEFT_X = ecodes.ABS_X if HAS_EVDEV else 0
    LEFT_Y = ecodes.ABS_Y if HAS_EVDEV else 1
    RIGHT_X = ecodes.ABS_RX if HAS_EVDEV else 3
    RIGHT_Y = ecodes.ABS_RY if HAS_EVDEV else 4
    LEFT_TRIGGER = ecodes.ABS_Z if HAS_EVDEV else 2
    RIGHT_TRIGGER = ecodes.ABS_RZ if HAS_EVDEV else 5
    DPAD_Y = ecodes.ABS_HAT0Y if HAS_EVDEV else 17


class GamepadButtons:
    A = ecodes.BTN_SOUTH if HAS_EVDEV else 304
    B = ecodes.BTN_EAST if HAS_EVDEV else 305
    X = ecodes.BTN_WEST if HAS_EVDEV else 308
    Y = ecodes.BTN_NORTH if HAS_EVDEV else 307
    LB = ecodes.BTN_TL if HAS_EVDEV else 310
    RB = ecodes.BTN_TR if HAS_EVDEV else 311
    START = ecodes.BTN_START if HAS_EVDEV else 315


# ─── Axis → Joint Mapping ────────────────────────────────────────────────────
#
# motor_id → (GamepadState field, sign).  Sign flips so that pushing the stick
# away from the operator drives the joint "forward".  Retune by editing this
# table — nothing else reads the stick fields directly.

JOINT_AXIS: dict[int, tuple[str, float]] = {
    1: ("left_x", -1.0),    # base yaw
    2: ("left_y", -1.0),    # shoulder pitch
    3: ("right_y", -1.0),   # elbow pitch
    4: ("right_x", -1.0),   # wrist yaw
}


def get_gamepad_velocity(gamepad: GamepadState, motor_id: int, speed: float) -> float:
    """Commanded velocity (rev/s) for a joint from the current stick state."""
    max_velocity = GAMEPAD_MAX_VELOCITY.get(motor_id, 1.0) * speed

    axis = JOINT_AXIS.get(motor_id)
    if axis is not None:
        field, sign = axis
        return sign * getattr(gamepad, field) * max_velocity

    if motor_id == 5:
        # Analog triggers are unipolar; their difference gives a signed axis.
        return (gamepad.right_trigger - gamepad.left_trigger) * max_velocity

    if motor_id == 6:
        # Digital bumpers — fixed fraction of max while held.
        held = (1.0 if gamepad.rb_held else 0.0) - (1.0 if gamepad.lb_held else 0.0)
        return held * GAMEPAD_BUMPER_VELOCITY_FRAC * max_velocity

    return 0.0


# ─── Normalization ───────────────────────────────────────────────────────────

def normalize_stick(value: int, center: int = 32768, span: int = 32768) -> float:
    """Raw evdev stick value → −1..+1 with the deadzone removed and rescaled."""
    norm = max(-1.0, min(1.0, (value - center) / span))
    if abs(norm) < GAMEPAD_DEADZONE:
        return 0.0
    sign = 1.0 if norm > 0 else -1.0
    return sign * (abs(norm) - GAMEPAD_DEADZONE) / (1.0 - GAMEPAD_DEADZONE)


def normalize_trigger(value: int, max_val: int = 1023) -> float:
    return max(0.0, min(1.0, value / max_val))


# ─── Device Discovery ────────────────────────────────────────────────────────

def find_xbox_controller() -> Optional["evdev.InputDevice"]:
    if not HAS_EVDEV:
        return None
    for path in evdev.list_devices():
        try:
            dev = evdev.InputDevice(path)
            if any(kw in dev.name.lower()
                   for kw in ("xbox", "x-box", "microsoft", "gamepad")):
                return dev
        except Exception:
            continue
    return None


# ─── Polling Thread ──────────────────────────────────────────────────────────

def gamepad_loop(state: SharedState):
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
                elif code == GamepadAxes.DPAD_Y and val != 0:
                    # evdev reports −1 for up, +1 for down
                    state.adjust_speed(-0.25 if val > 0 else 0.25)

            elif event.type == ecodes.EV_KEY:
                code, pressed = event.code, event.value

                # Bumpers drive J6 — track held state, not just the edge
                if code == GamepadButtons.LB:
                    state.update_gamepad(lb_held=pressed != 0)
                    continue
                if code == GamepadButtons.RB:
                    state.update_gamepad(rb_held=pressed != 0)
                    continue

                if pressed != 1:      # key-down edge only for the rest
                    continue

                if code == GamepadButtons.A:
                    print(f"[GAMEPAD] Mode → {state.toggle_mode().value}")
                elif code == GamepadButtons.B:
                    if state.is_estopped():
                        state.clear_estop()
                    else:
                        state.trigger_estop()
                elif code == GamepadButtons.X:
                    # Stop first, or this is a no-op: control.py takes the
                    # playback branch ahead of everything else, so a target
                    # zeroed here is overwritten on the next 20 ms cycle. The
                    # GUI's "Zero All" had the identical defect — see
                    # gui.py _on_slider for the report it came from.
                    state.keyframes.stop_playback()
                    for jdef in JOINT_DEFS:
                        state.set_target(jdef["motor_id"], 0.0)
                elif code == GamepadButtons.Y:
                    record_keyframe_from_state(state)

    except OSError:
        print("[GAMEPAD] Controller disconnected")
        state.update_gamepad(connected=False)
    except Exception as e:
        print(f"[GAMEPAD] Error: {e}")
        state.update_gamepad(connected=False)


def start_gamepad_thread(state: SharedState) -> threading.Thread:
    t = threading.Thread(target=gamepad_loop, args=(state,),
                         daemon=True, name="gamepad")
    t.start()
    return t
