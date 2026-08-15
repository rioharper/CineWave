"""
sim.py — software stand-in for the `moteus` package, so the whole stack can be
exercised with no CAN bus and no arm attached.

    python3 main.py --sim

install() drops a fake `moteus` module into sys.modules *before* control.py and
homing.py import it, so nothing else in the project changes: the startup
handshake, hard-stop homing, the 50 Hz control loop, the GUI, the gamepad and
keyframe playback all run against simulated joints instead of real ones.

What is simulated:
    * position/velocity integration that respects the commanded velocity_limit,
      accel_limit and maximum_torque, with a trapezoidal approach so a joint
      brakes into its target instead of sailing past it
    * a virtual hard stop on every joint with needs_homing=True, so the homing
      state machine really does seek, stall, confirm, rezero and center
    * `d rezero 0` and `conf set servopos.position_*`, which is what makes
      homing's two-stage zeroing and the firmware travel limits observable
    * gravity droop on the loaded joints while they are stopped, so the E-Stop
      and fault target re-sync in control.py has something to re-sync against

What is NOT simulated: link kinematics, self-collision, CAN timing and bus
faults, thermal limits, encoder noise, and any moteus fault other than the one
inject_fault() raises. Passing here means the *software* is sane. It says
nothing about whether the arm is safe to move.
"""

from __future__ import annotations

import math
import sys
import time
import types
from typing import Optional

from config import (
    DEFAULT_ACCEL_LIMIT,
    DEFAULT_VELOCITY_LIMIT,
    MOTOR_PEAK_TORQUE,
    joint_def,
    position_range,
)
from motion import clamp


# ─── Simulation Tuning ───────────────────────────────────────────────────────
#
# None of this claims to be the real dynamics. It is chosen so the readouts
# move plausibly and so the thresholds the software actually keys on — stall
# detection, torque saturation, fault re-sync — get exercised.

SIM_HARD_STOP_DISTANCE = 0.6   # rev from the startup pose to the virtual stop.
                               # Only sets how far the homing seek travels; the
                               # stop still lands at −hard_stop_to_center in
                               # post-homing coordinates, same as the real one.
SIM_INERTIA = 0.015            # rotor Nm per rev/s² — sets how torque reads
                               # under acceleration
SIM_FRICTION = 0.02            # rotor Nm of Coulomb friction, opposes motion
SIM_DROOP_RATE = 0.08          # rev/s a gravity-loaded joint slides when the
                               # motor is stopped or faulted

# Constant rotor-side bias standing in for gravity on the joints that carry the
# arm's weight. Not an angle-dependent model — just enough load that torque
# readouts are non-zero and an unpowered joint visibly sags.
SIM_GRAVITY_LOAD = {
    2: 0.12,   # J2 shoulder — 16% of its 0.75 Nm rotor budget
    3: 0.05,   # J3 elbow    — 16% of its 0.31 Nm rotor budget
}

_MIN_DT = 1e-4     # floor on the integration step, so dt never divides by zero
_MAX_DT = 0.1      # ceiling, so a debugger pause does not teleport a joint


# ─── moteus API surface ──────────────────────────────────────────────────────

class Register:
    """Register IDs, matching the real firmware so a stray print looks familiar."""
    MODE = 0x000
    POSITION = 0x001
    VELOCITY = 0x002
    TORQUE = 0x003


# Resolution sentinels. The simulator accepts them and ignores them — every
# value it reports is a Python float.
IGNORE, INT8, INT16, INT32, F32 = range(5)

# moteus mode register values the software keys on.
MODE_STOPPED = 0
MODE_FAULT = 1
MODE_POSITION = 10


class QueryResolution:
    def __init__(self):
        self.mode = INT8
        self.position = F32
        self.velocity = F32
        self.torque = F32


class Result:
    def __init__(self, motor_id: int, values: dict):
        self.id = motor_id
        self.values = values


class Transport:
    """Placeholder. The simulator has no bus; every call site passes None."""


class Fdcanusb(Transport):
    def __init__(self, *args, **kwargs):
        pass


# ─── Simulated Joint ─────────────────────────────────────────────────────────

def _sign(x: float) -> float:
    if x > 0:
        return 1.0
    if x < 0:
        return -1.0
    return 0.0


class SimJoint:
    """One simulated motor: rotor position, the encoder offset `d rezero` moves,
    a virtual hard stop, and the firmware config a Stream can write.

    `raw` is the true rotor angle in the simulator's own frame and never jumps.
    `position` is what the controller reports, i.e. raw minus the rezero offset,
    which is the only thing the rest of the software ever sees.
    """

    def __init__(self, motor_id: int):
        jdef = joint_def(motor_id)
        self.motor_id = motor_id
        self.label = jdef.get("label", f"Motor {motor_id}")

        self.raw = 0.0
        self.offset = 0.0
        self.velocity = 0.0
        self.torque = 0.0
        self.mode = MODE_STOPPED
        self.conf: dict[str, str] = {}
        self._fault_until = 0.0
        self._last_time = time.monotonic()

        self.gravity = SIM_GRAVITY_LOAD.get(motor_id, 0.0)
        # Where an unpowered joint stops sagging. Its own configured travel is
        # the honest bound — past that the real arm is on its end stop anyway.
        self.floor = position_range(jdef)[0] if jdef else None

        # A virtual hard stop, only where JOINT_DEFS says one exists. The sign
        # of homing_velocity is the direction the seek travels to find it.
        self.hard_stop: Optional[float] = None
        self.stop_direction = 0.0
        if jdef.get("needs_homing"):
            self.stop_direction = _sign(jdef.get("homing_velocity", -0.5)) or -1.0
            self.hard_stop = self.stop_direction * SIM_HARD_STOP_DISTANCE

    # ── Reported state ───────────────────────────────────────────────────

    @property
    def position(self) -> float:
        return self.raw - self.offset

    def values(self) -> dict:
        return {
            Register.MODE: self.mode,
            Register.POSITION: self.position,
            Register.VELOCITY: self.velocity,
            Register.TORQUE: self.torque,
        }

    # ── Clock ────────────────────────────────────────────────────────────

    def _advance(self) -> float:
        now = time.monotonic()
        dt = now - self._last_time
        self._last_time = now
        return clamp(dt, _MIN_DT, _MAX_DT)

    def _faulted(self) -> bool:
        if self._fault_until and time.monotonic() < self._fault_until:
            self.mode = MODE_FAULT
            return True
        self._fault_until = 0.0
        return False

    # ── Commands ─────────────────────────────────────────────────────────

    def drive(self, position, velocity, velocity_limit, accel_limit,
              maximum_torque):
        """One step of set_position(). position=None/NaN means velocity mode,
        which is how homing.py seeks the hard stop."""
        dt = self._advance()
        max_torque = (maximum_torque if maximum_torque is not None
                      else MOTOR_PEAK_TORQUE)

        if self._faulted():
            self._coast(dt)
            return

        self.mode = MODE_POSITION
        v_limit = (velocity_limit if velocity_limit is not None
                   else DEFAULT_VELOCITY_LIMIT)
        a_limit = accel_limit if accel_limit is not None else DEFAULT_ACCEL_LIMIT

        # Whatever torque is not spent holding the load is available to
        # accelerate with, so a joint asked for more than its budget simply
        # moves slower rather than tracking perfectly.
        load = self.gravity + SIM_FRICTION * _sign(self.velocity)
        a_max = min(a_limit, max(0.0, max_torque - abs(load)) / SIM_INERTIA)

        if position is None or math.isnan(position):
            desired_v = clamp(velocity or 0.0, -v_limit, v_limit)
        else:
            error = self._apply_firmware_limits(position) - self.position
            # Trapezoidal approach: never carry more speed than can be braked
            # off in the distance remaining, or the joint sails past its target
            # and oscillates forever without ever satisfying homing's
            # centering_tolerance.
            v_brake = math.sqrt(2.0 * a_max * abs(error)) if a_max > 0 else 0.0
            desired_v = _sign(error) * min(v_limit, v_brake, abs(error) / dt)

        accel = clamp((desired_v - self.velocity) / dt, -a_max, a_max)
        self.velocity += accel * dt
        self.raw += self.velocity * dt
        self.torque = clamp(SIM_INERTIA * accel + load, -max_torque, max_torque)

        self._apply_hard_stop(desired_v, max_torque)

    def stop(self):
        """set_stop(): torque off, faults cleared — same as the firmware."""
        dt = self._advance()
        self._fault_until = 0.0
        self.mode = MODE_STOPPED
        self._coast(dt)

    def poll(self):
        """query() with no command: let the clock run, hold the pose."""
        self._advance()

    def console(self, text: str):
        """Handle the diagnostic-console commands control.py and homing.py send."""
        parts = text.strip().split()
        if not parts:
            return
        if parts[:2] == ["d", "rezero"]:
            value = float(parts[2]) if len(parts) > 2 else 0.0
            # "the position I am at now reads as `value`"
            self.offset = self.raw - value
            self.velocity = 0.0
        elif parts[:2] == ["d", "stop"]:
            self.stop()
        elif parts[:2] == ["conf", "set"] and len(parts) >= 4:
            self.conf[parts[2]] = parts[3]

    # ── Internals ────────────────────────────────────────────────────────

    def _coast(self, dt: float):
        """Unpowered: no torque, and gravity pulls the loaded joints down."""
        self.velocity = 0.0
        self.torque = 0.0
        if not self.gravity:
            return
        self.raw -= SIM_DROOP_RATE * _sign(self.gravity) * dt
        if self.floor is not None and self.position < self.floor:
            self.raw = self.floor + self.offset
        self._clamp_to_stop()

    def _apply_hard_stop(self, desired_v: float, max_torque: float):
        if self.hard_stop is None or not self._past_stop():
            return
        self.raw = self.hard_stop
        self.velocity = 0.0
        # Stalled against the stop: full torque budget, going nowhere. This is
        # exactly the signature homing.py watches for (|vel| under
        # stall_velocity_threshold, |torque| over stall_torque_threshold).
        self.torque = max_torque * (_sign(desired_v) or self.stop_direction)

    def _clamp_to_stop(self):
        if self.hard_stop is not None and self._past_stop():
            self.raw = self.hard_stop
            self.velocity = 0.0

    def _past_stop(self) -> bool:
        if self.stop_direction < 0:
            return self.raw <= self.hard_stop
        return self.raw >= self.hard_stop

    def _apply_firmware_limits(self, target: float) -> float:
        low = self._conf_limit("servopos.position_min")
        high = self._conf_limit("servopos.position_max")
        if low is not None:
            target = max(low, target)
        if high is not None:
            target = min(high, target)
        return target

    def _conf_limit(self, key: str) -> Optional[float]:
        """A firmware travel limit, or None for unset / NaN (= no limit)."""
        raw = self.conf.get(key)
        if raw is None:
            return None
        try:
            value = float(raw)
        except ValueError:
            return None
        return None if math.isnan(value) else value


# ─── Joint Registry ──────────────────────────────────────────────────────────
#
# Keyed by CAN ID, because control.py and homing.py each build their own
# Controller for the same motor and both have to drive the same simulated joint.

_JOINTS: dict[int, SimJoint] = {}


def joint(motor_id: int) -> SimJoint:
    if motor_id not in _JOINTS:
        _JOINTS[motor_id] = SimJoint(motor_id)
    return _JOINTS[motor_id]


def joints() -> dict[int, SimJoint]:
    return dict(_JOINTS)


def reset():
    """Forget every simulated joint. For tests that want a fresh arm."""
    _JOINTS.clear()


def inject_fault(motor_id: int, duration: float = 2.0):
    """Fault a joint for `duration` seconds — mode=1, no torque, gravity wins.

    Exercises the fault-recovery branch in control.py, which re-syncs the GUI
    target to wherever the joint actually ended up. A set_stop() clears it
    early, same as the firmware.
    """
    joint(motor_id)._fault_until = time.monotonic() + duration
    joint(motor_id).mode = MODE_FAULT


# ─── Fake Controller / Stream ────────────────────────────────────────────────

class Controller:
    def __init__(self, id=1, query_resolution=None, transport=None, **kwargs):
        self.id = id
        self._joint = joint(id)

    async def set_stop(self, *args, query=False, **kwargs):
        self._joint.stop()
        return self._result() if query else None

    async def set_position(self, *args, position=None, velocity=None,
                           velocity_limit=None, accel_limit=None,
                           maximum_torque=None, query=False, **kwargs):
        self._joint.drive(position, velocity, velocity_limit,
                          accel_limit, maximum_torque)
        return self._result() if query else None

    async def query(self, *args, **kwargs):
        self._joint.poll()
        return self._result()

    async def set_rezero(self, *args, rezero=0.0, query=False, **kwargs):
        self._joint.console(f"d rezero {rezero}")
        return self._result() if query else None

    def _result(self) -> Result:
        return Result(self.id, self._joint.values())


class Stream:
    """Stand-in for the moteus diagnostic console."""

    def __init__(self, controller: Controller, *args, **kwargs):
        self._joint = controller._joint

    async def command(self, data, **kwargs):
        text = (data.decode() if isinstance(data, (bytes, bytearray))
                else str(data))
        self._joint.console(text)
        return b"OK"

    async def write_message(self, data, **kwargs):
        return await self.command(data, **kwargs)

    async def read_data(self, *args, **kwargs):
        return None

    def close(self):
        pass


# ─── Installation ────────────────────────────────────────────────────────────

_EXPORTS = (
    "Controller", "Stream", "QueryResolution", "Register", "Result",
    "Transport", "Fdcanusb",
    "IGNORE", "INT8", "INT16", "INT32", "F32",
)


def install():
    """Replace the `moteus` package with this simulator.

    Must run before control.py or homing.py are imported: they bind the name
    `moteus` at import time, so a later swap would not reach them.
    """
    already = sys.modules.get("moteus")
    if already is not None and not getattr(already, "_CINEWAVE_SIM", False):
        raise RuntimeError(
            "the real moteus package is already imported — call "
            "sim.install() before anything imports moteus")

    for name in ("control", "homing"):
        if name in sys.modules:
            raise RuntimeError(
                f"{name} is already imported and has bound the real moteus — "
                f"call sim.install() first")

    fake = types.ModuleType("moteus")
    fake.__doc__ = "CineWave simulator standing in for moteus (see src/sim.py)."
    fake._CINEWAVE_SIM = True
    for name in _EXPORTS:
        setattr(fake, name, globals()[name])
    sys.modules["moteus"] = fake
    return fake


def is_active() -> bool:
    """True once install() has swapped the simulator in for moteus."""
    return getattr(sys.modules.get("moteus"), "_CINEWAVE_SIM", False)
