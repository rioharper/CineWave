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
    * open-loop torque (kp_scale=0, kd_scale=0, feedforward_torque=X) against a
      static friction band, which is the mode every diagnostic in tune.py
      establishes direction and breakaway in — without it those probes read as
      a seized joint here, and the one thing they must not do on the arm
      (walk it into its own structure) could not be rehearsed off the arm
    * a virtual hard stop on every joint with needs_homing=True, so the homing
      state machine really does seek, stall, confirm, rezero and center
    * a mechanical end of travel on every joint, whether it homes or not, so a
      joint asked for a pose it cannot reach stalls with the torque up instead
      of gliding there — which is the signature travel.py's survey reads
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

import calibration
from config import (
    DEFAULT_ACCEL_LIMIT,
    DEFAULT_JOINT_TORQUE,
    DEFAULT_VELOCITY_LIMIT,
    joint_def,
    joint_torque_limit,
    position_range,
)
from motion import clamp


# ─── Simulation Tuning ───────────────────────────────────────────────────────
#
# None of this claims to be the real dynamics. It is chosen so the readouts
# move plausibly and so the thresholds the software actually keys on — stall
# detection, torque saturation, fault re-sync — get exercised.

# These are all ROTOR-referenced, and _JointSim converts each one into the
# joint frame in __init__ using that joint's gear_ratio.  Keeping them at the
# rotor is what makes them comparable across axes — the same physical motor
# and the same physical friction, whatever is bolted to the output.  Note the
# conversions are not all the same power of N: torques scale by N, distances
# and speeds by 1/N, and inertia by N^2, because it is reflected through the
# reduction twice (torque up, acceleration down).
SIM_HARD_STOP_DISTANCE = 0.6   # rotor rev from the startup pose to the stop.
                               # Only sets how far the homing seek travels; the
                               # stop still lands at −hard_stop_to_center in
                               # post-homing coordinates, same as the real one.
SIM_TRAVEL = 12.0              # rotor rev each way from the startup pose before
                               # the joint runs out of machine. Every joint has
                               # one of these — a homing joint's modelled hard
                               # stop just replaces it on the side the seek
                               # travels. Through 80:1 it is 54° of joint, which
                               # is far wider than J1-J3's declared limits (so
                               # nothing that drives to a configured limit
                               # notices it) and narrow enough that travel.py's
                               # survey finds it inside the default excursion
                               # cap. It is a made-up number: the point is that
                               # travel ENDS somewhere, not where.
SIM_INERTIA = 0.015            # rotor Nm per rev/s² — sets how torque reads
                               # under acceleration
SIM_FRICTION = 0.02            # rotor Nm of Coulomb friction, opposes motion.
                               # Doubles as the static band an open-loop probe
                               # has to clear before anything moves, so
                               # `tune.py check` finds a breakaway here at
                               # roughly this value. It is well under a real
                               # HD-25 II's 0.26-0.32 Nm, which puts the
                               # simulated joint in the cogging-dominated
                               # regime of motor-commissioning.md §5 — the
                               # absolute-spread branch rather than the ratio
                               # one. That is a property of this number, not a
                               # claim about any drive.
SIM_REST_VELOCITY = 1e-6       # rev/s under which the joint counts as stopped
                               # for the static-friction test. The model brakes
                               # to exactly zero, so this only has to be small.
SIM_DROOP_RATE = 0.08          # rev/s a gravity-loaded joint slides when the
                               # motor is stopped or faulted
SIM_KT = 0.06                  # Nm per amp at the rotor, roughly an mj5208 —
                               # only used to turn a simulated torque back into
                               # a plausible q-current for the diagnostics

# Constant rotor-side bias standing in for gravity on the joints that carry the
# arm's weight. Not an angle-dependent model — just enough load that torque
# readouts are non-zero and an unpowered joint visibly sags.
SIM_GRAVITY_LOAD = {
    2: 0.12,   # J2 shoulder — 16% of its 0.75 Nm rotor budget
    3: 0.05,   # J3 elbow    — 16% of its 0.31 Nm rotor budget
}

# Rotor-frame position gains, reported through the N² scaling of §3 so a
# simulated controller answers with the sort of numbers a commissioned one
# carries — J1/J2 at 80:1 come back near the kp 25600 / kd 320 that J2 actually
# tuned to. Nothing in the model reads them: they exist so the stages of
# tune.py that refuse to run against kp 0 can be rehearsed.
SIM_PID_DEFAULTS = {
    "servo.pid_position.kp": 4.0,
    "servo.pid_position.kd": 0.05,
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
    Q_CURRENT = 0x004
    VOLTAGE = 0x00d
    TEMPERATURE = 0x00e
    FAULT = 0x00f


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

        # Everything the model works in is JOINT units, matching what a
        # commissioned controller reports, so convert the rotor-referenced
        # constants once here rather than at every use.
        ratio = jdef.get("gear_ratio", 1.0) if jdef else 1.0
        self._ratio = 1.0 / ratio                 # what conf_get reports as
                                                  # rotor_to_output_ratio
        self.inertia = SIM_INERTIA * ratio ** 2   # reflected: N for torque, N again
                                                  # for the accel it answers to
        self.friction = SIM_FRICTION * ratio
        self.gravity = SIM_GRAVITY_LOAD.get(motor_id, 0.0) * ratio
        self.droop_rate = SIM_DROOP_RATE / ratio
        # Fallback ceiling when a caller passes maximum_torque=None. The joint's
        # own budget, not the motor's peak — through 80:1 those differ by 80x.
        self.torque_ceiling = (joint_torque_limit(jdef) if jdef
                               else DEFAULT_JOINT_TORQUE)

        # Where an unpowered joint stops sagging. Its own configured travel is
        # the honest bound — past that the real arm is on its end stop anyway.
        self.floor = position_range(jdef)[0] if jdef else None

        # Where the joint runs out of machine, in the raw frame. Every joint
        # gets a pair, because every real joint has one — J1-J3's is structure
        # and cable rather than a stop you can home into, but the arm stops
        # there just the same, and that is what travel.py's survey walks up to.
        reach = SIM_TRAVEL / ratio
        self.stop_low = -reach
        self.stop_high = reach

        # A virtual hard stop, only where JOINT_DEFS says one exists. The sign
        # of homing_velocity is the direction the seek travels to find it, and
        # it sits much closer than `reach`, so it replaces that bound.
        self.hard_stop: Optional[float] = None
        self.stop_direction = 0.0
        if jdef.get("needs_homing"):
            self.stop_direction = _sign(jdef.get("homing_velocity", -0.5)) or -1.0
            self.hard_stop = (self.stop_direction
                              * SIM_HARD_STOP_DISTANCE / ratio)
            if self.stop_direction < 0:
                self.stop_low = self.hard_stop
            else:
                self.stop_high = self.hard_stop

    # ── Reported state ───────────────────────────────────────────────────

    @property
    def position(self) -> float:
        return self.raw - self.offset

    def values(self) -> dict:
        # Bus voltage, temperature and the fault code are constants standing in
        # for a healthy controller. They exist because the diagnostics in
        # tune.py and travel.py abort on them, and a guard that cannot read its
        # own abort condition is not being exercised at all.
        return {
            Register.MODE: self.mode,
            Register.POSITION: self.position,
            Register.VELOCITY: self.velocity,
            Register.TORQUE: self.torque,
            # torque / Kt, back at the rotor where the current actually flows.
            Register.Q_CURRENT: abs(self.torque) * self._ratio / SIM_KT,
            Register.VOLTAGE: 24.0,
            Register.TEMPERATURE: 30.0,
            Register.FAULT: 32 if self.mode == MODE_FAULT else 0,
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
              maximum_torque, feedforward_torque=None,
              kp_scale=None, kd_scale=None):
        """One step of set_position(). position=None/NaN means velocity mode,
        which is how homing.py seeks the hard stop.

        kp_scale=0 with kd_scale=0 removes the loop entirely and hands control
        to feedforward_torque, which is the mode tune.py does all of its
        plant identification in — see _torque_drive.
        """
        dt = self._advance()
        max_torque = (maximum_torque if maximum_torque is not None
                      else self.torque_ceiling)

        if self._faulted():
            self._coast(dt)
            return

        # Both scales at zero is the firmware's own way of saying "no
        # feedback", so key off that rather than off position being NaN:
        # homing.py sends NaN with the loop still closed, and it must keep
        # getting velocity mode.
        if kp_scale == 0 and kd_scale == 0:
            self._torque_drive(dt, feedforward_torque or 0.0, max_torque)
            return

        self.mode = MODE_POSITION
        v_limit = (velocity_limit if velocity_limit is not None
                   else DEFAULT_VELOCITY_LIMIT)
        a_limit = accel_limit if accel_limit is not None else DEFAULT_ACCEL_LIMIT

        # Whatever torque is not spent holding the load is available to
        # accelerate with, so a joint asked for more than its budget simply
        # moves slower rather than tracking perfectly.
        load = self.gravity + self.friction * _sign(self.velocity)
        a_max = min(a_limit, max(0.0, max_torque - abs(load)) / self.inertia)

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
        self.torque = clamp(self.inertia * accel + load, -max_torque, max_torque)

        self._apply_hard_stop(desired_v, max_torque)

    def _torque_drive(self, dt: float, feedforward: float, max_torque: float):
        """Open loop: a commanded torque, and whatever the plant does with it.

        The model is the one the breakaway probe assumes — a static band that
        has to be cleared before anything moves at all, and the same friction
        opposing motion once it is:

            at rest   |applied - gravity| <= friction  ->  nothing moves
            moving    friction opposes the velocity, net torque accelerates

        That band is what makes a torque ramp find a repeatable breakaway
        value, which is the whole measurement `tune.py check` exists to take.
        Without it a linear plant moves under any torque at all and the ramp
        reports its first increment, which looks like a joint with no friction
        rather than like a joint that has not been modelled.

        Gravity is signed and is NOT scaled by the applied torque, so a probe
        that pushes uphill on J2 or J3 has to clear friction plus the load and
        one that pushes downhill has to clear less. Real joints behave that
        way, and it is why direction checks are read as a pair.
        """
        applied = clamp(feedforward, -max_torque, max_torque)
        self.mode = MODE_POSITION
        net = applied - self.gravity

        if abs(self.velocity) <= SIM_REST_VELOCITY:
            if abs(net) <= self.friction:
                # Held by stiction. Torque is real and current is flowing —
                # which is exactly the reading that separates "binding" from
                # "no torque reaching the motor" in §7's table.
                self.velocity = 0.0
                self.torque = applied
                self._apply_hard_stop(0.0, max_torque)
                return
            net -= _sign(net) * self.friction
        else:
            net -= _sign(self.velocity) * self.friction

        self.velocity += (net / self.inertia) * dt
        self.raw += self.velocity * dt
        self.torque = applied
        self._apply_hard_stop(_sign(self.velocity), max_torque)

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
        """Handle the diagnostic-console commands control.py and homing.py send.

        Returns a response string for the reads, or None for the writes, which
        is what lets Stream.command() mimic the firmware's asymmetry: `conf set`
        and the `d` commands answer `OK`, `conf get` answers a bare value with
        no `OK` at all (docs/motor-commissioning.md §6).
        """
        parts = text.strip().split()
        if not parts:
            return None
        if parts[:2] == ["d", "rezero"]:
            value = float(parts[2]) if len(parts) > 2 else 0.0
            # "the position I am at now reads as `value`" — but only to the
            # nearest point the controller can represent.
            #
            # The rotor encoder is absolute within ONE ROTOR TURN and there is
            # nothing on the output side, so the reported position is only
            # knowable modulo that, and the rezero offset can only move in
            # whole turns. `d rezero 0` therefore lands up to half a turn from
            # zero — 2.25 deg at 80:1 — and it is repeatable, because the
            # lattice's phase is set by the physical rotor angle.
            #
            # Modelled here because the exact version of this made every travel
            # and zero test pass against a device that cannot do what they
            # assumed: travel.py's "rezero did not take" check would have
            # refused every geared joint on the arm (Finding 20). A simulator
            # that cannot refuse the way the firmware refuses is not exercising
            # the code that handles refusal.
            turn = abs(self._ratio) or 1.0
            self.offset = round((self.raw - value) / turn) * turn
            self.velocity = 0.0
        elif parts[:2] == ["d", "stop"]:
            self.stop()
        elif parts[:2] == ["conf", "set"] and len(parts) >= 4:
            self.conf[parts[2]] = parts[3]
        elif parts[:2] == ["conf", "get"] and len(parts) >= 3:
            return self.conf_get(parts[2])
        return None

    def conf_get(self, key: str) -> str:
        """Read back firmware config, defaulting to a COMMISSIONED controller.

        The simulator stands in for hardware that has been through
        docs/motor-commissioning.md, so `rotor_to_output_ratio` reports 1/N
        rather than the firmware default of 1.0. Without that, control.py's
        gear-ratio preflight would correctly refuse to run against the sim —
        which is the right answer for an uncommissioned axis and the wrong one
        for a simulated arm that is meant to be ready.

        servopos gets the same treatment for the same reason: a simulated arm
        stands in for one an operator has already zeroed on its witness mark
        (docs/motor-commissioning.md §9), so a surveyed joint reports the
        surveyed limits and control.py's travel preflight passes. `conf set`
        them to NaN to exercise the not-zeroed-since-power-up branch.

        The position gains are there for the same reason again: they are the
        N²-scaled ones a commissioned joint carries, so `tune.py ki` — which
        refuses to run against kp 0, because ki/kp is the quantity that ports
        between joints and is undefined there — can be rehearsed. The model
        does not USE them; it tracks its target trapezoidally whatever the
        gains say. So a sweep here exercises the procedure, the excursion cap
        and the bookkeeping, and says nothing whatever about which gain is
        better. Do not read a simulated sweep as tuning.

        An unknown key answers "0" the way the firmware would for an integer
        setting — but servopos is not one of those, and answering 0 there would
        read as a joint clamped to a single point rather than an unset limit.
        """
        if key in self.conf:
            return self.conf[key]
        if key == "motor_position.rotor_to_output_ratio":
            return f"{self._ratio:.6f}"
        if key in SIM_PID_DEFAULTS:
            reduction = 1.0 / self._ratio
            return f"{SIM_PID_DEFAULTS[key] * reduction ** 2:.6f}"
        if key in ("servopos.position_min", "servopos.position_max"):
            entry = calibration.for_motor(self.motor_id)
            if entry is None:
                return "nan"
            # The frame the controller reports in, not the mark's — zeroing
            # snaps to a one-rotor-turn lattice and cannot put the mark at 0
            # (Finding 20). A simulated controller answers with what a real one
            # would be carrying after `travel.py zero`.
            low, high = entry.controller_limits()
            return f"{low if key.endswith('min') else high}"
        return "0"

    # ── Internals ────────────────────────────────────────────────────────

    def _coast(self, dt: float):
        """Unpowered: no torque, and gravity pulls the loaded joints down."""
        self.velocity = 0.0
        self.torque = 0.0
        if not self.gravity:
            return
        self.raw -= self.droop_rate * _sign(self.gravity) * dt
        if self.floor is not None and self.position < self.floor:
            self.raw = self.floor + self.offset
        self._clamp_to_stop()

    def _apply_hard_stop(self, desired_v: float, max_torque: float):
        if not self._past_stop():
            return
        into = self._clamp_to_stop()
        # Stalled against the stop: full torque budget, going nowhere. This is
        # exactly the signature homing.py watches for (|vel| under
        # stall_velocity_threshold, |torque| over stall_torque_threshold) and
        # the one travel.py reads as a possible end of travel.
        self.torque = max_torque * (_sign(desired_v) or into)

    def _clamp_to_stop(self) -> float:
        """Pin the joint at whichever bound it has passed. Returns its sign."""
        if self.raw <= self.stop_low:
            self.raw = self.stop_low
            self.velocity = 0.0
            return -1.0
        if self.raw >= self.stop_high:
            self.raw = self.stop_high
            self.velocity = 0.0
            return 1.0
        return 0.0

    def _past_stop(self) -> bool:
        return self.raw <= self.stop_low or self.raw >= self.stop_high

    def _apply_firmware_limits(self, target: float) -> float:
        low = self._conf_limit("servopos.position_min")
        high = self._conf_limit("servopos.position_max")
        if low is not None:
            target = max(low, target)
        if high is not None:
            target = min(high, target)
        return target

    def _conf_limit(self, key: str) -> Optional[float]:
        """A firmware travel limit, or None for unset / NaN (= no limit).

        Read through conf_get() rather than out of `self.conf`, so the limit
        this enforces is the one it reports. A surveyed joint reports the
        surveyed travel whether or not anything has `conf set` it this session
        — a controller carrying it in RAM clamps to it, and so does this.
        """
        try:
            value = float(self.conf_get(key))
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
                           maximum_torque=None, feedforward_torque=None,
                           kp_scale=None, kd_scale=None,
                           query=False, **kwargs):
        self._joint.drive(position, velocity, velocity_limit,
                          accel_limit, maximum_torque,
                          feedforward_torque=feedforward_torque,
                          kp_scale=kp_scale, kd_scale=kd_scale)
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
        response = self._joint.console(text)
        # `conf get` returns the bare value; everything else returns OK. Callers
        # pass allow_any_response=True for the former precisely because the real
        # firmware never terminates it with OK.
        return b"OK" if response is None else response.encode()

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
