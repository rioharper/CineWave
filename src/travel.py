#!/usr/bin/env python3
"""
travel.py — find a joint's travel, and re-find its zero every time you power up.

    python3 src/travel.py --id 1 survey    ONCE per joint: measure the travel
    python3 src/travel.py --id 1 zero      EVERY power cycle: re-establish zero
    python3 src/travel.py show             what is on file, vs config.py
    python3 src/travel.py --sim --id 1 survey    ... against sim.py, nothing moves

WHAT THIS IS FOR
    J4-J6 home themselves: drive gently into a hard stop, watch the stall, and
    the machine has told you where it is.  homing.py does that.

    J1-J3 have no hard stop.  Nothing on the arm answers either of the two
    questions the control loop needs answered before it may command a position:

        where is the joint right now?     the encoder is rotor-side, and 80:1
                                          means one rotor turn is 4.5 deg of
                                          joint, so a power cycle loses the
                                          joint angle outright
        how far may it go?                config.py's numbers for these three
                                          are placeholders converted from an
                                          older unit convention, never checked
                                          against the machine

    An operator has to answer both, and this is the tool they answer them with.
    `survey` walks the joint to each end of its real travel under a torque
    ceiling and records where those ends are.  `zero` re-establishes the frame
    those ends were measured in, by parking the arm on a physical mark.

THE MARK IS THE WHOLE MECHANISM
    A survey is measured from a pose.  If that pose cannot be found again, the
    numbers describe nothing.  So `survey` will not write a calibration until
    you have described the physical feature you took zero from — a scribed
    line, a face that goes flush, a bolt head that lines up — and `zero` shows
    that description back to you before asking you to park on it.

    Zero is therefore only as repeatable as the mark.  Make it a good one: a
    line you can straddle to a tenth of a millimetre on a 1 m arm is about
    0.006 deg at the joint, comfortably under the 6 arcmin budget, while "about
    where it was last time" is worth nothing at all.

NOTHING HERE IS AUTOMATIC, DELIBERATELY
    The joint moves only while you are pressing a key, one step at a time, at
    the joint's own configured velocity and accel limits, under its torque
    ceiling, inside a total excursion cap.  There is no seek, no probe and no
    "find the limit yourself" mode, because on a joint with no hard stop the
    thing a seek would find is the arm's own structure.

WHAT IT WRITES
    cal/joint-travel.json   read by config.position_range(), so the whole stack
                            picks the surveyed travel up at once
    servopos.position_min/max in RAM   a second, firmware-level guard, and the
                            evidence control.py uses to tell whether this axis
                            has been zeroed since it was last powered up.  RAM
                            only — see §9 of docs/motor-commissioning.md, and
                            do not `conf write` it.
    a JOINT_DEFS block on stdout, to paste into config.py so the reviewable
                            record catches up with the machine (cal/ is
                            gitignored; config.py is what gets read six months
                            from now)
"""

from __future__ import annotations

import argparse
import asyncio
import datetime
import math
import select
import sys
import termios
import time
import tty
from typing import Optional

# The simulator has to be in sys.modules before `import moteus` binds the name,
# exactly as main.py describes.  This module is a script first, so it reads the
# flag off argv rather than requiring a separate entry point; when it is
# imported by tests_sim.py the simulator is already installed and this is a
# no-op.
if "--sim" in sys.argv:
    import sim
    sim.install()

import moteus

import calibration
import config
from dataclasses import replace
from calibration import JointTravel
from config import joint_def, joint_torque_limit
# Imported rather than restated: the bus and thermal abort thresholds are
# properties of the supply and the motor, not of a particular tool, and
# `conf get` answering without a trailing OK is a firmware gotcha that should
# have exactly one implementation (docs/motor-commissioning.md §6).
from tune import MODE_FAULT, TEMP_ABORT, VBUS_ABORT, _read_conf as read_conf

R = moteus.Register

# ─── Jog tuning ──────────────────────────────────────────────────────────────

LOOP_PERIOD = 1.0 / config.CONTROL_RATE_HZ   # same 50 Hz the arm is driven at

# One keypress of travel, in JOINT rev.  0.001 rev is 0.36 deg — fine enough to
# creep up on a limit, coarse enough that terminal key-repeat gives a usable
# jog speed when you hold the key down.  [ and ] halve and double it.
DEFAULT_STEP = 0.001
STEP_MIN = 1e-5      # 0.0036 deg — below this a keypress is inside the drive's
                     # own kinematic error and you are pretending to a precision
                     # the joint does not have
STEP_MAX = 0.05      # 18 deg per keypress

# How far the commanded target may run ahead of where the joint actually is.
# Key auto-repeat fires far faster than a 0.025 rev/s shoulder can follow, so
# without this the target sprints away and the joint spends the rest of the
# session chasing it — and, worse, a mark taken while that gap is open records
# a pose the joint never reached.
# 0.4 s was fine until J1 had to be slowed to 0.025 rev/s for its drag: the
# clamp is LEAD_SECONDS x velocity_limit, so that gave a 3.6 deg lead, under
# three jog steps, and holding a key stuttered against "let the joint catch up"
# rather than jogging. The first response was to raise the joint's speed, which
# fixed the stutter and put the joint above its own design torque in drag.
#
# The clamp is what should have moved. What it exists to prevent is a mark
# taken while the target is sprinting ahead of the joint, and 1.5 s of travel
# still bounds that to something an operator can see on the readout.
LEAD_SECONDS = 1.5
LEAD_STEPS = 4       # ...but never tighter than a few steps, or fine jogging
                     # on a slow joint refuses its own keypresses

# Total travel allowed from the pose the session started in, in JOINT rev.
# The survey does not know the joint's range yet — that is what it is for — so
# this is the backstop against a stuck key on a joint whose end of travel is
# the arm's own structure.  90 deg is generous for a first look; raise it
# deliberately with --excursion once you know the joint.
DEFAULT_EXCURSION = 0.25

# Held back from each measured end when the measurement becomes a limit.
# 0.005 rev is 1.8 deg at the joint.  What is being held back is the difference
# between "the joint stopped here" and "it is safe to park here indefinitely":
# a servo commanded to a hard interference holds torque against it forever.
DEFAULT_MARGIN = 0.005

# The joint is judged to have stopped following when it has fallen this far
# behind a target that is still moving, for this long, with the torque up.
STALL_DWELL = 0.4
STALL_VELOCITY_FRACTION = 0.05    # of the joint's own velocity_limit
STALL_TORQUE_FRACTION = 0.80      # of the commanded ceiling

# What a confirmed stall costs, and why the tool now backs off on its own.
#
# A survey spends most of its time doing the one thing that heats these joints:
# pushing into an end of travel.  The target sits ahead of a joint that cannot
# follow, kp x error saturates, and the servo holds `max_torque` for as long as
# the operator keeps pressing.  On J1 that is 21.8 A through 0.0539 ohm — about
# 26 W into the windings, continuously, with the joint stationary.  Measured
# 2026-08-15: the board went from 26 C to over 55 C during a single survey, and
# `servo.temperature_margin` starts derating torque at 50 C, so the joint gets
# STICKIER the longer you lean on it and the natural response is to lean harder.
#
# `mark()` has always dropped the target onto the joint, but that only helps
# once you have decided this IS the end.  The heat is spent before that, while
# you are finding out.  So a confirmed stall now relieves itself, and refuses to
# be pushed the same way again for a moment — turning a continuous lean into a
# bounded pulse.  The operator keeps the decision; they just stop paying for it
# in watts while they make it.
STALL_RELIEF_COOLDOWN = 1.2       # s of refusal in the stalled direction

# Marking zero and then finishing in the same place is the normal path, so the
# survey takes the opportunity to zero the joint there and then.  This is how
# close "the same place" has to be.
AT_MARK_TOLERANCE = 0.0005        # 0.18 deg


def _deg(rev: float) -> float:
    return rev * 360.0


class JogAborted(RuntimeError):
    """The operator quit without completing the sequence."""


# ─── The jog session ─────────────────────────────────────────────────────────

class JogSession:
    """A joint under manual, bounded, one-step-at-a-time position control.

    Split from the terminal front-end below so the whole of the interesting
    behaviour — the excursion cap, the lead clamp, stall detection, where a
    mark lands — is reachable without a tty, and is therefore tested against
    the simulator in tests_sim.py rather than only against the arm.

    Everything is in JOINT rev.  The session's own frame starts at zero: open()
    rezeros the controller at whatever pose the joint is standing in, so every
    number the operator sees is "how far I have moved from where I started",
    which is the only frame that means anything before a zero exists.
    """

    def __init__(self, controller, stream, jdef: dict, *,
                 step: float = DEFAULT_STEP,
                 excursion: float = DEFAULT_EXCURSION,
                 max_torque: Optional[float] = None,
                 velocity_limit: Optional[float] = None,
                 accel_limit: Optional[float] = None):
        self.controller = controller
        self.stream = stream
        self.jdef = jdef
        self.label = jdef.get("label", f"Motor {jdef['motor_id']}")

        self.step = _clamp(step, STEP_MIN, STEP_MAX)
        self.excursion = abs(excursion)
        self.max_torque = (max_torque if max_torque is not None
                           else joint_torque_limit(jdef))
        self.velocity_limit = (velocity_limit if velocity_limit is not None
                               else jdef.get("velocity_limit",
                                             config.DEFAULT_VELOCITY_LIMIT))
        self.accel_limit = (accel_limit if accel_limit is not None
                            else jdef.get("accel_limit",
                                          config.DEFAULT_ACCEL_LIMIT))

        self.target = 0.0
        self.position = 0.0
        self.velocity = 0.0
        self.torque = 0.0
        self.marks: dict[str, float] = {}
        self.message = ""
        self.paused = False
        self.stalled = False
        self._stall_since: Optional[float] = None
        self._relief_until = 0.0
        self._relief_direction = 0
        # Has this joint gone anywhere at all? A survey where it never did is
        # a survey of the torque ceiling, not of the joint (see §4b breakaway).
        self.moved = False

    # ── Lifecycle ────────────────────────────────────────────────────────

    async def open(self) -> None:
        """Take the joint, clear the firmware limits, and start the frame at 0.

        servopos goes to NaN for the duration.  It has to: before a zero exists
        the numbers in it describe some previous frame, and a rotor parked
        outside a stale window faults 39 on the first command and reads as a
        seized drive (docs/motor-commissioning.md §7).  `zero` and `survey` both
        put real limits back before they exit.
        """
        await self.controller.set_stop()
        await asyncio.sleep(0.1)
        await self.stream.command(b"conf set servopos.position_min NaN\n")
        await asyncio.sleep(0.02)
        await self.stream.command(b"conf set servopos.position_max NaN\n")
        await asyncio.sleep(0.02)
        await self.stream.command(b"d rezero 0\n")
        await asyncio.sleep(0.05)
        await self.controller.set_stop()
        await asyncio.sleep(0.05)

        state = await self.controller.query()
        self.position = state.values[R.POSITION]
        self.target = self.position

    async def close(self) -> None:
        try:
            await self.controller.set_stop()
        except Exception:
            pass

    # ── One control cycle ────────────────────────────────────────────────

    async def tick(self) -> None:
        """Command the current target once and read the joint back.

        Paused means faulted: the loop keeps querying so the readout stays live
        and the operator can see the joint, but commands nothing until the
        fault is acknowledged.  Re-commanding a position into a fault is how a
        joint that tripped on a limit gets driven further into it.
        """
        if self.paused:
            state = await self.controller.query()
            self._ingest(state)
            return

        state = await self.controller.set_position(
            position=self.target,
            velocity=0.0,
            velocity_limit=self.velocity_limit,
            accel_limit=self.accel_limit,
            maximum_torque=self.max_torque,
            query=True)
        self._ingest(state)
        self._guard(state)
        self._track_stall()
        self._relieve_if_stalled()

    def _relieve_if_stalled(self) -> None:
        """Stop leaning on whatever the joint has run into.

        Dropping the target onto the joint takes the following error to zero,
        which takes the commanded torque with it.  Nothing moves — the joint is
        already not moving, which is what "stalled" means — so this costs the
        operator nothing except that the next push has to be deliberate.
        """
        if not self.stalled:
            return
        lean = self.target - self.position
        if lean:
            self._relief_direction = 1 if lean > 0 else -1
            self._relief_until = time.monotonic() + STALL_RELIEF_COOLDOWN
        self.halt()

    def _ingest(self, state) -> None:
        values = state.values
        self.position = values.get(R.POSITION, self.position)
        self.velocity = values.get(R.VELOCITY, 0.0)
        self.torque = values.get(R.TORQUE, 0.0)
        if abs(self.position) > 2 * self.step:
            self.moved = True

    def _guard(self, state) -> None:
        """Abort on anything that endangers the hardware; pause on a fault.

        The split is deliberate.  A controller fault is often recoverable and
        often the operator's own doing — they walked into a limit — so it stops
        the commands and waits.  Bus over-voltage from regeneration and an
        over-temperature motor are not things a keypress should be able to
        dismiss: the supply's OVP latches off well below the moteus fault level
        (§2), so tripping the tool is much cheaper than tripping the supply.
        """
        values = state.values
        voltage = values.get(R.VOLTAGE)
        temperature = values.get(R.TEMPERATURE)
        if voltage is not None and voltage > VBUS_ABORT:
            raise RuntimeError(
                f"bus {voltage:.2f} V — regeneration is about to trip the "
                f"supply. Jog slower or in shorter steps.")
        if temperature is not None and temperature > TEMP_ABORT:
            raise RuntimeError(f"controller at {temperature:.0f} C")
        if values.get(R.MODE) == MODE_FAULT:
            code = values.get(R.FAULT, 0)
            self.pause(
                f"FAULT {code}"
                + (" — the joint is outside servopos, so no torque is reaching "
                   "the motor" if code == 39 else "")
                + ".  c to clear, x to abort.")

    def _track_stall(self) -> None:
        """Has the joint stopped following a target that is still moving?

        This is what the end of travel looks like from here — the operator is
        pressing toward a limit, the target keeps advancing, and the joint does
        not.  It is advisory: the tool says "you may be at the end", the
        operator decides, because on these joints the thing being hit might
        equally be the camera on a light stand.
        """
        pushing = abs(self.target - self.position) > 2 * self.step
        slow = abs(self.velocity) < STALL_VELOCITY_FRACTION * self.velocity_limit
        loaded = abs(self.torque) > STALL_TORQUE_FRACTION * self.max_torque
        if pushing and slow and loaded:
            if self._stall_since is None:
                self._stall_since = time.monotonic()
            elif time.monotonic() - self._stall_since > STALL_DWELL:
                self.stalled = True
        else:
            self._stall_since = None
            self.stalled = False

    # ── Operator actions ─────────────────────────────────────────────────

    def nudge(self, direction: int) -> Optional[str]:
        """Move the target one step. Returns a refusal message, or None."""
        if self.paused:
            return "faulted — press c to clear first"

        # Refuse to be pushed straight back into a confirmed stall. Jogging the
        # other way is always allowed: that is how you get off a limit.
        if (direction == self._relief_direction
                and time.monotonic() < self._relief_until):
            return ("STALLED — holding here costs 26 W with the joint not "
                    "moving. Press again in a moment to creep further, or jog "
                    "the other way.")

        proposed = self.target + math.copysign(self.step, direction)

        if abs(proposed) > self.excursion:
            return (f"excursion cap: {_deg(self.excursion):.1f} deg from where "
                    f"this session started. Raise it with --excursion if the "
                    f"joint really does travel further.")

        # The target may lead the joint, but only by as far as the joint can
        # cover in LEAD_SECONDS.  Beyond that a keypress is buying nothing but
        # a following error, and any mark taken now would be a fiction.
        lead = max(LEAD_STEPS * self.step, LEAD_SECONDS * self.velocity_limit)
        if abs(proposed - self.position) > lead:
            return "let the joint catch up"

        self.target = proposed
        return None

    def set_step(self, factor: float) -> float:
        self.step = _clamp(self.step * factor, STEP_MIN, STEP_MAX)
        return self.step

    def halt(self) -> None:
        """Drop the target onto the joint. Stops motion without dropping torque."""
        self.target = self.position

    def mark(self, name: str) -> float:
        """Record where the joint physically is, and stop pushing.

        The joint's position, not the target: at an end of travel those differ
        by the whole following error, and the one that describes the machine is
        where the joint got to.  Marking also drops the target onto the joint,
        so recording a limit stops the servo leaning on it — which matters most
        on exactly the joint you have just discovered you cannot move further.
        """
        self.marks[name] = self.position
        self.halt()
        return self.position

    def clear_mark(self, name: str) -> None:
        self.marks.pop(name, None)

    def pause(self, message: str) -> None:
        self.paused = True
        self.message = message

    async def resume(self) -> None:
        """Acknowledge a fault: clear it, re-sync the target, and carry on."""
        await self.controller.set_stop()
        await asyncio.sleep(0.2)
        state = await self.controller.query()
        self._ingest(state)
        self.target = self.position
        self.paused = False
        self.message = ""

    # ── Readout ──────────────────────────────────────────────────────────

    def status(self) -> str:
        marks = " ".join(
            f"{key}={_deg(value):+.2f}" for key, value in
            sorted(self.marks.items()))
        return (f"{_deg(self.position):+8.2f} deg "
                f"({self.position:+.5f} rev)  "
                f"target {_deg(self.target):+8.2f}  "
                f"torque {self.torque:+6.2f} Nm  "
                f"step {_deg(self.step):.3f} deg"
                + (f"  [{marks}]" if marks else "")
                + ("  STALLED — end of travel?" if self.stalled else ""))


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


# ─── Terminal front-end ──────────────────────────────────────────────────────

# Which mark keys are live depends on what the command needs, so the help is
# built rather than fixed: offering `n` during a zeroing would suggest the
# session records something it does not.
MARK_KEYS = {
    "min":  ("n", "mark the NEGATIVE end of travel"),
    "max":  ("p", "mark the POSITIVE end of travel"),
    "zero": ("z", "mark ZERO — the witness mark"),
}


def _key_help(required: tuple[str, ...]) -> str:
    rows = [("a / left", "jog negative"),
            ("d / right", "jog positive"),
            ("[ / ]", "step size, half / double"),
            ("space", "stop where you are")]
    rows += [(MARK_KEYS[name][0], MARK_KEYS[name][1]) for name in required]
    rows += [("c", "clear a fault"),
             ("?", "this help"),
             ("q", "finish and write"),
             ("x", "abort, write nothing")]
    return "\n".join(f"  {key:<12}  {what}" for key, what in rows) + "\n"


class _RawKeys:
    """cbreak-mode stdin, restored on the way out however we leave.

    cbreak rather than raw so Ctrl-C still reaches the process as a signal —
    the operator's reflex when an arm does something unexpected is Ctrl-C, and
    a jog tool that swallowed it would be a bad joke.
    """

    def __init__(self):
        self.fd = sys.stdin.fileno()
        self.saved = None

    def __enter__(self):
        self.saved = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        return self

    def __exit__(self, *exc):
        if self.saved is not None:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.saved)
        return False

    def read(self) -> Optional[str]:
        """The next keypress, or None. Never blocks.

        Arrow keys arrive as a three-byte escape sequence; they are folded onto
        the same actions as the letters so the tool works the way whichever
        hand is free expects.
        """
        if not select.select([sys.stdin], [], [], 0)[0]:
            return None
        char = sys.stdin.read(1)
        if char != "\x1b":
            return char
        if not select.select([sys.stdin], [], [], 0.01)[0]:
            return "x"          # a bare Esc is an abort
        rest = sys.stdin.read(2)
        return {"[C": "d", "[D": "a", "[A": "]", "[B": "["}.get(rest, "")


async def _jog_loop(session: JogSession, required: tuple[str, ...],
                    prompt: str) -> None:
    """Run the joint under the keyboard until the operator finishes or aborts.

    `required` names the marks that must exist before q is accepted, so the
    same loop serves the survey (three marks) and the zeroing (one).
    """
    if not sys.stdin.isatty():
        raise RuntimeError(
            "jogging needs an interactive terminal — stdin is not a tty")

    help_text = _key_help(required)
    print(prompt)
    print(help_text)

    last_draw = 0.0
    with _RawKeys() as keys:
        try:
            while True:
                await session.tick()

                key = keys.read()
                if key:
                    session.message = ""
                if key in ("a", "h"):
                    session.message = session.nudge(-1) or ""
                elif key in ("d", "l"):
                    session.message = session.nudge(+1) or ""
                elif key == "[":
                    session.set_step(0.5)
                elif key == "]":
                    session.set_step(2.0)
                elif key == " ":
                    session.halt()
                elif key == "c":
                    await session.resume()
                elif key in ("n", "p", "z"):
                    name = {"n": "min", "p": "max", "z": "zero"}[key]
                    if name not in required:
                        session.message = f"{key} records nothing in this step"
                    else:
                        at = session.mark(name)
                        session.message = f"marked {name} at {_deg(at):+.2f} deg"
                elif key == "?":
                    print("\r\n" + help_text)
                elif key == "q":
                    missing = [m for m in required if m not in session.marks]
                    if missing:
                        session.message = ("still need: " + ", ".join(missing))
                    else:
                        break
                elif key == "x":
                    raise JogAborted("aborted at the keyboard")

                now = time.monotonic()
                if now - last_draw > 0.08:
                    last_draw = now
                    line = session.status()
                    if session.message:
                        line += "   " + session.message
                    # \r and pad, so the readout is one line that changes
                    # rather than a thousand lines that scroll.
                    sys.stdout.write("\r" + line.ljust(118)[:118])
                    sys.stdout.flush()

                await asyncio.sleep(LOOP_PERIOD)
        finally:
            sys.stdout.write("\r" + " " * 118 + "\r")
            sys.stdout.flush()
            session.halt()
            await session.close()


async def _ask(prompt: str) -> str:
    """Read a line with the terminal back in its normal mode.

    EOF becomes an abort rather than a traceback: by the time anything is being
    typed the joint has already been driven end to end, and the measurements
    are on screen above — losing them to a stack trace would be a poor reward
    for ten minutes of jogging.
    """
    try:
        return (await asyncio.get_event_loop().run_in_executor(
            None, input, prompt)).strip()
    except EOFError:
        raise JogAborted("end of input")


# ─── Shared preflight ────────────────────────────────────────────────────────

async def _preflight(controller, stream, jdef: dict) -> None:
    """Refuse to move a joint whose controller disagrees with config.py.

    Same check control.py runs before it energizes anything, for the same
    reason and with more force here: every number this tool writes is measured
    through the controller's frame, so a wrong rotor_to_output_ratio does not
    produce a wrong reading that somebody notices — it produces a calibration
    file that is wrong by a factor of N and looks perfectly reasonable.

    Two of the three controllers opened so far arrived carrying a non-unity
    ratio that was not theirs (§4 step 0).  This is the expected case.
    """
    label = jdef["label"]
    raw = await read_conf(stream, "motor_position.rotor_to_output_ratio")
    problem = config.ratio_mismatch(jdef, float(raw))
    if problem:
        raise RuntimeError(problem)

    position_min = await read_conf(stream, "servopos.position_min")
    position_max = await read_conf(stream, "servopos.position_max")
    state = await controller.query()
    position = state.values[R.POSITION]

    print(f"{label}   ratio {raw}   servopos [{position_min}, {position_max}]")
    print(f"  standing at {position:+.5f} joint rev ({_deg(position):+.2f} deg)")

    # A rotor parked outside a stale servopos window faults every position
    # command with 39 and delivers no torque, which reads as a seized drive.
    # open() clears the window in a moment, so this is a heads-up rather than a
    # refusal — but an operator who does not know that is about to spend an
    # afternoon on it.
    for bound, value in (("min", position_min), ("max", position_max)):
        try:
            limit = float(value)
        except ValueError:
            continue
        if math.isnan(limit):
            continue
        if (bound == "min" and position < limit) or \
           (bound == "max" and position > limit):
            print(f"  ! outside servopos.position_{bound} {limit} — every "
                  f"position command would fault 39 until the window is "
                  f"cleared, which this tool does next")


async def _stamp_servopos(stream, entry: JointTravel) -> None:
    """Put the surveyed limits into the controller, in RAM.

    Two jobs.  It is a real second guard, below the software one, of the kind
    §9 asks for — the control loop clamps the target, and this clamps whatever
    reaches the firmware regardless.  And because RAM config does not survive a
    power cycle, its presence is what tells control.py that somebody
    established a zero on this power cycle rather than on some previous one.

    Never flashed.  `conf write` would make the evidence permanent and
    therefore worthless, and it persists everything else staged along with it.
    """
    low, high = entry.controller_limits()
    await stream.command(f"conf set servopos.position_min {low}\n".encode())
    await asyncio.sleep(0.02)
    await stream.command(f"conf set servopos.position_max {high}\n".encode())
    await asyncio.sleep(0.02)
    print(f"  servopos [{low:+.5f}, {high:+.5f}] joint rev, in RAM. "
          f"Do NOT `conf write` this.")


# ─── survey ──────────────────────────────────────────────────────────────────

SURVEY_PROMPT = """\
Jog the joint to ONE END of its travel and press n.  Then to the OTHER END and
press p.  Then to the mark you want zero taken from and press z.  Finally q.

The joint moves one step per keypress and no further — hold a key for a slow
continuous jog.  Nothing is written until q, and x throws the session away.

"Its travel" means what the MACHINE allows: structure, the cable loom, the
camera's own swept volume.  Go slowly into it and stop when the readout says
STALLED or when you can see it is done.  There is no hard stop to find here."""


async def cmd_survey(controller, stream, args) -> None:
    # Before anything asks the operator to stand next to the arm for ten
    # minutes, not after.
    if args.margin < 0:
        raise RuntimeError("--margin cannot be negative")
    jdef = _require_joint(args.id)
    await _preflight(controller, stream, jdef)

    session = JogSession(controller, stream, jdef,
                         step=args.step, excursion=args.excursion,
                         max_torque=args.max_torque)
    print(f"\n  ceiling {session.max_torque:.2f} Nm at the joint   "
          f"velocity {session.velocity_limit:g} rev/s   "
          f"excursion +/-{_deg(session.excursion):.1f} deg")

    # A geared joint that will not move at all is usually not stuck: the torque
    # ceiling is under the drive's breakaway and no torque is getting past the
    # preload.  J2's HD-25 II needs 21-26 Nm at the output before anything
    # happens, against a 60 Nm design torque — comfortable — but J1 at 30 Nm
    # and J3 at 25 Nm have very little room over it (§4b).
    print(f"  If the joint does not move at all, the ceiling is probably under "
          f"the drive's\n  breakaway rather than the drive being stuck — raise "
          f"--max-torque and see §4b.\n")

    await session.open()
    await _jog_loop(session, ("min", "max", "zero"), SURVEY_PROMPT)

    low, high, zero = (session.marks["min"], session.marks["max"],
                       session.marks["zero"])
    if low > high:
        low, high = high, low          # marked in the other order; harmless
    if not low - AT_MARK_TOLERANCE <= zero <= high + AT_MARK_TOLERANCE:
        raise RuntimeError(
            f"the zero mark ({_deg(zero):+.2f} deg) is outside the travel you "
            f"marked ({_deg(low):+.2f} .. {_deg(high):+.2f} deg). Re-run the "
            f"survey — zero has to be a pose inside the joint's own range.")

    measured_min = min(low - zero, 0.0)
    measured_max = max(high - zero, 0.0)

    print(f"\nmeasured travel   {measured_min:+.5f} .. {measured_max:+.5f} "
          f"joint rev   ({_deg(measured_max - measured_min):.2f} deg total)")
    print(f"zero sits {_deg(-measured_min):.2f} deg from the negative end, "
          f"{_deg(measured_max):.2f} deg from the positive end")

    if not session.moved:
        print("  ! the joint never moved more than a couple of steps — see the "
              "breakaway note above before trusting this")

    mark = ""
    while not mark:
        mark = await _ask(
            "\nDescribe the physical feature zero was taken from, so the next "
            "person\ncan park on it (e.g. 'scribed line on the base flange, "
            "aligned with the\nhousing seam'):\n> ")
        if not mark:
            print("  Required — a travel measured from a pose nobody can find "
                  "again is not a calibration. x at the keyboard was the way "
                  "to discard this.")
    notes = await _ask("Notes for the record (optional):\n> ")

    entry = JointTravel(
        motor_id=jdef["motor_id"],
        label=jdef["label"],
        zero_mark=mark,
        measured_min=measured_min,
        measured_max=measured_max,
        margin=args.margin,
        gear_ratio=jdef.get("gear_ratio", 1.0),
        surveyed_at=datetime.date.today().isoformat(),
        notes=notes,
    )
    entry.validate()

    path = calibration.save(entry)
    print(f"\nwrote {path}")
    _report(entry, jdef)

    # Marking zero and then finishing there is the ordinary way to run this, so
    # take the opportunity: the joint is standing on the mark right now, which
    # is the one moment zeroing costs nothing.
    if abs(session.position - zero) <= AT_MARK_TOLERANCE:
        print("\nStill standing on the zero mark — zeroing here.")
        entry = await _apply_zero(controller, stream, entry)
    else:
        print(f"\nThe joint is {_deg(session.position - zero):+.2f} deg off the "
              f"zero mark, so it has NOT been zeroed.\n"
              f"Run:  python3 src/travel.py --id {jdef['motor_id']} zero")


# ─── zero ────────────────────────────────────────────────────────────────────

async def cmd_zero(controller, stream, args) -> None:
    jdef = _require_joint(args.id)
    entry = calibration.for_motor(args.id)
    if entry is None:
        raise RuntimeError(
            f"{jdef['label']} has never been surveyed, so there is no zero to "
            f"re-establish and no travel to stamp. Run:\n"
            f"    python3 src/travel.py --id {args.id} survey")

    await _preflight(controller, stream, jdef)
    _report(entry, jdef)

    session = JogSession(controller, stream, jdef,
                         step=args.step, excursion=args.excursion,
                         max_torque=args.max_torque)
    await session.open()
    await _jog_loop(session, ("zero",), f"""\
Park the joint on its zero mark and press z, then q.

    {entry.zero_mark}

Zero is only as repeatable as your eye on that mark, and every travel limit
below is measured from it. Take the time.""")

    # Marked somewhere, then jogged away: the mark is a pose, not a keystroke.
    drift = session.position - session.marks["zero"]
    if abs(drift) > AT_MARK_TOLERANCE:
        raise RuntimeError(
            f"the joint moved {_deg(drift):+.2f} deg after you marked zero, so "
            f"zeroing here would put the frame in the wrong place. Re-run and "
            f"press z, then q, without jogging in between.")

    entry = await _apply_zero(controller, stream, entry)


async def _apply_zero(controller, stream, entry: JointTravel) -> JointTravel:
    """Take the current pose as zero and put the surveyed limits in force.

    `d rezero 0` does NOT leave the controller reading 0 on a geared joint.
    The rotor encoder is absolute within one rotor turn and nothing sits on the
    output, so the achievable positions form a lattice one rotor turn apart —
    4.5 deg at 80:1 — and the rezero snaps to the nearest point on it.  J1
    measured a residual of −0.0037537 joint rev (−1.35 deg) where this code
    used to demand < 0.0005, so it refused every geared joint (Finding 20).

    That is not a defect to work around, it is the reference the joint has.  So
    the residual is recorded and everything downstream is moved into the frame
    it defines, and the check gets *stronger* rather than being relaxed:

      first zeroing    record where the lattice put the mark
      every later one  require the SAME residual, to AT_MARK_TOLERANCE

    The second is a much better test than "did rezero return 0", and it is
    worth being precise about what it can and cannot see.

    WHAT IT CATCHES.  The residual tracks sub-turn placement 1:1 — park 0.2 deg
    off the mark and the residual moves 0.2 deg — so this is a check on the
    operator's parking to AT_MARK_TOLERANCE (0.18 deg), which is far finer than
    anything the old check could express.

    WHAT IT CANNOT.  Being off by a WHOLE rotor turn shifts the pose and the
    lattice point together, so the residual is unchanged and this is blind to
    it.  Nothing on the bus can see it: the rotor encoder is absolute only
    within one turn, which is the same fact that creates the lattice.  So the
    mark has to be unambiguous at turn scale — 4.5 deg at 80:1, 72 deg at a 5:1
    capstan — and precise beneath it.  Both are easy for a scribed line and
    neither is achievable by "about where it was last time".

    Returns the entry, updated with the residual if this was the first zeroing.
    """
    await controller.set_stop()
    await asyncio.sleep(0.05)
    await stream.command(b"d rezero 0\n")
    await asyncio.sleep(0.05)

    state = await controller.query()
    residual = state.values[R.POSITION]
    half_turn = entry.rotor_turn() / 2.0

    # Geometry, not tuning: no lattice point is further than half a turn from
    # what was asked for. Past that, something other than the snap moved.
    if abs(residual) > half_turn + AT_MARK_TOLERANCE:
        raise RuntimeError(
            f"rezero landed {_deg(residual):+.3f} deg from the mark, more than "
            f"the {_deg(half_turn):.3f} deg half-rotor-turn that snapping can "
            f"account for. Either the joint moved during the rezero, or "
            f"gear_ratio {entry.gear_ratio:g} is wrong for this joint.")

    if entry.zero_residual is None:
        entry = replace(entry, zero_residual=residual)
        calibration.save(entry)
        print(f"  zero landed {_deg(residual):+.3f} deg from the mark — the "
              f"nearest point the controller can represent on its "
              f"{_deg(entry.rotor_turn()):.2f} deg lattice. Recorded; every "
              f"later zeroing must reach this same point.")
    elif abs(residual - entry.zero_residual) > AT_MARK_TOLERANCE:
        off = residual - entry.zero_residual
        raise RuntimeError(
            f"not on the mark: zeroing here leaves {_deg(residual):+.3f} deg "
            f"of residual against the {_deg(entry.zero_residual):+.3f} the "
            f"survey recorded, so the joint is {_deg(off):+.3f} deg from where "
            f"that travel was measured from. Park it properly on the mark "
            f"({entry.zero_mark}) and re-run.\n"
            f"      Note this cannot see a WHOLE rotor turn of error "
            f"({_deg(entry.rotor_turn()):.2f} deg) — the residual is identical "
            f"there and nothing on the bus can tell. Check the mark by eye.")

    await _stamp_servopos(stream, entry)
    await controller.set_stop()

    # These four lines used to sit AFTER the return below them, i.e. never ran.
    # A successful zeroing is the one outcome this tool had no words for: every
    # failure path raises with an explanation, and success printed only
    # _stamp_servopos's one-liner about RAM. Moved above the return 2026-08-16,
    # after an operator hitting the not-on-the-mark refusal had no way to tell
    # what a good run was supposed to look like.
    low, high = entry.limits()
    print(f"\n{entry.label} is zeroed on its mark.")
    print(f"  travel  {low:+.5f} .. {high:+.5f} joint rev "
          f"({_deg(low):+.2f} .. {_deg(high):+.2f} deg)")
    print("  This holds until the controller loses power. Zero again after "
          "any power cycle.")
    return entry


# ─── show ────────────────────────────────────────────────────────────────────

def cmd_show(args) -> None:
    """What is on file, what config.py declares, and whether they agree."""
    joints = ([joint_def(args.id)] if args.id is not None
              else list(config.JOINT_DEFS))
    for jdef in joints:
        if not jdef:
            continue
        motor_id = jdef["motor_id"]
        entry = calibration.for_motor(motor_id)
        declared_min, declared_max = config.declared_position_range(jdef)

        print(f"\n{jdef['label']}   (motor {motor_id})")
        print(f"  config.py declares  {declared_min:+.5f} .. {declared_max:+.5f}"
              f"  ({_deg(declared_max - declared_min):.2f} deg)")
        if entry is None:
            print("  not surveyed — the declared numbers are what the arm is "
                  "driven to")
            if jdef.get("needs_homing"):
                print("  homes against a hard stop; homing.py establishes its "
                      "zero and stamps these limits")
            else:
                print(f"  survey it:  python3 src/travel.py --id {motor_id} "
                      f"survey")
            continue
        _report(entry, jdef)


def _report(entry: JointTravel, jdef: dict) -> None:
    """The full state of one calibration, including the paste-ready block."""
    low, high = entry.limits()
    margin_low, margin_high = entry.margin_applied()

    print(f"  surveyed {entry.surveyed_at}   measured "
          f"{entry.measured_min:+.5f} .. {entry.measured_max:+.5f} joint rev "
          f"({_deg(entry.measured_span()):.2f} deg)")
    print(f"  margin {entry.margin:g} rev ({_deg(entry.margin):.2f} deg) "
          f"-> travel {low:+.5f} .. {high:+.5f} "
          f"({_deg(entry.span()):.2f} deg)")
    if abs(margin_low - entry.margin) > 1e-9 or abs(margin_high - entry.margin) > 1e-9:
        print(f"  ! margin reduced at one end ({_deg(margin_low):.2f} / "
              f"{_deg(margin_high):.2f} deg applied) — the zero mark sits "
              f"close to that end of travel")
    if entry.margin > 0.25 * entry.measured_span():
        print(f"  ! the margin is eating "
              f"{200 * entry.margin / entry.measured_span():.0f}% of the "
              f"measured travel")
    if abs(entry.gear_ratio - jdef.get("gear_ratio", 1.0)) > 1e-9:
        print(f"  ! surveyed through gear_ratio {entry.gear_ratio:g}, but "
              f"config.py now says {jdef.get('gear_ratio', 1.0):g}. Every "
              f"number above is wrong by that factor — re-survey.")
    print(f"  zero mark: {entry.zero_mark}")
    if entry.notes:
        print(f"  notes: {entry.notes}")

    disagreement = config.travel_disagreement(jdef)
    if disagreement:
        print(f"\n  config.py is out of date. Paste into JOINT_DEFS:\n")
        print(_config_block(entry, jdef))


def _config_block(entry: JointTravel, jdef: dict) -> str:
    low, high = entry.limits()
    return (f'        # Surveyed {entry.surveyed_at} with '
            f'`travel.py --id {entry.motor_id} survey`: measured\n'
            f'        # {entry.measured_min:+.5f} .. {entry.measured_max:+.5f} '
            f'joint rev from the zero mark,\n'
            f'        # less a {_deg(entry.margin):.2f} deg margin at each end.'
            f'  Zero is taken from:\n'
            f'        # {entry.zero_mark}\n'
            # Precision comes from config.py, which is also where the tolerance
            # this block has to satisfy is derived from it. Hardcoding `.5f`
            # here is what made a correct paste fail the check — see
            # DECLARED_TRAVEL_TOLERANCE.
            f'        "position_min": {low:.{config.DECLARED_TRAVEL_DECIMALS}f},'
            f'   # joint rev ({_deg(low):+.2f} deg)\n'
            f'        "position_max": {high:.{config.DECLARED_TRAVEL_DECIMALS}f},'
            f'   # joint rev ({_deg(high):+.2f} deg)')


# ─── CLI ─────────────────────────────────────────────────────────────────────

def _require_joint(motor_id: Optional[int]) -> dict:
    if motor_id is None:
        raise RuntimeError("--id is required for this command")
    jdef = joint_def(motor_id)
    if not jdef:
        raise RuntimeError(
            f"motor {motor_id} is not in JOINT_DEFS. Only a configured joint "
            f"can be surveyed — its velocity, accel and torque limits are what "
            f"bound the jog.")
    if jdef.get("needs_homing"):
        # Two zeroing mechanisms on one joint is one too many. This one puts
        # zero on a mark an operator eyeballs; homing puts it a measured offset
        # from a stop the machine itself provides, which is strictly better
        # where a stop exists. Letting both write a zero for the same axis
        # means whichever ran last wins, silently.
        raise RuntimeError(
            f"{jdef['label']} homes against a hard stop, so its zero comes "
            f"from the machine rather than from a mark — homing.py owns it:\n"
            f"    python3 src/homing.py --id {motor_id} --measure   (offset)\n"
            f"    python3 src/homing.py --id {motor_id}             (home it)\n"
            f"This tool is for the joints that have no stop to home into.")
    return jdef


async def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--id", type=int, help="moteus target id")
    parser.add_argument("--sim", action="store_true",
                        help="run against sim.py — no bus, nothing moves")
    parser.add_argument("--file", help="calibration file "
                                       f"(default {calibration.DEFAULT_PATH})")
    parser.add_argument("--step", type=float, default=DEFAULT_STEP,
                        help=f"joint rev per keypress (default {DEFAULT_STEP}, "
                             f"adjustable live with [ and ])")
    parser.add_argument("--excursion", type=float, default=DEFAULT_EXCURSION,
                        help="joint rev of travel allowed from the pose the "
                             f"session starts in (default {DEFAULT_EXCURSION})")
    parser.add_argument("--max-torque", type=float, default=None,
                        help="joint Nm ceiling while jogging (default: the "
                             "joint's own limit from config.py). Must clear "
                             "the drive's breakaway or nothing moves at all")
    sub = parser.add_subparsers(dest="command", required=True)

    p_survey = sub.add_parser("survey", help="measure a joint's travel and "
                                             "place its zero mark")
    p_survey.add_argument("--margin", type=float, default=DEFAULT_MARGIN,
                          help="joint rev held back from each measured end "
                               f"(default {DEFAULT_MARGIN})")

    sub.add_parser("zero", help="re-establish zero on the witness mark; run "
                                "once per power cycle")
    sub.add_parser("show", help="calibration on file vs config.py")

    args = parser.parse_args()
    if args.file:
        calibration.set_path(args.file)

    if args.command == "show":
        cmd_show(args)
        return

    jdef = _require_joint(args.id)
    controller = moteus.Controller(id=jdef["motor_id"])
    stream = moteus.Stream(controller)
    await controller.set_stop()
    try:
        handler = {"survey": cmd_survey, "zero": cmd_zero}[args.command]
        await handler(controller, stream, args)
    except JogAborted as exc:
        # The session cleared servopos on the way in and never got to put real
        # limits back, so the joint is now unguarded at the firmware level and
        # (for `zero`) still does not know where it is. Both are the safe
        # direction — control.py refuses to drive a surveyed joint whose
        # servopos does not match — but say so rather than let it be a
        # surprise at the next startup.
        print(f"\n{exc} — nothing written. servopos was left cleared, so run "
              f"`travel.py --id {args.id} zero` before driving this joint.")
    finally:
        await controller.set_stop()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except RuntimeError as exc:
        raise SystemExit(f"\nSTOPPED: {exc}")
    except KeyboardInterrupt:
        raise SystemExit("\nInterrupted.")
