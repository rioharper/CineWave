"""
tune.py — Geared-joint commissioning and PID tuning for a single moteus axis.

Runs the tail of the per-joint sequence in docs/motor-commissioning.md §4:
steps 5-9, after the transmission is bolted on.  Each stage is a subcommand so
you can stop between them and look at the machine:

    python3 tune.py --id 1 encoder      # FIRST: does the encoder track the rotor?
    python3 tune.py --id 1 caltable --compare <prev.log>   # magnet bonded? centred?
    python3 tune.py --id 1 check --bare # §4 step 3: direction only, drive OFF
    python3 tune.py --id 1 check        # gates 1-3: fault, direction, breakaway
    python3 tune.py --id 1 ratio        # set rotor_to_output_ratio + servopos
    python3 tune.py --id 1 sweep        # step-response sweep over kp/kd
    python3 tune.py --id 1 ki           # resting error vs overshoot over ki
    python3 tune.py --id 1 write        # persist whatever is staged in RAM
    python3 tune.py --sim --id 1 check  # rehearse any of it; nothing moves

Nothing here writes flash except `write`.  Every other stage stages values in
RAM, so a power cycle is always the undo.

WHY `--max-excursion` EXISTS
    Every stage below was written against a bare output flange that could turn
    forever, and several of them walk the joint a long way without putting it
    back.  `check` swings +/-9 deg at an 80:1 output to read direction and then
    nudges up to another 9 deg per breakaway site, all in the same direction;
    `sweep` commanded `start + amplitude` and never returned, so 15 points at
    the default 0.01 output rev drifted 54 deg.  On a flange that is harmless.
    On a joint carrying the arm it is how the machine gets driven into its own
    structure -- and J1's travel is bounded by cable and interference, not by a
    stop that would simply hold it.

    So every motion path here now measures itself against the pose the stage
    started in and aborts past a budget.  The budget comes from config.py's
    travel for that joint unless --max-excursion overrides it, the probes are
    re-sized to fit inside it rather than merely being caught by it, and the
    site nudges alternate direction so they oscillate about the start instead
    of walking off it.  --bare is exempt: nothing is attached to hit anything.

WHY THE `check` GATE EXISTS
    A position loop closed around an inverted plant is positive feedback.  With
    the N^2-scaled gains a geared joint needs (6400x for an 80:1 drive), the
    first command runs the joint into a limit at full torque.  `check` proves
    the sign in open loop -- kp_scale=0, kd_scale=0, no feedback at all -- and
    `sweep` refuses to run until it has passed.

    The three failure modes it separates all look identical from the outside,
    which is the whole point:

      fault 39 (outside limit)  rotor sits outside servopos, every position
                                command faults, zero torque reaches the motor.
                                Reads as infinite stiction.
      inverted direction        commutation is efficient, torque is real, and
                                it pushes the wrong way.
      genuine binding           torque is real and correctly signed, the output
                                just will not move.

    Distinguishing them needs q-current in the telemetry, so this module always
    queries it.  Position and velocity alone cannot tell you which one you have.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import sys
import time

# Same hook travel.py uses: the simulator has to replace `moteus` in
# sys.modules before this file binds the name, so it is checked here rather
# than after argparse.  When tests_sim.py imports this module the simulator is
# already installed and this is a no-op.
if "--sim" in sys.argv:
    import sim
    sim.install()

import moteus

from config import joint_def, position_range

R = moteus.Register

# Open-loop probe.  All of these are ROTOR-referenced and stay that way --
# _Frame converts them into whatever units the controller is currently using.
# The motor's own limits do not change when a transmission is bolted on, so
# this is the frame that stays meaningful across joints and across `ratio`.
PROBE_STEP = 0.005        # rotor Nm increment while hunting for breakaway
PROBE_DWELL = 0.30        # s to hold each increment
PROBE_MOVE = 0.05         # rotor rev of motion that counts as "it broke away"

# Rotor Nm ceiling for the breakaway hunt -- the DEFAULT, overridable with
# --probe-max, because the right value is a property of what is bolted to the
# output and not of the motor.
#
# 0.60 was chosen against a bare output flange, where the only thing the ramp
# can hurt is the drive.  Through a reduction it is not a small number: at 80:1
# it is 48 Nm at the joint, which is 1.6x J1's 30 Nm design torque and 0.8x
# J2's 60.  The same constant is therefore safe on one joint and past the
# structural limit on another, and nothing in the rotor frame says so -- this
# is §4b's "state which frame you mean" as a live hazard rather than a
# reporting preference.
#
# It stays 0.60 so J2's and J3's recorded numbers remain reproducible.  What
# changes is that `check` now prints the ceiling in BOTH frames before it ramps,
# so the operator sees the joint-side figure next to the joint's design torque
# instead of having to divide by N in their head.
PROBE_MAX = 0.60

# A bare rotor has no transmission to push through, so it needs a fraction of
# the torque and moves far more per unit of it -- J1 bare spun 2.76 rev on
# 0.03 Nm.  Probing a bare motor at geared torques just accelerates it into the
# regeneration problem in §2.
# 0.05 Nm is not reliably above mj5208 cogging -- measured on J1, a probe from
# inside a detent moved 0.016 rev and proved nothing, while the other direction
# broke away cleanly from the same spot.  0.10 escapes it from any position.
# Offset-table harmonic acceptance, as total RSS over k=1..7 in MECHANICAL
# degrees.  §8's two magnet tests -- the hand-turn span and the run-to-run
# table diff -- both ask only whether the magnet MOVES, because both were
# derived from J1, where it was loose.  A magnet that is rigidly bonded but
# tilted, off-axis, or at the wrong air gap passes both: it reproduces its
# table perfectly, and the table is wrong.  This is the gate for that.
#
# Measured population, total RSS in mechanical degrees:
#     J3, healthy          0.45
#     J2, healthy          1.20
#     J4, misaligned      11.79      <- k=2 alone was 11.3
#
# 2.5 sits ~2x above the worst healthy joint and ~4.7x below the observed
# fault, which is the widest separation the population supports.  It is a
# property of the motor and its magnet, not of the joint, so one number covers
# every axis -- the reduction changes only how much of it reaches the output.
HARMONIC_LIMIT_DEG_MECH = 2.5

BARE_PROBE_TORQUE = 0.10
BARE_PROBE_SECONDS = 1.0
# Stop the bare probe once it has turned this far -- enough to read the sign
# unambiguously, short of the speeds a free rotor reaches in a full second.
BARE_STOP_AFTER_REV = 0.5
# A probe must start from rest, and on a bare rotor that is not a matter of
# waiting a moment.  `set_stop` freewheels, and a free mj5208 carries 10-14
# rotor rev/s out of a 0.10 Nm probe -- so a fixed settle lets the NEXT probe
# start against a rotor still moving the other way, and the second direction
# reads slow.  That is a probe-order artifact wearing a plant asymmetry's
# clothes: measured on J4 as 1.45x, and 1.03x once the rotor genuinely stops
# (Finding 18).  Wait on the velocity, not on a timer.
REST_VELOCITY_ROTOR = 0.05    # rotor rev/s that counts as stopped
REST_TIMEOUT = 10.0           # s before giving up on it ever stopping
# `set_stop` ends the torque; it does not end the motion, and on a drive with
# nothing to arrest it those are far apart.  Every probe here assumes the
# distance travelled is about PROBE_MOVE, which holds on a harmonic drive
# because its own friction stops it inside a few degrees.  A 5:1 capstan has
# roughly a tenth the breakaway and coasts instead: on J4 the free coast
# between breakaway sites accumulated ~40 deg at the joint against a 25 deg
# budget, and in an earlier run carried the joint into its hard stop.
#
# So damp the coast rather than wait it out.  The damping torque is computed
# here and commanded as feedforward in the same kp_scale=0/kd_scale=0 mode every
# other probe uses, rather than by handing the firmware a kd_scale: `kd` is a
# per-joint configured value spanning 6400x between J1 and J4, so one scale
# factor is a mild damper on one joint and a bang-bang oscillator on another.
# A gain stated in rotor Nm per rotor rev/s means the same thing everywhere.
#
# The braking torque is capped at the probe's OWN torque by every caller, so a
# stage can never brake harder than the operator authorised it to push.
BRAKE_GAIN_ROTOR = 1.0        # rotor Nm per rotor rev/s of coast
# Same idea through a transmission.  Generous next to PROBE_MOVE so the sign is
# never in doubt, but still a hard stop -- a healthy 80:1 drive turns 2 rotor
# rev into 0.025 output rev, so this costs nothing and bounds the speed.
GEARED_STOP_AFTER_REV = 2.0

# The direction gate steps straight to its probe torque and holds.  On J1 with
# the arm attached that failed to move the joint at 40 Nm, while a ramp that
# dwelled its way up broke it away at 35 -- the step failed at a torque 14%
# HIGHER than the ramp succeeded at (Finding 21).  Stiction relaxes under
# sustained, progressively increasing load and creep then runs away; arriving
# at the same torque in one jump does not get there.
#
# `_breakaway` below already ramps, so it would have found this.  The gate runs
# first, though, so a joint like that never reaches it -- the ordering that
# exists to keep a breakaway number honest was also what hid the breakaway.
# So the gate ramps too, coarsely: fine enough to creep, short enough that two
# probes do not dominate the session.
GATE_RAMP_SECONDS = 6.0
GATE_RAMP_STEPS = 8

MODE_FAULT = 1
# Reported in the fault register but not a fault: torque is being limited to
# hold servo.max_velocity.
LIMIT_MAX_VELOCITY = 96

# Breakaway acceptance.
#
# The strong signal is UNIFORMITY, not magnitude.  A harmonic drive's no-load
# starting torque is a property of its bearing preload and grease, so it should
# read about the same wherever you probe it.  Binding is a local obstruction, so
# it reads wildly differently from place to place -- J1 with a slipping encoder
# looked like 16 Nm at one angle and immovable 40 deg away.  A spread that large
# is diagnostic on its own and needs no datasheet.
BREAKAWAY_SPREAD_LIMIT = 2.5      # max/min across probe sites

# ...but max/min is only meaningful while drive stiction is the thing being
# measured.  Below roughly BARE_PROBE_TORQUE the probe is measuring the MOTOR,
# not the transmission: mj5208 cogging is not reliably escaped under 0.10 Nm
# (see BARE_PROBE_TORQUE above, measured on J1), so a drive whose breakaway is
# under that reads its own rotor detents instead of its preload.
#
# Two things then randomise the rotor's electrical angle between probes, so
# consecutive probes at the "same" place sample different points of the cogging
# cycle:
#
#   PROBE_MOVE 0.05 rotor rev of breakaway travel = 126 deg elec at 7 pole pairs
#   returning to an output position leaves breakaway/kp of residual, which on
#   J3 was 4.7e-4 output rev = 0.038 rotor rev = another ~94 deg elec
#
# Measured on J3 (HD-17 80:1, 2026-08-14): probing ONE position eight times
# spread 2.00x, against this 2.5x limit, on a joint whose output flange is
# smooth by hand.  Six distinct positions spread 2.55x -- an sd only 1.42x the
# single-position noise floor.  The ratio test cannot pass on a drive this free
# whatever its condition, and J4/J5 (5:1 capstans) will read freer still.
#
# So gate on ratio only where the ratio is well conditioned, and on ABSOLUTE
# spread below that.  Absolute spread stays diagnostic at any magnitude: J2
# healthy spanned 0.060 Nm, J3 0.050, while J1's genuine binding ran 0.20 Nm to
# immovable past 0.35 -- an absolute spread over 0.15.
COGGING_FLOOR_NM_ROTOR = BARE_PROBE_TORQUE
ABS_SPREAD_LIMIT_NM = 0.10        # rotor Nm, max-min, used below the floor

# Magnitude is the weaker gate because it needs the drive's own number to mean
# anything.  Harmonic drive no-load starting torque is specified at the INPUT
# (wave generator), so that is the frame to compare in -- converting to the
# output and comparing against an output-side intuition is how a normal drive
# gets called binding.  This default is a placeholder: replace it with the
# figure from the drive's datasheet for the size and ratio in use.
BREAKAWAY_LIMIT_NM_INPUT = 0.40

# Abort thresholds.  The bus one is the important one: a decelerating motor
# regenerates, and the RSP-1500-24's OVP latches off well below the moteus
# fault level.  Tripping the test is much cheaper than tripping the supply.
VBUS_ABORT = 28.5

# Raised 70 -> 85 on 2026-08-15, and it is worth being exact about what that
# buys, because it is less than it looks.
#
# WHAT THE NUMBER MEASURES.  `Register.TEMPERATURE` is the CONTROLLER BOARD, not
# the motor: `servo.enable_motor_temperature` is 0 and
# `servo.motor_fault_temperature` is nan, so no winding thermistor is fitted on
# any joint here.  Winding temperature is unknown and can differ from the board
# in either direction.  A high board reading is evidence; a low one is not.
#
# WHAT ACTUALLY STOPS FIRST.  `servo.fault_temperature` is 75 on this firmware,
# so raising this guard past 75 does not extend the usable range past 75 — the
# controller faults on its own and the failure arrives as mode 1 rather than as
# a message that says "too hot".  This move is therefore worth 5 C of headroom
# (70 -> 75), not 15.  Raising the firmware limit is a separate decision about
# the r4.11's own rating and is not made here.
#
# WHAT HAPPENS LONG BEFORE EITHER.  `servo.temperature_margin` is 25, so the
# controller starts DERATING available torque at 75 - 25 = 50 C.  On a joint
# whose breakaway is 24-32 Nm that matters: as the board warms past 50 the
# torque ceiling falls toward the friction, the joint gets sticky, and the
# operator pushes harder — which heats it faster.  If a session gets worse the
# longer it runs, suspect the derate before suspecting the mechanism.
TEMP_ABORT = 85.0

# Position-dependent stiction means a single probe can land in a tight spot and
# read high.  Probe from several rotor positions and take the minimum.
PROBE_SITES = 3

# How `check`'s excursion budget is divided between the two things in it that
# move the joint.  Each is measured from the same anchor and each roughly
# returns to it -- the direction gate probes both ways, the site nudges
# alternate -- so they can each be given half without the sum leaving the
# budget.  The guard is still the backstop; this is what keeps the probes
# short enough not to need it.
GATE_SHARE = 0.5
SITE_SHARE = 0.5

# Repositioning between breakaway sites is not a measurement, so it is driven
# just hard enough to arrive.  Multiplies the breakaway already measured at
# site 0; the surplus over 1.0 covers the scatter between sites without going
# into speed, and every extra rev/s of arrival is budget spent on overshoot.
NUDGE_BREAKAWAY_MARGIN = 1.5
NUDGE_SECONDS = 3.0

# moteus stores the commutation offset as 64 entries spanning one mechanical
# revolution.
OFFSET_TABLE_LEN = 64


class _Frame:
    """Converts rotor-referenced probe quantities into the controller's frame.

    Setting `rotor_to_output_ratio` changes the units of *everything* moteus
    accepts and reports -- position, velocity and torque all move to the output
    side.  Every constant in this module is rotor-referenced, because that is
    the frame the motor's own limits live in and the frame that stays fixed as
    joints with different reductions come through.  This does the conversion in
    one place so a probe means the same thing before and after `ratio` runs.

    With ratio 1.0 every method is the identity, so the bare and geared paths
    are the same code.
    """

    def __init__(self, ratio: float):
        if not ratio:
            raise RuntimeError("rotor_to_output_ratio is 0")
        self.ratio = ratio

    def torque(self, rotor_nm: float) -> float:
        """Rotor Nm -> the Nm the controller expects."""
        return rotor_nm / self.ratio

    def position(self, rotor_rev: float) -> float:
        """Rotor rev -> the rev the controller reports."""
        return rotor_rev * self.ratio

    def to_rotor_rev(self, reported_rev: float) -> float:
        return reported_rev / self.ratio


class _Excursion:
    """How far a stage may walk the joint from the pose it started in.

    Everything else in this file guards against a bad *reading*.  This guards
    against a bad *move*, which is the failure a joint on the arm has and a
    joint on the bench does not: the probes are all open-loop, so nothing in
    them knows where the machine runs out, and none of them return to where
    they began.  The budget is measured from one fixed anchor rather than
    per-probe, because the thing that hurts is the sum -- three breakaway
    sites that each walk a legal distance in the same direction arrive
    somewhere no single probe would have been allowed to go.

    Units are the controller's current reported frame, so this is output rev
    once `ratio` has run and rotor rev before it, exactly like `_Frame`.
    `deg_per_rev` converts that frame back to degrees AT THE JOINT for every
    message, because the budget was stated in joint degrees and a number that
    silently changes frame between the flag and the error is how the whole
    class of unit bugs in §3 got started.
    """

    def __init__(self, budget_rev: float, anchor: float, source: str,
                 deg_per_rev: float = 360.0, stream=None, fingerprint=None):
        self.budget = abs(budget_rev)
        self.anchor = anchor
        self.source = source
        self.deg_per_rev = deg_per_rev
        # Everything above compares raw reported positions, which is only a
        # displacement while the controller keeps the same frame.  See
        # _rebooted.
        self.stream = stream
        self.fingerprint = fingerprint

    async def _rebooted(self) -> str | None:
        """Did the controller restart under us?  Returns what changed, or None.

        The guard subtracts two reported positions, and a reported position
        means nothing across a power cycle: the reference resets to an
        arbitrary value AND every RAM `conf set` reverts to flash, so
        `rotor_to_output_ratio` can go back to 1.0 and change the FRAME as
        well.  Both happened on J1 2026-08-15 when a CAN cable carrying power
        came loose mid-probe, and the guard reported the joint had moved
        **138.99 deg** on an axis with 20 deg of travel (Finding 22).

        It stopped, which is right.  What it said was wrong, and "the joint has
        moved further than you said it may -- look at the machine" is an
        expensive thing to be told about a joint that did not move.

        Only read on violation, so this costs nothing on the happy path.
        """
        if self.stream is None or self.fingerprint is None:
            return None
        try:
            now = await _config_fingerprint(self.stream)
        except Exception:
            return None       # cannot tell; fall through to the honest report
        if now == self.fingerprint:
            return None
        return f"{self.fingerprint} -> {now}"

    def deg(self, rev: float) -> float:
        """Reported rev -> degrees at the joint."""
        return rev * self.deg_per_rev

    def displacement(self, position: float) -> float:
        return position - self.anchor

    def headroom(self, position: float) -> float:
        """Reported rev still available in the worst direction from here."""
        return max(0.0, self.budget - abs(self.displacement(position)))

    async def verify(self, controller, position: float, what: str) -> None:
        """Abort if `position` is outside the budget.  Stops first, then raises.

        Stopping before raising matters: the alternative leaves the joint under
        open-loop torque for however long the traceback takes to unwind, in the
        one situation where it is already going somewhere it should not.
        """
        moved = self.displacement(position)
        if abs(moved) <= self.budget:
            return
        await controller.set_stop()
        changed = await self._rebooted()
        if changed:
            raise RuntimeError(
                f"CONTROLLER REBOOTED during {what}. Its staged config reverted "
                f"to flash ({changed}), so everything this session put in RAM "
                f"is gone and the position reference restarted somewhere new. "
                f"The {self.deg(moved):+.2f} deg 'excursion' that tripped this "
                f"is that frame change, NOT the joint moving -- check the pose "
                f"before believing it went anywhere. Most likely cause is power "
                f"to the controller, not the CAN data lines: a bus fault stops "
                f"the motor but does not clear RAM. Re-stage and re-run.")
        raise RuntimeError(
            f"EXCURSION: {what} walked the joint {self.deg(moved):+.2f} deg "
            f"from where this stage started, past the "
            f"{self.deg(self.budget):.2f} deg "
            f"budget ({self.source}). Stopped. This is the guard working -- the "
            "joint has moved further than you said it may, so treat the pose as "
            "unknown and look at the machine before commanding it again.")

    def refuse_target(self, target: float, what: str) -> None:
        """Reject a commanded pose outside the budget before commanding it.

        A closed-loop step knows its target in advance, so there is no reason
        to find out by driving there.  The open-loop probes cannot do this --
        they command torque and discover the displacement -- which is why
        `verify` exists as well.
        """
        moved = self.displacement(target)
        if abs(moved) <= self.budget:
            return
        raise RuntimeError(
            f"EXCURSION: {what} would command a pose {self.deg(moved):+.2f} "
            f"deg from where this stage started, past the "
            f"{self.deg(self.budget):.2f} "
            f"deg budget ({self.source}). Refused before commanding it. Lower "
            "--amplitude, or raise --max-excursion if the joint really has the "
            "room.")


async def _config_fingerprint(stream) -> tuple:
    """Enough live config to notice the controller restarting.

    A power cycle reverts every RAM `conf set`, so any value this session
    staged is a witness to it.  These three are the ones every stage touches.
    """
    return tuple([
        await _read_conf(stream, "motor_position.rotor_to_output_ratio"),
        await _read_conf(stream, "servopos.position_min"),
        await _read_conf(stream, "servopos.position_max"),
    ])


async def _excursion(args, stream, controller_position: float, ratio: float,
                     reduction: float | None) -> _Excursion | None:
    """Build the cap for this stage, or None where one is meaningless.

    Resolution order, and the reasoning for each:

      --bare            no cap.  Nothing is bolted to the output, so there is
                        nothing to run into and a free flange may spin.
      --max-excursion 0 no cap, explicitly.  Same escape hatch as
                        `caltable --max-harmonic-deg 0`.
      --max-excursion D that many degrees at the joint.  What an operator who
                        has looked at the machine says the room is.
      otherwise         half the joint's travel from config.py -- surveyed
                        where a survey exists, declared where it does not.
                        Half, because the anchor is wherever the joint happens
                        to be standing and nothing here knows whether that is
                        the middle of the range or one end of it.

    A joint with no entry in config.py and no flag is refused rather than run
    uncapped: the whole point is that the default is not "unbounded".
    """
    if getattr(args, "bare", False):
        return None
    requested = getattr(args, "max_excursion", None)
    if requested == 0:
        return None

    if requested is not None:
        budget_deg, source = requested, "--max-excursion"
    else:
        jdef = joint_def(args.id)
        if jdef is None:
            raise RuntimeError(
                f"no JOINT_DEFS entry for motor {args.id}, so there is no "
                "travel to derive an excursion budget from. Pass "
                "--max-excursion DEG with the room the joint actually has, or "
                "--max-excursion 0 to run uncapped on a joint that can spin "
                "freely.")
        low, high = position_range(jdef)
        budget_deg = ((high - low) / 2.0) * 360.0
        source = f"half of config.py's travel for {jdef['label']}"

    # config.py and --max-excursion are both joint-referenced; the controller
    # is not until `ratio` has run.  Converting through the reduction is what
    # keeps a budget meaning the same physical angle on both sides of it -- and
    # the same conversion runs backwards for every message, so a budget stated
    # in joint degrees is always reported in joint degrees.
    budget_rev = budget_deg / 360.0
    deg_per_rev = 360.0
    if ratio == 1.0 and reduction:
        budget_rev *= reduction
        deg_per_rev /= reduction
    return _Excursion(budget_rev, controller_position, source, deg_per_rev,
                      stream, await _config_fingerprint(stream))


def _query_resolution() -> moteus.QueryResolution:
    """Default query plus q-current, which `check` needs to tell the three
    failure modes apart."""
    qr = moteus.QueryResolution()
    qr.q_current = moteus.F32
    return qr


async def _read_conf(stream: moteus.Stream, key: str) -> str:
    """`conf get` returns a bare value with no trailing OK, so the normal
    command() wait would hang forever.  See motor-commissioning.md §6."""
    raw = await asyncio.wait_for(
        stream.command(f"conf get {key}\n".encode(), allow_any_response=True), 2.0)
    return raw.decode().strip()


async def _guard(state, what: str) -> None:
    """Raise on anything that makes the reading untrustworthy or the hardware
    unhappy.  Called from inside every drive loop.

    Fatality is decided by MODE, not by the fault register being non-zero.
    Recent firmware also reports *output limit reasons* there -- 96 is
    `servo.max_velocity`, which means torque is being limited, not that
    anything is wrong.  Treating a limit code as a fault aborts a perfectly
    good probe; treating a real fault as a limit drives into it.  Mode 1 is
    the only thing that actually means faulted.
    """
    values = state.values
    if values[R.MODE] == MODE_FAULT:
        code = values[R.FAULT]
        raise RuntimeError(f"{what}: controller fault {code}"
                           + (" (outside servopos limit -- no torque is reaching"
                              " the motor)" if code == 39 else ""))
    if values[R.VOLTAGE] > VBUS_ABORT:
        raise RuntimeError(f"{what}: bus {values[R.VOLTAGE]:.2f} V, "
                           "regeneration is about to trip the supply")
    if values[R.TEMPERATURE] > TEMP_ABORT:
        raise RuntimeError(f"{what}: {values[R.TEMPERATURE]:.0f} C")


async def _wait_for_rest(controller, frame: _Frame,
                         excursion: "_Excursion | None" = None,
                         what: str = "coast after set_stop") -> float:
    """Block until the rotor has actually stopped.  Returns the final speed.

    Every open-loop probe assumes it starts from rest, and reports mean
    velocity over a fixed distance -- so a rotor that is still coasting when
    the probe begins makes that direction look weak.  Nothing in the telemetry
    says so, because the probe measures its own displacement from wherever it
    started.  See Finding 18 and REST_VELOCITY_ROTOR.

    `set_stop` ends the torque, not the motion, and the distance between those
    two is the whole excursion budget on a joint that is free enough.  So the
    coast is watched rather than merely waited out: J4 broke away at 0.02 Nm
    at the rotor, coasted between breakaway sites with nothing sampling it,
    and arrived at its hard stop -- where the guard, whose first look was the
    next probe's first sample, correctly reported 83 deg of travel it had had
    no opportunity to prevent.  Pass the stage's `excursion` and the guard
    fires DURING the coast instead of after it.
    """
    deadline = time.monotonic() + REST_TIMEOUT
    while True:
        state = await controller.query()
        speed = abs(frame.to_rotor_rev(state.values[R.VELOCITY]))
        if excursion is not None:
            await excursion.verify(controller, state.values[R.POSITION], what)
        if speed <= REST_VELOCITY_ROTOR:
            return speed
        if time.monotonic() > deadline:
            raise RuntimeError(
                f"ROTOR WILL NOT STOP: still turning at {speed:.2f} rotor rev/s "
                f"after {REST_TIMEOUT:.0f} s of `set_stop`. A probe started here "
                "would measure the coast, not the plant. Check that nothing is "
                "driving the shaft and that the axis is not back-driven by "
                "gravity.")
        await asyncio.sleep(0.05)


async def _brake_to_rest(controller, frame: _Frame, ceiling_rotor_nm: float,
                         what: str = "braking to rest") -> float:
    """Actively damp the joint to a stop.  Returns the final speed.

    `_wait_for_rest` asks when the joint will stop; this decides it.  The
    difference only matters on a drive free enough to coast, which is exactly
    where the excursion budget is spent by motion no probe intended -- see
    BRAKE_GAIN_ROTOR.

    The damper is arithmetic here, not a gain handed to the firmware, and the
    command is the same kp_scale=0/kd_scale=0 torque mode the probes use -- so
    there is no position or velocity loop and nothing depends on gains `sweep`
    has not established yet.  Torque opposes velocity and vanishes with it, so
    the worst case is that the joint stops sooner than a coast would have.

    `ceiling_rotor_nm` bounds the brake.  Callers pass the torque of the probe
    that caused the motion, which keeps the guarantee that a stage never
    commands more torque than the operator allowed it.

    **Best effort, and deliberately so.**  A pure damper cannot bring a
    gravity-loaded joint to rest -- it settles at the speed where damping
    balances the load -- and on a stiff drive there is no coast to arrest in
    the first place.  Neither is a fault, so failing to reach rest here falls
    back to `set_stop` and lets the caller's `_wait_for_rest` deliver the
    verdict.  That keeps the joints this was not written for behaving exactly
    as they did before it existed.

    **The excursion guard deliberately does not run in here.**  Braking IS the
    response to a joint that has gone too far, and `_Excursion.verify` aborts
    by calling `set_stop` -- so checking the budget mid-brake would answer a
    joint travelling too far by releasing the only thing slowing it down, and
    hand back a coast in place of a stop.  Callers verify once this returns,
    which reports the same overrun from a joint that is stationary.
    """
    ceiling = abs(ceiling_rotor_nm)
    deadline = time.monotonic() + REST_TIMEOUT
    while True:
        state = await controller.query()
        speed_signed = frame.to_rotor_rev(state.values[R.VELOCITY])
        speed = abs(speed_signed)
        if speed <= REST_VELOCITY_ROTOR:
            await controller.set_stop()
            return speed
        if time.monotonic() > deadline:
            await controller.set_stop()
            return speed
        damping = -math.copysign(
            min(ceiling, BRAKE_GAIN_ROTOR * speed), speed_signed)
        state = await controller.set_position(
            position=math.nan, velocity=0.0,
            kp_scale=0.0, kd_scale=0.0,
            feedforward_torque=frame.torque(damping),
            maximum_torque=frame.torque(ceiling),
            query=True)
        await _guard(state, what)
        await asyncio.sleep(0.01)


async def _open_loop(controller, torque: float, seconds: float, frame: _Frame,
                     stop_after_rev: float | None = None,
                     excursion: _Excursion | None = None,
                     ramp_seconds: float = 0.0):
    """Hold a feedforward torque with no position or velocity feedback.

    kp_scale=0 and kd_scale=0 remove the loop entirely, so what comes back is
    the plant's own response to a known torque -- the only way to establish
    sign and stiction without trusting the gains.

    `stop_after_rev` cuts the drive as soon as enough motion has accumulated to
    read the sign.  It matters most on a bare rotor: there is nothing to push
    against, so a fixed-duration probe keeps accelerating, and a free mj5208 at
    0.05 Nm passes tens of rev/s inside a second.  That trips the max_velocity
    limiter and sets up exactly the regeneration problem in §2.  Direction only
    needs a fraction of a revolution.
    """
    await controller.set_stop()
    # Wait on the rotor, not on a timer -- a fixed sleep is what made J4 read
    # 1.45x asymmetric when it was 1.03x (Finding 18).
    await _wait_for_rest(controller, frame)
    state = await controller.query()
    start = state.values[R.POSITION]
    velocities, currents = [], []
    at_full = []
    limited = False
    last = start
    began = time.monotonic()
    deadline = began + ramp_seconds + seconds
    while time.monotonic() < deadline:
        # Walk up in GATE_RAMP_STEPS discrete levels rather than smoothly: the
        # joint has to DWELL at each one for stiction to relax, which a
        # continuous ramp it can track elastically does not achieve.
        elapsed = time.monotonic() - began
        if ramp_seconds and elapsed < ramp_seconds:
            level = math.ceil((elapsed / ramp_seconds) * GATE_RAMP_STEPS)
            commanded = torque * max(level, 1) / GATE_RAMP_STEPS
        else:
            commanded = torque
        state = await controller.set_position(
            position=math.nan, velocity=0.0,
            kp_scale=0.0, kd_scale=0.0,
            feedforward_torque=frame.torque(commanded),
            maximum_torque=frame.torque(abs(torque) + 0.05),
            query=True)
        await _guard(state, f"open loop {torque:+.3f} Nm rotor")
        if excursion is not None:
            await excursion.verify(controller, state.values[R.POSITION],
                                   f"open loop {torque:+.3f} Nm rotor")
        if state.values[R.FAULT] == LIMIT_MAX_VELOCITY:
            limited = True
        velocities.append(state.values[R.VELOCITY])
        currents.append(abs(state.values[R.Q_CURRENT]))
        if commanded == torque:
            at_full.append((state.values[R.VELOCITY],
                            abs(state.values[R.Q_CURRENT])))
        last = state.values[R.POSITION]
        if (stop_after_rev is not None
                and abs(frame.to_rotor_rev(last - start)) >= stop_after_rev):
            break
        await asyncio.sleep(0.01)
    # Leave the rotor at rest for whatever probes next, not just for this one --
    # and on a joint that coasts, bring it to rest rather than waiting to see
    # where it ends up.  Braking at the probe's own torque, so this cannot push
    # harder than the probe just did.
    await _brake_to_rest(controller, frame, abs(torque),
                         f"braking after open loop {torque:+.3f} Nm rotor")
    await _wait_for_rest(controller, frame, excursion,
                         f"settling after open loop {torque:+.3f} Nm rotor")
    # Report the hold, not the ramp.  Averaging the climb in would understate
    # both velocity and current by whatever fraction of the probe was spent
    # below full torque -- and the ramp exists to make the joint move, not to
    # be measured.  A probe that broke away mid-ramp and hit `stop_after_rev`
    # never reaches full torque, and then everything it did collect is the
    # measurement.
    measured = at_full or [(v, c) for v, c in zip(velocities, currents)]
    return {
        "torque": torque,
        "net_rev": frame.to_rotor_rev(last - start),
        "mean_velocity": frame.to_rotor_rev(
            sum(v for v, _ in measured) / len(measured)) if measured else 0.0,
        "mean_current": (sum(c for _, c in measured) / len(measured)
                         if measured else 0.0),
        "velocity_limited": limited,
        "broke_away_during_ramp": bool(ramp_seconds) and not at_full,
    }


async def _breakaway(controller, sign: int, frame: _Frame,
                     probe_max: float = PROBE_MAX,
                     excursion: _Excursion | None = None) -> float | None:
    """Ramp open-loop torque until the output moves.

    Returns the breakaway torque in ROTOR Nm, or None if it never moved within
    `probe_max`.  All thresholds here are rotor-referenced; `frame` puts them in
    whatever units the controller currently wants.
    """
    # Not a fixed timer.  `start` is the reference every "has it moved yet"
    # test below is measured against, so capturing it while the joint is still
    # coasting from the previous site understates the displacement and keeps
    # the ramp climbing past the torque that already broke the joint away --
    # Finding 18, in the third place it turned up.
    await controller.set_stop()
    await _wait_for_rest(controller, frame, excursion,
                         f"settling before breakaway probe {sign:+d}")
    state = await controller.query()
    start = state.values[R.POSITION]
    torque = 0.0
    while torque < probe_max - 1e-9:
        torque += PROBE_STEP
        deadline = time.monotonic() + PROBE_DWELL
        while time.monotonic() < deadline:
            state = await controller.set_position(
                position=math.nan, velocity=0.0,
                kp_scale=0.0, kd_scale=0.0,
                feedforward_torque=frame.torque(sign * torque),
                maximum_torque=frame.torque(probe_max + 0.05),
                query=True)
            await _guard(state, "breakaway probe")
            if excursion is not None:
                await excursion.verify(controller, state.values[R.POSITION],
                                       f"breakaway probe {sign:+d}")
            moved = abs(frame.to_rotor_rev(state.values[R.POSITION] - start))
            if moved > PROBE_MOVE:
                # PROBE_MOVE is what counts as broken away, not what the joint
                # then travels: cutting the torque leaves it coasting, and on a
                # free drive the coast is far longer than the 0.05 rotor rev
                # that triggered this.  Ride it out here, inside the probe that
                # caused it and under the guard, rather than leaving it to be
                # discovered by whatever runs next.
                await _brake_to_rest(controller, frame, torque,
                                     f"braking after breakaway probe {sign:+d}")
                await _wait_for_rest(controller, frame, excursion,
                                     f"coast after breakaway probe {sign:+d}")
                return torque
            await asyncio.sleep(0.01)
    await controller.set_stop()
    await _wait_for_rest(controller, frame, excursion,
                         f"coast after breakaway probe {sign:+d}")
    return None


async def _restore_servopos(controller, stream,
                            pos_min: str, pos_max: str) -> None:
    """Put back the firmware limits the probes cleared -- if it is safe to.

    `check` clears servopos to NaN because a rotor parked outside a stale
    window faults 39 on every command and reads as a seized drive (§7).  It
    used to leave them cleared, which is correct for a bare flange and wrong
    for a joint on the arm: the next stage is `sweep`, which closes a position
    loop, and leaving them NaN means nothing below the excursion cap is
    guarding that loop at all.

    The restore is conditional for the reason J2 and J3 both learned the hard
    way -- open-loop probing moves the joint, and J2 came to rest 16 deg
    outside the window config.py implied.  Writing limits the joint is already
    outside converts a good state into fault 39.  So check where it actually
    parked first, and say so rather than doing it silently.
    """
    state = await controller.query()
    position = state.values[R.POSITION]
    bounds = []
    for name, raw in (("min", pos_min), ("max", pos_max)):
        if raw.lower() == "nan":
            bounds.append(None)
            continue
        try:
            bounds.append(float(raw))
        except ValueError:
            bounds.append(None)
    low, high = bounds
    if low is None and high is None:
        print("  servopos was already [nan, nan] -- nothing to restore, and "
              "the excursion cap is the only bound on anything that follows")
        return
    if ((low is not None and position < low)
            or (high is not None and position > high)):
        print(f"  NOT restoring servopos [{pos_min}, {pos_max}]: the probes "
              f"left the joint at {position:+.6f}, outside it. Writing them "
              "back would fault 39 on the next command and read as a seized "
              "drive (§7). Re-zero or widen the window, then set it "
              "deliberately with `ratio`.")
        return
    await stream.command(
        f"conf set servopos.position_min {pos_min}\n".encode())
    await stream.command(
        f"conf set servopos.position_max {pos_max}\n".encode())
    print(f"  servopos restored to [{pos_min}, {pos_max}] "
          f"(joint parked at {position:+.6f}, inside it)")


async def cmd_check(controller, stream, args) -> dict:
    """Gates that must pass before any position gain is applied.

    Order matters.  Direction is proven before breakaway, because a breakaway
    number measured through an inverted loop is not wrong so much as
    meaningless -- and fault 39 is checked before both, because it makes every
    other reading read as infinite stiction.
    """
    bare = getattr(args, "bare", False)
    probe_torque = args.probe_torque
    if probe_torque is None:
        probe_torque = BARE_PROBE_TORQUE if bare else 0.35
    # A bare rotor reaches `stop_after` in a fraction of this; a joint carrying
    # an arm may not reach it at all, because the net accelerating torque is
    # what is left after breakaway and the inertia it works against is the
    # arm's.  A probe that runs out of time reports too little motion, which
    # `_verdict` reads as "never broke away" -- a stiction verdict caused by
    # the clock.  Overridable for exactly that case.
    probe_seconds = getattr(args, "probe_seconds", None)
    if probe_seconds is None:
        probe_seconds = BARE_PROBE_SECONDS if bare else 2.0
    probe_max = args.probe_max
    if probe_max <= PROBE_STEP:
        raise RuntimeError(
            f"--probe-max {probe_max} is at or under the {PROBE_STEP} Nm ramp "
            "increment, so the hunt has nowhere to go and every site would "
            "report 'no breakaway' -- which reads as binding (§7).")

    ratio = float(await _read_conf(stream, "motor_position.rotor_to_output_ratio"))
    pos_min = await _read_conf(stream, "servopos.position_min")
    pos_max = await _read_conf(stream, "servopos.position_max")
    state = await controller.query()
    position = state.values[R.POSITION]

    if bare:
        print("BARE mode: direction only, no breakaway gate")
        if ratio != 1.0:
            print(f"  ! rotor_to_output_ratio is {ratio}, not 1.0 -- with the "
                  "transmission off this should be 1.0 or the readings are "
                  "scaled by a reduction that is not physically there")
    print(f"ratio {ratio}   servopos [{pos_min}, {pos_max}]   position {position:+.4f}")
    print(f"bus {state.values[R.VOLTAGE]:.2f} V   {state.values[R.TEMPERATURE]:.0f} C")

    # Gate 1 -- servopos.  A rotor parked outside the window faults every
    # position command with 39, delivering zero torque, which then reads as a
    # seized transmission.  Clear the limits for the duration of the probes;
    # `ratio` sets the real ones afterward in output units.
    for bound, value in (("min", pos_min), ("max", pos_max)):
        if value.lower() != "nan":
            limit = float(value)
            if (bound == "min" and position < limit) or (bound == "max" and position > limit):
                print(f"  ! position {position:+.4f} is outside servopos.position_{bound}"
                      f" {limit} -- every position command would fault 39")
    print("  clearing servopos for the probes (RAM only)")
    await stream.command(b"conf set servopos.position_min NaN\n")
    await stream.command(b"conf set servopos.position_max NaN\n")

    # The reduction has to come from somewhere real.  Deriving it from
    # rotor_to_output_ratio silently yields 1.0 when `ratio` has not run yet,
    # which relabels rotor torque as output torque and turns the acceptance
    # check into a no-op that passes.  Refuse to guess.
    #
    # Resolved here rather than beside the breakaway gate that consumes it,
    # because the excursion budget below is stated at the joint and cannot be
    # converted without it -- and a stage that is going to refuse should refuse
    # before it moves the arm, not after the direction probes have run.
    reduction = None
    if not bare:
        explicit_reduction = getattr(args, "reduction", None)
        if explicit_reduction is not None:
            reduction = explicit_reduction
        elif ratio != 1.0:
            reduction = 1.0 / ratio
        else:
            raise RuntimeError(
                "cannot tell the reduction: rotor_to_output_ratio is 1.0, so "
                "either the transmission is off (use --bare) or `ratio` has not "
                "run yet. Pass --reduction N so breakaway can be reported in "
                "both frames.")

    frame = _Frame(ratio)
    excursion = await _excursion(args, stream, position, ratio, reduction)

    # Gate 2 -- direction.  Sustained rotation, not a breakaway transient: a
    # binding drive can recoil either way on release, so only a held velocity
    # is trustworthy.
    print("\ndirection (open loop, sustained rotation)")
    stop_after = BARE_STOP_AFTER_REV if bare else GEARED_STOP_AFTER_REV
    if excursion is not None:
        print(f"  excursion budget +/-{excursion.deg(excursion.budget):.2f} deg "
              f"at the joint from this pose ({excursion.source})")
        # Re-size the probe to fit the budget rather than relying on the guard
        # to catch it.  A probe that aborts has told you nothing about the
        # joint; a probe that was short enough to finish has.
        stop_after = min(stop_after,
                         frame.to_rotor_rev(excursion.budget * GATE_SHARE))
        if stop_after < 2 * PROBE_MOVE:
            raise RuntimeError(
                f"the excursion budget leaves the direction gate only "
                f"{stop_after:.4f} rotor rev to prove a sign in, against the "
                f"{PROBE_MOVE} rotor rev that counts as motion at all. A probe "
                "this short cannot tell direction from stiction. Either the "
                "joint has more room than --max-excursion says, or this axis "
                "has to have its direction proven bare (§4 step 5) before the "
                "transmission goes on.")
        print(f"  probe capped at {stop_after:.4f} rotor rev "
              f"= {stop_after * 360.0 / (reduction or 1.0):.2f} deg at the joint")
    # A bare rotor breaks away instantly and has nothing to creep against, so
    # it keeps the step probe.  Through a transmission the torque is ramped in
    # dwelling steps -- see GATE_RAMP_SECONDS and Finding 21.
    ramp = 0.0 if bare else GATE_RAMP_SECONDS
    if ramp:
        print(f"  ramping to {probe_torque:.3f} Nm at the rotor over {ramp:.0f} s "
              f"in {GATE_RAMP_STEPS} steps, then holding {probe_seconds:.0f} s")
    forward = await _open_loop(controller, probe_torque, probe_seconds, frame,
                               stop_after, excursion, ramp)
    reverse = await _open_loop(controller, -probe_torque, probe_seconds, frame,
                               stop_after, excursion, ramp)
    for result in (forward, reverse):
        note = "  [max_velocity limited]" if result["velocity_limited"] else ""
        if result.get("broke_away_during_ramp"):
            note += "  [broke away during the ramp, below full torque]"
        print(f"  {result['torque']:+.3f} Nm -> net {result['net_rev']:+7.3f} rev, "
              f"mean vel {result['mean_velocity']:+6.3f} rev/s, "
              f"|q| {result['mean_current']:5.2f} A{note}")

    # Only a probe that actually broke away says anything about sign.  A
    # direction that barely moved is a stiction reading, not a sign reading,
    # and judging polarity from it is how a binding joint gets misdiagnosed as
    # an inverted one.
    def _verdict(result, expected_sign):
        if abs(result["net_rev"]) < PROBE_MOVE:
            return None
        return math.copysign(1, result["net_rev"]) == expected_sign

    forward_ok = _verdict(forward, 1)
    reverse_ok = _verdict(reverse, -1)

    if forward_ok is None and reverse_ok is None:
        # Current flowing with no motion means the torque is real and the
        # output did not move under it; no current means commutation is not
        # producing any.  Those are different faults and the current separates
        # them (§7) -- but "the torque was real" is NOT "the joint is stuck".
        #
        # The breakaway hunt below has always said this properly and this gate
        # did not: a probe torque under the joint's breakaway produces exactly
        # this reading on a perfectly healthy drive, and it is the cheap
        # possibility, so it goes first.  Measured on J1 2026-08-15 with the
        # arm attached -- 24 Nm at the joint, symmetric current, zero motion,
        # and the tool called it binding.  The drive was fine; the probe was
        # 24 Nm against a breakaway that a bare J2 already put at 21-26.
        current = max(forward["mean_current"], reverse["mean_current"])
        at_joint = probe_torque * (reduction or 1.0)
        if current > 1.0:
            raise RuntimeError(
                f"neither direction moved at {probe_torque} Nm at the rotor "
                f"= {at_joint:.1f} Nm at the joint (|q| {current:.2f} A). "
                f"Current is flowing, so the torque is real and commutation is "
                f"working -- but that leaves TWO possibilities and this probe "
                f"cannot separate them:\n"
                f"  (1) the probe is under the joint's breakaway. Raise "
                f"--probe-torque and re-run. Check it against what the joint "
                f"has to carry: a bare HD-25 II broke away at 21-26 Nm on J2, "
                f"and a loaded one is higher.\n"
                f"  (2) the transmission is genuinely obstructed.\n"
                f"Rule out (1) first -- it costs one command, and (2) costs a "
                f"teardown (§5, §7).")
        raise RuntimeError(
            f"neither direction moved at {probe_torque} Nm at the rotor and "
            f"|q| is only {current:.2f} A -- no torque is reaching the motor. "
            f"Check the fault register and commutation, not the transmission.")

    if forward_ok is False or reverse_ok is False:
        culprit = forward if forward_ok is False else reverse
        raise RuntimeError(
            f"DIRECTION INVERTED: {culprit['torque']:+.3f} Nm moved "
            f"{culprit['net_rev']:+.3f} rev. A position loop closed around this "
            "is positive feedback. Fix per motor-commissioning.md §1 -- "
            "recalibrate the BARE motor; do not hand-edit phase_invert or the "
            "offset table.")

    if forward_ok is None or reverse_ok is None:
        stuck = "forward" if forward_ok is None else "reverse"
        raise RuntimeError(
            f"inconclusive: the {stuck} probe never broke away at "
            f"{probe_torque} Nm, so its sign proves nothing. Raise "
            "--probe-torque or clear the binding, then re-run.")
    print("  direction OK: +torque -> +position, both directions broke away")

    # Gate 3 -- breakaway.  Probe from several rotor positions and keep the
    # minimum, because harmonic-drive stiction varies a lot with position and a
    # single site can land in a tight spot.
    if bare:
        # Nothing to break away from, and the acceptance limit is expressed at
        # the output of a transmission that is not currently bolted on.
        print("\nbreakaway skipped (bare)")
        await _restore_servopos(controller, stream, pos_min, pos_max)
        return {"ratio": ratio, "breakaway_nm_output": None, "direction_ok": True}
    max_breakaway = getattr(args, "max_breakaway", BREAKAWAY_LIMIT_NM_INPUT)
    print(f"\nbreakaway (reduction {reduction:g}:1)")
    # The ceiling in both frames, before anything ramps.  A rotor-frame number
    # says nothing about whether it is safe for what is bolted to the output --
    # see PROBE_MAX.
    print(f"  ceiling {probe_max:.3f} Nm at the rotor "
          f"= {probe_max * reduction:.1f} Nm at the joint  (--probe-max)")
    samples = []
    nudge_span = GEARED_STOP_AFTER_REV
    site_span_deg = None
    if excursion is not None:
        # The furthest site sits at nudge_span x (PROBE_SITES - 1), not at
        # nudge_span -- the hops alternate but they also GROW, landing at 0,
        # +1x, -2x.  Dividing the share by that span is what makes SITE_SHARE
        # mean what it says: the sites occupy their half of the budget and the
        # probes and their stops have the other half.  Without it the outermost
        # site lands on the budget exactly and the first probe there trips the
        # guard, which is J4 at 27.21 deg against 25.
        nudge_span = min(nudge_span,
                         frame.to_rotor_rev(excursion.budget * SITE_SHARE
                                            / max(PROBE_SITES - 1, 1)))
        site_span_deg = nudge_span * (PROBE_SITES - 1) * 360.0 / reduction
        print(f"  sites spread over +/-{site_span_deg:.2f} deg at the joint "
              "(excursion-capped) -- the spread below is uniformity over THAT, "
              "not over the output revolution")
    for site in range(PROBE_SITES):
        if site:
            # Nudge to a fresh position so the next probe is independent.
            #
            # The direction alternates and the distance grows with it, so the
            # sites land at the anchor, one nudge either side of it, and so on
            # -- three distinct output positions spanning +/-nudge_span rather
            # than three same-signed hops that end up 3 nudges downrange.  On a
            # bare flange that walk was free; on the arm it is spent out of the
            # travel budget, and it was spent in one direction.
            #
            # What it costs is span: harmonic-drive stiction varies over the
            # output revolution (§5 saw 2x at 40 deg apart on J1), and a joint
            # whose budget is a few degrees cannot sample that far apart. The
            # sites are still independent in ROTOR angle, which is what the
            # cogging-dominated regime needs, but a breakaway taken this way
            # characterises the few degrees the arm allows and not the
            # revolution. Say so when reporting it.
            #
            # The hop is aimed at the ANCHOR, not taken from wherever the last
            # probe finished.  `_open_loop` stops after a distance measured from
            # its own start, so commanding `nudge_span * site` blindly adds the
            # residue every previous probe left behind -- and each probe leaves
            # PROBE_MOVE plus its stop.  Through 80:1 that residue is 0.2 deg at
            # the joint and invisible; at 5:1 it is 3.6 deg and compounds until
            # the sites are nowhere near where this comment claims.
            #
            # And it is driven at the gentlest torque known to move THIS joint,
            # not at the probe torque.  Repositioning is not a measurement, so
            # the only thing asked of it is that it arrive: overshoot is
            # distance spent out of the budget for nothing.  Site 0 has just
            # measured breakaway, so use it -- 1.5x is enough to clear the
            # scatter between sites without the surplus going into speed.  On
            # J4 that is 0.045 Nm against a 0.100 Nm probe, a 4.7x cut in the
            # net accelerating torque; the cap means a stiff joint, whose
            # breakaway already exceeds the probe torque, is unaffected.
            nudge_torque = probe_torque
            if samples:
                nudge_torque = min(probe_torque,
                                   max(samples) * NUDGE_BREAKAWAY_MARGIN)
            nudge_sign = 1 if site % 2 else -1
            span = nudge_span * site
            if excursion is not None:
                here = (await controller.query()).values[R.POSITION]
                drift = frame.to_rotor_rev(here - excursion.anchor)
                travel = nudge_sign * span - drift
                nudge_sign = 1 if travel >= 0 else -1
                span = abs(travel)
            if span > 0.0:
                # Longer than the old fixed 0.4 s, because the torque above is
                # deliberately close to breakaway and a hop that times out
                # short leaves the site somewhere other than where it is
                # reported to be.  `stop_after_rev` still ends it the moment it
                # arrives, so a joint that moves freely pays none of this.
                await _open_loop(controller, nudge_sign * nudge_torque,
                                 NUDGE_SECONDS, frame, span, excursion)
            if excursion is not None:
                here = (await controller.query()).values[R.POSITION]
                landed = frame.to_rotor_rev(here - excursion.anchor)
                print(f"  site {site} at {landed * 360.0 / reduction:+.2f} deg "
                      f"from the anchor (aimed "
                      f"{(1 if site % 2 else -1) * nudge_span * site * 360.0 / reduction:+.2f})")
        for sign in (1, -1):
            torque = await _breakaway(controller, sign, frame, probe_max,
                                      excursion)
            label = "+" if sign > 0 else "-"
            if torque is None:
                print(f"  site {site} {label}: no breakaway to {probe_max:.3f} Nm "
                      f"at the rotor = {probe_max * reduction:.1f} Nm at the joint")
                continue
            print(f"  site {site} {label}: {torque:.3f} Nm at rotor "
                  f"= {torque * reduction:.1f} Nm at output")
            samples.append(torque)

    if not samples:
        # Two very different things end up here, and the ceiling is the cheap
        # one to rule out first -- a --probe-max set below the drive's real
        # breakaway is indistinguishable from a seized transmission (§7).
        raise RuntimeError(
            f"never broke away up to {probe_max:.3f} Nm at the rotor "
            f"= {probe_max * reduction:.1f} Nm at the joint. Either the joint "
            "is genuinely stuck, or the ceiling is under its breakaway -- "
            "raise --probe-max before concluding anything mechanical.")
    low, high = min(samples), max(samples)
    spread = high / low if low > 0 else float("inf")
    print(f"  {len(samples)} probes: {low:.3f}-{high:.3f} Nm at rotor "
          f"= {low * reduction:.1f}-{high * reduction:.1f} Nm at output, "
          f"spread {spread:.2f}x")

    # Uniformity first -- it is the gate that does not depend on a datasheet.
    # Which uniformity statistic applies depends on whether the drive's stiction
    # is even the dominant term; see COGGING_FLOOR_NM_ROTOR.
    absolute = high - low
    if low < COGGING_FLOOR_NM_ROTOR:
        print(f"  breakaway is under {COGGING_FLOOR_NM_ROTOR} Nm at the rotor, so "
              "these probes are dominated by mj5208 cogging rather than by the "
              "drive -- judging spread in absolute Nm, not as a ratio")
        if absolute > ABS_SPREAD_LIMIT_NM:
            raise RuntimeError(
                f"BINDING: breakaway spans {absolute:.3f} Nm at the rotor "
                f"({low:.3f}-{high:.3f}), over the {ABS_SPREAD_LIMIT_NM} Nm "
                "limit. Too free for the ratio test to mean anything, but a "
                "spread this wide in absolute terms is still a local "
                "obstruction. Fix it mechanically -- gains measured against it "
                "describe the binding, not the joint.")
        print(f"  spread {absolute:.3f} Nm absolute (limit {ABS_SPREAD_LIMIT_NM} Nm) "
              f"-- {spread:.2f}x as a ratio, which is not diagnostic here")
    elif spread > BREAKAWAY_SPREAD_LIMIT:
        raise RuntimeError(
            f"BINDING: breakaway varies {spread:.1f}x across probe sites "
            f"({low:.3f}-{high:.3f} Nm at the rotor). Uniform friction is the "
            "drive's preload; a large spread is a local obstruction. Fix it "
            "mechanically -- gains measured against it describe the binding, "
            "not the joint.")
    else:
        print(f"  uniform to {spread:.2f}x (limit {BREAKAWAY_SPREAD_LIMIT}x) -- "
              "consistent with preload rather than an obstruction")

    if high > max_breakaway:
        raise RuntimeError(
            f"breakaway {high:.3f} Nm at the rotor exceeds the "
            f"{max_breakaway} Nm limit. NOTE: the default is a placeholder, "
            "not a measured spec -- check it against the drive's no-load "
            "starting torque, which is quoted at the INPUT, before treating "
            "this as a fault.")
    print(f"  magnitude OK against {max_breakaway} Nm at the rotor "
          "(verify against the drive datasheet)")
    await _restore_servopos(controller, stream, pos_min, pos_max)
    # site_span_deg goes in the record because it qualifies the spread figure
    # above: a uniformity number means "uniform over the angles that were
    # probed", and on a joint capped to a few degrees that is a much weaker
    # statement than the same number taken across a whole output revolution.
    return {"ratio": ratio, "reduction": reduction, "direction_ok": True,
            "breakaway_nm_rotor": [low, high],
            "breakaway_nm_output": [low * reduction, high * reduction],
            "breakaway_spread": spread,
            "breakaway_spread_nm": absolute,
            "cogging_dominated": low < COGGING_FLOOR_NM_ROTOR,
            "excursion_deg": (excursion.deg(excursion.budget)
                              if excursion else None),
            "site_span_deg": site_span_deg}


async def _read_offset_table(stream) -> list[float]:
    """The live commutation offset table, in electrical radians."""
    table = []
    for index in range(OFFSET_TABLE_LEN):
        table.append(float(await _read_conf(stream, f"motor.offset.{index}")))
    return table


def _harmonics(table: list[float], pole_pairs: int, count: int = 7):
    """Amplitude of each harmonic of the offset table, in mechanical degrees.

    The table spans one MECHANICAL revolution, so harmonic k is k cycles per
    revolution.  That separates the error sources, which is the whole point:

      k=1   once per revolution — magnet eccentricity / centering.  Moves when
            the magnet moves, so it is also the slip detector.
      k>=2  pole-to-pole variation and sensor nonlinearity.  Intrinsic to the
            motor and chip, so it should stay put across calibrations.

    Dividing by pole pairs converts electrical error to mechanical, which is
    the frame the joint specs are written in.
    """
    n = len(table)
    mean = sum(table) / n
    centered = [v - mean for v in table]
    out = []
    for k in range(1, count + 1):
        real = sum(centered[i] * math.cos(2 * math.pi * k * i / n) for i in range(n))
        imag = sum(centered[i] * math.sin(2 * math.pi * k * i / n) for i in range(n))
        amp_elec = 2.0 * math.hypot(real, imag) / n
        out.append((k, amp_elec, math.degrees(amp_elec / pole_pairs)))
    return mean, out


def _wrap(value: float) -> float:
    return (value + math.pi) % (2 * math.pi) - math.pi


async def cmd_caltable(controller, stream, args) -> dict:
    """Read the live offset table and report its harmonic content.

    Two things this answers that `fit_metric` does not:

      is the magnet bonded?   compare two calibrations of the same motor.  A
                              near-constant offset between them with the ripple
                              shape preserved means the table was displaced, not
                              corrupted -- the magnet moved (§8).
      is it mounted well?     total harmonic content in mechanical degrees,
                              gated against HARMONIC_LIMIT_DEG_MECH.  A bonded
                              magnet can still be tilted or off-axis, and the
                              bonded/moved test above cannot see that at all.

    The two questions are independent, and J4 is why they are both here: it
    passed the bond test at a shift/scatter ratio of 0.17 (J1's loose magnet was
    15) while carrying 11.8 deg of harmonic content, 10x the worst healthy
    joint.  Which harmonic dominates says which way it is mounted wrong:

      k=1 dominant    magnet off the AXIS OF ROTATION -- eccentricity.
      k>=2 dominant   the sensor's quadrature channels are unbalanced in gain
                      or off 90 deg in phase, which is what a TILTED magnet or
                      a wrong AIR GAP presents as.
    """
    await controller.set_stop()
    poles = int(float(await _read_conf(stream, "motor.poles")))
    pole_pairs = poles // 2
    table = await _read_offset_table(stream)
    mean, harmonics = _harmonics(table, pole_pairs)

    print(f"poles {poles} ({pole_pairs} pole pairs), {len(table)} entries over one "
          f"mechanical revolution")
    print(f"mean offset {mean:+.4f} rad elec")
    print("\nharmonic   amplitude          at the joint through N:")
    print("                              " + "".join(f"{n:>9}:1" for n in args.reductions))
    for k, amp_elec, amp_deg in harmonics:
        joint = "".join(f"{amp_deg * 60 / n:9.2f}'" for n in args.reductions)
        note = "  <- eccentricity" if k == 1 else ""
        print(f"  k={k}   {amp_elec:7.4f} rad = {amp_deg:6.3f} deg{joint}{note}")

    # Total content, RSS over the harmonics.  Each is an independent error
    # mechanism, so they add in quadrature rather than linearly, and the total
    # is what the joint actually sees.
    total_elec = math.hypot(*[amp for _, amp, _ in harmonics])
    total_deg = math.degrees(total_elec / pole_pairs)
    dominant_k, dominant_elec, _ = max(harmonics, key=lambda h: h[1])
    at_joint = "".join(f"{total_deg * 60 / n:9.2f}'" for n in args.reductions)
    print(f"\ntotal (RSS)  {total_elec:7.4f} rad = {total_deg:6.3f} deg{at_joint}")
    print(f"  dominant harmonic k={dominant_k} ({dominant_elec:.4f} rad)"
          f" -- {'off-axis / eccentric' if dominant_k == 1 else 'tilt or air gap'}")
    print("  reference: J3 0.45 deg, J2 1.20 deg healthy; J4 misaligned 11.79 deg")

    result = {"mean": mean, "pole_pairs": pole_pairs, "table": table,
              "harmonics": [{"k": k, "rad_elec": a, "deg_mech": d}
                            for k, a, d in harmonics],
              "total_rad_elec": total_elec, "total_deg_mech": total_deg,
              "dominant_k": dominant_k}

    # Collected rather than raised as they are found, so that every gate gets
    # to report and the table still gets saved.  A magnet can fail both.
    failures: list[str] = []

    if args.compare:
        with open(args.compare) as handle:
            previous = json.load(handle)
        previous_table = (previous["calibration"]["offset"]
                          if "calibration" in previous else previous["table"])
        if len(previous_table) != len(table):
            raise RuntimeError(f"table length mismatch: {len(previous_table)} vs {len(table)}")
        deltas = [_wrap(now - was) for was, now in zip(previous_table, table)]
        shift = sum(deltas) / len(deltas)
        spread = (sum((d - shift) ** 2 for d in deltas) / len(deltas)) ** 0.5
        shift_mech = math.degrees(abs(shift) / pole_pairs)
        print(f"\nvs {args.compare}:")
        print(f"  constant shift {shift:+.4f} rad elec  (sd {spread:.4f})")
        print(f"  = {shift_mech:.2f} deg of mechanical movement between encoder and rotor")
        result["shift_rad"] = shift
        result["shift_deg_mech"] = shift_mech
        # A rigidly bonded magnet reproduces its table.  A shift that dwarfs the
        # scatter around it is the signature of rigid-body displacement rather
        # than measurement noise.
        if abs(shift) > args.max_shift:
            failures.append(
                f"MAGNET MOVED: {shift_mech:.2f} deg between calibrations "
                f"({abs(shift):.3f} rad elec > {args.max_shift} limit). The bond "
                "is not holding. Re-seat and re-bond before going further -- see §8.")
        else:
            print(f"  OK: under the {args.max_shift} rad limit, magnet held position")

    # Deliberately NOT conditional on --compare.  It needs only the live table,
    # and it is the check that would have caught J4 on the first calibration
    # rather than after three of them plus a population comparison by hand.
    if args.max_harmonic_deg > 0:
        if total_deg > args.max_harmonic_deg:
            hint = ("the magnet is off the axis of rotation -- recentre it"
                    if dominant_k == 1 else
                    "the magnet is tilted or the air gap is wrong -- check that it "
                    "sits flat and that the gap is in the 1.5-2.5 mm band")
            failures.append(
                f"MAGNET MISALIGNED: {total_deg:.2f} deg of harmonic content "
                f"(limit {args.max_harmonic_deg:.2f}), dominated by k={dominant_k}, so "
                f"{hint}. Note this is NOT the loose-magnet fault: the bond can be "
                "perfect and this still fails, so a passing --compare does not clear "
                "it. Through this joint's reduction it is "
                + " / ".join(f"{total_deg * 60 / n:.1f}' at {n:g}:1"
                             for n in args.reductions) + " (§8).")
        else:
            print(f"\n  OK: {total_deg:.2f} deg harmonic content, under the "
                  f"{args.max_harmonic_deg:.2f} deg limit")

    # Saved before any raise: a table that fails a gate is precisely the one
    # worth keeping as evidence, and re-reading it costs another calibration.
    if args.save:
        with open(args.save, "w") as handle:
            json.dump(result, handle, indent=2)
        print(f"\nwrote {args.save}")

    if failures:
        raise RuntimeError("\n\n".join(failures))
    return result


async def cmd_encoder(controller, stream, args) -> dict:
    """Does the encoder actually track the rotor?  Hand-turn test, motor off.

    This is the check that has to come first, because every other diagnostic in
    this file trusts the position reading.  When the magnet is not rigidly
    coupled to the rotor, commutation is built on a reference that moves, and
    the result imitates a catalogue of mechanical faults it is not:

        varying stiction      commutation error changes as the magnet slips
        inverted direction    the offset happens to sit near half a pole
        seized transmission   the rotor detents and pole-slips instead of turning
        bad calibration       each run is a snapshot, valid until the next slip

    J1 read 0.18 deg while the shaft was turned a full revolution by hand.  The
    tell in the calibration logs is two runs of the same bare motor whose offset
    tables differ by a near-constant shift: same ripple shape, displaced.  That
    is movement between encoder and rotor, not a bad fit.
    """
    await controller.set_stop()
    print(f"Motor is de-energized. Turn the shaft BY HAND through at least one "
          f"full revolution each way during the next {args.seconds:.0f} s.")
    print("Starting in 3 s...")
    await asyncio.sleep(3.0)

    samples = []
    start = time.monotonic()
    while time.monotonic() - start < args.seconds:
        state = await controller.query()
        samples.append(state.values[R.POSITION])
        await asyncio.sleep(0.01)
    await controller.set_stop()

    span = max(samples) - min(samples)
    jump = max((abs(samples[i + 1] - samples[i]) for i in range(len(samples) - 1)),
               default=0.0)
    print(f"\n{len(samples)} samples   span {span:.4f} rev ({span * 360:.2f} deg)   "
          f"largest step {jump:.5f} rev")

    if span < args.min_span:
        raise RuntimeError(
            f"ENCODER NOT TRACKING: {span * 360:.2f} deg registered while the "
            f"rotor was turned by hand. The magnet is not rigidly coupled to "
            "the rotor -- this is mechanical, inside the motor, and nothing "
            "downstream (calibration, gains, the transmission) can compensate "
            "for it. Re-seat and re-bond the magnet before anything else.")
    print(f"encoder OK: tracked {span:.3f} rev")
    return {"span_rev": span}


async def cmd_ratio(controller, stream, args) -> dict:
    """Move the reduction onto the controller and restate servopos in output
    revolutions.

    Once this lands, moteus reports and accepts position, velocity, accel AND
    torque in joint units.  src/config.py still does the reduction in Python
    against motor revolutions, so the two will stack until that file is
    converted -- see motor-commissioning.md §3.
    """
    ratio = 1.0 / args.reduction
    await stream.command(f"conf set motor_position.rotor_to_output_ratio {ratio}\n".encode())
    await stream.command(f"conf set servopos.position_min {args.position_min}\n".encode())
    await stream.command(f"conf set servopos.position_max {args.position_max}\n".encode())

    state = await controller.query()
    print(f"reduction {args.reduction}:1 -> rotor_to_output_ratio {ratio}")
    print(f"servopos [{args.position_min}, {args.position_max}] output rev")
    print(f"position now reads {state.values[R.POSITION]:+.6f} output rev")
    print("staged in RAM -- run `write` to persist")
    return {"ratio": ratio}


async def _step(controller, kp, kd, amplitude, settle_band, max_torque,
                seconds=2.0, excursion: _Excursion | None = None):
    """One step response.  Returns rise/overshoot/settle/steady-state error.

    Gains are applied as kp_scale/kd_scale against the configured kp/kd so the
    sweep never has to write config between points -- config writes are slow
    and a sweep that mutates config is much harder to abort cleanly.

    The step is taken from wherever the joint is now and is not returned, so
    the caller owns the drift: `sweep` and `ki` both alternate the sign of
    `amplitude` between points to keep it oscillating about one pose.
    """
    await controller.set_stop()
    await asyncio.sleep(0.3)
    state = await controller.query()
    start = state.values[R.POSITION]
    target = start + amplitude
    if excursion is not None:
        excursion.refuse_target(target, f"step kp_scale={kp} kd_scale={kd}")

    samples = []
    t0 = time.monotonic()
    deadline = t0 + seconds
    while time.monotonic() < deadline:
        state = await controller.set_position(
            position=target, velocity=0.0,
            kp_scale=kp, kd_scale=kd,
            maximum_torque=max_torque,
            query=True)
        await _guard(state, f"step kp_scale={kp} kd_scale={kd}")
        if excursion is not None:
            # Overshoot, a runaway gain and a joint that gets pushed rather
            # than driven all land outside the budget without the target ever
            # having been outside it, so the refusal above is not enough.
            await excursion.verify(controller, state.values[R.POSITION],
                                   f"step kp_scale={kp} kd_scale={kd}")
        samples.append((time.monotonic() - t0,
                        state.values[R.POSITION],
                        state.values[R.TORQUE]))
        await asyncio.sleep(0.005)
    await controller.set_stop()
    await asyncio.sleep(0.3)

    band = settle_band * abs(amplitude)
    rise = next((t for t, p, _ in samples
                 if abs(p - start) >= 0.9 * abs(amplitude)), None)
    peak = max((abs(p - start) for _, p, _ in samples), default=0.0)
    overshoot = max(0.0, (peak - abs(amplitude)) / abs(amplitude)) if amplitude else 0.0
    settle = None
    for index in range(len(samples) - 1, -1, -1):
        if abs(samples[index][1] - target) > band:
            settle = samples[index + 1][0] if index + 1 < len(samples) else None
            break
    else:
        settle = samples[0][0] if samples else None
    final = samples[-1][1] if samples else start
    return {
        "kp_scale": kp, "kd_scale": kd,
        "rise_s": rise, "overshoot": overshoot, "settle_s": settle,
        "steady_state_err_rev": target - final,
        "peak_torque": max((abs(q) for _, _, q in samples), default=0.0),
    }


async def cmd_sweep(controller, stream, args) -> dict:
    """Step-response sweep over kp/kd scales.

    Runs the direction gate first and refuses to continue if it fails -- the
    whole reason this file is structured in stages.

    The sign of the step alternates between points, as `ki` does and for the
    same reason: `_step` commands `start + amplitude` and never returns, so N
    same-signed points drift N*amplitude.  At the default 15 points and 0.01
    output rev that was 54 deg of one-way walk, which a bare flange absorbs and
    an arm does not.  It costs a little comparability -- consecutive points now
    approach from opposite directions, and friction is not perfectly symmetric
    -- which is the cheaper of the two prices.
    """
    print("=== gate ===")
    gate = await cmd_check(controller, stream, args)

    kp = float(await _read_conf(stream, "servo.pid_position.kp"))
    kd = float(await _read_conf(stream, "servo.pid_position.kd"))
    print(f"\n=== sweep === base kp {kp} kd {kd}, step +/-{args.amplitude} output rev")

    # Anchored where the sweep starts rather than reusing the gate's, so the
    # budget is not already part-spent by the probes that just ran.
    state = await controller.query()
    excursion = await _excursion(args, stream, state.values[R.POSITION],
                                 gate["ratio"], gate.get("reduction"))

    points = [(kp_scale, kd_scale)
              for kp_scale in args.kp_scales
              for kd_scale in args.kd_scales]

    results = []
    for index, (kp_scale, kd_scale) in enumerate(points):
        amplitude = args.amplitude if index % 2 == 0 else -args.amplitude
        result = await _step(controller, kp_scale, kd_scale,
                             amplitude, args.settle_band, args.max_torque,
                             excursion=excursion)
        result["amplitude"] = amplitude
        results.append(result)
        rise = f"{result['rise_s']:.3f}" if result["rise_s"] else "  -  "
        settle = f"{result['settle_s']:.3f}" if result["settle_s"] else "  -  "
        # Saturation masks kp (see motor-commissioning.md §5): once
        # kp * step exceeds the torque ceiling the move is torque-limited,
        # raising kp changes nothing, and the extra kd only slows it down.
        # A saturated row is not evidence about that gain.
        saturated = result["peak_torque"] >= 0.98 * args.max_torque
        result["saturated"] = saturated
        print(f"  kp x{kp_scale:<5.2f} kd x{kd_scale:<5.2f}  "
              f"step {amplitude:+.4f}  "
              f"rise {rise}s  overshoot {result['overshoot']*100:5.1f}%  "
              f"settle {settle}s  sse {result['steady_state_err_rev']:+.5f} rev  "
              f"peak torque {result['peak_torque']:.2f}"
              f"{'  SATURATED' if saturated else ''}")

    # Cheapest useful ranking: settle time among points that stay under the
    # overshoot budget.  Overshoot on a camera axis shows up directly in frame,
    # so it is a constraint rather than something to trade against speed.
    # A residual error that scales as 1/kp is friction, not a soft gain: the
    # joint stops as soon as kp*error falls below the breakaway torque, so
    # sse*kp is an estimate of that torque and is constant across the sweep.
    # Reporting it turns a table of disappointing numbers into one number that
    # says what is actually limiting the joint.
    implied = sorted(abs(r["steady_state_err_rev"]) * kp * r["kp_scale"]
                     for r in results if r["steady_state_err_rev"])
    if implied:
        friction = implied[len(implied) // 2]
        print(f"\nimplied friction torque (median sse x kp): {friction:.1f} Nm")
        print("  resting error is friction/kp, so it shrinks only as kp rises:")
        for scale in sorted({r["kp_scale"] for r in results}):
            arcmin = (friction / (kp * scale)) * 360.0 * 60.0
            print(f"    kp x{scale:<5.2f} = {kp*scale:9.0f} -> {arcmin:6.2f} arcmin at the joint")
        print("  an integral term removes this deadband outright; kp alone only "
              "divides it")

    rejected = {"overshoot": 0, "never settled": 0, "torque saturated": 0}
    usable = []
    for r in results:
        if r["overshoot"] > args.max_overshoot:
            rejected["overshoot"] += 1
        elif r.get("saturated"):
            rejected["torque saturated"] += 1
        elif r["settle_s"] is None:
            rejected["never settled"] += 1
        else:
            usable.append(r)
    if usable:
        best = min(usable, key=lambda r: r["settle_s"])
        print(f"\nbest under {args.max_overshoot*100:.0f}% overshoot: "
              f"kp x{best['kp_scale']} kd x{best['kd_scale']} -> "
              f"kp {kp*best['kp_scale']:.1f} kd {kd*best['kd_scale']:.2f}")
    else:
        best = None
        # Saying only "nothing qualified" hides which constraint bit, and they
        # call for completely different fixes.
        why = ", ".join(f"{n} {reason}" for reason, n in rejected.items() if n)
        print(f"\nno usable point -- rejected: {why}")
        if rejected["never settled"] or rejected["torque saturated"]:
            print("  'never settled' with zero overshoot means friction parked it "
                  "short of target, not that the loop is unstable")

    if args.out:
        with open(args.out, "w") as handle:
            json.dump({"base_kp": kp, "base_kd": kd, "results": results}, handle, indent=2)
        print(f"wrote {args.out}")
    return {"results": results, "best": best}


def _arcmin(rev: float) -> float:
    """Output revolutions to arcmin at the joint."""
    return abs(rev) * 360.0 * 60.0


async def cmd_ki(controller, stream, args) -> dict:
    """Step `ki`/`ilimit` and report resting error and overshoot at each point.

    Separate from `sweep` because moteus has no `ki_scale`.  kp and kd can be
    scaled per-command, which is what lets `sweep` run 15 points without
    touching config; ki and ilimit exist only in config, so every point here
    costs a `conf set`.  RAM only -- a power cycle is still the undo.

    What the study is for, in the order the findings landed:

      resting error   friction leaves a deadband of breakaway/kp that kp only
                      divides.  ki removes it outright -- J1 12.88' -> 0.68',
                      J2 14.20' -> 0.68' (§4b).
      ilimit          has to CLEAR breakaway or the integrator cannot reach far
                      enough to break stiction.  Measured on J2: ilimit 20
                      against a 21.6 Nm breakaway cost 3.9x the resting error,
                      while 35 / 50 / 70 were indistinguishable.  It is a
                      threshold, not a gradient -- clear breakaway and stop.
      overshoot       the cost.  It scales with ki/kp, not with ki, which is why
                      J2's ki 30000 was clean at kp 25600 (ratio 1.17) and gave
                      3.8% on J3 at kp 12800 (ratio 2.34).  **ki does not port
                      between joints; ki/kp does** -- so this prints the ratio
                      beside every row.

    Two departures from how J2's and J3's tables were taken, both because those
    were bare flanges and this joint is on the arm:

      the sign alternates between repeats, so the joint oscillates about its
      start pose instead of walking off it -- `_step` commands `start +
      amplitude` and never returns, so N same-signed points drift N*amplitude.
      On a surveyed joint that drift is spent out of the travel budget.

      peak torque and saturation are recorded per point.  The integrator adds
      torque on top of kp*error, so a ki that helps the resting error can put
      the point into the ceiling, and a saturated row says nothing about the
      gain (§5).

    Assumes `check` has passed on this power cycle: this closes a position loop,
    and the whole reason for the gate is that an inverted plant makes that
    positive feedback.
    """
    kp = float(await _read_conf(stream, "servo.pid_position.kp"))
    kd = float(await _read_conf(stream, "servo.pid_position.kd"))
    was_ki = await _read_conf(stream, "servo.pid_position.ki")
    was_ilimit = await _read_conf(stream, "servo.pid_position.ilimit")

    if kp <= 0:
        raise RuntimeError(
            f"servo.pid_position.kp is {kp}: with no proportional term there is "
            "no deadband for ki to remove, and ki/kp -- the quantity that ports "
            "between joints -- is undefined. Run `sweep` and choose kp first.")

    ilimits = args.ilimit
    if len(ilimits) == 1:
        ilimits = ilimits * len(args.ki)
    elif len(ilimits) != len(args.ki):
        raise RuntimeError(
            f"--ilimit takes either one value to apply to every point or one "
            f"per --ki ({len(args.ki)}); got {len(ilimits)}.")

    ratio = float(await _read_conf(stream, "motor_position.rotor_to_output_ratio"))
    state = await controller.query()
    # Alternating repeats keep this stage near where it started, but a ki that
    # winds up drives past the target rather than to it, and an ilimit sized
    # against a breakaway that has since risen can hold it there. Cap it.
    excursion = await _excursion(args, stream, state.values[R.POSITION], ratio,
                                 None if ratio == 1.0 else 1.0 / ratio)
    print(f"=== ki === kp {kp} kd {kd}, step +/-{args.amplitude} output rev, "
          f"{args.repeats} repeats, ceiling {args.max_torque} Nm")
    print(f"position {state.values[R.POSITION]:+.6f}   "
          f"bus {state.values[R.VOLTAGE]:.2f} V   "
          f"{state.values[R.TEMPERATURE]:.0f} C")
    print(f"restoring ki {was_ki} / ilimit {was_ilimit} when done")
    print("this closes a position loop -- `check` must have passed on this "
          "power cycle\n")

    results = []
    try:
        for ki, ilimit in zip(args.ki, ilimits):
            # An ilimit with no ki does nothing; recording it as anything else
            # makes the row look like it tested a limit that was never in play.
            if ki == 0:
                ilimit = 0
            await stream.command(
                f"conf set servo.pid_position.ki {ki}\n".encode())
            await stream.command(
                f"conf set servo.pid_position.ilimit {ilimit}\n".encode())

            steps = []
            for repeat in range(args.repeats):
                # Alternate, so the joint stays where it started.
                amplitude = args.amplitude if repeat % 2 == 0 else -args.amplitude
                steps.append(await _step(controller, 1.0, 1.0, amplitude,
                                         args.settle_band, args.max_torque,
                                         excursion=excursion))

            arcmin_all = [_arcmin(s["steady_state_err_rev"]) for s in steps]
            arcmin_mean = sum(arcmin_all) / len(arcmin_all)
            overshoot_max = max(s["overshoot"] for s in steps)
            peak_torque = max(s["peak_torque"] for s in steps)
            rises = [s["rise_s"] for s in steps if s["rise_s"] is not None]
            saturated = peak_torque >= 0.98 * args.max_torque
            row = {
                "ki": ki,
                "ilimit": ilimit,
                "ki_over_kp": ki / kp if kp else None,
                "amplitude": args.amplitude,
                "repeats": args.repeats,
                "arcmin_all": arcmin_all,
                "arcmin_mean": arcmin_mean,
                "overshoot_max": overshoot_max,
                "rise_s_mean": sum(rises) / len(rises) if rises else None,
                "peak_torque": peak_torque,
                "saturated": saturated,
                "steps": steps,
            }
            results.append(row)
            rise = f"{row['rise_s_mean']:.3f}" if row["rise_s_mean"] else "  -  "
            print(f"  ki {ki:<7g} ilimit {ilimit:<5g} ki/kp {row['ki_over_kp']:5.2f}  "
                  f"resting {arcmin_mean:6.2f}' "
                  f"({min(arcmin_all):.2f}-{max(arcmin_all):.2f})  "
                  f"overshoot {overshoot_max*100:5.2f}%  rise {rise}s  "
                  f"peak {peak_torque:.1f} Nm"
                  f"{'  SATURATED' if saturated else ''}")
    finally:
        # Leave the controller in the state it was found in, including after an
        # abort -- a half-applied ki is the kind of thing that then goes to
        # flash on somebody else's `write`.
        await controller.set_stop()
        await stream.command(
            f"conf set servo.pid_position.ki {was_ki}\n".encode())
        await stream.command(
            f"conf set servo.pid_position.ilimit {was_ilimit}\n".encode())

    # Rank on resting error, but only among points that stay inside the
    # overshoot budget: overshoot on a camera axis shows up directly in frame,
    # so it is a constraint and not something to trade against accuracy.  J2
    # rejected ki 100000 on 0.7% despite it having the better number.
    usable = [r for r in results
              if r["overshoot_max"] <= args.max_overshoot and not r["saturated"]]
    best = min(usable, key=lambda r: r["arcmin_mean"]) if usable else None
    if best:
        print(f"\nbest under {args.max_overshoot*100:.0f}% overshoot: "
              f"ki {best['ki']:g} ilimit {best['ilimit']:g} "
              f"-> {best['arcmin_mean']:.2f}' resting, "
              f"{best['overshoot_max']*100:.2f}% overshoot")
        print(f"  ki/kp {best['ki_over_kp']:.2f} is the quantity that ports to "
              "another joint -- carry the ratio, not the ki")
    else:
        rejected = sum(1 for r in results if r["overshoot_max"] > args.max_overshoot)
        print(f"\nno usable point -- {rejected} over the overshoot budget, "
              f"{sum(1 for r in results if r['saturated'])} torque saturated")

    # The threshold this study exists to find: the point where ilimit stops
    # clearing breakaway.  Only sayable if the rows differ in ilimit.
    if len({r["ilimit"] for r in results if r["ki"]}) > 1:
        print("  rows differ in ilimit -- compare them against the measured "
              "breakaway from `check`, not against each other (§4b)")

    if args.out:
        with open(args.out, "w") as handle:
            json.dump({"base_kp": kp, "base_kd": kd, "results": results},
                      handle, indent=2)
        print(f"wrote {args.out}")
    return {"results": results, "best": best}


async def cmd_write(controller, stream, args) -> dict:
    """Persist staged RAM config to flash.

    `conf write` persists everything currently staged, not just what you
    touched -- so anything left half-set from an aborted stage goes to flash
    too.  Check the readback below before power-cycling.
    """
    await controller.set_stop()
    await stream.command(b"conf write\n")
    print("conf write done. Readback:")
    for key in ("motor_position.rotor_to_output_ratio",
                "servopos.position_min", "servopos.position_max",
                "servo.pid_position.kp", "servo.pid_position.kd",
                "servo.pid_position.ki", "servo.pid_position.ilimit",
                "servo.max_voltage", "servo.max_velocity",
                "motor.phase_invert"):
        print(f"  {key} = {await _read_conf(stream, key)}")
    return {}


async def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--id", type=int, required=True, help="moteus target id")
    parser.add_argument("--probe-torque", type=float, default=None,
                        help="open-loop torque for the direction check (Nm); "
                             f"defaults to 0.35 geared, {BARE_PROBE_TORQUE} bare")
    # Top level rather than on `check`, because `sweep` runs the same gate and
    # must respect the same ceiling -- a sweep that probes harder than the
    # operator allowed is the flag not working.
    parser.add_argument("--probe-max", type=float, default=PROBE_MAX,
                        help="ROTOR Nm ceiling for the breakaway hunt "
                             f"(default {PROBE_MAX}). Through a reduction this "
                             "is N times larger at the joint -- at 80:1 the "
                             f"default is {PROBE_MAX * 80:.0f} joint Nm. Set it "
                             "against what is bolted to the output, not against "
                             "the motor")
    # Top level for the same reason --probe-max is: `sweep` runs `check`'s
    # probes and `ki` closes a loop, so all three move the joint and all three
    # have to answer to one budget.
    parser.add_argument("--max-excursion", type=float, default=None,
                        help="DEGREES at the joint that a stage may walk from "
                             "the pose it starts in, before it aborts. "
                             "Defaults to half the joint's travel from "
                             "config.py (surveyed where a survey exists). 0 "
                             "disables the cap, which is what a joint that can "
                             "spin freely wants; --bare is exempt already")
    # Top level, like --probe-max and for the same reason: `sweep` runs this
    # gate, so a limit only `check` accepts is a limit `sweep` cannot clear.
    #
    # The default is a placeholder and says so when it fires.  It is a
    # datasheet-shaped number -- harmonic-drive no-load starting torque, quoted
    # at the INPUT -- and that describes a BARE drive.  Once an arm is bolted
    # to the output the probe measures the drive's preload plus the joint's
    # bearings, which no drive datasheet covers.  J1 loaded reads 0.300-0.400
    # against J2's 0.260-0.320 bare, and the honest acceptance test on a loaded
    # joint is the uniformity gate above, not this magnitude.
    parser.add_argument("--max-breakaway", type=float,
                        default=BREAKAWAY_LIMIT_NM_INPUT,
                        help="Nm at the ROTOR that breakaway may not exceed. "
                             f"Default {BREAKAWAY_LIMIT_NM_INPUT} is a "
                             "PLACEHOLDER for a bare drive's no-load starting "
                             "torque. A joint carrying a load will exceed it "
                             "legitimately — raise it and lean on the "
                             "uniformity gate instead")
    parser.add_argument("--probe-seconds", type=float, default=None,
                        help="how long to hold each direction probe (s); "
                             f"defaults to 2.0 geared, {BARE_PROBE_SECONDS} "
                             "bare. Raise it on a joint whose inertia is the "
                             "arm rather than a flange — a probe that runs out "
                             "of time reads as one that never broke away")
    parser.add_argument("--sim", action="store_true",
                        help="run against sim.py — no bus, nothing moves. "
                             "Rehearses the sequence and the guards, not the "
                             "plant: the simulated gains are not the joint's")
    sub = parser.add_subparsers(dest="stage", required=True)

    p_caltable = sub.add_parser("caltable", help="offset-table harmonics; compare "
                                                 "two calibrations for magnet slip")
    p_caltable.add_argument("--compare", help="previous moteus-cal-*.log or a "
                                              "--save file, to diff against")
    p_caltable.add_argument("--max-shift", type=float, default=0.15,
                            help="rad elec of constant shift allowed between "
                                 "calibrations before the magnet is judged loose")
    p_caltable.add_argument("--reductions", type=float, nargs="+",
                            default=[80.0, 5.0, 1.0],
                            help="reductions to project the error through")
    p_caltable.add_argument("--max-harmonic-deg", type=float,
                            default=HARMONIC_LIMIT_DEG_MECH,
                            help="total harmonic content allowed, MECHANICAL "
                                 "degrees RSS over k=1..7. Catches a magnet "
                                 "that is bonded but tilted / off-axis / at the "
                                 "wrong air gap, which --compare cannot see. "
                                 "0 disables")
    p_caltable.add_argument("--save", help="write the table + harmonics as JSON")

    p_encoder = sub.add_parser("encoder", help="hand-turn test: does the encoder "
                                               "track the rotor?")
    p_encoder.add_argument("--seconds", type=float, default=30.0)
    p_encoder.add_argument("--min-span", type=float, default=0.5,
                           help="rev the encoder must register to pass")

    p_check = sub.add_parser("check", help="fault / direction / breakaway gates")
    p_check.add_argument("--bare", action="store_true",
                         help="transmission is OFF: direction gate only, small "
                              "probe torque, no breakaway acceptance check")
    p_check.add_argument("--reduction", type=float, default=None,
                         help="N in N:1. Required when rotor_to_output_ratio is "
                              "still 1.0, so breakaway is reported in both frames")

    p_ratio = sub.add_parser("ratio", help="set rotor_to_output_ratio + servopos")
    p_ratio.add_argument("--reduction", type=float, required=True,
                         help="N in N:1, e.g. 80 for the HD-25 II")
    p_ratio.add_argument("--position-min", type=float, required=True,
                         help="output revolutions")
    p_ratio.add_argument("--position-max", type=float, required=True,
                         help="output revolutions")

    p_sweep = sub.add_parser("sweep", help="step-response sweep over kp/kd")
    p_sweep.add_argument("--amplitude", type=float, default=0.01,
                         help="step size in output rev")
    p_sweep.add_argument("--kp-scales", type=float, nargs="+",
                         default=[0.25, 0.5, 1.0, 2.0, 4.0])
    p_sweep.add_argument("--kd-scales", type=float, nargs="+",
                         default=[0.5, 1.0, 2.0])
    p_sweep.add_argument("--max-overshoot", type=float, default=0.05)
    # Explicit rather than the controller default: once `ratio` has run this is
    # in JOINT Nm, and the configured default is high enough to hurt the drive.
    p_sweep.add_argument("--max-torque", type=float, required=True,
                         help="ceiling per step, in the same units the "
                              "controller is currently using (joint Nm once "
                              "rotor_to_output_ratio is set)")
    p_sweep.add_argument("--settle-band", type=float, default=0.02,
                         help="fraction of the step counted as settled")
    p_sweep.add_argument("--out", help="write sweep results as JSON")

    p_ki = sub.add_parser("ki", help="step ki/ilimit; resting error vs overshoot")
    p_ki.add_argument("--ki", type=float, nargs="+",
                      default=[0, 10000, 30000, 100000],
                      help="ki values to step through")
    p_ki.add_argument("--ilimit", type=float, nargs="+", required=True,
                      help="one value for every point, or one per --ki. In the "
                           "same units the controller is currently using (joint "
                           "Nm once rotor_to_output_ratio is set). Must CLEAR "
                           "the breakaway measured by `check` or the integrator "
                           "cannot break stiction")
    p_ki.add_argument("--amplitude", type=float, default=0.002,
                      help="step size in output rev; the sign alternates "
                           "between repeats so the joint does not walk")
    p_ki.add_argument("--repeats", type=int, default=4,
                      help="steps per point. One reading is not a measurement: "
                           "J2 saw a single 11.42' outlier that did not "
                           "reproduce in three further attempts")
    p_ki.add_argument("--max-overshoot", type=float, default=0.05)
    p_ki.add_argument("--max-torque", type=float, required=True,
                      help="ceiling per step, same units as --ilimit")
    p_ki.add_argument("--settle-band", type=float, default=0.02,
                      help="fraction of the step counted as settled")
    p_ki.add_argument("--out", help="write results as JSON")

    sub.add_parser("write", help="conf write + readback")

    args = parser.parse_args()

    controller = moteus.Controller(id=args.id, query_resolution=_query_resolution())
    stream = moteus.Stream(controller)
    await controller.set_stop()
    try:
        handler = {"caltable": cmd_caltable, "encoder": cmd_encoder,
                   "check": cmd_check, "ratio": cmd_ratio,
                   "sweep": cmd_sweep, "ki": cmd_ki,
                   "write": cmd_write}[args.stage]
        await handler(controller, stream, args)
    except RuntimeError as exc:
        await controller.set_stop()
        raise SystemExit(f"\nSTOPPED: {exc}")
    finally:
        await controller.set_stop()


if __name__ == "__main__":
    asyncio.run(main())
