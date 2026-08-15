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
    python3 tune.py --id 1 write        # persist whatever is staged in RAM

Nothing here writes flash except `write`.  Every other stage stages values in
RAM, so a power cycle is always the undo.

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
import time

import moteus

R = moteus.Register

# Open-loop probe.  All of these are ROTOR-referenced and stay that way --
# _Frame converts them into whatever units the controller is currently using.
# The motor's own limits do not change when a transmission is bolted on, so
# this is the frame that stays meaningful across joints and across `ratio`.
PROBE_STEP = 0.005        # rotor Nm increment while hunting for breakaway
PROBE_DWELL = 0.30        # s to hold each increment
PROBE_MAX = 0.60          # rotor Nm ceiling for the hunt
PROBE_MOVE = 0.05         # rotor rev of motion that counts as "it broke away"

# A bare rotor has no transmission to push through, so it needs a fraction of
# the torque and moves far more per unit of it -- J1 bare spun 2.76 rev on
# 0.03 Nm.  Probing a bare motor at geared torques just accelerates it into the
# regeneration problem in §2.
# 0.05 Nm is not reliably above mj5208 cogging -- measured on J1, a probe from
# inside a detent moved 0.016 rev and proved nothing, while the other direction
# broke away cleanly from the same spot.  0.10 escapes it from any position.
BARE_PROBE_TORQUE = 0.10
BARE_PROBE_SECONDS = 1.0
# Stop the bare probe once it has turned this far -- enough to read the sign
# unambiguously, short of the speeds a free rotor reaches in a full second.
BARE_STOP_AFTER_REV = 0.5
# Same idea through a transmission.  Generous next to PROBE_MOVE so the sign is
# never in doubt, but still a hard stop -- a healthy 80:1 drive turns 2 rotor
# rev into 0.025 output rev, so this costs nothing and bounds the speed.
GEARED_STOP_AFTER_REV = 2.0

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
TEMP_ABORT = 70.0

# Position-dependent stiction means a single probe can land in a tight spot and
# read high.  Probe from several rotor positions and take the minimum.
PROBE_SITES = 3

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


async def _open_loop(controller, torque: float, seconds: float, frame: _Frame,
                     stop_after_rev: float | None = None):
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
    await asyncio.sleep(0.3)
    state = await controller.query()
    start = state.values[R.POSITION]
    velocities, currents = [], []
    limited = False
    last = start
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        state = await controller.set_position(
            position=math.nan, velocity=0.0,
            kp_scale=0.0, kd_scale=0.0,
            feedforward_torque=frame.torque(torque),
            maximum_torque=frame.torque(abs(torque) + 0.05),
            query=True)
        await _guard(state, f"open loop {torque:+.3f} Nm rotor")
        if state.values[R.FAULT] == LIMIT_MAX_VELOCITY:
            limited = True
        velocities.append(state.values[R.VELOCITY])
        currents.append(abs(state.values[R.Q_CURRENT]))
        last = state.values[R.POSITION]
        if (stop_after_rev is not None
                and abs(frame.to_rotor_rev(last - start)) >= stop_after_rev):
            break
        await asyncio.sleep(0.01)
    await controller.set_stop()
    await asyncio.sleep(0.3)
    return {
        "torque": torque,
        "net_rev": frame.to_rotor_rev(last - start),
        "mean_velocity": frame.to_rotor_rev(
            sum(velocities) / len(velocities)) if velocities else 0.0,
        "mean_current": sum(currents) / len(currents) if currents else 0.0,
        "velocity_limited": limited,
    }


async def _breakaway(controller, sign: int, frame: _Frame) -> float | None:
    """Ramp open-loop torque until the output moves.

    Returns the breakaway torque in ROTOR Nm, or None if it never moved within
    PROBE_MAX.  All thresholds here are rotor-referenced; `frame` puts them in
    whatever units the controller currently wants.
    """
    await controller.set_stop()
    await asyncio.sleep(0.25)
    state = await controller.query()
    start = state.values[R.POSITION]
    torque = 0.0
    while torque < PROBE_MAX - 1e-9:
        torque += PROBE_STEP
        deadline = time.monotonic() + PROBE_DWELL
        while time.monotonic() < deadline:
            state = await controller.set_position(
                position=math.nan, velocity=0.0,
                kp_scale=0.0, kd_scale=0.0,
                feedforward_torque=frame.torque(sign * torque),
                maximum_torque=frame.torque(PROBE_MAX + 0.05),
                query=True)
            await _guard(state, "breakaway probe")
            moved = abs(frame.to_rotor_rev(state.values[R.POSITION] - start))
            if moved > PROBE_MOVE:
                await controller.set_stop()
                return torque
            await asyncio.sleep(0.01)
    await controller.set_stop()
    return None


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
    probe_seconds = BARE_PROBE_SECONDS if bare else 2.0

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

    # Gate 2 -- direction.  Sustained rotation, not a breakaway transient: a
    # binding drive can recoil either way on release, so only a held velocity
    # is trustworthy.
    print("\ndirection (open loop, sustained rotation)")
    stop_after = BARE_STOP_AFTER_REV if bare else GEARED_STOP_AFTER_REV
    frame = _Frame(ratio)
    forward = await _open_loop(controller, probe_torque, probe_seconds, frame, stop_after)
    reverse = await _open_loop(controller, -probe_torque, probe_seconds, frame, stop_after)
    for result in (forward, reverse):
        note = "  [max_velocity limited]" if result["velocity_limited"] else ""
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
        # Current flowing with no motion means the torque is real but the
        # output is stuck; no current means commutation is not producing any.
        current = max(forward["mean_current"], reverse["mean_current"])
        raise RuntimeError(
            f"neither direction broke away at {probe_torque} Nm "
            f"(|q| {current:.2f} A). "
            + ("Current is flowing, so the torque is real -- the transmission is "
               "binding." if current > 1.0 else
               "No current -- check the fault register and commutation."))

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
        return {"ratio": ratio, "breakaway_nm_output": None, "direction_ok": True}
    # The reduction has to come from somewhere real.  Deriving it from
    # rotor_to_output_ratio silently yields 1.0 when `ratio` has not run yet,
    # which relabels rotor torque as output torque and turns the acceptance
    # check into a no-op that passes.  Refuse to guess.
    explicit_reduction = getattr(args, "reduction", None)
    max_breakaway = getattr(args, "max_breakaway", BREAKAWAY_LIMIT_NM_INPUT)
    if explicit_reduction is not None:
        reduction = explicit_reduction
    elif ratio != 1.0:
        reduction = 1.0 / ratio
    else:
        raise RuntimeError(
            "cannot tell the reduction: rotor_to_output_ratio is 1.0, so either "
            "the transmission is off (use --bare) or `ratio` has not run yet. "
            "Pass --reduction N so breakaway can be reported in both frames.")

    print(f"\nbreakaway (reduction {reduction:g}:1)")
    samples = []
    for site in range(PROBE_SITES):
        if site:
            # Nudge to a fresh position so the next probe is independent.
            await _open_loop(controller, probe_torque, 0.4, frame,
                             GEARED_STOP_AFTER_REV)
        for sign in (1, -1):
            torque = await _breakaway(controller, sign, frame)
            label = "+" if sign > 0 else "-"
            if torque is None:
                print(f"  site {site} {label}: no breakaway to {PROBE_MAX} Nm")
                continue
            print(f"  site {site} {label}: {torque:.3f} Nm at rotor "
                  f"= {torque * reduction:.1f} Nm at output")
            samples.append(torque)

    if not samples:
        raise RuntimeError(f"never broke away up to {PROBE_MAX} Nm")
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
    return {"ratio": ratio, "reduction": reduction, "direction_ok": True,
            "breakaway_nm_rotor": [low, high],
            "breakaway_nm_output": [low * reduction, high * reduction],
            "breakaway_spread": spread,
            "breakaway_spread_nm": absolute,
            "cogging_dominated": low < COGGING_FLOOR_NM_ROTOR}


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
      is it centred?          harmonic 1, converted to mechanical degrees and
                              divided by the joint's reduction, against the
                              joint's arcmin budget.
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

    result = {"mean": mean, "pole_pairs": pole_pairs, "table": table,
              "harmonics": [{"k": k, "rad_elec": a, "deg_mech": d}
                            for k, a, d in harmonics]}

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
            raise RuntimeError(
                f"MAGNET MOVED: {shift_mech:.2f} deg between calibrations "
                f"({abs(shift):.3f} rad elec > {args.max_shift} limit). The bond "
                "is not holding. Re-seat and re-bond before going further -- see §8.")
        print(f"  OK: under the {args.max_shift} rad limit, magnet held position")

    if args.save:
        with open(args.save, "w") as handle:
            json.dump(result, handle, indent=2)
        print(f"\nwrote {args.save}")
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


async def _step(controller, kp, kd, amplitude, settle_band, max_torque, seconds=2.0):
    """One step response.  Returns rise/overshoot/settle/steady-state error.

    Gains are applied as kp_scale/kd_scale against the configured kp/kd so the
    sweep never has to write config between points -- config writes are slow
    and a sweep that mutates config is much harder to abort cleanly.
    """
    await controller.set_stop()
    await asyncio.sleep(0.3)
    state = await controller.query()
    start = state.values[R.POSITION]
    target = start + amplitude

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
    """
    print("=== gate ===")
    await cmd_check(controller, stream, args)

    kp = float(await _read_conf(stream, "servo.pid_position.kp"))
    kd = float(await _read_conf(stream, "servo.pid_position.kd"))
    print(f"\n=== sweep === base kp {kp} kd {kd}, step {args.amplitude} output rev")

    results = []
    for kp_scale in args.kp_scales:
        for kd_scale in args.kd_scales:
            result = await _step(controller, kp_scale, kd_scale,
                                 args.amplitude, args.settle_band, args.max_torque)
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
    p_check.add_argument("--max-breakaway", type=float,
                         default=BREAKAWAY_LIMIT_NM_INPUT,
                         help="Nm at the ROTOR. Placeholder default -- use the "
                              "drive's no-load starting torque")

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

    sub.add_parser("write", help="conf write + readback")

    args = parser.parse_args()

    controller = moteus.Controller(id=args.id, query_resolution=_query_resolution())
    stream = moteus.Stream(controller)
    await controller.set_stop()
    try:
        handler = {"caltable": cmd_caltable, "encoder": cmd_encoder,
                   "check": cmd_check, "ratio": cmd_ratio,
                   "sweep": cmd_sweep, "write": cmd_write}[args.stage]
        await handler(controller, stream, args)
    except RuntimeError as exc:
        await controller.set_stop()
        raise SystemExit(f"\nSTOPPED: {exc}")
    finally:
        await controller.set_stop()


if __name__ == "__main__":
    asyncio.run(main())
