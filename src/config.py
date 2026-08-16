"""
config.py — Joint definitions, control limits, and gamepad scaling constants.

Everything tunable lives here. Edit JOINT_DEFS to enable or disable joints as
you bring them online; comment a joint out and it disappears from the control
loop, the GUI, and the timeline together.

EVERY NUMBER IN THIS FILE IS IN JOINT UNITS — after the reduction, at the
output.  Positions and velocities are joint revolutions and joint rev/s;
torques are Nm at the joint.  Nothing here is rotor-referenced.

    position_min / position_max   travel in JOINT revolutions
    *_limit                       a ceiling the motion planner must respect
    DEFAULT_*                     fallback when a joint declares no override

That is a change from the original convention, and the reason is that the
reduction now lives on the controller.  See "Where the reduction lives" below
before editing anything.

A MEASURED TRAVEL BEATS A DECLARED ONE
    position_min/position_max here are what a joint is *declared* to travel.
    Where cal/joint-travel.json carries a survey for that joint, position_range()
    returns the measured travel instead — see the note above JOINT_DEFS and
    calibration.py.  The declared numbers stay as the reviewable record; run
    `python3 src/travel.py --id N show` to see whether the two still agree.
"""

import calibration

# ─── Where the reduction lives ───────────────────────────────────────────────
#
# `motor_position.rotor_to_output_ratio` is set on each moteus controller to
# 1/N, so the controller accepts and reports position, velocity, accel AND
# torque in joint units natively.  This file therefore declares joint units and
# performs NO reduction in Python.
#
# THE TWO MUST NOT BOTH DO IT.  If this file divided by gear_ratio while the
# controller was also applying the ratio, the reductions would stack and every
# limit would be wrong by N — silently, because the numbers stay syntactically
# valid.  On J1 that would turn a +/-1.0 rev limit into +/-80 rev.
#
# `gear_ratio` is still declared, but only for three things, none of which
# scale a command:
#   1. verifying the controller agrees — see expected_rotor_to_output_ratio()
#      and control.py's preflight, which refuses to run on a mismatch
#   2. checking a joint's torque demand is physically reachable by the motor
#   3. display
#
# Commissioning a new joint sets the ratio; see docs/motor-commissioning.md §3.
# A controller still at ratio 1.0 (an uncommissioned axis) will fail the
# preflight rather than be driven with joint-unit numbers it will misread.

MOTOR_PEAK_TORQUE = 1.7          # Nm at the ROTOR — mj5208 datasheet peak.
                                 # The only rotor-referenced number in the file,
                                 # because it is a property of the motor rather
                                 # than of any joint.  Always multiply by
                                 # gear_ratio before comparing against a limit.

# ─── Joint Definitions ───────────────────────────────────────────────────────
#
# TORQUE UNITS, because getting this wrong is expensive:
#   design_torque is Nm at the JOINT, which is also what the controller now
#   wants, so it is passed through unchanged.  What still needs the ratio is
#   the sanity check in the other direction: a 60 Nm shoulder through 80:1
#   asks 0.75 Nm of the rotor, and joint_torque_limit() clamps against
#   MOTOR_PEAK_TORQUE * gear_ratio so a joint cannot request torque the motor
#   physically cannot make.
#
# VELOCITY AND ACCEL are declared explicitly on every joint, deliberately.
#   They could fall back to DEFAULT_*, but a joint-unit default is only
#   meaningful for one reduction — 4.0 rev/s is a sane bare-motor speed and a
#   catastrophic joint speed through 80:1.  Explicit values mean a reader never
#   has to know N to know how fast an axis moves.
#
# Per-joint keys, all optional except label / motor_id / needs_homing:
#     design_torque           Nm at the JOINT, incl. the 2.0x safety factor
#     gear_ratio              reduction between motor and joint; declaration
#                             and verification only, never applied to a command
#     position_min/_max       travel in JOINT rev; asymmetric is fine
#     velocity_limit          JOINT rev/s ceiling   (else DEFAULT_VELOCITY_LIMIT)
#     accel_limit             JOINT rev/s² ceiling  (else DEFAULT_ACCEL_LIMIT)
#     slew_rate               how fast the commanded target may move, JOINT
#                             rev/s (else DEFAULT_SLEW_RATE)
#     hard_stop_to_center     REQUIRED when needs_homing is True; JOINT rev
#     homing_velocity         JOINT rev/s; sign sets the direction of the seek
#     homing_max_torque       JOINT Nm during the seek — see the note on J4
#     stall_torque_threshold  JOINT Nm; contact detected above this; keep it
#                             well below homing_max_torque or it trips on
#                             friction.  On a harmonic-drive axis it must also
#                             sit ABOVE breakaway — J2's HD-25 II breaks away
#                             at 21-26 Nm at the output, so a threshold under
#                             that reads drive friction as a hard stop.

JOINT_DEFS = [
    {
        "label": "J1 · Base",
        "motor_id": 1,
        # RAISED 2026-08-15 from 30.0, after measuring the joint with the arm
        # on it. Breakaway is 30-35 Nm (0.375-0.438 at the rotor), so the old
        # 30.0 did not clear the joint's own friction and the joint could not
        # be driven at all inside its declared budget -- see §4b and the J1
        # section of docs/motor-commissioning.md.
        #
        # 30 Nm was 15 Nm static x 2.0, which budgeted for the load and not for
        # the transmission. Friction is a cost the design number has to carry
        # ON TOP of useful torque, and on a base yaw axis it is the dominant
        # term because gravity contributes almost nothing about a vertical
        # axis. 60 Nm asks 0.75 Nm of the rotor, 44% of the mj5208's 1.7 Nm
        # peak.
        #
        # The split depends on SPEED, which is the part that is easy to get
        # wrong. Drag is 30 Nm at rest but 38 Nm at this joint's 9 deg/s and
        # 63 Nm at 36 deg/s -- so "30 friction + 30 useful" is only true
        # standing still. At the configured velocity_limit it is 38 + 22, and
        # at 36 deg/s there is nothing left at all. J2 measures the same curve,
        # so this is the HD-25 II's own characteristic and not a fault: budget
        # against drag AT THE SPEED THE JOINT ACTUALLY RUNS.
        "design_torque": 60.0,    # Nm at the joint (38 Nm drag at 9 deg/s + 22 useful)
        "gear_ratio": 80.0,       # HD-25 II → asks 0.750 Nm of the rotor
        "position_min": -0.0125,  # joint rev (±4.5°)
        "position_max": 0.0125,
        # 2026-08-15: 0.25 -> 0.025 -> 0.1 -> 0.025, and the last move is the
        # only one made from a measurement rather than a feel.
        #
        # J1's drag is strongly SPEED-DEPENDENT, which nothing else on this
        # machine is. Measured on a bare flange:
        #
        #     5.5 deg/s -> 32 Nm      21.8 deg/s -> 54 Nm
        #    11.0 deg/s -> 41 Nm      43.9 deg/s -> 68 Nm
        #
        #    fit: T = 30.2 + 0.905 * (deg/s)
        #
        # The 30 Nm intercept is ordinary — J2's breakaway is 21-26 Nm and J1's
        # own direct probes were 24-32. The SLOPE is the anomaly, and at
        # 0.1 rev/s (36 deg/s) it puts drag at 62.8 Nm, ABOVE this joint's 60 Nm
        # design torque. The joint was running with no torque margin at all,
        # which is what made the survey hitchy and hot.
        #
        # 0.025 rev/s puts drag at 38 Nm, leaving a real margin. It is a
        # workaround: the drag itself points at grease (viscous loss rises with
        # speed; preload does not), and if that is fixed this can go back up.
        "velocity_limit": 0.025,  # joint rev/s = 9°/s
        "accel_limit": 0.5,       # joint rev/s²
        # Half the velocity limit. A slew_rate above velocity_limit lets the
        # commanded target outrun the joint it is commanding, which J2
        # (0.01875 against 0.025) and J3 (0.025 against 0.05) both avoid.
        "slew_rate": 0.0125,      # joint rev/s
        "needs_homing": False,
    },
    {
        "label": "J2 · Shoulder",
        "motor_id": 2,
        "design_torque": 60.0,    # Nm at the joint (30 Nm static x 2.0)
        "gear_ratio": 80.0,       # HD-25 II → asks 0.750 Nm of the rotor
        "hard_stop_to_center": 0.0,
        "position_min": -0.01875,  # joint rev (±6.75°) — SEE NOTE BELOW
        "position_max": 0.01875,
        "velocity_limit": 0.025,  # joint rev/s — slower, gravity-loaded joint
        "accel_limit": 0.05,      # gentler ramp to stay within torque envelope
        "slew_rate": 0.01875,     # joint rev/s — clamp how fast the target moves
        "needs_homing": False,
    },
    {
        "label": "J3 · Elbow",
        "motor_id": 3,
        "design_torque": 25.0,    # Nm at the joint (12 Nm static x 2.0)
        # VERIFIED 2026-08-14 against the drive's label: the HD-17 is 80:1.
        # The controller arrived carrying rotor_to_output_ratio 0.02 (1/50),
        # which was a stale wrong number, not evidence of a 50:1 drive — it is
        # now 0.0125. Kept as a warning: a wrong value here is not just a
        # display error, because control.py's preflight compares config against
        # the controller and would match a wrong ratio to a wrong ratio.
        "gear_ratio": 80.0,       # → asks 0.3125 Nm of the rotor
        "hard_stop_to_center": 0.00875,   # joint rev
        "position_min": 0.0,      # travels one way from zero only
        "position_max": 0.025,    # joint rev (9°)
        "velocity_limit": 0.05,   # joint rev/s
        "accel_limit": 0.1,       # joint rev/s²
        "slew_rate": 0.025,       # gravity-loaded, don't let slider outrun motor
        "needs_homing": False,
    },
]

# ─── A note on J1/J2/J3 travel ───────────────────────────────────────────────
#
# The harmonic-drive joints carry very small position limits: ±4.5° on J1,
# ±6.75° on J2, 9° one-way on J3.  These are the faithful joint-unit conversion
# of the motor-referenced limits this file used to declare (±1.0, ±1.5 and
# 0..2.0 motor rev through 80:1), so behaviour is unchanged by the conversion.
#
# They do NOT look like real mechanical travel for a camera arm, and they have
# never been checked against the machine.  Treat them as conservative
# commissioning limits, not as the joint's range, and measure the real travel
# before widening them.  Widening is the dangerous direction: these numbers are
# the only thing standing between a bad keyframe and a hard stop.
#
# MEASURING THEM IS WHAT travel.py IS FOR.  None of these three has a hard stop,
# so the travel cannot be found automatically the way J4's is — an operator jogs
# the joint to each end under a torque ceiling and marks it:
#
#     python3 src/travel.py --id 1 survey
#
# That writes cal/joint-travel.json, which position_range() below prefers over
# the declared numbers, and prints a JOINT_DEFS block to paste back up here so
# the reviewable record catches up with the machine.  Until a joint is surveyed
# it keeps the placeholder above, which is the conservative direction.
#
# The controllers additionally carry their own `servopos.position_min/max`,
# which is a separate, lower-level guard.  Before a survey it holds a bench
# value — J2's is ±0.25 joint rev for a bare output flange, far wider than the
# ±0.01875 here — so this file is the binding limit.  After one, travel.py
# stamps the surveyed limits into servopos at every zeroing, and control.py
# reads them back as its evidence that the axis was zeroed this power cycle.

# ─── Staged Joints ───────────────────────────────────────────────────────────
#
# The wrist joints the arm has but the hardware run does not command yet. They
# are kept as real entries rather than a commented-out block so the simulator
# can bring up the whole six-axis arm — which is what makes the GUI's timeline
# and the demo move representative of the finished machine — without any of
# this reaching a motor.
#
# To put one on the hardware, move it into JOINT_DEFS above. J5 homes against a
# hard stop and its hard_stop_to_center is a guess, so measure it first:
#     python3 homing.py --id 5 --measure
# A wrong value there drives the wrist into its stop and calls that center.
#
# J4 MOVED HERE 2026-08-15, having been an active joint. It was commissioned
# through §4 step 6 — calibrated, magnet re-seated and verified, direction
# correct — but its capstan was not fitted, so its controller carried
# rotor_to_output_ratio 1.0 against the 0.2 this file declares. control.py's
# gear-ratio preflight refuses to command ANY joint while one disagrees, which
# is the intended behaviour and which made the whole arm uncommandable for the
# sake of an axis that has no transmission on it.
#
# UPDATE 2026-08-15, later the same day: the capstan is fitted and tensioned and
# §4 steps 7-11 are complete. Direction verified through the transmission,
# breakaway 0.10-0.30 Nm at the joint, PID rescaled by N²=25 (kp 4 -> 100,
# kd 0.05 -> 1.25), commanded moves tracking to 0.22-0.54 deg, travel measured
# and homing verified to 0.96 deg of the true mechanical centre.
#
# IT STAYS HERE UNTIL §4 STEP 12. Everything above is in RAM. A power cycle
# reverts rotor_to_output_ratio to the 1.0 in flash, and moving this entry up
# before then re-arms exactly the preflight deadlock described above — with the
# additional charm that it would appear to work until the next time the arm is
# switched off. `conf write` is the gate, not the commissioning.
#
# Note when flashing: servopos must NOT go into flash (§9). Surveyed limits
# living only in RAM is what proves a joint was zeroed on this power cycle;
# flashing them makes that evidence permanent and therefore worthless. Set them
# NaN before `conf write`.
#
# J5 COMMISSIONED THROUGH §4 STEP 6 on 2026-08-16 — bare motor, encoder verified
# (4.6183 rev hand-turn span), magnet bonded and aligned to 1.71 deg of harmonic
# content (20.5' at 5:1, against a 30' budget), direction correct, max_voltage 30
# and max_velocity 50 written to flash. Its capstan is NOT fitted, so its
# controller still carries rotor_to_output_ratio 1.0 in flash against the 0.2
# below, and the preflight deadlock described above applies to it exactly as it
# did to J4. IT STAYS HERE for the same reason.
#
# Two values below are still unmeasured and must not be trusted on hardware:
# hard_stop_to_center is a guess (see above), and position_min/max are declared,
# not surveyed. Homing measures both once the capstan is on.
#
# One landmine specific to J5: its controller arrived with
# servo.pid_position.kp = 15, inherited from an unrelated project rather than
# from the firmware default of 4. Set it to 4 BEFORE the N²=25 rescale at §4
# step 11, or the rescale lands on 375. See docs/motor-commissioning.md §4 step 0.

STAGED_JOINT_DEFS = [
    {
        "label": "J4 · Yaw",
        "motor_id": 4,
        "design_torque": 4.5,     # Nm at the joint (2.2 Nm static x 2.0)
        "gear_ratio": 5.0,        # capstan stage → asks 0.90 Nm of the rotor
        # MEASURED 2026-08-15 with the capstan fitted and tensioned, by seeking
        # BOTH hard stops under power at the same 1.2 Nm and halving the span:
        # 123.47 deg of travel, repeating to 0.4 deg across two runs. The old
        # +/-0.26 (187 deg) was a placeholder and was never near the truth.
        "position_min": -0.1715,  # joint rev (±61.7°)
        "position_max": 0.1715,
        "velocity_limit": 0.8,    # joint rev/s
        "accel_limit": 1.6,       # joint rev/s²
        "slew_rate": 0.8,         # joint rev/s
        # Required whenever needs_homing is True.
        #
        # RE-MEASURE AFTER ANY RE-TENSION, and note what that costs: tightening
        # this capstan moved the powered travel 135.68 -> 123.47 deg, so this
        # number moved 6.1 deg on a job that touched no stop and no encoder.
        #
        # Measure it the way HOMING finds the stop -- powered, at
        # homing_max_torque -- not by hand. The cords are compliant and the
        # motor pushes further into a stop than a hand does, by 6.96 deg on one
        # side and 1.12 deg on the other before tensioning. A hand-measured
        # figure describes a stop the seek will never stop at.
        "hard_stop_to_center": 0.1715,   # joint rev — was 0.22, never measured
        "homing_velocity": -0.1,         # joint rev/s; sign = toward the stop
        # VALIDATED ON HARDWARE 2026-08-15, and both came down by more than 2x.
        # Breakaway with the capstan on is 0.10-0.30 Nm at the joint, so the old
        # 2.0 Nm threshold cleared friction by 6.7x when 2.7x is ample, and the
        # old 3.0 Nm drive torque pressed a Dyneema cord four times harder than
        # anything here needs. 1.2 Nm finds both stops repeatably.
        #
        # The floor is friction, not the design torque: a threshold under
        # breakaway reads drive drag as a hard stop and homes to the wrong pose.
        "homing_max_torque": 1.2,        # joint Nm — was 3.0
        "stall_torque_threshold": 0.8,   # joint Nm — 2.7x the 0.30 Nm breakaway
        "needs_homing": True,
    },
    {
        "label": "J5 · Pitch",
        "motor_id": 5,
        "design_torque": 4.5,
        "gear_ratio": 5.0,
        "position_min": -0.175,          # joint rev (±63°)
        "position_max": 0.175,
        "velocity_limit": 0.8,           # joint rev/s
        "accel_limit": 1.6,              # joint rev/s²
        "slew_rate": 0.8,                # joint rev/s
        "hard_stop_to_center": -0.23,    # joint rev — measure before enabling
        "homing_velocity": 0.1,          # joint rev/s
        "homing_max_torque": 3.0,        # joint Nm
        "stall_torque_threshold": 2.0,   # joint Nm
        "needs_homing": True,
    },
    {
        "label": "J6 · Roll",
        "motor_id": 6,
        # Direct drive: the rotor limit IS the joint limit, and 1.6 Nm is
        # 94% of the mj5208 peak. There is no torque headroom here at all.
        # It is also the one joint where joint and rotor units coincide, so
        # nothing here changed in the conversion.
        "design_torque": 1.6,
        "gear_ratio": 1.0,
        "hard_stop_to_center": 0.5,      # joint rev
        "position_min": -3.0,            # joint rev
        "position_max": 3.0,
        "velocity_limit": 4.0,           # joint rev/s
        "accel_limit": 8.0,              # joint rev/s²
        "slew_rate": 4.0,                # joint rev/s
        "needs_homing": False,
    },
]


def enable_staged_joints() -> list[dict]:
    """Add STAGED_JOINT_DEFS to the active set. Simulation and tests only.

    Mutates JOINT_DEFS in place and returns it: every module binds that list
    object at import time (`from config import JOINT_DEFS`), so rebinding the
    name here would leave all of them looking at the old four-joint list.

    Never call this on the hardware path — a staged joint's geometry has not
    been measured, and homing one against a guessed hard_stop_to_center is how
    a wrist gets driven into its own stop.
    """
    known = {jdef["motor_id"] for jdef in JOINT_DEFS}
    JOINT_DEFS.extend(jdef for jdef in STAGED_JOINT_DEFS
                      if jdef["motor_id"] not in known)
    JOINT_DEFS.sort(key=lambda jdef: jdef["motor_id"])
    return JOINT_DEFS


# J3 has no hard stop, so it cannot be homed automatically. The control loop
# holds it where it sits and waits for the operator to place it by hand and
# press Confirm J3; the wrist joints below stay unhomed until that happens,
# because homing them with the elbow in an unknown pose can collide.
MANUAL_HOME_MOTOR_ID = 3
MANUAL_HOME_DEPENDENTS = (4, 5)


# ─── Control Limits ──────────────────────────────────────────────────────────

CONTROL_RATE_HZ = 50

# Fallbacks for joints that declare no per-joint override in JOINT_DEFS.
#
# Every joint above declares its own, and these are deliberately far more timid
# than any of them.  A joint-unit default cannot be right for every reduction —
# the same number is a reasonable direct-drive speed and a violent 80:1 joint
# speed — so the fallback's job is to be obviously too slow rather than
# plausibly wrong.  A joint that forgot to declare should crawl, not run.
DEFAULT_JOINT_TORQUE = 0.3       # Nm at the joint
DEFAULT_VELOCITY_LIMIT = 0.05    # joint rev/s
DEFAULT_ACCEL_LIMIT = 0.1        # joint rev/s²

# Maximum target change per second (joint rev/s).  The slider can jump
# instantly, but the control loop clamps how fast the *commanded* target moves
# so the moteus trajectory planner never sees a step it can't physically track.
DEFAULT_SLEW_RATE = 0.05

# Applied when a joint sets neither position_min nor position_max — wide
# enough not to interfere, finite so a bad keyframe cannot command infinity.
DEFAULT_POSITION_LIMIT = 999.0


def declared_position_range(jdef: dict) -> tuple[float, float]:
    """(min, max) exactly as JOINT_DEFS declares it, ignoring any survey."""
    return (jdef.get("position_min", -DEFAULT_POSITION_LIMIT),
            jdef.get("position_max", DEFAULT_POSITION_LIMIT))


def position_range(jdef: dict) -> tuple[float, float]:
    """(min, max) commandable position in JOINT rev for a JOINT_DEFS entry.

    The single reader of position_min/position_max, so nothing else has to
    remember that the range may be asymmetric (J3 travels one way from zero) or
    that a surveyed joint overrides what this file declares.

    A survey wins, when there is one.  It is a measurement of the machine, made
    through a checked gear ratio and with a margin already taken off, whereas
    the declared numbers on J1-J3 are placeholders nobody has stood next to the
    arm and confirmed.  The declared value stays the reviewable record and is
    still what an unsurveyed joint gets; travel_disagreement() is what makes
    the two drifting apart audible instead of silent.

    The survey's numbers are relative to the ZERO MARK, and zeroing cannot put
    the mark at 0 — `d rezero` snaps to the nearest point on a one-rotor-turn
    lattice, 4.5 deg apart at 80:1 (Finding 20).  So what comes back here is
    controller_limits(): the same measurement, moved into the frame the
    controller actually reports in.  Everything downstream of this function
    compares against a reported position, so the alternative is a software
    clamp and a firmware window that disagree by up to half a rotor turn.
    """
    entry = calibration.for_motor(jdef["motor_id"])
    if entry is not None:
        return entry.controller_limits()
    return declared_position_range(jdef)


def travel_source(jdef: dict) -> str:
    """Where this joint's travel came from, for a status line or a log."""
    entry = calibration.for_motor(jdef["motor_id"])
    if entry is None:
        return "declared in config.py"
    return f"surveyed {entry.surveyed_at}" if entry.surveyed_at else "surveyed"


def travel_disagreement(jdef: dict, tolerance: float = 1e-6) -> str | None:
    """None if the survey and the declaration agree, else a message saying how.

    Not a fault.  The survey is in force either way — this exists so a stale
    JOINT_DEFS block cannot quietly become the number a reader believes while
    the arm is being driven by a different one.  cal/ is gitignored, so this
    file is the only place the measurement is ever reviewed.
    """
    entry = calibration.for_motor(jdef["motor_id"])
    if entry is None:
        return None
    surveyed_min, surveyed_max = entry.limits()
    declared_min, declared_max = declared_position_range(jdef)
    if (abs(surveyed_min - declared_min) <= tolerance
            and abs(surveyed_max - declared_max) <= tolerance):
        return None
    return (f"{jdef['label']}: driving the surveyed travel "
            f"[{surveyed_min:+.5f}, {surveyed_max:+.5f}] joint rev, but "
            f"config.py still declares [{declared_min:+.5f}, "
            f"{declared_max:+.5f}]. Paste the block from "
            f"`python3 src/travel.py --id {jdef['motor_id']} show`.")


def joint_def(motor_id: int) -> dict:
    """JOINT_DEFS entry for a motor, or an empty dict if it is not configured."""
    return next((j for j in JOINT_DEFS if j["motor_id"] == motor_id), {})


def joint_torque_limit(jdef: dict) -> float:
    """Torque ceiling in Nm at the JOINT, ready to hand to moteus.

    No reduction is applied — the controller is already in joint units.  What
    the ratio is still needed for is the clamp: the motor can only make
    MOTOR_PEAK_TORQUE at the rotor, which is MOTOR_PEAK_TORQUE * gear_ratio at
    the joint, and a design_torque above that is a number the machine cannot
    produce.  J6 is direct drive, so its 1.6 Nm requirement sits at 94% of the
    mj5208's 1.7 Nm peak with no reduction to help.

    Note this ceiling must also clear the transmission's breakaway torque or
    the joint will not move at all: J2's HD-25 II needs 21-26 Nm at the output
    before anything happens (docs/motor-commissioning.md §4b).
    """
    design_torque = jdef.get("design_torque")
    if design_torque is None:
        return DEFAULT_JOINT_TORQUE
    ratio = jdef.get("gear_ratio", 1.0)
    return min(design_torque, MOTOR_PEAK_TORQUE * ratio)


def rotor_torque_demand(jdef: dict) -> float:
    """What joint_torque_limit() asks of the rotor, in Nm.

    Diagnostic and display only — nothing commands this.  It is the number to
    compare against MOTOR_PEAK_TORQUE when asking whether a joint's torque
    budget is physically reachable.
    """
    return joint_torque_limit(jdef) / jdef.get("gear_ratio", 1.0)


def expected_rotor_to_output_ratio(jdef: dict) -> float:
    """The `motor_position.rotor_to_output_ratio` this joint's controller must
    be carrying for the joint-unit numbers in this file to mean anything.

    A controller that disagrees is either uncommissioned (still 1.0) or set for
    a different reduction, and driving it with joint units would be wrong by a
    factor of N.  control.py checks this before the first command.
    """
    return 1.0 / jdef.get("gear_ratio", 1.0)


def ratio_mismatch(jdef: dict, actual_ratio: float,
                   tolerance: float = 1e-6) -> str | None:
    """None if `actual_ratio` matches this joint, else a message saying how bad.

    Split out from the controller I/O so it can be unit-tested without
    hardware, and so the simulator can run the same check.
    """
    expected = expected_rotor_to_output_ratio(jdef)
    if abs(actual_ratio - expected) <= tolerance:
        return None
    if actual_ratio == 0:
        return f"{jdef['label']}: controller reports ratio 0"
    # How far off the resulting motion would be, said the way a person reads
    # it. factor is actual/intended, so factor < 1 means the joint under-moves.
    factor = expected / actual_ratio
    scale = (f"{1 / factor:g}x too small" if factor < 1
             else f"{factor:g}x too large")
    uncommissioned = (" The controller is still at the firmware default, i.e."
                      " the axis has not been commissioned."
                      if actual_ratio == 1.0 else "")
    return (f"{jdef['label']}: controller has rotor_to_output_ratio "
            f"{actual_ratio:g}, config expects {expected:g} "
            f"(gear_ratio {jdef.get('gear_ratio', 1.0):g}). Every position, "
            f"velocity and torque command would be {scale}.{uncommissioned} "
            f"Commission the axis (docs/motor-commissioning.md §3) or fix "
            f"gear_ratio.")


# ─── Gamepad Scaling ─────────────────────────────────────────────────────────

# Velocity at full stick deflection (JOINT rev/s), before the speed multiplier.
# These are integrated into the target position, so they share its units.
GAMEPAD_MAX_VELOCITY = {
    1: 0.1,     # J1 base — moderate, swings the whole arm
    2: 0.01,    # J2 shoulder — slower, heavy joint
    3: 0.0125,  # J3 elbow
    4: 0.3,     # J4 yaw
    5: 0.3,     # J5 pitch
    6: 2.0,     # J6 roll — fastest, lightest joint
}

GAMEPAD_DEADZONE = 0.12

# Bumpers drive J6 as a fixed fraction of its GAMEPAD_MAX_VELOCITY entry,
# since a digital button has no deflection to scale with.
# The input→joint mapping itself lives in JOINT_AXIS in gamepad.py.
GAMEPAD_BUMPER_VELOCITY_FRAC = 0.6
