"""
config.py — Joint definitions, control limits, and gamepad scaling constants.

Everything tunable lives here. Edit JOINT_DEFS to enable or disable joints as
you bring them online; comment a joint out and it disappears from the control
loop, the GUI, and the timeline together.

Naming conventions used throughout the system:
    position_min / position_max   travel in motor revolutions
    *_limit                       a ceiling the motion planner must respect
    DEFAULT_*                     fallback when a joint declares no override
"""

# ─── Motor and Transmission ──────────────────────────────────────────────────
#
# Every axis is an mj5208 outrunner on a moteus r4.11.  The transmission is
# what differs: harmonic drives at J1–J3 (HD-25 II on J1/J2, HD-17 on J3),
# antagonistic Dyneema capstans at J4/J5, direct drive at J6.

MOTOR_PEAK_TORQUE = 1.7          # Nm at the rotor — mj5208 datasheet peak

# ─── Joint Definitions ───────────────────────────────────────────────────────
#
# TORQUE UNITS, because getting this wrong is expensive:
#   moteus commands torque at the ROTOR, before the reduction.  The thesis
#   derives design torques at the JOINT, after it.  A 60 Nm shoulder through
#   80:1 is 0.75 Nm at the motor — so a literal 60.0 here would be 35x the
#   motor's peak, i.e. no limit at all.  Declare the joint-side design torque
#   and the ratio; motor_torque_limit() does the division.
#
# Per-joint keys, all optional except label / motor_id / needs_homing:
#     design_torque           Nm at the JOINT, incl. the 2.0x safety factor
#     gear_ratio              reduction between motor and joint
#     position_min/_max       travel in motor rev; asymmetric is fine
#     velocity_limit          motor rev/s ceiling  (else DEFAULT_VELOCITY_LIMIT)
#     accel_limit             motor rev/s² ceiling (else DEFAULT_ACCEL_LIMIT)
#     slew_rate               how fast the commanded target may move
#                             (else DEFAULT_SLEW_RATE)
#     hard_stop_to_center     REQUIRED when needs_homing is True
#     homing_velocity         sign sets the direction of the seek
#     homing_max_torque       rotor Nm during the seek — see the note on J4
#     stall_torque_threshold  contact detected above this; keep it well
#                             below homing_max_torque or it trips on friction

JOINT_DEFS = [
    {
        "label": "J1 · Base",
        "motor_id": 1,
        "design_torque": 30.0,    # Nm at the joint (15 Nm static x 2.0)
        "gear_ratio": 80.0,       # HD-25 II  → 0.375 Nm at the rotor
        "position_min": -1.0,
        "position_max": 1.0,
        "velocity_limit": 20.0,   # motor rev/s → 0.25 output rev/s (90°/s) thru 80:1
        "accel_limit": 40.0,      # motor rev/s² thru 80:1
        "needs_homing": False,
    },
    {
        "label": "J2 · Shoulder",
        "motor_id": 2,
        "design_torque": 60.0,    # Nm at the joint (30 Nm static x 2.0)
        "gear_ratio": 80.0,       # HD-25 II  → 0.750 Nm at the rotor
        "hard_stop_to_center": 0.0,
        "position_min": -1.5,
        "position_max": 1.5,
        "velocity_limit": 2.0,    # slower than default — gravity-loaded joint
        "accel_limit": 4.0,       # gentler ramp to stay within torque envelope
        "slew_rate": 1.5,         # rev/s — clamp how fast the target can move
        "needs_homing": False,
    },
    {
        "label": "J3 · Elbow",
        "motor_id": 3,
        "design_torque": 25.0,    # Nm at the joint (12 Nm static x 2.0)
        # HD-17 ratio is not recorded in the thesis. 80:1 is assumed, which
        # errs low on the rotor limit — VERIFY against the drive's label.
        "gear_ratio": 80.0,       # → 0.3125 Nm at the rotor
        "hard_stop_to_center": 0.7,
        "position_min": 0.0,      # travels one way from zero only
        "position_max": 2.0,
        "slew_rate": 2.0,         # rev/s — gravity-loaded, don't let slider outrun motor
        "needs_homing": False,
    },
    {
        "label": "J4 · Yaw",
        "motor_id": 4,
        "design_torque": 4.5,     # Nm at the joint (2.2 Nm static x 2.0)
        "gear_ratio": 5.0,        # capstan stage → 0.90 Nm at the rotor
        "position_min": -1.3,
        "position_max": 1.3,
        # Required whenever needs_homing is True — re-measure after any
        # capstan re-tension:  python3 homing.py --id 4 --measure
        "hard_stop_to_center": 1.1,
        "homing_velocity": -0.5,        # sign = direction toward the stop
        # Rotor Nm. 0.60 x 5:1 = 3.0 Nm at the joint, under the 4.5 Nm design
        # torque and above the 2.2 Nm static hold. The previous 1.5 drove
        # 7.5 Nm into a hard stop, well past design. RE-VALIDATE ON HARDWARE:
        # too low and friction stops the seek before the joint reaches the stop.
        "homing_max_torque": 0.60,
        "stall_torque_threshold": 0.40,  # must stay well below the drive torque
        "needs_homing": True,
    },
]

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

STAGED_JOINT_DEFS = [
    {
        "label": "J5 · Pitch",
        "motor_id": 5,
        "design_torque": 4.5,
        "gear_ratio": 5.0,
        "position_min": -0.875,
        "position_max": 0.875,
        "hard_stop_to_center": -1.15,   # measure before enabling
        "homing_velocity": 0.5,
        "homing_max_torque": 0.60,
        "stall_torque_threshold": 0.40,
        "needs_homing": True,
    },
    {
        "label": "J6 · Roll",
        "motor_id": 6,
        # Direct drive: the rotor limit IS the joint limit, and 1.6 Nm is
        # 94% of the mj5208 peak. There is no torque headroom here at all.
        "design_torque": 1.6,
        "gear_ratio": 1.0,
        "hard_stop_to_center": 0.5,
        "position_min": -3.0,
        "position_max": 3.0,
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
# The torque default is deliberately timid: a joint that forgot to declare
# design_torque should feel underpowered, not command the motor's full peak.
DEFAULT_MOTOR_TORQUE = 0.3       # Nm at the rotor
DEFAULT_VELOCITY_LIMIT = 4.0     # motor rev/s
DEFAULT_ACCEL_LIMIT = 8.0        # motor rev/s²

# Maximum target change per second (rev/s).  The slider can jump instantly,
# but the control loop clamps how fast the *commanded* target moves so the
# moteus trajectory planner never sees a step it can't physically track.
# Heavy / gravity-loaded joints should override this downward.
DEFAULT_SLEW_RATE = 4.0

# Applied when a joint sets neither position_min nor position_max — wide
# enough not to interfere, finite so a bad keyframe cannot command infinity.
DEFAULT_POSITION_LIMIT = 999.0


def position_range(jdef: dict) -> tuple[float, float]:
    """(min, max) commandable position in motor rev for a JOINT_DEFS entry.

    The single reader of position_min/position_max, so nothing else has to
    remember that the range may be asymmetric (J3 travels one way from zero).
    """
    return (jdef.get("position_min", -DEFAULT_POSITION_LIMIT),
            jdef.get("position_max", DEFAULT_POSITION_LIMIT))


def joint_def(motor_id: int) -> dict:
    """JOINT_DEFS entry for a motor, or an empty dict if it is not configured."""
    return next((j for j in JOINT_DEFS if j["motor_id"] == motor_id), {})


def motor_torque_limit(jdef: dict) -> float:
    """Rotor-side torque ceiling in Nm, ready to hand to moteus.

    Converts the joint-side design_torque through gear_ratio and clamps to the
    motor's own peak. The clamp is not decoration: J6 is direct drive, so its
    1.6 Nm joint requirement lands at 94% of the mj5208's 1.7 Nm peak with no
    reduction to help.
    """
    design_torque = jdef.get("design_torque")
    if design_torque is None:
        return DEFAULT_MOTOR_TORQUE
    ratio = jdef.get("gear_ratio", 1.0)
    return min(design_torque / ratio, MOTOR_PEAK_TORQUE)


# ─── Gamepad Scaling ─────────────────────────────────────────────────────────

# Velocity at full stick deflection (rev/s), before the speed multiplier.
GAMEPAD_MAX_VELOCITY = {
    1: 8.0,   # J1 base — moderate, swings the whole arm
    2: 0.8,   # J2 shoulder — slower, heavy joint
    3: 1.0,   # J3 elbow
    4: 1.5,   # J4 yaw
    5: 1.5,   # J5 pitch
    6: 2.0,   # J6 roll — fastest, lightest joint
}

GAMEPAD_DEADZONE = 0.12

# Bumpers drive J6 as a fixed fraction of its GAMEPAD_MAX_VELOCITY entry,
# since a digital button has no deflection to scale with.
# The input→joint mapping itself lives in JOINT_AXIS in gamepad.py.
GAMEPAD_BUMPER_VELOCITY_FRAC = 0.6
