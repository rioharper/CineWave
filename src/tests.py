#!/usr/bin/env python3
"""
tests.py — self-check for the moteus-free logic: easing, keyframe
interpolation, playback timing, and the gamepad axis mapping.

    python3 tests.py

No test framework, no hardware, no moteus/evdev needed. The slew limiter lives
in motion.py precisely so it can be covered here.

The control loop itself — startup, homing, E-Stop, fault recovery, playback —
is covered by tests_sim.py, which runs it against the simulator in sim.py.
"""

import time

import config
import demo
from config import (
    JOINT_DEFS,
    DEFAULT_VELOCITY_LIMIT,
    GAMEPAD_DEADZONE,
    GAMEPAD_MAX_VELOCITY,
    GAMEPAD_BUMPER_VELOCITY_FRAC,
    MOTOR_PEAK_TORQUE,
    expected_rotor_to_output_ratio,
    joint_def,
    joint_torque_limit,
    position_range,
    ratio_mismatch,
    rotor_torque_demand,
)
from motion import clamp, slew_toward
from gamepad import get_gamepad_velocity, normalize_stick, JOINT_AXIS
from keyframes import EaseType, Keyframe, KeyframeStore, ease, record_keyframe_from_state
from models import GamepadState, SharedState, JointState

# Cover all six axes, not just the four the hardware currently commands: the
# staged wrist joints are what `main.py --sim` brings up, and their definitions
# want the same validation as the live ones. JOINT_DEFS is mutated in place, so
# the `from config import JOINT_DEFS` above sees this too.
config.enable_staged_joints()


def test_easing():
    for et in EaseType:
        assert ease(0.0, et) == 0.0, et
        assert abs(ease(1.0, et) - 1.0) < 1e-9, et
        # Monotonic and bounded across the curve
        prev = -1.0
        for i in range(101):
            v = ease(i / 100, et)
            assert 0.0 <= v <= 1.0, (et, v)
            assert v >= prev - 1e-9, (et, v, prev)
            prev = v
    # Out-of-range input is clamped, not extrapolated
    assert ease(-5.0, EaseType.LINEAR) == 0.0
    assert ease(5.0, EaseType.LINEAR) == 1.0
    assert abs(ease(0.5, EaseType.EASE_IN) - 0.25) < 1e-9


def test_interpolation():
    ks = KeyframeStore()
    ks.add(Keyframe(time=2.0, positions={4: 1.0}, ease_type=EaseType.LINEAR))
    ks.add(Keyframe(time=0.0, positions={4: 0.0}, ease_type=EaseType.LINEAR))

    # add() keeps the list sorted regardless of insertion order
    assert [k.time for k in ks.get_all()] == [0.0, 2.0]

    assert ks.interpolate(0.0)[4] == 0.0
    assert abs(ks.interpolate(1.0)[4] - 0.5) < 1e-9
    assert ks.interpolate(2.0)[4] == 1.0
    # Outside the timeline clamps to the end keyframes
    assert ks.interpolate(-10.0)[4] == 0.0
    assert ks.interpolate(99.0)[4] == 1.0
    assert ks.interpolate(1.0).get(5) is None
    assert ks.duration() == 2.0

    # Easing is taken from the destination keyframe
    ks.update_keyframe_ease(1, EaseType.EASE_IN)
    assert abs(ks.interpolate(1.0)[4] - 0.25) < 1e-9

    # A joint missing from one keyframe interpolates from 0.0, not KeyError
    ks.add(Keyframe(time=4.0, positions={4: 1.0, 6: 2.0}, ease_type=EaseType.LINEAR))
    assert abs(ks.interpolate(3.0)[6] - 1.0) < 1e-9

    # Coincident keyframes must not divide by zero
    ks2 = KeyframeStore()
    ks2.add(Keyframe(time=1.0, positions={4: 0.0}))
    ks2.add(Keyframe(time=1.0, positions={4: 9.0}))
    assert ks2.interpolate(1.0)[4] in (0.0, 9.0)


def test_playback():
    ks = KeyframeStore()
    ks.add(Keyframe(time=0.0, positions={4: 0.0}))
    ks.add(Keyframe(time=0.05, positions={4: 1.0}))

    assert not ks.is_playing()
    ks.start_playback()
    assert ks.is_playing()
    assert ks.get_playback_time() < 0.05

    time.sleep(0.08)
    # Past the end without looping: clamps to duration and stops
    assert abs(ks.get_playback_time() - 0.05) < 1e-9
    assert not ks.is_playing()

    ks.looping = True
    ks.start_playback()
    time.sleep(0.08)
    assert ks.get_playback_time() < 0.05
    assert ks.is_playing()
    ks.stop_playback()


def test_json_roundtrip(tmp="_kf_roundtrip.json"):
    import os

    ks = KeyframeStore()
    ks.add(Keyframe(time=1.5, positions={4: 0.25, 6: -1.0},
                    ease_type=EaseType.EASE_OUT_CUBIC))
    ks.save_to_file(tmp)
    try:
        loaded = KeyframeStore()
        loaded.load_from_file(tmp)
        kf = loaded.get_all()[0]
        # Motor IDs survive the str-keyed JSON round trip as ints
        assert kf.positions == {4: 0.25, 6: -1.0}, kf.positions
        assert kf.ease_type == EaseType.EASE_OUT_CUBIC
        assert kf.time == 1.5
    finally:
        os.remove(tmp)


def test_slew_limiter():
    # Steps toward the target, never past it
    assert slew_toward(0.0, 1.0, 0.1) == 0.1
    assert slew_toward(0.0, -1.0, 0.1) == -0.1
    assert slew_toward(0.0, 0.05, 0.1) == 0.05      # within reach: snaps exactly
    assert slew_toward(1.0, 1.0, 0.1) == 1.0        # already there
    assert slew_toward(0.0, 0.0, 0.0) == 0.0        # zero step, zero delta

    # A frozen rate must not creep toward the target
    assert slew_toward(0.0, 5.0, 0.0) == 0.0

    # Ramping a 1.0 rev jump at 2 rev/s and 50 Hz takes 0.5 s = 25 cycles
    period, rate, value, cycles = 0.02, 2.0, 0.0, 0
    while value < 1.0 and cycles < 1000:
        value = slew_toward(value, 1.0, rate * period)
        cycles += 1
    assert cycles == 25, cycles
    assert abs(value - 1.0) < 1e-9

    # Convergence holds regardless of direction
    value = 0.0
    for _ in range(25):
        value = slew_toward(value, -1.0, rate * period)
    assert abs(value + 1.0) < 1e-9

    assert clamp(5.0, 0.0, 1.0) == 1.0
    assert clamp(-5.0, 0.0, 1.0) == 0.0
    assert clamp(0.5, 0.0, 1.0) == 0.5


def test_joint_config():
    # Every configured joint must be commandable and self-consistent
    for jdef in JOINT_DEFS:
        position_min, position_max = position_range(jdef)
        label = jdef["label"]
        assert position_min < position_max, label

        # Torque is commanded at the JOINT — the reduction lives on the
        # controller, so config.py applies none. What still has to hold is that
        # the motor can physically make it: divide back down and it must fit
        # under the rotor's peak.
        joint_torque = joint_torque_limit(jdef)
        assert joint_torque > 0, f"{label}: {joint_torque}"
        assert rotor_torque_demand(jdef) <= MOTOR_PEAK_TORQUE + 1e-9, (
            f"{label}: asks {rotor_torque_demand(jdef):.2f} Nm of the rotor, "
            f"motor peaks at {MOTOR_PEAK_TORQUE}")
        assert jdef["design_torque"] / jdef["gear_ratio"] <= MOTOR_PEAK_TORQUE, (
            f"{label}: needs {jdef['design_torque'] / jdef['gear_ratio']:.2f} Nm "
            f"at the rotor, motor peaks at {MOTOR_PEAK_TORQUE}")

        # Every unit-bearing limit is declared explicitly rather than left to
        # DEFAULT_*. A joint-unit default is only right for one reduction, so a
        # joint that silently inherits one is the units bug this conversion
        # exists to remove — 4.0 rev/s is fine direct-drive and violent at 80:1.
        for key in ("velocity_limit", "accel_limit", "slew_rate"):
            assert key in jdef, (
                f"{label}: must declare {key} explicitly in joint units; "
                f"inheriting DEFAULT_* hides a factor of "
                f"{jdef.get('gear_ratio', 1.0):g}")

        # Homing needs an offset, a stall threshold it can reach, and a drive
        # torque that will not overload the joint through its reduction
        if jdef.get("needs_homing"):
            assert "hard_stop_to_center" in jdef, label
            stall = jdef.get("stall_torque_threshold", 0.10)
            drive = jdef.get("homing_max_torque", 0.15)
            assert stall < drive, f"{label}: stall {stall} >= drive {drive}"
            # Both are joint Nm now, so these compare directly against the
            # joint's design torque and only the motor check needs the ratio.
            assert drive <= jdef["design_torque"], (
                f"{label}: homing drives {drive:.1f} Nm into the hard stop, "
                f"past the {jdef['design_torque']} Nm design torque")
            assert drive / jdef["gear_ratio"] <= MOTOR_PEAK_TORQUE, (
                f"{label}: homing asks {drive / jdef['gear_ratio']:.2f} Nm of "
                f"the rotor, motor peaks at {MOTOR_PEAK_TORQUE}")


def test_gear_ratio_preflight():
    """config.py declares joint units, which is only correct if each controller
    carries the matching rotor_to_output_ratio. ratio_mismatch() is what
    control.py uses to refuse to run otherwise."""
    for jdef in JOINT_DEFS:
        expected = expected_rotor_to_output_ratio(jdef)
        assert expected == 1.0 / jdef["gear_ratio"]
        # A controller set correctly passes.
        assert ratio_mismatch(jdef, expected) is None, jdef["label"]
        # An uncommissioned controller still at 1.0 must be caught on every
        # geared joint — this is the case that would be wrong by a factor of N.
        if jdef["gear_ratio"] != 1.0:
            problem = ratio_mismatch(jdef, 1.0)
            assert problem, jdef["label"]
            # Says how wrong in the direction a person reads, and names the
            # cause: at the firmware default the axis is simply uncommissioned.
            assert f"{jdef['gear_ratio']:g}x too small" in problem, problem
            assert "not been commissioned" in problem, problem
        # So must a ratio set for the wrong reduction.
        assert ratio_mismatch(jdef, expected * 2) is not None, jdef["label"]
        # Float noise must not trip it.
        assert ratio_mismatch(jdef, expected * (1 + 1e-12)) is None, jdef["label"]

    # Motor IDs are unique, and joint_def() finds each one
    ids = [j["motor_id"] for j in JOINT_DEFS]
    assert len(ids) == len(set(ids)), ids
    for motor_id in ids:
        assert joint_def(motor_id)["motor_id"] == motor_id
    assert joint_def(99) == {}

    # Every configured joint has a gamepad velocity entry
    for motor_id in ids:
        assert motor_id in GAMEPAD_MAX_VELOCITY, motor_id


def test_gamepad_mapping():
    gamepad = GamepadState()

    # Neutral sticks command nothing on any joint
    for motor_id in range(1, 7):
        assert get_gamepad_velocity(gamepad, motor_id, 1.0) == 0.0, motor_id

    # Each stick-driven joint reads exactly one field
    for motor_id, (field, sign) in JOINT_AXIS.items():
        probe = GamepadState(**{field: 1.0})
        expected = sign * GAMEPAD_MAX_VELOCITY[motor_id]
        assert abs(get_gamepad_velocity(probe, motor_id, 1.0) - expected) < 1e-9, motor_id
        # Speed multiplier scales linearly
        assert abs(get_gamepad_velocity(probe, motor_id, 0.5) - expected / 2) < 1e-9, motor_id

    # No two joints share an axis field (the bug the monolith shipped:
    # right stick and triggers were both ABS_Z/ABS_RZ)
    fields = [f for f, _ in JOINT_AXIS.values()]
    assert len(fields) == len(set(fields)), fields

    # J5 rides the trigger difference, J6 the bumper difference
    assert get_gamepad_velocity(GamepadState(right_trigger=1.0), 5, 1.0) > 0
    assert get_gamepad_velocity(GamepadState(left_trigger=1.0), 5, 1.0) < 0
    assert get_gamepad_velocity(
        GamepadState(left_trigger=1.0, right_trigger=1.0), 5, 1.0) == 0.0

    expected6 = GAMEPAD_BUMPER_VELOCITY_FRAC * GAMEPAD_MAX_VELOCITY[6]
    assert abs(get_gamepad_velocity(GamepadState(rb_held=True), 6, 1.0)
               - expected6) < 1e-9
    assert get_gamepad_velocity(
        GamepadState(lb_held=True, rb_held=True), 6, 1.0) == 0.0


def test_stick_deadzone():
    center = 32768
    assert normalize_stick(center) == 0.0
    # Just inside the deadzone reads as zero, just outside does not
    inside = center + int(0.5 * GAMEPAD_DEADZONE * 32768)
    outside = center + int(1.5 * GAMEPAD_DEADZONE * 32768)
    assert normalize_stick(inside) == 0.0
    assert normalize_stick(outside) > 0.0
    # Full deflection still reaches ±1 after the deadzone is rescaled out
    assert abs(normalize_stick(center + 32768) - 1.0) < 1e-9
    assert abs(normalize_stick(center - 32768) + 1.0) < 1e-9


def test_record_from_state():
    state = SharedState()
    active = [j["motor_id"] for j in JOINT_DEFS]
    for i, motor_id in enumerate(active):
        state.joints[motor_id] = JointState(target_rev=0.1 * i)
    # A motor absent from JOINT_DEFS must not leak into recordings
    state.joints[99] = JointState(target_rev=5.0)

    record_keyframe_from_state(state)
    record_keyframe_from_state(state)

    kfs = state.keyframes.get_all()
    assert len(kfs) == 2
    assert kfs[0].time == 0.0 and kfs[1].time == 1.0
    assert kfs[0].positions == {motor_id: round(0.1 * i, 4)
                                for i, motor_id in enumerate(active)}, kfs[0].positions

    # An unregistered configured joint is skipped, not recorded as 0.0
    bare = SharedState()
    bare.joints[active[0]] = JointState(target_rev=0.5)
    record_keyframe_from_state(bare)
    assert bare.keyframes.get_all()[0].positions == {active[0]: 0.5}


def test_demo_move():
    """The canned sim-mode move stays inside every joint's travel and inside
    its velocity limit, and closes the loop.

    Both matter for what the demo is for: a keyframe past a limit gets silently
    clamped by the control loop (so the curve on screen is a lie), and one the
    joint cannot track leaves the actual readout lagging the target, which
    reads as a broken panel rather than as a limit doing its job."""
    kfs = demo.build()
    store = KeyframeStore()
    for kf in kfs:
        store.add(kf)

    assert kfs[0].time == 0.0
    assert store.duration() == demo.DEMO_DURATION
    assert kfs[0].positions == kfs[-1].positions, "demo does not loop cleanly"
    # Every easing curve appears somewhere, since comparing them is the point
    assert {kf.ease_type for kf in kfs} == set(EaseType)

    for jdef in JOINT_DEFS:
        motor_id = jdef["motor_id"]
        low, high = position_range(jdef)
        limit = jdef.get("velocity_limit", DEFAULT_VELOCITY_LIMIT)
        label = jdef["label"]

        for kf in kfs:
            assert motor_id in kf.positions, f"{label} missing at t={kf.time}"
            assert low <= kf.positions[motor_id] <= high, (
                f"{label} keyframe at t={kf.time} is outside {low}…{high}")

        # Sampled, not derived from the keyframe spacing: easing is what
        # concentrates the travel, and the peak is the part that has to fit.
        step = 0.02
        previous = store.interpolate(0.0)[motor_id]
        for i in range(1, int(demo.DEMO_DURATION / step) + 1):
            current = store.interpolate(i * step)[motor_id]
            velocity = abs(current - previous) / step
            assert velocity <= limit, (
                f"{label} demands {velocity:.2f} rev/s at t={i * step:.2f}, "
                f"over its {limit} rev/s limit")
            previous = current


def test_demo_load_replaces_timeline():
    state = SharedState()
    state.keyframes.add(Keyframe(time=0.0, positions={1: 0.0}))
    state.keyframes.start_playback()

    count = demo.load(state)
    assert count == len(demo.build())
    assert state.keyframes.count() == count, "demo.load did not replace"
    assert not state.keyframes.is_playing(), "demo.load left playback running"


def test_shared_state():
    state = SharedState()
    state.joints[4] = JointState()

    state.set_target(4, 0.7)
    assert state.get_target(4) == 0.7
    # Unknown motor IDs are ignored rather than raising
    state.set_target(99, 1.0)
    assert state.get_target(99) == 0.0

    # Snapshots are copies — mutating one must not touch shared state
    state.get_joint_snapshot()[4].target_rev = 99.0
    assert state.get_target(4) == 0.7

    assert not state.is_manual_home_confirmed()
    state.confirm_manual_home()
    assert state.is_manual_home_confirmed()

    state.adjust_speed(10.0)
    assert state.get_speed() == 3.0     # clamped
    state.adjust_speed(-10.0)
    assert state.get_speed() == 0.1


if __name__ == "__main__":
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print(f"  ok  {t.__name__}")
    print(f"\n{len(tests)} checks passed.")
