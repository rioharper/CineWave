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

import os
import time
from types import SimpleNamespace

import calibration
import config
import demo
from calibration import CalibrationError, JointTravel
from config import (
    JOINT_DEFS,
    declared_position_range,
    travel_disagreement,
    travel_source,
    DEFAULT_VELOCITY_LIMIT,
    GAMEPAD_DEADZONE,
    GAMEPAD_MAX_VELOCITY,
    GAMEPAD_BUMPER_VELOCITY_FRAC,
    MANUAL_HOME_MOTOR_ID,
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
from models import GamepadState, InputMode, JointState, SharedState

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


def _gui_rig():
    """A built GUI with the demo loaded, or None if there is no display.

    Returns (gui, state) with every joint registered in SharedState — the
    control loop normally does that, and without it set_target() is a silent
    no-op and the test would pass on nothing.
    """
    try:
        import tkinter
        tkinter.Tk().destroy()          # cheapest possible "can we open :0"
    except Exception as exc:
        print(f"  skip  no display ({type(exc).__name__}) — GUI check not run")
        return None, None

    from gui import CineWaveGUI

    # homed=True is "the control loop has this joint and is commanding it",
    # i.e. past phase 2. A default JointState is the startup state instead, in
    # which the panel deliberately refuses input — see the test below.
    state = SharedState()
    for jdef in JOINT_DEFS:
        state.joints[jdef["motor_id"]] = JointState(homed=True, enabled=True)

    gui = CineWaveGUI(state, demo_move=True, autoplay=False)
    gui.root.update_idletasks()
    gui.root.update()                   # realize geometry: _seek needs a width
    return gui, state


def test_slider_drag_takes_the_joint_back_from_playback():
    """An operator drags a joint's handle during the looping demo.

    Regression for the 2026-08-16 report of J3 tracking velocity but refusing
    to be centred. Everything about that path had coverage except the thing it
    is for: tests_sim.py drives playback and drives slider mode, and never once
    reaches for a slider WHILE the timeline is playing — which is the only
    moment the defect exists.

    `--demo` arms Loop, so playback never ends on its own; control.py takes the
    playback branch ahead of the slider every cycle, and `_poll_state` snapped
    the handle back at 25 Hz. The drag was dropped in silence.
    """
    gui, state = _gui_rig()
    if gui is None:
        return
    try:
        motor_id = MANUAL_HOME_MOTOR_ID
        slider = gui.sliders[motor_id]
        assert slider.winfo_width() > 20, (
            f"slider never realized ({slider.winfo_width()} px) — a drag on it "
            f"would clamp to position_min and assert nothing")

        # The reported configuration: demo on the timeline, Loop armed, and the
        # operator has pressed Play.
        assert state.keyframes.count() >= 2, "demo did not load"
        assert state.keyframes.looping, "--demo is supposed to arm Loop"
        state.keyframes.start_playback(from_time=0.0)
        assert state.keyframes.is_playing()

        # Somewhere the demo is not: J3 opens and closes its move at rest, so
        # a third of the way to the near limit cannot be confused with it.
        wanted = position_range(joint_def(motor_id))[0] / 3.0
        assert abs(wanted) > 1e-3, "J3's travel is too small to drag within"

        # The real pointer path — press, move, release — not _on_slider direct.
        # `_seek` is what fires the command, and press already seeks, so a
        # click on the track counts as a grab exactly like a drag does.
        slider._on_press(SimpleNamespace(x=slider._value_to_x(wanted)))
        slider._on_motion(SimpleNamespace(x=slider._value_to_x(wanted)))
        slider._on_release(SimpleNamespace(x=slider._value_to_x(wanted)))

        assert not state.keyframes.is_playing(), (
            "a drag on a joint handle did not stop playback — the operator's "
            "target is about to be overwritten on the next control cycle")
        # A pixel is worth ~0.0003 rev on this joint, so the round trip through
        # _value_to_x/_x_to_value is exact to well inside a thousandth.
        assert abs(state.get_target(motor_id) - wanted) < 2e-3, (
            f"target {state.get_target(motor_id):+.5f} is not where the drag "
            f"put it ({wanted:+.5f})")

        # ...and it must STAY there. This is the half that reproduced as
        # "refuses to move": the poll loop used to snap the handle and the
        # target back to the playback curve 25 times a second.
        held = state.get_target(motor_id)
        for _ in range(5):
            gui._poll_state()
            gui.root.update()
        assert state.get_target(motor_id) == held, (
            f"target drifted to {state.get_target(motor_id):+.5f} after the "
            f"drag — something is still writing it")
        assert abs(slider.get() - held) < 1e-6, (
            f"handle sprang back to {slider.get():+.5f} from {held:+.5f}")

        # Zero All is the other way to centre the arm, and had the same defect.
        state.keyframes.start_playback(from_time=0.0)
        gui._zero_all()
        assert not state.keyframes.is_playing(), "Zero All did not stop playback"
        assert state.get_target(motor_id) == 0.0

        # The gamepad guard is deliberate and must survive: there the handle is
        # a readout of the stick, so moving it is not an instruction and must
        # not stop anything.
        state.set_mode(InputMode.GAMEPAD)
        state.keyframes.start_playback(from_time=0.0)
        slider._on_press(SimpleNamespace(x=slider._value_to_x(wanted)))
        assert state.keyframes.is_playing(), (
            "a slider drag in GAMEPAD mode stopped playback — the handle is "
            "mirroring the stick there, not taking input")
        assert state.get_target(motor_id) == 0.0, "gamepad-mode drag wrote a target"
    finally:
        gui.root.destroy()


def test_slider_refuses_a_joint_the_loop_is_not_commanding():
    """Before homing finishes, a drag must not look like it landed.

    Regression for the 2026-08-16 report of J3 reading 0 torque with a target
    that moved and a joint that did not. Read off the arm afterwards: J3's
    position was bit-identical either side of the whole run and its servopos
    was untouched, J1 and J2 were never rezeroed — so startup never got past
    phase 0, and the arm was sitting in the placement handshake waiting for
    Confirm J3 the entire time.

    Everything the operator could see agreed with "broken". `tgt` moved,
    because the slider wrote SharedState regardless of phase. `trq` was flat at
    zero, which is phase 0 deliberately leaving the joint free. And the card
    said "idle", because the state line keyed off `needs_homing` — which the
    manual-home joint does not set, being the one joint that is placed rather
    than sought.
    """
    gui, state = _gui_rig()
    if gui is None:
        return
    try:
        motor_id = MANUAL_HOME_MOTOR_ID
        slider = gui.sliders[motor_id]
        wanted = position_range(joint_def(motor_id))[0] / 3.0

        # Back to the startup state: registered, not yet commanded.
        state.update_joint(motor_id, homed=False, enabled=False)
        state.set_target(motor_id, 0.0)
        slider.set(0.0)

        slider._on_press(SimpleNamespace(x=slider._value_to_x(wanted)))
        assert state.get_target(motor_id) == 0.0, (
            f"the panel accepted a target of {state.get_target(motor_id):+.5f} "
            f"for a joint the control loop is skipping — `tgt` now reads like a "
            f"command that landed")
        assert abs(slider.get()) < 1e-6, (
            f"handle stayed at {slider.get():+.5f} instead of snapping back, so "
            f"the refusal is invisible")

        # ...and the card has to say which of the two it is.
        gui._poll_state()
        gui.root.update()
        assert gui.joint_states[motor_id].cget("text") == "place by hand", (
            f"J{motor_id} reads "
            f"{gui.joint_states[motor_id].cget('text')!r} during the placement "
            f"window — indistinguishable from a joint that is merely not moving")

        # A joint that seeks a stop keeps saying so; only the wording differs.
        seeker = next(j["motor_id"] for j in JOINT_DEFS
                      if j.get("needs_homing") and j["motor_id"] in gui.sliders)
        state.update_joint(seeker, homed=False, enabled=False)
        gui._poll_state()
        gui.root.update()
        assert gui.joint_states[seeker].cget("text") == "unhomed"

        # Play is reachable from the moment the panel opens. Starting a
        # timeline before phase 3 exists animates the playhead, moves nothing,
        # and locks every slider behind _poll_state's is_playing sync while it
        # does — the same "nothing works and nothing says why" the operator
        # already hit once today.
        assert not state.is_homing_complete()
        gui._toggle_playback()
        assert not state.keyframes.is_playing(), (
            "Play started a timeline before the control loop owned any joint")
        assert f"Confirm J{MANUAL_HOME_MOTOR_ID}" in state.get_status(), (
            f"the refusal did not name what it is waiting on: "
            f"{state.get_status()!r}")

        # Confirmed but still homing is a different wait, and says so.
        state.confirm_manual_home()
        gui._toggle_playback()
        assert not state.keyframes.is_playing()
        assert "homing" in state.get_status(), state.get_status()

        # Once the arm is up it plays.
        with state._lock:
            state.homing_complete = True
        gui._toggle_playback()
        assert state.keyframes.is_playing(), "Play refused a fully homed arm"
        state.keyframes.stop_playback()

        # And once the loop owns it, the slider works again.
        state.update_joint(motor_id, homed=True, enabled=True)
        slider._on_press(SimpleNamespace(x=slider._value_to_x(wanted)))
        assert abs(state.get_target(motor_id) - wanted) < 2e-3, (
            f"a homed joint stopped accepting drags: target reads "
            f"{state.get_target(motor_id):+.5f}, wanted {wanted:+.5f}")
    finally:
        gui.root.destroy()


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

            # The CENTRING half of homing has to be declared here too, because
            # control.py builds its JointHomingConfig from this dict alone and
            # anything absent falls through to a JointHomingConfig default —
            # bench values for a joint that can spin freely, which is the one
            # thing a joint parked against a hard stop is not. J4 sat with
            # centering_velocity_limit defaulting to 2.0 joint rev/s (720°/s on
            # a 123° axis) while homing.py's preset held the 0.2 it was really
            # homed at, and nothing failed, because a silent default is not a
            # disagreement anything compares.
            #
            # Absence is the bug, so absence is what this checks — a declared
            # value is the author's, however it was arrived at.
            for key in ("centering_velocity_limit", "centering_accel_limit",
                        "centering_max_torque", "centering_tolerance"):
                assert key in jdef, (
                    f"{label}: homes, so it must declare {key} explicitly. "
                    f"control.py reads JOINT_DEFS and nothing else; leaving "
                    f"this out silently centres the joint at homing.py's "
                    f"dataclass default, not at whatever it was homed with")

            # Centring must approach the stop no faster than the seek left it,
            # which is the invariant the J4 preset's comment argues for in
            # prose. A centring move that outruns the seek arrives at the stop
            # carrying momentum the seek was tuned to avoid.
            assert (jdef["centering_velocity_limit"]
                    <= jdef.get("velocity_limit", DEFAULT_VELOCITY_LIMIT)), (
                f"{label}: centres at {jdef['centering_velocity_limit']} "
                f"rev/s, above its own "
                f"{jdef.get('velocity_limit', DEFAULT_VELOCITY_LIMIT)} rev/s "
                f"velocity_limit")
            assert jdef["centering_max_torque"] <= drive, (
                f"{label}: centres at {jdef['centering_max_torque']} Nm, above "
                f"the {drive} Nm it drives into the stop with")


def test_current_cap_shortfall():
    """A design_torque the controller's current cap cannot deliver is audible.

    The gap this closes: joint_torque_limit() clamps against the MOTOR's peak,
    which on every joint here sits well above servo.max_current_A — so the
    clamp that exists passes while the limit that actually binds is unchecked.
    J1 declared 60 Nm behind a 35 A cap worth 79.5 all session, which was
    generous by luck, and the same cap against the 100 Nm it now declares would
    have swallowed a fifth of it silently.
    """
    jdef = joint_def(1)
    wanted = joint_torque_limit(jdef)

    # Exactly enough is not a shortfall, and the boundary is where an
    # off-by-one would live.
    exact = wanted / (config.MOTOR_KT * jdef["gear_ratio"])
    assert config.current_cap_shortfall(jdef, exact) is None
    assert config.current_cap_shortfall(jdef, exact * 1.5) is None

    # A cap below it names the joint, both numbers, and the way out.
    note = config.current_cap_shortfall(jdef, exact * 0.5)
    assert note and jdef["label"] in note, note
    assert "silently capped" in note, note

    # The arithmetic runs the other way too: what it says to raise the cap to
    # must actually clear the shortfall it is complaining about.
    import re
    needed = float(re.search(r">= (\d+) A", note).group(1))
    assert config.current_cap_shortfall(jdef, needed) is None, (
        f"the fix it prints ({needed} A) does not clear its own check")

    # Every configured joint is reachable at some sane current, or the entry is
    # asking for torque this motor cannot make at any cap — which is what
    # MOTOR_PEAK_TORQUE is for, and is a different failure.
    for j in JOINT_DEFS:
        amps = joint_torque_limit(j) / (config.MOTOR_KT * j["gear_ratio"])
        assert amps <= MOTOR_PEAK_TORQUE / config.MOTOR_KT + 1e-9, (
            f"{j['label']}: needs {amps:.0f} A, past the motor's own peak")


def _travel(**overrides) -> JointTravel:
    """A plausible J1 survey: 54° of travel with zero near the middle."""
    fields = dict(motor_id=1, label="J1 · Base",
                  zero_mark="scribed line on the base flange",
                  measured_min=-0.070, measured_max=0.080, margin=0.005,
                  gear_ratio=80.0, surveyed_at="2026-08-15")
    fields.update(overrides)
    return JointTravel(**fields)


def _pair_close(got, want, tolerance=1e-9):
    return all(abs(a - b) < tolerance for a, b in zip(got, want))


def test_travel_calibration():
    """The margin turns a measurement into a limit, and a record that cannot be
    re-established is rejected rather than stored."""
    entry = _travel()
    low, high = entry.limits()
    assert _pair_close((low, high), (-0.065, 0.075)), (low, high)
    assert abs(entry.span() - 0.140) < 1e-9
    assert _pair_close(entry.margin_applied(), (0.005, 0.005))

    # The zero mark always stays inside the commandable range. A joint that
    # travels one way from zero — J3 — would otherwise come back with a range
    # its own start pose falls outside of, and the control loop would spend
    # every cycle clamping the target away from where the joint is standing.
    one_way = _travel(measured_min=0.0, measured_max=0.05)
    low, high = one_way.limits()
    assert low == 0.0, low
    assert abs(high - 0.045) < 1e-9, high
    assert _pair_close(one_way.margin_applied(), (0.0, 0.005))

    # Things that must not be storable, because each one is a calibration that
    # would read as valid on the machine and point somewhere else.
    for bad, why in (
        (dict(measured_min=0.05), "zero outside the measured travel"),
        (dict(measured_max=-0.01), "inverted travel"),
        (dict(zero_mark="  "), "no description of the mark"),
        (dict(margin=1.0), "margin eats the whole travel"),
        (dict(margin=-0.01), "negative margin"),
    ):
        try:
            _travel(**bad).validate()
        except CalibrationError:
            continue
        raise AssertionError(f"accepted a calibration with {why}: {bad}")


def test_travel_roundtrip_and_override(tmp="_travel_roundtrip.json"):
    """A survey on file is what the whole stack drives to, and config.py's
    declared numbers stay the reviewable record beside it."""
    jdef = joint_def(1)
    declared = declared_position_range(jdef)
    assert position_range(jdef) == declared, "no calibration should mean no change"
    assert travel_source(jdef) == "declared in config.py"
    assert travel_disagreement(jdef) is None

    saved_path = calibration.get_path()
    try:
        calibration.set_path(tmp)
        entry = _travel()
        calibration.save(entry)

        # Survives the trip through JSON unchanged...
        calibration.reload()
        loaded = calibration.for_motor(1)
        assert loaded == entry, (loaded, entry)

        # ...and is what position_range() hands the control loop, which is what
        # makes every reader — GUI sliders, keyframe clamping, the simulator —
        # pick the measured travel up at once.
        assert position_range(jdef) == entry.limits()
        assert travel_source(jdef) == "surveyed 2026-08-15"

        # config.py still declaring the old placeholder is not a fault, but it
        # must be audible: cal/ is gitignored, so config.py is the only place
        # the measurement is ever reviewed.
        note = travel_disagreement(jdef)
        assert note and "config.py still declares" in note, note

        # A second joint's survey does not disturb the first.
        calibration.save(_travel(motor_id=2, label="J2 · Shoulder",
                                 measured_min=-0.03, measured_max=0.03))
        assert calibration.for_motor(1) == entry
        assert calibration.for_motor(2).measured_max == 0.03

        # A joint whose declaration agrees needs no warning.
        agreeing = dict(jdef)
        agreeing["position_min"], agreeing["position_max"] = entry.limits()
        assert travel_disagreement(agreeing) is None

        # ...INCLUDING when it agrees only to the precision travel.py prints,
        # which is the case that actually happens. Nobody transcribes a float
        # to 15 significant figures; they paste the block `travel.py show`
        # emits, which is rounded to DECLARED_TRAVEL_DECIMALS.
        #
        # The assertion above used entry.limits() exactly and so could never
        # fail, which is why this went unnoticed on the machine: travel.py
        # printed at 5 dp, travel_disagreement() compared at 1e-6, and rounding
        # to 5 dp costs up to 5e-6. J2's real survey (-0.069798583984375, which
        # prints as -0.06980) therefore "disagreed" with a correctly pasted
        # block by 1.4e-6 on every single startup.
        #
        # A warning nothing can clear is a warning that gets ignored, and it
        # takes the genuine one down with it — so the tolerance is now derived
        # from the printed precision, and this is what holds the two together.
        printed = _travel(motor_id=1, measured_min=-0.074798583984375,
                          measured_max=0.12310791015625, margin=0.005)
        calibration.save(printed)
        exact_low, exact_high = printed.limits()
        decimals = config.DECLARED_TRAVEL_DECIMALS
        as_pasted = dict(jdef)
        as_pasted["position_min"] = round(exact_low, decimals)
        as_pasted["position_max"] = round(exact_high, decimals)
        assert (as_pasted["position_min"], as_pasted["position_max"]) != (
            exact_low, exact_high), (
            "vacuous: pick a survey with more precision than it prints")
        assert travel_disagreement(as_pasted) is None, travel_disagreement(as_pasted)

        # And it must still catch a real edit — one printed place is a
        # disagreement, because it is one a reader can see.
        stale = dict(as_pasted)
        stale["position_max"] = round(exact_high + 10 ** -decimals, decimals)
        assert travel_disagreement(stale) is not None
    finally:
        calibration.set_path(saved_path)
        calibration.reload()
        if os.path.exists(tmp):
            os.remove(tmp)

    assert position_range(jdef) == declared, "calibration leaked out of the test"


def test_travel_zero_evidence():
    """matches_servopos() is what control.py uses to tell whether an axis was
    zeroed on this power cycle, so it has to be exact in both directions."""
    # A record that has been zeroed carries the lattice point zeroing landed
    # on, and servopos is stamped in THAT frame — not in the mark's. See
    # Finding 20: `d rezero 0` cannot put the mark at 0.
    entry = _travel(zero_residual=-0.0037537)
    low, high = entry.controller_limits()
    mark_low, mark_high = entry.limits()

    assert calibration.matches_servopos(entry, low, high)
    # Float formatting through `conf set` must not read as disagreement.
    assert calibration.matches_servopos(entry, low + 1e-9, high - 1e-9)

    # The mark-relative limits are the ones a reader would reach for first, and
    # they are wrong by the residual — 1.35° here, which is 2.5x J1's entire
    # accuracy budget and would put the firmware window off the travel.
    assert not calibration.matches_servopos(entry, mark_low, mark_high)

    # A survey that has never been zeroed has no frame to compare in, so it
    # cannot be "carrying" anything. This is what makes control.py's preflight
    # say "run zero" rather than compare against limits measured in a frame the
    # controller is not standing in.
    assert not calibration.matches_servopos(_travel(), low, high)
    assert not calibration.matches_servopos(_travel(), mark_low, mark_high)

    # NaN — the state a controller is in after a power cycle, and the one that
    # means "this axis does not know where it is".
    assert not calibration.matches_servopos(entry, None, None)
    assert not calibration.matches_servopos(entry, low, None)
    # Someone else's window, e.g. J2's ±0.25 bench value.
    assert not calibration.matches_servopos(entry, -0.25, 0.25)
    # The measured travel without the margin taken off is close, and wrong.
    assert not calibration.matches_servopos(
        entry, entry.measured_min, entry.measured_max)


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
