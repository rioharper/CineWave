#!/usr/bin/env python3
"""
tests_sim.py — integration self-check for the parts tests.py cannot reach.

    python3 tests_sim.py

tests.py covers the moteus-free logic. This runs the *real* control loop from
control.py against the simulator in sim.py, with no GUI and no hardware, and
checks the things that used to need the arm attached: the startup handshake,
hard-stop homing, slider slew limiting, the E-Stop re-sync, fault recovery,
keyframe playback driving the joints, travel.py's jog session finding the end
of a joint's travel, and the boundary that keeps the stopless joints inside a
survey once one exists.

Takes ~2.5 min, most of it homing, playback and joints travelling in real time.
"""

import asyncio
import contextlib
import sys
import threading
import time

import sim

sim.install()   # must precede the control/homing imports below

import moteus

import calibration
import config
import demo
import travel
from calibration import JointTravel
from config import (
    DEFAULT_VELOCITY_LIMIT,
    JOINT_DEFS,
    MANUAL_HOME_MOTOR_ID,
    joint_def,
    position_range,
)
from control import control_loop
from keyframes import EaseType, Keyframe
from models import InputMode, SharedState

# Ignore whatever this particular machine has surveyed. These tests assert
# against the declared travel in config.py, and a real cal/joint-travel.json
# sitting on the Pi would quietly move every one of those numbers.
calibration.set_path("_tests_sim_no_calibration.json")

# The full six-axis arm, same as `main.py --sim`. Homing here is virtual, so
# the staged joints' unmeasured hard stops cost nothing and their startup path
# — J5 seeks a stop, J6 does not — gets exercised like every other joint's.
config.enable_staged_joints()


# ─── Harness ─────────────────────────────────────────────────────────────────

def span(motor_id: int) -> float:
    """Total declared travel of a joint, in joint rev."""
    low, high = position_range(joint_def(motor_id))
    return high - low


def at(motor_id: int, fraction: float) -> float:
    """A position `fraction` of the way from zero toward a travel limit.

    Tests address positions this way rather than by absolute value because the
    joint limits are real engineering numbers that change — J1's travel is
    +/-0.0125 joint rev, and a test hardcoding 0.5 was silently commanding 40x
    its range. A fraction stays correct across a units change or a re-measured
    limit; an absolute number quietly stops testing what it claims to.
    """
    low, high = position_range(joint_def(motor_id))
    return high * fraction if fraction >= 0 else -low * fraction


def wait_until(predicate, timeout: float, what: str, period: float = 0.02):
    """Block until predicate() is true, or fail with a useful message."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(period)
    raise AssertionError(f"timed out after {timeout:.0f}s waiting for {what}")


class Rig:
    """A SharedState with the control loop running against simulated joints."""

    def __init__(self):
        sim.reset()
        self.state = SharedState()
        self.thread = threading.Thread(
            target=lambda: asyncio.run(control_loop(self.state)),
            daemon=True, name="sim-control")

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *exc):
        self.state.request_shutdown()
        self.thread.join(timeout=5.0)
        assert not self.thread.is_alive(), "control loop did not shut down"
        return False

    def joint(self, motor_id: int):
        return self.state.get_joint_snapshot()[motor_id]

    def bring_up(self):
        """Run the startup sequence the operator would: confirm, then home."""
        # The loop registers every joint in SharedState before it does
        # anything else, but not before this thread can look.
        wait_until(
            lambda: all(j["motor_id"] in self.state.get_joint_snapshot()
                        for j in JOINT_DEFS),
            5.0, "the control loop to register its joints")
        wait_until(lambda: self.joint(MANUAL_HOME_MOTOR_ID).homed, 10.0,
                   f"J{MANUAL_HOME_MOTOR_ID} to come up in phase 0")
        self.state.confirm_manual_home()
        wait_until(self.state.is_homing_complete, 40.0,
                   "homing to complete")

    def settle(self, motor_id: int, target: float, tolerance: float = None,
               timeout: float = 20.0):
        """Command a slider target and wait for the joint to arrive and stop.

        Arrival alone is not enough: the slew limiter walks the commanded
        target there at a bounded rate, so a joint can pass within tolerance
        while still moving at the full ramp speed.

        Both thresholds are relative to the joint rather than absolute. A fixed
        0.03 rev tolerance is a third of J1's entire travel and forty times J2's
        settled accuracy — it would pass a joint that never moved.
        """
        if tolerance is None:
            tolerance = 0.06 * span(motor_id)
        jdef = joint_def(motor_id)
        v_limit = jdef.get("velocity_limit", DEFAULT_VELOCITY_LIMIT)
        self.state.set_target(motor_id, target)

        def arrived():
            joint = self.joint(motor_id)
            return (abs(joint.actual_rev - target) < tolerance
                    and abs(joint.actual_vel) < 0.1 * v_limit)

        wait_until(arrived, timeout,
                   f"J{motor_id} to settle at {target:+.3f} rev "
                   f"(at {self.joint(motor_id).actual_rev:+.3f})")


# ─── Tests ───────────────────────────────────────────────────────────────────

def test_startup_and_homing():
    """Every configured joint comes up homed and enabled, and the joint that
    homes against a hard stop ends centered at zero."""
    with Rig() as rig:
        rig.bring_up()

        for jdef in JOINT_DEFS:
            joint = rig.joint(jdef["motor_id"])
            assert joint.homed, f"{jdef['label']} not homed"
            assert joint.enabled, f"{jdef['label']} not enabled"

        assert "Ready" in rig.state.get_status(), rig.state.get_status()

        # A homed joint is zeroed at its center, and its virtual hard stop
        # sits hard_stop_to_center revs away — the real geometry.
        for jdef in JOINT_DEFS:
            if not jdef.get("needs_homing"):
                continue
            motor_id = jdef["motor_id"]
            assert abs(rig.joint(motor_id).actual_rev) < 0.1 * span(motor_id), \
                jdef["label"]
            stop = sim.joint(motor_id)
            reported_stop = stop.hard_stop - stop.offset
            expected = -jdef["hard_stop_to_center"]
            assert abs(reported_stop - expected) < 0.1 * span(motor_id), (
                f"{jdef['label']}: hard stop at {reported_stop:+.3f}, "
                f"expected {expected:+.3f}")


def test_slider_tracking_and_slew_limit():
    """A slider jump reaches the target, and the commanded position ramps
    there at the configured slew rate instead of stepping."""
    with Rig() as rig:
        rig.bring_up()

        near, far = at(1, 0.8), at(1, -0.8)
        rig.settle(1, near)

        # Slam the slider across its travel. The slew limiter should take
        # distance / slew_rate to walk the target over, so sampling partway
        # through must find it mid-ramp, not already arrived.
        slew = joint_def(1)["slew_rate"]
        expected_ramp = abs(near - far) / slew
        rig.state.set_target(1, far)
        time.sleep(expected_ramp * 0.4)
        midway = rig.joint(1).actual_rev
        assert far < midway < near, f"J1 teleported to {midway:+.5f}"

        wait_until(lambda: abs(rig.joint(1).actual_rev - far) < 0.06 * span(1),
                   expected_ramp * 3 + 2.0, "J1 to finish its ramp")


def test_estop_disables_and_resyncs():
    """E-Stop drops every joint out of enabled, and the targets follow the
    joints wherever gravity leaves them so nothing lurches on reset."""
    with Rig() as rig:
        rig.bring_up()
        target = at(2, 0.8)
        rig.settle(2, target)

        rig.state.trigger_estop()
        wait_until(lambda: not rig.joint(2).enabled, 2.0, "E-Stop to disable J2")
        assert "E-STOP" in rig.state.get_status()

        # J2 is gravity-loaded in the sim, so it sags with the motor off.
        time.sleep(0.5)
        joint = rig.joint(2)
        assert joint.actual_rev < target, "J2 did not sag with the motor stopped"
        assert abs(joint.target_rev - joint.actual_rev) < 0.05 * span(2), (
            f"target {joint.target_rev:+.3f} drifted from actual "
            f"{joint.actual_rev:+.3f} — the arm would lurch on reset")

        rig.state.clear_estop()
        wait_until(lambda: rig.joint(2).enabled, 3.0, "J2 to re-enable")


def test_fault_recovery():
    """A faulted joint is marked disabled and its target snaps to reality."""
    with Rig() as rig:
        rig.bring_up()
        target = at(2, 0.8)
        rig.settle(2, target)

        sim.inject_fault(2, duration=1.0)
        wait_until(lambda: not rig.joint(2).enabled, 2.0, "the fault to register")
        assert "FAULTED" in rig.state.get_status(), rig.state.get_status()

        time.sleep(0.5)
        joint = rig.joint(2)
        assert joint.target_rev < target, "target did not follow the faulted joint down"
        assert abs(joint.target_rev - joint.actual_rev) < 0.05 * span(2)

        # The fault clears itself; the joint should hold its new target.
        wait_until(lambda: rig.joint(2).enabled, 5.0, "J2 to recover")


def test_playback_drives_joints():
    """Playing a timeline moves the joints along it and stops at the end."""
    with Rig() as rig:
        rig.bring_up()
        rig.settle(1, 0.0)

        store = rig.state.keyframes
        end = at(1, 0.9)
        store.add(Keyframe(time=0.0, positions={1: 0.0}, ease_type=EaseType.LINEAR))
        store.add(Keyframe(time=1.0, positions={1: end}, ease_type=EaseType.LINEAR))
        store.start_playback(from_time=0.0)

        wait_until(lambda: rig.joint(1).target_rev > end * 0.3, 2.0,
                   "playback to advance J1")
        assert "PLAYING" in rig.state.get_status()

        wait_until(lambda: not store.is_playing(), 4.0, "playback to end")
        wait_until(lambda: abs(rig.joint(1).actual_rev - end) < 0.06 * span(1),
                   5.0, "J1 to land on the final keyframe")


def test_demo_move_is_trackable():
    """The sim-mode demo move plays through with the joints actually on it.

    demo.py sizes its excursions against each joint's velocity_limit; this is
    the check that the sizing is right, because a demo the arm cannot follow
    shows the operator a curve the joints are visibly lagging."""
    with Rig() as rig:
        rig.bring_up()
        demo.load(rig.state)
        for kf in rig.state.keyframes.get_all()[:1]:
            for motor_id, position in kf.positions.items():
                rig.settle(motor_id, position)

        # Lag measured as a fraction of each joint's own travel, so one slow
        # 80:1 axis is not flattered by its small numbers.
        worst = 0.0
        rig.state.keyframes.start_playback(from_time=0.0)
        while rig.state.keyframes.is_playing():
            for motor_id, joint in rig.state.get_joint_snapshot().items():
                lag = abs(joint.actual_rev - joint.target_rev) / span(motor_id)
                worst = max(worst, lag)
            time.sleep(0.05)

        # Roughly twice demo._TRACKING_LAG: the ceiling it sizes speeds against
        # is a steady-state figure, and entering a segment costs a little more.
        assert worst < 0.2, f"joints lagged the demo by {worst:.5f} rev"

        # It ends where it started, which is what makes Loop playback usable.
        rest = rig.state.keyframes.get_all()[0].positions
        for motor_id, position in rest.items():
            wait_until(
                lambda m=motor_id, p=position: (
                    abs(rig.joint(m).actual_rev - p) < 0.08 * span(m)),
                5.0, f"J{motor_id} to land back on the opening pose")


def test_gamepad_mode_integrates_velocity():
    """In gamepad mode a held stick integrates into joint motion."""
    with Rig() as rig:
        rig.bring_up()
        rig.settle(1, 0.0)

        rig.state.set_mode(InputMode.GAMEPAD)
        rig.state.update_gamepad(connected=True, device_name="sim-pad",
                                 left_x=0.5)
        wait_until(lambda: abs(rig.joint(1).target_rev) > 0.2 * at(1, 1.0), 3.0,
                   "the stick to drive J1")

        rig.state.update_gamepad(left_x=0.0)
        time.sleep(0.2)
        held = rig.joint(1).target_rev
        time.sleep(0.3)
        assert abs(rig.joint(1).target_rev - held) < 1e-6, (
            "J1 kept moving after the stick was released")

        # Travel limits still bind: J1 cannot be walked past position_max.
        # JOINT_AXIS inverts left_x, so a stick held to -1.0 drives positive.
        rig.state.update_gamepad(left_x=-1.0)
        time.sleep(1.5)
        assert rig.joint(1).target_rev <= at(1, 1.0) + 1e-6, \
            "J1 walked past its limit"
        # ...and it has to have got there. Without this the assertion above
        # would pass just as well on a joint the stick never moved at all.
        assert abs(rig.joint(1).target_rev - at(1, 1.0)) < 1e-6, (
            f"the stick left J1 at {rig.joint(1).target_rev:+.5f}, short of "
            f"position_max {at(1, 1.0):+.5f} — nothing here was clamped")


# ─── travel.py ───────────────────────────────────────────────────────────────

async def _jog_to_end(session, direction: int, timeout: float = 15.0) -> float:
    """Jog one way until the joint stops following. Returns where it stopped."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        session.nudge(direction)
        await session.tick()
        if session.stalled:
            return session.mark("max" if direction > 0 else "min")
        await asyncio.sleep(travel.LOOP_PERIOD)
    raise AssertionError(
        f"J{session.jdef['motor_id']} never reached the end of its travel "
        f"(got to {session.position:+.4f} rev)")


async def _survey(motor_id: int, **kwargs) -> travel.JogSession:
    """Drive the survey the way an operator's keystrokes would: out to one end,
    out to the other, then back to a pose to call zero."""
    jdef = joint_def(motor_id)
    controller = moteus.Controller(id=motor_id)
    session = travel.JogSession(controller, moteus.Stream(controller), jdef,
                                step=0.002, **kwargs)
    await session.open()
    try:
        await _jog_to_end(session, +1)
        await _jog_to_end(session, -1)

        # Back to roughly the middle, and call that the witness mark.
        middle = (session.marks["min"] + session.marks["max"]) / 2
        deadline = time.monotonic() + 15.0
        while session.position < middle and time.monotonic() < deadline:
            session.nudge(+1)
            await session.tick()
            await asyncio.sleep(travel.LOOP_PERIOD)
        session.mark("zero")
        return session
    finally:
        await session.close()


def test_travel_survey_finds_the_end_of_travel():
    """A joint with no hard stop gets its travel measured by being driven to
    each end of the machine — which is all `survey` is."""
    sim.reset()
    session = asyncio.run(_survey(1, excursion=0.25))

    # The simulator's J1 runs out of machine at +/-SIM_TRAVEL rotor rev. The
    # survey should land on that, to within the step it was creeping in.
    modelled = sim.joint(1)
    for name, expected in (("max", modelled.stop_high),
                           ("min", modelled.stop_low)):
        found = session.marks[name]
        assert abs(found - expected) < 4 * session.step, (
            f"{name} marked at {found:+.4f}, the joint actually stops at "
            f"{expected:+.4f}")

    # Marking stops the servo leaning on the limit it just found.
    assert abs(session.target - session.position) < 1e-9

    # The marks become a calibration the same way cmd_survey builds one, and
    # it has to survive validation — which is what says the three marks are a
    # coherent description of a joint.
    zero = session.marks["zero"]
    entry = JointTravel(
        motor_id=1, label=joint_def(1)["label"], zero_mark="test fixture",
        measured_min=min(session.marks["min"] - zero, 0.0),
        measured_max=max(session.marks["max"] - zero, 0.0),
        margin=0.005, gear_ratio=joint_def(1)["gear_ratio"],
        surveyed_at="2026-08-15")
    entry.validate()

    low, high = entry.limits()
    assert entry.measured_min < low < high < entry.measured_max, entry
    # The whole point of the exercise: the real travel is nothing like the
    # placeholder config.py carries for this joint.
    declared = config.declared_position_range(joint_def(1))
    assert entry.span() > 4 * (declared[1] - declared[0]), (
        f"surveyed {entry.span():.4f} rev vs declared "
        f"{declared[1] - declared[0]:.4f} — the fixture is not exercising "
        f"anything")


def test_travel_jog_is_bounded():
    """The jog refuses to leave the excursion cap, whatever the keyboard does.

    On a joint with no hard stop the thing a runaway jog reaches is the arm's
    own structure, so this is the backstop that has to hold even when the
    simulated joint would happily keep going.
    """
    sim.reset()

    async def run():
        controller = moteus.Controller(id=1)
        session = travel.JogSession(controller, moteus.Stream(controller),
                                    joint_def(1), step=0.002, excursion=0.02)
        await session.open()
        refusal = None
        for _ in range(200):
            refusal = session.nudge(+1) or refusal
            await session.tick()
            await asyncio.sleep(travel.LOOP_PERIOD)
        await session.close()
        return session, refusal

    session, refusal = asyncio.run(run())
    assert refusal and "excursion" in refusal, refusal
    assert session.target <= 0.02 + 1e-9, session.target
    # And the cap binds well inside where the machine would have stopped it.
    assert session.position < sim.joint(1).stop_high


def test_travel_zero_gates_startup():
    """A surveyed joint that has not been zeroed since power-up stops the
    control loop, and a zeroed one is not quietly rezeroed out from under."""
    motor_id = MANUAL_HOME_MOTOR_ID          # J3: handled first, in phase 0
    entry = JointTravel(
        motor_id=motor_id, label=joint_def(motor_id)["label"],
        zero_mark="test fixture: scribed line on the elbow housing",
        measured_min=-0.02, measured_max=0.08, margin=0.005,
        gear_ratio=joint_def(motor_id)["gear_ratio"], surveyed_at="2026-08-15")
    calibration.use({motor_id: entry})
    try:
        # ── Not zeroed: servopos is what a power cycle leaves behind ──
        rig = Rig()
        sim.joint(motor_id).conf["servopos.position_min"] = "nan"
        sim.joint(motor_id).conf["servopos.position_max"] = "nan"
        with rig:
            wait_until(lambda: "Travel preflight" in rig.state.get_status(),
                       10.0, "the travel preflight to refuse")
            assert not rig.state.is_homing_complete(), (
                "the loop carried on past a joint that does not know where it is")

        # ── Zeroed: the simulator reports the surveyed limits, as a
        # controller carrying them in RAM would ──
        rig = Rig()
        # Somewhere other than zero, so a rezero would be unmissable.
        sim.joint(motor_id).raw = 0.01
        with rig:
            wait_until(lambda: motor_id in rig.state.get_joint_snapshot(),
                       10.0, "the control loop to register its joints")
            wait_until(lambda: rig.joint(motor_id).homed, 15.0,
                       f"J{motor_id} to come up in phase 0")
            assert "zeroed on its mark" in rig.state.get_status(), \
                rig.state.get_status()
            # THE check: `d rezero` moves the simulator's offset, and moving it
            # here would take zero off the operator's witness mark and put it
            # wherever the arm happened to be standing.
            assert sim.joint(motor_id).offset == 0.0, (
                f"J{motor_id} was rezeroed at startup, discarding the zero "
                f"travel.py established on the mark")
    finally:
        calibration.reload()


# ─── The boundary check on the stopless joints ───────────────────────────────
#
# J1-J3 have no hard stop, so what holds them inside their travel is a stack of
# four guards rather than a piece of metal:
#
#   1. JointTravel.limits()  the measurement, less a margin      calibration.py
#   2. position_range()      a survey overrides the declared placeholder
#   3. the control loop      clamp() on every path a target can arrive by
#   4. servopos, in RAM      the firmware's own guard, under the software one
#
# tests.py covers 1 and 2 as arithmetic, and 4 as the evidence that an axis was
# zeroed on this power cycle.  What only exists while the loop is running is 3,
# and 4 as an actual guard — which is what these three cover.
#
# Every survey here is a fixture.  Testing against whatever cal/joint-travel.json
# this machine happens to carry would make the assertions move with the arm.

_ZERO_MARK = "test fixture: scribed line on the housing, aligned with the seam"


def _surveyed_travel(motor_id: int, measured_min: float, measured_max: float,
                     margin: float = 0.005) -> JointTravel:
    """The record `travel.py survey` would have written for this joint."""
    jdef = joint_def(motor_id)
    return JointTravel(
        motor_id=motor_id, label=jdef["label"], zero_mark=_ZERO_MARK,
        measured_min=measured_min, measured_max=measured_max, margin=margin,
        gear_ratio=jdef["gear_ratio"], surveyed_at="2026-08-15")


@contextlib.contextmanager
def surveyed(*entries: JointTravel):
    """Install surveys for the duration of the block, and take them out again.

    Has to wrap the Rig rather than sit inside it: sim.py reads position_range()
    when it builds a joint and answers `conf get servopos.*` out of the same
    calibration, so a survey installed afterwards would describe a joint the
    simulator was already constructed without.
    """
    calibration.use({entry.motor_id: entry for entry in entries})
    try:
        yield
    finally:
        calibration.reload()


def test_surveyed_travel_binds_every_input_path():
    """A survey is the boundary the control loop enforces, by every route a
    target can reach it: playback, gamepad and the slider.

    The fixture is 5.6x the placeholder config.py declares for J1, which is the
    shape a real survey has — the declared ±4.5° is a conversion of a motor-rev
    placeholder, not a measurement of the machine.  So this is also the check
    that a survey is genuinely *in force* rather than merely returned by
    position_range(): the joint has to be able to reach past the old declared
    limit, and has to stop at the new one.
    """
    entry = _surveyed_travel(1, measured_min=-0.070, measured_max=0.080)
    low, high = entry.limits()                      # -0.065 .. +0.075
    declared_low, declared_high = config.declared_position_range(joint_def(1))
    assert high > 3 * declared_high, (
        f"fixture is not exercising the override: surveyed {high:+.5f} vs "
        f"declared {declared_high:+.5f}")
    # Inside the simulated machine, so what stops the joint is the limit under
    # test and not sim.py's structural bound standing in for the real one.
    assert high < sim.SIM_TRAVEL / joint_def(1)["gear_ratio"]

    with surveyed(entry), Rig() as rig:
        rig.bring_up()
        assert position_range(joint_def(1)) == (low, high)

        def watch(seconds: float, include_target: bool = True):
            """Poll the joint, returning the extremes it reached.

            include_target=False for the slider path, where the stored target
            is deliberately left alone: the GUI's slider already spans
            position_range(), so the loop clamps what it *commands* rather than
            rewriting the operator's number underneath them. Playback and the
            gamepad both compute the target themselves, so there the clamped
            value is written back and has to be checked too.
            """
            lowest = highest = rig.joint(1).actual_rev
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                joint = rig.joint(1)
                values = ((joint.actual_rev, joint.target_rev) if include_target
                          else (joint.actual_rev,))
                for value in values:
                    lowest, highest = min(lowest, value), max(highest, value)
                time.sleep(0.02)
            return lowest, highest

        # ── Slider: the target is not clamped, the command is ──
        # The GUI's own slider spans position_range(), so out-of-range here
        # stands in for what can still arrive — a stale timeline, a restored
        # session, anything holding a number from before the survey.
        rig.state.set_target(1, high * 10)
        _, highest = watch(6.0, include_target=False)
        assert highest <= high + 0.02 * span(1), (
            f"J1 was driven to {highest:+.5f}, past its surveyed "
            f"position_max {high:+.5f}")
        assert abs(rig.joint(1).actual_rev - high) < 0.06 * span(1), (
            f"J1 stopped at {rig.joint(1).actual_rev:+.5f} rather than on its "
            f"limit {high:+.5f}")
        # ...and the survey really did move the boundary: the joint is standing
        # well past where config.py's placeholder would have stopped it.
        assert rig.joint(1).actual_rev > declared_high * 2, (
            f"J1 never left the declared range, so nothing here proves the "
            f"survey is in force")

        # ── Playback: a keyframe past the limit is clamped, not tracked ──
        # Drop the slider's out-of-range number first, so what the next two
        # paths are measured against is the joint rather than the leftover.
        rig.state.set_target(1, rig.joint(1).actual_rev)
        store = rig.state.keyframes
        store.add(Keyframe(time=0.0, positions={1: rig.joint(1).actual_rev},
                           ease_type=EaseType.LINEAR))
        store.add(Keyframe(time=1.5, positions={1: high * 3},
                           ease_type=EaseType.LINEAR))
        store.start_playback(from_time=0.0)
        _, highest = watch(3.0)
        wait_until(lambda: not store.is_playing(), 4.0, "playback to end")
        assert highest <= high + 0.02 * span(1), (
            f"playback drove J1 to {highest:+.5f}, past {high:+.5f}")
        # Playback clamps the stored target too, so the panel shows where the
        # joint really is rather than the number the timeline asked for.
        assert rig.joint(1).target_rev <= high + 1e-9, rig.joint(1).target_rev

        # ── Gamepad: a held stick integrates velocity, and stops at the end ──
        # JOINT_AXIS inverts left_x, so a stick held to +1.0 walks J1 negative,
        # toward the far end of the survey from where playback left it.
        rig.state.set_mode(InputMode.GAMEPAD)
        rig.state.update_gamepad(connected=True, device_name="sim-pad",
                                 left_x=1.0)
        lowest, _ = watch(4.0)
        assert lowest >= low - 0.02 * span(1), (
            f"the stick walked J1 to {lowest:+.5f}, past its surveyed "
            f"position_min {low:+.5f}")
        assert abs(rig.joint(1).target_rev - low) < 1e-6, (
            f"the stick stopped short at {rig.joint(1).target_rev:+.5f} "
            f"instead of at {low:+.5f} — the clamp is not what held it")


def test_one_way_travel_clamps_at_the_zero_mark():
    """J3 travels one way from its mark, and the negative bound is the mark.

    The case the margin arithmetic is built around: with zero at a measured
    end, limits() reduces that end's margin rather than returning a range the
    joint's own start pose falls outside of.  If it did not, the loop would
    spend every cycle clamping the target away from where the arm is standing,
    starting on the first one.
    """
    entry = _surveyed_travel(MANUAL_HOME_MOTOR_ID,
                             measured_min=0.0, measured_max=0.060)
    low, high = entry.limits()
    assert low == 0.0 and abs(high - 0.055) < 1e-9, (low, high)
    applied_low, applied_high = entry.margin_applied()
    assert applied_low == 0.0 and abs(applied_high - 0.005) < 1e-9, (
        entry.margin_applied())

    with surveyed(entry), Rig() as rig:
        rig.bring_up()
        motor_id = MANUAL_HOME_MOTOR_ID
        assert position_range(joint_def(motor_id)) == (low, high)

        rig.settle(motor_id, high * 0.5)

        # Drive hard negative. There is no structure to stop it and no hard
        # stop to home into — the only thing between the elbow and the far side
        # of its travel is this limit.
        rig.state.set_target(motor_id, -1.0)
        lowest = rig.joint(motor_id).actual_rev
        deadline = time.monotonic() + 6.0
        while time.monotonic() < deadline:
            lowest = min(lowest, rig.joint(motor_id).actual_rev)
            time.sleep(0.02)

        assert lowest >= low - 0.02 * span(motor_id), (
            f"J{motor_id} went to {lowest:+.5f}, below the zero mark its whole "
            f"travel is measured from")
        assert abs(rig.joint(motor_id).actual_rev - low) < 0.08 * span(motor_id), (
            f"J{motor_id} stopped at {rig.joint(motor_id).actual_rev:+.5f} "
            f"rather than on its limit {low:+.5f}")


def test_servopos_guards_under_the_software_clamp():
    """The firmware limits are a second guard, not a restatement of the first.

    `travel.py zero` stamps the surveyed travel into servopos for exactly the
    case this commands: a position that never passed through position_range()
    at all.  Nothing in the application sends one — which is the point, since
    the guard is there for the paths nobody audited.  So this bypasses
    control.py and talks to the controller the way tune.py or a stray script
    would, and checks the joint still stops where the survey says.
    """
    entry = _surveyed_travel(1, measured_min=-0.070, measured_max=0.080)
    low, high = entry.limits()
    jdef = joint_def(1)

    with surveyed(entry):
        sim.reset()

        async def drive_past(target: float) -> float:
            controller = moteus.Controller(id=1)
            await controller.set_stop()
            deadline = time.monotonic() + 4.0
            while time.monotonic() < deadline:
                await controller.set_position(
                    position=target, velocity=0.0,
                    velocity_limit=jdef["velocity_limit"],
                    accel_limit=jdef["accel_limit"],
                    maximum_torque=config.joint_torque_limit(jdef),
                    query=True)
                await asyncio.sleep(travel.LOOP_PERIOD)
            await controller.set_stop()
            return sim.joint(1).position

        landed = asyncio.run(drive_past(high * 10))
        assert landed <= high + 1e-6, (
            f"a raw command past position_max put J1 at {landed:+.5f}; "
            f"servopos should have held it at {high:+.5f}")
        assert landed > config.declared_position_range(jdef)[1], (
            "the joint never reached the surveyed limit, so what stopped it is "
            "not established")

        landed = asyncio.run(drive_past(low * 10))
        assert landed >= low - 1e-6, (
            f"a raw command past position_min put J1 at {landed:+.5f}; "
            f"servopos should have held it at {low:+.5f}")


if __name__ == "__main__":
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    started = time.monotonic()
    for t in tests:
        print(f"\n─── {t.__name__} " + "─" * (52 - len(t.__name__)))
        t()
        print(f"  ok  {t.__name__}")
    print(f"\n{len(tests)} integration checks passed "
          f"in {time.monotonic() - started:.1f}s.")
    sys.exit(0)
