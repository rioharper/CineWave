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
import math
import sys
import threading
import time
from types import SimpleNamespace

import sim

sim.install()   # must precede the control/homing imports below

import moteus

import calibration
import config
import demo
import travel
import tune
from calibration import JointTravel
from config import (
    DEFAULT_VELOCITY_LIMIT,
    JOINT_DEFS,
    MANUAL_HOME_MOTOR_ID,
    joint_def,
    position_range,
)
from control import _build_homing_config, control_loop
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
        # Confirm FIRST, then wait for homed — which is the reverse of what
        # this used to do, and the reverse is the point. An unsurveyed
        # manual-home joint is now left de-energised for the placement and only
        # becomes `homed` once the operator confirms, because `homed` is what
        # _hold_positions() acts on and holding was what fought the hand doing
        # the placing. Waiting for `homed` before confirming therefore waits
        # forever. The flag is sticky, so setting it before phase 0 reaches its
        # wait loop is safe rather than a race.
        self.state.confirm_manual_home()
        wait_until(lambda: self.joint(MANUAL_HOME_MOTOR_ID).homed, 10.0,
                   f"J{MANUAL_HOME_MOTOR_ID} to come up in phase 0")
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

        # A homed joint is PARKED at its mechanical center, and its hard stop
        # sits hard_stop_to_center revs away — the real geometry.
        #
        # What it is not, and cannot be, is *reporting* 0 there. `d rezero`
        # snaps to a lattice one rotor turn apart (Finding 20), which is 72° on
        # a 5:1 capstan, so the nearest representable point to the center can be
        # half a turn — 36° — away from it. That is the hardware's, not a bug,
        # and the only correct response is to know the offset and shift the
        # limits by it, which homing.py does.
        #
        # So these assert the geometry rather than the labelling: where the
        # joint physically IS, and that the stop sits the right distance below
        # wherever the center ended up reading.
        for jdef in JOINT_DEFS:
            if not jdef.get("needs_homing"):
                continue
            motor_id = jdef["motor_id"]
            stop = sim.joint(motor_id)
            half_turn = 0.5 / jdef["gear_ratio"]

            true_center = stop.hard_stop + jdef["hard_stop_to_center"]

            # Reported zero is a lattice point NEAR the mechanical center, not
            # on it. The loop parks the joint at reported zero, so it sits up
            # to half a rotor turn off center and there is no way to do better
            # — the lattice's phase is set by the physical rotor angle.
            assert abs(stop.raw - true_center) <= half_turn + 1e-6, (
                f"{jdef['label']}: parked at raw {stop.raw:+.4f}, which is "
                f"further than one half rotor turn ({half_turn:.4f}) from the "
                f"mechanical center {true_center:+.4f} — the centering move "
                f"did not compensate the rezero snap at the stop")

            # THIS is the safety-relevant invariant, and it holds exactly: the
            # firmware window, mapped back through the offset, has to bound the
            # joint's real travel about its real center. Getting this wrong
            # points a correct-looking limit at the wrong part of the machine,
            # which is the same shape of failure as §3's gear ratio and §9's
            # un-zeroed survey.
            # ...to within the centering tolerance, because the limits are
            # stamped about wherever the centering move actually stopped rather
            # than about the ideal center. That is pre-existing behaviour and
            # it is bounded by the thing that bounds the centering move.
            slack = _build_homing_config(jdef).centering_tolerance + 1e-6
            for register, declared in (("position_min", jdef["position_min"]),
                                       ("position_max", jdef["position_max"])):
                reported_limit = float(stop.conf_get(f"servopos.{register}"))
                raw_limit = reported_limit + stop.offset
                assert abs(raw_limit - (true_center + declared)) < slack, (
                    f"{jdef['label']}: servopos.{register} is "
                    f"{reported_limit:+.4f}, which is raw {raw_limit:+.4f} — "
                    f"but the joint's real limit is {true_center + declared:+.4f} "
                    f"(center {true_center:+.4f} {declared:+.4f}). The window "
                    f"bounds the wrong arc by "
                    f"{raw_limit - true_center - declared:+.4f} rev, more than "
                    f"the {slack:.4f} the centering tolerance allows")


def test_manual_home_joint_is_free_while_being_placed():
    """The elbow must not be driven while the operator is positioning it.

    Phase 0 used to `d rezero 0` at the power-up pose and then hold the joint
    there at its full torque budget — 25 Nm on J3 — while the status line read
    "Position J3 by hand, then click Confirm J3". Pushing the joint made the
    servo push it straight back, which is what an operator at the machine
    reported on 2026-08-16 as the elbow "going in the opposite direction".

    The instruction and the behaviour disagreed, and the behaviour won. Zero is
    now taken AT the confirmation, which is the only moment "where the operator
    put it" is knowable.
    """
    motor_id = MANUAL_HOME_MOTOR_ID
    with Rig() as rig:
        wait_until(
            lambda: all(j["motor_id"] in rig.state.get_joint_snapshot()
                        for j in JOINT_DEFS),
            5.0, "the control loop to register its joints")

        # Deliberately NOT confirming: this is the placement window.
        joint = sim.joint(motor_id)
        time.sleep(0.6)                      # let phase 0 reach its wait loop
        assert not rig.joint(motor_id).enabled, (
            "the joint reports itself powered while the operator is being told "
            "to move it by hand")

        origin = joint.raw
        placed = origin + 0.02               # the operator moves it 7.2 deg
        joint.raw = placed
        time.sleep(0.8)

        # Gravity droop still acts — that is the simulator being honest about
        # an unpowered joint — so this asserts the joint did not get DRIVEN
        # BACK, rather than that it held perfectly still.
        assert abs(joint.raw - placed) < abs(joint.raw - origin), (
            f"J{motor_id} was pushed from {placed:+.5f} back toward its "
            f"power-up pose {origin:+.5f} and is now at {joint.raw:+.5f} — "
            f"the placement hold is fighting the operator again")

        rig.state.confirm_manual_home()
        wait_until(lambda: rig.joint(motor_id).homed, 10.0, "confirmation")

        # Confirming is what makes the placed pose zero, and what starts the
        # hold. Both, and in that order.
        assert rig.joint(motor_id).enabled
        assert abs(rig.joint(motor_id).actual_rev) < 0.01, (
            f"zero was not taken at the placed pose: it reads "
            f"{rig.joint(motor_id).actual_rev:+.5f}")


def test_phase_0_clears_a_stale_firmware_window_before_rezeroing():
    """The manual-home joint must not inherit servopos from a retired survey.

    Phase 2 clears `servopos` on every unsurveyed joint before it rezeros, and
    says why: "a rezero at an arbitrary pose cannot lock the joint out of its
    own travel". The manual-home joint never reached that code — phase 0 put it
    in `controllers` first, so phase 2's loop skipped it — and phase 0 rezeroed
    without clearing anything. One joint on the arm, and the only one whose zero
    is a hand placement rather than a stop or a mark.

    Read off the hardware 2026-08-16, hours after J3's survey was retired:

        motor 3   servopos [-0.083364, +0.165059]
        motor 2   servopos [nan, nan]

    which is `controller_limits()` for the retired survey to the last digit.
    travel.py writes servopos in RAM at every zero, RAM outlives everything
    short of a power cycle, and taking the calibration FILE out of service does
    not reach the controller. `_verify_travel_zero` cannot catch it either: it
    skips any joint with no calibration entry, which is exactly what retiring
    the survey made this one.
    """
    motor_id = MANUAL_HOME_MOTOR_ID
    retired = (-0.0833636474609375, 0.1650592041015625)

    def stamp(low, high):
        """What travel.py left in the controller's RAM, as `conf set` would."""
        rig = Rig()                       # resets sim.joints; must precede this
        sim.joint(motor_id).conf["servopos.position_min"] = repr(low)
        sim.joint(motor_id).conf["servopos.position_max"] = repr(high)
        return rig

    # ── The real thing off the machine ──
    with stamp(*retired) as rig:
        rig.bring_up()
        for bound in ("min", "max"):
            raw = sim.joint(motor_id).conf_get(f"servopos.position_{bound}")
            assert math.isnan(float(raw)), (
                f"J{motor_id} came up still carrying servopos.position_{bound} "
                f"= {raw} from a survey that is no longer in service — the "
                f"window is measured from a mark the rezero has just replaced")

    # ── And a window placed where it would actually trap the joint ──
    # The retired numbers happen to bracket the post-rezero zero, so clearing
    # them is hygiene rather than rescue. This is the same defect with the
    # window somewhere less lucky, which is what a stale zero looks like when
    # the operator places the elbow anywhere but where the survey was taken.
    low, high = position_range(joint_def(motor_id))
    with stamp(high * 0.4, high * 0.6) as rig:
        rig.bring_up()
        rig.settle(motor_id, at(motor_id, 0.9))
        rig.settle(motor_id, at(motor_id, -0.9))
        reached = rig.joint(motor_id).actual_rev
        assert reached < high * 0.4, (
            f"J{motor_id} stopped at {reached:+.5f} rev, inside a firmware "
            f"window it should no longer be carrying — this is the shape of "
            f"'the target changes, the velocity changes, and the joint stays "
            f"put'")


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


def test_travel_stall_relieves_instead_of_leaning():
    """Pushing into the end of travel must not hold full torque indefinitely.

    This is the survey's dominant heat source and it is spent in the one place
    a survey has to go: into the limit. The target sits ahead of a joint that
    cannot follow, kp x error saturates, and the servo holds max_torque with
    nothing moving — 26 W into J1's windings. The board reached 55 C during a
    real survey, past the 50 C where the controller starts derating torque, so
    the joint gets stickier the longer you lean and the natural response is to
    lean harder.
    """
    sim.reset()
    motor_id = 1
    controller = moteus.Controller(id=motor_id)
    session = travel.JogSession(controller, moteus.Stream(controller),
                                joint_def(motor_id), step=0.002, excursion=0.25)

    async def drive_into_the_stop():
        await session.open()
        try:
            deadline = time.monotonic() + 25.0
            while not session.stalled and time.monotonic() < deadline:
                session.nudge(+1)
                await session.tick()
                await asyncio.sleep(travel.LOOP_PERIOD)
            assert session.stalled, "never reached the simulated end of travel"

            # The relief runs in the same tick that confirms the stall.
            leaning = session.target - session.position
            refusal = session.nudge(+1)
            return leaning, refusal
        finally:
            await session.close()

    leaning, refusal = asyncio.run(drive_into_the_stop())

    assert abs(leaning) < 1e-9, (
        f"still leaning {leaning:+.5f} rev on the limit after the stall was "
        f"confirmed — that following error is what saturates the torque")
    assert refusal and "STALLED" in refusal, (
        f"a push straight back into the confirmed stall was allowed: {refusal}")
    # Getting OFF the limit is always allowed — refusing that would trap the
    # operator against the thing they just found.
    assert session.nudge(-1) is None, "jogging away from the stall was refused"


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
    #
    # THE MULTIPLE CAME DOWN 4x → 2.5x ON 2026-08-16, when J1's declared travel
    # was widened ±10° → ±20° on operator confirmation. Unlike the fixture in
    # test_surveyed_travel_binds_every_input_path, the surveyed span here is not
    # ours to raise: it is whatever the simulated joint actually stops at, i.e.
    # 2 * sim.SIM_TRAVEL / gear_ratio = 0.29 rev less the margin. Against a
    # declared 0.111 that is 2.6x, so 4x had become unreachable by any edit
    # short of moving the simulator's structure.
    #
    # 2.5x still says what this assertion is for — a surveyed 104° against a
    # declared 40° is not a joint whose placeholder happened to be right. But
    # the gap is closing as the declared numbers get better, which is the good
    # direction for the machine and the bad direction for this guard: once J1
    # declares more than ±26° the check stops being able to distinguish
    # anything, and the honest move then is to delete it rather than shave it
    # again.
    declared = config.declared_position_range(joint_def(1))
    assert entry.span() > 2.5 * (declared[1] - declared[0]), (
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
    gear_ratio = joint_def(motor_id)["gear_ratio"]
    # Where travel.py would have left the joint standing on its mark, and the
    # lattice point `d rezero 0` snaps to from there — 1/80 rev apart, so this
    # is 0.0025 rev (0.9°) off the mark and there is nothing to be done about
    # it (Finding 20). A record without a residual has never been zeroed and
    # cannot pass the preflight, which is the FIRST half of this test.
    turn = 1.0 / gear_ratio
    raw_at_mark = 0.01
    residual = raw_at_mark - round(raw_at_mark / turn) * turn
    assert abs(residual) > 1e-9, "pick a pose that is not already on the lattice"

    entry = JointTravel(
        motor_id=motor_id, label=joint_def(motor_id)["label"],
        zero_mark="test fixture: scribed line on the elbow housing",
        measured_min=-0.02, measured_max=0.08, margin=0.005,
        gear_ratio=gear_ratio, surveyed_at="2026-08-15",
        zero_residual=residual)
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
        # Park on the mark and zero there, as travel.py would have before the
        # loop was ever started. That leaves a non-zero offset, so a rezero at
        # startup would be unmissable.
        sim.joint(motor_id).raw = raw_at_mark
        sim.joint(motor_id).console("d rezero 0")
        zeroed_offset = sim.joint(motor_id).offset
        assert abs(zeroed_offset) > 1e-9, "the fixture did not establish a zero"
        assert abs(sim.joint(motor_id).position - residual) < 1e-12, (
            "the simulated zeroing did not land on the lattice point the "
            "record was built from")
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
            assert sim.joint(motor_id).offset == zeroed_offset, (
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
                     margin: float = 0.005,
                     zero_residual: float = 0.0) -> JointTravel:
    """The record `travel.py survey` would have written for this joint.

    zero_residual defaults to 0.0 rather than None because these fixtures stand
    for a joint that HAS been zeroed — a record without one has never been, and
    control.py's travel preflight refuses to drive it, which is a different
    scenario (test_travel_zero_gates_startup covers it). 0.0 is also exactly
    what the simulator produces: its joints start at raw 0, which is on the
    lattice, so `d rezero 0` lands on it exactly.
    """
    jdef = joint_def(motor_id)
    return JointTravel(
        motor_id=motor_id, label=jdef["label"], zero_mark=_ZERO_MARK,
        measured_min=measured_min, measured_max=measured_max, margin=margin,
        gear_ratio=jdef["gear_ratio"], surveyed_at="2026-08-15",
        zero_residual=zero_residual)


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

    The fixture is several times what config.py declares for J1, which is the
    shape a real survey has — a survey measures the machine, where the declared
    number is what somebody could state without one.  So this is also the check
    that a survey is genuinely *in force* rather than merely returned by
    position_range(): the joint has to be able to reach past the old declared
    limit, and has to stop at the new one.

    GROWN TWICE ON 2026-08-16, and the assertion below is why both times.  J1's
    declared travel went ±4.5° → ±10° → ±20° as an operator confirmed more of
    the real swing, and each step quietly shrank the ratio the old fixture had
    against it — at which point this test would still have passed while barely
    exercising the override it exists to prove.  The guard caught both, so the
    fixture moved rather than the guard.

    THE MULTIPLE CAME DOWN 3x → 2.5x ON THE SECOND STEP, which is the guard
    giving ground for the first time and is worth being explicit about.  The
    fixture is squeezed between the declared travel below it and the assertion
    after it (sim.SIM_TRAVEL / gear_ratio = 0.15, the simulator's own structural
    bound — past that the joint stops for a reason that is not the limit under
    test).  At ±20° declared there is only 2.7x of room in that gap, so 3x had
    become unsatisfiable rather than merely unmet.  2.5x still proves what the
    guard is for: the joint has to reach well past the declared limit and stop
    at the surveyed one.  IF J1 IS EVER DECLARED WIDER THAN ±0.06 rev, this
    fixture has run out of room and the honest fix is to move the test to a
    joint with a smaller declared travel, not to keep shaving the multiple.
    """
    entry = _surveyed_travel(1, measured_min=-0.135, measured_max=0.150)
    low, high = entry.limits()                      # -0.130 .. +0.145
    declared_low, declared_high = config.declared_position_range(joint_def(1))
    assert high > 2.5 * declared_high, (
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
        #
        # The window is SIZED FROM THE JOINT, not hardcoded. In slider mode
        # control.py ramps the commanded target at slew_rate — 0.0125 rev/s on
        # J1 — so arriving at the limit takes (distance / slew_rate) seconds
        # and no shorter wait will do it. The previous fixed 6.0 s exactly fit
        # the previous fixture (0.075 / 0.0125), which is why widening J1's
        # declared travel broke this test twice over: once on the 3x guard
        # above, and then again here when the larger fixture no longer fitted
        # the window. Deriving it means the next change to either only has to
        # be made once.
        rig.state.set_target(1, high * 10)
        slew = joint_def(1).get("slew_rate", config.DEFAULT_SLEW_RATE)
        reach = abs(high - rig.joint(1).actual_rev) / slew
        _, highest = watch(reach + 2.0, include_target=False)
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


def test_apply_zero_records_the_lattice_point_and_demands_it_back():
    """travel.py's zeroing, which is where the residual is established.

    The old check asked "did rezero return 0", which the firmware can only
    answer by luck and which refused every geared joint on the arm. The new one
    asks whether zeroing reached the SAME lattice point the survey did — a
    different point means the arm is a whole rotor turn from the pose the
    travel was measured from, which is exactly what zeroing exists to catch and
    what nothing else on a stopless joint can see.
    """
    import os

    saved_path = calibration._path
    tmp = "_tests_sim_apply_zero.json"
    calibration.set_path(tmp)
    try:
        sim.reset()
        joint = sim.joint(1)
        turn = 1.0 / joint_def(1)["gear_ratio"]
        joint.raw = 4.0 * turn + turn / 3.0        # deliberately off-lattice

        controller = moteus.Controller(id=1)
        stream = moteus.Stream(controller)
        entry = _surveyed_travel(1, -0.070, 0.080, zero_residual=None)

        zeroed = asyncio.run(travel._apply_zero(controller, stream, entry))

        assert zeroed.zero_residual is not None, "the residual was not recorded"
        assert abs(zeroed.zero_residual) <= turn / 2.0 + 1e-9
        assert abs(zeroed.zero_residual - joint.position) < 1e-12

        # servopos is stamped in the controller's frame, not the mark's.
        low, high = zeroed.controller_limits()
        assert abs(float(joint.conf["servopos.position_min"]) - low) < 1e-12
        assert abs(float(joint.conf["servopos.position_max"]) - high) < 1e-12
        assert abs(low - zeroed.limits()[0]) > 1e-9, (
            "this joint's residual is zero, so the test cannot tell the two "
            "frames apart — pick a different pose")

        # Zeroing again on the same mark reaches the same point and is accepted.
        asyncio.run(travel._apply_zero(controller, stream, zeroed))

        # A WHOLE rotor turn off shifts the pose and the lattice point
        # together, so the residual is identical and this is blind to it. That
        # is not a gap in the check — the rotor encoder is absolute only within
        # one turn, which is the same fact that creates the lattice, so nothing
        # on the bus can see it. Asserted so the limit stays documented.
        joint.raw += turn
        asyncio.run(travel._apply_zero(controller, stream, zeroed))

        # Sub-turn misplacement is what it does catch, and it tracks 1:1 — so
        # this is a check on the operator's parking to AT_MARK_TOLERANCE
        # (0.18°), far finer than "did rezero return 0" could ever express.
        joint.raw += turn / 4.0
        try:
            asyncio.run(travel._apply_zero(controller, stream, zeroed))
        except RuntimeError as exc:
            assert "not on the mark" in str(exc), exc
        else:
            raise AssertionError(
                f"parking {turn / 4.0 * 360:.2f} deg off the mark was "
                "accepted, so the travel record describes a pose the arm is "
                "not standing in")
    finally:
        calibration.set_path(saved_path)
        calibration.reload()
        if os.path.exists(tmp):
            os.remove(tmp)


def test_zero_snaps_to_a_rotor_turn_lattice_and_everything_follows():
    """`d rezero 0` cannot put the mark at 0, and the whole stack has to agree
    about where it did put it (Finding 20).

    The rotor encoder is absolute within one rotor turn and nothing sits on the
    output, so the reachable positions are a lattice 1/N joint rev apart — 4.5°
    at 80:1. Zeroing snaps to the nearest point. That is not an error to
    tolerate; it is the reference the joint has, and the firmware window, the
    software clamp and the preflight must all be expressed in it or they bound
    different parts of the machine.
    """
    sim.reset()
    joint = sim.joint(1)
    turn = 1.0 / joint_def(1)["gear_ratio"]

    # Park the joint a third of a rotor turn off the lattice and zero there.
    joint.raw = 3.5 * turn + turn / 3.0
    joint.console("d rezero 0")
    residual = joint.position

    assert abs(residual) <= turn / 2.0 + 1e-9, (
        f"rezero landed {residual:.6f} rev from the mark, more than the "
        f"{turn / 2.0:.6f} half-turn that snapping can produce")
    assert abs(residual) > 1e-6, (
        "this test is pointless if the pose happened to be on the lattice")
    # Snapping quantizes the operator's placement error away rather than adding
    # to it: the same physical pose always selects the same lattice point.
    joint.console("d rezero 0")
    assert abs(joint.position - residual) < 1e-12, "rezero was not repeatable"

    # Everything downstream now has to be in the frame that produced.
    entry = _surveyed_travel(1, -0.070, 0.080, zero_residual=residual)
    mark_low, mark_high = entry.limits()
    ctrl_low, ctrl_high = entry.controller_limits()

    assert abs((ctrl_low - mark_low) - residual) < 1e-12
    assert abs((ctrl_high - mark_high) - residual) < 1e-12

    with surveyed(entry):
        assert _pair_close(position_range(joint_def(1)), (ctrl_low, ctrl_high)), (
            "position_range returned mark-relative limits, so the software "
            "clamp bounds a different arc than the firmware window does")
        assert calibration.matches_servopos(entry, ctrl_low, ctrl_high)
        assert not calibration.matches_servopos(entry, mark_low, mark_high), (
            "the preflight accepted mark-relative limits, which is the exact "
            "half-rotor-turn misplacement this record exists to prevent")


def _pair_close(got, want, tolerance=1e-9):
    return all(abs(a - b) < tolerance for a, b in zip(got, want))


# ─── tune.py's excursion cap ─────────────────────────────────────────────────
#
# Every stage of tune.py was written against a bare output flange with
# unlimited travel, and several of them walk the joint without putting it back.
# These check that the cap added for J1-on-the-arm actually bounds them, using
# J1 because it is the joint whose travel is bounded by cable and structure
# rather than by a stop that would simply hold it.

TUNE_MOTOR_ID = 1


def tune_args(**overrides) -> SimpleNamespace:
    """The Namespace tune.py's parser would hand a stage, minus the parsing.

    Spelled out rather than driven through argparse so a test says what it is
    testing. Anything the stages read via getattr with a default is still
    listed, because a missing attribute would exercise the default instead of
    the value under test and pass for the wrong reason.
    """
    args = SimpleNamespace(
        id=TUNE_MOTOR_ID, probe_torque=None, probe_max=tune.PROBE_MAX,
        probe_seconds=None, max_excursion=None, sim=True,
        bare=False, reduction=80.0,
        max_breakaway=tune.BREAKAWAY_LIMIT_NM_INPUT,
        amplitude=0.005, kp_scales=[1.0], kd_scales=[1.0],
        max_overshoot=0.05, max_torque=30.0, settle_band=0.02, out=None,
    )
    for key, value in overrides.items():
        setattr(args, key, value)
    return args


def run_tune(stage, args, motor_id: int = TUNE_MOTOR_ID, setup=None):
    """Run one tune.py stage against the sim.

    Returns (result, peak_deg): what the stage returned, and the furthest the
    joint ever got from where it started, in degrees at the joint. The peak is
    sampled from a thread rather than read at the end because the thing being
    tested is the excursion, not the resting pose — a stage that swings 40 deg
    and comes back has still swung 40 deg.
    """
    sim.reset()
    if setup is not None:
        setup(sim.joint(motor_id))
    start = sim.joint(motor_id).position
    peak = 0.0
    done = threading.Event()

    def watch():
        nonlocal peak
        while not done.is_set():
            peak = max(peak, abs(sim.joint(motor_id).position - start))
            time.sleep(0.002)

    watcher = threading.Thread(target=watch, daemon=True, name="excursion")
    watcher.start()
    try:
        controller = moteus.Controller(id=motor_id,
                                       query_resolution=tune._query_resolution())
        stream = moteus.Stream(controller)
        result = asyncio.run(stage(controller, stream, args))
    finally:
        done.set()
        watcher.join(timeout=2.0)
    return result, peak * 360.0


def test_tune_check_stays_inside_its_excursion_budget():
    budget_deg = 7.0
    result, peak_deg = run_tune(tune.cmd_check,
                                tune_args(max_excursion=budget_deg))

    assert peak_deg <= budget_deg + 1e-6, (
        f"check walked J1 {peak_deg:.2f} deg against a {budget_deg} deg "
        "budget — the cap did not hold")
    # Uncapped, this stage swings +/-9 deg for direction and then nudges up to
    # 9 deg per site in one direction. A run that moved almost nothing would
    # satisfy the bound above while proving nothing about it.
    assert peak_deg > 1.0, (
        f"check only moved J1 {peak_deg:.2f} deg, so the budget was never "
        "under any pressure and this test would pass on a broken cap")
    assert result["direction_ok"]
    assert result["excursion_deg"] == budget_deg
    # The span the sites were spread over qualifies the uniformity number, so
    # it has to reach the record rather than only the console.
    assert 0 < result["site_span_deg"] <= budget_deg


def test_tune_sweep_alternates_so_the_joint_does_not_walk():
    # Six points at this amplitude is 10.8 deg of one-way drift if the sign
    # never alternates, which is what `_step` used to do: it commands
    # `start + amplitude` and never returns. That is over the budget, so the
    # old behaviour cannot complete this run — it aborts on the refusal in
    # _step. Completing IS the assertion.
    amplitude = 0.005
    points = 6
    budget_deg = 7.0
    assert points * amplitude * 360.0 > budget_deg, (
        "this test only bites while the same-signed drift would exceed the "
        "budget; lower the budget or raise the point count")

    result, peak_deg = run_tune(
        tune.cmd_sweep,
        tune_args(max_excursion=budget_deg, amplitude=amplitude,
                  kp_scales=[1.0, 2.0, 4.0], kd_scales=[1.0, 2.0]))

    assert len(result["results"]) == points
    assert peak_deg <= budget_deg + 1e-6, (
        f"sweep walked J1 {peak_deg:.2f} deg against a {budget_deg} deg budget")
    # Alternating leaves the joint oscillating between the anchor and one step
    # away from it, so the peak should be near a single step — plus whatever
    # the gate that runs first spent, which is capped at half the budget.
    ceiling = budget_deg * tune.GATE_SHARE + 2 * amplitude * 360.0
    assert peak_deg <= ceiling, (
        f"sweep peaked at {peak_deg:.2f} deg, over the {ceiling:.2f} deg a "
        "gate plus one alternating step should reach — it is still drifting")
    signs = {result_row["amplitude"] > 0 for result_row in result["results"]}
    assert signs == {True, False}, "the step sign never alternated"


def test_tune_refuses_a_step_that_would_leave_the_budget():
    # A budget that the direction gate fits inside but a single step does not.
    #
    # The gap is deliberately wide rather than tuned to the edge. `sweep` runs
    # check's gates first, so the budget has to hold the direction probe, three
    # breakaway sites AND the stop after each -- `_open_loop` now brakes and
    # verifies at rest, so travel after a probe cuts out is counted rather than
    # going unmeasured. This test is about which path refuses the step, not
    # about the smallest budget check can finish in, and at the old 1.0 deg the
    # gate itself finished at 1.06 and tripped the guard, passing for the wrong
    # reason. 18 deg of step against a 5 deg budget cannot be ambiguous.
    args = tune_args(max_excursion=5.0, amplitude=0.05)
    try:
        run_tune(tune.cmd_sweep, args)
    except RuntimeError as exc:
        assert "EXCURSION" in str(exc), f"wrong failure: {exc}"
        assert "Refused before commanding it" in str(exc), (
            "a step knows its target in advance, so it must be refused rather "
            f"than driven into the guard: {exc}")
    else:
        raise AssertionError(
            "a 3.6 deg step inside a 1.0 deg budget was allowed to run")


def test_tune_check_restores_the_firmware_limits_it_cleared():
    """check clears servopos for its probes; sweep then closes a loop.

    Leaving them cleared is right on a bare flange and wrong on the arm — the
    stage after this one drives a position loop, and NaN limits mean nothing
    below the excursion cap is guarding it.
    """
    def window(joint):
        joint.conf["servopos.position_min"] = "-0.05"
        joint.conf["servopos.position_max"] = "0.05"

    run_tune(tune.cmd_check, tune_args(max_excursion=7.0), setup=window)
    joint = sim.joint(TUNE_MOTOR_ID)
    assert joint.conf_get("servopos.position_min") == "-0.05", (
        "check cleared servopos for its probes and never put it back, so the "
        "sweep that follows would run with no firmware limit at all")
    assert joint.conf_get("servopos.position_max") == "0.05"


def test_tune_check_leaves_limits_clear_when_the_joint_parked_outside_them():
    """The other half: restoring a window the joint is outside faults 39.

    J2 came to rest 16 deg outside the limits config.py implied, and writing
    them back would have read as a seized drive. Refusing is the safe answer;
    doing it silently either way is not.
    """
    def elsewhere(joint):
        # A window nowhere near where the probes leave the joint.
        joint.conf["servopos.position_min"] = "0.10"
        joint.conf["servopos.position_max"] = "0.20"

    run_tune(tune.cmd_check, tune_args(max_excursion=7.0), setup=elsewhere)
    joint = sim.joint(TUNE_MOTOR_ID)
    assert abs(joint.position) < 0.10, (
        "the probes were expected to leave the joint outside that window; "
        "this test proves nothing if they did not")
    assert joint.conf_get("servopos.position_min").lower() == "nan", (
        "check restored a window the joint is parked outside — every "
        "subsequent position command would fault 39 and read as binding")


def test_tune_excursion_budget_comes_from_config_by_default():
    jdef = joint_def(TUNE_MOTOR_ID)
    low, high = position_range(jdef)
    expected_deg = ((high - low) / 2.0) * 360.0

    # Geared: the controller reports joint rev, so the budget converts 1:1.
    def build(args, ratio, reduction):
        controller = moteus.Controller(id=TUNE_MOTOR_ID)
        return asyncio.run(tune._excursion(args, moteus.Stream(controller), 0.0,
                                           ratio, reduction))

    budget = build(tune_args(), 1.0 / 80.0, 80.0)
    assert abs(budget.deg(budget.budget) - expected_deg) < 1e-9, (
        f"default budget {budget.deg(budget.budget):.3f} deg is not half of "
        f"J1's declared travel ({expected_deg:.3f} deg)")

    # Bare: the controller reports ROTOR rev, so the same physical angle is 80x
    # the number — and must still print as the same angle at the joint.
    bare_frame = build(tune_args(), 1.0, 80.0)
    assert abs(bare_frame.budget - budget.budget * 80.0) < 1e-9, (
        "the budget did not convert into the rotor frame, so it would bound "
        "the wrong quantity before `ratio` has run")
    assert abs(bare_frame.deg(bare_frame.budget) - expected_deg) < 1e-9, (
        "the budget converts into the rotor frame but does not report back at "
        "the joint, so the flag and the error message disagree on units")

    # The two escape hatches.
    assert build(tune_args(max_excursion=0), 0.0125, 80.0) is None
    assert build(tune_args(bare=True), 1.0, 80.0) is None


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
