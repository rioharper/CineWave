#!/usr/bin/env python3
"""
tests_sim.py — integration self-check for the parts tests.py cannot reach.

    python3 tests_sim.py

tests.py covers the moteus-free logic. This runs the *real* control loop from
control.py against the simulator in sim.py, with no GUI and no hardware, and
checks the things that used to need the arm attached: the startup handshake,
hard-stop homing, slider slew limiting, the E-Stop re-sync, fault recovery,
and keyframe playback driving the joints.

Takes ~20 s, most of it homing and playback running in real time.
"""

import asyncio
import sys
import threading
import time

import sim

sim.install()   # must precede the control/homing imports below

import config
import demo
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
        rig.state.update_gamepad(left_x=-1.0)
        time.sleep(1.5)
        assert rig.joint(1).target_rev <= at(1, 1.0) + 1e-6, \
            "J1 walked past its limit"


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
