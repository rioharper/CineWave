"""
control.py — Async moteus control loop running at 50 Hz.

Phases:
    0   — Hold the manual-home joint (J3) and wait for operator confirmation
    0.5 — Background task to hold positions while other joints home
    1   — Home joints that need it (hard-stop seek)
    2   — Initialize remaining non-homed joints (rezero at current position)
    3   — Main control loop: reads input mode, applies gamepad/slider/playback
          targets, commands motors, reads telemetry

Slider-mode slew-rate limiter:
    In slider mode the GUI can jump the target position instantly.  A per-joint
    slew-rate clamp limits how fast the commanded position ramps toward the
    desired target, preventing the moteus trajectory planner from demanding
    more torque than the motor can deliver (especially on gravity-loaded joints
    like J2).  Gamepad and playback modes are already rate-limited by design.

Fault recovery:
    When moteus reports mode=1 (fault), both the GUI target and the internal
    commanded target are snapped to the motor's actual position.  This prevents
    the slider range from drifting asymmetrically after gravity pulls the arm
    during a fault.  The same re-sync happens on E-Stop.
"""

from __future__ import annotations

import asyncio
import threading
import time

import moteus

from config import (
    JOINT_DEFS,
    MANUAL_HOME_MOTOR_ID,
    MANUAL_HOME_DEPENDENTS,
    CONTROL_RATE_HZ,
    DEFAULT_VELOCITY_LIMIT,
    DEFAULT_ACCEL_LIMIT,
    DEFAULT_SLEW_RATE,
    joint_def,
    joint_torque_limit,
    position_range,
    ratio_mismatch,
)
from gamepad import get_gamepad_velocity
from homing import home_joint, JointHomingConfig, HomingError
from models import InputMode, JointState, SharedState
from motion import clamp, slew_toward

MOTEUS_MODE_FAULT = 1

# How long a fault message holds the status line against the once-per-cycle
# "Ready ·" rewrite, so it is readable rather than a 20 ms flicker.
FAULT_MESSAGE_HOLD = 3.0    # seconds


# ─── Helpers ─────────────────────────────────────────────────────────────────

def _max_torque(motor_id: int) -> float:
    return joint_torque_limit(joint_def(motor_id))


async def _verify_gear_ratios(transport) -> None:
    """Refuse to drive anything until every controller agrees with config.py.

    config.py declares joint units and applies no reduction, which is only
    correct if each controller is carrying `rotor_to_output_ratio = 1/N` for
    that joint's N.  A controller still at 1.0 — an uncommissioned axis, or one
    that lost its config to a power cycle before `conf write` — would read
    every position, velocity and torque command as rotor-referenced and be
    wrong by a factor of N.

    That failure is silent in the worst possible way: the numbers stay
    syntactically valid, the joint just moves N times too far.  Cheap to check
    once at startup, so check it.
    """
    problems = []
    for jdef in JOINT_DEFS:
        label = jdef["label"]
        try:
            console = moteus.Stream(moteus.Controller(
                id=jdef["motor_id"], transport=transport))
            # `conf get` returns a bare value with no trailing OK, so the normal
            # command() wait never returns — see motor-commissioning.md §6.
            raw = await asyncio.wait_for(console.command(
                b"conf get motor_position.rotor_to_output_ratio\n",
                allow_any_response=True), 2.0)
            actual = float(raw.decode().strip())
        except Exception as exc:
            problems.append(f"{label}: could not read rotor_to_output_ratio "
                            f"({type(exc).__name__}: {exc})")
            continue
        problem = ratio_mismatch(jdef, actual)
        if problem:
            problems.append(problem)

    if problems:
        raise RuntimeError(
            "gear-ratio preflight failed — refusing to command any joint:\n  "
            + "\n  ".join(problems))


def _build_homing_config(jdef: dict) -> JointHomingConfig:
    if "hard_stop_to_center" not in jdef:
        raise KeyError(
            f"{jdef['label']}: needs_homing=True but no 'hard_stop_to_center' "
            f"in JOINT_DEFS — measure it with "
            f"`python3 homing.py --id {jdef['motor_id']} --measure`"
        )
    position_min, position_max = position_range(jdef)
    return JointHomingConfig(
        motor_id=jdef["motor_id"],
        hard_stop_to_center=jdef["hard_stop_to_center"],
        label=jdef["label"],
        homing_velocity=jdef.get("homing_velocity", -0.5),
        homing_max_torque=jdef.get("homing_max_torque", 0.15),
        stall_torque_threshold=jdef.get("stall_torque_threshold", 0.10),
        position_min=position_min,
        position_max=position_max,
    )


# ─── Telemetry ───────────────────────────────────────────────────────────────

def _make_query_resolution() -> moteus.QueryResolution:
    resolution = moteus.QueryResolution()
    resolution.mode = moteus.INT8
    resolution.position = moteus.F32
    resolution.velocity = moteus.F32
    resolution.torque = moteus.F32
    return resolution


# ─── Main Async Loop ─────────────────────────────────────────────────────────

async def control_loop(state: SharedState):
    period = 1.0 / CONTROL_RATE_HZ

    # Register all joints in shared state
    for jdef in JOINT_DEFS:
        with state._lock:
            state.joints[jdef["motor_id"]] = JointState()

    transport = None
    controllers: dict[int, moteus.Controller] = {}

    # ── Preflight: the controllers must agree with config.py's units ─────
    # Before anything is energized, because the whole point is to catch a
    # factor-of-N error while it is still only a number.
    try:
        state.set_status("Verifying gear ratios...")
        await _verify_gear_ratios(transport)
    except RuntimeError as exc:
        print(f"[CTRL] {exc}")
        state.set_status("Gear-ratio preflight failed — see console")
        return

    # ── Phase 0: Hold the manual-home joint and wait for confirmation ────

    try:
        jdef = joint_def(MANUAL_HOME_MOTOR_ID)
        if jdef:
            motor_id = jdef["motor_id"]
            label = jdef["label"]
            state.set_status(f"Initializing {label}...")

            controller = moteus.Controller(
                id=motor_id, query_resolution=_make_query_resolution(),
                transport=transport,
            )
            await controller.set_stop()
            await asyncio.sleep(0.1)

            # Take the current position as zero — there is no hard stop here.
            console = moteus.Stream(controller)  # moteus console, not stream.py
            await asyncio.sleep(0.02)
            await console.command(b"d rezero 0\n")
            await asyncio.sleep(0.05)
            await console.command(b"d stop\n")
            await asyncio.sleep(0.05)

            try:
                # Long-but-finite watchdog while the wrist joints block CAN
                # during homing.  _hold_positions() feeds it every 50 ms and
                # the main loop every 20 ms, so 5 s is plenty of margin — but
                # if the process dies the firmware cuts power instead of
                # holding the last command forever.
                await console.command(b"conf set servo.default_timeout_s 5.0\n")
                await asyncio.sleep(0.02)
            except Exception as e:
                print(f"[CTRL] {label} watchdog config error: {e}")

            controllers[motor_id] = controller
            state.update_joint(motor_id, homed=True, enabled=True)

            state.set_status(f"Position {label} by hand, then click "
                             f"Confirm J{MANUAL_HOME_MOTOR_ID}...")
            while not state.is_manual_home_confirmed() and not state.should_shutdown():
                result = await controller.set_position(
                    position=state.get_target(motor_id), velocity=0.5,
                    maximum_torque=_max_torque(motor_id), query=True,
                )
                if result is not None and hasattr(result, "values"):
                    state.update_joint(
                        motor_id,
                        actual_rev=result.values.get(moteus.Register.POSITION, 0.0),
                        actual_vel=result.values.get(moteus.Register.VELOCITY, 0.0),
                        actual_torque=result.values.get(moteus.Register.TORQUE, 0.0),
                    )
                await asyncio.sleep(0.02)

            state.set_status(f"{label} confirmed. Proceeding...")
            await asyncio.sleep(0.1)

    except Exception as e:
        state.set_status(f"ERROR initializing J{MANUAL_HOME_MOTOR_ID}: {e}")

    # ── Phase 0.5: Background position-hold while homing ─────────────────

    holding = True

    async def _hold_positions():
        while holding and not state.should_shutdown():
            snapshot = state.get_joint_snapshot()
            for motor_id, controller in list(controllers.items()):
                joint = snapshot.get(motor_id)
                if joint is None or not joint.homed:
                    continue
                try:
                    await controller.set_position(
                        position=state.get_target(motor_id), velocity=0.0,
                        maximum_torque=_max_torque(motor_id), query=False,
                    )
                except Exception:
                    pass
            await asyncio.sleep(0.05)

    hold_task = asyncio.create_task(_hold_positions())

    async def _stop_holding():
        nonlocal holding
        holding = False
        try:
            await hold_task
        except Exception:
            pass

    async def _stop_all():
        for controller in controllers.values():
            try:
                await controller.set_stop()
            except Exception:
                pass

    # ── Phase 1: Home joints that need it ────────────────────────────────

    if state.should_shutdown():
        await _stop_holding()
        print("[CTRL] Shutdown requested before homing — aborting.")
        await _stop_all()
        return

    for jdef in JOINT_DEFS:
        motor_id = jdef["motor_id"]
        label = jdef["label"]
        if not jdef.get("needs_homing", False):
            continue

        if motor_id in MANUAL_HOME_DEPENDENTS and not state.is_manual_home_confirmed():
            print(f"[CTRL] Skipping homing for {label} — J{MANUAL_HOME_MOTOR_ID} "
                  f"is not confirmed.")
            state.set_status(f"Skipped {label} homing "
                             f"(J{MANUAL_HOME_MOTOR_ID} not confirmed)")
            continue

        state.set_status(f"Homing {label}...")
        try:
            controllers[motor_id] = await home_joint(
                _build_homing_config(jdef), transport=transport, verbose=True)
            state.update_joint(motor_id, homed=True, enabled=True)
            state.set_status(f"{label} homed")
        except HomingError as e:
            state.set_status(f"HOMING FAILED: {e}")
        except Exception as e:
            state.set_status(f"ERROR: {e}")

    # ── Phase 2: Init non-homed joints ───────────────────────────────────

    for jdef in JOINT_DEFS:
        motor_id = jdef["motor_id"]
        if jdef.get("needs_homing", False) or motor_id in controllers:
            continue
        state.set_status(f"Initializing {jdef['label']}...")

        controller = moteus.Controller(
            id=motor_id, query_resolution=_make_query_resolution(),
            transport=transport,
        )
        await controller.set_stop()
        await asyncio.sleep(0.1)

        # Software enforces the JOINT_DEFS range for these; firmware limits
        # stay off so a rezero at an arbitrary pose cannot lock the joint out.
        console = moteus.Stream(controller)
        await console.command(b"conf set servopos.position_min NaN\n")
        await asyncio.sleep(0.02)
        await console.command(b"conf set servopos.position_max NaN\n")
        await asyncio.sleep(0.02)
        await console.command(b"d rezero 0\n")
        await asyncio.sleep(0.05)

        controllers[motor_id] = controller
        state.update_joint(motor_id, homed=True, enabled=True)

    await _stop_holding()

    with state._lock:
        state.homing_complete = True
    state.set_status("Ready")
    print("[CTRL] All joints initialized. Entering control loop.")

    # ── Phase 3: Main control loop ───────────────────────────────────────

    # commanded_targets tracks the slew-rate-limited position last sent to
    # each motor.  It ramps toward the GUI/gamepad target at a bounded rate so
    # the moteus trajectory planner never sees a step larger than it can
    # execute without torque saturation.
    commanded_targets: dict[int, float] = {
        motor_id: state.get_target(motor_id) for motor_id in controllers
    }

    # A fault message has to outlive the cycle that wrote it: the status line
    # is rewritten every 20 ms, so without a hold the operator never sees why
    # the arm dropped out.
    fault_message = ""
    fault_message_until = 0.0

    while not state.should_shutdown():
        loop_start = time.monotonic()

        # ── E-Stop: stop every motor, command nothing ──
        if state.is_estopped():
            state.keyframes.stop_playback()
            # Stop *and* query.  An unpowered arm keeps moving — a gravity-
            # loaded joint sags as soon as the torque goes away — so a re-sync
            # against the snapshot taken when the E-Stop landed would drift
            # further from reality every cycle, and re-enabling would lurch
            # the arm back up to a stale target.  Querying also keeps the GUI
            # position readouts live instead of frozen.
            snapshot = state.get_joint_snapshot()
            for motor_id, controller in controllers.items():
                state.update_joint(motor_id, enabled=False)
                joint = snapshot.get(motor_id)
                actual_rev = joint.actual_rev if joint is not None else 0.0

                try:
                    result = await controller.set_stop(query=True)
                except Exception as e:
                    print(f"[CTRL] Error stopping motor {motor_id}: {e}")
                    result = None

                if result is not None and hasattr(result, "values"):
                    # Defaults are the last known values, so a short query
                    # cannot yank a target to zero.
                    actual_rev = result.values.get(
                        moteus.Register.POSITION, actual_rev)
                    state.update_joint(
                        motor_id,
                        actual_rev=actual_rev,
                        actual_vel=result.values.get(moteus.Register.VELOCITY, 0.0),
                        actual_torque=result.values.get(moteus.Register.TORQUE, 0.0),
                        motor_mode=result.values.get(
                            moteus.Register.MODE,
                            joint.motor_mode if joint is not None else 0),
                    )

                commanded_targets[motor_id] = actual_rev
                state.set_target(motor_id, actual_rev)
            state.set_status("E-STOP ACTIVE  (B to reset / Start to enable)")
            await asyncio.sleep(period)
            continue

        mode = state.get_mode()
        gamepad = state.get_gamepad()
        speed = state.get_speed()
        is_playing = state.keyframes.is_playing()
        snapshot = state.get_joint_snapshot()
        using_gamepad = mode == InputMode.GAMEPAD and gamepad.connected

        # Interpolate once per cycle, not once per joint — playback time
        # advances with the wall clock, so per-joint calls would sample the
        # timeline at slightly different instants.
        playback_positions = (
            state.keyframes.interpolate(state.keyframes.get_playback_time())
            if is_playing else {}
        )

        for jdef in JOINT_DEFS:
            motor_id = jdef["motor_id"]
            controller = controllers.get(motor_id)
            joint = snapshot.get(motor_id)
            if controller is None or joint is None or not joint.homed:
                continue

            position_min, position_max = position_range(jdef)

            # ── Determine the desired target position ──
            if is_playing:
                desired = clamp(
                    playback_positions.get(motor_id, state.get_target(motor_id)),
                    position_min, position_max)
                state.set_target(motor_id, desired)

            elif using_gamepad:
                velocity = get_gamepad_velocity(gamepad, motor_id, speed)
                desired = clamp(state.get_target(motor_id) + velocity * period,
                                 position_min, position_max)
                state.set_target(motor_id, desired)

            else:
                # Slider mode — the GUI has already set the target directly
                desired = state.get_target(motor_id)

            # ── Slew-rate limit (slider mode only) ──
            # Gamepad already integrates velocity at a controlled rate and
            # playback interpolates smoothly, so only slider mode can produce
            # a large instantaneous jump.
            if is_playing or using_gamepad:
                target_rev = desired
            else:
                max_step = jdef.get("slew_rate", DEFAULT_SLEW_RATE) * period
                previous = commanded_targets.get(motor_id, desired)
                target_rev = clamp(slew_toward(previous, desired, max_step),
                                    position_min, position_max)

            commanded_targets[motor_id] = target_rev

            # ── Command the motor ──
            try:
                result = await controller.set_position(
                    position=target_rev,
                    velocity=0.0,
                    velocity_limit=jdef.get("velocity_limit", DEFAULT_VELOCITY_LIMIT),
                    accel_limit=jdef.get("accel_limit", DEFAULT_ACCEL_LIMIT),
                    maximum_torque=joint_torque_limit(jdef),
                    query=True,
                )
                motor_mode = result.values.get(moteus.Register.MODE, 0)
                actual_rev = result.values.get(moteus.Register.POSITION, 0)
                state.update_joint(
                    motor_id,
                    actual_rev=actual_rev,
                    actual_vel=result.values.get(moteus.Register.VELOCITY, 0),
                    actual_torque=result.values.get(moteus.Register.TORQUE, 0),
                    motor_mode=motor_mode,
                    enabled=True,
                )

                # ── Fault recovery: re-sync target to actual position ──
                # A faulted motor releases torque and the arm drifts,
                # especially on gravity-loaded joints.  Snapping both targets
                # to reality keeps the slider honest and avoids an asymmetric
                # range once the fault clears.
                if motor_mode == MOTEUS_MODE_FAULT:
                    state.update_joint(motor_id, enabled=False)
                    state.set_target(motor_id, actual_rev)
                    commanded_targets[motor_id] = actual_rev
                    fault_message = (
                        f"{jdef['label']} FAULTED — target re-synced to "
                        f"{actual_rev:+.3f} rev"
                    )
                    fault_message_until = loop_start + FAULT_MESSAGE_HOLD

            except Exception as e:
                print(f"[CTRL] Error commanding {jdef['label']}: {e}")

        # ── Update the status line ──
        if not state.is_estopped():
            if loop_start < fault_message_until:
                state.set_status(fault_message)
            else:
                state.set_status(
                    f"Ready · Mode: {mode.value} · "
                    f"Gamepad: {'connected' if gamepad.connected else 'not found'} · "
                    f"Speed: {speed:.1f}x"
                    f"{' · ▶ PLAYING' if is_playing else ''}"
                )

        elapsed = time.monotonic() - loop_start
        await asyncio.sleep(max(0, period - elapsed))

    # ── Shutdown ─────────────────────────────────────────────────────────
    # The 5 s watchdog set during init means that even if the process is
    # killed immediately after this, the firmware will cut power.
    print("[CTRL] Shutting down motors...")
    await _stop_all()


def start_control_thread(state: SharedState) -> threading.Thread:
    """Launch the moteus control loop in a daemon thread."""
    def run():
        asyncio.run(control_loop(state))

    thread = threading.Thread(target=run, daemon=True, name="moteus-control")
    thread.start()
    return thread
