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
import math
import threading
import time

import moteus

import calibration
from config import (
    JOINT_DEFS,
    MANUAL_HOME_MOTOR_ID,
    MANUAL_HOME_DEPENDENTS,
    CONTROL_RATE_HZ,
    current_cap_shortfall,
    DEFAULT_VELOCITY_LIMIT,
    DEFAULT_ACCEL_LIMIT,
    DEFAULT_SLEW_RATE,
    joint_def,
    joint_torque_limit,
    position_range,
    ratio_mismatch,
    travel_disagreement,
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


async def _read_conf(console, key: str) -> str:
    """Read one firmware setting.

    `conf get` returns a bare value with no trailing OK, so the normal
    command() wait never returns — see motor-commissioning.md §6.
    """
    raw = await asyncio.wait_for(console.command(
        f"conf get {key}\n".encode(), allow_any_response=True), 2.0)
    return raw.decode().strip()


def _as_limit(raw: str) -> float | None:
    """A servopos value as a float, or None for NaN / unset / unparseable.

    NaN is how the firmware spells "no limit on this side", so it collapses to
    the same None as an unreadable value — neither is a travel limit.
    """
    try:
        value = float(raw)
    except ValueError:
        return None
    return None if math.isnan(value) else value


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
    problems, notes = [], []
    for jdef in JOINT_DEFS:
        label = jdef["label"]
        try:
            console = moteus.Stream(moteus.Controller(
                id=jdef["motor_id"], transport=transport))
            actual = float(await _read_conf(
                console, "motor_position.rotor_to_output_ratio"))
        except Exception as exc:
            problems.append(f"{label}: could not read rotor_to_output_ratio "
                            f"({type(exc).__name__}: {exc})")
            continue
        problem = ratio_mismatch(jdef, actual)
        if problem:
            problems.append(problem)

        # Read the current cap while the stream is already open. This is a NOTE
        # rather than a refusal: a joint that cannot reach its declared torque
        # is weaker than advertised, not dangerous, so it must not stop the arm
        # the way a wrong ratio does. But it must be said, because the failure
        # is a design_torque that reads correct and is silently capped below —
        # see config.current_cap_shortfall.
        try:
            amps = float(await _read_conf(console, "servo.max_current_A"))
        except Exception:
            continue                       # not worth failing startup over
        shortfall = current_cap_shortfall(jdef, amps)
        if shortfall:
            notes.append(shortfall)

    for note in notes:
        print(f"[CTRL] {note}")

    if problems:
        raise RuntimeError(
            "gear-ratio preflight failed — refusing to command any joint:\n  "
            + "\n  ".join(problems))


async def _verify_travel_zero(transport) -> None:
    """Refuse to drive a surveyed joint that has not been zeroed since power-up.

    J1-J3 have no hard stop, so nothing on the machine can tell the software
    where the joint is standing.  An operator establishes that by parking the
    arm on a physical mark and running `travel.py --id N zero`, which rezeros
    the controller there and stamps the surveyed travel into servopos.

    servopos is therefore the evidence, and the argument is:

        travel.py writes those limits in RAM and never to flash
        RAM config does not survive a power cycle
        so finding them there means somebody zeroed this axis on this power
        cycle, against the mark the survey was measured from

    It is an inference, not a proof — flashing the limits would break it, which
    is why travel.py refuses to and §9 says so.  What it protects against is
    the failure that has no other signature: a surveyed joint whose limits are
    perfectly correct numbers measured from a pose the arm is no longer in, so
    every one of them points somewhere else on the machine.

    A joint with no calibration is not checked. It keeps the old behaviour —
    config.py's declared limits, zero taken wherever it powered up — because
    that is all an unsurveyed joint has ever had.

    Neither is a joint that homes: its zero comes from a hard stop a few
    seconds from now, not from an operator's mark, and homing stamps the same
    limits itself once it gets there. travel.py refuses to survey one for the
    same reason, so this is the second of two locks on the same door.
    """
    problems, notes = [], []
    for jdef in JOINT_DEFS:
        entry = calibration.for_motor(jdef["motor_id"])
        if entry is None or jdef.get("needs_homing"):
            continue

        disagreement = travel_disagreement(jdef)
        if disagreement:
            notes.append(disagreement)

        try:
            console = moteus.Stream(moteus.Controller(
                id=jdef["motor_id"], transport=transport))
            position_min = _as_limit(
                await _read_conf(console, "servopos.position_min"))
            position_max = _as_limit(
                await _read_conf(console, "servopos.position_max"))
        except Exception as exc:
            problems.append(f"{jdef['label']}: could not read servopos "
                            f"({type(exc).__name__}: {exc})")
            continue

        if not calibration.matches_servopos(entry, position_min, position_max):
            low, high = entry.limits()
            carrying = ", ".join("NaN" if v is None else f"{v:+.5f}"
                                 for v in (position_min, position_max))
            problems.append(
                f"{jdef['label']}: surveyed {entry.surveyed_at} with travel "
                f"[{low:+.5f}, {high:+.5f}] joint rev, but the controller is "
                f"carrying servopos [{carrying}] — so this "
                f"axis has not been zeroed since it was last powered up, and "
                f"its limits point at a pose the arm is no longer in. Park it "
                f"on its mark ({entry.zero_mark}) and run:\n"
                f"      python3 src/travel.py --id {jdef['motor_id']} zero")

    for note in notes:
        print(f"[CTRL] {note}")

    if problems:
        raise RuntimeError(
            "travel preflight failed — refusing to command any joint:\n  "
            + "\n  ".join(problems))


def _build_homing_config(jdef: dict) -> JointHomingConfig:
    if "hard_stop_to_center" not in jdef:
        raise KeyError(
            f"{jdef['label']}: needs_homing=True but no 'hard_stop_to_center' "
            f"in JOINT_DEFS — measure it with "
            f"`python3 homing.py --id {jdef['motor_id']} --measure`"
        )
    position_min, position_max = position_range(jdef)
    defaults = JointHomingConfig(motor_id=0, hard_stop_to_center=0.0)
    return JointHomingConfig(
        motor_id=jdef["motor_id"],
        hard_stop_to_center=jdef["hard_stop_to_center"],
        label=jdef["label"],
        homing_velocity=jdef.get("homing_velocity", -0.5),
        homing_max_torque=jdef.get("homing_max_torque", 0.15),
        stall_torque_threshold=jdef.get("stall_torque_threshold", 0.10),
        # The centring move is half of homing and used to be entirely absent
        # from this call, so every centring parameter fell through to
        # JointHomingConfig's own defaults — which are bench values for a joint
        # that can spin freely, not for one that has just been driven into a
        # hard stop. On J4 that meant approaching at 2.0 joint rev/s (720°/s)
        # on a 123° axis, while homing.py's J4 preset sat next to it carrying
        # the 0.2 rev/s the joint was actually homed at. control.py has never
        # read that preset; JOINT_DEFS is its only source.
        #
        # Defaulted against the dataclass rather than against literals repeated
        # here, so a joint that declares nothing keeps exactly the old
        # behaviour and the two files cannot drift apart again.
        centering_velocity_limit=jdef.get(
            "centering_velocity_limit", defaults.centering_velocity_limit),
        centering_accel_limit=jdef.get(
            "centering_accel_limit", defaults.centering_accel_limit),
        centering_max_torque=jdef.get(
            "centering_max_torque", defaults.centering_max_torque),
        centering_tolerance=jdef.get(
            "centering_tolerance", defaults.centering_tolerance),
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

    # ── Preflight: a surveyed joint must know where it is ────────────────
    # Second because it is the weaker claim: the ratio check above is what
    # makes a joint-unit number mean anything at all, and this one only asks
    # whether the frame those numbers are measured in is still current.
    try:
        state.set_status("Verifying travel calibration...")
        await _verify_travel_zero(transport)
    except (RuntimeError, calibration.CalibrationError) as exc:
        print(f"[CTRL] {exc}")
        state.set_status("Travel preflight failed — see console")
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

            console = moteus.Stream(controller)  # moteus console, not stream.py
            await asyncio.sleep(0.02)
            # THE REZERO USED TO HAPPEN HERE, and it was the wrong end of the
            # handshake. This joint has no hard stop, so zero is wherever the
            # operator puts it — which means taking the pose as zero BEFORE
            # they have placed it captured the pose the arm happened to power
            # up in, and then the hold loop below drove the joint back to it
            # every time they tried to move it. The status line said "Position
            # J3 by hand" while the servo fought them for it at the joint's
            # full torque budget. Reported from the machine 2026-08-16 as the
            # elbow "going in the opposite direction".
            #
            # So an UNSURVEYED joint is now left de-energised for the
            # placement and rezeroed at the confirmation instead — see below.
            # Harmonic-drive friction holds it meanwhile: J3 breaks away at
            # 1.76-4.48 Nm at the joint and drifts only degrees an hour under
            # gravity, which is steadier than a hand.
            #
            # A SURVEYED joint is the opposite case and keeps the old
            # behaviour: travel.py has already put zero on a physical mark and
            # the preflight has just confirmed the controller still carries it,
            # so there is nothing to place and rezeroing would destroy it. That
            # handshake is "confirm it", not "place it", and holding is right.
            await console.command(b"d stop\n")
            await asyncio.sleep(0.05)
            placing = calibration.for_motor(motor_id) is None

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
            # `enabled` is what the GUI paints as "this joint is under power",
            # so a joint being placed by hand must not claim it. `homed` waits
            # for the confirmation too: it is what _hold_positions() looks at,
            # and holding is the thing being avoided.
            state.update_joint(motor_id, homed=not placing, enabled=not placing)

            if placing:
                state.set_status(f"Position {label} by hand — it is FREE — "
                                 f"then click Confirm J{MANUAL_HOME_MOTOR_ID}")
            else:
                state.set_status(f"{label} zeroed on its mark — click "
                                 f"Confirm J{MANUAL_HOME_MOTOR_ID} to continue")

            # SAY IT ON THE CONSOLE TOO, added 2026-08-16 after this gate was
            # missed six launches running. The status line is inside a window
            # the operator has not necessarily looked at yet; the terminal is
            # where they just typed the command and where every other startup
            # message lands. Until now this phase printed NOTHING there, so the
            # last thing the console said was demo.py's "press Play when the arm
            # is Ready" — which names a different button, for a state the arm
            # cannot reach until this one is answered.
            #
            # Loud on purpose. Startup stops dead here, indefinitely, and
            # nothing else on the machine moves until somebody clicks.
            print("[CTRL] " + "=" * 62)
            if placing:
                print(f"[CTRL]   {label} IS FREE — position the elbow by hand now.")
            else:
                print(f"[CTRL]   {label} is zeroed on its mark — nothing to place.")
            print(f"[CTRL]   Then click  «Confirm J{MANUAL_HOME_MOTOR_ID}»  "
                  f"in the panel header (amber, top right).")
            print(f"[CTRL]   Startup WAITS HERE. No joint is commanded, no joint "
                  f"homes, and")
            print(f"[CTRL]   the sliders stay locked until you do.")
            print("[CTRL] " + "=" * 62)

            while not state.is_manual_home_confirmed() and not state.should_shutdown():
                # Query only while placing. Commanding a position here is what
                # made the joint fight the hand that was positioning it.
                if placing:
                    result = await controller.query()
                else:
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

            # NOW take the placed pose as zero, and only now start holding it.
            # Doing this at the confirmation rather than before it is the whole
            # point: "where the operator put it" is not knowable until they say
            # they are done.
            if placing and not state.should_shutdown():
                # CLEAR THE FIRMWARE WINDOW FIRST, exactly as phase 2 does for
                # every other unsurveyed joint — and for the same reason, which
                # phase 2 states as "a rezero at an arbitrary pose cannot lock
                # the joint out of its own travel". This joint used to be the
                # one exception on the arm: phase 0 rezeroed it and phase 2 then
                # skipped it, because phase 0 had already put it in
                # `controllers`. Two paths that mean the same thing did
                # different things, and only one of them was written down.
                #
                # Not hypothetical. Read off motor 3 on 2026-08-16, hours after
                # its survey was retired:
                #
                #     motor 3   servopos [-0.083364, +0.165059]
                #     motor 2   servopos [nan, nan]
                #
                # which is `JointTravel.controller_limits()` for the retired
                # survey, to the last digit of its zero_residual. travel.py
                # writes servopos in RAM at every zero, RAM survives everything
                # short of a power cycle, and retiring the calibration FILE does
                # not reach the controller. Nothing else would have cleared it
                # either: `_verify_travel_zero` skips a joint with no
                # calibration entry, so the preflight cannot see it, and the
                # window describes a frame — the "straight from J2" mark — that
                # the rezero two lines below is about to replace.
                await console.command(b"conf set servopos.position_min NaN\n")
                await asyncio.sleep(0.02)
                await console.command(b"conf set servopos.position_max NaN\n")
                await asyncio.sleep(0.02)
                await console.command(b"d rezero 0\n")
                await asyncio.sleep(0.05)
                state.set_target(motor_id, 0.0)
                # Re-read before anything else looks. A rezero moves the frame
                # the joint reports in, so every cached reading is now in the
                # old one — and nothing else refreshes this joint until phase 3,
                # which is on the far side of J4's homing seek. Without this the
                # GUI shows the pre-placement number for the whole of homing,
                # i.e. exactly while the operator is watching to see whether
                # their placement took.
                result = await controller.query()
                if result is not None and hasattr(result, "values"):
                    state.update_joint(
                        motor_id,
                        actual_rev=result.values.get(moteus.Register.POSITION, 0.0),
                        actual_vel=result.values.get(moteus.Register.VELOCITY, 0.0),
                        actual_torque=result.values.get(moteus.Register.TORQUE, 0.0),
                    )
                state.update_joint(motor_id, homed=True, enabled=True)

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
        # Name the gate that was never passed. This line was the ONLY trace
        # left by six consecutive launches that closed while phase 0 was still
        # waiting, and on its own it reads like the shutdown interrupted work
        # in progress — when in fact nothing had started, and would not have.
        if not state.is_manual_home_confirmed():
            print(f"[CTRL]   J{MANUAL_HOME_MOTOR_ID} was never confirmed, so "
                  f"phase 0 never finished: no joint was rezeroed, nothing "
                  f"homed,")
            print(f"[CTRL]   and no joint was ever commanded this run. Click "
                  f"«Confirm J{MANUAL_HOME_MOTOR_ID}» next time and startup "
                  f"will continue.")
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

        # A surveyed joint arrives already zeroed on its mark, with the
        # surveyed travel in servopos — which the preflight has just verified.
        # Leave both alone: rezeroing would move zero to wherever the arm is
        # standing, and clearing servopos would throw away the firmware-level
        # half of the guard for no gain.
        #
        # Without a survey, the old behaviour stands: zero is wherever the
        # joint powered up, software enforces the JOINT_DEFS range, and the
        # firmware limits stay off so a rezero at an arbitrary pose cannot
        # lock the joint out of its own travel.
        if calibration.for_motor(motor_id) is None:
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

    # One line per joint before the loop starts, because "the arm came up" is
    # not the same claim as "every joint is being commanded" and until
    # 2026-08-16 nothing distinguished them. A joint that fails to reach
    # homed=True is skipped silently for the rest of the session — phase 3's
    # `if not joint.homed: continue` is the only trace, and it is not printed.
    # That is the shape of "J3 won't move and nothing says why".
    print("[CTRL] All joints initialized. Entering control loop.")
    snapshot = state.get_joint_snapshot()
    for jdef in JOINT_DEFS:
        motor_id = jdef["motor_id"]
        joint = snapshot.get(motor_id)
        low, high = position_range(jdef)
        if joint is None or not joint.homed:
            print(f"[CTRL]   {jdef['label']}: NOT COMMANDED — never reached "
                  f"homed=True, so the control loop will skip it every cycle")
            continue
        print(f"[CTRL]   {jdef['label']}: at {joint.actual_rev * 360:+7.2f}° "
              f"target {state.get_target(motor_id) * 360:+7.2f}° "
              f"range [{low * 360:+.1f}, {high * 360:+.1f}]° "
              f"{'enabled' if joint.enabled else 'DISABLED'}")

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
