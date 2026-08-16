#!/usr/bin/env python3
"""
homing.py — Generalizable hard-stop homing for CineWave joints.

Usage as a module:
    from homing import home_joint, JointHomingConfig

    config = JointHomingConfig(
        motor_id=5,
        hard_stop_to_center=1.2,
        label="J5 Wrist Pitch",
    )
    controller = await home_joint(config)

Usage standalone:
    python3 homing.py --id 5 --offset 1.2
    python3 homing.py --id 5 --measure

Joint travel is described as position_min/position_max in JOINT revolutions,
the same vocabulary JOINT_DEFS in config.py uses, so an asymmetric joint keeps
its asymmetry when homing stamps the limits into firmware.
"""

from __future__ import annotations

import asyncio
import math
import time
from dataclasses import dataclass
from enum import Enum
from typing import Optional

import moteus


def _format_limit(limit: Optional[float]) -> str:
    return "none" if limit is None else f"{limit:+.3f}"


# ─── Per-Joint Configuration ─────────────────────────────────────────────────

@dataclass
class JointHomingConfig:
    """All tunable parameters for homing a single joint."""

    # ── Required ──
    motor_id: int                           # moteus CAN ID
    hard_stop_to_center: float              # JOINT revs from hard stop to output zero

    # ── Identity ──
    label: str = ""                         # human-readable name (auto-filled if blank)

    # ── Homing motion ──
    # All JOINT units, matching config.py and a commissioned controller. On a
    # geared axis the torque numbers must also clear the transmission's
    # breakaway or the seek reads drive friction as a hard stop before it has
    # gone anywhere (docs/motor-commissioning.md §4b).
    homing_velocity: float = -0.5           # joint rev/s — sign sets direction
    homing_max_torque: float = 0.15         # joint Nm — keep low to protect mechanism
    stall_torque_threshold: float = 0.10    # joint Nm — "contact" above this
    stall_velocity_threshold: float = 0.05  # joint rev/s — "not moving" below this
    stall_confirm_time: float = 0.25        # seconds of sustained stall to confirm
    homing_timeout: float = 15.0            # seconds — abort if exceeded

    # ── Centering motion ──
    centering_velocity_limit: float = 2.0   # joint rev/s — max speed to center
    centering_accel_limit: float = 4.0      # joint rev/s² — max accel while centering
    centering_max_torque: float = 0.8       # joint Nm — budget for centering move
    centering_tolerance: float = 0.02       # joint rev — "arrived" below this
    centering_settle_velocity: float = 0.05 # joint rev/s — "settled" below this

    # ── Post-homing limits ──
    # JOINT revs relative to the new center. Either may be None for "no limit"
    # on that side. Same units and vocabulary as JOINT_DEFS in config.py.
    position_min: Optional[float] = None
    position_max: Optional[float] = None
    gear_ratio: float = 1.0                 # display only; travel is already at
                                            # the joint, so deg = joint rev * 360

    # ── Loop rate ──
    loop_period: float = 0.02              # seconds (50 Hz default)

    def __post_init__(self):
        if not self.label:
            self.label = f"Motor {self.motor_id}"


# ─── Presets for the standalone CLI ──────────────────────────────────────────
#
# These serve `--joint`/`--all-wrist` only. The application reads JOINT_DEFS
# from config.py instead; keep the two in step when you retune a joint.
#
# "Keep the two in step" has now failed three ways on this pair of files, and
# the third is the one to watch for, because it is the one that cannot be seen
# by opening both files and comparing (Finding 37): a key that exists HERE and
# is simply absent from JOINT_DEFS does not read as a disagreement — control.py
# defaults past it in silence. That is what happened to the four `centering_*`
# values below, which sat here carrying the numbers J4 was really homed with
# while the app centred it at the dataclass default of 2.0 joint rev/s.
#
# So when adding a parameter here, add it to JOINT_DEFS as well, or accept that
# only the standalone CLI will ever use it. tests.py enumerates the homing keys
# a joint must declare, which is the only check that can catch an absence.
#
# Capstan-driven wrist joints share most tuning parameters.
# Adjust hard_stop_to_center and homing_velocity sign per joint.

HOMING_PRESETS: dict[str, JointHomingConfig] = {
    # J4 is the only preset here whose numbers came off the machine rather than
    # off an estimate; see config.py's J4 entry and docs/motor-commissioning.md.
    # Keep the two files in step -- they disagreed for this joint (0.16 against
    # 0.22) until both were replaced by one measurement, 0.1715.
    "J4": JointHomingConfig(
        motor_id=4,
        # RE-MEASURED LOADED 2026-08-16: 0.1715 -> 0.14512, four runs, both
        # stops under power at 1.2 Nm. The bare figure is 9.5 deg out now the
        # wrist is fitted and the joint's travel is 104.48 deg rather than
        # 123.47 — see config.py's J4 entry and Finding 39, which is open.
        # Re-measure on re-tension AND on any change to what hangs off it.
        hard_stop_to_center=0.14512,    # joint rev — MEASURED LOADED
        label="J4 Wrist Yaw",
        homing_velocity=-0.1,           # joint rev/s
        homing_max_torque=1.2,          # joint Nm (0.24 at the rotor thru 5:1)
        stall_torque_threshold=0.8,     # joint Nm — 2.7x the measured breakaway
        # The dataclass defaults for centring are bench values for a joint that
        # can spin: 2.0 joint rev/s is 720 deg/s, which is no speed to approach
        # a hard stop at on a 123 deg axis. These are what J4 was homed with.
        centering_velocity_limit=0.2,   # joint rev/s
        centering_accel_limit=0.5,      # joint rev/s²
        centering_max_torque=0.8,       # joint Nm
        centering_tolerance=0.01,       # joint rev (3.6°) — see the caveat below
        position_min=-0.14012,          # joint rev — measured less 1.8° margin
        position_max=0.14012,
        gear_ratio=5.0,
    ),
    # J5 AND J6 PRESETS REMOVED 2026-08-16. Neither joint has a hard stop, so
    # neither can be homed by this file at all, and a preset that exists is a
    # preset somebody can run.
    #
    #   J5 — travel bounded by CABLES (Finding 34; §4c "Corrected 2026-08-16").
    #        Its preset carried homing_max_torque 3.0 / stall_torque_threshold
    #        2.0, never measured and inherited as the placeholder J4's numbers
    #        were replaced from. That is 2.5x the 1.2 Nm validated on J4's
    #        Dyneema, and `--joint J5` would have driven it into cables at that
    #        torque until a sustained stall it can only reach by damaging
    #        something. It reaches step 12 by being hand-parked at mechanical
    #        centre instead; config.py's J5 entry records the scheme.
    #
    #   J6 — rolls INDEFINITELY, established by the operator 2026-08-16. There
    #        was never a stop for hard_stop_to_center 0.8 to be measured
    #        against, and its ±0.875 rev disagreed 3.4x with config.py's ±3.0
    #        while both described nothing. A seek would have run until the
    #        15 s homing_timeout.
    #
    # This resolves the "config.py and homing.py disagree about J6" item in the
    # J6 section of docs/motor-commissioning.md, in config.py's favour on the
    # only question that mattered: the axis does not home.
}


# ─── Homing State Machine ───────────────────────────────────────────────────

class HomingState(Enum):
    IDLE = "IDLE"
    SEEKING_STOP = "SEEKING_STOP"
    CONFIRMING_STALL = "CONFIRMING_STALL"
    ZEROING = "ZEROING"
    CENTERING = "CENTERING"
    COMPLETE = "COMPLETE"
    FAILED = "FAILED"


class HomingError(RuntimeError):
    """Raised when a homing sequence fails."""
    def __init__(self, config: JointHomingConfig, state: HomingState, reason: str):
        self.config = config
        self.state = state
        self.reason = reason
        super().__init__(f"[{config.label}] Homing failed in {state.value}: {reason}")


# ─── Core Homing Function ───────────────────────────────────────────────────

async def home_joint(
    config: JointHomingConfig,
    transport=None,
    verbose: bool = True,
) -> moteus.Controller:
    """
    Execute a hard-stop homing sequence for a single joint.

    Parameters
    ----------
    config : JointHomingConfig
        All per-joint parameters (ID, offset, torque limits, etc.).
    transport : moteus transport, optional
        Shared transport for multi-controller setups. If None, one is
        auto-created (fine for single-joint testing).
    verbose : bool
        Print status messages during homing.

    Returns
    -------
    moteus.Controller
        The controller object, zeroed at output center with limits applied.

    Raises
    ------
    HomingError
        If homing times out or encounters an unrecoverable fault.
    """

    tag = config.label

    def log(msg: str):
        if verbose:
            print(f"[{tag}] {msg}")

    # ── Build controller with torque + position + velocity in query ──
    qr = moteus.QueryResolution()
    qr.mode = moteus.INT8
    qr.position = moteus.F32
    qr.velocity = moteus.F32
    qr.torque = moteus.F32

    controller = moteus.Controller(
        id=config.motor_id,
        query_resolution=qr,
        transport=transport,
    )

    console = moteus.Stream(controller)   # moteus diagnostic console, not stream.py

    state = HomingState.IDLE
    stall_start_time: Optional[float] = None
    home_start_time: Optional[float] = None
    # `d rezero 0` does not leave the controller reading 0. The rotor encoder is
    # absolute within one rotor turn and nothing sits on the output, so the
    # reachable positions form a lattice one rotor turn apart and the rezero
    # snaps to the nearest point on it (Finding 20, measured on J1 at 80:1).
    #
    # It matters far MORE here than on the harmonic-drive joints. One rotor turn
    # is 4.5 deg at 80:1 and 72 deg at J4's 5:1, so the snap can be up to 36 deg
    # -- against a hard_stop_to_center of 0.22 rev (79 deg). Uncorrected, the
    # joint centres 36 deg from centre and calls it zero.
    #
    # Both residuals are read back and compensated: the centring target is
    # measured in the frame rezero actually produced, and the travel limits are
    # stamped in the frame the second rezero produced.
    stop_residual = 0.0
    center_residual = 0.0

    log(f"Starting homing (ID={config.motor_id}, "
        f"offset={config.hard_stop_to_center} rev)")

    # ── Phase 0: Clear faults, disable limits ──
    await controller.set_stop()
    await asyncio.sleep(0.1)

    result = await controller.query()
    mode = result.values.get(moteus.Register.MODE, None)
    init_pos = result.values.get(moteus.Register.POSITION, 0)
    log(f"Initial mode={mode}, pos={init_pos:.3f} rev")

    if mode == 1:
        log("Fault detected, clearing...")
        await controller.set_stop()
        await asyncio.sleep(0.5)

    # Disable position limits and max_position_slip before homing
    await console.command(b"conf set servopos.position_min NaN\n")
    await asyncio.sleep(0.02)
    await console.command(b"conf set servopos.position_max NaN\n")
    await asyncio.sleep(0.02)
    await console.command(b"conf set servo.max_position_slip NaN\n")
    await asyncio.sleep(0.02)
    log("Position limits disabled")

    await controller.set_stop()
    await asyncio.sleep(0.1)

    state = HomingState.SEEKING_STOP
    home_start_time = time.monotonic()
    log("Phase 1: Seeking hard stop...")

    # ── Main loop ──
    while True:
        loop_start = time.monotonic()
        elapsed = loop_start - home_start_time

        # ── Timeout guard ──
        if elapsed > config.homing_timeout and state in (
            HomingState.SEEKING_STOP,
            HomingState.CONFIRMING_STALL,
        ):
            await controller.set_stop()
            raise HomingError(config, state, f"timed out after {elapsed:.1f}s")

        # ── SEEKING_STOP ──
        if state == HomingState.SEEKING_STOP:
            result = await controller.set_position(
                position=math.nan,
                velocity=config.homing_velocity,
                maximum_torque=config.homing_max_torque,
                query=True,
            )

            mode = result.values.get(moteus.Register.MODE, 0)
            pos = result.values.get(moteus.Register.POSITION, 0)
            vel = result.values.get(moteus.Register.VELOCITY, 0)
            torque = result.values.get(moteus.Register.TORQUE, 0)

            # Periodic status print
            if verbose and int(elapsed / 0.5) != int((elapsed - config.loop_period) / 0.5):
                log(f"  t={elapsed:5.1f}s  pos={pos:+7.3f}  "
                    f"vel={vel:+6.3f}  torque={torque:+6.3f} Nm")

            # Fault recovery
            if mode == 1:
                log(f"Motor faulted at pos={pos:.3f}, clearing...")
                await controller.set_stop()
                await asyncio.sleep(0.3)
                home_start_time = time.monotonic()
                await asyncio.sleep(config.loop_period)
                continue

            # Stall detection
            is_stalled = (
                abs(vel) < config.stall_velocity_threshold
                and abs(torque) > config.stall_torque_threshold
            )

            if is_stalled:
                if stall_start_time is None:
                    stall_start_time = time.monotonic()
                    state = HomingState.CONFIRMING_STALL
                    log(f"Contact? pos={pos:.3f}, torque={torque:.3f} Nm")
            else:
                stall_start_time = None

        # ── CONFIRMING_STALL ──
        elif state == HomingState.CONFIRMING_STALL:
            result = await controller.set_position(
                position=math.nan,
                velocity=config.homing_velocity,
                maximum_torque=config.homing_max_torque,
                query=True,
            )

            pos = result.values.get(moteus.Register.POSITION, 0)
            vel = result.values.get(moteus.Register.VELOCITY, 0)
            torque = result.values.get(moteus.Register.TORQUE, 0)

            is_stalled = (
                abs(vel) < config.stall_velocity_threshold
                and abs(torque) > config.stall_torque_threshold
            )

            if not is_stalled:
                log("False stall, resuming search...")
                stall_start_time = None
                state = HomingState.SEEKING_STOP
            elif (time.monotonic() - stall_start_time) >= config.stall_confirm_time:
                log(f"Hard stop CONFIRMED at pos={pos:.3f} rev "
                    f"(torque={torque:.3f} Nm)")
                state = HomingState.ZEROING

        # ── ZEROING ──
        elif state == HomingState.ZEROING:
            await controller.set_stop()
            await asyncio.sleep(0.1)

            log("Setting encoder reference (rezero at hard stop)...")
            await console.command(b"d rezero 0\n")
            await asyncio.sleep(0.05)

            result = await controller.query()
            stop_residual = result.values.get(moteus.Register.POSITION, 0)
            log(f"Position after rezero: {stop_residual:.4f} rev")
            if abs(stop_residual) > 1e-6:
                log(f"  rezero snapped {stop_residual * 360:+.2f}deg from the "
                    f"stop -- centring target compensated to "
                    f"{config.hard_stop_to_center + stop_residual:.4f} rev")

            state = HomingState.CENTERING
            log(f"Phase 2: Centering (+{config.hard_stop_to_center} rev)...")

        # ── CENTERING ──
        elif state == HomingState.CENTERING:
            center_target = config.hard_stop_to_center + stop_residual
            result = await controller.set_position(
                position=center_target,
                velocity=0.0,
                velocity_limit=config.centering_velocity_limit,
                accel_limit=config.centering_accel_limit,
                maximum_torque=config.centering_max_torque,
                query=True,
            )

            pos = result.values.get(moteus.Register.POSITION, 0)
            vel = result.values.get(moteus.Register.VELOCITY, 0)

            if verbose and int(elapsed / 0.5) != int((elapsed - config.loop_period) / 0.5):
                log(f"  CENTERING: pos={pos:+7.3f}  vel={vel:+6.3f}  "
                    f"(target={center_target})")

            error = abs(pos - center_target)
            if error < config.centering_tolerance and abs(vel) < config.centering_settle_velocity:
                log(f"Arrived at center: pos={pos:.3f} rev")

                # Rezero so center = 0.0
                await controller.set_stop()
                await asyncio.sleep(0.05)
                await console.command(b"d rezero 0\n")
                await asyncio.sleep(0.05)
                result = await controller.query()
                center_residual = result.values.get(moteus.Register.POSITION, 0)
                if abs(center_residual) > 1e-6:
                    log(f"  centre reads {center_residual * 360:+.2f}deg after "
                        f"rezero -- travel limits stamped in that frame")

                state = HomingState.COMPLETE

        # ── COMPLETE ──
        elif state == HomingState.COMPLETE:
            # Stamp the configured travel into firmware. Each side is written
            # independently so an asymmetric joint stays asymmetric; NaN means
            # "no limit on this side".
            #
            # KNOWN DEFECT, measured on J4 2026-08-15. The window is centred on
            # `center_residual` -- where CENTERING happened to stop -- so
            # `centering_tolerance` becomes limit-placement error one for one.
            # At 0.01 rev (3.6 deg) the stamped window came out 3.02 deg PAST
            # the positive stop and 3.44 deg short of the negative one, which
            # means the firmware would allow a command into the joint's own hard
            # stop on one side while losing real travel on the other.
            #
            # The stop is the measured reference and the centre is derived from
            # it, so the fix is to stamp from the stop rather than the centre:
            # the seek already knows where it is, and a span is more trustworthy
            # than a midpoint reached by a position loop with a tolerance on it.
            # Not changed here because it alters the frame every homed joint
            # reports in, which wants its own test pass rather than a ride-along
            # on a commissioning session.
            for register, limit in (("position_min", config.position_min),
                                    ("position_max", config.position_max)):
                # Shifted into the frame the rezero produced, so the firmware
                # window bounds the travel rather than sitting up to half a
                # rotor turn off it.
                value = ("NaN" if limit is None
                         else f"{limit + center_residual}")
                await console.command(
                    f"conf set servopos.{register} {value}\n".encode())
                await asyncio.sleep(0.02)

            result = await controller.query()
            final_pos = result.values.get(moteus.Register.POSITION, 0)
            total_time = time.monotonic() - home_start_time

            log(f"Homing complete in {total_time:.1f}s")
            log(f"  Center: {final_pos:.4f} rev")
            log(f"  Travel: {_format_limit(config.position_min)} … "
                f"{_format_limit(config.position_max)} joint rev")
            span = (config.position_max or config.hard_stop_to_center) - \
                   (config.position_min or -config.hard_stop_to_center)
            log(f"  Output span: {span * 360:.1f}°")

            try:
                console.close()
            except Exception:
                pass
            return controller

        # ── Pace the loop ──
        dt = time.monotonic() - loop_start
        sleep_time = max(0, config.loop_period - dt)
        await asyncio.sleep(sleep_time)


# ─── Sequential Multi-Joint Homing ───────────────────────────────────────────

async def home_joints(
    configs: list[JointHomingConfig],
    transport=None,
    verbose: bool = True,
) -> dict[int, moteus.Controller]:
    """
    Home multiple joints sequentially. Returns a dict mapping motor ID
    to its Controller object.

    Raises HomingError on the first joint that fails (remaining joints
    are not attempted).
    """
    controllers: dict[int, moteus.Controller] = {}

    for cfg in configs:
        controller = await home_joint(cfg, transport=transport, verbose=verbose)
        controllers[cfg.motor_id] = controller

    return controllers


# ─── Calibration Helper ─────────────────────────────────────────────────────

async def measure_offset(motor_id: int, transport=None):
    """
    Interactive helper to measure hard_stop_to_center for a joint.

    Run the normal homing sequence first (so hard stop = 0), then
    manually position the joint at center and read the motor position.
    """
    controller = moteus.Controller(id=motor_id, transport=transport)

    result = await controller.query()
    pos = result.values.get(moteus.Register.POSITION, 0)

    print(f"Motor {motor_id} current position: {pos:.4f} rev")
    print()
    print("Manually move the joint to the desired center, then press Enter...")
    await asyncio.get_event_loop().run_in_executor(None, input)

    result = await controller.query()
    pos = result.values.get(moteus.Register.POSITION, 0)
    print(f"\n  hard_stop_to_center = {pos:.4f}  # joint revolutions")
    print(f"\nPaste this value into your JointHomingConfig.")

    return pos


# ─── CLI Entry Point ─────────────────────────────────────────────────────────

def main():
    import argparse

    parser = argparse.ArgumentParser(
        description="CineWave joint homing utility",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""\
examples:
  %(prog)s --id 4 --offset 0.1715       Home motor 4 with offset 0.1715 rev
  %(prog)s --joint J4                    Home J4 using its preset config
  %(prog)s --id 4 --measure             Measure hard_stop_to_center for motor 4

J4 is the only joint on this arm with a hard stop, so it is the only preset.
J5 and J6 cannot be homed by this file — see the note in HOMING_PRESETS.
""",
    )

    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument(
        "--id", type=int,
        help="moteus CAN ID of the motor to home",
    )
    group.add_argument(
        "--joint", nargs="+", choices=list(HOMING_PRESETS.keys()),
        help="Joint name(s) to home using preset configs",
    )
    group.add_argument(
        "--all-wrist", action="store_true",
        help="Home every joint that has a hard stop (J4 only — J5 and J6 have "
             "none; see HOMING_PRESETS)",
    )

    parser.add_argument(
        "--offset", type=float, default=1.0,
        help="Hard-stop-to-center distance in motor revs (used with --id)",
    )
    parser.add_argument(
        "--velocity", type=float, default=-0.5,
        help="Homing velocity in rev/s (sign = direction toward stop)",
    )
    parser.add_argument(
        "--max-torque", type=float, default=0.15,
        help="Maximum homing torque in Nm",
    )
    parser.add_argument(
        "--measure", action="store_true",
        help="Run the offset measurement helper instead of homing",
    )
    parser.add_argument(
        "--quiet", action="store_true",
        help="Suppress periodic status prints",
    )

    args = parser.parse_args()

    # ── Measure mode ──
    if args.measure:
        if args.id is None:
            parser.error("--measure requires --id")
        asyncio.run(measure_offset(args.id))
        return

    # ── Build config(s) ──
    if args.id is not None:
        configs = [
            JointHomingConfig(
                motor_id=args.id,
                hard_stop_to_center=args.offset,
                homing_velocity=args.velocity,
                homing_max_torque=args.max_torque,
            )
        ]
    elif args.all_wrist:
        # Whatever has a preset, rather than a hardcoded ("J4","J5","J6") —
        # that tuple would now KeyError on the two joints that were removed for
        # having no stop to seek, which is a confusing way to be protected.
        configs = list(HOMING_PRESETS.values())
    else:
        configs = [HOMING_PRESETS[j] for j in args.joint]

    # ── Run homing ──
    async def run():
        controllers = await home_joints(configs, verbose=not args.quiet)
        print(f"\nAll {len(controllers)} joint(s) homed successfully.")
        return controllers

    try:
        asyncio.run(run())
    except HomingError as e:
        print(f"\nHoming failed: {e}")
        exit(1)
    except KeyboardInterrupt:
        print("\nInterrupted.")
        exit(1)


if __name__ == "__main__":
    main()