#!/usr/bin/env python3
"""
main.py — CineWave entry point.

    python3 main.py            drive the real arm over CAN-FD
    python3 main.py --sim      drive a simulated arm; no bus, nothing moves
    python3 main.py --sim --no-demo         ... with an empty timeline
    python3 main.py --sim --joints config   ... with only the joints the
                                                hardware run would command

Threading model:
    Main thread     → tkinter GUI          (gui.py)
    Control thread  → control_loop, 50 Hz  (control.py)
    Gamepad thread  → gamepad_loop, evdev  (gamepad.py)

All three communicate only through SharedState (models.py), which locks
every accessor. Nothing but the control thread touches moteus.
"""

from __future__ import annotations

import argparse


def main():
    parser = argparse.ArgumentParser(description="CineWave arm control")
    parser.add_argument(
        "--sim", action="store_true",
        help="run against the simulator in sim.py — no CAN bus, no motors, "
             "nothing moves",
    )
    parser.add_argument(
        "--no-demo", action="store_true",
        help="with --sim, open on an empty timeline instead of loading the "
             "10 s demo move from demo.py",
    )
    parser.add_argument(
        "--joints", choices=("all", "config"), default="all",
        help="with --sim: 'all' (default) brings up all six axes, including "
             "the staged wrist joints; 'config' brings up exactly what "
             "JOINT_DEFS enables, i.e. what a hardware run would command",
    )
    args = parser.parse_args()

    # The demo drives real joints through the ordinary playback path, so it is
    # tied to --sim and cannot be turned on for the hardware.
    demo_move = args.sim and not args.no_demo

    if args.sim:
        import sim
        sim.install()

        # Simulation only, and deliberately not reachable without --sim: the
        # staged joints carry unmeasured hard-stop geometry, so homing one on
        # the real arm would seek against a guess.
        if args.joints == "all":
            import config
            config.enable_staged_joints()

        print("=" * 64)
        print("  SIMULATION MODE — no CAN bus, no motors. Nothing will move.")
        if args.joints == "all":
            print("  All 6 axes up, including the staged J5/J6 "
                  "(--joints config for the hardware set).")
        if demo_move:
            print("  Demo move loaded. Click Confirm J3 to start, or pass")
            print("  --no-demo for an empty timeline.")
        print("=" * 64)

    # Imported here rather than at module scope: control.py and homing.py bind
    # the name `moteus` at import time, so the simulator has to be in
    # sys.modules before this line, not after it.
    from control import start_control_thread
    from gamepad import start_gamepad_thread
    from gui import CineWaveGUI
    from models import SharedState

    state = SharedState()

    control_thread = start_control_thread(state)
    start_gamepad_thread(state)   # daemon; dies with the process

    CineWaveGUI(state, demo_move=demo_move).run()

    # GUI closed — _on_close already requested shutdown, but repeat it in
    # case mainloop exited some other way, then wait for the control loop
    # to run its set_stop() pass over every motor.
    state.request_shutdown()
    control_thread.join(timeout=3.0)
    if control_thread.is_alive():
        print("WARNING: control thread did not stop cleanly; "
              "the 5 s firmware watchdog will cut motor power.")
    print("Exited cleanly.")


if __name__ == "__main__":
    main()
