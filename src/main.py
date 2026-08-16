#!/usr/bin/env python3
"""
main.py — CineWave entry point.

    python3 main.py            drive the real arm over CAN-FD
    python3 main.py --demo     ... with the canned move loaded on the timeline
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
             "demo move from demo.py",
    )
    parser.add_argument(
        "--demo", action="store_true",
        help="load the demo move on the HARDWARE timeline. Off by default and "
             "opt-in on purpose: this drives real joints. Redundant with "
             "--sim, which already loads it.",
    )
    parser.add_argument(
        "--joints", choices=("all", "config"), default="all",
        help="with --sim: 'all' (default) brings up JOINT_DEFS plus anything "
             "still in STAGED_JOINT_DEFS; 'config' brings up exactly what "
             "JOINT_DEFS enables, i.e. what a hardware run would command. "
             "Nothing is staged as of 2026-08-16, so the two agree at six "
             "axes — they diverge again the next time a joint is staged",
    )
    args = parser.parse_args()

    # The demo drives real joints through the ordinary playback path. It used
    # to be tied to --sim and unreachable on the hardware outright; it is now
    # reachable, but only by asking for it by name.
    #
    # The asymmetry in the defaults is deliberate. Under --sim the demo is what
    # makes the timeline panel show anything at all, so it is on unless
    # --no-demo. On the hardware it moves six axes without further confirmation
    # the moment playback starts, so nothing but --demo turns it on, and a
    # mistyped flag leaves you with an empty timeline rather than a moving arm.
    #
    # Every keyframe is still built from JOINT_DEFS and clamped to each joint's
    # travel and velocity limit (demo.py, and test_demo_move asserts it), so
    # this cannot command a joint past a limit. What it can do is command every
    # limit at once, which on a machine where J4 and J6 have never had a loaded
    # position loop closed on them is the part that wants a deliberate flag.
    demo_move = (args.sim and not args.no_demo) or args.demo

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

    # autoplay only under --sim: on the hardware the move arrives loaded and
    # Loop-armed, and the operator presses Play. See CineWaveGUI.__init__.
    CineWaveGUI(state, demo_move=demo_move, autoplay=args.sim).run()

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
