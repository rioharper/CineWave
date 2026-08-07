#!/usr/bin/env python3
"""
main.py — CineWave entry point.

    python3 main.py

Threading model:
    Main thread     → tkinter GUI          (gui.py)
    Control thread  → control_loop, 50 Hz  (control.py)
    Gamepad thread  → gamepad_loop, evdev  (gamepad.py)

All three communicate only through SharedState (models.py), which locks
every accessor. Nothing but the control thread touches moteus.
"""

from __future__ import annotations

from control import start_control_thread
from gamepad import start_gamepad_thread
from gui import CineWaveGUI
from models import SharedState


def main():
    state = SharedState()

    control_thread = start_control_thread(state)
    start_gamepad_thread(state)   # daemon; dies with the process

    CineWaveGUI(state).run()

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
