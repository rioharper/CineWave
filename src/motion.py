"""
motion.py — Pure motion math shared by the control loop.

Deliberately free of moteus and of any hardware import, so the safety-critical
limiter can be unit-tested and plotted on a machine with no CAN bus attached.
"""

from __future__ import annotations


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def slew_toward(current: float, target: float, max_step: float) -> float:
    """Move *current* toward *target* by at most *max_step*.

    This is what keeps a slider jump from becoming a torque spike: the control
    loop advances the commanded position by one step per cycle instead of
    handing the moteus trajectory planner the full jump at once.
    """
    delta = target - current
    if abs(delta) <= max_step:
        return target
    return current + max_step * (1.0 if delta > 0 else -1.0)
