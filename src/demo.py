"""
demo.py — a ten-second canned move, loaded into the timeline in sim mode.

    python3 main.py --sim              GUI opens with the demo move loaded
    python3 main.py --sim --no-demo    GUI opens with an empty timeline

Purpose is presentation, not fidelity. `--sim` used to open on an empty
timeline, so the first thing anyone saw was an empty inset reading "Press ⏺
Record to capture the current pose" — every feature built into the panel
(motion curves, per-keyframe easing, the playhead, target-vs-actual tracking,
the torque meters) stayed invisible until the operator hand-recorded a
sequence. This builds that sequence for them.

What the move is chosen to show:
    * all eight keyframes inside one 10 s window, so the whole thing fits on
      screen at the default zoom
    * every EaseType in EaseType, one per segment, so the curve shapes are
      directly comparable in a single glance — a Linear ramp next to an
      Ease In/Out S next to a cubic's harder knee
    * a different motion pattern per joint, phase-shifted against each other,
      so the tracks read as four independent curves rather than one shape
      drawn four times
    * first and last keyframes identical, so Loop playback cycles seamlessly

Everything is derived from JOINT_DEFS at call time — travel, velocity limit,
which joints exist at all — so commenting a joint in or out of config.py
changes the demo with it, and no keyframe here can command a joint past its
own limits or faster than it can actually track.
"""

from __future__ import annotations

import math

from config import (
    DEFAULT_ACCEL_LIMIT,
    DEFAULT_VELOCITY_LIMIT,
    JOINT_DEFS,
    position_range,
)
from keyframes import EaseType, Keyframe

DEMO_DURATION = 10.0

# Beat times in seconds. Uneven on purpose: evenly spaced keyframes make the
# easing differences hard to see, because every segment ramps over the same
# distance in the same time.
_BEATS = (0.0, 1.5, 3.0, 4.5, 6.0, 7.5, 8.8, DEMO_DURATION)

# One ease per beat, applied to the segment *arriving* at it (which is how
# KeyframeStore.interpolate assigns them). The first entry is therefore never
# used for interpolation; it is what the inspector shows when the opening
# keyframe is selected. Between them these cover every member of EaseType.
_EASES = (
    EaseType.EASE_IN_OUT,          # 0.0  — unused by interpolation
    EaseType.EASE_IN_OUT,          # 1.5
    EaseType.EASE_IN,              # 3.0
    EaseType.EASE_OUT,             # 4.5
    EaseType.LINEAR,               # 6.0
    EaseType.EASE_IN_OUT_CUBIC,    # 7.5
    EaseType.EASE_IN_CUBIC,        # 8.8
    EaseType.EASE_OUT_CUBIC,       # 10.0
)

# Motion patterns, one value per beat, in [-1, +1] as a fraction of the reach
# from the joint's rest pose to its limit. Signed, because a joint's travel is
# not always symmetric — see _track(). Joints take these in order and wrap, so
# the shape a joint gets depends only on its position in JOINT_DEFS.
#
# Every pattern opens and closes at 0.0 so the move starts and ends at rest and
# loops without a jump.
_SHAPES = (
    (0.0, -0.55,  0.10,  0.70,  0.95,  0.35, -0.20, 0.0),   # wide sweep
    (0.0,  0.35,  0.80,  0.55, -0.30, -0.65,  0.15, 0.0),   # lift and settle
    (0.0,  0.25,  0.75,  1.00,  0.45, -0.35, -0.15, 0.0),   # extend and fold
    (0.0, -0.40, -0.05,  0.60,  0.90,  0.25, -0.55, 0.0),   # counter-sweep
    (0.0,  0.45, -0.10, -0.60,  0.15,  0.70, -0.20, 0.0),   # nod against it
    (0.0, -0.25,  0.50,  0.10, -0.55,  0.25,  0.55, 0.0),   # slow roll
)

# Fraction of the distance from rest to the limit the demo is allowed to use.
# Short of 1.0 so the curves never sit flat against the top of a track, where
# they would be indistinguishable from a joint pinned at its limit.
_EXCURSION = 0.85

# Peak of each easing curve's derivative, i.e. how much faster than the segment
# average that segment's fastest instant is. A linear ramp is flat at 1; the
# quadratics peak at 2; the cubics at 3 (12t² at t=½ for the in/out, 3t² at the
# ends for the others). This is what sizes the move — assuming a flat 2 across
# the board put the cubic segments 50% over the limit.
_EASE_PEAK = {
    EaseType.LINEAR: 1.0,
    EaseType.EASE_IN: 2.0,
    EaseType.EASE_OUT: 2.0,
    EaseType.EASE_IN_OUT: 2.0,
    EaseType.EASE_IN_CUBIC: 3.0,
    EaseType.EASE_OUT_CUBIC: 3.0,
    EaseType.EASE_IN_OUT_CUBIC: 3.0,
}

# Fraction of a joint's velocity_limit the fastest instant of the move may
# demand. Playback writes the interpolated position straight to the target with
# no slew limiting (control.py only slews slider input), so nothing downstream
# will catch a demo that asks for more speed than the joint has.
_PEAK_VELOCITY_FRAC = 0.7

# How far the joint may trail the target mid-move, in rev. A position command
# carries no velocity feedforward (control.py sends velocity=0.0), so a joint
# chasing a moving target settles at whatever error its accel limit needs to
# brake from the current speed — v²/2a, which is what this inverts into a speed
# ceiling. Steady-state only: entering a segment costs a little more, so the
# realized peak runs about a third above this. Some lag is worth seeing — the
# slider draws actual against target — but a joint visibly left behind reads as
# the panel failing rather than as a limit holding.
_TRACKING_LAG = 0.10

# Absolute ceiling on how far any joint travels from rest, in rev. Only bites on
# a joint that declares no position_min/position_max, where position_range()
# hands back ±999 and a proportional excursion would be absurd.
_MAX_EXCURSION_REV = 1.5


def _rest(low: float, high: float) -> float:
    """The pose the demo departs from and returns to.

    Zero where the joint has room on both sides of it, because that is the
    baseline the timeline draws its track line at. J3 travels 0.0 … 2.0 and
    would have nowhere to go, so a one-directional joint rests mid-travel.
    """
    span = high - low
    if span <= 0:
        return low
    if low + 0.2 * span <= 0.0 <= high - 0.2 * span:
        return 0.0
    return (low + high) / 2.0


def _velocity_scale(jdef: dict, shape: tuple, reach: float) -> float:
    """Extra shrink factor keeping the fastest segment trackable.

    An eased segment is not traversed at its average speed — it is the peak in
    the middle (or at an end) that has to fit, so each segment is weighted by
    its own ease curve's steepest point. The ceiling that peak has to clear is
    the joint's velocity_limit and the speed it can hold within _TRACKING_LAG,
    whichever is lower; on the gravity-loaded joints it is always the latter.
    """
    limit = min(
        jdef.get("velocity_limit", DEFAULT_VELOCITY_LIMIT) * _PEAK_VELOCITY_FRAC,
        math.sqrt(2.0 * jdef.get("accel_limit", DEFAULT_ACCEL_LIMIT)
                  * _TRACKING_LAG),
    )
    if limit <= 0 or reach <= 0:
        return 1.0

    fastest = 0.0   # shape units per second, at the steepest instant
    for i in range(len(shape) - 1):
        duration = _BEATS[i + 1] - _BEATS[i]
        if duration > 0:
            average = abs(shape[i + 1] - shape[i]) / duration
            fastest = max(fastest, average * _EASE_PEAK[_EASES[i + 1]])

    peak = fastest * reach     # rev/s at full excursion
    if peak <= 0:
        return 1.0
    return limit / peak


def _track(jdef: dict, shape: tuple) -> list[float]:
    """One joint's position at each beat, in rev, inside its own travel."""
    low, high = position_range(jdef)
    rest = _rest(low, high)
    up = min(high - rest, _MAX_EXCURSION_REV)
    down = min(rest - low, _MAX_EXCURSION_REV)

    scale = min(_EXCURSION, _velocity_scale(jdef, shape, max(up, down)))
    return [round(rest + s * (up if s > 0 else down) * scale, 4) for s in shape]


def build() -> list[Keyframe]:
    """The demo move as keyframes, for whatever joints JOINT_DEFS enables."""
    tracks = {
        jdef["motor_id"]: _track(jdef, _SHAPES[i % len(_SHAPES)])
        for i, jdef in enumerate(JOINT_DEFS)
    }
    return [
        Keyframe(
            time=beat,
            positions={motor_id: track[i] for motor_id, track in tracks.items()},
            ease_type=_EASES[i],
        )
        for i, beat in enumerate(_BEATS)
    ]


def load(state) -> int:
    """Replace whatever is on the timeline with the demo move.

    Returns the number of keyframes loaded, so a caller with no GUI can report
    it. Safe from any thread: KeyframeStore locks every accessor.
    """
    store = state.keyframes
    store.stop_playback()
    store.clear()
    for kf in build():
        store.add(kf)
    return store.count()
