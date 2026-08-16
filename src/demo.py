"""
demo.py — a fifteen-second canned move, loaded into the timeline.

    python3 main.py --sim              GUI opens with the demo move loaded
    python3 main.py --sim --no-demo    GUI opens with an empty timeline
    python3 main.py --demo             THE REAL ARM, with the move loaded

Purpose is presentation, not fidelity. `--sim` used to open on an empty
timeline, so the first thing anyone saw was an empty inset reading "Press ⏺
Record to capture the current pose" — every feature built into the panel
(motion curves, per-keyframe easing, the playhead, target-vs-actual tracking,
the torque meters) stayed invisible until the operator hand-recorded a
sequence. This builds that sequence for them.

What the move is chosen to show:
    * all eight keyframes inside one 15 s window, so the whole thing fits on
      screen at the default zoom
    * every EaseType in EaseType, one per segment, so the curve shapes are
      directly comparable in a single glance — a Linear ramp next to an
      Ease In/Out S next to a cubic's harder knee
    * a different motion pattern per joint, phase-shifted against each other,
      so the tracks read as six independent curves rather than one shape
      drawn six times
    * first and last keyframes identical, so Loop playback cycles seamlessly

Everything is derived from JOINT_DEFS at call time — travel, velocity limit,
which joints exist at all — so commenting a joint in or out of config.py
changes the demo with it, and no keyframe here can command a joint past its
own limits or faster than it can actually track.

THE TWO REDUCTIONS WANT DIFFERENT MOVES, which is the main thing this file
learned once all six axes went on the hardware. J1-J3 run through 80:1 harmonic
drives at 9-18°/s, and those speed limits are a TORQUE decision rather than a
timidity one — §4b measured J1's drag at 36°/s exceeding its whole 60 Nm design
torque, so they are not available to be raised for a nicer demo. The wrist runs
through a 5:1 capstan and a direct drive and has speed to spare.

Give both families the same busy shape and the wrist looks alive while the big
joints twitch. So there are two shape families and `_shape_for` picks by
reduction: the slow joints get a single smooth sweep that spends their whole
speed budget on ONE excursion, the wrist keeps the busier patterns. That change
alone is worth 1.97x the visible travel on J1 and J2 — see `_SWEEP_SHAPES`.

WHAT IT STILL CANNOT FIX: J1 and J3 have never been surveyed, so they are
travel-capped rather than speed-capped, at ±4.5° and 9° of placeholder. No shape
buys range that config.py does not declare. `travel.py --id N survey` is the
only thing that does (§9), and until then the wrist carries this move.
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

DEMO_DURATION = 15.0

# Beat times in seconds. Uneven on purpose: evenly spaced keyframes make the
# easing differences hard to see, because every segment ramps over the same
# distance in the same time.
#
# The 10 s original scaled by 1.5, so the uneven spacing and the ease showcase
# survive unchanged. Duration is the one lever that helps EVERY joint at once:
# the shapes below are limited by peak speed, and a longer window buys
# excursion in direct proportion on any joint not already capped by its travel.
_BEATS = (0.0, 2.25, 4.5, 6.75, 9.0, 11.25, 13.2, DEMO_DURATION)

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
# not always symmetric — see _track().
#
# Every pattern opens and closes at 0.0 so the move starts and ends at rest and
# loops without a jump.
#
# ─── The wrist family: J4, J5, J6 ───
#
# The original four shapes, unchanged. These joints are excursion-capped rather
# than speed-capped — `_velocity_scale` returns better than `_EXCURSION` for all
# three — so there is nothing to win by reshaping them and a lot of liveliness
# to lose. Phase-shifted against each other so the tracks read as independent.
_WRIST_SHAPES = (
    (0.0, -0.40, -0.05,  0.60,  0.90,  0.25, -0.55, 0.0),   # counter-sweep
    (0.0,  0.45, -0.10, -0.60,  0.15,  0.70, -0.20, 0.0),   # nod against it
    (0.0, -0.25,  0.50,  0.10, -0.55,  0.25,  0.55, 0.0),   # slow roll
)

# ─── The sweep family: J1, J2, J3 ───
#
# A joint's fastest instant is not its average speed — it is the peak of
# whichever segment's ease curve is steepest, which is what `_velocity_scale`
# sizes the whole move against. So the cost of a segment is `ease_peak /
# duration`, and it is not uniform:
#
#     seg 4 (Linear, 2.25 s)          cost 0.444   <- the bargain
#     seg 1-3 (quadratic, 2.25 s)     cost 0.889
#     seg 5-7 (cubic, 2.25/1.95/1.8)  cost 1.333 / 1.538 / 1.667
#
# The old shapes ignored that and put big moves on the cubic segments, where
# they set the peak for the entire move and every other segment then got shrunk
# to fit. These put the long move on the Linear segment, keep the cubic
# segments short, and reverse twice rather than three or four times:
#
#                       excursion / peak speed
#     old "wide sweep"          1.773
#     _SWEEP_SHAPES[0]          3.494      <- 1.97x the visible travel
#
# Same easing showcase, same loop, roughly twice the motion out of joints whose
# speed limit cannot be raised. Found by searching sign patterns under an
# equal-peak allocation, capped at 2 reversals so it stays a sweep rather than
# becoming a shake — maximising raw path length instead produces a 7-reversal
# jitter that is worth 1.82x on paper and looks like a fault.
_SWEEP_SHAPES = (
    (0.0,  0.500,  1.000,  0.500, -0.222, -0.556, -0.267, 0.0),   # rise and fall
    (0.0, -0.333, -0.667, -1.000, -0.237, -0.015,  0.178, 0.0),   # counter, mirrored
    (0.0,  0.333,  0.667,  1.000,  0.237,  0.015, -0.178, 0.0),   # late fall
)
# Three, because there are three high-reduction joints and two shapes made J1
# and J3 draw the identical curve once J3 stopped being one-directional. The
# third is the second's mirror, so it costs nothing in excursion-per-peak (3.474
# either way) and buys back the "six independent curves" this file is for.

# The same idea for a joint that travels only one way from its rest pose, where
# half of every shape above would be clipped flat against the near end. One
# reversal: out to the far end, and back. J3 is the only joint on this arm in
# this category — it rests straight out and curls 9° from there.
_ONE_WAY_SWEEP = (0.0, 0.333, 0.667, 1.000, 0.593, 0.370, 0.178, 0.0)

# Reduction at or above which a joint gets the sweep family instead of the
# wrist family. Sits between the capstan joints' 5 and the harmonic drives' 80
# with a wide margin either side, so it is a classifier and not a threshold
# anybody has to tune.
_SWEEP_REDUCTION = 20.0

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
#
# RAISED 2026-08-16 from 0.7. The headroom exists because `_EASE_PEAK` is a
# model of the curve, and for these seven curves it is the exact analytic
# derivative peak rather than an estimate — so 15% is a real margin against
# interpolation sampling, not a fudge against an unknown. On J1 and J2 this is
# the BINDING constraint (`velocity_limit * this` is below the accel-derived
# ceiling), so it converts straight into visible travel. test_demo_move samples
# the built curve at 20 ms and asserts the realized speed against the true
# limit, which is what stops this being raised on faith.
_PEAK_VELOCITY_FRAC = 0.85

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
    baseline the timeline draws its track line at.

    A one-directional joint rests at the END NEAREST ZERO instead — changed
    2026-08-16, and on this machine it is J3 and it is a real pose rather than a
    tidiness argument. J3 has no hard stop and no survey, so control.py takes
    whatever pose the operator hand-places it in as zero; the operator places it
    STRAIGHT OUT, because that is the pose the wrist needs clearance to move in.
    Resting mid-travel, as this used to, opened the demo with the elbow 4.5° off
    the pose the whole move was designed around, and spent half of a travel that
    is only 9° wide getting back to it.

    Pairs with `_ONE_WAY_SWEEP`, which is the shape that expects to depart from
    an end rather than from the middle.
    """
    span = high - low
    if span <= 0:
        return low
    if low + 0.2 * span <= 0.0 <= high - 0.2 * span:
        return 0.0
    return low if abs(low) <= abs(high) else high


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


def _shape_for(jdef: dict, index: int) -> tuple:
    """The motion pattern this joint gets.

    By REDUCTION rather than by position in JOINT_DEFS, which is what it used
    to be. The two families are sized for opposite constraints — see the module
    docstring — and which one a joint wants is a property of the joint, not of
    where somebody happened to list it. Adding a seventh axis, or commenting one
    out, no longer reshuffles everybody else's move.

    Within a family the index still decides, so two joints of the same reduction
    stay phase-shifted against each other.
    """
    low, high = position_range(jdef)
    rest = _rest(low, high)
    if jdef.get("gear_ratio", 1.0) < _SWEEP_REDUCTION:
        return _WRIST_SHAPES[index % len(_WRIST_SHAPES)]
    if min(high - rest, rest - low) <= 0.0:
        return _ONE_WAY_SWEEP
    return _SWEEP_SHAPES[index % len(_SWEEP_SHAPES)]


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
        jdef["motor_id"]: _track(jdef, _shape_for(jdef, i))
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
