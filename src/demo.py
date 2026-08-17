"""
demo.py — a ten-second canned move, loaded into the timeline.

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
    * all twelve keyframes inside one 10 s window. The timeline draws ~770 px
      of track at the 80 px/s default zoom, so 10 s very nearly fits where the
      15 s this used to run needed a zoom-out before the end was visible
    * every EaseType in EaseType, so the curve shapes are directly comparable
      in a single glance — a Linear ramp next to an Ease In/Out S next to a
      cubic's harder knee. Eleven segments and seven types, so four types
      appear twice and the second phrase re-orders them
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
drives at 16-21°/s, and those speed limits are a TORQUE decision rather than a
timidity one — §4b measured J1's drag at 36°/s exceeding its whole 60 Nm design
torque, so they are not available to be raised for a nicer demo. The wrist runs
through a 5:1 capstan and a direct drive and has speed to spare.

Give both families the same busy shape and the wrist looks alive while the big
joints twitch. So there are two shape families and `_shape_for` picks by
reduction: the slow joints get sweeps that spend most of their travel on the
two cheap Linear segments, the wrist gets patterns with half again as many
reversals (7-8 against 4-6). Both are built by the same allocator, against
different speed budgets — see the comment above `_SWEEP_SHAPES`.

WHERE THE MOVE STANDS NOW, and it is the first time the answer is "nowhere
near a limit". Every joint's swing is min(_EXCURSION * its declared reach,
what its speed allows), and after 2026-08-16's two changes — J1 and J2 widened
to ±20°, the window shortened 15 s → 10 s — the FIRST term binds on J1, J2 and
J3 with room to spare:

                  travel gives    speed allows    demo swings    peak speed
    J1  ±20°          17.0°          33.3°           17.0°         9.1°/s
    J2  ±20°          17.0°          20.8°           17.0°        11.1°/s
    J3  ±20°          17.0°          19.7°           17.0°        13.2°/s

The gap between the middle column and the third is the headroom that paid for
the new shapes. Shortening the window to 10 s multiplies every peak speed by
1.5, and the shapes below are busier on top of that; both were affordable only
because widening J1 and J2 lifted them off the 8.5° their declared travel had
been holding them to that morning. `travel.py --id N survey` is still the only
thing that raises the first column (§9) — ±20° is operator-confirmed, not
surveyed, and J3's is not even that.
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
#
# SHORTENED 2026-08-16 from 15 s, and twelve beats rather than eight. Duration
# is the one lever that moves EVERY joint at once, and it moves them the wrong
# way here: the shapes below are limited by peak speed, so 15 → 10 s multiplies
# every peak by 1.5 and would have cost excursion in direct proportion on any
# joint still capped by its speed. Nothing is — see the table in the module
# docstring — which is what made the shorter window affordable.
#
# Eleven segments instead of seven is where most of the added geometry lives.
# It costs peak speed too (the same travel divided into more, shorter moves),
# and the answer is `_EASE_PEAK`: the two Linear segments are 1.9 s of the 10 s
# and carry the long moves at 1x their average, so the eleven-segment shapes
# come out CHEAPER per unit of span than the old seven-segment ones did.
_BEATS = (0.0, 1.0, 1.9, 2.7, 3.8, 4.6, 5.4, 6.5, 7.3, 8.2, 9.1, DEMO_DURATION)

# One ease per beat, applied to the segment *arriving* at it (which is how
# KeyframeStore.interpolate assigns them). The first entry is therefore never
# used for interpolation; it is what the inspector shows when the opening
# keyframe is selected. Between them these cover every member of EaseType.
#
# Beats 1-7 are the original showcase in the original order, so a viewer who
# knew the 15 s move sees the same progression. Beats 8-11 are a second phrase
# that re-orders four of them — and the second LINEAR at beat 8 is not
# decoration. It is the second-cheapest segment in the file after the 1.1 s
# Linear at beat 4, and EVERY ONE of the seven shapes below puts its two
# largest moves on exactly those two segments. That is not a coincidence: it
# is what the allocator does, and it is why eleven segments cost less peak
# speed than seven did.
_EASES = (
    EaseType.EASE_IN_OUT,          # 0.0  — unused by interpolation
    EaseType.EASE_IN_OUT,          # 1.0
    EaseType.EASE_IN,              # 1.9
    EaseType.EASE_OUT,             # 2.7
    EaseType.LINEAR,               # 3.8
    EaseType.EASE_IN_OUT_CUBIC,    # 4.6
    EaseType.EASE_IN_CUBIC,        # 5.4
    EaseType.EASE_OUT_CUBIC,       # 6.5
    EaseType.LINEAR,               # 7.3
    EaseType.EASE_IN_OUT,          # 8.2
    EaseType.EASE_IN_OUT_CUBIC,    # 9.1
    EaseType.EASE_OUT,             # 10.0
)

# Motion patterns, one value per beat, in [-1, +1] as a fraction of the reach
# from the joint's rest pose to its limit. Signed, because a joint's travel is
# not always symmetric — see _track().
#
# Every pattern opens and closes at 0.0 so the move starts and ends at rest and
# loops without a jump.
#
# ─── How both families are built ───
#
# A joint's fastest instant is not its average speed — it is the peak of
# whichever segment's ease curve is steepest, which is what `_velocity_scale`
# sizes the whole move against. So the cost of a segment is `ease_peak /
# duration`, and over the 10 s beats it is not remotely uniform:
#
#     seg 4  (Linear, 1.1 s)          cost 0.909   <- the two bargains
#     seg 8  (Linear, 0.8 s)          cost 1.250
#     seg 1-3, 9, 11 (quadratic)      cost 2.0 - 2.5
#     seg 5-7, 10    (cubic)          cost 2.73 - 3.75
#
# Every shape below was built the same way, and it is worth being able to redo
# it rather than hand-editing these numbers:
#
#   1. give each of the 11 segments a move proportional to `duration /
#      ease_peak`, which makes every segment peak at the SAME speed — so no one
#      segment sets a ceiling the other ten then get shrunk to fit
#   2. enumerate the 2^11 sign patterns, shrinking whichever direction has the
#      larger total so the shape closes back on 0.0 and Loop stays seamless
#   3. normalise so the extreme lands exactly on ±1.0, i.e. on the joint's reach
#   4. keep the largest peak-to-peak span at each reversal count, and pick the
#      reversal count by eye
#
# What matters here is the invariant that produces:
#
#     span / peak speed, per shape (higher is more motion per unit of speed)
#         old 15 s "wide sweep"   1.773
#         old 15 s _SWEEP_SHAPES  3.474 - 3.494
#         new _SWEEP_SHAPES       1.98 - 2.33   in a window 2/3 as long
#
# Those are not comparable directly — a 10 s window is inherently worth 1.5x
# more peak speed for the same span — so scale the new figures by 1.5 to read
# them against the old: 2.96 to 3.50.
#
# WHICH IS TO SAY THE BUSY ONES DO COST SOMETHING, and it is worth being plain
# about rather than claiming the geometry came free. The four-reversal shape
# beats the old two-reversal ones (3.50 against 3.49); the six- and
# eight-reversal ones give back 10-15%. That is affordable here only because
# no joint is speed-capped any more — see the module docstring's table — and it
# would NOT have been affordable this morning, when J1 and J2 were pinned
# against their velocity limits and every 1% of this ratio was 1% of the swing.

# ─── The sweep family: J1, J2, J3 ───
#
# Reversal counts are 4, 6 and 6, against 2 in the shapes these replace. The
# cap is a LOOK rather than a limit: maximising raw path length produces a
# 9-reversal jitter that is worth more on paper and reads as a fault on the
# machine. Six changes of direction in 10 s is roughly one every 1.7 s, which
# is a joint moving deliberately.
#
# Peaks are 0.536, 0.653 and 0.776 shape-units/s and the tightest sweep joint
# (J2) admits 0.800, so ANY assignment of these three to J1-J3 leaves all three
# excursion-capped at _EXCURSION. That is deliberate: `_shape_for` hands them
# out by index, so commenting a joint out reshuffles them, and a shape that
# only fits in one slot would make that reshuffle silently cost travel.
#
# ORDERED GENTLEST-FIRST 2026-08-16, FROM THE MACHINE. They used to run
# busiest-first, on the reasoning that J2 has the least speed headroom on paper
# and should therefore get the cheapest shape. THE PAPER WAS MEASURING THE
# WRONG THING. Speed headroom here is `velocity_limit`, which is a number in
# config.py; what actually decides whether a joint can hold a speed is the
# TORQUE it takes to overcome that drive's drag at it, and §4b's fit for J1 is
#
#     T = 30.2 + 0.905 * (deg/s)      Nm at the joint
#
# so 13.2°/s — what the busiest shape asked of J1 — costs 42 Nm before any of
# it accelerates the arm. Reported from the machine: J1 lagging badly through
# playback with its torque reaching only ~25 Nm, from cold. The 25 Nm ceiling
# is a separate defect and is NOT fixed here (it is on the controller, not in
# this file). What this ordering does is stop the demo standing on it: the
# gentlest shape puts J1 at 9.1°/s and ~38 Nm.
#
# So the rule is now: the joint with the least TORQUE margin against its own
# drag gets the cheapest shape, and that is J1. J3 gets the busiest — it runs
# an HD-17 with 8.7 Nm of breakaway against a 25 Nm budget, and is the freest
# of the three by a wide margin.
#
# J3'S END OF THAT IS AN INFERENCE, NOT A MEASUREMENT, and it is the weak link
# in this ordering. The 0.905 Nm per deg/s slope above was measured on J1 and
# reproduced on J2 — both HD-25 II. Nobody has run the same probe on J3's
# HD-17. If it happened to share the slope, J3's 13.2°/s would cost 8.7 + 11.9
# = 20.6 Nm of a 25 Nm budget, which is inside it but not by much. If J3 starts
# lagging the way J1 does, that is the number to go and measure, and this
# ordering is what to undo.
_SWEEP_SHAPES = (
    # J1: a shallow feint, then one long descent to the far end and back. The
    # gentlest of the three at 4 reversals, because J1 is the joint that cannot
    # currently make the torque its own drag wants — see above.
    (0.0,  0.250,  0.009, -0.205, -0.794, -0.661, -0.804, -1.000,
     -0.600, -0.375, -0.225, 0.0),
    # J2: dip the other way first, then a broad plateau at the far end that
    # decays. Same drive as J1 and the same drag curve, so it takes the middle
    # shape rather than the busiest.
    (0.0, -0.289,  0.004,  0.264,  0.981,  0.826,  1.000,  0.788,
     0.325,  0.065,  0.260, 0.0),
    # J3: climb, a terraced hold across the cubics, then through zero to the
    # far end. The busiest, on the joint with the most torque to spare.
    (0.0,  0.370,  0.704,  1.000,  0.149,  0.346,  0.140,  0.412,
     -0.207, -0.556, -0.333, 0.0),
)

# ─── The wrist family: J4, J5, J6 ───
#
# Seven or eight reversals against the sweep family's four to six, because
# these joints have the speed for it: J4 admits 1.43 shape-units/s and J5 1.60
# against the sweep family's 0.80, so the wrist can spend on busyness what the
# big joints have to spend on span. Peaks here are 1.054, 1.267 and 1.260, so
# again any of the three fits any wrist slot without losing excursion.
#
# J6 IS THE ONE EXCEPTION AND ALWAYS HAS BEEN. It declares ±3 rev with no stop,
# so `_MAX_EXCURSION_REV` hands it a 1.5 rev reach it has no business using at
# full excursion, and `_velocity_scale` cuts that to a third: ±181° about rest,
# 295° peak to peak, which is the most conspicuous thing on the arm. Being
# speed-capped is the intended state for this joint, not a shortfall to fix —
# and note it is the ACCEL term that binds there, the only joint where it does.
_WRIST_SHAPES = (
    # up hard, then a stepped descent that keeps changing its mind
    (0.0,  0.526,  1.000,  0.635, -0.368, -0.087, -0.330,  0.056,
     -0.674, -0.200, -0.474, 0.0),
    # counter: away first, across through zero to the far side, back down
    (0.0, -0.535,  0.035, -0.393,  1.000,  0.715,  0.429,  0.037,
     -0.819, -0.249, -0.570, 0.0),
    # roll: out fast, all the way over, then a staircase home
    (0.0,  0.630,  0.254, -0.080, -1.000, -0.664, -0.328, -0.634,
     0.374, -0.002,  0.376, 0.0),
)

# The same idea for a joint that travels only one way from its rest pose, where
# every shape above would be clipped flat against the near end for half its
# length. Non-negative throughout: out to the far end, held there through the
# cubics, and back. No joint on this arm is in this category today — J3 was
# until its range went symmetric — so this is the shape a NEW one-directional
# axis would get, and it is kept in step with the beats above so that stays
# true.
_ONE_WAY_SWEEP = (0.0, 0.298, 0.566, 0.338, 0.993, 0.841, 1.000, 0.791,
                  0.335, 0.078, 0.257, 0.0)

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
#
# NOT CURRENTLY BINDING ANYWHERE, since no joint is speed-capped except J6 —
# the realized peaks sample at 57-67% of each joint's limit. That is slack in
# the move rather than slack in this number, and it is where a future shape is
# free to get busier without touching config.py.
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
    2026-08-16, when J3 was the one such joint on this machine and it was a real
    pose rather than a tidiness argument. J3 has no hard stop and no survey, so
    control.py takes whatever pose the operator hand-places it in as zero; the
    operator places it STRAIGHT OUT, because that is the pose the wrist needs
    clearance to move in. Resting mid-travel, as this used to, opened the demo
    with the elbow 4.5° off the pose the whole move was designed around, and
    spent half of a travel that is only 9° wide getting back to it.

    NO JOINT TAKES THIS BRANCH TODAY. J3 went symmetric later the same day (see
    its config.py entry — a one-directional range carries an unstated assumption
    about where a hand-placed zero sits, and that assumption failed on the
    machine). The branch stays because the next hand-placed axis may well be
    one-directional, and because the failure it fixes is cheap to re-introduce.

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
    whichever is lower.

    WHICH TERM WINS, as of 2026-08-16: velocity_limit on all of J1-J5, by
    between 2.6x (J2) and 6.4x (J1), and the accel-derived term only on J6 —
    which is the joint that declares no real travel and is speed-capped by
    design. The lag term is therefore not currently shaping the move anywhere
    it matters; it is a guard against a future joint declaring a velocity_limit
    its accel_limit cannot brake from inside _TRACKING_LAG.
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
