"""
config.py — Joint definitions, control limits, and gamepad scaling constants.

Everything tunable lives here. Edit JOINT_DEFS to enable or disable joints as
you bring them online; comment a joint out and it disappears from the control
loop, the GUI, and the timeline together.

EVERY NUMBER IN THIS FILE IS IN JOINT UNITS — after the reduction, at the
output.  Positions and velocities are joint revolutions and joint rev/s;
torques are Nm at the joint.  Nothing here is rotor-referenced.

    position_min / position_max   travel in JOINT revolutions
    *_limit                       a ceiling the motion planner must respect
    DEFAULT_*                     fallback when a joint declares no override

That is a change from the original convention, and the reason is that the
reduction now lives on the controller.  See "Where the reduction lives" below
before editing anything.

A MEASURED TRAVEL BEATS A DECLARED ONE
    position_min/position_max here are what a joint is *declared* to travel.
    Where cal/joint-travel.json carries a survey for that joint, position_range()
    returns the measured travel instead — see the note above JOINT_DEFS and
    calibration.py.  The declared numbers stay as the reviewable record; run
    `python3 src/travel.py --id N show` to see whether the two still agree.
"""

import math

import calibration

# ─── Where the reduction lives ───────────────────────────────────────────────
#
# `motor_position.rotor_to_output_ratio` is set on each moteus controller to
# 1/N, so the controller accepts and reports position, velocity, accel AND
# torque in joint units natively.  This file therefore declares joint units and
# performs NO reduction in Python.
#
# THE TWO MUST NOT BOTH DO IT.  If this file divided by gear_ratio while the
# controller was also applying the ratio, the reductions would stack and every
# limit would be wrong by N — silently, because the numbers stay syntactically
# valid.  On J1 that would turn a +/-1.0 rev limit into +/-80 rev.
#
# `gear_ratio` is still declared, but only for three things, none of which
# scale a command:
#   1. verifying the controller agrees — see expected_rotor_to_output_ratio()
#      and control.py's preflight, which refuses to run on a mismatch
#   2. checking a joint's torque demand is physically reachable by the motor
#   3. display
#
# Commissioning a new joint sets the ratio; see docs/motor-commissioning.md §3.
# A controller still at ratio 1.0 (an uncommissioned axis) will fail the
# preflight rather than be driven with joint-unit numbers it will misread.

# Nm per amp at the ROTOR.  The figure §4b uses throughout to turn measured
# current into torque, so it is stated once here rather than re-derived.
#
# Worth knowing it is conservative: 9.5493 / Kv gives 0.0314 from J1's measured
# Kv of 303.97, ~10% higher.  Everything below asks "can the controller make
# this torque", so the lower Kt is the cautious direction — it over-estimates
# the current a given torque needs.
MOTOR_KT = 0.0284

MOTOR_PEAK_TORQUE = 1.7          # Nm at the ROTOR — mj5208 datasheet peak.
                                 # The only rotor-referenced number in the file,
                                 # because it is a property of the motor rather
                                 # than of any joint.  Always multiply by
                                 # gear_ratio before comparing against a limit.

# ─── Joint Definitions ───────────────────────────────────────────────────────
#
# TORQUE UNITS, because getting this wrong is expensive:
#   design_torque is Nm at the JOINT, which is also what the controller now
#   wants, so it is passed through unchanged.  What still needs the ratio is
#   the sanity check in the other direction: a 60 Nm shoulder through 80:1
#   asks 0.75 Nm of the rotor, and joint_torque_limit() clamps against
#   MOTOR_PEAK_TORQUE * gear_ratio so a joint cannot request torque the motor
#   physically cannot make.
#
# VELOCITY AND ACCEL are declared explicitly on every joint, deliberately.
#   They could fall back to DEFAULT_*, but a joint-unit default is only
#   meaningful for one reduction — 4.0 rev/s is a sane bare-motor speed and a
#   catastrophic joint speed through 80:1.  Explicit values mean a reader never
#   has to know N to know how fast an axis moves.
#
# Per-joint keys, all optional except label / motor_id / needs_homing:
#     design_torque           Nm at the JOINT, incl. the 2.0x safety factor
#     gear_ratio              reduction between motor and joint; declaration
#                             and verification only, never applied to a command
#     position_min/_max       travel in JOINT rev; asymmetric is fine
#     velocity_limit          JOINT rev/s ceiling   (else DEFAULT_VELOCITY_LIMIT)
#     accel_limit             JOINT rev/s² ceiling  (else DEFAULT_ACCEL_LIMIT)
#     slew_rate               how fast the commanded target may move, JOINT
#                             rev/s (else DEFAULT_SLEW_RATE)
#     hard_stop_to_center     REQUIRED when needs_homing is True; JOINT rev
#     homing_velocity         JOINT rev/s; sign sets the direction of the seek
#     homing_max_torque       JOINT Nm during the seek — see the note on J4
#     stall_torque_threshold  JOINT Nm; contact detected above this; keep it
#                             well below homing_max_torque or it trips on
#                             friction.  On a harmonic-drive axis it must also
#                             sit ABOVE breakaway — J2's HD-25 II breaks away
#                             at 21-26 Nm at the output, so a threshold under
#                             that reads drive friction as a hard stop.

JOINT_DEFS = [
    {
        "label": "J1 · Base",
        "motor_id": 1,
        # WHY THIS NUMBER KEEPS GOING UP, 30 -> 60 -> 100 over two days: every
        # raise came from the same discovery in a different form, which is that
        # FRICTION IS A COST THE CEILING HAS TO CARRY BEFORE ANY OF IT MOVES THE
        # ARM. The original 30 was 15 Nm static x 2.0, which budgeted for the
        # load and not for the transmission -- and on a base yaw axis friction
        # is the dominant term, because gravity contributes almost nothing about
        # a vertical axis. Breakaway alone is 30-35 Nm with the arm on.
        #
        # The split also depends on SPEED, which is the part that is easy to get
        # wrong. Drag is 30 Nm at rest but 38 Nm at this joint's 9 deg/s and
        # 63 Nm at 36 deg/s -- so "30 friction + 30 useful" was only ever true
        # standing still. At the configured velocity_limit it is 38 + 62 useful
        # against this ceiling, and at 36 deg/s there would be nothing left at
        # all. J2 measures the same curve, so this is the HD-25 II's own
        # characteristic and not a fault: budget against drag AT THE SPEED THE
        # JOINT ACTUALLY RUNS.
        #
        # RAISED 2026-08-16, 60.0 -> 100.0, from the operator jogging the
        # joint under travel.py and finding 60 Nm insufficient to drive it.
        # That is the same evidence that took it 30 -> 60 the day before, from
        # the same place: the ceiling has to clear the joint's own friction
        # before any of it is available to move the arm.
        #
        # 100 Nm asks 1.25 Nm of the rotor -- 74% of the mj5208's 1.7 Nm peak,
        # so there is real headroom left and this is not near the motor's wall.
        #
        # BUT design_torque ALONE DOES NOT DELIVER IT, and that is the part
        # worth reading. joint_torque_limit() clamps against the MOTOR, and
        # nothing here knows about `servo.max_current_A`, which is the binding
        # limit in practice:
        #
        #     J1 was at 35 A x Kt 0.0284 = 0.994 Nm rotor = 79.5 Nm at the
        #     joint, so a declared 100 would have been silently capped at 79.5
        #
        # i.e. exactly the shape of Finding 28 and Finding 36 -- a limit that
        # looks set, reads plausibly, and is not connected to what it names.
        # The cap moved to 45 A with this change (102 Nm at the documented Kt,
        # and still enough at the 0.0314 the Kv figure implies). If you raise
        # design_torque again, raise the cap with it or nothing happens.
        #
        # AND IT COSTS HEAT, which is the reason not to go higher for its own
        # sake. §9's table, extended: dissipation goes as the square, so at
        # stall 40 Nm is 16 W, 60 Nm is 37 W, and 100 Nm is ~104 W into the
        # windings with the joint not moving. The controller starts derating at
        # 50 C and there is no winding thermometer on this machine, so this is
        # a ceiling for breaking away, not a setting to lean on. travel.py's
        # --max-torque is the knob for keeping a jog session cool, and it now
        # defaults to this number rather than to 60.
        # OBSERVED 2026-08-16, AND UNEXPLAINED: this joint lags badly through
        # demo playback and its reported torque reaches only ~25 Nm, FROM COLD.
        # That is the thing to chase before trusting any number above it.
        #
        #   * it is not the command. control.py sends maximum_torque =
        #     joint_torque_limit() = min(100, 1.7*80) = 100 Nm every cycle, and
        #     travel.py's --max-torque defaults to the same. No software path
        #     on this machine produces 25 Nm for this joint.
        #   * it is not the thermal derate. That starts at 50 C and this was
        #     seen cold. (§ "The derate makes it a feedback loop".)
        #   * 25 Nm is what a 11 A cap delivers (11 * Kt * 80). Nobody would
        #     set 11 A, but `conf write` is easy to skip and a power cycle
        #     silently reverts RAM-only config — so READ IT BACK rather than
        #     trusting the 45 A this file's comments claim is flashed.
        #   * or the position loop is simply not asking for more: torque is
        #     kp * error, so a low `servo.pid_position.kp` gives a joint that
        #     lags with its torque plateauing WELL BELOW the ceiling instead of
        #     pinned against it. That matches the report better than a clip.
        #
        # WHY IT MATTERS AT 25 Nm SPECIFICALLY: the drag fit below puts this
        # joint at 38 Nm just to turn at the 9.1 deg/s the demo now asks. A
        # 25 Nm ceiling is beneath its own breakaway band (24-32 Nm), so the
        # joint cannot move properly at any useful speed and the lag is the
        # expected consequence, not a controls-tuning problem.
        #
        # demo.py has been reordered to stop standing on this (J1 now gets the
        # gentlest of the three sweep shapes, 13.2 -> 9.1 deg/s). THAT IS
        # MITIGATION, NOT A FIX.
        "design_torque": 100.0,   # Nm at the joint — needs max_current_A >= 45
        "gear_ratio": 80.0,       # HD-25 II → asks 1.250 Nm of the rotor
        # WIDENED 2026-08-16, ±4.5° → ±10° → ±20°, both steps on the OPERATOR'S
        # CONFIRMATION of how far the joint actually goes — the second one
        # being "another 10 degrees on either side", i.e. 40° of usable swing.
        # Read the provenance carefully, because Finding 36 is about exactly
        # this distinction:
        #
        #   placeholder  the ±4.5° this replaced — a unit conversion of a number
        #                nobody ever checked against the machine
        #   CONFIRMED    this — a person at the arm saying how far it goes
        #   surveyed     what travel.py writes: both ends found under a torque
        #                ceiling, with a margin taken off and a physical zero
        #                mark recorded, so it can be re-established next power
        #                cycle. J2 has one. J1 does not.
        #
        # This is the middle rung and should not be mistaken for the top one. It
        # is good enough to open the demo up and not good enough to be the only
        # thing between a keyframe and the structure — which on this joint it
        # is, because §4c: J1 has no hard stop, so nothing on the machine stops
        # an over-travel and nothing in the telemetry reports one.
        #
        # AND IT IS MEASURED FROM WHEREVER J1 POWERS UP. There is no survey, so
        # control.py phase 2 rezeros in place and this window is centred on that
        # pose, not on the joint's mechanical centre. Park J1 near the middle of
        # its swing before launching, or ±20° points 40° off to one side.
        #
        # THAT WARNING GOT TWICE AS EXPENSIVE WITH THIS EDIT and it is the one
        # real cost of the widening. At ±10° a badly-parked J1 could be 20° out;
        # at ±20° it can be 40°, and with no hard stop and no over-travel
        # telemetry the machine will not tell you either way. The pre-launch
        # check is unchanged and now matters twice as much: park it mid-swing.
        "position_min": -0.05556,  # joint rev (±20°) — operator-confirmed
        "position_max": 0.05556,
        # 2026-08-15: 0.25 -> 0.025 -> 0.1 -> 0.025, and the last move is the
        # only one made from a measurement rather than a feel.
        #
        # J1's drag is strongly SPEED-DEPENDENT, which nothing else on this
        # machine is. Measured on a bare flange:
        #
        #     5.5 deg/s -> 32 Nm      21.8 deg/s -> 54 Nm
        #    11.0 deg/s -> 41 Nm      43.9 deg/s -> 68 Nm
        #
        #    fit: T = 30.2 + 0.905 * (deg/s)
        #
        # The 30 Nm intercept is ordinary — J2's breakaway is 21-26 Nm and J1's
        # own direct probes were 24-32. The SLOPE is the anomaly, and at
        # 0.1 rev/s (36 deg/s) it puts drag at 62.8 Nm, ABOVE the 60 Nm design
        # torque THIS JOINT CARRIED AT THE TIME. It was running with no torque
        # margin at all, which is what made the survey hitchy and hot.
        #
        # RAISED 2026-08-16, 0.025 -> 0.05834 (9 -> 21 deg/s), to open the demo
        # up. WHAT CHANGED IS THE CEILING, NOT THE DRAG: 0.025 was chosen
        # against a 60 Nm design_torque, and that is 100 Nm now, so the same
        # fit reads
        #
        #      9 deg/s -> 38 Nm drag,  62 Nm left      (what 0.025 bought)
        #     21 deg/s -> 49 Nm drag,  51 Nm left      (what this buys)
        #     36 deg/s -> 63 Nm drag,  37 Nm left      (still not sanctioned)
        #
        # so this speed keeps more absolute margin than the old one had at the
        # old ceiling. The current cap carries it: 45 A delivers 102 Nm.
        #
        # WHY 21 AND NOT MORE. This is not a torque budget, it is the answer to
        # "what does demo.py need". demo.py sizes its excursion as
        # velocity_limit * _PEAK_VELOCITY_FRAC / (the shape's steepest instant),
        # and 0.05834 was exactly what put that at 40 deg — the swing the
        # operator asked the demo for. Above this the demo gains nothing and
        # the joint only runs hotter.
        #
        # THE DEMO NO LONGER NEEDS ANYTHING LIKE ALL OF IT, as of the same
        # day's widening of position_min/max above and the reordering of
        # demo.py's sweep shapes after this joint was reported lagging. The
        # 40 deg this bought was a ceiling on a joint whose declared travel then
        # held it at 8.5 deg; at ±20 deg the travel term gives 17 deg and this
        # one allows 33.3, so the demo asks 9.1 deg/s of a 21 deg/s limit — 43%.
        #
        # LEFT AS IT IS ANYWAY, but read the reason narrowly. It is NOT that
        # the headroom is useful: this joint has been observed unable to make
        # the torque its own drag wants at speed (see the note below), so
        # spending the headroom is the last thing demo.py should do. It stays
        # because 21 deg/s is defensible on its own terms for a JOG, because
        # travel.py inherits it and re-lowering it re-opens the survey caveat
        # below, and because a limit the demo does not reach costs nothing.
        #
        # WHAT WOULD CHANGE THIS: if the 25 Nm ceiling turns out to be real and
        # unfixable, this should come back down to match — a velocity_limit the
        # joint cannot drive against is exactly the "limit that reads correct
        # and is not connected to what it names" this file keeps finding.
        #
        # THE DRAG IS STILL UNEXPLAINED and this does not fix it. It points at
        # grease (viscous loss rises with speed; preload does not). Fix that and
        # this moves on evidence rather than on borrowed headroom.
        #
        # IT RETUNES travel.py TOO, which is not visible from here. A survey
        # session given no --velocity defaults to THIS number, so the next
        # `travel.py --id 1 survey` jogs at 21 deg/s rather than 9, and its
        # target-lead clamp (LEAD_SECONDS * this) widens 13.5 -> 31.5 deg. That
        # clamp exists so a mark cannot be taken while the target is sprinting
        # ahead of the joint, and travel.py's own comment records the last time
        # somebody fixed a jog problem by raising this number. SURVEY WITH
        # `--velocity 0.025`.
        "velocity_limit": 0.05834,  # joint rev/s = 21°/s — sized by demo.py
        "accel_limit": 0.5,       # joint rev/s²
        # Half the velocity limit. A slew_rate above velocity_limit lets the
        # commanded target outrun the joint it is commanding, which J2
        # (0.01875 against 0.025) and J3 (0.025 against 0.05) both avoid.
        "slew_rate": 0.0125,      # joint rev/s
        "needs_homing": False,
    },
    {
        "label": "J2 · Shoulder",
        "motor_id": 2,
        # RAISED 2026-08-16, 60.0 -> 100.0, alongside J1 and for the same
        # reason: the operator jogging under travel.py found 60 Nm insufficient
        # to drive the joint. See J1's entry above for the full argument; the
        # short version is that the ceiling must clear friction before any of it
        # moves the arm, and J2's HD-25 II breaks away at 21-26 Nm unloaded with
        # drag climbing ~0.9 Nm per deg/s on top.
        #
        # J2's current cap moved the OPPOSITE way from J1's. It was still at the
        # stock 100 A, which is not a torque limit at all here (100 A x Kt x 80
        # = 227 Nm, well past the motor's own 136 Nm ceiling) but does permit
        # **511 W** of winding dissipation at stall. Bringing it to 45 A both
        # enables the 100 Nm and caps that at ~104 W. So this joint gained a
        # torque ceiling and lost a hazard in the same edit.
        "design_torque": 100.0,   # Nm at the joint — needs max_current_A >= 45
        "gear_ratio": 80.0,       # HD-25 II → asks 1.250 Nm of the rotor
        "hard_stop_to_center": 0.0,
        # ±10 deg about wherever J2 is standing at launch, matching J1 and J3.
        #
        # ITS SURVEY WAS TAKEN OUT OF SERVICE 2026-08-16, and the reason is
        # §9's own argument rather than a doubt about the measurement. The
        # survey is good: -0.07480 .. +0.12311 joint rev, 71.25 deg, taken
        # 2026-08-15 with `travel.py --id 2 survey`, less a 1.80 deg margin ->
        # -0.06980 .. +0.11811 (67.65 deg), from a mark described as
        # "perpto J1". It is preserved at cal/joint-travel.json.disabled and
        # nothing about it has been contradicted.
        #
        # What failed is the MARK, not the travel. A surveyed limit is measured
        # FROM a pose, and re-zeroing demands the operator return to that pose
        # within AT_MARK_TOLERANCE -- 0.18 deg, because the rezero residual
        # tracks sub-lattice placement 1:1. The operator could not re-find
        # "perpto J1" to a fifth of a degree, so `travel.py --id 2 zero`
        # correctly refused, every time, and correctly: §9 says a travel limit
        # whose pose cannot be found again "describes nothing".
        #
        # So the survey is not wrong, it is UNUSABLE UNTIL THE MARK IS, and the
        # honest state is the one J1 and J3 are already in -- no survey in
        # force, zero taken wherever the joint powers up, a conservative
        # symmetric window around it. That is a downgrade in accuracy and an
        # upgrade in honesty.
        #
        # TO RESTORE IT: give J2 a mark that can be hit to 0.18 deg (a scribed
        # line, a face that goes flush -- §9 is specific that "roughly where it
        # was last time" is worth nothing), re-run `travel.py --id 2 survey` to
        # record it, move cal/joint-travel.json.disabled back, and paste the
        # block it prints over these two numbers.
        # WIDENED 2026-08-16, ±10° → ±20°, on the same operator confirmation
        # that took J1 the same distance the same day: "another 10 degrees on
        # either side". Same provenance rung as J1's — a person at the arm
        # saying how far it goes, above a placeholder and below a survey — and
        # the same caveat, that with the survey out of service below this window
        # is centred on WHEREVER J2 POWERS UP. Park it mid-swing before
        # launching; at ±20° a bad parking is worth 40° rather than 20°.
        "position_min": -0.05556,   # joint rev (±20°) — about the launch pose
        "position_max": 0.05556,
        # RAISED 2026-08-16, 0.025 -> 0.04445 (9 -> 16 deg/s), alongside J1 and
        # for the same reason: demo.py sizes its excursion against this number
        # and 0.04445 is what put J2's demo swing at 40 deg.
        #
        # J2 needs less speed than J1 for the same swing, which is a property of
        # the SHAPE rather than of the joint: a shape that reverses fewer times
        # covers the same peak-to-peak span in fewer, longer moves, and it is
        # the fastest single move that sizes everything.
        #
        # THIS JOINT IS NO LONGER THE ONE GETTING THE GENTLEST SHAPE. It was,
        # on the reasoning that it has the least velocity headroom of the three
        # — and that turned out to be measuring the wrong thing when J1 was
        # reported lagging with only ~25 Nm of torque. What decides whether a
        # joint holds a speed is TORQUE against that drive's drag, not a number
        # in this file, so demo.py now orders its sweep shapes by torque margin
        # and J1 takes the cheapest. J2 takes the middle one, 11.1 deg/s.
        #
        # WATCH THIS JOINT FOR THE SAME SYMPTOM. It is the same HD-25 II and
        # J1's entry records that it measures the same drag curve, so 11.1
        # deg/s costs it ~40 Nm before gravity — and J2 holds the arm up, which
        # J1 does not. If it lags the way J1 does, swap it to the cheapest
        # shape too and give J3 both of the busy ones.
        #
        # SAME HEADROOM NOTE AS J1: since the widening above, the travel term
        # binds at 17 deg and this one allows 20.8, so the demo asks 11.1 deg/s
        # of a 16 deg/s limit — 69%, the tightest of the three and the reason
        # this joint is next in line if the shapes get reordered again.
        #
        # The HD-25 II drag fit belongs to both joints — J1's entry above
        # records that J2 measures the same curve, which is what makes it the
        # drive's characteristic rather than one joint's fault. At 16 deg/s that
        # is ~45 Nm of the 100 Nm ceiling.
        #
        # READ THAT MARGIN AS SMALLER THAN IT LOOKS. The fit was taken on J1, a
        # VERTICAL axis, where gravity contributes almost nothing — which is the
        # same reason J1's entry gives for friction dominating there. J2 holds
        # the arm up, so its real demand is that drag PLUS a gravity term this
        # joint has never had measured. The 55 Nm apparently left is an upper
        # bound, not a figure. If a 40 deg demo swing ever reads sluggish or
        # runs hot on this joint, that unmeasured term is the first suspect.
        #
        # Same travel.py caveat as J1: SURVEY WITH `--velocity 0.025`.
        "velocity_limit": 0.04445,  # joint rev/s = 16°/s — sized by demo.py
        # UNTOUCHED by the velocity raise, deliberately. demo.py's other ceiling
        # is accel-derived — sqrt(2 * accel_limit * _TRACKING_LAG) = 0.100 rev/s
        # here, against 0.0378 from the velocity term — so this stays where the
        # torque envelope put it and the velocity limit above remains the
        # binding one. Still true after the 10 s window shortened every peak by
        # 1.5x; the accel term has 2.6x of margin on it.
        "accel_limit": 0.05,      # gentler ramp to stay within torque envelope
        "slew_rate": 0.01875,     # joint rev/s — clamp how fast the target moves
        "needs_homing": False,
    },
    {
        "label": "J3 · Elbow",
        "motor_id": 3,
        "design_torque": 25.0,    # Nm at the joint (12 Nm static x 2.0)
        # VERIFIED 2026-08-14 against the drive's label: the HD-17 is 80:1.
        # The controller arrived carrying rotor_to_output_ratio 0.02 (1/50),
        # which was a stale wrong number, not evidence of a 50:1 drive — it is
        # now 0.0125. Kept as a warning: a wrong value here is not just a
        # display error, because control.py's preflight compares config against
        # the controller and would match a wrong ratio to a wrong ratio.
        "gear_ratio": 80.0,       # → asks 0.3125 Nm of the rotor
        "hard_stop_to_center": 0.00875,   # joint rev
        # ±20° about the STRAIGHT pose, which the operator holds by hand at
        # launch. Zero is taken there, so the demo is centred on straight.
        "position_min": -0.05556,   # joint rev (±20°) — about the placed pose
        "position_max": 0.05556,
        #
        # ITS SURVEY WAS RETIRED 2026-08-16, and unlike J2's the reason is that
        # the survey was WRONG about the joint rather than about its mark.
        # Measured -0.08603 .. +0.17239 rev (93.03 deg) from a mark recorded as
        # "straight from J2", preserved at cal/joint-travel.json.j3-disabled.
        #
        # The operator then held the elbow straight and it read **-68.28 deg**,
        # i.e. 39 deg BELOW the survey's own lower limit. So:
        #
        #   * the mark called "straight from J2" was not the straight pose
        #   * the survey's lower end was not a mechanical limit, it was where
        #     the jog stopped. §9 says the stall hint is advisory and a human
        #     decides what counts as the end — this is what that looks like
        #     when the human stops early, and the number carries no sign of it
        #   * a surveyed joint is NOT rezeroed at startup, so launching with
        #     the elbow held straight would have put it 39 deg outside its
        #     limit and driven it 39 deg upward to get back inside
        #
        # WHY ±20 AND NOT MORE. Above straight, 128.5 deg is proven (the
        # survey's upper end reached it). Below straight, NOTHING has been
        # measured — gravity does not even hold the joint there, it rests ~60
        # deg above. So the symmetric range is bounded entirely by the
        # unmeasured side, and 20 deg is a guess on that side deliberately kept
        # small. Widen it only from a measurement, and note that the way to get
        # one is a survey that actually jogs to the stop.
        #
        # STANDING LESSON, worth more than the number: this joint went 9 deg
        # (placeholder) -> 20 deg (by eye) -> 89 deg (surveyed) -> a survey that
        # missed the operating pose entirely. Each step was more confident than
        # the last and three of the four were wrong. J1 is still on a by-eye
        # 20 deg.
        #
        # THE HISTORY BELOW IS KEPT because the trap it describes is still live
        # on any joint that is placed by hand rather than surveyed:
        #
        # It was [0, +20°] for most of 2026-08-16 and that was a trap. Gravity
        # leaves this elbow ~45° below the J2 normal, so the drooped pose is
        # where the app would find it, and running the whole 20° upward from
        # there lifts it toward straight-out — which is what the wrist needs.
        #
        # What that misses is that a hand-placed joint's zero is WHEREVER THE
        # OPERATOR PUTS IT. A one-directional range carries an unstated
        # assumption about where its origin sits, and the operator cannot see
        # it: place the elbow anywhere but the bottom of its swing and part of
        # the range lands outside the joint's reach; place it at the top and
        # ALL of it does, at which point the joint sits against its software
        # limit and does not respond — reported from the machine as "J3 won't
        # move at all in software", with the joint itself perfectly healthy.
        # Symmetric ±10° replaced it, and the survey has now replaced that.
        #
        # IT WAS [0, +20°] FOR MOST OF 2026-08-16 AND THAT WAS A TRAP. The
        # reasoning was sound and the failure mode was not anticipated: gravity
        # leaves this elbow ~45° below the J2 normal, so the drooped pose is
        # where the app would find it, and running the whole 20° upward from
        # there lifts it toward straight-out — which is what the wrist needs.
        #
        # What that misses is that J3's zero is WHEREVER THE OPERATOR PUTS IT.
        # A one-directional range carries an unstated assumption about where
        # the origin sits, and the operator cannot see it: place the elbow
        # anywhere other than the bottom of its swing and part of the range
        # lands outside the joint's reach. Place it at the TOP and the entire
        # range is unreachable, at which point the joint sits against its
        # software limit and does not respond to anything — reported from the
        # machine as "J3 won't move at all in software", with the joint itself
        # perfectly healthy (it takes commands at 8.7 Nm of breakaway, well
        # inside its 25 Nm budget).
        #
        # A symmetric range has no such assumption. Wherever it is placed, it
        # can move both ways, and the only thing the operator has to get right
        # is not parking it hard against an end — which is the same thing J1
        # already asks of them. THE COST is that the demo lifts 10° rather than
        # 20°; the benefit is that it works from any placement.
        "velocity_limit": 0.05,   # joint rev/s
        "accel_limit": 0.1,       # joint rev/s²
        "slew_rate": 0.025,       # gravity-loaded, don't let slider outrun motor
        "needs_homing": False,
    },
    {
        "label": "J4 · Yaw",
        "motor_id": 4,
        "design_torque": 4.5,     # Nm at the joint (2.2 Nm static x 2.0)
        "gear_ratio": 5.0,        # capstan stage → asks 0.90 Nm of the rotor
        # RE-MEASURED 2026-08-16 WITH THE WRIST FITTED, four runs, seeking both
        # stops under power at 1.2 Nm exactly as homing does. Travel is
        # 104.48 deg, repeating to 0.60 deg -- against 123.47 deg measured the
        # same way on 2026-08-15 with the output BARE.
        #
        # THE JOINT LOST 19 DEG OF TRAVEL AND NOBODY KNOWS WHY. Read the J4
        # section of docs/motor-commissioning.md and Finding 39 before treating
        # this as settled. Two machined hard stops do not move, so either the
        # limiting feature is no longer the stop -- the wrist reaching structure
        # first -- or the capstan was disturbed when the wrist went on. The
        # measurement conditions were identical to the 2026-08-15 one (same
        # torque, same thresholds, same speed, 26-30 C so no derating), which is
        # what makes the difference a fact about the machine rather than about
        # the method.
        #
        # A MARGIN COMES OFF, which is new on this joint. Previously
        # position_min/max were the half-travel exactly, so the software limit
        # sat ON the stop -- and homing stamps servopos about wherever the
        # centring move stopped, making centering_tolerance (0.01 rev = 3.6 deg)
        # limit-placement error one for one. J4's own section records the
        # firmware window landing 3.02 deg PAST the positive stop because of it.
        # 0.005 rev (1.8 deg, travel.py's default margin) off each end is the
        # cheap fix and leaves 102.9 deg of commandable travel.
        "position_min": -0.14012,  # joint rev (±50.4°) — measured less 1.8° margin
        "position_max": 0.14012,
        # CUT 2026-08-16 from 0.8 / 1.6 / 0.8, and the reason is a load change
        # rather than a measurement. J4 was tuned with NOTHING on its output --
        # its own section says the sweep was skipped deliberately because "J5
        # and J6 are not fitted, so the inertia is a fraction of what this joint
        # carries in service." The wrist is now bolted on, so kp 100 / kd 1.25
        # (the N²=25 rescale, which that section calls "a starting point, not a
        # tuning") is facing several times the inertia it was set against.
        #
        # 0.8 rev/s is 288 deg/s and was never validated at any load. What HAS
        # been driven on this joint is 0.1 rev/s -- homing_velocity below, and
        # the +/-5 deg commanded steps that demonstrated step 11. 0.2 is 2x
        # that and 4x under the old ceiling. Raise it only after a loaded
        # `tune.py --id 4 sweep`, not before.
        "velocity_limit": 0.2,    # joint rev/s = 72°/s
        "accel_limit": 0.4,       # joint rev/s²
        "slew_rate": 0.2,         # joint rev/s
        # Required whenever needs_homing is True.
        #
        # RE-MEASURE AFTER ANY RE-TENSION, and note what that costs: tightening
        # this capstan moved the powered travel 135.68 -> 123.47 deg, so this
        # number moved 6.1 deg on a job that touched no stop and no encoder.
        #
        # Measure it the way HOMING finds the stop -- powered, at
        # homing_max_torque -- not by hand. The cords are compliant and the
        # motor pushes further into a stop than a hand does, by 6.96 deg on one
        # side and 1.12 deg on the other before tensioning. A hand-measured
        # figure describes a stop the seek will never stop at.
        #
        # RE-MEASURED LOADED 2026-08-16. 0.1715 was taken with the output bare;
        # this is four runs with the wrist on, both stops at 1.2 Nm, span
        # halved. It moved -9.5 deg, which is 2.6x the centring tolerance and
        # far too much to leave alone: homing seeks the negative stop, rezeros
        # there, then centres by driving +this. At 0.1715 it would have parked
        # 9.5 deg off centre and stamped a window reaching past the far stop.
        #
        # The two stops are NOT equally trustworthy, and it matters which one
        # homing uses:
        #
        #   negative  -0.12913 mean, 0.15 deg over four runs  <- crisp
        #   positive  +0.16111 mean, 0.65 deg over four runs  <- compliant
        #
        # homing_velocity is negative, so the seek references the CRISP stop.
        # That is the right one and it should stay that way -- the scatter in
        # this number is inherited from the soft positive side via the span, not
        # from the reference homing actually uses. The 2026-08-15 session saw
        # the same asymmetry (6.96 deg of give positive against 1.12 negative)
        # and read it as an antagonistic pair whose cords are unequally
        # tensioned, each direction loading a different cord. Still unresolved.
        "hard_stop_to_center": 0.14512,  # joint rev — MEASURED LOADED, 4 runs
        "homing_velocity": -0.1,         # joint rev/s; sign = toward the stop
        # VALIDATED ON HARDWARE 2026-08-15, and both came down by more than 2x.
        # Breakaway with the capstan on is 0.10-0.30 Nm at the joint, so the old
        # 2.0 Nm threshold cleared friction by 6.7x when 2.7x is ample, and the
        # old 3.0 Nm drive torque pressed a Dyneema cord four times harder than
        # anything here needs. 1.2 Nm finds both stops repeatably.
        #
        # The floor is friction, not the design torque: a threshold under
        # breakaway reads drive drag as a hard stop and homes to the wrong pose.
        "homing_max_torque": 1.2,        # joint Nm — was 3.0
        "stall_torque_threshold": 0.8,   # joint Nm — 2.7x the 0.30 Nm breakaway
        # THE CENTRING MOVE, added here 2026-08-16, and it was a live defect
        # rather than a tidy-up. homing.py's J4 preset has carried these since
        # the joint was homed by hand -- and control.py does not read that
        # preset. It builds its JointHomingConfig from THIS dict, which had no
        # centring keys at all, so every one of them fell through to the
        # dataclass default in homing.py:
        #
        #     centering_velocity_limit   2.0 joint rev/s  =  720 deg/s
        #
        # on a joint with 123 deg of total travel, immediately after a seek has
        # parked it against a hard stop. The preset's own comment says exactly
        # why that is wrong ("no speed to approach a hard stop at on a 123 deg
        # axis") -- it just said it in the file control.py never consults.
        #
        # It was inert only because J4 was staged and the app therefore never
        # homed it; promoting the joint is what arms it. This is the same
        # config.py-vs-homing.py split that gave 0.16-vs-0.22 on this joint and
        # the phantom stop on J6, in its third and least visible form: not two
        # numbers that disagree, but one file holding a number the other file
        # silently defaults past.
        "centering_velocity_limit": 0.2,   # joint rev/s — what J4 was homed at
        "centering_accel_limit": 0.5,      # joint rev/s²
        "centering_max_torque": 0.8,       # joint Nm
        "centering_tolerance": 0.01,       # joint rev (3.6°)
        "needs_homing": True,
    },
    {
        "label": "J5 · Pitch",
        "motor_id": 5,
        "design_torque": 4.5,
        "gear_ratio": 5.0,
        # +/-45°, OPERATOR-CONFIRMED 2026-08-16. Same provenance rung as J1 and
        # J3 -- a person at the arm saying how far it goes, which is above the
        # +/-0.175 (+/-63°) placeholder this file used to declare and below a
        # travel.py survey. J5's real bound is its CABLES (Finding 34); there is
        # no hard stop, so nothing on the machine stops an over-travel.
        #
        # NOTE WHAT THIS IS NOT: it is wider than anything J5 has been driven
        # through. Its commissioning stamped +/-0.10 rev (+/-36°) around the
        # hand-parked centre, and the widest it has actually moved is the
        # +/-25° of Finding 39's discriminator. So the outer 9° at each end is
        # confirmed by eye and unexercised by the machine -- which is fine, and
        # is exactly why it is written down here rather than left implicit.
        #
        # AND IT IS MEASURED FROM WHEREVER J5 POWERS UP. No survey, no homing,
        # so control.py phase 2 rezeros in place: this window is centred on the
        # pose the app finds, not on the joint's mechanical centre. PARK IT AT
        # CENTRE BY HAND IMMEDIATELY BEFORE LAUNCHING or +/-45° points 45° off
        # to one side, into the cables.
        #
        # "IMMEDIATELY" IS NOT DECORATION. On 2026-08-16 J5 was found +40.6 deg
        # from a centre it had been parked and released at earlier in the same
        # session. The operator had moved it by hand -- confirmed, so this is
        # not a fault and nothing is wrong with the joint. Two mechanical
        # explanations were tested before asking and both came back negative
        # (driving J6 hard while J5 sat unpowered moved it 0.00 deg; two J4
        # hard-stop seeks moved it 0.01 deg), which is worth recording only
        # because it means those two are genuinely ruled out.
        #
        # The operational point survives the benign explanation, and is really
        # about the ASYMMETRY: this joint is deliberately hand-positionable --
        # that is how it gets parked, there being no hard stop to home against
        # -- and it is therefore equally easy to move by accident, at any time,
        # including between parking it and launching the app. Nothing
        # downstream can tell. It takes whatever pose it finds as zero and
        # reports success.
        #
        # J2 cannot fail this way: it is surveyed, so travel.py stamps its
        # limits into servopos at zeroing and control.py's travel preflight
        # refuses to drive it if they are missing (§9). J5 has no such evidence.
        #
        # THE REAL FIX IS A SURVEY, and J5 is now eligible for one: travel.py
        # refuses any joint with needs_homing True, which this no longer is. A
        # survey would give J5 a physical zero mark and the same power-cycle
        # proof J2 has. Do it at a low --max-torque; design_torque is 4.5 Nm and
        # this joint breaks away at 0.1-0.2.
        "position_min": -0.125,          # joint rev (±45°) — operator-confirmed
        "position_max": 0.125,
        # Cut from 0.8 / 1.6 / 0.8 for the same reason as J4, and here the
        # written record is explicit: §4c says "Move it slowly, and know which
        # knob does that... J5 was commissioned at 0.1 joint rev/s", and the
        # commanded moves that demonstrated step 12 were +/-10 deg at exactly
        # that. 0.8 rev/s is 288 deg/s -- 8x anything this joint has done.
        "velocity_limit": 0.2,           # joint rev/s = 72°/s
        "accel_limit": 0.4,              # joint rev/s²
        "slew_rate": 0.2,                # joint rev/s
        # FALSE, and the homing_* keys are DELIBERATELY ABSENT rather than
        # merely unused. J5 has no hard stop -- its travel is bounded by cables
        # (Finding 34, and §4c which used to say otherwise). The values that
        # used to sit here were homing_max_torque 3.0 / stall_torque_threshold
        # 2.0: never measured, inherited as the placeholder J4's were replaced
        # from, and 2.5x the 1.2 Nm validated on J4's Dyneema. Aimed at cables.
        #
        # Deleting them means flipping needs_homing back to True raises a
        # KeyError in control.py's _build_homing_config instead of quietly
        # arming a 3.0 Nm powered seek. That is the intended failure.
        #
        # J5's zero therefore comes from where it is standing at startup:
        # control.py phase 2 rezeros an unsurveyed, non-homing joint in place.
        # PARK IT AT MECHANICAL CENTRE BY HAND BEFORE LAUNCHING -- the +/-36°
        # above is measured from wherever the app finds it.
        "needs_homing": False,
    },
    {
        "label": "J6 · Roll",
        "motor_id": 6,
        # Direct drive: the rotor limit IS the joint limit, and 1.6 Nm is
        # 94% of the mj5208 peak. There is no torque headroom here at all.
        # It is also the one joint where joint and rotor units coincide, so
        # nothing here changed in the conversion.
        "design_torque": 1.6,
        "gear_ratio": 1.0,
        # RESOLVED 2026-08-16 by the operator: J6 ROLLS INDEFINITELY. There is
        # no hard stop and no cable bound, which settles the disagreement
        # recorded in the J6 section of docs/motor-commissioning.md -- config.py
        # said +/-3.0 rev, homing.py said +/-0.875 with a full HOMING_PRESETS
        # entry, and neither was measured. Neither was describing a real stop.
        #
        # So +/-3.0 rev is not a travel limit; it is a software convenience
        # bound on a continuous axis, wide enough not to interfere and finite so
        # a bad keyframe cannot command infinity. needs_homing stays False, and
        # homing.py's J6 preset has been removed rather than left to look
        # authoritative.
        "position_min": -3.0,            # joint rev — see above, not a stop
        "position_max": 3.0,
        # Cut from 4.0 / 8.0 / 4.0 (1440 deg/s). J6 has never had a position
        # loop closed on it at all -- its section records that the sweep was
        # skipped deliberately, so kp 4 / kd 0.05 are the STOCK gains, not tuned
        # ones. The shaft is bare, which is the one thing in this joint's favour
        # (stock gains at least describe roughly the right inertia). 1.0 rev/s
        # still turns a full revolution in a second, which is more roll than any
        # demo needs.
        "velocity_limit": 1.0,           # joint rev/s = 360°/s
        "accel_limit": 2.0,              # joint rev/s²
        "slew_rate": 1.0,                # joint rev/s
        "needs_homing": False,
    },
]

# ─── A note on J1/J2/J3 travel ───────────────────────────────────────────────
#
# The harmonic-drive joints carry small position limits: ±20° on all three as
# of 2026-08-16.  NONE OF THE THREE IS A SURVEY.  J1's and J2's are
# operator-confirmed — a person at the arm saying how far each goes, which took
# them ±10° → ±20° together — and J3's is a guess bounded by the side of its
# travel nobody has measured.  Each joint's own entry above gives the
# provenance, and they are not the same rung of evidence: the three numbers
# agreeing is a coincidence of how the confirmations landed, not a measurement
# that they are the same joint.
#
# The ±4.5°/±6.75°/9° this paragraph used to quote were the joint-unit
# conversion of the motor-referenced limits the file originally declared (±1.0,
# ±1.5 and 0..2.0 motor rev through 80:1).  All three have since been replaced;
# the history is kept only because the conversion is where the small numbers
# came from.
#
# They still do NOT look like real mechanical travel for a camera arm.  Treat
# them as conservative commissioning limits, not as the joint's range, and
# measure the real travel before widening them.  Widening is the dangerous
# direction: none of these three has a hard stop, so these numbers are the only
# thing standing between a bad keyframe and the arm's own structure.
#
# WHAT THE DEMO CAN SHOW IS GATED HERE, and that is easy to miss because the
# symptom appears in demo.py.  demo.py spends _EXCURSION (0.85) of whatever
# these declare, so a joint's demo swing cannot exceed 0.85 x this range no
# matter what any velocity limit allows.  J1 and J2 were raised to 21 and
# 16 deg/s on 2026-08-16 to carry a 40 deg swing, and until a survey widens
# the numbers below they will keep moving 8.5 deg.  The speed is not the
# binding gate any more; this is.
#
# MEASURING THEM IS WHAT travel.py IS FOR.  None of these three has a hard stop,
# so the travel cannot be found automatically the way J4's is — an operator jogs
# the joint to each end under a torque ceiling and marks it:
#
#     python3 src/travel.py --id 1 survey
#
# That writes cal/joint-travel.json, which position_range() below prefers over
# the declared numbers, and prints a JOINT_DEFS block to paste back up here so
# the reviewable record catches up with the machine.  Until a joint is surveyed
# it keeps the placeholder above, which is the conservative direction.
#
# The controllers additionally carry their own `servopos.position_min/max`,
# which is a separate, lower-level guard.  Before a survey it holds a bench
# value — J2's is ±0.25 joint rev for a bare output flange, far wider than the
# ±0.01875 here — so this file is the binding limit.  After one, travel.py
# stamps the surveyed limits into servopos at every zeroing, and control.py
# reads them back as its evidence that the axis was zeroed this power cycle.

# ─── Staged Joints ───────────────────────────────────────────────────────────
#
# EMPTY AS OF 2026-08-16. J4, J5 and J6 moved up into JOINT_DEFS above, so the
# hardware run now commands all six axes and `--sim` and the hardware set are
# the same six joints for the first time.
#
# The list and enable_staged_joints() are kept rather than deleted: they are the
# mechanism for bringing an axis up in the simulator before it is trusted on the
# arm, and the next joint to be added or taken back out of service wants it.
#
# WHAT EACH JOINT NEEDED BEFORE IT COULD BE PROMOTED, because the next promotion
# will want the same list:
#
#   J4 — §4 step 12. Its ratio, gains and both ceilings lived only in RAM, so a
#        power cycle reverted rotor_to_output_ratio to the 1.0 in flash and
#        re-armed control.py's gear-ratio preflight against the WHOLE ARM. That
#        is what put this entry down here on 2026-08-15 and it recurred exactly
#        as predicted. `conf write` is the gate, not the commissioning.
#        Flash servopos NaN, never the surveyed window (§9).
#
#   J5 — a decision about what it homes against. It has no hard stop (Finding
#        34); needs_homing is now False and the homing_* keys are deleted
#        outright. See its entry.
#
#   J6 — a travel number that describes something real. It rolls indefinitely,
#        established by the operator 2026-08-16, so neither this file's ±3.0 rev
#        nor homing.py's ±0.875 was a stop. See its entry.
#
# NOT resolved by any of the above, and still true of J6: its winding resistance
# rose 32% across four calibrations and is unexplained (Finding 32), and the §4
# step 2 hand-turn test has never been run on it. The axis is promoted with that
# open, deliberately and with the load off. docs/motor-commissioning.md's J6
# section is the record; this comment is not a substitute for reading it.

STAGED_JOINT_DEFS: list[dict] = []


def enable_staged_joints() -> list[dict]:
    """Add STAGED_JOINT_DEFS to the active set. Simulation and tests only.

    Mutates JOINT_DEFS in place and returns it: every module binds that list
    object at import time (`from config import JOINT_DEFS`), so rebinding the
    name here would leave all of them looking at the old four-joint list.

    Never call this on the hardware path — a staged joint's geometry has not
    been measured, and homing one against a guessed hard_stop_to_center is how
    a wrist gets driven into its own stop.

    A no-op while STAGED_JOINT_DEFS is empty, which it is as of 2026-08-16, and
    idempotent regardless: it skips any motor_id JOINT_DEFS already carries. So
    the sim and test entry points that call it unconditionally keep working
    whether or not anything is staged.
    """
    known = {jdef["motor_id"] for jdef in JOINT_DEFS}
    JOINT_DEFS.extend(jdef for jdef in STAGED_JOINT_DEFS
                      if jdef["motor_id"] not in known)
    JOINT_DEFS.sort(key=lambda jdef: jdef["motor_id"])
    return JOINT_DEFS


# J3 has no hard stop, so it cannot be homed automatically. The control loop
# holds it where it sits and waits for the operator to place it by hand and
# press Confirm J3; the dependents below stay unhomed until that happens,
# because homing them with the elbow in an unknown pose can collide.
#
# J5 REMOVED FROM THE DEPENDENTS 2026-08-16, and only because it no longer
# homes at all — the gate this tuple controls sits inside control.py's homing
# loop, which skips any joint with needs_homing False before it is ever
# consulted. Listing J5 here was already inert; leaving it would have implied a
# protection that was not running. J4 is the only joint that still seeks a stop.
#
# Note this does NOT mean J5 is safe to move with the elbow anywhere. It means
# the elbow interlock is no longer what protects it — the operator parking it at
# mechanical centre before launch is (see its JOINT_DEFS entry), and the arm
# should be straight out before the wrist is commanded at all.
MANUAL_HOME_MOTOR_ID = 3
MANUAL_HOME_DEPENDENTS = (4,)


# ─── Control Limits ──────────────────────────────────────────────────────────

CONTROL_RATE_HZ = 50

# Fallbacks for joints that declare no per-joint override in JOINT_DEFS.
#
# Every joint above declares its own, and these are deliberately far more timid
# than any of them.  A joint-unit default cannot be right for every reduction —
# the same number is a reasonable direct-drive speed and a violent 80:1 joint
# speed — so the fallback's job is to be obviously too slow rather than
# plausibly wrong.  A joint that forgot to declare should crawl, not run.
DEFAULT_JOINT_TORQUE = 0.3       # Nm at the joint
DEFAULT_VELOCITY_LIMIT = 0.05    # joint rev/s
DEFAULT_ACCEL_LIMIT = 0.1        # joint rev/s²

# Maximum target change per second (joint rev/s).  The slider can jump
# instantly, but the control loop clamps how fast the *commanded* target moves
# so the moteus trajectory planner never sees a step it can't physically track.
DEFAULT_SLEW_RATE = 0.05

# Applied when a joint sets neither position_min nor position_max — wide
# enough not to interfere, finite so a bad keyframe cannot command infinity.
DEFAULT_POSITION_LIMIT = 999.0


def declared_position_range(jdef: dict) -> tuple[float, float]:
    """(min, max) exactly as JOINT_DEFS declares it, ignoring any survey."""
    return (jdef.get("position_min", -DEFAULT_POSITION_LIMIT),
            jdef.get("position_max", DEFAULT_POSITION_LIMIT))


def position_range(jdef: dict) -> tuple[float, float]:
    """(min, max) commandable position in JOINT rev for a JOINT_DEFS entry.

    The single reader of position_min/position_max, so nothing else has to
    remember that the range may be asymmetric (J3 travels one way from zero) or
    that a surveyed joint overrides what this file declares.

    A survey wins, when there is one.  It is a measurement of the machine, made
    through a checked gear ratio and with a margin already taken off, whereas
    the declared numbers on J1-J3 are placeholders nobody has stood next to the
    arm and confirmed.  The declared value stays the reviewable record and is
    still what an unsurveyed joint gets; travel_disagreement() is what makes
    the two drifting apart audible instead of silent.

    The survey's numbers are relative to the ZERO MARK, and zeroing cannot put
    the mark at 0 — `d rezero` snaps to the nearest point on a one-rotor-turn
    lattice, 4.5 deg apart at 80:1 (Finding 20).  So what comes back here is
    controller_limits(): the same measurement, moved into the frame the
    controller actually reports in.  Everything downstream of this function
    compares against a reported position, so the alternative is a software
    clamp and a firmware window that disagree by up to half a rotor turn.
    """
    entry = calibration.for_motor(jdef["motor_id"])
    if entry is not None:
        return entry.controller_limits()
    return declared_position_range(jdef)


def travel_source(jdef: dict) -> str:
    """Where this joint's travel came from, for a status line or a log."""
    entry = calibration.for_motor(jdef["motor_id"])
    if entry is None:
        return "declared in config.py"
    return f"surveyed {entry.surveyed_at}" if entry.surveyed_at else "surveyed"


# How many decimal places a surveyed limit is written with when travel.py
# prints a JOINT_DEFS block to paste in here, and the tolerance that follows
# from it. THE TWO ARE ONE DECISION and are therefore declared together.
#
# They were not, and the consequence was a warning that could never be cleared.
# travel.py printed the block at 5 dp; travel_disagreement() compared at 1e-6.
# Rounding to 5 dp costs up to 5e-6, so a CORRECTLY pasted block still tripped
# the check — J2's survey reads -0.069798583984375 and prints as -0.06980, and
# the two then "disagree" by 1.4e-6 forever.
#
# That is worse than having no check. The whole argument for this function
# (docs/motor-commissioning.md §9) is that drift between the survey and the
# reviewable record must be AUDIBLE; a line that prints on every startup no
# matter what anybody does is a line people learn to scroll past, and it takes
# the real warning with it.
#
# So the tolerance is half a unit in the last printed place: two numbers that
# agree to every digit a reader can see are in step, and anything that would
# print differently is not.
DECLARED_TRAVEL_DECIMALS = 5
DECLARED_TRAVEL_TOLERANCE = 0.5 * 10 ** -DECLARED_TRAVEL_DECIMALS


def travel_disagreement(
        jdef: dict, tolerance: float = DECLARED_TRAVEL_TOLERANCE) -> str | None:
    """None if the survey and the declaration agree, else a message saying how.

    Not a fault.  The survey is in force either way — this exists so a stale
    JOINT_DEFS block cannot quietly become the number a reader believes while
    the arm is being driven by a different one.  cal/ is gitignored, so this
    file is the only place the measurement is ever reviewed.
    """
    entry = calibration.for_motor(jdef["motor_id"])
    if entry is None:
        return None
    surveyed_min, surveyed_max = entry.limits()
    declared_min, declared_max = declared_position_range(jdef)
    if (abs(surveyed_min - declared_min) <= tolerance
            and abs(surveyed_max - declared_max) <= tolerance):
        return None
    return (f"{jdef['label']}: driving the surveyed travel "
            f"[{surveyed_min:+.5f}, {surveyed_max:+.5f}] joint rev, but "
            f"config.py still declares [{declared_min:+.5f}, "
            f"{declared_max:+.5f}]. Paste the block from "
            f"`python3 src/travel.py --id {jdef['motor_id']} show`.")


def deliverable_joint_torque(jdef: dict, max_current_A: float) -> float:
    """Nm at the joint the controller can actually produce at this current cap."""
    return max_current_A * MOTOR_KT * jdef.get("gear_ratio", 1.0)


def current_cap_shortfall(jdef: dict, max_current_A: float,
                          tolerance: float = 1e-6) -> str | None:
    """None if `servo.max_current_A` can deliver this joint's torque budget.

    joint_torque_limit() clamps design_torque against the MOTOR's peak, which
    is the right check and is not the binding one in practice: the controller's
    own current cap sits below the motor on every joint here, and nothing in
    this file knew about it.  So a design_torque could be raised, reviewed and
    committed while the controller quietly delivered less — J1 spent this
    session declaring 60 Nm behind a 35 A cap worth 79.5, which happened to be
    generous, and would have declared 100 Nm behind the same cap had nobody
    checked.

    That is Finding 28's shape (a protection disconnected from what it names)
    and Finding 36's (a limit nobody tied to a measurement), so it gets the
    same treatment as travel_disagreement(): NOT a fault, because a joint that
    cannot reach its ceiling is merely weaker than declared rather than
    dangerous — but audible, because the alternative is a number that reads
    correct and is not.

    Only shortfall is reported.  A cap far ABOVE what a joint needs is a
    thermal question rather than a correctness one (J6 still sits at the stock
    100 A, permitting 539 W), and it is argued per-joint where it belongs.
    """
    wanted = joint_torque_limit(jdef)
    available = deliverable_joint_torque(jdef, max_current_A)
    if available >= wanted - tolerance:
        return None
    # CEIL, not round. This message tells somebody what to set, so the number
    # has to satisfy the check it is printed by -- J1's exact requirement is
    # 44.014 A, and a rounded "44" delivers 99.97 Nm against a 100 Nm budget,
    # i.e. advice that reproduces the warning it was given to clear. That is
    # Finding 38 exactly, caught here by its own test rather than on a machine.
    needed = math.ceil(wanted / (MOTOR_KT * jdef.get("gear_ratio", 1.0)))
    return (f"{jdef['label']}: budgets {wanted:.1f} Nm at the joint but "
            f"servo.max_current_A is {max_current_A:g} A, which delivers only "
            f"{available:.1f} Nm (Kt {MOTOR_KT}). Commands above that are "
            f"silently capped. Raise the cap to >= {needed} A or lower "
            f"design_torque to {available:.0f}.")


def joint_def(motor_id: int) -> dict:
    """JOINT_DEFS entry for a motor, or an empty dict if it is not configured."""
    return next((j for j in JOINT_DEFS if j["motor_id"] == motor_id), {})


def joint_torque_limit(jdef: dict) -> float:
    """Torque ceiling in Nm at the JOINT, ready to hand to moteus.

    No reduction is applied — the controller is already in joint units.  What
    the ratio is still needed for is the clamp: the motor can only make
    MOTOR_PEAK_TORQUE at the rotor, which is MOTOR_PEAK_TORQUE * gear_ratio at
    the joint, and a design_torque above that is a number the machine cannot
    produce.  J6 is direct drive, so its 1.6 Nm requirement sits at 94% of the
    mj5208's 1.7 Nm peak with no reduction to help.

    Note this ceiling must also clear the transmission's breakaway torque or
    the joint will not move at all: J2's HD-25 II needs 21-26 Nm at the output
    before anything happens (docs/motor-commissioning.md §4b).
    """
    design_torque = jdef.get("design_torque")
    if design_torque is None:
        return DEFAULT_JOINT_TORQUE
    ratio = jdef.get("gear_ratio", 1.0)
    return min(design_torque, MOTOR_PEAK_TORQUE * ratio)


def rotor_torque_demand(jdef: dict) -> float:
    """What joint_torque_limit() asks of the rotor, in Nm.

    Diagnostic and display only — nothing commands this.  It is the number to
    compare against MOTOR_PEAK_TORQUE when asking whether a joint's torque
    budget is physically reachable.
    """
    return joint_torque_limit(jdef) / jdef.get("gear_ratio", 1.0)


def expected_rotor_to_output_ratio(jdef: dict) -> float:
    """The `motor_position.rotor_to_output_ratio` this joint's controller must
    be carrying for the joint-unit numbers in this file to mean anything.

    A controller that disagrees is either uncommissioned (still 1.0) or set for
    a different reduction, and driving it with joint units would be wrong by a
    factor of N.  control.py checks this before the first command.
    """
    return 1.0 / jdef.get("gear_ratio", 1.0)


def ratio_mismatch(jdef: dict, actual_ratio: float,
                   tolerance: float = 1e-6) -> str | None:
    """None if `actual_ratio` matches this joint, else a message saying how bad.

    Split out from the controller I/O so it can be unit-tested without
    hardware, and so the simulator can run the same check.
    """
    expected = expected_rotor_to_output_ratio(jdef)
    if abs(actual_ratio - expected) <= tolerance:
        return None
    if actual_ratio == 0:
        return f"{jdef['label']}: controller reports ratio 0"
    # How far off the resulting motion would be, said the way a person reads
    # it. factor is actual/intended, so factor < 1 means the joint under-moves.
    factor = expected / actual_ratio
    scale = (f"{1 / factor:g}x too small" if factor < 1
             else f"{factor:g}x too large")
    uncommissioned = (" The controller is still at the firmware default, i.e."
                      " the axis has not been commissioned."
                      if actual_ratio == 1.0 else "")
    return (f"{jdef['label']}: controller has rotor_to_output_ratio "
            f"{actual_ratio:g}, config expects {expected:g} "
            f"(gear_ratio {jdef.get('gear_ratio', 1.0):g}). Every position, "
            f"velocity and torque command would be {scale}.{uncommissioned} "
            f"Commission the axis (docs/motor-commissioning.md §3) or fix "
            f"gear_ratio.")


# ─── Gamepad Scaling ─────────────────────────────────────────────────────────

# Velocity at full stick deflection (JOINT rev/s), before the speed multiplier.
# These are integrated into the target position, so they share its units.
GAMEPAD_MAX_VELOCITY = {
    1: 0.1,     # J1 base — moderate, swings the whole arm
    2: 0.01,    # J2 shoulder — slower, heavy joint
    3: 0.0125,  # J3 elbow
    4: 0.3,     # J4 yaw
    5: 0.3,     # J5 pitch
    6: 2.0,     # J6 roll — fastest, lightest joint
}

GAMEPAD_DEADZONE = 0.12

# Bumpers drive J6 as a fixed fraction of its GAMEPAD_MAX_VELOCITY entry,
# since a digital button has no deflection to scale with.
# The input→joint mapping itself lives in JOINT_AXIS in gamepad.py.
GAMEPAD_BUMPER_VELOCITY_FRAC = 0.6
