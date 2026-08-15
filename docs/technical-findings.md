# CineWave — Technical Findings Log

Running log of non-obvious problems found while bringing up the CineWave arm, kept for
a technical presentation.  Append new findings as work continues; each entry records
what the failure *looked* like, what it actually *was*, and the evidence.

**Thesis so far:** every substantive failure in this bringup presented as something
other than what it was.  Not one of them announced itself honestly.  That is the talk.

Two later findings sharpen it rather than break it.  Finding 14 is a failure mode that
*structurally cannot* announce itself — the instrument is physically incapable of
observing it — which is the limiting case of the same idea.  And Finding 15 is the
control: one joint commissioned with zero misdiagnoses, using an ordering derived
entirely from the failures above.  The arc is **misread the machine → learn what the
machine cannot tell you → build a sequence that does not need it to.**

A caution for anyone reading this as a record: three conclusions in here were later
withdrawn, and they are marked rather than deleted (Finding 6, and the two retractions
noted in Finding 9).  A findings log that only contains things that stayed true is a
findings log someone has been editing.

---

## Finding 1 — A correctness bug wearing a performance bug's clothes

**Looked like:** slightly sluggish CAN. No dropped frames, no errors in `netdev` stats,
100% of queries answered.

**Actually was:** the Linux kernel's default bit-timing calculator picks a **75% data
sample point** at 5 Mbps on a 40 MHz CAN controller.  The moteus controllers cannot
sync to it.

**Why it hid:** the failure never manifested as loss.  Every query succeeded.  It showed
up only as a pinned receive-error counter and ~3x median latency from silent
retransmission.

```
75% / 75%     ERROR-WARNING   rx 127   p50 2.31 ms   p99 9.45 ms
65% / 62.5%   ERROR-ACTIVE    rx   0   p50 0.85 ms   p99 1.36 ms
```

Same hardware, same cable, same test. The only difference is three integers.

**Bonus trap.** The kernel enforces `dsjw <= min(dphase-seg1, dphase-seg2)`. A data
phase of `dprop-seg 3 dphase-seg1 1 dphase-seg2 3 dsjw 3` is rejected outright:

```
Error: sjw: 3 greater than phase-seg1: 1.
```

...but the *arbitration* half applies anyway and the link is left `STOPPED`. Read back
`ip -details link show can0` and confirm `ERROR-ACTIVE`; never trust the exit code.

**Takeaway:** a working link and a correct link are different claims. Instrument the
error counters, not just throughput.

---

## Finding 2 — Adding working hardware broke the system

**Looked like:** a moteus bug. After bringing up the second CAN channel — which
initialized perfectly, correct chip, correct oscillator — the *first* channel went from
100% reliable to 100% failure.

**Actually was:** `transport=None` makes moteus auto-detect, and it fans out to **every**
socketcan interface on the system. `can1` had no motors on it. A CAN frame with no node
to ACK it retransmits forever, which blocks the transport for all buses.

```
can1 up   (empty)  -> 200 queries, 200 failures, can1 ERROR-PASSIVE (tx 128)
can1 down          -> 200 queries,   0 failures, 4.5 s
```

**Takeaway:** the fault was in the *healthy* component. A correctly functioning empty
bus is a denial-of-service against a working one. Only enable channels that are
populated.

---

## Finding 3 — The calibration was the bug, not the config

**Looked like:** a sign/direction configuration error. Commanded position ran away from
target instead of converging.

**Actually was:** the commutation offset table was learned wrong, because calibration
had been run with the harmonic drive already attached. The drive's stiction made the
rotor stutter rather than spin, so the encoder-to-electrical-angle mapping came out
backwards.

**Proof it was below the control loop** — open loop, `kp_scale=0, kd_scale=0`, no
feedback of any kind:

```
feedforward_torque +0.60 Nm -> rotor moved -1.91 rev
feedforward_torque -0.60 Nm -> rotor moved +0.90 rev
```

Commanded torque and measured motion have opposite signs with the loop entirely
removed. That localizes the fault to commutation and rules out every gain, sign, and
limit setting.

**Two fixes that look right and are not:**

- `motor_position.output.sign = -1` — flips measurement *and* command together, leaving
  the loop sign unchanged. Verified: still inverted, still ran away.
- `motor_position.rotor_to_output_ratio = -0.0125` — **negative ratios are unsupported.**
  It corrupted the position estimator, which then reported -157 output revolutions in
  ~1 second. That implies ~630,000 rotor RPM, which is how we knew the *number* was
  fictional rather than the motion.

**The actual fix** was re-running `moteus_tool --calibrate` on the bare motor:

```
open-loop torque +0.030 Nm -> moved +2.7607 rotor rev  OK
open-loop torque -0.030 Nm -> moved -2.1433 rotor rev  OK
```

Notably `motor.phase_invert` was `1` before **and** `1` after. The flag that looks like
it controls direction was never the problem. Hand-editing it would have failed.

**Takeaway:** calibration is a measurement, and it inherits the conditions it was
measured under. Calibrate bare, always.

**Amended 2026-08-15 — the takeaway holds, the root cause does not.** The bare
recalibration above genuinely produced a correct direction, and "calibrate bare" remains
the right rule. But it was treating a symptom: the offset table was not corrupted by
stiction during calibration, it was being *displaced* afterwards by an unbonded encoder
magnet (Finding 9). Each recalibration was a snapshot that stayed valid only until the
next slip, which is why the inversion kept returning.

The useful refinement: **recalibration fixes an inversion only when a corrupt offset
table is the cause.** If a bare calibration comes back inverted, and comes back inverted
again on a re-run, the cause is upstream of calibration and no number of re-runs will
reach it.

---

## Finding 4 — A unit change that silently destroys your tuning

Moving the 80:1 reduction from software onto the controller
(`rotor_to_output_ratio = 0.0125`) is a units change, and it is not gain-neutral:

- position error shrinks by **N**
- commanded torque grows by **N**
- so effective loop gain falls by **N² = 6400x**

A `kp` of 4 does not become slightly soft. It becomes 6400x too soft — enough that the
joint will not hold position at all, while every config value still *looks* reasonable.

Equivalent gains scale as `kp_out = kp_rotor * N²`. For J1, `kp=4` → `kp≈25600`.
For the J4/J5 capstans (N=5) it is 25x. For J6 (N=1) nothing changes.

The same applies to `servopos.position_min/max`, which are in **output** revolutions —
identical physical travel, different number:

```
±1.0     rev  when ratio = 1.0     (bare motor)
±0.0125  rev  when ratio = 0.0125  (geared)
```

**Live hazard:** `src/config.py` declared `gear_ratio: 80.0` and performed the reduction
*in Python*, with limits in motor revolutions. With the controller-side ratio enabled the
two stack — J1's `±1.0` limit silently becomes **±80 motor revolutions**.

**Takeaway:** changing units changes the meaning of every number downstream. The
dangerous ones are those that stay syntactically valid.

**Resolved 2026-08-15 — and the conversion contained a second copy of itself.**
`config.py` is now joint units throughout with no Python-side reduction, and
`control.py` refuses to energize anything until every controller's
`rotor_to_output_ratio` matches `1/gear_ratio`. The ordering is enforced instead of
remembered.

The part worth keeping is what the conversion nearly did. Four of the six joints declared
no `velocity_limit` or `accel_limit` and inherited `DEFAULT_VELOCITY_LIMIT = 4.0` motor
rev/s. Reinterpreting the file as joint units would have left that literal untouched and
silently turned J3 into a joint that moves **80x faster** — same constant, same syntax,
same passing tests, eighty times the speed. The bug this finding is about was hiding a
second instance of itself inside its own fix.

Every joint now declares its limits explicitly, the `DEFAULT_*` fallbacks were made
deliberately too slow to hurt anything, and a test asserts no joint inherits one. The
sim's tuning constants needed the same treatment and are converted per joint — torques by
N, distances and speeds by 1/N, and inertia by **N²**, because it reflects through the
reduction twice.

**Second takeaway:** when converting units, the values that break are not the ones you
edit. They are the ones you do not — defaults, literals in tests, and anything that reads
"4.0" in both systems.

---

## Finding 5 — Fixing one fault exposed another it had been hiding

The best story in the log.

**Symptom:** running a routine step-response test shut off the *entire* 1500 W power
supply. Recovery required unplugging AC and waiting ~1 minute.

**First wrong conclusion:** treated as an unexplained external event ("power supply
turned off, not sure why"). It was reproducible and caused by the test.

**Actually was:** regenerative overvoltage. A decelerating motor is a generator. A
switch-mode supply sources current but cannot sink it, so bus voltage climbs. moteus
dissipates this via flux braking — but the threshold is
`servo.max_voltage - flux_brake_margin_voltage`, and `max_voltage` defaults to **46 V**
(the r4.11's own ceiling, not the system's).

```
flux braking engaged at 43.0 V  --  on a 24.3 V bus
```

The supply's over-voltage protection tripped long before moteus ever considered braking.

**The diagnostic tell:** needing AC removed for ~a minute is *latch-mode* protection.
Over-current protection on these supplies is hiccup mode and auto-recovers in
milliseconds. The recovery behaviour identified the protection type, which identified
the fault class.

**Fix and confirmation** — same sweep that had been tripping the supply:

| | result |
|---|---|
| `max_voltage 46` (brake at 43 V) | supply trips, AC cycle required |
| `max_voltage 30` (brake at 27 V) | bus holds 24.08–24.41 V, no trip |

**The interesting part.** This bug existed the entire time and could not manifest. With
the harmonic drive attached, 16–40 Nm of stiction absorbed all braking energy as heat —
nothing regenerated. Removing the drive to fix the *calibration* problem is what
exposed the *power* problem.

**Takeaway:** a broken component can act as a safety mechanism. Expect a wave of new
failures each time you repair something, and be suspicious of a system whose faults all
appeared at once.

---

## Finding 6 — A cheap test that distinguishes blocked, seized, and free

Applying torque and measuring displacement cannot by itself tell you whether a joint is
jammed, stiff, or moving. Releasing and re-measuring can.

```
rest            =  1.7084 deg
push NEGATIVE   =  1.7029 deg   (deflect -0.0055)
  released      =  1.7084 deg   (sprung back +0.0055, net +0.0000)
push POSITIVE   =  1.7139 deg   (deflect +0.0055)
  released      =  1.7084 deg   (sprung back -0.0055, net +0.0000)
```

Perfectly symmetric deflection, 100% recovery, zero net motion — that is elastic
windup in the flexspline against a hard block, not friction and not motion. Contrast
with the post-repair run, where displacement *persisted* after release (net -0.6427),
confirming real rotation.

**Takeaway:** hysteresis and recovery carry more diagnostic information than
displacement.

**Amended 2026-08-15 — the conclusion here was withdrawn.** "Against a hard block" was
wrong; the HD-25 was never implicated in anything, and the identical behaviour later
reproduced with the drive off the motor entirely (Finding 9).  Worse, the numbers above
cannot be trusted at all: the position reference that produced them was subsequently
proven not to track the rotor, registering **0.18° while the shaft was turned a full
revolution by hand**.  Deflections of 0.0055° sit far beneath that noise floor, so the
"perfect symmetry" and "100% recovery" describe the instrument sitting still, not the
flexspline winding up.

The *technique* survives — hysteresis and recovery really do separate blocked from free.
What it needs is a position reference that has been verified first, which is why that is
now step 2 of the commissioning sequence.  This entry stays in the log because being
wrong in exactly the way the thesis predicts is the most on-thesis thing in it.

---

## Finding 7 — Why a gain sweep can lie to you

Sweeping `kp` on the bare motor produced rise times that got **worse** as gain
increased:

```
kp= 2  kd=0.025   reached 100.5%   overshoot 17.5%   rise90 36.0 ms
kp= 4  kd=0.05    reached  99.1%   overshoot  2.5%   rise90 31.7 ms
kp= 8  kd=0.10    reached 100.0%   overshoot  0.5%   rise90 50.9 ms
kp=16  kd=0.20    reached  99.7%   overshoot  0.4%   rise90 46.9 ms
```

Because `kp x step > maximum_torque`, every one of these moves was torque-saturated.
Once saturated, `kp` cannot influence the trajectory at all — so the only thing rising
gain actually changed was the proportionally-scaled `kd`, which slowed the approach.

Earlier, the same effect made the joint look mechanically dead: with `kp=500` and a
0.002 rev step, the loop demanded `500 x 0.002 = 1 Nm` against a 16–40 Nm breakaway.
Nothing moved, and the gains were blamed before the arithmetic was checked.

**Takeaway:** verify `kp x error` against the torque ceiling before interpreting any
gain sweep. A saturated loop reports on your torque limit, not your gains.

---

## Finding 8 — Instrumentation failures that impersonated hardware failures

Worth keeping honest, because each one cost real time and each looked like a fault in
the machine.

**`conf get` hangs forever.** It returns a bare value with *no* trailing `OK`, while
`Stream.command()` waits for `OK`. Diagnosed as a wedged diagnostic channel and
"recovered" repeatedly. The channel was never wedged — `tel list` worked cleanly before
and after every failed call. Correct usage is `allow_any_response=True`:

```
conf get id.id                   -> b'1'
conf get servo.max_current_A     -> b'100.000000'
```

**A 2¹⁴ coincidence.** Torque appeared pinned at exactly `16.384 Nm` across rising
limits, which reads unmistakably as fixed-point saturation. It was `kp x error`
= `8000 x 0.002` = 16.0 Nm — the loop faithfully delivering what was asked. Ground-truth
current (`q_A = -7.3` of a 100 A limit, `d_A ≈ 0`) disproved saturation immediately.

**A self-inflicted runaway.** Soft limits were set to `nan` for a direction test, and
open-loop torque was then applied to a now-free drive. Nothing bounded it. The lesson
is not "be careful" — it is that the *combination* was unsafe, while each half was
individually reasonable.

**Takeaway:** when a measurement disagrees with physics, suspect the measurement.
630,000 RPM and a suspiciously round 2¹⁴ were both tells that the instrument, not the
machine, was lying.

---

## Finding 9 — The measurement reference was the fault, and it forged four alibis

The centrepiece.  Every other diagnostic in this log reads position and believes it.

**Looked like:** four separate mechanical faults, each individually credible.

| symptom | the diagnosis it invited |
|---|---|
| breakaway 16 Nm at the output, then locked at 40 Nm | harmonic drive binding |
| torque direction inverted, 8 consistent open-loop trials | commutation / wiring |
| bare rotor needing 0.29 Nm and jumping *against* the command | seized bearing |
| bare recalibration never fixing the inversion | corrupt calibration |

**Actually was:** the diametric encoder magnet was not bonded to the rotor shaft.  The
mj5208's axle is steel and protrudes past the stator, so the magnet **sticks to it on its
own and feels secure** — and the attraction is rotationally symmetric about the axis, so
it holds the magnet on axially while doing essentially nothing to hold its *angle*.  Only
friction resisted rotation, and rotor acceleration beat it.

mjbots is explicit that magnetic attraction alone *"will definitely not work"* and that
*"no slipping is permitted whatsoever."*  The assembly step was simply missed.

**The evidence, once anyone thought to look:**

```
motor de-energized, shaft turned a full revolution each way by hand
6938 samples over 75 s  ->  encoder registered 0.18°,  largest step 0.0004 rev
```

The shaft turned freely and felt notchy at low speed — that notchiness is cogging, so the
rotor was genuinely rotating.  The encoder simply was not going with it.

**Why every automated check passed it.**  Two calibrations of the same bare motor:

```
per-index difference, wrapped:  mean -2.1514 rad,  sd 0.1473
ripple about own mean:          0.445 rad  vs  0.317 rad   (same shape)
```

A near-constant difference with the ripple shape preserved means the table was not
*corrupted*, it was **displaced** — the whole curve slid.  At 7 pole pairs, 2.15
electrical radians is **17.6° of mechanical slip between two runs**.  Yet `fit_metric`
came back 23.2 and 24.0, both under the 30 that triggers re-optimization, because each
calibration is internally consistent.  Each one describes a real geometry.  Just not the
same one twice.

**The discriminator is the shift against the scatter**, not either alone:

| | shift | sd | ratio | reading |
|---|---|---|---|---|
| J1 before bonding | −2.1514 rad | 0.147 | **15:1** | rigid-body displacement |
| J1 after bonding | +0.0373 rad | 0.044 | 0.85 | run-to-run noise |
| J2 (bonded before commissioning) | +0.0003 rad | 0.0115 | 0.026 | noise |

When the shift dwarfs the per-index scatter, something moved.  When it is smaller than
the scatter, nothing did.

**Fix was a drop of cyanoacrylate gel.**  Afterwards: torque to turn the bare rotor fell
from 0.29 Nm to 0.10 Nm, direction went from inverted 8/8 to correct, and `Kv` — which is
derived from position against voltage and so was corrupted too — became repeatable.

**Two diagnoses had to be withdrawn:** that the HD-25 was binding (Finding 6), and that
the encoder read *backwards* and wanted `sources.0.sign = -1`.  It does not read
backwards.  It barely reads at all, and that change would have buried the fault under a
second wrong assumption.

**Takeaway:** validate the instrument before the mechanism.  A sensor that reports
plausible, self-consistent, wrong numbers will manufacture as many mechanical faults as
you have patience to chase.

---

## Finding 10 — The test imitated the fault it exists to detect

Directly downstream of Finding 9, and the most expensive near-miss of the J2 session.

**Looked like:** J2's encoder failing the hand-turn test — the exact signature of an
unbonded magnet, whose remedy is disassembling the motor, re-bonding, and waiting for a
full cure.

**Actually was:** J2's controller arrived with `rotor_to_output_ratio` already set to
`0.0125`.  The test reads `Register.POSITION` and passes on 0.5 rev of span — but
`POSITION` is reported in whatever frame the controller is currently using.  A full hand
turn of the rotor therefore reports **0.0125 rev**, and the test throws:

```
ENCODER NOT TRACKING: 4.50° registered while the rotor was turned by hand
```

...on a motor whose magnet is perfectly bonded.  A factor of 80 pretending to be a
mechanical fault.

**Why it is nastier than an ordinary units bug:** the false reading is not merely wrong,
it is *the specific fault the test was written to catch*, in a codebase that had just
been burned by that exact fault and had every reason to believe it.  Confirmation bias
was pre-loaded.

**Takeaway:** a diagnostic inherits the frame of the thing it measures.  When a test can
fail for a reason unrelated to what it tests, it needs a precondition check — here,
asserting the ratio is 1.0, now step 0 of the sequence.

---

## Finding 11 — Two data points cannot tell noise from drift

**Looked like:** a documented magnet-slip symptom.  J2's first two bare calibrations
returned `Kv` 297.92 then 314.73 — a **5.6% spread**, against the 1.3% J1 managed once
its magnet was bonded.  A `Kv` that will not reproduce is exactly what a slipping magnet
produces, because `Kv` is derived from position against voltage.

**Actually was:** thermal.  A third run settled it:

| run | `fit_metric` | `Kv` | resistance | `current_quality_factor` |
|---|---|---|---|---|
| 1 | 17.54 | 297.92 | 0.0500 | 132.5 |
| 2 | 14.96 | 314.73 | 0.0518 | 61.3 |
| 3 | 15.81 | 317.56 | 0.0511 | 67.8 |

Runs 2 and 3 agree to **0.9%**.  Run 1 is the outlier on *all four* metrics
simultaneously, and each deviates in the direction a cold motor gives: winding resistance
low (copper, +0.39%/°C) and `Kv` low (NdFeB loses flux as it warms, ≈ −0.12%/°C, so `Kv`
rises).  Case temperature climbed 33 → 36 °C across the three runs.

**What made it safe to conclude:** the offset tables had *already* excluded slip
independently (Finding 9's shift-vs-scatter test, 0.026).  Thermal was what remained once
the mechanical explanation was ruled out by a different measurement — not a guess that
happened to sound plausible.

**Takeaway:** with two samples, a 5.6% spread has no interpretation — you cannot tell
which one to believe, or whether either is right.  Discard the first run after a cold
start, and take the third before calling a measurement irreproducible.

---

## Finding 12 — Friction is not backlash, and it is bigger than the spec

Easy to conflate, and the two have different cures.

**Backlash** is lost motion from mechanical clearance.  Harmonic drives are essentially
zero-backlash by construction — that is what you buy them for.  **What J2 has is a
friction deadband**: the joint stops the instant `kp × error` falls below breakaway
torque.  No clearance is involved, and nothing in the controller's proportional term can
cross it.

The deadband is `breakaway / kp`, and against J2's measured 20.8–25.6 Nm breakaway:

| kp | deadband | vs a 0.002 rev (43.2′) commanded step |
|---|---|---|
| 6 400 | 70–86′ | **exceeds the entire step — zero motion** |
| 12 800 | 35–43′ | ≈ the whole step, barely moves |
| 25 600 | 17.6–21.6′ | ~40% of the step |

The top row is measured, not projected: those sweep points returned a steady-state error
equal to the full step.  The joint never moved, and every gain looked identical because
none of them did anything.

At the tuned `kp 25600`, the deadband is **3× the 6 arcmin accuracy budget**, and any
commanded move smaller than roughly **0.3° produces no motion at all**.

**Integral action erases it** — the integrator ramps torque until stiction breaks no
matter how small the error:

| `ki` | resting error |
|---|---|
| 0 | 14.20′ |
| 10 000 | 5.30′ |
| 30 000 | **0.68′** |

**And `ilimit` is a threshold, not a gradient** — a rule previously asserted, now
measured.  The integrator clamps at `ilimit`, so if that clamp sits below breakaway it
can never reach far enough to break stiction:

| `ilimit` | resting error | note |
|---|---|---|
| 20 Nm | 2.66′ | below the 21.6 Nm breakaway — **3.9× worse** |
| 35 Nm | 0.68′ | clears it |
| 50 Nm | 1.94′ (mean, larger steps) | no better than 35 |
| 70 Nm | 1.94′ | no better than 35 |

Clear breakaway and stop.  Headroom past that buys nothing.

**Takeaway:** name the mechanism before choosing the cure.  "Backlash" would have sent us
looking at the drive; "deadband" points at the integrator, which fixed it in one
parameter.

---

## Finding 13 — Friction narrows the usable gain band to almost nothing

An extension of Finding 7, and the reason J2's 15-point sweep returned **no usable point
at all** — 6 never settled, 9 torque-saturated.

For a fixed step size `A`, a gain is simultaneously above breakaway and below saturation
only while:

```
breakaway / A  <  kp  <  max_torque / A
```

That window is `max_torque / breakaway` wide regardless of step size.  On J2 that is
**50 / 23 ≈ 2.2×** — so a sweep spanning 16× of `kp` cannot possibly stay inside it, and
falls out of both ends.

Friction here is ~46% of the torque ceiling.  The consequence is structural: **on a joint
like this you cannot search for a gain, you can only verify one.**  Pick `kp` from the
accuracy requirement, then use the sweep to confirm stability.

The one number a rejected sweep still yields is friction itself.  Because residual error
is `friction / kp`, the product `sse × kp` is constant across the sweep and estimates
breakaway independently — it gave 20–21 Nm against 20.8–25.6 Nm measured directly by
probe.  Two unrelated methods agreeing is what certifies the position reference.

**Takeaway:** when a sweep rejects everything, read what it measured instead of what it
was asked.

---

## Finding 14 — The failure that structurally cannot announce itself

Every other entry here is a fault that disguised itself.  This one is a fault that has no
way to appear at all, which is worse.

**The encoder is on the rotor.**  The control loop therefore cannot observe anything
downstream of it.  Lost motion between rotor and output flange — the drive's hysteresis,
torsional windup under load, compliance in the mounting — is invisible in principle, not
merely unmeasured.

Every accuracy figure in this log is **rotor-referenced and divided by 80**.  "0.68
arcmin" states that the *rotor* is within 54.4 arcmin of target.  Whether the flange
agrees is untested, and no amount of tuning can test it.

HD-25-class drives typically specify on the order of 1 arcmin of hysteresis loss —
comparable to the entire residual error we measured.  So true output accuracy is
plausibly worse than the number this joint reports about itself, and the loop would look
identical either way.

Settling it requires an output-side reference — a dial indicator or external encoder on
the flange, approaching the same target from both directions under load.  That is a
physical measurement; it cannot be taken from the bus.

**Takeaway:** ask what your instrumentation is structurally incapable of seeing.  A
number that cannot be wrong in a way you can detect is not yet a measurement.

---

## Finding 15 — The procedure worked, which is the actual result

Worth recording because it is the only entry with no failure in it.

J2 went from bare motor to tuned joint with **zero misdiagnoses and nothing unexplained
except one unreproduced outlier**.  Same hardware, same drive, same 24 V bus, same
software as J1 — which consumed most of a session on faults that turned out to be one
sensor.

The difference was ordering.  Verify the instrument, then calibrate, then prove direction
in open loop, then attach the transmission, then measure friction, then tune.  Every J1
failure in this log traces to a step performed before the step that validates it.

The sequence also caught two problems *before* they became symptoms: J2's pre-set gear
ratio (Finding 10), and `config.py`'s position limits, which would have parked the joint
outside its own soft limits and faulted every subsequent command (see Running log).
Neither ever presented as a fault, because neither was allowed to.

**Takeaway:** the deliverable from a painful bringup is not the fixed machine, it is the
ordering that makes the next one boring.

---

## Running log

| Date | Event |
|---|---|
| 2026-08-14 | CAN HAT found entirely unconfigured — SPI disabled, no overlay, no interfaces |
| 2026-08-14 | Waveshare HAT identified as Mode A by probing (`spi0.1` → `ENODEV`, `spi1.0` → OK) |
| 2026-08-14 | Bit timing corrected to 65% / 62.5%; rx errors 127 → 0, p50 2.31 → 0.85 ms |
| 2026-08-14 | Empty-bus transport stall found and characterized |
| 2026-08-14 | Motor 1 confirmed live; motors 2–6 not present on the bus |
| 2026-08-14 | `can_reset_count` 11825 but frozen — historical bus-off scarring, not ongoing |
| 2026-08-14 | Gear ratio moved to controller (`0.0125`), verified by readback |
| 2026-08-14 | Output found mechanically blocked (symmetric elastic windup, zero net motion) |
| 2026-08-14 | Direction inversion proven below the control loop via open-loop torque |
| 2026-08-14 | Recalibrated bare → direction correct; `phase_invert` unchanged throughout |
| 2026-08-14 | Regenerative overvoltage identified as cause of full-supply shutdown |
| 2026-08-14 | `max_voltage` 46 → 30; previously-tripping sweep now clean at 24.08–24.41 V |
| 2026-08-14 | J1 config written to flash |
| 2026-08-14 | **Encoder magnet found uncoupled on J1** — 0.18° registered over a full hand turn |
| 2026-08-14 | HD-25 cleared: identical symptoms reproduced with the drive off the motor |
| 2026-08-14 | Two J1 calibrations found to differ by a constant −2.1514 rad — displaced, not corrupt |
| 2026-08-14 | Magnet bonded with CA gel; shift → +0.0373 rad (under its own 0.044 scatter) |
| 2026-08-14 | J1 direction correct, 0.10 Nm → 5.1 rev/s both ways; bare stage complete |
| 2026-08-15 | J2 found on bus with `rotor_to_output_ratio` pre-set to 0.0125 — would have faked an encoder failure |
| 2026-08-15 | J2 encoder verified: 1.866 rev span (671.8°), largest step 0.0071 rev |
| 2026-08-15 | J2 pre-existing offset table saved; k=1 eccentricity 0.285 rad vs 0.116 on fresh runs |
| 2026-08-15 | Three J2 bare calibrations: shifts +0.0003 / −0.0014 rad against sd ≈ 0.011 — magnet bonded |
| 2026-08-15 | `Kv` spread 5.6% resolved as cold-start thermal, not slip; runs 2–3 agree to 0.9% |
| 2026-08-15 | J2 direction correct geared and bare; 2.93 A symmetric both directions |
| 2026-08-15 | **First valid breakaway on this machine** — J2 0.260–0.320 Nm rotor / 20.8–25.6 Nm output, uniform 1.19× |
| 2026-08-15 | Breakaway corroborated independently by `sse × kp` at 20–21 Nm |
| 2026-08-15 | Default 15-point sweep rejected every point; usable gain band is only 2.2× wide |
| 2026-08-15 | `ilimit` below breakaway measured at 3.9× worse resting error; 35/50/70 Nm indistinguishable |
| 2026-08-15 | J2 tuned to 0.68′ resting error, zero overshoot; `kp 25600 / kd 320 / ki 30000 / ilimit 35` |
| 2026-08-15 | J2 rested at +0.0448 output rev — outside `config.py`'s ±0.01875, which would have faulted 39 |
| 2026-08-15 | J2 written to flash; **first joint through the complete §4 sequence** |

---

## Open questions

### Resolved

- ~~**Breakaway torque on the HD-25.**~~ **Closed 2026-08-15, and the question itself was
  malformed.** Every J1 breakaway figure was taken through the uncoupled encoder of
  Finding 9 and is void — the drive was never binding. J2's HD-25 II, measured through a
  verified reference, breaks away at **0.260–0.320 Nm at the rotor, uniform to 1.19×
  across three sites**, which is healthy preload.
  The premise "a healthy unit should break away at a couple of Nm **at the output**" was
  also wrong, and it is what made a healthy drive look broken. Harmonic-drive no-load
  starting torque is specified at the **input**, and 0.03 Nm at the rotor is a figure no
  size-25 drive will meet. State the frame or the number means nothing:
  0.22 Nm at the rotor is unremarkable; the same friction called "18 Nm at the output"
  sounds alarming. The rotor frame is the honest one — the friction is internal to the
  drive and is paid in input torque.

### Open

- **Output-side lost motion has never been measured** (Finding 14) and cannot be, from
  the bus. Needs a dial indicator or external encoder on the flange, bidirectional under
  load. Until then every arcmin figure in this log is a claim about the *rotor*.
- **J1 still has no valid breakaway number.** Its drive is off the motor; steps 7–12 of
  the sequence have never been run through a verified position reference.
- **`config.py`'s J2 limits look wrong.** `position_min/max = ±1.5` *motor* rev is
  **±6.75° of shoulder travel**, which is not a plausible mechanical limit. Either they
  are placeholders or they are already joint units and the comment saying "motor
  revolutions" is wrong.
- ~~**`config.py` unit conflict**~~ **Closed 2026-08-15.** Converted to joint units with
  a startup preflight that refuses to drive a joint whose controller disagrees. See
  Finding 4. What remains is a consequence rather than the conflict: **J1 is still at
  `rotor_to_output_ratio` 1.0** because its drive is off, so it will now fail the
  preflight by name until it is commissioned — which is the intended behaviour, not a
  regression.
- **`homing.py` keeps its own preset table** for standalone runs, and it disagrees with
  `config.py` on J4's `hard_stop_to_center` (0.16 vs 0.22 joint rev). Pre-existing, and
  the file says to keep the two in step; converting units did not reconcile them.
- **J2's `servopos` is a bench window** (±0.25 output rev) chosen for a bare flange with
  unrestricted travel. Must be narrowed before the arm goes on.
- **One unexplained outlier.** A single −0.010 rev step on J2 returned 11.42′ against a
  1.20–2.52′ population, and did not reproduce across three retries or the settling test.
- **J3 gear ratio unverified.** `src/config.py` carries a standing
  "VERIFY against the drive's label" comment.
- **Are J3–J6's magnets bonded?** J1's was not and J2's was. Two motors, two different
  assembly outcomes, so the remaining four are genuinely unknown. Check before each goes
  into a housing, not after.
- **Did the joint physically rotate during the -157 rev event?** The number is
  fictional, but visual confirmation was never obtained.
- **Why the supply tripped the first time.** Attributed at the time to an unrelated
  power-off. Given Finding 5, it was probably the same regenerative trip, one test
  earlier than recognized.
