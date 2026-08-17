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

A caution for anyone reading this as a record: four conclusions in here were later
withdrawn, and they are marked rather than deleted (Finding 6, the two retractions noted
in Finding 9, and the corroboration claim in Finding 17 that Finding 18 demolished).  A
findings log that only contains things that stayed true is a findings log someone has been
editing.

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

## Finding 16 — The second channel was never interrupt-driven, and it said so in latency

`can1` was brought up for the first time on 2026-08-15 to commission J4.  It came up
looking perfect: `state ERROR-ACTIVE`, `berr-counter tx 0 rx 0`, sample points 65.0% /
62.5% exactly as §0 requires.  J4 answered on id 4, mode 0, fault 0, 24.0 V.

The first real workload exposed it.  `tune.py encoder` samples in a 10 ms loop and
returned **289 samples in 30 s — 9.6 Hz**, where J1 on `can0` had managed 6938 in 75 s
(92.5 Hz, i.e. the loop's own ceiling).  That is **~94 ms per query against `can0`'s
0.85 ms p50** — a factor of 110.

The cause was in `dmesg`, not on the bus:

```
irq 186: nobody cared (try booting with the "irqpoll" option)
Disabling IRQ #186
```

`/boot/firmware/config.txt` declared `can1`'s nINT on **GPIO16**.  GPIO16 is not
connected to anything on this HAT.  The MCP2518FD's nINT is **active-low and
level-triggered**, so an unconnected pin sitting at its internal pull-down reads as
*permanently asserted*: the kernel called the handler, `mcp251xfd_irq` found nothing to
service and returned `IRQ_NONE`, and after 100000 such calls the spurious-interrupt
detector shut the line off.  The interrupt counter stopped at exactly **100001**, which is
the tell.  With no interrupt, the driver only makes progress when something else happens
to poke the SPI bus — hence the latency.

Finding the real pin needed no schematic, because `can0` supplies a known-good template.
Configure a pin as input with a **pull-down** and see whether something external still
holds it high:

| GPIO | config | reads | meaning |
|---|---|---|---|
| 25 (`can0` nINT, working) | `ip pd` | **hi** | driven by the chip, deasserted |
| 16 (`can1` nINT, declared) | `ip pd` | **lo** | nothing connected |
| **24** | `ip pd` | **hi** | driven by the chip — this is `can1`'s nINT |
| 12, 13, 14, 15, 17, 22, 23, 26, 27 | `ip pd` | lo | unconnected |

### Why this survived until now

§0 established Mode A by probing — `spi0.1` returns `ENODEV`, so the two controllers are
on separate SPI buses.  That probe was real and its conclusion was right.  The *SPI*
half of `can1`'s overlay line was then correct, and the **interrupt half was written by
analogy and never exercised**, because §0 also (correctly) said not to bring up a channel
with no motors on it.  The two rules interlock: the thing that keeps an empty bus from
breaking `can0` is also the thing that defers ever testing that bus's interrupt.

So `can1` carried an untested assumption for as long as it was correctly left down, and
delivered it the first hour it was used.

### Why the encoder verdict was still trustworthy

The hand-turn test **passed** — 3.1563 rev span, against a 0.5 rev gate, in family with
J2's 1.866 and J3's 3.689.  That verdict stands: a slow instrument that samples a hand
turn 289 times still cannot manufacture 3.16 rev of span out of a magnet that is not
turning.  J1's failure mode was 0.18°, and no amount of latency produces that from a
bonded magnet or hides it on a loose one.

What the latency *did* invalidate is the run's `largest step 0.988 rev`, which at 9.6 Hz
is a sampling artifact rather than a measurement.  On J1–J3 that column meant something
(0.0004 / 0.0071 / 0.0157 rev); here it means the rotor was spun faster than the link
could watch.  **Report the span, discard the step, on any run whose sample count is low.**

### Why calibration was not attempted across it

§0's original lesson was that a marginal link on this machine presents as *latency, not
loss*.  This is the same class of fault arriving through a different door, and the
standing evidence for what it costs is Finding 3: a calibration corrupted by mechanical
stutter produced a plausible offset table, passed `fit_metric`, and consumed most of a
session.  A calibration is a host-driven open-loop sweep that reads position as it goes,
so it is exactly the workload a 110x latency inflation can corrupt quietly.

It would also not have mattered for long.  `CONTROL_RATE_HZ` is 50, a 20 ms budget per
cycle, and 94 ms per query makes J4 **uncommandable at the loop rate** regardless of what
its offset table says.  The fault had to be fixed before the joint was useful, not merely
before it was calibrated.

**Takeaway:** a config written by analogy with a working channel inherits its *structure*,
not its *correctness*.  Mode A separates the two controllers onto different SPI buses
**and** different interrupt lines; the analogy holds for the first and silently fails for
the second.  Check `/proc/interrupts` for a stalled or suspiciously round count on any
channel that has never carried load.

---

## Finding 17 — A magnet fault that passes both tests designed to catch magnet faults

§8 exists because of Finding 9: J1's encoder magnet was not coupled to the rotor, and it
forged four separate alibis before being caught.  The two tests that came out of it are
the hand-turn span and the run-to-run offset-table diff, and **J4 passes both, cleanly**:

| §8 test | J4 | verdict |
|---|---|---|
| encoder hand-turn span | 2.6128 rev over 2771 samples, largest step 0.01759 rev | pass — in family with J2/J3 |
| shift between consecutive calibrations | −0.0022 rad elec, sd 0.0133 → ratio **0.17** | pass — J1's slipping magnet was 15 |

The magnet is rigidly bonded.  It is bonded in **the wrong place**, and neither test can
see that, because both ask only whether the magnet *moves*.

### What the harmonics say

Three consecutive bare calibrations, against the two joints already commissioned:

| table | range, rad | k=1 | k=2 | k=2, deg mech |
|---|---|---|---|---|
| J2 fresh x3 | ~0.40 | 0.112-0.118 | ~0.091 | 0.74° |
| J3 fresh x3 | ~0.16 | 0.039-0.041 | ~0.038 | 0.31° |
| J4 **shipped** | 0.096 | 0.0139 | 0.0266 | 0.22° |
| **J4 fresh x3** | **3.38** | **~0.357** | **~1.38** | **11.3°** |

J4's k=2 is **15x J2's and 37x J3's**, and it reproduces across three runs to four
significant figures (1.3851 / 1.3832 / 1.3734).  Reproducibility is what rules out noise:
this is a stable geometric property of the assembly.

k=1 and k=2 separate the causes.  k=1 is eccentricity — the magnet off the axis of
rotation.  A **k=2** dominant term is the signature of the sensor's two quadrature
channels being unbalanced in gain or off 90° in phase, which is what a magnet that is
**tilted**, or at the wrong **air gap**, presents as.  J4 has both elevated: k=1 is 3x J2
and 9x J3, k=2 is the dominant term outright.

### The shipped table is the control, and it is the strongest evidence here

Normally a shipped table proves nothing about the motor as now mounted — that is §8's
rule, and it held on J2 and J3, whose shipped tables were 4x *worse* than a fresh run.
J4 inverts it, and that inversion is the finding.

**The same hardware measured k=2 = 0.0266 rad at some point in its past, and now measures
1.38.**  A 52x degradation in a geometric property means the geometry changed, and there
is exactly one known change: the magnet was re-bonded shortly before this session.

So the shipped table's role here is not as a candidate to use — it describes a geometry
that no longer exists — but as **proof that this motor is capable of a clean table**,
which converts "the magnet may be mounted badly" from a hypothesis into a comparison.

### ~~Corroborated from an unrelated measurement~~ — WITHDRAWN 2026-08-15

This section originally read that the bare direction check corroborated the misalignment,
because J4 came back **1.35x** asymmetric (+6.39 / −4.75 rev/s at identical current)
against J2's 1.04x and J3's 1.02x, and argued that torque-per-amp differing by direction
is what a large position-dependent commutation error produces.

**That was wrong, and it was wrong in the way this log is about.**  The asymmetry survived
the magnet re-bond that improved the offset table 36x — it read 1.45x *afterwards* — which
falsifies the commutation explanation outright.  It was an artifact of the probe, not a
property of the motor, and J4 never had a torque asymmetry at all.  See Finding 18.

The rest of this finding stands on the harmonics alone, which is where the actual evidence
always was.  What the retraction costs is the claim of independent corroboration: **the
misalignment was established by one measurement, not two.**  Recorded because reaching for
a second confirming measurement and finding one that agreed was exactly the failure mode —
it agreed for an unrelated reason, and agreeing made it persuasive.

### Why it matters more on J4 than it would on J1-J3

`motor.offset` corrects **commutation**, not reported position — moteus linearizes
position through a separate compensation table, which is not in use here.  So encoder
nonlinearity flows through to the position output uncorrected, and the reduction is what
divides it:

| | encoder error | at the joint | budget |
|---|---|---|---|
| J1-J3, 80:1 | 11.3° would be | 0.14° = 8.5′ | 6′ |
| **J4, 5:1** | **11.3°** | **2.25° = 135′** | **30′** |

**4.5x over budget.**  The low-reduction joints are precisely where magnet mounting
quality reaches the output, and J4 is the first one commissioned.  The same defect on J1
would have been marginal; here it is disqualifying.

### Takeaway

§8's tests are necessary and not sufficient.  They were derived from a fault where the
magnet *moved*, so they test for movement — and a rigidly bonded, badly positioned magnet
is invisible to both while being caught immediately by harmonic content that was already
being computed and printed.  **`tune.py caltable` reports the harmonics but gates only on
the slip diff; the acceptance threshold on k>=1 amplitude is missing**, and adding one is
the cheap fix, using the two commissioned joints as the reference population.

The deeper point is the same one as Finding 10 and Finding 16: a test inherits the shape
of the failure that motivated it.  Re-bonding a magnet fixes slip and can introduce
misalignment, and the procedure written to catch the first had nothing to say about the
second.

---

## Finding 18 — The probe measured its own previous probe

J4's bare direction check returned a **1.45x velocity asymmetry** at identical current,
where J2 read 1.04x and J3 1.02x.  It was reproducible across four consecutive runs
(+6.52 to +6.78 against −4.00 to −4.76), which is what made it convincing.

It was offered in Finding 17 as corroboration that J4's encoder magnet was misaligned.
**Then the magnet was re-bonded, the offset table improved 36x — and the asymmetry got
slightly worse, 1.45x.**  A cause that is removed while its effect remains is not the
cause.

### What it actually was

`_open_loop` ends with `set_stop()` and a fixed `asyncio.sleep(0.3)`.  `set_stop`
freewheels, and a **bare** mj5208 has almost nothing to slow it: a 0.10 Nm probe run to
0.5 rev leaves the rotor turning at 10-14 rev/s.  0.3 s does not stop it.  So the second
probe starts against a rotor still moving the *other* way and spends its window reversing
it, and since the probe reports mean velocity over a fixed displacement, that direction
reads slow.

The discriminator is to run both probe orders and log the velocity actually present when
each probe begins — which the tool never did, because it always ran `+` first:

| | settle | + starts at | − starts at | ratio | faster |
|---|---|---|---|---|---|
| as `check` does | 0.3 s | −0.011 rev/s | **+10.147** | 1.58x | + |
| **order reversed** | 0.3 s | −13.215 | −14.082 | 4.55x | **−** |
| long settle | 3.0 s | −0.005 | +0.013 | **1.03x** | + |
| long settle, reversed | 3.0 s | +0.006 | +0.007 | **1.12x** | + |

**The faster direction flips with probe order.**  A plant asymmetry cannot do that.  Give
the rotor 3 s and it disappears into 1.03x, which is J2's and J3's number.

### Why J2 and J3 never showed it

Same code, same probe, same 0.3 s.  They are not bare in the same way — J2 and J3 were
probed with harmonic drives whose breakaway is 0.26-0.32 and 0.02-0.07 Nm at the rotor, so
the rotor stops almost immediately when the drive cuts.  **J4 is the freest rotor
commissioned so far**, and it is the first joint where the settle was too short to matter.
The bug had been latent in every previous run and had never had a rotor free enough to
express it.

### The fix

Wait on the rotor, not on a timer.  `_wait_for_rest` polls velocity until it is under
0.05 rotor rev/s, and raises if it never gets there — which would itself be worth knowing,
since a shaft that will not stop under `set_stop` is either being driven or back-driven by
gravity.  Verified after the change: **1.03x / 1.01x / 1.05x** across three runs.

`_step` in the sweep path keeps its fixed 0.3 s settle.  A closed-loop step ends settled at
its target rather than coasting, so the same failure does not arise there — but it is the
same shape of assumption and is worth revisiting if a sweep ever looks direction-dependent.

**Takeaway:** an instrument that always runs its cases in the same order cannot distinguish
a property of the thing from a property of the sequence.  The asymmetry was reproducible,
which read as evidence it was real — but it reproduced because the *procedure* reproduced.
Randomise or reverse the order before believing a difference between two conditions.

---

## Finding 19 — The instrument had an assumption in it that the machine outgrew

`tune.py` was written during J1's bare-motor bringup and used on J2, J3 and J4, all with
the output flange bare and free to rotate without limit.  Every one of those sessions
records that condition, because it is what makes their friction and accuracy numbers
comparable.  None of them recorded it as a condition on the **tool**, and it was one.

Three stages move the joint and none return it:

| stage | movement at an 80:1 output | same direction? |
|---|---|---|
| `check`, direction gate | ±9° | no — it probes both ways |
| `check`, 3 breakaway sites | up to +9° per site | **yes** |
| `sweep`, 15 points at the default amplitude | **54°** | **yes** |

The sweep number is the clearest.  `_step` commands `start + amplitude` and never comes
back, so N same-signed points drift N × amplitude — arithmetic that was invisible for as
long as drifting was free.

### It was found by reading, not by breaking something

J1 came back with the harmonic drive **and the rest of the arm** on it, travel bounded at
roughly ±10-20° by cable and structure.  The question "what is left before we can test
J1-J3" is what surfaced it: the next command in the sequence would have been `check`, and
`check` walks up to 27° cumulatively.

That is the part worth keeping.  Nothing had failed, no reading was wrong, and the tool had
a clean record across four joints.  What changed was the machine it was pointed at, and the
assumption it had been carrying all along only became load-bearing at that moment.

### A soft limit is the worse case, and it is the one J1-J3 have

J4 and J5 run into hard stops, which hold the joint and produce a stall signature homing is
built on.  J1-J3 run into cable and interference, which do neither.  There is nothing to
stall against, nothing in the telemetry that says the limit was reached, and no way for the
joint to survive arriving there.  **The bound has to be in software because there is no
other candidate.**

### The fix, and why "abort at the limit" was not enough

`--max-excursion` caps every motion path against the pose its stage started in.  But the
first version of that idea — let the probes run and abort when they go too far — is a bad
instrument: an aborted probe has measured nothing, so a joint whose travel is tight would
simply have no direction check and no breakaway number.

So the probes are **re-sized to fit the budget** instead: the direction gate takes half of
it and refuses outright if that leaves less than the displacement that counts as motion
(at which point the honest answer is that the axis needed its direction proven bare), the
breakaway sites alternate either side of the anchor rather than walking one way, and
`sweep` alternates its step sign as `ki` already did.  The abort remains as the backstop it
should have been, not as the mechanism.

### What it costs, stated rather than hidden

A breakaway probed across ±3.5° is not the same measurement as one probed across a
revolution.  §5's whole uniformity argument rests on stiction varying with output angle —
J1 read 16 Nm at one position and would not move under 28 Nm 40° away — and a joint capped
to a few degrees **cannot sample that**.  The sites stay independent in rotor angle, which
is what the cogging-dominated regime needs, so the number is not meaningless; it is just
narrower than it looks.  `check` now prints the span it spread over and records it beside
the spread, because a uniformity figure without the angles it covers invites being read as
the stronger claim.

### The simulator had the same hole

`sim.py` ignored `feedforward_torque` and treated `kp_scale=0, kd_scale=0` as velocity mode
with velocity 0 — so every open-loop probe in `tune.py` read as a joint that would not
move, i.e. as binding.  The one tool that could have rehearsed any of this off the arm was
the one tool that could not run it.  It now models a static friction band, which is what
makes a torque ramp produce a repeatable breakaway rather than moving under any torque at
all.  It still says nothing about gains — the model tracks its target trapezoidally
whatever they are — and the `--sim` help says so, because a simulated sweep that prints a
"best" row is exactly the sort of output that gets believed.

**Takeaway:** an instrument's assumptions are invisible while the thing being measured
still satisfies them.  Four joints of clean history is not evidence that a tool is right
for the fifth — it is evidence about the four.  When what you are pointing an instrument at
changes category (free flange → loaded arm, hard stop → soft limit), re-read the
instrument, not just the reading.

---

## Finding 20 — `d rezero` cannot put zero where you ask on a geared joint

Found 2026-08-15 on J1, staging the frame before tuning. `d rezero 0` was sent and the
controller came back reading **−0.0037537 output rev (−1.35°)**, not 0.

`travel.py` already checks for this and would have aborted the whole travel-and-zero
scheme:

```
rezero did not take — the controller still reads -0.00375 joint rev where it
should read 0
```

`AT_MARK_TOLERANCE` is 0.0005 joint rev (0.18°) and the residual is **7.5× that**.

### It is a grid, not a failure

Requesting a spread of values maps them onto a lattice:

| requested | achieved | residual |
|---|---|---|
| 0.000 | **−0.0037537** | −1.351° |
| 0.000 (repeat) | −0.0037537 | identical, 0.00e+00 apart |
| −0.005 | −0.0037689 | +0.443° |
| 0.005 | **+0.0087280** | +1.342° |
| 0.010 | +0.0087280 | −0.458° |

Two achievable values, **0.0124817 output rev apart — one rotor revolution at 80:1
(0.0125)**. Requests below the midpoint (0.00249) land on the lower one, above it on the
upper. It is nearest-grid-point selection, and it is perfectly repeatable: the same
request twice gave bit-identical answers.

The cause is that the mj5208's encoder is absolute within **one rotor turn** and there is
nothing on the output side. The controller therefore knows the output angle only modulo
1/N of an output revolution, and the firmware will not let you assert otherwise. It is
correct behaviour, and it means **zero can only be placed to ±half a rotor turn = ±2.25°
at an 80:1 joint.**

### The part that saves the scheme

The grid's phase is set by the *physical* rotor angle, so it is a property of the pose,
not of the session. Park on the mark to §9's claimed 0.006° and the rotor is within 0.48°
of where it was last time — far inside one rotor turn — so the same grid point is chosen
and the reported position is identical. The quantization actually **snaps out** the
operator's placement error rather than adding to it.

So zero is still repeatable. What is wrong is only the assumption that it lands on 0.

### What changed — RESOLVED 2026-08-15

The grid is the reference the joint has, so the fix records which point zeroing landed on
rather than demanding one the controller cannot represent:

- `JointTravel.zero_residual` holds it, established at the first zeroing and validated
  against half a rotor turn on load.
- `controller_limits()` is `limits()` shifted by it, and `servopos`, `position_range()` and
  `matches_servopos()` all moved into that frame. Otherwise the firmware window sits up to
  2.25° off the travel it bounds, on a joint whose entire declared travel is ±4.5°.
- **The check got stronger, not weaker — and it has a precise blind spot.** The residual
  tracks sub-turn placement 1:1, so zeroing now verifies the operator parked on the mark to
  0.18°, which the old "did rezero return 0" could not express at all. But a **whole rotor
  turn** of error shifts the pose and the lattice point together, leaving the residual
  identical: nothing on the bus can see it, because the encoder is absolute only within one
  turn — the same fact that creates the lattice. The mark must therefore be unambiguous at
  turn scale and precise beneath it. Writing the test is what surfaced this; the first
  version asserted a whole-turn error would be *caught*, and it is not.
- A record with no residual has never been zeroed, so `matches_servopos` returns False for
  it and the preflight says "run zero" instead of comparing against a frame the controller
  is not standing in.

### The capstan joints are where this bites hardest

The lattice spacing is one rotor turn, so it scales with the reduction: **4.5° at 80:1,
72° at J4's 5:1, 360° direct.** J4 centres itself 0.22 rev (79°) from its hard stop, and an
uncompensated snap of up to 36° would put it nearly half that from centre and call it zero.
`homing.py` now reads both residuals back — compensating the centring target with the one
from the stop, and stamping travel limits in the frame the second rezero produced.

Neither has been measured on a capstan joint. The correction follows from the 80:1
measurement and the mechanism, so **verify it on J4 when the capstan goes on.**

### Zero is not the mechanical centre, and no rezero can make it be

Writing the homing correction surfaced the part that survives it. The lattice's phase is
set by the physical rotor angle, so the reported value at a given pose is fixed modulo one
rotor turn — whichever point you snap to, the mechanical centre sits within half a turn of
reported zero and **nothing can close that gap**: ±2.25° on J1-J3, **±36° on J4-J5**.

What is achievable is that every limit bounds the correct physical arc regardless, because
the window is stamped in the same frame. The simulator asserts precisely that — servopos,
mapped back through the offset, must bound the joint's real travel about its real centre —
and it holds to within the centring tolerance, which is what bounds where the centring move
actually stopped.

The visible consequence on a capstan joint is that **reported travel is asymmetric about
zero while the joint's travel is symmetric about its centre**: ±0.26 rev can come out as
`[-0.36, +0.16]`. Correct, and guaranteed to look like a bug to the next person.

The test that caught this originally asserted the joint "is zeroed at its center", which
had been true for as long as the simulator rezeroed exactly. Rewriting it was not a matter
of loosening a tolerance — the old assertion was testing the *labelling* and the invariant
that matters is the *geometry*.

### Why nothing caught it

`sim.py` implements `d rezero` exactly — `self.offset = self.raw - value` — so the
simulated controller lands on whatever it is asked for. Every travel and zero test passes
against a device with no encoder periodicity, and the assertion that would have failed on
hardware is the one the simulator makes trivially true. Same shape as Finding 19: the
instrument agreed with itself.

**Takeaway:** a simulator that models the *interface* faithfully and the *device physics*
optimistically will validate a scheme the hardware cannot execute. The discrepancies worth
modelling are the ones where the hardware can refuse — quantization, limits, latency —
because those are exactly the ones software is written to ignore.

---

## Finding 21 — The step probe failed at a higher torque than the ramp succeeded at

J1, with the HD-25 II and the whole arm on it, refused three direction probes:

| commanded | at the joint | current | motion |
|---|---|---|---|
| 0.300 Nm rotor | 24 Nm | 10.45 A | +0.000 / −0.002 rotor rev |
| 0.375 | 30 Nm | 13.05 A | +0.001 / −0.005 |
| **0.500** | **40 Nm** | 17.41 A | +0.001 / −0.006 |

`check` called it binding.  Commanded torque divided by current gives **0.0287 Nm/A on
all three**, so the controller was delivering exactly what it was asked for and
commutation was healthy — the fault, if any, was mechanical.

A dwelling ramp to the same torques then broke the joint away at **35 Nm**, in both
directions:

| rotor Nm | joint Nm | deflection, − | deflection, + |
|---|---|---|---|
| 0.250 | 20 | −0.0083° | +0.0022° |
| 0.312 | 25 | −0.0167° | +0.0068° |
| 0.375 | 30 | **−0.4316°** | +0.0292° |
| 0.438 | 35 | −1.489° (stopped) | **+1.446°** (stopped) |

**A step to 40 Nm from rest did not move the joint; a ramp that dwelled its way up moved
it at 35.**  The step failed at a torque 14% higher than the ramp succeeded at.

### Why

Stiction relaxes under sustained, progressively increasing load, and once creep begins it
runs away.  Arriving at the same torque in one jump does not get there — the joint winds
up elastically, the deflection stops rising, and 3 s later the probe reports no motion.
The ramp had ~6 s of accumulated load behind it when it reached the same figure.

### The drive was fine, and the elastic region proves it

Below breakaway the numbers are a clean stiffness curve.  From 10 to 25 Nm the joint
deflects 0.0148°, i.e. **~1000 Nm/deg = 5.8 × 10⁴ Nm/rad**, against a published HD-25
torsional stiffness of order 5.7 × 10⁴ Nm/rad.  That is the drive winding up exactly as a
healthy one should, and it is a much stronger statement than "it eventually moved".

Breakaway itself corroborates: **0.375-0.438 Nm at the rotor against J2's 0.260-0.320 on a
bare flange** — the same drive, 1.4× higher with an arm's bearing load added.  Nothing here
is out of family.

### The gate ordering hid the measurement it exists to protect

`_breakaway` already ramps, in 0.005 Nm steps with a 0.3 s dwell.  It would have found
this on the first run.  It never got the chance, because §4's ordering puts the direction
gate first — deliberately, since a breakaway measured through an inverted loop is
meaningless — and the direction gate stepped.

So the sequencing that exists to keep the breakaway number honest is what prevented the
breakaway from being measured at all.  The gate now ramps too, coarsely (8 steps over 6 s),
then holds at full torque for the sustained-rotation reading §7 requires.  The hold is what
gets averaged; the ramp exists to make the joint move, not to be measured.

### What it cost, and what caught it

Three probes and an escalation from 24 to 40 Nm — 33% over what was then J1's declared
design torque — on the strength of a verdict that said "the transmission is binding" when
the honest reading was "this probe cannot distinguish a low ceiling from an obstruction".
That wording is now fixed too: the direction gate says both possibilities and says to rule
out the cheap one first, which is what the breakaway hunt below it has always said.

**Takeaway:** a threshold test reports the threshold *and the path taken to it*. Two probes
that agree on the destination and differ on the approach are not the same measurement, and
on anything with stiction the approach is the larger term. When a probe says "no", ask
whether it asked the question the same way the successful one would have.

---

## Finding 22 — The safety guard stopped correctly and blamed the wrong thing

A CAN cable carrying power to J1 came loose mid-sweep.  The excursion guard fired:

```
STOPPED: EXCURSION: breakaway probe -1 walked the joint +138.99 deg from where
this stage started, past the 7.00 deg budget. Stopped. This is the guard
working -- the joint has moved further than you said it may, so treat the pose
as unknown and look at the machine before commanding it again.
```

**J1 has about 20° of travel.  It cannot move 139°.**  Reconstructing it:

| | value |
|---|---|
| anchor, in output rev at ratio 0.0125 | −0.0084 |
| position after the controller came back, ratio reverted to 1.0 | +0.377701 |
| difference × 360 | **+139.00°** — against the guard's +138.99 |

The arm never moved.  The controller **rebooted**, and a reboot does two things at once
that the guard cannot see:

- the position reference restarts at an arbitrary value
- every RAM `conf set` reverts to flash, so `rotor_to_output_ratio` went back to **1.0**
  and the reported frame changed from output rev to rotor rev under a guard that was
  still subtracting one from the other

Confirmed afterwards: `kp` back to 4.0 from the staged 25600, `kd` 0.05 from 320,
`servopos` back to ±1.0 from NaN.  Nothing had been flashed all session, so the joint was
returned exactly to its pre-session state — which is §6's rule working as designed rather
than a loss.

### The distinction that matters operationally

**A CAN fault and a power loss are not the same event and do not need the same response.**
Losing the data lines stops the motor on its watchdog and leaves RAM intact — reconnect
and carry on.  Losing power reverts everything staged, so the whole session's setup has to
be re-applied before any reading means anything.  The guard reported the second as if it
were a large uncommanded movement, which is the most alarming and most expensive of the
three readings it could have given.

### The fix

The guard now takes a fingerprint of the live config when it is built — ratio and both
`servopos` bounds — and re-reads it **only when a violation fires**, so the happy path
costs nothing.  A fingerprint that changed means the controller restarted, and it says so
instead of claiming the joint moved.

### The bus recovered on its own, and that is worth recording too

`can0` came back **ERROR-PASSIVE with tx error counter 150**.  No intervention was needed:
`restart-ms 1000` plus ordinary traffic decayed it to 130, then to **ERROR-ACTIVE with tx
0 rx 0**, and 200 consecutive queries returned **p50 0.59 ms / p99 1.07 ms** — better than
§0's 0.85 / 1.36 ms baseline for this channel.  A yanked cable leaves no lasting mark on
this bus; check the counters rather than assuming it does.

**Takeaway:** a guard that trips is making a claim, and the claim can be wrong even when
the stop is right. Failing safe is the easy half. The hard half is that the operator acts
on the *message*, so a guard should establish which of its possible causes actually
occurred before naming one — especially when the alternatives lead to very different
next actions.

---

## Finding 23 — Three ways to command a moteus and measure nothing

Characterising J1's friction with the arm off produced three confident, wrong answers in
a row before it produced a right one.  All three look like a mechanical result.

### 1. A command loop at 10 Hz drops the controller into timeout

`servo.default_timeout_s` is **0.100**.  A diagnostic loop sleeping 0.1 s sits exactly on
that boundary, and the controller keeps falling into **mode 11** — timeout — where it
drives nothing at all:

```
commanding 0.60 Nm rotor = 48 Nm joint
  t=0.5s mode 11 fault 0  |q| 0.00 A  torque 0.00  dpos +1.285 deg
```

Zero current against a 48 Nm command reads exactly like §7's "no torque is reaching the
motor", which sends you looking at commutation.  The fault register is clean, because
nothing is faulted.  **Check the MODE, not just the fault** — 10 is position, 11 is
timeout, and only one of them is driving.  Sample at 100 Hz and the same command draws
21 A.

### 2. A closed-loop torque trace is flat when `ilimit` equals the ceiling

Sweeping J1 through an output revolution under position control gave 44.92, 44.98, 44.95,
44.96, 45.01, 45.02 … Nm across every one of eighteen bins.  Perfect uniformity, and
meaningless: `ilimit` was 45 and `--max-torque` was 45, so the integrator winds to a limit
that **is** the ceiling and the reported torque is the ceiling everywhere by construction.

A trace that is flat at exactly the ceiling is describing the instrument.  Measure friction
the other way round — fixed torque in, **velocity** out — where nothing regulates and
nothing can saturate.

### 3. `velocity=0` open loop self-limits once the joint is free enough to move

`_open_loop` commands `position=NaN, velocity=0, kp_scale=0, kd_scale=0` plus a feedforward
torque.  On J1 with the arm attached that produced sustained rotation — 0.779 rev under
0.50 Nm.  On the same joint with the arm removed it moved 2 degrees, peaked at 21 A, and
collapsed to 1.4 A while still commanding 48 Nm, at a flat 38 °C with no fault and no
derate.

Commanding a non-zero velocity instead moved 62 degrees at a sustained 25 A.

So the probe is trustworthy on a joint that cannot run away and quietly self-limits on one
that can — which is precisely backwards from where you would expect a friction measurement
to be reliable, and it is invisible because the reading it produces (little motion, low
current) is a perfectly plausible mechanical result.

### What they have in common

Each failure produced a number that was *lower* than the truth, in a direction that looks
like the mechanism being fine or being stuck — never like an instrument fault.  The
discriminator in all three was the same: **an implied torque constant.**  Commanded torque
over measured current came out 0.0283 / 0.0285 / 0.0283 Nm/A once the loop ran fast enough,
and any reading that does not reproduce that constant is not measuring the motor.

**Takeaway:** when a measurement disagrees with a previous one, check that the instrument
is still in the regime it was calibrated in. The arm coming off changed the plant from
"cannot move" to "can", and three separate tools that had been correct all session stopped
being correct at that boundary without saying so.

---

## Finding 24 — Direction-asymmetric drag is a commutation measurement

J1 needed more torque turning one way than the other, and the gap grew with speed:

| output speed | + | − | ratio |
|---|---|---|---|
| 2.2°/s | 25.1 Nm | 28.1 Nm | 1.12x |
| 18.0°/s | 54.4 Nm | 67.8 Nm | **1.25x** |

J2, the identical HD-25 II, is symmetric to 1.02-1.05x across the same range.

### Splitting it is what made it diagnosable

Fitting each direction separately:

```
  +   T = 22.9 + 1.806 x (deg/s)
  -   T = 24.8 + 2.464 x (deg/s)
        ^^^^         ^^^^^
     1.08x           1.36x
```

**A symmetric static term with an asymmetric speed term rules out the mechanical
explanations.**  Grease, preload, a pinched flexspline and a rubbing part are all
direction-blind — they do not care which way the output turns, and they show up in the
intercept.  Only something that scales with speed *and* reverses with direction can do
this.

### Confirmed by shifting the offset table in RAM

§7's technique — add a constant to all 64 `motor.offset.N`, RAM only, restore afterwards:

| shift, rad elec | + | − | ratio |
|---|---|---|---|
| −0.20 | 53.5 Nm | 62.4 Nm | **1.17x** |
| 0.00 | 51.7 | 65.6 | 1.27x |
| +0.20 | 49.8 | 74.5 | **1.50x** |

Monotonic, and the two directions move in **opposite** directions as the shift changes —
one improving while the other degrades.  That is commutation, decisively.

### The prediction that said it could not happen, and why it was wrong

Before running it I argued the test would come back null: a constant offset `delta` gives
torque per amp proportional to `cos(delta)`, cosine is even, so it must cost the same in
both directions.  The argument is sound and the premise is not — it assumes the effective
angle is `delta`.  It is `delta ± omega*tau`, because the encoder reading reaches
commutation after a delay, and that term reverses with direction.  Asymmetry is
first-order in it.

I had dismissed a speed-dependent phase term by checking the current loop bandwidth
(~1 kHz against 28 electrical Hz) and stopping there.  The relevant latency was
encoder-to-commutation, which is a different number I never looked up.

**Checking one candidate mechanism and concluding "therefore none" is not a proof.** The
cheap experiment was available the whole time and would have settled it in ten minutes.

### Fixed offset, not a lag — settled by re-running at half speed

The shift that restores symmetry is the discriminator, because the two candidates predict
different things about it:

| | prediction | measured |
|---|---|---|
| encoder LAG (`omega*tau`) | shift halves with speed: −0.30 then −0.15 | — |
| FIXED offset error in the table | shift is the same at any speed | **−0.30 at 18°/s, −0.23 to −0.30 at 9°/s** |

**Speed-independent.**  So the error is a constant offset of about **+0.27 rad electrical
= 2.2° mechanical** at 7 pole pairs, and the encoder lag — which every joint has — is
merely what converts a fixed offset into a *direction-asymmetric* cost.  J2 and J3 do not
show it because their offsets are right, not because they lack the lag.

The symmetric part of the loss is small: `1 - cos(0.27)` is **3.6%**.  What hurts is the
asymmetry it produces, which reached 1.27x.

### `caltable`'s gate cannot see this, by construction

J1 measured **1.08° of harmonic content and passed** the 2.5° gate while carrying a 2.2°
constant offset error.  That is not a gate failure: total RSS over k=1..7 is ripple
**about the mean**, and a constant offset moves the mean.  The two quantities are
orthogonal and the tool measures only one of them.

So a joint can hold a perfectly clean offset *table* that is bolted to the rotor at the
wrong *angle*, and every check in §8 will pass it — the hand-turn span, the run-to-run
slip diff, and the harmonic gate all look at shape, never at absolute phase.  **The only
thing that caught it was driving the joint in both directions and comparing.**

### The correlation, still unexplained

**J1 is the only joint carrying `motor.phase_invert = 1`** — J2, J3 and J4 are all 0 — and
it is the only joint with an offset error.  All three share identical `pll_filter_hz`
(200), `cpr` (16384) and `sources.0.sign` (1), so the invert flag is the only
configuration difference on the machine.  Whether it is a cause or a coincidence is not
established.  §1 records it as "not a fault, just a different winding order"; if a
recalibration returns `phase_invert 1` and the offset error with it, that answer needs
revisiting.

**Takeaway:** friction measured in one direction is not friction. Measure both, fit them
separately, and the split between intercept and slope tells you whether to reach for a
spanner or a calibration.

---

## Finding 25 — Setting the gear ratio moved the joint 288°, and the joint never moved

**Looked like:** J4's position jumping from −0.354 to −4.354 rotor rev the instant
`motor_position.rotor_to_output_ratio` was set to 0.2.  Nobody touched the arm.

**Actually was:** the reduction change re-derives the multi-turn position, and the
reference lands an **integer number of rotor turns** away.  Measured at exactly
**−4.000031 rotor rev**, with the joint clamped in place and reading stable to 1e-5
across five queries.

**Why it matters at 5:1 and did not at 80:1:**

| joint | one rotor turn, at the joint | shift as a fraction of travel |
|---|---|---|
| J1-J3 | 4.5° | ~2% of a 20° travel — looks like noise |
| **J4** | **72°** | **288° against 123° of total travel** |

The `servopos` window had just been computed from a hand survey taken *before* the ratio
change.  Written afterwards it bracketed nothing — the joint sat **248°** outside it, and
every `set_position` would have faulted 39 and delivered zero torque, which §7 records as
costing a full session the first time it was met.  It was caught only because the tool
prints the position after setting the ratio, and the number was absurd.

**The rule:** offsets survive the change and absolute positions do not.  The hand survey
was still usable because what was kept from it was *distance to each stop from the pose
the joint was standing in*, and a difference of two positions in one frame is unaffected.

**Takeaway:** re-read the pose after §4 step 8, always. A limit computed before the ratio
change is a limit for a joint that no longer exists — and on a low-reduction axis the
error is larger than the entire travel, so it cannot be absorbed.

### Addendum 2026-08-16 — a third instance that jumped by ZERO turns, and what it had in common

Re-applying J4's ratio after the power cycle that reverted it (§4 step 12 having never
been run) gave the cleanest possible result:

| | J4, 2026-08-15 | J5, 2026-08-16 | **J4, 2026-08-16 re-apply** |
|---|---|---|---|
| shift | −4.000031 rotor rev | −1.000000 rotor rev | **−0.000107 rotor rev** |
| at the joint | 288° | 72° | **0.01°, i.e. noise** |
| `motor_position.output.offset` going in | non-zero | non-zero | **0.000000** |
| joint rezeroed this power cycle? | yes | yes | **no** |

One observation, so this is a hypothesis and is labelled as one — but it is the obvious
reading of the rule this finding already states, *"offsets survive the change and absolute
positions do not."* With `output.offset` at 0 and no `d rezero` since power-up there is no
multi-turn accumulation to re-derive, so there is nothing to land on the wrong lattice
point. The two joints that jumped had both been rezeroed first.

If it holds, it is a cheap procedural win: **set the ratio on a freshly powered controller,
before anything rezeros it, and the reference does not move at all.** That does not retire
the rule — re-read the pose afterwards regardless, because the cost of being wrong is a
`servopos` window bracketing nothing and it is one query to check. It just means the step
can be made boring on purpose rather than survived each time.

---

## Finding 26 — Every probe assumed the joint would stop itself

**Looked like:** the excursion guard reporting that a breakaway probe had walked J4
**83°** past a 25° budget, and the joint sitting against its hard stop.  The guard is the
thing that exists to prevent that.

**Actually was:** `set_stop` ends the torque, it does not end the motion.  Every probe in
`tune.py` was written against harmonic drives, which stop themselves within a few degrees
because breakaway is 0.26-0.32 Nm at the rotor.  J4 breaks away at **0.025** and coasts.
The guard was never given a chance: `_breakaway` returned immediately after `set_stop`,
so the coast happened *between* probes with nothing sampling it, and the guard's first
look was the next probe's first sample — by which point the travel had already happened.

**It was Finding 18 for the third time.**  `_open_loop` had been given `_wait_for_rest`;
`_breakaway` kept a fixed `sleep(0.25)`, so `start` was captured against a still-moving
joint, the displacement it measured understated the real one, and the torque ramp kept
climbing past the value that had already broken the joint away.  The J4 notes had flagged
`_step` as the remaining instance.  There were two.

**The fix, and the two things it had to get right:**

- *Brake, do not wait.*  A damping torque, computed in Python and commanded as
  feedforward in the same `kp_scale=0/kd_scale=0` mode the probes already use — not
  handed to the firmware as a `kd_scale`, because `kd` is per-joint and spans **6400x**
  between J1 and J4, so one scale factor is a mild damper on one joint and a bang-bang
  oscillator on another.  A gain in rotor Nm per rotor rev/s means the same thing on
  every axis.
- *Do not let the guard interrupt the brake.*  `_Excursion.verify` aborts by calling
  `set_stop`, so checking the budget mid-brake answers a joint travelling too far by
  releasing the only thing slowing it down.  The brake runs to completion and is judged
  afterwards, from a joint that is stationary.

It is best-effort by design: a pure damper cannot stop a gravity-loaded joint — it
settles where damping balances the load — so failing to reach rest falls back to the old
coast-and-wait.  The first version insisted, and the simulator's J1 test caught it before
any hardware did: *"WILL NOT BRAKE: still turning at 0.09 rotor rev/s."*

**Takeaway:** a tool calibrated on stiff hardware encodes that stiffness as an
assumption. "The probe travels about as far as the motion that triggered it" was never
written down anywhere, and it was load-bearing in four places.

---

## Finding 27 — The probe sequence could not have completed at any budget

**Looked like:** `check` aborting on J4 at 25°, then 20°, then 30°, then 45° — each time
a little further into the sequence, which reads like a budget that is merely too small.

**Actually was:** two independent arithmetic faults in where the breakaway sites are
placed, neither of which can show up on a stiff joint.

*The outermost site was aimed at the whole budget.*  Sites land at `0`, `+nudge`,
`−2×nudge`, and `nudge` was set to `budget × SITE_SHARE` with `SITE_SHARE = 0.5`.  So the
third site sat at **exactly the budget**, leaving nothing for the probe travel and the
stop that follows it.  Raising the budget raises the site distance in proportion — the
sequence was unfinishable at every budget, and the failures looked like progress because
the earlier stages fit before the later ones did.

*Each hop was measured from the wrong place.*  `_open_loop` stops after a distance
measured from its own start, so `nudge × site` was added to wherever the previous probe
finished rather than to the stage anchor.  Every probe leaves `PROBE_MOVE` plus its stop
behind, and it accumulates:

| joint | residue per probe, at the joint |
|---|---|
| J1-J3 through 80:1 | 0.2° — invisible |
| **J4 through 5:1** | **3.6°** — compounds until the sites are nowhere near where the code says |

The comment above that loop had described the intended layout correctly for years.  The
code had never implemented it, and on 80:1 the difference was smaller than the noise.

**Also fixed the reporting:** `check` now prints where each site actually landed against
where it aimed (`site 1 at +10.94 deg from the anchor (aimed +7.50)`).  The overshoot had
been real all along and nothing displayed it, which is why it was diagnosed as a budget
problem four times.

**Takeaway:** when a guard fires repeatedly and raising the limit moves the failure
later, the limit is not the problem. A number that is *derived* from the budget cannot be
made to fit inside it by raising the budget.

---

## Finding 28 — The bus protection turned itself off, and it has been off for three joints

**Looked like:** nothing.  This one never presented at all.

**Actually was:** §2 sets `servo.max_velocity 50` to bound regeneration, and it is set
during the **bare-motor** stage while `rotor_to_output_ratio` is still 1.0 — so it means
50 *rotor* rev/s.  §4 step 8 then sets the ratio, and `max_velocity` is in the
controller's own frame, so the same stored 50 silently becomes 50 **output** rev/s:

| joint | ratio | `max_velocity` | what it actually limits |
|---|---|---|---|
| J1 | 0.0125 | 50 | **4000 rotor rev/s** |
| J2 | 0.0125 | 50 | **4000 rotor rev/s** |
| J3 | 0.0125 | 50 | **4000 rotor rev/s** |
| J4, corrected | 0.2 | **10** | 50 rotor rev/s |

Read off the live controllers, all three.

**Confirmed by experiment rather than by reading**, because the first attempt proved
nothing and looked like it had: setting `max_velocity` to 0.05 on J4 and commanding 0.20
gave 0.2029 output rev/s with a clean fault register, which is neither hypothesis.  The
reason is that `max_velocity` is **not a clamp** — it derates available torque linearly,
reaching zero at `max_velocity + servo.max_velocity_derate`, and the derate is **2.0**.
At 0.20 against a limit of 0.05 the joint kept 92.5% of its torque.  Narrowing the derate
to 0.05 makes the test discriminate:

| | predicted cap | measured |
|---|---|---|
| if rotor-referenced | 0.010-0.020 output rev/s | |
| if post-ratio | 0.050-0.100 output rev/s | **0.1378** |

with fault register 96 (`max_velocity` limiting) asserted throughout.  Post-ratio, ~10x
away from the alternative.

That derate band is the sting in the tail: even in the correct frame this is a soft
protection, so §2's `max_velocity 50` never bit hard — it only began removing torque
above 50 and did not reach zero until 52.  The units error made it 80x worse; it was
never the hard ceiling the §2 text implies.

§3 lists the two settings whose units the ratio change moves — `servopos` and the PID
gains — and this is a third that nobody noticed because **it protects against something
that has not happened since.**  §2 itself
explains why: "this trap is masked by a stiff transmission... it only appeared once the
motor was bare."  An HD-25 II cannot be back-driven anywhere near a speed that regenerates,
so the protection being inert costs nothing on J1-J3 — and J4/J5, at a tenth the
friction and a sixteenth the reduction, are where that stops being true.

**Takeaway:** a setting whose units change is a setting that has to be restated, and the
ones that are easiest to miss are the ones guarding against a failure the current
hardware cannot produce. It reads as "no problem here" for exactly as long as it takes to
build the joint that can.

---

## Finding 29 — The fault register reported a limit, and the reader called it a fault

**Looked like:** `RuntimeError: fault 102` while seeking J4's positive hard stop, aborting
a measurement mid-run.

**Actually was:** an instrument bug, mine, written this session.  moteus reports
*output-limit reasons* in the fault register — 96 is `servo.max_velocity`, 102 appears
while torque is being limited against a stop — and the controller never left mode 0.  The
ad-hoc seek checked `if values[FAULT]:` and treated an informational code as fatal.

The irony is that `tune.py` already knew, in a docstring on `_guard`:

> *Fatality is decided by MODE, not by the fault register being non-zero... Treating a
> limit code as a fault aborts a perfectly good probe; treating a real fault as a limit
> drives into it.*

Written after an earlier joint hit the same thing, and then not used, because the seek
was a throwaway script rather than a stage in the tool that owned the lesson.  Re-running
it through `tune._guard` completed both directions with 102 present throughout.

**Takeaway:** the value of a hard-won convention is zero in the script that does not
import it. When a session writes a one-off to drive hardware, the guard is the part to
reuse, not the part to re-derive.

---

## Finding 30 — Homing stamps limits it did not measure

**Looked like:** a clean homing run.  J4 sought its stop, compensated the rezero snap,
centred, and wrote `servopos`.  Zero landed **0.96°** from the true mechanical midpoint,
which is the mechanism working well.

**Actually was:** the travel window it wrote is offset from the travel it found.  Seeking
both stops again immediately afterwards:

| | stop found | `servopos` stamped | |
|---|---|---|---|
| positive | +0.1741 | +0.1825 | **3.02° past the stop** |
| negative | −0.1688 | −0.1593 | 3.44° short of it |

The window is written as `±hard_stop_to_center` about `center_residual` — where the
**centring move happened to stop** — so `centering_tolerance` becomes limit-placement
error one for one.  At 0.01 rev that is 3.6°, and it lands asymmetrically: one side loses
real travel, and the other side lets the firmware command the joint **into its own hard
stop**, which is the limit's entire job to prevent.

The seek measures the stop directly and the centre is derived from it by a position move
with a tolerance on it, so the derived quantity was being used as the reference.  Stamping
from the stop instead — `min = stop`, `max = stop + travel` — removes the centring
tolerance from the answer entirely.

**Why it stayed hidden on J1-J3:** they do not home.  §9 exists because they have no hard
stop to home *to*, so this code had never run against a joint whose limits could be
checked against a physical feature.

**Takeaway:** homing produced a good zero and bad limits in the same run, and the good
part is what everyone checks. Verify the output of a calibration against the thing it
measured, not against its own internal consistency.

---

## Finding 31 — A loose phase lead reads as an encoder fault, and the resistance says otherwise

**Looked like:** the encoder.  J5's controller board was re-seated to improve its air gap,
and calibration stopped working:

```
Error(s) calibrating: ['encoder not an integral multiple of phase, 0.164 > 0.1',
                       'excessive error in curve fit |1.313| > 0.8']
```

Both messages name the encoder, and §8 quotes mjbots citing *"encoder not an integral
multiple of phase"* as a way an unbonded magnet fails loudly.  The board carrying the
sensor had just been moved.  Everything pointed one way.

**Actually was:** a motor phase lead that had not gone back on properly when the board came
off.  Nothing to do with the encoder at all.

**What separated them**, and it is a number that costs nothing because every calibration
measures it before the stage that fails:

| | `motor.resistance_ohm` |
|---|---|
| three runs before the board was touched | 0.05149 / 0.05041 / 0.05154 |
| **two runs with the lead loose** | **0.05470 / 0.05432** |
| three runs after re-seating the lead | 0.05100 / 0.05156 / 0.05161 |

The six healthy runs sit at **51.27 ± 0.43 mΩ**.  The two faulted ones are **+3.4 and
+3.1 mΩ, seven to eight standard deviations out**, and they agree with each other.  Three
milliohms of new series resistance appearing exactly when a connector was disturbed is a
connector, and putting it back put the resistance back.

**The second discriminator is reproducibility, and it points the same way:**

| attempt | "not an integral multiple of phase" | curve fit error |
|---|---|---|
| 1 | 0.1644 | 1.313 |
| 2 | **0.2762** | **2.827** |

A **fixed geometric fault reproduces.**  J4's misaligned magnet returned 11.71° three
times to four significant figures; J5's own air-gap error returned 2.647-2.673° across
three runs.  A number that doubles between consecutive runs is not a geometry — it is
something making and breaking.  The calibration sweep pushes current through the phases to
walk the rotor and reads where the rotor went; if one phase's contact varies, the rotor
does not go where the sweep assumes, and the fit fails by a different amount each time.

**Why the error message cannot be trusted here.**  The encoder-to-phase check compares two
things and can only name one of them.  It is the same structural problem as §4's leftover
gear ratio making `tune.py encoder` report `ENCODER NOT TRACKING` on a healthy motor: a
comparison that fails tells you the two sides disagree, not which side moved.  The
resistance is an *independent* measurement of the phase side, which is why it settles it.

**What the sensor telemetry contributed: nothing, and that is worth knowing.**  `aux1`
reported `spi active=True, checksum_errors=0` and `motor_position` source 0 was live with
no error throughout.  A degraded air gap still returns a well-formed angle — the sensor
does not know it is wrong — so a clean sensor readout is not evidence against a sensor
fault, and it was not what cleared the encoder here.

**Every failed attempt leaves the controller unusable.**  After three failures J5 sat at
`motor.poles = 2` (from 14) with all 64 `motor.offset.N` zeroed.  Energizing that is §7's
"current in, heat out" case on a motor the firmware thinks has one seventh of its poles.
`--calibrate` writes flash as it goes, so a failed calibration is a *destructive* one:
budget for the joint being undrivable until a calibration succeeds, and do not restore a
stale table to make it look healthy in the meantime.

**Takeaway:** when a calibration fails, read `motor.resistance_ohm` against that motor's
own history before believing the error string.  Two runs establish the scatter; three
milliohms is well outside it.  **And run a failing calibration twice** — whether the
failure reproduces is a free diagnostic that separates geometry from intermittency, and
it costs one minute.

---

## Finding 32 — The resistance diagnostic needs a temperature nothing on this machine measures

**Status: OPEN.**  Recorded because the confound is settled even though the fault is not.

**Looked like:** Finding 31 landing a second time.  J6's bare calibrations returned
`motor.resistance_ohm` of **47.46 → 51.00 → 57.40 mΩ**, a monotonic climb on the joint
immediately after the one that lost a phase lead.  Finding 31's rule says to read
resistance against that motor's own history, and the history was rising.

**The trap:** the first step looked exactly like the fault *and* exactly like nothing.
J5's loose lead moved resistance **+6.7%**.  J6's first step was **+7.5%** — and it was
measured on a motor that had just spent a calibration spinning, where copper's
0.393%/°C tempco turns a 19 °C winding rise into precisely that number.  **Self-heating
imitates a failing connection at a larger amplitude than the fault itself**, so a single
pair of readings cannot distinguish them.

The mid-session call was that the spread was thermal.  Stated as a prediction — a cooled
re-run should return to ~48 mΩ — it was **falsified**: run 3 read 57.40.

**What separated them was ordering, not magnitude.**  Run 3 was measured on a board **4 °C
cooler** than run 2 and read **12.6% higher**.  Temperature cannot produce a value that
rises while the motor cools, and no correction was needed to see it — only two
measurements taken deliberately at different points on a cooling curve.

**The second discriminator is the channel that stayed still.**  Across four calibrations
spanning a phase-lead re-seat and a screw removed from the rotor:

| | run 1 | run 2 | run 3 | run 4 |
|---|---|---|---|---|
| resistance | 47.46 mΩ | 51.00 | 57.40 | **62.63** |
| offset-table total RSS | — | 0.602° | 0.597° | 0.576° |
| run-to-run shift | — | +0.0004 rad | −0.0260 | −0.0094 |

The geometry reproduces to ~4% while the resistance moves 32%.  A fault that moves one
channel and not the other is *in* that channel — magnet, air gap, sensor and mechanics are
all excluded without touching any of them.

**Why the instrument cannot close this.**  `servo.enable_motor_temperature` is 0 on every
joint here and `servo.motor_fault_temperature` is `nan`: **no winding thermistor is fitted
anywhere on this machine.**  The only thermometer is on the controller board — a lagging
proxy on a different component, and §9 already states that a high reading is evidence
while a low one is not reassurance.  So the quantity that confounds Finding 31's
diagnostic is one this machine structurally cannot observe, which puts this in Finding
14's family rather than merely being an unlucky measurement.

**Still open:** two real faults were found and fixed on J6 — a loose phase lead (the
current asymmetry in its direction probe collapsed 1.12x → 1.02x when it was re-seated)
and a screw fouling the rotor — and **neither reversed the trend.**  Run 4, after both
repairs, read 62.63 mΩ against a ~49 mΩ prediction.  The next measurement is deliberately
*not* from the controller: three phase-to-phase readings at the motor with a multimeter,
read as ratios against each other rather than as absolute values.

**Takeaway:** Finding 31's rule stands but is incomplete as written.  **Compare resistance
cold-to-cold, or compare nothing.**  Two runs establish scatter only if they were taken at
the same temperature, and back-to-back calibrations never are — the second one is warm by
construction, which is the very thing §4 step 4 asks for.  Where a cooling curve is
available, walk it deliberately: a reading that rises as the motor cools has ruled
temperature out on ordering alone, and needs no thermometer to do it.

---

## Finding 33 — A one-sided position hold measures neither gravity nor friction

**Looked like:** J5's gravity moment. The joint was commanded to hold a pose, the loop
settled, and the steady-state torque read **+0.0262 Nm at the joint** — corroborated to 3%
by `err x kp` (−0.0253 Nm), which is the independent cross-check §4b uses everywhere else.
Two agreeing routes to one number is normally the end of the argument.

**Actually was:** neither quantity. The loop comes to rest **inside the friction
deadband**, so what it holds is the *residual* after static friction has taken its share —
a number with no fixed relationship to either term. The two routes agreed because they
are the same measurement twice, not two measurements.

**What separates them** is the approach direction, because **friction flips sign with it
and gravity does not.** Command one target from below, then from above:

```
from BELOW  +0.0137 Nm        from ABOVE  -0.0297 Nm
gravity  = (below + above) / 2 = -0.0080 Nm
friction = |below - above| / 2 =  0.0217 Nm
```

**Why it bit here:** J5's gravity is *smaller than its own friction* (0.008 against 0.022),
so the deadband swallows it whole. The commissioning plan had been written around
**2.2 Nm**, inherited from J4's `design_torque` — 275x the real figure — and the one-sided
hold would have "confirmed" 0.026, which is wrong by a factor of 3 and wrong in a
direction that looks plausible.

**Takeaway:** on any joint where friction is comparable to or larger than the load, a
single hold measures the deadband residual. **Bracket the target from both sides and take
the mean.** It costs one extra move, it yields friction for free as the half-difference,
and it is the only version of this measurement that has a defined meaning. The corollary
matters more than the technique: **a `design_torque` is not a gravity moment**, and
carrying one across from a sibling joint imports an assumption about mass and geometry
that nothing checks.

---

## Finding 34 — The file said J5 stops against a hard stop, and it does not

**Looked like:** §4c's categorisation — "J4 and J5 stop against hard stops, which hold a
joint that drives into them and which homing uses as its reference", against J1-J3 which
"have no stop". Two clean categories, and J5 in the safe one.

**Actually was:** **J5's travel is bounded by its cables.** Established by the operator at
the machine, who also distinguishes it from J1-J3's cable wrap — but it is not a machined
stop, and it cannot be driven into and used as a reference.

**What the error was about to authorise:** `homing.py --id 5 --measure` seeks the stop
under power until a sustained stall confirms contact, and **`config.py:322` and
`homing.py:124` both carry `homing_max_torque` 3.0 Nm for J5** — 2.5x the 1.2 Nm that was
measured and validated on J4's Dyneema, aimed at cables, and never measured for this
joint. It is the placeholder J4's own 3.0 was replaced from after measurement.

**What replaced it:** J5 reached §4 step 12 without seeking a stop at all — hand-parked at
mechanical centre, `servopos` stamped around the parked pose, everything referred to that.
The cost is that the reference is not persistent: it lives in RAM, a power cycle loses it,
and §9 requires `servopos` to go to flash as NaN anyway.

**Takeaway:** the categorisation in §4c was **inferred from the reduction** — both capstan
wrists were assumed to be built alike because J4 was. One joint was checked and two were
described. A joint's bound is a mechanical fact about *that* joint, and the cost of
assuming it is a powered seek into whatever is actually there. **Ask what stops each axis
before running anything that goes looking for the answer.**

---

## Finding 35 — `conf get` returned a previous key's value, and every answer parsed

**Looked like:** a clean config readback on J5. Fourteen keys, fourteen plausible floats,
no error, no timeout.

**Actually was:** every reply lagged **three keys behind** the request. `rotor_to_output_ratio`
reported `0`, `servopos.position_min` reported `300.526459`, `max_voltage` reported
`1.000000`. The values were real — they were `phase_invert`, `Kv` and the ratio
respectively, arriving three requests late. Decoding the shift and re-aligning it
reproduced the documented flash state exactly, which is how the lag was identified at all.

**Why it is dangerous rather than merely broken:** every value is a well-formed float, so
nothing raises. A `float()` guard does not catch it. The failure mode is a **plausible
wrong number**, and on this machine the readback is what several decisions rest on —
`tune.py:866` reads `rotor_to_output_ratio` to build the unit frame every probe torque is
scaled through, and `tune.py:1208` reads the 64-entry offset table one index at a time,
where a three-deep lag would rotate the whole table before the harmonic analysis sees it.

**Not root-caused, and this is stated rather than smoothed over.** The lag survived
`Stream.flush_read()` and was identical with and without a trailing newline on the command
(`Stream.write_message` appends its own — `moteus.py:1412` — so `tune.py:523`'s
`f"conf get {key}\n"` does send a doubled one, but removing it changed nothing). **`tune.py`'s
own readback was correct** in the `check` run of the same session, verified against an
independent dump. So this is a trap that was met, not a defect that was located.

**The workaround, and it is a general one:** `moteus_tool --dump-config` emits `key value`
pairs, so the response labels itself and a lag is structurally impossible. **Prefer a
self-labelling readback to a positional one** wherever the answer is going to be trusted.

**Takeaway:** `conf get` returns a bare value with no `OK` — §6 already records that it
therefore cannot use the normal command wait. The consequence not recorded until now is
that **nothing ties a reply to its request**, so the protocol cannot detect its own
desync and neither can the caller. `conf set` is immune because it answers `OK` and
`read_until_OK` resynchronises on it.

---

## Finding 36 — The guard checks that a limit was declared, not that it means anything

**Looked like:** three fully-declared wrist joints. `config.py` gives J4, J5 and J6 an
explicit `velocity_limit`, `accel_limit` and `slew_rate` each, and `tests.py`'s
`test_joint_config` asserts every joint declares all three rather than inheriting
`DEFAULT_*`. That assertion exists for a good reason — §3 records that four of six joints
used to inherit a joint-unit default, and "4.0 rev/s is a sane bare-motor speed and a
violent 80:1 joint speed." It passes.

**Actually was:** on the three joints where nobody had measured anything, the declared
numbers were **8x to unbounded** above the fastest the joint had ever been driven.

| | declared `velocity_limit` | fastest ever validated | ratio |
|---|---|---|---|
| J4 · Yaw | 0.8 rev/s = **288°/s** | 0.1 rev/s — `homing_velocity`, and the ±5° steps that demonstrated step 11 | **8x** |
| J5 · Pitch | 0.8 rev/s = **288°/s** | 0.1 rev/s — §4c says so in as many words, and the ±10° moves that demonstrated step 12 | **8x** |
| J6 · Roll | 4.0 rev/s = **1440°/s** | *nothing* — its sweep was skipped deliberately, so `kp` 4 / `kd` 0.05 are the STOCK gains | **∞** |

The three harmonic-drive joints are the control, and they are the opposite case. J1's
0.025 rev/s is not a feel — it is derived from the measured drag curve `T = 30 + 0.9 ×
(deg/s)` against a 60 Nm design torque, and §4b walks through why 0.1 rev/s put drag
*above* the whole budget. J2's and J3's have the same kind of argument behind them.

**So provenance, not presence, is what separates a meaningful limit from a decorative
one — and nothing in the codebase could see the difference.** `test_joint_config` checks
the key is there. `control.py` passes it to `set_position` as `velocity_limit`. Both
behave identically whether the number came from a drag curve or from a first guess that
was never revisited, which is the same shape as Finding 28: a protection that looks set,
reads plausibly, and is not connected to the thing it is named after.

### What made it visible was a load change, not a review

J4's own section says the sweep was skipped because "J5 and J6 are not fitted, so the
inertia is a fraction of what this joint carries in service." That was true on
2026-08-15. The wrist was bolted on before 2026-08-16, and the sentence quietly inverted:
the joint whose gains describe a bare capstan is now the one carrying the most inertia on
the arm, and it had the least conservative speed limit of the three.

Nothing in the software would have objected. `demo.py` sizes its move against
`velocity_limit`, so it happily planned J4 at 97°/s and J5 at 111°/s — both comfortably
inside limits that meant nothing, on joints whose position loops had been closed at 36°/s
and 36°/s respectively.

### The fix, and what it costs

All three cut to what has actually been driven, plus a margin: J4 and J5 to 0.2 rev/s
(72°/s, 2x the validated speed), J6 to 1.0 rev/s. **It costs almost nothing visually**,
which is the part worth recording — J4's demo excursion went 76.1° → 72.1° and J6's 313°
→ 235°, because those joints were *excursion*-capped rather than speed-capped all along.
The 8x was never buying motion. It was only ever available to be reached by an error.

**Takeaway:** an explicitly-declared limit that nobody measured is not better than an
inherited default, it is worse — it passes the guard that exists to catch inherited
defaults, and it looks reviewed. When a joint's number has no measurement behind it, say
so where the number is, and prefer the fastest speed the joint has actually been driven
at over the fastest somebody imagined it might go.

### Addendum 2026-08-16 — the same shape again, in `design_torque`

Raising J1 and J2 from 60 to 100 Nm (the operator having found 60 insufficient to jog
either joint) turned up the torque version of exactly this. `joint_torque_limit()` clamps
`design_torque` against **`MOTOR_PEAK_TORQUE * gear_ratio`** = 136 Nm at 80:1 — a check
that is real, is tested, and **can never fire at any value this machine uses.** The limit
that actually binds is `servo.max_current_A`, which `config.py` could not see:

| | cap | delivers | declared |
|---|---|---|---|
| J1, before | 35 A | **79.5 Nm** | 60 Nm — generous by luck |
| J1, had nobody checked | 35 A | **79.5 Nm** | **100 Nm — a fifth of it swallowed in silence** |
| J1 / J2, now | 45 A | 102.2 Nm | 100 Nm |

So the guard was in the wrong place: it defended against a number the motor cannot make,
while the number the *controller* would not make went unexamined. `current_cap_shortfall()`
now checks the binding one at startup, as a note rather than a refusal, on the same
argument `travel_disagreement()` uses — a joint quietly weaker than declared is not a
hazard, it is a lie, and the fix is to make it audible.

**Two second-order lessons, both cheap:**

*A cap that is too high is not safe by default.* J2 sat at the stock 100 A, which is not a
torque limit at all here (227 Nm, past the motor's own 136) and permits **511 W** of
winding dissipation. Bringing it *down* to 45 A gave it a real torque ceiling and removed
a thermal hazard in the same edit. Unmeasured is the category, not high or low.

*The advice a check prints must satisfy the check.* The first version of the message said
"raise the cap to >= 44 A", from rounding 44.014 — and 44 A delivers 99.97 Nm against a
100 Nm budget, so following the instruction exactly reproduces the warning. That is
Finding 38 recurring within hours of being written, caught this time by its own unit test
rather than on the machine, because the test asserts the printed number clears the check.
**Round advice in the direction that makes it true.**

---

## Finding 37 — The two files did not disagree, because only one of them was ever read

**Looked like:** the third instance of a pattern this log already has two entries for.
`config.py` and `homing.py` both describe J4, and keeping them in step is a standing
instruction — the J4 preset's own comment says so, having been written after the pair
disagreed 0.16 against 0.22 on `hard_stop_to_center`.

**Actually was:** a strictly worse version of that, and the reason it survived being
looked for is that **there was nothing to notice**. The homing sequence has two halves —
seek the stop, then centre off it — and `JOINT_DEFS` described only the first:

| | `homing.py` J4 preset | `config.py` J4 entry | what `control.py` used |
|---|---|---|---|
| `homing_velocity` | −0.1 | −0.1 | −0.1 ✓ |
| `homing_max_torque` | 1.2 | 1.2 | 1.2 ✓ |
| `stall_torque_threshold` | 0.8 | 0.8 | 0.8 ✓ |
| **`centering_velocity_limit`** | **0.2** | *absent* | **2.0** — the dataclass default |
| `centering_accel_limit` | 0.5 | *absent* | 4.0 |
| `centering_tolerance` | 0.01 | *absent* | 0.02 |

`control.py`'s `_build_homing_config` reads `JOINT_DEFS` and nothing else — it has never
imported `HOMING_PRESETS` — and it passed no centring parameter at all, so every one fell
through to `JointHomingConfig`'s own defaults. **2.0 joint rev/s is 720°/s, on an axis
with 123° of total travel, immediately after a seek has parked it against a hard stop.**

The preset sitting beside it in the other file argues precisely this point in prose:
*"The dataclass defaults for centring are bench values for a joint that can spin: 2.0
joint rev/s is 720 deg/s, which is no speed to approach a hard stop at on a 123 deg axis.
These are what J4 was homed with."* Correct, written down, and in the file `control.py`
does not consult. Every hand-homing run — which is all of them, J4 having been staged —
went through `--joint J4` and picked up the right numbers.

### Why the earlier two were found and this was not

A disagreement is a comparison waiting to happen. 0.16-vs-0.22 was visible to anyone
opening both files, and J6's ±0.875-vs-±3.0 was visible enough to have been written up as
an open item before it was resolved. **A silent default is not a disagreement.** There is
no second value to compare the first against — the second file simply does not mention
the key, and `dict.get`-shaped code treats "not mentioned" and "deliberately this" as the
same thing. Nothing in the codebase could have printed a warning, because from inside, the
configuration was complete.

### It was armed by the promotion, not by the defect

The defect predates this session by a day. It could not fire while J4 was in
`STAGED_JOINT_DEFS`, because the app refuses to command a staged joint and therefore never
homed it — the only path that reached `_build_homing_config` was the one that never ran.
Moving the entry into `JOINT_DEFS` is what connected the two. **A latent defect in the
half of a code path that a joint's staging bypasses is a defect the staging is hiding,
not one it is preventing**, and promoting an axis is exactly when to go looking for it.

### The fix, in two parts

`_build_homing_config` now forwards all four centring parameters, defaulted **against a
freshly-constructed `JointHomingConfig`** rather than against literals repeated in
`control.py` — so a joint that declares nothing keeps precisely the old behaviour and the
two files cannot silently drift again. J4 declares all four, matching its preset.

`test_joint_config` now asserts that any joint with `needs_homing` declares all four
explicitly, which is the same shape of guard §3 already has for `velocity_limit` and
friends, aimed at the same failure: **absence is what goes wrong, so absence is what to
test for.** It also checks the two orderings that have physical content — centring must
not approach faster than the joint's own `velocity_limit`, nor pull harder than the torque
the seek drove into the stop with.

**Takeaway:** when two files describe one device, the dangerous case is not the key they
disagree on. It is the key only one of them has.

---

## Finding 38 — The tool printed a block that could not satisfy the tool's own check

**Looked like:** J2's survey and `config.py` disagreeing, which is what
`travel_disagreement()` exists to say out loud. §9's argument for it is that `cal/` is
gitignored, so `config.py` is the only place a measurement is ever reviewed, and drift
between the two must be **audible**.

**Actually was:** they agreed to every digit anybody can see. The message said so and
nobody read it closely enough to notice:

```
J2 · Shoulder: driving the surveyed travel [-0.06980, +0.11811] joint rev,
but config.py still declares [-0.06980, +0.11811].
```

`travel.py`'s `_config_block` printed the block to paste at **5 decimal places**.
`config.travel_disagreement()` compared at a tolerance of **1e-6**. Rounding to 5 dp costs
up to 5e-6. So for any surveyed value not already exact at 5 dp — J2's is
−0.069798583984375, which prints as −0.06980 — **pasting the tool's own output leaves the
two 1.4e-6 apart and the warning fires forever.**

The instruction the file gives ("Paste the block from `travel.py --id N show`") could not
be complied with. Following it exactly produced the same message it was supposed to clear.

### Why it is worth a finding rather than a one-line fix

Because of what an uncloseable warning does to the ones next to it. This line printed on
**every startup**, immediately above the two preflights that refuse to drive the arm, and
its content was "a number you cannot change is not equal to itself." The only sustainable
response for an operator is to stop reading that part of the startup output — at which
point §9's audibility argument is not merely unfulfilled, it is inverted, because the
mechanism that was supposed to make drift noticeable is now training people not to look.

**A check that cannot pass is worse than no check, and it damages its neighbours.**

### Why the test suite did not catch it

`test_travel_roundtrip_and_override` did assert "a joint whose declaration agrees needs no
warning" — using `entry.limits()` **exactly**:

```python
agreeing["position_min"], agreeing["position_max"] = entry.limits()
assert travel_disagreement(agreeing) is None
```

That is a comparison of a float with itself, which no tolerance can fail. It tested the
function and not the **workflow**, and the workflow is where the rounding happens: a human
does not transcribe 15 significant figures, they paste what was printed. The test now
rounds to the printed precision first, asserts the round-trip clears, and separately
asserts that a difference of one printed place still *does* warn.

### The fix

Precision and tolerance were two expressions of one decision held in two files, so they
are now one declaration — `DECLARED_TRAVEL_DECIMALS` in `config.py`, with the tolerance
derived as half a unit in the last printed place, and `travel.py` formatting from the same
constant. Two numbers that agree to every digit a reader can see are in step; anything
that would print differently is not.

**Takeaway:** when a tool emits text for a human to paste somewhere a checker will read it,
the emitter's precision and the checker's tolerance are the same decision. Test the
round-trip, not the function — and be suspicious of any assertion whose two sides come
from the same expression.

---

## Finding 39 — The joint lost 19° of travel, and hard stops do not move — OPEN

**Looked like:** routine diligence. `hard_stop_to_center` is a function of the torque that
finds the stop (the cords are compliant, so the motor pushes further into a stop than a
hand does), and the standing instruction is to re-measure after any re-tension. The wrist
being bolted on is not a re-tension, but it changes what decelerates into the stop, so the
0.1715 measured with the output **bare** was re-taken **loaded**.

**Actually was:** the number moved 9.5°, because the joint's whole travel moved 19°.

| | 2026-08-15, output bare | **2026-08-16, wrist fitted** |
|---|---|---|
| travel | 123.47° | **104.48°** |
| repeatability | 0.40°, two runs | **0.60°, four runs** |
| `hard_stop_to_center` | 0.1715 | **0.14512** |
| seek torque | 1.2 Nm at the joint | 1.2 Nm at the joint |
| stall threshold / speed | 0.8 Nm / 0.1 rev/s | 0.8 Nm / 0.1 rev/s |
| board temperature | — | 26–30 °C, no derating |

**The method was held identical on purpose**, which is what makes this a fact about the
machine rather than about the measurement. Same torque, same thresholds, same speed, and
both stops read in **one frame with no `d rezero` between them**, so the span is a
difference of two positions and the 72° lattice snap (Findings 20 and 25) cancels exactly.
Four runs, and run 2's high outlier was recovered from by runs 3 and 4 — so this is
scatter about a stable value, not something progressively yielding.

**Two machined hard stops cannot get 19° closer together.** So one of the premises is
wrong, and the candidates are not equally comfortable:

- **The limiting feature is no longer J4's stop.** The wrist reaches structure before the
  yaw axis reaches its own stop. If so, homing has been pressing the *wrist assembly*
  into something at 1.2 Nm, and the part taking that load is not the part designed to.
- **The capstan was disturbed when the wrist was fitted.** Tensioning is known to move
  this number — it went 135.68° → 123.47° on a job that touched no stop and no encoder —
  so the mechanism exists. But 19° at the joint is **95° at the rotor** through the 5:1,
  which is a great deal of cord to account for.

### The discriminator — RUN 2026-08-16, and it answers cleanly

**Re-seek both stops with J5 and J6 parked somewhere different.** A machined stop is a
fixed feature of J4 and cannot care what J5 is doing; structure the wrist reaches depends
on how far the wrist projects, which is exactly what J5's pitch sets. So if a stop moves
with wrist pose, the thing being hit is the wrist.

J5 was parked and then **released** for each condition rather than held — its friction
exceeds its gravity moment ~3× so it holds itself, measured 2026-08-16 and confirmed here
by 0.01–0.05° of drift after release. That kept J4's seek alone on the bus, so nothing
about command interleaving could affect the timing the stall detector runs on.

| condition | − stop | + stop | span |
|---|---|---|---|
| baseline, 4 runs | −0.12913 | +0.16111 | 104.49° |
| J5 centre | −0.12890 | +0.16062 | 104.23° |
| J5 −25° | −0.12966 | +0.16078 | 104.56° |
| J5 +25° | −0.12829 | +0.16070 | 104.04° |
| J6 +78.5° | −0.12848 | +0.16066 | 104.09° |
| **total variation** | **0.49°** | **0.18°** | **0.52°** |
| *method's own scatter* | *0.15°* | *0.65°* | *0.60°* |

**Across 50° of J5 pitch and 78.5° of J6 roll, J4's stops do not move.** The variation
between conditions is the same size as the repeat scatter within a single condition, and
the positive stop — the compliant one, where a fouling wrist would show most — is the
steadier of the two at 0.18°. The wrist-interference hypothesis predicted a shift
comparable to the 19° being explained; it produced a fortieth of it.

**So the limiting feature is fixed relative to J4**, and the wrist reaching structure is
ruled out.

### What that leaves, and the bus cannot separate the two

The stops are real, so the 19° is upstream of them — and here the diagnosis runs into
Finding 14's wall. `POSITION` is rotor turns × `rotor_to_output_ratio`, so a span reported
in output rev conflates two entirely different faults:

| | what changed | consequence |
|---|---|---|
| **the travel really shrank** | something fixed w.r.t. J4 now limits the swing 19° early — cords bedded in, or cabling added with the wrist that binds at a fixed J4 angle | limits only. The numbers now in `config.py` are correct and this is closed |
| **the effective ratio changed** | 123.47 / 104.48 = 1.1818, so the capstan would be running at **5.909:1**, not 5.0 | **every** J4 position, velocity and torque command is 18% wrong — §3's trap, and the gains are off by 1.40× on top |

The second is much less likely mechanically — capstan ratio is set by radii, and cord
diameter effects move it a per-cent or two, not 18% — but "unlikely" is not "excluded", and
the difference between "a limit is wrong" and "every command is wrong" is too large to
leave to plausibility.

**One external angle reading settles it, and nothing on the bus can.** Put a protractor or
an inclinometer on the joint and swing it stop to stop. ~104° and the travel genuinely
shrank; ~123° and the ratio has moved and `gear_ratio` is wrong. This is the same argument
Finding 14 makes about lost motion: the rotor-side encoder cannot see the output, so an
output question needs an output instrument.

**Still open**, on the narrower question of *what* fixed feature took the 19°.

### Meanwhile the joint is safe to drive, and it is worth being precise about why

No protractor was available 2026-08-16, so the question stays open — but it does **not**
gate running the arm, because every consequence of the worse case falls in the safe
direction bar one, and that one has margin. Taking the worse case as true (real ratio
5.909, controller told 5.0, so physical angle = reported × 0.846):

| | effect if the ratio is wrong | direction |
|---|---|---|
| **limits** | stops were measured as *reported* positions and the limits set inside them. Reported → physical is a fixed monotonic scaling, so a limit at a given reported value is a definite physical angle, and still inside the physical stop | **exact** — the window bounds the correct arc either way |
| **velocity** | 0.2 rev/s commanded → 0.169 rev/s actual | conservative |
| **accel** | likewise | conservative |
| **gains** | `kp` 100 is the N²=25 rescale; true N would want 139.7, so the loop is 28% soft | softer, not stiffer — lag, not instability |
| **torque** | `maximum_torque` is interpreted through the ratio, so actual = commanded × 1.18 | **the one that runs high** |

Only torque is adverse. Homing's 1.2 Nm would really be 1.42 Nm — under the 3.0 Nm this
joint was homed at before the figure was cut, and far under design torque. The demo's
4.5 Nm ceiling would really be 5.3 Nm, still inside the 2.0× safety factor `design_torque`
was built with, and the actual demand is a fraction of it (breakaway is 0.1–0.3 Nm).

**So the limits are right whichever answer is true, and nothing else is dangerous.** The
reason to still get the protractor on it is not safety, it is that an 18% error in
`gear_ratio` is a §3-class defect hiding in a joint that otherwise looks commissioned —
and §3's whole argument is that those stay silent because the numbers remain
syntactically valid.

### The asymmetry is a second, older signal

| | mean over four runs | scatter |
|---|---|---|
| negative stop | −0.12913 rev | **0.15°** |
| positive stop | +0.16111 rev | **0.65°** |

The negative stop is crisp to a sixth of a degree — that reads as metal. The positive is
four times softer. The 2026-08-15 session saw the same ordering (6.96° of give on the
positive side against 1.12° on the negative) and read it as an antagonistic pair whose two
cords are unequally tensioned, each direction loading a different cord. It was never
resolved, and it is still here.

**`homing_velocity` is negative, so the seek references the crisp stop.** That is the
right one and should stay that way. What inherits the soft side's uncertainty is
`hard_stop_to_center`, via the span — worth knowing when judging how much to trust it.

### What was changed, and what was not

`hard_stop_to_center` → 0.14512 in both `config.py` and `homing.py`, because leaving 0.1715
was the actively worse option: homing rezeros at the negative stop and centres by driving
+this, so the old figure would park the joint 9.5° off centre — 2.6× the centring
tolerance — and stamp a firmware window reaching past the far stop.

`position_min/max` → ±0.14012, the measured half-travel **less a 1.8° margin**. That is
new on this joint: the limits used to be the half-travel exactly, so the software limit sat
*on* the stop, and since homing stamps `servopos` about wherever centring stopped, the
window landed 3.02° past the positive stop on a previous run. A margin is the cheap fix for
a defect that was already written down.

**Not changed: the explanation.** The numbers now describe what the machine does today, and
that is not the same as understanding why it does it. **This finding stays open.**

---

## Finding 40 — The instruction and the behaviour disagreed, and the behaviour won

**Looked like:** the elbow "going in the opposite direction" whenever the operator tried
to home it. Reported from the machine 2026-08-16, during the first real startup of the
six-axis arm.

**Actually was:** phase 0 doing exactly what it was written to do, in the wrong order.
J3 has no hard stop, so its zero is wherever an operator puts it — and the sequence was:

```
d rezero 0                     <- take the CURRENT pose as zero
...
while not confirmed:
    set_position(target=0, maximum_torque=25 Nm)   <- and hold it there
```

with the status line reading **"Position J3 by hand, then click Confirm J3"**. So the
joint was zeroed on the pose the arm happened to power up in, and then defended that pose
against the operator at the joint's entire torque budget. Push it, and 25 Nm pushes back.

The two halves of the handshake were each individually sensible. Holding is right — an
unheld elbow sags, and the wrist joints wait behind this gate precisely so they are not
homed with the elbow somewhere unknown. Rezeroing is right — this joint has nothing else
to reference. **The defect is entirely in the ordering**, and it is invisible reading
either line on its own: "where the operator put it" is not knowable until they say they
are done, so the rezero belongs at the confirmation and not before it.

### Why the test suite covered this code and did not catch it

`tests_sim.py` exercised phase 0 on every single one of its 22 integration tests. `Rig.bring_up()` ran it, waited for the joint, confirmed, and went on — green, every time, through the entire session that introduced the six-axis startup.

It never put a hand in. The rig waited for `homed`, called `confirm_manual_home()`, and
proceeded; **nothing ever tried to MOVE the joint during the window whose entire purpose
is moving the joint.** The path had complete coverage and its reason for existing had
none.

That is the transferable part. A handshake exists so a human can do something in the
middle of it, and a test that drives both ends without doing the something in between
tests the sequence rather than the purpose. The new regression test hand-moves the
simulated elbow during placement and asserts it is not driven back — which is the
assertion that could have been written any time in the last two days.

### Writing that test immediately found a second one

With placement working, the test failed on its last line: after confirming, the joint
reported `+0.02000` — precisely the offset it had been moved by. The rezero *had* taken;
nothing re-read the joint afterwards. A rezero moves the frame the joint reports in, so
every cached reading is stale by definition, and nothing else refreshes this joint until
phase 3 — which is on the far side of J4's homing seek, several seconds later.

So the GUI would show the pre-placement number for the whole of homing: exactly the
window in which an operator is watching to find out whether their placement took. Fixed by
querying once after the rezero. **A regression test written against a real symptom is
worth more than its own assertion** — it lands in code nobody had reason to look at.

**Takeaway:** when a UI string tells the operator to do something, something in the test
suite should do that thing. Otherwise the string is a comment, and comments do not run.

---

## Finding 41 — The loop that never ends owned every joint, and said nothing

**Looked like:** "J3 tracks velocity but refuses to move when I try to center it", under
`main.py --demo`. Reported from the machine 2026-08-16, the day after Finding 40, on the
same joint — which is most of why it read as another elbow defect.

**Actually was:** nothing to do with J3. Playback owned every joint on the arm, and the
operator's input was being discarded in silence.

Three facts, each correct alone:

```
gui.py     --demo loads the move and arms Loop            -> playback never ends
control.py if is_playing: ... elif using_gamepad: ... else: slider
                                                          -> playback outranks both
gui.py     _on_slider ignores drags while is_playing()    -> the drag is dropped
```

So the operator drags J3's handle, `_on_slider` drops it on the floor, and `_poll_state`
snaps the handle back to the playback target **25 times a second** (`POLL_MS = 40`). The
joint carries on tracking the demo curve — which is the "tracks velocity" half — while the
control that is supposed to move it does nothing at all and reports nothing at all.

### The guard was right about the mechanism and wrong about the conclusion

`_on_slider`'s comment read *"echoing it back would fight the control loop"*, and that is
true: while the timeline is writing a target, a slider writing the same target is a second
author. The error is in what follows from it. It treated the drag as **noise to suppress**
when a pointer event on a joint handle is the least ambiguous input the panel has — it
cannot be generated by anything but a hand, because `Slider.set()` is deliberately silent
and only `_seek()` fires the command.

The fix is one line of ordering, and it is the same shape as Finding 40's: the drag now
**stops playback and takes the joint**. Same for "Zero All"/Space and the gamepad's X,
which had the identical defect from the other two surfaces — all three are the operator
saying where the arm should be, and all three were overwritten within 20 ms.

### Why "it only ends when you stop it" is the part that made it a defect

A move that plays once is self-correcting: it ends, playback drops out, and the sliders
work again. Loop removes that. `--demo` arms Loop precisely because the demo is for
presentation, so the one configuration built for an audience is also the one in which the
arm cannot be repositioned by hand and does not say why. **A mode with no exit needs an
interrupt, and "press the transport" is not one when the thing you are reaching for is the
joint.**

### The test gap was the same gap as last time, one level up

`tests_sim.py` drives playback. It drives slider mode. It had never once reached for a
slider **while** the timeline was playing, which is the only moment the defect exists — and
`_on_slider`, `_zero_all` and `_sync_sliders` had no coverage at all, because the
integration rig writes `SharedState` directly and there is no GUI in it.

That is Finding 40's lesson recurring at a larger radius. There the untested thing was a
hand inside a handshake; here it is a hand inside a *mode*. Both times the path was
covered, both times the reason the path exists was not, and both times the report came
from the machine rather than the suite.

`tests.py` now builds the real GUI on `:0`, loads the demo, starts playback, and drives
`_on_press`/`_on_motion`/`_on_release` on J3's handle with real pixel coordinates —
verified to fail on the old code with *"a drag on a joint handle did not stop playback"*,
and separately on *"Zero All did not stop playback"*. It skips with a printed reason where
there is no display rather than passing quietly.

**Takeaway:** an input that is discarded must say so or take effect; a third option —
discard it and redraw the control as though nothing was pressed — is how a healthy joint
gets reported as a broken one. Twice now the machine has found what the suite had fully
covered and never exercised.

### Found while chasing it, and then read off the machine — CLOSED

**Phase 0 was the only init path that rezeroed without first clearing `servopos`.** Phase 2
does it for every unsurveyed joint and its own comment says why — "so a rezero at an
arbitrary pose cannot lock the joint out of its own travel" — and then skips J3, because
phase 0 has already put it in `controllers`. With `cal/joint-travel.json` retired,
`_verify_travel_zero` skips J3 too, so a stale window there is invisible to the preflight
as well.

Written up here as a suspicion, then confirmed on the hardware the same evening:

```
motor 3   servopos [-0.083364, +0.165059]
motor 2   servopos [nan, nan]
```

which is `JointTravel.controller_limits()` for the survey retired that afternoon, to the
last digit of its `zero_residual` of −0.0023346. `travel.py` writes servopos in RAM at
every zero, RAM outlives everything short of a power cycle, and moving the calibration
FILE to `.j3-disabled` never reaches the controller.

Phase 0 now clears it, same three lines as phase 2. **It was not what pinned the joint** —
after a rezero at the placed pose that window works out to roughly −30°…+59°, which
brackets J3's ±20° — and saying so matters, because the temptation with a defect this
photogenic is to stop looking. See Finding 42 for what it actually was.

---

## Finding 42 — The joint was doing exactly what it was told, and the word for it was "idle"

**Looked like:** J3 at **0 torque**, with a target that moved when the slider moved, a
velocity readout that flickered, and a joint that stayed where it was. Reported
2026-08-16, immediately after Finding 41's fix went in, as "same issue".

**Actually was:** startup had never got past phase 0. The arm was sitting in the placement
handshake, waiting for **Confirm J3**, and every symptom above is that state working
correctly.

### The arm said so, in a language nothing on the panel spoke

Read off the controllers with the app closed:

| joint | position | rezeroed to 0? | `servopos` |
|---|---|---|---|
| J1 | +7.84° | no | nan, nan |
| J2 | −5.25° | no | nan, nan |
| J3 | −5.53° | no | −0.083364, +0.165059 |
| J4 | +1.82° | yes | homing stamp |

Three independent proofs that phase 0 never completed, none of which needed the operator
to remember anything:

1. **J3's position was bit-identical across the whole run** — `-0.0153656005859375`, the
   same float either side of it. `d rezero 0` never fired; it would have moved the
   reported position to within half a rotor turn of zero.
2. **`servopos` was untouched**, and the clear sits four lines from the rezero in the same
   `if placing` block.
3. **J1 and J2 were never rezeroed.** Phase 2 zeros both. They were 7.84° and 5.25° out,
   and phase 2 runs *after* phases 0 and 1.

J4 is the control: its window is `[-0.110869, +0.169371]`, which is its declared ±0.14012
displaced by a +0.029251 rev centring residual — a homing stamp, so the handshake does
work and had completed earlier the same power cycle.

### Every readout agreed with "broken"

- **`trq` = 0** is not a symptom, it is Finding 40's fix. Phase 0 de-energises this joint
  on purpose so a hand can place it. Nothing commands it, so there is no torque to read.
- **`vel` moves** because phase 0 queries the joint continuously through the window —
  encoder noise on a free joint, which is what live telemetry on a free joint looks like.
- **`tgt` moves** because the slider wrote `SharedState` regardless of phase. That is the
  whole visible signature of a command that landed.
- **The card said "idle"**, because the state line read
  `needs_homing and not homed` — and the manual-home joint is precisely the joint that
  does not set `needs_homing`, being placed rather than sought. **The one joint that
  spends real time un-homed with an operator watching it was the one joint excluded from
  the un-homed state.**

The status line did say "Position J3 · Elbow by hand — it is FREE — then click Confirm
J3". One line of prose against four numbers, and the numbers were wrong.

### What changed

The state line now fires on `not homed` for any joint, and names what it is waiting for:
**"place by hand"** for the manual-home joint, "unhomed" for one that seeks a stop. And
`_on_slider` refuses a joint the loop is not commanding, snapping the handle back instead
of writing a target — because a moving `tgt` on a joint that cannot move is worse than an
inert control, it is a lie with a number attached.

### Verified by looking, which was available the whole time

The session is Wayland (`labwc`) with the panel under XWayland, so `scrot` on the X root
returns a blank frame — the X root is not what is composited. `grim` against
`wayland-0` grabs the real screen, and that is worth writing down, because a screenshot
turned three rounds of inference about what the operator could see into one observation.
It showed the status bar reading "Position J3 · Elbow by hand — it is FREE — then click
Confirm J3", the Confirm button still amber, J3 at −0.01537 (the same value the bus
probe had returned), and every torque at zero.

### Two more traps of the same shape, closed while looking at it

**Play was reachable from the moment the panel opened.** Pressing it before phase 3 exists
sweeps the playhead, animates the curves, moves nothing — and `_poll_state` syncs the
sliders whenever `is_playing`, so it locks every dial for the duration as well. An
operator who pressed Play while waiting on the handshake would have had the un-homed
symptom and the playback symptom at once, from two different causes, with the panel
looking busy throughout. It now refuses and names what it is waiting on, which during
phase 0 is a specific thing to go and do. `_start_demo_move` had always checked
`is_homing_complete()`; only the human could reach the unguarded path.

**And the two slider guards were in the wrong order.** The un-homed return sat ahead of
the playback take-over from Finding 41, so on an un-homed joint with a timeline running
the take-over was unreachable and the drag hit a slider that `_sync_sliders` was snapping
back 25 times a second. Both guards were right; the order between them was not free. Two
correct checks composing into a dead control is the same failure as Finding 40's two
correct halves in the wrong sequence.

**Takeaway:** the same defect as Finding 41 with the polarity reversed. There the panel
discarded an input and drew the control as though nothing happened; here it accepted an
input it could not act on and drew it as though something had. Both times what the
operator could see disagreed with what the machine was doing, and both times the machine
was fine. **A readout that cannot distinguish "waiting for you" from "dead" will be read
as "dead" every time**, because that is the reading that comes with something to do.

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
| 2026-08-15 | `can1` enabled for the first time (J4 wired); bit timing, state and error counters all clean |
| 2026-08-15 | J4 found at id 4 — first controller needing no id change; ratio 1.0 and `servopos` nan both already correct |
| 2026-08-15 | J4 arrived with `max_voltage` 46 and `max_velocity` **500**; staged to 30 / 50 before any spin |
| 2026-08-15 | J4 pre-existing offset table saved; k=1 eccentricity 0.0139 rad — 12–20× better than J2's or J3's |
| 2026-08-15 | J4 encoder verified: **3.1563 rev span**, magnet bonded |
| 2026-08-15 | **`can1` interrupt found dead** — IRQ 186 disabled by the kernel after 100001 spurious calls |
| 2026-08-15 | Root cause: `config.txt` declares nINT on GPIO16, which is unconnected; **GPIO24 is the real pin** |
| 2026-08-15 | Cost: ~94 ms per query vs `can0`'s 0.85 ms p50 — J4 uncommandable at the 50 Hz loop rate |
| 2026-08-15 | J4 calibration deliberately **not** attempted across the degraded link |
| 2026-08-15 | `config.txt` corrected to `interrupt=24`; IRQ now on GPIO24 and servicing normally |
| 2026-08-15 | **`can1` latency 94 ms → 0.62 ms p50**, against `can0`'s 0.58 ms — 110x → 1.07x |
| 2026-08-15 | `can1` p99 3.03 ms vs `can0` 1.16 ms — residual spi1 asymmetry, well inside the 20 ms loop budget |
| 2026-08-15 | Staged config found to survive a **host** reboot — controllers never lost 24 V |
| 2026-08-15 | J4 encoder re-run at full rate: 2771 samples (92.4 Hz), span 2.6128 rev, largest step 0.01759 |
| 2026-08-15 | Three J4 bare calibrations; slip diff −0.0022 rad against sd 0.0133 — **magnet bonded** |
| 2026-08-15 | **J4 offset table k=2 = 1.38 rad (11.3° mech)** — 15× J2, 37× J3, 52× its own shipped table |
| 2026-08-15 | Reproducible to 4 s.f. across 3 runs → geometric, not noise; magnet bonded but misaligned |
| 2026-08-15 | Corroborated by direction check: 1.35× velocity asymmetry at identical current |
| 2026-08-15 | J4 blocked before capstan fitting; 2.25° at the joint through 5:1 vs a 30′ budget |
| 2026-08-15 | Amplitude gate added to `tune.py caltable` — total RSS harmonic content, 2.5° mech limit |
| 2026-08-15 | Gate validated: J2/J3 fresh runs 0.47–1.23° pass, J4 misaligned 11.71° fails |
| 2026-08-15 | **Magnet re-seated** — harmonic content 11.79° → **0.324°**, best of any joint on the machine |
| 2026-08-15 | J4 slip diff −0.0012 rad (sd 0.0049) and −0.0004 (sd 0.0040) across two independent pairs |
| 2026-08-15 | `Kv` 295.82 / 297.16 / 299.31 — 1.2% spread; the previous magnet's 11% outlier gone |
| 2026-08-15 | Direction asymmetry **survived** the re-bond → commutation explanation falsified |
| 2026-08-15 | **Asymmetry proved a probe artifact** — faster direction flips with probe order |
| 2026-08-15 | Root cause: bare rotor still at 10–14 rev/s after `_open_loop`'s fixed 0.3 s settle |
| 2026-08-15 | Fixed with `_wait_for_rest`; direction check now 1.03× / 1.01× / 1.05× |
| 2026-08-15 | Finding 17's corroboration claim withdrawn; misalignment rests on harmonics alone |
| 2026-08-15 | **J1 returned with the HD-25 II and the whole arm on it** — travel now ~±10-20°, bounded by cable and structure |
| 2026-08-15 | `tune.py` found to assume unlimited travel: `check` walks up to 27°, `sweep` 54° (Finding 19) |
| 2026-08-15 | `--max-excursion` added — probes re-sized to fit the budget, not merely aborted at it |
| 2026-08-15 | `sweep` step sign now alternates, as `ki` already did; breakaway sites alternate about the anchor |
| 2026-08-15 | `check` now restores the `servopos` it cleared, unless the probes left the joint outside it |
| 2026-08-15 | `sim.py` taught open-loop torque against a static friction band, so the probes can be rehearsed off the arm |
| 2026-08-15 | J1 read back healthy before the session: no fault, 24.00 V, at rest, bare gains and ratio 1.0 still in flash |
| 2026-08-15 | J1 staged to `rotor_to_output_ratio 0.0125` and `servopos ±0.025` output rev — RAM only |
| 2026-08-15 | **`d rezero 0` landed 1.35° off zero on J1** — achievable positions form a 1-rotor-turn grid (Finding 20) |
| 2026-08-15 | Grid confirmed at 0.0124817 output rev spacing, nearest-point selection, bit-repeatable |
| 2026-08-15 | `travel.py`'s "rezero did not take" check would abort every geared joint; §9's zero scheme needs the residual recorded |
| 2026-08-15 | `sim.py`'s exact rezero is why no test caught it — the simulator cannot refuse the way the firmware does |
| 2026-08-15 | J1 direction gate refused at 24, 30 and **40 Nm** at the joint; Kt identical (0.0287 Nm/A) across all three |
| 2026-08-15 | Dwelling ramp broke J1 away at **35 Nm**, both directions — the step failed 14% above where the ramp worked (Finding 21) |
| 2026-08-15 | **J1 breakaway 0.375-0.438 Nm rotor = 30-35 Nm at the joint**, against J2's 0.260-0.320 bare — 1.4x, in family |
| 2026-08-15 | Elastic region gives 5.8e4 Nm/rad against the HD-25's published 5.7e4 — the drive is healthy, not binding |
| 2026-08-15 | Direction gate now ramps in 8 dwelling steps before holding; `_breakaway` always did |
| 2026-08-15 | J1 `design_torque` raised 30 → 60 Nm: friction alone was 30-35, so the old budget could not move the joint |
| 2026-08-15 | Full gate passed on J1: breakaway **24-32 Nm at the joint, uniform to 1.33x** across six probes, direction correct |
| 2026-08-15 | Sweep step sized from the measurement: at kp 25600 only a 0.0015 rev step keeps the gain inside §4b's band |
| 2026-08-15 | **CAN cable carrying power came loose mid-sweep** — controller rebooted, all RAM config reverted to flash |
| 2026-08-15 | Excursion guard reported a **139° movement** on a 20° joint; it was the frame change, not motion (Finding 22) |
| 2026-08-15 | Guard now fingerprints live config and reports a reboot as a reboot |
| 2026-08-15 | `can0` recovered unaided: ERROR-PASSIVE tx 150 → ERROR-ACTIVE tx 0, 200/200 queries at p50 0.59 ms |
| 2026-08-15 | J1 sweep: 9/9 points moved, none saturated, 0% overshoot throughout; `sse x kp` gave **25.9 Nm** against a 20.8-31.6 probe |
| 2026-08-15 | Stiction varies **1.5x inside 7°** of J1's travel — site 1 is 30% freer than either neighbour, both directions agreeing to 8% |
| 2026-08-15 | J1 `ki 30000` at `ki/kp` 1.17 overshot **0.71%** where J2 at the identical ratio overshot 0% — the ratio ports approximately, not exactly |
| 2026-08-15 | **J1 tuned: kp 25600 / kd 320 / ki 25000 / ilimit 45 → 1.91′ resting, 0.00% overshoot**, written to flash |
| 2026-08-15 | **J1 complete through §4 step 12.** J1-J3 all now await only the travel survey |
| 2026-08-15 | J1 survey jog was stick-slipping: the 0.36° default step sits inside the 0.45° `breakaway/kp` deadband |
| 2026-08-15 | Slowing J1 to 9°/s also cut travel.py's lead clamp to 3.6° — a velocity limit sets jog usability, not just speed |
| 2026-08-15 | **Survey took J1's board 26 → 55 °C**, past the 50 °C where `temperature_margin` starts derating torque |
| 2026-08-15 | Root cause: leaning on an end of travel holds `max_torque` with nothing moving — 26 W at a 50 Nm ceiling |
| 2026-08-15 | `travel.py` now relieves a confirmed stall and refuses to be pushed back into it for 1.2 s |
| 2026-08-15 | `TEMP_ABORT` 70 → 85, worth 5 °C not 15: `servo.fault_temperature` is 75 and faults first |
| 2026-08-15 | `servo.max_current_A` 100 → 35 on J1 — 100 A permitted 539 W and 230 Nm, neither of any use |
| 2026-08-15 | J1's arm removed; drag measured against speed for the first time — **T = 30 + 0.9 x (deg/s)** at the joint |
| 2026-08-15 | **J2 measures the same curve within 5%** — speed-dependent drag is the HD-25 II's own characteristic, not a fault |
| 2026-08-15 | Breakaway only ever measured the intercept, and every torque budget on the machine was set against it |
| 2026-08-15 | J1 velocity_limit 0.1 → 0.025 rev/s: at 36°/s drag was 63 Nm against a 60 Nm design torque |
| 2026-08-15 | `travel.py` LEAD_SECONDS 0.4 → 1.5 — the lead clamp was what should have moved, not the joint's speed |
| 2026-08-15 | **J1 direction-asymmetric, J2 not**: intercept 1.08x (symmetric) but slope 1.36x, ruling out grease and preload |
| 2026-08-15 | Offset table shifted in RAM: asymmetry passes through **1.00x at −0.30 rad** and inverts beyond (Finding 24) |
| 2026-08-15 | Correction is **speed-independent** → fixed offset error of ~0.27 rad elec = 2.2° mech, not an encoder lag |
| 2026-08-15 | `caltable` passed J1 at 1.08° — its gate is ripple about the mean and is blind to a constant offset |
| 2026-08-15 | Repair is a bare recalibration; J1 remains the only joint with `motor.phase_invert = 1` |
| 2026-08-15 | J1's tuned config written to flash and verified by readback |
| 2026-08-15 | **J4 moved out of the active JOINT_DEFS** — ratio 1.0 with no capstan made the whole arm uncommandable |
| 2026-08-15 | **Finding 20 resolved**: `zero_residual` recorded in the survey, everything downstream moved into the controller's frame |
| 2026-08-15 | Zeroing now asserts the SAME lattice point the survey reached, which is a stronger check than "rezero returned 0" |
| 2026-08-15 | `homing.py` compensates both rezero snaps — the lattice is **72° on a 5:1 capstan**, against J4's 79° centring offset |
| 2026-08-15 | `sim.py` models the lattice, so the tests now run against a device that refuses the way the firmware does |
| 2026-08-15 | **J4's capstan fitted and tensioned** — §4 steps 7-11 complete, joint commandable |
| 2026-08-15 | Ratio set to 0.2; reported position moved **−4.000031 rotor rev** with the joint untouched (Finding 25) |
| 2026-08-15 | J4 direction verified through the transmission; breakaway **0.020-0.060 Nm at the rotor**, absolute spread 0.030 |
| 2026-08-15 | `check` drove J4 into its hard stop — probes coast on a drive this free (Finding 26) |
| 2026-08-15 | Probes now brake to rest under bounded damping; breakaway sites aimed from the anchor (Findings 26, 27) |
| 2026-08-15 | §2's `max_velocity` found inert on J1-J3 since their ratios were set — 4000 rotor rev/s (Finding 28) |
| 2026-08-15 | PID rescaled by N²=25; commanded ±5° moves track to **0.22-0.54°**, the friction ÷ kp residual |
| 2026-08-15 | J4 travel measured by powered both-stop seek: **123.47°**, `hard_stop_to_center` **0.1715** joint rev |
| 2026-08-15 | Capstan re-tensioned — powered travel 135.68 → 123.47°, i.e. 6.1° off `hard_stop_to_center` |
| 2026-08-15 | **§9's lattice compensation verified on a capstan**: 16.43° snap compensated, zero **0.96° from true centre** |
| 2026-08-15 | `homing.py` stamps limits around the centring stop, putting one 3.02° past the hard stop (Finding 30) |
| 2026-08-15 | `config.py` 0.22 and `homing.py` 0.16 both replaced by the one measured 0.1715 |
| 2026-08-16 | J5 found on `can1` at id 5, `ratio` 1.0 and `servopos` NaN — first controller to arrive with a stale **gain** (`kp` 15) rather than a stale limit |
| 2026-08-16 | **`can1` measured equal to `can0`** — p50 0.56 vs 0.58 ms, p99 1.47 vs 1.55, 200/200 clean; J4's residual spi1 p99 asymmetry did not reproduce |
| 2026-08-16 | J5 encoder verified: **4.6183 rev span (1662.6°)** at 89.2 Hz, the largest on the machine |
| 2026-08-16 | J5 shipped table saved at 6.93°, **k=1 dominant** — a different defect from every fresh run on the same motor (k=2) |
| 2026-08-16 | J5 first bare runs 2.647-2.673°, reproducible to 4 s.f., 32′ at 5:1 against a 30′ budget — failed the gate by 6% |
| 2026-08-16 | **Re-seating the CONTROLLER moved k=2 by 1.59x** with the magnet untouched — 2.65° → 1.71°, 20.5′ at 5:1 |
| 2026-08-16 | **Calibration failed three times after the board re-seat**; `motor.poles` left at 2 and all 64 offsets zeroed |
| 2026-08-16 | **Loose motor phase lead found by winding resistance** — 54.7/54.3 mΩ against a 51.27 ± 0.43 mΩ history, 7-8 sd out (Finding 31) |
| 2026-08-16 | Calibration errors found **non-reproducible** (0.164 → 0.276, fit 1.31 → 2.83) — intermittency, where a geometry repeats |
| 2026-08-16 | Lead re-seated: resistance back to 51.0-51.6 mΩ, `fit_metric` 15.4-16.2 → **13.1-13.7**, three clean runs |
| 2026-08-16 | J5 `Kv` spread **15.4% → 2.9%** across the gap improvement — second joint where alignment bought repeatability, not just accuracy |
| 2026-08-16 | J5 direction verified bare, 0.100 Nm → 6.79 / 5.98 rev/s; **1.14x asymmetry survives a 1.55x table improvement** |
| 2026-08-16 | **J5 complete through §4 step 6**, ready for its capstan |
| 2026-08-16 | Arm power found off at session start — every bus scan empty; `can1` healthy, J6 the only controller answering on it |
| 2026-08-16 | J6 step 0: **fifth controller, fifth distinct key wrong** — `servo.pid_position.ki` 1.0 where stock is 0, inert only because `ilimit` is 0 |
| 2026-08-16 | J6 shipped table 0.884°, k=1 dominant — third joint running with a shipped table describing a different geometry, and the first where it was nearly right |
| 2026-08-16 | J6 **step 2 hand-turn test not run** — substituted by §4 step 4's run-to-run diff, which is the same evidence for movement but not for tracking |
| 2026-08-16 | J6 magnet held: shifts +0.0004 / −0.0260 / −0.0094 rad, all an order of magnitude inside the 0.15 limit |
| 2026-08-16 | J6 fresh table **0.576°, and at N=1 that is 34.6′ at the output** — third-cleanest table on the machine, worst output-referred error of any joint |
| 2026-08-16 | J6 winding resistance **47.46 → 51.00 → 57.40 mΩ**; thermal explanation predicted ~48 and was **falsified** by run 3 reading higher on a cooler board |
| 2026-08-16 | **Loose phase lead found on J6**; direction-probe current asymmetry collapsed **1.12x → 1.02x** on re-seating it |
| 2026-08-16 | **A screw found fouling the rotor** — the cause of an aborted calibration that "looked wrong" in motion; abort did no damage, table intact |
| 2026-08-16 | J6 run 4 after **both** repairs: **62.63 mΩ**, still climbing, +32% from run 1 — unexplained (Finding 32) |
| 2026-08-16 | J6 persisted to flash anyway by decision, as it will not carry load for some time — **axis documented as not accepted** |
| 2026-08-16 | **J5's bound found to be cables, not a hard stop** — §4c had inferred it from J4 and described two joints having checked one (Finding 34) |
| 2026-08-16 | J5 capstan fitted with **J6 as its load, no camera payload**; joint mechanically supported throughout |
| 2026-08-16 | J5 `kp` 15 → 4 before the rescale, closing the stale-gain trap step 0 flagged |
| 2026-08-16 | Ratio → 0.2 moved the reported pose **exactly −1.000000 rotor rev** (72°) against J4's −4.000031 — Finding 25 reproduced at a different integer |
| 2026-08-16 | J5 direction verified **through the capstan**; both directions broke away during the ramp |
| 2026-08-16 | J5 breakaway **0.015-0.030 Nm rotor / 0.1-0.2 Nm joint**, absolute spread 0.015 against a 0.10 limit — freest joint on the machine, carrying J6 |
| 2026-08-16 | `check` left the joint **31.32° from the anchor against a ±25° budget** — J4's brake-overshoot caveat reproduced on a second joint |
| 2026-08-16 | **`conf get` found returning a previous key's value**, three requests deep, every reply a plausible float (Finding 35) |
| 2026-08-16 | J5 gravity moment measured by two-sided approach: **−0.008 Nm at the joint**, against a 2.2 Nm inherited placeholder — 275x (Finding 33) |
| 2026-08-16 | J5 friction from the same bracket: **0.022 Nm at the joint**, i.e. **friction exceeds gravity ~3x** and the joint holds itself |
| 2026-08-16 | J5 commanded ±10° at 0.1 joint rev/s tracks to **0.02-0.19°**, against J4's 0.22-0.54° through the identical N²=25 rescale |
| 2026-08-16 | **J5 written to flash — §4 steps 7-12 complete**, first joint taken through the capstan stage against its real load and the first with no stop to reference |
| 2026-08-16 | `servo.pid_position.ki = 1.0` found on **J5 as well as J6**, absent from J5's step-0 table and now in flash — inert only while `ilimit` is 0 |
| 2026-08-16 | **Wrist fully bolted on.** J4 now carries J5+J6 as real inertia, invalidating the premise its gains were set under ("J5 and J6 are not fitted") |
| 2026-08-16 | **J6 rolls indefinitely**, established by the operator — so neither `config.py`'s ±3.0 rev nor `homing.py`'s ±0.875 was ever describing a stop. Its homing preset removed |
| 2026-08-16 | **J5 and J6 homing presets deleted from `homing.py`.** Neither joint has a stop; J5's carried an unmeasured 3.0 Nm seek aimed at cables |
| 2026-08-16 | **All six joints promoted into `JOINT_DEFS`**; `STAGED_JOINT_DEFS` now empty. The arm is uncommandable until J4's RAM commissioning reaches flash — the preflight working as designed |
| 2026-08-16 | **J4/J5/J6 `velocity_limit` found 8x-to-unbounded above anything ever driven** (Finding 36). Cut to 0.2/0.2/1.0 rev/s at a cost of 4° and 78° of demo excursion |
| 2026-08-16 | J5 travel narrowed ±63° → **±36°**, the window it was actually commissioned inside. The wider figure was declared and never measured |
| 2026-08-16 | Demo move retimed to **15 s** and reshaped by reduction; J2's visible sweep 3.9° → **15.7°** on an unchanged velocity limit |
| 2026-08-16 | **J4's centring move found running on `homing.py` dataclass defaults** — 720°/s on a 123° axis — because `control.py` reads only `JOINT_DEFS` and the four centring keys were absent from it (Finding 37) |
| 2026-08-16 | `_build_homing_config` now forwards the centring parameters; `test_joint_config` asserts a homing joint declares all four |
| 2026-08-16 | **J4 §4 step 12 COMPLETE — flashed.** ratio 0.2, kp 100, kd 1.25, max_velocity 10, max_current_A 35, max_voltage 30, servopos NaN. The staged-joint deadlock is closed |
| 2026-08-16 | **Gear-ratio preflight passes on all six controllers** for the first time — the arm is commandable as a six-axis machine |
| 2026-08-16 | J4 ratio re-apply shifted the reference by **0 rotor turns** against 288° and 72° previously; `output.offset` was 0 and the joint had not been rezeroed (Finding 25 addendum) |
| 2026-08-16 | **J4 direction verified through the capstan WITH THE WRIST ATTACHED** — +torque → +position, velocity symmetric to 1.01x (the old 1.35x was a settling artifact, and stays withdrawn) |
| 2026-08-16 | J4 breakaway loaded **0.005-0.060 Nm at the rotor** against 0.020-0.060 bare — the wrist adds no measurable friction, so the capstan has not tightened under it |
| 2026-08-16 | J1 and J3 travel widened on operator confirmation: **±4.5° → ±10°** and **9° → 20°**, and J3's 20° established as running UP out of its ~45° gravity droop |
| 2026-08-16 | J2's surveyed travel finally pasted into `config.py` — in force since 2026-08-15, declared as ±6.75° for a joint driving 67.65° |
| 2026-08-16 | **`travel.py show` printed a block that could not satisfy `travel_disagreement()`** — 5 dp against a 1e-6 tolerance, so a correct paste warned forever (Finding 38) |
| 2026-08-16 | **J4 travel re-measured LOADED: 123.47° → 104.48°**, four runs repeating to 0.60°, same torque and thresholds as the bare measurement. 19° unaccounted for — hard stops do not move (Finding 39, OPEN) |
| 2026-08-16 | `hard_stop_to_center` 0.1715 → **0.14512** in both files; at the old value homing would have parked J4 9.5° off centre and stamped a window past the far stop |
| 2026-08-16 | J4's negative stop repeats to **0.15°** and its positive to **0.65°** — the 2026-08-15 cord-tension asymmetry, still unresolved. `homing_velocity` is negative, so the seek references the crisp one |
| 2026-08-16 | J4 `position_min/max` now carry a **1.8° margin** off the measured stops, where they used to sit exactly on them — the documented cause of a window stamped 3.02° past the positive stop |
| 2026-08-16 | `config.py` and `homing.py` verified in step on **all ten** of J4's homing keys, the first time the two files have fully agreed |
| 2026-08-16 | **Wrist-interference RULED OUT as the cause of J4's 19°** — stops move 0.49°/0.18° across 50° of J5 pitch and 78.5° of J6 roll, against 0.15°/0.65° of method scatter (Finding 39) |
| 2026-08-16 | J4's 19° now narrows to travel-really-shrank vs effective-ratio-changed-to-5.909, which **the bus cannot separate** — needs a protractor on the joint (Finding 14's argument again) |
| 2026-08-16 | J5 confirmed to hold itself unpowered: parked and released at three angles, drifting **0.01-0.05°** each time. Its friction really does exceed its gravity moment |
| 2026-08-16 | **J6 at stock kp=4 parks 11.5° short of a commanded move** — residual 0.0319 rev x kp 4 = 0.128 Nm, i.e. exactly mj5208 cogging. §4b's sse=friction/kp, and the reason its `ilimit` 0 matters |
| 2026-08-16 | J4's open ratio question shown NOT to gate running the arm: limits are exact either way, velocity/accel/gains all fall conservative, only torque runs 18% high and sits inside the 2.0x design margin |
| 2026-08-16 | J5 travel widened on operator confirmation, **±36° → ±45°** — wider than anything the joint has been driven through, and recorded as such |
| 2026-08-16 | **J6 `ki` 1.0 → 4.0 and `ilimit` 0 → 0.3 Nm, swept and FLASHED.** Resting error 218′ → 9.38′ on the sweep; settles to 18′ in ~4 s at demo scale, against 3.64° at ki=0 |
| 2026-08-16 | J6's ki curve has a **true optimum at ki/kp = 1**, not a plateau — above it the integrator overshoots the detent and settles in the next one, so resting error worsens while overshoot climbs |
| 2026-08-16 | **`ki/kp` ports where `ki` does not**: J1 0.98, J2 1.17, J6 1.00 across 80x of reduction; J3 alone sits at 0.20, in the direction its low friction predicts |
| 2026-08-16 | Corrected: J6's ki=0 deadband is **218′ mean over 81-365′**, not the 11.5° of a single earlier sample — cogging residual depends where in the electrical cycle the joint stops |
| 2026-08-16 | J6 `motor.resistance_ohm` still **0.062628** after a full session of position-loop work — unchanged from run 4, so no further drift. One point, not a trend reversal (Finding 32 stays open) |
| 2026-08-16 | J5 found 40.6° from a parked centre — **operator confirmed they moved it by hand, so not a fault.** Two mechanical hypotheses had been tested and eliminated first: J6 driven hard moved it 0.00°, two J4 stop seeks moved it 0.01° |
| 2026-08-16 | The asymmetry it exposed stands: J5 is deliberately hand-positionable (no stop to home against) and therefore equally easy to move by accident, with no survey to catch it. **J5 is now eligible for `travel.py survey`** — needs_homing is False |
| 2026-08-16 | **J1 and J2 `design_torque` 60 → 100 Nm**, operator finding 60 insufficient to jog either joint under travel.py. Same evidence that took J1 30 → 60 the day before |
| 2026-08-16 | **The cap was the binding limit, not the motor.** J1's `max_current_A` 35 A delivers 79.5 Nm, so a declared 100 would have been silently capped. Both joints now 45 A = 102.2 Nm (Finding 36 addendum) |
| 2026-08-16 | J2's cap moved the other way, **100 A → 45 A**: gained a real torque ceiling, dropped permitted winding dissipation 511 W → 104 W. A cap that is too high is unmeasured, not safe |
| 2026-08-16 | `current_cap_shortfall()` added — checks the binding limit at startup as a note, not a refusal, on travel_disagreement()'s argument |
| 2026-08-16 | Its first message said 'raise to >= 44 A' from rounding 44.014, which delivers 99.97 against a 100 Nm budget — **Finding 38 recurring within hours**, caught by its own unit test this time |
| 2026-08-16 | **J2's survey taken out of service** — the travel is good but the 'perpto J1' mark could not be re-found to the 0.18° the residual check demands, and §9 says a limit whose pose cannot be found describes nothing. J2 now runs ±10° about its launch pose |
| 2026-08-16 | `travel.py`'s success summary found to be **unreachable code** after a `return` — every failure path explained itself, success printed almost nothing |
| 2026-08-16 | **Phase 0 rezeroed J3 at the power-up pose then held it there at 25 Nm** while telling the operator to position it by hand. Reported from the machine as the elbow going the wrong way (Finding 40) |
| 2026-08-16 | 22 integration tests exercised that code path every run and none put a hand in it — the rig confirmed without ever moving the joint the window exists to move |
| 2026-08-16 | The regression test then found a second defect: **telemetry not re-read after the rezero**, so the GUI showed the pre-placement pose throughout homing |
| 2026-08-16 | J5 vibration NOT reproducible from the bus: 0.011° position p-p is present with the motor OFF (encoder quantization), and J4 reads identically. Its encoder is rotor-side, upstream of the capstan — Finding 14's blind spot |
| 2026-08-16 | **A looping demo owned every joint and discarded slider drags in silence** — reported as J3 tracking velocity but refusing to be centred, with the joint healthy and the defect in `_on_slider` (Finding 41) |
| 2026-08-16 | Same defect from all three "put the arm here" surfaces: the slider, Zero All/Space, and the gamepad's X. A drag/zero now stops playback and takes the joint |
| 2026-08-16 | The GUI had **no test coverage whatever** — `tests_sim.py` writes SharedState directly and never builds a panel. `tests.py` now drives real pointer events on a real slider on `:0` |
| 2026-08-16 | **J3 found carrying `servopos [-0.083364, +0.165059]` on the hardware** while J2 carried `[nan, nan]` — the survey retired that afternoon, still in controller RAM, because phase 0 rezeroed without clearing and phase 2 then skipped the joint |
| 2026-08-16 | Not what pinned it: after a rezero at the placed pose that window spans −30°…+59°, bracketing J3's ±20°. Cleared anyway; two paths that mean the same thing now do the same thing |
| 2026-08-16 | **The actual defect was that startup never left phase 0** — proven three ways from the bus with the app shut (J3's position bit-identical across the run, servopos untouched, J1/J2 never rezeroed) while J4's homing stamp showed the handshake itself works (Finding 42) |
| 2026-08-16 | The manual-home joint was **excluded from the "unhomed" state line** by a `needs_homing` test it is the only joint not to set, so the one joint that waits for a hand read "idle" — the same word as a joint doing nothing |
| 2026-08-16 | **`grim` against `wayland-0` screenshots the panel**; `scrot` on the XWayland root returns a blank frame under labwc. One observation settled three rounds of inference about what the operator could see |
| 2026-08-16 | **Play was reachable before homing finished** — sweeps the playhead, moves nothing, and locks every slider via `_poll_state`'s is_playing sync while it does. Now refuses and names what it is waiting on |
| 2026-08-16 | The two slider guards were **in the wrong order**: the un-homed return sat ahead of Finding 41's playback take-over, making the take-over unreachable on an un-homed joint. Two correct checks, one dead control |
| 2026-08-16 | **J1 and J2 travel widened ±10° → ±20°** on operator confirmation of another 10° each side. All three harmonic-drive joints now declare ±20°; still none of them surveyed |
| 2026-08-16 | Demo move retimed **15 s → 10 s**, 8 keyframes → **12**, and both shape families rebuilt at 4-8 reversals against 2-4. J1/J2 visible swing 8.5° → **17.0°** per side |
| 2026-08-16 | **No joint is speed-capped any more except J6** (which declares no real travel by design). Realized peaks sample at 57-67% of each limit, where the 15 s move had J1 and J2 pinned against theirs |
| 2026-08-16 | J1's and J2's `velocity_limit` were sized that morning to make the demo swing 40°; the widening leaves the demo asking **43% and 69%** of them. Left in place, flagged as the first numbers to give back if either joint runs hot |
| 2026-08-16 | **J1 reported lagging through demo playback with torque reaching only ~25 Nm, FROM COLD.** Not the command (control.py sends 100 Nm every cycle), not the thermal derate (that starts at 50 °C). Either `servo.max_current_A` ≈ 11 A or `servo.pid_position.kp` too low — **OPEN, needs a controller read-back** |
| 2026-08-16 | A 25 Nm ceiling sits **beneath J1's own 24-32 Nm breakaway band**, so the joint cannot turn at any useful speed and the lag is the expected consequence rather than a tuning problem |
| 2026-08-16 | Demo sweep shapes **reordered by torque margin instead of velocity headroom** — J1 13.2 → **9.1°/s** at no cost to its 17° swing. The old order asked 42 Nm of J1 against §4b's drag fit. Mitigation, not a fix |
| 2026-08-16 | The ordering's weak link is that **J3's HD-17 has never had the drag-vs-speed probe run on it** — if it shares the HD-25 II's 0.905 Nm per deg/s, its new 13.2°/s costs 20.6 Nm of a 25 Nm budget |
| 2026-08-16 | Two `tests_sim.py` fixture guards (**4x and 3x → 2.5x**) hit the simulator's own `SIM_TRAVEL` ceiling — a declared travel getting better shrinks the gap a "the survey is nothing like the placeholder" assertion needs |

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

- **J6's winding resistance is +32% and rising, across two repairs** (Finding 32). The
  blocker on that axis. Next measurement is a multimeter across the three phase pairs at
  the motor, read as ratios against each other — deliberately off the controller, because
  the confounding quantity is one the controller cannot measure. Until it reproduces,
  **Finding 31's diagnostic cannot be used on this motor at all**: there is no baseline
  scatter, only a trend.
- **No joint on this machine has a winding thermometer.**
  `servo.enable_motor_temperature` is 0 everywhere and `servo.motor_fault_temperature` is
  `nan`, so every thermal argument in this log runs on a board sensor on a different
  component. It confounded Finding 32 directly, and §9's derating feedback loop is
  reasoned about through the same proxy.
- **J6 has never had its hand-turn encoder test run** (§4 step 2). The run-to-run diff
  substituted for it and proves the magnet does not *move*; it does not prove the encoder
  *tracks*. 30 s with hands at the machine closes it.
- ~~**`config.py` and `homing.py` disagree about J6**~~ **Closed 2026-08-16, and not by
  measuring.** The operator established that **J6 rolls indefinitely** — no hard stop, no
  cable bound — so the two files were not two estimates of one number, they were two
  descriptions of a stop that does not exist. `homing.py`'s J6 preset is deleted and
  `config.py`'s `needs_homing: False` was right; its ±3.0 rev is retained and re-labelled
  as a software bound on a continuous axis rather than a travel limit. J5's preset went
  the same way, its bound being cables (Finding 34). **"Resolve by measurement" was the
  wrong instruction here** — a disagreement proves at least one file is wrong, not that
  either is about something real.
- **J6 needs an accuracy budget of its own.** At N=1 its 0.576° table is **34.6′ at the
  output**, ~6x J1–J3's 6′ and above J4's 30′. It cannot inherit the geared joints' figure
  and `config.py` states none.
- **Output-side lost motion has never been measured** (Finding 14) and cannot be, from
  the bus. Needs a dial indicator or external encoder on the flange, bidirectional under
  load. Until then every arcmin figure in this log is a claim about the *rotor*.
- **J1 still has no valid breakaway number.** Its drive is off the motor; steps 7–12 of
  the sequence have never been run through a verified position reference.
- **J1–J3's `servo.max_velocity` is inert** (Finding 28) — all three sit at 50 output
  rev/s, which is 4000 at the rotor. Harmless while an HD-25 II cannot be back-driven
  that fast, and untested as a claim. Correcting them to 0.625 restores §2's intent; the
  question is whether anything else was calibrated against the current behaviour.
- **The two cords of J4's capstan give unequally** — 6.96° against 1.12° under 1.2 Nm.
  The re-tension that followed was to tighten rather than balance, and the asymmetry was
  not re-measured. It biases where homing places zero, because the seek loads one cord
  and the centring move loads the other.
- **`hard_stop_to_center` depends on the torque that finds the stop**, on a compliant
  drive. J4's cords let the motor travel 8.7° further than a hand at 1.2 Nm. No
  hand-measured figure is valid for a joint that homes itself, and the dependence has
  not been characterised across torque — one point is not a curve.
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
- **`homing.py` keeps its own preset table** for standalone runs, and the instruction to
  keep it in step with `config.py` has now failed three different ways: two visible
  disagreements (J4's `hard_stop_to_center` 0.16-vs-0.22, closed by measurement at
  0.1715; J6's phantom stop, closed above) and one **invisible** one — the four centring
  parameters that existed only in the preset, which `control.py` does not read, so the app
  silently centred at the dataclass default instead (Finding 37, now fixed both in the
  data and in `test_joint_config`). **The remaining exposure is structural**: two files
  still describe one device, and only a test enumerating the keys can see a key that one
  of them lacks. Worth asking whether the preset table should derive from `JOINT_DEFS`
  rather than sit beside it.
- **J4's gains have never been swept under the load they now carry.** `kp` 100 / `kd`
  1.25 is the N²=25 rescale of stock, measured with **nothing on the output** — its
  section says the sweep was skipped for exactly that reason. The wrist is bolted on as of
  2026-08-16, so the premise is gone and the numbers are a starting point facing several
  times the inertia they were set against. `velocity_limit` was cut to 0.2 rev/s
  (Finding 36) as the interim, and should not go back up before a loaded `tune.py --id 4
  sweep`.
- **J4's `hard_stop_to_center` was measured on a bare output** — 0.1715 joint rev, by
  seeking both stops at 1.2 Nm on 2026-08-15. The number records *how far the motor pushes
  into a compliant Dyneema stop*, and the seek now decelerates the whole wrist into it, so
  it is suspect for the same reason a re-tension makes it suspect. Re-measure loaded
  before trusting where homing places zero.
- **J1 and J3 have never been surveyed** (§4 step 13), so they run on placeholder travel —
  ±4.5° and 9° one-way — which nobody has checked against the machine. It is the binding
  constraint on how much those two joints can be seen to move: they are travel-capped, not
  speed-capped, so no amount of retuning or reshaping buys range. J2 is surveyed and is
  the control case at 68°.
- **J2's `servopos` is a bench window** (±0.25 output rev) chosen for a bare flange with
  unrestricted travel. Must be narrowed before the arm goes on.
- **One unexplained outlier.** A single −0.010 rev step on J2 returned 11.42′ against a
  1.20–2.52′ population, and did not reproduce across three retries or the settling test.
- ~~**J3 gear ratio unverified.**~~ **Closed 2026-08-14** — checked off the drive's label,
  the HD-17 is 80:1. The controller's `0.02` (1/50) was a stale wrong number, not evidence
  about the drive.
- ~~**Are J3–J6's magnets bonded?**~~ **Partly closed.** J3, J4 and J5 are bonded and
  verified (J4 needed re-seating for *position* — Finding 17 — which is a different
  question the bonding tests cannot answer). J5 is the best-bonded of the four, holding
  across six calibrations and two different sensor positions at a shift/scatter ratio of
  0.045-0.34. **J6 remains unknown**; check before it goes into a housing, not after.
- **The lattice correction is unverified on a capstan joint.** `homing.py`'s compensation
  is derived from the 80:1 measurement and the mechanism, and 5:1 puts the worst-case snap
  at 36°. Verify on J4 when the capstan is fitted, before trusting a homed centre.
- **J1's breakaway is now capped to a ±3.5° sample** (Finding 19). It is a valid number for
  the angles probed and it is not the revolution-wide uniformity figure §5 describes. Until
  the survey widens the budget, read it with `site_span_deg` beside it.
- **J5 carries 5.3x J4's harmonic content and nobody knows why.** 1.710° against 0.324°,
  same motor, same 5:1 wrist mount, both k=2 dominant. It passes the gate with 32% margin
  so it is not blocking, but J4 is proof that the floor is much lower and the remaining
  1.4° is unexplained. **The cheap window has closed** — the capstan is fitted as of
  2026-08-16, so another attempt at the board's seating now costs a teardown.
- **J5's direction probe reads 1.14x asymmetric** at 0.8% current difference, stable
  across a 1.55x change in offset-table quality — so it is not the table. J4's
  identical-looking 1.35x turned out to be Finding 18's settling bug, which is fixed, and
  J4 now reads 1.01-1.05x through the same code. Either J5 has something J4 does not, or
  the bare probe has a second failure mode. **Settle it with Finding 24's technique**
  (per-direction fit of drag vs speed, intercept against slope). **Now cheap** — the
  capstan is on and the joint is commandable. Note the geared gate's 2.48x is *not* a
  second data point: both probes broke away partway up the ramp, at different torques, so
  the mean velocities do not describe the same experiment.
- ~~**`servo.pid_position.kp` is 15 on J5**~~ **Closed 2026-08-16** — set to 4 before the
  N²=25 rescale, which landed on 100 rather than 375, and is now in flash.
- **J5 has nothing to home against, and two files disagree about what.**
  `hard_stop_to_center` is −0.23 in `config.py:320` and −0.2 in `homing.py:122`; neither
  was measured and **neither can be measured the way J4's was**, because the bound is
  cables (Finding 34). `homing_max_torque` 3.0 and `stall_torque_threshold` 2.0 are
  placeholders pointed at those cables. The joint currently references a hand-parked
  centre held in RAM, which a power cycle loses. **Decide what this axis homes against
  before running anything in `homing.py` at it.**
- **`servo.pid_position.ki = 1.0` is in flash on J5 as well as J6.** J6's section records
  it as that joint's step-0 anomaly; J5's step-0 table does not list it at all, so it was
  carried unnoticed through commissioning and persisted. Inert while `ilimit` is 0 on both
  — and armed the instant anybody sets `ilimit`, which §4b says they should. Two joints
  now, so **check whether this is the firmware default on this build** rather than a
  per-controller inheritance, the way `pid_position.sign = -1` turned out to be.
- **`can-bringup@can1` is not enabled**, only started by hand. J4 and J5 are both on that
  bus now, so a reboot currently loses two axes. §0 says to enable it once J4-J6 are
  wired; they are.
- **Did the joint physically rotate during the -157 rev event?** The number is
  fictional, but visual confirmation was never obtained.
- **Why the supply tripped the first time.** Attributed at the time to an unrelated
  power-off. Given Finding 5, it was probably the same regenerative trip, one test
  earlier than recognized.
