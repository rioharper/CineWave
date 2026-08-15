# CineWave — Technical Findings Log

Running log of non-obvious problems found while bringing up the CineWave arm, kept for
a technical presentation.  Append new findings as work continues; each entry records
what the failure *looked* like, what it actually *was*, and the evidence.

**Thesis so far:** every substantive failure in this bringup presented as something
other than what it was.  Not one of them announced itself honestly.  That is the talk.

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

**Live hazard:** `src/config.py` currently declares `gear_ratio: 80.0` and performs the
reduction *in Python*, with limits in motor revolutions. If the controller-side ratio is
enabled without converting that file, the two stack — J1's `±1.0` limit silently becomes
**±80 motor revolutions**.

**Takeaway:** changing units changes the meaning of every number downstream. The
dangerous ones are those that stay syntactically valid.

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

---

## Open questions

- **Breakaway torque on the HD-25.** J1 measured 0.2–0.5 Nm at the rotor = **16–40 Nm at
  the output**, unloaded. A healthy unit should break away at a couple of Nm. The drive
  was subsequently freed by hand; this needs re-measuring on reattachment to confirm the
  binding is genuinely resolved rather than temporarily dislodged.
- **J3 gear ratio unverified.** `src/config.py` carries a standing
  "VERIFY against the drive's label" comment.
- **`config.py` unit conflict** (Finding 4) is still live and must be resolved before the
  controller-side ratio is re-enabled.
- **Did the joint physically rotate during the -157 rev event?** The number is
  fictional, but visual confirmation was never obtained.
- **Why the supply tripped the first time.** Attributed at the time to an unrelated
  power-off. Given Finding 5, it was probably the same regenerative trip, one test
  earlier than recognized.
