# Motor Commissioning Notes

Derived from bringing up **J1 · Base** (motor id 1, mj5208 + moteus r4.11 + HD-25 II
80:1) on 2026-08-14.  Everything here was measured on real hardware unless marked
*inferred*.  J1 is the only axis commissioned so far; J2–J6 should follow the same
sequence.

---

## 0. Host-side CAN — do this once

The Waveshare 2-CH CAN FD HAT is **Mode A**: two MCP2518FD on *separate* SPI buses
(`can0` = spi0.0 / nINT GPIO25, `can1` = spi1.0 / nINT GPIO16), 40 MHz oscillator.
Verified by probing — spi0.1 returns `ENODEV`.

Persisted in `/boot/firmware/config.txt` and `/etc/systemd/system/can-bringup@.service`.

### Bit timing is not optional

The kernel's default bit-timing calculator picks a **75% data sample point** at
5 Mbps on a 40 MHz controller.  The moteus controllers will not sync to it.  It does
*not* present as outright packet loss — it presents as a pinned rx error counter and
roughly **3x median latency** from retransmissions, which is easy to miss:

| sample point | CAN state | rx err | p50 latency | p99 |
|---|---|---|---|---|
| 75% / 75% | ERROR-WARNING | 127 | 2.31 ms | 9.45 ms |
| **65% / 62.5%** | **ERROR-ACTIVE** | **0** | **0.85 ms** | **1.36 ms** |

Correct settings (40 MHz, tq = 25 ns):

```
ip link set can0 up type can \
  tq 25 prop-seg 13 phase-seg1 12 phase-seg2 14 sjw 5 \
  dtq 25 dprop-seg 2 dphase-seg1 2 dphase-seg2 3 dsjw 2 \
  restart-ms 1000 fd on
```

- Arbitration: 1 + 13 + 12 + 14 = 40 tq → 1 Mbps, 65.0%
- Data:        1 +  2 +  2 +  3 =  8 tq → 5 Mbps, 62.5%

**Gotcha:** the kernel enforces `dsjw <= min(dphase-seg1, dphase-seg2)`.  A data phase
of `dprop-seg 3 dphase-seg1 1 dphase-seg2 3 dsjw 3` is *rejected* — the link silently
stays down while the arbitration values appear to have applied.  Always read back
`ip -details link show can0` and confirm `state ERROR-ACTIVE`.

### Never bring up a CAN channel with no motors on it

`transport=None` (what `control.py` uses) makes moteus auto-detect, and it fans out to
**every** socketcan interface it finds.  An empty bus never ACKs, so frames retransmit
forever and block the transport.  Measured: `can1` up-and-empty → **100% query
failure** on `can0`; `can1` down → 200/200 clean.

Only enable `can-bringup@canN` for channels that actually have motors:

```
sudo systemctl enable --now can-bringup@can1   # only once J4-J6 are wired
```

---

## 1. Calibrate BEFORE attaching the transmission

**This is the big one, and it cost the most time on J1.**

J1 arrived calibrated but with commanded torque and measured position in *opposite*
directions.  Proven in open loop (`kp_scale=0, kd_scale=0`, no feedback at all):

```
feedforward_torque +0.60 Nm -> rotor moved -1.91 rev
feedforward_torque -0.60 Nm -> rotor moved +0.90 rev
```

The cause: calibration had been run with the harmonic drive already attached.  The
drive's stiction made the rotor stutter instead of spin, so the commutation offset
table was learned wrong.

Re-running `moteus_tool --target N --calibrate` on the **bare motor** fixed it
completely — `+0.03 Nm → +2.76 rev`, `-0.03 Nm → -2.14 rev`.  Note `motor.phase_invert`
stayed `1` both before and after; the fault was the *offset table*, not the invert flag.
So do not try to fix this by hand-editing `phase_invert`.

**But recalibration only fixes the inversion when a corrupt offset table is the cause.**
If a *bare* calibration comes back inverted, and comes back inverted again on a re-run,
the cause is upstream of calibration and no number of re-runs will change it — see §8.

Things that do **not** fix a direction inversion:

- `motor_position.output.sign = -1` — flips measurement *and* command together, so the
  loop sign is unchanged.  It is a reporting convention, not a loop fix.
- `motor_position.rotor_to_output_ratio = -0.0125` — **negative ratios are not
  supported**.  This corrupted the position estimate (reported -157 output rev in ~1 s,
  which would be ~630,000 rotor RPM).  Do not use a negative ratio for direction.

**Sequence for each remaining joint: calibrate bare → verify direction open-loop →
then attach the transmission.**

---

## 2. Set the bus protection before spinning anything

`servo.max_voltage` defaults to **46 V** (the r4.11's own ceiling), and flux braking
engages at `max_voltage - flux_brake_margin_voltage` = **43 V**.  On a 24 V bus that
means flux braking never engages.

When a motor decelerates it regenerates into the bus.  A switch-mode supply sources
current but cannot sink it, so bus voltage climbs — and the RSP-1500-24's over-voltage
protection trips long before 43 V.  Symptom: **the entire power supply shuts off and
needs AC unplugged for ~1 minute** to reset (that delay is latch-mode protection, not
damage; OCP would hiccup and auto-recover).

```
conf set servo.max_voltage 30      # flux brake at 27 V, fault at 30 V
conf set servo.max_velocity 50     # bench value; KE goes as v^2
```

Before/after on the identical step sweep that had been tripping the supply:

| | result |
|---|---|
| `max_voltage 46` (brake at 43 V) | supply trips, requires AC cycle |
| `max_voltage 30` (brake at 27 V) | bus stays 24.08–24.41 V, no trip |

**Apply this to every controller** — they all share the 24 V bus, so any one of them
can trip the supply for the whole arm.

Caveat: flux braking dissipates in the motor windings and heats the motor.  Fine for
tuning steps; sustained aggressive deceleration wants a real dissipative brake resistor
on the bus.

This trap is masked by a stiff transmission.  With the HD-25 attached, 16–40 Nm of
stiction absorbed all braking energy as heat and nothing ever regenerated.  It only
appeared once the motor was bare — so expect it to show up on each axis as you free it.

---

## 3. Gear ratio

Set on the controller, not in software, so moteus handles position / velocity / accel /
torque in joint units natively:

```
conf set motor_position.rotor_to_output_ratio <1/N>
```

| Joint | id | N | `rotor_to_output_ratio` |
|---|---|---|---|
| J1 · Base | 1 | 80 (HD-25 II) | 0.0125 |
| J2 · Shoulder | 2 | 80 (HD-25 II) | 0.0125 |
| J3 · Elbow | 3 | 80 (HD-17 — *verify against the drive's label*) | 0.0125 |
| J4 · Yaw | 4 | 5 (capstan) | 0.2 |
| J5 · Pitch | 5 | 5 (capstan) | 0.2 |
| J6 · Roll | 6 | 1 (direct) | 1.0 |

Verify by readback — position should scale exactly:
`0.3802 rotor rev x 0.0125 = 0.004745 output rev`.

### This changes the units of two other settings

**`servopos.position_min/max` are in OUTPUT revolutions.**  The same physical travel is
a different number depending on the ratio.  J1's ±1.0 motor rev is:

- `±1.0` when `ratio = 1.0` (bare motor)
- `±0.0125` when `ratio = 0.0125` (geared)

**PID gains scale by N².**  Position error shrinks by N and commanded torque grows by
N, so effective loop gain drops by **N²**:

```
kp_output = kp_rotor * N^2
kd_output = kd_rotor * N^2
```

For J1 (N=80) that is **6400x** — the default `kp=4` becomes ~`25600`.  For J4/J5
(N=5) it is 25x.  For J6 (N=1) gains carry over unchanged.  Leaving stock gains after
setting the ratio makes the joint far too soft to hold position.

`src/config.py` currently declares `gear_ratio` and does this reduction **in Python**,
with limits in *motor* revolutions.  If the ratio is moved onto the controller, that
file must be converted to joint units or the two will stack (J1's `position_min/max` of
±1.0 would become ±80 motor rev).

---

## 4. Order of operations, per joint

1. Motor **bare** — nothing attached to the shaft
2. Verify the encoder tracks the rotor: `python3 src/tune.py --id N encoder` (§8).
   Before calibration — calibration cannot detect a reference that moves, and
   everything after this step believes the position reading.
3. `moteus_tool --target N --calibrate`
4. Compare the new offset table against the previous `moteus-cal-*.log`.  A large
   near-constant shift on a motor that has not been apart means the magnet moved (§8).
5. Verify direction open-loop: `+torque → +position` — `tune.py --id N check --bare`
6. `conf set servo.max_voltage 30`, `servo.max_velocity 50`
7. Attach the transmission
8. `conf set motor_position.rotor_to_output_ratio <1/N>`
9. Set `servopos.position_min/max` in output rev
10. Re-run `tune.py --id N check` — breakaway must be under ~4 Nm at the output
11. Rescale PID by N², tune from there — `tune.py --id N sweep`
12. `conf write`

---

## 4b. Friction sets the floor on a geared joint

Measured on J1, HD-25 II, output unloaded, 2026-08-14.

**Breakaway is 0.20-0.25 Nm at the rotor.**  Uniform to 1.2x across six probes at three
positions and both directions — the uniformity is what says preload rather than
obstruction (§8).  Two ways to read the same number, and they lead to opposite
conclusions, so state which one you mean:

| frame | value | reading |
|---|---|---|
| at the rotor | 0.22 Nm | 13% of the mj5208's 1.7 Nm peak — unremarkable |
| at the output, x80 | ~18 Nm | 60% of J1's 30 Nm design torque — alarming |

The rotor frame is the honest one: the friction is *internal to the drive* and is paid in
input torque.  Harmonic drive no-load starting torque is specified at the input for
exactly this reason.  §5's older "a couple of Nm at the output" heuristic implies
0.025 Nm at the rotor, which no size-25 drive will meet, and it is what made a healthy
J1 look like it was binding for most of a session.

### Two consequences for tuning

**`maximum_torque` must clear breakaway or nothing moves at all.**  A sweep at
`--max-torque 10` (under the ~18 Nm output-frame breakaway) returned steady-state error
equal to the full step on all 15 points — the joint never moved, and every gain looked
identical because none of them did anything.

**Residual error is friction/kp, not softness.**  Once it does move, the joint stops the
moment `kp x error` drops below breakaway, so `sse x kp` is constant across the sweep and
estimates the friction directly:

| kp | sse | sse x kp |
|---|---|---|
| 12 800 | 0.00110 rev | 14.1 Nm |
| 25 600 | 0.00058 rev | 14.8 Nm |
| 51 200 | 0.00031 rev | 15.9 Nm |
| 102 400 | 0.00012 rev | 12.3 Nm |

Raising `kp` only *divides* the deadband.  At the N²-scaled `kp = 25600` the joint parks
**12.9 arcmin** from target — twice J1's 6 arcmin budget — with zero overshoot, because
friction is doing the damping.

### Integral action is not optional here

`ki` removes the deadband outright.  Same kp/kd, same 0.002 rev step:

| `ki` (`ilimit` 25) | resting error |
|---|---|
| 0 | 12.88 arcmin |
| 10 000 | 3.65 arcmin |
| **30 000** | **0.68 arcmin** |
| 100 000 | 0.68 arcmin — no further gain |

Stock moteus ships `ki = 0` and `ilimit = 0`.  On a harmonic-drive joint with an arcmin
spec, leaving them there gives up an order of magnitude of accuracy for nothing.  Set
`ilimit` at or above the breakaway torque in the controller's current frame, or the
integrator cannot reach far enough to break stiction.

---

## 5. Diagnostics worth running

**Breakaway torque.** Ramp open-loop torque until the output moves.  A healthy unloaded
harmonic drive should break away at a couple of Nm at the output.  J1 measured
**0.2–0.5 Nm at the rotor = 16–40 Nm at the output**, which indicated binding — it was
mechanical, and had to be fixed before any tuning was meaningful.  Worth measuring on
each geared axis as an acceptance check.

**Probe breakaway from several rotor positions and keep the minimum.**  Harmonic-drive
stiction varies strongly with position, so one probe is not a measurement.  On J1 the
same drive read 16 Nm at one position and would not move at all under 28 Nm at another,
about 40° away.  A single site can be off by 2x in either direction.

**Check the fault register before believing any open-loop reading.**  See §7 — a
faulted controller reads as infinite stiction.

**Watch bus voltage during tuning.** Stream `Register.VOLTAGE` and abort above ~28.5 V.
Trips the test instead of the power supply.

**Torque saturation masks kp.**  If `kp x step > maximum_torque`, the move is
torque-limited and raising kp does nothing except add `kd` damping — rise time gets
*worse*.  J1 bare showed the knee at kp=4 for a 0.25 rev step at 0.5 Nm.  Check for
saturation before concluding a gain is too low.

---

## 6. moteus API gotchas

- **`conf get` returns a bare value with no trailing `OK`.**  `Stream.command()` waits
  for `OK` and will hang forever.  Use `command(..., allow_any_response=True)`.
  `conf set` and the `d` commands *do* return `OK` and work normally.
- **`conf enumerate` needs line-by-line reads.**  `allow_any_response=True` returns only
  the first chunk; read with `readline()` until `OK` (2095 keys on this firmware).
- **Config changes are RAM-only until `conf write`.**  A power cycle silently reverts
  them.  `moteus_tool --calibrate` does its own `conf write`, which will also persist
  whatever else happens to be staged at that moment — check `servopos` before
  calibrating, or you can end up with `nan` limits in flash.

---

## 7. Three failure modes that all look like a seized transmission

Measured on J1 on 2026-08-14 while attempting the post-attachment tuning in §4.  An
open-loop torque ramp that produces no motion has at least three distinct causes, and
**position and velocity alone cannot tell them apart.**  Always stream `Register.Q_CURRENT`
alongside position — the current is what separates them:

| | q current | cause |
|---|---|---|
| fault 39, outside limit | ~0 A | no torque ever reaches the motor |
| binding | high, no motion | torque is real, output will not move |
| inverted direction | high, moves wrong way | torque is real and pushes backwards |

### Fault 39 masquerades as infinite stiction

`servopos.position_min/max` were ±1.0 while the rotor sat at **+1.85 rev** — left there
by earlier bare-motor spinning, which is unbounded precisely because it is bare.  Every
`set_position` call then faulted **39 (outside limit)** and commanded zero torque.

The failure is silent in the obvious telemetry.  A torque ramp to 0.70 Nm rotor
(56 Nm at the output) reported *zero motion at every step*, which reads as a completely
seized drive.  Only `mode=1 fault=39` and `q ≈ 0 A` show what is happening.

So: **`d stop` does not clear this, and neither does re-running the ramp.**  Clear
`servopos` to NaN for the duration of any open-loop probe, exactly as `control.py` does
before homing.  This will bite on every axis, because the bare-motor stage of §4 is what
parks the rotor outside the window in the first place.

### Do not judge direction from a breakaway transient

A binding drive winds up elastically and can recoil either way on release, so the
position jump at breakaway is not a direction measurement.  Use **sustained rotation**:
hold a torque above breakaway for a couple of seconds and read mean velocity.

### phase_invert is diagnostic, even though it is not the fix

§1 says not to fix a direction inversion by hand-editing `motor.phase_invert`, and that
stands.  But flipping it *in RAM* is a cheap, reversible way to prove where the fault is,
because the two outcomes are unambiguous:

| `phase_invert` | result on J1 | meaning |
|---|---|---|
| 1 (flash) | 12.73 A → −0.97 rev/s | efficient commutation, backwards |
| 0 | 12.72 A → −0.01 rev/s | wrong commutation: current in, heat out, no torque |

Identical current with no motion is the signature of *wrong commutation*, not of a
mechanical problem.  So if flipping the flag kills the torque, the flag was already
right and the inversion lives in the offset table's absolute phase.  Confirmed on J1 by
shifting all 64 `motor.offset.N` by π in RAM, which restored the correct direction at
the same current — a diagnosis, not a repair.  **Recalibrate bare; do not ship a
hand-patched offset table.**

Read the offset table back with `conf get motor.offset.N` and compare it against the
`moteus-cal-*.log` files to find out which calibration is actually live.  On J1 flash
matched the newest log exactly, which is what ruled out "the calibration changed" and
pointed at the mechanical work instead.

---

## 8. Verify the encoder tracks the rotor before trusting anything else

**This is the first check on a new axis, before calibration.**  Every other diagnostic
in this file — direction, breakaway, gains — reads position and believes it.  When the
encoder magnet is not rigidly coupled to the rotor, that reading is fiction, and the
symptoms imitate a catalogue of mechanical faults the machine does not have.

Measured on J1 on 2026-08-14, bare motor, drive removed:

```
python3 src/tune.py --id 1 encoder     # de-energized, turn the shaft by hand
```

The rotor was turned a full revolution each way.  The encoder registered **0.18°**.

### What it imitates

| symptom seen on J1 | what it actually was |
|---|---|
| breakaway 16 Nm at the output, then locked at 40 Nm | commutation error, varying as the magnet slipped |
| torque direction inverted, 8 consistent trials | offset happened to sit near half a pole |
| bare rotor needing 0.29 Nm and jumping the wrong way | rotor detenting and pole-slipping, not friction |
| bare recalibration never fixing the inversion | each run is a snapshot, valid until the next slip |

None of these are transmission faults.  The HD-25 was suspected for most of a session
and was never implicated — the identical behaviour reproduced with it off the motor.

### The tell in the calibration logs

Two calibrations of the same **bare** motor, compared index by index:

```
per-index difference, wrapped:  mean -2.1514 rad,  sd 0.1473
ripple about own mean:          0.445 rad  vs  0.317 rad   (same shape)
```

A near-constant difference with the ripple shape preserved means the table was not
*corrupted*, it was **displaced** — the whole curve slid.  At 7 pole pairs, 2.15
electrical rad is **17.6° of mechanical movement between encoder and rotor** between
two runs.  A rigidly mounted magnet gives two tables that agree closely.

`fit_metric` will not catch this.  Both J1 runs came back at 23.2 and 24.0, under the 30
that makes moteus re-optimize — each calibration is internally consistent.  It describes
a real geometry; just not the same one twice.

So: **compare a fresh calibration against the previous log before accepting it.**  A
large constant shift on a motor that has not been apart means the magnet is moving.

### Distinguishing it from a seized rotor

Both give a bare motor that will not turn under torque.  Turn the shaft by hand with the
motor de-energized:

- **turns freely, notchy at low speed** — that notchiness is cogging, the rotor magnets
  passing the stator teeth.  The rotor is fine; if position does not follow, the fault is
  the encoder coupling.
- **stiff, gritty, or immovable** — bearing or mechanical seizure.

### The fix is mechanical

Nothing downstream compensates for it.  Not calibration, not `phase_invert`, not
`motor_position.sources.0.sign` — that last one changes the sign of the reference, not
whether the reference moves, and applying it here would have buried the fault under a
second wrong assumption.

### mj5208 magnet mounting — the step that was missed

The mj5208's axle is steel and protrudes a few mm past the stator, so the diametric
magnet **sticks to it on its own and feels secure**.  That is the trap.  The attraction
is rotationally symmetric about the axis: it retains the magnet axially and does
essentially nothing to hold its *angular* position.  Only friction resists rotation, and
rotor acceleration overcomes it.

mjbots is explicit — magnetic attraction alone *"will definitely not work"*, and
*"no slipping is permitted whatsoever ... adhesive will be required at each junction
between the magnet and the rotor."*

| | spec |
|---|---|
| adhesive | cyanoacrylate **gel** or epoxy — gel so it does not wick into the bearing |
| press fit | discouraged, "can be problematic" |
| lateral | centred on the axis of rotation; off-centre shows up as offset-table ripple |
| air gap | **~2 mm** optimal, 1.5–2.5 mm good, 0.5–8 mm degraded |
| controller | its mount must be rigid too — the no-slip rule applies to the board vs the stator, not just the magnet vs the rotor |

**A successful calibration does not prove the magnet is bonded.**  mjbots notes an
unbonded magnet *can* fail loudly (`CAL timeout`, "encoder not an integral multiple of
phase") — but it can also pass and just behave badly, which is what happened here: both
J1 runs reported success with `fit_metric` in normal range.  The hand-turn test is the
evidence; the calibration result is not.

Sources: [debugging moteus calibration failures](https://blog.mjbots.com/2024/05/23/debugging-moteus-calibration-failures/),
[mj5208 product notes](https://blog.mjbots.com/2020/12/30/new-product-day-mj5208-brushless-motor/),
[GL80 ring magnet mounting](https://blog.mjbots.com/2025/01/23/mounting-the-rls-32mm-ring-magnet-to-a-gl80-motor/).

Re-seat and re-bond the magnet, let it cure fully, then recalibrate and re-run `encoder`
before going on.  **Check all six motors** — if J1 was assembled this way, the others
likely were too, and finding it now beats finding it after J2 is inside the shoulder.

---

## J1 state as of writing

Calibrated bare (`Kv 303.97`, `resistance 0.0538`), direction verified correct,
`max_voltage 30` / `max_velocity 50` / `servopos ±1.0` / `kp 4.0` / `kd 0.05`,
`rotor_to_output_ratio 1.0`, all written to flash.

### 2026-08-14, HD-25 II attached — root cause: encoder magnet not coupled to rotor

Attempted §4 steps 7-12 with the drive bolted on and the output bare and free.  **No PID
tuning was done and nothing was written to flash.**  The live calibration is still the
bare one above.

The session chased two apparent faults for most of its length before finding that both
were symptoms of one:

- **breakaway 16 Nm at the output**, position-dependent, later **locked at 40 Nm / 18 A**
- **torque direction inverted**, eight consistent open-loop trials (`+0.45 Nm → −4.50 rev`)

Both reproduced with the drive **off the motor**, which cleared the HD-25 entirely.  Bare,
the rotor needed 0.29 Nm to move — 10x the 0.03 Nm recorded above — and jumped *against*
the commanded torque, with deflection rising smoothly with torque before a sudden slip.
That is a rotor detenting in a magnetic pocket and pole-slipping, not friction.

**The encoder registered 0.18° while the shaft was turned a full revolution by hand**
(motor de-energized, 6938 samples over 75 s, largest step 0.0004 rev).  The shaft turned
freely and felt notchy at low speed — that notchiness is cogging, so the rotor was
genuinely rotating.  The magnet is not coupled to it.

Corroborated in the calibration logs: the two bare runs differ by a near-constant
**−2.15 rad** (sd 0.147) with ripple shape preserved — a displaced table, not a corrupt
one, and 17.6° of mechanical slip at 7 pole pairs.  Both runs have `fit_metric` ≈ 23-24,
comfortably under moteus's re-optimize threshold of 30, so nothing flagged it.

**Fix is mechanical and inside the motor** — re-seat and re-bond the magnet on the rotor
shaft end, centred over the sensor at the datasheet air gap.  Then §4 from step 2.

### 2026-08-14, resolved — magnet bonded, motor healthy

Magnet glued to the axle per the spec above.  Verified before touching the drive:

| | before bond | after bond |
|---|---|---|
| shift between two consecutive bare calibrations | −2.1514 rad (17.6° mech) | **+0.0373 rad (0.31°)** |
| scatter (sd) around that shift | 0.147 | 0.044 |
| torque to turn the bare rotor | 0.29 Nm, jumped *against* the command | **0.10 Nm → 5.1 rev/s, both directions** |
| direction | inverted, 8/8 trials | **+torque → +position** |
| `Kv` | 303.97 / 302.66 | 285.90 / 289.67 |

The cleanest discriminator is the **shift against the scatter**.  Before, the constant
shift dwarfed the per-index scatter 15:1 — a rigid-body displacement.  After, the shift
is *smaller* than the scatter (0.037 vs 0.044), i.e. run-to-run noise with no
displacement left in it.  `tune.py caltable --compare` reports both.

`Kv` moved ~5% between the two eras and is now repeatable to ~1.3%.  Kv is derived from
position against voltage, so a slipping magnet corrupts it too — worth treating a Kv
that will not reproduce as another symptom.

J1 electrical is now good.  Remaining before tuning: refit the HD-25 and re-measure
breakaway, which has never been validly measured on this joint — every previous number
was taken through a bad position reference.

Two wrong diagnoses were recorded and withdrawn along the way, both because position was
trusted before it was verified: that the HD-25 was binding (it was never implicated), and
that the encoder read *backwards* and wanted `motor_position.sources.0.sign -1` (it does
not read backwards; it barely reads at all, and that change would have buried the fault
under a second wrong assumption).  Hence the new step 2 in §4.
