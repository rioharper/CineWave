# Motor Commissioning Notes

Derived from bringing up **J1 · Base** (motor id 1, mj5208 + moteus r4.11 + HD-25 II
80:1) on 2026-08-14.  Everything here was measured on real hardware unless marked
*inferred*.  **J1, J2 and J3 are complete through §4 steps 0-12** — bare-motor stage,
drive attached, breakaway measured and PID tuned.  J1 was tuned **with the rest of the arm
on it**, which makes it the first joint commissioned against a real travel limit rather
than a free flange; §4c exists because of it.  Step 13, the travel survey, is
outstanding on all three.  **J4 is complete through §4 step 11**, capstan fitted and
tensioned, everything still in RAM — its magnet was found bonded but misaligned
(Finding 17), re-seated, and now carries the cleanest offset table on the machine.
**J5 is complete through §4 step 12** — capstan fitted, commissioned with J6 hanging on it
as its real load, and persisted to flash.  It is the first joint taken through the capstan
stage against the load it will carry, and the first commissioned **without a hard stop to
reference** (§4c, corrected).  **J6 has run §4 steps 0-6
but is NOT accepted** — direction, magnet and offset table all passed and are persisted to
flash, but its winding resistance climbed 32% across four calibrations and is unexplained
(Finding 32), and the step 2 hand-turn test was substituted rather than run.  Steps 7-8 are
no-ops there: it is direct drive, so the ratio is 1.0 and stays there.

### 2026-08-16 — all six axes moved into `JOINT_DEFS`, and J4 is the gate

The wrist is now **fully bolted on**, and `STAGED_JOINT_DEFS` is empty: `config.py`
declares and `control.py` commands all six joints for the first time.  Two things that
follow, and the first one stops the arm dead until it is done.

**J4's commissioning is not in flash, and the power cycle already took it.**  §4 step 12
was never run, so the controller is carrying `rotor_to_output_ratio` **1.0** against the
0.2 `config.py` now declares, with `kp` 4 / `kd` 0.05 in place of the rescaled 100 / 1.25.
That is exactly the deadlock the J4 entry predicted when it was moved down to the staged
list on 2026-08-15 — and now that J4 is back in `JOINT_DEFS`, the gear-ratio preflight
refuses to command **any** joint on the arm, J1-J3 included, until it is resolved.  This
is the preflight working.  Re-apply the measured numbers, verify, then `conf write` with
`servopos` NaN.  Nothing needs re-*tuning*; every value was measured and is recorded in
J4's section below.

**Do not use `tune.py ratio` for that re-apply.**  It sets the ratio and `servopos` in the
same breath from arguments computed beforehand, which is precisely the Finding 25 trap —
the ratio change moves the position reference by a whole number of rotor turns, so a
window computed before it brackets nothing after.  Set `servopos` NaN first, set the
ratio, read the pose back, *then* stamp.  J5's section records the sequence that works.

**And J4 is no longer the joint it was tuned on.**  Its own section states the sweep was
skipped because "J5 and J6 are not fitted, so the inertia is a fraction of what this joint
carries in service."  They are fitted now.  `kp` 100 is an N²=25 rescale that section
calls "a starting point, not a tuning", and it now faces the whole wrist.  Two consequences
are open rather than closed: a loaded `sweep`, and a re-measurement of
`hard_stop_to_center` — 0.1715 was found by driving a **bare** output into a compliant
Dyneema stop, and "how far the motor pushes into the stop" is the entire content of that
number.  See Finding 36 for the third consequence, which was the speed limits.

Four regimes now, not two.  J2 is high-friction, J3 is low-friction, and J4 is the first
**low-reduction** joint — where a 5:1 capstan divides encoder error by 5 instead of 80, so
sensor quality reaches the output for the first time.  **J6 is the limiting case: no
reduction at all**, so encoder error reaches the output undivided and its 0.576° table
lands at 34.6′ — the worst output-referred error on the machine, from one of its cleanest
tables.  Rules calibrated on the harmonic-drive joints should be checked against all four
axes before being carried across, and an accuracy budget least of all.

The two tuned joints landed in different regimes, and the contrast is the most useful
thing in this document: J2's HD-25 II breaks away at 0.26-0.32 Nm at the rotor, J3's
HD-17 at 0.02-0.07 Nm.  Rules calibrated on J2 — the breakaway uniformity gate (§5), "integral action is not optional" (§4b), a portable `ki` (J3 below) — each failed on J3
in the direction low friction predicts.  **Check which regime a joint is in before
carrying a number across.**

---

## 0. Host-side CAN — do this once

The Waveshare 2-CH CAN FD HAT is **Mode A**: two MCP2518FD on *separate* SPI buses
(`can0` = spi0.0 / nINT **GPIO25**, `can1` = spi1.0 / nINT **GPIO24**), 40 MHz oscillator.
Verified by probing — spi0.1 returns `ENODEV`.

Persisted in `/boot/firmware/config.txt` and `/etc/systemd/system/can-bringup@.service`.

### Corrected 2026-08-15 — `can1`'s interrupt was declared on the wrong pin

`config.txt` originally gave `can1` `interrupt=16`.  **GPIO16 is not connected on this
HAT.**  The MCP2518FD's nINT is active-low and level-triggered, so an unconnected pin
resting at its internal pull-down reads as permanently asserted — the kernel called
`mcp251xfd_irq` 100000 times, got `IRQ_NONE` every time, and disabled the line:

```
irq 186: nobody cared (try booting with the "irqpoll" option)
Disabling IRQ #186
```

The interrupt count freezing at exactly **100001** in `/proc/interrupts` is the tell.

This never presented as a CAN error.  `ip -details link show can1` reported
`ERROR-ACTIVE` with `berr-counter tx 0 rx 0` and correct sample points throughout, and
the motor answered normally — it was just **~94 ms per query against `can0`'s 0.85 ms**,
because with no interrupt the driver only advances when something else pokes the SPI bus.
Same signature as the bit-timing trap below, different cause.  See Finding 16.

To identify the pin without a schematic, use the working channel as a template: configure
a candidate as input with a **pull-down** and see whether something external still holds
it high.  GPIO25 does (chip driving nINT deasserted), GPIO16 does not, GPIO24 does.

```
pinctrl set 24 ip pd && pinctrl get 24     # "hi" under a pull-down = wired to nINT
```

**Any channel that has never carried load should have its interrupt count checked before
it is trusted** — a stalled or suspiciously round count in `/proc/interrupts` is the only
place this fault is visible.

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

### When the calibration itself FAILS, read the resistance before the error string

Added 2026-08-16 after J5.  A failing calibration names the encoder:

```
Error(s) calibrating: ['encoder not an integral multiple of phase, 0.164 > 0.1',
                       'excessive error in curve fit |1.313| > 0.8']
```

That check compares the encoder against the phases and **can only name one of the two**.
On J5 the encoder was fine and a motor phase lead was loose.  Two free diagnostics
separate them, and neither needs any hardware:

- **`motor.resistance_ohm`, against that motor's own history.**  It is measured at the
  start of every calibration, before the stage that fails.  J5's six healthy runs sit at
  **51.27 ± 0.43 mΩ**; with the lead loose it read 54.70 and 54.32 — seven to eight sd
  out, and agreeing with each other.  Re-seating the lead put it back.  Two prior runs are
  enough to establish the scatter, which is another reason §4 step 4 asks for two.
- **Run the failing calibration twice.**  A geometric fault *reproduces* — J4's misaligned
  magnet gave 11.71° three times to four significant figures.  J5's failure went
  0.164 → 0.276 and its fit error 1.31 → 2.83, and a number that doubles between
  consecutive runs is something making and breaking, not a geometry.

Sensor telemetry contributes nothing here: `aux1` reported `spi active=True,
checksum_errors=0` throughout, because a degraded gap still returns a well-formed angle.
A clean sensor readout is not evidence against a sensor fault.

**A failed calibration is destructive.**  `--calibrate` writes flash as it goes, so each
failure leaves the controller worse than it found it — after three, J5 sat at
`motor.poles = 2` with all 64 `motor.offset.N` zeroed, which is §7's "current in, heat
out" case waiting to happen.  Treat the axis as undrivable until a calibration succeeds,
and do not restore an old table to make it look healthy meanwhile.  See Finding 31.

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

**`max_velocity` is in the CONTROLLER's frame, so §4 step 8 changes what it means.**
Set here, at the bare stage, 50 is 50 *rotor* rev/s.  The moment `rotor_to_output_ratio`
lands it becomes 50 *output* rev/s — 4000 at the rotor through 80:1, which is no
protection at all.  **J1, J2 and J3 are all still carrying it**, so this has been inert
on them since the day each ratio was set (Finding 28).  Restate it with the ratio:

| joint | N | `max_velocity` for 50 rotor rev/s |
|---|---|---|
| J1-J3 | 80 | **0.625** |
| J4-J5 | 5 | **10** |
| J6 | 1 | 50 |

And it is a derate, not a clamp: torque falls linearly from `max_velocity` to zero at
`max_velocity + servo.max_velocity_derate`, which ships at **2.0**.  Confirmed on J4 —
at 4x over the limit with the stock derate the joint kept 92.5% of its torque and the
fault register stayed clean.  Treat it as a soft backstop and keep the real speed limit
in `config.py`.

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
| J3 · Elbow | 3 | 80 (HD-17 — verified off the label 2026-08-14) | 0.0125 |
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

### Resolved 2026-08-15 — config.py is in joint units, and startup enforces it

`src/config.py` used to declare `gear_ratio` and do this reduction **in Python**, with
limits in *motor* revolutions, which would have stacked with the controller-side ratio.
It now declares **joint units throughout and applies no reduction**.  `gear_ratio`
remains, but only to verify the controller, to check a joint's torque demand is
reachable, and for display — it never scales a command.

`control.py` runs a **gear-ratio preflight** before energizing anything: it reads
`motor_position.rotor_to_output_ratio` from every configured joint and refuses to run if
any disagrees with `1/gear_ratio`.  An uncommissioned axis still at the firmware default
of 1.0 is caught by name:

```
J2 · Shoulder: controller has rotor_to_output_ratio 1, config expects 0.0125
(gear_ratio 80). Every position, velocity and torque command would be 80x too
small. The controller is still at the firmware default, i.e. the axis has not
been commissioned.
```

So the ordering constraint is now enforced rather than remembered: **commission the axis
first, or the software will not drive it.**

The conversion has one trap worth knowing if you add a joint.  Four of the six joints
used to inherit `DEFAULT_VELOCITY_LIMIT` / `DEFAULT_ACCEL_LIMIT`, and a joint-unit
default is only meaningful for one reduction — 4.0 rev/s is a sane bare-motor speed and
a violent 80:1 joint speed.  Every joint now declares its own explicitly, the defaults
were made deliberately too slow to be dangerous, and `tests.py` asserts no joint
inherits one.

---

## 4. Order of operations, per joint

0. **Confirm `rotor_to_output_ratio` is 1.0 before anything else.**  A controller
   that arrives with the ratio already set makes every bare-motor reading come
   back in output units, and the failures are silent rather than loud — see the
   note below.  J2 shipped with `0.0125` already on it; J3 shipped with `0.02`.
   **Two of the three controllers opened so far arrived with a non-unity ratio,
   so treat this as the expected case, not the exception.**  Read `servopos` and
   `servo.max_voltage` at the same time — J3 also arrived with a stale
   `[-0.1, 1.5]` window and the stock 46 V ceiling (§2, §7).

   **Read the gains too, not just the limits.**  Four controllers, four different
   preconditions wrong, no two the same key — J5 arrived with
   `servo.pid_position.kp = 15` left from an unrelated project.  A stale gain is
   worse than a stale limit because it does nothing at all until a position loop
   closes, and then it multiplies: the N² rescale at step 11 would have taken it
   to 375 instead of 100, and nothing in the sequence would have said so.  The
   cheapest form of this step is `moteus_tool -t N --dump-config` diffed against
   a sibling controller, which is how J5's was found.
1. Motor **bare** — nothing attached to the shaft
2. Verify the encoder tracks the rotor: `python3 src/tune.py --id N encoder` (§8).
   Before calibration — calibration cannot detect a reference that moves, and
   everything after this step believes the position reading.
3. `moteus_tool --target N --calibrate`
4. Compare the new offset table against the previous `moteus-cal-*.log`.  A large
   near-constant shift on a motor that has not been apart means the magnet moved (§8).
   With no previous log for that controller, **run the calibration twice and diff the
   two runs** — that is the same evidence and does not need history (§8, J2).
5. Verify direction open-loop: `+torque → +position` — `tune.py --id N check --bare`
6. `conf set servo.max_voltage 30`, `servo.max_velocity 50`
7. Attach the transmission
8. `conf set motor_position.rotor_to_output_ratio <1/N>`
9. Set `servopos.position_min/max` in output rev
10. Re-run `tune.py --id N check` — breakaway must be under ~4 Nm at the output
11. Rescale PID by N², tune from there — `tune.py --id N sweep`
12. `conf write`
13. On the arm, with the links attached: measure the joint's real travel and place
    its zero mark — `travel.py --id N survey` (§9).  Steps 9 and 12 leave `servopos`
    at a bench window for a bare output flange, which is not the joint's travel; this
    is what replaces it.  On J4/J5 homing does the same job from the hard stop instead.

### A leftover gear ratio makes the encoder test lie

Step 0 exists because `tune.py encoder` reads `Register.POSITION` and passes on
0.5 rev of span.  `POSITION` is in whatever frame the controller is currently
using, so with `rotor_to_output_ratio` still at `0.0125` a full hand turn of the
rotor reports **0.0125 rev** — and the test throws `ENCODER NOT TRACKING`, which
is §8's magnet-slip verdict, on a perfectly healthy motor.

J2 arrived with the ratio already set and would have failed this way.  The
failure is indistinguishable from the real thing by its output alone, and the
real thing is expensive to act on (disassemble the motor, re-bond the magnet,
wait for cure).  **Read the ratio back before believing an encoder failure.**

The same frame applies to the probe torques and to `servopos`, so this is worth
checking once at the top rather than per-command.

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

### Breakaway is the floor, not the cost — an HD-25 II's drag climbs with speed

Measured 2026-08-15 on J1 and J2, both bare flanges, closed-loop velocity, steady
current at each speed:

| output speed | J1 | J2 |
|---|---|---|
| 5.5°/s | 32 Nm | 30 Nm |
| ~11°/s | 41 Nm | 38 Nm |
| 21.8°/s | 54 Nm | 51 Nm |
| ~44°/s | 68 Nm | 70 Nm |

`T ≈ 30 + 0.9 × (deg/s)` at the joint, and **the two joints agree within 5% at
every point** — so this is the drive's own characteristic, not a fault on
either.  Extrapolated to zero speed it gives 30 Nm, which is the same thing
§4b's breakaway probes measure (J2 21-26, J1 24-32).

**Breakaway therefore tells you the intercept and nothing about the slope.**
That matters because every torque budget on this machine was set against
breakaway:

| this joint runs at | drag | left of a 60 Nm design torque |
|---|---|---|
| 9°/s (J1, J2) | 38 Nm | 22 Nm |
| 18°/s | 47 Nm | 13 Nm |
| **36°/s** | **63 Nm** | **nothing — drag exceeds the budget** |

J1 was briefly configured at 36°/s during its travel survey and was running
with no torque margin at all, which is what made the jog hitchy and drew
30 A.  **Budget against drag at the speed the joint actually runs**, and treat
a velocity limit as a torque decision rather than only a speed one.

The measurement needs no disassembly: command a constant velocity, read steady
current, multiply by Kt (0.0284 Nm/A here) and by N.  Do it under 48 °C or the
controller's own derating (§ below) confounds it.

### J1 is direction-asymmetric where J2 is not, and only in the speed term

Same measurement, both directions, J1 bare flange:

| output speed | + | − | ratio |
|---|---|---|---|
| 2.2°/s | 25.1 Nm | 28.1 Nm | 1.12x |
| 4.5°/s | 31.7 | 36.4 | 1.15x |
| 9.0°/s | 41.4 | 49.9 | 1.21x |
| 18.0°/s | 54.4 | 67.8 | **1.25x** |

J2 is symmetric to 1.02-1.05x at every one of these speeds.  Fitting each J1
direction separately is what makes it diagnosable:

```
  +   T = 22.9 + 1.806 x (deg/s)
  -   T = 24.8 + 2.464 x (deg/s)

  intercept  1.08x  -- near symmetric, and both match J2's 21-26 Nm breakaway
  slope      1.36x  -- the anomaly
```

**The static term is normal and symmetric; the speed-dependent term is 36%
higher in one direction.**  That rules out the mechanical explanations, because
grease and preload are direction-blind — they do not care which way the output
turns.  A loss that scales with speed *and* reverses with direction is what a
**commutation phase error** does: torque per amp goes as `cos(delta -+ phi_lag)`
with the lag growing with speed, so a fixed offset costs in one direction and
pays in the other.

Worth recording alongside it: **J1 is the only joint carrying
`motor.phase_invert = 1`** — J2, J3 and J4 are all 0 — and it is the only joint
showing this.  §1 records that flag as "not a fault, just a different winding
order", which may need revisiting.

The cost is real at operating speed.  Against a 60 Nm design torque at 9°/s,
J1 has **19 Nm of useful torque one way and 10 Nm the other.**

**RESOLVED — the commutation offset is wrong by ~0.27 rad electrical.**  §7's
technique settles it: shift all 64 `motor.offset.N` by a constant **in RAM** and
re-measure.  The asymmetry tracks the shift monotonically, passes cleanly
through 1.00x at −0.30 rad and inverts beyond it, which no mechanical cause can
imitate:

| shift, rad elec | + | − | ratio |
|---|---|---|---|
| −0.60 | 71.6 Nm | 56.5 Nm | 0.79x |
| **−0.30** | **56.4** | **56.3** | **1.00x** |
| 0.00 | 51.7 | 65.6 | 1.27x |
| +0.20 | 49.8 | 74.5 | 1.50x |

Re-running at half speed gives the same −0.23 to −0.30 rad, and a
**speed-independent** correction means a fixed offset rather than an encoder
lag: 0.27 rad elec = **2.2° mechanical** at 7 pole pairs.  The lag every joint
has is only what turns that fixed error into a direction-asymmetric one.

**The repair is a bare recalibration (§1), so it needs the drive off.**  Do not
ship the hand-patched table — §7 says so and it still applies; the shift was a
diagnosis, not a fix.

**And note what did not catch it.**  `caltable` measured J1 at 1.08° harmonic
content and passed it, because total RSS over k=1..7 is ripple *about the mean*
and a constant offset moves the mean.  Every §8 check — hand-turn span,
run-to-run slip diff, harmonic gate — looks at the table's shape and never at
its absolute phase.  Driving the joint both ways and comparing is the only thing
here that sees it.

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

### What ports between joints is `ki/kp`, not `ki` — three joints agree, one does not

Added 2026-08-16 after J6.  The header of this file lists "a portable `ki`" among the rules
J2 taught that J3 then broke, and that stands — but the quantity was wrong.  Tune `ki`
against `kp` and three of the four tuned joints land in the same place, across a 80x range
of reduction and a 200x range of friction:

| joint | reduction | `kp` | `ki` | **`ki/kp`** |
|---|---|---|---|---|
| J1 · Base | 80:1 | 25600 | 25000 | **0.98** |
| J2 · Shoulder | 80:1 | 25600 | 30000 | **1.17** |
| **J6 · Roll** | **1:1** | **4** | **4** | **1.00** |
| J3 · Elbow | 80:1 | 12800 | 2500 | 0.20 |

J6 is the strongest test of this available on the machine, because at N=1 there is no N²
rescale to launder a wrong number through — `ki = 4` is `ki = 4` at the rotor and at the
joint.  It was found by sweep, not by porting, and it landed on the ratio anyway.

J3 remains the exception, and in the direction its regime predicts: it is the low-friction
joint, so it has the least deadband to integrate away and reaches its spec with a fifth of
the integral action.  **So the rule is `ki ≈ kp` unless the joint is unusually free, and
J3 is the standing reminder to check which regime you are in before carrying anything
across.**  `tune.py ki` prints `ki/kp` beside every point for this reason.

---

## 4c. Every procedure above assumes a flange that can turn forever

Added 2026-08-15, when J1 became the first joint to reach §4 step 7 **carrying
the arm**.  J2 and J3 were commissioned with the output bare, unloaded and free
to rotate without limit, and that is stated in both their sections as the
condition that makes their numbers comparable.  It is also, silently, the
condition the *tooling* was written under.

Three stages walk the joint a long way and none of them put it back:

| stage | movement, at an 80:1 output | in one direction? |
|---|---|---|
| `check` direction gate | ±9° | no, it probes both ways |
| `check` breakaway, 3 sites | up to +9° per site | **yes** |
| `sweep`, 15 points at the default amplitude | **54°** | **yes** |

`_step` commanded `start + amplitude` and never returned, so N same-signed
points drift N × amplitude.  On a bare flange all of this is free.  On the arm
it is how the machine gets driven into its own structure.

### A soft bound is worse than a hard one, not better

J4 stops against a hard stop, which holds a joint that drives into it and which
homing uses as its reference.  J1-J3 have no stop: they run out of travel
against cable and interference, which neither hold the joint nor produce a
reading that says the limit was reached.  **Nothing on the machine will stop a
probe that walks too far**, and nothing in the telemetry will say it happened.

#### Corrected 2026-08-16 — J5 is not in J4's category

This section used to say "J4 and J5 stop against hard stops".  **J5's travel is
bounded by its cables**, established by the operator at the machine, who also
distinguishes it from J1-J3: it is not the cable-wrap failure those three have.
What it is not, either, is a machined stop that can be driven into and used as a
reference.  Two consequences, and the first is the expensive one:

- **Do not run `homing.py --id 5 --measure`, or any powered stop-seek, until
  somebody has decided what J5 homes against.**  The seek drives at
  `homing_max_torque` until a sustained stall confirms "contact" — and both
  `config.py:322` and `homing.py:124` still carry **3.0 Nm** for J5.  That is
  2.5x the 1.2 Nm validated on J4's Dyneema, and it would be aimed at cables.
  The number was never measured; it is the placeholder J4's was replaced from.
- **Move it slowly, and know which knob does that.**  §2's `max_velocity` is
  regen protection, not travel protection — 10 output rev/s is **3600°/s at the
  joint**, so it will not keep anything off the cables.  Slowness has to come
  from the commanded velocity limit.  J5 was commissioned at 0.1 joint rev/s.

J5 reached step 12 without seeking a stop at all: hand-parked at its mechanical
centre, `servopos` stamped around the parked pose, everything referenced to that.
Its section below records the sequence.  **Step 13 as written does not apply to
it** — `travel.py survey` and `homing.py` both want a reference this joint does
not have.

### `--max-excursion`

Every motion path in `tune.py` now measures itself against the pose its stage
started in and aborts past a budget in degrees at the joint:

```
python3 src/tune.py --id 1 --max-excursion 7 check --reduction 80
```

The budget defaults to **half the joint's travel from `config.py`** — surveyed
where a survey exists, declared where it does not — so the default is not
"unbounded".  `--max-excursion 0` disables it, the same escape hatch
`caltable --max-harmonic-deg 0` has, and `--bare` is exempt because nothing is
attached to hit anything.

Three things change beyond the abort, and the first is the one that matters:

- **the probes are re-sized to fit the budget, not merely caught by it.**  A
  probe that aborts has told you nothing about the joint; a probe that was short
  enough to finish has.  The direction gate takes half the budget and refuses
  outright if that leaves it less than the `PROBE_MOVE` that counts as motion at
  all — at which point the honest answer is that this axis has to have had its
  direction proven bare.
- **the breakaway sites alternate** either side of the anchor instead of walking
  one way, so three distinct positions cost one nudge of travel rather than
  three.
- **`sweep` alternates the sign of its step**, as `ki` already did.  It costs a
  little comparability — consecutive points approach from opposite directions
  and friction is not perfectly symmetric — which is much the cheaper price.

### What a capped breakaway measurement is not

§5 says to probe from several rotor positions and keep the minimum, because
harmonic-drive stiction varies strongly with output angle — on J1 the same drive
read 16 Nm at one position and would not move under 28 Nm about 40° away.

**A joint capped to a few degrees cannot sample that.**  The sites remain
independent in *rotor* angle, which is what the cogging-dominated regime of §5
needs, but the uniformity figure now means "uniform over ±3.5°" rather than
"uniform over the revolution".  `check` prints the span it actually spread over
and records it as `site_span_deg` beside the spread, because a uniformity number
without the angles it covers is not a measurement.  Read the two together.

### `check` used to leave the firmware limits off

It clears `servopos` to NaN for the probes, which §7 requires — a rotor parked
outside a stale window faults 39 on every command and reads as infinite
stiction.  It then left them cleared, which is correct when the next thing you
do is more probing and wrong when the next thing is `sweep` closing a position
loop with no firmware limit under it.

It now restores them, **conditionally**: if the probes left the joint outside
the window it refuses and says so, because writing limits a joint is already
outside converts a good state into fault 39.  That is J2's experience — it came
to rest at +0.0448 output rev, 16° outside what `config.py` implied — encoded
in the tool rather than remembered.

### Rehearse it first

`tune.py --sim` runs any stage against `sim.py`, which now models open-loop
torque against a static friction band so the direction and breakaway probes
actually execute rather than reading as a seized joint.  It exercises the
sequence, the guards and the bookkeeping.  **It says nothing about gains** — the
model tracks its target trapezoidally whatever the gains are, so every row of a
simulated sweep looks the same.  Do not read one as tuning.

### The survey moves to the end, and that is a reordering of §4

Step 13 says to survey travel after tuning.  On a joint with limited travel that
ordering is not a preference: `travel.py` jogs under a position loop, so it
needs gains that hold, and the gains need the joint to be commandable first.
The consequence is that **steps 8-12 run against an operator's estimate of the
travel** — which is what `--max-excursion` is for, and why the estimate should
be the conservative end of what the joint looks like it has.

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

### Below ~0.10 Nm at the rotor, breakaway measures the motor, not the drive

The uniformity criterion above assumes the drive's stiction is the thing being measured.
On a sufficiently free drive it is not, and the criterion inverts: it fails a healthy
joint.

`BARE_PROBE_TORQUE` is 0.10 Nm because **mj5208 cogging is not reliably escaped below
it** — measured on J1, a probe from inside a detent moved 0.016 rev and proved nothing.
A drive whose breakaway is *under* that figure is therefore reporting its own rotor
detents rather than its preload, and two effects re-randomise the rotor's electrical
angle between probes so that consecutive probes sample different points of the cogging
cycle:

| effect | rotor travel | at 7 pole pairs |
|---|---|---|
| `PROBE_MOVE`, the motion that counts as breakaway | 0.05 rev | 126° elec |
| residual on returning to an output position, `breakaway/kp` | 0.038 rev (J3) | ~94° elec |

So "probe the same position twice" is not achievable at this scale — the output position
repeats and the electrical angle does not.

Measured on J3 (HD-17 80:1, output flange bare and smooth by hand):

| | probes | range, rotor Nm | sd | max/min |
|---|---|---|---|---|
| one position, repeated | 8 | 0.026–0.052 | 0.0083 | **2.00x** |
| six distinct positions | 6 | 0.022–0.056 | 0.0118 | **2.55x** |

**A single position spreads 2.00x against a 2.5x limit.**  That scatter cannot be a local
obstruction, and six real positions add only 1.42x more sd on top of it.  `check` had
failed the joint `BINDING: breakaway varies 3.5x` on exactly this noise.

The absolute numbers say the same thing more simply: J3's *worst* site, 0.070 Nm, is
3.7x freer than J2's *best*, and J2 passed the gate and tuned to 0.68′.

**Absolute spread stays diagnostic where the ratio does not.**  It is scale-free-ness
that breaks the ratio — as friction falls toward cogging, max/min grows without the joint
changing — and max/min also grows with the number of probes, so it is not even comparable
between runs of different length.

| | absolute spread, rotor Nm | verdict |
|---|---|---|
| J2, healthy | 0.060 | fine |
| J3, healthy | 0.050 | fine |
| J1, genuine binding | >0.15 (0.20 → immovable past 0.35) | caught |

`tune.py` now gates on the ratio only above `COGGING_FLOOR_NM_ROTOR`, and on absolute
spread below it.  **Expect this path on J4/J5** — 5:1 capstans will read freer still.

### Ramp to a probe torque; do not step to it

Measured on J1 2026-08-15 with the arm attached.  A **step** to 40 Nm at the
joint, held 3 s from rest, produced no motion at all.  A **ramp** that dwelled
its way up in 8 steps broke the same joint away at **35 Nm** — the step failed
at a torque 14% higher than the ramp succeeded at, in both directions.

Stiction relaxes under sustained, progressively increasing load, and once creep
starts it runs away.  Arriving at the same torque in one jump does not get
there: the joint winds up elastically, the deflection stops rising, and the
probe reports zero motion on a perfectly healthy drive.

`_breakaway` has always ramped.  The **direction gate** used to step, and it
runs first — so on a joint like this the gate could never be passed and the
ramp it was protecting was never reached.  It ramps now (8 steps over 6 s) and
then holds at full torque for the sustained-rotation reading §7 requires.

The corollary is a diagnostic: **if a step probe refuses and a ramp to the same
torque moves the joint, that difference is stiction, not obstruction.**  An
obstruction does not care how you approached it.

**The elastic region is a measurement, not a failed probe.**  Below breakaway
the deflection-vs-torque curve gives the drive's torsional stiffness, and that
number can be checked against the datasheet.  J1 returned **5.8 x 10^4 Nm/rad**
against a published HD-25 figure of order 5.7 x 10^4 — which said the drive was
healthy before anything had broken away at all.  A joint that will not move is
still telling you something; log position against torque and read it.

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

### Both tests above ask only whether the magnet MOVES — check where it SITS as well

Added 2026-08-15 after J4.  The hand-turn span and the run-to-run table diff were both
derived from J1, where the magnet was *loose*, so both test for movement.  A magnet that
is rigidly bonded in the **wrong position** passes both and is caught by neither.

J4 passed the hand-turn test (2.6128 rev) and the slip diff (−0.0022 rad against sd
0.0133, ratio 0.17 where J1's was 15) while carrying **k=2 = 1.38 rad elec = 11.3°
mechanical** of offset-table harmonic — 15x J2's and 37x J3's, reproducible across three
calibrations to four significant figures.  See Finding 17.

Read the harmonics `caltable` already prints, and compare against the population:

| | k=1 | k=2 | verdict |
|---|---|---|---|
| J2, healthy | 0.112-0.118 | ~0.091 | fine |
| J3, healthy | 0.039-0.041 | ~0.038 | fine |
| **J4, misaligned** | **~0.357** | **~1.38** | **re-seat the magnet** |

The two harmonics separate the cause, which is what makes this actionable rather than
just a number:

- **k=1 dominant** — magnet off the **axis of rotation** (eccentricity).  Recentre it.
- **k=2 dominant** — the sensor's quadrature channels are unbalanced in gain or off 90°
  in phase, which is what a **tilted** magnet or a wrong **air gap** presents as.  Check
  the magnet sits flat and that the gap is in the 1.5-2.5 mm band above.

**On a k=2, try the controller board before the magnet.**  The sensor is *on the r4.11*,
so the air gap and the sensor's tilt are set by how the **board** sits, not by how the
magnet is bonded — and re-seating a board is minutes, where re-bonding a magnet is
disassembly plus cure time.  Added 2026-08-16 after J5, whose magnet was never in
question (six calibrations, shift/scatter 0.045-0.34) and whose k=2 fell **1.59x** —
2.65° → 1.71° total — from re-seating the board alone, with k=1 barely moving.  J4 needed
the magnet; J5 did not.  Do the cheap one first and re-read the table before committing
to the expensive one.

Two cautions when you do move the board.  It is a connector-disturbing operation, so
**re-read `motor.resistance_ohm` afterwards** — §1's note below, and Finding 31, which is
J5 losing a phase lead to exactly this.  And a re-seat changes the geometry, so any table
taken before it is now historical: re-calibrate rather than comparing across the change.

`tune.py caltable` now **gates on this automatically**: total RSS harmonic content across
k=1..7, converted to mechanical degrees, against `HARMONIC_LIMIT_DEG_MECH` (2.5°).  The
gate runs whether or not `--compare` is given, because it needs only the live table — and
a passing `--compare` does *not* clear it, since a perfectly bonded magnet is exactly what
fails this way.  `--max-harmonic-deg 0` disables it.

Healthy fresh calibrations measure 0.47-1.23°; J4 misaligned measured 11.71°.  The limit
sits 2x above the worst healthy joint and 4.7x below the observed fault.

**A shipped table beating a fresh one by 50x is evidence, not luck.**  §8's standing rule
is that a shipped table says nothing about the motor as now mounted, and on J2 and J3 the
fresh runs were 4x better.  J4's shipped table was **52x better** than its fresh runs,
which means the geometry changed between the two — and if the magnet was re-bonded in
between, that is the change.  The old table is still not usable (it describes a geometry
that no longer exists), but it proves the motor *can* produce a clean one.

**Low-reduction joints are where this reaches the output.**  `motor.offset` corrects
commutation, not reported position, so encoder nonlinearity passes through and the
reduction divides it.  The same 11.3° is 8.5′ at an 80:1 joint and **135′ at a 5:1
capstan** — inside J1-J3's 6′ budget by luck, and 4.5x outside J4's 30′ budget.  Check
harmonics hardest on J4, J5 and J6.

---

## 9. Travel and zero on the joints that have no hard stop

§4 ends with a joint that is calibrated, geared, limited and tuned — and that still does
not know **where it is** or **how far it may go**.  On J4-J6 the machine answers both:
drive gently into the stop, watch the stall, and homing.py has a reference.  On J1-J3
there is no stop to drive into, so nothing on the arm answers either question and an
operator has to.

`src/travel.py` is that procedure.

```
python3 src/travel.py --id 1 survey     ONCE per joint — measure the travel
python3 src/travel.py --id 1 zero       EVERY power cycle — re-find the zero
python3 src/travel.py show              what is on file, vs config.py
python3 src/travel.py --sim --id 1 survey    rehearse it; nothing moves
```

It refuses to touch a joint with `needs_homing: True`.  Two zeroing mechanisms on one
axis means whichever ran last wins, silently, and where a hard stop exists it is the
better reference.

### A survey heats the joint, and it heats it doing the necessary part

Found 2026-08-15 surveying J1: the board went **26 → 55 °C** in one session.
Nothing was wrong.  A survey's whole job is to find where the machine stops,
which means pushing into it, and pushing into something that will not move is
the most thermally expensive thing these joints do:

```
target sits ahead of a joint that cannot follow
  -> kp x error saturates
  -> the servo holds `max_torque` with NOTHING MOVING
```

At J1's ceiling of 50 Nm that is 21.8 A through 0.0539 Ω = **26 W into the
windings, continuously, at a standstill.**  Lower the ceiling and it falls
fast, because dissipation goes as the square:

| ceiling | current | winding dissipation |
|---|---|---|
| 60 Nm | 26.1 A | 36.8 W |
| 50 Nm | 21.8 A | 25.6 W |
| **40 Nm** | 17.4 A | **16.4 W** |

**Use the lowest ceiling that still clears breakaway.**  On J1 that is ~40 Nm
against a 24-32 Nm breakaway, and it costs 36% less heat than 50.

### The derate makes it a feedback loop, which is what makes it feel like a fault

`servo.temperature_margin` is 25 and `servo.fault_temperature` is 75, so the
controller **starts derating available torque at 50 °C**.  On a joint whose
breakaway is 24-32 Nm that is close to the edge already, so:

> the board warms past 50 → the torque ceiling falls toward the friction → the
> joint gets sticky → the operator pushes harder → it heats faster

A session that gets *worse the longer it runs* is this, not the mechanism.  By
about 65 °C the derated ceiling is under breakaway and the joint stops moving
at all — which reads exactly like a seized drive and is not one.

**The temperature being watched is the CONTROLLER BOARD.**
`servo.enable_motor_temperature` is 0 on every joint here and
`servo.motor_fault_temperature` is `nan`, so no winding thermistor is fitted.
A high board reading is evidence; a low one is not reassurance.

### `travel.py` now relieves a confirmed stall instead of leaning on it

`mark()` has always dropped the target onto the joint — but that only helps
once you have decided this *is* the end.  The heat is spent before that, while
you are finding out.

So a confirmed stall (`STALL_DWELL` of no motion with the torque up) now drops
the target onto the joint by itself, and refuses to be pushed the same way
again for `STALL_RELIEF_COOLDOWN`.  Jogging *away* is always allowed — refusing
that would trap the operator against the thing they just found.  A continuous
lean becomes a bounded pulse, and the operator keeps the decision about what
counts as the end; they just stop paying for it in watts while they make it.

`servo.max_current_A` is also worth capping per joint.  It arrives at **100 A**,
which permits 539 W of winding dissipation and 230 Nm at an 80:1 joint —
neither of which this machine has any use for.

**But it is a torque ceiling as well as a thermal one, and it is the BINDING
one.**  `config.py`'s `joint_torque_limit()` clamps `design_torque` against the
motor's 1.7 Nm peak, which at 80:1 is 136 Nm — far above any cap in use here.
So the check that exists never fires, and the limit that actually decides what
the joint can do is this one, which `config.py` could not see at all until
2026-08-16:

| joint | cap | delivers, at Kt 0.0284 | against design_torque |
|---|---|---|---|
| J1, before | 35 A | 79.5 Nm | fine at 60, **would have silently capped 100** |
| **J1 / J2, now** | **45 A** | **102.2 Nm** | 100 Nm, with margin |
| J3 | 100 A | 227 Nm | 25 Nm — generous, and 511 W at stall |
| J4 / J5 | 35 A | 5.0 Nm | 4.5 Nm |
| J6 | 100 A | 2.8 Nm | 1.6 Nm — still stock, deliberately (see its section) |

`config.current_cap_shortfall()` now says so out loud at startup, as a note
rather than a refusal — a joint that cannot reach its declared torque is weaker
than advertised, not dangerous.  **Raise a `design_torque` and check the cap in
the same edit**, or the number is decoration.

Note the direction J2 moved: 100 A → 45 A **raised** its usable torque ceiling
to a real one while dropping permitted dissipation from 511 W to ~104 W.  A cap
that is too high is not "safe by default"; it is just unmeasured.

### The two questions are one question

A travel limit is measured **from** a pose.  If that pose cannot be found again, the
numbers describe nothing — so the survey records the travel and the description of the
physical mark zero was taken from in the same record, and refuses to write one without
the other.  The mark is a real feature on the machine: a scribed line, a face that goes
flush, a bolt head that lines up.

**Zero is only as repeatable as the mark.**  A line you can straddle to 0.1 mm on a 1 m
arm is about 0.006° at the joint, comfortably inside the 6 arcmin budget.  "Roughly where
it was last time" is worth nothing, and nothing downstream can recover it.

### What the survey does

The joint moves one step per keypress — no seek, no probe, no automatic anything, because
on a joint with no hard stop the thing a seek finds is the arm's own structure.  Bounds
while jogging:

| bound | why |
|---|---|
| the joint's own `velocity_limit` / `accel_limit` | it is the same joint the control loop drives |
| `maximum_torque` = the joint's `design_torque` | must clear the drive's breakaway or nothing moves at all (§4b) |
| excursion cap, ±90° from the pose it started in | backstop against a stuck key |
| lead clamp, 0.4 s of travel | key auto-repeat outruns a 0.025 rev/s shoulder; a mark taken with the target sprinting ahead records a pose the joint never reached |

Marks record where the joint **is**, not where it was told to go — at an end of travel
those differ by the whole following error — and marking also drops the target onto the
joint, so recording a limit stops the servo leaning on it.

The tool watches for the joint falling behind a target that is still advancing, with the
torque up, and says `STALLED — end of travel?`.  It is advisory.  The thing being hit
might equally be the camera on a light stand, which is why a human presses the key.

A margin (default 1.8°) comes off each measured end afterwards.  What it buys is the
difference between "the joint stopped here" and "it is safe to park here indefinitely" —
a servo commanded into an interference holds torque against it forever.  The margin never
eats the zero mark: if zero sits at a measured end, that end's margin is reduced and the
tool says so.

### J1-J3's declared limits were placeholders, and this is how they stop being

`config.py` gave these three ±4.5°, ±6.75° and 9° one-way — the faithful joint-unit
conversion of numbers that were placeholders in motor rev, flagged in that file and in
this document as never having been checked against the machine.  `config.position_range()`
now prefers a survey where one exists, so the whole stack — control loop, GUI sliders,
keyframe clamping, the simulator — picks the measured travel up at once.

The declared numbers stay as the reviewable record.  `cal/` is gitignored, so a survey
lives only on the machine; the survey therefore prints a `JOINT_DEFS` block to paste back
into `config.py`, and startup prints a line whenever the two have drifted apart.  That
drift is not a fault — the measurement is in force either way — but it must be audible.

### RESOLVED 2026-08-15 — zero cannot be placed where the mark is

Measured on J1 with the ratio set: `d rezero 0` returns **−0.0037537 output rev
(−1.35°)**, and the achievable positions turn out to lie on a grid one rotor
revolution apart — 0.0125 output rev, **4.5° at an 80:1 joint**.  With a
rotor-side encoder and nothing on the output, the controller knows the output
angle only modulo 1/N of a revolution and will not pretend otherwise.  Zero can
therefore only be placed to **±2.25°** on J1-J3.

`travel.py` used to catch this and refuse (`rezero did not take`), which would
have rejected every geared joint on the arm.  **The grid is not a defect — it is
the reference the joint has**, and the fix is to record which point it landed
on rather than to demand a point the controller cannot represent:

| | |
|---|---|
| `JointTravel.zero_residual` | where the mark ended up, established at the first zeroing |
| `controller_limits()` | `limits()` shifted by it — the frame the controller reports in |
| `servopos`, `position_range()`, `matches_servopos()` | all now in that frame |

**The check got stronger rather than being relaxed**, and it is worth being
precise about what it can and cannot see.

*What it catches.*  The residual tracks sub-turn placement **1:1** — park 0.2°
off the mark and the residual moves 0.2° — so zeroing now verifies the
operator's parking to `AT_MARK_TOLERANCE` (0.18°).  The old check could not
express that at all; it asked "did rezero return 0", which the firmware can
only answer by luck.

*What it cannot.*  Being off by a **whole rotor turn** shifts the pose and the
lattice point together, so the residual is unchanged and the check is blind to
it.  Nothing on the bus can see it — the rotor encoder is absolute only within
one turn, which is the same fact that creates the lattice.  So the mark has to
be **unambiguous at turn scale** (4.5° here, 72° on a capstan) and **precise
beneath it**.  A scribed line is both; "about where it was last time" is
neither.

The quantization also works *for* the operator.  Parking on the mark to the
0.006° claimed above moves the rotor 0.48° at 80:1, far inside one turn, so the
same point is selected every time: **snapping quantizes the placement error away
instead of adding to it.**

### It matters more on the capstan joints than on these

One rotor turn is the lattice spacing, so it scales with the reduction:

| joint | reduction | lattice | worst-case snap |
|---|---|---|---|
| J1-J3 | 80:1 | 4.5° | **±2.25°** |
| J4-J5 | 5:1 | **72°** | **±36°** |
| J6 | 1:1 | 360° | ±180° |

J4's `hard_stop_to_center` is 0.22 rev (79°).  An uncompensated snap of up to
36° would centre the joint nearly half its offset away from centre and call
that zero.  `homing.py` now reads both residuals back — it compensates the
centring target with the one from the stop, and stamps the travel limits in the
frame the second rezero produced.  **Neither had been measured on a capstan
joint yet**; the correction is derived from the 80:1 measurement and the
mechanism, so verify it on J4 when the capstan goes on.

### Zero is not the mechanical centre, and cannot be made to be

This is the part worth reading twice, because it survives every correction
above.  The lattice's phase is set by the **physical rotor angle**, so the
reported value at any given pose is fixed modulo one rotor turn.  Whichever
lattice point you snap to, the joint's mechanical centre lands somewhere in
`±half a turn` of the reported zero and no rezero can move it:

| joint | zero-to-centre offset, worst case |
|---|---|
| J1-J3 | ±2.25° |
| **J4-J5** | **±36°** |

What *is* achievable, and what the code now guarantees, is that **every limit
bounds the correct physical arc anyway** — the window is stamped in the same
frame, so it is centred on the joint's real centre even though the number
called zero is not.  The simulator asserts exactly this, to within the
centring tolerance.

The practical consequence on J4/J5: the reported travel is **asymmetric about
zero** even though the joint's travel is symmetric about its centre.  A window
of ±0.26 rev can come out as `[-0.36, +0.16]`.  That is correct, and it will
look wrong to anyone who expects the numbers to be symmetric — hence this
paragraph.

### Zero on every start, and how startup knows

`zero` shows you the mark's description, lets you jog onto it, then rezeros there and
stamps the surveyed travel into `servopos.position_min/max`.  **In RAM.**

That is what makes it evidence.  RAM config does not survive a power cycle, so finding
the calibrated limits in `servopos` means somebody established a zero on *this* power
cycle, against the mark the survey was measured from.  `control.py` reads them back in a
preflight beside the gear-ratio one and refuses to command any joint if they disagree:

```
J1 · Base: surveyed 2026-08-15 with travel [-0.07235, +0.21765] joint rev, but
the controller is carrying servopos [NaN, NaN] — so this axis has not been
zeroed since it was last powered up, and its limits point at a pose the arm is
no longer in.
```

It is an inference, not a proof, and it has exactly one way to break: **never
`conf write` these limits.**  Flashing them makes the evidence permanent and therefore
worthless.  Flash keeps the bench window or NaN.

Startup also stops rezeroing a surveyed joint.  Phase 0 and phase 2 used to take the
power-on pose as zero — correct when that is all a joint has, and destructive once zero
means something.  A surveyed joint keeps both its zero and its firmware limits, and the
`Confirm J3` handshake changes from "place it by hand" to "confirm it", still gating the
wrist joints behind a known elbow pose.

### The failure this catches

A joint that is surveyed but not zeroed has *perfectly correct numbers measured from a
pose the arm is no longer in*.  Every limit is a real limit, on the wrong part of the
machine, and nothing about the readouts looks wrong — the same shape of failure as the
gear-ratio trap in §3, and the reason both are preflights rather than warnings.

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

### 2026-08-15, HD-25 II and the arm attached — at §4 step 7

The drive is on and so is the rest of the arm, which makes J1 the first joint to
reach this stage against a real travel limit.  Read off the controller before
starting, nothing energized:

```
mode 0   fault 0   position -0.300842 rotor rev   bus 24.00 V   28 C
rotor_to_output_ratio 1.0        servopos [-1.0, +1.0]  (rotor rev, bench)
kp 4.0   kd 0.05   ki 0   ilimit 0                (bare-motor gains)
max_voltage 30   max_velocity 50   phase_invert 1   resistance 0.0539
```

Position held to ±0.0001 rotor rev over 4 s, with velocity reading ±0.03 rev/s of
estimator noise — at rest, not back-driving.  §2's bus protection survived from
the bare session.  The gains are the bare set and are **6400x too soft** through
80:1.

**Travel is roughly ±10-20°, bounded by cable and structure, and the joint is
parked near the middle.**  That is an operator's estimate, not a measurement;
measuring it is step 13 and cannot happen until the joint is commandable.  Until
then it is what sizes `--max-excursion`, and the conservative end of it is the
number to use.

#### The order for this joint

1. **Ratio.**  `ratio --reduction 80`, verified by readback per §3: −0.300842
   rotor rev must come back as **−0.0037605** output rev.  Rezero at the current
   pose first — J1 has never been surveyed, so there is no zero to destroy and
   §9's rule against rezeroing does not apply yet.
2. **`servopos` ±0.025 output rev (±9°)**, deliberately *wider* than the ±7°
   excursion budget, so the software guard aborts cleanly before the firmware
   faults 39 and imitates a seized drive (§7).  A bench window in the §9 sense:
   it stays in flash, the surveyed limits never do.
3. **`check --max-excursion 7 --reduction 80 --probe-torque 0.30`.**  The first
   valid breakaway ever taken on J1 — every earlier figure went through the
   uncoupled magnet of Finding 9 and is void.  It is *not* comparable to J2's
   0.260-0.320 Nm either, which was a bare flange; this one carries the arm.
   Direction was verified bare after the re-bond, so an inversion here means
   stop and re-read §1/§7, not tune.

   `--probe-torque 0.30` rather than the 0.35 default: `_open_loop` sets its
   ceiling at `probe + 0.05` rotor Nm, and 0.35 + 0.05 = 0.40 rotor = **32 Nm at
   the joint**, over J1's 30 Nm `design_torque`.  0.30 lands the ceiling at 28.

   **If a direction probe comes back "never broke away", suspect the clock
   before the drive.**  The probe holds torque for a fixed 2 s, which is ample
   on a bare rotor and may not be on an arm: the net accelerating torque is
   whatever is left above breakaway, and the inertia it works against is now the
   whole arm's.  Raise `--probe-seconds` before concluding anything mechanical —
   the same shape of mistake as reading a `--probe-max` set under breakaway as a
   seized transmission (§5).
4. **Gains from J2, confirmed rather than searched.**  Same HD-25 II, same
   reduction, so start at `kp 25600 / kd 320 / ki 30000 / ilimit 35`.  §4b's
   arithmetic says a search would fail anyway: the usable band is
   `max_torque / breakaway` wide, 2.2x on J2, against a sweep spanning 16x.  Use
   `sweep --amplitude 0.002` over a few points to confirm stability.
   `--max-torque 30` is J1's `design_torque` in joint Nm.
5. **`ki` by ratio, not by value.**  Carry `ki/kp` — J2 ran 1.17; porting the
   raw `ki` onto a different `kp` is what gave J3 3.8% overshoot.
6. **Survey** (`travel.py --id 1 survey`), which replaces `config.py`'s ±4.5°
   placeholder and puts zero on a physical mark.  Zeroing will land up to 2.25°
   off the mark and record where — that is the lattice of §9, not an error.
   Paste the printed `JOINT_DEFS` block back into `config.py` afterwards.
7. **`write`** — gains only.  The surveyed limits must never reach flash (§9).

#### Breakaway, measured 2026-08-15 — the first valid figure on J1

Every earlier J1 breakaway number went through the uncoupled magnet of §8 and is
void.  This one is taken through a verified reference, with the arm attached:

| | J1, arm attached | J2, bare flange |
|---|---|---|
| at the rotor | **0.375-0.438 Nm** | 0.260-0.320 Nm |
| at the joint x80 | **30-35 Nm** | 20.8-25.6 Nm |
| symmetric? | yes, within one ramp step | 1.19x across 3 sites |

1.4x J2's, which is what adding an arm's bearing load to the same HD-25 II
should look like.  **The drive is not binding**, and the elastic region says so
independently: 10 → 25 Nm deflects the joint 0.0148°, i.e. **5.8 x 10^4 Nm/rad**
against a published HD-25 stiffness of order 5.7 x 10^4.

Finding it took three refused step probes at 24, 30 and 40 Nm, and a ramp that
broke the joint away at 35 — see §5's new subsection, which is the durable
lesson.

#### The consequence: `design_torque` was raised 30 → 60 Nm

§4b requires `maximum_torque` to clear breakaway or the joint does not move at
all.  J1's declared 30 Nm did not clear its own 30-35 Nm of friction, so the
joint could not be driven inside its own budget and the usable gain window
`max_torque / breakaway` was **below 1.0** — against the 2.2x that already
returned no usable point on J2.

30 Nm was 15 Nm static x 2.0, which budgeted for the load and not for the
transmission.  On a base yaw axis gravity contributes almost nothing about a
vertical axis, so friction is the dominant term and has to be carried **on top
of** useful torque.  60 Nm asks 0.750 Nm of the rotor — 44% of the mj5208's
1.7 Nm peak — and restores a ~1.9x window.

This is worth checking on every axis as it is loaded: **a design torque that
does not clear the joint's own friction is not a budget, it is a stall.**

#### The sweep, sized from the measurement instead of copied from J2

§4b's usable band is `breakaway/A < kp < max_torque/A`, and it is a constraint
on the **step size** as much as on the gain.  J2's sweep returned no usable
point because the gain it eventually chose sat outside the band its own step
size created — which is visible in arithmetic before running anything:

| step | usable kp band | J2's kp 25600 |
|---|---|---|
| 0.002 rev (what J2 used) | 16 000 – 25 000 | **outside — saturates** |
| **0.0015 rev** | **21 333 – 33 333** | **inside** |

At 0.0015 rev all nine points moved and **none saturated** (peak torque
33.5-45.4 Nm against a 50 Nm ceiling).  **Compute the band before choosing an
amplitude**; it costs nothing and it is the difference between nine data points
and none.

Every point returned **0% overshoot** and none settled, at 18-24 arcmin of
resting error — which is not instability but §4b's friction deadband, and the
sweep says so rather than reporting nine failures:

```
implied friction torque (median sse x kp): 25.9 Nm
```

**That is the cross-check that matters.**  25.9 Nm inferred from the gains sits
inside the 20.8-31.6 Nm measured by direct probe, and direct-and-inferred
agreeing is what says the position reference is sound (§4b).

#### Stiction varies 1.5x inside 7 degrees of travel

The six probes split cleanly by site, not by direction:

| site | + | − |
|---|---|---|
| 0 | 0.370 | 0.390 |
| **1** | **0.260** | **0.270** |
| 2 | 0.365 | 0.395 |

Site 1 is ~30% freer than either neighbour, and the two directions at each site
agree to within 8%.  §5 records stiction varying with output angle — J1 read
16 Nm at one position and would not move 40° away — and this is the same effect
inside a **±3.5°** window.  It is the reason a single probe is not a
measurement, and it is why the excursion-capped spread (1.33x and 1.52x across
two runs) is still worth gating on even though it cannot see the revolution.

#### Integral action, and a refinement to "carry ki/kp, not ki"

Fixed `kp 25600 / kd 320`, 0.0015 rev step, four alternating repeats each:

| `ki` | `ilimit` | `ki/kp` | resting | overshoot |
|---|---|---|---|---|
| 0 | 0 | 0 | 18.80′ | 0.00% |
| 10 000 | 45 | 0.39 | 8.67′ | 0.00% |
| 15 000 | 45 | 0.59 | 5.79′ | 0.00% |
| 20 000 | 45 | 0.78 | 2.98′ | 0.00% |
| **25 000** | **45** | **0.98** | **1.91′** | **0.00%** |
| 30 000 | 45 | 1.17 | 0.33′ | 0.71% |

`ki 25000` was chosen over the better-reading 30000 on J2's stated policy:
overshoot on a camera axis shows up directly in frame, and 1.91′ is already 3x
inside the budget.  J2 made the identical trade — it rejected `ki 100000` at
0.31′/0.7% for `ki 30000` at 0.68′/0%.

**`ki/kp` ports better than `ki`, but it is not exact either.**  J3 established
the rule after `ki 30000` gave J2 0% overshoot at a ratio of 1.17 and gave J3
3.8% at 2.34.  J1 now runs the *same* `kp 25600` as J2, so the same `ki 30000`
is the *same* ratio 1.17 — and it overshoots 0.71% where J2 overshot 0%.  The
ratio moved the answer into the right neighbourhood and did not land on it.

The plants differ in the term neither number carries: J1 is the base axis with
the whole arm's rotational inertia on it, J2's was a bare output flange.
**Treat `ki/kp` as the quantity to carry ACROSS and still walk the last step
locally** — three extra points cost 40 seconds here and moved overshoot from
0.71% to zero.

`ilimit 45` clears the 32 Nm worst-case breakaway with 1.4x margin, against the
1.6x J2's 35 gave over its 21.6.  J2 found 35 / 50 / 70 indistinguishable once
above breakaway, so this is a threshold that has been cleared, not a value that
was tuned.

#### Final state, written to flash 2026-08-15

```
rotor_to_output_ratio 0.0125    servopos [-0.025, +0.025] output rev (BENCH, ±9°)
kp 25600   kd 320   ki 25000   ilimit 45
max_voltage 30     max_velocity 50     phase_invert 1
breakaway 0.260-0.400 Nm rotor = 20.8-32.0 Nm at the joint (two runs)
design_torque raised 30 → 60 Nm
```

| step | resting error | overshoot |
|---|---|---|
| ±0.0015 rev (0.54°) | **1.91′** (1.75-2.08) | **0.0%** |

Inside the 6′ budget.  Bus held 24.00 V throughout — §2's protection configured
and never tested in anger, same as J2 and J3.  Case 28 → 47 °C across a session
that included three refused probes at up to 40 Nm and two full gate runs.

**§4 steps 7-12 are complete.**  Step 13, the travel survey, is unblocked as of
2026-08-15 (§9) and is the remaining work on this joint.

#### What to expect that J2 and J3 did not show

- **Longer rise times at the same gains, and `kd` mattering more.**  The arm's
  inertia is on the joint now; a bare flange has almost none.
- **`ilimit` sized against breakaway may not be enough.**  §4b sizes it that way,
  which J3's section already flags as right for a bench flange and insufficient
  for a loaded joint.  J1 is the base axis, so gravity does not load it
  statically the way it loads the shoulder and elbow — but the mass still has to
  be accelerated.
- **A breakaway that speaks for ±3.5°, not for the revolution** (§4c).  The
  uniformity gate is much weaker evidence on this joint than it was on J2, and
  `check` records the span alongside the spread so the two are read together.

---

## J2 state as of writing

### 2026-08-15, bare-motor stage complete — clean, no faults found

**J2 · Shoulder** (motor id 2, controller uuid `ACsAHFQwUBEgOTNO`, mj5208 + moteus
r4.11, HD-25 II 80:1 **not yet attached**).  §4 steps 0-6 done and written to flash.
The magnet was bonded before this session, so §8 was a verification rather than a
repair, and it passed on every measure.

| | J2 | J1 for comparison |
|---|---|---|
| encoder hand-turn span | **1.866 rev (671.8°)**, largest step 0.0071 rev | 0.18° unbonded → passed after bonding |
| shift between two bare calibrations | **+0.0003 rad elec (0.00° mech)** | −2.1514 before bond, +0.0373 after |
| scatter (sd) about that shift | **0.0115** | 0.147 before, 0.044 after |
| direction | **+0.100 Nm → +5.07 rev/s, −0.100 Nm → −5.28 rev/s** | +0.10 Nm → 5.1 rev/s after bond |
| q current, both directions | 2.93 A, symmetric | — |

Three consecutive bare calibrations, each diffed against the last, all returned a
constant shift far *smaller* than the per-index scatter (0.0003 and −0.0014 rad against
sd ≈ 0.011).  §8's discriminator is the ratio of the two, and at ~0.03 there is no
rigid-body displacement left to find.

Live values: `Kv 317.56`, `resistance 0.0511`, `fit_metric 15.81`, `poles 14`,
`phase_invert 0` (J1's is `1` — not a fault, just a different winding order),
`rotor_to_output_ratio 1.0`, `max_voltage 30`, `max_velocity 50`, `servopos [nan, nan]`.
Offset tables saved as JSON in `cal/`.

### Kv does not reproduce on a cold motor

Three bare runs back to back:

| run | `fit_metric` | `Kv` | resistance | `current_quality_factor` |
|---|---|---|---|---|
| 1 | 17.54 | 297.92 | 0.0500 | 132.5 |
| 2 | 14.96 | 314.73 | 0.0518 | 61.3 |
| 3 | 15.81 | **317.56** | 0.0511 | 67.8 |

Runs 2 and 3 agree to **0.9%**, tighter than J1's post-bond 1.3%.  Run 1 is the outlier
on all four metrics simultaneously, and each deviates in the direction a cold motor
gives: winding resistance low (copper, +0.39%/°C) and `Kv` low (NdFeB loses flux as it
warms, ≈ −0.12%/°C, so `Kv` rises).  Case temperature went 33 → 36 °C across the three.

§8 says a `Kv` that will not reproduce is a magnet-slip symptom, and that stands — but
the offset tables ruled slip out here first, which is what left thermal as the
explanation.  **Take `Kv` from a warmed motor, and discard the first run after a cold
start.**  A single pair of runs would have shown a 5.6% spread with no way to tell which
of the two to believe.

### The pre-existing calibration was worse than the one that replaced it

J2 arrived with an offset table of unknown provenance and no `moteus-cal-*.log` for its
uuid.  Its k=1 eccentricity harmonic was **0.285 rad elec (2.33° mech, 1.75′ at the
joint)**; the fresh bare calibrations came back at **0.116 rad (0.95°, 0.71′)**.  Both
are inside a 6′ budget, so nothing would have flagged it — but a factory or
pre-assembly table is not evidence about the motor as it is now mounted.  Saved as
`cal/j2-caltable-preexisting.json` before it was overwritten.

### Open before the HD-25 goes on

- `servopos` is deliberately left `[nan, nan]`.  §7's fault 39 comes from bare-motor
  spinning parking the rotor outside a stale window, and the next operation on this
  joint is a breakaway probe that needs nan anyway.  **Set real limits in output rev at
  §4 step 9**, once the ratio is 0.0125 — do not leave it nan past that point.
- PID is still `kp 80 / kd 0.5 / ki 0.2 / ilimit 1.5`, inherited, not chosen.  J1's bare
  values were `kp 4.0 / kd 0.05`.  These get replaced by the N²-scaled set at §4 step 11
  regardless, but until then J2 is stiff for a bare rotor.
- Breakaway has never been measured on J2 — it cannot be, with no transmission on it.

### 2026-08-15, HD-25 II attached — §4 steps 7-12 complete, joint tuned

Output flange **bare and unloaded**, travel unrestricted — the same conditions §4b's J1
friction numbers were taken under, so the two are comparable.

`rotor_to_output_ratio 0.0125` verified by readback per §3: +0.1750 rotor rev read back
as **+0.002182** output rev against +0.0021875 expected.

#### Breakaway — the first valid measurement on this machine

Every J1 breakaway number in this document was taken through an uncoupled encoder magnet
and is void.  J2's is the first taken through a verified position reference.

| | J2 measured | J1 (§4b, void) |
|---|---|---|
| at the rotor | **0.260-0.320 Nm** | 0.20-0.25 Nm |
| at the output x80 | **20.8-25.6 Nm** | ~18 Nm |
| spread across 3 sites, both directions | **1.19x** | 1.2x |

Two independent runs an hour apart returned 0.260-0.310 and 0.270-0.320 Nm.  The
uniformity is the acceptance criterion that does not need a datasheet (§5): 1.19x is
drive preload, not a local obstruction.  At the rotor, 0.31 Nm is 18% of the mj5208's
1.7 Nm peak; against J2's 60 Nm design torque the output-frame figure is ~41%.

A third, independent estimate agrees.  §4b's `sse x kp` identity, applied to the sweep
rows that actually moved (kp 12800), gives **20-21 Nm at the output**.  Direct probe and
inferred-from-gains land in the same place, which is the cross-check that says the
position reference is sound.

#### Friction and the torque ceiling squeeze the sweep to nothing

The default 15-point sweep returned **no usable point** — 6 never settled, 9 torque
saturated.  This is arithmetic, not a tuning error, and it will recur on J1 and J3:

| kp | peak torque on a 0.002 rev step | outcome |
|---|---|---|
| 6 400 | 13.2 Nm | under breakaway — never moved, `sse` = the whole step |
| 12 800 | 25-26 Nm | marginal, barely moved |
| 25 600 | 50 Nm | saturated |
| 51 200 / 102 400 | 50 Nm | saturated |

For a fixed step size A, a gain is both above breakaway and unsaturated only while
`breakaway/A < kp < max_torque/A`.  That window is **`max_torque / breakaway` wide — here
50/23 ≈ 2.2x** — so a sweep spanning 16x of kp cannot avoid falling out of it at both
ends.  §4b's advice to raise `--max-torque` above breakaway is necessary but not
sufficient; on a joint whose friction is ~46% of the torque ceiling, **pick kp from the
accuracy requirement and use the sweep to confirm stability, not to search.**

`sse x kp` stays the useful output of a sweep that otherwise rejects everything.

#### Integral action, and what `ilimit` actually has to clear

Fixed `kp 25600 / kd 320`, 0.002 rev step, only `ki`/`ilimit` varying:

| `ki` | `ilimit` | resting error | J1 (§4b) |
|---|---|---|---|
| 0 | 0 | 14.20' | 12.88' |
| 10 000 | 35 | 5.30' | 3.65' |
| **30 000** | **35** | **0.68'** | **0.68'** |
| 100 000 | 35 | 0.31', but 0.7% overshoot | no further gain |
| 30 000 | **20** | **2.66'** | — |

The last row is new.  §4b asserts `ilimit` must sit at or above breakaway or the
integrator cannot reach far enough to break stiction; setting it to 20 Nm, just under the
21.6 Nm measured breakaway, costs **3.9x the resting error**.  That is now measured
rather than argued.

But the rule is a threshold, not a gradient.  `ilimit` at 35 / 50 / 70 Nm gave mean
resting errors of 1.86' / 1.94' / 1.94' on 0.010 rev steps — indistinguishable.  **Clear
breakaway and stop; headroom past that buys nothing.**

`ki 100000` was rejected despite the better number: it introduces overshoot, and
overshoot on a camera axis shows up directly in frame.

#### Accuracy depends on how far the joint moved

Closed loop against the flashed gains, `maximum_torque 50`:

| step | resting error |
|---|---|
| ±0.002 rev (0.72°) | 0.68-1.01' |
| ±0.010 rev (3.60°) | 1.20-2.52', mean 1.86' |

Error reaches its final value within 1-2 s and is then flat through 6 s — no drift, no
hunting, so this is not integrator wind-up time.  Raising `ilimit` does not move it
(above).  The most likely cause is harmonic-drive kinematic error and position-dependent
stiction varying over the output revolution, i.e. **where the joint lands matters**.
Both figures are inside a 6 arcmin budget.

One −0.010 rev step returned **11.42'** and did not reproduce in three subsequent
attempts or in the settling test.  Recorded, unexplained, not reproduced.

#### Final state, written to flash

```
rotor_to_output_ratio 0.0125    servopos [-0.25, +0.25] output rev
kp 25600   kd 320   ki 30000   ilimit 35
max_voltage 30     max_velocity 50     phase_invert 0
Kv 317.56          resistance 0.0511   fit_metric 15.81
```

Bus held 24.00 V through every step — no regeneration, §2's protection never tested in
anger but correctly configured.  Case temperature 26 → 41 °C over the session.

#### servopos is a BENCH window, and config.py disagrees with it

`servopos` is written at **±0.25 output rev (±90°)**, which is a commissioning value for a
bare output flange with unrestricted travel — not J2's real travel.  It must be narrowed
before the arm goes on.

It is deliberately not `config.py`'s value, and the reason is worth keeping.  `config.py`
declares J2 at `position_min/max = ±1.5` **motor** rev, which through 80:1 is ±0.01875
output rev.  The joint came to rest at **+0.0448 output rev (16.1°)** after the probes —
*outside* that window.  Writing the config.py-derived limits would have faulted 39 on the
next `set_position`, which is precisely the §7 trap that cost J1 a session, and it would
have looked like a seized drive.  **After any open-loop probing, check where the rotor
actually parked before writing position limits.**

Separately: ±1.5 motor rev is **±6.75° of shoulder travel**, which does not look like a
real mechanical limit for this joint.  Either `config.py`'s limits are placeholders, or
they are already meant as joint units and the comment is wrong.  Resolve this when
converting that file to joint units per §3 — until then the two reductions stack.

**Both resolved.**  §3 records the units conversion: they were placeholders, and are now
±0.01875 joint rev, the same ±6.75°.  §9 records what replaces them — `travel.py --id 2
survey`, once the shoulder is on the arm and there is a real travel to measure.  Until
that survey exists the bench window above stands, and the paragraph's advice stands with
it: **after any open-loop probing, check where the rotor actually parked before writing
position limits.**  The survey does exactly that itself, by starting its frame at the
pose the joint is standing in.

---

## J3 state as of writing

### 2026-08-14, bare-motor stage complete — clean, magnet bonded

**J3 · Elbow** (motor id 3, controller serial `AB8ATFQwUBEgOTNO`, uuid
`cd3f6300-1023-448d-8328-04bde21690f0`, mj5208 + moteus r4.11, same firmware as J2.
HD-17 **not yet attached**).  §4 steps 0-6 done and written to flash.  No fault was
found at any stage.

#### Step 0 caught three stale settings

The controller arrived with none of the bare-motor preconditions met:

| key | arrived as | set to | why it matters |
|---|---|---|---|
| `rotor_to_output_ratio` | **0.02** | 1.0 | §4 step 0 — bare readings must be rotor rev |
| `servopos.position_min/max` | −0.1 / +1.5 | nan | §7 — stale window faults 39 |
| `servo.max_voltage` | 46 | 30 | §2 — flux brake below the supply's OVP |
| `servo.max_velocity` | 20 | 50 | §2 bench value |

Left at `0.02`, the step 2 hand-turn test would have reported a full rotor revolution
as 0.02 rev and thrown `ENCODER NOT TRACKING` — §8's magnet-slip verdict, whose repair
is to disassemble the motor and re-bond the magnet.  This is the second controller in a
row to carry the trap J2 documented, which is why §4 step 0 now calls it the expected
case.

#### The 0.02 looked like evidence about the HD-17, and was not

`0.02` is **1/50**, not 1/80, and `config.py` had 80:1 down as an assumption needing
verification — so a controller carrying 1/50 read as the first independent hint that the
elbow drive might be 50:1.

**It was not.  The drive's label says 80:1** (checked 2026-08-14); the `0.02` was simply
a stale wrong number, like the `servopos` and `max_voltage` beside it.  Recorded because
the inference was reasonable and still wrong: **a value found on a controller is not
evidence about the hardware attached to it.**  Both controllers that arrived with a
non-unity ratio arrived with a wrong one, and neither matched its joint.  Read the label.

#### §8 — the magnet is bonded

| | J3 | J2 | J1 pre-bond |
|---|---|---|---|
| encoder hand-turn span | **3.689 rev (1328°)**, largest step 0.0157 rev | 1.866 rev | 0.18° |
| shift, run 2 vs run 1 | −0.0012 rad | +0.0003 | −2.1514 |
| scatter (sd) about it | 0.0657 | 0.0115 | 0.147 |
| shift, run 3 vs run 2 | **−0.0033 rad** | −0.0014 | — |
| scatter (sd) about it | **0.0037** | 0.0115 | — |
| shift ÷ scatter | **0.018 and 0.89** | 0.03 | **15** |

§8's discriminator is the ratio of shift to scatter, and both diffs sit far below the
rigid-body-displacement signature.  Direction, open loop, bare:

```
+0.100 Nm -> +0.637 rev, +6.536 rev/s, |q| 2.68 A
-0.100 Nm -> -0.647 rev, -6.688 rev/s, |q| 2.57 A
```

Symmetric, and faster than J2's 5.07/5.28 rev/s at identical torque for slightly less
current — a freer rotor, as expected with nothing on the shaft.

#### Three calibrations, and a Kv trend that does not match J2's explanation

| run | `fit_metric` | `Kv` | resistance | `current_quality_factor` |
|---|---|---|---|---|
| 1 | 12.04 | 314.94 | 0.0488 | 118.6 |
| 2 | 26.07 | 301.80 | 0.0483 | 125.0 |
| 3 | **17.47** | **299.91** | **0.0506** | 140.7 |

J2's rule — **discard the first run after a cold start** — reproduced, and on the
strongest available evidence: run 1's offset table scatters against run 2 at sd 0.0657,
while runs 2 and 3 agree at **0.0037**, an 18x tightening.  `Kv` across runs 2-3 agrees
to 0.63%, against J2's 0.9%.  Case temperature went 26 → 37 °C.

**But J2's thermal *mechanism* does not explain J3.**  J2 argued a cold motor reads
`Kv` low and rising as NdFeB loses flux with warmth.  J3's `Kv` went the other way,
314.94 → 299.91, *falling* as it warmed, while resistance rose 0.0488 → 0.0506 as
copper should.  So resistance follows the thermal story and `Kv` contradicts it.  The
rule survives because it rests on the table diff rather than on `Kv`; the mechanism is
now an open question rather than a settled one.  **Do not use the direction of a `Kv`
drift to infer motor temperature** on the strength of one joint.

#### The pre-existing table was worse, again

J3 arrived with an offset table of unknown provenance and no `moteus-cal-*.log` for its
serial, so step 4 used the two-run diff rather than history.  Its k=1 eccentricity was
**0.1619 rad elec (1.325° mech)**; the three fresh runs returned 0.0386 / 0.0414 /
0.0396 rad — a **4x improvement**, matching J2's 0.285 → 0.116 rad.  Saved as
`cal/j3-caltable-preexisting.json` before it was overwritten; the three runs are in
`cal/j3-caltable-run{1,2,3}.json`.

Two joints in a row have arrived with a materially worse table than a bare
recalibration produces.  At 80:1 the difference is 0.99′ → 0.24′ and both fit a 6′
budget, so nothing would have flagged either — but **the shipped table is not evidence
about the motor as it is now mounted**, and replacing it costs one bench session.

#### Final state, written to flash

```
rotor_to_output_ratio 1.0       servopos [nan, nan]
Kv 299.91    resistance_ohm 0.0506    fit_metric 17.47
poles 14     phase_invert 0
max_voltage 30    max_velocity 50
```

Bus held 24.00 V throughout; §2's protection was configured before the first spin and
never tested in anger.

### 2026-08-14, HD-17 attached — §4 steps 7-12 complete, joint tuned

80:1 confirmed off the drive's label.  Output flange **bare, unloaded, free to rotate
without limit** — the same conditions J1's §4b and J2's numbers were taken under, so all
three are comparable.  `rotor_to_output_ratio 0.0125` verified by readback per §3:
−0.337997 rotor rev read back as **−0.0042267** output against −0.0042250 expected.

#### Breakaway — 8x freer than J2, and that changes everything downstream

| | J3 (HD-17) | J2 (HD-25 II) |
|---|---|---|
| at the rotor | **0.020-0.070 Nm** | 0.260-0.320 Nm |
| at the output x80 | **1.6-5.6 Nm** | 20.8-25.6 Nm |
| as a fraction of design torque | 6-22% of 25 Nm | 35-43% of 60 Nm |

J3's *worst* site is 3.7x freer than J2's *best*.  This is what tripped `check`'s
uniformity gate and what §5's new subsection is about — at this magnitude the probe is
measuring rotor cogging, not drive preload, and `max/min` stops being diagnostic.  The
joint is not binding: the flange is smooth by hand, and one position probed eight times
spreads 2.00x on its own.

The `sse x kp` identity gives an independent **2.3 Nm at the output**, inside the direct
probe's 1.6-5.6 Nm.  Direct and inferred agreeing is the cross-check that says the
position reference is sound (§4b).

#### The sweep window, and why J2's squeeze did not recur

§4b's usable band is `breakaway/A < kp < max_torque/A`, width `max_torque / breakaway`.
J2's was 50/23 ≈ **2.2x** and its 15-point sweep returned nothing.  J3's is 20/4 ≈ **5x**,
and an 18-point sweep at a 0.002 rev step lost **no point to saturation** — peak torque
topped out at 18.9 Nm against the 20 Nm ceiling.  Lower friction widens the window at
both ends.

Chosen from it: **kp 12800, kd 160** (kd/kp = 0.0125, J1's bare ratio) — 0% overshoot and
a 0.057 s rise, the only point clean on both.

#### The overshoot was integral windup, and two wrong diagnoses came first

Carrying J2's `ki 30000` onto J3 produced **3.8% overshoot** where J2 had none — five
times the 0.7% J2 rejected as visible in frame.  Two explanations were tested and
falsified before the right one:

| hypothesis | prediction | result |
|---|---|---|
| underdamped | more kd damps it | kd over 4x did nothing; rise time 6x worse |
| torque saturation (§5) | worst where `kp x A` exceeds the ceiling | overshoot *rose* as kp *fell*; the unsaturated rows were worst — 45.7% at kp 1600 |
| **integral windup** | **scales with `ki/kp`** | **confirmed, monotonic** |

| `ki` | `ki/kp` | overshoot @0.002 | @0.010 |
|---|---|---|---|
| 0 | 0 | 0.0% | 0.7% |
| **2 500** | **0.20** | **0.0%** | **1.8%** |
| 5 000 | 0.39 | 0.0% | 2.5% |
| 10 000 | 0.78 | 1.5% | 4.8% |
| 30 000 | 2.34 | 3.8% | — |

J2 ran `ki 30000` against `kp 25600` — a ratio of **1.17**.  The same `ki` on J3's
`kp 12800` is **2.34**, double the integral authority J2 validated.  **`ki` does not
port between joints; `ki/kp` is the quantity that does.**

#### Integral action IS optional here — §4b's rule does not survive low friction

§4b says integral action is not optional, because J1 and J2 rest 12-14 arcmin out
without it.  **J3 rests at 2.00 arcmin with `ki 0`**, already inside a 6′ budget, because
the deadband is `friction/kp` and its friction is 8x lower.

`ki 2500` was still chosen — but for the arm, not the bench.  J3 is gravity-loaded, and
on an unloaded flange the integrator has almost nothing to correct, so these numbers
understate what it will be worth once the elbow carries weight.

`ilimit 9` clears the 5.6 Nm worst-case breakaway with the same ~1.6x margin J2's 35 gave
against its 21.6.  **It does not clear J3's 12 Nm static holding torque**, which is what
gravity will ask of the integrator once the arm is on — revisit it then.  §4b sizes
`ilimit` against breakaway alone, which is right for a bench flange and not sufficient
for a loaded joint.

#### Final state, written to flash

```
rotor_to_output_ratio 0.0125    servopos [-0.25, +0.25] output rev (BENCH)
kp 12800   kd 160   ki 2500   ilimit 9
max_voltage 30     max_velocity 50     phase_invert 0
Kv 299.91          resistance_ohm 0.0506   fit_metric 17.47
```

| step | resting error | overshoot |
|---|---|---|
| ±0.002 rev (0.72°) | **1.29′** (1.01-1.67) | **0.0%** |
| ±0.010 rev (3.60°) | **0.38′** | 1.5% |

Both inside a 6′ budget.  Bus held 24.00 V throughout; case 26 → 41 °C across the
session.  The joint was **rezeroed before the window was written** — it had parked at
+0.4912 output rev after the open-loop probes, outside any ±0.25 window, which is §4
step 9's trap and J2's exact experience.

#### Open on J3

- `servopos` is a **bench** value for a free flange, not J3's travel, and per §9 flash
  must keep a bench window or NaN — never surveyed limits, which live in RAM as the
  evidence that the axis was zeroed this power cycle.
- `config.py` still declares `position_min 0.0 / position_max 0.025` joint rev, a
  placeholder never checked against the machine.  **Survey it with
  `travel.py --id 3 survey` once the elbow is on the arm** (§9); that also puts J3's zero
  on a physical mark, which is what the `Confirm J3` handshake has been standing in for.
  `hard_stop_to_center` stays unused — there is no stop on this joint.
- Re-check `ilimit` against gravity load once the arm is mounted (above).
- Breakaway was measured on a bare flange.  It will rise once the elbow carries the
  wrist, and the cogging-dominated regime that broke the uniformity gate may not persist.

---

## J4 state as of writing

### 2026-08-15, bare-motor stage — §4 steps 0-6 run, blocked on magnet alignment

**J4 · Yaw** (motor id 4, controller serial `AEoAMVQwUBMgOTNO`, uuid
`90f73ee6-d84d-457c-91f4-672a17b4d178`, mj5208 + moteus r4.11, antagonistic Dyneema
capstan 5:1 **not yet fitted** — shaft bare).  First joint on `can1`, which was enabled
for the first time this session.

Two faults were found and they are unrelated: `can1`'s interrupt was declared on an
unconnected pin (§0, resolved), and the encoder magnet is **rigidly bonded but
misaligned** (Finding 17, open).  The joint is calibrated and its direction is verified,
but the calibration describes a geometry that has to be corrected before it is worth
keeping.

#### Step 0 — the best-arrived controller of the four

| key | arrived as | action |
|---|---|---|
| `id.id` | **4** | none — first controller not needing an id change |
| `motor_position.rotor_to_output_ratio` | **1.0** | none — correct for the bare stage |
| `servopos.position_min/max` | **nan / nan** | none — no stale window, no §7 trap |
| `servo.max_voltage` | 46 | → **30** (§2) |
| `servo.max_velocity` | **500** | → **50** (§2) |
| `motor.poles` | 14 | consistent with mj5208 |
| `motor.phase_invert` | 0 | same as J2 and J3 |

§4 step 0 calls a non-unity ratio "the expected case" on the strength of J2 and J3.  J4
breaks that run — but it arrived with `max_velocity 500`, which is the §2 regeneration
exposure at its worst on a **bare** motor, where nothing absorbs braking energy as heat.
Both protections were staged in RAM before the shaft was ever energized.

**The pattern is not "the ratio is wrong", it is "some precondition is wrong."**  Read
all of them.

#### The pre-existing table was *better* this time — and that turned out to be the clue

J4's shipped offset table has k=1 eccentricity **0.0139 rad elec (0.114° mech)**, against
J2's 0.285 and J3's 0.1619 — 12-20x better.  Two joints in a row had shipped tables worse
than a bare recalibration produced, and it was becoming a rule; it is not one.  Saved as
`cal/j4-caltable-preexisting.json`.

It gets replaced anyway — the magnet was re-bonded shortly before this session, so the
shipped table describes a geometry that no longer exists.

**Read this section together with the calibration results below.**  At the time it looked
like a mildly interesting exception to a two-joint pattern.  It is the control that
proves the motor can produce a clean table, and the fresh runs came back **52x worse**.

#### Encoder error matters ~16x more here than on J1-J3

At 5:1 the reduction divides encoder error by 5, not 80.  The shipped table's k=2
harmonic is **2.62′ at the joint**; the same error through J1's 80:1 would be 0.16′.
J4's budget is 30′ rather than 6′, so on the shipped table there was wide margin.

This is the paragraph that stopped being theoretical.  The low-reduction joints are the
ones where offset-table quality reaches the output, and the fresh calibrations put J4 at
**135′ against that 30′ budget** — see below.  J4, J5 and J6 are where this matters.

#### §8 first pass — the magnet is coupled

```
289 samples   span 3.1563 rev (1136.3°)   largest step 0.988 rev
```

| | J4 | J3 | J2 | J1 pre-bond |
|---|---|---|---|---|
| encoder hand-turn span | **3.1563 rev** | 3.689 | 1.866 | 0.18° |

Passes decisively on span.  **The `largest step` from this run is void** — at 9.6 Hz it
is a sampling artifact, not a measurement; the link fault below is why.  Re-run at full
rate afterwards, and note that passing this test turned out **not** to settle the magnet
question.

#### RESOLVED — `can1`'s interrupt was disabled, and the link was 110x slow

The first encoder run returned 289 samples in 30 s (**9.6 Hz**) where a 10 ms sample loop
should give ~92 Hz — **~94 ms per query against `can0`'s 0.85 ms p50**.  Root cause was
§0's GPIO16/GPIO24 fault.  Fixed, rebooted, and re-measured:

| | before | after | `can0` control |
|---|---|---|---|
| p50 query latency | ~94 ms | **0.62 ms** | 0.58 ms |
| p99 | — | 3.03 ms | 1.16 ms |
| encoder sample rate | 9.6 Hz | **92.4 Hz** | 92.5 Hz (J1) |

Calibration was deliberately **not** attempted until this was fixed.  A calibration is a
host-driven open-loop sweep that reads position as it goes, i.e. exactly the workload a
110x latency inflation can corrupt into a plausible-but-wrong offset table — the Finding 3
failure that cost J1 most of a session with `fit_metric` passing throughout.

`can1`'s p99 remains ~2.6x `can0`'s.  That is spi1 being the secondary SPI bus; it is far
inside the 20 ms budget at `CONTROL_RATE_HZ` 50, but worth remembering if J5 or J6 later
look sluggish.

#### §8 passed twice, and the magnet was still mounted wrong

Re-run at full rate: **2771 samples, span 2.6128 rev, largest step 0.01759 rev**, in
family with J2 (0.0071) and J3 (0.0157).  Three bare calibrations then agreed to a
constant shift of **−0.0022 rad elec against sd 0.0133** — a shift/scatter ratio of 0.17,
where J1's slipping magnet was 15.  The magnet was rigidly bonded.

It was bonded in the wrong position, which neither §8 test can see.  That is Finding 17,
and it is why §8 now has an amplitude gate:

| table | range, rad | k=1 | k=2 | total RSS, deg mech |
|---|---|---|---|---|
| J2 fresh x3 | ~0.40 | 0.112-0.118 | ~0.091 | 1.19-1.23 |
| J3 fresh x3 | ~0.16 | 0.039-0.041 | ~0.038 | 0.47-0.52 |
| J4 **shipped** | 0.096 | 0.0139 | 0.0266 | 0.26 |
| **J4, first bond** | **3.38** | **~0.357** | **~1.38** | **11.71** |

k=2 dominant pointed at tilt or air gap rather than centring.  At 5:1 that was **135′ at
the joint against a 30′ budget** — 4.5x over, where the same defect through 80:1 would
have been 8.5′ and merely marginal.

`fit_metric` was 12.7-13.0 on all three runs, comfortably under moteus's re-optimize
threshold of 30.  It flagged nothing, exactly as in §8's J1 case: each calibration was
internally consistent and described a real geometry, just a bad one.

#### Re-bonded 2026-08-15 — best magnet on the machine

| | first bond | after re-seat |
|---|---|---|
| total harmonic content | 11.71° | **0.324°** |
| k=1 | 0.357 rad | **0.0270** |
| k=2 | 1.383 rad | **0.0265** |
| slip shift (sd) | −0.0022 (0.0133) | **−0.0012 (0.0049)** |
| at the joint through 5:1 | 135′ | **3.88′** |

A **36x** improvement, and 0.324° is better than J3's 0.47° and J2's 1.19° — the cleanest
table on this machine.  Confirmed against two independent prior runs (run 3 vs run 2:
−0.0012 rad, sd 0.0049; run 3 vs run 1: −0.0004 rad, sd 0.0040).  Against a 30′ budget
there is now **7.7x margin**.

The measurement scatter tightened 2.7x alongside the harmonics, which is worth noting on
its own: a well-positioned magnet does not merely produce a better table, it produces a
more *repeatable* one.

`Kv` came back **295.82 / 297.16 / 299.31** — a 1.2% spread, runs 2-3 agreeing to 0.72%.
The first bond's unexplained 11% outlier (333.63 against 298.20 / 299.56) did not recur,
which retrospectively makes it another symptom rather than a mystery.  `fit_metric`
17.85 / 18.83 / 18.85, resistance rising 0.0490 → 0.0523 as it warmed.

#### ~~The direction check corroborates it~~ — WITHDRAWN

The first bond's direction check read **1.35x** asymmetric at identical current, against
J2's 1.04x and J3's 1.02x, and this section originally cited that as independent
confirmation of the misalignment.

**It survived the re-bond**, reading 1.45x against a 36x better table — so it was never
caused by commutation.  It was an artifact of `tune.py`'s own probe: `_open_loop` settled
for a fixed 0.3 s after `set_stop`, and a bare rotor at 10-14 rev/s does not stop in that
time, so the second probe spent its window reversing a still-moving rotor.  The faster
direction flipped when the probe order was reversed, which no plant asymmetry can do.
Fixed with `_wait_for_rest`; see Finding 18.

**J4 never had a torque asymmetry.**  Current state, three consecutive runs:

```
+0.100 Nm -> +6.640 / +6.808 / +6.422 rev/s
-0.100 Nm -> -6.837 / -6.878 / -6.732 rev/s     ratio 1.03x / 1.01x / 1.05x
```

In line with J2 and J3.  The misalignment finding rests on the harmonics alone, which is
where the evidence always was.

#### Current state, in flash

```
rotor_to_output_ratio 1.0       servopos [nan, nan]
Kv 299.31    resistance 0.0522    fit_metric 18.85    poles 14   phase_invert 0
max_voltage 30                  max_velocity 50
harmonic content 0.324 deg mech (k=1 0.0270, k=2 0.0265)
```

**§4 steps 0-6 are complete.**  Encoder verified, magnet bonded *and* aligned, direction
correct and symmetric, bus protection set and persisted.  The joint is ready for the
capstan at step 7.

#### Next — fit the capstan, then §4 steps 7-12

1. Fit and tension the antagonistic Dyneema pair
2. `conf set motor_position.rotor_to_output_ratio 0.2`, verify by readback (§3)
3. `servopos` in output rev — check where the rotor actually parked first (§4 step 9)
4. `check` **without** `--bare` — expect §5's cogging-dominated regime, where absolute
   spread is the gate and `max/min` is not
5. Rescale PID by N² = **25x**, not 6400x — J4 is the first joint where that factor is
   small enough that the stock gains are merely wrong rather than absurd
6. `homing.py --id 4 --measure` to settle `hard_stop_to_center`, and re-measure it after
   **any** re-tension

---

### 2026-08-15, capstan fitted — §4 steps 7-11 complete, joint commandable

The plan above survived contact, with two exceptions worth stating before the numbers:
**step 3 is more dangerous than it reads** (the ratio change moves the position
reference, so a window computed before it brackets nothing after — Finding 25), and
**step 6 is in the wrong order** (homing centres under a position loop, so it cannot run
until step 5 has given it gains that hold).  `--measure` is also not the tool the line
implies: it runs no seek, it prompts on `input()`, and its number means nothing unless
zero is already at the stop.

Final state, all **in RAM** — §4 step 12 has not been run:

```
rotor_to_output_ratio 0.2      kp 100    kd 1.25    ki 1.0    ilimit 0.0
max_velocity 10 (= 50 rotor rev/s)      max_current_A 35      max_voltage 30
travel 123.47 deg    hard_stop_to_center 0.1715 joint rev    zero 0.96 deg from centre
```

#### Breakaway — the freest joint on the machine, and the gate flips accordingly

| | J4, 5:1 capstan | J3, HD-17 | J2, HD-25 II |
|---|---|---|---|
| breakaway at the rotor | **0.020-0.060 Nm** | 0.022-0.056 | 0.26-0.32 |
| breakaway at the joint | **0.10-0.30 Nm** | 1.76-4.48 | 21-26 |
| absolute spread | **0.030-0.040 Nm** (limit 0.10) | 0.050 | 0.060 |
| max/min | 2.20-3.00x | 2.55x | — |

§5 predicted "expect this path on J4/J5 — 5:1 capstans will read freer still."  Half
right, and the half that is wrong is the more interesting one: **at the rotor J4 reads
almost exactly like J3.**  The 16x difference is entirely the reduction.  What §5 got
right is which statistic applies — at 0.03 Nm these probes are measuring mj5208 cogging,
not capstan preload, so absolute spread is the gate and the 2.2-3.0x ratio is the
scale-free artifact rather than evidence of binding.

#### Commanded moves — this is what step 11 buys

After the N²=25 rescale, ±5° steps at a 0.8 Nm ceiling:

```
+5 deg   err -0.54 deg     -5 deg   err +0.22 deg     return  err -0.27 deg
peak |torque| 0.166-0.258 Nm
```

The residual is friction ÷ kp and nothing else: 0.15 / 100 = 0.0015 rev = 0.54°.  It is
the §4b argument for integral action arriving on a joint where it can be read off in one
line — and **`ilimit` is still 0, so the shipped `ki` is inert.**  That is the next
thing this joint wants.

#### Travel, and why a hand measurement was not good enough

Three measurements of the same joint, and they do not agree:

| method | travel | note |
|---|---|---|
| hand, before tensioning | 127.00° | reproduced to 0.6° a session later |
| powered both stops, 1.2 Nm, before tensioning | **135.68°** | 8.7° more than the hand |
| powered both stops, 1.2 Nm, after tensioning | **123.47°** | repeats to 0.4° |

The joint did not change between the first two — the hand survey reproduced itself
afterwards to 0.6°, which rules out capstan slip.  **The motor simply pushes further
into a compliant stop than a hand does**, and it did so unequally: 6.96° on the positive
side against 1.12° on the negative, a 6x asymmetry.  That is the signature of an
antagonistic pair whose two cords are not equally tensioned, since each direction loads
a different cord.

Two consequences, and the first is the one that bites:

- **`hard_stop_to_center` is a function of the torque used to find it.**  Measure it the
  way homing will find the stop — powered, at `homing_max_torque` — or the number
  describes a pose the seek will never stop at.
- Tensioning the pair moved the powered travel 135.68 → 123.47°, i.e. **`hard_stop_to_center`
  moved 6.1° on a job that touched no encoder and no stop.**  The instruction to
  re-measure after any re-tension is not a formality.

`config.py` said 0.22 and `homing.py` said 0.16.  Both are now 0.1715, measured.

#### §9's lattice compensation, verified on a capstan at last

§9 derived the rezero-snap correction from an 80:1 measurement and asked for it to be
checked here, where one rotor turn is **72°** at the joint rather than 4.5°.  Two homing
runs:

| | snap at the stop | centring target | zero vs true centre |
|---|---|---|---|
| run 1 | +13.21° | 0.1764 → 0.2131 | — |
| run 2, after tensioning | +16.43° | 0.1709 → 0.2165 | **0.96°** |

Different lattice points both times, both compensated, and the second was verified
against a powered seek of both stops afterwards.  **Zero landed 0.96° from the
mechanical midpoint against a ±36° worst case.**  The mechanism §9 describes works.

#### The limits homing stamps are not the limits it measured

Verifying run 2 against a fresh both-stop seek turned up a defect in `homing.py` that
the 80:1 joints would never have shown:

| | stop found | servopos stamped | |
|---|---|---|---|
| positive | +0.1741 | +0.1825 | **3.02° past the stop** |
| negative | −0.1688 | −0.1593 | 3.44° short of it |

The window is stamped as `±hard_stop_to_center` about `center_residual` — *where
centring happened to stop* — so `centering_tolerance` becomes limit-placement error one
for one.  At 0.01 rev that is 3.6°, and on the positive side it means **the firmware
would permit a command into the joint's own hard stop.**

The stop is the measured reference and the centre is derived from it, so the limits
should be stamped from the stop: `min = stop`, `max = stop + travel`.  Recorded in
`homing.py` beside the code rather than fixed in a commissioning session, because it
changes the frame every homed joint reports in.

#### What `check` learned here, and it was not about J4

Three defects in `tune.py` surfaced, none of which could appear on a joint with a
harmonic drive's friction, and one of which drove J4 into its hard stop.  They are
Findings 26 and 27; the short version is that **every probe in that file assumed the
joint would stop itself**, which an HD-25 does and a 5:1 capstan does not.  Probes now
brake to rest under a bounded damping torque, and the breakaway sites are aimed from the
stage anchor rather than from wherever the previous probe drifted to.

One caveat left open: the brake ceiling is each probe's own torque, which on a joint
this free is barely above the friction it is fighting, so a repositioning hop still
overshoots ~2.4x.  The authorisation the operator actually gave is `--probe-max`, and
using that as the brake ceiling would arrest roughly 3x harder while still never
exceeding what was allowed.

#### Open on J4

- ~~`hard_stop_to_center`: `config.py` says 0.22, `homing.py` says 0.16~~ **Closed** —
  both replaced by **0.1715 joint rev**, measured by seeking both stops under power at
  1.2 Nm.  Re-measure after **any** re-tension: tightening the pair moved it 6.1°.
- ~~Breakaway is expected to land in §5's cogging-dominated regime~~ **Closed** —
  it did, at 0.020-0.060 Nm at the rotor, and absolute spread is the gate as predicted.
  The half that was wrong: at the ROTOR this reads like J3's HD-17 rather than freer.
- **`ilimit` is still 0, so `ki` is still inert** — and this joint now has a measured
  reason to fix that.  Commanded moves rest 0.22-0.54° from target, which is exactly
  friction ÷ kp at the new gains.  Proportional action cannot remove it.
- **§4 step 12 has not been run.**  Everything is RAM: ratio, gains, both ceilings,
  limits.  A power cycle reverts `rotor_to_output_ratio` to 1.0, which re-arms the
  preflight deadlock that moved J4 into `STAGED_JOINT_DEFS` in the first place.  Flash
  before moving that entry back, and set `servopos` NaN before flashing (§9).
- **The sweep has not been run, deliberately.**  J5 and J6 are not fitted, so the
  inertia is a fraction of what this joint carries in service and any gains measured now
  describe a bare capstan.  The N²=25 rescale is a starting point, not a tuning.
- **The two capstan cords give unequally** — 6.96° against 1.12° under 1.2 Nm before
  tensioning.  The re-tension was to tighten rather than to balance, and the asymmetry
  was not re-measured afterwards.  It biases where homing places zero, since the seek
  loads one cord and the centring move loads the other.
- `check`'s brake ceiling is each probe's own torque, which on a joint this free is
  barely above the friction it opposes; `--probe-max` is the operator's actual
  authorisation and would arrest ~3x harder.  Until then J4/J5 need a generous
  `--max-excursion` — 45° was not enough to finish three sites at 0.12 Nm.
- ~~`tune.py caltable` has no amplitude gate~~ **Closed** — added, gating total RSS
  harmonic content at 2.5° mech.  Validated against every saved table: J2/J3 fresh runs
  pass at 0.47-1.23°, the misaligned J4 table fails at 11.71°.  It also fails J2's
  *shipped* table at 2.66°, correctly — harmless at 80:1, but 32′ against a 30′ budget on
  a 5:1 capstan.
- ~~Run 3's 11% `Kv` outlier~~ **Closed by disappearance** — did not recur after the
  re-bond (1.2% spread across three runs), so it was a symptom of the misalignment.
- `_step` in the sweep path still settles on a fixed 0.3 s timer (Finding 18).  A
  closed-loop step ends settled rather than coasting so the bug does not arise there, but
  revisit it if a sweep ever looks direction-dependent.

---

## J5 state as of writing

### 2026-08-16, bare-motor stage — §4 steps 0-6 complete

**J5 · Pitch** (motor id 5, controller serial `AC4AJFQwUBEgOTNO`, uuid
`592647a2-a1c1-4ca2-b66f-7810ad97bf4c`, mj5208 + moteus r4.11, antagonistic capstan 5:1
**not yet fitted** — shaft bare).  Second joint on `can1`.

The joint is calibrated, its magnet is bonded and adequately aligned, and its direction
is verified.  It is ready for the capstan at step 7.

The session's one real fault was **not** the one the tooling named.  A loose motor phase
lead presented as an encoder-versus-phase calibration failure, and the thing that
identified it was the winding resistance — see Finding 31, and read it before believing
any calibration error message on the joints still to come.

#### Step 0 — the second-best-arrived controller, and a new category of wrong

| key | arrived as | action |
|---|---|---|
| `id.id` | **5** | none — correct, as J4 |
| `motor_position.rotor_to_output_ratio` | **1.0** | none — correct for the bare stage |
| `servopos.position_min/max` | **nan / nan** | none — no stale window, no §7 trap |
| `servo.max_voltage` | 46 | → **30** (§2) |
| `servo.max_velocity` | **500** | → **50** (§2) |
| `servo.max_current_A` | 100 | deferred — a per-joint cap belongs with the capstan (§9) |
| `motor.poles` | 14 | consistent with mj5208 |
| `motor.phase_invert` | 0 | same as J2, J3, J4 |
| **`servo.pid_position.kp`** | **15** | **→ 4 before the N² rescale** |

Both §2 protections were staged in RAM before the shaft was ever energized, then
persisted by `--calibrate`'s own `conf write` (§6).  `servopos` was already NaN, so
nothing bad went into flash alongside them.

The `kp = 15` is new in kind.  Every previous surprise at step 0 has been a *limit*
arriving wrong — a stale `servopos`, a pre-set ratio, a 46 V ceiling.  This is the first
**gain** to arrive wrong, left over from an unrelated project on the same controller.  It
is inert at the bare stage and does nothing until a position loop closes, which is
exactly what makes it easy to carry: the N²=25 rescale would have started from 375
instead of 100 and nothing in the sequence would have said so.

**Step 0's rule is unchanged and this is a fourth instance of it: read all of them.**
Four controllers have now arrived with a different precondition wrong each time, and no
two have been the same key.

#### `can1` is fully healthy now, and this is the first measurement that says so

J4's session found and fixed the GPIO16/GPIO24 interrupt fault (§0, Finding 16), but it
measured the fix on the joint that had exposed it.  J5 is the independent confirmation,
and `can1` is now indistinguishable from `can0`:

| | J5 on `can1` | J1 on `can0` | J4's session, `can1` |
|---|---|---|---|
| p50 | **0.56 ms** | 0.58 ms | 0.62 ms |
| p99 | **1.47 ms** | 1.55 ms | 3.03 ms |
| failures | 0 / 200 | 0 / 200 | — |

The p99 asymmetry J4's session attributed to spi1 being the secondary bus did not
reproduce.  The encoder run below sampled at **89.2 Hz**, in family with `can0`'s 92.5.
Nothing on this bus needs to be treated as second-class.

`can-bringup@can1` is still **enabled=disabled** — it is up because it was started by
hand.  §0 says to enable it once J4-J6 are wired, which they now are; until that is done
`can1` does not survive a reboot.

#### §8 — the largest hand-turn span on the machine

```
2675 samples   span 4.6183 rev (1662.60 deg)   largest step 0.02353 rev
```

| | J5 | J4 | J3 | J2 | J1 pre-bond |
|---|---|---|---|---|---|
| span | **4.6183 rev** | 2.6128 | 3.689 | 1.866 | 0.18° |
| largest step | 0.02353 | 0.01759 | 0.0157 | 0.0071 | — |

The largest step is also the largest of the four, and it is not a discontinuity: at
89.2 Hz, 0.02353 rev between samples is 2.1 rev/s of hand speed.  Read the step against
the sample rate or it means nothing — J4's first run recorded a 0.988 rev "step" that was
purely the 9.6 Hz sampling of a broken interrupt.

#### The shipped table described a geometry that no longer existed

| table | k=1 | k=2 | total RSS | at 5:1 |
|---|---|---|---|---|
| J5 **shipped** | **0.6656** | 0.5204 | **6.93°** | 83.1′ |
| J5 first bare runs | 0.083-0.089 | 0.313 | 2.65-2.67° | 32′ |
| J5 **current** | 0.066-0.069 | **0.197** | **1.71°** | **20.5′** |

Saved as `cal/j5-caltable-preexisting.json`.  It fails the 2.5° gate at 6.93° and it is
**k=1 dominant**, where every fresh run on this motor is k=2 dominant — a different
defect entirely, not a worse version of the same one.  Two joints in a row have now had
shipped tables that describe a mounting the motor no longer has, in opposite directions:
J4's was 52x *better* than its fresh runs, J5's is 4x worse.

§8's rule holds in both directions and is worth restating as a symmetry: **a shipped
table is evidence about a geometry, not about this one.**  Save it, read it, and do not
let it argue either way.

#### The magnet is the best-bonded on the machine

Three calibrations per state, compared index by index:

| | shift | sd | ratio |
|---|---|---|---|
| J5 run 1→2 | +0.0003 rad | 0.0067 | **0.045** |
| J5 run 2→3 | +0.0005 | 0.0039 | 0.13 |
| J5 current 1→2 | +0.0018 | 0.0053 | 0.34 |
| J5 current 2→3 | −0.0002 | 0.0026 | 0.08 |
| J4, rigidly bonded | −0.0022 | 0.0133 | 0.17 |
| J1, loose magnet | — | — | **15** |

Six calibrations across two different sensor positions and the table reproduces every
time.  **J5's magnet has never been in question**, which is worth stating plainly because
the harmonic content below is a magnet-adjacent number and the two get conflated.

#### Re-seating the CONTROLLER fixed a magnet-shaped fault

The first three bare calibrations came back at **2.65-2.67°**, reproducible to four
significant figures, k=2 dominant — §8's tilt-or-air-gap signature.  At 5:1 that is
**32′ against a 30′ budget**, so it failed the gate, but only by 6%.

The 2.5° limit was set 2x above the worst healthy joint (J2, 1.23°) and 4.7x below the
observed fault (J4, 11.71°), and J5 landed in the middle of that untested gap.  Six
percent over a limit calibrated on two points is not, by itself, an argument.  **The
sibling comparison is:** J4 is the identical motor in the identical 5:1 wrist mount and
sits at 0.324° since its re-seat, so 2.65° was demonstrably not the floor for this
hardware.

What resolved it is the part worth carrying forward.  **The sensor is on the controller
board, so the air gap is set by how the board sits — not by the magnet.**  Re-seating the
board alone, with the magnet untouched:

| | before | after | change |
|---|---|---|---|
| k=1 | 0.0820-0.0887 | 0.0656-0.0694 | 1.25x |
| **k=2** | **0.3121-0.3137** | **0.1965-0.1978** | **1.59x** |
| total RSS | 2.647-2.673° | **1.708-1.724°** | 1.55x |
| at 5:1 | 31.8-32.1′ | **20.5-20.7′** | — |
| `fit_metric` | 15.4-16.2 | **13.1-13.7** | — |

§8's k-diagnosis says k=2 dominant means *tilt or air gap* rather than centring, and it
pointed at the right component: the fix was mechanical, on the board, and it left k=1
nearly unchanged while moving k=2 by 1.6x.  **A k=2-dominant table on an r4.11 is a
reason to look at the board's seating before touching the magnet's bond** — the cheaper
intervention, and on this joint the correct one.

The measurement scatter tightened alongside it, exactly as J4 recorded:

| | `Kv` across three runs | spread |
|---|---|---|
| J5, worse gap | 267.45 / 289.07 / 308.76 | **15.4%** |
| J5, current | 292.13 / 295.35 / 300.53 | **2.9%** |
| J4, after re-seat | 295.82 / 297.16 / 299.31 | 1.2% |

That is the second joint on which **a better-positioned magnet produced a more
repeatable table, not merely a better one.**  J4's section noted it and closed an 11% `Kv`
outlier "by disappearance"; J5 reproduces the effect at 5x the amplitude, which makes it
a rule rather than an anecdote.  A wide `Kv` spread across repeat calibrations is worth
treating as a symptom in its own right.

#### Where this leaves the budget

20.5′ against J5's 30′ budget is **32% margin**, and the gate passes.  It is still 5.3x
J4's 0.324°, so more is available from further work on the board's seating — but it is no
longer required, and the capstan is the next thing that matters.

#### Direction — correct, with an asymmetry to re-check after the capstan

```
+0.100 Nm -> net +0.666 rev, mean vel +6.793 rev/s, |q| 2.66 A
-0.100 Nm -> net -0.532 rev, mean vel -5.979 rev/s, |q| 2.64 A
direction OK: +torque -> +position, both directions broke away
```

Bus 24.00 V throughout, board 33 → 35 °C.

The terminal speeds differ **1.14x** at currents that differ 0.8%, and it read 1.12x
before the board was re-seated — so it is stable across a 1.55x change in table quality
and is not a commutation artifact of the offset table.  Two reasons not to act on it yet:

- J4's identical-looking 1.35x asymmetry was **withdrawn** — it was Finding 18's fixed
  settling timer, not the plant.  That is fixed (`_wait_for_rest`), and J4 now reads
  1.01-1.05x through the same code path, so J5's 1.14x is not the same bug.  But it is a
  reminder that this probe has been wrong about exactly this before.
- A free rotor's terminal speed is set by windage, cogging and bearing drag, none of
  which this probe controls.  It is a direction *gate*, not a drag measurement.

**The real test is Finding 24's technique** — closed-loop velocity at steady current
across several speeds, fitted per direction — and it needs the capstan on.  Run it at
step 10 and compare the intercept against the slope: a symmetric intercept with an
asymmetric slope is a commutation offset, and J1 is the worked example.

#### Current state, in flash

```
rotor_to_output_ratio 1.0       servopos [nan, nan]
Kv 300.53   resistance 0.0516   fit_metric 13.06   poles 14   phase_invert 0
max_voltage 30                  max_velocity 50    max_current_A 100
pid_position kp 15 (STALE -- set 4 before the N^2 rescale)
harmonic content 1.710 deg mech (k=1 0.0684, k=2 0.1965) = 20.5' at 5:1
```

**§4 steps 0-6 are complete.**  Encoder verified, magnet bonded and adequately aligned,
direction correct, bus protection set and persisted.

#### Next — fit the capstan, then §4 steps 7-12

J4 ran this same path on 2026-08-15 and its section records where the written order was
wrong.  Both corrections apply here:

1. Fit and tension the antagonistic pair.  Measure how unequally the two cords give
   *before* tensioning — J4's differed 6.96° against 1.12° and that asymmetry is still
   open, so a second data point is worth having.
2. `conf set servo.pid_position.kp 4` — undo the inherited gain **before** rescaling, or
   step 5 lands on 375.
3. `conf set motor_position.rotor_to_output_ratio 0.2`, verify by readback (§3).  **This
   moves the position reference** — Finding 25 — so any `servopos` computed before it
   brackets nothing after.  Read where the rotor actually parked, then write the window.
4. `conf set servo.max_velocity 10` — §2's table: 10 output rev/s is 50 at the rotor.
   Setting the ratio without restating this is Finding 28, and it has been inert on
   J1-J3 ever since.
5. `check` **without** `--bare`, with a generous `--max-excursion`.  Expect §5's
   cogging-dominated regime — absolute spread is the gate, `max/min` is the artifact —
   and expect J4's 0.020-0.060 Nm at the rotor.  45° was not enough room on J4.
6. Rescale PID by N² = **25x**, then tune.
7. Only then `homing.py --id 5 --measure`, which needs gains that hold before it can
   centre anything.  J4's section is explicit that the written order has this backwards.
8. `conf write`, with `servopos` set NaN first (§9).

### 2026-08-16, capstan fitted — §4 steps 7-12 complete, flashed

The plan above survived contact.  It needed one structural change its own numbering
could not have anticipated, and the change came from the operator rather than from the
machine: **J5 has no hard stop to home against** — its travel is bounded by cables
(§4c, corrected).  So plan step 7 (`homing.py --measure`) was not run at all, and what
replaced it is the whole reference scheme: **park by hand at mechanical centre, stamp
`servopos` around the parked pose, refer everything to that.**

The load was J6 and nothing else — no camera payload — and the joint was mechanically
supported throughout.  Final state, **in flash**:

```
rotor_to_output_ratio 0.2    kp 100   kd 1.25   ki 1.0 (inert)   ilimit 0
max_velocity 10    max_current_A 35    max_voltage 30    servopos [nan, nan]
```

`servopos [-0.046869, +0.153131]` lives in RAM only, as §9 requires — ±36° about a
hand-parked centre that reads **+0.053131 output rev** in the post-ratio frame.

#### Finding 25 reproduced, at one turn instead of four

| | J4 | **J5** |
|---|---|---|
| shift on setting the ratio | −4.000031 rotor rev | **−1.000000 rotor rev** |
| at the joint | 288° | **72°** |
| against total travel | 288° vs 123° — larger than the joint | 72° vs ~126° |

The pose read 1.265656 rotor rev before and 0.053131 output rev after, where naive
scaling gives 0.253131 — different by exactly one turn, with nothing touching the arm.
**Two joints, two different integer numbers of turns**, which is the argument against
ever carrying a `servopos` across the ratio change: the error is not a constant you can
correct for.  Setting the window NaN first and reading the parked pose afterwards costs
one extra command and removes the failure entirely.

#### The gravity moment is 0.008 Nm, and one hold cannot measure it

This joint was expected to be the first where gravity acts in the plane of motion, and
the commissioning plan was written around a **2.2 Nm** figure inherited from J4's
`design_torque`.  Measured, with J6 on and no payload:

| | at the joint |
|---|---|
| **gravity moment at centre** | **−0.008 Nm** |
| friction, as the position loop sees it at rest | 0.022 Nm |
| the inherited placeholder | 2.2 Nm — **275x too large** |

Gravity is *smaller than the joint's own friction*, so J5 holds itself, and every
consequence derived from the placeholder — droop, `centering_max_torque` being under
the load, `stall_torque_threshold` colliding with it — is moot at this load.  **Re-derive
it if a camera is ever fitted**; nothing here transfers.

The measurement technique matters more than the number, because the obvious method
fails silently.  A single position hold reports **+0.0262 Nm**, which is neither gravity
nor friction: the loop comes to rest *inside the friction deadband*, so what it supplies
is the residual.  Approaching one target from both sides separates them, because
**friction flips sign with the approach direction and gravity does not**:

```
from BELOW  +0.0137 Nm       from ABOVE  -0.0297 Nm
gravity  = (below + above)/2 = -0.0080 Nm
friction = |below - above|/2 =  0.0217 Nm
```

Both estimates of the same hold agree by a second route — holding torque +0.0262 Nm
against `err x kp` of −0.0253 Nm, which is 3% and opposite in sign as it should be.
**On any joint whose friction exceeds its gravity, a one-sided hold measures neither.**

#### Breakaway — the freest joint on the machine, load included

| | **J5** (J6 attached) | J4 (bare output) | J3, HD-17 |
|---|---|---|---|
| at the rotor | **0.015-0.030 Nm** | 0.020-0.060 | 0.022-0.056 |
| at the joint | **0.1-0.2 Nm** | 0.10-0.30 | 1.76-4.48 |
| absolute spread | **0.015 Nm** (limit 0.10) | 0.030-0.040 | 0.050 |
| max/min | 2.00x | 2.20-3.00x | 2.55x |

Cogging-dominated exactly as §5 predicted for a 5:1 capstan, so absolute spread is the
gate and the 2.00x ratio is the scale-free artifact.  Sites spread over ±12.5° only, so
read this with §4c's caveat: it is uniformity over *that*, not over a revolution.

The result worth noting is the comparison across the load boundary — **J5 carrying J6
reads freer than J4 carrying nothing.**  At this reduction the load contributes less than
the scatter between probe sites.

#### Direction, and why the asymmetry did not settle

```
+0.150 Nm -> net +0.181 rev, mean vel +0.584 rev/s, |q| 0.69 A  [broke away during ramp]
-0.150 Nm -> net -0.207 rev, mean vel -0.235 rev/s, |q| 0.80 A  [broke away during ramp]
direction OK: +torque -> +position, both directions broke away
```

The gate passed, which is the safety-critical part — a capstan can be wound to invert the
sign, and a position loop closed around an inverted joint is positive feedback.

The **2.48x velocity asymmetry** is *not* comparable to the 1.14x measured bare, and
should not be recorded as a worsening.  Both probes broke away partway up the ramp, at
different torques, so they spent different times accelerating under different loads —
the mean velocities are not measurements of the same thing.  §5 already says this probe
is a direction gate and not a drag measurement.  **Finding 24's technique is still the
open item**, and it is now cheap: the joint is commandable.

#### Commanded moves — ±10° at 0.1 joint rev/s

```
  +10 deg   err -0.191 deg   torque +0.0531 Nm
centre      err +0.103 deg   torque -0.0314 Nm
  -10 deg   err +0.140 deg   torque -0.0394 Nm
centre      err -0.020 deg   torque +0.0051 Nm
```

**0.02-0.19° against J4's 0.22-0.54°** through the identical rescale — because the
residual is friction ÷ kp and J5's friction is a fraction of J4's.  Bus held 24.00 V and
the board went 24 → 27 °C across the whole session, no fault at any point.

#### The probes overshot the excursion budget by 6.3°

`check` ran with `--max-excursion 25` and left the joint **31.32° from the anchor**.  This
is J4's documented open caveat arriving on a second joint: the brake ceiling is each
probe's own torque, which on a joint this free is barely above the friction it opposes, so
a repositioning hop overshoots.  The budget is enforced from the pose a stage *starts* in
and does not account for the braking overshoot that ends it.

Harmless here — the joint had ~63° a side — but **it is the margin that protects a joint
whose bound is cables**, and it should not be assumed tight.  `--probe-max` as the brake
ceiling remains the fix J4's section proposes.

#### Open on J5

- **Nothing homes this joint.**  `hard_stop_to_center` is −0.23 in `config.py:320` and
  −0.2 in `homing.py:122`, they disagree, neither was measured, and **neither can be
  measured the way J4's was** because there is no stop to seek.  `homing_max_torque` 3.0
  and `stall_torque_threshold` 2.0 are placeholders aimed at cables.  Decide what this
  axis references before running anything in `homing.py` against it.
- **Zero is not persistent.**  The reference is a hand-parked pose in RAM, so a power
  cycle loses it and `servopos` comes back NaN by design (§9).  Re-park and re-stamp each
  session until the question above is answered.
- **`servo.pid_position.ki = 1.0`, and it is now in flash.**  J6's section records this as
  that joint's step-0 anomaly; **J5 has it too and J5's step-0 table does not list it**, so
  it was carried unnoticed.  Inert while `ilimit` is 0 — and armed the instant anybody
  sets `ilimit`, which §4b says they should.  Set both deliberately.
- **`ilimit` is still 0, so `ki` is inert** — the same open item J4 carries.  Unlike J4,
  J5 has no measured reason to fix it yet: its residual is 0.02-0.19°, not 0.22-0.54°.
- **The sweep has not been run.**  Gains are the N²=25 rescale, not a tuning.  Unlike
  J4's deferral this one is *not* for want of representative inertia — J5 is carrying its
  real load — so the sweep would mean something here whenever it is wanted.
- **Finding 24's per-direction drag fit** is still the outstanding way to settle the bare
  1.14x direction asymmetry.  Now cheap, and the reason to do it is that J5 is the joint
  the question was raised on.
- **J5's 5.3x harmonic content over J4** (1.710° vs 0.324°) is unchanged and unexplained.
  It passes at 20.5′ against a 30′ budget, and the capstan is now on, so the cheap window
  for another attempt at the board's seating has closed.

---

## J6 state as of writing

### 2026-08-16, bare-motor stage — §4 steps 0-6 run, **step 4 unresolved**

**J6 · Roll** (motor id 6, controller serial `AEYALlQwUBMgOTNO`, mj5208 + moteus r4.11,
**direct drive, N = 1** — shaft bare).  Third joint commissioned on `can1`, and the only
controller answering on it during this session: J4 and J5 were both off the bus, so `can1`
was neither empty (§0) nor shared.

J6 is the first joint where **no reduction stands between the encoder and the output**,
and that changes which numbers matter.  It is also the first joint to finish the bare
stage with a **measurement still moving**, and that is recorded here rather than smoothed
over — see Finding 32.

**Read this before treating the axis as commissioned:** its winding resistance rose 32%
across four calibrations and has not been explained.  Everything else passed.

#### Step 0 — a fifth controller, a fifth different precondition wrong

| key | arrived as | action |
|---|---|---|
| `id.id` | **6** | none — correct |
| `motor_position.rotor_to_output_ratio` | **1.0** | none — correct, and correct *permanently* at N=1 |
| `servopos.position_min/max` | **nan / nan** | none — no stale window, no §7 trap |
| `servo.max_voltage` | 46 | → **30** (§2) |
| `servo.max_velocity` | **500** | → **50** (§2) |
| `servo.max_current_A` | 100 | deferred — see the open items |
| `motor.poles` | 14 | consistent with mj5208 |
| `motor.phase_invert` | **1** | left alone — matches J1; J2-J5 are all 0 |
| `servo.pid_position.kp` / `kd` | 4.0 / 0.05 | stock |
| **`servo.pid_position.ki`** | **1.0** | **left alone, inert — see below** |
| `servo.pid_position.ilimit` | 0 | stock, which is what makes `ki` inert |

Found by `--dump-config` diffed against J1, which is the cheapest form of step 0 and is
how J5's stale `kp` was found.

**J6 is the fifth controller and the fifth distinct key to arrive wrong**, which retires
any hope that this stabilises.  The new one is `ki = 1.0` where stock is 0.  It is
*inert* — `ilimit` is 0, so the integrator cannot accumulate — and it was left in place
deliberately, because at N=1 there is no N² rescale waiting to multiply it (the trap that
made J5's `kp = 15` dangerous).  **It must still be set deliberately before any position
loop closes**, because §4b's conclusion for this machine is that integral action is not
optional, and whoever sets `ilimit` will silently arm this value.

**`servo.pid_position.sign = -1` is NOT an anomaly.**  J1 carries it too, so it is the
firmware default on this build.  Recorded because it looks exactly like the kind of thing
step 0 is hunting and would otherwise be re-investigated on every remaining joint.

#### §4 step 2 — the hand-turn test was NOT run, and what stood in for it

**This is a deviation from the written sequence and is flagged as one.**  The encoder
hand-turn test needs an operator at the shaft, and this session did not have one at the
point the sequence calls for it.

What replaced it is §4 step 4's own alternative — **calibrate twice and diff the tables
index by index** — which the file already states is the same evidence and does not need
history.  It is also the evidence that actually caught J1: the hand-turn test and the
run-to-run diff both fired there, and the diff is the one that quantified it (a
near-constant −2.15 rad displacement with the ripple shape preserved).

| pair | shift | sd | ratio |
|---|---|---|---|
| J6 run 1→2 | **+0.0004 rad** | 0.0072 | **0.055** |
| J6 run 2→3 | −0.0260 | 0.0202 | 1.29 |
| J6 run 3→4 *(across the repair)* | −0.0094 | 0.0095 | 0.99 |
| J5, best-bonded on the machine | +0.0003 | 0.0067 | 0.045 |
| J4, rigidly bonded | −0.0022 | 0.0133 | 0.17 |
| J1, loose magnet | −2.1514 | 0.147 | **15** |

Every pair is an order of magnitude inside the 0.15 rad limit — the largest is 0.0260 rad,
or **0.21° of mechanical movement**.  Quote the range rather than the best pair: 0.055 is
J6's *best* ratio and it is tempting to quote alone, but 1.29 is the honest worst, and it
is still 12x clear of J1's 15.

**This substitution is not free and should not become the default.**  The diff proves the
magnet does not *move between runs*; the hand-turn test proves the encoder *tracks the
rotor at all*.  J1 failed both, which is why they were conflated here — but a reference
that is rigidly attached and reading nothing would pass the diff.  Run the hand-turn test
on J6 when someone is next at the machine; it costs 30 s and closes the one gap.

#### The shipped table was healthy, and the fresh ones are healthier

| table | k=1 | k=2 | total RSS | at 1:1 |
|---|---|---|---|---|
| J6 **shipped** | 0.1032 | 0.0264 | 0.884° | 53.0′ |
| J6 run 2 | 0.0619 | 0.0363 | 0.602° | 36.1′ |
| J6 run 3 | 0.0670 | 0.0205 | 0.597° | 35.8′ |
| **J6 run 4 (live)** | **0.0611** | **0.0236** | **0.576°** | **34.6′** |

Saved as `cal/j6-caltable-preexisting.json` and `cal/j6-caltable-run{2,3}.json` /
`cal/j6-caltable-postrepair-run4.json`.

Third joint in a row with a shipped table describing a different geometry, and the third
*direction*: J4's shipped table was 52x better than its fresh runs, J5's was 4x worse,
J6's is 1.5x worse — i.e. unremarkable.  **A shipped table is evidence about a geometry,
not about this one**, and J6 is the case where it happened to be nearly right.  It still
should not be restored.

k=1 dominant throughout, at an amplitude sitting inside the healthy population (J3
0.039-0.041, J2 0.112-0.118).  §8's k-diagnosis reads that as mild eccentricity, and at
this amplitude it is not worth acting on.

#### The reduction is 1, so this is the joint where §8 reaches the output undivided

`motor.offset` corrects commutation, not reported position, so encoder nonlinearity passes
straight through and only the reduction divides it.  J6 has none:

| joint | total RSS | reduction | at the output |
|---|---|---|---|
| J1-J3 | 0.47-1.23° | 80 | 0.4-0.9′ |
| J4 | 0.324° | 5 | 3.9′ |
| J5 | 1.71° | 5 | 20.5′ |
| **J6** | **0.576°** | **1** | **34.6′** |

**J6 owns the third-cleanest table on the machine — behind only J4's 0.324° and J3's
0.45°, and ahead of J2 and J5 — and still delivers the worst
output-referred error of any joint** — 5.8x J1-J3's 6′ budget, and above J4's 30′.  That
is not a defect and there is no re-seat that fixes it; it is the floor for a direct-drive
axis read by a rotor-side magnetic encoder.  §8 predicted this ("check harmonics hardest
on J4, J5 and J6") and J6 is where the prediction bites hardest.

**Consequence: J6 needs its own accuracy budget, derived rather than inherited.**  The 6′
figure carried by J1-J3 is unreachable on this axis by a factor of ~6, and nothing in
`config.py` currently states a J6 budget at all.  Set one from 34.6′ before anything
downstream promises better.

#### Direction — correct, and one asymmetry resolved while another did not

Before the phase-lead repair:

```
+0.100 Nm -> net +0.565 rev, mean vel +5.788 rev/s, |q| 2.83 A
-0.100 Nm -> net -0.561 rev, mean vel -6.415 rev/s, |q| 2.53 A
```

After it:

```
+0.100 Nm -> net +0.526 rev, mean vel +5.929 rev/s, |q| 2.55 A
-0.100 Nm -> net -0.687 rev, mean vel -6.680 rev/s, |q| 2.50 A
direction OK: +torque -> +position, both directions broke away
```

Two asymmetries, and they behaved differently — which is what makes them separable:

| | before | after | verdict |
|---|---|---|---|
| **current** | 1.12x | **1.02x** | **was the bad connection** |
| speed | 1.11x | 1.13x | unchanged — the known gate artifact |

The current asymmetry was flagged mid-session as a possible J1-style commutation error,
on the reasoning that §4b's signature is torque-per-amp differing by direction.  **That
reading was wrong and is withdrawn**: it collapsed to 1.02x when a phase lead was
re-seated, so it was resistance in one leg, not commutation phase.

The **speed** asymmetry survived the repair at 1.13x and should not be chased.  J5 reads
1.14x and its section already explains why: a free rotor's terminal speed is set by
windage, cogging and bearing drag, none of which this probe controls.  It is a direction
*gate*, not a drag measurement.  J4's identical-looking 1.35x was withdrawn once
(Finding 18's settling timer).  **Finding 24's technique is the real test** — closed-loop
velocity at steady current across several speeds, fitted per direction — and on a
direct-drive joint it can be run without waiting for a transmission.

#### UNRESOLVED — the winding resistance rose 32% and the repair did not reverse it

| | run 1 | run 2 | run 3 | run 4 *(post-repair)* |
|---|---|---|---|---|
| board at measurement | 23 °C | hot | 26 °C | 31 °C |
| `motor.resistance_ohm` | 47.46 mΩ | 51.00 | 57.40 | **62.63** |
| step | — | +7.5% | +12.6% | +9.1% |
| `fit_metric` | 17.37 | 19.45 | 20.84 | 21.62 |
| `Kv` | 312.06 | 308.38 | 302.52 | 308.27 |

Two real faults were found and fixed during this session — **a loose motor phase lead**
(§1, Finding 31's fault, and the re-seat measurably improved the current asymmetry above)
and **a loose screw fouling the rotor**, which is what made an aborted calibration look
wrong in motion.  Neither turned the resistance trend around.

What is *not* the explanation:

- **Temperature, on the internal ordering.**  Run 3 was measured on a **cooler** board
  than run 2 and read **12.6% higher**.  Explaining run 4 thermally needs an 81 °C winding
  rise behind a board reading 31 °C, on a controller bolted to the motor.
- **Anything geometric.**  Across all four runs — spanning a phase-lead rework and a
  foreign object in the rotor — the offset table reproduces to ~4% (0.602 / 0.597 /
  0.576°) and every run-to-run shift is an order of magnitude inside the limit.  Magnet,
  air gap, sensor and mechanics are all reproducing.  **The only quantity on this motor
  that will not reproduce is the resistance of the winding path.**

The honest caveat, which is §9's own: the board thermometer is a lagging proxy on a
different component, `servo.enable_motor_temperature` is 0 and
`servo.motor_fault_temperature` is `nan`, so **no winding thermistor is fitted on any
joint here.**  A high board reading is evidence; a low one is not reassurance.  Which is
exactly why the next measurement must not come from the controller.

**Next measurement — a multimeter, off the controller.**  Disconnect the three phase
leads at the r4.11 and measure the three phase-to-phase pairs:

- all three equal → wiring is fine, and the fault is in the winding or the controller's
  sense path — a different repair, and worth knowing before more current goes through it
- two pairs high and equal, one normal → the leg common to the two high pairs is the bad
  one

~50 mΩ is at the floor of a handheld meter and probe lead resistance is comparable, so
short the probes first and subtract, keep probe pressure and placement identical across
all three, and **read the ratio between the three pairs, not the absolute values.**  A bad
leg stands out as a ratio even when every absolute figure is suspect.  Worth checking the
conductor as well as the connector: progressively breaking strands in a partly-severed
lead produce exactly this signature — a monotonic climb a re-seat does not reverse, each
run's vibration costing a few more.

#### Current state, in flash

```
rotor_to_output_ratio 1.0       servopos [nan, nan]
Kv 308.27   resistance 0.0626   fit_metric 21.62   poles 14   phase_invert 1
max_voltage 30                  max_velocity 50    max_current_A 100
pid_position kp 4  kd 0.05  ki 1.0 (NON-STOCK, inert while ilimit 0)
harmonic content 0.576 deg mech (k=1 0.0611, k=2 0.0236) = 34.6' at 1:1
```

`conf write` run 2026-08-16 with `servopos` NaN, as §9 requires — flash must not carry a
zeroed window, or the preflight's evidence becomes worthless.

**§4 steps 0-6 are run and steps 7-8 are no-ops on this joint** — there is no transmission
to attach and the ratio is already 1.0 and stays there.  **The axis is not accepted**: step
4's resistance check is unresolved, and step 2 was substituted rather than run.

This was persisted deliberately while the resistance question is open, because J6 is not
scheduled to carry load for some time.  **That decision is what makes the flagging matter**
— the controller now looks fully commissioned to anything that reads it, and only this
section and Finding 32 say otherwise.

#### Open on J6

- **Winding resistance, +32% and unexplained.**  The blocker.  Off-controller phase-pair
  measurement above.  Until it reproduces, **the resistance diagnostic that found J5's
  fault cannot be used on this motor at all** — there is no baseline scatter to compare
  against, only a trend.
- **The hand-turn test (§4 step 2) has never been run on this motor.**  30 s, needs hands.
- ~~**`config.py` and `homing.py` disagree about J6, the way they did about J4.**~~
  **CLOSED 2026-08-16, and not by a measurement — by the observation that there was
  nothing to measure.**  The operator established that **J6 rolls indefinitely**: there is
  no hard stop and no cable bound on this axis.

  | | `config.py` | `homing.py` | |
  |---|---|---|---|
  | `hard_stop_to_center` | 0.5 | **0.8** (`TODO: measure`) | neither — no stop exists |
  | `position_min/max` | **±3.0 rev** (±1080°) | **±0.875 rev** (±315°) | neither — not a travel limit |
  | homes? | `needs_homing: False` | a full `HOMING_PRESETS` entry | **`config.py` was right** |

  The 3.4x disagreement was never two estimates of one quantity; it was two descriptions
  of a stop that is not there, which is why neither could be reconciled with the other and
  why "resolve by measurement" was the wrong instruction.  `homing.py`'s J6 preset has been
  **deleted** — a seek would have run to the 15 s `homing_timeout` — and `config.py`'s
  ±3.0 rev is retained but re-labelled as what it actually is: a finite software bound on a
  continuous axis, not a travel limit.  J5's preset went with it, for the related reason
  that its stop is cables (Finding 34).

  **The generalisation worth keeping** is that J4's 0.16-vs-0.22 and this look identical
  from inside the codebase and are not the same defect.  J4's was two guesses at a real
  number, and a measurement settled it.  This was two guesses at a number that does not
  exist, and only a fact about the machine could settle it.  A disagreement between two
  files is evidence that at least one is wrong — it is not evidence that either is
  *about* something.
- **`servo.max_current_A` is still the stock 100 A.**  J6's 1.6 Nm design torque needs
  ~56 A at Kt 0.0284 with no reduction to help — 94% of the mj5208's peak, and ~160 W into
  the windings at that current.  J5 deferred this cap to when the load goes on; J6 is the
  joint where the number is genuinely tight rather than merely generous, and it should be
  set with the resistance question closed, not before.
- ~~**`servo.pid_position.ki = 1.0` is armed the moment somebody sets `ilimit`.**~~
  **CLOSED 2026-08-16 — `ki 4.0` / `ilimit 0.3`, measured and written to flash.**

  The deadband was real.  A commanded +90° move at stock gains stopped **11.5° short** and
  stayed there; residual 0.0319 rev × `kp` 4 = **0.128 Nm**, which is `BARE_PROBE_TORQUE`
  to within the reading (§5's "mj5208 cogging is not reliably escaped below 0.10 Nm").
  That is §4b's `sse = friction / kp` on the one joint where friction is pure cogging and
  there is no reduction to divide it.

  **One reading was not the measurement, though, and it read high.**  A proper sweep — four
  repeats per point, sign alternating — puts the ki=0 resting error at **218′ (3.64°) over
  a range of 81–365′**.  The 11.5° was a single sample at one landing point, and cogging
  residual depends on where in the electrical cycle the joint happens to stop.  Quote the
  distribution.

  | `ki` | `ki/kp` | resting | overshoot | rise |
  |---|---|---|---|---|
  | 0 | 0 | 218.22′ | 0.00% | 0.040 s |
  | **1** *(what was in flash)* | 0.25 | 109.37′ | 0.00% | 0.952 s |
  | **4 — chosen** | **1.00** | **9.38′** | **0.71%** | 0.307 s |
  | 8 | 2.00 | 25.68′ | 1.85% | 0.176 s |
  | 16 | 4.00 | 27.65′ | 4.95% | 0.095 s |

  **This is a true optimum, not a plateau, and that differs from J1.**  §4b records J1
  improving to 0.68′ at ki=30000 and then flattening — no penalty for more.  Here the
  resting error gets *worse* above `ki/kp` = 1, because the integrator overshoots the
  deadband and settles on its far side; the overshoot column climbs monotonically while the
  resting error turns around.  On a cogging-dominated joint the integrator can escape the
  detent it is in and fall into the next one.

  `ilimit` 0.3 Nm is 2.3x the measured 0.128 Nm cogging — the same ~2x margin J3 carries
  over its breakaway — and 19% of J6's 1.6 Nm design torque, so a wound-up integrator
  cannot do much even on a free shaft.

  **Confirmed at scale afterwards, because the sweep's ±0.1 rev steps are not the
  demo's moves.**  A 12 s hold converges to **+0.3° (18′) in about 4 s** and holds there
  with the integrator torque decaying from 0.084 to 0.036 Nm.  Shorter holds catch it
  mid-convergence — 3 s readings scattered 0.1–1.9° — which is worth knowing before
  concluding the gain is wrong: **the integrator ramps at `ki × error`, so it slows down as
  it succeeds.**  Against 3.64° at ki=0, the settled figure is a 12x improvement.
- **J6 has no stated accuracy budget**, and it cannot inherit J1-J3's 6′.  Derive one from
  the 34.6′ above.
- **The sweep has not been run, deliberately.**  Nothing is attached to the shaft, so the
  inertia is a fraction of what the roll axis carries in service and any gains measured now
  describe a bare rotor — J4's section makes the same call.  At N=1 the gains carry over
  unchanged (§3), so there is no rescale to get wrong; there is simply nothing yet to tune
  against.
