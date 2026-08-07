# CineWave — a 6-axis robotic camera arm

I built a robot arm to move a cinema camera with the precision of a $200,000
system, for about $2,500 in materials. This repo holds the SolidWorks CAD for
the mechanism and the Python that drives six joints over CAN-FD via
[moteus](https://github.com/mjbots/moteus) controllers, with a keyframe timeline
so I can record a camera move and play it back.

It's my Honors thesis at Syracuse — *CineWave: An Affordable 6DOF Robotic Arm
for Cinema Robotics* — and the full write-up with the derivations lives in
[`Honors Thesis Final Draft.pdf`](Honors%20Thesis%20Final%20Draft.pdf).

> **Heads up:** the software and CAD are mid-rework toward C++, so things may be
> *very* buggy. But hey, at least it won't be in Python anymore.

## Why this exists

Watch the opening of *Severance* season 2 — the camera sweeps around the
protagonist with a smoothness that reads as *wrong*, in the way the show wants.
That shot is a BOLT, from Mark Roberts Motion Control: six axes, 2 m/s at the
base, 20 kg payload, ±0.02 mm repeatability. It costs upwards of $200,000, needs
a dedicated motion-control operator on top of the normal camera department, and
shows up on productions budgeted at ten million and up. Even MRMC's entry-level
BOLT Mini starts around $70,000.

I hit this wall directly. Shooting as DP on a university capstone horror film, I
wanted the kind of controlled movement the genre lives on, and the equipment
shop had nothing that could do it. The accessible alternative is a gimbal — a
DJI Ronin stabilises three axes beautifully and then leaves you to walk the
camera through space yourself, inheriting every inconsistency of human motion. A
gimbal cannot reach, extend, or orbit.

The open-source arms don't close the gap either. Thor, Arctos, PAROL6, AR4 are
genuinely good projects, but they're built for education and light industrial
work: Thor is 625 mm tall and lifts 750 g. More to the point, they accept
backlash as a fair trade for cost, and a few degrees of slop is fine for
pick-and-place and fatal for a camera.

So the gap between a $200,000 cinema robot and a $300 desktop arm isn't an
engineering inevitability — it's a design choice, and it looks different if you
start from the shot instead of the spec sheet.

## Design requirements

Every number below is derived rather than picked, which is the part of this
project I'm most attached to.

**The budget is one pixel.** Backlash becomes visible when it moves the camera
more than one pixel at the subject distance. A Sony FX3 (35.9 mm sensor) with a
50 mm lens at 5 m gives a scene width that maps to roughly **1.9 mm per pixel**
at 1080p. That's the entire error budget.

**The same slop costs more at the base.** An angular error θ at a joint sitting
distance *L* from the camera displaces it by ≈ *L*·θ. So the tolerance tightens
the further a joint sits from the lens:

| Joint | Distance to camera | Derived limit | Spec adopted |
| --- | --- | --- | --- |
| J1 · Base | 1.0 m | < 6.5 arcmin | **< 6 arcmin** |
| J2 · Shoulder | 1.0 m | < 6.5 arcmin | **< 6 arcmin** |
| J3 · Elbow | 0.5 m | < 13 arcmin | **< 12 arcmin** |
| J4 · Wrist | ~0.20 m | < 30 arcmin | **< 30 arcmin** |
| J5 · Wrist | ~0.18 m | < 35 arcmin | **< 30 arcmin** |
| J6 · Roll | ~0.15 m | < 42 arcmin | **< 30 arcmin** |

That spread — 6 arcmin at the shoulder, 30 at the wrist — is the entire
justification for the hybrid drivetrain. Sub-10-arcmin effectively mandates
harmonic drives. 30 arcmin does not.

**Torque, from a 1.5 kg payload on a 1 m arm**, worst case fully extended, with
a 2.0× safety factor for dynamics and tolerances:

| Joint | Static | Design (2.0×) |
| --- | --- | --- |
| J1 · Base | ~15 Nm | ~30 Nm |
| J2 · Shoulder | ~30 Nm | ~60 Nm |
| J3 · Elbow | ~12 Nm | ~25 Nm |
| J4 / J5 · Wrist | ~2.2 Nm | ~4.5 Nm |
| J6 · Roll | ~0.8 Nm | ~1.6 Nm |

The 1.5 kg target is an FX3 with a compact cine lens — about 1.4–1.5 kg. Going
heavier is not a linear cost: inertia scales with *r*², heavier payloads demand
stiffer structures, stiffer structures add mass at every upstream joint, and
that feedback loop is how you end up with a BOLT that weighs hundreds of
kilograms and costs accordingly.

## The hybrid drivetrain

Three requirements, three different answers. Uniform design either
over-engineers the wrist or under-engineers the base.

- **J1–J3: harmonic drives.** Strain wave gears engage through a continuously
  deforming flexspline rather than discrete meshing teeth, so there's no
  tooth-to-tooth clearance and commercial units come in under 1 arcmin — huge
  margin against the 6 arcmin requirement. HD-25 II at J1/J2, HD-17 at J3, and
  they double as the primary structural bearing at each joint. An 80:1 reduction
  turns the motor's 1.7 Nm peak into ~136 Nm theoretical, comfortably over the
  60 Nm shoulder requirement. At ~$300 each, these three parts are ~$900 of the
  $2,500 budget, which is only defensible because these joints genuinely need it.
- **J4–J5: antagonistic cable capstans.** 1 mm Dyneema DM20 (UHMWPE) wrapped
  around 20 mm 3D-printed pulleys into a driven sector, 5:1 per stage. Opposing
  cable pairs stay in constant tension, so there's no dead band on reversal —
  backlash is eliminated by tension rather than by precision gearing, at ~$120
  instead of ~$300 per joint. DM20's very low elasticity is what keeps this from
  becoming a re-tensioning chore. The tradeoff: a drum geometrically limits
  joint travel, which is why the wrist ranges are what they are.
- **J6: direct drive.** At ~1.6 Nm the reducer stops earning its weight, so the
  motor drives an RU42 crossed roller bearing directly. That bearing is the end
  effector.

The neat trick is at J5: it uses the **J6 housing itself as the driven sector**,
deleting an intermediate stage, shortening the kinematic path, and producing the
quasi-spherical wrist that gives the arm its look. Structure doing two jobs is
the only reason any of this fits.

## Structure

PPA-CF on a Bambu X1C for everything with complex geometry — cable channels,
hollow shafts, interlocking pins — the features that would be brutal to CNC from
aluminium. Print orientation is chosen per part to put the strong X-Y fibre
direction (168 MPa) along the primary load path, because Z-direction interlayer
strength drops to ~57 MPa. The printer knows which way the forces go; it just
takes 24+ hours per part at 50%+ infill to act on it.

The prints are a load *path*, not the load-bearing element. Two pultruded carbon
fibre tubes run through each arm link and into both joint housings, carrying the
bending loads at ~134–138 GPa longitudinal modulus — roughly 3× the longitudinal
stiffness of 6061-T6. Four M6 bolts at each end stop long-term slippage.

The 256 mm build volume set the link length: J2→J3 and J3→J4 are 240 mm each,
which still reaches 1 m once the joint housings are counted. Pultruded carbon
fibre's largest US manufacturer is in Syracuse, which is a coincidence I chose to
enjoy.

## Hardware

| | |
| --- | --- |
| **Host** | Raspberry Pi 5 |
| **Controllers** | 6 × moteus r4.11, FOC at 30 kHz, 100 A peak phase current |
| **Motors** | mj5208 outrunners, 1.7 Nm peak |
| **Bus** | CAN-FD — 1 Mbps arbitration, 5 Mbps data, 64-byte payloads |
| **CAN HAT** | Waveshare 2-channel isolated, 2 × MCP2518FD on separate SPI buses |
| **Power** | MEAN WELL RSP-1500-24 (24 V, 62.5 A) → mjbots power dist. r4.5b → XT30 per axis |
| **Feedback** | On-rotor magnetic encoder per motor, at the full 30 kHz control rate |

The six axes are split across **two CAN channels** — J1–J3 on one, J4–J6 on the
other — so high-frequency wrist updates aren't fighting the proximal joints'
larger control frames for bandwidth.

24 V is a deliberate down-spec: the r4.11 handles 44 V, and the headroom is there
for a future payload or speed increase, but 24 V is the friendlier number to have
around students and prototypes.

> **The bit-timing tax.** The Linux kernel's default CAN bit-timing calculator
> produces bad segment parameters at 5 Mbps on 40 MHz-clock controllers. The
> MCP2518FD simply could not synchronise to frames from the moteus controllers,
> which presented as persistent bus-off errors and was miserable to diagnose.
> The fix is manual propagation / phase / SJW segments from the moteus reference
> docs. If you're building on this HAT, start there and save yourself the week.

Torque feedback comes back in the standard telemetry frame, which is what makes
hard-stop homing work: command slow constant velocity into the stop, watch for
velocity collapsing while torque saturates, confirm that stall signature over a
dwell time. No limit switches, no index sensors, less wiring, fewer things to
fail.

## Quickstart

**Prerequisites:** Python 3.11+, a CAN-FD interface, and moteus controllers you
have already calibrated. Calibrating a moteus is out of scope here and their
docs are better than anything I'd write.

```bash
pip install moteus evdev                          # arm control
pip install opencv-contrib-python mediapipe numpy # stream.py only

cd src
python3 main.py     # GUI + control loop + gamepad
python3 tests.py    # 10 checks, no hardware needed
```

`evdev` is Linux-only and optional — without it the GUI runs slider-only, which
is fine, just less fun. `tests.py` needs neither moteus nor evdev, so it runs on
the laptop you're actually editing code on.

> Run it from inside `src/`. The modules import each other as flat top-level
> modules, so `src/` has to be on `sys.path`. `python3 src/main.py` handles that
> for you; a package layout is on the list, somewhere below "make it not be
> Python."

## What the software does

| Stage | Capability |
|---|---|
| **Home** | Hard-stop seek under a torque limit, then an offset move to establish output zero. J3 has no hard stop, so it asks you to place it by hand and confirm. |
| **Drive** | Sliders for absolute position, or an Xbox Elite controller where stick deflection is velocity and position integrates over time. Switch modes mid-move; both displays stay live. |
| **Record** | Capture the current pose as a keyframe, from the GUI or the pad's Y button. |
| **Edit** | Drag keyframes along a timeline, retime them numerically, set per-keyframe easing from seven curves, nudge individual joint positions. |
| **Play** | Wall-clock playback with interpolation and easing, optionally looping. |
| **Save** | Timelines round-trip to JSON. |
| **Not fall over** | E-Stop, fault recovery, per-joint slew limiting, and a firmware watchdog. See [Safety behaviour](#safety-behaviour). |

**Joint space only.** The thesis describes the intended kinematics — an
anthropomorphic chain with a spherical wrist, which partitions cleanly into a
closed-form IK solution (subtract the wrist-to-camera offset, solve J1–J3
geometrically for the wrist centre, extract J4–J6 from the residual rotation
matrix) using a DH parameterisation, fast enough to evaluate at 50 Hz. **None of
that is in this repository.** What ships here commands joints individually. The
IK is the next real piece of work, and every "orbit a subject" claim depends on it.

## Repository layout

| Path | Contents |
| --- | --- |
| `assemblies/` | Top-level and sub-assemblies. `FullAssembly.SLDASM` is the entry point. |
| `parts/` | Custom parts by joint: `j1/`, `j2/`, `j3/`, `wrist/` (J4–J6), plus `base/`, `links/`, and `common/` for shared adapters. |
| `vendor/` | Off-the-shelf components — motors, bearings, Raspberry Pi, moteus boards, power distribution. `vendor/hardware/` holds fasteners and inserts. |
| `export/` | glTF/GLB exports, feeding the Blender → Unreal Engine 5.6 digital twin. |
| `src/` | The Python control software. |
| `docs/` | Generated figures and the script that builds them. |

## Software

### Modules

| Module | Role |
| --- | --- |
| `main.py` | Entry point. Starts the control and gamepad threads, then runs the GUI. |
| `config.py` | `JOINT_DEFS` plus control and gamepad tuning. **The file you actually edit.** |
| `models.py` | `SharedState` — the locked hub all three threads talk through — and the `JointState` / `GamepadState` snapshots. |
| `keyframes.py` | Easing curves, `Keyframe`, and the thread-safe `KeyframeStore`. |
| `control.py` | The asyncio moteus loop at 50 Hz: startup phases, then command and telemetry. |
| `motion.py` | Pure motion math (`clamp`, `slew_toward`). No hardware imports, which is the whole point — see below. |
| `gamepad.py` | evdev polling thread and the stick→joint mapping. |
| `gui.py` | Tkinter panel: sliders, live telemetry at 25 Hz, keyframe timeline. |
| `homing.py` | Hard-stop homing state machine. Also a standalone CLI. |
| `stream.py` | Standalone camera pipeline. Not part of the arm control stack. |
| `tests.py` | Self-check for the hardware-free logic. |

Imports form a strict DAG: `config → keyframes → models → motion/gamepad/gui →
control → main`, with `homing.py` beside `control.py`. Only `control.py` and
`homing.py` touch moteus, which is why the GUI and the tests run on a machine
with no CAN hardware anywhere near it.

`motion.py` exists because the slew limiter — the thing standing between a
slider jump and a torque spike — was originally buried in `control.py` behind
`import moteus`, and therefore untestable on any machine that could actually
run the tests. Safety-critical math should not require the robot to be plugged
in before you can check it.

### Shared vocabulary

The same words mean the same thing everywhere. Worth two minutes before you
edit anything:

| Name | Meaning |
| --- | --- |
| `motor_id` | moteus CAN ID. Never abbreviated; `mid` is not a thing here. |
| `jdef` | one entry from `JOINT_DEFS`. |
| `joint` | a `JointState` snapshot for one motor. |
| `position_min` / `position_max` | travel in motor rev, possibly asymmetric. |
| `*_rev` | a position in **motor** revolutions, before reduction (`target_rev`, `actual_rev`). |
| `motor_mode` | the moteus mode register. Never `mode`, which means `InputMode`. |
| `DEFAULT_*` | the fallback in `config.py` when a joint declares no override. |
| `controller` | a `moteus.Controller`. |
| `console` | a `moteus.Stream` diagnostic channel. Unrelated to `stream.py`, sorry. |
| `*_loop` / `start_*_thread` | a long-running loop and its thread launcher. |

Everything in the software is **motor-side**. Divide by the reduction (80:1 at
J1/J2, 5:1 per capstan stage) to get joint angles. Read `JOINT_DEFS` through
`config.position_range()` and `config.joint_def()` instead of indexing the dicts
yourself, so the defaults stay in one place.

### Threading

Tkinter owns the main thread, the asyncio moteus loop runs at 50 Hz on a control
thread, and evdev polling runs on a third. They share exactly one thing —
`SharedState` — and every accessor on it takes a lock. Three threads and one
mutable hub is a design that punishes cleverness, so the hub is deliberately
boring.

The division of labour is the same one the thesis argues for at the hardware
level: the host does trajectory, input, and (eventually) kinematics at 50 Hz,
while each moteus independently runs current regulation, position tracking, and
its own jerk-bounded trajectory limiter at 30 kHz. The arm stays stiff even when
the Pi is busy.

### Startup sequence

`control.py` walks four phases before it accepts input:

0. **J3 handshake.** J3 has no hard stop, so it rezeroes where it sits and holds
   there while the status bar asks you to position the elbow by hand and press
   **Confirm J3**. Wrist homing is skipped entirely if you never do — homing J4
   and J5 with the elbow somewhere unknown is how you discover new collision
   geometry.
1. **Homing.** Every joint with `needs_homing: True` seeks its hard stop under a
   torque limit; when torque crosses the stall threshold the position is
   captured and `hard_stop_to_center` establishes output zero. Already-live
   joints are held in place by a background task the whole time.
2. **Init.** Everything remaining rezeroes at its current position.
3. **Control loop.** Read the input mode, apply gamepad / slider / playback
   targets, command the motors, read telemetry back, repeat 50 times a second.

### Safety behaviour

This is the section I'd actually read.

- **E-Stop** (Esc, the GUI button, or **B** on the pad) sends `set_stop` to every
  motor and re-syncs each target to the motor's real position, so nothing
  lurches when you clear it. Mirrored across all three input paths deliberately —
  whichever device you're holding when something goes wrong is the one that works.
- **Fault recovery.** When moteus reports mode 1 the motor dumps torque and a
  gravity-loaded joint starts heading for the floor. Both the GUI target and the
  internal commanded target snap to the actual position, so the slider tracks
  reality instead of quietly developing an asymmetric range.
- **Slew limiting.** A slider can jump instantly; a shoulder carrying a camera
  cannot. Per-joint `slew_rate` clamps how fast the *commanded* target ramps, so
  the trajectory planner never gets handed a step it can't execute. Gamepad and
  playback are already rate-limited by construction.
- **Watchdog.** `servo.default_timeout_s` is set to 5 s during init, so if the
  process dies the firmware cuts power instead of cheerfully holding its last
  command forever.

## Behaviour figures

> **These are specified behaviour, not bench results.** Every figure is generated
> from the code and tuning values that ship in `src/`, so they show what the
> software *commands* — not what the mechanism does under load, which is a
> different and more humbling question. Regenerate after any tuning change:
>
> ```bash
> python3 docs/make_charts.py
> ```

**Slew-rate limiter.** The thing standing between an enthusiastic slider drag
and a torque spike. J2 takes 667 ms to absorb a 1 rev jump; J1 does it in 250.

![Slew-rate limiter step response](docs/chart-slew.svg)

**Configured joint envelope.** Travel in motor revolutions, plus each joint's
design torque and the rotor limit it reduces to. Note J3's one-sided range —
the arm is not symmetric, and assuming ±limit will eventually cost you a part.

![Configured joint envelope](docs/chart-travel.svg)

**Easing curves.** The seven shapes a keyframe transition can take. This is the
difference between a camera move that looks intentional and one that looks like
a robot arm moving.

![Easing curves](docs/chart-easing.svg)

**Gamepad stick response.** Deadzone removed, remainder rescaled, so full
deflection still reaches full velocity.

![Gamepad stick response](docs/chart-stick.svg)

**Control-cycle software budget.** The one genuinely measured figure.

![Control-cycle software budget](docs/chart-budget.svg)

Interpolation and limiting cost single-digit microseconds against a 20 ms
budget — about 0.02%. Python is not the bottleneck at 50 Hz, which is mildly
inconvenient for my stated plan to rewrite this in C++. The CAN round-trip is
excluded and is the term that actually matters; measuring it needs the bus.

### What is not charted, and why

Loop jitter, tracking error, torque draw, homing repeatability, thermals — all
of it needs a running arm, and there's no telemetry logging in the control loop
yet. Backlash has been measured on the bench with the controller's own encoder,
but that data isn't in this repo either. So none of it can be plotted honestly
today, and I'd rather ship four true charts than one impressive fictional one.

The cheap path to real numbers: have `control_loop` append `(timestamp,
target_rev, actual_rev, actual_torque, motor_mode)` per joint per cycle to a CSV
behind a flag, then plot commanded against actual from a recorded move.

## Configuration

### Joint parameters

Tuning lives in `JOINT_DEFS` at the top of `config.py`. Comment a joint out and
it vanishes from the control loop, the GUI, and the timeline together. Only
J1–J4 are live right now.

| Joint | Motor ID | Range (motor rev) | Design torque | Ratio | Rotor limit | Homed |
| --- | --- | --- | --- | --- | --- | --- |
| J1 · Base | 1 | −1.0 … 1.0 | 30 Nm | 80:1 | 0.375 Nm | no |
| J2 · Shoulder | 2 | ±1.5 | 60 Nm | 80:1 | 0.750 Nm | no |
| J3 · Elbow | 3 | 0 … 2.0 | 25 Nm | 80:1 † | 0.313 Nm | manual confirm |
| J4 · Yaw | 4 | ±1.3 | 4.5 Nm | 5:1 | 0.900 Nm | yes |
| J5 · Pitch | 5 | ±0.875 | 4.5 Nm | 5:1 | 0.900 Nm | commented out |
| J6 · Roll | 6 | ±3.0 | 1.6 Nm | 1:1 | 1.600 Nm | commented out |

† The HD-17's ratio isn't recorded in the thesis. 80:1 is assumed, which errs
low on the rotor limit — verify against the drive before trusting J3's torque.

**Declare the joint-side torque, not the rotor-side one.** moteus commands
torque at the rotor; the thesis derives it at the joint. `config.py` holds
`design_torque` and `gear_ratio`, and `motor_torque_limit()` does the division
and clamps to the mj5208's 1.7 Nm peak. Writing 60.0 directly would be 35× the
motor's capability — not a limit, just a number. `tests.py` asserts every joint
stays inside the peak, so that mistake can't come back quietly.

Note J6: direct drive means its 1.6 Nm requirement *is* the rotor requirement,
at 94% of peak. There is no torque headroom at that joint whatsoever.

`hard_stop_to_center` is per-machine and **required** whenever `needs_homing` is
true. Re-measure after any rebuild or capstan re-tension, because the cable
stretched even if you're confident it didn't:

```bash
python3 homing.py --id 4 --measure
```

> **Homing torque needs bench validation.** J4 seeks at 0.60 rotor Nm — 3.0 Nm
> at the joint through 5:1, under the 4.5 Nm design torque and above the 2.2 Nm
> static hold. The previous 1.5 drove 7.5 Nm into the hard stop, well past
> design. The risk now runs the other way: if friction stops the seek before
> the joint reaches its stop, raise it in steps and re-measure the offset.

### Gamepad mapping

Six joints, four stick axes. The triggers and bumpers pick up the slack. Stick
assignments live in one `JOINT_AXIS` table in `gamepad.py` and nothing else
reads the axis fields directly, so retune there and only there.

| Input | Joint |
| --- | --- |
| Left stick X / Y | J1 base / J2 shoulder |
| Right stick X / Y | J4 yaw / J3 elbow |
| Triggers (RT − LT) | J5 pitch |
| Bumpers (RB − LB) | J6 roll, at `GAMEPAD_BUMPER_VELOCITY_FRAC` of max |
| A / B / X / Y | mode · E-Stop · zero all · record keyframe |
| D-pad up / down | speed multiplier, 0.1× to 3.0× |

This supersedes the wrist-only mapping in the thesis (left stick = wrist
yaw/pitch, right stick X = roll), which predates the base joints coming online.
Speed moved from the bumpers to the D-pad because the bumpers now drive J6.

Deflection sets velocity and the loop integrates it into a position target, so
releasing a stick holds the current pose rather than snapping back — it behaves
like a rate-controlled gimbal, which is the mental model camera operators
already have.

## Homing as a library

`homing.py` is importable as well as runnable:

```python
from homing import home_joint, JointHomingConfig

controller = await home_joint(JointHomingConfig(
    motor_id=5,
    hard_stop_to_center=1.2,
    label="J5 Wrist Pitch",
))
```

```bash
python3 homing.py --id 5 --offset 1.2   # home one joint
python3 homing.py --all-wrist           # J4, J5, J6 in sequence
python3 homing.py --id 5 --measure      # measure the offset
```

Its `HOMING_PRESETS` are separate from `config.py`'s `JOINT_DEFS`: presets serve
the CLI, `JOINT_DEFS` serves the app. Two sources of truth is one more than
ideal, so keep them in step.

## Camera stream

`stream.py` is its own thing and shares nothing with the arm stack. It reads
length-prefixed JPEG frames from a C++ capture backend over stdout, segments
whatever you click on with MediaPipe's Interactive Segmenter, and tracks it
between segmentations with a KCF tracker so it isn't running a neural net on
every frame. It wants `magic_touch.tflite` next to itself and the backend binary
at `STREAM_APP_PATH`.

This is the front half of the plan: Sony's Remote Capture SDK on the Pi for a
live wireless feed plus ISO/aperture/focus control, then a perception layer that
turns pixel-space tracking into Cartesian target updates so the arm keeps a
subject framed while it moves. That last step needs the IK that doesn't exist
yet, which is exactly the kind of sentence that precedes a lot of debugging.

## Project status

The arm is fully assembled and mostly functional as of April 2026. The
electrical backbone is complete across all six axes — PSU terminated, power
distribution wired, CAN-FD soldered and split across two segments. What's left
is PID tuning and software, plus the Unreal Engine 5.6 digital twin (Interchange
GLB import, Sequencer previs, Live Link pose mirroring from the Pi) and the live
capstone demonstration.

## Known limitations

- **No measured performance data in this repo.** Backlash has been bench-tested
  with the motor encoder, but every number in this README is either a derived
  requirement, a configured value, or a software timing. Nothing has been
  validated against a moving arm under load.
- **No kinematics.** No IK, no forward kinematics, no Cartesian control. The
  thesis specifies the approach; the code commands joints individually.
- **No collision checking.** The software will happily drive J2 into J3 if you
  ask it to. There is no workspace envelope — only per-joint position limits.
  Watch the arm.
- **Encoders are on the rotor, before the reduction.** Any backlash or
  compliance in the harmonic drive or capstan sits between the sensor and the
  actual joint, so the controller confidently knows where the *motor* is. Output-
  side encoders on the bearing would close that loop and correct for cable
  stretch, gear compliance, and thermal drift. This is the single biggest
  accuracy limitation in the system.
- **J1/J2 housings are near their material limits.** PPA-CF handles the geometry
  but those two joints carry the full cantilevered load, and thermoplastic creeps
  under sustained stress in a way aluminium doesn't. Machined inserts at the
  high-preload interfaces are the planned fix.
- **The mj5208s are marginal at J1/J2.** They meet the current payload and speed
  targets with limited headroom, and their solid shafts force all cabling to
  route externally around each joint. Higher-torque motors with a central bore
  would fix the margin and the cable wrap at once.
- **`hard_stop_to_center` values are mostly unmeasured.** J4's 1.1 came from a
  previous build. J5 and J6 are commented out precisely because I haven't
  measured theirs.
- **J5 and J6 are not commissioned in this software.** Config written, commented
  out; their gamepad mapping has never driven a real motor.
- **The J3 handshake is a workaround, not a design.** Every session starts with a
  human positioning the elbow by eye. An absolute encoder deletes the phase.
- **The original monolith is gone.** `cinewave_wristcontrol.py` — the wrist-only
  single-file version everything was split out of — has been deleted. If the
  split ever turns out to have dropped something, it's recoverable from git
  history at `Code/cinewave_wristcontrol.py`.
- **Capstan travel is geometrically bounded.** The drum limits wrist rotation;
  that's the price of the cable drive.

## Working with the CAD

Assemblies store paths to their child parts. If SolidWorks starts asking for
missing references after you pull a restructured tree, point it at the repo root
once and it'll resolve the rest. Rename parts through SOLIDWORKS Explorer or
Pack and Go rather than the filesystem — renaming a `.SLDPRT` in Explorer is a
great way to spend an evening re-linking mates.

## Tech stack

Python 3.11+ · asyncio · Tkinter · moteus · evdev · MediaPipe · OpenCV ·
SolidWorks · Blender · Unreal Engine 5.6. Figures are SVG generated by stdlib
string formatting, because adding matplotlib to plot five charts felt like a lot.

---

*Rio Harper · B.S. Visual Communications, Syracuse University · Renée Crown
University Honors Program. Advisor: Milton Santiago. Reader: Zhenyu Gan.*
