# CineWave: A 6-axis robotic camera arm

I built a robot arm to move a cinema camera with the precision of a $200,000
system, for about $2,500 in materials. This repo holds the SolidWorks CAD for
the mechanism and the Python that drives six joints over CAN-FD via
[moteus](https://github.com/mjbots/moteus) controllers, with a keyframe timeline
so I can record a camera move and play it back.

It's my Honors thesis at Syracuse University: *CineWave: An Affordable 6DOF Robotic Arm
for Cinema Robotics* — and the full write-up with the derivations lives in
[`Honors Thesis Final Draft.pdf`](Honors%20Thesis%20Final%20Draft.pdf).

> **Heads up:** the software and CAD are mid-rework toward C++, so things may be
> *very* buggy. But hey, at least it won't be in Python anymore. It is a much needed overhaul after a lot of learning was done through this project. You ever look back at what you did 3 months ago and gasp at the ignorance? The gall? Lots of that happening here. But hey, that's the point of doing these type of projects.

## Why this exists

Watch the opening of *Severance* season 2 (a fantastic show) and the camera sweeps around the
protagonist with a smoothness that reads as *wrong*, in the way the show wants. Omnipresent, mechanical. That shot is a BOLT, from Mark Roberts Motion Control: six axes, 2 m/s at the
base, 20 kg payload, ±0.02 mm repeatability. It costs upwards of $200,000, needs
a dedicated motion-control operator on top of the normal camera department, and
shows up on productions budgeted at ten million and up. Even MRMC's entry-level
BOLT Mini starts around $70,000.

I hit this wall directly. Shooting as DP on a university capstone horror film, I
wanted the kind of controlled movement the genre lives on, and the equipment
shop had nothing that could do it within a reasonable student budet. 
The accessible alternative is a gimbal, like a DJI Ronin that
stabilizes three axes beautifully and then leaves you to walk the
camera through space yourself, inheriting every inconsistency of human motion. A
gimbal cannot reach, extend, or orbit in 3D space.

The open-source arms don't close the gap either. Thor, Arctos, PAROL6, AR4 are
genuinely good and impressive projects, but they're built for education and light industrial
work: Thor is 625 mm tall and lifts 750 g. More to the point, they accept
backlash as a fair trade for cost, and a few degrees of slop is fine for
pick-and-place and fatal for a camera.

So the gap between a $200,000 cinema robot and a $300 desktop arm is a design choice, 
**not inevitable.**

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

That spread  (6 arcmin at the shoulder, 30 at the wrist0)  is the entire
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

The 1.5 kg target is an FX3 with a compact cine lens ends up about 1.4–1.5 kg. Going
heavier is not a linear cost: inertia scales with *r*², heavier payloads demand
stiffer structures, stiffer structures add mass at every upstream joint, and
that feedback loop is how you end up with a BOLT that weighs hundreds of
kilograms and costs accordingly.

## The hybrid drivetrain

Three requirements, three different answers. Uniform design either
over-engineers the wrist or under-engineers the base.

- **J1–J3: harmonic drives.** Strain wave gears engage through a continuously
  deforming flexspline rather than discrete meshing teeth, so there's no
  tooth-to-tooth clearance and commercial units come in under 1 arcmin... which is a huge
  margin against the 6 arcmin requirement. HD-25 II at J1/J2, HD-17 at J3, and
  they double as the primary structural bearing at each joint. An 80:1 reduction
  turns the motor's 1.7 Nm peak into ~136 Nm theoretical, comfortably over the
  60 Nm shoulder requirement. At ~$300 each, these three parts are ~$900 of the
  $2,500 budget, which is only defensible because these joints genuinely need it.
- **J4–J5: antagonistic cable capstans.** 1 mm Dyneema DM20 (UHMWPE) wrapped
  around 20 mm 3D-printed pulleys into a driven sector, 5:1 per stage. Opposing
  cable pairs stay in constant tension, so there's no dead band on reversal. 
  backlash is eliminated by tension rather than by precision gearing, at ~$120
  instead of ~$300 per joint. DM20's very low elasticity is what keeps this from
  becoming a re-tensioning chore. The tradeoff: a drum geometrically limits
  joint travel, which is why the wrist ranges are what they are.
- **J6: direct drive.** At ~1.6 Nm a reducer only adds to the weight in the end effector, so the
  motor drives an RU42 crossed roller bearing directly. That bearing is the end
  effector.

The neat trick is at J5: it uses the **J6 housing itself as the driven sector**,
deleting an intermediate stage, shortening the kinematic path, and producing the
quasi-spherical wrist that gives the arm its look. Structure doing two jobs is
the only reason any of this fits.

## Structure

PPA-CF on a Bambu X1C for everything with complex geometry cable channels,
hollow shafts, interlocking pins, the features that would be brutal to CNC from
aluminium. Print orientation is chosen per part to put the strong X-Y fiber
direction (168 MPa) along the primary load path, because Z-direction interlayer
strength drops to ~57 MPa. 

The prints are a load *path*, not the load-bearing element. Two pultruded carbon
fibre tubes run through each arm link and into both joint housings, carrying the
bending loads at ~134–138 GPa longitudinal modulus. This is roughly 3× the longitudinal
stiffness of 6061-T6. Four M6 bolts at each end stop long-term slippage.

The 256 mm build volume set the link length: J2→J3 and J3→J4 are 240 mm each,
which still reaches 1 m once the joint housings are counted. Pultruded carbon
fibre's largest US manufacturer is in Syracuse, which is a coincidence I chose to
enjoy.

## Hardware

|                 |                                                                                 |
| --------------- | ------------------------------------------------------------------------------- |
| **Host**        | Raspberry Pi 5                                                                  |
| **Controllers** | 6 × moteus r4.11, FOC at 30 kHz, 100 A peak phase current                       |
| **Motors**      | mj5208 outrunners, 1.7 Nm peak                                                  |
| **Bus**         | CAN-FD — 1 Mbps arbitration, 5 Mbps data, 64-byte payloads                      |
| **CAN HAT**     | Waveshare 2-channel isolated, 2 × MCP2518FD on separate SPI buses               |
| **Power**       | MEAN WELL RSP-1500-24 (24 V, 62.5 A) → mjbots power dist. r4.5b → XT30 per axis |
| **Feedback**    | On-rotor magnetic encoder per motor, at the full 30 kHz control rate            |

The six axes are split across **two CAN channels**. Meaning J1–J3 on one, J4–J6 on the
other, so high-frequency wrist updates aren't fighting the proximal joints'
larger control frames for bandwidth.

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
## What the software does

| Stage | Capability |
|---|---|
| **Home** | Hard-stop seek under a torque limit, then an offset move to establish output zero. |
| **Zero the joints that can't home** | J1–J3 are harmonic drives with no hard stop, so their travel is measured once by jogging the joint to each end (`travel.py survey`), and their zero is re-established each power cycle by parking on a physical witness mark (`travel.py zero`). Startup refuses to command a surveyed joint that has not been zeroed since power-up, because its limits would be correct numbers measured from a pose the arm is no longer in. |
| **Drive** | Sliders for absolute position, or an Xbox Elite controller where stick deflection is velocity and position integrates over time. Switch modes mid-move; both displays stay live. Each slider marks the measured position alongside the commanded one, so slew limiting and stalls are visible as a gap. |
| **Record** | Capture the current pose as a keyframe, from the GUI or the pad's Y button. |
| **Edit** | Drag keyframes along a timeline that plots each joint's interpolated path, so easing is read off the curve shape. Retime numerically, set per-keyframe easing from seven curves, nudge individual joint positions. Scroll to pan, ctrl-scroll to zoom. |
| **Play** | Wall-clock playback with interpolation and easing, optionally looping. Reaching for a joint takes it back: a slider drag, Zero All, or the pad's X stops playback and hands the arm to the operator, because a looping move otherwise owns every joint until somebody finds the transport. |
| **Save** | Timelines round-trip to JSON. |
| **Not fall over** | E-Stop, fault recovery, per-joint slew limiting, and a firmware watchdog. See [Safety behaviour](#safety-behaviour). |

**Joint space only.** The thesis describes the intended kinematics, so an
anthropomorphic chain with a spherical wrist, which partitions cleanly into a
closed-form IK solution (subtract the wrist-to-camera offset, solve J1–J3
geometrically for the wrist centre, extract J4–J6 from the residual rotation
matrix) using a DH parameterisation, fast enough to evaluate at 50 Hz. **None of
that is in this repository.** What ships here commands joints individually. The
IK is the next real piece of work in a CineWave v2.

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
| `theme.py` | Design tokens for the panel — palette, type scale, spacing. No widgets. |
| `widgets.py` | Canvas-drawn button, slider, meter and axis bar the panel is built from. |
| `homing.py` | Hard-stop homing state machine, for the joints that have a stop. Also a standalone CLI. |
| `travel.py` | The other half: measures travel and places zero by hand, for J1–J3, which have no stop. Standalone CLI. |
| `calibration.py` | What `travel.py` writes and everything else reads — a joint's measured travel and the mark its zero is taken from. |
| `tune.py` | Per-joint commissioning: encoder, calibration table, direction and breakaway gates, gear ratio, PID sweep. Standalone CLI. On a joint with limited travel, cap every stage with `--max-excursion DEG` and rehearse with `--sim` first. |
| `stream.py` | Standalone camera pipeline. Not part of the arm control stack. |
| `sim.py` | Fake `moteus` module — simulated joints, so the whole stack runs with no CAN bus. |
| `demo.py` | The ten-second canned move `--sim` loads onto the timeline, so the panel demonstrates itself. `--demo` loads it on the real arm. |
| `tests.py` | Self-check for the hardware-free logic. |
| `tests_sim.py` | Integration self-check: the real control loop against `sim.py`. |

### Dry-running it

Before anything is allowed to move, the entire stack runs against a simulator:

```bash
python3 main.py --sim     # the real GUI, control loop and gamepad — nothing moves
python3 main.py --sim --no-demo        # ... starting from an empty timeline
python3 main.py --sim --joints config  # ... with only the joints the arm commands
python3 tests_sim.py      # the same thing headless, with assertions (~70 s)
python3 tests.py          # the hardware-free unit checks (instant)
```

`sim.py` installs itself as the `moteus` package before `control.py` imports it,
so not a line of the control stack knows the difference. It integrates position
and velocity under the commanded torque, velocity and accel limits, puts a
virtual hard stop where `hard_stop_to_center` says one is (so homing genuinely
seeks, stalls, confirms and centers), gives every joint an end of travel whether
it homes or not (so `travel.py`'s survey has something to walk up to), honours
`d rezero`, and lets the loaded joints sag when the motor stops — which is what
gives the E-Stop and fault re-sync something real to re-sync against. The GUI
wears a **SIMULATION** badge in sim mode, because a fabricated telemetry readout
that looks live is the one mistake worth engineering against.

The commissioning tools dry-run against it too, which is the cheap way to learn
the keys before standing next to a live arm:

```bash
python3 src/travel.py --sim --id 1 survey   # jog, mark the ends, place zero
```

`--sim` brings up the whole six-axis arm — which as of 2026-08-16 is also what
`JOINT_DEFS` commands, J4, J5 and J6 having been promoted out of
`STAGED_JOINT_DEFS`. That list is now empty and `config.enable_staged_joints()`
is a no-op, but both are kept: they are the mechanism for bringing an axis up in
the simulator before it is trusted on the arm, and `--joints config` still opts
back out to exactly the hardware set. What promoting a joint costs is written
up in the comment above `STAGED_JOINT_DEFS`; the short version is that J4 needed
its RAM commissioning flashed, J5 needed a decision about what it homes against
(nothing — its travel is bounded by cables, so `needs_homing` is False and the
homing keys are deleted outright), and J6 needed a travel number describing
something real (it rolls indefinitely, so neither candidate was a stop).

`--sim` also loads the ten-second move in `demo.py` onto the timeline and
plays it on Loop as soon as the arm reports Ready, so the panel demonstrates
itself instead of opening on an empty inset: twelve keyframes across all six
tracks, every easing curve so their shapes can be compared side by side, and
the playhead sweeping a move the simulated joints are actually tracking. The
move is derived from `JOINT_DEFS` at load time — comment a joint in or out and
the demo follows — and sized against each joint's travel, velocity limit and
accel limit, so nothing in it commands a pose or a speed the arm would refuse.
The startup handshake is not skipped: click **Confirm J3** first, same as always.

`python3 main.py --demo` loads the same move on the **real arm**. It is off by
default and opt-in by name, where it used to be unreachable outside `--sim`
altogether. Everything that bounds it in simulation bounds it on hardware — the
keyframes are the same function of `JOINT_DEFS` either way — but read
`docs/motor-commissioning.md` on J4 and J6 first: neither has ever had a
position loop closed on it under the load it now carries.

It does not model link kinematics, self-collision, CAN timing or thermal
limits. Passing means the software is sane, not that the arm is safe to move.

### Safety behaviour

This is the section I'd actually read, if I were you.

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

## Behavior figures

**Slew-rate limiter.** The thing standing between an enthusiastic slider drag
and a torque spike. Many a 3D parts have broken without this.

![Slew-rate limiter step response](docs/chart-slew.svg)

**Configured joint envelope.** Travel in motor revolutions, plus each joint's
design torque and the rotor limit it reduces to. Note J3's one-sided range:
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
budget, a mere 0.02%. Python is not the bottleneck at 50 Hz, which is mildly
inconvenient for my stated plan to rewrite this in C++. The CAN round-trip is
excluded and is the term that actually matters; measuring it needs the bus.

### What is not charted, and why

Loop jitter, tracking error, torque draw, homing repeatability, thermals, and all
of it needs a running arm, and there's no telemetry logging in the control loop
yet. I felt like I needed to rethink the design from alpha before spending a considerable amount of time in validation and testing phase.

`stream.py` is its own thing for my amusement and shares nothing with the arm stack. It reads
length-prefixed JPEG frames from a C++ capture backend. This is a custom python wrapper over the Sony wireless camera SDK over stdout.  It'll Segment whatever you click on with MediaPipe's Interactive Segmenter, and tracks it  between segmentations with a KCF tracker so it isn't running a neural net on every frame. 

This is the front half of the plan: Sony's Remote Capture SDK on the Pi for a
live wireless feed plus ISO/aperture/focus control, then a perception layer that
turns pixel-space tracking into Cartesian target updates so the arm keeps a
subject framed while it moves. 

## Project status

The arm is fully assembled and mostly functional as of April 2026. The
electrical backbone is complete across all six axes. PSU terminated, power
distribution wired, CAN-FD soldered and split across two segments. A major redo is coming after the next robotic project currently in development.

---

*Rio Harper · B.S. Visual Communications, Syracuse University · Renée Crown
University Honors Program. Advisor: Milton Santiago. Reader: Zhenyu Gan.*
