# VIPER physics simulation (MuJoCo)

A physics simulation of the 12-servo snake that runs **the robot's own
code**. `app.py`, `GaitEngine`, the web UI, deadman and E-STOP are used unchanged.
Only the servo bus is swapped: instead of a UART to twelve ST3215s, it drives
twelve simulated servos in a MuJoCo model with the same torque limit
(2.94 N·m), speed limit and joint limits.

**Default model = the chosen design:** round (cylindrical) segments,
**no wheels**, with the fixed gait code, per-gait presets tuned for this
body, and parking on STOP.

## Simulation-only modes (`sim_engine.py`, not yet on the robot)

| Mode | What it does | Sim result (round body, no wheels) |
|---|---|---|
| **Drive (RC)** | Hold ↑/↓ (W/S) to go and ←/→ (A/D) to steer, like an RC car. Left/right alone spins in place, and letting go stops. It picks the gait itself: sinus lift for driving, pivot for spinning, and it cross-fades between them. | 8/8 inputs correct (`drive_test.py`): 32 cm forward and 39 cm back per 10 s, arcs ±56°, spins about 360° in 10 s in place |
| **Head raise** | Raises the front of the body like a cobra, head level and looking around. Left/right turn the head. | Head at 13.6 cm (3.4 cm lying flat), drift 1 cm, 35% torque |
| **Curl** | Coils into a ring with the head up in the middle. Left/right pick the coil direction. | Head at 11 cm, drift 2 cm |
| **Dance** | Snake-charmer dance in place: head up, swaying to a beat, body rippling. | Head 11–14 cm, drift 2.5 cm, 45% torque |

### Knowing which way is up: IMU roll compensation (needs new hardware)

A round body can lie any way up, and it rolls a little while moving. The gait
math assumes "yaw" joints bend sideways and "pitch" joints bend up and down,
which is only true when the snake is upright. Rolled 90°, the head lift
bends sideways; rolled 180°, left/right and up/down swap. That is why the
new modes and Drive went wrong.

The fix is to measure the body's roll and re-aim every bend at the world:
each joint is given the part of the wanted sideways/vertical bend that lies
along its own axis (`SimGaitEngine._compensate`). Two details matter, and
both were found by testing:

- Use one whole-body roll, not each segment's own roll. Bending the neck
  tilts individual segments, and feeding that back made the loop unstable.
- Re-aim by 0.6 × the measured roll, not the full roll. Full compensation
  gives the body no preferred way up, so it slowly drifted over (up to 178°).
  The remaining 40% acts as a gentle self-righting force (max roll 20°).

`python orientation_test.py` starts the robot rolled 0/90/180/270° and drives
a continuous RC session:

| | Rolled starts (16 checks) | Continuous RC session (9 inputs) |
|---|---|---|
| No IMU (`--no-imu`) | 12/16 (upside down: head can't lift, steering mirrored) | 9/9 only while it stays upright |
| **IMU, roll compensation** | **16/16**, near-identical results at every roll | **9/9**, max roll 20° |

**Hardware for the real robot:** one IMU in the head, e.g. a BNO055 (gives
orientation directly) or an MPU-6050 (needs a filter), on the Pi's I2C. The
head IMU gives the head's roll. Every other segment's roll follows from
forward kinematics through the known joint angles, which is all
`_compensate` needs. In the sim, `link_rolls()` in `snake_model.py` stands
in for this.

How it works: a round body rolls freely, so raising the neck alone just tips
the snake onto its side. The pose modes therefore shape the rear body into an
anti-roll base: a C-curve on the floor plus a small up/down zigzag. Body roll
stays under 0.5°.

In the browser, select **Drive (RC)** and hold the keys, or press and hold
the on-screen pad. In the other modes the pad keeps its normal latching
behaviour.

**Deadman fix (sim page only):** the page's 200 ms status poll is what keeps
the deadman fed. When the 3D viewer covers the browser, Chrome/Edge throttle
that hidden tab's timers, the poll misses the 2 s deadman window, and the
gait stops after a few minutes. The sim page now also sends the keep-alive
from a Web Worker, whose timers aren't throttled that way. A locked phone or a
closed tab still stops the robot.

These live in `sim/sim_engine.py` (a subclass of the robot's `GaitEngine`)
and `sim/ui/sim.js` (injected into the page by `run_sim.py`). Nothing in
`hardware/`, `static/` or `templates/` was changed for them. To move them to
the robot later, merge `SimGaitEngine` into `hardware/gait_engine.py`, add the
`/api/drive` route to `app.py`, and add the contents of `sim.js` to `app.js`.

## Install (Windows, once)

    pip install -r sim/requirements-sim.txt

## The tools (run inside `sim/`)

| Command | What it does |
|---|---|
| `python run_sim.py` (or `LIVE_DEMO.bat`) | Live 3D viewer + the real VIPER web UI in your browser. Buttons, sliders, E-STOP, eye colour and the camera panel (it shows the simulated head camera) all work. |
| `python record.py` | 1080p60 demo reel of every gait to `results/` (`--4k`, `--gait sidewind`). |
| `python evaluate.py` | Does each command do what its button says? `--engine original` runs the code from before the fixes. |
| `python smoothness.py` | Backslip ("rolls back in between"), wobble, veer and creep after STOP. |
| `python benchmark.py` | Speed, servo torque and power per gait. |
| `python drive_test.py` | Checks every RC input in Drive mode. |
| `python orientation_test.py` | Starts rolled over (0/90/180/270°) and drives a continuous RC session. `--no-imu` to compare. |
| `python tune.py --shape cylinder --belly plain` | Re-finds the best per-gait presets for a body design. Re-run it after any hardware change and paste the result into `GAIT_PRESETS_BY_BODY`. |

Body options for any command: `--shape cylinder|box` and
`--belly plain|ring|wheels|bands`. Here `ring` means 8 passive wheels around
each round segment. The matching preset set is picked automatically.

**3D viewer controls:** left-drag rotates, right-drag pans, scroll zooms,
Ctrl + right-drag on a body pushes the robot, and Tab hides the side panels.

## Results (12 s per command, wood floor; each design with its own presets)

| Design | Commands correct | Mean backslip | Max creep after STOP | Sinus lift / rectilinear, 12 s |
|---|---|---|---|---|
| **Round, no wheels** (default) | **26/27** | **3.9%** | **6 mm** | 17 cm / 16 cm |
| Round + ring of 8 passive wheels | 26/27 | 12.3% (sinus lift 18%, pivot wobble 55%) | 12 mm | 44 cm / 63 cm |
| Box brackets, no wheels | 27/27 | 3.1% | 0.4 mm | 41 cm / 29 cm |

With the original gait code, every design scored 10–13/27.

The round body behaves the same whichever way up it lands, which the box
can't do. Without wheels it is the smoothest round option: almost no
slipping back, it holds still after STOP, and it has the cleanest and
fastest pivot (537° in 12 s). The wheel ring crawls forward 2.5–4× faster,
but it slips back in every stroke, wobbles while pivoting and veers about
40° when going "straight". The one remaining failure on both round designs
is rolling-helix steering in one direction. Steer with pivot, then helix.

Wheels-only and rubber-band variants were also tested and rejected. They
caused creep after STOP of up to 170 mm, veering, and stick-slip.

## What was changed in the robot code

1. `hardware/gait_engine.py`, gait math: reverse runs the gait backwards in
   time; the lateral wave travels head to tail; sinus-lift lift timing;
   sidewinding steer sign; stronger rolling-arc steering; new
   counter-sidewinding pivot. The original is in `reference/gait_engine_original.py`.
2. `GAIT_PRESETS_BY_BODY` + `config.BODY_DESIGN`: selecting a gait loads its
   tuned settings for your body design. Sliders still work after that.
3. **Park on STOP** (`GaitEngine._park`): the yaw shape is kept and the pitch
   joints go to ±6° alternately, so a round body can't rock, roll or topple.
   Without it, a stopped rectilinear arch toppled (~9 cm lurch) and a flat
   S-curve rocked sideways (~5 cm).
4. `static/js/app.js`: the sliders re-sync when a preset loads.
5. `check_directions.py` (robot): confirms each servo bends the way the
   math assumes. Run it first; one flipped axis drops the score to 10–16/27.

## Round-shell specification (what was simulated)

- One shell per segment: 68 mm outside diameter, 50 mm long, PLA, about 18 g.
  It clears the 50 × 44 mm bracket diagonal.
- **Chamfer both ends of each shell by at least 7 mm at 45°.** Without it,
  neighbouring shells hit each other beyond about 45° of bend, but the yaw
  limit is 55°. The sim does not model this collision.

## Matching it to the real robot

All physical estimates are in `BUILD` at the top of `snake_model.py`. Measure
your build, edit them there, and re-run `tune.py`. Joint order and angle
limits are read from the robot's `config.py`.

Not modelled: the tether cable, servo backlash, PLA flex, and shells
colliding with their direct neighbours.
