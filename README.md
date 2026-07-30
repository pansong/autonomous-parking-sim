# Auto Parking Sim

An interactive 3D simulator for automated parking: a production-representative
**Hybrid A\* planner**, a numerical **trajectory optimizer**, a closed-loop
model-predictive-control (**MPC**) tracker, and a switchable **learned
vehicle-dynamics plant**. The plant is a physics-informed neural state-space
(NSS) model of the real test vehicle, trained on parking-lot field tests, with
identified models of its drive, brake, and steering actuators (from the
companion repository
[`PyNSSM-Parking`](https://github.com/pansong/PyNSSM-Parking)). Built with vanilla JavaScript,
[Vite](https://vitejs.dev), and [three.js](https://threejs.org), with no
backend; everything runs in the browser.

<p align="center">
  <img src="docs/demo-kinematic.gif" width="49%" alt="Perpendicular head-in park: ideal kinematics, closed-loop MPC on the clothoid sweep (light theme, 2x playback)" />
  <img src="docs/demo-learned.gif" width="49%" alt="Parallel park executed by the learned vehicle dynamics: real actuator lag, gear shifts, brake-hold (dark theme, 4x playback)" />
</p>

<p align="center"><sub>Left: a perpendicular head-in park on the ideal kinematic model (MPC tracking the clothoid sweep; light theme, 2× playback).
Right: a two-cusp parallel park executed by the <b>learned vehicle dynamics</b>, with PRND gear shifts, the actual steering trailing through the electric-power-steering (EPS) lag, and brake-hold stops (dark theme, 4× playback). Both themes ship; flip <i>Light mode</i> in Settings.</sub></p>

## Contents

- [Quickstart](#quickstart)
- [What you can do](#what-you-can-do)
- [Two vehicle models](#two-vehicle-models)
- [Architecture at a glance](#architecture-at-a-glance)
- [How it works](#how-it-works): coordinates · kinematics · planner · tracker · learned plant · collision
- [File structure](#file-structure)
- [UI reference](#ui-reference)
- [Tips](#tips)
- [Known limitations](#known-limitations)

## Quickstart

```bash
npm install
npm run dev          # dev server with hot reload → http://localhost:5173/
```

To produce and inspect a static build:

```bash
npm run build
npm run preview
```

Pick a scenario in the left rail, press **Start**, and watch the car plan and
park itself. Flip **Learned vehicle dynamics** in the Settings tab to swap
the ideal textbook car for the neural model of the real one, then watch the
same maneuver executed with real actuator lag, brake dynamics, and EV creep.

## What you can do

- **Pick a parking scenario**: Parallel, Perpendicular, or Angled (60°), each
  with head-in / back-in direction (where it applies).
- **Choose the vehicle model**: ideal kinematic bicycle, or the **learned
  dynamics** of the real test vehicle (see
  [Two vehicle models](#two-vehicle-models)).
- **Edit the world**: override the start pose, both parked cars, the detected
  target, and an optional amber caution barrier (position, angle, length);
  all are checked by the planner and the runtime collision monitor.
- **Pick a parking difficulty** (Normal / Tight / Very tight): one dial that
  sets the planner's cusp cap, clearance presets, and search budget. The
  trajectory optimizer can be toggled on or off.
- **Replan from the live vehicle pose** mid-drive after geometry edits.
- **Toggle path overlays**: planned (green) vs. driven (cyan), plus a faint
  reference line showing the raw HA\* output when the optimizer ran.
- **Scale playback speed** (0.5×–4×) without changing the trajectory.
- **Read the live cockpit**: a virtual instrument cluster (steering wheel,
  PRND gear, speed, accel/decel bars) showing the **actual** vehicle signals,
  plus APS metrics (direction changes, predicted vs. actual time, and a
  color-graded live minimum-clearance readout).
- **Watch the safety layer**: a predictive proximity monitor brakes the car at ~0.4 g
  if anything comes within braking distance, degrades the controller, and
  replans. It stays dormant on a correctly planned park.
- **Settings persist** across reloads; *Restore all defaults* starts fresh.

**Modelled vehicle:** EXEED Sterra ES (2024). Wheelbase 3.0 m, body
4.945 × 1.978 m, track 1.695 m, steering-wheel lock ±400° through a 12.1:1
rack → road-wheel limit ±33.06°, R_min ≈ 4.61 m. Vehicle specs are constants
from the OEM datasheet.

## Two vehicle models

The simulator can drive the maneuver with either of two plants. The
**planner always plans on the kinematic model**; only the *execution*
swaps. That split mirrors how a real automated-parking stack is built: plan
on a simple model, execute through the real vehicle, and let closed-loop
control absorb the difference.

| | **Ideal kinematics** (default) | **Learned vehicle dynamics** |
|---|---|---|
| What it is | Textbook Ackermann bicycle ODE; commands are executed exactly | Physics-informed neural state-space model of the real EXEED Sterra ES, trained on parking-lot field tests, plus identified actuator models: a state-aware drive NARX (nonlinear autoregressive with exogenous inputs), a brake model carrying a one-second command history (fine-tuned end-to-end on the assembled chain's velocity error), and a first-order steering lag |
| Control commands | `(v, δ)` consumed directly | Production command set (gear PRND, target torque, target deceleration, steering-wheel request) produced by a built-in command interface (gear state machine + PI speed control + brake-hold logic) |
| Execution behavior | Exact tracking, instant response | Real actuator lag, asymmetric throttle/brake response, EV creep torque at standstill, brake-hold and firm-stop behavior, steering EPS lag |
| Tracking | Feed-forward or MPC per the plan | Always closed-loop MPC (open-loop replay drifts on a real plant, as on a real car) |
| Typical accuracy | sub-cm goal landing | a few cm goal landing; tight tiers may brush the sensor floor under real dynamics |

The learned plant is a verified in-browser port: it reproduces the original
Python reference implementation step-for-step to float32 precision.
Full-maneuver chain replays agree to ~1e-6 in raw units, and yaw-rate parity
on deployed controller command streams and randomized input fuzzing stays
within 1.5×10⁻⁵ °/s, three orders of magnitude below the sensor
quantization; the comparison is reproducible via `verify_port_parity.py` in [`PyNSSM-Parking`](https://github.com/pansong/PyNSSM-Parking). Each actuator model reads its command history from a
per-maneuver ring buffer, exactly as the reference does (the *true-window*
runtime). The model weights ship in `src/plant/plant_v20.json` and are
lazy-loaded on first use, so the default kinematic experience pays no cost.

When the learned plant is active the difference is visible throughout: the
instrument cluster shows the **actual** steering angle trailing the command
through the EPS lag, *Time (actual)* runs above *Time (predicted)* by the
real accelerate/brake/shift dynamics, and the car eases into stops under
brake-hold instead of stopping instantly.

## Architecture at a glance

```
              ┌──────────────────────┐
   Scenario ─>│  scenarios.js        │  Parallel / Perpendicular / Angled
   (UI)       │  + per-scenario      │  + bodyToRearAxle, slot, barrier, arena
              │    overrides merge   │
              └──────────┬───────────┘
                         │ scenario
                         ▼
   Start /  ┌──────────────────────────────┐
   Replan ─>│  main.js                     │  state store · RAF loop · persistence
            │  thin wrapper - builds ctx,  │  · planning + generation guards
            │  injects DOM / UI state      │
            └──────────────┬───────────────┘
                           │ planPipeline(from, ctx)
                           ▼
  ┌────────────────────────────────────────────────────────────┐
  │  plan_pipeline.js - DOM-free Plan-and-Control core         │
  │                                                            │
  │   Stage 1   hybrid_astar.js  (+ reeds_shepp heuristic &    │
  │             analytic stitch; cc_path.js clothoid sweep     │
  │             for the perpendicular head-in cell)            │
  │                      │                                     │
  │   Stage 2   optimizer/trajopt.js  (LM + collision/sdf      │
  │             gradient; toggleable, replaces HA* output)     │
  │                      │                                     │
  │   Gate      drive-gate replays the tracker, then the       │
  │             candidate selector picks plan + controller     │
  └──────────────────────┬─────────────────────────────────────┘
                         │ accepted waypoints + controller tag
                         ▼
            ┌───────────────────────────────┐
            │  path_tracker.js · PathTracker│  every RAF tick; dt × sim-speed
            │  feed-forward + pluggable     │  command stream → pose
            │  MPC controller               │
            └───────┬──────────────┬────────┘
                    │ kinematic    │ learned dynamics (Settings toggle)
                    ▼              ▼
        ┌────────────────┐  ┌─────────────────────────────────────┐
        │ bicycle ODE    │  │ plant/ · two-level stack            │
        │ (exact)        │  │  command_interface.js  (v,δ) →      │
        └────────┬───────┘  │    {gear, torque, decel, steer-req} │
                 │          │  nss_plant.js  actuator models →    │
                 │          │    neural state-space step          │
                 │          │  adapter.js  fixed-dt substepping   │
                 │          │    → pose (x, z, θ) + actual v      │
                 │          └──────────────┬──────────────────────┘
                 ▼                         ▼
            ┌──────────────────────────────┐
            │  collision/obb.js · SAT      │  proximity monitor → E-stop
            │  + render: vehicle_mesh.js,  │  → degrade → replan
            │    world.js, trails.js       │
            └──────────────────────────────┘
```

## How it works

### Coordinate system

- World is a flat `XZ` ground plane with `+Y` up.
- The vehicle state is `(x, z, θ)` where `(x, z)` is the **rear-axle midpoint
  projected to the ground** and `θ` is the heading measured from `+X` toward
  `+Z`. The yellow ring drawn on the ground at the rear axle marks this
  origin.

### Kinematics

Pure bicycle model in `src/kinematics/ackermann.js`:

```
dx/dt = v · cos(θ)
dz/dt = v · sin(θ)
dθ/dt = (v / L) · tan(δ)
```

Sub-stepping ensures stability when speed is high or `dt` is large. Maximum
curvature is `tan(δ_max) / L`; this is what every planner uses as its turning
constraint.

### Planner

The planner is a two-stage pipeline: **Hybrid A\* lattice search** →
**numerical trajectory optimizer**. The first stage finds a topologically
valid Ackermann-feasible path; the second refines it into a smooth,
time-parameterized trajectory. The planner is identical under both vehicle
models.

#### Stage 1 — Hybrid A\* (`src/planning/hybrid_astar.js`)

Searches a discretized SE(2) lattice using the bicycle model itself as
motion primitives.

- **Two-stage hierarchical search.** A fast coarse pass on the production
  lattice (`0.2 m × 5°`) reaches most goals through the Reeds–Shepp analytic
  stitch; a bounded fine pass on the `tight` lattice (`0.05 m`, finer
  steering) seeds into tight slot interiors. The **Parking difficulty** tier
  picks the presets and search budget.
- **Reeds–Shepp heuristic + analytic-expansion shortcut.** Every six
  iterations the planner tries a closed-form RS curve straight to the goal;
  if collision-free, the search terminates with an optimal final approach.
- **Tiered clearance cost.** A soft clearance preference pushes the search
  off obstacles; a hard OBB check at the tier's floor (0.15–0.22 m per side)
  is the inviolable limit.
- **Best-g dedup at push** (fine lattices otherwise waste 80 % of iterations
  re-popping duplicates), plus reverse / cusp / steering-rate penalties and a
  hard cusp cap from the difficulty tier.

#### Stage 2 — Trajectory optimizer (`src/planning/optimizer/`)

Production stacks (Apollo CIAO\*, OBCA, CILQR) follow lattice search with a
single numerical optimization pass; this is that stage.

- **Levenberg–Marquardt** over a `6N` decision vector
  `[x_i, z_i, θ_i, v_i, δ_i, Δt_i]` with trapezoidal-collocation dynamics
  residuals, endpoint/cusp anchors at `v = 0`, smoothness costs
  (accel², jerk², steering-rate², curvature²), soft box bounds, and a smooth
  signed-distance obstacle gradient (`src/collision/sdf.js`).
- **Time-parameterized output**: `{x, z, θ, direction, v, δ, t}` waypoints
  the tracker plays back at the optimizer's prescribed speeds.
- The perpendicular head-in cell uses a dedicated **continuous-curvature
  (clothoid) sweep** (`cc_path.js`) so the steering ramps up gradually
  instead of stepping.

### Tracker

`src/planning/path_tracker.js` is the execution layer. It advances an internal
sim clock, binary-searches for the bracketing waypoint pair, and turns that
pair into the per-frame command `(v_cmd, δ_cmd)`. Physical actuator behaviors are
modelled so the maneuver looks like a real APS:

- **Trapezoidal throttle/brake** ramps into and out of every stop
  (asymmetric: throttle ≈ 0.6, brake ≈ 0.4 m/s²).
- **Rate-limited steering, never snapped** (road-wheel rate cap ≈ 41°/s at
  cusps, junctions, and the terminal straighten).
- **Stop-and-steer** at sharp planned steering steps, plus a ~2 s gear-shift
  dwell at every direction change.
- **Closed-loop MPC steering** (hand-rolled Gauss–Newton, short horizon)
  tracks the path geometry on rolling maneuvers, and is **always** the
  tracker under the learned plant.
- Under the learned plant the tracker additionally gains **physical stop
  semantics** (dwell and terminal gates wait for the *measured* standstill),
  a **stop-point governor** (`v ≤ √(2·a·d)` toward every stop, matching
  production stop-point control since the real brake chain has lag), and a
  **progress-paced reference clock** so the plan can never run away from the
  real car during ramps.

### Learned vehicle dynamics (`src/plant/`)

The learned plant is the neural state-space model identified in the companion
repository [`PyNSSM-Parking`](https://github.com/pansong/PyNSSM-Parking); its
exported weights (`src/plant/plant_v20.json`) are ported to JavaScript here. It
is a two-level stack that mirrors a production model-in-the-loop setup:

1. **`command_interface.js`** converts the tracker's `(v_cmd, δ_cmd)` into
   the production command set `{gear, target torque, target deceleration,
   steering-wheel request}`, via a PRND gear state machine (shifts only at
   standstill, direct R↔D as observed in the field data, P pins the vehicle,
   N forbids drive torque), PI speed control with planned-deceleration
   feedforward, and brake-hold logic that presses harder until the car truly
   stops (the learned model reproduces the real EV's creep torque, which
   plateaus against a soft pedal).
2. **`nss_plant.js`** steps the three actuator models: a drive NARX that
   consumes the predicted vehicle state and gear, a brake NARX carrying a
   one-second command history (fine-tuned end-to-end on the assembled
   chain's velocity error rather than on the pressure signal), and a
   first-order steering lag; each reads its history from a per-maneuver
   command ring buffer. Their outputs feed the neural state-space core: a
   6×128 MLP state network integrating `[v_x, ω_z-residual]` with a
   kinematic-bicycle physics prior on the yaw rate, and a 3×128 output
   network for accelerations. All inputs and outputs pass physical clamps
   (torque/pressure floors, ±400° steering lock, 550°/s slew).
3. **`adapter.js`** substeps the plant at its native 10 ms inside the
   variable render frame and writes pose + actual speed back to the vehicle.

The rendered wheels follow the same physics: true Ackermann steering split
(the inner front wheel visibly steers more) and per-wheel differential
rolling speeds derived from the rigid-body motion, under either plant.

### Collision detection & the safety monitor

`src/collision/obb.js` — 2D OBB-vs-OBB SAT, checked every integration
sub-step (no tunneling). On top of it, a **runtime proximity monitor**: the
HUD shows a live color-graded *Min clearance*; if the body ever comes within
predictive braking distance of an obstacle the car **brakes to a controlled
stop** (~0.4 g, the MEB/RAEB low-speed band), degrades the controller one
rung (closed-loop → feed-forward → stop-and-steer → minimal-risk hold), and
replans from the actual pose. The plan-time drive-gate already guarantees
≥ 0.20 m (the ultrasonic-sensor floor) on the *realized* drive under the
kinematic plant, so the monitor stays dormant on a correctly planned park;
it exists for disturbances, divergence, and the learned plant's tightest
cells.

## File structure

```
auto-parking-sim/
├── index.html               # UI shell: left setup rail + bottom command bar
├── vite.config.js
├── package.json
├── docs/                    # README demo GIFs (kinematic + learned plant)
├── tools/                   # closed-loop repro harness: node_sweep.mjs, node_drive.mjs,
│                            #   ab_table.py; dump_cmd_stream.mjs (parity streams)
└── src/
    ├── main.js              # entrypoint: state store + RAF loop + persistence
    ├── config.js            # vehicle + arena + sim + control constants
    ├── kinematics/
    │   ├── ackermann.js     # bicycle-model integration, wrapAngle, maxCurvature
    │   └── vehicle.js       # VehicleState + step()
    ├── environment/
    │   ├── scenarios.js     # Parallel / Perpendicular / Angled defs + overrides
    │   └── world.js         # ground + walls + parked cars + barrier meshes
    ├── planning/
    │   ├── plan_pipeline.js # DOM-free PnC core: plan → optimize → gate → select
    │   ├── hybrid_astar.js  # Stage 1: two-stage hierarchical lattice search
    │   ├── reeds_shepp.js   # internal RS curves: heuristic + analytic shortcut
    │   ├── cc_path.js       # continuous-curvature (clothoid) single sweep
    │   ├── path.js          # resample() utility (carries v/δ/t through)
    │   ├── path_tracker.js  # PathTracker: feed-forward + pluggable controller
    │   ├── optimizer/       # Stage 2 trajectory optimizer (LM + collocation + SDF)
    │   └── controllers/     # closed-loop steering: mpc.js (default), ff_fb, ff_stop
    ├── plant/               # learned vehicle dynamics
    │   ├── nss_plant.js     # neural state-space core + actuator models + clamps
    │   ├── command_interface.js  # (v,δ) → {gear, torque, decel, steer-request}
    │   ├── adapter.js       # fixed-dt substepping + pose integration
    │   └── plant_v20.json   # trained weights + normalization + limits (lazy-loaded)
    ├── rendering/
    │   ├── scene.js         # three.js scene + camera + lights
    │   ├── car_mesh.js      # procedural car body (streamlined side profile)
    │   ├── vehicle_mesh.js  # ego car + Ackermann wheel angles + per-wheel spin
    │   ├── trails.js        # planned + raw + driven line buffers
    │   └── tokens.js        # theme-aware 3D color tokens
    ├── collision/
    │   ├── obb.js           # OBB-vs-OBB SAT (binary collision)
    │   └── sdf.js           # smooth signed-distance for the optimizer gradient
    └── ui/
        ├── controls.js      # DOM bindings + tabs + persistence I/O
        ├── overlays.js      # loading + collision overlays + toast
        └── style.css        # Command Console layout + instrument cluster
```

## UI reference

The interface is a **left setup rail** (Scene / Settings tabs), a **bottom
command bar** (live readouts + transport controls), and a **virtual
instrument cluster** over the top-right of the viewport. Cost weights,
search resolutions, and vehicle specs are compiled-in constants, matching
how production APS stacks are configured.

**Scene tab — set up the world.**

| Control | Effect |
|---|---|
| Scenario | Loads a fresh layout (start, goal, target, two parked cars). |
| Park direction | Head-in or back-in (no effect on Parallel). |
| Start pose | Override the vehicle's starting `(X, Z, θ°)`. |
| Parked cars | Override either parked car's `(X, Z, θ°)`. |
| Detected target | Override the target center; the goal pose follows. |
| Barrier | Optional amber caution barrier: enabled, `(X, Z, θ°)`, length 5–35 m. A rigid obstacle for both the planner and the runtime monitor. |

**Settings tab — planner + execution + view.**

| Control | Effect |
|---|---|
| Parking difficulty | One dial (**Normal / Tight / Very tight**) that sets the planner's cusp cap, clearance presets, lattice, and search budget. Higher tiers shuttle more and park closer, never below the ~0.20 m ultrasonic floor on the planned drive. |
| Trajectory optimizer | **On by default.** Stage-2 smoothing → steer-while-moving rolls where feasible; off = raw HA\* stop-and-steer. The drive-gate guards the floor either way. |
| Learned vehicle dynamics | **Off** = ideal kinematic bicycle. **On** = the neural model of the real vehicle with actuator dynamics (see [Two vehicle models](#two-vehicle-models)). Flipping it resets the scenario, like changing the scene. |
| Sim speed | Playback rate (0.5×–4×). Scales render dt only; trajectories and metrics stay in sim-seconds. |
| Calculated / Actual path | Toggle the planned (green) and driven (cyan) overlays. |
| Light mode | Theme switch. |
| Restore all defaults | Reset every persisted control. |

**Bottom command bar.**

| Readout | Meaning |
|---|---|
| Min clearance | Live distance to the nearest obstacle, color-graded by the proximity monitor. |
| Time | Elapsed sim seconds + live delta vs. the predicted trajectory time. |
| Dir. changes | Planned cusp count vs. the difficulty cap. |
| Control | Which controller is actually driving (closed-loop MPC / feed-forward / degraded). |
| Start / Pause / Reset / Replan | Transport controls. |

**Instrument cluster** (top-right): live steering wheel, PRND gear,
accel/decel bars, speed, and steering readouts. Under the learned plant
these show the **actual** vehicle signals: the steering readout follows the
EPS through its lag, not the command.

## Tips

- **No path found.** The goal pose collides, or the geometry is too tight at
  the current tier. Raise the difficulty, move the target/cars, or disable
  the barrier if it blocks the swing.
- **Collision halt under the learned plant.** The tightest tiers can brush
  the sensor floor under real dynamics (see limitations); the watchdog stops
  the car. Use Normal difficulty for clean learned-dynamics demos, or widen
  the geometry.
- **Optimizer didn't fully converge.** Informational toast; the best iterate
  is used and the metrics still update.
- **Slow planning.** Tight tiers search a 0.05 m lattice; expect several
  seconds on hard layouts. The status bar shows a live iteration counter.

## Known limitations

- **The learned plant's execution envelope.** Goal accuracy under the neural
  plant is a few cm (vs sub-cm kinematic), and on the Tight / Very-tight
  tiers the executed path can dip below the 0.20 m sensor floor that the
  kinematic drive-gate guarantees: closed-loop tracking rounds stop-mode
  junction corners, while open-loop replay would inherit the model's
  arc-vs-bicycle differences instead. That trade is fundamental to executing
  a kinematic plan on real dynamics; production answers (junction-wise
  replanning, clearance-aware MPC) are out of scope.
- The internal Reeds–Shepp generator covers CSC + CCC + CCSC (32 of 48
  words); a missing word only weakens the heuristic slightly.
- The optimizer is a hand-rolled LM loop with soft constraints, not a
  production NLP solver (IPOPT/OSQP); trajectories are *almost* exactly
  bicycle-feasible. Within that caveat the architecture matches production
  practice (lattice + single optimization pass).
- Closed-loop control exists for steering (MPC) and, under the learned
  plant, speed (PI + governor). Pure Pursuit / Stanley are not built.
- Clearance is layered: per-tier hard floors on the *planned* path, plus a
  drive-time gate that re-simulates the actual drive and rejects anything
  within 0.20 m, under the kinematic plant. Under the learned plant the
  gate's guarantee applies to the plan; the runtime monitor covers the rest.
- **Defaults are tuned for realistic low-speed parking** (~0.9 / 0.65 m/s
  caps, ~2 s shift dwell), so *Time (actual)* exceeds *Time (predicted)* by
  roughly dwell × cusp-count, and a bit more under the learned plant.
- This sim reproduces the *behavioral characteristics* of a careful
  low-speed park; it is an independent implementation, not a replica of any
  production parking stack.

## Citing / Related

This simulator accompanies a manuscript currently **under review at *IEEE Transactions on Intelligent Vehicles***. A preprint is available as [arXiv:2607.03000](https://arxiv.org/abs/2607.03000); the journal citation and DOI will be added on acceptance. The learned vehicle-dynamics plant is identified in the companion repository [`PyNSSM-Parking`](https://github.com/pansong/PyNSSM-Parking). The interactive simulator reproduces the closed-loop execution directly via `npm run dev` (toggle the learned NSS plant); the paper's closed-loop tables regenerate headlessly over the released plant with the included harness (see [Reproducing the closed-loop tables](#reproducing-the-closed-loop-tables)).

```bibtex
@article{pan2026pynssm,
  title         = {Physics-Informed Neural State-Space Modeling of Battery-Electric
                   Vehicle Dynamics for Closed-Loop Automated Parking Simulation},
  author        = {Pan, Sirong and Tian, Guannan and Song, Pan},
  year          = {2026},
  eprint        = {2607.03000},
  archivePrefix = {arXiv},
  primaryClass  = {eess.SY}
}
```

## Reproducing the closed-loop tables

The paper's Table IV covers both the scenario grid and the held-out
robustness grid; both regenerate from the included node harness over the
released plant (`src/plant/plant_v20.json`) with no extra data:

```bash
mkdir -p tools/results
# Table IV upper block: 36-cell scenario grid (kinematic vs learned NSS plant)
node tools/node_sweep.mjs             > tools/results/sweep_baseline_local.csv
node tools/node_sweep.mjs --plant nss  > tools/results/sweep_nss.csv
python3 tools/ab_table.py                       # -> tools/results/sim_ab_{table.csv,summary.md}

# Table IV lower block: 252-cell held-out robustness grid
node tools/node_sweep.mjs --ext              > tools/results/sweep_ext_kin.csv
node tools/node_sweep.mjs --ext --plant nss  > tools/results/sweep_ext_nss.csv
python3 tools/ab_table.py --base tools/results/sweep_ext_kin.csv \
        --nss tools/results/sweep_ext_nss.csv --tag sim_ab_ext
```

`ab_table.py` is pure-stdlib Python; `node_sweep.mjs` / `node_drive.mjs` drive
the real planning pipeline. Numbers reproduce to the paper's stated precision;
platform variance can shift a borderline `perp_head` cell's solve count (the
31/31 co-solve held on the reference machine).

## License

The simulator (parking planner, tracker, and visualization) is licensed under the **MIT License**; see [LICENSE](./LICENSE). The planning code includes a JavaScript port of the Reeds-Shepp module from [AtsushiSakai/PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) (MIT); all third-party components are listed in [THIRD-PARTY-NOTICES.md](./THIRD-PARTY-NOTICES.md), and three.js and the build toolchain are separately MIT-licensed.

The learned vehicle-dynamics plant under [`src/plant/`](./src/plant/) is licensed **separately** under the **PolyForm Noncommercial License 1.0.0** (free for noncommercial and academic use, including reproducing the paper; commercial use and patent rights reserved); see [`src/plant/LICENSE`](./src/plant/LICENSE).
