// PnC pipeline — the DOM-free Planning-and-Control core, extracted from main.js
// (2026-06-01) so it runs in Node (the fidelity-tuning harness) exactly as it
// runs in the browser. NOTHING here may import THREE / touch the DOM / read
// window or ui/overlays: all of that is injected via the `ctx` object that
// `planPipeline` takes. main.js keeps the rendering/UI glue and calls
// `planPipeline` with browser-backed hooks; the Node harness calls it with its
// own hooks. The two therefore drive byte-identical planning.
//
// Exports consumed by main.js: planPipeline, kinematifyPath, countDirectionChanges,
// difficultyPreset, TYPE_CLEAR, buildObstacleBoxes. Everything else is internal.

import { VEHICLE, SIM, STEER_ALIGN_TOL } from '../config.js';
import { planHybridAStar } from './hybrid_astar.js';
import { optimizeTrajectory } from './optimizer/trajopt.js';
import { PathTracker } from './path_tracker.js';
import { resample } from './path.js';
import { vehicleBox, vehicleHitsAny, outsideArena, makeBox } from '../collision/obb.js';
import { vehicleSceneSdf } from '../collision/sdf.js';
import { maxCurvature } from '../kinematics/ackermann.js';
import { fitPerpSweep } from './cc_path.js';

// Hybrid A* lattice / primitive presets. "Production" matches the resolution
// typical of real APS stacks (~0.2 m × 5° cells); "tight" is the fine slot-
// interior search.
export const HYBRID_QUALITY_PRESETS = {
  fast: {
    xyRes: 0.5,
    thBins: 24,        // 15° per bin
    primLen: 0.7,
    numSteerings: 5,
    subStep: 0.12,
    iterMult: 1.0,
  },
  balanced: {
    xyRes: 0.3,
    thBins: 36,        // 10°
    primLen: 0.5,
    numSteerings: 7,
    subStep: 0.10,
    iterMult: 1.6,
  },
  production: {
    xyRes: 0.2,
    thBins: 72,        // 5°
    primLen: 0.4,
    numSteerings: 7,
    subStep: 0.08,
    iterMult: 4.0,
  },
  // Auto-selected when maxCusps >= 4. Tuned for tight-slot parallel parking
  // (primLen=0.40 reaches the carx=5.78 floor).
  tight: {
    xyRes: 0.05,       // 5 cm cells
    thBins: 144,       // 2.5° per bin
    primLen: 0.40,     // 40 cm primitives
    numSteerings: 11,  // ±δ_max, ±0.8δ, ±0.6δ, ±0.4δ, ±0.2δ, 0
    subStep: 0.04,     // collision-check at <0.2× primitive
    iterMult: 30.0,    // proportional iter budget for fine search space
  },
};

// Count direction-change boundaries (cusps) in a planned path.
export function countDirectionChanges(path) {
  if (!path || path.length < 2) return 0;
  let count = 0;
  for (let i = 1; i < path.length; i++) {
    if (path[i].direction !== path[i - 1].direction) count++;
  }
  return count;
}

// Uniform driven safety floor (metres) — the ultrasonic-sensor minimum: a
// parking USS can't reliably measure closer than its ~0.15 m dead zone, so
// 0.15 + ~5 cm noise margin = 0.20 m is the closest the body may verifiably
// approach an obstacle. The drive-gate (`driveOutcome`) enforces it as a hard
// backstop on the INTEGRATED drive; no preset/override may breach it.
const DRIVEN_FLOOR = 0.2;

// Drive-reaches-goal tolerance — a candidate is accepted only if its FEASIBLE
// integrated drive ends within this of the path's goal waypoint.
// A few cm: tight enough that a stop-short is imperceptible, loose
// enough that every feasible drive passes.
const DRIVE_GOAL_TOL_XY = 0.025; // 2.5 cm
const DRIVE_GOAL_TOL_TH = (1.5 * Math.PI) / 180; // 1.5°

// Comfort cap on a ROLL's DRIVEN steering-wheel rate (deg/s). Rolling a lock-radius
// (R_min) tight path needs near-actuator-cap (500 dps) steering — too aggressive for the
// physical actuator + passenger comfort (~433 dps on perp head Tight / perp back Normal).
// A ROLL candidate (MPC or feed-forward) whose driven p95 exceeds this is rejected → it
// falls back to stop-and-steer. Applied to ALL roll candidates (not just the MPC) so a
// rejected MPC roll can't fall through to a WORSE feed-forward roll. 400 dps (80% of the
// 500 cap): keeps the Normal-tier rolls (~145-360 dps) on smooth steer-while-moving,
// reverts only the tight ~433-dps cells (perp head Tight, perp back Normal) to
// stop-and-steer.
const MPC_MAX_SWRATE_DPS = 400;

// Per-difficulty constraint presets — the single source the "Parking difficulty"
// dial maps to (keyed by the dial's cusp value {2,4,8}).
// The Easy / 0-cusp tier was removed (2026-06-01): back-in is inherently cusped,
// so a 0-cusp cap forced a degenerate forward loop. Normal is now the roomiest.
const DIFFICULTY_PRESETS = {
  2: { hardClear: 0.15, drivenFloor: DRIVEN_FLOOR, clearTarget: 0.3,  optClear: 0.45, searchBudgetMs: 30000 }, // Normal (= today's anchor, roomiest)
  4: { hardClear: 0.2,  drivenFloor: DRIVEN_FLOOR, clearTarget: 0.25, optClear: 0.30, searchBudgetMs: 60000 }, // Tight
  8: { hardClear: 0.22, drivenFloor: DRIVEN_FLOOR, clearTarget: 0.22, optClear: 0.25, searchBudgetMs: 120000 }, // Very tight
};
export const difficultyPreset = (tier) => DIFFICULTY_PRESETS[tier] ?? DIFFICULTY_PRESETS[2];

// Per-(scenario-type, tier) planner overrides. `clearTarget` feeds the HA*
// search soft-cost; `optClear` the optimizer's d_safe (decoupled); `hardClear`
// the search/validation box; `searchSteerDeg` the HA* SEARCH steering cap
// (gentler than the lock → the search seeds at a gentler, sub-lock radius). Default:
// fall through to DIFFICULTY_PRESETS. The gentle 27° seed (R≈5.9 m, a gentle
// single-sweep radius) is what makes a cell ROLL (steer-while-moving): the search
// produces a sub-lock path the tracker can drive without the over-lock δ-clamp
// drift; the optimizer + tracker keep the TRUE δ_max, and the 0.20 m drive-gate
// guarantees the floor regardless. Paired with the co-located-cusp tracker fix
// (path_tracker.js), it rolls the CUSPED cells too (parallel, angled back-in) —
// hence the 27° seed now covers parallel + angled, not just perpendicular. The
// gate (`_typeSteer` below) keeps perpendicular BACK-IN at full lock: the gentle
// seed makes its bounded search a no-path (the documented coverage limit). All
// `o_*`-overridable.
export const TYPE_CLEAR = {
  // Perpendicular: gentle seed HEAD-IN only (the gate excludes perp back-in —
  // coverage no-path under the gentle seed). `optSteerDeg` caps the OPTIMIZER's
  // curvature gentler than the true lock so the clean single-sweep apex sits at
  // a gentle ~28°/R 5.6 m instead of full-lock R 4.6 m (gated to the
  // 0-cusp head-in cell by GENTLE_RADIUS; the tracker keeps the true 33° lock).
  perpendicular: { 2: { searchSteerDeg: 27, optSteerDeg: 28 } },
  // angled Very-tight (K8): the 60° bay can't take the Very-tight preset's
  // 0.22 hardClear (no-path); use Tight's 0.20.
  angled:        { 2: { searchSteerDeg: 27, clearTarget: 0.30, optClear: 0.45 },
                   8: { hardClear: 0.20, clearTarget: 0.22, optClear: 0.30 } },
  parallel:      { 2: { searchSteerDeg: 27, clearTarget: 0.30, optClear: 0.45 } },
};

// (type → directions) that ROLL with the gentle sub-lock search seed
// (TYPE_CLEAR.searchSteerDeg). Everything else keeps the full-lock R_min search.
// Tuned empirically (Phase C): perp head + parallel head/back + angled back roll
// with the gentle seed (+ the co-located-cusp tracker fix); perp back-in is a
// coverage no-path under it, and angled head-in already rolls at full lock and
// REGRESSES to stop under the gentle seed — both keep full lock.
const GENTLE_SEED = {
  perpendicular: ['head_in'],
  parallel: ['head_in', 'back_in'],
  angled: ['back_in'],
};

// (type → directions) that get the gentle OPTIMIZER curvature cap
// (TYPE_CLEAR.optSteerDeg) — the 0-cusp single-sweep cells, parked
// at a gentle radius (R≈5.7 m) rather than full lock. Cusped cells
// (parallel, angled back) are deliberately NOT here: they're inherently tight
// (tight multi-cusp parks use near-full lock), so the optimizer keeps the
// true lock for them. Extended to angled head in Phase 2.
const GENTLE_RADIUS = {
  perpendicular: ['head_in'],
};

// Continuous-curvature clothoid single-sweep (item 54) — for the perp head-in roll.
// CC_KAPPA_APEX = the gentle apex curvature (1/R_apex, the v0.5.0 gentle radius
// R≈5.6 m). CC_SIGMA = the clothoid sharpness dκ/ds that sets the steering rate
// (κ = σ·s → BOUNDED gradual driven steering ~222 dps, vs the ~500 actuator burst the
// constant-radius arc forces). CC_DS dense (< the ~1.3 cm/frame tracker travel) so the
// per-segment-constant δ advances each frame instead of staircasing at the rate cap.
const CC_KAPPA_APEX = 1 / 5.6;
const CC_SIGMA = 0.10;
const CC_DS = 0.01;

// Longitudinal accel/decel caps for the velocity profile (m/s²): throttle
// ≈ 0.68, brake ≈ 0.40 (asymmetric — a real APS eases gently into each stop).
// These shape only the ramps; peak speed is the per-direction cap ×
// CRUISE_FACTOR (below).
const PARK_ACCEL = 0.6; // throttle (leaving a stop)
const PARK_DECEL = 0.4; // brake (approaching a stop)

// Cruise-speed factor: scales the per-direction speed cap to a realistic peak
// |v|. A typical single-sweep park peaks at ~0.80 m/s; CRUISE_FACTOR ×
// maxSpeedFwd (0.9) = 0.77 m/s matches it (within 3 %). Was 0.7 (→ 0.63 m/s,
// too low) until tuning closed the gap; applies to both directions. The accel
// ramps were left at their tuned values on purpose — stretching the roll
// duration to co-match ~18 s on a trapezoid profile would slow every stop cell
// ~+13 s (a bad global trade for an unmeasured signature).
const CRUISE_FACTOR = 0.86;

// Road-wheel steering-rate cap (rad/s) — the SW-rate limit ÷ steering ratio,
// matching path_tracker.js. In 'roll' mode `kinematifyPath` caps v by
// rateCap/(dδ/ds) so the steer-while-moving tracker can always track the
// planned δ without lag.
const MAX_DELTA_RATE = ((VEHICLE.maxSwRateDegS * Math.PI) / 180) / VEHICLE.steeringRatio;

// Optimizer cost weights — the fixed "balanced" profile. `w_obs` is safety-
// critical and `w_reg` keeps the LM near the HA* seed.
const W_OBS_FIXED = 9.0;
const W_REG_FIXED = 0.3;
const BALANCED_WEIGHTS = {
  w_smooth: 2.0, w_a: 1.0, w_j: 0.4, w_sr: 1.0, w_kappa: 0.6, w_T: 0.3,
};

// Make the planner's path drive the kinematic integrator with physically
// realistic commands — derives `(v, δ, t)` from the (x, z, θ) geometry via
// ARC-CONSISTENT Ackermann inverse kinematics. Geometry is
// untouched; only `(v, δ, t)` are written. δ is clamped to the physical lock.
export function kinematifyPath(dense, mode = 'stop', kopts = {}) {
  if (!dense || dense.length < 3) return;
  const N = dense.length;
  const L = VEHICLE.wheelbaseDefault;
  const deltaMax = (VEHICLE.maxSteerDegDefault * Math.PI) / 180;
  // Tunable knobs (the fidelity tuner injects these; default to the calibrated
  // values so the untuned browser path is byte-identical). `cruiseFactor`
  // scales the per-direction speed cap (sets peak |v|); parkAccel/parkDecel are
  // the asymmetric ramp bounds.
  const cruiseFactor = Number.isFinite(kopts.cruiseFactor) ? kopts.cruiseFactor : CRUISE_FACTOR;
  const parkAccel = Number.isFinite(kopts.parkAccel) ? kopts.parkAccel : PARK_ACCEL;
  const parkDecel = Number.isFinite(kopts.parkDecel) ? kopts.parkDecel : PARK_DECEL;
  const vFwd = VEHICLE.maxSpeedFwd * cruiseFactor;
  const vRev = VEHICLE.maxSpeedRev * cruiseFactor;

  // PASS 1 — per-segment geometry: chord `ds`, true arc length `arc`, signed
  // `dir`, and the clamped steering angle `δ`. ARC-CONSISTENT (item 38): the
  // integrator drives the ARC (length ds·(dth/2)/sin(dth/2)), so `v`/`t` use
  // the arc length and `δ` the chord-consistent curvature κ = 2·sin(dth/2)/ds.
  const segDs = new Array(N - 1);   // straight-line chord (zero-length test)
  const segArc = new Array(N - 1);  // true arc length the integrator travels
  const segDir = new Array(N - 1);
  for (let i = 0; i < N - 1; i++) {
    const a = dense[i];
    const b = dense[i + 1];
    const ds = Math.hypot(b.x - a.x, b.z - a.z);
    segDs[i] = ds;
    if (ds < 1e-9) { segDir[i] = 0; segArc[i] = 0; a.v = 0; continue; }
    let dth = b.theta - a.theta;
    while (dth > Math.PI) dth -= 2 * Math.PI;
    while (dth < -Math.PI) dth += 2 * Math.PI;
    // Cusp segment (direction flip with real displacement) belongs to the
    // OUTGOING primitive — drive it in b's direction (item 42).
    const dir = (a.direction !== b.direction ? b.direction : a.direction) >= 0 ? 1 : -1;
    segDir[i] = dir;
    const half = 0.5 * dth;
    const sinHalf = Math.sin(half);
    segArc[i] = Math.abs(half) > 1e-6 ? (ds * Math.abs(half)) / Math.abs(sinHalf) : ds;
    let d_seg = Math.atan((dir * L * 2 * sinHalf) / ds);
    if (d_seg > deltaMax) d_seg = deltaMax;
    if (d_seg < -deltaMax) d_seg = -deltaMax;
    a.delta = d_seg;
  }

  // PASS 2 — trapezoidal velocity profile per MOTION-PHASE (ends at a cusp OR a
  // δ-step ≥ STEER_ALIGN_TOL in 'stop' mode; only at a cusp in 'roll' mode). The
  // per-segment distance is the true arc length `segArc`, so v·Δt = the arc
  // the integrator travels. Geometry untouched; only `v` and cumulative `t`.
  let t = 0;
  dense[0].t = 0;
  let runStart = 0;
  while (runStart < N - 1) {
    if (segDir[runStart] === 0) { // zero-length seg: carry time, no motion
      dense[runStart + 1].t = t;
      runStart++;
      continue;
    }
    const dir = segDir[runStart];
    let runEnd = runStart;
    let S = 0;
    while (
      runEnd < N - 1 &&
      segDir[runEnd] === dir &&
      (mode === 'roll' || runEnd === runStart ||
        Math.abs((dense[runEnd].delta ?? 0) - (dense[runEnd - 1].delta ?? 0)) <= STEER_ALIGN_TOL)
    ) {
      S += segArc[runEnd];
      runEnd++;
    }
    const vCruise = dir > 0 ? vFwd : vRev;
    let s = 0;
    for (let k = runStart; k < runEnd; k++) {
      const sMid = s + segArc[k] * 0.5;
      // Asymmetric trapezoid: bounded by cruise, THROTTLE-from-start
      // (PARK_ACCEL over sMid), and BRAKE-to-end (PARK_DECEL over S−sMid).
      let vMag = Math.max(
        0.05,
        Math.min(vCruise, Math.sqrt(2 * parkAccel * sMid), Math.sqrt(2 * parkDecel * (S - sMid))),
      );
      // 'roll' mode: cap v by the curvature-rate the wheels can track —
      // v ≤ rateCap / (dδ/ds) — so the steer-while-moving tracker never lags.
      if (mode === 'roll' && k > runStart) {
        const dDelta = Math.abs((dense[k].delta ?? 0) - (dense[k - 1].delta ?? 0));
        const dsK = segArc[k];
        if (dDelta > 1e-4 && dsK > 1e-6) {
          const vCurv = MAX_DELTA_RATE / (dDelta / dsK);
          if (vCurv < vMag) vMag = Math.max(0.05, vCurv);
        }
      }
      dense[k].v = dir * vMag;
      t += segArc[k] / vMag;
      dense[k + 1].t = t;
      s += segArc[k];
    }
    runStart = runEnd;
  }
  dense[N - 1].v = 0;
  // Wheels straight when parked (the terminal is the END of the maneuver, not a
  // cusp — item 5). The loop only assigns δ to each segment's LEFT waypoint, so
  // anchor the terminal δ to 0 explicitly.
  dense[N - 1].delta = 0;
}

// Drive-time safety gate. Runs the GENUINE tracker on a
// vehicle COPY and reports { clear, term* }: `clear` = the marginM-inflated ego
// box stayed clear at every integrated pose; `term*` = the FEASIBLE terminal
// pose the drive reached (the tracker no longer mutates the terminal pose, so
// the candidate selector checks it reaches the goal). `sparse` must already be
// kinematified (carry v / delta / t / direction).
export function driveOutcome(sparse, obstacles, arena, marginM, mode = 'stop', controller = null) {
  if (!sparse || sparse.length < 2) {
    return { clear: true, reason: 'clear', termX: 0, termZ: 0, termTheta: 0 };
  }
  const vv = { x: sparse[0].x, z: sparse[0].z, theta: sparse[0].theta, v: 0, delta: 0 };
  const tk = new PathTracker(sparse, vv, {
    speedFwd: VEHICLE.maxSpeedFwd * 0.8,
    speedRev: VEHICLE.maxSpeedRev * 0.85,
    goalTolXY: VEHICLE.goalToleranceXY,
    goalTolYaw: VEHICLE.goalToleranceYaw,
    mode,
    controller,
  });
  tk.dt = SIM.dtFixed;
  const poseClear = () => {
    const vb = vehicleBox(
      vv.x, vv.z, vv.theta, VEHICLE.length, VEHICLE.width,
      VEHICLE.frontOverhang, VEHICLE.rearOverhang, marginM,
    );
    return !vehicleHitsAny(vb, obstacles) && !outsideArena(vb, arena);
  };
  // Classify a failing pose for an honest toast: a BARE-box (zero-margin) overlap
  // is a real COLLISION; clearing the bare box but not the marginM-inflated box is
  // a sensor-FLOOR violation — no contact, the body just passes within marginM of
  // an obstacle (the planner still refuses it; the floor is inviolable, item 41).
  const failReason = () => {
    const bare = vehicleBox(
      vv.x, vv.z, vv.theta, VEHICLE.length, VEHICLE.width,
      VEHICLE.frontOverhang, VEHICLE.rearOverhang, 0,
    );
    return (vehicleHitsAny(bare, obstacles) || outsideArena(bare, arena)) ? 'collision' : 'floor';
  };
  if (!poseClear()) return { clear: false, reason: failReason(), termX: vv.x, termZ: vv.z, termTheta: vv.theta };
  // Track the driven steering-wheel rate (deg/s, while moving) — the candidate selector's
  // comfort cap rejects an MPC roll that would whip the wheel near the actuator limit (a
  // lock-radius tight path) so it falls back to stop-and-steer.
  const swr = [];
  let prevDelta = vv.delta;
  for (let i = 0; i < 200000; i++) {
    const cmd = tk.step();
    if (Math.abs(vv.v) > 0.2) swr.push((VEHICLE.steeringRatio * Math.abs(vv.delta - prevDelta) / tk.dt * 180) / Math.PI);
    prevDelta = vv.delta;
    if (!poseClear()) return { clear: false, reason: failReason(), termX: vv.x, termZ: vv.z, termTheta: vv.theta };
    if (cmd.done) break;
  }
  swr.sort((a, b) => a - b);
  const swRateP95 = swr.length ? swr[Math.floor(0.95 * swr.length)] : 0;
  return { clear: true, reason: 'clear', termX: vv.x, termZ: vv.z, termTheta: vv.theta, swRateP95 };
}

// Obstacle OBBs for a scenario (parked cars + enabled barrier). `scenario` is a
// parameter (it was a module-level read in main.js) so this runs from both the
// app and the Node harness. Also used by main.js's RAF collision check.
export function buildObstacleBoxes(scenario) {
  const boxes = scenario.obstacles.map((o) => makeBox(o.cx, o.cz, o.halfX, o.halfZ, o.theta));
  const b = scenario.barrier;
  if (b && b.enabled) {
    boxes.push(makeBox(b.cx, b.cz, b.halfLen, b.halfWid, b.theta));
  }
  return boxes;
}

// Walk a dense path (one waypoint per ~6 cm) and return true if the `pad`-
// inflated vehicle box collides with any obstacle or leaves the arena. The
// hard gate behind the optimizer's soft obstacle term.
function pathHitsAnything(densePath, obstacles, arena, pad) {
  for (let i = 0; i < densePath.length; i++) {
    const wp = densePath[i];
    const vBox = vehicleBox(
      wp.x,
      wp.z,
      wp.theta,
      VEHICLE.length,
      VEHICLE.width,
      VEHICLE.frontOverhang,
      VEHICLE.rearOverhang,
      pad,
    );
    if (vehicleHitsAny(vBox, obstacles)) return true;
    if (outsideArena(vBox, arena)) return true;
  }
  return false;
}

// Walk the optimiser's sparse waypoints; return { count, maxDeg } if any segment
// requires steering beyond the physical lock (the soft-LM over-lock leak),
// else null.
function pathInfeasibleKappa(waypoints) {
  if (!waypoints || waypoints.length < 2) return null;
  const L = VEHICLE.wheelbaseDefault;
  const deltaMax = (VEHICLE.maxSteerDegDefault * Math.PI) / 180;
  let count = 0;
  let maxAbs = 0;
  for (let i = 0; i < waypoints.length - 1; i++) {
    const a = waypoints[i];
    const b = waypoints[i + 1];
    if (a.direction !== b.direction) continue; // cusp pair; co-located
    const dx = b.x - a.x;
    const dz = b.z - a.z;
    const ds = Math.hypot(dx, dz);
    if (ds < 1e-6) continue;
    let dth = b.theta - a.theta;
    while (dth > Math.PI) dth -= 2 * Math.PI;
    while (dth < -Math.PI) dth += 2 * Math.PI;
    const dir = a.direction >= 0 ? 1 : -1;
    const dPath = Math.abs(Math.atan((dir * L * dth) / ds));
    if (dPath > deltaMax + 0.005) {
      // ~0.3° tolerance for float noise
      count++;
      if (dPath > maxAbs) maxAbs = dPath;
    }
  }
  if (count === 0) return null;
  return { count, maxDeg: (maxAbs * 180) / Math.PI };
}

// Build the four arena walls as thin OBBs for the optimizer's SDF (gradient-
// only; hard collision still uses `outsideArena`).
function buildArenaWalls(arena) {
  const t = 0.5; // wall thickness in world units
  const W = arena.halfWidth;
  const L = arena.halfLength;
  return [
    makeBox(0, -L - t / 2, W + t, t / 2, 0),  // top wall
    makeBox(0, +L + t / 2, W + t, t / 2, 0),  // bottom wall
    makeBox(-W - t / 2, 0, t / 2, L + t, 0),  // left wall
    makeBox(+W + t / 2, 0, t / 2, L + t, 0),  // right wall
  ];
}

// Build the per-run collision + clearance closures. `scenario` is a parameter
// (module read in main.js). `planClearance` is the per-side inflation the SEARCH
// must keep (raising it forces a more-careful / higher-cusp path or "no path").
function buildPlannerEnv(scenario, planClearance = difficultyPreset(2).hardClear) {
  const obstacles = buildObstacleBoxes(scenario);
  const isFree = (x, z, theta) => {
    const vBox = vehicleBox(
      x,
      z,
      theta,
      VEHICLE.length,
      VEHICLE.width,
      VEHICLE.frontOverhang,
      VEHICLE.rearOverhang,
      planClearance,
    );
    if (vehicleHitsAny(vBox, obstacles)) return false;
    if (outsideArena(vBox, scenario.arena)) return false;
    return true;
  };
  // Smooth SDF the optimizer queries for the obstacle residual; includes arena
  // walls so the gradient also keeps the path off the boundaries.
  const sdfObstacles = obstacles.concat(buildArenaWalls(scenario.arena));
  const sceneSdf = (x, z, theta) =>
    vehicleSceneSdf(x, z, theta, sdfObstacles);
  return { isFree, obstacles, sceneSdf };
}

// Tiered clearance soft cost for Hybrid A*'s g-cost (prefers roomy corridors).
// NB: a continuous SDF-based gradient was tried (2026-06-01) to fix the
// barrier-off open-space failures, but it broke the delicately-tuned angled 60°
// bay at every strength (its tight approach is structurally penalized) while only
// fixing one of three targets — reverted (the barrier-off cases remain a
// documented limitation). The search-determinism fix from that
// round (refinement is iteration-bound, below) was kept.
function buildClearanceSoftCost(obstacles, arena, marginM) {
  if (!(marginM > 0)) return null;
  const halfMargin = marginM * 0.5;
  return (x, z, theta) => {
    const vFull = vehicleBox(x, z, theta, VEHICLE.length, VEHICLE.width, VEHICLE.frontOverhang, VEHICLE.rearOverhang, marginM);
    if (!vehicleHitsAny(vFull, obstacles) && !outsideArena(vFull, arena)) return 0;
    const vHalf = vehicleBox(x, z, theta, VEHICLE.length, VEHICLE.width, VEHICLE.frontOverhang, VEHICLE.rearOverhang, halfMargin);
    if (!vehicleHitsAny(vHalf, obstacles) && !outsideArena(vHalf, arena)) return 0.5;
    return 1.5;
  };
}

// ---- planPipeline: the planner pipeline (was main.js `planFromPose`).
// All app/DOM state is injected via `ctx` = { scenario, scenarioKey,
// direction, vehicle, maxCusps, optimizerEnabled, overrides, onStatus,
// onToast, isLive }. Returns { waypoints, length, raw?, mode } or null.
export async function planPipeline(from, ctx) {
  const L = ctx.vehicle.wheelbase;
  const maxSteer = ctx.vehicle.maxSteer; // TRUE mechanical lock (optimizer + tracker).
  // NB: the HA* SEARCH curvature is `searchKappa` below (per-tier gentle cap on
  // the roll tiers); it defaults to maxCurvature(L, maxSteer) when uncapped.
  // Generation at plan start. If a reset/scenario/difficulty change bumps
  // planGeneration while this plan is in flight, `live` goes false — we use it
  // to (a) gate the onProgress status updates so a superseded plan stops
  // bleeding "Planning…" over the Idle that resetAll set, and (b) abort the
  // HA* search promptly (shouldAbort) instead of grinding to the stage end.
  const live = ctx.isLive;
  // TUNING HOOK — window.PARAM_OVERRIDES (set by the headless harness before a
  // plan) swaps individual values at the call site without editing source;
  // falls back to the default when unset, reset to empty after the plan. The
  // Phase-B calibration sweep drives o_hardClear / o_clearTarget /
  // o_drivenFloor / o_searchBudgetMs through it.
  const _OV0 = ctx.overrides || {};
  const _ov = (key, def) => (Object.prototype.hasOwnProperty.call(_OV0, key) ? _OV0[key] : def);
  // "Parking difficulty" dial → the full constraint preset (DIFFICULTY_PRESETS).
  // The dial's value IS maxCusps {0,2,4,8}; the preset carries the tier's hard
  // clearance, soft target, driven floor and search budget. The dial is the
  // sole master — the former Smoothness↔Speed slider, Search-quality and
  // Search-time-budget controls are folded into the preset.
  const maxCusps = ctx.maxCusps;
  const preset = difficultyPreset(maxCusps);
  // Per-(type,tier) preset override (TYPE_CLEAR) — some types have different
  // geometric feasibility per tier (e.g. angled's 60° bay can't take the
  // Very-tight 0.22 hardClear; it uses 0.20), so hardClear/clearTarget/optClear
  // are per-type-overridable, else the tier default.
  const typeOv = (TYPE_CLEAR[ctx.scenarioKey] || {})[maxCusps] || {};
  const _planClear = _ov('hardClear', typeOv.hardClear ?? preset.hardClear);
  const { isFree, obstacles, sceneSdf } = buildPlannerEnv(ctx.scenario, _planClear);

  const clearance = _ov('clearTarget', typeOv.clearTarget ?? preset.clearTarget);
  const softCost = buildClearanceSoftCost(obstacles, ctx.scenario.arena, clearance);
  // The optimizer's clearance (d_safe) is DECOUPLED from the HA* clearTarget:
  // the LM smoother cuts corners closer than the raw arc, so it needs more
  // clearance to keep the driven 'roll' path ≥ drivenFloor — but raising the
  // SEARCH soft-cost (clearTarget) would perturb cusps. `optClear` feeds only
  // the optimizer; the search keeps `clearance`. o_optClear-overridable.
  const optClear = _ov('optClear', typeOv.optClear ?? preset.optClear ?? clearance);
  // Per-(type,tier) HA* SEARCH steering cap (degrees, road-wheel). The search
  // plans with primitives at this gentler-than-lock angle on the roll tiers, so
  // the seed — and therefore the rolled path — sits at a gentle
  // single-sweep radius (~27° / R≈5.9 m) instead of full-lock R_min. The
  // OPTIMIZER and TRACKER keep the TRUE `maxSteer` (the physical lock is still
  // honoured; the search just chooses not to use it, as on a
  // roomy bay). Default = full lock (R_min). Set per-type via TYPE_CLEAR;
  // `o_searchSteer`-overridable.
  // Which (type, direction) cells use the gentle seed is GENTLE_SEED (above) — the
  // cells that roll with a sub-lock path. The rest keep full lock: perp back-in
  // (gentle seed → bounded-search coverage no-path) and angled head-in (already
  // rolls at full lock; the gentle seed gives a different path that stops).
  const _gentleOK = (GENTLE_SEED[ctx.scenarioKey] || []).includes(ctx.direction);
  const _typeSteer = _gentleOK ? typeOv.searchSteerDeg : undefined;
  const searchSteerDeg = _ov('searchSteer', _typeSteer);
  const searchSteer = Number.isFinite(searchSteerDeg) ? (searchSteerDeg * Math.PI) / 180 : maxSteer;
  const searchKappa = maxCurvature(L, searchSteer);
  // Decoupled OPTIMIZER curvature cap (the gentle single-sweep radius). A
  // clean 0-cusp bay is parked at ~28°/R 5.6 m, not full lock; the gentle
  // search seed gets the roll but the optimizer cut the corner back to ~33°/
  // R 4.6 m (item 28's residual). `optSteerDeg` caps the OPTIMIZER's deltaMax
  // gentler — decoupled from the search seed AND from the TRACKER/kinematify
  // (which keep the true `maxSteer`). Gated to the 0-cusp single-sweep cells
  // (GENTLE_RADIUS); default = full lock (no change). `o_optSteer`-overridable.
  const _radiusOK = (GENTLE_RADIUS[ctx.scenarioKey] || []).includes(ctx.direction);
  const optSteerDeg = _ov('optSteer', _radiusOK ? typeOv.optSteerDeg : undefined);
  const optDeltaMax = Number.isFinite(optSteerDeg) ? (optSteerDeg * Math.PI) / 180 : maxSteer;
  const switchPenalty = 1.0;
  // Tunable kinematify knobs (fidelity tuner), threaded into every kinematify
  // call in this pipeline and into the Node harness consumers; the live browser
  // drive runs the calibrated defaults. Undefined → calibrated defaults.
  const kopts = {
    cruiseFactor: _ov('cruiseFactor', undefined),
    parkAccel: _ov('parkAccel', undefined),
    parkDecel: _ov('parkDecel', undefined),
  };

  // -----------------------------------------------------------------
  //  Two-stage hierarchical Hybrid A* (H-OBCA-style warm-start
  //  hierarchy: cheap coarse search reaches the slot vicinity; focused
  //  fine search handles the slot interior).
  //
  //  STAGE 1 (always runs): production preset, LOOSE goal tolerance
  //  (1 m × 20°). For default scenarios this typically *already*
  //  reaches the exact goal — Stage 2 is skipped. For tight slots it
  //  ends "near the slot, slightly misaligned" — which becomes Stage 2's
  //  seed.
  //
  //  STAGE 2 (only if Stage 1 ended off-goal): tight preset, EXACT goal
  //  (10 cm × 5°), seeded from Stage 1's terminal. Bounded by the
  //  user's "Search time budget" slider (default 30 s).
  // -----------------------------------------------------------------
  // Coarse stage fixed to the production preset (the Search-quality control is
  // folded into the difficulty preset; the individual coarse params remain
  // o_*-overridable at the call below). Stage 2 uses the tight preset.
  const coarsePreset = HYBRID_QUALITY_PRESETS.production;
  const tCoarseStart = (typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now();
  const coarseRes = await planHybridAStar(from, ctx.scenario.goal, searchKappa, isFree, {
    wheelbase: L,
    maxSteer: searchSteer,
    goalTolXY: _ov('coarseGoalTolXY', 1.0),
    goalTolYaw: _ov('coarseGoalTolYaw', (20 * Math.PI) / 180),
    maxIterations: Math.round(_ov('coarseMaxIterBase', 30000) * coarsePreset.iterMult),
    maxCusps,
    switchPenalty: _ov('switchPenalty', switchPenalty),
    xyRes: _ov('coarseXyRes', coarsePreset.xyRes),
    thBins: _ov('coarseThBins', coarsePreset.thBins),
    primLen: _ov('coarsePrimLen', coarsePreset.primLen),
    numSteerings: _ov('coarseNumSteerings', coarsePreset.numSteerings),
    subStep: _ov('coarseSubStep', coarsePreset.subStep),
    softCost,
    shouldAbort: () => !live(),
    onProgress: (iter) => { if (live()) ctx.onStatus(`Planning (coarse)… (${iter})`); },
  });
  const tCoarseMs = ((typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now()) - tCoarseStart;
  // Coarse-pass fallback: on very tight slots the production-preset
  // primitives (0.4 m) are too coarse to even REACH within 1 m of goal —
  // the parked cars block direct approach and the search exhausts its
  // iter cap. In that case, run the fine preset from the original start
  // directly (single-stage tight). This is exactly the previous-round
  // behaviour for `maxCusps ≥ 4`, so we lose nothing relative to it; we
  // just don't gain the hierarchical speedup. Subset of tight slots
  // (5.82 ≤ carx ≤ 5.85) will still resolve via this fallback.
  let stage2Start, stage2Skip = false, stage2Prefix = null;
  // Refinement branch: when coarse reaches exact goal but with ≥ 2 cusps,
  // those are typically lattice-quantization artefacts (the coarse 0.2 m ×
  // 5° lattice can't always land on the optimal RS-from-start arc). Try a
  // Stage 2 search from the ORIGINAL start to see if it finds a cleaner
  // path; if it doesn't, fall back to the coarse-reaches-goal result.
  // An A/B against a single-stage search motivated this.
  let stage2RefineFallback = null;
  if (coarseRes) {
    const coarseLast = coarseRes.waypoints[coarseRes.waypoints.length - 1];
    const cErrXY = Math.hypot(coarseLast.x - ctx.scenario.goal.x, coarseLast.z - ctx.scenario.goal.z);
    let cErrTh = coarseLast.theta - ctx.scenario.goal.theta;
    while (cErrTh > Math.PI) cErrTh -= 2 * Math.PI;
    while (cErrTh < -Math.PI) cErrTh += 2 * Math.PI;
    if (cErrXY <= 0.10 && Math.abs(cErrTh) <= 0.05) {
      const coarseCusps = countDirectionChanges(coarseRes.waypoints);
      if (coarseCusps < 2) {
        // Coarse already clean — no refinement needed.
        stage2Skip = true;
      } else {
        // Coarse-quantization cusps detected. Run Stage 2 from start
        // as a refinement attempt; keep the cleaner of the two.
        stage2Start = from;
        stage2Prefix = null;
        stage2RefineFallback = coarseRes;
      }
    } else {
      stage2Start = coarseLast;
      stage2Prefix = coarseRes;
    }
  } else if (maxCusps >= 4) {
    // No coarse path; try fine from start. Only when the user has
    // opted into ≥4 cusps (tight preset is admissible). For
    // `maxCusps ∈ {0, 2}` the coarse-only attempt is the user's
    // intent and a null result is the correct outcome.
    stage2Start = from;
    stage2Prefix = null;
  } else {
    return null;
  }

  let result;
  if (stage2Skip) {
    // Coarse pass already at exact goal — no fine refinement needed.
    result = coarseRes;
  } else {
    // STAGE 2 — focused fine search.
    const tight = HYBRID_QUALITY_PRESETS.tight;
    const cuspsUsed = stage2Prefix ? countDirectionChanges(stage2Prefix.waypoints) : 0;
    const remainingCusps = Math.max(0, maxCusps - cuspsUsed);
    const tFineStart = (typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now();
    var fineMs_recorded = 0;
    const fineRes = await planHybridAStar(stage2Start, ctx.scenario.goal, searchKappa, isFree, {
      wheelbase: L,
      maxSteer: searchSteer,
      goalTolXY: _ov('fineGoalTolXY', 2.0 * _ov('tightXyRes', tight.xyRes)),
      goalTolYaw: _ov('fineGoalTolYaw', 2.0 * ((2 * Math.PI) / _ov('tightThBins', tight.thBins))),
      maxIterations: stage2RefineFallback
        ? _ov('refineMaxIter', 80000) // refinement: a DETERMINISTIC iter cap (see below)
        : Math.round((4000 + 8000 * maxCusps) * _ov('tightIterMult', tight.iterMult)),
      maxCusps: remainingCusps,
      // Refinement-branch Stage 2 is opportunistic — if it can't find a cleaner
      // path within `refineMaxIter` iterations (above), fall back to the
      // coarse-reaches-goal result. The cap is a DETERMINISTIC iteration count,
      // NOT a wall-clock budget: an 8 s wall-clock cap here made the result
      // non-reproducible — the cleaner path's discovery raced the cap, flipping
      // marginal cells solved↔no-path run-to-run (2026-06-01). Iterations are
      // load-independent, so the refinement (and the whole plan) is reproducible.
      // Otherwise (coarse-failure fallback / normal hierarchical) the full budget
      // applies.
      timeBudgetMs: stage2RefineFallback ? Infinity : _ov('searchBudgetMs', preset.searchBudgetMs),
      switchPenalty: _ov('switchPenalty', switchPenalty),
      xyRes: _ov('tightXyRes', tight.xyRes),
      thBins: _ov('tightThBins', tight.thBins),
      primLen: _ov('tightPrimLen', tight.primLen),
      numSteerings: _ov('tightNumSteerings', tight.numSteerings),
      subStep: _ov('tightSubStep', tight.subStep),
      softCost,
      shouldAbort: () => !live(),
      onProgress: (iter) => { if (live()) ctx.onStatus(stage2Prefix ? `Planning (fine)… (${iter})` : `Planning (tight)… (${iter})`); },
    });
    fineMs_recorded = ((typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now()) - tFineStart;
    if (typeof window !== 'undefined') window.__lastFineMs = fineMs_recorded;
    if (!fineRes) {
      // Refinement branch: Stage 2 couldn't beat the coarse-reaches-
      // goal path within the time budget. Keep the coarse path.
      if (stage2RefineFallback) {
        result = stage2RefineFallback;
      } else {
        return null;
      }
    } else if (stage2RefineFallback) {
      // Refinement branch: compare fine vs coarse, keep the cleaner.
      // Cleaner = fewer cusps (primary), shorter path (tiebreak).
      const fineCusps = countDirectionChanges(fineRes.waypoints);
      const coarseCusps = countDirectionChanges(stage2RefineFallback.waypoints);
      if (fineCusps < coarseCusps ||
          (fineCusps === coarseCusps && fineRes.length < stage2RefineFallback.length)) {
        result = fineRes;
      } else {
        result = stage2RefineFallback;
      }
    } else if (stage2Prefix) {
      // Splice: coarse path + fine path, dropping fine's first waypoint
      // (which equals coarse's last).
      const spliced = stage2Prefix.waypoints.slice();
      for (let i = 1; i < fineRes.waypoints.length; i++) {
        spliced.push(fineRes.waypoints[i]);
      }
      result = { waypoints: spliced, length: stage2Prefix.length + fineRes.length };
    } else {
      // No coarse prefix (coarse failed) — fine path is the whole thing.
      result = fineRes;
    }
  }

  // Capture HA*'s raw output before the optimizer touches it. When the
  // optimizer is enabled and successfully runs, this gets rendered as a
  // faint reference line so the user can see exactly what the optimizer
  // changed.
  const rawHAPath = result ? result.waypoints : null;

  // Trajectory optimizer (kinematics + time-parameterized trajectory).
  // Single-stage post-search per the production pattern (lattice +
  // optimization). The optimizer carries the SDF obstacle gradient
  // (sceneSdf + w_obs/d_safe below); the post-validation after it is the
  // hard backstop for any path the soft term lets through.
  if (result && result.waypoints.length > 4 && ctx.optimizerEnabled) {
    if (live()) ctx.onStatus('Optimizing…');
    const optResult = await optimizeTrajectory(
      result.waypoints,
      {
        start: from,
        goal: ctx.scenario.goal,
        vehicle: {
          wheelbase: L,
          deltaMax: optDeltaMax, // gentle optimizer radius on 0-cusp cells; else true lock
          vMaxFwd: VEHICLE.maxSpeedFwd,
          vMaxRev: VEHICLE.maxSpeedRev,
          steeringRatio: VEHICLE.steeringRatio,
        },
        sceneSdf,
      },
      {
        // Balanced optimizer weights (BALANCED_WEIGHTS defaults). The fidelity
        // tuner overrides the smoothness/shape weights via `o_w*`; defaults
        // reproduce the untuned config exactly. w_th/w_obs/w_reg stay fixed
        // (orthogonal / safety-critical — not tuning variables).
        w_smooth: _ov('w_smooth', BALANCED_WEIGHTS.w_smooth),
        w_th: 0.3,
        w_reg: W_REG_FIXED,
        W_start: 1e6,
        W_goal: 1e6,
        w_a: _ov('w_a', BALANCED_WEIGHTS.w_a),
        w_j: _ov('w_j', BALANCED_WEIGHTS.w_j),
        w_sr: _ov('w_sr', BALANCED_WEIGHTS.w_sr),
        w_kappa: _ov('w_kappa', BALANCED_WEIGHTS.w_kappa),
        w_T: _ov('w_T', BALANCED_WEIGHTS.w_T),
        w_obs: W_OBS_FIXED,
        d_safe: optClear, // optimizer clearance — decoupled from the HA* clearTarget
        // SW-angle rate cap (deg/s) → road-wheel rate cap in rad/s for the
        // optimizer; the residuals.js hinge applies the steering ratio.
        sw_rate_cap: (VEHICLE.maxSwRateDegS * Math.PI) / 180,
        // Path-curvature limit weights (the "designed limits" in the
        // optimizer): W_curvCap caps the GEOMETRY-implied δ at δ_max hard
        // (closes the over-lock leak → output accepted); W_curvRate keeps the
        // curvature continuous + slew-feasible so the tracker can steer while
        // moving. o_*-overridable for the validation tuning.
        W_curvCap: _ov('curvCap', 1e5),
        W_curvRate: _ov('curvRate', 1e4),
      },
      {
        targetN: 80,
        onProgress: (it, c) => { if (live()) ctx.onStatus(`Optimizing… (${it}, J=${c.toExponential(2)})`); },
      },
    );
    if (optResult) {
      // Post-validate: the optimizer's SDF obstacle term is SOFT, so
      // densify and check the un-inflated vehicle box against every
      // obstacle and the arena as the hard gate.
      // If any waypoint collides, drop the optimizer output and keep the
      // raw HA* path.
      const optDense = resample(optResult.waypoints, 0.06);
      // Also post-validate kinematic feasibility: the LM optimiser uses a
      // SOFT trapezoidal-dynamics constraint, which allows `(x, z, θ)` to
      // imply curvature beyond the steering lock even though the
      // optimisation variable `δ` is hard-bounded to ±δ_max. A direct
      // experiment (capturing both stages on the tight `carx=5.75` case)
      // showed HA*'s raw output requires max |δ_path| = 34.6° with 0 over-
      // lock segments (it's a Reeds-Shepp planner — kinematic by
      // construction), while the optimiser's output requires up to 88°
      // on 16 segments. Following the optimiser's path forces the
      // integrator into the same trade-off the user just rejected: either
      // wheels turn past the physical stop, or wheels stay locked and
      // the body lags. The correct response is to refuse the optimiser
      // output entirely on infeasibility — HA* is always feasible.
      const optInfeasible = pathInfeasibleKappa(optResult.waypoints);
      if (ctx.onDebug) {
        const lw = optResult.waypoints[optResult.waypoints.length - 1];
        ctx.onDebug({ stage: 'opt', planGoalCm: Math.hypot(lw.x - ctx.scenario.goal.x, lw.z - ctx.scenario.goal.z) * 100, infeasible: optInfeasible, waypoints: optResult.waypoints });
      }
      if (pathHitsAnything(optDense, obstacles, ctx.scenario.arena, _planClear)) {
        ctx.onToast(
          'Optimizer skipped here: its smoothing would clip an obstacle on this tight slot. Driving the collision-free planner path — the park still completes.',
        );
      } else if (optInfeasible) {
        ctx.onToast(
          `Optimizer required |δ| > ${VEHICLE.maxSteerDegDefault.toFixed(1)}° on ${optInfeasible.count} segments (max ${optInfeasible.maxDeg.toFixed(1)}°) — using HA* output instead.`,
        );
      } else {
        result = {
          waypoints: optResult.waypoints,
          length: optResult.length,
          // Attach the raw HA* output so the renderer can show it as a
          // faint reference line beside the optimized one. Only set when
          // the optimizer actually replaced the result.
          raw: rawHAPath,
        };
        if (!optResult.converged) {
          ctx.onToast(
            `Optimizer didn't fully converge (${optResult.iterations} iters); using best iterate.`,
          );
        }
      }
    }
  }

  // ── Continuous-curvature single-sweep override (perpendicular head-in NORMAL) ──
  // The HA*+optimizer geometry builds curvature FAST in the approach, so the driven
  // steering bursts to the actuator cap (items 47/50). For the 0-cusp perp head-in
  // roll (Normal tier ONLY — the Tight/Very-tight bays are too tight for the gentle
  // turn and keep their optimizer/HA* multi-cusp parks), replace it with a gentle
  // CLOTHOID sweep (κ linear in arc-length → a BOUNDED, gradual driven steering
  // ~222 dps, vs ~500) — paired with the deeper start
  // getScenario sets for this same cell. The candidate selector + drive-gate below
  // validate it (clears the floor + reaches the goal); if the clothoid doesn't fit
  // (fitPerpSweep returns null on an off-design replan pose) the existing HA*/optimizer
  // result drives — a faithful enhancement, never a regression. The raw HA* arcs stay
  // in `raw` as the feasible STOP fallback.
  if (_radiusOK && maxCusps === 2 && result && result.waypoints && result.waypoints.length >= 2) {
    const ccPts = fitPerpSweep(from, ctx.scenario.goal, CC_KAPPA_APEX, CC_SIGMA, CC_DS);
    if (ccPts && ccPts.length >= 2) {
      let ccLen = 0;
      for (let i = 1; i < ccPts.length; i++) {
        ccLen += Math.hypot(ccPts[i].x - ccPts[i - 1].x, ccPts[i].z - ccPts[i - 1].z);
      }
      result = { waypoints: ccPts, length: ccLen, raw: result.raw || result.waypoints };
    }
  }

  // Drive-time collision gate. The checks above (pathHitsAnything,
  // pathInfeasibleKappa) validate the PLANNED waypoints; this validates
  // what the tracker will actually DRIVE. Candidates, in preference order:
  //   1. the chosen `result` (optimiser output, or HA* when optimiser off/
  //      rejected) — keeps the smooth path on easy scenarios;
  //   2. `result.raw` (raw HA*, present only when the optimiser was kept) —
  //      Reeds-Shepp arcs at R_min, which integrate ~faithfully.
  // Accept the first whose integrated drive stays drivenFloor-clear;
  // if none does, return null so the user gets an honest "no drivable
  // path" rather than a mid-maneuver collision.
  if (result && result.waypoints && result.waypoints.length >= 2) {
    const drivenMin = _ov('drivenFloor', preset.drivenFloor);
    // Each candidate carries its TRACKER MODE: the accepted optimizer output is
    // continuous-curvature → driven steer-while-moving ('roll'); raw HA* arcs
    // have sharp δ-steps → driven stop-and-steer ('stop'). The drive-gate
    // replays the candidate's own mode so the 0.20 m floor check is faithful.
    // MPC FIRST on the accepted path — DEFAULT-ON for EVERY cell (any cusp count;
    // optimizer on OR off; the gate is no longer cusp-count or optimizer-success). It
    // drives 'roll' (steer-while-moving on the smooth stretches; the tracker's cusp dwell
    // still pauses at each reversal, so a CUSPED park steers continuously BETWEEN
    // reversals instead of halting at every junction). The drive-gate validates it
    // (reaches the path end + floor ≥0.20 m); feed-forward is the fallback if the MPC
    // drive misses or drifts. (Solicited 2026-06-03: closed-loop on cusped paths too.)
    const firstMode = result.raw ? 'roll' : 'stop';
    const candidates = [];
    // 1) Closed-loop MPC ROLL (steer-while-moving) — preferred where it's comfortable.
    candidates.push({ waypoints: result.waypoints, length: result.length, raw: result.raw, mode: 'roll', controller: 'mpc' });
    // 2) Closed-loop FF+FB STOP-AND-STEER — when the roll is too aggressive (comfort cap)
    //    or would clip, this STILL closes the loop: FF = the planner's δ (which jumps at a
    //    junction → the crank-halt gate halts there → steer-while-STOPPED → comfortable),
    //    FB = a feedback correction on the path error (closes the loop; ~0 on the exact
    //    HA* arcs, so the comfort is preserved). The MPC anticipates junctions over its
    //    horizon → steers while moving (aggressive on a tight path), so FF+FB — not MPC —
    //    is the comfortable closed-loop stop. Feed-forward below is the last-resort.
    candidates.push({ waypoints: result.waypoints, length: result.length, raw: result.raw, mode: 'stop', controller: 'ffstop' });
    // 3) Open-loop feed-forward (last resort, if the closed-loop drives somehow fail).
    candidates.push({ waypoints: result.waypoints, length: result.length, raw: result.raw, mode: firstMode, controller: null });
    if (result.raw && result.raw.length >= 3) {
      // >= 3: kinematifyPath no-ops below 3 waypoints, which would hand the
      // tracker a path without (v, δ, t) and hang the drive.
      const rawLen = result.raw.reduce((s, w, i, a) => (i ? s + Math.hypot(w.x - a[i - 1].x, w.z - a[i - 1].z) : 0), 0);
      candidates.push({ waypoints: result.raw, length: rawLen, raw: null, mode: 'stop', controller: null });
    }
    let driven = null;
    let usedFallback = false;
    let fallbackReason = '';
    let gateFail = ''; // why the final-tried candidate failed the drive-gate: 'collision' | 'floor'
    let aggressiveRoll = null; let aggressiveRollCi = -1; // a drivable roll demoted by the comfort cap, kept as a last resort
    const dl = ctx.degradeLevel ?? 0;
    for (let ci = 0; ci < candidates.length; ci++) {
      // Reactive E-stop degradation (item 56): each fallback level strips the top of the
      // ladder so a replan returns a more conservative drive. L1: drop the CLOSED-LOOP
      // candidates (open-loop feed-forward only). L2: keep ONLY the last (raw HA*
      // stop-and-steer — the most conservative, always-feasible drive). L0 = full ladder.
      if (dl >= 1 && candidates[ci].controller !== null) { if (ci === 0) fallbackReason = 'degrade'; continue; }
      if (dl >= 2 && ci !== candidates.length - 1) continue;
      const probe = candidates[ci].waypoints.map((p) => ({ ...p }));
      kinematifyPath(probe, candidates[ci].mode, kopts);
      const out = driveOutcome(probe, obstacles, ctx.scenario.arena, drivenMin, candidates[ci].mode, candidates[ci].controller);
      if (!out.clear) { gateFail = out.reason; if (ci === 0) fallbackReason = 'collide'; if (ctx.onDebug) ctx.onDebug({ ci, mode: candidates[ci].mode, clear: false, reason: out.reason }); continue; }
      // The feasible drive must also REACH THE GOAL — but only for NON-FINAL
      // candidates. An optimizer 'roll' path that implies over-lock curvature
      // gets its δ clamped at drive time, so its integrated endpoint falls
      // SHORT of the goal (the "drift" the snap/ease used to hide with an
      // impossible terminal teleport/slide); reject it so the raw HA* fallback
      // drives instead. The FINAL candidate (raw HA* — Reeds-Shepp arcs at
      // R_min, feasible by construction — or the only path when the optimizer
      // is off) is the feasible last resort: its small chord-arc / RS-stitch
      // residual (~1-3 cm on hard multi-cusp back-ins, item 42) is NOT
      // infeasibility, and rejecting it would yield a FALSE "no path". So it's
      // accepted on collision-clear alone — the car parks where it genuinely
      // drove, a cm or two short at worst, never via a teleport.
      const isLast = ci === candidates.length - 1;
      const lastWp = probe[probe.length - 1];
      const tPos = Math.hypot(out.termX - lastWp.x, out.termZ - lastWp.z);
      let tTh = out.termTheta - lastWp.theta;
      while (tTh > Math.PI) tTh -= 2 * Math.PI;
      while (tTh < -Math.PI) tTh += 2 * Math.PI;
      if (ctx.onDebug) ctx.onDebug({ ci, mode: candidates[ci].mode, clear: true, tPosCm: tPos * 100, tThDeg: (tTh * 180) / Math.PI, isLast });
      if (!isLast && (tPos > DRIVE_GOAL_TOL_XY || Math.abs(tTh) > DRIVE_GOAL_TOL_TH)) {
        if (ci === 0) fallbackReason = 'drift';
        continue;
      }
      // Comfort cap: a ROLL whose DRIVEN steering rate nears the actuator limit (a
      // lock-radius tight path — perp head/back Tight ~433 dps) is too aggressive for the
      // actuator + passenger comfort; reject it → falls back to stop-and-steer. Applied to
      // ALL roll candidates (MPC + feed-forward) so a rejected MPC roll can't fall through
      // to a worse feed-forward roll. The Normal-tier rolls (~145-360 dps) are kept; only
      // the tight ~433-dps cells revert. (Stop candidates aren't capped — stop-and-steer
      // halts at the sharp parts, so it's gentle while moving regardless.)
      if (candidates[ci].mode === 'roll' && (out.swRateP95 ?? 0) > MPC_MAX_SWRATE_DPS) {
        // DEMOTE (don't hard-reject): prefer a comfortable candidate, but remember this
        // drivable roll as a LAST RESORT — a drivable-but-aggressive park beats "no path"
        // where no comfortable candidate is drivable (e.g. a barrier-off tight bay whose
        // stop fallback fails the floor). The MPC roll (ci 0, the smoothest) is remembered.
        if (!aggressiveRoll) { aggressiveRoll = candidates[ci]; aggressiveRollCi = ci; }
        if (ctx.onDebug) ctx.onDebug({ ci, reject: 'swrate', swRateP95: Math.round(out.swRateP95 ?? 0) });
        if (ci === 0) fallbackReason = 'swrate';
        continue;
      }
      driven = candidates[ci];
      usedFallback = ci > 0;
      break;
    }
    // No comfortable candidate was drivable — fall back to the demoted aggressive roll
    // (drivable beats "no path"; only reached on barrier-off tight bays whose stop
    // fallback fails the floor — the documented barrier-off limitation).
    if (!driven && aggressiveRoll) { driven = aggressiveRoll; usedFallback = aggressiveRollCi > 0; }
    if (!driven) {
      ctx.onToast(
        gateFail === 'floor'
          ? `No drivable path: the maneuver would pass within the ${Math.round(drivenMin * 100)} cm sensor margin of an obstacle (no contact, but closer than the sensor can verify). Try a wider slot or fewer gear changes.`
          : 'No drivable path: the maneuver would collide with an obstacle mid-drive. Try a wider slot or fewer gear changes.',
      );
      return null;
    }
    // The comfort-cap fallback (MPC roll → stop-and-steer because rolling the wheel would
    // be too aggressive) is the INTENDED behaviour, not a degradation — no toast for it.
    // Degraded (post-E-stop) replans skip the closed-loop candidates by design —
    // that is intended recovery behaviour, not an optimizer failure; no toast.
    if (usedFallback && fallbackReason !== 'swrate' && fallbackReason !== 'degrade') {
      ctx.onToast(
        fallbackReason === 'drift'
          ? 'Optimizer path can\'t be driven to the goal within the steering lock — using HA* output instead.'
          : 'Optimizer path would drift into an obstacle when driven — using HA* output instead.',
      );
    }
    result = driven;
  }

  // Final goal-pose check: regardless of which planner stage produced the
  // path (optimiser, HA* fallback after collision/infeasibility, or raw HA*
  // with optimiser disabled), the final waypoint must actually reach the
  // goal pose within tolerance. HA* on tight scenarios can terminate at
  // a search-frontier node ≠ goal (e.g. analytic-expansion failed and the
  // search ran out of iterations near goal but not at it), producing a
  // path that ends with the body 50+ cm and 10° off the slot — the
  // vehicle visibly "parks in the middle of nowhere". Treating that as
  // success is misleading; the user should see "no feasible path" and be
  // able to react (widen the slot, raise the Parking difficulty, etc.).
  if (result && result.waypoints && result.waypoints.length > 0) {
    const lastWp = result.waypoints[result.waypoints.length - 1];
    const dxErr = lastWp.x - ctx.scenario.goal.x;
    const dzErr = lastWp.z - ctx.scenario.goal.z;
    let dthErr = lastWp.theta - ctx.scenario.goal.theta;
    while (dthErr > Math.PI) dthErr -= 2 * Math.PI;
    while (dthErr < -Math.PI) dthErr += 2 * Math.PI;
    const posErr = Math.hypot(dxErr, dzErr);
    // Tolerance: 10 cm / 3° — looser than the optimiser's anchor
    // (which lands at the goal exactly when converged) but tighter than
    // HA*'s lattice tolerance for tight cases (~50 cm + 10°). If the
    // path ends inside this envelope it's "parked" by any reasonable
    // standard; outside it, we refuse.
    if (posErr > 0.10 || Math.abs(dthErr) > 0.05) {
      ctx.onToast(
        `Planner ended ${(posErr * 100).toFixed(1)} cm + ${(Math.abs(dthErr) * 180 / Math.PI).toFixed(1)}° off goal — no feasible path. Try a wider slot or higher Parking difficulty.`,
      );
      return null;
    }
    try {
      const cusps = countDirectionChanges(result.waypoints);
      const fineMs = (typeof window !== 'undefined' && typeof window.__lastFineMs === 'number') ? window.__lastFineMs : 0;
      if (typeof window !== 'undefined') window.__lastFineMs = 0;
      console.log(`PLANMETA ${JSON.stringify({
        success: true,
        cusps,
        coarseMs: Math.round(tCoarseMs),
        fineMs: Math.round(fineMs),
        errXYcm: +(posErr * 100).toFixed(2),
        errThDeg: +(Math.abs(dthErr) * 180 / Math.PI).toFixed(3),
        N: result.waypoints.length,
        opt: !!(result && result.raw), // optimizer output accepted (vs raw-HA* fallback)
      })}`);
    } catch (e) {}
  }

  return result;
}
