// Trajectory optimizer — Levenberg-Marquardt outer loop.
//
// Phase 2 produces a time-parameterized Ackermann-feasible trajectory:
//   * Decision vector: [x_i, z_i, θ_i, v_i, δ_i, Δt_i] per waypoint.
//   * Dynamics: trapezoidal collocation as soft residuals (W_dyn = 1e5).
//   * Box bounds (|δ|, Δt, |v|): smooth quadratic hinges (no projection).
//   * Cusp anchors: v_i = 0 hard-anchored at every cusp + start + goal.
//   * Smoothness: accel², jerk², steering-rate², curvature² penalties.
//   * Time minimization via √Δt residuals (squared cost contribution = Δt).
//
// The LM outer loop is unchanged from Phase 1: damping λ scales with
// `diag(JᵀJ)`, accept/reject by cost, async-yield each iteration.

import {
  residualsAndJacobian,
  residualCount,
} from './residuals.js';
import { packX, unpackX, STRIDE, IX_TH } from './decision.js';
import {
  subsampleForOptimizer,
  unwrapTheta,
  unwrapGoalTheta,
  initializeKinematicSeed,
  getCuspMask,
} from './seed.js';
import {
  chol,
  cholSolve,
  gramJtJ,
  matVecMulT,
  vMaxAbs,
} from './linalg.js';

const MAX_ITERS_DEFAULT = 120;
const LAMBDA_INIT = 1e-3;
const LAMBDA_MIN = 1e-8;
const LAMBDA_MAX = 1e8;
const TARGET_N_DEFAULT = 80;

// Convergence thresholds. The no-improve streak is loose (5 iters at
// <1e-4 relative cost reduction) because Phase 2's cost surface has
// shallow plateaus where LM creeps before finding a better descent
// direction; bailing too eagerly leaves smoothing on the table.
const TOL_REL_COST = 1e-4;
const TOL_GRAD = 1e-3;
const TOL_STEP = 1e-4;
const NO_IMPROVE_LIMIT = 5;

function yieldNow() {
  return new Promise((r) => setTimeout(r, 0));
}

// Public API.
//
// seedRaw  — array of HA* waypoints {x, z, theta, direction}.
// ctx      — { start, goal, vehicle: {wheelbase, deltaMax, vMaxFwd, vMaxRev,
//             ...} }. start.theta is consumed as-is; goal.theta is auto-
//             unwrapped relative to seed's last θ.
// weights  — { w_smooth, w_th, w_reg, W_start, W_goal, w_a, w_j, w_sr,
//              w_kappa, w_T }. Each is a residual coefficient.
// opts     — { maxIters, targetN, onProgress(iter, cost) }.
//
// Returns { waypoints, length, totalTime, converged, iterations,
//           finalCost, maxDynRes } or null.

// Walk the optimizer's output and stretch Δt locally wherever the
// steering-wheel angular rate (i_sw · |dδ/dt|) exceeds `swRateCapRadS`.
// Mutates `waypoints` in place: rewrites every `t` and scales `v` in the
// stretched segments so the kinematic relation `v ≈ Δs / Δt` stays roughly
// consistent. Positions, heading and δ are unchanged — the cap is enforced
// purely in the time domain. No-op when the cap is undefined / non-positive
// or when no pair violates it.
function enforceSwRateCap(waypoints, steeringRatio, swRateCapRadS) {
  if (
    !waypoints || waypoints.length < 2 ||
    !Number.isFinite(swRateCapRadS) || swRateCapRadS <= 0
  ) {
    return;
  }
  const i_sw = (steeringRatio !== undefined && steeringRatio > 0) ? steeringRatio : 1;
  // Tiny safety margin so the realized rate sits *strictly* under the cap
  // after lerp / rounding in the downstream tracker.
  const target = swRateCapRadS * 0.999;
  const N = waypoints.length;

  // Pass 1: snapshot original Δt per segment and compute the stretch factor
  // needed to bring its SW rate down to `target`. We must read every `t`
  // before mutating anything; the same waypoint sits at the right end of
  // one segment and the left end of the next, so an in-place rewrite would
  // contaminate the next iteration's Δt computation.
  const stretches = new Array(N - 1);
  const dts = new Array(N - 1);
  for (let i = 0; i < N - 1; i++) {
    const dDelta = Math.abs(waypoints[i + 1].delta - waypoints[i].delta);
    let dt = (waypoints[i + 1].t ?? 0) - (waypoints[i].t ?? 0);
    if (!(dt > 0)) dt = 1e-3;
    dts[i] = dt;
    const swRate = (i_sw * dDelta) / dt;
    stretches[i] = swRate > swRateCapRadS ? swRate / target : 1;
  }

  // Pass 2: scale each waypoint's `v` exactly ONCE by the max stretch of
  // its adjacent segments. Without this guard, a waypoint shared by two
  // stretched segments would have its v divided by both stretch factors
  // (the original bug — `t` was correct but the displayed speed was off
  // by a factor of `stretch_left × stretch_right` instead of `max`).
  for (let i = 0; i < N; i++) {
    const sL = i > 0 ? stretches[i - 1] : 1;
    const sR = i < N - 1 ? stretches[i] : 1;
    const s = sL > sR ? sL : sR;
    if (s > 1 && Number.isFinite(waypoints[i].v)) waypoints[i].v /= s;
  }

  // Pass 3: rewrite cumulative `t` from the snapshot Δts × stretches.
  let t = waypoints[0].t ?? 0;
  waypoints[0].t = t;
  for (let i = 0; i < N - 1; i++) {
    t += dts[i] * stretches[i];
    waypoints[i + 1].t = t;
  }
}

export async function optimizeTrajectory(seedRaw, ctx, weights, opts = {}) {
  const maxIters = opts.maxIters ?? MAX_ITERS_DEFAULT;
  const targetN = opts.targetN ?? TARGET_N_DEFAULT;
  const onProgress = opts.onProgress;

  // 1. Subsample, unwrap, and seed the kinematic state.
  const seed = subsampleForOptimizer(seedRaw, { targetN });
  const N = seed.length;
  if (N < 4) return null;

  unwrapTheta(seed);

  // Force seed endpoints to exact start/goal poses. HA*'s output starts at
  // the first primitive's first sub-step (~0.08 m off `scenario.start`)
  // and may end ~ε from `scenario.goal` depending on the analytic-expansion
  // stitch. With anchor weight 1e6, even a 0.08 m mismatch contributes ~3e9
  // to the initial cost — LM converges to a stuck local minimum that leaves
  // the path nearly identical to HA*'s output. Aligning the seed endpoints
  // with the anchor targets removes that pull and lets LM actually smooth
  // the interior.
  seed[0].x = ctx.start.x;
  seed[0].z = ctx.start.z;
  seed[0].theta = unwrapGoalTheta(seed[0].theta, ctx.start.theta);
  seed[N - 1].x = ctx.goal.x;
  seed[N - 1].z = ctx.goal.z;
  seed[N - 1].theta = unwrapGoalTheta(seed[N - 1].theta, ctx.goal.theta);

  const cuspMask = getCuspMask(seed);
  initializeKinematicSeed(seed, ctx.vehicle, cuspMask);

  const directions = seed.map((p) => p.direction);
  // Anchor targets in the optimizer's unwrapped frame (now = the seed
  // endpoint values we just forced).
  const start = { x: seed[0].x, z: seed[0].z, theta: seed[0].theta };
  const goal = { x: seed[N - 1].x, z: seed[N - 1].z, theta: seed[N - 1].theta };

  // 2. Pack seed; allocate buffers.
  const X = packX(seed);
  const Xseed = packX(seed); // immutable for the regularizer
  const n = N * STRIDE;
  const m = residualCount(N, cuspMask, directions);

  const fullCtx = {
    N,
    n,
    m,
    start,
    goal,
    seedFlat: Xseed,
    cuspMask,
    directions,
    vehicle: ctx.vehicle,
    // Phase 3: smooth signed-distance function the obstacle residual block
    // queries. Closure built in main.js over the obstacle list + arena
    // walls, with the soft-min temperature pre-applied.
    sceneSdf: ctx.sceneSdf,
  };

  const r = new Float64Array(m);
  const J = new Float64Array(m * n);
  const H = new Float64Array(n * n);
  const g = new Float64Array(n);
  const dx = new Float64Array(n);
  const Xtrial = new Float64Array(n);
  const rtrial = new Float64Array(m);

  // 3. LM outer loop.
  let lambda = LAMBDA_INIT;
  let prevCost = Infinity;
  let noImprove = 0;
  let cost = 0;
  let iterations = 0;
  let converged = false;

  for (let iter = 0; iter < maxIters; iter++) {
    iterations = iter + 1;

    residualsAndJacobian(X, weights, fullCtx, r, J);
    cost = 0;
    for (let i = 0; i < m; i++) cost += 0.5 * r[i] * r[i];

    if (onProgress) onProgress(iter, cost);
    await yieldNow();

    if (iter > 0) {
      const denom = Math.max(Math.abs(prevCost), 1e-12);
      const rel = (prevCost - cost) / denom;
      if (rel >= 0 && rel < TOL_REL_COST) noImprove += 1;
      else noImprove = 0;
      if (noImprove >= NO_IMPROVE_LIMIT) {
        converged = true;
        break;
      }
    }

    gramJtJ(J, m, n, H);
    matVecMulT(J, m, n, r, g);

    if (vMaxAbs(g, n) < TOL_GRAD) {
      converged = true;
      break;
    }

    // Combined Marquardt + Levenberg damping: scaled-identity (curvature-
    // adaptive) PLUS a flat λ floor (ridge). The flat term prevents
    // Cholesky failure when JᵀJ has a zero-diagonal entry — which it does
    // here because Δt_{N-1} is a dead variable (the last waypoint has no
    // outgoing edge, so it appears in no residual). Without the floor, the
    // dead column scales to 0 under pure Marquardt, λ → λ_max, and the
    // optimizer bails with "didn't converge" after ~11 iterations.
    for (let i = 0; i < n; i++) {
      H[i * n + i] = H[i * n + i] * (1 + lambda) + lambda;
    }

    if (!chol(H, n)) {
      lambda = Math.min(lambda * 10, LAMBDA_MAX);
      if (lambda >= LAMBDA_MAX) break;
      continue;
    }
    for (let i = 0; i < n; i++) g[i] = -g[i];
    cholSolve(H, n, g, dx);

    if (vMaxAbs(dx, n) < TOL_STEP) {
      converged = true;
      break;
    }

    for (let i = 0; i < n; i++) Xtrial[i] = X[i] + dx[i];

    residualsAndJacobian(Xtrial, weights, fullCtx, rtrial, J);
    let costTrial = 0;
    for (let i = 0; i < m; i++) costTrial += 0.5 * rtrial[i] * rtrial[i];

    if (Number.isFinite(costTrial) && costTrial < cost) {
      for (let i = 0; i < n; i++) X[i] = Xtrial[i];
      lambda = Math.max(lambda / 2, LAMBDA_MIN);
      prevCost = cost;

      // θ-unwrap invariant.
      const HALF_PI = Math.PI / 2;
      let maxDth = 0;
      for (let i = 1; i < N; i++) {
        const dth = Math.abs(X[i * STRIDE + IX_TH] - X[(i - 1) * STRIDE + IX_TH]);
        if (dth > maxDth) maxDth = dth;
      }
      if (maxDth >= HALF_PI) {
        console.error(
          `[trajopt] θ-unwrap invariant violated: max |Δθ| = ${maxDth.toFixed(3)} rad ≥ π/2`,
        );
        break;
      }
    } else {
      lambda = Math.min(lambda * 4, LAMBDA_MAX);
      if (lambda >= LAMBDA_MAX) break;
    }
  }

  // 4. Final residual evaluation. The block layout is fixed:
  //   Phase 1 = 6N rows; then 4 endpoint anchors; then interior cusp
  //   dynamics right after the 6N Phase-1 rows. Slice the dynamics block; report
  //   its max absolute residual divided by W_DYN — that's the per-edge
  //   dynamics violation in physical units (m or rad). A clean trajectory
  //   has this < ~0.01.
  residualsAndJacobian(X, weights, fullCtx, r, J);
  const W_DYN = 1e5; // must match residuals.js (was a stale 100 → maxDynRes 1000× off)
  // residuals.js emission order: Phase-1 rows end at 6N, then the trapezoidal
  // dynamics block, THEN the endpoint/cusp anchors — so the dynamics slice is
  // exactly [6N, 6N + 3(N−1)).
  const dynStart = 6 * N;
  const dynEnd = dynStart + 3 * (N - 1);
  let maxDynRes = 0;
  for (let i = dynStart; i < dynEnd; i++) {
    const a = Math.abs(r[i]) / W_DYN;
    if (a > maxDynRes) maxDynRes = a;
  }

  // 5. Pack output. unpackX wraps θ on the way out and builds cumulative t.
  const waypoints = unpackX(X, N, directions);

  // 5a. Hard enforcement of the steering-wheel-angle rate cap. The soft
  // hinge in `residualsAndJacobian` plateaus under LM relative-cost
  // convergence with ~20 % overshoot (the KKT balance against w_T / w_reg
  // / dynamics costs). To get a plan-level `|i_sw · dδ/dt| ≤ cap`, we
  // walk the output pairs once and locally stretch Δt wherever the rate
  // would exceed the cap. Positions and headings are untouched; only the
  // time parameterization changes. Speed `v` is scaled by the inverse
  // stretch factor so the displayed speed stays consistent with the
  // longer Δt over the same arc.
  enforceSwRateCap(
    waypoints,
    ctx.vehicle.steeringRatio,
    weights.sw_rate_cap,
  );

  let length = 0;
  for (let i = 1; i < N; i++) {
    const dxi = waypoints[i].x - waypoints[i - 1].x;
    const dzi = waypoints[i].z - waypoints[i - 1].z;
    length += Math.hypot(dxi, dzi);
  }
  const totalTime = waypoints.length > 0 ? waypoints[waypoints.length - 1].t : 0;

  return {
    waypoints,
    length,
    totalTime,
    converged,
    iterations,
    finalCost: cost,
    maxDynRes,
  };
}
