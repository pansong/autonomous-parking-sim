// Seed preparation for the trajectory optimizer.
//
// Responsibilities:
//   1. `subsampleForOptimizer` — reduces an arbitrarily-dense HA* output to
//      ≤ targetN waypoints while preserving cusp boundaries.
//   2. `unwrapTheta` — rewrites the seed's θ values so consecutive deltas
//      have absolute value < π. Mandatory: optimizer keeps θ continuous.
//   3. `unwrapGoalTheta` — places the goal-anchor target in the same
//      unwrapped frame as the seed's last waypoint.
//   4. `initializeKinematicSeed` (Phase 2) — populates `v_i`, `delta_i`,
//      `dt_i` on each seed waypoint via finite differences. The optimizer
//      starts from this guess; box hinges + dynamics residuals refine it.
//   5. `getCuspMask` — boolean array, true at every waypoint that lies on
//      a forward↔reverse boundary. Both sides of the cusp are marked.

const TARGET_N_DEFAULT = 80;
const TARGET_N_MAX = 100;

export function subsampleForOptimizer(waypoints, opts = {}) {
  const targetN = Math.min(opts.targetN ?? TARGET_N_DEFAULT, TARGET_N_MAX);
  if (waypoints.length <= targetN) return waypoints.map((p) => ({ ...p }));

  // Forced-keep set: endpoints + both sides of every cusp.
  const forced = new Set([0, waypoints.length - 1]);
  for (let i = 1; i < waypoints.length; i++) {
    if (waypoints[i].direction !== waypoints[i - 1].direction) {
      forced.add(i);
      forced.add(i - 1);
    }
  }

  // Cumulative arc length along the path.
  const sArr = new Float64Array(waypoints.length);
  for (let i = 1; i < waypoints.length; i++) {
    const dx = waypoints[i].x - waypoints[i - 1].x;
    const dz = waypoints[i].z - waypoints[i - 1].z;
    sArr[i] = sArr[i - 1] + Math.hypot(dx, dz);
  }
  const totalLen = sArr[sArr.length - 1];

  const picked = new Set(forced);
  if (totalLen > 0 && targetN > 1) {
    const stride = totalLen / (targetN - 1);
    for (let k = 0; k < targetN; k++) {
      const sTarget = k * stride;
      let lo = 0;
      let hi = sArr.length - 1;
      while (lo < hi) {
        const mid = (lo + hi) >> 1;
        if (sArr[mid] < sTarget) lo = mid + 1;
        else hi = mid;
      }
      picked.add(lo);
    }
  }

  const indices = [...picked].sort((a, b) => a - b);
  return indices.map((i) => ({ ...waypoints[i] }));
}

// Rewrites each waypoint's theta so consecutive deltas have absolute value
// < π. Must be called *after* subsampling. Mutates input.
export function unwrapTheta(waypoints) {
  for (let i = 1; i < waypoints.length; i++) {
    let th = waypoints[i].theta;
    const prev = waypoints[i - 1].theta;
    while (th - prev > Math.PI) th -= 2 * Math.PI;
    while (th - prev < -Math.PI) th += 2 * Math.PI;
    waypoints[i].theta = th;
  }
}

// Returns goalTheta shifted by an integer multiple of 2π so that it is
// within π of `seedLastTheta` (the optimizer's terminal-waypoint reference).
export function unwrapGoalTheta(seedLastTheta, goalTheta) {
  let g = goalTheta;
  while (g - seedLastTheta > Math.PI) g -= 2 * Math.PI;
  while (g - seedLastTheta < -Math.PI) g += 2 * Math.PI;
  return g;
}

// Populate v, delta, dt on each seed waypoint from finite differences.
// The LM loop will refine these; this just gives a feasible starting point
// so the dynamics residuals don't begin at huge values.
//
//   v_i  = signed cruise speed for the segment (positive forward, negative
//          reverse; zero at cusp indices).
//   δ_i  = atan(L · κ) where κ = Δθ / Δs locally. Clamped to ±δ_max.
//   Δt_i = local arc length / |v|. Clamped to [DT_MIN, DT_MAX].
const V_INIT_FRACTION = 0.7;
const DT_MIN = 0.02;
const DT_MAX = 1.5;
const V_EPS = 0.05;

export function initializeKinematicSeed(seed, vehicleSpec, cuspMask) {
  const N = seed.length;
  const L = vehicleSpec.wheelbase;
  const deltaMax = vehicleSpec.deltaMax;
  const vMaxFwd = (vehicleSpec.vMaxFwd ?? 1.5) * V_INIT_FRACTION;
  const vMaxRev = (vehicleSpec.vMaxRev ?? 1.0) * V_INIT_FRACTION;

  for (let i = 0; i < N; i++) {
    const wp = seed[i];

    // Cruise speed by direction. Zero at cusps and endpoints (start, goal).
    let vCruise;
    if (cuspMask[i] || i === 0 || i === N - 1) {
      vCruise = 0;
    } else {
      vCruise = wp.direction > 0 ? vMaxFwd : -vMaxRev;
    }
    wp.v = vCruise;

    // Steering from local heading change (centered finite difference).
    // Ackermann: θ' = v · tan(δ) / L  ⇒  tan(δ) = sign(v) · L · (dθ/ds).
    // Path arc length `ds` is always positive, so the direction sign must
    // be applied explicitly — for reverse motion (`wp.direction < 0`) the
    // steering angle is the NEGATIVE of what path-curvature alone implies.
    // Earlier this factor was missing and the seed produced sign-flipped δ
    // on every reverse waypoint, which the optimiser's seed-anchor (W_reg)
    // then preserved. Visually the front wheels showed the wrong steer
    // direction while the body rotated correctly — the classic
    // "yaw-without-steering" / rear-axle-pivot drift artefact.
    if (i > 0 && i < N - 1) {
      const a = seed[i - 1];
      const b = seed[i + 1];
      const dx = b.x - a.x;
      const dz = b.z - a.z;
      const ds = Math.hypot(dx, dz);
      const dth = b.theta - a.theta; // unwrapped, so safe
      const kappa = ds > 1e-6 ? dth / ds : 0;
      const dirSign = wp.direction >= 0 ? 1 : -1;
      let d = Math.atan(L * dirSign * kappa);
      if (d > deltaMax) d = deltaMax;
      if (d < -deltaMax) d = -deltaMax;
      wp.delta = d;
    } else {
      wp.delta = 0;
    }

    // Δt from spacing / |v|. For cusp waypoints (v=0) we still need a
    // sensible Δt to the next waypoint — use neighbours' average speed.
    if (i < N - 1) {
      const next = seed[i + 1];
      const dx = next.x - wp.x;
      const dz = next.z - wp.z;
      const ds = Math.hypot(dx, dz);
      const vRef = Math.max(
        Math.abs(vCruise),
        Math.abs(next.v ?? 0),
        Math.abs(wp.direction > 0 ? vMaxFwd : -vMaxRev),
        V_EPS,
      );
      let dt = ds / vRef;
      if (dt < DT_MIN) dt = DT_MIN;
      if (dt > DT_MAX) dt = DT_MAX;
      wp.dt = dt;
    } else {
      wp.dt = 0;
    }
  }
}

// Boolean mask: true at every waypoint that lies on a forward↔reverse
// boundary. Both sides of each cusp are marked because subsampleForOptimizer
// keeps them as adjacent waypoints (they're co-located in space).
export function getCuspMask(seed) {
  const mask = new Array(seed.length).fill(false);
  for (let i = 1; i < seed.length; i++) {
    if (seed[i].direction !== seed[i - 1].direction) {
      mask[i - 1] = true;
      mask[i] = true;
    }
  }
  return mask;
}
