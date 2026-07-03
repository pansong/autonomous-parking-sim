// Phase 2 + Phase 3 residual + Jacobian assembly.
//
// Residual blocks (in the order they're written into r):
//
//   Phase 1 (geometry-only):
//     1. Cartesian Laplacian — x, z       (2 · (N-2))
//     2. Heading Laplacian — θ            (N-2)
//     3. Start anchor x, z, θ             (3)
//     4. Goal anchor  x, z, θ             (3)
//     5. Warm-start regularizer           (3·N — x, z, θ only)
//
//   Phase 2 (kinematics + time):
//     6. Trapezoidal dynamics — x, z, θ   (3·(N-1))
//     7. Endpoint v=0, δ=0 anchors        (4)
//     8. Cusp v=0 anchors                 (#interior cusps)
//     9. Accel, jerk, steer rate, κ       (smoothness, ~4N)
//    10. Time minimization √Δt            (N-1)
//    11. Box hinges δ, Δt, v              (≈6N)
//
//   Phase 3 (obstacle avoidance):
//    12. Obstacle SDF clearance           (N)  — between κ and time
//
// Convention: residual coefficients are user-facing weights; the cost
// squares them. So `w_smooth = 1.0` makes a Laplacian residual contribute
// `(Δx)²` to the cost.

import { idx, IX_X, IX_Z, IX_TH, IX_V, IX_D, IX_DT, STRIDE } from './decision.js';

// Smoothness divisor floor: prevents ∂(1/Δt)/∂Δt from blowing up as Δt → 0.
// Use `(Δt + DT_EPS)` as the divisor — smooth, monotone, easy to differentiate.
const DT_EPS = 0.05;

// Box bounds. δ_max is per-call (vehicle.deltaMax); these are the rest.
const DT_MIN = 0.02;
const DT_MAX = 1.5;
// Minimum |v| on interior non-cusp waypoints. Anchors `v` away from a
// degenerate "stationary but rotating" state. The trapezoidal dynamics
// link is `Δs ≈ avg(v)·Δt`, so if `v` is allowed to approach zero
// arbitrarily mid-path the optimiser can satisfy the smoothness /
// curvature soft-costs by collapsing `v` while the path still carries
// `Δs ≈ 6 cm` per segment — the tracker then lerps pose at the visible
// rate but reports `v ≈ 0.03 m/s` and the body **appears to pivot**
// in place (the perpendicular goal approach was the visible case). At
// 0.05 m/s the floor was too soft to prevent this — the box hinge cost
// `W_BOX_V·(V_EPS−v)` was net cheaper than the curvature cost the
// honest `v` would have paid. 0.15 m/s ≈ 0.54 km/h is "obvious slow
// crawl" speed; it forces `|v|·Δt ≥ 5.7 cm` for `Δt ≤ 0.38 s`, which
// is at the actual sample spacing scale, so spatial and reported motion
// stay consistent. Endpoints (`v = 0` anchor) are exempt.
const V_EPS = 0.15;

// Box-hinge weights (Phase 2). Hinge residual = max(0, x − x_max) etc.;
// squaring in the cost gives a smooth quadratic penalty that pulls
// iterates back inside the feasible region.
//
// The steering-lock bound (δ_max) is a HARD physical limit — the front
// wheels physically cannot exceed it — so its weight is matched to the
// endpoint/cusp anchors (1e6).
//
// The v box hinge enforces both magnitude (|v| ≤ vMax) AND **sign**
// (`v` ∈ [+V_EPS, vMaxFwd] when direction = +1, mirrored for reverse) —
// i.e. `sign(v) == sign(direction)`. At `W_BOX_V = 1e3` this was 100×
// weaker than `W_DYN = 1e5`, and the optimiser silently flipped `v`'s
// sign at low-speed segments to relieve the (x, z) dynamics link: an
// Ackermann (v, δ) pair has redundant curvature `κ = v·tan(δ)/L`, so
// `(v, δ)` and `(−v, −δ)` produce the same θ-evolution, and LM chose
// whichever local-cost path was cheaper. Result: a real vehicle following
// the output's (v, δ) signal would not track the planned (x, z, θ) —
// integrated drift up to 55 cm over a 30 s manoeuvre. `W_BOX_V = 1e5`
// now (matched to `W_DYN`).
//
// `W_BOX_DT` stays at 1e3 (comfort cap on segment duration; the LM
// smoother can ride along it without visible artefacts).
const W_BOX_DELTA = 1e6;
const W_BOX_DT = 1e3;
const W_BOX_V = 1e5;

// Hard equality anchor weight (cusps + endpoint v/δ).
const W_CUSP = 1e6;

// Trapezoidal-dynamics weight. The integration link
//   x_{i+1} = x_i + 0.5·Δt·(v_i·cos θ_i + v_{i+1}·cos θ_{i+1})  (and z, θ versions)
// is a HARD physical constraint (an Ackermann vehicle can't move between
// poses except along an arc consistent with v and δ). Earlier this was 100,
// ~10× weaker than the box bounds, and the LM smoother would drift pose
// between waypoints — producing path segments that imply curvature far above
// 1/R_min (audit showed worst implied R = 0.91 m, ~25 % of segments above
// κ_max). Bumped to 1e4 so dynamics dominates smoothness/time/curvature
// soft costs and the output is genuinely executable by an Ackermann car.
const W_DYN = 1e5;

// Total residual count for Phase 2 + Phase 3. Interior cusps each
// contribute a v=0 anchor; v box-hinges always emit 2 rows per waypoint
// (zeroed for cusps and endpoints) so the row layout is constant given N.
// Each cusp PAIR (adjacent waypoints with opposing direction) also gets a
// pose-continuity anchor (x, z, θ) — without it the optimiser drifts the
// two co-located cusp samples apart by ≲ 2 cm + ≲ 1.5°, which renders as
// the body yawing across the gear-change dwell (visible "rear-axle pivot").
// The Phase 3 obstacle block adds N rows.
export function residualCount(N, cuspMask, directions) {
  let interiorCusps = 0;
  for (let i = 1; i < N - 1; i++) if (cuspMask[i]) interiorCusps++;
  let cuspPairs = 0;
  if (directions) {
    for (let i = 1; i < N; i++) if (directions[i] !== directions[i - 1]) cuspPairs++;
  }
  return (
    3 * (N - 2)              // Phase 1: Laplacians (x, z, θ)
    + 6                      // start + goal anchor (x, z, θ each)
    + 3 * N                  // regularizer (x, z, θ only)
    + 4                      // start v, start δ, goal v, goal δ
    + interiorCusps          // cusp v=0 anchors
    + 3 * cuspPairs          // cusp pose-continuity anchors (x, z, θ per pair)
    + 3 * (N - 1)            // trapezoidal dynamics
    + (N - 1)                // accel
    + (N - 2)                // jerk
    + (N - 1)                // steering rate
    + N                      // curvature
    + (N - 1)                // path-curvature cap (geometry-implied δ ≤ δ_max)
    + (N - 2)                // path-curvature rate (continuity / slew feasibility)
    + N                      // obstacle (Phase 3)
    + (N - 1)                // time
    + 2 * N                  // box hinge δ
    + 2 * (N - 1)            // box hinge Δt
    + 2 * N                  // box hinge v (always emitted)
    + 2 * (N - 1)            // SW-angle rate cap (smooth hinge, two-sided)
  );
}

// Path-implied steering angle δ_path = atan(dir·L·Δθ/Δs) for the segment
// (i → j), with its gradient w.r.t. the six pose vars and the chord length ds.
// This is the GEOMETRY-derived quantity `pathInfeasibleKappa` (main.js) rejects
// on — penalizing it directly (the two blocks below) closes the soft-trap
// "over-lock leak" that the δ-variable box (W_BOX_DELTA) structurally can't
// see (the trap residual ties geometry↔(v,δ) only softly). Returns null for a
// degenerate/cusp segment (ds≈0). Δθ is wrapped to (−π, π] like
// `pathInfeasibleKappa`; per-segment Δθ is always small so this is safe.
function pathDelta(xi, zi, thi, xj, zj, thj, dir, L) {
  const dx = xj - xi;
  const dz = zj - zi;
  let dth = thj - thi;
  while (dth > Math.PI) dth -= 2 * Math.PI;
  while (dth < -Math.PI) dth += 2 * Math.PI;
  const ds2 = dx * dx + dz * dz;
  const ds = Math.sqrt(ds2);
  if (ds < 1e-6) return null;
  const u = (dir * L * dth) / ds;
  const d = Math.atan(u);
  const dddu = 1 / (1 + u * u);
  const ds3 = ds2 * ds;
  const gx = dddu * (-dir * L * dth * dx / ds3); // ∂δ/∂Δx
  const gz = dddu * (-dir * L * dth * dz / ds3); // ∂δ/∂Δz
  const gth = dddu * ((dir * L) / ds);           // ∂δ/∂Δθ
  // ∂/∂(xi,zi,thi) = −∂/∂Δ ; ∂/∂(xj,zj,thj) = +∂/∂Δ
  return { d, ds, gxi: -gx, gzi: -gz, gthi: -gth, gxj: gx, gzj: gz, gthj: gth };
}

// Fill r and J for the Phase 2 cost. ctx holds N, n, m, start, goal,
// seedFlat (the packed seed used by the regularizer), cuspMask, vehicle.
export function residualsAndJacobian(X, weights, ctx, r, J) {
  const N = ctx.N;
  const n = ctx.n;
  const Xseed = ctx.seedFlat;
  const start = ctx.start;
  const goal = ctx.goal;
  const cuspMask = ctx.cuspMask;
  const directions = ctx.directions;
  const vehicle = ctx.vehicle;
  const L = vehicle.wheelbase;
  const deltaMax = vehicle.deltaMax;
  const vMaxFwd = vehicle.vMaxFwd;
  const vMaxRev = vehicle.vMaxRev;

  const w_smooth = weights.w_smooth;
  const w_th = weights.w_th;
  const w_reg = weights.w_reg;
  const W_start = weights.W_start;
  const W_goal = weights.W_goal;
  const w_a = weights.w_a;
  const w_j = weights.w_j;
  const w_sr = weights.w_sr;
  const w_kappa = weights.w_kappa;
  const w_T = weights.w_T;
  // Steering-wheel rate cap (rad/s, applied as i_sw * |dδ/dt|). When the
  // weight or cap is undefined or non-positive, the hinge stays inactive
  // (sw_rate_cap = +∞).
  const i_sw = vehicle.steeringRatio ?? 1;
  const sw_rate_cap = Number.isFinite(weights.sw_rate_cap) && weights.sw_rate_cap > 0
    ? weights.sw_rate_cap
    : Infinity;
  // Path-curvature limit weights (designed limits, item: continuous-curvature
  // optimizer). W_CURV_CAP is W_DYN-class so the geometry-implied δ stays
  // within the hard lock (closes the over-lock leak → `pathInfeasibleKappa`
  // accepts); W_CURV_RATE bounds the change in δ_path between segments so the
  // planned steering is continuous + slew-feasible (lets the tracker steer
  // while moving). Tunable from the call site (0 disables, e.g. for A/B).
  const W_CURV_CAP = weights.W_curvCap ?? 1e5;
  const W_CURV_RATE = weights.W_curvRate ?? 1e4;
  const maxDeltaRateRW = sw_rate_cap !== Infinity ? sw_rate_cap / i_sw : Infinity;
  const vRef = Math.max(vMaxFwd, 0.1);
  const kappaRateMax = maxDeltaRateRW !== Infinity ? maxDeltaRateRW / vRef : Infinity;

  // Zero the Jacobian.
  J.fill(0, 0, ctx.m * n);

  let row = 0;

  // ============================================================
  // PHASE 1 RESIDUALS
  // ============================================================

  // ---- Cartesian Laplacian — x ----
  for (let i = 1; i < N - 1; i++) {
    const xi_m = X[idx(i - 1, IX_X)];
    const xi   = X[idx(i,     IX_X)];
    const xi_p = X[idx(i + 1, IX_X)];
    r[row] = w_smooth * (xi_m - 2 * xi + xi_p);
    const off = row * n;
    J[off + idx(i - 1, IX_X)] =  w_smooth;
    J[off + idx(i,     IX_X)] = -2 * w_smooth;
    J[off + idx(i + 1, IX_X)] =  w_smooth;
    row++;
  }
  // ---- Cartesian Laplacian — z ----
  for (let i = 1; i < N - 1; i++) {
    const zi_m = X[idx(i - 1, IX_Z)];
    const zi   = X[idx(i,     IX_Z)];
    const zi_p = X[idx(i + 1, IX_Z)];
    r[row] = w_smooth * (zi_m - 2 * zi + zi_p);
    const off = row * n;
    J[off + idx(i - 1, IX_Z)] =  w_smooth;
    J[off + idx(i,     IX_Z)] = -2 * w_smooth;
    J[off + idx(i + 1, IX_Z)] =  w_smooth;
    row++;
  }
  // ---- Heading Laplacian — θ (NO wrap; θ is unwrapped) ----
  for (let i = 1; i < N - 1; i++) {
    const ti_m = X[idx(i - 1, IX_TH)];
    const ti   = X[idx(i,     IX_TH)];
    const ti_p = X[idx(i + 1, IX_TH)];
    r[row] = w_th * (ti_m - 2 * ti + ti_p);
    const off = row * n;
    J[off + idx(i - 1, IX_TH)] =  w_th;
    J[off + idx(i,     IX_TH)] = -2 * w_th;
    J[off + idx(i + 1, IX_TH)] =  w_th;
    row++;
  }
  // ---- Start anchor (x, z, θ) ----
  r[row] = W_start * (X[idx(0, IX_X)] - start.x);
  J[row * n + idx(0, IX_X)] = W_start;
  row++;
  r[row] = W_start * (X[idx(0, IX_Z)] - start.z);
  J[row * n + idx(0, IX_Z)] = W_start;
  row++;
  r[row] = W_start * (X[idx(0, IX_TH)] - start.theta);
  J[row * n + idx(0, IX_TH)] = W_start;
  row++;
  // ---- Goal anchor (x, z, θ) ----
  r[row] = W_goal * (X[idx(N - 1, IX_X)] - goal.x);
  J[row * n + idx(N - 1, IX_X)] = W_goal;
  row++;
  r[row] = W_goal * (X[idx(N - 1, IX_Z)] - goal.z);
  J[row * n + idx(N - 1, IX_Z)] = W_goal;
  row++;
  r[row] = W_goal * (X[idx(N - 1, IX_TH)] - goal.theta);
  J[row * n + idx(N - 1, IX_TH)] = W_goal;
  row++;
  // ---- Regularizer — x, z, θ only (3 per waypoint) ----
  for (let i = 0; i < N; i++) {
    for (const k of [IX_X, IX_Z, IX_TH]) {
      const j = idx(i, k);
      r[row] = w_reg * (X[j] - Xseed[j]);
      J[row * n + j] = w_reg;
      row++;
    }
  }

  // ============================================================
  // PHASE 2 RESIDUALS
  // ============================================================

  // ---- Trapezoidal dynamics ----
  // r_x(i) = x_{i+1} - x_i - 0.5·(v_i·cos θ_i + v_{i+1}·cos θ_{i+1})·Δt_i
  // (with weighting W_DYN). Same form for z (sin) and θ (tan(δ)/L).
  for (let i = 0; i < N - 1; i++) {
    const xi   = X[idx(i,     IX_X)];
    const xi_p = X[idx(i + 1, IX_X)];
    const zi   = X[idx(i,     IX_Z)];
    const zi_p = X[idx(i + 1, IX_Z)];
    const ti   = X[idx(i,     IX_TH)];
    const ti_p = X[idx(i + 1, IX_TH)];
    const vi   = X[idx(i,     IX_V)];
    const vi_p = X[idx(i + 1, IX_V)];
    const di   = X[idx(i,     IX_D)];
    const di_p = X[idx(i + 1, IX_D)];
    const dt   = X[idx(i,     IX_DT)];

    const ci = Math.cos(ti);
    const si = Math.sin(ti);
    const ci_p = Math.cos(ti_p);
    const si_p = Math.sin(ti_p);
    const tani = Math.tan(di);
    const tani_p = Math.tan(di_p);
    const sec2_i = 1 / (Math.cos(di) * Math.cos(di));
    const sec2_ip = 1 / (Math.cos(di_p) * Math.cos(di_p));

    // r_x
    const halfDt = 0.5 * dt;
    r[row] = W_DYN * (xi_p - xi - halfDt * (vi * ci + vi_p * ci_p));
    {
      const off = row * n;
      J[off + idx(i,     IX_X)]  = -W_DYN;
      J[off + idx(i + 1, IX_X)]  =  W_DYN;
      J[off + idx(i,     IX_TH)] =  W_DYN * halfDt * vi * si;     // -∂(cos)·v·-sin
      J[off + idx(i + 1, IX_TH)] =  W_DYN * halfDt * vi_p * si_p;
      J[off + idx(i,     IX_V)]  = -W_DYN * halfDt * ci;
      J[off + idx(i + 1, IX_V)]  = -W_DYN * halfDt * ci_p;
      J[off + idx(i,     IX_DT)] = -W_DYN * 0.5 * (vi * ci + vi_p * ci_p);
    }
    row++;

    // r_z
    r[row] = W_DYN * (zi_p - zi - halfDt * (vi * si + vi_p * si_p));
    {
      const off = row * n;
      J[off + idx(i,     IX_Z)]  = -W_DYN;
      J[off + idx(i + 1, IX_Z)]  =  W_DYN;
      J[off + idx(i,     IX_TH)] = -W_DYN * halfDt * vi * ci;
      J[off + idx(i + 1, IX_TH)] = -W_DYN * halfDt * vi_p * ci_p;
      J[off + idx(i,     IX_V)]  = -W_DYN * halfDt * si;
      J[off + idx(i + 1, IX_V)]  = -W_DYN * halfDt * si_p;
      J[off + idx(i,     IX_DT)] = -W_DYN * 0.5 * (vi * si + vi_p * si_p);
    }
    row++;

    // r_θ
    r[row] = W_DYN * (ti_p - ti - halfDt * ((vi / L) * tani + (vi_p / L) * tani_p));
    {
      const off = row * n;
      J[off + idx(i,     IX_TH)] = -W_DYN;
      J[off + idx(i + 1, IX_TH)] =  W_DYN;
      J[off + idx(i,     IX_V)]  = -W_DYN * halfDt * tani / L;
      J[off + idx(i + 1, IX_V)]  = -W_DYN * halfDt * tani_p / L;
      J[off + idx(i,     IX_D)]  = -W_DYN * halfDt * (vi / L) * sec2_i;
      J[off + idx(i + 1, IX_D)]  = -W_DYN * halfDt * (vi_p / L) * sec2_ip;
      J[off + idx(i,     IX_DT)] = -W_DYN * 0.5 * ((vi / L) * tani + (vi_p / L) * tani_p);
    }
    row++;
  }

  // ---- Endpoint anchors: v_0 = 0, δ_0 = 0, v_{N-1} = 0, δ_{N-1} = 0 ----
  r[row] = W_CUSP * X[idx(0, IX_V)];
  J[row * n + idx(0, IX_V)] = W_CUSP;
  row++;
  r[row] = W_CUSP * X[idx(0, IX_D)];
  J[row * n + idx(0, IX_D)] = W_CUSP;
  row++;
  r[row] = W_CUSP * X[idx(N - 1, IX_V)];
  J[row * n + idx(N - 1, IX_V)] = W_CUSP;
  row++;
  r[row] = W_CUSP * X[idx(N - 1, IX_D)];
  J[row * n + idx(N - 1, IX_D)] = W_CUSP;
  row++;

  // ---- Cusp v anchors: v_i = 0 at every cusp-flagged interior index ----
  for (let i = 1; i < N - 1; i++) {
    if (cuspMask[i]) {
      r[row] = W_CUSP * X[idx(i, IX_V)];
      J[row * n + idx(i, IX_V)] = W_CUSP;
      row++;
    }
  }

  // ---- Cusp pose-continuity: (x_i, z_i, θ_i) == (x_{i-1}, z_{i-1}, θ_{i-1}) ----
  // For each adjacent pair (i-1, i) with opposing direction, force the two
  // co-located cusp samples to stay co-located. Without this anchor the LM
  // smoother trades cusp-pose drift (≲ 2 cm, ≲ 1.5°) for relief elsewhere,
  // and the tracker — which freezes at the cusp pose during the gear-shift
  // dwell — renders the drift as the body yawing without front-wheel motion
  // (the user-visible "rear-axle pivot" / drift bug).
  for (let i = 1; i < N; i++) {
    if (directions[i] !== directions[i - 1]) {
      const off0 = row * n;
      r[row] = W_CUSP * (X[idx(i, IX_X)] - X[idx(i - 1, IX_X)]);
      J[off0 + idx(i - 1, IX_X)] = -W_CUSP;
      J[off0 + idx(i,     IX_X)] =  W_CUSP;
      row++;
      const off1 = row * n;
      r[row] = W_CUSP * (X[idx(i, IX_Z)] - X[idx(i - 1, IX_Z)]);
      J[off1 + idx(i - 1, IX_Z)] = -W_CUSP;
      J[off1 + idx(i,     IX_Z)] =  W_CUSP;
      row++;
      const off2 = row * n;
      r[row] = W_CUSP * (X[idx(i, IX_TH)] - X[idx(i - 1, IX_TH)]);
      J[off2 + idx(i - 1, IX_TH)] = -W_CUSP;
      J[off2 + idx(i,     IX_TH)] =  W_CUSP;
      row++;
    }
  }

  // ---- Acceleration: r = (v_{i+1} - v_i) / (Δt_i + DT_EPS) ----
  for (let i = 0; i < N - 1; i++) {
    const vi   = X[idx(i,     IX_V)];
    const vi_p = X[idx(i + 1, IX_V)];
    const dt   = X[idx(i,     IX_DT)];
    const denom = dt + DT_EPS;
    const dv = vi_p - vi;
    r[row] = w_a * dv / denom;
    const off = row * n;
    J[off + idx(i,     IX_V)]  = -w_a / denom;
    J[off + idx(i + 1, IX_V)]  =  w_a / denom;
    J[off + idx(i,     IX_DT)] = -w_a * dv / (denom * denom);
    row++;
  }

  // ---- Jerk: finite difference of accel ----
  // r_j(i) = a_{i+1} - a_i  with a_i = (v_{i+1} - v_i) / (Δt_i + ε)
  for (let i = 0; i < N - 2; i++) {
    const vi    = X[idx(i,     IX_V)];
    const vi_p  = X[idx(i + 1, IX_V)];
    const vi_pp = X[idx(i + 2, IX_V)];
    const dt_i   = X[idx(i,     IX_DT)];
    const dt_ip  = X[idx(i + 1, IX_DT)];
    const denom_i = dt_i + DT_EPS;
    const denom_ip = dt_ip + DT_EPS;
    const a_i  = (vi_p - vi) / denom_i;
    const a_ip = (vi_pp - vi_p) / denom_ip;
    r[row] = w_j * (a_ip - a_i);
    const off = row * n;
    J[off + idx(i,     IX_V)]  =  w_j / denom_i;                          // -∂(-vi)
    J[off + idx(i + 1, IX_V)]  = -w_j / denom_i - w_j / denom_ip;         // a_i term and a_ip term
    J[off + idx(i + 2, IX_V)]  =  w_j / denom_ip;
    J[off + idx(i,     IX_DT)] =  w_j * (vi_p - vi) / (denom_i * denom_i);    // ∂a_i/∂dt_i = -(...)/dt², r = -a_i so derivative is +.
    J[off + idx(i + 1, IX_DT)] = -w_j * (vi_pp - vi_p) / (denom_ip * denom_ip); // ∂a_ip/∂dt_{i+1}, r contains +a_ip.
    row++;
  }

  // ---- Steering rate: (δ_{i+1} - δ_i) / (Δt_i + ε) ----
  for (let i = 0; i < N - 1; i++) {
    const di   = X[idx(i,     IX_D)];
    const di_p = X[idx(i + 1, IX_D)];
    const dt   = X[idx(i,     IX_DT)];
    const denom = dt + DT_EPS;
    const dd = di_p - di;
    r[row] = w_sr * dd / denom;
    const off = row * n;
    J[off + idx(i,     IX_D)]  = -w_sr / denom;
    J[off + idx(i + 1, IX_D)]  =  w_sr / denom;
    J[off + idx(i,     IX_DT)] = -w_sr * dd / (denom * denom);
    row++;
  }

  // ---- Curvature: tan(δ_i) / L ----
  for (let i = 0; i < N; i++) {
    const di = X[idx(i, IX_D)];
    const tand = Math.tan(di);
    const sec2 = 1 / (Math.cos(di) * Math.cos(di));
    r[row] = w_kappa * tand / L;
    J[row * n + idx(i, IX_D)] = w_kappa * sec2 / L;
    row++;
  }

  // ---- Path-curvature cap (hard at nominal δ_max) ----  [N-1 rows]
  // Caps the GEOMETRY-implied steering at ±δ_max so the smoothed (x,z,θ) can't
  // imply curvature above 1/R_min — the leak that gets the optimiser rejected.
  // Cusp pairs (co-located, opposing direction) and degenerate segments emit a
  // zero row to keep the layout fixed.
  for (let i = 0; i < N - 1; i++) {
    if (directions && directions[i] !== directions[i + 1]) { r[row] = 0; row++; continue; }
    const dir = directions ? (directions[i] >= 0 ? 1 : -1) : 1;
    const pd = pathDelta(
      X[idx(i, IX_X)], X[idx(i, IX_Z)], X[idx(i, IX_TH)],
      X[idx(i + 1, IX_X)], X[idx(i + 1, IX_Z)], X[idx(i + 1, IX_TH)], dir, L);
    const ex = pd ? Math.abs(pd.d) - deltaMax : -1;
    if (pd && ex > 0 && W_CURV_CAP > 0) {
      const s = pd.d >= 0 ? 1 : -1;
      r[row] = W_CURV_CAP * ex;
      const off = row * n;
      J[off + idx(i,     IX_X)]  = W_CURV_CAP * s * pd.gxi;
      J[off + idx(i,     IX_Z)]  = W_CURV_CAP * s * pd.gzi;
      J[off + idx(i,     IX_TH)] = W_CURV_CAP * s * pd.gthi;
      J[off + idx(i + 1, IX_X)]  = W_CURV_CAP * s * pd.gxj;
      J[off + idx(i + 1, IX_Z)]  = W_CURV_CAP * s * pd.gzj;
      J[off + idx(i + 1, IX_TH)] = W_CURV_CAP * s * pd.gthj;
    } else {
      r[row] = 0;
    }
    row++;
  }

  // ---- Path-curvature rate (continuity / slew feasibility) ----  [N-2 rows]
  // Bounds |δ_path,i − δ_path,i−1| ≤ kappaRateMax · ds so the planned steering
  // is continuous and slew-rate-feasible (|dδ/dt| ≤ road-wheel rate cap at the
  // reference speed) — continuous δ is what lets the tracker steer WHILE MOVING
  // (mimicking the real APS) instead of stop-and-steering at each arc junction.
  // Inactive (zero rows) when the SW-rate cap is disabled.
  for (let i = 1; i < N - 1; i++) {
    const skip = kappaRateMax === Infinity || W_CURV_RATE <= 0 || !directions
      || directions[i - 1] !== directions[i] || directions[i] !== directions[i + 1];
    let pa = null, pb = null;
    if (!skip) {
      const dir = directions[i] >= 0 ? 1 : -1;
      pa = pathDelta(
        X[idx(i - 1, IX_X)], X[idx(i - 1, IX_Z)], X[idx(i - 1, IX_TH)],
        X[idx(i, IX_X)], X[idx(i, IX_Z)], X[idx(i, IX_TH)], dir, L);
      pb = pathDelta(
        X[idx(i, IX_X)], X[idx(i, IX_Z)], X[idx(i, IX_TH)],
        X[idx(i + 1, IX_X)], X[idx(i + 1, IX_Z)], X[idx(i + 1, IX_TH)], dir, L);
    }
    if (pa && pb) {
      const dd = pb.d - pa.d;
      const bound = kappaRateMax * 0.5 * (pa.ds + pb.ds);
      const ex = Math.abs(dd) - bound; // bound's ds-dependence treated as constant (2nd order)
      if (ex > 0) {
        const s = dd >= 0 ? 1 : -1;
        const w = W_CURV_RATE * s;
        r[row] = W_CURV_RATE * ex;
        const off = row * n;
        // dd = pb.d − pa.d ; pa spans (i−1,i), pb spans (i,i+1).
        J[off + idx(i - 1, IX_X)]  = w * (-pa.gxi);
        J[off + idx(i - 1, IX_Z)]  = w * (-pa.gzi);
        J[off + idx(i - 1, IX_TH)] = w * (-pa.gthi);
        J[off + idx(i,     IX_X)]  = w * (pb.gxi - pa.gxj);
        J[off + idx(i,     IX_Z)]  = w * (pb.gzi - pa.gzj);
        J[off + idx(i,     IX_TH)] = w * (pb.gthi - pa.gthj);
        J[off + idx(i + 1, IX_X)]  = w * (pb.gxj);
        J[off + idx(i + 1, IX_Z)]  = w * (pb.gzj);
        J[off + idx(i + 1, IX_TH)] = w * (pb.gthj);
      } else {
        r[row] = 0;
      }
    } else {
      r[row] = 0;
    }
    row++;
  }

  // ---- Obstacle (Phase 3): r = w_obs * max(0, d_safe - sceneSdf(...)) ----
  // Penalizes any waypoint whose vehicle box is closer than `d_safe` to any
  // obstacle (parked car, barrier, arena wall). Gradient pushes the path
  // away from the active obstacle continuously via the soft-min SDF.
  const sceneSdf = ctx.sceneSdf;
  const w_obs = weights.w_obs;
  const d_safe = weights.d_safe;
  if (sceneSdf && w_obs > 0 && d_safe > 0) {
    for (let i = 0; i < N; i++) {
      const xi = X[idx(i, IX_X)];
      const zi = X[idx(i, IX_Z)];
      const ti = X[idx(i, IX_TH)];
      const sdf = sceneSdf(xi, zi, ti);
      const slack = d_safe - sdf.d; // positive when too close to obstacle
      if (slack > 0) {
        r[row] = w_obs * slack;
        const off = row * n;
        // ∂(slack)/∂var = -∂sdf/∂var, so ∂r/∂var = -w_obs * ∂sdf/∂var
        J[off + idx(i, IX_X)]  = -w_obs * sdf.ddx;
        J[off + idx(i, IX_Z)]  = -w_obs * sdf.ddz;
        J[off + idx(i, IX_TH)] = -w_obs * sdf.ddtheta;
      } else {
        r[row] = 0;
      }
      row++;
    }
  } else {
    // SDF disabled or zero weight — emit zero rows so the layout matches
    // residualCount.
    for (let i = 0; i < N; i++) {
      r[row] = 0;
      row++;
    }
  }

  // ---- Time: r = √(Δt + ε) ; cost contribution = Δt + ε ≈ Δt ----
  for (let i = 0; i < N - 1; i++) {
    const dt = X[idx(i, IX_DT)];
    const root = Math.sqrt(dt + DT_EPS);
    r[row] = w_T * root;
    J[row * n + idx(i, IX_DT)] = w_T * 0.5 / root;
    row++;
  }

  // ---- Box hinge — δ ----
  // r_low(i)  = max(0, -deltaMax - δ_i)   ←  > 0 iff δ_i < -deltaMax
  // r_high(i) = max(0, δ_i - deltaMax)    ←  > 0 iff δ_i >  deltaMax
  for (let i = 0; i < N; i++) {
    const di = X[idx(i, IX_D)];
    const exLow = -deltaMax - di;
    if (exLow > 0) {
      r[row] = W_BOX_DELTA * exLow;
      J[row * n + idx(i, IX_D)] = -W_BOX_DELTA;
    } else {
      r[row] = 0;
    }
    row++;
    const exHigh = di - deltaMax;
    if (exHigh > 0) {
      r[row] = W_BOX_DELTA * exHigh;
      J[row * n + idx(i, IX_D)] = W_BOX_DELTA;
    } else {
      r[row] = 0;
    }
    row++;
  }

  // ---- Box hinge — Δt ----
  for (let i = 0; i < N - 1; i++) {
    const dt = X[idx(i, IX_DT)];
    const exLow = DT_MIN - dt;
    if (exLow > 0) {
      r[row] = W_BOX_DT * exLow;
      J[row * n + idx(i, IX_DT)] = -W_BOX_DT;
    } else {
      r[row] = 0;
    }
    row++;
    const exHigh = dt - DT_MAX;
    if (exHigh > 0) {
      r[row] = W_BOX_DT * exHigh;
      J[row * n + idx(i, IX_DT)] = W_BOX_DT;
    } else {
      r[row] = 0;
    }
    row++;
  }

  // ---- Box hinge — v on non-cusp waypoints (cusps are anchored v=0) ----
  for (let i = 0; i < N; i++) {
    if (cuspMask[i] || i === 0 || i === N - 1) {
      // No hinge here: cusps and endpoints are equality-anchored to v=0.
      // We still emit the two residuals (always zero) so the row count
      // matches `residualCount`.
      r[row] = 0;
      row++;
      r[row] = 0;
      row++;
      continue;
    }
    const vi = X[idx(i, IX_V)];
    let vMin, vMax;
    if (directions[i] > 0) {
      vMin = V_EPS;
      vMax = vMaxFwd;
    } else {
      vMin = -vMaxRev;
      vMax = -V_EPS;
    }
    const exLow = vMin - vi;
    if (exLow > 0) {
      r[row] = W_BOX_V * exLow;
      J[row * n + idx(i, IX_V)] = -W_BOX_V;
    } else {
      r[row] = 0;
    }
    row++;
    const exHigh = vi - vMax;
    if (exHigh > 0) {
      r[row] = W_BOX_V * exHigh;
      J[row * n + idx(i, IX_V)] = W_BOX_V;
    } else {
      r[row] = 0;
    }
    row++;
  }

  // ---- SW-angle rate cap: |i_sw · (δ_{i+1} − δ_i) / Δt_i| ≤ sw_rate_cap ----
  // Two-sided smooth hinge. Emits 2 rows per pair even when inactive so the
  // layout matches `residualCount`. Weight is heavier than the other box
  // hinges (1e4 vs 1e3) because the natural rate scale in rad/s (i_sw·dδ/dt
  // can be tens) is much larger than the |δ|, |Δt|, |v| residual scales; a
  // 1e3 weight plateaus under the LM relative-cost convergence criterion
  // with ~100 °/s overshoot still present.
  const W_RATE_CAP = 1e4;
  for (let i = 0; i < N - 1; i++) {
    const di    = X[idx(i,     IX_D)];
    const di_p  = X[idx(i + 1, IX_D)];
    const dt    = X[idx(i,     IX_DT)];
    const denom = dt + DT_EPS;
    const sw_rate = (i_sw * (di_p - di)) / denom;

    // Upper bound: sw_rate ≤ sw_rate_cap
    const exHi = sw_rate - sw_rate_cap;
    if (exHi > 0) {
      r[row] = W_RATE_CAP * exHi;
      const off = row * n;
      J[off + idx(i,     IX_D)]  = -W_RATE_CAP * i_sw / denom;
      J[off + idx(i + 1, IX_D)]  =  W_RATE_CAP * i_sw / denom;
      J[off + idx(i,     IX_DT)] = -W_RATE_CAP * sw_rate / denom;
    } else {
      r[row] = 0;
    }
    row++;

    // Lower bound: sw_rate ≥ −sw_rate_cap, i.e. (−sw_rate − cap) > 0
    const exLo = -sw_rate - sw_rate_cap;
    if (exLo > 0) {
      r[row] = W_RATE_CAP * exLo;
      const off = row * n;
      J[off + idx(i,     IX_D)]  =  W_RATE_CAP * i_sw / denom;
      J[off + idx(i + 1, IX_D)]  = -W_RATE_CAP * i_sw / denom;
      J[off + idx(i,     IX_DT)] =  W_RATE_CAP * sw_rate / denom;
    } else {
      r[row] = 0;
    }
    row++;
  }

  return row;
}
