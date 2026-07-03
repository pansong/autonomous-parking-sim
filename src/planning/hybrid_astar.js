// Hybrid A* — searches a continuous SE(2) state space discretized into
// (x_grid, z_grid, theta_bin) for the closed set. Each expansion fans out
// `2 × numSteerings` motion primitives (forward + reverse × discrete
// steering angles), integrating the bicycle model and collision-checking at
// every sub-step. Heuristic = Reeds-Shepp distance to goal (admissible for
// the non-holonomic constraint, ignores obstacles).
//
// Speed-up: every K iterations, attempt a collision-free RS curve directly
// to the goal. If found, splice it onto the search path and return — this
// "analytic expansion" handles the final approach optimally.
//
// Production-grade additions vs. the textbook formulation:
//   * Configurable lattice resolution (`xyRes`, `thBins`, `primLen`,
//     `numSteerings`, `subStep`) — three preset qualities (Fast / Balanced
//     / Production) selectable from the UI.
//   * Soft cost on clearance to obstacles (`softCost(x, z, θ)`) so paths
//     prefer safer corridors, not just any free corridor.
//   * Steering-rate penalty (`steerRatePenalty * |Δδ|`) so consecutive
//     primitives don't whiplash between extreme steerings.
//   * Reverse + cusp + steering-magnitude penalties (existing).
//
// Async with periodic setTimeout yields so the loading overlay animates.

import { wrapAngle } from '../kinematics/ackermann.js';
import { planReedsSheppCollisionFree, rsDistance } from './reeds_shepp.js';

// ---- Default discretization (the "Balanced" preset) ----
const DEFAULT_XY_RES = 0.3;             // metres per cell
const DEFAULT_TH_BINS = 36;             // 10° per bin
const DEFAULT_PRIM_LEN = 0.5;           // arc length per primitive (m)
const DEFAULT_SUB_STEP = 0.10;          // sub-step for collision check (m)
const DEFAULT_NUM_STEERINGS = 7;        // odd → includes 0 (straight)

// ---- Cost weights ----
const DEFAULT_SWITCH_PENALTY = 1.5;     // cost of reversing direction (cusp)
const DEFAULT_STEER_PENALTY = 0.06;     // cost per non-zero-steer primitive
const DEFAULT_STEER_RATE_PENALTY = 0.20; // cost ∝ |Δδ| between primitives
const REVERSE_FACTOR = 1.3;             // reverse motion costs 30% more

// ---- Search bounds ----
const ANALYTIC_EVERY = 6;
const YIELD_EVERY = 60;
const MAX_ITER_DEFAULT = 6000;

// ---------------------------------------------------------------------------
// Min-heap
// ---------------------------------------------------------------------------
class MinHeap {
  constructor() {
    this.h = [];
  }
  size() {
    return this.h.length;
  }
  push(v) {
    this.h.push(v);
    let i = this.h.length - 1;
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (this.h[p].f <= this.h[i].f) break;
      const tmp = this.h[p];
      this.h[p] = this.h[i];
      this.h[i] = tmp;
      i = p;
    }
  }
  pop() {
    const top = this.h[0];
    const last = this.h.pop();
    if (this.h.length > 0) {
      this.h[0] = last;
      let i = 0;
      const n = this.h.length;
      while (true) {
        const l = 2 * i + 1;
        const r = 2 * i + 2;
        let s = i;
        if (l < n && this.h[l].f < this.h[s].f) s = l;
        if (r < n && this.h[r].f < this.h[s].f) s = r;
        if (s === i) break;
        const tmp = this.h[s];
        this.h[s] = this.h[i];
        this.h[i] = tmp;
        i = s;
      }
    }
    return top;
  }
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------
function makeStateKey(xyRes, thRes, thBins) {
  return (x, z, theta) => {
    const xi = Math.round(x / xyRes);
    const zi = Math.round(z / xyRes);
    const tnorm = wrapAngle(theta) + Math.PI;
    let ti = Math.floor(tnorm / thRes);
    ti = ((ti % thBins) + thBins) % thBins;
    return `${xi}|${zi}|${ti}`;
  };
}

function applyPrimitive(state, dir, delta, L, totalLen, isFree, subStep) {
  const N = Math.max(1, Math.ceil(totalLen / subStep));
  const ds = (totalLen / N) * dir;
  let x = state.x;
  let z = state.z;
  let theta = state.theta;
  const points = new Array(N);
  for (let i = 0; i < N; i++) {
    x += ds * Math.cos(theta);
    z += ds * Math.sin(theta);
    theta = wrapAngle(theta + (ds / L) * Math.tan(delta));
    if (!isFree(x, z, theta)) return null;
    points[i] = { x, z, theta, direction: dir };
  }
  return { x, z, theta, points };
}

function reconstructPath(node) {
  const segs = [];
  let cur = node;
  while (cur && cur.prim) {
    segs.push(cur.prim.points);
    cur = cur.parent;
  }
  segs.reverse();
  const flat = [];
  for (let i = 0; i < segs.length; i++) {
    const s = segs[i];
    for (let j = 0; j < s.length; j++) flat.push(s[j]);
  }
  return flat;
}

function atGoal(state, goal, tolXY, tolYaw) {
  const dx = state.x - goal.x;
  const dz = state.z - goal.z;
  if (dx * dx + dz * dz > tolXY * tolXY) return false;
  if (Math.abs(wrapAngle(state.theta - goal.theta)) > tolYaw) return false;
  return true;
}

// Count forward↔reverse transitions in a waypoint array. Used to apply
// the user's hard cusp cap to RS analytic-expansion candidates — RS
// returns the globally shortest curve, which may use more direction
// changes than the budget allows.
function countCusps(waypoints) {
  if (!waypoints || waypoints.length < 2) return 0;
  let n = 0;
  for (let i = 1; i < waypoints.length; i++) {
    if (waypoints[i].direction !== waypoints[i - 1].direction) n++;
  }
  return n;
}

function yieldNow() {
  return new Promise((r) => setTimeout(r, 0));
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------
//
// start, goal: { x, z, theta }
// kappa: 1 / R_min (max curvature, per meter)
// isFree(x, z, theta): hard-constraint collision predicate
// opts:
//   wheelbase, maxSteer       — vehicle params (required)
//   goalTolXY, goalTolYaw     — goal tolerance (m / rad)
//   maxIterations             — search budget
//   onProgress(iter, closed)  — called every YIELD_EVERY iterations
//
//   xyRes, thBins, primLen,   — lattice + primitive discretization
//   numSteerings, subStep
//   switchPenalty             — cost of forward↔reverse cusp
//   steerPenalty              — cost per non-zero-steering primitive
//   steerRatePenalty          — cost coefficient on |Δδ| between primitives
//   softCost(x, z, theta)     — clearance soft cost (≥ 0). Optional.
//
// Returns { waypoints, length } or null.

export async function planHybridAStar(start, goal, kappa, isFree, opts = {}) {
  const L = opts.wheelbase;
  const deltaMax = opts.maxSteer;
  const goalTolXY = opts.goalTolXY ?? 0.6;
  const goalTolYaw = opts.goalTolYaw ?? (12 * Math.PI) / 180;
  const maxIter = opts.maxIterations ?? MAX_ITER_DEFAULT;
  // Hard cap on direction changes (forward↔reverse). The HUD control is
  // "Parking difficulty" and this is the literal limit it enforces. The
  // search prunes any expansion that would push a node's cumulative cusps
  // beyond this value. `Infinity` (the default) preserves prior behaviour.
  const maxCusps = Number.isFinite(opts.maxCusps) ? opts.maxCusps : Infinity;
  // Wall-clock deadline (ms). Used by the two-stage hierarchical caller
  // (`planFromPose`) to bound the FINE stage's effort on tight slots so
  // the browser doesn't hang. Coarse stage relies on `maxIter` alone.
  const timeBudgetMs = Number.isFinite(opts.timeBudgetMs) ? opts.timeBudgetMs : Infinity;
  const tStart = (typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now();
  // Cooperative abort — the caller (planFromPose) passes a predicate that turns
  // true when the plan has been superseded (resetAll bumped planGeneration).
  // Checked once per yield so a Reset / scenario / difficulty change promptly
  // cancels an in-flight search instead of letting it grind to the stage end.
  const shouldAbort = typeof opts.shouldAbort === 'function' ? opts.shouldAbort : null;
  const switchPenalty = opts.switchPenalty ?? DEFAULT_SWITCH_PENALTY;
  const steerPenalty = opts.steerPenalty ?? DEFAULT_STEER_PENALTY;
  const steerRatePenalty = opts.steerRatePenalty ?? DEFAULT_STEER_RATE_PENALTY;
  const onProgress = opts.onProgress;

  // Lattice / primitive discretization (overridable per call).
  const xyRes = opts.xyRes ?? DEFAULT_XY_RES;
  const thBins = opts.thBins ?? DEFAULT_TH_BINS;
  const thRes = (2 * Math.PI) / thBins;
  const primLen = opts.primLen ?? DEFAULT_PRIM_LEN;
  const numSteerings = opts.numSteerings ?? DEFAULT_NUM_STEERINGS;
  const subStep = opts.subStep ?? DEFAULT_SUB_STEP;
  const softCost = typeof opts.softCost === 'function' ? opts.softCost : null;

  const stateKey = makeStateKey(xyRes, thRes, thBins);

  // Pre-compute steering angles (symmetric around 0, includes 0 if odd).
  const steerings = [];
  const half = (numSteerings - 1) / 2;
  for (let i = -half; i <= half; i++) {
    steerings.push((i / half) * deltaMax);
  }

  const open = new MinHeap();
  const closed = new Map();
  // Best-g-so-far per state cell. Used to dedup heap pushes: if a primitive
  // would land at a cell we've already queued with equal-or-better g, skip
  // the push. The RS-distance heuristic is consistent (h(a) ≤ d(a,b) + h(b)
  // for any path-feasible a→b), so once a cell is popped with some g, no
  // future push for that cell can improve on it. Without this, fine-lattice
  // searches accumulate many duplicate heap entries per cell — most of the
  // search budget then gets spent popping & discarding stale entries.
  const gBest = new Map();

  const startState = { x: start.x, z: start.z, theta: start.theta };
  const h0 = rsDistance(startState, goal, kappa);
  const startKey = stateKey(startState.x, startState.z, startState.theta);
  gBest.set(startKey, 0);
  open.push({ state: startState, g: 0, f: h0, parent: null, prim: null, cusps: 0 });

  for (let iter = 0; iter < maxIter; iter++) {
    if (open.size() === 0) return null;
    const cur = open.pop();
    const key = stateKey(cur.state.x, cur.state.z, cur.state.theta);
    if (closed.has(key)) continue;
    closed.set(key, cur);

    // Goal-pose check (try analytic stitch to land exactly on goal).
    // Only return on a SUCCESSFUL stitch — the pre-bug-fix `return` of
    // the un-stitched partial path here is what produced the "vehicle
    // parks 50 cm off the slot at a 9° tilt" behaviour on tight slots
    // (the partial ends inside the goalTol envelope but not at the
    // exact goal, and our outer goal-pose check then rejects it). When
    // the stitch fails (RS would collide), CONTINUE the search so a
    // later node may produce a clean stitch.
    if (atGoal(cur.state, goal, goalTolXY, goalTolYaw)) {
      const stitch = planReedsSheppCollisionFree(cur.state, goal, kappa, isFree, 0.08);
      if (stitch && (cur.cusps + countCusps(stitch.waypoints)) <= maxCusps) {
        const waypoints = reconstructPath(cur);
        for (let j = 0; j < stitch.waypoints.length; j++) waypoints.push(stitch.waypoints[j]);
        return { waypoints, length: cur.g + stitch.length };
      }
      // No exact-goal stitch found from this node; keep searching.
    }

    // Analytic expansion every K iterations. Same cusp-budget filter as
    // above: the RS shortcut returns globally-shortest path which may
    // have more direction changes than the budget allows — reject those
    // and rely on the lattice search to find a within-budget alternative.
    if (iter % ANALYTIC_EVERY === 0) {
      const rs = planReedsSheppCollisionFree(cur.state, goal, kappa, isFree, 0.08);
      if (rs && (cur.cusps + countCusps(rs.waypoints)) <= maxCusps) {
        const waypoints = reconstructPath(cur);
        for (let j = 0; j < rs.waypoints.length; j++) waypoints.push(rs.waypoints[j]);
        return { waypoints, length: cur.g + rs.length };
      }
    }

    // Yield to the browser periodically. This is also where we honour
    // the wall-clock `timeBudgetMs` for the hierarchical fine stage —
    // checking once per yield (every 60 iterations) is cheap and gives
    // the user a tight bound on responsiveness.
    if (iter % YIELD_EVERY === 0) {
      if (shouldAbort && shouldAbort()) return null; // superseded by a reset/replan
      if (timeBudgetMs !== Infinity) {
        const tNow = (typeof performance !== 'undefined' && performance.now) ? performance.now() : Date.now();
        if (tNow - tStart > timeBudgetMs) return null;
      }
      if (onProgress) onProgress(iter, closed.size);
      await yieldNow();
    }

    // Expand 2 × numSteerings motion primitives.
    for (let dirIdx = 0; dirIdx < 2; dirIdx++) {
      const dir = dirIdx === 0 ? 1 : -1;
      // Hard cusp cap: if this primitive would push the cumulative cusps
      // past the user's `maxCusps`, skip the entire steering family for
      // this direction. The cost-based `switchPenalty` still applies on
      // accepted cusps as a tie-breaker.
      const isCusp = cur.prim && cur.prim.dir !== dir;
      const cuspsNext = (cur.cusps ?? 0) + (isCusp ? 1 : 0);
      if (cuspsNext > maxCusps) continue;
      for (let s = 0; s < steerings.length; s++) {
        const delta = steerings[s];
        const r = applyPrimitive(cur.state, dir, delta, L, primLen, isFree, subStep);
        if (!r) continue;
        const nKey = stateKey(r.x, r.z, r.theta);
        if (closed.has(nKey)) continue;

        // -------------------------- Cost stack --------------------------
        // Base: arc length (reverse motion costs more).
        let cost = primLen;
        if (dir < 0) cost *= REVERSE_FACTOR;
        // Penalty for using non-zero steering at all.
        if (Math.abs(delta) > 1e-3) cost += steerPenalty;
        // Penalty for switching travel direction (forward ↔ reverse cusp).
        if (isCusp) cost += switchPenalty;
        // Penalty for changing steering between consecutive primitives —
        // pushes the search toward smoother (lower steering-rate) paths.
        if (cur.prim) {
          const dDelta = Math.abs(delta - cur.prim.delta);
          if (dDelta > 1e-4) cost += steerRatePenalty * dDelta;
        }
        // Soft cost based on clearance to nearest obstacle. Sampled at the
        // primitive's endpoint — cheap and good enough for path shaping.
        if (softCost) cost += softCost(r.x, r.z, r.theta) * primLen;

        const g = cur.g + cost;

        // Dedup at push: skip if we already have a queued entry for this
        // cell with equal-or-better g.
        const existingG = gBest.get(nKey);
        if (existingG !== undefined && existingG <= g) continue;
        gBest.set(nKey, g);

        const h = rsDistance({ x: r.x, z: r.z, theta: r.theta }, goal, kappa);
        if (!Number.isFinite(h)) continue;

        open.push({
          state: { x: r.x, z: r.z, theta: r.theta },
          g,
          f: g + h,
          parent: cur,
          prim: { dir, delta, points: r.points },
          cusps: cuspsNext,
        });
      }
    }
  }
  return null;
}
