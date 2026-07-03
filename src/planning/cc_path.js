// Continuous-curvature (clothoid) path module — for the gentle single-sweep park.
//
// A clothoid has curvature LINEAR in arc-length (κ = κ0 + σ·s), so the steering
// rate is BOUNDED (the wheel ramps gently to the apex and holds it there instead
// of snapping to lock — the smooth low-speed steering a clothoid yields). A
// clothoid–arc–clothoid "elementary path" (Fraichard & Scheuer, continuous-curvature
// Reeds-Shepp) turns the car gently. The output is the planner's
// {x,z,theta,direction} waypoint format, so kinematifyPath / driveOutcome / the
// feed-forward PathTracker drive it UNCHANGED — the gradual curvature → a gradual
// driven δ ramp → gentle steering, with NO controller (the #2 fix at the PATH).
//
// Perpendicular head-in (the 0-cusp single-sweep) is the first user. Parallel/angled
// (cusped) need CC-Reeds-Shepp with reversals — deferred.
import { wrapAngle } from '../kinematics/ackermann.js';

// Densify a clothoid (κ = k0 + σ·s) from (x0,z0,th0) over arc-length `len`, step `ds`.
// RK4 over the state [x,z,θ,κ] with dκ/ds=σ, dθ/ds=κ, dx/ds=cosθ, dz/ds=sinθ. Returns
// waypoints {x,z,theta,direction,kappa} INCLUDING the start point.
export function clothoid(x0, z0, th0, k0, sigma, len, ds, dir = 1) {
  const deriv = (st) => [Math.cos(st[2]), Math.sin(st[2]), st[3], sigma];
  const pts = [{ x: x0, z: z0, theta: wrapAngle(th0), direction: dir, kappa: k0 }];
  let st = [x0, z0, th0, k0];
  let s = 0;
  while (s < len - 1e-9) {
    const h = Math.min(ds, len - s);
    const a = deriv(st);
    const b = deriv(st.map((v, i) => v + 0.5 * h * a[i]));
    const c = deriv(st.map((v, i) => v + 0.5 * h * b[i]));
    const d = deriv(st.map((v, i) => v + h * c[i]));
    st = st.map((v, i) => v + (h / 6) * (a[i] + 2 * b[i] + 2 * c[i] + d[i]));
    s += h;
    pts.push({ x: st[0], z: st[1], theta: wrapAngle(st[2]), direction: dir, kappa: st[3] });
  }
  return pts;
}

// A continuous-curvature TURN of signed heading change `deltaTheta`:
// clothoid-in (κ 0→κApex) / arc (κApex) / clothoid-out (κApex→0). `kappaApex` and
// `sigma` are magnitudes (the apex curvature = 1/R_apex, and the sharpness dκ/ds that
// sets the steering rate). Built from the local frame (0,0,0). Returns { pts, exit }
// or null if the turn is too sharp for σ (the two clothoids alone would overshoot
// deltaTheta — no room for the arc).
export function ccTurn(deltaTheta, kappaApex, sigma, ds, dir = 1) {
  const turn = Math.sign(deltaTheta) || 1;
  const kA = Math.abs(kappaApex);
  const sg = Math.abs(sigma);
  const sc = kA / sg;                          // clothoid length (κ ramps 0→κApex)
  const sa = Math.abs(deltaTheta) / kA - sc;   // arc length (each clothoid turns κA·sc/2)
  if (sa < -1e-9) return null;                 // too sharp: σ can't ramp in within deltaTheta
  const saC = Math.max(0, sa);
  let pts = clothoid(0, 0, 0, 0, turn * sg, sc, ds, dir); // clothoid-in
  let e = pts[pts.length - 1];
  pts = pts.concat(clothoid(e.x, e.z, e.theta, e.kappa, 0, saC, ds, dir).slice(1)); // arc (σ=0)
  e = pts[pts.length - 1];
  pts = pts.concat(clothoid(e.x, e.z, e.theta, e.kappa, -turn * sg, sc, ds, dir).slice(1)); // clothoid-out
  e = pts[pts.length - 1];
  return { pts, exit: { x: e.x, z: e.z, theta: e.theta } };
}

// Fit a FORWARD perpendicular single-sweep: straight–ccTurn–straight from `start`
// (heading θ0) to `goal` (θ0 ± 90°), all forward (direction +1). Solves the two
// straight lengths from the position match (a 2×2 linear system; det = sin(Δθ),
// non-degenerate at ±90°). Returns the densified {x,z,theta,direction} waypoints, or
// null if the turn doesn't fit (a straight would be negative) — the caller falls back
// to the HA* path. `kappaApex` = the gentle apex curvature (1/R_apex); `sigma` = the
// clothoid sharpness (sets the steering rate → tune to a gentle ~133 dps target).
export function fitPerpSweep(start, goal, kappaApex, sigma, ds = 0.05) {
  const th0 = start.theta;
  const thg = goal.theta;
  const dth = wrapAngle(thg - th0);
  if (Math.abs(Math.abs(dth) - Math.PI / 2) > 0.35) return null; // not ~perpendicular
  const turn = ccTurn(dth, kappaApex, sigma, ds, 1);
  if (!turn) return null;
  const c0 = Math.cos(th0), s0 = Math.sin(th0);
  const cg = Math.cos(thg), sg = Math.sin(thg);
  // Turn displacement (entry→exit) expressed in world frame (rotate the local turn by θ0).
  const exW = { x: turn.exit.x * c0 - turn.exit.z * s0, z: turn.exit.x * s0 + turn.exit.z * c0 };
  // goal = start + a0·(c0,s0) + exW + a1·(cg,sg) → solve [a0,a1].
  const dx = goal.x - start.x - exW.x;
  const dz = goal.z - start.z - exW.z;
  const det = c0 * sg - cg * s0; // = sin(Δθ)
  if (Math.abs(det) < 1e-6) return null;
  const a0 = (dx * sg - dz * cg) / det;
  const a1 = (c0 * dz - s0 * dx) / det;
  if (a0 < -1e-3 || a1 < -1e-3) return null; // turn doesn't fit between start and goal
  // Assemble: straight0 (κ=0) → turn (rotated+translated to the entry) → straight1.
  let pts = clothoid(start.x, start.z, th0, 0, 0, Math.max(0, a0), ds, 1);
  const entry = pts[pts.length - 1];
  const tpts = turn.pts.map((p) => ({
    x: entry.x + p.x * c0 - p.z * s0,
    z: entry.z + p.x * s0 + p.z * c0,
    theta: wrapAngle(p.theta + th0),
    direction: 1,
    kappa: p.kappa,
  }));
  pts = pts.concat(tpts.slice(1));
  const exitW = pts[pts.length - 1];
  pts = pts.concat(clothoid(exitW.x, exitW.z, exitW.theta, 0, 0, Math.max(0, a1), ds, 1).slice(1));
  return pts;
}
