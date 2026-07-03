// Reeds-Shepp paths.
//
// A Reeds-Shepp path is the shortest path between two SE(2) configurations
// for a car with bounded turning radius that may move forward AND backward.
// The optimal path is one of a finite family of "words" composed of arcs
// (Left, Right) and straight segments (Straight), with possible direction
// switches between segments.
//
// We implement the canonical CSC, CCC and CCSC families plus their symmetry
// variants (timeflip, reflect, both) — 32 candidates total. For typical
// parking maneuvers (start and goal within ~10 m) this set suffices.
//
// Attribution:
//   This module is a JavaScript port/derivation of the Reeds-Shepp planner in
//   AtsushiSakai/PythonRobotics (reeds_shepp_path_planning.py), used under the
//   MIT License (Copyright (c) 2016-2021 Atsushi Sakai and contributors). The
//   full upstream license text is reproduced in THIRD-PARTY-NOTICES.md.
//   Algorithm: Reeds & Shepp, "Optimal paths for a car that goes both forwards
//   and backwards" (1990).
//
// Coordinate system: planar (x, z) with heading theta measured from +X toward
// +Z. The planner takes (x, y, phi) where y maps to z and phi maps to theta.

const PI = Math.PI;
const TWOPI = 2 * PI;

function pi2pi(a) {
  let r = a;
  while (r > PI) r -= TWOPI;
  while (r < -PI) r += TWOPI;
  return r;
}

function polar(x, y) {
  return { r: Math.hypot(x, y), theta: Math.atan2(y, x) };
}

// ---------------------------------------------------------------------------
// Base path families. Each returns { ok, t, u, v } in normalized units
// (turning radius = 1). Values t, u, v are signed segment lengths.
// ---------------------------------------------------------------------------

function LSL(x, y, phi) {
  const { r: u, theta: t } = polar(x - Math.sin(phi), y - 1 + Math.cos(phi));
  if (t >= 0) {
    const v = pi2pi(phi - t);
    if (v >= 0) return { ok: true, t, u, v };
  }
  return { ok: false };
}

function LSR(x, y, phi) {
  const { r: u1, theta: t1 } = polar(x + Math.sin(phi), y - 1 - Math.cos(phi));
  const u1sq = u1 * u1;
  if (u1sq >= 4) {
    const u = Math.sqrt(u1sq - 4);
    const theta = Math.atan2(2, u);
    const t = pi2pi(t1 + theta);
    const v = pi2pi(t - phi);
    if (t >= 0 && v >= 0) return { ok: true, t, u, v };
  }
  return { ok: false };
}

function LRL(x, y, phi) {
  const { r: u1, theta: t1 } = polar(x - Math.sin(phi), y - 1 + Math.cos(phi));
  if (u1 <= 4) {
    const u = -2 * Math.asin(0.25 * u1);
    const t = pi2pi(t1 + 0.5 * u + PI);
    const v = pi2pi(phi - t + u);
    if (t >= 0 && u <= 0) return { ok: true, t, u, v };
  }
  return { ok: false };
}

// ---------------------------------------------------------------------------
// Apply symmetries and collect candidates.
// ---------------------------------------------------------------------------

function setPath(paths, lengths, types) {
  const total = lengths.reduce((s, l) => s + Math.abs(l), 0);
  // Avoid duplicates / degenerate paths.
  for (let i = 0; i < paths.length; i++) {
    const p = paths[i];
    if (
      sameTypes(p.types, types) &&
      Math.abs(p.length - total) < 0.01 &&
      Math.abs(p.lengths[0] - lengths[0]) < 0.01
    ) {
      return paths;
    }
  }
  if (total < 0.01) return paths;
  paths.push({ lengths: lengths.slice(), types: types.slice(), length: total });
  return paths;
}

function sameTypes(a, b) {
  if (a.length !== b.length) return false;
  for (let i = 0; i < a.length; i++) if (a[i] !== b[i]) return false;
  return true;
}

function CSC(x, y, phi, paths) {
  let r;
  // LSL family
  r = LSL(x, y, phi);
  if (r.ok) paths = setPath(paths, [r.t, r.u, r.v], ['L', 'S', 'L']);
  r = LSL(-x, y, -phi); // timeflip
  if (r.ok) paths = setPath(paths, [-r.t, -r.u, -r.v], ['L', 'S', 'L']);
  r = LSL(x, -y, -phi); // reflect
  if (r.ok) paths = setPath(paths, [r.t, r.u, r.v], ['R', 'S', 'R']);
  r = LSL(-x, -y, phi); // timeflip + reflect
  if (r.ok) paths = setPath(paths, [-r.t, -r.u, -r.v], ['R', 'S', 'R']);
  // LSR family
  r = LSR(x, y, phi);
  if (r.ok) paths = setPath(paths, [r.t, r.u, r.v], ['L', 'S', 'R']);
  r = LSR(-x, y, -phi);
  if (r.ok) paths = setPath(paths, [-r.t, -r.u, -r.v], ['L', 'S', 'R']);
  r = LSR(x, -y, -phi);
  if (r.ok) paths = setPath(paths, [r.t, r.u, r.v], ['R', 'S', 'L']);
  r = LSR(-x, -y, phi);
  if (r.ok) paths = setPath(paths, [-r.t, -r.u, -r.v], ['R', 'S', 'L']);
  return paths;
}

function CCC(x, y, phi, paths) {
  let r;
  // forward
  r = LRL(x, y, phi);
  if (r.ok) paths = setPath(paths, [r.t, r.u, r.v], ['L', 'R', 'L']);
  r = LRL(-x, y, -phi);
  if (r.ok) paths = setPath(paths, [-r.t, -r.u, -r.v], ['L', 'R', 'L']);
  r = LRL(x, -y, -phi);
  if (r.ok) paths = setPath(paths, [r.t, r.u, r.v], ['R', 'L', 'R']);
  r = LRL(-x, -y, phi);
  if (r.ok) paths = setPath(paths, [-r.t, -r.u, -r.v], ['R', 'L', 'R']);
  // backwards (start/goal swap variant)
  const xb = x * Math.cos(phi) + y * Math.sin(phi);
  const yb = x * Math.sin(phi) - y * Math.cos(phi);
  r = LRL(xb, yb, phi);
  if (r.ok) paths = setPath(paths, [r.v, r.u, r.t], ['L', 'R', 'L']);
  r = LRL(-xb, yb, -phi);
  if (r.ok) paths = setPath(paths, [-r.v, -r.u, -r.t], ['L', 'R', 'L']);
  r = LRL(xb, -yb, -phi);
  if (r.ok) paths = setPath(paths, [r.v, r.u, r.t], ['R', 'L', 'R']);
  r = LRL(-xb, -yb, phi);
  if (r.ok) paths = setPath(paths, [-r.v, -r.u, -r.t], ['R', 'L', 'R']);
  return paths;
}

// ---------------------------------------------------------------------------
// CCSC family (Curve-Curve-Straight-Curve, 4 segments). The middle "C" arc
// is fixed at ±π/2 — the cusp angle — and the outer C and final C contain
// the configuration's free angles. Adds 16 candidate words that handle
// "drive past, then reverse-arc into" maneuvers needed for back-in parking.
// ---------------------------------------------------------------------------

// Forward L arc, reverse R arc (π/2), reverse S, reverse L arc.
function LRSL(x, y, phi) {
  const xi = x - Math.sin(phi);
  const eta = y - 1 + Math.cos(phi);
  const { r: rho, theta } = polar(xi, eta);
  if (rho >= 2) {
    const r = Math.sqrt(rho * rho - 4);
    const u = 2 - r;
    const t = pi2pi(theta + Math.atan2(r, -2));
    const v = pi2pi(phi - 0.5 * PI - t);
    if (t >= 0 && u <= 0 && v <= 0) return { ok: true, t, u, v };
  }
  return { ok: false };
}

// Forward L arc, reverse R arc (π/2), reverse S, reverse R arc.
function LRSR(x, y, phi) {
  const xi = x + Math.sin(phi);
  const eta = y - 1 - Math.cos(phi);
  const { r: rho, theta } = polar(-eta, xi);
  if (rho >= 2) {
    const t = theta;
    const u = 2 - rho;
    const v = pi2pi(t + 0.5 * PI - phi);
    if (t >= 0 && u <= 0 && v <= 0) return { ok: true, t, u, v };
  }
  return { ok: false };
}

function CCSC(x, y, phi, paths) {
  const HP = 0.5 * PI;
  let r;
  // ---- LRSL family (forward) ----
  r = LRSL(x, y, phi);
  if (r.ok) paths = setPath(paths, [r.t, -HP, r.u, r.v], ['L', 'R', 'S', 'L']);
  r = LRSL(-x, y, -phi);
  if (r.ok) paths = setPath(paths, [-r.t, HP, -r.u, -r.v], ['L', 'R', 'S', 'L']);
  r = LRSL(x, -y, -phi);
  if (r.ok) paths = setPath(paths, [r.t, -HP, r.u, r.v], ['R', 'L', 'S', 'R']);
  r = LRSL(-x, -y, phi);
  if (r.ok) paths = setPath(paths, [-r.t, HP, -r.u, -r.v], ['R', 'L', 'S', 'R']);

  // ---- LRSR family (forward) ----
  r = LRSR(x, y, phi);
  if (r.ok) paths = setPath(paths, [r.t, -HP, r.u, r.v], ['L', 'R', 'S', 'R']);
  r = LRSR(-x, y, -phi);
  if (r.ok) paths = setPath(paths, [-r.t, HP, -r.u, -r.v], ['L', 'R', 'S', 'R']);
  r = LRSR(x, -y, -phi);
  if (r.ok) paths = setPath(paths, [r.t, -HP, r.u, r.v], ['R', 'L', 'S', 'L']);
  r = LRSR(-x, -y, phi);
  if (r.ok) paths = setPath(paths, [-r.t, HP, -r.u, -r.v], ['R', 'L', 'S', 'L']);

  // ---- Backwards variants (start/goal swap): permute segment order ----
  const xb = x * Math.cos(phi) + y * Math.sin(phi);
  const yb = x * Math.sin(phi) - y * Math.cos(phi);

  r = LRSL(xb, yb, phi);
  if (r.ok) paths = setPath(paths, [r.v, r.u, -HP, r.t], ['L', 'S', 'R', 'L']);
  r = LRSL(-xb, yb, -phi);
  if (r.ok) paths = setPath(paths, [-r.v, -r.u, HP, -r.t], ['L', 'S', 'R', 'L']);
  r = LRSL(xb, -yb, -phi);
  if (r.ok) paths = setPath(paths, [r.v, r.u, -HP, r.t], ['R', 'S', 'L', 'R']);
  r = LRSL(-xb, -yb, phi);
  if (r.ok) paths = setPath(paths, [-r.v, -r.u, HP, -r.t], ['R', 'S', 'L', 'R']);

  r = LRSR(xb, yb, phi);
  if (r.ok) paths = setPath(paths, [r.v, r.u, -HP, r.t], ['R', 'S', 'R', 'L']);
  r = LRSR(-xb, yb, -phi);
  if (r.ok) paths = setPath(paths, [-r.v, -r.u, HP, -r.t], ['R', 'S', 'R', 'L']);
  r = LRSR(xb, -yb, -phi);
  if (r.ok) paths = setPath(paths, [r.v, r.u, -HP, r.t], ['L', 'S', 'L', 'R']);
  r = LRSR(-xb, -yb, phi);
  if (r.ok) paths = setPath(paths, [-r.v, -r.u, HP, -r.t], ['L', 'S', 'L', 'R']);

  return paths;
}

function generatePath(q0, q1, maxc) {
  const dx = q1[0] - q0[0];
  const dy = q1[1] - q0[1];
  const dth = q1[2] - q0[2];
  const c = Math.cos(q0[2]);
  const s = Math.sin(q0[2]);
  const x = (c * dx + s * dy) * maxc;
  const y = (-s * dx + c * dy) * maxc;
  let paths = [];
  paths = CSC(x, y, dth, paths);
  paths = CCC(x, y, dth, paths);
  paths = CCSC(x, y, dth, paths);
  return paths;
}

// ---------------------------------------------------------------------------
// Generate dense waypoints from a path (in normalized units → world units).
// ---------------------------------------------------------------------------

function interpolate(l, m, maxc, ox, oy, oyaw) {
  let x;
  let y;
  let yaw;
  if (m === 'S') {
    x = ox + (l / maxc) * Math.cos(oyaw);
    y = oy + (l / maxc) * Math.sin(oyaw);
    yaw = oyaw;
  } else {
    const ldx = Math.sin(l) / maxc;
    let ldy;
    if (m === 'L') ldy = (1 - Math.cos(l)) / maxc;
    else ldy = (1 - Math.cos(l)) / -maxc;
    const gdx = Math.cos(-oyaw) * ldx + Math.sin(-oyaw) * ldy;
    const gdy = -Math.sin(-oyaw) * ldx + Math.cos(-oyaw) * ldy;
    x = ox + gdx;
    y = oy + gdy;
    if (m === 'L') yaw = oyaw + l;
    else yaw = oyaw - l;
  }
  // Direction is set by the caller (it knows the segment sign); using
  // `l > 0 ? 1 : -1` here would mis-classify the l=0 sample.
  return { x, y, yaw, dir: 0 };
}

function generateLocalCourse(path, maxc, stepRadians) {
  const totalLen = path.lengths.reduce((s, l) => s + Math.abs(l), 0);
  if (totalLen === 0) return [];
  const points = [];
  let ox = 0;
  let oy = 0;
  let oyaw = 0;
  for (let i = 0; i < path.lengths.length; i++) {
    const l = path.lengths[i];
    const m = path.types[i];
    if (Math.abs(l) < 1e-6) continue;
    const segDir = l >= 0 ? 1 : -1;
    const step = stepRadians * segDir;
    let pd = 0;
    while (Math.abs(pd) < Math.abs(l)) {
      const p = interpolate(pd, m, maxc, ox, oy, oyaw);
      p.dir = segDir;
      points.push(p);
      pd += step;
    }
    // Always include the segment endpoint for accuracy.
    const end = interpolate(l, m, maxc, ox, oy, oyaw);
    end.dir = segDir;
    points.push(end);
    ox = end.x;
    oy = end.y;
    oyaw = end.yaw;
  }
  return points;
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

// Reeds-Shepp shortest-path *length* in meters, ignoring obstacles. Used as
// the admissible heuristic by Hybrid A*. Closed-form, fast (no waypoint
// generation).
export function rsDistance(start, goal, maxCurvature) {
  const q0 = [start.x, start.z, start.theta];
  const q1 = [goal.x, goal.z, goal.theta];
  const candidates = generatePath(q0, q1, maxCurvature);
  if (candidates.length === 0) return Infinity;
  let best = Infinity;
  for (let i = 0; i < candidates.length; i++) {
    if (candidates[i].length < best) best = candidates[i].length;
  }
  return best / maxCurvature;
}

// Variant that also performs collision checks against obstacles, returning
// the shortest collision-free RS path. Used by Hybrid A*'s analytic-
// expansion shortcut to goal.
export function planReedsSheppCollisionFree(start, goal, maxCurvature, isFree, stepMeters = 0.08) {
  const q0 = [start.x, start.z, start.theta];
  const q1 = [goal.x, goal.z, goal.theta];
  const candidates = generatePath(q0, q1, maxCurvature);
  if (candidates.length === 0) return null;
  candidates.sort((a, b) => a.length - b.length);
  const stepRad = stepMeters * maxCurvature;
  const c = Math.cos(start.theta);
  const s = Math.sin(start.theta);
  for (let i = 0; i < candidates.length; i++) {
    const points = generateLocalCourse(candidates[i], maxCurvature, stepRad);
    if (points.length === 0) continue;
    let collisionFree = true;
    const out = new Array(points.length);
    for (let j = 0; j < points.length; j++) {
      const p = points[j];
      const wx = c * p.x - s * p.y + start.x;
      const wz = s * p.x + c * p.y + start.z;
      const wth = p.yaw + start.theta;
      if (!isFree(wx, wz, wth)) {
        collisionFree = false;
        break;
      }
      out[j] = { x: wx, z: wz, theta: wth, direction: p.dir };
    }
    if (collisionFree) {
      return { waypoints: out, length: candidates[i].length / maxCurvature };
    }
  }
  return null;
}
