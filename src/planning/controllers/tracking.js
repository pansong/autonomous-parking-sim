// Shared path-tracking geometry for the closed-loop controllers (ff_fb, mpc).
// Computes the smooth feed-forward steering + the look-ahead tracking errors the
// FEEDBACK term acts on. Roll mode only — item 3 keeps the tracker feed-forward
// elsewhere; these run only when PathTracker has a controller and mode === 'roll'.
import { wrapAngle } from '../../kinematics/ackermann.js';

// Closest path segment to (x,z) in a small window around `idx` — the vehicle is always
// near the bracketing pair, so we don't scan the whole path. Returns { i, frac }.
export function nearestOnPath(path, idx, x, z) {
  let bD = Infinity, bI = idx, bF = 0;
  const lo = Math.max(0, idx - 3), hi = Math.min(path.length - 2, idx + 3);
  for (let i = lo; i <= hi; i++) {
    const a = path[i], b = path[i + 1];
    const dx = b.x - a.x, dz = b.z - a.z;
    const L2 = dx * dx + dz * dz;
    if (L2 < 1e-12) continue;
    let t = ((x - a.x) * dx + (z - a.z) * dz) / L2;
    t = t < 0 ? 0 : t > 1 ? 1 : t;
    const px = a.x + t * dx, pz = a.z + t * dz;
    const d = (x - px) ** 2 + (z - pz) ** 2;
    if (d < bD) { bD = d; bI = i; bF = t; }
  }
  return { i: bI, frac: bF };
}

// Walk ~`arcDist` along the path from (i, frac) in the motion direction (dir +1 forward
// advances the index, -1 reverse walks back). The look-ahead point is the pure-pursuit
// reference whose phase lead keeps the controller stable in BOTH directions (a pure
// rear-axle cross-track is non-minimum-phase in reverse). Returns { x, z, theta }.
export function lookAhead(path, i, frac, dir, arcDist) {
  const a = path[i], b = path[i + 1];
  let cx = a.x + frac * (b.x - a.x), cz = a.z + frac * (b.z - a.z);
  let acc = 0;
  const step = dir >= 0 ? 1 : -1;
  let k = dir >= 0 ? i + 1 : i;
  while (k >= 0 && k < path.length) {
    const p = path[k];
    const d = Math.hypot(p.x - cx, p.z - cz);
    if (acc + d >= arcDist) return { x: p.x, z: p.z, theta: p.theta };
    acc += d; cx = p.x; cz = p.z; k += step;
  }
  const e = path[dir >= 0 ? path.length - 1 : 0];
  return { x: e.x, z: e.z, theta: e.theta };
}

// The smooth feed-forward δ (the path's own δ LERPED across the bracketing pair —
// continuous, vs the per-segment staircase) plus the tracking errors at the NEAREST
// path point: signed cross-track (+ = vehicle LEFT of the path) and heading error
// (+ = vehicle heads CCW of the path). Both vanish when tracking, so there is NO
// curvature bias (evaluating them at a look-ahead point added a ~κ·L_d heading offset
// that drove the car off — the first FF+FB attempt's divergence).
export function trackingRef(path, idx, vehicle, dir = 1, refDist = 0) {
  // Cross-track is measured at a reference point `refDist` ahead in the MOTION direction
  // (0 = the rear axle, used forward; behind the rear axle for reverse — the leading end,
  // which makes reverse tracking stable). Heading + δ_ff stay at the REAR-AXLE nearest
  // point so they carry no curvature bias.
  const rx = vehicle.x + dir * refDist * Math.cos(vehicle.theta);
  const rz = vehicle.z + dir * refDist * Math.sin(vehicle.theta);
  const nC = nearestOnPath(path, idx, rx, rz);
  const aC = path[nC.i], bC = path[nC.i + 1];
  const pxC = aC.x + nC.frac * (bC.x - aC.x), pzC = aC.z + nC.frac * (bC.z - aC.z);
  const pthC = wrapAngle(aC.theta + nC.frac * wrapAngle(bC.theta - aC.theta));
  const eCross = -Math.sin(pthC) * (rx - pxC) + Math.cos(pthC) * (rz - pzC);
  const nH = refDist === 0 ? nC : nearestOnPath(path, idx, vehicle.x, vehicle.z);
  const aH = path[nH.i], bH = path[nH.i + 1];
  const daH = aH.delta ?? 0, dbH = bH.delta ?? 0;
  const deltaFF = daH + nH.frac * (dbH - daH);
  const pthH = wrapAngle(aH.theta + nH.frac * wrapAngle(bH.theta - aH.theta));
  const eTheta = wrapAngle(vehicle.theta - pthH);
  return { deltaFF, eCross, eTheta };
}
