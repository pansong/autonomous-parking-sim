// Signed-distance functions for the trajectory optimizer's obstacle cost.
//
// Hard collision (`vehicleHitsAny`) returns a boolean — useless for
// gradient-based optimization. The optimizer needs `(d, ∇d)` where d is a
// smooth signed distance from the vehicle box to the nearest obstacle.
//
// Strategy:
//   1. `pointObbSdf` — exact signed distance from a world point to an
//      oriented bounding box, with analytic gradient w.r.t. the point.
//   2. `vehicleObbSdf` — sample 8 silhouette points on the vehicle box
//      (4 corners + 4 edge midpoints), take MIN of point-to-OBB SDFs.
//      Approximation for true OBB-vs-OBB SDF (which requires GJK + EPA).
//      Gradient w.r.t. the vehicle pose (rearX, rearZ, θ) via chain rule
//      through the active sample's world position.
//   3. `vehicleSceneSdf` — soft-min (`-σ·log Σ exp(-d_k/σ)`) over all
//      obstacles. Hard min would have a kink at the medial axis between
//      obstacles, causing LM to oscillate when the active obstacle flips;
//      soft-min keeps the gradient continuous everywhere.

import { VEHICLE } from '../config.js';

const SOFTMIN_SIGMA = 0.05;

// Silhouette samples in vehicle-local coordinates: nose-to-tail along x
// (length axis), lateral along z (width axis). 4 corners + 4 edge midpoints.
const halfL = VEHICLE.length / 2;
const halfW = VEHICLE.width / 2;
const SILHOUETTE = [
  [+halfL, +halfW], [+halfL, -halfW], [-halfL, +halfW], [-halfL, -halfW],
  [+halfL, 0], [-halfL, 0], [0, +halfW], [0, -halfW],
];

// Distance from vehicle's rear-axle origin to its body center along
// heading. Body center is the silhouette reference frame.
const BODY_OFFSET = VEHICLE.length / 2 - VEHICLE.rearOverhang;

// Point-to-OBB SDF.  Returns {d, dpx, dpz} where d > 0 outside box,
// d < 0 inside, and (dpx, dpz) is the gradient ∂d/∂(px, pz) in world frame.
export function pointObbSdf(px, pz, box) {
  const cT = Math.cos(box.theta);
  const sT = Math.sin(box.theta);
  // Translate + rotate world point into box-local frame.
  const dx = px - box.cx;
  const dz = pz - box.cz;
  const lx = cT * dx + sT * dz;
  const lz = -sT * dx + cT * dz;

  // Excess past each face (positive = outside that face).
  const exX = Math.abs(lx) - box.halfX;
  const exZ = Math.abs(lz) - box.halfZ;
  const sgnX = lx >= 0 ? 1 : -1;
  const sgnZ = lz >= 0 ? 1 : -1;

  let d, dlx, dlz;
  if (exX > 0 || exZ > 0) {
    // Outside the box.
    const cx = exX > 0 ? exX : 0;
    const cz = exZ > 0 ? exZ : 0;
    const distOut = Math.sqrt(cx * cx + cz * cz);
    if (distOut > 1e-12) {
      dlx = (cx / distOut) * sgnX;
      dlz = (cz / distOut) * sgnZ;
      d = distOut;
    } else {
      // On the surface; use whichever face is closest.
      if (exX >= exZ) { dlx = sgnX; dlz = 0; d = exX; }
      else            { dlx = 0; dlz = sgnZ; d = exZ; }
    }
    // Add the negative inside contribution if one axis is past surface and
    // the other is inside.
    const inside = Math.min(Math.max(exX, exZ), 0);
    d += inside;
  } else {
    // Inside the box. SDF = max of (negative) excesses; gradient is along
    // the dominant axis.
    if (exX > exZ) { d = exX; dlx = sgnX; dlz = 0; }
    else           { d = exZ; dlx = 0; dlz = sgnZ; }
  }

  // Rotate gradient back to world frame.
  // ∂lx/∂px = cT, ∂lx/∂pz = sT, ∂lz/∂px = -sT, ∂lz/∂pz = cT
  return {
    d,
    dpx: dlx * cT + dlz * (-sT),
    dpz: dlx * sT + dlz * cT,
  };
}

// Vehicle-to-OBB SDF approximation. Returns {d, ddx, ddz, ddtheta} where
// (ddx, ddz, ddtheta) is the gradient w.r.t. the vehicle's rear-axle pose.
export function vehicleObbSdf(rearX, rearZ, theta, box) {
  const cT = Math.cos(theta);
  const sT = Math.sin(theta);
  let bestD = Infinity;
  let bestI = -1;
  let bestSdf = null;
  for (let i = 0; i < SILHOUETTE.length; i++) {
    const lx = SILHOUETTE[i][0];
    const lz = SILHOUETTE[i][1];
    // Silhouette point in world frame:
    //   wx = rearX + cosθ·(BODY_OFFSET + lx) - sinθ·lz
    //   wz = rearZ + sinθ·(BODY_OFFSET + lx) + cosθ·lz
    const offX = BODY_OFFSET + lx;
    const wx = rearX + cT * offX - sT * lz;
    const wz = rearZ + sT * offX + cT * lz;
    const sdf = pointObbSdf(wx, wz, box);
    if (sdf.d < bestD) {
      bestD = sdf.d;
      bestI = i;
      bestSdf = sdf;
    }
  }
  if (bestI < 0) return { d: Infinity, ddx: 0, ddz: 0, ddtheta: 0 };

  // Chain rule through the active silhouette point's world position.
  const lx = SILHOUETTE[bestI][0];
  const lz = SILHOUETTE[bestI][1];
  const offX = BODY_OFFSET + lx;
  // ∂wx/∂rearX = 1, ∂wz/∂rearX = 0
  // ∂wx/∂rearZ = 0, ∂wz/∂rearZ = 1
  // ∂wx/∂θ = -sinθ·offX - cosθ·lz
  // ∂wz/∂θ =  cosθ·offX - sinθ·lz
  const dwx_dtheta = -sT * offX - cT * lz;
  const dwz_dtheta = cT * offX - sT * lz;
  return {
    d: bestD,
    ddx: bestSdf.dpx,
    ddz: bestSdf.dpz,
    ddtheta: bestSdf.dpx * dwx_dtheta + bestSdf.dpz * dwz_dtheta,
  };
}

// Soft-min of vehicleObbSdf across an obstacle list. Use log-sum-exp trick
// for numerical stability. σ controls how quickly the active obstacle
// "switches" — small σ ≈ hard min (kinks return), large σ smears influence
// across multiple obstacles.
export function vehicleSceneSdf(rearX, rearZ, theta, obstacles, sigma) {
  const s = sigma ?? SOFTMIN_SIGMA;
  if (obstacles.length === 0) {
    return { d: Infinity, ddx: 0, ddz: 0, ddtheta: 0 };
  }
  if (obstacles.length === 1) {
    return vehicleObbSdf(rearX, rearZ, theta, obstacles[0]);
  }

  const sdfs = new Array(obstacles.length);
  let m = Infinity;
  for (let i = 0; i < obstacles.length; i++) {
    const sdf = vehicleObbSdf(rearX, rearZ, theta, obstacles[i]);
    sdfs[i] = sdf;
    if (sdf.d < m) m = sdf.d;
  }

  // d_smooth = m - σ·log Σ exp(-(d_k - m)/σ)
  let sumExp = 0;
  const ws = new Array(sdfs.length);
  for (let i = 0; i < sdfs.length; i++) {
    const w = Math.exp(-(sdfs[i].d - m) / s);
    ws[i] = w;
    sumExp += w;
  }
  const d = m - s * Math.log(sumExp);

  // Gradient = Σ_k (w_k / sumExp) · ∇d_k
  let ddx = 0;
  let ddz = 0;
  let ddtheta = 0;
  for (let i = 0; i < sdfs.length; i++) {
    const w = ws[i] / sumExp;
    ddx += w * sdfs[i].ddx;
    ddz += w * sdfs[i].ddz;
    ddtheta += w * sdfs[i].ddtheta;
  }
  return { d, ddx, ddz, ddtheta };
}
