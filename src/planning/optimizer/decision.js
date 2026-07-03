// Decision-vector packing/unpacking for the trajectory optimizer.
//
// Phase 2 schema: `[x_i, z_i, θ_i, v_i, δ_i, Δt_i]` per waypoint. STRIDE = 6.
// `Δt_i` is the time interval from waypoint i to i+1 (last entry unused).
// θ is *unwrapped* in the decision vector (continuous across the horizon),
// and only wrapped to (-π, π] on output via `unpackX`. This avoids putting
// a non-smooth wrap operator inside any residual.
//
// Output waypoints carry `t` (cumulative time from `Δt`), `v`, `delta`,
// `direction` so the time-driven path tracker can play them back. The
// `direction` array is fixed by HA*'s segmentation; the optimizer never
// adds or removes cusps.

import { wrapAngle } from '../../kinematics/ackermann.js';

export const STRIDE = 6;
export const IX_X = 0;
export const IX_Z = 1;
export const IX_TH = 2;
export const IX_V = 3;
export const IX_D = 4;
export const IX_DT = 5;

export function idx(i, kind) {
  return i * STRIDE + kind;
}

// Pack waypoints into a flat Float64Array of length 6·N. Missing fields
// (v, delta, dt) default to 0 / small; the seed module fills them in via
// `initializeKinematicSeed` before the LM loop runs.
export function packX(waypoints) {
  const N = waypoints.length;
  const X = new Float64Array(N * STRIDE);
  for (let i = 0; i < N; i++) {
    const wp = waypoints[i];
    X[i * STRIDE + IX_X] = wp.x;
    X[i * STRIDE + IX_Z] = wp.z;
    X[i * STRIDE + IX_TH] = wp.theta;
    X[i * STRIDE + IX_V] = wp.v ?? 0;
    X[i * STRIDE + IX_D] = wp.delta ?? 0;
    X[i * STRIDE + IX_DT] = wp.dt ?? 0.1;
  }
  return X;
}

// Unpack the decision vector back to waypoint objects, wrapping θ on the
// way out so downstream consumers (resample, tracker, trails) see angles in
// (-π, π]. Cumulative `t` is built from Δt so the tracker can run in
// time-driven mode. `directions` is the cusp pattern preserved from the
// seed; the optimizer doesn't move cusp boundaries.
export function unpackX(X, N, directions) {
  const out = new Array(N);
  let t = 0;
  for (let i = 0; i < N; i++) {
    out[i] = {
      x: X[i * STRIDE + IX_X],
      z: X[i * STRIDE + IX_Z],
      theta: wrapAngle(X[i * STRIDE + IX_TH]),
      v: X[i * STRIDE + IX_V],
      delta: X[i * STRIDE + IX_D],
      t,
      direction: directions[i],
    };
    if (i < N - 1) t += X[i * STRIDE + IX_DT];
  }
  return out;
}
