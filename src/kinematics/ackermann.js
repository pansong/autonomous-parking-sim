// Ackermann (bicycle-model) kinematics.
//
// State: { x, z, theta, v, delta }
//   (x, z): rear-axle position on ground plane (XZ in three's coord system)
//   theta:  vehicle heading, measured from +X toward +Z. Right-handed about +Y.
//   v:      forward speed (m/s). Negative = reverse.
//   delta:  front-wheel steering angle (rad). Positive = left turn.
//
// Non-holonomic constraint:
//   x_dot     = v * cos(theta)
//   z_dot     = v * sin(theta)
//   theta_dot = (v / L) * tan(delta)
//
// We treat the rear axle as the reference point (standard for Ackermann).

export function integrate(state, dt, L) {
  const { x, z, theta, v, delta } = state;
  // Sub-stepping for stability when dt is large or v is high.
  const subSteps = Math.max(1, Math.ceil((Math.abs(v) * dt) / 0.05));
  const h = dt / subSteps;
  let nx = x;
  let nz = z;
  let nth = theta;
  for (let i = 0; i < subSteps; i++) {
    nx += v * Math.cos(nth) * h;
    nz += v * Math.sin(nth) * h;
    nth += (v / L) * Math.tan(delta) * h;
  }
  return { x: nx, z: nz, theta: wrapAngle(nth), v, delta };
}

export function maxCurvature(L, maxSteerRad) {
  // κ_max = 1 / R_min = tan(δ_max) / L. Guarded for very small δ_max.
  const t = Math.tan(Math.max(1e-4, Math.abs(maxSteerRad)));
  return t / L;
}

export function wrapAngle(a) {
  // Normalize to [-pi, pi].
  let r = ((a + Math.PI) % (2 * Math.PI)) - Math.PI;
  if (r < -Math.PI) r += 2 * Math.PI;
  return r;
}
