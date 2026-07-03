// Controller 1: feed-forward + look-ahead PD feedback (roll mode).
//
// δ_ff = the path's own smooth curvature (the lerped δ — not the staircase); δ_fb steers
// toward a LOOK-AHEAD path point (cross-track + heading error), reverse-aware via the
// motion-direction sign. The look-ahead reference is what keeps the REVERSE rolls stable
// — a plain rear-axle cross-track is non-minimum-phase in reverse, which is why the
// earlier plain-PD attempt diverged (~21 cm) on the back-in rolls.
//
// compute() returns the TARGET road-wheel δ; PathTracker.step()'s existing rate-limit
// clamps the per-frame change, so the actuator rate cap is always honored (snap-free by
// construction) and the controller never needs its own rate logic.
import { CONTROL, VEHICLE } from '../../config.js';
import { trackingRef } from './tracking.js';

const DELTA_MAX = (VEHICLE.maxSteerDegDefault * Math.PI) / 180;

export function makeFffb(cfg = CONTROL) {
  return {
    compute({ path, idx, vehicle, vCmd }) {
      const dir = vCmd >= 0 ? 1 : -1;
      // Rear-axle nearest PD. Stable forward; non-minimum-phase in REVERSE (no proportional
      // gain stabilizes both the cross-track and heading dynamics there — a leading-point
      // reference was tried and diverged worse), so the cusped reverse rolls fall back to
      // feed-forward via the candidate ladder. MPC handles those by prediction.
      const { deltaFF, eCross, eTheta } = trackingRef(path, idx, vehicle, dir, 0);
      // Steer to REDUCE the error (vehicle left of path → steer right), reverse-aware (·dir).
      const deltaFb = -(cfg.kE * eCross + cfg.kTheta * eTheta) * dir;
      const d = deltaFF + deltaFb;
      return d < -DELTA_MAX ? -DELTA_MAX : d > DELTA_MAX ? DELTA_MAX : d;
    },
  };
}
