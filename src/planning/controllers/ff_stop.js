// Closed-loop FEED-FORWARD + FEEDBACK for STOP-AND-STEER mode.
//
// The standard trajectory-tracking architecture: FF (the planner's command) + FB (error
// correction). Here FF = the planner's EXACT per-segment δ (`path[idx].delta`), so the
// drive tracks each constant-curvature arc exactly AND δ JUMPS at a junction → the
// tracker's crank-halt gate halts there → the wheel turns while STOPPED → comfortable
// (low moving steering rate, the stop-and-steer style). FB = a small correction on the
// path error (cross-track + heading), reverse-aware; it's ~0 on the exact HA* arcs (no
// error to correct), so the comfort is preserved, but the LOOP IS CLOSED — a disturbance
// or divergence is corrected, unlike open-loop feed-forward.
//
// This is the comfortable closed-loop stop. The MPC (controllers/mpc.js) anticipates
// junctions over its prediction horizon → starts steering BEFORE the junction, while
// moving → aggressive on a lock-radius tight path; FF+FB (exact FF, no horizon) does not.
import { CONTROL, VEHICLE } from '../../config.js';
import { trackingRef } from './tracking.js';

const DELTA_MAX = (VEHICLE.maxSteerDegDefault * Math.PI) / 180;

export function makeFfStop(cfg = CONTROL) {
  return {
    compute({ path, idx, vehicle, vCmd }) {
      const dir = vCmd >= 0 ? 1 : -1;
      const { eCross, eTheta } = trackingRef(path, idx, vehicle, dir, 0);
      const deltaFF = path[idx].delta ?? 0; // EXACT planned δ — tracks the arc, jumps at junctions
      // REVERSE: drop the cross-track term — a rear-axle cross-track FB is non-minimum-
      // phase in reverse (it amplifies → drifts the car off-goal). Keep the heading term
      // (stable, reverse-aware via dir). FORWARD: both terms (both stable). ~0 on the
      // exact path either way; closes the loop without destabilizing the reverse.
      const eC = dir > 0 ? eCross : 0;
      const deltaFb = -(cfg.kE * eC + cfg.kTheta * eTheta) * dir * (cfg.stopFbScale ?? 1);
      const d = deltaFF + deltaFb;
      return d < -DELTA_MAX ? -DELTA_MAX : d > DELTA_MAX ? DELTA_MAX : d;
    },
  };
}
