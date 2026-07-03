// Plant adapter — bridges the PathTracker's per-frame command pair to the
// golden-verified NSS plant, with fixed dt=0.01 substepping inside the sim's
// variable frame (the NSS must only ever be stepped at its trained dt).
//
// The tracker keeps ALL of its command logic (dwell, crank, rate-limited δ);
// this adapter replaces only the PHYSICS: per frame it runs
//   CommandInterface (vCmd, δ_cmd → {gear, TarTq, TarDec, SteerReq})
//   → NssPlant.stepCommands (actuator submodels → NSS state step)
//   → pose integration from the plant's (Vx, psi_dot)
// and writes (x, z, θ, v) back onto the vehicle. The vehicle's reported v is
// the PLANT's actual speed — standstill gates become physical.
import { NssPlant } from './nss_plant.js';
import { CommandInterface } from './command_interface.js';

const wrapAngle = (a) => {
  while (a > Math.PI) a -= 2 * Math.PI;
  while (a < -Math.PI) a += 2 * Math.PI;
  return a;
};

export function createPlantAdapter(plantData, opts = {}) {
  const nss = new NssPlant(plantData);
  const ci = new CommandInterface({ steeringRatio: plantData.meta.steering_ratio, ...opts });
  const h = plantData.meta.dt;            // 0.01 s — the NSS native step

  return {
    nss,
    ci,
    acc: 0,
    parked: false,

    /** Reset at tracker construction / scenario reset. δ0 = current road-wheel angle. */
    reset(delta0 = 0) {
      const sw0 = delta0 * plantData.meta.steering_ratio * (180 / Math.PI);
      nss.reset(0, 0, [0, 0, 0, sw0]);    // at rest, gear N, zero torque/pressure
      ci.reset();
      this.acc = 0;
      this.parked = false;
    },

    actualVms() { return nss.VxKmh / 3.6; },

    /** One TRACKER FRAME: advance the plant by `dt` (substepped at 0.01 s) under
     *  the frame-constant commands (vCmd m/s signed, deltaCmd road-rad), writing
     *  pose + actual speed back onto `vehicle`. */
    stepFrame(vCmd, deltaCmd, vehicle, dt, done = false) {
      this.acc += dt;
      while (this.acc >= h - 1e-12) {
        this.acc -= h;
        const cmd = ci.compute({ vCmd, deltaCmd, vAct: nss.VxKmh / 3.6, done, dt: h });
        if (cmd.park) {
          if (!this.parked) {              // P: pin the states once (parking pawl)
            nss.pinStates();
            this.parked = true;
          }
          nss.stepSteerOnly(cmd.steerReq); // EPS still steers in P (wheel centering)
          vehicle.v = 0;
          continue;
        }
        this.parked = false;
        nss.stepCommands(cmd);
        // pose from the plant's (Vx, psi_dot) — midpoint heading like the kinematic RK2
        const v = nss.VxKmh / 3.6;                       // m/s, signed
        const om = nss.yawDegS * (Math.PI / 180);        // rad/s, signed
        const thHalf = vehicle.theta + 0.5 * h * om;
        vehicle.x += h * v * Math.cos(thHalf);
        vehicle.z += h * v * Math.sin(thHalf);
        vehicle.theta = wrapAngle(vehicle.theta + h * om);
        vehicle.v = v;
      }
      return vehicle.v;
    },
  };
}

export default createPlantAdapter;
