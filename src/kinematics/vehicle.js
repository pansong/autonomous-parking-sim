import { integrate, wrapAngle } from './ackermann.js';
import { VEHICLE } from '../config.js';

export class VehicleState {
  constructor({ x = 0, z = 0, theta = 0, v = 0, delta = 0 } = {}) {
    this.x = x;
    this.z = z;
    this.theta = wrapAngle(theta);
    this.v = v;
    this.delta = delta;
    this.wheelbase = VEHICLE.wheelbaseDefault;
    this.maxSteer = (VEHICLE.maxSteerDegDefault * Math.PI) / 180;
  }

  set(pose) {
    this.x = pose.x;
    this.z = pose.z;
    this.theta = wrapAngle(pose.theta);
    this.v = pose.v ?? 0;
    this.delta = pose.delta ?? 0;
  }

  pose() {
    return { x: this.x, z: this.z, theta: this.theta };
  }

  step(dt, controls) {
    if (controls) {
      this.v = clamp(controls.v ?? this.v, -VEHICLE.maxSpeedRev, VEHICLE.maxSpeedFwd);
      this.delta = clamp(controls.delta ?? this.delta, -this.maxSteer, this.maxSteer);
    }
    const next = integrate(
      { x: this.x, z: this.z, theta: this.theta, v: this.v, delta: this.delta },
      dt,
      this.wheelbase,
    );
    this.x = next.x;
    this.z = next.z;
    this.theta = next.theta;
  }

  setSpec({ wheelbase, maxSteerRad }) {
    if (wheelbase != null) this.wheelbase = wheelbase;
    if (maxSteerRad != null) this.maxSteer = maxSteerRad;
    this.delta = clamp(this.delta, -this.maxSteer, this.maxSteer);
  }
}

function clamp(x, lo, hi) {
  return x < lo ? lo : x > hi ? hi : x;
}
