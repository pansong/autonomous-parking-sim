import * as THREE from 'three';
import { VEHICLE } from '../config.js';
import { buildCarMesh } from './car_mesh.js';
import { TOKENS } from './tokens.js';

// Builds the ego car: shared car shape + origin marker + roof direction arrow.
// The kinematic state's (x, z, theta) is the rear-axle midpoint projected
// to the ground; the outer group's local origin sits at exactly that point.

export function buildVehicleMesh() {
  const car = buildCarMesh({
    wheelbase: VEHICLE.wheelbaseDefault,
    bodyColor: TOKENS.ego,
    accentColor: 0x05070a,
    // Satin finish (more diffuse than the 0.70 waxed default) renders the light
    // slate cleanly and keeps the look subtle — the monochrome theme — while
    // staying glossier than the matte parked cars (0.15 / 0.75) so the ego stands out.
    metalness: 0.30,
    roughness: 0.50,
  });
  const group = car.group;
  group.name = 'ego';

  // Origin marker — small ring on the ground at the rear-axle midpoint.
  const originMarker = new THREE.Mesh(
    new THREE.RingGeometry(0.07, 0.11, 24),
    new THREE.MeshBasicMaterial({
      color: 0xffd24a,
      transparent: true,
      opacity: 0.75,
      side: THREE.DoubleSide,
    }),
  );
  originMarker.rotation.x = -Math.PI / 2;
  originMarker.position.set(0, 0.015, 0);
  group.add(originMarker);

  // Forward-pointing arrow on the roof so direction is unambiguous from above.
  const arrowGeom = new THREE.ConeGeometry(0.22, 0.55, 4);
  arrowGeom.rotateZ(-Math.PI / 2); // tip points +X
  const arrow = new THREE.Mesh(
    arrowGeom,
    new THREE.MeshBasicMaterial({ color: 0xfff1b8 }),
  );
  // Sit just above the metal roof peak; reposition with wheelbase via
  // car.bodyGroup. `topY` and `roofPeakX` come from car_mesh.js so the
  // arrow lives in body-local coords and rides along with the body.
  arrow.position.set(car.roofPeakX, car.topY + 0.10, 0);
  car.bodyGroup.add(arrow);

  // Per-wheel roll accumulators + previous pose, for the driving spin
  // animation. Order matches car.spinners: [RL, RR, FL, FR].
  let prevX = null;
  let prevZ = null;
  let prevTheta = null;
  const rolls = [0, 0, 0, 0];

  // True Ackermann front angles from the single bicycle δ: the turn centre
  // sits at signed lateral offset R_c = L/tan δ from the rear axle (positive
  // toward the math-left wheel row, mesh-local +z), and each front wheel
  // needs tan δ_w = L / (R_c − y_w), y_w = ±t/2 — the inner wheel steers
  // MORE (±5° split at full lock vs the bicycle angle). Purely a rendering
  // transform: the planner/tracker/plant all keep the bicycle δ.
  function ackermannSplit(delta, L, t) {
    if (Math.abs(delta) < 1e-6) return [delta, delta];
    const Rc = L / Math.tan(delta);
    return [Math.atan(L / (Rc - t / 2)), Math.atan(L / (Rc + t / 2))];
  }

  return {
    group,
    bodyMat: car.materials.bodyMat,
    setCollision(on) {
      car.materials.bodyMat.color.setHex(on ? TOKENS.alert : TOKENS.ego);
      car.materials.bodyMat.emissive = new THREE.Color(on ? 0x551111 : 0x000000);
    },
    update(state, wheelbase) {
      group.position.set(state.x, 0, state.z);
      group.rotation.y = -state.theta;
      car.setWheelbase(wheelbase);
      const track = VEHICLE.trackWidth;
      const [dFL, dFR] = ackermannSplit(state.delta, wheelbase, track);
      car.parts.frontLeft.rotation.y = -dFL;
      car.parts.frontRight.rotation.y = -dFR;

      // Per-wheel differential spin from the rigid-body twist (ds, dθ) about
      // the rear-axle origin: a wheel at body coords (x_w, y_w) with steer
      // δ_w rolls d = (ds − dθ·y_w)·cos δ_w + dθ·x_w·sin δ_w per frame — the
      // outer wheels genuinely spin faster through a turn (~60% at full
      // lock). Derived purely from the POSE delta, so it is plant-agnostic:
      // the kinematic bicycle and the learned NSS plant both flow through
      // vehicle.{x, z, theta}. Sign: forward rolls the wheel top forward
      // (negative Z spin), as before.
      if (prevX !== null) {
        const ds =
          (state.x - prevX) * Math.cos(state.theta) +
          (state.z - prevZ) * Math.sin(state.theta);
        let dth = state.theta - prevTheta;
        if (dth > Math.PI) dth -= 2 * Math.PI;
        if (dth < -Math.PI) dth += 2 * Math.PI;
        if (Math.abs(ds) < 2 && Math.abs(dth) < 0.5) {
          // skip teleports (reset/Start snap)
          const h = track / 2;
          const R = VEHICLE.wheelRadius;
          rolls[0] -= (ds - dth * h) / R;                                         // RL
          rolls[1] -= (ds + dth * h) / R;                                         // RR
          rolls[2] -= ((ds - dth * h) * Math.cos(dFL) + dth * wheelbase * Math.sin(dFL)) / R; // FL
          rolls[3] -= ((ds + dth * h) * Math.cos(dFR) + dth * wheelbase * Math.sin(dFR)) / R; // FR
          car.spinners.forEach((s, i) => { s.rotation.z = rolls[i]; });
        }
      }
      prevX = state.x;
      prevZ = state.z;
      prevTheta = state.theta;
    },
  };
}
