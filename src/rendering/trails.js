import * as THREE from 'three';
import { TOKENS } from './tokens.js';

const MAX_DRIVEN_POINTS = 4000;

// berth — trajectory line treatment.
//
// Three layers, all hairline:
//   • planned (refined)  → solid green `--signal` (the GO accent)
//   • raw HA* reference  → dashed `--text-3` (dim), visible only when the
//                          optimizer replaced the result
//   • driven trail       → solid cyan `--closed` (the executed path; a distinct
//                          hue from the green plan so the two never blur together)
//
// Y-offsets layer the lines top-to-bottom: driven (0.07, drawn ON TOP so the
// actual path reads over the plan — where they coincide you see cyan, where
// they diverge green shows through) → planned (0.06) → raw HA* (0.05).

export function buildTrails(scene) {
  // ---- Raw lattice path (HA* output, before the trajectory optimizer) ----
  const rawPlannedGeom = new THREE.BufferGeometry();
  rawPlannedGeom.setAttribute('position', new THREE.BufferAttribute(new Float32Array(0), 3));
  const rawPlannedMat = new THREE.LineDashedMaterial({
    color: TOKENS.text3,
    dashSize: 0.18,
    gapSize: 0.12,
    transparent: true,
    opacity: 0.85,
  });
  const rawPlannedLine = new THREE.Line(rawPlannedGeom, rawPlannedMat);
  rawPlannedLine.frustumCulled = false;
  scene.add(rawPlannedLine);

  // ---- Planned path (signal-colored, the only place this hue appears in
  //      the scene) ----
  const plannedGeom = new THREE.BufferGeometry();
  plannedGeom.setAttribute('position', new THREE.BufferAttribute(new Float32Array(0), 3));
  const plannedMat = new THREE.LineBasicMaterial({
    color: TOKENS.signal,
    linewidth: 2,
  });
  const plannedLine = new THREE.Line(plannedGeom, plannedMat);
  plannedLine.frustumCulled = false;
  scene.add(plannedLine);

  // ---- Driven path (extended every frame) ----
  const drivenPositions = new Float32Array(MAX_DRIVEN_POINTS * 3);
  const drivenGeom = new THREE.BufferGeometry();
  drivenGeom.setAttribute('position', new THREE.BufferAttribute(drivenPositions, 3));
  const drivenMat = new THREE.LineBasicMaterial({
    color: TOKENS.closed,
    transparent: true,
    opacity: 0.9,
    linewidth: 2,
  });
  const drivenLine = new THREE.Line(drivenGeom, drivenMat);
  drivenLine.frustumCulled = false;
  drivenGeom.setDrawRange(0, 0);
  scene.add(drivenLine);

  let drivenCount = 0;

  return {
    plannedLine,
    drivenLine,

    setPlanned(pathPoints) {
      const arr = new Float32Array(pathPoints.length * 3);
      for (let i = 0; i < pathPoints.length; i++) {
        arr[i * 3] = pathPoints[i].x;
        arr[i * 3 + 1] = 0.06;
        arr[i * 3 + 2] = pathPoints[i].z;
      }
      plannedGeom.setAttribute('position', new THREE.BufferAttribute(arr, 3));
      plannedGeom.attributes.position.needsUpdate = true;
      plannedGeom.computeBoundingSphere();
    },

    clearPlanned() {
      plannedGeom.setAttribute('position', new THREE.BufferAttribute(new Float32Array(0), 3));
      rawPlannedGeom.setAttribute('position', new THREE.BufferAttribute(new Float32Array(0), 3));
    },

    pushDriven(x, z) {
      if (drivenCount >= MAX_DRIVEN_POINTS) return;
      drivenPositions[drivenCount * 3] = x;
      drivenPositions[drivenCount * 3 + 1] = 0.07;
      drivenPositions[drivenCount * 3 + 2] = z;
      drivenCount++;
      drivenGeom.setDrawRange(0, drivenCount);
      drivenGeom.attributes.position.needsUpdate = true;
    },

    clearDriven() {
      drivenCount = 0;
      drivenGeom.setDrawRange(0, 0);
    },

    setPlannedVisible(v) {
      plannedLine.visible = v;
    },
    setDrivenVisible(v) {
      drivenLine.visible = v;
    },

    setRawPlanned(pathPoints) {
      const arr = new Float32Array(pathPoints.length * 3);
      for (let i = 0; i < pathPoints.length; i++) {
        arr[i * 3] = pathPoints[i].x;
        arr[i * 3 + 1] = 0.05;
        arr[i * 3 + 2] = pathPoints[i].z;
      }
      rawPlannedGeom.setAttribute('position', new THREE.BufferAttribute(arr, 3));
      rawPlannedGeom.attributes.position.needsUpdate = true;
      rawPlannedGeom.computeBoundingSphere();
      // LineDashedMaterial requires per-vertex distances for the dash
      // pattern to compute correctly.
      rawPlannedLine.computeLineDistances();
    },
    clearRawPlanned() {
      rawPlannedGeom.setAttribute('position', new THREE.BufferAttribute(new Float32Array(0), 3));
    },
    setRawPlannedVisible(v) {
      rawPlannedLine.visible = v;
    },
  };
}
