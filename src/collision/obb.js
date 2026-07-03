// 2D Oriented Bounding Box collision detection via the Separating Axis Theorem.
// All boxes live on the XZ ground plane.
//
// Box: { cx, cz, halfX, halfZ, theta }
//   (cx, cz):       center
//   (halfX, halfZ): half-extents along the box's local X and Z axes
//   theta:          rotation about +Y from world +X to box-local +X

export function makeBox(cx, cz, halfX, halfZ, theta = 0) {
  return { cx, cz, halfX, halfZ, theta };
}

// Vehicle OBB centered between the axles, given rear-axle pose.
// `padding` (default 0) is a uniform per-side inflation that grows the half-
// extents without shifting the centre — used for the planner's hard-clearance
// floor (the per-tier `hardClear`) and the drive-gate's `drivenFloor`.
// **Do not inflate via `length` / `width` directly**: the centre offset
// is computed from `length`, so growing `length` would shift the box forward
// and inflate asymmetrically (front +2·pad, rear 0). The `padding` parameter
// keeps the inflation symmetric on every side.
export function vehicleBox(rearX, rearZ, theta, length, width, frontOverhang, rearOverhang, padding = 0) {
  // Body center offset from rear axle, along heading. The body extends from
  // (rear axle − rearOverhang) to (rear axle + wheelbase + frontOverhang), so
  // its midpoint is (length/2 − rearOverhang) ahead of the rear axle. (This
  // matches `BODY_OFFSET` in `scenarios.js` and the visual mesh in
  // `vehicle_mesh.js`. An earlier version of this function added a stray
  // `(frontOverhang − rearOverhang)/2` term that shifted the collision OBB
  // ~8.5 cm BEHIND the visual body — fixed here.)
  const offset = length / 2 - rearOverhang;
  const cx = rearX + Math.cos(theta) * offset;
  const cz = rearZ + Math.sin(theta) * offset;
  return makeBox(cx, cz, length / 2 + padding, width / 2 + padding, theta);
}

export function obbCorners(box) {
  const c = Math.cos(box.theta);
  const s = Math.sin(box.theta);
  // local axes
  const ux = c, uz = s;          // local +X
  const vx = -s, vz = c;         // local +Z
  const hx = box.halfX, hz = box.halfZ;
  return [
    [box.cx + ux * hx + vx * hz, box.cz + uz * hx + vz * hz],
    [box.cx - ux * hx + vx * hz, box.cz - uz * hx + vz * hz],
    [box.cx - ux * hx - vx * hz, box.cz - uz * hx - vz * hz],
    [box.cx + ux * hx - vx * hz, box.cz + uz * hx - vz * hz],
  ];
}

function projectOntoAxis(corners, ax, az) {
  let min = Infinity;
  let max = -Infinity;
  for (let i = 0; i < corners.length; i++) {
    const d = corners[i][0] * ax + corners[i][1] * az;
    if (d < min) min = d;
    if (d > max) max = d;
  }
  return [min, max];
}

export function obbVsObb(a, b) {
  const ca = obbCorners(a);
  const cb = obbCorners(b);
  const axes = [
    [Math.cos(a.theta), Math.sin(a.theta)],
    [-Math.sin(a.theta), Math.cos(a.theta)],
    [Math.cos(b.theta), Math.sin(b.theta)],
    [-Math.sin(b.theta), Math.cos(b.theta)],
  ];
  for (let i = 0; i < axes.length; i++) {
    const [ax, az] = axes[i];
    const [aMin, aMax] = projectOntoAxis(ca, ax, az);
    const [bMin, bMax] = projectOntoAxis(cb, ax, az);
    if (aMax < bMin || bMax < aMin) return false;
  }
  return true;
}

export function vehicleHitsAny(vBox, obstacles) {
  for (let i = 0; i < obstacles.length; i++) {
    if (obbVsObb(vBox, obstacles[i])) return true;
  }
  return false;
}

export function outsideArena(vBox, arena) {
  const corners = obbCorners(vBox);
  const x0 = -arena.halfWidth + 0.05;
  const x1 = arena.halfWidth - 0.05;
  const z0 = -arena.halfLength + 0.05;
  const z1 = arena.halfLength - 0.05;
  for (let i = 0; i < corners.length; i++) {
    const [x, z] = corners[i];
    if (x < x0 || x > x1 || z < z0 || z > z1) return true;
  }
  return false;
}
