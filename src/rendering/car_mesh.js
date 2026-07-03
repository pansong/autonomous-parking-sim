// Shared car-shape builder. Builds a coupé-sedan silhouette modelled after
// the EXEED Sterra ES (2024):
//
//   • Body: one ExtrudeGeometry from a hand-tuned side-profile Shape — long
//     hood, raked windshield, fastback roof that flows down to a short
//     ducktail, wheel-arch cutouts integrated into the silhouette.
//   • Glass: flat DLO panel on each side, plus the windshield/rear-glass
//     surfaces inherent in the extruded body (since the cabin and lower
//     body share one mesh, the glass overlay is what reads as "windows").
//   • Lights: slim horizontal blade strips at the front and rear, matching
//     the OEM's "running-light bar" signature.
//   • Wheels: 5-spoke rim + hub + brake caliper.
//
// All body parts live in `bodyGroup` positioned at
// (wheelbase/2 + BODY_ASYM_OFFSET, 0, 0) inside the outer group, where
// BODY_ASYM_OFFSET = (frontOverhang - rearOverhang) / 2 captures the
// front/rear-bumper asymmetry. The slider's wheelbase change shifts that
// sub-group and the front-wheel pivots; the silhouette itself (including
// wheel-arch positions) is baked at build time. Off-default wheelbase will
// therefore produce some wheel-arch misalignment, which is acceptable since
// the slider is a what-if knob, not a runtime control.

import * as THREE from 'three';
import { VEHICLE } from '../config.js';

// ---------- Wheel geometry ----------

const WHEEL_GEOM = new THREE.CylinderGeometry(
  VEHICLE.wheelRadius,
  VEHICLE.wheelRadius,
  VEHICLE.wheelWidth,
  32,
);
WHEEL_GEOM.rotateX(Math.PI / 2);

const HUB_GEOM = new THREE.CylinderGeometry(
  VEHICLE.wheelRadius * 0.22,
  VEHICLE.wheelRadius * 0.22,
  VEHICLE.wheelWidth + 0.01,
  20,
);
HUB_GEOM.rotateX(Math.PI / 2);

const WHEEL_MAT = new THREE.MeshStandardMaterial({
  color: 0x0a0a0c,
  roughness: 0.85,
  metalness: 0.05,
});

const SPOKE_MAT = new THREE.MeshStandardMaterial({
  color: 0xb4bcc6,
  roughness: 0.30,
  metalness: 0.75,
});

const CALIPER_MAT = new THREE.MeshStandardMaterial({
  color: 0xc23030,
  roughness: 0.55,
  metalness: 0.30,
});

// Unlit white so the roll marker stays clearly visible at any lighting angle.
const MARKER_MAT = new THREE.MeshBasicMaterial({ color: 0xffffff });

function makeWheel() {
  const grp = new THREE.Group();
  // Tire + hub + spokes + marker live in `spin`, which rolls about its axle
  // (Z); the caliper stays on `grp` so it does NOT rotate. Exposed via
  // grp.userData.spin so vehicle_mesh can animate the wheel roll.
  const spin = new THREE.Group();
  grp.add(spin);
  grp.userData.spin = spin;

  const tire = new THREE.Mesh(WHEEL_GEOM, WHEEL_MAT);
  tire.castShadow = true;
  spin.add(tire);

  // Hub cap dead-centre.
  const hub = new THREE.Mesh(HUB_GEOM, SPOKE_MAT);
  spin.add(hub);

  // Five radial spokes. Each spoke is a thin box centred on the hub axis;
  // a wrapping Group is rotated around the wheel's spin axis (Z, after the
  // tire geometry's rotateX) so the spoke fans out cleanly.
  const spokeLen = VEHICLE.wheelRadius * 0.78;
  for (let i = 0; i < 5; i++) {
    const angle = (i / 5) * Math.PI * 2;
    const spokeGroup = new THREE.Group();
    spokeGroup.rotation.z = angle;
    const spoke = new THREE.Mesh(
      new THREE.BoxGeometry(0.055, spokeLen, VEHICLE.wheelWidth * 0.60),
      SPOKE_MAT,
    );
    spoke.position.y = spokeLen / 2 + VEHICLE.wheelRadius * 0.13;
    spokeGroup.add(spoke);
    spin.add(spokeGroup);
  }

  // White roll marker: a radial stripe across the tread + both sidewalls at
  // one clock position, so the wheel's rotation is readable while driving.
  const R = VEHICLE.wheelRadius;
  const W = VEHICLE.wheelWidth;
  const tread = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.05, W * 0.98), MARKER_MAT);
  tread.position.y = R * 0.99;
  spin.add(tread);
  for (const sgn of [-1, 1]) {
    const side = new THREE.Mesh(new THREE.BoxGeometry(0.05, R * 0.46, 0.012), MARKER_MAT);
    side.position.set(0, R * 0.74, sgn * (W / 2 + 0.004));
    spin.add(side);
  }

  // Brake caliper for color interest — fixed to the upright (does not spin).
  const caliper = new THREE.Mesh(
    new THREE.BoxGeometry(0.18, 0.10, 0.025),
    CALIPER_MAT,
  );
  caliper.position.set(0, -VEHICLE.wheelRadius * 0.42, 0);
  grp.add(caliper);

  return grp;
}

// ---------- Car body ----------

export function buildCarMesh(opts = {}) {
  const wheelbase = opts.wheelbase ?? VEHICLE.wheelbaseDefault;
  const length = opts.length ?? VEHICLE.length;
  const width = opts.width ?? VEHICLE.width;
  const height = opts.height ?? VEHICLE.height;
  const bodyColor = opts.bodyColor ?? 0x8a929c;
  const accentColor = opts.accentColor ?? 0x14171c;
  // Default is a freshly-waxed metallic; callers override it (parked matte, ego satin).
  const bodyMetalness = opts.metalness ?? 0.70;
  const bodyRoughness = opts.roughness ?? 0.30;

  const outerGroup = new THREE.Group();
  const bodyGroup = new THREE.Group();
  const bodyAsymOffset = (VEHICLE.frontOverhang - VEHICLE.rearOverhang) / 2;
  const bodyCenterX = wheelbase / 2 + bodyAsymOffset;
  bodyGroup.position.set(bodyCenterX, 0, 0);
  outerGroup.add(bodyGroup);

  // envMapIntensity is kept low so the studio IBL gives a hint of sheen
  // without the body reading as a strong mirror of the scene.
  const bodyMat = new THREE.MeshStandardMaterial({
    color: bodyColor,
    roughness: bodyRoughness,
    metalness: bodyMetalness,
    envMapIntensity: 0.35,
  });
  const glassMat = new THREE.MeshStandardMaterial({
    color: 0x10141a,
    roughness: 0.10,
    metalness: 0.55,
    transparent: true,
    opacity: 0.55,
    side: THREE.DoubleSide,
    envMapIntensity: 0.5,
  });
  const accentMat = new THREE.MeshStandardMaterial({
    color: accentColor,
    roughness: 0.80,
    metalness: 0.10,
  });

  const wheelRadius = VEHICLE.wheelRadius;
  const wheelInset = VEHICLE.wheelWidth / 2 + 0.03;

  // ---------- Vertical landmarks (body-local Y, ground at Y=0) ----------
  // Y_LOW is the rocker bottom — the lowest visible body line. At 0.18 m
  // it leaves a proper EV ride-height gap to the ground, instead of the
  // slammed-to-the-ground "低趴" stance the earlier 0.12 m produced.
  const Y_LOW          = 0.18;
  const Y_REAR_FASCIA  = 0.92;
  const Y_ROOF         = Math.min(height * 0.92, 1.58);
  const Y_BELT         = 1.10;             // window-line bottom
  const Y_COWL         = Y_BELT + 0.02;    // base of windshield
  const Y_HOOD         = Y_COWL - 0.08;
  const Y_HOOD_LINE    = 0.985;            // hood top line (streamlined profile)
  const Y_HOOD_FRONT   = 0.965;            // fascia-curve control (just under the hood line)
  const Y_FRONT_FASCIA = 0.68;
  const Y_FRONT_BUMPER = 0.38;

  // ---------- Longitudinal landmarks (body-local X, body centre at X=0) ----------
  const halfL = length / 2;
  const X_REAR_BUMPER  = -halfL;
  const X_TRUNK_LIP    = -halfL + 0.32;
  const X_C_PILLAR     = -halfL + 1.10;
  const X_ROOF_REAR    = -halfL + 1.85;
  const X_ROOF_FRONT   = +0.62;            // longer roofline (streamline update)
  const X_COWL         = +1.25;            // windshield base (faster rake)
  const X_HOOD_MID     = +1.90;
  const X_FRONT_FASCIA = +halfL - 0.05;
  const X_FRONT        = +halfL;

  const rearWheelX  = -bodyCenterX;
  const frontWheelX = wheelbase - bodyCenterX;
  // Wheel arch: wider than tall, so the entire wheel sits inside the
  // cutout instead of being half-buried by the body. archHalfW is the
  // X-extent (each side of wheel centre); archHeight is the Y-extent from
  // Y_LOW to the peak. Tire diameter is 2*wheelRadius ≈ 0.76 m; this
  // gives the arch ~7 cm of clearance above the tire top.
  const archHalfW   = wheelRadius + 0.20;
  const archHeight  = wheelRadius * 1.80;
  const archPeakY   = Y_LOW + archHeight;

  // ---------- Side-profile Shape ----------
  const shape = new THREE.Shape();

  // Start at the rear bumper bottom-rear corner and trace COUNTER-CLOCKWISE
  // (when viewed from +Z) so the shape interior sits to the path's right.
  shape.moveTo(X_REAR_BUMPER + 0.06, Y_LOW);
  shape.quadraticCurveTo(X_REAR_BUMPER, Y_LOW, X_REAR_BUMPER, Y_LOW + 0.18);
  shape.lineTo(X_REAR_BUMPER, Y_REAR_FASCIA);

  // Single convex fastback arc: rear-fascia top → roof rear, control
  // anchored at roof height so the silhouette bulges OUT (proper coupé
  // hatchback profile). The previous build chained a trunk-lid `lineTo`
  // into two quadratics whose control points sat BELOW the chord — that
  // pulled the silhouette into a visibly concave dip at the C-pillar.
  shape.quadraticCurveTo(X_C_PILLAR, Y_ROOF, X_ROOF_REAR, Y_ROOF);

  // Roof from rear to front-of-roof: subtle convex arch (peak just behind
  // centre). The straight-line connection to the windshield top below is
  // unchanged.
  shape.quadraticCurveTo(
    (X_ROOF_REAR + X_ROOF_FRONT) / 2,
    Y_ROOF + 0.015,
    X_ROOF_FRONT,
    Y_ROOF - 0.04,
  );

  // Windshield: ONE cubic whose first control sits on the roof's exit
  // tangent (G1 at the A-pillar — no silhouette kink), arcing down to the
  // hood line. Then a tangent-matched S-blend through the cowl onto a flat
  // hood — this replaces the old quadratic + 8 cm cowl STEP + flat lineTo,
  // which read as a notched, un-streamlined profile from the side.
  shape.bezierCurveTo(X_ROOF_FRONT + 0.38, Y_ROOF - 0.07,
                      X_COWL - 0.19, Y_BELT + 0.17,
                      X_COWL, Y_HOOD + 0.05);
  shape.quadraticCurveTo(X_COWL + 0.11, Y_HOOD_LINE, X_HOOD_MID, Y_HOOD_LINE);

  // Front fascia and front bumper.
  shape.quadraticCurveTo(X_FRONT_FASCIA, Y_HOOD_FRONT, X_FRONT, Y_FRONT_FASCIA);
  shape.lineTo(X_FRONT, Y_FRONT_BUMPER);
  shape.quadraticCurveTo(X_FRONT, Y_LOW, X_FRONT - 0.06, Y_LOW);

  // Bottom edge with two wheel-arch cutouts (the body silhouette dips up
  // into the wheel wells; the wheels are rendered separately and poke
  // through these gaps). Each arch is two quadratic curves forming a
  // quarter-ellipse on each side — wider than tall so the wheel clears.
  shape.lineTo(frontWheelX + archHalfW, Y_LOW);
  shape.quadraticCurveTo(frontWheelX + archHalfW, archPeakY, frontWheelX, archPeakY);
  shape.quadraticCurveTo(frontWheelX - archHalfW, archPeakY, frontWheelX - archHalfW, Y_LOW);
  shape.lineTo(rearWheelX + archHalfW, Y_LOW);
  shape.quadraticCurveTo(rearWheelX + archHalfW, archPeakY, rearWheelX, archPeakY);
  shape.quadraticCurveTo(rearWheelX - archHalfW, archPeakY, rearWheelX - archHalfW, Y_LOW);
  shape.lineTo(X_REAR_BUMPER + 0.06, Y_LOW);

  // Extrude across the body width with a soft bevel for rounded edges.
  const bodyDepth = width * 0.94;
  const bodyGeom = new THREE.ExtrudeGeometry(shape, {
    depth: bodyDepth,
    bevelEnabled: true,
    bevelThickness: 0.035,
    bevelSize: 0.035,
    bevelSegments: 3,
    steps: 1,
    curveSegments: 28,
  });
  bodyGeom.translate(0, 0, -bodyDepth / 2);

  const body = new THREE.Mesh(bodyGeom, bodyMat);
  body.castShadow = true;
  body.receiveShadow = true;
  bodyGroup.add(body);

  // ---------- DLO (side-window outline) ----------
  // Flat ShapeGeometry placed just outside the body's lateral surfaces.
  // It reads as tinted glass overlaid on the painted body — sufficient at
  // typical orbit distances; we don't need true cutouts.
  const dlo = new THREE.Shape();
  dlo.moveTo(X_COWL - 0.12, Y_BELT + 0.02);
  dlo.lineTo(X_ROOF_FRONT - 0.05, Y_ROOF - 0.06);
  dlo.lineTo(X_ROOF_REAR + 0.10, Y_ROOF - 0.04);
  dlo.quadraticCurveTo(X_C_PILLAR + 0.22, Y_ROOF - 0.18, X_C_PILLAR + 0.10, Y_BELT + 0.08);
  dlo.lineTo(X_TRUNK_LIP + 0.25, Y_BELT + 0.07);
  dlo.lineTo(X_COWL - 0.12, Y_BELT + 0.02);

  const dloGeom = new THREE.ShapeGeometry(dlo, 24);
  for (const sign of [-1, 1]) {
    const win = new THREE.Mesh(dloGeom, glassMat);
    win.position.z = sign * (bodyDepth / 2 + 0.020);
    bodyGroup.add(win);
  }

  // ---------- Headlight blade ----------
  const headStrip = new THREE.Mesh(
    new THREE.BoxGeometry(0.05, 0.06, width * 0.80),
    new THREE.MeshBasicMaterial({ color: 0xfff1c0 }),
  );
  headStrip.position.set(X_FRONT - 0.015, Y_FRONT_FASCIA + 0.04, 0);
  bodyGroup.add(headStrip);

  // ---------- Taillight blade ----------
  const tailStrip = new THREE.Mesh(
    new THREE.BoxGeometry(0.04, 0.05, width * 0.80),
    new THREE.MeshBasicMaterial({ color: 0xc63b3b }),
  );
  tailStrip.position.set(X_REAR_BUMPER + 0.015, Y_REAR_FASCIA + 0.04, 0);
  bodyGroup.add(tailStrip);

  // ---------- Mirrors (door-mounted, slim) ----------
  for (const sign of [-1, 1]) {
    const mirror = new THREE.Mesh(
      new THREE.BoxGeometry(0.12, 0.08, 0.18),
      bodyMat,
    );
    mirror.position.set(X_COWL - 0.28, Y_BELT + 0.11, sign * (width * 0.51));
    mirror.castShadow = true;
    bodyGroup.add(mirror);
  }

  // ---------- Rocker / sill accent ----------
  // Dark trim along the bottom of each side, between the two arches.
  const rockerLen = (frontWheelX - rearWheelX) - 1.6 * archHalfW;
  for (const sign of [-1, 1]) {
    const rocker = new THREE.Mesh(
      new THREE.BoxGeometry(rockerLen, 0.10, 0.025),
      accentMat,
    );
    rocker.position.set(
      (rearWheelX + frontWheelX) / 2,
      Y_LOW + 0.045,
      sign * (bodyDepth / 2 + 0.02),
    );
    bodyGroup.add(rocker);
  }

  // ---------- Wheels (in OUTER group; rear at x=0, front at x=wheelbase) ----------
  const rearLeft = makeWheel();
  rearLeft.position.set(0, wheelRadius, width / 2 - wheelInset);
  outerGroup.add(rearLeft);

  const rearRight = makeWheel();
  rearRight.position.set(0, wheelRadius, -(width / 2 - wheelInset));
  outerGroup.add(rearRight);

  const frontLeft = new THREE.Group();
  frontLeft.position.set(wheelbase, wheelRadius, width / 2 - wheelInset);
  const flWheel = makeWheel();
  frontLeft.add(flWheel);
  outerGroup.add(frontLeft);

  const frontRight = new THREE.Group();
  frontRight.position.set(wheelbase, wheelRadius, -(width / 2 - wheelInset));
  const frWheel = makeWheel();
  frontRight.add(frWheel);
  outerGroup.add(frontRight);

  return {
    group: outerGroup,
    bodyGroup,
    // Body's metal roof peak Y and the X at which it peaks, in body-local
    // coords. The vehicle wrapper uses these to place the heading-arrow
    // marker without poking into private parts.
    topY: Y_ROOF,
    roofPeakX: X_ROOF_FRONT - 0.40,
    materials: { bodyMat, glassMat, accentMat },
    parts: { body, frontLeft, frontRight, rearLeft, rearRight },
    // The four roll-spinners (tire/hub/spokes/marker), for the driving
    // wheel-roll animation in vehicle_mesh.js.
    spinners: [
      rearLeft.userData.spin,
      rearRight.userData.spin,
      flWheel.userData.spin,
      frWheel.userData.spin,
    ],
    setWheelbase(wb) {
      bodyGroup.position.x = wb / 2 + bodyAsymOffset;
      frontLeft.position.x = wb;
      frontRight.position.x = wb;
    },
  };
}
