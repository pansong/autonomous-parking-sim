import * as THREE from 'three';
import { ARENA, VEHICLE } from '../config.js';
import { buildCarMesh } from '../rendering/car_mesh.js';
import { TOKENS } from '../rendering/tokens.js';

// Builds three.js meshes for ground, walls, parked cars, slot outline, lanes.
// Returns { group, dispose() }. The whole world is one group so we can easily
// rebuild on scenario change.
//
// MATERIALS-ONLY rewrite for the v0.3 instrumentation pass: all colors and
// surface treatments now come from `TOKENS` (which mirrors the CSS oklch
// tokens). Geometry, layout, and scenario logic are untouched.

export function buildWorld(scenario) {
  const group = new THREE.Group();
  group.name = 'world';

  // ---- Ground: dark base + 1 m / 5 m grid overlay ----
  // The texture bakes BOTH the dark base and the grid lines into the same
  // canvas; the material color is white so MeshStandardMaterial doesn't
  // multiply the dark base into the grid pixels (which would crush the
  // contrast and make the grid disappear).
  const groundGeo = new THREE.PlaneGeometry(ARENA.halfWidth * 2, ARENA.halfLength * 2);
  groundGeo.rotateX(-Math.PI / 2);
  const gridTex = makeGridTexture(ARENA.halfWidth * 2, ARENA.halfLength * 2);
  const groundMat = new THREE.MeshStandardMaterial({
    color: 0xffffff,
    map: gridTex,
    // Near-matte asphalt: just a trace of IBL sheen. Kept low so the ground
    // doesn't read as a strong mirror of the scene.
    roughness: 0.92,
    metalness: 0.0,
    envMapIntensity: 0.18,
  });
  const ground = new THREE.Mesh(groundGeo, groundMat);
  ground.receiveShadow = true;
  group.add(ground);

  // ---- Arena walls ----
  const wallMat = new THREE.MeshStandardMaterial({
    color: TOKENS.wall,
    roughness: 0.92,
    metalness: 0.0,
  });
  const w = ARENA.halfWidth;
  const l = ARENA.halfLength;
  const t = ARENA.wallThickness;
  const h = ARENA.wallHeight;
  const walls = [
    new THREE.Mesh(new THREE.BoxGeometry(w * 2 + t * 2, h, t), wallMat),
    new THREE.Mesh(new THREE.BoxGeometry(w * 2 + t * 2, h, t), wallMat),
    new THREE.Mesh(new THREE.BoxGeometry(t, h, l * 2), wallMat),
    new THREE.Mesh(new THREE.BoxGeometry(t, h, l * 2), wallMat),
  ];
  walls[0].position.set(0, h / 2, -l - t / 2);
  walls[1].position.set(0, h / 2, l + t / 2);
  walls[2].position.set(-w - t / 2, h / 2, 0);
  walls[3].position.set(w + t / 2, h / 2, 0);
  walls.forEach((m) => {
    m.castShadow = true;
    m.receiveShadow = true;
    group.add(m);
  });

  // ---- Driving-lane stripes (decorative center line) ----
  // The original Phase 1 dim (TOKENS.line @ 0.75) made the road markings
  // disappear entirely. Lifted to --text-2 so the centre line reads as a
  // proper mid-grey lane marking — visible against the ground grid
  // without competing with the amber trajectory.
  const stripeMat = new THREE.MeshBasicMaterial({
    color: TOKENS.text2,
    transparent: true,
    opacity: 0.85,
  });
  for (let x = -w + 1; x < w - 1; x += 2) {
    const stripe = new THREE.Mesh(new THREE.PlaneGeometry(0.8, 0.12), stripeMat);
    stripe.rotation.x = -Math.PI / 2;
    stripe.position.set(x + 0.4, 0.005, -1.0);
    group.add(stripe);
  }

  // ---- Parked cars (obstacles) ----
  const parkedColors = [TOKENS.parkedA, TOKENS.parkedB];
  scenario.obstacles.forEach((ob, i) => {
    const car = makeParkedCar(parkedColors[i % parkedColors.length]);
    // Outer group origin is rear-axle midpoint; shift so the box's CENTER
    // (used by the OBB collision boxes in scenarios.js) lands at (cx, cz).
    const bodyOffset = VEHICLE.length / 2 - VEHICLE.rearOverhang;
    car.position.set(
      ob.cx - Math.cos(ob.theta) * bodyOffset,
      0,
      ob.cz - Math.sin(ob.theta) * bodyOffset,
    );
    car.rotation.y = -ob.theta;
    group.add(car);
  });

  // ---- Slot outline ----
  group.add(makeSlotOutline(scenario.slot));

  // ---- Lane lines (scenario-specific) ----
  if (scenario.lanes) {
    scenario.lanes.forEach((seg) => {
      group.add(makeGroundLine(seg[0], seg[1], TOKENS.text2, 0.08));
    });
  }

  // ---- Barrier ----
  if (scenario.barrier && scenario.barrier.enabled) {
    group.add(makeBarrier(scenario.barrier));
  }

  return {
    group,
    dispose() {
      group.traverse((obj) => {
        if (obj.geometry) obj.geometry.dispose();
        if (obj.material) {
          if (Array.isArray(obj.material)) obj.material.forEach((m) => m.dispose());
          else obj.material.dispose();
        }
      });
      gridTex.dispose();
    },
  };
}

function makeParkedCar(bodyColor) {
  // Parked cars are matte (not freshly waxed): a lambertian-leaning preset
  // (roughness 0.75 / metalness 0.15) so the cool key light doesn't blow out
  // their roofs. The ego uses a satin finish (0.30 / 0.50) for its light-slate paint.
  // These must be passed as opts — the paint material only exists after the
  // async glTF load, so mutating car.materials.bodyMat here would only touch
  // the throwaway placeholder.
  const car = buildCarMesh({
    wheelbase: VEHICLE.wheelbaseDefault,
    bodyColor,
    metalness: 0.15,
    roughness: 0.75,
    accentColor: TOKENS.line,
    showHeadlights: false, // parked cars have lights off
    showTailLights: false,
  });
  return car.group;
}

function makeSlotOutline(slot) {
  const w = slot.halfX * 2;
  const d = slot.halfZ * 2;
  const pts = [
    new THREE.Vector3(-w / 2, 0.01, -d / 2),
    new THREE.Vector3(w / 2, 0.01, -d / 2),
    new THREE.Vector3(w / 2, 0.01, d / 2),
    new THREE.Vector3(-w / 2, 0.01, d / 2),
    new THREE.Vector3(-w / 2, 0.01, -d / 2),
  ];
  const geom = new THREE.BufferGeometry().setFromPoints(pts);
  const mat = new THREE.LineBasicMaterial({ color: TOKENS.text2 });
  const line = new THREE.Line(geom, mat);
  line.position.set(slot.cx, 0, slot.cz);
  line.rotation.y = -slot.theta;
  return line;
}

// Amber hazard bollard with a chevron decal on the long faces. Reads as a
// caution obstacle; amber no longer competes with the planned-path line now
// that --signal is green.
function makeBarrier(b) {
  const grp = new THREE.Group();
  const w = b.halfLen * 2;
  const d = b.halfWid * 2;
  const h = 0.8;

  // Long-face texture: repeating diagonal chevrons (procedural CanvasTexture).
  // Repeats along the long axis to keep stripe scale roughly constant.
  const longFaceTex = makeChevronTexture();
  longFaceTex.wrapS = THREE.RepeatWrapping;
  longFaceTex.repeat.set(Math.max(1, w / 1.6), 1);

  const longFaceMat = new THREE.MeshStandardMaterial({
    color: TOKENS.barrier,
    map: longFaceTex,
    roughness: 0.78,
    metalness: 0.05,
  });
  const plainMat = new THREE.MeshStandardMaterial({
    color: TOKENS.barrier,
    roughness: 0.85,
    metalness: 0.05,
  });

  // Apply chevron texture only to the two long faces (front/back of the
  // box); leave top/bottom/left/right matte concrete. BoxGeometry face order
  // for [+X, -X, +Y, -Y, +Z, -Z] when set up as material array.
  const matArr = [plainMat, plainMat, plainMat, plainMat, longFaceMat, longFaceMat];
  const body = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), matArr);
  body.position.y = h / 2;
  body.castShadow = true;
  body.receiveShadow = true;
  grp.add(body);

  grp.position.set(b.cx, 0, b.cz);
  grp.rotation.y = -b.theta;
  return grp;
}

function makeGroundLine(p0, p1, color, thickness) {
  const dx = p1[0] - p0[0];
  const dz = p1[1] - p0[1];
  const len = Math.hypot(dx, dz);
  const geom = new THREE.PlaneGeometry(len, thickness);
  geom.rotateX(-Math.PI / 2);
  const mat = new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.65 });
  const mesh = new THREE.Mesh(geom, mat);
  mesh.position.set((p0[0] + p1[0]) / 2, 0.012, (p0[1] + p1[1]) / 2);
  mesh.rotation.y = -Math.atan2(dz, dx);
  return mesh;
}

// ---------- Procedural textures ----------

// Full ground texture: an asphalt-like SURFACE rather than a wireframe.
// Base fill + procedural grain speckle + a SUBTLE 1 m / 5 m reference grid.
// Drawn at 64 px/m and baked into one canvas (the consuming material uses
// color:white so RGB shows through unmultiplied). The grain is what makes
// it read as pavement; the grid sits at reduced alpha so it's a faint
// reference, not the dominant feature it used to be.
function makeGridTexture(widthM, depthM) {
  const PX_PER_M = 64;
  const cw = Math.round(widthM * PX_PER_M);
  const ch = Math.round(depthM * PX_PER_M);
  const canvas = document.createElement('canvas');
  canvas.width = cw;
  canvas.height = ch;
  const ctx = canvas.getContext('2d');

  const toCss = (hex) => '#' + hex.toString(16).padStart(6, '0');

  // Base asphalt fill.
  ctx.fillStyle = toCss(TOKENS.groundBase);
  ctx.fillRect(0, 0, cw, ch);

  // Grain: scatter small speckles in the groundNoise color at low alpha for
  // a believable aggregate texture. This is the difference between "road
  // surface" and "wireframe on a void".
  ctx.fillStyle = toCss(TOKENS.groundNoise);
  const speckles = Math.min(16000, Math.round((cw * ch) / 320));
  for (let i = 0; i < speckles; i++) {
    const x = Math.random() * cw;
    const y = Math.random() * ch;
    const s = Math.random() < 0.5 ? 1 : 2;
    ctx.globalAlpha = 0.04 + Math.random() * 0.10;
    ctx.fillRect(x, y, s, s);
  }
  ctx.globalAlpha = 1;

  // No technical grid: it read as a wireframe. The asphalt now reads from
  // its base + grain alone, lit by the IBL environment. Lane / bay markings
  // are drawn as separate ground geometry, not baked into this surface.

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 8;
  return tex;
}

// Diagonal-chevron stripe pattern in --text-2 over a transparent base; tiles
// once per ~1.6 m of barrier length.
function makeChevronTexture() {
  const W = 128;
  const H = 32;
  const canvas = document.createElement('canvas');
  canvas.width = W;
  canvas.height = H;
  const ctx = canvas.getContext('2d');
  ctx.clearRect(0, 0, W, H);

  const stripeColor = '#' + TOKENS.text2.toString(16).padStart(6, '0');
  ctx.fillStyle = stripeColor;
  // Diagonal stripes 14 px wide, 18 px apart, 45°.
  const stripeW = 14;
  const period = 32;
  for (let off = -H; off < W + H; off += period) {
    ctx.beginPath();
    ctx.moveTo(off, 0);
    ctx.lineTo(off + H, H);
    ctx.lineTo(off + H + stripeW, H);
    ctx.lineTo(off + stripeW, 0);
    ctx.closePath();
    ctx.fill();
  }

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}
