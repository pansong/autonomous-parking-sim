// Each scenario describes a parking task in absolute world coordinates.
//   start:     vehicle initial pose { x, z, theta }
//   goal:      target parked pose   { x, z, theta }
//   obstacles: array of OBBs        { cx, cz, halfX, halfZ, theta, kind }
//   slot:      visual marker for the target slot (renders as outline)
//   lanes:     painted lane markings
//   arena:     half-extents for boundary-collision checks

import { ARENA, VEHICLE } from '../config.js';

const HALF_LEN = VEHICLE.length / 2;
const HALF_WID = VEHICLE.width / 2;

// Distance from rear axle to body center along heading.
// Body center sits between front and rear bumpers; rear axle is `rearOverhang`
// from the rear bumper; so body center = rear axle + (length/2 - rearOverhang).
const BODY_OFFSET = VEHICLE.length / 2 - VEHICLE.rearOverhang;

// Slot represents a perception-detected target area, NOT a real-world parking
// bay. The geometry is the vehicle footprint plus a small mirror/tolerance
// margin so the outline reads as "park here", not "here is a roomy bay".
//   longitudinal margin: 0.10 m per end  (pose tolerance)
//   lateral margin:      0.20 m per side (rear-view mirrors ~0.15 m + tolerance)
const SLOT_HALF_LEN = HALF_LEN + 0.10; // 2.35 m
const SLOT_HALF_WID = HALF_WID + 0.20; // 1.10 m

// Default barrier — an amber caution barrier (lane edge / curb), the kind
// used in real lots to fence off lanes or zones. Enabled per scenario;
// users can drag/resize/orient via the UI.
function defaultBarrier() {
  return {
    enabled: true,
    cx: 0,
    cz: -7,
    halfLen: 10,   // 20 m total length
    halfWid: 0.25, // 0.5 m thickness
    theta: 0,      // parallel to driving lane
  };
}

// Convert a desired *body-center* parked pose into the *rear-axle* goal pose
// the planner (which works in rear-axle coords) actually consumes.
export function bodyToRearAxle(cx, cz, theta) {
  return {
    x: cx - Math.cos(theta) * BODY_OFFSET,
    z: cz - Math.sin(theta) * BODY_OFFSET,
    theta,
  };
}

function parkedCar(cx, cz, theta = 0) {
  return {
    cx,
    cz,
    halfX: HALF_LEN,
    halfZ: HALF_WID,
    theta,
    kind: 'parked-car',
  };
}

// Bay-line markings: pairs of points on the ground.
export function rectLines(cx, cz, halfX, halfZ, theta = 0) {
  const c = Math.cos(theta);
  const s = Math.sin(theta);
  const corner = (sx, sz) => [
    cx + c * sx * halfX - s * sz * halfZ,
    cz + s * sx * halfX + c * sz * halfZ,
  ];
  const c00 = corner(-1, -1);
  const c10 = corner(1, -1);
  const c11 = corner(1, 1);
  const c01 = corner(-1, 1);
  return [
    [c00, c10],
    [c10, c11],
    [c11, c01],
    [c01, c00],
  ];
}

// Flip the goal heading by π for back-in maneuvers. Body center stays in the
// slot; only the rear-axle position changes (because the offset reverses).
function applyDirection(scenario, direction) {
  if (direction !== 'back_in' || scenario.name === 'Parallel') return scenario;
  const slot = scenario.slot;
  const flipped = scenario.goal.theta + Math.PI;
  const next = {
    ...scenario,
    goal: bodyToRearAxle(slot.cx, slot.cz, flipped),
  };
  // Angled back-in (reversing into a 60° bay) needs the lane-edge swing room the
  // default barrier occupies: it's no-path WITH the barrier and feasible without
  // it at every tier (floor still gate-guaranteed vs the parked cars). The earlier
  // "angled back-in is geometrically infeasible" claim was wrong — it was this
  // barrier, never tested without it. Disable it for the back-in DEFAULT only; the
  // user can re-enable from the Scene tab (and will then correctly see no-path).
  if (scenario.name === 'Angled' && scenario.barrier) {
    next.barrier = { ...scenario.barrier, enabled: false };
  }
  return next;
}

// ---- Parallel ----
function parallel(opts = {}) {
  // Two parked cars along the +X direction near +Z curb. Slot between them.
  // Slot is the perception target (vehicle-tight); parked cars sit far enough
  // apart to leave a Reeds-Shepp LRL maneuver clearance. Parallel parking is
  // inherently cusped (back-in + pull-forward), so it's stop-and-steer at every
  // tier — the dial scales the slot LENGTH (tightness), not the driving style.
  const curbZ = 4.5;
  const slotCenterX = 0;
  const slotCenterZ = curbZ;
  const carCx = opts.carCx ?? (HALF_LEN + 4.6); // 7.07 m (~1.86x len) — Normal default
  // that still holds a sensor-safe ~32 cm swept clearance with a clean single-sweep.
  // Tighter (≲1.8x) drops the swept S-apex to ~24 cm (ultrasonics would alarm).
  const obstacles = [
    parkedCar(-carCx, curbZ, 0),
    parkedCar(carCx, curbZ, 0),
  ];
  return {
    name: 'Parallel',
    start: { x: 7.0, z: -1.5, theta: 0 },
    goal: bodyToRearAxle(slotCenterX, slotCenterZ, 0),
    obstacles,
    slot: {
      cx: slotCenterX,
      cz: slotCenterZ,
      halfX: SLOT_HALF_LEN,
      halfZ: SLOT_HALF_WID,
      theta: 0,
    },
    lanes: rectLines(slotCenterX, slotCenterZ, SLOT_HALF_LEN, SLOT_HALF_WID),
    barrier: { ...defaultBarrier(), cx: 0, cz: 6.15 }, // curb wall N of the slot: swing apex clears it ~30 cm (a S barrier breaks the swing)
    arena: ARENA,
  };
}

// ---- Perpendicular ----
function perpendicular(opts = {}) {
  // Bays perpendicular to the driving lane (lane runs along +X); car drives
  // forward and turns ~90° into the bay. Geometry models a realistic ~7 m
  // longitudinal × ~6.2 m lateral approach, a gentle ~5.7 m turn radius, a
  // vehicle-tight slot, and a tight neighbour-car pitch.
  const bayCenterZ = 7.0;
  const slotCx = 0;
  const slotCz = bayCenterZ;
  // Neighbour pitch is scaled by the Parking-difficulty dial (TIGHTNESS): roomy
  // at Easy/Normal (optimizer rolls → steer-while-moving), tight at Tight/
  // Very-tight (multi-cusp stop-and-steer to the sensor floor). Default 3.2.
  const carPitch = opts.carPitch ?? 3.2;
  const obstacles = [
    parkedCar(-carPitch, bayCenterZ, Math.PI / 2),
    parkedCar(carPitch, bayCenterZ, Math.PI / 2),
  ];
  return {
    name: 'Perpendicular',
    start: { x: -7.0, z: -0.5, theta: 0 }, // default approach; perp head-in Normal (tier 2) deepens to (-8,-1.5) in getScenario for the gentle clothoid sweep (item 54)
    goal: bodyToRearAxle(slotCx, slotCz, Math.PI / 2),
    obstacles,
    // Slot's local +X is world +X (theta = 0). Car parks heading along world
    // +Z, so its lateral axis is world X → halfX is the lateral half-width.
    slot: {
      cx: slotCx,
      cz: slotCz,
      halfX: SLOT_HALF_WID,
      halfZ: SLOT_HALF_LEN,
      theta: 0,
    },
    lanes: rectLines(slotCx, slotCz, SLOT_HALF_WID, SLOT_HALF_LEN),
    barrier: { ...defaultBarrier(), cx: -3, cz: -2.15 }, // lane edge: ego clears it ~30 cm (tier-2 head-in moves it S to cz-3.15 in getScenario with the deeper start — item 54)
    arena: ARENA,
  };
}

// ---- Angled ----
function angled(opts = {}) {
  // 60° angled bay (between bay axis and the driving lane). Steeper than the
  // classic 45°: car drives along the lane, then makes a sharper turn into
  // the bay. All three vehicles (target + both neighbours) sit on a single
  // line parallel to the lane; X-pitch ≈ 2.7 m matches a tight commercial
  // 60° angled lot, and the heading-axis offset makes the OBBs clear each
  // other despite their bodies overlapping in X.
  const angle = Math.PI / 3;
  const slotCx = 0;
  const slotCz = 5.5;
  const xPitch = opts.xPitch ?? 2.7; // neighbour X-pitch — tier-scaled (Normal default)
  const obstacles = [
    parkedCar(slotCx - xPitch, slotCz, angle),
    parkedCar(slotCx + xPitch, slotCz, angle),
  ];
  return {
    name: 'Angled',
    start: { x: -8.0, z: -2.0, theta: 0 },
    goal: bodyToRearAxle(slotCx, slotCz, angle),
    obstacles,
    // Slot rotated by angle; local +X is along the car's body axis, so
    // halfX is the longitudinal half-length and halfZ the lateral half-width.
    slot: {
      cx: slotCx,
      cz: slotCz,
      halfX: SLOT_HALF_LEN,
      halfZ: SLOT_HALF_WID,
      theta: angle,
    },
    lanes: rectLines(slotCx, slotCz, SLOT_HALF_LEN, SLOT_HALF_WID, angle),
    barrier: { ...defaultBarrier(), cx: -3, cz: -3.6 }, // lane edge: same ~30 cm clearance as the cars
    arena: ARENA,
  };
}

export const SCENARIOS = {
  parallel: parallel(),
  perpendicular: perpendicular(),
  angled: angled(),
};

const FACTORIES = { parallel, perpendicular, angled };

// Per-(type, tier) slot tightness — the "Parking difficulty" dial scales the
// neighbour spacing so the dial selects one of TWO scenario "stories":
//   • Easy / Normal  → ROOMIER slot → the optimizer produces continuous-
//     curvature paths the tracker drives steer-while-moving (production-like
//     steering); achieved clearance is whatever the roll path needs (~0.30+ m).
//   • Tight / Very-tight → TIGHT slot → multi-cusp stop-and-steer parking down
//     to the ~0.20 m ultrasonic-sensor floor (tight-space capability).
// Values are the factory geometry arg; (type,tier) absent here uses the
// factory default (par/ang not yet tier-scaled — they use their default
// geometry at every tier for now; perpendicular is the calibrated vertical
// slice). The cusp CAP still comes from the dial value in main.js.
const TIGHTNESS = {
  // perpendicular carPitch (m): Normal roomy (roll → steer-while-moving),
  // Tight/Very-tight tight (stop-and-steer → sensor floor). Normal = 3.5: the
  // MINIMUM RELIABLE rolling pitch under the goal-reach gate (2026-05-30 sweep,
  // a local drive-audit harness). 3.3-3.4 are a marginal no-path/slow-plan dead-spot;
  // 3.5 is the first clean roll. Paired with the gentle SEARCH cap (TYPE_CLEAR
  // perpendicular searchSteerDeg 27°), the roll sits at a gentle single-sweep
  // radius (median R 5.90 m, SWM 0.76, ~18.3 s, +32 cm swept). Tight/Very-tight
  // keep full lock (R_min) to fit the tighter slot → stop-and-steer.
  // DIRECTION-AWARE (2026-06-01): the head-in roll widening (3.5) is a no-path
  // for BACK-IN — backing into the wider bay is a search-coverage no-path under
  // the bounded coarse search (non-monotonic artifact, not a true boundary).
  // Back-in is always stop-and-steer (full-lock search) and doesn't need the roll
  // pitch, so Normal back-in keeps the proven 3.2. See getScenario's merge.
  // The Easy / 0-cusp tier was REMOVED (2026-06-01): back-in is inherently cusped,
  // so a 0-cusp cap forced a degenerate forward LOOP (perp back-in drove a 47 m
  // circle); Normal is now the roomiest tier.
  perpendicular: { 2: { carPitch: 3.5, back_in: { carPitch: 3.2 } }, 4: { carPitch: 2.8 }, 8: { carPitch: 2.4 } },
  // angled xPitch (m): roomy→tight. 2.7 is the proven Normal value (rolls 0-cusp).
  // Angled (60° bay) can't do a K8 very-tight squeeze (no-path below ~2.5,
  // lower cusp ceiling — K8 is perp-only), so Very-tight caps at the Tight
  // value (2.55, angled's tightest feasible).
  angled: { 2: { xPitch: 2.7 }, 4: { xPitch: 2.55 }, 8: { xPitch: 2.55 } },
  // parallel carCx (m, neighbour centre X): scales slot length. 7.07 = Normal.
  // Always cusped → stop-and-steer; tightness sets the achieved clearance.
  // Very-tight loosened from 5.9 (no-path) to 6.2 (above the ~5.8 floor).
  parallel: { 2: { carCx: 7.07 }, 4: { carCx: 6.3 }, 8: { carCx: 6.2 } },
};

export function getScenario(key, direction = 'head_in', tier = 2) {
  const factory = FACTORIES[key] ?? FACTORIES.parallel;
  const base = (TIGHTNESS[key] || {})[tier] || {};
  // Direction-aware geometry: a tier may override its geometry per approach via
  // a nested `head_in`/`back_in` key (the factory ignores the extra key). Used
  // so perpendicular Normal can widen for the head-in roll yet keep the tighter
  // back-in pitch where the reverse maneuver's bounded search reaches the goal.
  const geom = { ...base, ...(base[direction] || {}) };
  const scenario = applyDirection(factory(geom), direction);
  // Perpendicular head-in NORMAL (tier 2) uses a DEEPER approach (8 m long × ~7.1 m
  // lat) so the gentle continuous-curvature clothoid single-sweep fits COMPACTLY
  // (item 54) — driven steering ~222 dps vs the ~500 the constant-radius arc forces.
  // Scoped to this ONE cell: the clothoid override (plan_pipeline) is gated to it, and
  // the tighter Tight/Very-tight tiers + the back-in keep the original start/barrier.
  if (key === 'perpendicular' && direction === 'head_in' && tier === 2) {
    scenario.start = { x: -8.0, z: -1.5, theta: 0 };
    if (scenario.barrier) scenario.barrier = { ...scenario.barrier, cz: -3.15 };
  }
  return scenario;
}
