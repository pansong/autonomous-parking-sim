// Shared constants. Units: meters, seconds, radians.

// Vehicle modelled: EXEED Sterra ES (2024). Dimensions, wheelbase,
// overhangs, track width, and steering specs from the OEM 2024 datasheet.
// Steering: ±400° steering-wheel sweep through a 12.1:1 lock-to-lock
// ratio, giving a road-wheel max of (400 / 12.1) ≈ 33.06°.
// (The actual ratio curve is non-linear — ~13:1 near centre, 12.1:1 at
// 360° lock — engineer-confirmed. The single-ratio model
// uses the lock-to-lock value, which sets R_min and dominates parking-
// scale tan() kinematics.)
const STEERING_RATIO = 12.1;
// Steering-wheel sweep is ±400° (1.111... revolutions) from centre —
// per the 2024 datasheet. Was ±450° (1.25 rev) in an earlier draft;
// corrected after the engineer-supplied datasheet.
const STEERING_WHEEL_LOCK_REVS = 400 / 360;

export const VEHICLE = {
  // Body width without mirrors — used by the visual mesh, the planner's
  // collision OBB, and scenarios.js. The visual mirror sticks out ~11 cm
  // per side (`car_mesh.js:307–315`), which is comfortably inside the
  // hard-clearance padding (the per-tier `hardClear`, ≥0.15 m — see
  // DIFFICULTY_PRESETS in main.js), so the body-only contour suffices.
  width: 1.978,
  // Reference value: lateral extreme including folded-out mirrors. Kept for
  // documentation; not consumed by collision (the mirror stick-out fits
  // inside the hardClear padding, so the body inflation already covers it).
  widthWithMirrors: 2.189,
  length: 4.945,
  height: 1.698,
  wheelbaseDefault: 3.0,
  frontOverhang: 0.884,
  rearOverhang: 1.055,
  wheelRadius: 0.382,
  wheelWidth: 0.255,
  // Track width (centre-to-centre between L and R wheels). Datasheet:
  // front = rear = 1.695 m. Currently informational — the procedural
  // vehicle mesh still places wheels at the body edges, not at the true
  // track. Wiring it through is a visual refinement; the collision OBB
  // is the body width, not the track, regardless.
  trackWidth: 1.695,
  modelName: 'EXEED Sterra ES',
  modelYear: 2024,
  steeringRatio: STEERING_RATIO,
  steeringWheelLockRevs: STEERING_WHEEL_LOCK_REVS,
  maxSteerDegDefault: (STEERING_WHEEL_LOCK_REVS * 360) / STEERING_RATIO,
  // Parking-speed caps tuned for realistic low-speed parking: forward creep
  // ~0.85 m/s, reverse ~0.62 m/s, + small headroom. (Independent of steering
  // ratio.)
  maxSpeedFwd: 0.9,
  maxSpeedRev: 0.65,
  // Steering-wheel angular rate cap (deg/s). A real APS at parking speed runs
  // ~500°/s. Used to be a UI slider, now a fixed constant since vehicle specs
  // aren't user-tunable.
  maxSwRateDegS: 500,
  goalToleranceXY: 0.25,
  goalToleranceYaw: (5 * Math.PI) / 180,
};

// Steering-alignment tolerance (rad, road-wheel). HA*'s constant-curvature
// primitives meet at junctions where the planned δ steps discontinuously
// (straight→full-lock = +33° in one waypoint). A real Ackermann actuator
// can't snap the wheels while rolling — a production APS halts and rotates
// them in place at a cusp.
// So the car only rolls when its wheels are within this of the segment's
// planned δ; beyond it, it stops and steers. The SAME threshold partitions
// the velocity profile (`kinematifyPath`, main.js) so the car decelerates to
// 0 BEFORE each such junction and accelerates from 0 after — keeping speed
// AND steering continuous. Both consumers MUST use this one value or they
// disagree on where the stops are (speed would jump 0→cruise on resume).
// ~3°: within a primitive δ is constant (sub-0.1° sampling wobble doesn't
// trip it); at a primitive junction δ steps ≥5°, so it fires cleanly there.
export const STEER_ALIGN_TOL = (3 * Math.PI) / 180;

// Closed-loop path-tracking control (ROLL mode only — item 3 keeps the tracker
// feed-forward for stop / cusp / terminal). Two pluggable controllers drive the
// steering by FEEDBACK on the smooth path GEOMETRY instead of `kinematifyPath`'s
// staircase δ; the A/B winner becomes the roll default. Gains live here (not
// hard-coded) so the controllers stay tunable.
export const CONTROL = {
  // FF+FB: δ = δ_ff(path curvature) + (kE·cross-track + kTheta·heading)·dir, evaluated
  // at a LOOK-AHEAD point. The look-ahead's phase lead is what keeps the REVERSE rolls
  // stable — a pure rear-axle cross-track is non-minimum-phase in reverse (the prior
  // plain-PD attempt diverged there).
  lookahead: 0.8, // m along the path, in the motion direction
  kE: 0.9,        // road-wheel rad per metre of look-ahead lateral offset
  kTheta: 0.7,    // road-wheel rad per rad of heading error
  stopFbScale: 0.1, // STOP-mode FF+FB scales the feedback DOWN: the FF (exact planned δ)
  // already tracks the raw HA* arcs, so the FB only needs to gently correct drift — a
  // strong FB amplifies the reverse non-minimum-phase on tight back-ins. ~0 on the exact
  // path either way; small keeps the closed-loop stop stable + comfortable.
  // MPC: short receding horizon, hand-rolled Gauss-Newton (no external solver). The
  // prediction step is COARSER than the tracker's 1/60 s so a modest horizon still looks
  // ~1 m ahead; δ_0 is applied each frame and the whole solve re-runs (warm-started).
  mpcHorizon: 10, // prediction steps
  mpcDt: 0.1,     // s — MPC prediction step (≈ 6 tracker frames)
  // Tracking-DOMINANT (the smoothing comes mostly from the predictive horizon, not the
  // rate penalty); tuned so the gentle perp-head roll smooths toward a ~133 dps target
  // (→ ~145) while every cell still tracks to < 1 cm.
  mpcWTrack: 1000,  // cross-track² weight
  mpcWHeading: 100, // heading² weight
  mpcWRate: 50,     // steering-RATE² weight — the smoothing term
  mpcWEff: 0.001,   // steering effort² (regularization)
  mpcGnIters: 3,  // Gauss-Newton iterations per step
};

export const SIM = {
  dtFixed: 1 / 60,
  // Cap sub-steps per frame so a hung tab waking up with a huge dt
  // doesn't simulate a half-second of motion in one go. 16 also gives
  // headroom for the 4× sim-speed slider (4×/60fps ≈ 4 sub-steps; 4× at
  // 30fps ≈ 8; we leave room for variation).
  maxStepsPerFrame: 16,
};

// Runtime proximity safety monitor thresholds (per-side metres, bare body →
// nearest obstacle/arena). DEFENSE-IN-DEPTH: the plan-time drive-gate
// (`driveOutcome`, DRIVEN_FLOOR = 0.20 m) already guarantees the realised drive
// never comes within 0.20 m, so on a correctly-planned park the monitor stays in
// the clear/warn bands and never STOPS — it's a watchdog that catches a future
// regression / divergence / manual interference, mirrors a real USS warn→auto-brake,
// and makes the safety layer visible. PROX_WARN_M is the sensor-floor caution (amber);
// PROX_STOP_M is the imminent-contact emergency halt (a vehicle-dynamics call).
export const PROX_WARN_M = 0.20;
export const PROX_STOP_M = 0.12;

// Emergency-stop BRAKING (the runtime safety backstop, main.js). Instead of a teleport-
// halt, the E-stop commands a CONTROLLED DECELERATION to a stop, like a real ADCU E-stop.
// EMERGENCY_DECEL is in the MEB/RAEB low-speed-maneuvering band (-3 to -5 m/s² ≈ 0.3-0.5 g);
// -4 m/s² ≈ 0.41 g balances prompt stopping with comfort. The trigger is PREDICTIVE: brake
// when the obstacle is within the braking distance v²/(2·decel) + ESTOP_MARGIN, so the car
// stops ~ESTOP_MARGIN short of it. On a correctly-planned park (≥0.20 m floor) the trigger
// (≤ ~0.17 m at parking speed) never fires — it's a backstop for a disturbance/divergence.
export const EMERGENCY_DECEL = 4.0; // m/s² (E-stop deceleration; -4 m/s² ≈ 0.41 g)
export const ESTOP_MARGIN = 0.10;   // m — the gap the braked stop leaves before the obstacle

// Scene colors live theme-aware in rendering/tokens.js (the old COLORS export
// here went unreferenced once the ego moved there too, and was removed).

export const ARENA = {
  halfWidth: 18,
  halfLength: 14,
  wallThickness: 0.3,
  wallHeight: 0.6,
};
