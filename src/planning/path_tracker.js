// Feed-forward Ackermann kinematic integrator.
//
// The vehicle is driven by the planner's `(v(t), δ(t))` command stream:
// each frame, we sample the bracketing `(v_cmd, δ_cmd)` from the dense
// path at the current `tNow`, advance the bicycle ODE one midpoint step,
// and write the integrated `(x, z, θ)` back onto `vehicle`. Because the
// dense path is made Ackermann-compliant by construction in
// `plan_pipeline.js`'s `kinematifyPath` (arc-consistent: `v = arc/Δt`,
// chord curvature `κ = 2·sin(Δθ/2)/ds`, steering-lock clamped), the integrated trajectory
// reproduces the planner's `(x, z, θ)` to float precision — the vehicle
// genuinely follows the path, rather than being snapped to it.
//
// Cusp handling: an adjacent direction-flip pair `(a, b)` triggers a
// `SHIFT_HOLD_S` dwell during which `v_cmd = 0` is fed to the integrator
// (pose unchanged, since `dx = v·cos θ·dt = 0`). The steering δ is
// preserved through the dwell (real drivers don't straighten the wheels
// for a quick gear shift — snapping δ to 0 here renders as a visible
// flicker).

import { wrapAngle } from '../kinematics/ackermann.js';
import { VEHICLE, STEER_ALIGN_TOL } from '../config.js';
import { makeFffb } from './controllers/ff_fb.js';
import { makeMpc } from './controllers/mpc.js';
import { makeFfStop } from './controllers/ff_stop.js';

// Gear-shift dwell at a cusp. A real APS sits ~2 s at each direction change
// (shifting gear); we use 2.0 s.
const SHIFT_HOLD_S = 2.0;

// NSS-plant station pacing (S4a): the longitudinal reference may LEAD the
// measured station by at most this many seconds (keeps pulling the PI
// forward without ever running away from the lagging plant).
const PLANT_LEAD_S = 0.25;        // moving: reference leads the station by <=0.25 s
const PLANT_LEAD_LAUNCH_S = 1.2;  // at standstill the reference may idle further
                                  // ahead (the launch carrot: the MPC needs a
                                  // receding reference to develop the lock arc
                                  // and the PI a nonzero v_ref to pull away)

// Speed below which the car counts as "stopped" for the 'roll'-mode crank-in-
// place gate. Under the velocity profile's 0.05 m/s floor, so a creeping car
// steers-while-moving while a genuine standstill (start, cusp dwell) cranks
// the wheels first. (path_tracker step 3b, 'roll' mode.)
const V_EPS = 0.04;

// Resolve a closed-loop steering controller by name (ROLL mode only). 'fffb' =
// feed-forward + look-ahead PD; 'mpc' = short-horizon Gauss-Newton MPC (Phase B). null =
// feed-forward (the planner's staircase δ — stop mode, cusp/terminal, and the
// no-controller roll fallback the candidate ladder degrades to).
function makeController(kind) {
  if (kind === 'fffb') return makeFffb();
  if (kind === 'mpc') return makeMpc();
  if (kind === 'ffstop') return makeFfStop();
  return null;
}

export class PathTracker {
  constructor(path, vehicle, opts = {}) {
    this.vehicle = vehicle;
    this.dt = opts.dt ?? 1 / 60;
    this.done = false;
    this.path = path;
    this.tNow = 0;
    this.totalT = path.length > 0 ? path[path.length - 1].t : 0;
    this.dwellLeft = 0;
    this.dwellSatisfiedAt = -1; // last cusp index we've already dwelled at
    this.dwelling = false;      // in a cusp gear-shift dwell right now
    this.dwellTargetDelta = 0;  // outgoing steering angle to rotate to during it
    this.lastIdx = 0;
    // Set true once a cusp dwell completes. Pre-cusp (and every 0-cusp cell)
    // 'roll' steers WHILE MOVING (crank only from a standstill) → full SWM. The
    // POST-cusp reversal carries large δ-swings that the cap keeps PACE with but
    // can't CLOSE, so a lag persists and drives the path off → drift. Once past a
    // cusp, 'roll' therefore crank-halts at any off-target δ (like 'stop') to bound
    // that lag. So 0-cusp rolls keep their smooth steer-while-moving; cusped
    // reversals roll the smooth optimizer path with brief aligning halts (realistic
    // careful reversing) instead of the 36 cm drift that rejected them to raw HA*.
    this.afterCusp = false;
    // Driving mode: 'stop' = stop-and-steer at every junction (raw HA* arcs,
    // sharp δ-steps); 'roll' = steer WHILE MOVING (continuous-curvature
    // optimizer path), cranking in place only from a standstill. Set from the
    // accepted plan's mode tag (main.js) so tracker, velocity profile, and
    // drive-gate agree.
    this.mode = opts.mode ?? 'stop';
    this.prevV = 0; // last step's speed — gates crank-in-place vs steer-while-moving ('roll')
    // Closed-loop steering controller (null = open-loop feed-forward — the planner's
    // staircase δ; cusp/terminal handling). Active in BOTH 'roll' AND 'stop' modes: in
    // stop mode the controller still computes δ by FEEDBACK on the path geometry, and the
    // crank-halt gate below halts at the sharp junctions — a CLOSED-LOOP stop-and-steer
    // (the comfortable tight-bay maneuver, but feedback-driven, not open-loop). It
    // computes the TARGET δ each frame; step()'s rate-limit clamps the per-frame change so
    // the actuator cap is always honored (item 3: closed-loop when a controller is set).
    this.controller = opts.controller ? makeController(opts.controller) : null;
    this.controllerName = this.controller ? opts.controller : null; // so __captureDrive can replay the live tracker faithfully
    // Optional NSS plant adapter (src/plant/adapter.js). null = the ideal
    // kinematic bicycle (the default — and ALWAYS the planner's drive-gate
    // model; only the EXECUTION tracker gets a plant, per the CILS setup).
    // All command logic (dwell, crank, rate-limited δ) is identical in both
    // modes; the adapter replaces only the physics inside _integrate.
    this.plant = opts.plant ?? null;
    if (this.plant) this.plant.reset(typeof vehicle.delta === 'number' ? vehicle.delta : 0);
    // S4 tuner knobs (defaults = the proven sweep-v2 behavior; the S4b
    // coordinate-descent tuner explores these jointly with the CI gains):
    //   aGov     — governor decel margin (m/s²)
    //   govArc   — governor distance along-path (true) vs Euclidean chord
    //   pace     — reference clock: 'ratio' (v_act/v_cmd) | 'station' (clamped
    //              to [t(s), t(s)+lead], launch-lead at standstill)
    this.aGov = opts.aGov ?? 0.25;
    this.govArc = opts.govArc ?? false;
    this.pace = opts.pace ?? 'ratio';
    this.paceLead = opts.paceLead ?? PLANT_LEAD_S;
    this.paceLaunch = opts.paceLaunch ?? PLANT_LEAD_LAUNCH_S;
    if (this.plant && path.length > 1) {
      // STATION TABLE (S4a): cumulative unsigned arc length per waypoint.
      // The longitudinal reference is paced by the MEASURED station (the
      // pose's arc-length projection onto the path), not wall time.
      this.S = new Float64Array(path.length);
      for (let i = 1; i < path.length; i++) {
        this.S[i] = this.S[i - 1]
          + Math.hypot(path[i].x - path[i - 1].x, path[i].z - path[i - 1].z);
      }
      this.sAct = 0;
      this._stnIdx = 0;
    }
    this.L = VEHICLE.wheelbaseDefault;
    // Road-wheel steering-rate cap (rad/s): the SW-rate limit (deg/s) ÷ the
    // steering ratio. Enforced even at rest (the cusp dwell) so the wheels
    // rotate to the next segment's angle at a physical rate instead of
    // snapping in one frame.
    this.maxDeltaRate = ((VEHICLE.maxSwRateDegS * Math.PI) / 180) / VEHICLE.steeringRatio;

    // Snap the POSE to the start of the path so visualization is exact from
    // frame 0. Do NOT snap the steering: `path[0].delta` is often the first
    // segment's angle (up to full lock, ±400° SW), and snapping it made the
    // wheels jump from straight (idle, δ=0) to that angle the instant Start
    // was pressed — the "steering jumps to ±400° at Start" artefact. Leaving
    // δ at its current value (0 after placeEgoAtStart, or the live angle on a
    // mid-drive replan) lets the drive branch's stop-and-steer ramp it to the
    // first segment's angle at the rate cap, with v=0, before the car moves —
    // so δ is never snapped anywhere (cusp, terminal, junction, or start).
    if (path.length > 0) {
      const p0 = path[0];
      vehicle.x = p0.x;
      vehicle.z = p0.z;
      vehicle.theta = p0.theta;
      vehicle.v = 0;
      if (typeof vehicle.delta !== 'number') vehicle.delta = 0;
    }
  }

  step() {
    if (this.done) return { v: 0, delta: 0, done: true };

    const path = this.path;
    const N = path.length;
    if (N < 2) {
      this.done = true;
      return { v: 0, delta: 0, done: true };
    }

    // --- 1. Cusp dwell ---
    // Car stopped (v=0, pose frozen — `_integrate` with v=0 moves nothing).
    // The steering rotates from the incoming angle toward the OUTGOING
    // segment's angle at the road-wheel rate cap: a real actuator can't snap
    // the wheels instantly, even at rest. Hold the dwell until BOTH the
    // gear-shift timer elapses AND the wheels reach the outgoing angle.
    // (δ ramps here instead of being snapped at the cusp-entry frame; since
    // v=0 throughout, this is purely the steering animation and does not
    // touch the path or its clearance.)
    if (this.dwelling) {
      // NSS plant: the car must PHYSICALLY stop before the gear-shift timer
      // runs (a real shift-by-wire won't engage while rolling); the plant
      // brakes under the v_cmd=0 command issued via _integrate below.
      const rolling = this.plant && Math.abs(this.plant.actualVms()) > 0.02;
      if (!rolling) this.dwellLeft -= this.dt;
      const maxStep = this.maxDeltaRate * this.dt;
      const err = this.dwellTargetDelta - this.vehicle.delta;
      this.vehicle.delta += Math.max(-maxStep, Math.min(maxStep, err));
      this._integrate(0, this.vehicle.delta, this.dt);
      if (!this.plant) this.vehicle.v = 0;
      this.prevV = this.plant ? this.vehicle.v : 0; // physical standstill gating
      if (this.dwellLeft <= 0 && Math.abs(this.dwellTargetDelta - this.vehicle.delta) <= 1e-4) {
        this.dwelling = false;
        this.afterCusp = true; // post-reversal: 'roll' now halts at any off-target δ
      }
      return { v: this.vehicle.v, delta: this.vehicle.delta, done: false };
    }

    // --- 2. End of trajectory: stop and straighten the wheels. ---
    if (this.tNow >= this.totalT) {
      // The car parks WHERE IT DROVE. We do NOT move the pose here — no snap,
      // no ease. Both are kinematically impossible (a teleport, or a v=0 body
      // slide with the wheels not driving it) and were user-rejected. The
      // accepted path is gated upstream (the planPipeline candidate selector's goal-reach gate): a
      // candidate is only accepted if its FEASIBLE integrated drive already
      // ends within tolerance of the goal — optimizer 'roll' paths that imply
      // over-lock curvature (whose clamped drive would fall short) are
      // rejected in favour of the raw HA* arcs, which are feasible by
      // construction and integrate to the goal. So at this point the body is
      // already at the goal to within that tolerance, reached by genuine
      // wheel-driven motion. Only the wheels settle: straighten to the planned
      // parked angle (δ=0) at the road-wheel rate cap (a real car centring the
      // wheel after stopping); hold `done` until they reach it.
      const last = path[N - 1];
      const target = last.delta ?? 0;
      const maxStep = this.maxDeltaRate * this.dt;
      const dErr = target - this.vehicle.delta;
      this.vehicle.delta += Math.max(-maxStep, Math.min(maxStep, dErr));
      if (this.plant) {
        // NSS plant: brake to a TRUE stop (v_cmd=0) with the DONE intent — once
        // |v| < stopEps the command interface shifts to P and the plant PINS the
        // states (parking pawl; kills the learned EV creep that otherwise
        // hovers at ~1 cm/s under brake-hold). `done` once stopped AND the
        // wheels reached the parked angle.
        this.plant.stepFrame(0, this.vehicle.delta, this.vehicle, this.dt, true);
        const stopped = Math.abs(this.plant.actualVms()) <= 0.02;
        // `done` waits for the ACTUAL steering too: the EPS lag trails the
        // ramped command by tens of SW-degrees, and latching done on the
        // command alone froze the instrument cluster at that residual on a
        // parked car (the wheels render the command = straight). The plant
        // keeps stepping (steer-only in P) until the EPS settles to center.
        const swActual = this.plant.nss ? this.plant.nss.prevSteer : 0;
        const swTarget = target * VEHICLE.steeringRatio * (180 / Math.PI);
        if (stopped && Math.abs(target - this.vehicle.delta) <= 1e-4
            && Math.abs(swActual - swTarget) <= 2) {
          this.vehicle.delta = target;
          this.done = true;
          this.plant.stepFrame(0, this.vehicle.delta, this.vehicle, this.dt, true); // park (P pin)
        }
        return { v: this.vehicle.v, delta: this.vehicle.delta, done: this.done };
      }
      this.vehicle.v = 0;
      if (Math.abs(target - this.vehicle.delta) <= 1e-4) {
        this.vehicle.delta = target;
        this.done = true;
      }
      return { v: 0, delta: this.vehicle.delta, done: this.done };
    }

    // --- 3. Sample commands from the bracketing waypoint pair ---
    // Binary search for (a, b) with a.t ≤ tNow < b.t.
    let lo = 0;
    let hi = N - 1;
    while (lo < hi - 1) {
      const mid = (lo + hi) >> 1;
      if (path[mid].t <= this.tNow) lo = mid;
      else hi = mid;
    }
    const a = path[lo];
    const b = path[hi];

    // Cusp boundary: direction-flip between adjacent waypoints means we're
    // crossing a gear shift. Arm the dwell, freeze tNow at a.t, and record
    // the OUTGOING δ as the dwell's rotate-to target. Do NOT snap δ here —
    // the dwell branch ramps it from the incoming angle at the rate cap.
    if (a.direction !== b.direction && this.dwellSatisfiedAt !== lo) {
      this.tNow = a.t;
      this.dwellLeft = SHIFT_HOLD_S;
      this.dwellSatisfiedAt = lo;
      this.lastIdx = lo;
      if (this.plant) {
        this._integrate(0, this.vehicle.delta, this.dt);  // brake via the plant
      } else {
        this.vehicle.v = 0;
      }
      this.prevV = this.vehicle.v;
      this.dwelling = true;
      this.dwellTargetDelta = a.delta ?? this.vehicle.delta;
      return { v: this.vehicle.v, delta: this.vehicle.delta, done: false };
    }
    // Co-located cusp: the LM optimizer's cusp PAIR shares a pose (the item-36
    // pose-continuity anchor) AND a timestamp, so the binary search SKIPS it and
    // lands AT the cusp (lo) — the a→b check above never sees the flip, and the car
    // would drive straight through the reversal with a stale δ (~38° → ~36 cm roll
    // drift, the cusped-roll bug). Detect the flip just BEHIND (lo-1 → lo) and dwell,
    // aligning to the OUTGOING (reverse) δ = path[lo].delta so the wheels reach the
    // reverse angle before the car pulls away. tNow is NOT rewound (same pose). The
    // dwellSatisfiedAt guard keeps a normal cusp (handled above at lo-1) from
    // re-firing here when lo later reaches the cusp index.
    if (lo > 0 && a.direction !== path[lo - 1].direction && this.dwellSatisfiedAt !== lo - 1) {
      this.dwellLeft = SHIFT_HOLD_S;
      this.dwellSatisfiedAt = lo - 1;
      this.lastIdx = lo;
      if (this.plant) {
        this._integrate(0, this.vehicle.delta, this.dt);  // brake via the plant
      } else {
        this.vehicle.v = 0;
      }
      this.prevV = this.vehicle.v;
      this.dwelling = true;
      this.dwellTargetDelta = a.delta ?? this.vehicle.delta;
      return { v: this.vehicle.v, delta: this.vehicle.delta, done: false };
    }
    this.lastIdx = lo;
    const tStation = this.plant ? this._updateStation() : 0;

    // Per-segment-constant command: `path[lo].v` and `path[lo].delta` are
    // the command pair the integrator applies for the *entire* duration of
    // segment (lo, lo+1). `kinematifyPath` sets these so that
    //     v · tan(δ)/L ≡ Δθ/Δt   and   v ≡ Δs_signed/Δt
    // are exact identities for the segment — the integrator's per-step
    // `ω = v·tan(δ)/L` matches `dθ/dt` of the planner's path, so over Δt
    // the integrated yaw equals Δθ. Lerping (v, δ) within the segment
    // (the earlier "linear interpolate between waypoints" choice) breaks
    // the identity by averaging two adjacent segments' commands, which is
    // what produced ~9-37 cm of integrated drift in the prior audit.
    let v_cmd = a.v ?? 0;
    if (this.plant && Math.abs(v_cmd) > 1e-9) {
      // STOP-POINT GOVERNOR (NSS plant only): the planner's trapezoid encodes
      // the IDEAL 0.4 m/s² brake ramp in TIME; the real actuator chain achieves
      // ~0.3 m/s² with lag, so a time-based ramp overshoots every cusp/terminal
      // by ~0.5-1 m. Govern the speed command by the REMAINING DISTANCE to the
      // next stop point (next direction flip, or the path end) — production
      // stop-point control: v ≤ √(2·a_gov·d).
      if (this._stopIdxFor !== lo) {
        // next stop point = direction flip, terminal, OR any planned ~standstill
        // (phase boundaries: stop-mode junction halts ramp the trapezoid to ~0)
        let si = hi;
        // skip the LAUNCH zone first (phases also START at ~0 — those are
        // pull-away points, not stops; governing toward one deadlocks at v~0)
        while (si < N - 1 && path[si].direction === a.direction
               && Math.abs(path[si].v ?? 0) < 0.05) si++;
        while (si < N - 1 && path[si].direction === a.direction
               && Math.abs(path[si].v ?? 0) >= 0.05) si++;
        this._stopIdx = si;
        this._stopIdxFor = lo;
      }
      // Distance to the stop: Euclidean chord (default) or along-path arc.
      // The chord UNDER-measures curved approaches — which proved to be a
      // beneficial conservative margin against the brake-chain lag (the
      // geometrically-correct arc carried more speed into stops and landed
      // worse at A_GOV=0.25). The tuner explores {govArc × aGov} jointly.
      const sp = path[this._stopIdx];
      const dStop = this.govArc
        ? this.S[this._stopIdx] - this.sAct
        : Math.hypot(sp.x - this.vehicle.x, sp.z - this.vehicle.z);
      const vLim = Math.sqrt(2 * this.aGov * Math.max(0, dStop - 0.03));
      v_cmd = Math.sign(v_cmd) * Math.min(Math.abs(v_cmd), vLim);
    }
    // δ TARGET: the closed-loop controller (roll mode) computes it from the path
    // geometry + the live pose; otherwise the planner's per-segment δ (feed-forward).
    // The rate-limit below clamps the per-frame change either way (actuator cap →
    // snap-free), so a controller never needs its own rate logic.
    let delta_cmd = a.delta ?? 0;
    if (this.controller) {
      delta_cmd = this.controller.compute({ path, idx: lo, vehicle: this.vehicle, vCmd: v_cmd, dt: this.dt, L: this.L });
    }

    // --- 3b. Stop-and-steer at a steering junction, with a rate-limited δ. ---
    // HA*'s constant-curvature primitives meet at junctions where the planned
    // δ steps (straight→full-lock = +33° in one waypoint). A real actuator
    // can't snap the wheels while rolling — a production APS halts and
    // rotates them in place at a cusp (~500°/s SW). So rotate δ toward this
    // segment's angle at the rate cap on
    // EVERY frame (never snap — that was the visible ±33-66° jump). When the
    // wheels are still off-target by more than STEER_ALIGN_TOL, hold v=0 and
    // DON'T advance tNow: the car is stopped, so the pose/geometry is
    // untouched (no path deviation) while the wheels catch up. Once within
    // tolerance, drive — `kinematifyPath` partitioned the velocity profile at
    // these same junctions (shared STEER_ALIGN_TOL), so v is already ramping
    // from ~0 here and there's no speed step. Within a primitive δ is
    // constant, so the pause only fires at junctions/cusps.
    // Always rate-limit δ toward the segment's planned angle (never snap).
    // (A plant-stop-mode "crank toward the PLANNED staircase angle while the
    // MPC tracks between junctions" hybrid was tried for the corner-cutting
    // clearance loss and LIVELOCKS: the two targets alternate-fight at every
    // junction. The corner-cut is a genuine closed-loop-tracking trade —
    // reported as the execution clearance envelope, not patched here.)
    const maxStep = this.maxDeltaRate * this.dt;
    const dErr = delta_cmd - this.vehicle.delta;
    this.vehicle.delta += Math.max(-maxStep, Math.min(maxStep, dErr));

    // Crank-in-place gate (halt v=0, freeze tNow, rotate δ in place):
    //   'stop' (raw HA* arcs, sharp δ-steps at every junction): crank whenever
    //     off-target by > STEER_ALIGN_TOL.
    //   'roll' PRE-cusp (and every 0-cusp cell): crank only from a STANDSTILL
    //     (start / post-cusp pull-away); once moving, steer WHILE MOVING — the
    //     continuous optimizer path's small lag self-corrects, giving full SWM.
    //   'roll' POST-cusp (`afterCusp`): crank whenever off-target (like 'stop').
    //     The reversal carries large δ-swings the cap keeps PACE with but can't
    //     CLOSE, so a persistent lag would drive the path off (~36 cm drift →
    //     rejected to raw HA*). Halting at any off-target δ bounds it; the cusped
    //     reversal rolls the smooth path with brief aligning halts. 0-cusp rolls
    //     never set afterCusp, so their SWM is untouched.
    const crank = (this.mode === 'roll' && !this.afterCusp)
      ? (Math.abs(this.prevV) < V_EPS && Math.abs(dErr) > STEER_ALIGN_TOL)
      : (Math.abs(dErr) > STEER_ALIGN_TOL);
    if (crank) {
      this._integrate(0, this.vehicle.delta, this.dt); // v=0 cmd (plant: brake; kinematic: no motion)
      if (!this.plant) this.vehicle.v = 0;
      this.prevV = this.vehicle.v;
      return { v: this.vehicle.v, delta: this.vehicle.delta, done: false };
    }

    // --- 4. Roll one bicycle-ODE step (Heun/midpoint, RK2) with rate-limited δ. ---
    this._integrate(v_cmd, this.vehicle.delta, this.dt);
    if (!this.plant) this.vehicle.v = v_cmd;   // NSS plant writes the ACTUAL speed itself
    this.prevV = this.vehicle.v;
    if (this.plant) {
      // PROGRESS-PACED reference clock (CILS): advance tNow by ACHIEVED speed,
      // dt · clamp(v_act/v_cmd, 0, 1.5) (idle at wall rate when v_cmd ≈ 0) —
      // the reference can't run away from the plant during ramps, and the MPC
      // was co-designed with this clock. NOTE (S4a outcome): a fully
      // STATION-CLAMPED clock (tNow ∈ [t(s), t(s)+LEAD]) was built and
      // A/B-probed — it sharpened several cells (perp head 8.4→1.7 cm) but
      // made the MPC crawl on cusped rolls (parallel 46→492 s: a 0.14 m
      // carrot). The station infrastructure stays for the governor + the
      // terminal; station-clamped pacing is an S4b tuner axis, not a default.
      if (this.pace === 'station') {
        const lead = Math.abs(this.vehicle.v) < 0.05 ? this.paceLaunch : this.paceLead;
        this.tNow = Math.max(Math.min(this.tNow + this.dt, tStation + lead), tStation);
      } else {
        const ratio = Math.abs(v_cmd) > 1e-6
          ? Math.min(1.5, Math.max(0, this.vehicle.v / v_cmd))
          : 1;
        this.tNow += this.dt * ratio;
      }
    } else {
      this.tNow += this.dt;
    }

    return { v: this.vehicle.v, delta: this.vehicle.delta, done: false };
  }

  // Bicycle ODE: θ' = v·tan(δ)/L,  x' = v·cos θ,  z' = v·sin θ.
  // Midpoint (RK2) over `dt`: evaluate the position-update cosines at
  // θ_half rather than θ_i. For per-step yaw ≲ 5 mrad (Sterra ES at full
  // lock and 0.9 m/s over 1/60 s ≈ 3.3 mrad) the per-step position error drops
  // from O(dt²·v·ω) (forward Euler) to O(dt³·v·ω²) (midpoint) — about
  // four orders of magnitude tighter at parking-scale speeds, for one
  // extra trig pair per step.
  _integrate(v, delta, dt) {
    if (this.plant) {
      // NSS plant path: (v_cmd, δ_cmd) → command interface → actuator
      // submodels → neural state-space step(s) at the trained dt=0.01,
      // pose integrated from the plant's (Vx, psi_dot). Writes x/z/θ/v back.
      this.plant.stepFrame(v, delta, this.vehicle, dt, this.done);
      return;
    }
    const omega = (v * Math.tan(delta)) / this.L;
    const thHalf = this.vehicle.theta + 0.5 * dt * omega;
    this.vehicle.x += dt * v * Math.cos(thHalf);
    this.vehicle.z += dt * v * Math.sin(thHalf);
    this.vehicle.theta = wrapAngle(this.vehicle.theta + dt * omega);
  }

  // S4a: project the live pose onto the path (windowed, near-monotone) and
  // return the reference time t(sAct). The window prevents leg-jumps where
  // the path self-intersects (cusps); genuine backward creep under brake-hold
  // is bounded by the window's 3-segment look-back. Co-located cusp pairs
  // share S — the zero-length segment interpolates to the LATER t, so the
  // reference crosses the pair once the dwell releases.
  _updateStation() {
    const path = this.path;
    const N = path.length;
    const i0 = Math.max(0, this._stnIdx - 3);
    // cap the LOOKAHEAD at the current leg's end (+1 segment to cross the
    // cusp once the car is there): cusped paths double back ADJACENT to
    // earlier legs, and an unbounded lookahead can lock onto the wrong leg
    // (observed: the parallel return leg passes the start pose -> sAct
    // jumped past the cusp -> opposite-direction reference -> livelock).
    let flip = Math.max(0, this._stnIdx);
    while (flip < N - 2 && path[flip].direction === path[flip + 1].direction) flip++;
    const i1 = Math.min(N - 2, Math.min(this._stnIdx + 25, flip + 1));
    let bI = this._stnIdx, bT = 0, bD = Infinity;
    for (let i = i0; i <= i1; i++) {
      const ax = path[i].x, az = path[i].z;
      const dx = path[i + 1].x - ax, dz = path[i + 1].z - az;
      const L2 = dx * dx + dz * dz;
      let t = L2 > 1e-12
        ? ((this.vehicle.x - ax) * dx + (this.vehicle.z - az) * dz) / L2 : 0;
      t = Math.max(0, Math.min(1, t));
      const px = ax + t * dx - this.vehicle.x;
      const pz = az + t * dz - this.vehicle.z;
      const d = px * px + pz * pz;
      if (d < bD - 1e-12) { bD = d; bI = i; bT = t; }
    }
    this._stnIdx = bI;
    this.sAct = this.S[bI] + bT * (this.S[bI + 1] - this.S[bI]);
    const t0 = path[bI].t ?? 0;
    const t1 = path[bI + 1].t ?? t0;
    const ds = this.S[bI + 1] - this.S[bI];
    return ds > 1e-9 ? t0 + ((this.sAct - this.S[bI]) / ds) * (t1 - t0) : t1;
  }

  // Emergency deceleration (the runtime safety backstop, main.js). Ramps |v| toward 0 at
  // `decel` (m/s²), HOLDS the current δ, and integrates one bicycle-ODE step — so the car
  // BRAKES to a halt (a real ADCU E-stop) rather than teleport-stopping. Returns true once
  // stopped. Off the planned path (tNow is not advanced), so it overrides the tracker.
  brake(decel) {
    const v = this.vehicle.v;
    const nv = Math.sign(v || 1) * Math.max(0, Math.abs(v) - decel * this.dt);
    this.vehicle.v = nv;
    this._integrate(nv, this.vehicle.delta, this.dt);
    return Math.abs(nv) < 1e-3;
  }
}
