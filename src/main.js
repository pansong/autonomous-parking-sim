import * as THREE from 'three';

import { SIM, VEHICLE, STEER_ALIGN_TOL, PROX_WARN_M, PROX_STOP_M, EMERGENCY_DECEL, ESTOP_MARGIN } from './config.js';
import { buildScene } from './rendering/scene.js';
import { buildWorld } from './environment/world.js';
import { buildVehicleMesh } from './rendering/vehicle_mesh.js';
import { buildTrails } from './rendering/trails.js';
import { getScenario, SCENARIOS, bodyToRearAxle, rectLines } from './environment/scenarios.js';
import { VehicleState } from './kinematics/vehicle.js';
import { PathTracker } from './planning/path_tracker.js';
import { resample } from './planning/path.js';
import {
  planPipeline, kinematifyPath, countDirectionChanges, difficultyPreset, TYPE_CLEAR, buildObstacleBoxes,
} from './planning/plan_pipeline.js';
import { vehicleBox, vehicleHitsAny, outsideArena } from './collision/obb.js';
import { vehicleSceneSdf } from './collision/sdf.js';
import { makeControls } from './ui/controls.js';
import { makeOverlays } from './ui/overlays.js';

// ---------- Bootstrap ----------
const canvas = document.getElementById('scene');
const { renderer, scene, camera, controls: orbit } = buildScene(canvas);

const ui = makeControls();
const overlays = makeOverlays();



// ---------- Persistence (localStorage) ----------
// Settings survive page reloads and dev-server restarts. Saved on every
// change handler that touches a persisted field; cleared when the user
// clicks "Restore all defaults". Bumped key on schema changes.
const STORAGE_KEY = 'parking-sim-settings-v13';

function loadSettings() {
  try {
    const raw = localStorage.getItem(STORAGE_KEY);
    if (!raw) return null;
    const parsed = JSON.parse(raw);
    return parsed && typeof parsed === 'object' ? parsed : null;
  } catch (_e) {
    return null;
  }
}

function saveSettings() {
  try {
    const obj = {
      ...ui.getCurrentUiState(),
      startOverride,
      obstaclesOverride,
      slotOverride,
      barrierOverride,
    };
    localStorage.setItem(STORAGE_KEY, JSON.stringify(obj));
  } catch (_e) {
    // Quota or disabled storage; persistence is best-effort.
  }
}

function clearSettings() {
  try {
    localStorage.removeItem(STORAGE_KEY);
  } catch (_e) {}
}

// Apply persisted UI state BEFORE reading scenario / direction / overrides
// into the simulation state. After this returns, the UI reflects the saved
// values and ui.getXxx() calls below pick them up naturally.
const persisted = loadSettings();
if (persisted) ui.applySettings(persisted);

// ---------- Mutable simulation state ----------
let scenarioKey = ui.getScenario();
let direction = ui.getDirection();
let baseScenario = getScenario(scenarioKey, direction, ui.getMaxCusps());
let startOverride = persisted?.startOverride ?? null;
let obstaclesOverride = persisted?.obstaclesOverride ?? null;
let slotOverride = persisted?.slotOverride ?? null;
let barrierOverride = persisted?.barrierOverride ?? null;
let scenario = applyOverrides(baseScenario, startOverride, obstaclesOverride, slotOverride, barrierOverride);

function applyOverrides(base, startOv, obsOv, slotOv, barrierOv) {
  let out = base;
  if (startOv) out = { ...out, start: { ...startOv } };
  if (obsOv) {
    // Preserve halfX, halfZ, kind from base; override only cx, cz, theta.
    const merged = base.obstacles.map((o, i) => {
      const ov = obsOv[i];
      if (!ov) return o;
      return { ...o, cx: ov.cx, cz: ov.cz, theta: ov.theta };
    });
    out = { ...out, obstacles: merged };
  }
  if (slotOv) {
    // Slot's theta becomes the parking direction. Goal heading flips by π
    // for back-in (matching applyDirection in scenarios.js).
    const baseSlot = base.slot;
    const newSlot = { ...baseSlot, cx: slotOv.cx, cz: slotOv.cz, theta: slotOv.theta };
    let goalTheta = slotOv.theta;
    if (direction === 'back_in' && scenarioKey !== 'parallel') {
      goalTheta = slotOv.theta + Math.PI;
    }
    const newGoal = bodyToRearAxle(slotOv.cx, slotOv.cz, goalTheta);
    const newLanes = rectLines(slotOv.cx, slotOv.cz, baseSlot.halfX, baseSlot.halfZ, slotOv.theta);
    out = { ...out, slot: newSlot, goal: newGoal, lanes: newLanes };
  }
  if (barrierOv) {
    out = { ...out, barrier: { ...base.barrier, ...barrierOv } };
  }
  return out;
}

ui.syncStartPose(scenario.start, true);
ui.syncObstacles(scenario.obstacles, true);
ui.syncSlot(scenario.slot, true);
ui.syncBarrier(scenario.barrier, true);
let worldHandle = null;
const ego = buildVehicleMesh();
scene.add(ego.group);

const trails = buildTrails(scene);
trails.setPlannedVisible(ui.getShowPlanned());
trails.setDrivenVisible(ui.getShowDriven());

const vehicle = new VehicleState({
  ...scenario.start,
  v: 0,
  delta: 0,
});
vehicle.setSpec({
  wheelbase: VEHICLE.wheelbaseDefault,
  maxSteerRad: (VEHICLE.maxSteerDegDefault * Math.PI) / 180,
});

let plannedPath = null;
let tracker = null;
let running = false;
let collided = false;
let parked = false;
let emergencyBraking = false; // runtime E-stop: braking to a halt (a controlled deceleration)
let degradeLevel = 0; // reactive fallback ladder: 0 closed-loop → 1 open-loop FF → 2 raw stop → 3 MRM
let planning = false; // guard: only one async plan/replan in flight at a time
let planGeneration = 0; // bumped on resetAll(), so an in-flight plan can detect it's been invalidated
let actualElapsedTime = 0; // sim seconds spent driving (reset on resetAll, accumulates while running)

// ---------- World build/rebuild ----------
function buildScenarioMeshes() {
  if (worldHandle) {
    scene.remove(worldHandle.group);
    worldHandle.dispose();
  }
  worldHandle = buildWorld(scenario);
  scene.add(worldHandle.group);
}

function placeEgoAtStart() {
  vehicle.set({ ...scenario.start, v: 0, delta: 0 });
  vehicle.setSpec({ wheelbase: VEHICLE.wheelbaseDefault, maxSteerRad: (VEHICLE.maxSteerDegDefault * Math.PI) / 180 });
  ego.update(vehicle, vehicle.wheelbase);
  ego.setCollision(false);
}

function resetAll() {
  planGeneration++; // invalidate any plan currently in flight
  running = false;
  collided = false;
  parked = false;
  emergencyBraking = false;
  degradeLevel = 0;
  plannedPath = null;
  tracker = null;
  trails.clearPlanned();
  trails.clearDriven();
  baseScenario = getScenario(scenarioKey, direction, ui.getMaxCusps());
  scenario = applyOverrides(baseScenario, startOverride, obstaclesOverride, slotOverride, barrierOverride);
  ui.syncStartPose(scenario.start, !startOverride);
  ui.syncObstacles(scenario.obstacles, !obstaclesOverride);
  ui.syncSlot(scenario.slot, !slotOverride);
  ui.syncBarrier(scenario.barrier, !barrierOverride);
  buildScenarioMeshes();
  placeEgoAtStart();
  ui.setStatus('Idle');
  ui.setSpeed(0);
  ui.setSteerWheel(0);
  ui.setMinClearance(null);
  // Clear APS test-result indicators for the next run.
  actualElapsedTime = 0;
  ui.setControlMode(null);
  ui.setMetricCusps(null);
  ui.setMetricTimePred(null);
  ui.setMetricTimeAct(null);
  overlays.hideLoading();
  overlays.hideCollision();
}




// Push the post-plan APS metrics to the View tab. `dense` is the densified
// path that the tracker will play back; `predicted` is the optimizer's
// total trajectory time (only present when the optimizer ran). Resets the
// actual elapsed counter so a fresh drive starts from zero.
function publishPlanMetrics(dense) {
  ui.setMetricCusps(countDirectionChanges(dense));
  const last = dense[dense.length - 1];
  const pred = last && last.t !== undefined ? last.t : null;
  ui.setMetricTimePred(pred);
  actualElapsedTime = 0;
  ui.setMetricTimeAct(actualElapsedTime);
}

// Push the current path-tracking control mode to the HUD indicator. Closed-loop
// (MPC / FF+FB) vs open-loop feed-forward is the plan's `controller`; once the reactive
// E-stop ladder (item 56) has degraded, `degradeLevel` overrides it to the fallback shown.
function publishControlMode(mode, controller) {
  if (degradeLevel >= 1) {
    ui.setControlMode(`Degraded L${degradeLevel} · ${degradeLevel >= 2 ? 'raw stop-and-steer' : 'open-loop FF'}`, 'degraded');
    return;
  }
  if (controller === 'mpc') return ui.setControlMode('Closed-loop (MPC)', 'closed');
  if (controller === 'ffstop') return ui.setControlMode('Closed-loop (FF+FB)', 'closed');
  ui.setControlMode(mode === 'roll' ? 'Open-loop (feed-forward)' : 'Open-loop (stop-and-steer)', 'open');
}

resetAll();











// Runtime proximity safety monitor — DEFENSE-IN-DEPTH above the plan-time
// drive-gate (`driveOutcome`, DRIVEN_FLOOR = 0.20 m), which already guarantees the
// realised drive never comes within 0.20 m. Mirrors a real USS warn→auto-brake.
// Graded HALT decision on a pre-built obstacle-box list (built once per frame):
//   'contact'   — bare body strikes an obstacle / leaves the arena (a real hit);
//   'proximity' — body within PROX_STOP_M of an obstacle (imminent — emergency stop);
//   null        — clear of the stop band.
function checkProximity(boxes) {
  const bare = vehicleBox(
    vehicle.x, vehicle.z, vehicle.theta,
    VEHICLE.length, VEHICLE.width, VEHICLE.frontOverhang, VEHICLE.rearOverhang, 0,
  );
  if (vehicleHitsAny(bare, boxes) || outsideArena(bare, scenario.arena)) return 'contact';
  const stopBox = vehicleBox(
    vehicle.x, vehicle.z, vehicle.theta,
    VEHICLE.length, VEHICLE.width, VEHICLE.frontOverhang, VEHICLE.rearOverhang, PROX_STOP_M,
  );
  if (vehicleHitsAny(stopBox, boxes)) return 'proximity';
  return null;
}

// Live min-clearance (m) from the bare body to the nearest obstacle, for the HUD
// readout + its colour grade. Reuses the optimizer's silhouette SDF (slightly
// conservative — soft-min ≤ true min — so it errs toward caution).
function minClearance(boxes) {
  if (!boxes || boxes.length === 0) return Infinity;
  return vehicleSceneSdf(vehicle.x, vehicle.z, vehicle.theta, boxes).d;
}




// Plan from `from` to scenario.goal via the DOM-free PnC pipeline
// (planning/plan_pipeline.js), injecting the app's scenario/vehicle/UI state
// as `ctx`. The pipeline runs identically here and in the Node fidelity harness.
function planFromPose(from) {
  const planGen = planGeneration;
  return planPipeline(from, {
    scenario,
    scenarioKey,
    direction,
    vehicle,
    maxCusps: ui.getMaxCusps(),
    optimizerEnabled: ui.getOptimizerEnabled(),
    degradeLevel, // reactive E-stop fallback level (0 closed-loop → 1 open-loop → 2 raw stop)
    overrides: (typeof window !== 'undefined' && window.PARAM_OVERRIDES) || {},
    isLive: () => planGen === planGeneration,
    onStatus: (m) => ui.setStatus(m),
    onToast: (m) => overlays.showToast(m),
  });
}

async function runPlanner() {
  if (planning) return;
  planning = true;
  degradeLevel = 0; // fresh maneuver — start at the closed-loop top of the ladder
  const myGen = planGeneration;
  overlays.showLoading();
  ui.setStatus('Planning…');
  // Defer one frame so the loading overlay paints before any synchronous work.
  await new Promise((r) => setTimeout(r, 16));

  try {
    const result = await planFromPose(scenario.start);
    overlays.hideLoading();

    // If the world was reset while we were planning, throw the result away.
    if (myGen !== planGeneration) return;

    if (!result || result.waypoints.length < 2) {
      ui.setStatus('No path found');
      // The barrier is a common-but-non-obvious blocker on tight slots: its
      // default position is calibrated for the default slot width, so a
      // user-tightened slot can push the maneuver's swing apex into it.
      // Hint at it when one is enabled.
      const hint = (scenario.barrier && scenario.barrier.enabled)
        ? ' Try widening the slot, raising Parking difficulty, or disabling the barrier (it may be blocking the swing).'
        : ' Try widening the slot or raising Parking difficulty.';
      overlays.showToast('Planner found no feasible path.' + hint);
      return;
    }

    // Kinematify the planner's SPARSE waypoints first — each waypoint pair
    // then represents the actual Ackermann arc the optimiser produced (or
    // a Reeds-Shepp primitive for raw HA*), and the per-segment-constant
    // (v, δ) is the EXACT command that integrates back to (x_{i+1}, z_{i+1},
    // θ_{i+1}). If we kinematified the densified-by-`resample` path
    // instead, the dense waypoints are chord-interpolated *within* an
    // arc — the chord-arc mismatch then leaks ~10 cm of drift per
    // optimiser-on case. Resample stays for the visual trail (a smooth
    // 6 cm-spaced polyline) but does NOT feed the tracker.
    const sparse = result.waypoints.map((p) => ({ ...p }));
    kinematifyPath(sparse, result.mode);
    const dense = resample(sparse, 0.06);
    plannedPath = dense;
    trails.setPlanned(dense);
    // If the optimizer replaced the result, render the raw HA* path as a
    // faint reference line so the visual delta is obvious. Otherwise clear
    // it (the bright planned line *is* the raw HA* path).
    if (result.raw) {
      const rawDense = resample(result.raw, 0.06);
      trails.setRawPlanned(rawDense);
    } else {
      trails.clearRawPlanned();
    }
    publishPlanMetrics(dense);
    // Harness emitters — guarded by `window.__emitHarness` (the autostart
    // URL hook below sets this on `?autostart=1`). Out-of-band runs and
    // production browser visits don't see PLANJSON/SCENMETA, keeping the
    // console clean. The tooling (`tools/plot_path.py`,
    // `tools/cusp_target_sweep.sh`) drives both.
    if (typeof window !== 'undefined' && window.__emitHarness === true) {
      try {
        // Recompute the tier's hard clearance here (it's a planFromPose
        // local, out of scope in runPlanner) so the audit/harness sees the
        // value the search actually used, including the o_hardClear override.
        const _ovHC = window.PARAM_OVERRIDES || {};
        const _kT = ui.getMaxCusps();
        const _tyHC = (TYPE_CLEAR[scenarioKey] || {})[_kT] || {};
        const _hardClear = Object.prototype.hasOwnProperty.call(_ovHC, 'hardClear')
          ? _ovHC.hardClear : (_tyHC.hardClear ?? difficultyPreset(_kT).hardClear);
        const planJson = sparse.map((p) => ({
          x: +p.x.toFixed(4), z: +p.z.toFixed(4), theta: +p.theta.toFixed(5),
          v: typeof p.v === 'number' ? +p.v.toFixed(4) : 0,
          delta: typeof p.delta === 'number' ? +p.delta.toFixed(5) : 0,
          t: typeof p.t === 'number' ? +p.t.toFixed(4) : 0,
          direction: typeof p.direction === 'number' ? p.direction : 1,
        }));
        const scenObs = scenario.obstacles.map((o) => ({
          cx: o.cx, cz: o.cz, halfX: o.halfX, halfZ: o.halfZ, theta: o.theta,
          kind: o.kind || 'parked_car',
        }));
        // Barrier IS in the planner's obstacle list (buildObstacleBoxes) —
        // include it so the drift/collision audit sees the same obstacles
        // the planner checked against.
        const bar = scenario.barrier;
        if (bar && bar.enabled) {
          scenObs.push({ cx: bar.cx, cz: bar.cz, halfX: bar.halfLen, halfZ: bar.halfWid, theta: bar.theta, kind: 'barrier' });
        }
        const scenMeta = {
          name: scenario.name,
          start: { x: vehicle.x, z: vehicle.z, theta: vehicle.theta },
          goal: { ...scenario.goal },
          obstacles: scenObs,
          slot: scenario.slot ? { ...scenario.slot } : null,
          arena: scenario.arena ? { halfWidth: scenario.arena.halfWidth, halfLength: scenario.arena.halfLength } : null,
          vehicle: {
            length: VEHICLE.length, width: VEHICLE.width,
            wheelbase: VEHICLE.wheelbaseDefault,
            frontOverhang: VEHICLE.frontOverhang, rearOverhang: VEHICLE.rearOverhang,
            maxSteerDeg: VEHICLE.maxSteerDegDefault,
            hardClearance: _hardClear,
          },
        };
        console.log(`SCENMETA ${JSON.stringify(scenMeta)}`);
        console.log(`PLANJSON ${JSON.stringify(planJson)}`);
      } catch (e) { /* harness emit is best-effort */ }
    }
    const _plant = await nssPlantFor();
    // CONTROL footer shows the controller that actually DRIVES (under the
    // plant that's the MPC upgrade, not the plan's pick).
    publishControlMode(result.mode, _plant ? 'mpc' : result.controller);
    tracker = new PathTracker(sparse, vehicle, {
      speedFwd: VEHICLE.maxSpeedFwd * 0.8,
      speedRev: VEHICLE.maxSpeedRev * 0.85,
      goalTolXY: VEHICLE.goalToleranceXY,
      goalTolYaw: VEHICLE.goalToleranceYaw,
      mode: result.mode, // 'roll' (optimizer/continuous-curvature) or 'stop' (raw HA*)
      // NSS execution is CLOSED-LOOP (MPC) regardless of the plan's pick: the
      // open-loop staircase replay drifts under the real plant, and FF+FB is
      // unstable in reverse (item 55) — MPC is the only reverse-capable tracker.
      controller: (_plant ? 'mpc' : result.controller),
      plant: _plant, // learned NSS plant (Settings toggle), else the kinematic bicycle
    });
    emergencyBraking = false;
    running = true;
    ui.setStatus('Driving');
  } catch (e) {
    console.error(e);
    overlays.hideLoading();
    ui.setStatus('Planner error');
    overlays.showToast('Planner crashed — see console.');
  } finally {
    planning = false;
  }
}

// ---------- NSS plant (the learned vehicle dynamics, Settings toggle) ----------
// Lazy-loaded on first use: the weights JSON is ~2.6 MB and most sessions run
// the ideal kinematic plant. After the first load `_mkPlant` is a SYNC factory
// (each tracker needs a FRESH adapter — the plant + command interface are
// stateful). The PLANNER always plans on the kinematic model (CILS setup);
// only the EXECUTION tracker gets the plant.
let _mkPlant = null;
async function nssPlantFor() {
  if (!ui.getNssPlantEnabled()) return null;
  if (!_mkPlant) {
    const [{ createPlantAdapter }, data] = await Promise.all([
      import('./plant/adapter.js'),
      import('./plant/plant_v20.json'),
    ]);
    const plantData = data.default ?? data;
    _mkPlant = () => createPlantAdapter(plantData);
  }
  return _mkPlant();
}

// Replan from the vehicle's CURRENT pose to the scenario goal. The driven
// trail is preserved (so you can see the swap visually); the planned trail
// is replaced.
async function runReplanFromCurrent() {
  if (collided || parked) {
    overlays.showToast('Nothing to replan — reset first.');
    return;
  }
  if (planning) return;
  planning = true;
  const myGen = planGeneration;
  const wasRunning = running;
  running = false; // pause the tracker while we plan
  overlays.showLoading();
  ui.setStatus('Replanning…');
  await new Promise((r) => setTimeout(r, 16));
  try {
    const from = { x: vehicle.x, z: vehicle.z, theta: vehicle.theta };
    const result = await planFromPose(from);
    overlays.hideLoading();
    // If the world was reset while we were planning, throw the result away.
    if (myGen !== planGeneration) return;
    if (!result || result.waypoints.length < 2) {
      ui.setStatus('Replan failed');
      overlays.showToast('Replanner found no feasible path from current pose.');
      // If we were driving, leave running=false so the user can reset.
      return;
    }
    const sparse = result.waypoints.map((p) => ({ ...p }));
    kinematifyPath(sparse, result.mode);
    const dense = resample(sparse, 0.06);
    plannedPath = dense;
    trails.setPlanned(dense);
    if (result.raw) {
      const rawDense = resample(result.raw, 0.06);
      trails.setRawPlanned(rawDense);
    } else {
      trails.clearRawPlanned();
    }
    publishPlanMetrics(dense);
    const _plant = await nssPlantFor();
    // CONTROL footer shows the controller that actually DRIVES (under the
    // plant that's the MPC upgrade, not the plan's pick).
    publishControlMode(result.mode, _plant ? 'mpc' : result.controller);
    tracker = new PathTracker(sparse, vehicle, {
      speedFwd: VEHICLE.maxSpeedFwd * 0.8,
      speedRev: VEHICLE.maxSpeedRev * 0.85,
      goalTolXY: VEHICLE.goalToleranceXY,
      goalTolYaw: VEHICLE.goalToleranceYaw,
      mode: result.mode, // 'roll' (optimizer/continuous-curvature) or 'stop' (raw HA*)
      // NSS execution is CLOSED-LOOP (MPC) regardless of the plan's pick: the
      // open-loop staircase replay drifts under the real plant, and FF+FB is
      // unstable in reverse (item 55) — MPC is the only reverse-capable tracker.
      controller: (_plant ? 'mpc' : result.controller),
      plant: _plant, // learned NSS plant (Settings toggle), else the kinematic bicycle
    });
    running = wasRunning;
    ui.setStatus(wasRunning ? 'Driving' : 'Replanned');
  } catch (e) {
    console.error(e);
    overlays.hideLoading();
    ui.setStatus('Replan error');
    overlays.showToast('Replanner crashed — see console.');
  } finally {
    planning = false;
  }
}

// ---------- Main RAF loop ----------
const clock = new THREE.Clock();
let lastDriveX = vehicle.x;
let lastDriveZ = vehicle.z;
trails.pushDriven(vehicle.x, vehicle.z);

function loop() {
  requestAnimationFrame(loop);
  const dtRaw = Math.min(clock.getDelta(), 1 / 20);
  // Sim-speed multiplier (UI select 0.5×..4×). 1 wall-clock second
  // becomes `simSpeed` simulated seconds. Affects the tracker, the
  // collision sub-stepping cadence, and the APS "actual time" metric —
  // which now reflects sim time, not wall-clock.
  const simSpeed = ui.getSimSpeed();
  const dt = dtRaw * simSpeed;
  orbit.update();

  if (running && !collided && !parked && tracker) {
    // Accumulate APS "actual parking time" while the test is running.
    // Includes cusp dwells (during which tracker.step holds v=0) — that's
    // sim time the test consumed.
    actualElapsedTime += dt;
    ui.setMetricTimeAct(actualElapsedTime);

    // The tracker advances along the planned path; vehicle pose is set
    // directly inside tracker.step(). We just sub-step at fixed dt to keep
    // collision checks and trail sampling at constant cadence.
    const obstacleBoxes = buildObstacleBoxes(scenario);
    let remaining = dt;
    const h = SIM.dtFixed;
    let steps = 0;
    while (remaining > 0 && steps < SIM.maxStepsPerFrame) {
      const stepDt = Math.min(h, remaining);
      tracker.dt = stepDt;
      if (emergencyBraking) {
        // Safety backstop: BRAKE to a halt at a controlled deceleration (a real ADCU
        // E-stop), holding the steering — not a teleport-halt. A bare-body strike during
        // the brake is still a contact (last resort).
        const stopped = tracker.brake(EMERGENCY_DECEL);
        if (checkProximity(obstacleBoxes) === 'contact') {
          collided = true; running = false; ego.setCollision(true);
          ui.setStatus('Collision'); overlays.showCollision();
          break;
        }
        if (stopped) {
          // Reactive degradation state machine (item 56): once braked to a halt, DEGRADE
          // the controller one rung + REPLAN from the current actual pose + resume —
          // closed-loop → open-loop feed-forward → raw stop-and-steer. A THIRD E-stop
          // (even raw stop couldn't proceed) reaches the MINIMAL-RISK condition: hold
          // stopped. (Conventional MRM / graceful-degradation; the degradeLevel gates the
          // pipeline's candidate ladder so each replan is itself drive-gate-validated.)
          emergencyBraking = false;
          ego.setCollision(false);
          if (degradeLevel < 2) {
            degradeLevel++;
            const lvl = degradeLevel === 1 ? 'open-loop feed-forward' : 'raw stop-and-steer';
            ui.setStatus(`E-stop → degrade (${lvl})`);
            overlays.showToast(`Safety E-stop — braked, degraded to ${lvl}, replanning from the current pose.`);
            runReplanFromCurrent(); // async: degradeLevel gates the pipeline → conservative drive; resumes
            break;
          }
          // Minimal-risk condition: degraded through open-loop and still couldn't proceed
          // within the floor — hold stopped (the safest terminal state).
          running = false; ego.setCollision(true); ui.setStatus('Minimal-risk stop'); ui.setControlMode('Minimal-risk hold', 'mrm');
          overlays.showCollision(
            'Minimal-risk stop',
            `Braked at ${EMERGENCY_DECEL.toFixed(1)} m/s² (≈ ${(EMERGENCY_DECEL / 9.81).toFixed(2)} g) and degraded through open-loop control, yet the maneuver still couldn't proceed within the ${Math.round(PROX_WARN_M * 100)} cm floor — holding stopped (minimal-risk condition). Reset to retry.`,
          );
          break;
        }
        remaining -= stepDt; steps++;
        continue;
      }
      const cmd = tracker.step();
      if (cmd.done) {
        parked = true;
        running = false;
        ui.setStatus('Parked ✓');
        break;
      }
      if (checkProximity(obstacleBoxes) === 'contact') {
        collided = true; running = false; ego.setCollision(true);
        ui.setStatus('Collision'); overlays.showCollision();
        break;
      }
      // Predictive E-stop trigger: if braking NOW (at the current speed) is needed to stop
      // within ESTOP_MARGIN of the nearest obstacle, start braking. d_brake = v²/(2·decel).
      // On a correctly-planned park (≥0.20 m floor) the trigger (≤ ~0.17 m at parking
      // speed) never fires — it's a backstop for a disturbance / divergence.
      const v = Math.abs(vehicle.v);
      if (minClearance(obstacleBoxes) < (v * v) / (2 * EMERGENCY_DECEL) + ESTOP_MARGIN) {
        emergencyBraking = true; ego.setCollision(true);
        remaining -= stepDt; steps++;
        continue;
      }
      remaining -= stepDt;
      steps++;
    }
    ego.update(vehicle, vehicle.wheelbase);
    // Append driven trail point ~ every 5 cm
    const dx = vehicle.x - lastDriveX;
    const dz = vehicle.z - lastDriveZ;
    if (dx * dx + dz * dz > 0.0025) {
      trails.pushDriven(vehicle.x, vehicle.z);
      lastDriveX = vehicle.x;
      lastDriveZ = vehicle.z;
    }
    ui.setSpeed(vehicle.v);
    // Instrument cluster shows the ACTUAL steering-wheel angle: under the NSS
    // plant that is the steering actuator's state (the EPS lag dynamics), not
    // the tracker's command; kinematically the command IS the actual (no
    // actuator model). The wheel icon rotates from the same value.
    ui.setSteerWheel(tracker && tracker.plant
      ? tracker.plant.nss.prevSteer
      : (vehicle.delta * 180 / Math.PI) * VEHICLE.steeringRatio);
    const clr = minClearance(obstacleBoxes);
    ui.setMinClearance(clr, clr < PROX_STOP_M ? 'stop' : clr < PROX_WARN_M ? 'warn' : 'clear');
  } else {
    ego.update(vehicle, vehicle.wheelbase);
  }

  renderer.render(scene, camera);
}
loop();

// Harness-only: drive the planned path to completion SYNCHRONOUSLY and return
// the genuine per-sub-step [t, v, δ°] trace the live tracker produces. A
// fresh PathTracker on a vehicle COPY (so the on-screen car is untouched)
// runs `step()` at the fixed sim dt until `done`. Used by a local Playwright
// to verify the real tracker — not a Python re-implementation — is free of
// steering/speed snaps, without fighting headless RAF/timer throttling.
if (typeof window !== 'undefined') {
  window.__captureDrive = (maxSteps = 200000) => {
    if (!tracker || !tracker.path) return null;
    const vv = { ...vehicle, delta: 0 }; // idle wheels straight, as at Start
    const tk = new PathTracker(tracker.path, vv, {
      plant: tracker.plant && _mkPlant ? _mkPlant() : null, // fresh stateful adapter, same plant kind
      speedFwd: VEHICLE.maxSpeedFwd * 0.8,
      speedRev: VEHICLE.maxSpeedRev * 0.85,
      goalTolXY: VEHICLE.goalToleranceXY,
      goalTolYaw: VEHICLE.goalToleranceYaw,
      mode: tracker.mode, // replay the live tracker's driving mode faithfully
      controller: tracker.controllerName, // and its controller, so __captureDrive matches the live drive
    });
    tk.dt = SIM.dtFixed;
    const out = [];
    let t = 0;
    for (let i = 0; i < maxSteps; i++) {
      const cmd = tk.step();
      t += SIM.dtFixed;
      out.push([
        +t.toFixed(4),
        +vv.v.toFixed(5),
        +((vv.delta * 180) / Math.PI).toFixed(4),
        +vv.x.toFixed(4),
        +vv.z.toFixed(4),
        +vv.theta.toFixed(5),
      ]);
      if (cmd.done) break;
    }
    return out;
  };
}

// ---------- Wire up UI events ----------
ui.on('start', () => {
  // If the user typed into a number input (start pose, parked-car coords,
  // barrier dims, etc.) and hit Start without tabbing/blurring first, the
  // input's `change` event hasn't fired and the override store still holds
  // the previous value. Blur the active element first so its change event
  // commits to the override store before we plan.
  if (typeof document !== 'undefined' && document.activeElement) {
    const ae = document.activeElement;
    if (ae && typeof ae.blur === 'function' && ae !== document.body) ae.blur();
  }

  if (collided) return;
  if (parked) {
    overlays.showToast('Already parked. Reset to plan again.');
    return;
  }
  // Already driving — Start is a no-op. Re-running the planner from
  // scenario.start would teleport the live vehicle (PathTracker snaps the
  // pose to path[0]) and is almost never what the user wants. Use Pause to
  // pause, or Replan to re-plan from the current pose.
  if (running) {
    overlays.showToast('Already driving — use Pause or Replan.');
    return;
  }
  // If we have a paused plan, resume.
  if (tracker && plannedPath) {
    emergencyBraking = false;
    running = true;
    ui.setStatus('Driving');
    return;
  }
  // First start (idle / fresh / after Reset): plan from scenario.start, drive.
  runPlanner();
});

ui.on('pause', () => {
  if (running) {
    running = false;
    ui.setStatus('Paused');
  }
});

ui.on('reset', () => {
  resetAll();
});

overlays.onCollisionReset(() => {
  resetAll();
});

ui.on('replan', () => {
  if (collided) return;
  if (parked) {
    overlays.showToast('Already parked. Reset to plan again.');
    return;
  }
  // Treat a replan with no current plan the same as Start.
  if (!tracker || !plannedPath) {
    runPlanner();
    return;
  }
  degradeLevel = 0; // a manual replan is fresh intent — retry from the closed-loop top
  runReplanFromCurrent();
});

ui.on('nssPlant', () => {
  resetAll(); // flipping the plant model resets the scenario (same semantics as a scene change)
  saveSettings();
});

ui.on('optimizer', () => {
  plannedPath = null;
  tracker = null;
  trails.clearPlanned();
  if (!running && !collided) ui.setStatus('Idle');
  saveSettings();
});

ui.on('restoreDefaults', () => {
  // Walk every UI control back to its HTML default value.
  ui.restoreDefaults();
  // Drop every override the user accumulated.
  startOverride = null;
  obstaclesOverride = null;
  slotOverride = null;
  barrierOverride = null;
  // Pick up the (possibly newly-default) scenario + direction.
  scenarioKey = ui.getScenario();
  direction = ui.getDirection();
  // Vehicle spec changed back to defaults; push the new values into the
  // VehicleState so kinematics + visuals match before the next plan.
  vehicle.setSpec({
    wheelbase: VEHICLE.wheelbaseDefault,
    maxSteerRad: (VEHICLE.maxSteerDegDefault * Math.PI) / 180,
  });
  // Visualization toggles.
  trails.setPlannedVisible(ui.getShowPlanned());
  trails.setDrivenVisible(ui.getShowDriven());
  // Rebuild scene + sync override readouts back to scenario defaults.
  resetAll();
  // Drop any prior persisted state, then immediately re-save the now-default
  // state so a reload right after this still shows defaults.
  clearSettings();
  saveSettings();
  overlays.showToast('All settings restored to defaults.');
});

ui.on('scenario', (key) => {
  scenarioKey = key;
  startOverride = null; // each scenario gets its own default
  obstaclesOverride = null;
  slotOverride = null;
  barrierOverride = null;
  resetAll();
  saveSettings();
});

ui.on('direction', (d) => {
  // Direction toggles head-in/back-in within the *same* scenario; the
  // overrides (start pose, parked cars, detected target, barrier) describe
  // spatial state independent of direction, so they're preserved. Only the
  // goal heading flips by π — applyOverrides handles that for slot;
  // applyDirection in scenarios.js handles it for the base scenario.
  direction = d;
  resetAll();
  saveSettings();
});

ui.on('startPose', (pose) => {
  startOverride = pose;
  resetAll();
  saveSettings();
});

ui.on('startPoseReset', () => {
  startOverride = null;
  resetAll();
  saveSettings();
});

ui.on('obstacles', (list) => {
  obstaclesOverride = list;
  resetAll();
  saveSettings();
});

ui.on('obstaclesReset', () => {
  obstaclesOverride = null;
  resetAll();
  saveSettings();
});

ui.on('slot', (slot) => {
  slotOverride = slot;
  resetAll();
  saveSettings();
});

ui.on('slotReset', () => {
  slotOverride = null;
  resetAll();
  saveSettings();
});

ui.on('barrier', (barrier) => {
  barrierOverride = barrier;
  resetAll();
  saveSettings();
});

ui.on('barrierReset', () => {
  barrierOverride = null;
  resetAll();
  saveSettings();
});

ui.on('maneuver', () => {
  // The Parking-difficulty dial now also scales the slot tightness (the two
  // scenario "stories" — see scenarios.js TIGHTNESS), so changing it both
  // rebuilds the scene (repositions the neighbour cars, unless a manual
  // obstacle override wins via applyOverrides) AND changes the planner's
  // constraint tier. resetAll re-reads the dial tier into getScenario. It
  // resets UNCONDITIONALLY — same as scenario/direction, which are the other
  // scene-rebuilding controls. The old `if (!running)` guard predated the
  // tightness-scaling role: skipping the rebuild mid-drive left the scene
  // geometry on the old tier while the dial reported the new one, so a
  // subsequent Replan planned new-tier constraints against old-tier geometry.
  resetAll();
  saveSettings();
});

// (`wheelbase` / `steer` handlers removed — vehicle params are LOCKED at
// EXEED Sterra ES (2024) specs in config.js, never user-tunable. Wheelbase
// + max-steer come from VEHICLE.wheelbaseDefault / VEHICLE.maxSteerDegDefault.)

ui.on('plannedToggle', (on) => {
  trails.setPlannedVisible(on);
  saveSettings();
});
ui.on('drivenToggle', (on) => {
  trails.setDrivenVisible(on);
  saveSettings();
});

// Expose for debugging in the browser console.
if (typeof window !== 'undefined') {
  window.__sim = { vehicle, scenario, scenarios: SCENARIOS, ego, trails };
}

// ============================================================================
// HARNESS AUTOSTART HOOK — used by the headless test/capture tooling.
//
// Honoured URL parameters (all optional):
//   ?autostart=1            triggers runPlanner() after a short delay so the
//                           headless harness doesn't have to click Start.
//   ?scenario=<name>        parallel | perpendicular | angled
//   ?direction=<name>       head_in | back_in
//   ?grade=<name>           fast | balanced | production
//   ?budget=<sec>           Search time budget (5/10/30/60/120)
//   ?maxCusps=<n>           Maneuver-budget cap (0/2/4/8/16)
//   ?refine=<0|1>           Optimizer on/off
//   ?plant=<0|1>            Plant model: 0 kinematic (default) | 1 learned NSS
//   ?simspeed=<v>           Sim speed multiplier (0.5/1/2/4)
//   ?p_startX/Z/Th=<v>      Start pose override (Th in degrees)
//   ?p_carA[X|Z|T]=<v>      Parked-car A overrides (T in degrees)
//   ?p_carB[X|Z|T]=<v>      Parked-car B overrides
//   ?p_targetX/Z/T=<v>      Detected-target overrides
//   ?p_bar[Active|X|Z|T|L]  Barrier overrides
//   ?o_<key>=<value>        window.PARAM_OVERRIDES[key] = parseFloat(value)
// ============================================================================
if (typeof window !== 'undefined' && typeof URLSearchParams !== 'undefined') {
  const params = new URLSearchParams(window.location.search);
  const setVal = (id, value) => {
    const el = document.getElementById(id);
    if (!el) return;
    if (el.type === 'checkbox') el.checked = (value === '1' || value === 'true');
    else el.value = value;
    // The UI store listens to 'change'; 'input' triggers live-update for ranges.
    el.dispatchEvent(new Event('change', { bubbles: true }));
    el.dispatchEvent(new Event('input', { bubbles: true }));
  };
  // Scenario/grade-level (the dropdowns):
  if (params.has('scenario')) setVal('hud-bay-type', params.get('scenario'));
  if (params.has('direction')) setVal('hud-approach', params.get('direction'));
  if (params.has('maxCusps')) setVal('hud-cusps', params.get('maxCusps'));
  if (params.has('refine')) setVal('hud-refine', params.get('refine'));
  if (params.has('plant')) setVal('hud-nss-plant', params.get('plant'));   // 1 = learned NSS plant
  if (params.has('simspeed')) setVal('hud-playback', params.get('simspeed'));
  // Scenario-pose overrides (numeric inputs; Th is degrees as in the UI):
  const inputMap = {
    p_startX: 'hud-origin-x', p_startZ: 'hud-origin-z', p_startTh: 'hud-origin-t',
    p_carAX: 'hud-occ-a-x', p_carAZ: 'hud-occ-a-z', p_carAT: 'hud-occ-a-t',
    p_carBX: 'hud-occ-b-x', p_carBZ: 'hud-occ-b-z', p_carBT: 'hud-occ-b-t',
    p_targetX: 'hud-target-x', p_targetZ: 'hud-target-z', p_targetT: 'hud-target-t',
    p_barX: 'hud-bollard-x', p_barZ: 'hud-bollard-z', p_barT: 'hud-bollard-t',
    p_barL: 'hud-bollard-len',
  };
  for (const [pkey, elId] of Object.entries(inputMap)) {
    if (params.has(pkey)) setVal(elId, params.get(pkey));
  }
  if (params.has('p_barActive')) setVal('hud-bollard-active', params.get('p_barActive'));
  // PARAM_OVERRIDES for HA*/LM tuning constants (?o_<key>=<value>).
  const ov = {};
  for (const [k, v] of params.entries()) {
    if (k.startsWith('o_')) {
      const f = parseFloat(v);
      ov[k.slice(2)] = Number.isFinite(f) ? f : v;
    }
  }
  if (Object.keys(ov).length) window.PARAM_OVERRIDES = ov;
  if (params.get('autostart') === '1') {
    // Enable harness emitters (PLANJSON + SCENMETA) for tooling.
    window.__emitHarness = true;
    // Defer long enough for scenario rebuild + UI overrides to take effect.
    setTimeout(() => {
      try { document.getElementById('hud-btn-run').click(); } catch (e) {}
    }, 400);
  }
}
