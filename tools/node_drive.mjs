// Phase B — Node metric harness. Plans + DRIVES (the real PathTracker) a
// scenario in Node and computes the full driven metric set: steer-while-moving,
// peak steering / min turning radius, duration, peak speed, min OBB clearance
// (true point-to-edge, matching the local drive-audit harness), and goal-reach. This
// is the evaluation function the fidelity tuner optimizes — it runs the SAME
// tracker the browser does, so its metrics match measure_drive without a browser.
//
// Usage: node tools/node_drive.mjs [type] [direction] [tier]
import { readFileSync } from 'node:fs';
import { planPipeline, kinematifyPath } from '../src/planning/plan_pipeline.js';
import { PathTracker } from '../src/planning/path_tracker.js';
import { getScenario } from '../src/environment/scenarios.js';
import { VEHICLE, SIM } from '../src/config.js';
import { createPlantAdapter } from '../src/plant/adapter.js';

// NSS plant (golden-verified port, src/plant/) — lazy-loaded once; a FRESH
// adapter per drive (the plant + command interface are stateful).
let _plantData = null;
function nssAdapter(ciOpts = {}) {
  if (!_plantData) _plantData = JSON.parse(readFileSync(new URL('../src/plant/plant_v20.json', import.meta.url)));
  return createPlantAdapter(_plantData, ciOpts);
}

const LEN = VEHICLE.length, WID = VEHICLE.width, RO = VEHICLE.rearOverhang, L = VEHICLE.wheelbaseDefault;

// --- OBB geometry (bare ego contour, point-to-edge) ---
function obb(cx, cz, hx, hz, th) {
  const c = Math.cos(th), s = Math.sin(th);
  return [[hx, hz], [hx, -hz], [-hx, -hz], [-hx, hz]].map(([dx, dz]) => [cx + dx * c - dz * s, cz + dx * s + dz * c]);
}
export function egoOBB(x, z, th) {
  const off = LEN / 2 - RO;
  return obb(x + Math.cos(th) * off, z + Math.sin(th) * off, LEN / 2, WID / 2, th);
}
function satOverlap(A, B) {
  for (const poly of [A, B]) {
    const n = poly.length;
    for (let i = 0; i < n; i++) {
      const ex = poly[(i + 1) % n][0] - poly[i][0], ez = poly[(i + 1) % n][1] - poly[i][1];
      let ax = -ez, az = ex; const Ln = Math.hypot(ax, az) || 1; ax /= Ln; az /= Ln;
      const pa = A.map((p) => p[0] * ax + p[1] * az), pb = B.map((p) => p[0] * ax + p[1] * az);
      if (Math.min(...pb) > Math.max(...pa) || Math.min(...pa) > Math.max(...pb)) return false;
    }
  }
  return true;
}
function ptSeg(px, pz, ax, az, bx, bz) {
  const dx = bx - ax, dz = bz - az, L2 = dx * dx + dz * dz;
  const t = L2 < 1e-12 ? 0 : Math.max(0, Math.min(1, ((px - ax) * dx + (pz - az) * dz) / L2));
  return Math.hypot(px - (ax + t * dx), pz - (az + t * dz));
}
export function satGap(A, B) {
  if (satOverlap(A, B)) return 0;
  let best = 1e9;
  for (const [P, Q] of [[A, B], [B, A]]) {
    const m = Q.length;
    for (const [px, pz] of P) for (let i = 0; i < m; i++) best = Math.min(best, ptSeg(px, pz, Q[i][0], Q[i][1], Q[(i + 1) % m][0], Q[(i + 1) % m][1]));
  }
  return best;
}
export function obstacleOBBs(scenario) {
  const obs = scenario.obstacles.map((o) => obb(o.cx, o.cz, o.halfX, o.halfZ, o.theta));
  const b = scenario.barrier;
  if (b && b.enabled) obs.push(obb(b.cx, b.cz, b.halfLen, b.halfWid, b.theta));
  return obs;
}

// Drive the kinematified sparse path with the REAL tracker; capture [t,v,δ,x,z,θ].
export function driveTrace(sparse, mode, controller, plantKind, knobs = {}) {
  const vv = { x: sparse[0].x, z: sparse[0].z, theta: sparse[0].theta, v: 0, delta: 0 };
  const tk = new PathTracker(sparse, vv, {
    speedFwd: VEHICLE.maxSpeedFwd * 0.8, speedRev: VEHICLE.maxSpeedRev * 0.85,
    goalTolXY: VEHICLE.goalToleranceXY, goalTolYaw: VEHICLE.goalToleranceYaw, mode, controller,
    plant: plantKind === 'nss' ? nssAdapter(knobs.ci) : null,
    ...(knobs.tracker ?? {}),
  });
  tk.dt = SIM.dtFixed;
  const tr = []; let t = 0;
  for (let i = 0; i < 200000; i++) {
    const cmd = tk.step(); t += SIM.dtFixed;
    tr.push([t, vv.v, vv.delta, vv.x, vv.z, vv.theta]);
    if (cmd.done) break;
  }
  return tr;
}

export async function evalScenario(type, dir, tier, opts = {}) {
  const s = getScenario(type, dir, tier);
  if (opts.mutate) opts.mutate(s); // for the scenario-set / tuner: tweak the existing elements
  const veh = { wheelbase: L, maxSteer: (VEHICLE.maxSteerDegDefault * Math.PI) / 180 };
  const ov = opts.overrides || {};
  const r = await planPipeline(s.start, {
    scenario: s, scenarioKey: type, direction: dir, vehicle: veh, maxCusps: tier,
    optimizerEnabled: opts.optimizer !== false, overrides: ov,
    isLive: () => true, onStatus: () => {}, onToast: () => {},
    onDebug: process.env.DBG ? (d) => console.error('DBG ' + JSON.stringify(d)) : undefined,
  });
  if (!r) return { solved: false };
  const sparse = r.waypoints.map((p) => ({ ...p }));
  // Same kinematify knobs the gate used (planPipeline), so the realised drive matches.
  kinematifyPath(sparse, r.mode, { cruiseFactor: ov.cruiseFactor, parkAccel: ov.parkAccel, parkDecel: ov.parkDecel });
  let ctrl = opts.controller ?? r.controller; // A/B override, else the pipeline's chosen controller
  // NSS plant: execution is CLOSED-LOOP (a real APS tracks by feedback) — the
  // open-loop 'ffstop'/null picks (tuned for the ideal kinematic plant) upgrade
  // to 'mpc'. NOT 'fffb': FF+FB is non-minimum-phase UNSTABLE on reverse legs
  // (item 55 A/B: parallel 192 cm / angled-back 772 cm divergence); MPC predicts
  // the signed-v dynamics and tracks reverse — the only controller that does.
  if (opts.plant === 'nss' && ctrl !== 'mpc' && ctrl !== 'ff') ctrl = 'mpc';
  if (ctrl === 'ff') ctrl = null;  // explicit feed-forward (A/B diagnostics)
  const tr = driveTrace(sparse, r.mode, ctrl, opts.plant, opts.knobs ?? {});
  const v = tr.map((x) => x[1]), d = tr.map((x) => x[2]);
  let dswSum = 0, dswMoving = 0, pkDelta = 0, pkV = 0;
  const swr = []; // driven steering-wheel rate (deg/s) while moving — for SW-rate fidelity
  for (let i = 1; i < d.length; i++) {
    const dd = Math.abs(d[i] - d[i - 1]); dswSum += dd; if (Math.abs(v[i]) > 0.2) { dswMoving += dd; swr.push(12.1 * dd / SIM.dtFixed * 180 / Math.PI); }
  }
  for (const x of d) pkDelta = Math.max(pkDelta, Math.abs(x));
  for (const x of v) pkV = Math.max(pkV, Math.abs(x));
  const swm = dswSum > 1e-9 ? dswMoving / dswSum : 0;
  swr.sort((a, b) => a - b);
  const swPct = (p) => (swr.length ? swr[Math.min(swr.length - 1, Math.floor(p * swr.length))] : 0);
  const swRateP95 = swPct(0.95), swRateP50 = swPct(0.50), swRatePeak = swr.length ? swr[swr.length - 1] : 0;
  // v-vs-SW faithfulness: mean |v| in the high-steering frames vs the low ones (real
  // ~1.32 — the car goes FASTER where it steers hardest, doesn't slow in the curve).
  const mvA = v.map(Math.abs), mdA = d.map(Math.abs);
  const order = mdA.map((_, i) => i).filter((i) => mvA[i] > 0.15).sort((x, y) => mdA[x] - mdA[y]);
  const meanV = (arr) => arr.reduce((s, i) => s + mvA[i], 0) / (arr.length || 1);
  const vLo = meanV(order.slice(0, Math.floor(order.length * 0.4)));
  const vHi = meanV(order.slice(Math.floor(order.length * 0.6)));
  const vRatio = vLo > 1e-6 ? vHi / vLo : 0;
  const pkDeg = (pkDelta * 180) / Math.PI;
  const rmin = pkDeg > 0.5 ? L / Math.tan((pkDeg * Math.PI) / 180) : Infinity;
  const obs = obstacleOBBs(s);
  let clr = 1e9;
  for (const row of tr) { const E = egoOBB(row[3], row[4], row[5]); for (const B of obs) clr = Math.min(clr, satGap(E, B)); }
  const last = tr[tr.length - 1];
  let cusps = 0;
  for (let i = 1; i < sparse.length; i++) if (sparse[i].direction !== sparse[i - 1].direction) cusps++;
  return {
    solved: true, mode: r.mode, controller: (opts.controller ?? r.controller) ?? null, opt: !!r.raw, cusps,
    swm: +swm.toFixed(3), peakDeltaDeg: +pkDeg.toFixed(1), minRadiusM: +rmin.toFixed(2),
    durationS: +last[0].toFixed(1), peakV: +pkV.toFixed(2), vRatio: +vRatio.toFixed(2),
    swRateP95: +swRateP95.toFixed(0), swRateP50: +swRateP50.toFixed(0), swRatePeak: +swRatePeak.toFixed(0),
    minClearCm: +(clr * 100).toFixed(1), goalErrCm: +(Math.hypot(last[3] - s.goal.x, last[4] - s.goal.z) * 100).toFixed(2),
  };
}

// CLI
if (import.meta.url === `file://${process.argv[1]}`) {
  const type = process.argv[2] || 'perpendicular';
  const dir = process.argv[3] || 'head_in';
  const tier = Number(process.argv[4] ?? 2);
  const controller = process.argv[5] || undefined; // 'fffb' | 'mpc' (A/B); default = feed-forward
  const plant = process.argv[6] || undefined;       // 'nss' = the learned plant (default kinematic)
  const m = await evalScenario(type, dir, tier, { controller, plant });
  console.log(`DRIVE ${type} ${dir} t${tier}${controller ? ' [' + controller + ']' : ''}${plant ? ' {' + plant + '}' : ''}: ${JSON.stringify(m)}`);
}
