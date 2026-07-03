// Parity experiment: record the EXACT per-substep command stream the deployed
// plant consumes (and its outputs), for replay through the original Python
// implementation (PyNSSM-Parking scripts/verify_port_parity.py).
//
//   node tools/dump_cmd_stream.mjs drive <type> <dir> <tier>   # a real NSS drive
//   node tools/dump_cmd_stream.mjs fuzz [steps] [seed]         # seeded random commands
//
// Rows: [gear, tarTq(RAW, pre-N-gate), tarDec, steerReq, VxKmh, yawDegS, AxG, AyG]
// (outputs are POST-step). Writes tools/parity/<name>.json.
import { readFileSync, writeFileSync, mkdirSync } from 'node:fs';
import { planPipeline, kinematifyPath } from '../src/planning/plan_pipeline.js';
import { PathTracker } from '../src/planning/path_tracker.js';
import { getScenario } from '../src/environment/scenarios.js';
import { VEHICLE, SIM } from '../src/config.js';
import { createPlantAdapter } from '../src/plant/adapter.js';
import { NssPlant } from '../src/plant/nss_plant.js';

const plantData = JSON.parse(readFileSync(new URL('../src/plant/plant_v20.json', import.meta.url)));
mkdirSync(new URL('./parity/', import.meta.url), { recursive: true });

function record(nss) {
  const rows = [];
  const orig = nss.stepCommands.bind(nss);
  nss.stepCommands = (cmd) => {
    const r = orig(cmd);
    rows.push([cmd.gear, cmd.tarTq, cmd.tarDec, cmd.steerReq,
               nss.VxKmh, nss.yawDegS, nss.AxG, nss.AyG,
               nss.prevDrive, nss.prevSteer, nss.prevRod, nss.prevMc]);
    return r;
  };
  return rows;
}

const mode = process.argv[2] ?? 'drive';

if (mode === 'drive') {
  const [type, dir, tier] = [process.argv[3] ?? 'parallel', process.argv[4] ?? 'head_in', Number(process.argv[5] ?? 2)];
  const s = getScenario(type, dir, tier);
  const veh = { wheelbase: VEHICLE.wheelbaseDefault, maxSteer: (VEHICLE.maxSteerDegDefault * Math.PI) / 180 };
  const r = await planPipeline(s.start, {
    scenario: s, scenarioKey: type, direction: dir, vehicle: veh, maxCusps: tier,
    optimizerEnabled: true, overrides: {}, isLive: () => true, onStatus: () => {}, onToast: () => {},
  });
  if (!r) { console.error('no plan'); process.exit(1); }
  const sparse = r.waypoints.map((p) => ({ ...p }));
  kinematifyPath(sparse, r.mode, {});
  const adapter = createPlantAdapter(plantData);
  const rows = record(adapter.nss);
  const vv = { x: sparse[0].x, z: sparse[0].z, theta: sparse[0].theta, v: 0, delta: 0 };
  const ctrl = r.controller === 'mpc' ? 'mpc' : 'mpc'; // NSS execution is closed-loop (parity w/ node_drive)
  const tk = new PathTracker(sparse, vv, { mode: r.mode, controller: ctrl, plant: adapter });
  tk.dt = SIM.dtFixed;
  for (let i = 0; i < 60 * 200 && !tk.done; i++) tk.step();
  const name = `drive_${type}_${dir}_t${tier}`;
  const out = { kind: name, dt: plantData.meta.dt, sw0: 0, n: rows.length,
                done: tk.done, rows };
  writeFileSync(new URL(`./parity/${name}.json`, import.meta.url), JSON.stringify(out));
  console.log(`${name}: ${rows.length} substeps, done=${tk.done}`);
} else {
  // fuzz: seeded LCG; exercises the WHOLE input domain incl. the clamps
  // (tarTq>763, tarDec<-0.8, steer slew>550 deg/s, |steer|>400).
  const steps = Number(process.argv[3] ?? 4000);
  let seed = Number(process.argv[4] ?? 42) >>> 0;
  const rand = () => ((seed = (seed * 1664525 + 1013904223) >>> 0) / 2 ** 32);
  const nss = new NssPlant(plantData);
  nss.reset(0, 0, [0, 0, 0, 0]);
  const rows = record(nss);
  let gear = 0, hold = 0, steer = 0;
  for (let i = 0; i < steps; i++) {
    if (hold-- <= 0) { gear = [-1, 0, 1][Math.floor(rand() * 3)]; hold = 50 + Math.floor(rand() * 250); }
    const tarTq = rand() * 900;                    // exceeds the 763 input domain
    const tarDec = -rand() * 1.0 + 0.02;           // exceeds -0.8, dips past 0
    steer = Math.max(-450, Math.min(450, steer + (rand() * 16 - 8))); // ~800 deg/s walk
    nss.stepCommands({ gear, tarTq, tarDec, steerReq: steer });
  }
  const name = `fuzz_s${process.argv[4] ?? 42}_n${steps}`;
  const out = { kind: name, dt: plantData.meta.dt, sw0: 0, n: rows.length, rows };
  writeFileSync(new URL(`./parity/${name}.json`, import.meta.url), JSON.stringify(out));
  console.log(`${name}: ${rows.length} substeps`);
}
