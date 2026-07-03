// Comprehensive driven-metrics sweep: barrier {on, off} × type × dir × tier.
// Drives the REAL pipeline (node_drive.evalScenario) on every cell and emits a
// diff-able CSV — the frozen baseline for the HA* open-space fix and its
// zero-regression validation. Optional ±5° obstacle skew for robustness.
//
//   node tools/node_sweep.mjs                       # run, print SWEEP CSV
//   node tools/node_sweep.mjs --skew                # add ±5° skew rows
//   OVERRIDES='{"clearGradMax":8}' node ...         # run at tuned params
//   node tools/node_sweep.mjs --diff base.csv       # re-run + flag regressions
//   node tools/node_sweep.mjs --plant nss            # drive the LEARNED NSS plant (A/B vs kinematic)
//   node tools/node_sweep.mjs --ext [--plant nss]    # EXTENDED grid: core + skew +-5 + start-jitter + tightness
//   node tools/node_sweep.mjs --knobs <tune.json>    # apply tuned CI/tracker knobs (reads .best)
import { evalScenario } from './node_drive.mjs';
import { readFileSync } from 'node:fs';

const TYPES = ['perpendicular', 'parallel', 'angled'];
const DIRS = ['head_in', 'back_in'];
const TIERS = [2, 4, 8];
const overrides = process.env.OVERRIDES ? JSON.parse(process.env.OVERRIDES) : {};
const withSkew = process.argv.includes('--skew');
const diffArg = process.argv.indexOf('--diff');
const plantArg = process.argv.indexOf('--plant');
const plantKind = plantArg >= 0 ? process.argv[plantArg + 1] : undefined;
const extMode = process.argv.includes('--ext');
const knobsArg = process.argv.indexOf('--knobs');
const knobs = knobsArg >= 0
  ? JSON.parse(readFileSync(process.argv[knobsArg + 1], 'utf8')).best
  : undefined;
const skews = withSkew ? [0, 5, -5] : [0];

// Rotate every obstacle (+ barrier) about its own centre by `deg` — a coherent
// crooked-neighbour perturbation that stresses the planner, not one fixture.
function skewMutate(s, deg, barOn) {
  const r = (deg * Math.PI) / 180;
  for (const o of s.obstacles) o.theta += r;
  if (s.barrier) { s.barrier.theta += r; s.barrier.enabled = barOn; }
}

// Extended-grid perturbations (S4c). All deterministic; applied identically
// to both plants, so the PLAN per cell is shared and only EXECUTION differs.
// jitter: shift the start along its own heading +-0.25 m and yaw +-3 deg.
function jitterMutate(s, sign) {
  s.start.x += sign * 0.25 * Math.cos(s.start.theta);
  s.start.z += sign * 0.25 * Math.sin(s.start.theta);
  s.start.theta += sign * (3 * Math.PI) / 180;
}
// tightness: every obstacle within 6 m of the goal shifts 7.5 cm toward
// (sign=+1, tighter) or away from (sign=-1, looser) the goal.
function tightnessMutate(s, sign) {
  for (const o of s.obstacles) {
    const dx = s.goal.x - o.cx, dz = s.goal.z - o.cz;
    const d = Math.hypot(dx, dz);
    if (d > 1e-6 && d < 6) {
      o.cx += sign * 0.075 * (dx / d);
      o.cz += sign * 0.075 * (dz / d);
    }
  }
}

async function cell(type, dir, tier, barOn, skew, variant = '') {
  const id0 = `${type.slice(0, 4)}_${dir.slice(0, 4)}_t${tier}_${barOn ? 'on' : 'off'}_s${skew}`
    + (variant ? `_${variant}` : '');
  if (process.env.CELL_FILTER && !new RegExp(process.env.CELL_FILTER).test(id0)) {
    return { id: id0, m: null, row: null };
  }
  const t0 = performance.now();
  const m = await evalScenario(type, dir, tier, {
    mutate: (s) => {
      skewMutate(s, skew, barOn);
      if (variant === 'jp') jitterMutate(s, +1);
      if (variant === 'jm') jitterMutate(s, -1);
      if (variant === 'tp') tightnessMutate(s, +1);
      if (variant === 'tm') tightnessMutate(s, -1);
    },
    overrides,
    plant: plantKind,
    knobs,
  });
  const ms = Math.round(performance.now() - t0);
  const id = `${type.slice(0, 4)}_${dir.slice(0, 4)}_t${tier}_${barOn ? 'on' : 'off'}_s${skew}`
    + (variant ? `_${variant}` : '');
  const row = m.solved
    ? `${id},${barOn},${type},${dir},${tier},${skew},true,${m.mode},${m.cusps},${m.minClearCm},${m.goalErrCm},${ms},${m.durationS}`
    : `${id},${barOn},${type},${dir},${tier},${skew},false,,,,,${ms},`;
  return { id, m, row };
}

async function runAll() {
  const rows = new Map();
  // extended grid: core (skew 0) + skew axis + jitter axis + tightness axis
  const cellsPerCombo = extMode
    ? [[0, ''], [5, ''], [-5, ''], [0, 'jp'], [0, 'jm'], [0, 'tp'], [0, 'tm']]
    : skews.map((sk) => [sk, '']);
  for (const barOn of [true, false]) {
    for (const type of TYPES) {
      for (const dir of DIRS) {
        for (const tier of TIERS) {
          for (const [skew, variant] of cellsPerCombo) {
            const { id, row } = await cell(type, dir, tier, barOn, skew, variant);
            if (row !== null) rows.set(id, row);
          }
        }
      }
    }
  }
  return rows;
}

const HEADER = 'SWEEP id,barrierOn,type,dir,tier,skew,solved,mode,cusps,minClearCm,goalErrCm,ms,durationS';

if (diffArg >= 0) {
  // Diff mode: re-run current build vs a frozen baseline CSV; flag regressions.
  const baseTxt = readFileSync(process.argv[diffArg + 1], 'utf8');
  const base = new Map();
  for (const ln of baseTxt.split('\n')) {
    if (!ln.startsWith('SWEEP ') || ln.includes('id,barrierOn')) continue;
    const f = ln.slice(6).split(',');
    base.set(f[0], f); // id -> fields
  }
  const cur = await runAll();
  let regressions = 0, gains = 0;
  for (const [id, row] of cur) {
    const c = row.split(',');
    const b = base.get(id);
    if (!b) { console.log(`SWEEP NEW ${id}: ${row}`); continue; }
    const [, , , , , , bSolved, bMode, bCusps] = b;
    const [, , , , , , cSolved, cMode, cCusps, cClr, cGoal] = c;
    const flags = [];
    // Regression: a cell that solved no longer solves, or mode/cusp changed on a barrier-ON cell.
    if (bSolved === 'true' && cSolved !== 'true') flags.push(`SOLVE_LOST ${bSolved}->${cSolved}`);
    if (bSolved === 'true' && cSolved === 'true') {
      if (bMode !== cMode) flags.push(`MODE ${bMode}->${cMode}`);
      if (bCusps !== cCusps) flags.push(`CUSP ${bCusps}->${cCusps}`);
      if (+cClr < 20) flags.push(`FLOOR ${cClr}`);
      if (cMode === 'roll' && +cGoal > 2.5) flags.push(`GOAL ${cGoal}`);
    }
    if (bSolved !== 'true' && cSolved === 'true') { gains++; console.log(`SWEEP GAIN ${id}: now ${cMode} clr${cClr} goal${cGoal}`); }
    if (flags.length) { regressions++; console.log(`SWEEP REGRESSION ${id}: ${flags.join(', ')}  [${row}]`); }
  }
  console.log(`\nSWEEP DIFF SUMMARY: ${regressions} regression(s), ${gains} gain(s)`);
} else {
  const rows = await runAll();
  console.log(HEADER);
  for (const row of rows.values()) console.log('SWEEP ' + row);
}
