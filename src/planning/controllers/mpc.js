// Controller 2: short-horizon MPC (hand-rolled Gauss-Newton, no external solver).
//
// Decision = the steering sequence u = [δ_0 … δ_{H-1}] over a receding horizon at the
// coarse step `mpcDt`. The cost tracks the TIME-PARAMETERIZED path reference (sample the
// path by its own `t`) and explicitly penalizes the steering RATE² (the smoothing term)
// + effort. Bounds |δ| ≤ δ_max and |Δδ| ≤ rate·dt. We linearize the bicycle rollout
// (forward sensitivity), accumulate JᵀJ / Jᵀr, solve the H×H normal equations, take a
// few GN steps, apply δ_0, and recede (warm-started). Unlike FF+FB, the rollout predicts
// the actual signed-v dynamics, so REVERSE segments are handled without the
// non-minimum-phase divergence.
import { CONTROL, VEHICLE } from '../../config.js';
import { wrapAngle } from '../../kinematics/ackermann.js';
import { nearestOnPath } from './tracking.js';

const DELTA_MAX = (VEHICLE.maxSteerDegDefault * Math.PI) / 180;
const RATE_MAX = ((VEHICLE.maxSwRateDegS * Math.PI) / 180) / VEHICLE.steeringRatio;

// Sample the path by its own time parameter `t` → { x, z, theta, v } (lerped).
function sampleAtT(path, t) {
  const N = path.length;
  if (t <= path[0].t) { const p = path[0]; return { x: p.x, z: p.z, theta: p.theta, v: p.v ?? 0, dir: p.direction ?? 1 }; }
  if (t >= path[N - 1].t) { const p = path[N - 1]; return { x: p.x, z: p.z, theta: p.theta, v: p.v ?? 0, dir: p.direction ?? 1 }; }
  let lo = 0, hi = N - 1;
  while (lo < hi - 1) { const m = (lo + hi) >> 1; if (path[m].t <= t) lo = m; else hi = m; }
  const a = path[lo], b = path[hi];
  const f = b.t - a.t > 1e-9 ? (t - a.t) / (b.t - a.t) : 0;
  return {
    x: a.x + f * (b.x - a.x), z: a.z + f * (b.z - a.z),
    theta: wrapAngle(a.theta + f * wrapAngle(b.theta - a.theta)),
    v: (a.v ?? 0) + f * ((b.v ?? 0) - (a.v ?? 0)),
    dir: a.direction ?? 1,
  };
}

// Solve A x = b for a small symmetric-PD A (Gaussian elimination with partial pivoting).
function linSolve(A, b, n) {
  const M = A.map((row, i) => [...row, b[i]]);
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    if (Math.abs(M[p][c]) < 1e-12) continue;
    [M[c], M[p]] = [M[p], M[c]];
    for (let r = 0; r < n; r++) {
      if (r === c) continue;
      const f = M[r][c] / M[c][c];
      for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k];
    }
  }
  const x = new Array(n);
  for (let i = 0; i < n; i++) x[i] = Math.abs(M[i][i]) < 1e-12 ? 0 : M[i][n] / M[i][i];
  return x;
}

export function makeMpc(cfg = CONTROL) {
  const H = cfg.mpcHorizon, dtm = cfg.mpcDt, L = VEHICLE.wheelbaseDefault;
  let warm = null; // previous solution, shifted — the warm start
  return {
    compute({ path, idx, vehicle }) {
      // Current path-time (the nearest point's t) → the time-parameterized references.
      const n = nearestOnPath(path, idx, vehicle.x, vehicle.z);
      const a0 = path[n.i], b0 = path[n.i + 1];
      const tNear = (a0.t ?? 0) + n.frac * ((b0.t ?? 0) - (a0.t ?? 0));
      // Build the reference, FREEZING at the next reversal (cusp): the tracker DWELLS at a
      // cusp (the MPC isn't called there), so planning continuous motion THROUGH the pause
      // drifts (the cusped-cell miss). Past the reversal, hold the cusp point with v=0 — the
      // MPC plans the approach to the cusp; the next motion phase re-plans after the dwell.
      const refs = [];
      let dir0 = null, frozen = null;
      for (let k = 0; k < H; k++) {
        if (frozen) { refs.push(frozen); continue; }
        const r = sampleAtT(path, tNear + (k + 1) * dtm);
        if (dir0 === null) dir0 = r.dir;
        if (r.dir !== dir0) { frozen = { ...(refs[refs.length - 1] || r), v: 0 }; refs.push(frozen); }
        else refs.push(r);
      }
      const dPrev = vehicle.delta; // δ before u_0 — anchors the rate residual
      let u = warm ? warm.slice() : new Array(H).fill(dPrev);

      for (let it = 0; it < cfg.mpcGnIters; it++) {
        // Rollout from the live pose with the current u; accumulate JᵀJ and Jᵀr.
        let x = vehicle.x, z = vehicle.z, th = vehicle.theta;
        const Sx = new Array(H).fill(0), Sz = new Array(H).fill(0), Sth = new Array(H).fill(0);
        const JtJ = Array.from({ length: H }, () => new Array(H).fill(0));
        const Jtr = new Array(H).fill(0);
        const add = (w, e, g) => { // residual r=√w·e with gradient √w·g → w·g·gᵀ, w·e·g
          for (let i = 0; i < H; i++) {
            if (g[i] === 0) continue;
            Jtr[i] += w * e * g[i];
            for (let j = 0; j < H; j++) if (g[j] !== 0) JtJ[i][j] += w * g[i] * g[j];
          }
        };
        for (let k = 0; k < H; k++) {
          const vk = refs[k].v;
          const sinth = Math.sin(th), costh = Math.cos(th);
          // position update uses θ_k (depends on u_{<k}); θ update adds the u_k term
          for (let j = 0; j < H; j++) {
            Sx[j] -= vk * sinth * dtm * Sth[j];
            Sz[j] += vk * costh * dtm * Sth[j];
          }
          x += vk * costh * dtm; z += vk * sinth * dtm;
          const tanu = Math.tan(u[k]);
          th = wrapAngle(th + (vk / L) * tanu * dtm);
          const sec2 = 1 / Math.cos(u[k]) ** 2;
          Sth[k] += (vk / L) * sec2 * dtm;
          // residuals at the predicted pose vs refs[k]
          const ref = refs[k], sr = Math.sin(ref.theta), cr = Math.cos(ref.theta);
          const ec = -sr * (x - ref.x) + cr * (z - ref.z);
          const eth = wrapAngle(th - ref.theta);
          const gEc = new Array(H), gEth = new Array(H);
          for (let j = 0; j < H; j++) { gEc[j] = -sr * Sx[j] + cr * Sz[j]; gEth[j] = Sth[j]; }
          add(cfg.mpcWTrack, ec, gEc);
          add(cfg.mpcWHeading, eth, gEth);
          // steering-rate² and effort (sparse gradients)
          const prev = k > 0 ? u[k - 1] : dPrev;
          const gR = new Array(H).fill(0); gR[k] = 1; if (k > 0) gR[k - 1] = -1;
          add(cfg.mpcWRate, u[k] - prev, gR);
          const gE = new Array(H).fill(0); gE[k] = 1;
          add(cfg.mpcWEff, u[k], gE);
        }
        for (let i = 0; i < H; i++) JtJ[i][i] += 1e-6; // tiny Levenberg floor
        const du = linSolve(JtJ, Jtr.map((v) => -v), H);
        for (let i = 0; i < H; i++) {
          u[i] += du[i];
          if (u[i] > DELTA_MAX) u[i] = DELTA_MAX; else if (u[i] < -DELTA_MAX) u[i] = -DELTA_MAX;
        }
      }
      // Rate-feasibility forward clamp on the sequence (the tracker also rate-limits δ_0).
      let prev = dPrev;
      const lim = RATE_MAX * dtm;
      for (let k = 0; k < H; k++) {
        if (u[k] > prev + lim) u[k] = prev + lim; else if (u[k] < prev - lim) u[k] = prev - lim;
        prev = u[k];
      }
      warm = [...u.slice(1), u[H - 1]];
      return u[0];
    },
  };
}
