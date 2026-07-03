// Neural state-space (NSS) vehicle plant — the in-browser port of the
// PyNSSM-Parking v2.0 deployed model + cascaded actuator submodels.
//
// Source of truth: PyNSSM-Parking `scripts/export_plant_json.py` → `plant_v20.json`
// (net weights, normalization stats, actuator submodels, I/O limits) and the
// Python reference rollout `run_actuator_phaseB.closed_loop_rollout` (physics-
// residual psi_dot, limiter='none'). Golden-verified against per-step Python
// reference traces (a local development harness) — DO NOT change numeric order
// of operations without re-running that verification.
//
// Math conventions (mirror the Python exactly):
//   to_unit(x, lo, hi)   = 2(x−lo)/(hi−lo) − 1        (hi==lo → 0)
//   from_unit(z, lo, hi) = (z+1)/2·(hi−lo) + lo
//   U row = [Gear∈{−1,0,1}, Torque Nm, BrakePressure bar, SteerAngle SW-deg]
//   internal state = [Vx_scaled, psi_dot_RESIDUAL_scaled]; observed psi_dot = bicycle + residual
//   bicycle psi_dot_ref(raw deg/s) = (Vx_kmh/3.6)/L · tan(δ_SW·π/180 / i_sw) · 180/π
//
// float32 parity: the Python side computes in torch float32; we round at the
// same op boundaries with Math.fround (per-neuron accumulate stays f64, the
// layer OUTPUT is frounded — close enough for ≲1e-4 trace agreement).

const fr = Math.fround;

// ---------- generic helpers ----------
export function toUnit(x, lo, hi) {
  if (hi === lo) return 0;
  return fr((2 * (x - lo)) / (hi - lo) - 1);
}
export function fromUnit(z, lo, hi) {
  if (hi === lo) return lo;
  return fr(((z + 1) / 2) * (hi - lo) + lo);
}
const clampNum = (v, lo, hi) => {
  if (lo !== null && lo !== undefined) v = Math.max(v, lo);
  if (hi !== null && hi !== undefined) v = Math.min(v, hi);
  return v;
};

// MLP forward: layers = [{w: out×in, b: out}], tanh between layers, linear last.
function mlpForward(layers, x) {
  let cur = x;
  for (let li = 0; li < layers.length; li++) {
    const { w, b } = layers[li];
    const out = new Float64Array(w.length);
    for (let o = 0; o < w.length; o++) {
      let acc = b[o];
      const row = w[o];
      for (let i = 0; i < row.length; i++) acc += row[i] * cur[i];
      out[o] = li < layers.length - 1 ? fr(Math.tanh(fr(acc))) : fr(acc);
    }
    cur = out;
  }
  return cur;
}

// ---------- clamp_io (port of src/actuators.py) ----------
export function clampIo(limitsTable, channel, value, side, prev = null, dt = 0.01) {
  const lim = limitsTable[channel];
  if (!lim) return value;
  if (side === 'in') return clampNum(value, lim.in_lo, lim.in_hi);
  // side === 'out': physical floor/lock, then (steer) slew vs prev
  value = clampNum(value, lim.out_lo, lim.out_hi);
  if (lim.slew !== null && lim.slew !== undefined && prev !== null) {
    const d = lim.slew * dt;
    value = clampNum(value, prev - d, prev + d);
  }
  return value;
}

// ---------- actuator submodels ----------
function actuatorStep(act, limits, cmdRaw, prevRaw, stateFeatRaw, dt, histObj = null) {
  // Mirrors closed_loop_rollout.predict_one_step / _step_dispatch semantics:
  // input clamp → normalized step (NARX window | lag1 | hammerstein)
  // → denorm → output clamp (floor/lock/slew vs prev).
  // histObj (Option-A runtime, 2026-06-12): per-PLANT holder {buf} of the TRUE
  // normalized command history, most recent first; filled with the first
  // pushed command (predict_sequence pre-trial padding), shifted each step.
  // Lives on the NssPlant instance, NOT on `act` — plantData is shared across
  // plant copies (the drive-gate's validation plants) and a buffer on `act`
  // would cross-contaminate them. null → the legacy constant-window shortcut
  // (≈exact for 50 ms windows, wrong for the 1 s brake — never use for it).
  const st = act.norm_stats;
  const c = clampIo(limits, act.channel, cmdRaw, 'in');
  const cN = toUnit(fr(c), st.cmd_lo, st.cmd_hi);
  let pN;
  if (act.arch === 'narx') {
    const nIn = act.n_lags + 1 + act.state_dim;
    const x = new Float64Array(nIn);
    if (histObj) {
      if (!histObj.buf || histObj.buf.length !== act.n_lags + 1) {
        histObj.buf = new Float64Array(act.n_lags + 1).fill(cN);
      } else {
        const b = histObj.buf;
        for (let i = act.n_lags; i > 0; i--) b[i] = b[i - 1];
        b[0] = cN;
      }
      x.set(histObj.buf);
    } else {
      for (let i = 0; i <= act.n_lags; i++) x[i] = cN;     // legacy constant window
    }
    if (act.state_dim > 0) {
      const sl = st.state_lo, sh = st.state_hi;
      for (let k = 0; k < act.state_dim; k++) {
        const lo = sl[k];
        const hi = (sh[k] - lo < 1e-8) ? lo + 1.0 : sh[k]; // sh_safe guard
        x[act.n_lags + 1 + k] = fr((2 * (fr(stateFeatRaw[k]) - lo)) / (hi - lo) - 1);
      }
    }
    pN = mlpForward(act.linears, x)[0];
  } else if (act.arch === 'lag1') {
    if ((act.state_dim ?? 0) > 0) {
      throw new Error('state-aware lag1 not ported (state_proj would be silently ignored)');
    }
    const prevN = toUnit(fr(prevRaw), st.act_lo, st.act_hi);
    const alpha = act.dt / act.tau;                         // cmd_only: no state_proj term
    pN = fr(prevN + fr(alpha * fr(cN - prevN)));
  } else if (act.arch === 'hammerstein') {
    if ((act.state_dim ?? 0) > 0) {
      throw new Error('state-aware hammerstein not ported (state features would be silently ignored)');
    }
    const prevN = toUnit(fr(prevRaw), st.act_lo, st.act_hi);
    const psi = mlpForward(act.psi_linears, [cN])[0];
    const alpha = act.dt / act.tau;
    pN = fr(prevN + fr(alpha * fr(psi - prevN)));
  } else {
    throw new Error(`unsupported actuator arch ${act.arch}`);
  }
  let p = fromUnit(pN, st.act_lo, st.act_hi);
  p = clampIo(limits, act.channel, p, 'out', prevRaw, dt);
  return fr(p);
}

// ---------- the plant ----------
export class NssPlant {
  constructor(plantData) {
    this.d = plantData;
    this.stats = plantData.stats;            // {U_min[4], U_max[4], Y_min[4], Y_max[4]}
    this.clip = plantData.stats_clip;
    this.L = plantData.meta.wheelbase_m;
    this.isw = plantData.meta.steering_ratio;
    this.dt = plantData.meta.dt;             // 0.01 s — the NSS native step
    this.usePhysics = plantData.meta.use_physics_psidot;
    // Fail loudly on exports this port does not implement: the forward pass
    // hardcodes forward-Euler + tanh, and the U-row normalization assumes the
    // reference's unconditional clipping (clipped stats).
    const integ = plantData.meta.integrator ?? 'euler';
    const activ = plantData.meta.activation ?? 'tanh';
    if (integ !== 'euler' || activ !== 'tanh') {
      throw new Error(`NssPlant port supports euler/tanh only (got ${integ}/${activ}) — extend the port and re-run the goldens`);
    }
    if (plantData.stats_clip !== true) {
      throw new Error('NssPlant expects clipped normalization stats (stats_clip=true); the Python reference clips unconditionally');
    }
    this.acts = plantData.actuators;          // {drive, steer, brake_direct} (or legacy brake_1+brake_2 cascade)
    this.limits = plantData.actuator_limits;
    this.reset(0, 0, [0, 0, 0, 0]);
  }

  // ----- normalization -----
  uRowN(uRaw) {
    const { U_min, U_max } = this.stats;
    const out = new Float64Array(4);
    for (let i = 0; i < 4; i++) {
      const v = this.clip ? clampNum(uRaw[i], U_min[i], U_max[i]) : uRaw[i];
      out[i] = fr((2 * (v - U_min[i])) / (U_max[i] - U_min[i]) - 1);
    }
    return out;
  }
  yScale(i, raw) {        // raw → scaled (Y col i), clip like normalize_inference_data
    const { Y_min, Y_max } = this.stats;
    const v = this.clip ? clampNum(raw, Y_min[i], Y_max[i]) : raw;
    return fr((2 * (v - Y_min[i])) / (Y_max[i] - Y_min[i]) - 1);
  }
  yDenorm(i, z) {
    const { Y_min, Y_max } = this.stats;
    return fr(((z + 1) / 2) * (Y_max[i] - Y_min[i]) + Y_min[i]);
  }

  // bicycle psi_dot_ref in SCALED space (port of train.bicycle_psidot_scaled)
  bicycleScaled(vxScaled, steerScaled) {
    const { U_min, U_max, Y_min, Y_max } = this.stats;
    const vxRaw = fr(((vxScaled + 1) / 2) * (Y_max[0] - Y_min[0]) + Y_min[0]);
    const stRaw = fr(((steerScaled + 1) / 2) * (U_max[3] - U_min[3]) + U_min[3]);
    const yawRaw = fr(((vxRaw / 3.6) / this.L) * Math.tan((stRaw * Math.PI) / 180 / this.isw) * (180 / Math.PI));
    return fr((2 * (yawRaw - Y_min[1])) / (Y_max[1] - Y_min[1]) - 1);
  }

  // ----- lifecycle -----
  /** Reset to a raw initial state. u0Raw = the first input row [gear,T,Pb,δ] (raw). */
  reset(vx0Kmh, yaw0DegS, u0Raw) {
    this.uPrevN = this.uRowN(u0Raw);
    const x0 = new Float64Array(2);
    x0[0] = this.yScale(0, vx0Kmh);
    x0[1] = this.yScale(1, yaw0DegS);
    if (this.usePhysics) x0[1] = fr(x0[1] - this.bicycleScaled(x0[0], this.uPrevN[3]));
    this.x = x0;                                   // internal [vx_s, resid_s]
    // actuator prev trackers (raw units) — init to the provided actuals
    this.prevDrive = u0Raw[1];
    this.prevSteer = u0Raw[3];
    this.prevRod = 0;
    this.prevMc = u0Raw[2];
    this.gearPrevRaw = u0Raw[0];
    // true command-history buffers (Option-A runtime) — per-instance, reset
    // with the maneuver; filled by the first command actuatorStep pushes
    this.hDrive = { buf: null };
    this.hBrakeDir = { buf: null };
    this.hBrake2 = { buf: null };
    this.nGate = this.nGate ?? true;               // N-mode TarTq hard limit (parity replays may disable)
    this._updateObserved(this.uPrevN);
  }
  /** Optionally seed the brake-cascade RodStroke tracker (golden replays). */
  setBrakeRodInit(rodRaw) { this.prevRod = rodRaw; }

  /** Steering-only step while PARKED: the EPS still tracks SteerReq in P
   *  (drivers center the wheel after parking) while the vehicle states stay
   *  pinned. Keeps the actuator state — and the instrument cluster reading
   *  it — consistent with the terminal straighten-the-wheels behavior. */
  stepSteerOnly(steerReqRaw) {
    const dSw = actuatorStep(this.acts.steer, this.limits, steerReqRaw, this.prevSteer, null, this.dt);
    this.prevSteer = dSw;
  }

  _updateObserved(uN) {
    const obs = [this.x[0], this.x[1]];
    if (this.usePhysics) obs[1] = fr(obs[1] + this.bicycleScaled(this.x[0], uN[3]));
    this.obsN = obs;
    const yIn = [obs[0], obs[1], uN[1], uN[2], uN[3]];
    const yN = mlpForward(this.d.output_net, yIn);
    this.VxKmh = this.yDenorm(0, obs[0]);
    this.yawDegS = this.yDenorm(1, obs[1]);
    this.AxG = this.yDenorm(2, yN[0]);
    this.AyG = this.yDenorm(3, yN[1]);
  }

  /** ONE dt=0.01 step with a raw ACTUAL input row [gear, T_Nm, Pb_bar, δ_SWdeg].
   *  (pure-NSS mode — actuator outputs supplied externally / ground truth). */
  stepActuals(uRaw) {
    const uN = this.uRowN(uRaw);
    // euler: x_t = x_{t-1} + f(x_{t-1}, u_{t-1})·dt — note the PREVIOUS input row
    const f = mlpForward(this.d.state_net, [this.x[0], this.x[1], this.uPrevN[0], this.uPrevN[1], this.uPrevN[2], this.uPrevN[3]]);
    this.x = new Float64Array([fr(this.x[0] + fr(f[0] * this.dt)), fr(this.x[1] + fr(f[1] * this.dt))]);
    this.uPrevN = uN;
    this._updateObserved(uN);
    return this;
  }

  /** ONE dt=0.01 step from COMMANDS: {gear, tarTq, tarDec, steerReq} (raw).
   *  Runs the actuator submodels (drive narx+state_uniform, steer lag1,
   *  brake: single-stage direct narx if exported, else the hammerstein→narx
   *  cascade) to produce the actual input row, then the
   *  NSS step. Gear rules: P → states pinned to 0 (handled by caller via
   *  pinStates); N → TarTq hard-forced to 0 (drive submodel never sees it). */
  stepCommands(cmd) {
    const gear = cmd.gear;                            // −1 R, 0 N, +1 D (NSS domain)
    // state features for the state-aware drive: OBSERVED [Vx kmh, yaw deg/s, gear_prevRow]
    const sf = [this.VxKmh, this.yawDegS, this.gearPrevRaw ?? gear];
    const tarTq = (gear === 0 && this.nGate) ? 0 : cmd.tarTq;   // N: hard input limit (user rule)
    const T = actuatorStep(this.acts.drive, this.limits, tarTq, this.prevDrive, sf, this.dt, this.hDrive);
    this.prevDrive = T;
    const dSw = actuatorStep(this.acts.steer, this.limits, cmd.steerReq, this.prevSteer, null, this.dt);
    this.prevSteer = dSw;
    let Pb;
    if (this.acts.brake_direct) {
      Pb = actuatorStep(this.acts.brake_direct, this.limits, cmd.tarDec, this.prevMc, null, this.dt, this.hBrakeDir);
    } else {
      const rod = actuatorStep(this.acts.brake_1, this.limits, cmd.tarDec, this.prevRod, null, this.dt);
      this.prevRod = rod;
      Pb = actuatorStep(this.acts.brake_2, this.limits, rod, this.prevMc, null, this.dt, this.hBrake2);
    }
    this.prevMc = Pb;
    this.gearPrevRaw = gear;
    return this.stepActuals([gear, T, Pb, dSw]);
  }

  /** P-mode pin: zero the vehicle states (parking pawl). */
  pinStates(u0Raw) {
    this.reset(0, 0, u0Raw ?? [0, this.prevDrive, this.prevMc, this.prevSteer]);
  }
}

export default NssPlant;
