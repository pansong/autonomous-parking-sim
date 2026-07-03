// Command interface — the ADCU low-level of the control stack (S1 design,
// 2026-06-10). Converts the tracker's per-frame command pair
// (v_cmd m/s signed, δ_cmd road-wheel rad) into the production actuator
// command set the NSS plant consumes: { gear, tarTq, tarDec, steerReq }.
//
//   steering:  SteerReq = δ_cmd · i_sw · 180/π   (steering-wheel degrees;
//              the plant's clamp_io applies the ±400° lock + slew guard)
//   gear FSM:  P (idle/parked) | R | N | D, mapped to the NSS's {−1, 0, +1}.
//              FIELD-DATA RULE (all 72 logged direction changes): R↔D flips
//              DIRECTLY at standstill — no N pass-through mid-maneuver.
//              Shifts only happen below `stopEps`; P pins the plant states.
//   longitudinal: PI on the along-gear speed error e = dir·(v_cmd − v_act):
//              e > 0 → TarTq ∈ [0, 763] Nm (drive);  e < 0 → TarDec ∈ [−0.8, 0]
//              m/s² (brake) — mutually exclusive, conditional anti-windup,
//              integrator reset at gear changes.
const RAD2DEG = 180 / Math.PI;

export class CommandInterface {
  constructor(opts = {}) {
    this.isw = opts.steeringRatio ?? 12.1;
    // PI gains (initial: ~2.1 t vehicle, wheel r≈0.382 m → ~0.27 m/s² per 100 Nm;
    // brake channel commands deceleration directly, so its gain is ~1/s).
    this.kpTq = opts.kpTq ?? 1400;     // Nm per (m/s)         [S4b tuned; was 2200]
    this.kiTq = opts.kiTq ?? 900;      // Nm per (m·s⁻¹·s)
    this.kpDec = opts.kpDec ?? 1.6;    // (m/s²) per (m/s)     [direct-plant re-tune 2026-06-11; cascade-era 2.6]
    this.stopEps = opts.stopEps ?? 0.02;  // |v| below which the car counts as stopped (m/s; above the learned EV creep)
    // stop-control shape (S4b tuner axes; defaults = the proven behavior):
    this.rampFloor = opts.rampFloor ?? 0.35;  // min |TarDec| while stopping (m/s²)  [direct-plant re-tune; cascade-era 0.5]
    this.escRate = opts.escRate ?? 1.0;       // brake escalation while slow-but-not-stopped (m/s³)  [direct-plant re-tune; cascade-era 0.15]
    this.holdDec = opts.holdDec ?? 0.3;       // standstill hold |TarDec| (m/s²)  [direct-plant re-tune; cascade-era 0.65]
    this.reset();
  }

  reset() {
    this.gear = 'P';
    this.integ = 0;
    this.vRefPrev = 0;
    this.stopHold = 0;
    this.dtFrame = undefined;
  }

  /** One frame. Inputs:
   *    vCmd     — tracker's signed speed command (m/s)
   *    deltaCmd — tracker's (already rate-limited) road-wheel angle (rad)
   *    vAct     — the plant's actual signed speed (m/s)
   *    done     — tracker finished → park
   *  Returns {gear: −1|0|+1, gearMode: 'P'|'R'|'N'|'D', tarTq, tarDec, steerReq, park}. */
  compute({ vCmd, deltaCmd, vAct, done = false, dt = 1 / 60 }) {
    this.dtFrame = dt;
    const steerReq = deltaCmd * this.isw * RAD2DEG;

    // --- gear FSM ---
    const stopped = Math.abs(vAct) < this.stopEps;
    if (done && stopped) {
      this.gear = 'P'; this.integ = 0;
    } else if (vCmd > 1e-9) {
      if (this.gear !== 'D') { if (stopped) { this.gear = 'D'; this.integ = 0; } }
    } else if (vCmd < -1e-9) {
      if (this.gear !== 'R') { if (stopped) { this.gear = 'R'; this.integ = 0; } }
    } else if (this.gear === 'P' && !done) {
      // leaving P needs a direction; stay in P while vCmd == 0
    }
    const gearNum = this.gear === 'D' ? 1 : this.gear === 'R' ? -1 : 0;

    // --- longitudinal control: brake-hold + decel feedforward + PI ---
    let tarTq = 0, tarDec = 0;
    if (this.gear === 'D' || this.gear === 'R') {
      const dir = gearNum;
      // command in this gear's direction only (a wrong-direction vCmd means we
      // are waiting on a shift → treat as a stop request)
      const vRef = dir * vCmd > 0 ? vCmd : 0;
      // planned-deceleration FEEDFORWARD: the trapezoid's own decel slope, in
      // m/s² — exactly TarDec's unit. Computed on |vRef| so it works in R too.
      const dtF = this.dtFrame ?? 1 / 60;
      const ff = Math.max(0, ((this.vRefPrev ?? Math.abs(vRef)) - Math.abs(vRef)) / dtF);
      this.vRefPrev = Math.abs(vRef);
      const e = dir * (vRef - vAct);           // >0: need speed, <0: too fast
      if (Math.abs(vRef) < 1e-6) {
        // STOP REQUEST → brake to a true stop, then HOLD (a real APS holds the
        // brake at standstill — never chases mm/s drift with torque). The
        // learned EV creep can plateau against any fixed pedal (−0.35 m/s²
        // leaves a steady −0.02 m/s), so ESCALATE while slow-but-not-stopped:
        // press harder (−0.3 m/s² per second held) until the car truly stops.
        this.integ = 0;
        if (!stopped && Math.abs(vAct) < 0.1) this.stopHold = (this.stopHold ?? 0) + dtF;
        else if (stopped) this.stopHold = 0;
        tarDec = stopped ? -this.holdDec
          : Math.max(-0.8, Math.min(-this.rampFloor, this.kpDec * e) - this.escRate * (this.stopHold ?? 0));
      } else if (e > 0 && ff < 0.05) {
        this.stopHold = 0;
        const p = this.kpTq * e;
        // conditional anti-windup: only integrate while not saturated
        const unsat = p + this.kiTq * this.integ < 763;
        if (unsat) this.integ += e * dtF;
        tarTq = Math.min(763, Math.max(0, p + this.kiTq * this.integ));
      } else {
        this.integ = Math.max(0, this.integ * 0.9);       // bleed the integrator
        // brake = planned-decel feedforward + proportional residual
        tarDec = Math.max(-0.8, Math.min(0, -ff + Math.min(0, this.kpDec * e)));
      }
    } else if (this.gear === 'N') {
      this.vRefPrev = 0;
      tarDec = stopped ? -this.holdDec : -0.4; // N: no torque allowed; brake/hold
    } else {
      this.vRefPrev = 0;                        // P
    }

    this._lastTq = tarTq; this._lastDec = tarDec;   // debug taps
    return { gear: gearNum, gearMode: this.gear, tarTq, tarDec, steerReq,
             park: this.gear === 'P' };
  }
}

export default CommandInterface;
