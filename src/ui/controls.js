// berth — HUD wiring.
//
// Internal DOM bindings target the new `hud-*` IDs that index.html introduces
// in v0.3. The exported API is the same shape main.js has always consumed —
// no main.js change needed.
//
// `STORAGE_KEY` is in `main.js` (see its current suffix there). Bump
// the suffix whenever this file's persisted-field shape changes. Schema
// history worth knowing: v6 dropped the 8 per-weight optimizer sliders and the
// 3 vehicle-param sliders (wheelbase / maxSteerDeg / swRateCapDegS); a later
// round removed the composite Smoothness↔Speed slider entirely (folded into
// the Parking-difficulty dial, see main.js DIFFICULTY_PRESETS); v12 ships the
// optimizer ON by default. `applySettings` is tolerant of missing keys, so a
// stale older-version payload degrades to defaults rather than crashing.

import { VEHICLE } from '../config.js';

export function makeControls() {
  const els = {
    // tabs (handled via class queries below)

    // action row
    btnRun:        document.getElementById('hud-btn-run'),
    btnHold:       document.getElementById('hud-btn-hold'),
    btnClear:      document.getElementById('hud-btn-clear'),
    btnResolve:    document.getElementById('hud-btn-resolve'),
    btnDefaults:   document.getElementById('hud-btn-defaults'),

    // layout pane
    scenario:      document.getElementById('hud-bay-type'),
    direction:     document.getElementById('hud-approach'),

    startX:        document.getElementById('hud-origin-x'),
    startZ:        document.getElementById('hud-origin-z'),
    startTheta:    document.getElementById('hud-origin-t'),
    startDefault:  document.getElementById('hud-origin-default'),
    btnStartReset: document.getElementById('hud-origin-revert'),

    obs1X:         document.getElementById('hud-occ-a-x'),
    obs1Z:         document.getElementById('hud-occ-a-z'),
    obs1Theta:     document.getElementById('hud-occ-a-t'),
    obs2X:         document.getElementById('hud-occ-b-x'),
    obs2Z:         document.getElementById('hud-occ-b-z'),
    obs2Theta:     document.getElementById('hud-occ-b-t'),
    obsDefault:    document.getElementById('hud-occ-default'),
    btnObsReset:   document.getElementById('hud-occ-revert'),

    slotX:         document.getElementById('hud-target-x'),
    slotZ:         document.getElementById('hud-target-z'),
    slotTheta:     document.getElementById('hud-target-t'),
    slotDefault:   document.getElementById('hud-target-default'),
    btnSlotReset:  document.getElementById('hud-target-revert'),

    barrierEnabled: document.getElementById('hud-bollard-active'),
    barrierX:       document.getElementById('hud-bollard-x'),
    barrierZ:       document.getElementById('hud-bollard-z'),
    barrierTheta:   document.getElementById('hud-bollard-t'),
    barrierLen:     document.getElementById('hud-bollard-len'),
    barrierLenVal:  document.getElementById('hud-bollard-len-val'),
    barrierDefault: document.getElementById('hud-bollard-default'),
    btnBarrierReset: document.getElementById('hud-bollard-revert'),

    // planner pane — the single "Parking difficulty" dial drives the whole
    // constraint preset (DIFFICULTY_PRESETS in main.js); the former
    // Smoothness↔Speed slider, Search-quality and Search-time-budget controls
    // are folded into it. Vehicle specs stay LOCKED in config.js.
    maneuver:       document.getElementById('hud-cusps'),
    optimizer:      document.getElementById('hud-refine'),
    nssPlant:       document.getElementById('hud-nss-plant'),

    // trace pane
    showPlanned:  document.getElementById('hud-show-plan'),
    showDriven:   document.getElementById('hud-show-drive'),
    themeLight:   document.getElementById('hud-theme-light'),
    simSpeed:     document.getElementById('hud-playback'),
    metricControl:  document.getElementById('hud-m-control'),
    metricCusps:    document.getElementById('hud-m-cusps'),
    metricTimePred: document.getElementById('hud-m-pred'),
    metricTimeAct:  document.getElementById('hud-m-elapsed'),

    // footer
    stateText:        document.getElementById('hud-state'),
    speedText:        document.getElementById('hud-v'),
    steerWheelText:   document.getElementById('hud-sw'),
    minClearText:     document.getElementById('hud-clear'),
  };

  const handlers = {
    onStart: () => {},
    onPause: () => {},
    onReset: () => {},
    onScenario: () => {},
    onDirection: () => {},
    onPlannedToggle: () => {},
    onDrivenToggle: () => {},
    onStartPose: () => {},
    onStartPoseReset: () => {},
    onObstacles: () => {},
    onObstaclesReset: () => {},
    onSlot: () => {},
    onSlotReset: () => {},
    onBarrier: () => {},
    onBarrierReset: () => {},
    onReplan: () => {},
    onHybridQuality: () => {},
    onOptimizer: () => {},
    onNssPlant: () => {},
    onManeuver: () => {},
    onTimeBudget: () => {},
    onRestoreDefaults: () => {},
  };

  // ---- Tabs (layout / planner / trace) ----
  const tabs = document.querySelectorAll('.hud-tab');
  const panes = document.querySelectorAll('.hud-pane');
  tabs.forEach((tab) => {
    tab.addEventListener('click', () => {
      const target = tab.getAttribute('data-pane');
      tabs.forEach((t) => t.classList.toggle('is-active', t === tab));
      panes.forEach((p) =>
        p.classList.toggle('is-active', p.getAttribute('data-pane') === target),
      );
    });
  });

  // ---- Action buttons ----
  els.btnRun.addEventListener('click', () => handlers.onStart());
  els.btnHold.addEventListener('click', () => handlers.onPause());
  els.btnClear.addEventListener('click', () => handlers.onReset());
  els.btnResolve.addEventListener('click', () => handlers.onReplan());
  els.btnDefaults.addEventListener('click', () => handlers.onRestoreDefaults());

  // ---- Scenario / direction ----
  els.scenario.addEventListener('change', () => {
    syncDirectionAvailability();
    handlers.onScenario(els.scenario.value);
  });
  els.direction.addEventListener('change', () => handlers.onDirection(els.direction.value));

  // Direction is only meaningful for perpendicular and angled — disable it
  // for parallel (final heading is always parallel to the road).
  function syncDirectionAvailability() {
    const isParallel = els.scenario.value === 'parallel';
    els.direction.disabled = isParallel;
    els.direction.style.opacity = isParallel ? '0.4' : '1';
  }
  syncDirectionAvailability();

  // (Vehicle-param sliders removed — wheelbase, max steering, SW rate cap
  // are LOCKED to Sterra ES specs in config.js, never user-tunable.)

  // ---- View toggles ----
  els.showPlanned.addEventListener('change', () => handlers.onPlannedToggle(els.showPlanned.checked));
  els.showDriven.addEventListener('change', () => handlers.onDrivenToggle(els.showDriven.checked));

  // ---- Theme toggle (dark / light) ----
  // Lives outside the main settings schema: it persists to its own
  // localStorage key and reloads, so both the HUD (CSS) and the 3D scene
  // (tokens.js, read at module load) come up in the chosen palette without
  // any live re-theming or main.js cooperation. The boot script in
  // index.html applies `data-theme` before first paint.
  if (els.themeLight) {
    const currentTheme =
      document.documentElement.dataset.theme === 'light' ? 'light' : 'dark';
    els.themeLight.checked = currentTheme === 'light';
    els.themeLight.addEventListener('change', () => {
      const next = els.themeLight.checked ? 'light' : 'dark';
      try {
        localStorage.setItem('berth-theme', next);
      } catch (_e) {
        // best-effort; if storage is unavailable the reload still applies
        // the inline default.
      }
      location.reload();
    });
  }

  // ---- Start pose override ----
  function emitStartPose() {
    const x = parseFloat(els.startX.value);
    const z = parseFloat(els.startZ.value);
    const tDeg = parseFloat(els.startTheta.value);
    if (!Number.isFinite(x) || !Number.isFinite(z) || !Number.isFinite(tDeg)) return;
    els.startDefault.textContent = '(custom)';
    handlers.onStartPose({ x, z, theta: (tDeg * Math.PI) / 180 });
  }
  els.startX.addEventListener('change', emitStartPose);
  els.startZ.addEventListener('change', emitStartPose);
  els.startTheta.addEventListener('change', emitStartPose);
  els.btnStartReset.addEventListener('click', () => handlers.onStartPoseReset());

  // ---- Parked-car overrides ----
  function emitObstacles() {
    const o1 = {
      cx: parseFloat(els.obs1X.value),
      cz: parseFloat(els.obs1Z.value),
      theta: (parseFloat(els.obs1Theta.value) * Math.PI) / 180,
    };
    const o2 = {
      cx: parseFloat(els.obs2X.value),
      cz: parseFloat(els.obs2Z.value),
      theta: (parseFloat(els.obs2Theta.value) * Math.PI) / 180,
    };
    if (
      !Number.isFinite(o1.cx) || !Number.isFinite(o1.cz) || !Number.isFinite(o1.theta) ||
      !Number.isFinite(o2.cx) || !Number.isFinite(o2.cz) || !Number.isFinite(o2.theta)
    ) return;
    els.obsDefault.textContent = '(custom)';
    handlers.onObstacles([o1, o2]);
  }
  for (const id of ['obs1X', 'obs1Z', 'obs1Theta', 'obs2X', 'obs2Z', 'obs2Theta']) {
    els[id].addEventListener('change', emitObstacles);
  }
  els.btnObsReset.addEventListener('click', () => handlers.onObstaclesReset());

  // ---- Detected-target / slot override ----
  function emitSlot() {
    const cx = parseFloat(els.slotX.value);
    const cz = parseFloat(els.slotZ.value);
    const tDeg = parseFloat(els.slotTheta.value);
    if (!Number.isFinite(cx) || !Number.isFinite(cz) || !Number.isFinite(tDeg)) return;
    els.slotDefault.textContent = '(custom)';
    handlers.onSlot({ cx, cz, theta: (tDeg * Math.PI) / 180 });
  }
  els.slotX.addEventListener('change', emitSlot);
  els.slotZ.addEventListener('change', emitSlot);
  els.slotTheta.addEventListener('change', emitSlot);
  els.btnSlotReset.addEventListener('click', () => handlers.onSlotReset());

  // ---- Bollard line / barrier override ----
  function emitBarrier() {
    const cx = parseFloat(els.barrierX.value);
    const cz = parseFloat(els.barrierZ.value);
    const tDeg = parseFloat(els.barrierTheta.value);
    const len = parseFloat(els.barrierLen.value);
    const enabled = els.barrierEnabled.checked;
    if (
      !Number.isFinite(cx) || !Number.isFinite(cz) ||
      !Number.isFinite(tDeg) || !Number.isFinite(len)
    ) return;
    els.barrierDefault.textContent = '(custom)';
    handlers.onBarrier({
      enabled,
      cx,
      cz,
      theta: (tDeg * Math.PI) / 180,
      halfLen: len / 2,
    });
  }
  els.barrierEnabled.addEventListener('change', emitBarrier);
  els.barrierX.addEventListener('change', emitBarrier);
  els.barrierZ.addEventListener('change', emitBarrier);
  els.barrierTheta.addEventListener('change', emitBarrier);
  els.barrierLen.addEventListener('input', () => {
    els.barrierLenVal.textContent = `${parseFloat(els.barrierLen.value).toFixed(1)} m`;
  });
  els.barrierLen.addEventListener('change', emitBarrier);
  els.btnBarrierReset.addEventListener('click', () => handlers.onBarrierReset());

  // ---- Planner tuning ----
  // ---- "Parking difficulty" dial ----
  // The dial value {0,2,4,8} is both the cusp cap and the key into
  // DIFFICULTY_PRESETS (main.js), which carries clearance / soft target /
  // driven floor / search budget for the tier. The Smoothness↔Speed slider,
  // Search-quality and Search-time-budget selects are gone — folded into it.
  els.maneuver.addEventListener('change', () => {
    const v = parseInt(els.maneuver.value, 10);
    handlers.onManeuver(v);
  });
  els.optimizer.addEventListener('change', () =>
    handlers.onOptimizer(els.optimizer.checked),
  );
  els.nssPlant.addEventListener('change', () =>
    handlers.onNssPlant(els.nssPlant.checked),
  );

  // Status / toast strings pass through from main.js unchanged — the
  // original "Idle" / "Driving" / "Parked ✓" / "Planning…" / etc. are the
  // professional labels the user wants restored.

  return {
    on(event, fn) {
      const key = `on${event[0].toUpperCase()}${event.slice(1)}`;
      if (key in handlers) handlers[key] = fn;
      else throw new Error(`Unknown control event: ${event}`);
    },

    setStatus(text) {
      els.stateText.textContent = text;
    },
    setSpeed(v) {
      els.speedText.textContent = `${(v * 3.6).toFixed(1)} km/h`;
    },
    setSteerWheel(deltaSwDeg) {
      els.steerWheelText.textContent = `${deltaSwDeg.toFixed(0)}°`;
    },
    // Live min-clearance readout (metres → cm), color-graded by the runtime
    // proximity-monitor bands. `state`: 'clear' | 'warn' | 'stop' (drives the
    // green/amber/red class). null clears it (idle/reset).
    setMinClearance(meters, state = 'clear') {
      const el = els.minClearText;
      if (!el) return;
      el.classList.remove('hud-clear--warn', 'hud-clear--stop');
      if (meters == null || !Number.isFinite(meters)) {
        el.textContent = '—';
        return;
      }
      el.textContent = `${(meters * 100).toFixed(0)} cm`;
      if (state === 'stop') el.classList.add('hud-clear--stop');
      else if (state === 'warn') el.classList.add('hud-clear--warn');
    },

    // Current path-tracking control mode. `state`: 'closed' (closed-loop MPC/FF+FB) |
    // 'open' (open-loop feed-forward — a normal choice on tight/stop cells) | 'degraded'
    // (open-loop after an E-stop fallback) | 'mrm' (minimal-risk hold). null clears it.
    setControlMode(label, state = 'open') {
      const el = els.metricControl;
      if (!el) return;
      el.classList.remove('hud-ctrl--closed', 'hud-ctrl--degraded', 'hud-ctrl--mrm');
      if (label == null) { el.textContent = '—'; return; }
      el.textContent = label;
      if (state === 'closed') el.classList.add('hud-ctrl--closed');
      else if (state === 'degraded') el.classList.add('hud-ctrl--degraded');
      else if (state === 'mrm') el.classList.add('hud-ctrl--mrm');
    },

    setMetricCusps(n) {
      els.metricCusps.textContent = n == null ? '—' : String(n);
    },
    setMetricTimePred(seconds) {
      els.metricTimePred.textContent =
        seconds == null ? '—' : `${seconds.toFixed(2)} s`;
    },
    setMetricTimeAct(seconds) {
      els.metricTimeAct.textContent =
        seconds == null ? '—' : `${seconds.toFixed(2)} s`;
    },

    getScenario()       { return els.scenario.value; },
    getDirection()      { return els.direction.value; },
    getShowPlanned()    { return els.showPlanned.checked; },
    getShowDriven()     { return els.showDriven.checked; },
    getSimSpeed()       { return parseFloat(els.simSpeed.value) || 1; },
    getMaxCusps() { return parseInt(els.maneuver.value, 10); },
    getOptimizerEnabled() { return els.optimizer.checked; },
    getNssPlantEnabled() { return els.nssPlant.checked; },

    syncStartPose(pose, isDefault) {
      els.startX.value = pose.x.toFixed(2);
      els.startZ.value = pose.z.toFixed(2);
      els.startTheta.value = ((pose.theta * 180) / Math.PI).toFixed(0);
      els.startDefault.textContent = isDefault ? '(scenario default)' : '(custom)';
    },
    syncObstacles(obstacles, isDefault) {
      const targets = [
        [els.obs1X, els.obs1Z, els.obs1Theta],
        [els.obs2X, els.obs2Z, els.obs2Theta],
      ];
      for (let i = 0; i < Math.min(2, obstacles.length); i++) {
        const o = obstacles[i];
        targets[i][0].value = o.cx.toFixed(2);
        targets[i][1].value = o.cz.toFixed(2);
        targets[i][2].value = ((o.theta * 180) / Math.PI).toFixed(0);
      }
      els.obsDefault.textContent = isDefault ? '(scenario default)' : '(custom)';
    },
    syncSlot(slot, isDefault) {
      els.slotX.value = slot.cx.toFixed(2);
      els.slotZ.value = slot.cz.toFixed(2);
      els.slotTheta.value = ((slot.theta * 180) / Math.PI).toFixed(0);
      els.slotDefault.textContent = isDefault ? '(scenario default)' : '(custom)';
    },
    syncBarrier(barrier, isDefault) {
      if (!barrier) return;
      els.barrierEnabled.checked = !!barrier.enabled;
      els.barrierX.value = barrier.cx.toFixed(2);
      els.barrierZ.value = barrier.cz.toFixed(2);
      els.barrierTheta.value = ((barrier.theta * 180) / Math.PI).toFixed(0);
      const len = barrier.halfLen * 2;
      els.barrierLen.value = len.toFixed(1);
      els.barrierLenVal.textContent = `${len.toFixed(1)} m`;
      els.barrierDefault.textContent = isDefault ? '(scenario default)' : '(custom)';
    },

    getCurrentUiState() {
      return {
        scenario: els.scenario.value,
        direction: els.direction.value,
        maneuver: parseInt(els.maneuver.value, 10),
        optimizer: els.optimizer.checked,
        nssPlant: els.nssPlant.checked,
        showPlanned: els.showPlanned.checked,
        showDriven: els.showDriven.checked,
        simSpeed: parseFloat(els.simSpeed.value) || 1,
      };
    },

    applySettings(s) {
      if (!s) return;
      if (s.scenario && els.scenario.querySelector(`option[value="${s.scenario}"]`)) {
        els.scenario.value = s.scenario;
      }
      if (s.direction && els.direction.querySelector(`option[value="${s.direction}"]`)) {
        els.direction.value = s.direction;
      }
      if (Number.isFinite(s.maneuver) && els.maneuver.querySelector(`option[value="${s.maneuver}"]`)) {
        els.maneuver.value = s.maneuver;
      }
      if (typeof s.optimizer === 'boolean') els.optimizer.checked = s.optimizer;
      if (typeof s.nssPlant === 'boolean') els.nssPlant.checked = s.nssPlant;
      if (typeof s.showPlanned === 'boolean') els.showPlanned.checked = s.showPlanned;
      if (typeof s.showDriven === 'boolean') els.showDriven.checked = s.showDriven;
      if (Number.isFinite(s.simSpeed) && els.simSpeed.querySelector(`option[value="${s.simSpeed}"]`)) {
        els.simSpeed.value = s.simSpeed;
      }

      syncDirectionAvailability();
    },

    restoreDefaults() {
      for (const key of ['scenario', 'direction', 'simSpeed', 'maneuver']) {
        const el = els[key];
        if (!el) continue;
        const def = el.querySelector('option[selected]') || el.options[0];
        if (def) el.value = def.value;
      }

      for (const key of ['optimizer', 'nssPlant', 'showPlanned', 'showDriven']) {
        const el = els[key];
        if (el) el.checked = el.defaultChecked;
      }
    },
  };
}
