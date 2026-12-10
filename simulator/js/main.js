import { getIndex, loadDrive } from "./loader.js";
import { simulateScenario } from "./filters.js";
import { createClock, stateAt, fitViewport } from "./playback.js";
import { renderMap, formatDistance } from "./map.js";
import { renderErrorChart, renderSensorsChart, chartTimeAtX } from "./charts.js";

const TAG_TOOLTIPS = {
  straight: "Linear highway segment (heading_span < 10 deg).",
  gentle_curve: "Smooth highway curve (10 deg <= heading_span < 30 deg).",
  curvy: "Significant curvature (heading_span >= 30 deg); tests 2D heading tracking vs 1D lift.",
  flat: "Low longitudinal slope (max_abs_grade < 3.0%).",
  graded: "Sloped road (max_abs_grade >= 3.0%): static gravity alignment leaks pitch into a_long.",
  s_curve: "Reversing S-bend where total heading span is large despite low net heading change.",
  variable_speed: "Strong acceleration/braking inside the tunnel (delta_v >= 15 m/s).",
  "short_<500m": "297 m urban approach — below the 500 m case-study lower bound.",
  "stress_>5km": "300 s stress scenario (8.3–8.9 km) — exceeds the 5 km case-study upper bound.",
  custom: "Custom CLI-exported scenario.",
};

const WARN_TAGS = new Set(["graded", "short_<500m", "stress_>5km"]);

const KF1D_TUNING_KEYS = ["q_accel", "q_bias", "r_pos_std_m", "r_vel_std_mps"];
const EKF2D_TUNING_KEYS = [
  "q_accel",
  "q_gyro",
  "q_ba",
  "q_bg",
  "r_pos_std_m",
  "r_vel_std_mps",
  "r_yaw_std_deg",
];

const dom = {
  routeSelect: document.getElementById("routeSelect"),
  scenarioSelect: document.getElementById("scenarioSelect"),
  modeButtons: Array.from(document.querySelectorAll(".mode-btn")),
  aboutBtn: document.getElementById("aboutBtn"),
  aboutModal: document.getElementById("aboutModal"),
  closeAboutBtn: document.getElementById("closeAboutBtn"),
  errorBanner: document.getElementById("errorBanner"),
  loadingOverlay: document.getElementById("loadingOverlay"),
  mapCanvas: document.getElementById("mapCanvas"),
  errorChart: document.getElementById("errorChart"),
  sensorsChart: document.getElementById("sensorsChart"),
  gpsBadge: document.getElementById("gpsBadge"),
  gpsBadgeText: document.getElementById("gpsBadgeText"),
  splitBadge: document.getElementById("splitBadge"),
  tagChips: document.getElementById("tagChips"),
  propLength: document.getElementById("propLength"),
  propSpeed: document.getElementById("propSpeed"),
  propHeading: document.getElementById("propHeading"),
  propGrade: document.getElementById("propGrade"),
  liveComputeBadge: document.getElementById("liveComputeBadge"),
  livePhaseLabel: document.getElementById("livePhaseLabel"),
  hudGt: document.getElementById("hudGt"),
  hudKfRow: document.getElementById("hudKfRow"),
  hudKf: document.getElementById("hudKf"),
  hudEkfRow: document.getElementById("hudEkfRow"),
  hudEkf: document.getElementById("hudEkf"),
  calloutBox: document.getElementById("calloutBox"),
  calloutRule: document.getElementById("calloutRule"),
  calloutBody: document.getElementById("calloutBody"),
  metricsTable: document.getElementById("metricsTable"),
  metricsBody: document.getElementById("metricsBody"),
  resetBtn: document.getElementById("resetBtn"),
  playPauseBtn: document.getElementById("playPauseBtn"),
  speedButtons: Array.from(document.querySelectorAll(".speed-btn")),
  timeSlider: document.getElementById("timeSlider"),
  timeReadout: document.getElementById("timeReadout"),
  kf1dStatusPill: document.getElementById("kf1dStatusPill"),
  ekf2dStatusPill: document.getElementById("ekf2dStatusPill"),
  resetKf1dParamsBtn: document.getElementById("resetKf1dParamsBtn"),
  resetEkf2dParamsBtn: document.getElementById("resetEkf2dParamsBtn"),
  paramInputs: Array.from(document.querySelectorAll(".param-input")),
};

const app = {
  index: null,
  defaults: null,
  routeById: new Map(),
  scenarioById: new Map(),
  currentEntry: null,
  currentDrive: null,
  params: { kf1d: {}, ekf2d: {} },
  hasPendingParamEdits: false,
  lastComputeMs: null,
  bundle: null,
  viewport: null,
  viewportPoints: null,
  clock: null,
  mode: "both",
  speed: 1,
  lastFrameMs: null,
  loadToken: 0,
};

function clonePlain(obj) {
  return JSON.parse(JSON.stringify(obj || {}));
}

function showError(msg) {
  dom.errorBanner.textContent = msg;
  dom.errorBanner.hidden = false;
}

function clearError() {
  dom.errorBanner.hidden = true;
  dom.errorBanner.textContent = "";
}

function getInputEl(filterName, key) {
  return document.getElementById(`${filterName}_${key}`);
}

function approxEqual(a, b) {
  return Math.abs(a - b) <= 1e-12 * Math.max(1, Math.abs(b));
}

function updateTuningStatusPills() {
  if (!app.defaults) return;
  const kfDef = app.defaults.kf_1d;
  const ekfDef = app.defaults.ekf_2d;

  const kfModified = KF1D_TUNING_KEYS.some((k) => !approxEqual(app.params.kf1d[k], Number(kfDef[k])));
  dom.kf1dStatusPill.textContent = kfModified ? "Modified" : "Default";
  dom.kf1dStatusPill.classList.toggle("is-modified", kfModified);

  const ekfModified = EKF2D_TUNING_KEYS.some((k) => !approxEqual(app.params.ekf2d[k], Number(ekfDef[k])));
  dom.ekf2dStatusPill.textContent = ekfModified ? "Modified" : "Default";
  dom.ekf2dStatusPill.classList.toggle("is-modified", ekfModified);
}

function syncInputsFromParams(filterFilter = null) {
  if (!filterFilter || filterFilter === "kf1d") {
    for (const k of KF1D_TUNING_KEYS) {
      const el = getInputEl("kf1d", k);
      if (!el) continue;
      el.value = String(app.params.kf1d[k]);
      el.classList.remove("is-invalid");
      el.removeAttribute("aria-invalid");
    }
  }
  if (!filterFilter || filterFilter === "ekf2d") {
    for (const k of EKF2D_TUNING_KEYS) {
      const el = getInputEl("ekf2d", k);
      if (!el) continue;
      el.value = String(app.params.ekf2d[k]);
      el.classList.remove("is-invalid");
      el.removeAttribute("aria-invalid");
    }
  }
  updateTuningStatusPills();
}

function readAndValidateParamInputs() {
  const nextKf = { ...app.params.kf1d };
  const nextEkf = { ...app.params.ekf2d };
  let firstError = null;

  for (const input of dom.paramInputs) {
    const filterName = input.dataset.filter;
    const key = input.dataset.key;
    const raw = input.value.trim();
    const val = raw === "" ? NaN : Number(raw);
    const valid = Number.isFinite(val) && val > 0;
    input.classList.toggle("is-invalid", !valid);
    if (!valid) {
      input.setAttribute("aria-invalid", "true");
      if (!firstError) {
        firstError = `Invalid ${filterName === "kf1d" ? "1D KF" : "2D EKF"} parameter "${key}": must be a positive finite number (> 0).`;
      }
    } else {
      input.removeAttribute("aria-invalid");
      if (filterName === "kf1d") nextKf[key] = val;
      else if (filterName === "ekf2d") nextEkf[key] = val;
    }
  }

  return { valid: firstError === null, error: firstError, nextKf, nextEkf };
}

function updateComputeBadge(computeMs) {
  if (Number.isFinite(computeMs)) {
    dom.liveComputeBadge.textContent = `Live JS · ${computeMs.toFixed(1)} ms`;
  } else {
    dom.liveComputeBadge.textContent = "Live JS · — ms";
  }
}

function collectViewportPoints(bundle) {
  const pts = [];
  const pushArr = (eArr, nArr, stride = 1) => {
    for (let i = 0; i < eArr.length; i += stride) {
      pts.push([eArr[i], nArr[i]]);
    }
    if (eArr.length > 0) {
      pts.push([eArr[eArr.length - 1], nArr[nArr.length - 1]]);
    }
  };
  const stride = Math.max(1, Math.floor(bundle.time.n_samples / 600));
  pushArr(bundle.route.e_m, bundle.route.n_m, 1);
  pushArr(bundle.gt.e_m, bundle.gt.n_m, stride);
  pushArr(bundle.estimators.kf1d.e_m, bundle.estimators.kf1d.n_m, stride);
  pushArr(bundle.estimators.ekf2d.e_m, bundle.estimators.ekf2d.n_m, stride);
  if (bundle.callout && Number.isFinite(bundle.callout.e_m)) {
    pts.push([bundle.callout.e_m, bundle.callout.n_m]);
  }
  return pts;
}

function recomputeViewport() {
  if (!app.viewportPoints) return;
  const w = dom.mapCanvas.clientWidth || 640;
  const h = dom.mapCanvas.clientHeight || 480;
  app.viewport = fitViewport({ points: app.viewportPoints, width: w, height: h, padFraction: 0.12 });
}

function formatNum(v, digits = 1, unit = "") {
  if (v === null || v === undefined || !Number.isFinite(v)) return "—";
  return `${v.toFixed(digits)}${unit}`;
}

function formatSignedSec(v) {
  if (v === null || v === undefined || !Number.isFinite(v)) return "Not reached";
  const sign = v >= 0 ? "+" : "";
  const qualifier = Math.abs(v) < 0.05 ? "on time" : v < 0 ? "early" : "late";
  return `${sign}${v.toFixed(2)} s (${qualifier})`;
}

function renderScenarioMeta(bundle) {
  const sc = bundle.scenario;
  const props = sc.properties || {};
  dom.splitBadge.textContent = sc.split || "—";

  dom.tagChips.innerHTML = "";
  for (const tag of sc.tags || []) {
    const chip = document.createElement("span");
    chip.className = `tag-chip${WARN_TAGS.has(tag) ? " is-warn" : ""}`;
    chip.textContent = tag;
    chip.tabIndex = 0;
    const tip = TAG_TOOLTIPS[tag] || `Tag: ${tag}`;
    chip.title = tip;
    chip.setAttribute("data-tooltip", tip);
    dom.tagChips.appendChild(chip);
  }

  dom.propLength.textContent = formatDistance(props.length_m);
  dom.propSpeed.textContent = formatNum(props.mean_speed_mps, 1, " m/s");
  dom.propHeading.textContent = formatNum(props.heading_span_deg, 1, "°");
  dom.propGrade.textContent = formatNum(props.max_abs_grade_pct, 2, "%");
}

function renderMetricsTable(bundle) {
  const kf = bundle.metrics?.kf1d || {};
  const ekf = bundle.metrics?.ekf2d || {};
  const co = bundle.callout || {};
  const showKf = app.mode === "both" || app.mode === "kf1d";
  const showEkf = app.mode === "both" || app.mode === "ekf2d";

  dom.metricsTable.querySelectorAll(".col-kf").forEach((el) => el.classList.toggle("is-hidden-col", !showKf));
  dom.metricsTable.querySelectorAll(".col-ekf").forEach((el) => el.classList.toggle("is-hidden-col", !showEkf));

  const rows = [
    { label: "2D Pos RMSE (m)", v1: kf.pos_2d_rmse_m, v2: ekf.pos_2d_rmse_m, digits: 2, better: "low" },
    { label: "Along-Track RMSE (m)", v1: kf.along_track_rmse_m, v2: ekf.along_track_rmse_m, digits: 2, better: "low" },
    { label: "Cross-Track RMSE (m)*", v1: kf.cross_track_rmse_m, v2: ekf.cross_track_rmse_m, digits: 2, better: "none" },
    { label: "Max 2D Error (m)", v1: kf.max_pos_2d_err_m, v2: ekf.max_pos_2d_err_m, digits: 2, better: "low" },
    { label: "Velocity RMSE (m/s)", v1: kf.velocity_rmse_mps, v2: ekf.velocity_rmse_mps, digits: 2, better: "low" },
    { label: "Heading RMSE (°)", v1: null, v2: ekf.heading_rmse_deg, digits: 2, better: "none" },
    { label: "3σ Coverage (%)", v1: kf.pos_1d_3sigma_cov_pct, v2: ekf.pos_2d_3sigma_cov_pct, digits: 1, better: "high" },
    { label: "5 s Recovery Err (m)", v1: kf.rec_5s_pos_2d_err_m, v2: ekf.rec_5s_pos_2d_err_m, digits: 2, better: "low" },
    { label: "15 s Recovery Err (m)", v1: kf.rec_15s_pos_2d_err_m, v2: ekf.rec_15s_pos_2d_err_m, digits: 2, better: "low" },
    {
      label: "Callout Timing Err (s)",
      v1: co.kf1d ? co.kf1d.timing_err_sec : null,
      v2: co.ekf2d ? co.ekf2d.timing_err_sec : null,
      digits: 2,
      signed: true,
      absCompare: true,
      better: "low",
      nullText: "Not reached",
    },
  ];

  dom.metricsBody.innerHTML = "";
  for (const r of rows) {
    const tr = document.createElement("tr");
    const tdLabel = document.createElement("td");
    tdLabel.textContent = r.label;
    tr.appendChild(tdLabel);

    const fmt = (val) => {
      if (val === null || val === undefined || !Number.isFinite(val)) return r.nullText || "—";
      const s = val.toFixed(r.digits);
      return r.signed && val >= 0 ? `+${s}` : s;
    };

    let best = 0;
    if (showKf && showEkf && r.better !== "none" && Number.isFinite(r.v1) && Number.isFinite(r.v2)) {
      const a = r.absCompare ? Math.abs(r.v1) : r.v1;
      const b = r.absCompare ? Math.abs(r.v2) : r.v2;
      if (r.better === "low") {
        if (a < b - 1e-6) best = 1;
        else if (b < a - 1e-6) best = 2;
      } else if (r.better === "high") {
        if (a > b + 1e-6) best = 1;
        else if (b > a + 1e-6) best = 2;
      }
    }

    const td1 = document.createElement("td");
    td1.className = `col-kf mono${!showKf ? " is-hidden-col" : ""}${best === 1 ? " is-best" : ""}`;
    td1.textContent = fmt(r.v1);
    tr.appendChild(td1);

    const td2 = document.createElement("td");
    td2.className = `col-ekf mono${!showEkf ? " is-hidden-col" : ""}${best === 2 ? " is-best" : ""}`;
    td2.textContent = fmt(r.v2);
    tr.appendChild(td2);

    dom.metricsBody.appendChild(tr);
  }
}

function configureScrubber(bundle) {
  const tStart = bundle.time.t_start_rel;
  const tEnd = tStart + (bundle.time.n_samples - 1) / bundle.time.rate_hz;
  const dur = bundle.scenario.duration_sec;

  dom.timeSlider.min = String(tStart);
  dom.timeSlider.max = String(tEnd);
  dom.timeSlider.step = String(1 / bundle.time.rate_hz);
  dom.timeSlider.value = String(tStart);

  const span = Math.max(1e-6, tEnd - tStart);
  const p0 = (((0 - tStart) / span) * 100).toFixed(2);
  const p1 = (((dur - tStart) / span) * 100).toFixed(2);
  dom.timeSlider.style.background = `linear-gradient(to right, #D4E3F4 0%, #D4E3F4 ${p0}%, #F0E442 ${p0}%, #F0E442 ${p1}%, #CFECE2 ${p1}%, #CFECE2 100%)`;
}

function updateLiveUI(bundle, state) {
  const tRel = state.t_rel;
  const dur = bundle.scenario.duration_sec;
  const tEnd = bundle.time.t_start_rel + (bundle.time.n_samples - 1) / bundle.time.rate_hz;

  // Badge & phase pill
  dom.gpsBadge.classList.remove("is-locked", "is-denied", "is-recovered");
  if (state.phase === "pre") {
    dom.gpsBadge.classList.add("is-locked");
    dom.gpsBadgeText.textContent = "GPS LOCKED";
    dom.livePhaseLabel.textContent = "PRE-ROLL";
  } else if (state.phase === "outage") {
    dom.gpsBadge.classList.add("is-denied");
    dom.gpsBadgeText.textContent = `GPS DENIED · ${tRel.toFixed(1)} / ${dur} s`;
    dom.livePhaseLabel.textContent = "IN TUNNEL";
  } else {
    dom.gpsBadge.classList.add("is-recovered");
    dom.gpsBadgeText.textContent = "GPS RECOVERED";
    dom.livePhaseLabel.textContent = "RECOVERY";
  }

  // Live HUD
  const showKf = app.mode === "both" || app.mode === "kf1d";
  const showEkf = app.mode === "both" || app.mode === "ekf2d";
  dom.hudKfRow.hidden = !showKf;
  dom.hudEkfRow.hidden = !showEkf;

  dom.hudGt.textContent = `${tRel >= 0 ? "+" : ""}${tRel.toFixed(2)} s · ${state.gt.v_mps.toFixed(1)} m/s`;
  dom.hudKf.textContent = `${formatDistance(state.kf1d.err_m)} / ${formatDistance(state.kf1d.r3sigma)}`;
  dom.hudEkf.textContent = `${formatDistance(state.ekf2d.err_m)} / ${formatDistance(state.ekf2d.r3sigma)}`;

  // Exit Callout box
  const co = bundle.callout || {};
  const tunLen = bundle.scenario.properties?.length_m ?? (bundle.route.s_exit_m - bundle.route.s_entry_m);
  const dBefore = co.distance_before_exit_m ?? 200;
  dom.calloutRule.textContent = tunLen < 800 ? `${dBefore.toFixed(0)} m (75%)` : `${dBefore.toFixed(0)} m before exit`;

  const gtPassed = Number.isFinite(co.t_gt_rel) && tRel >= co.t_gt_rel;
  dom.calloutBox.classList.toggle("is-triggered", gtPassed);

  const lines = [`GT trigger: ${Number.isFinite(co.t_gt_rel) ? `${co.t_gt_rel.toFixed(2)} s` : "—"}${gtPassed ? " [PASSED]" : ""}`];
  if (showKf) {
    const k = co.kf1d;
    const status = k ? `${k.t_est_rel.toFixed(2)} s · ${formatSignedSec(k.timing_err_sec)}` : "Not reached";
    lines.push(`1D KF: ${status}`);
  }
  if (showEkf) {
    const e = co.ekf2d;
    const status = e ? `${e.t_est_rel.toFixed(2)} s · ${formatSignedSec(e.timing_err_sec)}` : "Not reached";
    lines.push(`EKF 2D: ${status}`);
  }
  dom.calloutBody.innerHTML = lines.map((l) => `<div>${l}</div>`).join("");

  // Timeline readout & slider
  dom.timeSlider.value = String(tRel);
  const tSign = tRel >= 0 ? "+" : "";
  dom.timeReadout.textContent = `t = ${tSign}${tRel.toFixed(1)} s / +${tEnd.toFixed(1)} s`;
  dom.playPauseBtn.textContent = app.clock.isPlaying() ? "⏸" : "▶";
}

function renderFrame() {
  if (!app.bundle || !app.clock || !app.viewport) return;
  const tRel = app.clock.now();
  const state = stateAt(app.bundle, tRel);
  renderMap(dom.mapCanvas, app.bundle, state, app.viewport, { mode: app.mode });
  renderErrorChart(dom.errorChart, app.bundle, tRel, { mode: app.mode });
  renderSensorsChart(dom.sensorsChart, app.bundle, tRel);
  updateLiveUI(app.bundle, state);
}

function applyParamsAndRerun({ preserveTime = true } = {}) {
  const check = readAndValidateParamInputs();
  if (!check.valid) {
    showError(check.error);
    return false;
  }

  clearError();
  app.params.kf1d = check.nextKf;
  app.params.ekf2d = check.nextEkf;
  app.hasPendingParamEdits = false;
  updateTuningStatusPills();

  if (!app.currentDrive || !app.currentEntry) {
    return true;
  }

  const prevT = app.clock ? app.clock.now() : null;
  const { bundle, computeMs } = simulateScenario(
    app.currentDrive,
    app.currentEntry,
    app.params,
    app.defaults
  );
  app.bundle = bundle;
  app.lastComputeMs = computeMs;
  updateComputeBadge(computeMs);

  if (preserveTime && prevT !== null && app.clock) {
    app.clock.seek(prevT);
  }
  renderMetricsTable(bundle);
  renderFrame();
  return true;
}

function resetFilterParams(which) {
  if (!app.defaults) return;
  if (which === "kf1d") {
    app.params.kf1d = clonePlain(app.defaults.kf_1d);
    syncInputsFromParams("kf1d");
  } else if (which === "ekf2d") {
    app.params.ekf2d = clonePlain(app.defaults.ekf_2d);
    syncInputsFromParams("ekf2d");
  }
  applyParamsAndRerun({ preserveTime: true });
}

async function selectScenario(scenarioId) {
  const entry = app.scenarioById.get(scenarioId);
  if (!entry) return;

  const token = ++app.loadToken;
  if (app.clock) app.clock.pause();
  dom.loadingOverlay.hidden = false;
  clearError();

  try {
    const routeEntry = app.routeById.get(entry.route_id) || entry.route_id;
    const driveData = await loadDrive(routeEntry);
    if (token !== app.loadToken) return;

    app.currentEntry = entry;
    app.currentDrive = driveData;

    const check = readAndValidateParamInputs();
    if (check.valid) {
      app.params.kf1d = check.nextKf;
      app.params.ekf2d = check.nextEkf;
      app.hasPendingParamEdits = false;
    } else {
      showError(check.error);
    }
    updateTuningStatusPills();

    const { bundle, computeMs } = simulateScenario(driveData, entry, app.params, app.defaults);
    if (token !== app.loadToken) return;

    app.bundle = bundle;
    app.lastComputeMs = computeMs;
    app.viewportPoints = collectViewportPoints(bundle);
    recomputeViewport();

    const tStart = bundle.time.t_start_rel;
    const tEnd = tStart + (bundle.time.n_samples - 1) / bundle.time.rate_hz;
    app.clock = createClock({ tStart, tEnd, speed: app.speed });
    app.clock.onEnd(() => {
      dom.playPauseBtn.textContent = "▶";
    });

    configureScrubber(bundle);
    renderScenarioMeta(bundle);
    renderMetricsTable(bundle);
    updateComputeBadge(computeMs);
    renderFrame();
  } catch (err) {
    if (token !== app.loadToken) return;
    showError(err?.message || "Failed to load drive or simulate scenario.");
  } finally {
    if (token === app.loadToken) {
      dom.loadingOverlay.hidden = true;
    }
  }
}

function populateScenariosForRoute(routeId, preferredScenarioId = null) {
  const route = app.routeById.get(routeId) || app.index.routes[0];
  if (!route) return;

  dom.scenarioSelect.innerHTML = "";
  for (const id of route.scenario_ids) {
    const entry = app.scenarioById.get(id);
    if (!entry) continue;
    const opt = document.createElement("option");
    opt.value = entry.id;
    opt.textContent = entry.label;
    dom.scenarioSelect.appendChild(opt);
  }

  const chosen =
    preferredScenarioId && route.scenario_ids.includes(preferredScenarioId)
      ? preferredScenarioId
      : dom.scenarioSelect.options[0]?.value;
  if (chosen) {
    dom.scenarioSelect.value = chosen;
    selectScenario(chosen);
  }
}

function pickInitialSelection(index) {
  // Prefer a clean 60 s scenario on MTV-3 if available, else first route/scenario.
  const preferredId = "2021-03-16-US-MTV-3__t0156__d060";
  const pref = index.scenarios.find((s) => s.id === preferredId);
  if (pref) return { routeId: pref.route_id, scenarioId: pref.id };
  const firstRoute = index.routes[0];
  return { routeId: firstRoute.route_id, scenarioId: firstRoute.scenario_ids[0] };
}

function togglePlay() {
  if (!app.clock || !app.bundle) return;
  if (!app.clock.isPlaying() && app.hasPendingParamEdits) {
    const ok = applyParamsAndRerun({ preserveTime: true });
    if (!ok) return;
  }
  if (app.clock.isPlaying()) {
    app.clock.pause();
  } else {
    const tEnd = app.bundle.time.t_start_rel + (app.bundle.time.n_samples - 1) / app.bundle.time.rate_hz;
    if (app.clock.now() >= tEnd - 1e-4) {
      app.clock.seek(app.bundle.time.t_start_rel);
    }
    app.clock.play();
  }
  renderFrame();
}

function setMode(nextMode) {
  app.mode = nextMode;
  dom.modeButtons.forEach((btn) => {
    const active = btn.dataset.mode === nextMode;
    btn.classList.toggle("is-active", active);
    btn.setAttribute("aria-pressed", String(active));
  });
  if (app.bundle) {
    renderMetricsTable(app.bundle);
    renderFrame();
  }
}

function setSpeed(nextSpeed) {
  app.speed = nextSpeed;
  dom.speedButtons.forEach((btn) => {
    btn.classList.toggle("is-active", Number(btn.dataset.speed) === nextSpeed);
  });
  if (app.clock) app.clock.setSpeed(nextSpeed);
}

function openAbout() {
  dom.aboutModal.hidden = false;
  dom.closeAboutBtn.focus();
}

function closeAbout() {
  dom.aboutModal.hidden = true;
  dom.aboutBtn.focus();
}

function bindEvents() {
  dom.routeSelect.addEventListener("change", () => {
    populateScenariosForRoute(dom.routeSelect.value);
  });

  dom.scenarioSelect.addEventListener("change", () => {
    selectScenario(dom.scenarioSelect.value);
  });

  dom.modeButtons.forEach((btn) => {
    btn.addEventListener("click", () => setMode(btn.dataset.mode));
  });

  dom.speedButtons.forEach((btn) => {
    btn.addEventListener("click", () => setSpeed(Number(btn.dataset.speed)));
  });

  dom.playPauseBtn.addEventListener("click", togglePlay);

  dom.resetBtn.addEventListener("click", () => {
    if (!app.clock) return;
    app.clock.reset();
    renderFrame();
  });

  dom.timeSlider.addEventListener("input", () => {
    if (!app.clock) return;
    app.clock.pause();
    app.clock.seek(Number(dom.timeSlider.value));
    renderFrame();
  });

  for (const input of dom.paramInputs) {
    input.addEventListener("input", () => {
      app.hasPendingParamEdits = true;
      const raw = input.value.trim();
      const val = raw === "" ? NaN : Number(raw);
      const valid = Number.isFinite(val) && val > 0;
      input.classList.toggle("is-invalid", !valid);
      if (!valid) {
        input.setAttribute("aria-invalid", "true");
      } else {
        input.removeAttribute("aria-invalid");
      }
    });

    input.addEventListener("change", () => {
      applyParamsAndRerun({ preserveTime: true });
    });

    input.addEventListener("keydown", (e) => {
      if (e.key === "Enter") {
        e.preventDefault();
        applyParamsAndRerun({ preserveTime: true });
      }
    });
  }

  dom.resetKf1dParamsBtn.addEventListener("click", () => resetFilterParams("kf1d"));
  dom.resetEkf2dParamsBtn.addEventListener("click", () => resetFilterParams("ekf2d"));

  const handleChartSeek = (canvas, ev) => {
    if (!app.clock || !app.bundle) return;
    const rect = canvas.getBoundingClientRect();
    const cssX = ev.clientX - rect.left;
    app.clock.pause();
    app.clock.seek(chartTimeAtX(canvas, app.bundle, cssX));
    renderFrame();
  };
  dom.errorChart.addEventListener("click", (e) => handleChartSeek(dom.errorChart, e));
  dom.sensorsChart.addEventListener("click", (e) => handleChartSeek(dom.sensorsChart, e));

  dom.aboutBtn.addEventListener("click", openAbout);
  dom.closeAboutBtn.addEventListener("click", closeAbout);
  dom.aboutModal.addEventListener("click", (e) => {
    if (e.target === dom.aboutModal) closeAbout();
  });

  window.addEventListener("keydown", (e) => {
    if (!dom.aboutModal.hidden) {
      if (e.key === "Escape") {
        e.preventDefault();
        closeAbout();
      }
      return;
    }
    const active = document.activeElement;
    const tag = active?.tagName;
    if (tag === "SELECT" || tag === "INPUT") {
      if (e.key === " " && active?.type === "range") {
        e.preventDefault();
        togglePlay();
      }
      return;
    }
    if (e.key === " ") {
      e.preventDefault();
      togglePlay();
    } else if (e.key === "ArrowLeft" && app.clock) {
      e.preventDefault();
      app.clock.seek(app.clock.now() - 5);
      renderFrame();
    } else if (e.key === "ArrowRight" && app.clock) {
      e.preventDefault();
      app.clock.seek(app.clock.now() + 5);
      renderFrame();
    } else if (e.key === "r" || e.key === "R") {
      if (app.clock) {
        e.preventDefault();
        app.clock.reset();
        renderFrame();
      }
    }
  });

  window.addEventListener("resize", () => {
    recomputeViewport();
    renderFrame();
  });
}

function tickLoop(nowMs) {
  if (app.lastFrameMs !== null && app.clock && app.clock.isPlaying()) {
    const dtSec = (nowMs - app.lastFrameMs) / 1000;
    app.clock.tick(dtSec);
    renderFrame();
  }
  app.lastFrameMs = nowMs;
  requestAnimationFrame(tickLoop);
}

function init() {
  try {
    const index = getIndex();
    app.index = index;
    app.defaults = index.defaults;
    if (!app.defaults?.kf_1d || !app.defaults?.ekf_2d) {
      throw new Error("Index defaults missing kf_1d or ekf_2d parameters.");
    }

    app.params.kf1d = clonePlain(app.defaults.kf_1d);
    app.params.ekf2d = clonePlain(app.defaults.ekf_2d);
    syncInputsFromParams();

    for (const r of index.routes) {
      app.routeById.set(r.route_id, r);
    }
    for (const s of index.scenarios) {
      app.scenarioById.set(s.id, s);
    }

    dom.routeSelect.innerHTML = "";
    for (const route of index.routes) {
      const opt = document.createElement("option");
      opt.value = route.route_id;
      opt.textContent = `${route.label} [${route.split}]`;
      dom.routeSelect.appendChild(opt);
    }

    bindEvents();
    const initial = pickInitialSelection(index);
    dom.routeSelect.value = initial.routeId;
    populateScenariosForRoute(initial.routeId, initial.scenarioId);
    requestAnimationFrame(tickLoop);
  } catch (err) {
    showError(err?.message || "Failed to initialize simulator.");
  }
}

init();
