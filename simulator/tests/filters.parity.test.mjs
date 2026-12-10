import test from "node:test";
import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

import {
  wrapAngle,
  RoutePolyline,
  simulateScenario,
  clearOpenSkyCache,
} from "../js/filters.js";

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const SIM_DIR = path.resolve(__dirname, "..");
const ROOT_DIR = path.resolve(SIM_DIR, "..");
const ARTIFACT_SCENARIOS_DIR = path.join(ROOT_DIR, "artifacts", "offline_saved_by_python", "scenarios");

function parseJsBundle(filePath) {
  const raw = fs.readFileSync(filePath, "utf8");
  const lines = raw.trim().split(/\r?\n/);
  const dataLine = lines.find((l) => l.startsWith("window.__TUNNEL_DATA__.")) || lines[lines.length - 1];
  const eqIdx = dataLine.indexOf("=");
  const jsonStr = dataLine.slice(eqIdx + 1).trim().replace(/;$/, "");
  return JSON.parse(jsonStr);
}

function maxArrDiff(a, b) {
  assert.equal(a.length, b.length, `array length mismatch ${a.length} != ${b.length}`);
  let maxD = 0;
  for (let i = 0; i < a.length; i += 1) {
    const d = Math.abs(a[i] - b[i]);
    if (d > maxD) maxD = d;
  }
  return maxD;
}

test("wrapAngle handles negative, boundary, and large angles identically to Python", () => {
  const cases = [
    [0, 0],
    [-Math.PI, -Math.PI],
    [Math.PI, -Math.PI],
    [3 * Math.PI, -Math.PI],
    [-3 * Math.PI, -Math.PI],
    [-Math.PI - 0.1, Math.PI - 0.1],
    [Math.PI + 0.1, -Math.PI + 0.1],
    [-10.0, ((-10.0 + Math.PI) % (2 * Math.PI)) + 2 * Math.PI - Math.PI],
  ];
  for (const [input, expected] of cases) {
    const got = wrapAngle(input);
    assert.ok(got >= -Math.PI && got < Math.PI, `out of range [-pi, pi): ${got}`);
    assert.ok(Math.abs(got - expected) < 1e-12, `wrapAngle(${input})=${got}, expected ${expected}`);
  }
});

test("RoutePolyline handles strictly increasing s, tangent extrapolation, and projectS", () => {
  const poly = new RoutePolyline([0, 0, 10, 20], [0, 999, 10, 10], [0, 999, 0, 10]);
  assert.deepEqual(Array.from(poly.s_m), [0, 10, 20]);
  assert.deepEqual(poly.xyAt(-5), [-5, 0]);
  assert.deepEqual(poly.xyAt(25), [10, 15]);
  assert.deepEqual(poly.xyAt(15), [10, 5]);
  assert.ok(Math.abs(poly.projectS(12, 5) - 15) < 1e-12);
});

test("Full 49-scenario JS vs Python parity (<= 1e-6) and cold full-drive latency (< 200 ms)", () => {
  clearOpenSkyCache();
  const index = parseJsBundle(path.join(SIM_DIR, "data", "index.js"));
  assert.equal(index.schema_version, "2.0");
  assert.equal(index.scenarios.length, 49);

  const drives = new Map();
  for (const route of index.routes) {
    drives.set(route.route_id, parseJsBundle(path.join(SIM_DIR, "data", route.drive_js)));
  }

  let maxMetricDiff = 0;
  let maxCalloutDiff = 0;
  let maxTrajDiff = 0;
  let worstColdMs = 0;
  let worstWarmMs = 0;
  const seenColdDrives = new Set();

  const kfMetricKeys = [
    "pos_2d_rmse_m",
    "pos_1d_rmse_m",
    "along_track_rmse_m",
    "cross_track_rmse_m",
    "velocity_rmse_mps",
    "rec_5s_pos_2d_err_m",
  ];
  const ekfMetricKeys = [
    "pos_2d_rmse_m",
    "along_track_rmse_m",
    "cross_track_rmse_m",
    "velocity_rmse_mps",
    "heading_rmse_deg",
    "pos_2d_3sigma_cov_pct",
    "rec_5s_pos_2d_err_m",
  ];

  for (const entry of index.scenarios) {
    const driveData = drives.get(entry.route_id);
    const isCold = !seenColdDrives.has(entry.route_id);
    seenColdDrives.add(entry.route_id);

    const { bundle, computeMs } = simulateScenario(driveData, entry, {}, index.defaults);
    if (isCold) {
      if (computeMs > worstColdMs) worstColdMs = computeMs;
    } else if (computeMs > worstWarmMs) {
      worstWarmMs = computeMs;
    }

    const ref = parseJsBundle(path.join(ARTIFACT_SCENARIOS_DIR, `${entry.id}.js`));

    assert.equal(bundle.time.n_samples, ref.time.n_samples);
    assert.ok(Math.abs(bundle.time.t_start_rel - ref.time.t_start_rel) <= 1e-12);
    assert.deepEqual(bundle.gps_fixes.t_rel.length, ref.gps_fixes.t_rel.length);

    for (const k of kfMetricKeys) {
      const diff = Math.abs(bundle.metrics.kf1d[k] - ref.metrics.kf1d[k]);
      if (diff > maxMetricDiff) maxMetricDiff = diff;
      assert.ok(diff <= 1e-6, `${entry.id} kf1d.${k}: diff=${diff}`);
    }
    for (const k of ekfMetricKeys) {
      const diff = Math.abs(bundle.metrics.ekf2d[k] - ref.metrics.ekf2d[k]);
      if (diff > maxMetricDiff) maxMetricDiff = diff;
      assert.ok(diff <= 1e-6, `${entry.id} ekf2d.${k}: diff=${diff}`);
    }

    // Callout parity
    const cGtDiff = Math.abs(bundle.callout.t_gt_rel - ref.callout.t_gt_rel);
    if (cGtDiff > maxCalloutDiff) maxCalloutDiff = cGtDiff;
    assert.ok(cGtDiff <= 1e-6, `${entry.id} callout.t_gt_rel: diff=${cGtDiff}`);

    if (ref.callout.kf1d === null) {
      assert.equal(bundle.callout.kf1d, null);
    } else {
      const d = Math.abs(bundle.callout.kf1d.timing_err_sec - ref.callout.kf1d.timing_err_sec);
      if (d > maxCalloutDiff) maxCalloutDiff = d;
      assert.ok(d <= 1e-6, `${entry.id} callout.kf1d.timing_err_sec: diff=${d}`);
    }

    if (ref.callout.ekf2d === null) {
      assert.equal(bundle.callout.ekf2d, null);
    } else {
      const d = Math.abs(bundle.callout.ekf2d.timing_err_sec - ref.callout.ekf2d.timing_err_sec);
      if (d > maxCalloutDiff) maxCalloutDiff = d;
      assert.ok(d <= 1e-6, `${entry.id} callout.ekf2d.timing_err_sec: diff=${d}`);
    }

    // 50 Hz trajectory parity
    for (const arr of [
      [bundle.estimators.kf1d.e_m, ref.estimators.kf1d.e_m, "kf1d.e_m"],
      [bundle.estimators.kf1d.n_m, ref.estimators.kf1d.n_m, "kf1d.n_m"],
      [bundle.estimators.kf1d.sigma_pos_m, ref.estimators.kf1d.sigma_pos_m, "kf1d.sigma_pos_m"],
      [bundle.estimators.ekf2d.e_m, ref.estimators.ekf2d.e_m, "ekf2d.e_m"],
      [bundle.estimators.ekf2d.n_m, ref.estimators.ekf2d.n_m, "ekf2d.n_m"],
      [bundle.estimators.ekf2d.sigma_pos_m, ref.estimators.ekf2d.sigma_pos_m, "ekf2d.sigma_pos_m"],
    ]) {
      const d = maxArrDiff(arr[0], arr[1]);
      if (d > maxTrajDiff) maxTrajDiff = d;
      assert.ok(d <= 1e-6, `${entry.id} ${arr[2]}: maxDiff=${d}`);
    }
  }

  console.log(
    `[Parity 49/49] maxMetricDiff=${maxMetricDiff.toExponential(3)} maxCalloutDiff=${maxCalloutDiff.toExponential(3)} maxTrajDiff=${maxTrajDiff.toExponential(3)} worstColdMs=${worstColdMs.toFixed(2)}ms worstWarmMs=${worstWarmMs.toFixed(2)}ms`
  );
  assert.ok(worstColdMs < 200, `Expected worst-case full-drive JS runtime < 200 ms, got ${worstColdMs.toFixed(2)} ms`);
});

test("Runtime Q/R tuning alters covariance/trajectory independently and Reset restores exact defaults", () => {
  const index = parseJsBundle(path.join(SIM_DIR, "data", "index.js"));
  const entry = index.scenarios.find((s) => s.id === "2021-03-16-US-MTV-3__t0156__d060");
  const route = index.routes.find((r) => r.route_id === entry.route_id);
  const driveData = parseJsBundle(path.join(SIM_DIR, "data", route.drive_js));

  const base = simulateScenario(driveData, entry, {}, index.defaults).bundle;

  // 1. Modify only 2D EKF q_gyro -> EKF changes, 1D KF stays bit-for-bit identical
  const tunedEkf = simulateScenario(
    driveData,
    entry,
    { ekf2d: { q_gyro: 0.15 } },
    index.defaults
  ).bundle;
  assert.equal(maxArrDiff(tunedEkf.estimators.kf1d.e_m, base.estimators.kf1d.e_m), 0);
  assert.equal(maxArrDiff(tunedEkf.estimators.kf1d.sigma_pos_m, base.estimators.kf1d.sigma_pos_m), 0);
  assert.ok(
    tunedEkf.estimators.ekf2d.sigma_pos_m[tunedEkf.time.n_samples - 1] >
      base.estimators.ekf2d.sigma_pos_m[base.time.n_samples - 1] ||
      maxArrDiff(tunedEkf.estimators.ekf2d.sigma_pos_m, base.estimators.ekf2d.sigma_pos_m) > 1.0,
    "Increasing ekf2d.q_gyro should increase EKF uncertainty"
  );

  // 2. Modify only 1D KF q_accel -> 1D KF changes, EKF stays bit-for-bit identical
  const tunedKf = simulateScenario(
    driveData,
    entry,
    { kf1d: { q_accel: 4.0 } },
    index.defaults
  ).bundle;
  assert.equal(maxArrDiff(tunedKf.estimators.ekf2d.e_m, base.estimators.ekf2d.e_m), 0);
  assert.equal(maxArrDiff(tunedKf.estimators.ekf2d.sigma_pos_m, base.estimators.ekf2d.sigma_pos_m), 0);
  assert.ok(
    maxArrDiff(tunedKf.estimators.kf1d.sigma_pos_m, base.estimators.kf1d.sigma_pos_m) > 1.0,
    "Increasing kf1d.q_accel should increase 1D KF uncertainty"
  );

  // 3. Resetting both back to index.defaults restores exact baseline parity
  const reset = simulateScenario(
    driveData,
    entry,
    { kf1d: { ...index.defaults.kf_1d }, ekf2d: { ...index.defaults.ekf_2d } },
    index.defaults
  ).bundle;
  assert.equal(maxArrDiff(reset.estimators.kf1d.e_m, base.estimators.kf1d.e_m), 0);
  assert.equal(maxArrDiff(reset.estimators.kf1d.sigma_pos_m, base.estimators.kf1d.sigma_pos_m), 0);
  assert.equal(maxArrDiff(reset.estimators.ekf2d.e_m, base.estimators.ekf2d.e_m), 0);
  assert.equal(maxArrDiff(reset.estimators.ekf2d.sigma_pos_m, base.estimators.ekf2d.sigma_pos_m), 0);
  assert.equal(reset.metrics.ekf2d.pos_2d_rmse_m, base.metrics.ekf2d.pos_2d_rmse_m);
});
