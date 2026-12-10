import test from "node:test";
import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

import {
  wrapAngle,
  createClock,
  sampleIndex,
  lerpAt,
  lerpAngle,
  phaseAt,
  stateAt,
  fitViewport,
} from "../js/playback.js";
import {
  buildScenarioUrl,
  resolveFromGlobal,
  buildDriveUrl,
  resolveDriveFromGlobal,
} from "../js/loader.js";
import { simulateScenario } from "../js/filters.js";

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const SIM_DIR = path.resolve(__dirname, "..");

function parseBundleJs(filePath) {
  const raw = fs.readFileSync(filePath, "utf8");
  const lines = raw.trim().split(/\r?\n/);
  const dataLine = lines.find((l) => l.startsWith("window.__TUNNEL_DATA__.")) || lines[lines.length - 1];
  const eqIdx = dataLine.indexOf("=");
  const jsonStr = dataLine.slice(eqIdx + 1).trim().replace(/;$/, "");
  return JSON.parse(jsonStr);
}

test("createClock advances, clamps dt <= 0.1s, seeks, resets, and fires onEnd", () => {
  const clock = createClock({ tStart: -45, tEnd: 60, speed: 1 });
  let endedAt = null;
  clock.onEnd((t) => {
    endedAt = t;
  });

  assert.equal(clock.now(), -45);
  assert.equal(clock.isPlaying(), false);

  // Ticking while paused does not advance
  clock.tick(0.05);
  assert.equal(clock.now(), -45);

  clock.play();
  assert.equal(clock.isPlaying(), true);
  clock.tick(0.05);
  assert.ok(Math.abs(clock.now() - -44.95) < 1e-9);

  // Huge frame delta is clamped to 0.1 s
  clock.setSpeed(2);
  clock.tick(5.0);
  assert.ok(Math.abs(clock.now() - -44.75) < 1e-9);

  // Seek clamps to bounds
  clock.seek(-100);
  assert.equal(clock.now(), -45);
  clock.seek(59.95);
  assert.equal(clock.now(), 59.95);

  // Reaching tEnd clamps, pauses, and triggers onEnd
  clock.tick(0.1);
  assert.equal(clock.now(), 60);
  assert.equal(clock.isPlaying(), false);
  assert.equal(endedAt, 60);

  clock.reset();
  assert.equal(clock.now(), -45);
  assert.equal(clock.isPlaying(), false);
});

test("sampleIndex and lerpAt compute exact bracketing and clamps", () => {
  const time = { rate_hz: 50, t_start_rel: -45.0, n_samples: 5250 };
  const s0 = sampleIndex(time, -45.0);
  assert.deepEqual(s0, { i0: 0, i1: 1, a: 0 });

  const sMid = sampleIndex(time, -44.99);
  assert.equal(sMid.i0, 0);
  assert.equal(sMid.i1, 1);
  assert.ok(Math.abs(sMid.a - 0.5) < 1e-9);
  assert.ok(Math.abs(lerpAt([10, 20], sMid) - 15) < 1e-9);

  const sClampedLo = sampleIndex(time, -999);
  assert.deepEqual(sClampedLo, { i0: 0, i1: 1, a: 0 });

  const sClampedHi = sampleIndex(time, 999);
  assert.deepEqual(sClampedHi, { i0: 5249, i1: 5249, a: 0 });
});

test("lerpAngle takes shortest arc across +-pi boundary", () => {
  const aPos = Math.PI - 0.05;
  const aNeg = -Math.PI + 0.05;
  const mid1 = lerpAngle([aPos, aNeg], { i0: 0, i1: 1, a: 0.5 });
  assert.ok(Math.abs(Math.abs(mid1) - Math.PI) < 1e-9, `expected +-pi, got ${mid1}`);

  const mid2 = lerpAngle([aNeg, aPos], { i0: 0, i1: 1, a: 0.5 });
  assert.ok(Math.abs(Math.abs(mid2) - Math.PI) < 1e-9, `expected +-pi, got ${mid2}`);

  const quarter = wrapAngle(lerpAngle([aPos, aNeg], { i0: 0, i1: 1, a: 0.25 }) - (Math.PI - 0.025));
  assert.ok(Math.abs(quarter) < 1e-9);
});

test("fitViewport preserves 1:1 aspect ratio, North-up orientation, and padding", () => {
  const vp = fitViewport({
    points: [
      [0, 0],
      [1000, 500],
    ],
    width: 1000,
    height: 600,
    padFraction: 0.1,
  });

  // usableW = 800, usableH = 480 -> scale = min(800/1000, 480/500) = 0.8
  assert.ok(Math.abs(vp.scale - 0.8) < 1e-9);
  const [x0, y0] = vp.toScreen(0, 0);
  const [x1, y1] = vp.toScreen(1000, 500);
  assert.ok(x1 > x0, "East increases rightward");
  assert.ok(y1 < y0, "North increases upward on screen");
  assert.ok(x0 >= 100 - 1e-6 && x1 <= 900 + 1e-6);
  assert.ok(y1 >= 60 - 1e-6 && y0 <= 540 + 1e-6);
  assert.ok(Math.abs(vp.toWorldLen(vp.metersToPx(123.45)) - 123.45) < 1e-9);
});

test("loader pure helpers build drive & scenario URLs and resolve from global registry", () => {
  assert.equal(
    buildScenarioUrl({ id: "abc", js: "scenarios/abc.js" }),
    "data/scenarios/abc.js"
  );
  assert.equal(buildScenarioUrl("xyz"), "data/scenarios/xyz.js");

  assert.equal(
    buildDriveUrl({ route_id: "2021-03-16-US-MTV-3", drive_js: "drives/2021-03-16-US-MTV-3.js" }),
    "data/drives/2021-03-16-US-MTV-3.js"
  );
  assert.equal(buildDriveUrl("2021-03-16-US-MTV-3"), "data/drives/2021-03-16-US-MTV-3.js");

  const fakeRoot = {
    __TUNNEL_DATA__: {
      scenarios: { abc: { ok: true } },
      drives: { "2021-03-16-US-MTV-3": { schema_version: "2.0" } },
    },
  };
  assert.deepEqual(resolveFromGlobal("abc", fakeRoot), { ok: true });
  assert.equal(resolveFromGlobal("missing", fakeRoot), null);
  assert.deepEqual(resolveDriveFromGlobal("2021-03-16-US-MTV-3", fakeRoot), { schema_version: "2.0" });
  assert.equal(resolveDriveFromGlobal("missing", fakeRoot), null);
});

test("end-to-end compatibility with live-simulated v2.0 drives (30s and 300s)", () => {
  const index = parseBundleJs(path.join(SIM_DIR, "data", "index.js"));
  assert.equal(index.schema_version, "2.0");
  assert.ok(index.routes.length === 5);
  assert.equal(index.scenarios.length, 49);

  const driveCache = new Map();
  for (const id of ["2021-03-16-US-MTV-3__t0170__d030", "2021-12-09-US-LAX-2__t0620__d300"]) {
    const entry = index.scenarios.find((s) => s.id === id);
    assert.ok(entry);
    const route = index.routes.find((r) => r.route_id === entry.route_id);
    if (!driveCache.has(route.route_id)) {
      driveCache.set(route.route_id, parseBundleJs(path.join(SIM_DIR, "data", route.drive_js)));
    }
    const driveData = driveCache.get(route.route_id);
    const { bundle, computeMs } = simulateScenario(driveData, entry, {}, index.defaults);

    assert.equal(bundle.scenario.id, id);
    assert.ok(Number.isFinite(computeMs) && computeMs >= 0);

    assert.equal(phaseAt(bundle, -10), "pre");
    assert.equal(phaseAt(bundle, 0), "outage");
    assert.equal(phaseAt(bundle, bundle.scenario.duration_sec - 0.02), "outage");
    assert.equal(phaseAt(bundle, bundle.scenario.duration_sec), "post");

    const midT = bundle.scenario.duration_sec * 0.5;
    const st = stateAt(bundle, midT);
    assert.equal(st.phase, "outage");
    assert.ok(Number.isFinite(st.gt.e_m) && Number.isFinite(st.gt.n_m));
    assert.ok(Number.isFinite(st.sensors.a_long_mps2) && Number.isFinite(st.sensors.w_yaw_dps));
    assert.ok(Math.abs(st.kf1d.r3sigma - 3 * st.kf1d.sigma_pos_m) < 1e-9);
    assert.ok(Math.abs(st.ekf2d.r3sigma - 3 * st.ekf2d.sigma_pos_m) < 1e-9);

    const pts = [];
    for (let i = 0; i < bundle.gt.e_m.length; i += 1) {
      pts.push([bundle.gt.e_m[i], bundle.gt.n_m[i]]);
    }
    const vp = fitViewport({ points: pts, width: 900, height: 650, padFraction: 0.12 });
    assert.ok(Number.isFinite(vp.scale) && vp.scale > 0);
    const [sx, sy] = vp.toScreen(st.gt.e_m, st.gt.n_m);
    assert.ok(sx >= 0 && sx <= 900 && sy >= 0 && sy <= 650);
  }
});
