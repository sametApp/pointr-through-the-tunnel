/**
 * HiDPI Canvas2D blueprint map renderer with strict Z-order and real-scale 3-sigma halos.
 * Never alters filter outputs (no fake recovery blending).
 */

const COLORS = {
  paper: "#EEF4FB",
  gridMinor: "rgba(0, 82, 155, 0.10)",
  gridMajor: "rgba(0, 82, 155, 0.22)",
  roadBand: "#D4E3F4",
  ink: "#0B3A66",
  inkMuted: "rgba(11, 58, 102, 0.65)",
  gt: "#000000",
  kf1d: "#D55E00",
  ekf2d: "#0072B2",
  fix: "#009E73",
  tunnel: "#F0E442",
  pillBg: "rgba(238, 244, 251, 0.88)",
};

const NICE_STEPS = [10, 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000];
const LABEL_FONT = "600 11px system-ui, -apple-system, Segoe UI, sans-serif";
const MONO_FONT = "600 11px ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";

function syncCanvasDpr(canvas) {
  const w = Math.max(1, canvas.clientWidth || canvas.width || 640);
  const h = Math.max(1, canvas.clientHeight || canvas.height || 480);
  const dpr = Math.min(window.devicePixelRatio || 1, 3);
  const targetW = Math.round(w * dpr);
  const targetH = Math.round(h * dpr);
  if (canvas.width !== targetW || canvas.height !== targetH) {
    canvas.width = targetW;
    canvas.height = targetH;
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, w, h };
}

export function formatDistance(m) {
  if (!Number.isFinite(m)) return "—";
  if (m >= 1000) return `${(m / 1000).toFixed(2)} km`;
  if (m >= 100) return `${m.toFixed(0)} m`;
  return `${m.toFixed(1)} m`;
}

function pickGridStep(metersToPx) {
  for (let i = 0; i < NICE_STEPS.length; i += 1) {
    if (metersToPx(NICE_STEPS[i]) >= 64) return NICE_STEPS[i];
  }
  return NICE_STEPS[NICE_STEPS.length - 1];
}

function drawPillLabel(ctx, text, x, y, w, h, { color = COLORS.ink, border = null, font = LABEL_FONT } = {}) {
  ctx.save();
  ctx.font = font;
  const padX = 5;
  const boxH = 17;
  const textW = ctx.measureText(text).width;
  const boxW = textW + padX * 2;
  const cx = Math.min(w - boxW * 0.5 - 6, Math.max(boxW * 0.5 + 6, x));
  const cy = Math.min(h - boxH * 0.5 - 6, Math.max(boxH * 0.5 + 6, y));
  const left = cx - boxW * 0.5;
  const top = cy - boxH * 0.5;

  ctx.fillStyle = COLORS.pillBg;
  ctx.fillRect(left, top, boxW, boxH);
  if (border) {
    ctx.strokeStyle = border;
    ctx.lineWidth = 1;
    ctx.strokeRect(left, top, boxW, boxH);
  }
  ctx.fillStyle = color;
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  ctx.fillText(text, cx, cy + 0.5);
  ctx.restore();
}

function interpRouteAt(route, sTarget) {
  const { s_m: sArr, e_m: eArr, n_m: nArr } = route;
  const n = sArr.length;
  if (n === 0) return { e: 0, n: 0, tx: 1, ty: 0, idx: 0 };
  if (n === 1) return { e: eArr[0], n: nArr[0], tx: 1, ty: 0, idx: 0 };

  let i = 0;
  if (sTarget <= sArr[0]) {
    i = 0;
  } else if (sTarget >= sArr[n - 1]) {
    i = n - 2;
  } else {
    while (i < n - 2 && sArr[i + 1] < sTarget) i += 1;
  }

  const ds = sArr[i + 1] - sArr[i];
  const a = ds > 1e-9 ? Math.min(1, Math.max(0, (sTarget - sArr[i]) / ds)) : 0;
  const e = eArr[i] + (eArr[i + 1] - eArr[i]) * a;
  const nn = nArr[i] + (nArr[i + 1] - nArr[i]) * a;
  const de = eArr[i + 1] - eArr[i];
  const dn = nArr[i + 1] - nArr[i];
  const segLen = Math.hypot(de, dn) || 1;
  return { e, n: nn, tx: de / segLen, ty: dn / segLen, idx: i };
}

function extractRouteSegment(route, sEntry, sExit) {
  const start = interpRouteAt(route, sEntry);
  const end = interpRouteAt(route, sExit);
  const pts = [[start.e, start.n]];
  const { s_m: sArr, e_m: eArr, n_m: nArr } = route;
  for (let i = 0; i < sArr.length; i += 1) {
    if (sArr[i] > sEntry && sArr[i] < sExit) {
      pts.push([eArr[i], nArr[i]]);
    }
  }
  pts.push([end.e, end.n]);
  return { pts, start, end };
}

function strokePolyline(ctx, eArr, nArr, toScreen, startIdx, endIdx, stride = 1) {
  if (endIdx < startIdx) return;
  ctx.beginPath();
  const [x0, y0] = toScreen(eArr[startIdx], nArr[startIdx]);
  ctx.moveTo(x0, y0);
  for (let i = startIdx + stride; i < endIdx; i += stride) {
    const [x, y] = toScreen(eArr[i], nArr[i]);
    ctx.lineTo(x, y);
  }
  const [xe, ye] = toScreen(eArr[endIdx], nArr[endIdx]);
  ctx.lineTo(xe, ye);
  ctx.stroke();
}

function drawGrid(ctx, w, h, viewport) {
  ctx.fillStyle = COLORS.paper;
  ctx.fillRect(0, 0, w, h);

  const majorStep = pickGridStep(viewport.metersToPx);
  const minorStep = majorStep / 2;
  const drawMinor = viewport.metersToPx(minorStep) >= 24;

  const halfWorldW = viewport.toWorldLen(w * 0.5);
  const halfWorldH = viewport.toWorldLen(h * 0.5);
  const eMin = viewport.cx - halfWorldW;
  const eMax = viewport.cx + halfWorldW;
  const nMin = viewport.cy - halfWorldH;
  const nMax = viewport.cy + halfWorldH;

  if (drawMinor) {
    ctx.strokeStyle = COLORS.gridMinor;
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let e = Math.floor(eMin / minorStep) * minorStep; e <= eMax; e += minorStep) {
      const [sx] = viewport.toScreen(e, viewport.cy);
      ctx.moveTo(sx, 0);
      ctx.lineTo(sx, h);
    }
    for (let n = Math.floor(nMin / minorStep) * minorStep; n <= nMax; n += minorStep) {
      const [, sy] = viewport.toScreen(viewport.cx, n);
      ctx.moveTo(0, sy);
      ctx.lineTo(w, sy);
    }
    ctx.stroke();
  }

  ctx.strokeStyle = COLORS.gridMajor;
  ctx.lineWidth = 1;
  ctx.beginPath();
  for (let e = Math.floor(eMin / majorStep) * majorStep; e <= eMax; e += majorStep) {
    const [sx] = viewport.toScreen(e, viewport.cy);
    ctx.moveTo(sx, 0);
    ctx.lineTo(sx, h);
  }
  for (let n = Math.floor(nMin / majorStep) * majorStep; n <= nMax; n += majorStep) {
    const [, sy] = viewport.toScreen(viewport.cx, n);
    ctx.moveTo(0, sy);
    ctx.lineTo(w, sy);
  }
  ctx.stroke();
}

function drawRoad(ctx, route, toScreen) {
  if (!route || route.e_m.length < 2) return;
  ctx.save();
  ctx.lineCap = "round";
  ctx.lineJoin = "round";

  ctx.strokeStyle = COLORS.roadBand;
  ctx.lineWidth = 14;
  strokePolyline(ctx, route.e_m, route.n_m, toScreen, 0, route.e_m.length - 1, 1);

  ctx.strokeStyle = COLORS.ink;
  ctx.globalAlpha = 0.55;
  ctx.lineWidth = 2;
  strokePolyline(ctx, route.e_m, route.n_m, toScreen, 0, route.e_m.length - 1, 1);
  ctx.restore();
}

function drawPortalBar(ctx, pt, toScreen, label, sideSign, w, h) {
  const [sx, sy] = toScreen(pt.e, pt.n);
  // World tangent (tx, ty) -> screen tangent (tx, -ty); normal is (ty, tx)
  const nx = pt.ty;
  const ny = pt.tx;
  const barHalf = 15;

  ctx.save();
  ctx.strokeStyle = COLORS.ink;
  ctx.lineWidth = 2.5;
  ctx.beginPath();
  ctx.moveTo(sx - nx * barHalf, sy - ny * barHalf);
  ctx.lineTo(sx + nx * barHalf, sy + ny * barHalf);
  ctx.stroke();

  ctx.fillStyle = COLORS.tunnel;
  ctx.beginPath();
  ctx.arc(sx, sy, 3.5, 0, Math.PI * 2);
  ctx.fill();
  ctx.stroke();
  ctx.restore();

  const lx = sx + nx * 26 * sideSign;
  const ly = sy + ny * 26 * sideSign;
  drawPillLabel(ctx, label, lx, ly, w, h, { border: "rgba(11, 58, 102, 0.3)" });
}

function drawTunnelAndCallout(ctx, bundle, viewport, w, h) {
  const { route, callout } = bundle;
  const { toScreen } = viewport;
  const seg = extractRouteSegment(route, route.s_entry_m, route.s_exit_m);

  // Multi-pass yellow fade band for NO GPS ZONE
  ctx.save();
  ctx.lineCap = "butt";
  ctx.lineJoin = "round";
  const passes = [
    { width: 34, alpha: 0.14 },
    { width: 24, alpha: 0.22 },
    { width: 15, alpha: 0.36 },
  ];
  for (const pass of passes) {
    ctx.strokeStyle = COLORS.tunnel;
    ctx.globalAlpha = pass.alpha;
    ctx.lineWidth = pass.width;
    ctx.beginPath();
    for (let i = 0; i < seg.pts.length; i += 1) {
      const [sx, sy] = toScreen(seg.pts[i][0], seg.pts[i][1]);
      if (i === 0) ctx.moveTo(sx, sy);
      else ctx.lineTo(sx, sy);
    }
    ctx.stroke();
  }

  // Dashed boundary casing along tunnel centerline
  ctx.globalAlpha = 0.7;
  ctx.strokeStyle = "#8C7600";
  ctx.lineWidth = 1.5;
  ctx.setLineDash([6, 4]);
  ctx.beginPath();
  for (let i = 0; i < seg.pts.length; i += 1) {
    const [sx, sy] = toScreen(seg.pts[i][0], seg.pts[i][1]);
    if (i === 0) ctx.moveTo(sx, sy);
    else ctx.lineTo(sx, sy);
  }
  ctx.stroke();
  ctx.restore();

  // Mid-tunnel NO GPS ZONE label
  const midInfo = interpRouteAt(route, (route.s_entry_m + route.s_exit_m) * 0.5);
  const [mx, my] = toScreen(midInfo.e, midInfo.n);
  drawPillLabel(ctx, "NO GPS ZONE", mx + midInfo.ty * 24, my + midInfo.tx * 24, w, h, {
    color: "#5C4D00",
    border: "rgba(140, 118, 0, 0.45)",
  });

  // Entry & Exit portal bars
  drawPortalBar(ctx, seg.start, toScreen, "ENTRY · GPS lost", -1, w, h);
  drawPortalBar(ctx, seg.end, toScreen, "EXIT · GPS returns", 1, w, h);

  // Exit Callout diamond marker
  if (callout && Number.isFinite(callout.e_m) && Number.isFinite(callout.n_m)) {
    const cInfo = interpRouteAt(route, callout.s_trigger_m);
    const [cx, cy] = toScreen(callout.e_m, callout.n_m);
    ctx.save();
    ctx.translate(cx, cy);
    ctx.rotate(Math.PI / 4);
    ctx.fillStyle = COLORS.tunnel;
    ctx.strokeStyle = COLORS.ink;
    ctx.lineWidth = 2;
    ctx.fillRect(-5.5, -5.5, 11, 11);
    ctx.strokeRect(-5.5, -5.5, 11, 11);
    ctx.restore();

    drawPillLabel(ctx, "EXIT CALLOUT", cx - cInfo.ty * 24, cy - cInfo.tx * 24, w, h, {
      color: COLORS.ink,
      border: COLORS.ink,
    });
  }
}

function drawGtPaths(ctx, gt, state, toScreen) {
  const n = gt.e_m.length;
  if (n < 2) return;
  const stride = Math.max(1, Math.floor(n / 1400));
  const i0 = state.idx.i0;

  ctx.save();
  ctx.lineCap = "round";
  ctx.lineJoin = "round";

  // Remaining GT (dashed)
  if (i0 < n - 1) {
    ctx.strokeStyle = COLORS.gt;
    ctx.globalAlpha = 0.28;
    ctx.lineWidth = 1.6;
    ctx.setLineDash([5, 5]);
    ctx.beginPath();
    const [sx0, sy0] = toScreen(state.gt.e_m, state.gt.n_m);
    ctx.moveTo(sx0, sy0);
    for (let i = i0 + 1; i < n - 1; i += stride) {
      const [x, y] = toScreen(gt.e_m[i], gt.n_m[i]);
      ctx.lineTo(x, y);
    }
    const [xe, ye] = toScreen(gt.e_m[n - 1], gt.n_m[n - 1]);
    ctx.lineTo(xe, ye);
    ctx.stroke();
  }

  // Traveled GT (solid)
  ctx.setLineDash([]);
  ctx.strokeStyle = COLORS.gt;
  ctx.globalAlpha = 0.78;
  ctx.lineWidth = 2.2;
  ctx.beginPath();
  const [x0, y0] = toScreen(gt.e_m[0], gt.n_m[0]);
  ctx.moveTo(x0, y0);
  for (let i = stride; i <= i0; i += stride) {
    const [x, y] = toScreen(gt.e_m[i], gt.n_m[i]);
    ctx.lineTo(x, y);
  }
  const [xg, yg] = toScreen(state.gt.e_m, state.gt.n_m);
  ctx.lineTo(xg, yg);
  ctx.stroke();
  ctx.restore();
}

function drawEstimatorTrails(ctx, bundle, state, toScreen, showKf1d, showEkf2d) {
  const trailSamples = 20 * bundle.time.rate_hz;
  const iEnd = state.idx.i0;
  const iStart = Math.max(0, iEnd - trailSamples);
  const stride = Math.max(1, Math.floor((iEnd - iStart) / 300));

  const drawTrail = (est, current, color) => {
    ctx.save();
    ctx.strokeStyle = color;
    ctx.globalAlpha = 0.72;
    ctx.lineWidth = 2;
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    ctx.beginPath();
    const [x0, y0] = toScreen(est.e_m[iStart], est.n_m[iStart]);
    ctx.moveTo(x0, y0);
    for (let i = iStart + stride; i <= iEnd; i += stride) {
      const [x, y] = toScreen(est.e_m[i], est.n_m[i]);
      ctx.lineTo(x, y);
    }
    const [xc, yc] = toScreen(current.e_m, current.n_m);
    ctx.lineTo(xc, yc);
    ctx.stroke();
    ctx.restore();
  };

  if (showKf1d) drawTrail(bundle.estimators.kf1d, state.kf1d, COLORS.kf1d);
  if (showEkf2d) drawTrail(bundle.estimators.ekf2d, state.ekf2d, COLORS.ekf2d);
}

function drawUncertaintyHalos(ctx, state, viewport, w, h, showKf1d, showEkf2d) {
  const halos = [];
  if (showKf1d) {
    halos.push({
      tag: "1D",
      e_m: state.kf1d.e_m,
      n_m: state.kf1d.n_m,
      r3sigma: state.kf1d.r3sigma,
      rPx: Math.max(9, viewport.metersToPx(state.kf1d.r3sigma)),
      color: COLORS.kf1d,
      fill: "rgba(213, 94, 0, 0.13)",
      dash: [5, 4],
      labelOffsetY: -1,
    });
  }
  if (showEkf2d) {
    halos.push({
      tag: "EKF",
      e_m: state.ekf2d.e_m,
      n_m: state.ekf2d.n_m,
      r3sigma: state.ekf2d.r3sigma,
      rPx: Math.max(9, viewport.metersToPx(state.ekf2d.r3sigma)),
      color: COLORS.ekf2d,
      fill: "rgba(0, 114, 178, 0.13)",
      dash: [],
      labelOffsetY: 1,
    });
  }

  // Sort largest-first so large halos never occlude smaller ones
  halos.sort((a, b) => b.rPx - a.rPx);

  for (const halo of halos) {
    const [sx, sy] = viewport.toScreen(halo.e_m, halo.n_m);
    ctx.save();
    ctx.fillStyle = halo.fill;
    ctx.strokeStyle = halo.color;
    ctx.lineWidth = 1.5;
    ctx.setLineDash(halo.dash);
    ctx.beginPath();
    ctx.arc(sx, sy, halo.rPx, 0, Math.PI * 2);
    ctx.fill();
    ctx.globalAlpha = 0.78;
    ctx.stroke();
    ctx.restore();

    if (halo.rPx >= 24) {
      const label = `${halo.tag} 3σ r=${formatDistance(halo.r3sigma)}`;
      const anchorY = sy + halo.labelOffsetY * Math.min(halo.rPx * 0.65, 36);
      drawPillLabel(ctx, label, sx, anchorY, w, h, {
        color: halo.color,
        border: halo.color,
        font: MONO_FONT,
      });
    }
  }
}

function drawGpsFixPulses(ctx, bundle, tRel, toScreen) {
  const fixes = bundle.gps_fixes;
  if (!fixes || !fixes.t_rel || fixes.t_rel.length === 0) return;
  const dur = bundle.scenario.duration_sec;

  for (let i = 0; i < fixes.t_rel.length; i += 1) {
    const ft = fixes.t_rel[i];
    if (ft >= 0 && ft < dur) continue;
    const age = tRel - ft;
    if (age < 0 || age > 1.5) continue;

    const alpha = Math.max(0, 1 - age / 1.5);
    const [fx, fy] = toScreen(fixes.e_m[i], fixes.n_m[i]);
    const ringR = 5 + 14 * (age / 1.5);

    ctx.save();
    ctx.strokeStyle = COLORS.fix;
    ctx.fillStyle = COLORS.fix;
    ctx.globalAlpha = alpha * 0.85;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(fx, fy, ringR, 0, Math.PI * 2);
    ctx.stroke();

    ctx.globalAlpha = alpha;
    ctx.beginPath();
    ctx.arc(fx, fy, 3.5, 0, Math.PI * 2);
    ctx.fill();
    ctx.restore();
  }
}

function drawErrorLines(ctx, state, toScreen, showKf1d, showEkf2d) {
  const [gx, gy] = toScreen(state.gt.e_m, state.gt.n_m);
  const drawLine = (est, color) => {
    const [ex, ey] = toScreen(est.e_m, est.n_m);
    ctx.save();
    ctx.strokeStyle = color;
    ctx.globalAlpha = 0.7;
    ctx.lineWidth = 1.4;
    ctx.setLineDash([3, 3]);
    ctx.beginPath();
    ctx.moveTo(gx, gy);
    ctx.lineTo(ex, ey);
    ctx.stroke();
    ctx.restore();
  };
  if (showKf1d) drawLine(state.kf1d, COLORS.kf1d);
  if (showEkf2d) drawLine(state.ekf2d, COLORS.ekf2d);
}

function drawEstimatorMarkers(ctx, state, toScreen, showKf1d, showEkf2d) {
  if (showKf1d) {
    const [kx, ky] = toScreen(state.kf1d.e_m, state.kf1d.n_m);
    ctx.save();
    ctx.translate(kx, ky);
    ctx.rotate(Math.PI / 4);
    ctx.fillStyle = COLORS.kf1d;
    ctx.strokeStyle = "#FFFFFF";
    ctx.lineWidth = 2;
    ctx.fillRect(-5.5, -5.5, 11, 11);
    ctx.strokeRect(-5.5, -5.5, 11, 11);
    ctx.restore();
  }

  if (showEkf2d) {
    const [ex, ey] = toScreen(state.ekf2d.e_m, state.ekf2d.n_m);
    ctx.save();
    ctx.fillStyle = COLORS.ekf2d;
    ctx.strokeStyle = "#FFFFFF";
    ctx.lineWidth = 2;
    ctx.fillRect(ex - 5.5, ey - 5.5, 11, 11);
    ctx.strokeRect(ex - 5.5, ey - 5.5, 11, 11);

    // Subtle heading vector tick from EKF square
    const psi = state.ekf2d.heading_rad;
    const vx = Math.cos(psi);
    const vy = -Math.sin(psi);
    ctx.strokeStyle = COLORS.ekf2d;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(ex, ey);
    ctx.lineTo(ex + vx * 14, ey + vy * 14);
    ctx.stroke();
    ctx.restore();
  }
}

function drawGtMarker(ctx, state, toScreen) {
  const [gx, gy] = toScreen(state.gt.e_m, state.gt.n_m);
  ctx.save();
  ctx.fillStyle = COLORS.gt;
  ctx.strokeStyle = "#FFFFFF";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.arc(gx, gy, 6, 0, Math.PI * 2);
  ctx.fill();
  ctx.stroke();
  ctx.restore();
}

function drawScaleBar(ctx, h, viewport) {
  let barMeters = NICE_STEPS[0];
  for (let i = 0; i < NICE_STEPS.length; i += 1) {
    const px = viewport.metersToPx(NICE_STEPS[i]);
    if (px >= 56 && px <= 160) {
      barMeters = NICE_STEPS[i];
      break;
    }
    if (px < 56) barMeters = NICE_STEPS[i];
  }
  const barPx = Math.max(24, Math.min(180, viewport.metersToPx(barMeters)));
  const label = barMeters >= 1000 ? `${barMeters / 1000} km` : `${barMeters} m`;

  const x = 16;
  const y = h - 18;
  ctx.save();
  ctx.fillStyle = COLORS.pillBg;
  ctx.fillRect(x - 6, y - 20, barPx + 12, 26);
  ctx.strokeStyle = "rgba(11, 58, 102, 0.25)";
  ctx.lineWidth = 1;
  ctx.strokeRect(x - 6, y - 20, barPx + 12, 26);

  ctx.strokeStyle = COLORS.ink;
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(x, y - 5);
  ctx.lineTo(x, y);
  ctx.lineTo(x + barPx, y);
  ctx.lineTo(x + barPx, y - 5);
  ctx.stroke();

  ctx.fillStyle = COLORS.ink;
  ctx.font = MONO_FONT;
  ctx.textAlign = "center";
  ctx.textBaseline = "bottom";
  ctx.fillText(label, x + barPx * 0.5, y - 4);
  ctx.restore();
}

/**
 * Render the entire blueprint map frame in strict Z-order.
 * @param {HTMLCanvasElement} canvas
 * @param {object} bundle
 * @param {object} state
 * @param {object} viewport
 * @param {{ mode: 'both' | 'kf1d' | 'ekf2d' }} options
 */
export function renderMap(canvas, bundle, state, viewport, options = { mode: "both" }) {
  if (!canvas || !bundle || !state || !viewport) return;
  const { ctx, w, h } = syncCanvasDpr(canvas);
  const mode = options.mode || "both";
  const showKf1d = mode === "both" || mode === "kf1d";
  const showEkf2d = mode === "both" || mode === "ekf2d";
  const { toScreen } = viewport;

  // 1. Paper background & adaptive metric grid
  drawGrid(ctx, w, h, viewport);
  // 2. Road band + centerline
  drawRoad(ctx, bundle.route, toScreen);
  // 3. Yellow-fade tunnel + portals + EXIT CALLOUT
  drawTunnelAndCallout(ctx, bundle, viewport, w, h);
  // 4. GT path (solid traveled, dashed remaining)
  drawGtPaths(ctx, bundle.gt, state, toScreen);
  // 5. Recent 20 s estimator trails
  drawEstimatorTrails(ctx, bundle, state, toScreen, showKf1d, showEkf2d);
  // 6. Real-scale 3*sigma halos (largest-first)
  drawUncertaintyHalos(ctx, state, viewport, w, h, showKf1d, showEkf2d);
  // 7. Recent 1 Hz GPS fix pulses (outside tunnel)
  drawGpsFixPulses(ctx, bundle, state.t_rel, toScreen);
  // 8. Thin GT-to-estimator error lines
  drawErrorLines(ctx, state, toScreen, showKf1d, showEkf2d);
  // 9. 1D KF & EKF 2D markers
  drawEstimatorMarkers(ctx, state, toScreen, showKf1d, showEkf2d);
  // 10. Fixed 6 px black GT dot ALWAYS on top
  drawGtMarker(ctx, state, toScreen);
  // 11. Bottom-left metric scale bar
  drawScaleBar(ctx, h, viewport);
}
