/**
 * Lightweight HiDPI Canvas2D charts with offscreen static-curve caching
 * and real-time playhead cursor overlays.
 */

import { sampleIndex, lerpAt } from "./playback.js";

const COLORS = {
  bg: "#F7FAFE",
  border: "rgba(11, 58, 102, 0.16)",
  grid: "rgba(0, 82, 155, 0.11)",
  zero: "rgba(11, 58, 102, 0.28)",
  tunnelFill: "rgba(240, 228, 66, 0.30)",
  tunnelEdge: "rgba(140, 118, 0, 0.55)",
  ink: "#0B3A66",
  inkSoft: "#3E6287",
  kf1d: "#D55E00",
  ekf2d: "#0072B2",
  fix: "#009E73",
  accel: "#0B3A66",
  gyro: "#7B3294",
};

const RAD_TO_DEG = 180 / Math.PI;
const cacheMap = new WeakMap();

function syncCanvasDpr(canvas) {
  const w = Math.max(200, canvas.clientWidth || canvas.width || 360);
  const h = Math.max(110, canvas.clientHeight || canvas.height || 140);
  const dpr = Math.min(window.devicePixelRatio || 1, 3);
  const tw = Math.round(w * dpr);
  const th = Math.round(h * dpr);
  if (canvas.width !== tw || canvas.height !== th) {
    canvas.width = tw;
    canvas.height = th;
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, w, h, dpr };
}

function getOffscreen(canvas, key, w, h, dpr, bundle) {
  let entry = cacheMap.get(canvas);
  if (
    entry &&
    entry.bundle === bundle &&
    entry.key === key &&
    entry.w === w &&
    entry.h === h &&
    entry.dpr === dpr
  ) {
    return { hit: true, off: entry.off };
  }
  const off = entry?.off || document.createElement("canvas");
  off.width = Math.round(w * dpr);
  off.height = Math.round(h * dpr);
  const octx = off.getContext("2d");
  octx.setTransform(dpr, 0, 0, dpr, 0, 0);
  entry = { key, w, h, dpr, bundle, off };
  cacheMap.set(canvas, entry);
  return { hit: false, off, octx };
}

function niceCeil(val) {
  if (!Number.isFinite(val) || val <= 0) return 10;
  const exp = Math.floor(Math.log10(val));
  const base = Math.pow(10, exp);
  const frac = val / base;
  if (frac <= 1.2) return 1.2 * base;
  if (frac <= 1.5) return 1.5 * base;
  if (frac <= 2) return 2 * base;
  if (frac <= 3) return 3 * base;
  if (frac <= 5) return 5 * base;
  if (frac <= 7.5) return 7.5 * base;
  return 10 * base;
}

function formatYVal(v) {
  if (v >= 1000) return `${(v / 1000).toFixed(1)}k`;
  if (v >= 10) return `${Math.round(v)}`;
  return `${v.toFixed(1)}`;
}

function timeRange(bundle) {
  const tMin = bundle.time.t_start_rel;
  const tMax = tMin + (bundle.time.n_samples - 1) / bundle.time.rate_hz;
  return { tMin, tMax };
}

function drawTunnelBand(ctx, plot, tMin, tMax, dur) {
  const xStart = plot.x + ((0 - tMin) / (tMax - tMin)) * plot.w;
  const xEnd = plot.x + ((dur - tMin) / (tMax - tMin)) * plot.w;
  ctx.save();
  ctx.fillStyle = COLORS.tunnelFill;
  ctx.fillRect(xStart, plot.y, Math.max(1, xEnd - xStart), plot.h);
  ctx.strokeStyle = COLORS.tunnelEdge;
  ctx.lineWidth = 1;
  ctx.setLineDash([3, 3]);
  ctx.beginPath();
  ctx.moveTo(xStart, plot.y);
  ctx.lineTo(xStart, plot.y + plot.h);
  ctx.moveTo(xEnd, plot.y);
  ctx.lineTo(xEnd, plot.y + plot.h);
  ctx.stroke();
  ctx.restore();
}

function drawSeries(ctx, arr, nSamples, tStartRel, rateHz, tMin, tMax, plot, yMap, color, { dashed = false, scale = 1 } = {}) {
  const stride = Math.max(1, Math.floor(nSamples / 700));
  const spanT = Math.max(1e-6, tMax - tMin);
  ctx.save();
  ctx.strokeStyle = color;
  ctx.lineWidth = dashed ? 1.25 : 1.7;
  if (dashed) ctx.setLineDash([4, 3]);
  ctx.beginPath();
  for (let i = 0; i < nSamples; i += stride) {
    const t = tStartRel + i / rateHz;
    const x = plot.x + ((t - tMin) / spanT) * plot.w;
    const y = yMap(arr[i] * scale);
    if (i === 0) ctx.moveTo(x, y);
    else ctx.lineTo(x, y);
  }
  const lastIdx = nSamples - 1;
  if (lastIdx > 0 && lastIdx % stride !== 0) {
    const t = tStartRel + lastIdx / rateHz;
    ctx.lineTo(plot.x + ((t - tMin) / spanT) * plot.w, yMap(arr[lastIdx] * scale));
  }
  ctx.stroke();
  ctx.restore();
}

/**
 * Map a canvas CSS X coordinate back to `t_rel` for click-to-seek interactions.
 */
export function chartTimeAtX(canvas, bundle, cssX) {
  const w = canvas.clientWidth || canvas.width || 360;
  const padL = 42;
  const padR = 10;
  const plotW = Math.max(1, w - padL - padR);
  const { tMin, tMax } = timeRange(bundle);
  const frac = Math.min(1, Math.max(0, (cssX - padL) / plotW));
  return tMin + frac * (tMax - tMin);
}

/**
 * Render Position Error & 3-sigma bound chart.
 */
export function renderErrorChart(canvas, bundle, tRel, options = { mode: "both" }) {
  if (!canvas || !bundle) return;
  const { ctx, w, h, dpr } = syncCanvasDpr(canvas);
  const mode = options.mode || "both";
  const showKf = mode === "both" || mode === "kf1d";
  const showEkf = mode === "both" || mode === "ekf2d";

  const plot = { x: 42, y: 14, w: Math.max(40, w - 52), h: Math.max(30, h - 34) };
  const { tMin, tMax } = timeRange(bundle);
  const dur = bundle.scenario.duration_sec;

  // Smart Y-scale matching spec: 1.3 * max(maxErr, min(max3Sigma, 3 * maxErr))
  let maxErr = 0;
  let max3Sig = 0;
  const active = [];
  if (showKf) active.push(bundle.estimators.kf1d);
  if (showEkf) active.push(bundle.estimators.ekf2d);
  for (const est of active) {
    for (let i = 0; i < est.err_m.length; i += 1) {
      if (est.err_m[i] > maxErr) maxErr = est.err_m[i];
      const s3 = 3 * est.sigma_pos_m[i];
      if (s3 > max3Sig) max3Sig = s3;
    }
  }
  const rawMax = Math.max(10, 1.3 * Math.max(maxErr, Math.min(max3Sig, 3 * maxErr)));
  const yMax = niceCeil(rawMax);
  const yToPx = (val) => plot.y + plot.h - Math.min(1, Math.max(0, val / yMax)) * plot.h;

  const key = `err|${bundle.scenario.id}|${mode}|${yMax}`;
  const cache = getOffscreen(canvas, key, w, h, dpr, bundle);

  if (!cache.hit) {
    const octx = cache.octx;
    octx.fillStyle = COLORS.bg;
    octx.fillRect(0, 0, w, h);

    drawTunnelBand(octx, plot, tMin, tMax, dur);

    // Horizontal grid & Y ticks
    octx.strokeStyle = COLORS.grid;
    octx.lineWidth = 1;
    octx.fillStyle = COLORS.inkSoft;
    octx.font = "500 10px ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";
    octx.textAlign = "right";
    octx.textBaseline = "middle";
    for (const frac of [0, 0.5, 1]) {
      const yv = yMax * frac;
      const py = yToPx(yv);
      octx.beginPath();
      octx.moveTo(plot.x, py);
      octx.lineTo(plot.x + plot.w, py);
      octx.stroke();
      octx.fillText(formatYVal(yv), plot.x - 5, py);
    }

    // Plot border
    octx.strokeStyle = COLORS.border;
    octx.strokeRect(plot.x, plot.y, plot.w, plot.h);

    const { n_samples, t_start_rel, rate_hz } = bundle.time;
    if (showKf) {
      drawSeries(octx, bundle.estimators.kf1d.sigma_pos_m, n_samples, t_start_rel, rate_hz, tMin, tMax, plot, yToPx, COLORS.kf1d, { dashed: true, scale: 3 });
      drawSeries(octx, bundle.estimators.kf1d.err_m, n_samples, t_start_rel, rate_hz, tMin, tMax, plot, yToPx, COLORS.kf1d);
    }
    if (showEkf) {
      drawSeries(octx, bundle.estimators.ekf2d.sigma_pos_m, n_samples, t_start_rel, rate_hz, tMin, tMax, plot, yToPx, COLORS.ekf2d, { dashed: true, scale: 3 });
      drawSeries(octx, bundle.estimators.ekf2d.err_m, n_samples, t_start_rel, rate_hz, tMin, tMax, plot, yToPx, COLORS.ekf2d);
    }

    // X-axis labels
    octx.fillStyle = COLORS.inkSoft;
    octx.textBaseline = "top";
    octx.textAlign = "left";
    octx.fillText(`${Math.round(tMin)}s`, plot.x, plot.y + plot.h + 4);
    const x0 = plot.x + ((0 - tMin) / (tMax - tMin)) * plot.w;
    const xDur = plot.x + ((dur - tMin) / (tMax - tMin)) * plot.w;
    octx.textAlign = "center";
    octx.fillText("0s", x0, plot.y + plot.h + 4);
    octx.fillText(`${dur}s`, xDur, plot.y + plot.h + 4);
    octx.textAlign = "right";
    octx.fillText(`+${Math.round(tMax)}s`, plot.x + plot.w, plot.y + plot.h + 4);
  }

  ctx.drawImage(cache.off, 0, 0, w, h);

  // Playhead cursor & current error dots
  const curX = plot.x + ((tRel - tMin) / Math.max(1e-6, tMax - tMin)) * plot.w;
  ctx.save();
  ctx.strokeStyle = COLORS.ink;
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.moveTo(curX, plot.y);
  ctx.lineTo(curX, plot.y + plot.h);
  ctx.stroke();

  const idx = sampleIndex(bundle.time, tRel);
  if (showKf) {
    const cy = yToPx(lerpAt(bundle.estimators.kf1d.err_m, idx));
    ctx.fillStyle = COLORS.kf1d;
    ctx.beginPath();
    ctx.arc(curX, cy, 3.2, 0, Math.PI * 2);
    ctx.fill();
  }
  if (showEkf) {
    const cy = yToPx(lerpAt(bundle.estimators.ekf2d.err_m, idx));
    ctx.fillStyle = COLORS.ekf2d;
    ctx.beginPath();
    ctx.arc(curX, cy, 3.2, 0, Math.PI * 2);
    ctx.fill();
  }
  ctx.restore();
}

/**
 * Render 50 Hz Phone Sensors telemetry chart (a_long, w_yaw, and GPS lock/denied status).
 */
export function renderSensorsChart(canvas, bundle, tRel) {
  if (!canvas || !bundle) return;
  const { ctx, w, h, dpr } = syncCanvasDpr(canvas);

  const plot = { x: 42, y: 14, w: Math.max(40, w - 52), h: Math.max(40, h - 34) };
  const { tMin, tMax } = timeRange(bundle);
  const dur = bundle.scenario.duration_sec;

  const gap = 8;
  const bandH = (plot.h - gap) * 0.5;
  const topBand = { x: plot.x, y: plot.y, w: plot.w, h: bandH };
  const botBand = { x: plot.x, y: plot.y + bandH + gap, w: plot.w, h: bandH };

  let maxA = 2.0;
  for (let i = 0; i < bundle.sensors.a_long_mps2.length; i += 1) {
    const v = Math.abs(bundle.sensors.a_long_mps2[i]);
    if (v > maxA) maxA = v;
  }
  const aLim = niceCeil(maxA * 1.1);

  let maxW = 5.0;
  for (let i = 0; i < bundle.sensors.w_yaw_rps.length; i += 1) {
    const v = Math.abs(bundle.sensors.w_yaw_rps[i]) * RAD_TO_DEG;
    if (v > maxW) maxW = v;
  }
  const wLim = niceCeil(maxW * 1.1);

  const yMapA = (v) => topBand.y + topBand.h * 0.5 - Math.max(-1, Math.min(1, v / aLim)) * (topBand.h * 0.45);
  const yMapW = (v) => botBand.y + botBand.h * 0.5 - Math.max(-1, Math.min(1, v / wLim)) * (botBand.h * 0.45);

  const key = `sens|${bundle.scenario.id}|${aLim}|${wLim}`;
  const cache = getOffscreen(canvas, key, w, h, dpr, bundle);

  if (!cache.hit) {
    const octx = cache.octx;
    octx.fillStyle = COLORS.bg;
    octx.fillRect(0, 0, w, h);

    drawTunnelBand(octx, topBand, tMin, tMax, dur);
    drawTunnelBand(octx, botBand, tMin, tMax, dur);

    // GPS 1 Hz active bar & fix ticks along top edge outside tunnel
    const spanT = Math.max(1e-6, tMax - tMin);
    const xTunnelStart = plot.x + ((0 - tMin) / spanT) * plot.w;
    const xTunnelEnd = plot.x + ((dur - tMin) / spanT) * plot.w;
    octx.fillStyle = COLORS.fix;
    octx.fillRect(plot.x, plot.y - 4, Math.max(0, xTunnelStart - plot.x), 3);
    octx.fillRect(xTunnelEnd, plot.y - 4, Math.max(0, plot.x + plot.w - xTunnelEnd), 3);
    const fixes = bundle.gps_fixes?.t_rel || [];
    for (let i = 0; i < fixes.length; i += 1) {
      const fx = plot.x + ((fixes[i] - tMin) / spanT) * plot.w;
      octx.fillRect(fx - 0.5, plot.y - 6, 1, 5);
    }

    // Zero baselines
    octx.strokeStyle = COLORS.zero;
    octx.lineWidth = 1;
    octx.beginPath();
    octx.moveTo(topBand.x, topBand.y + topBand.h * 0.5);
    octx.lineTo(topBand.x + topBand.w, topBand.y + topBand.h * 0.5);
    octx.moveTo(botBand.x, botBand.y + botBand.h * 0.5);
    octx.lineTo(botBand.x + botBand.w, botBand.y + botBand.h * 0.5);
    octx.stroke();

    // Borders
    octx.strokeStyle = COLORS.border;
    octx.strokeRect(topBand.x, topBand.y, topBand.w, topBand.h);
    octx.strokeRect(botBand.x, botBand.y, botBand.w, botBand.h);

    const { n_samples, t_start_rel, rate_hz } = bundle.time;
    drawSeries(octx, bundle.sensors.a_long_mps2, n_samples, t_start_rel, rate_hz, tMin, tMax, topBand, yMapA, COLORS.accel);
    drawSeries(octx, bundle.sensors.w_yaw_rps, n_samples, t_start_rel, rate_hz, tMin, tMax, botBand, yMapW, COLORS.gyro, { scale: RAD_TO_DEG });

    // Y labels
    octx.fillStyle = COLORS.inkSoft;
    octx.font = "500 9.5px ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";
    octx.textAlign = "right";
    octx.textBaseline = "top";
    octx.fillText(`+${formatYVal(aLim)}`, plot.x - 4, topBand.y + 1);
    octx.fillText(`+${formatYVal(wLim)}`, plot.x - 4, botBand.y + 1);
    octx.textBaseline = "bottom";
    octx.fillText(`-${formatYVal(aLim)}`, plot.x - 4, topBand.y + topBand.h - 1);
    octx.fillText(`-${formatYVal(wLim)}`, plot.x - 4, botBand.y + botBand.h - 1);

    // Band captions inside plot
    octx.textAlign = "left";
    octx.textBaseline = "top";
    octx.fillStyle = COLORS.accel;
    octx.fillText("a_long (m/s²)", topBand.x + 5, topBand.y + 3);
    octx.fillStyle = COLORS.gyro;
    octx.fillText("w_yaw (°/s)", botBand.x + 5, botBand.y + 3);

    // X labels
    octx.fillStyle = COLORS.inkSoft;
    octx.textAlign = "left";
    octx.fillText(`${Math.round(tMin)}s`, plot.x, plot.y + plot.h + 4);
    octx.textAlign = "center";
    octx.fillText("0s", xTunnelStart, plot.y + plot.h + 4);
    octx.fillText(`${dur}s`, xTunnelEnd, plot.y + plot.h + 4);
    octx.textAlign = "right";
    octx.fillText(`+${Math.round(tMax)}s`, plot.x + plot.w, plot.y + plot.h + 4);
  }

  ctx.drawImage(cache.off, 0, 0, w, h);

  // Playhead cursor
  const curX = plot.x + ((tRel - tMin) / Math.max(1e-6, tMax - tMin)) * plot.w;
  ctx.save();
  ctx.strokeStyle = COLORS.ink;
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.moveTo(curX, topBand.y);
  ctx.lineTo(curX, botBand.y + botBand.h);
  ctx.stroke();
  ctx.restore();
}
