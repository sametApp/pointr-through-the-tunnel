/**
 * Pure DOM-free playback clock, 50 Hz state interpolation, and fixed-viewport math.
 * Tested directly under Node via `node --test`.
 */

/**
 * Wrap angle in radians into [-pi, pi).
 * @param {number} rad
 * @returns {number}
 */
export function wrapAngle(rad) {
  let d = (rad + Math.PI) % (2 * Math.PI);
  if (d < 0) d += 2 * Math.PI;
  return d - Math.PI;
}

/**
 * Create a deterministic playback clock with clamped dt and speed control.
 * @param {{ tStart: number, tEnd: number, speed?: number }} opts
 */
export function createClock({ tStart, tEnd, speed = 1 }) {
  const start = Number(tStart);
  const end = Math.max(start, Number(tEnd));
  let t = start;
  let playing = false;
  let spd = Number.isFinite(speed) && speed > 0 ? speed : 1;
  const endListeners = new Set();

  return {
    now() {
      return t;
    },
    isPlaying() {
      return playing;
    },
    getSpeed() {
      return spd;
    },
    play() {
      playing = true;
    },
    pause() {
      playing = false;
    },
    reset() {
      playing = false;
      t = start;
    },
    seek(nextT) {
      const n = Number(nextT);
      if (!Number.isFinite(n)) return t;
      t = Math.min(end, Math.max(start, n));
      return t;
    },
    setSpeed(nextSpeed) {
      const s = Number(nextSpeed);
      if (Number.isFinite(s) && s > 0) {
        spd = s;
      }
      return spd;
    },
    tick(realDtSec) {
      if (!playing || !Number.isFinite(realDtSec) || realDtSec <= 0) {
        return t;
      }
      // Clamp frame delta to avoid huge jumps after background tab suspension.
      const dt = Math.min(realDtSec, 0.1);
      t += dt * spd;
      if (t >= end) {
        t = end;
        playing = false;
        for (const cb of endListeners) {
          cb(t);
        }
      }
      return t;
    },
    onEnd(cb) {
      if (typeof cb !== "function") return () => {};
      endListeners.add(cb);
      return () => endListeners.delete(cb);
    },
  };
}

/**
 * Compute bracketing sample indices and interpolation fraction for `tRel`.
 * @param {{ rate_hz: number, t_start_rel: number, n_samples: number }} time
 * @param {number} tRel
 * @returns {{ i0: number, i1: number, a: number }}
 */
export function sampleIndex(time, tRel) {
  const n = Math.max(1, time.n_samples | 0);
  const uRaw = (tRel - time.t_start_rel) * time.rate_hz;
  const u = Math.min(n - 1, Math.max(0, uRaw));
  const i0 = Math.floor(u);
  if (i0 >= n - 1) {
    return { i0: n - 1, i1: n - 1, a: 0 };
  }
  return { i0, i1: i0 + 1, a: u - i0 };
}

/**
 * Linearly interpolate a numeric array at `{ i0, i1, a }`.
 * @param {ArrayLike<number>} arr
 * @param {{ i0: number, i1: number, a: number }} idx
 * @returns {number}
 */
export function lerpAt(arr, idx) {
  if (!arr || arr.length === 0) return 0;
  const { i0, i1, a } = idx;
  if (i0 === i1 || a === 0) return arr[i0];
  return arr[i0] + (arr[i1] - arr[i0]) * a;
}

/**
 * Shortest-arc linear interpolation across +-pi for an angle array (radians).
 * @param {ArrayLike<number>} arr
 * @param {{ i0: number, i1: number, a: number }} idx
 * @returns {number}
 */
export function lerpAngle(arr, idx) {
  if (!arr || arr.length === 0) return 0;
  const { i0, i1, a } = idx;
  if (i0 === i1 || a === 0) return wrapAngle(arr[i0]);
  const a0 = arr[i0];
  const diff = wrapAngle(arr[i1] - a0);
  return wrapAngle(a0 + diff * a);
}

/**
 * Determine GPS phase at relative time `tRel`.
 * Outage is strictly [0, duration_sec).
 * @param {{ scenario: { duration_sec: number } }} bundle
 * @param {number} tRel
 * @returns {'pre' | 'outage' | 'post'}
 */
export function phaseAt(bundle, tRel) {
  const dur = bundle.scenario.duration_sec;
  if (tRel < 0) return "pre";
  if (tRel < dur) return "outage";
  return "post";
}

/**
 * Sample full interpolated simulator state at `tRel`.
 * @param {object} bundle
 * @param {number} tRel
 */
export function stateAt(bundle, tRel) {
  const idx = sampleIndex(bundle.time, tRel);
  const phase = phaseAt(bundle, tRel);

  const gt = {
    e_m: lerpAt(bundle.gt.e_m, idx),
    n_m: lerpAt(bundle.gt.n_m, idx),
    s_m: lerpAt(bundle.gt.s_m, idx),
    v_mps: lerpAt(bundle.gt.v_mps, idx),
  };

  const wYawRps = lerpAt(bundle.sensors.w_yaw_rps, idx);
  const sensors = {
    a_long_mps2: lerpAt(bundle.sensors.a_long_mps2, idx),
    w_yaw_rps: wYawRps,
    w_yaw_dps: (wYawRps * 180) / Math.PI,
  };

  const kfRaw = bundle.estimators.kf1d;
  const kfSigma = lerpAt(kfRaw.sigma_pos_m, idx);
  const kf1d = {
    e_m: lerpAt(kfRaw.e_m, idx),
    n_m: lerpAt(kfRaw.n_m, idx),
    s_m: lerpAt(kfRaw.s_m, idx),
    v_mps: lerpAt(kfRaw.v_mps, idx),
    sigma_pos_m: kfSigma,
    r3sigma: 3 * kfSigma,
    err_m: lerpAt(kfRaw.err_m, idx),
  };

  const ekfRaw = bundle.estimators.ekf2d;
  const ekfSigma = lerpAt(ekfRaw.sigma_pos_m, idx);
  const ekf2d = {
    e_m: lerpAt(ekfRaw.e_m, idx),
    n_m: lerpAt(ekfRaw.n_m, idx),
    v_mps: lerpAt(ekfRaw.v_mps, idx),
    heading_rad: lerpAngle(ekfRaw.heading_rad, idx),
    sigma_pos_m: ekfSigma,
    r3sigma: 3 * ekfSigma,
    err_m: lerpAt(ekfRaw.err_m, idx),
  };

  return { idx, t_rel: tRel, phase, gt, sensors, kf1d, ekf2d };
}

function readPoint(pt) {
  if (Array.isArray(pt)) return [pt[0], pt[1]];
  if (pt && typeof pt === "object") {
    const e = pt.e_m !== undefined ? pt.e_m : pt.e;
    const n = pt.n_m !== undefined ? pt.n_m : pt.n;
    return [e, n];
  }
  return [NaN, NaN];
}

/**
 * Compute a fixed 1:1 metric viewport transform that fits `points` inside `width x height`.
 * North increases upward on screen.
 * @param {{ points: Array, width: number, height: number, padFraction?: number }} opts
 */
export function fitViewport({ points, width, height, padFraction = 0.12 }) {
  const w = Math.max(1, Number(width) || 1);
  const h = Math.max(1, Number(height) || 1);
  const pad = Math.min(0.45, Math.max(0, Number(padFraction) || 0));

  let minE = Infinity;
  let maxE = -Infinity;
  let minN = Infinity;
  let maxN = -Infinity;

  if (Array.isArray(points)) {
    for (let i = 0; i < points.length; i += 1) {
      const [e, n] = readPoint(points[i]);
      if (!Number.isFinite(e) || !Number.isFinite(n)) continue;
      if (e < minE) minE = e;
      if (e > maxE) maxE = e;
      if (n < minN) minN = n;
      if (n > maxN) maxN = n;
    }
  }

  if (!Number.isFinite(minE)) {
    minE = -50;
    maxE = 50;
    minN = -50;
    maxN = 50;
  }

  const spanE = Math.max(10, maxE - minE);
  const spanN = Math.max(10, maxN - minN);
  const cx = (minE + maxE) * 0.5;
  const cy = (minN + maxN) * 0.5;

  const usableW = Math.max(1, w * (1 - 2 * pad));
  const usableH = Math.max(1, h * (1 - 2 * pad));
  const scale = Math.min(usableW / spanE, usableH / spanN);

  const halfW = w * 0.5;
  const halfH = h * 0.5;

  return {
    width: w,
    height: h,
    scale,
    cx,
    cy,
    minE,
    maxE,
    minN,
    maxN,
    toScreen(e, n) {
      return [halfW + (e - cx) * scale, halfH - (n - cy) * scale];
    },
    metersToPx(m) {
      return m * scale;
    },
    toWorldLen(px) {
      return px / scale;
    },
  };
}
