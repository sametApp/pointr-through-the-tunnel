/**
 * Pure DOM-free 50 Hz KF/EKF runtime engine for PointR "Through the Tunnel".
 * Numerical counterpart to src/tunnel_pos/{kf1d,ekf2d,corridors,export}.py.
 */

const TWO_PI = 2 * Math.PI;
const RAD_TO_DEG = 180 / Math.PI;
const DEG_TO_RAD = Math.PI / 180;

const drivePrepCache = new WeakMap();
const openSky1dCache = new Map();
const openSky2dCache = new Map();
const MAX_OPENSKY_CACHE_ENTRIES = 32;

/**
 * Wrap angle in radians into [-pi, pi).
 * Matches Python `(a + pi) % (2 * pi) - pi` for all finite real numbers.
 * @param {number} a
 * @returns {number}
 */
export function wrapAngle(a) {
  return (((a + Math.PI) % TWO_PI) + TWO_PI) % TWO_PI - Math.PI;
}

function setLruCache(map, key, value) {
  if (map.has(key)) {
    map.delete(key);
  } else if (map.size >= MAX_OPENSKY_CACHE_ENTRIES) {
    const oldestKey = map.keys().next().value;
    map.delete(oldestKey);
  }
  map.set(key, value);
}

export function clearOpenSkyCache() {
  openSky1dCache.clear();
  openSky2dCache.clear();
}

function toFiniteOrNaN(v) {
  return v === null || v === undefined ? NaN : Number(v);
}

function searchSortedLeft(arr, val) {
  let lo = 0;
  let hi = arr.length;
  while (lo < hi) {
    const mid = (lo + hi) >>> 1;
    if (arr[mid] < val) lo = mid + 1;
    else hi = mid;
  }
  return lo;
}

function searchSortedRight(arr, val) {
  let lo = 0;
  let hi = arr.length;
  while (lo < hi) {
    const mid = (lo + hi) >>> 1;
    if (arr[mid] <= val) lo = mid + 1;
    else hi = mid;
  }
  return lo;
}

function interp1Sorted(xq, xArr, yArr) {
  const n = xArr.length;
  if (n === 0) return 0;
  if (n === 1 || xq <= xArr[0]) return yArr[0];
  if (xq >= xArr[n - 1]) return yArr[n - 1];
  const i1 = searchSortedRight(xArr, xq);
  const i0 = Math.max(0, Math.min(n - 2, i1 - 1));
  const dx = xArr[i0 + 1] - xArr[i0];
  const frac = dx > 0 ? (xq - xArr[i0]) / dx : 0;
  return yArr[i0] + frac * (yArr[i0 + 1] - yArr[i0]);
}

function firstCrossingTime(tArr, valArr, threshold) {
  for (let i = 0; i < valArr.length; i += 1) {
    if (valArr[i] >= threshold) {
      if (i === 0) return tArr[0];
      const v0 = valArr[i - 1];
      const v1 = valArr[i];
      if (v1 > v0) {
        const frac = (threshold - v0) / (v1 - v0);
        return tArr[i - 1] + frac * (tArr[i] - tArr[i - 1]);
      }
      return tArr[i];
    }
  }
  return null;
}

function medianSortedCopy(values) {
  const arr = Array.from(values).sort((a, b) => a - b);
  const m = arr.length;
  if (m === 0) return 0;
  const mid = m >>> 1;
  return (m & 1) === 1 ? arr[mid] : 0.5 * (arr[mid - 1] + arr[mid]);
}

/**
 * Piecewise-linear route polyline mapping between 1D arc-length `s` and 2D `(E, N)`.
 */
export class RoutePolyline {
  constructor(sArr, eArr, nArr) {
    if (!sArr || sArr.length < 2) {
      throw new Error("RoutePolyline requires at least 2 vertices");
    }

    const keep = [0];
    for (let i = 1; i < sArr.length; i += 1) {
      if (sArr[i] > sArr[keep[keep.length - 1]] + 1e-9) {
        keep.push(i);
      }
    }
    if (keep.length < 2) {
      throw new Error("RoutePolyline requires at least 2 strictly increasing vertices");
    }

    const m = keep.length;
    this.s_m = new Float64Array(m);
    this.e_m = new Float64Array(m);
    this.n_m = new Float64Array(m);
    for (let i = 0; i < m; i += 1) {
      const k = keep[i];
      this.s_m[i] = Number(sArr[k]);
      this.e_m[i] = Number(eArr[k]);
      this.n_m[i] = Number(nArr[k]);
    }

    const segN = m - 1;
    this._segDs = new Float64Array(segN);
    this._segDe = new Float64Array(segN);
    this._segDn = new Float64Array(segN);
    this._segLen2 = new Float64Array(segN);
    for (let i = 0; i < segN; i += 1) {
      const ds = this.s_m[i + 1] - this.s_m[i];
      const de = this.e_m[i + 1] - this.e_m[i];
      const dn = this.n_m[i + 1] - this.n_m[i];
      this._segDs[i] = ds;
      this._segDe[i] = de;
      this._segDn[i] = dn;
      this._segLen2[i] = de * de + dn * dn;
    }
  }

  _xyScalar(s) {
    const sM = this.s_m;
    const eM = this.e_m;
    const nM = this.n_m;
    const m = sM.length;
    const last = m - 2;

    if (s <= sM[0]) {
      const delta = s - sM[0];
      const ds0 = this._segDs[0];
      return [
        eM[0] + delta * (this._segDe[0] / ds0),
        nM[0] + delta * (this._segDn[0] / ds0),
      ];
    }
    if (s >= sM[m - 1]) {
      const delta = s - sM[m - 1];
      const dsl = this._segDs[last];
      return [
        eM[m - 1] + delta * (this._segDe[last] / dsl),
        nM[m - 1] + delta * (this._segDn[last] / dsl),
      ];
    }

    let lo = 0;
    let hi = last;
    while (lo < hi) {
      const mid = (lo + hi + 1) >>> 1;
      if (sM[mid] <= s) lo = mid;
      else hi = mid - 1;
    }
    const frac = (s - sM[lo]) / this._segDs[lo];
    return [
      eM[lo] + frac * this._segDe[lo],
      nM[lo] + frac * this._segDn[lo],
    ];
  }

  xyAt(s) {
    if (typeof s === "number") {
      return this._xyScalar(s);
    }
    const n = s.length;
    const eOut = new Float64Array(n);
    const nOut = new Float64Array(n);
    for (let i = 0; i < n; i += 1) {
      const [ev, nv] = this._xyScalar(s[i]);
      eOut[i] = ev;
      nOut[i] = nv;
    }
    return [eOut, nOut];
  }

  _projectScalar(eq, nq) {
    const segN = this._segDs.length;
    const eM = this.e_m;
    const nM = this.n_m;
    const segDe = this._segDe;
    const segDn = this._segDn;
    const segLen2 = this._segLen2;

    let bestIdx = 0;
    let bestU = 0;
    let bestD2 = Infinity;

    for (let j = 0; j < segN; j += 1) {
      const de = segDe[j];
      const dn = segDn[j];
      const len2 = segLen2[j] > 1e-12 ? segLen2[j] : 1e-12;
      const e0 = eM[j];
      const n0 = nM[j];
      let u = ((eq - e0) * de + (nq - n0) * dn) / len2;
      if (u < 0) u = 0;
      else if (u > 1) u = 1;
      const rx = eq - (e0 + u * de);
      const ry = nq - (n0 + u * dn);
      const d2 = rx * rx + ry * ry;
      if (d2 < bestD2) {
        bestD2 = d2;
        bestIdx = j;
        bestU = u;
      }
    }

    return this.s_m[bestIdx] + bestU * this._segDs[bestIdx];
  }

  projectS(eArr, nArr) {
    if (typeof eArr === "number" && typeof nArr === "number") {
      return this._projectScalar(eArr, nArr);
    }
    const n = eArr.length;
    const out = new Float64Array(n);
    for (let i = 0; i < n; i += 1) {
      out[i] = this._projectScalar(eArr[i], nArr[i]);
    }
    return out;
  }
}

/**
 * 1D along-track Linear Kalman Filter with state [s, v, b_a].
 */
export class LeanKF1D {
  constructor(opts) {
    const qAccel = Number(opts.q_accel);
    const qBias = Number(opts.q_bias);
    const rPosStd = Number(opts.r_pos_std_m ?? opts.r_pos_std);
    const rVelStd = Number(opts.r_vel_std_mps ?? opts.r_vel_std);
    const dt = Number(opts.dt_sec ?? opts.dt ?? 0.02);
    const p0Diag = opts.p0_diag ?? [25.0, 4.0, 0.25];
    const imuGapCovScale = Number(opts.imu_gap_cov_scale ?? 10.0);

    this.q_accel = qAccel;
    this.q_bias = qBias;
    this.dt = dt;
    this.imu_gap_cov_scale = imuGapCovScale;
    this.p0_diag = [Number(p0Diag[0]), Number(p0Diag[1]), Number(p0Diag[2])];

    const dt2Half = 0.5 * dt * dt;
    this.F = new Float64Array([
      1.0, dt, -dt2Half,
      0.0, 1.0, -dt,
      0.0, 0.0, 1.0,
    ]);
    this.B = new Float64Array([dt2Half, dt, 0.0]);
    this.Q = new Float64Array(9);
    const qa2 = qAccel * qAccel;
    for (let i = 0; i < 3; i += 1) {
      for (let j = 0; j < 3; j += 1) {
        this.Q[i * 3 + j] = this.B[i] * this.B[j] * qa2;
      }
    }
    this.Q[8] += qBias * qBias * dt;

    this.r0 = rPosStd * rPosStd;
    this.r1 = rVelStd * rVelStd;

    this.x = new Float64Array(3);
    this.P = new Float64Array(9);
    this._FP = new Float64Array(9);
    this._IKH = new Float64Array(9);
    this._IKHP = new Float64Array(9);
    this._K = new Float64Array(6);

    this.reset(0, 0, 0, null);
  }

  reset(s0, v0, ba0 = 0.0, P0 = null, P0Offset = 0) {
    this.x[0] = s0;
    this.x[1] = v0;
    this.x[2] = ba0;
    if (P0) {
      for (let i = 0; i < 9; i += 1) {
        this.P[i] = P0[P0Offset + i];
      }
    } else {
      this.P.fill(0);
      this.P[0] = this.p0_diag[0];
      this.P[4] = this.p0_diag[1];
      this.P[8] = this.p0_diag[2];
    }
  }

  predict(aLong, imuGap = false) {
    const dt = this.dt;
    const dt2Half = 0.5 * dt * dt;
    const x = this.x;
    const s = x[0];
    const v = x[1];
    const ba = x[2];

    x[0] = s + dt * v - dt2Half * ba + dt2Half * aLong;
    const vNext = v - dt * ba + dt * aLong;
    x[1] = vNext > 0.0 ? vNext : 0.0;

    // P = F * P * F^T + Q
    const F = this.F;
    const P = this.P;
    const FP = this._FP;
    for (let i = 0; i < 3; i += 1) {
      const f0 = F[i * 3];
      const f1 = F[i * 3 + 1];
      const f2 = F[i * 3 + 2];
      for (let j = 0; j < 3; j += 1) {
        FP[i * 3 + j] = f0 * P[j] + f1 * P[3 + j] + f2 * P[6 + j];
      }
    }
    const Q = this.Q;
    for (let i = 0; i < 3; i += 1) {
      const a0 = FP[i * 3];
      const a1 = FP[i * 3 + 1];
      const a2 = FP[i * 3 + 2];
      for (let j = 0; j < 3; j += 1) {
        P[i * 3 + j] = a0 * F[j * 3] + a1 * F[j * 3 + 1] + a2 * F[j * 3 + 2] + Q[i * 3 + j];
      }
    }

    if (imuGap) {
      const sc = this.imu_gap_cov_scale;
      for (let i = 0; i < 9; i += 1) {
        P[i] *= sc;
      }
    }
  }

  update(zS, zV) {
    const x = this.x;
    const P = this.P;
    const y0 = zS - x[0];
    const y1 = zV - x[1];

    const s00 = P[0] + this.r0;
    const s01 = P[1];
    const s10 = P[3];
    const s11 = P[4] + this.r1;
    const invDet = 1.0 / (s00 * s11 - s01 * s10);
    const si00 = s11 * invDet;
    const si01 = -s01 * invDet;
    const si10 = -s10 * invDet;
    const si11 = s00 * invDet;

    const K = this._K;
    for (let i = 0; i < 3; i += 1) {
      const p0 = P[i * 3];
      const p1 = P[i * 3 + 1];
      K[i * 2] = p0 * si00 + p1 * si10;
      K[i * 2 + 1] = p0 * si01 + p1 * si11;
    }

    x[0] += K[0] * y0 + K[1] * y1;
    const vNext = x[1] + K[2] * y0 + K[3] * y1;
    x[1] = vNext > 0.0 ? vNext : 0.0;
    x[2] += K[4] * y0 + K[5] * y1;

    // Joseph form: P = (I - K H) P (I - K H)^T + K R K^T
    const IKH = this._IKH;
    for (let i = 0; i < 3; i += 1) {
      IKH[i * 3] = (i === 0 ? 1.0 : 0.0) - K[i * 2];
      IKH[i * 3 + 1] = (i === 1 ? 1.0 : 0.0) - K[i * 2 + 1];
      IKH[i * 3 + 2] = i === 2 ? 1.0 : 0.0;
    }
    const IKHP = this._IKHP;
    for (let i = 0; i < 3; i += 1) {
      const a0 = IKH[i * 3];
      const a1 = IKH[i * 3 + 1];
      const a2 = IKH[i * 3 + 2];
      for (let j = 0; j < 3; j += 1) {
        IKHP[i * 3 + j] = a0 * P[j] + a1 * P[3 + j] + a2 * P[6 + j];
      }
    }
    const r0 = this.r0;
    const r1 = this.r1;
    for (let i = 0; i < 3; i += 1) {
      const a0 = IKHP[i * 3];
      const a1 = IKHP[i * 3 + 1];
      const a2 = IKHP[i * 3 + 2];
      const ki0 = K[i * 2];
      const ki1 = K[i * 2 + 1];
      for (let j = 0; j < 3; j += 1) {
        P[i * 3 + j] =
          a0 * IKH[j * 3] +
          a1 * IKH[j * 3 + 1] +
          a2 * IKH[j * 3 + 2] +
          ki0 * r0 * K[j * 2] +
          ki1 * r1 * K[j * 2 + 1];
      }
    }

    return y0 * (si00 * y0 + si01 * y1) + y1 * (si10 * y0 + si11 * y1);
  }
}

function invertSmallMatrix(mat, n, invOut, work) {
  // Gauss-Jordan with partial pivoting on small n x n matrix (n = 3 or 4).
  for (let i = 0; i < n; i += 1) {
    for (let j = 0; j < n; j += 1) {
      work[i * n + j] = mat[i * n + j];
      invOut[i * n + j] = i === j ? 1.0 : 0.0;
    }
  }
  for (let col = 0; col < n; col += 1) {
    let pivotRow = col;
    let maxAbs = Math.abs(work[col * n + col]);
    for (let row = col + 1; row < n; row += 1) {
      const v = Math.abs(work[row * n + col]);
      if (v > maxAbs) {
        maxAbs = v;
        pivotRow = row;
      }
    }
    if (pivotRow !== col) {
      for (let j = 0; j < n; j += 1) {
        let tmp = work[col * n + j];
        work[col * n + j] = work[pivotRow * n + j];
        work[pivotRow * n + j] = tmp;
        tmp = invOut[col * n + j];
        invOut[col * n + j] = invOut[pivotRow * n + j];
        invOut[pivotRow * n + j] = tmp;
      }
    }
    const invPivot = 1.0 / work[col * n + col];
    for (let j = 0; j < n; j += 1) {
      work[col * n + j] *= invPivot;
      invOut[col * n + j] *= invPivot;
    }
    for (let row = 0; row < n; row += 1) {
      if (row === col) continue;
      const factor = work[row * n + col];
      if (factor === 0.0) continue;
      for (let j = 0; j < n; j += 1) {
        work[row * n + j] -= factor * work[col * n + j];
        invOut[row * n + j] -= factor * invOut[col * n + j];
      }
    }
  }
}

/**
 * 6-state 2D Extended Kalman Filter: x = [E, N, v, psi, b_a, b_g].
 */
export class EKF2D6State {
  constructor(opts) {
    const qAccel = Number(opts.q_accel);
    const qGyro = Number(opts.q_gyro);
    const qBa = Number(opts.q_ba);
    const qBg = Number(opts.q_bg);
    const rPosStd = Number(opts.r_pos_std_m ?? opts.r_pos_std);
    const rVelStd = Number(opts.r_vel_std_mps ?? opts.r_vel_std);
    const rYawStdDeg = Number(opts.r_yaw_std_deg);
    const yawMinSpeed = Number(opts.yaw_update_min_speed_mps ?? opts.yaw_min_speed ?? 2.0);
    const dt = Number(opts.dt_sec ?? opts.dt ?? 0.02);
    const p0Diag = opts.p0_diag ?? [25.0, 25.0, 4.0, 0.25, 0.25, 0.0004];
    const imuGapCovScale = Number(opts.imu_gap_cov_scale ?? 10.0);

    this.q_accel_sq = qAccel * qAccel;
    this.q_gyro_sq = qGyro * qGyro;
    this.q_ba_step = qBa * qBa * dt;
    this.q_bg_step = qBg * qBg * dt;
    this.dt = dt;
    this.yaw_min_speed = yawMinSpeed;
    this.p0_diag = Array.from(p0Diag, Number);
    this.imu_gap_cov_scale = imuGapCovScale;

    const rYawRad = rYawStdDeg * DEG_TO_RAD;
    this.rDiag = new Float64Array([
      rPosStd * rPosStd,
      rPosStd * rPosStd,
      rVelStd * rVelStd,
      rYawRad * rYawRad,
    ]);

    this.x = new Float64Array(6);
    this.P = new Float64Array(36);

    // Scratch buffers (zero per-step allocation)
    this._F = new Float64Array(36);
    this._Q = new Float64Array(36);
    this._FP = new Float64Array(36);
    this._S = new Float64Array(16);
    this._SInv = new Float64Array(16);
    this._SWork = new Float64Array(16);
    this._K = new Float64Array(24);
    this._y = new Float64Array(4);
    this._IKH = new Float64Array(36);
    this._IKHP = new Float64Array(36);
    this._PNew = new Float64Array(36);

    this.reset(0, 0, 0, 0, 0, 0, null);
  }

  reset(e0, n0, v0, psi0, ba0 = 0.0, bg0 = 0.0, P0 = null, P0Offset = 0) {
    this.x[0] = e0;
    this.x[1] = n0;
    this.x[2] = v0;
    this.x[3] = Number.isFinite(psi0) ? wrapAngle(psi0) : 0.0;
    this.x[4] = ba0;
    this.x[5] = bg0;
    if (P0) {
      for (let i = 0; i < 36; i += 1) {
        this.P[i] = P0[P0Offset + i];
      }
    } else {
      this.P.fill(0);
      for (let i = 0; i < 6; i += 1) {
        this.P[i * 6 + i] = this.p0_diag[i];
      }
    }
  }

  predict(aLong, wYaw, imuGap = false) {
    const dt = this.dt;
    const dt2Half = 0.5 * dt * dt;
    const x = this.x;
    const E = x[0];
    const N = x[1];
    const v = x[2];
    const psi = x[3];
    const ba = x[4];
    const bg = x[5];

    const aEff = aLong - ba;
    const wEff = wYaw - bg;
    const psiMid = psi + 0.5 * wEff * dt;
    const cMid = Math.cos(psiMid);
    const sMid = Math.sin(psiMid);
    const ds = v * dt + dt2Half * aEff;

    // Analytic 6x6 Jacobian F
    const F = this._F;
    F.fill(0);
    for (let i = 0; i < 6; i += 1) F[i * 6 + i] = 1.0;
    F[2] = dt * cMid;
    F[3] = -ds * sMid;
    F[4] = -dt2Half * cMid;
    F[5] = 0.5 * ds * dt * sMid;

    F[8] = dt * sMid;
    F[9] = ds * cMid;
    F[10] = -dt2Half * sMid;
    F[11] = -0.5 * ds * dt * cMid;

    F[16] = -dt;
    F[23] = -dt;

    // Propagate state
    x[0] = E + ds * cMid;
    x[1] = N + ds * sMid;
    const vNext = v + aEff * dt;
    x[2] = vNext > 0.0 ? vNext : 0.0;
    x[3] = wrapAngle(psi + wEff * dt);

    // Input-mapped Q
    const ga0 = dt2Half * cMid;
    const ga1 = dt2Half * sMid;
    const ga2 = dt;
    const gw0 = -0.5 * ds * dt * sMid;
    const gw1 = 0.5 * ds * dt * cMid;
    const gw3 = dt;

    const qa2 = this.q_accel_sq;
    const qw2 = this.q_gyro_sq;
    const Q = this._Q;
    Q.fill(0);

    Q[0] = ga0 * ga0 * qa2 + gw0 * gw0 * qw2;
    Q[1] = ga0 * ga1 * qa2 + gw0 * gw1 * qw2;
    Q[6] = Q[1];
    Q[2] = ga0 * ga2 * qa2;
    Q[12] = Q[2];
    Q[3] = gw0 * gw3 * qw2;
    Q[18] = Q[3];

    Q[7] = ga1 * ga1 * qa2 + gw1 * gw1 * qw2;
    Q[8] = ga1 * ga2 * qa2;
    Q[13] = Q[8];
    Q[9] = gw1 * gw3 * qw2;
    Q[19] = Q[9];

    Q[14] = ga2 * ga2 * qa2;
    Q[21] = gw3 * gw3 * qw2;
    Q[28] = this.q_ba_step;
    Q[35] = this.q_bg_step;

    // P = F * P * F^T + Q
    const P = this.P;
    const FP = this._FP;
    for (let i = 0; i < 6; i += 1) {
      const f0 = F[i * 6];
      const f1 = F[i * 6 + 1];
      const f2 = F[i * 6 + 2];
      const f3 = F[i * 6 + 3];
      const f4 = F[i * 6 + 4];
      const f5 = F[i * 6 + 5];
      for (let j = 0; j < 6; j += 1) {
        FP[i * 6 + j] =
          f0 * P[j] +
          f1 * P[6 + j] +
          f2 * P[12 + j] +
          f3 * P[18 + j] +
          f4 * P[24 + j] +
          f5 * P[30 + j];
      }
    }
    for (let i = 0; i < 6; i += 1) {
      const a0 = FP[i * 6];
      const a1 = FP[i * 6 + 1];
      const a2 = FP[i * 6 + 2];
      const a3 = FP[i * 6 + 3];
      const a4 = FP[i * 6 + 4];
      const a5 = FP[i * 6 + 5];
      for (let j = 0; j < 6; j += 1) {
        P[i * 6 + j] =
          a0 * F[j * 6] +
          a1 * F[j * 6 + 1] +
          a2 * F[j * 6 + 2] +
          a3 * F[j * 6 + 3] +
          a4 * F[j * 6 + 4] +
          a5 * F[j * 6 + 5] +
          Q[i * 6 + j];
      }
    }

    if (imuGap) {
      const sc = this.imu_gap_cov_scale;
      for (let i = 0; i < 36; i += 1) {
        P[i] *= sc;
      }
    }
  }

  update(zE, zN, zV, zPsi = NaN) {
    const useYaw = Number.isFinite(zPsi) && zV >= this.yaw_min_speed;
    const dof = useYaw ? 4 : 3;
    const x = this.x;
    const P = this.P;
    const y = this._y;
    y[0] = zE - x[0];
    y[1] = zN - x[1];
    y[2] = zV - x[2];
    if (useYaw) {
      y[3] = wrapAngle(zPsi - x[3]);
    }

    const S = this._S;
    const rDiag = this.rDiag;
    for (let i = 0; i < dof; i += 1) {
      for (let j = 0; j < dof; j += 1) {
        S[i * dof + j] = P[i * 6 + j] + (i === j ? rDiag[i] : 0.0);
      }
    }

    const SInv = this._SInv;
    invertSmallMatrix(S, dof, SInv, this._SWork);

    // K = P * H^T * S^-1 (6 x dof), where H = [I_dof | 0]
    const K = this._K;
    for (let i = 0; i < 6; i += 1) {
      for (let j = 0; j < dof; j += 1) {
        let sum = 0.0;
        for (let m = 0; m < dof; m += 1) {
          sum += P[i * 6 + m] * SInv[m * dof + j];
        }
        K[i * dof + j] = sum;
      }
    }

    for (let i = 0; i < 6; i += 1) {
      let delta = 0.0;
      for (let j = 0; j < dof; j += 1) {
        delta += K[i * dof + j] * y[j];
      }
      x[i] += delta;
    }
    if (x[2] < 0.0) x[2] = 0.0;
    x[3] = wrapAngle(x[3]);

    // Joseph form: P = (I - K H) P (I - K H)^T + K R K^T, then symmetrize
    const IKH = this._IKH;
    for (let i = 0; i < 6; i += 1) {
      for (let j = 0; j < 6; j += 1) {
        IKH[i * 6 + j] = (i === j ? 1.0 : 0.0) - (j < dof ? K[i * dof + j] : 0.0);
      }
    }

    const IKHP = this._IKHP;
    for (let i = 0; i < 6; i += 1) {
      for (let j = 0; j < 6; j += 1) {
        let sum = 0.0;
        for (let m = 0; m < 6; m += 1) {
          sum += IKH[i * 6 + m] * P[m * 6 + j];
        }
        IKHP[i * 6 + j] = sum;
      }
    }

    const PNew = this._PNew;
    for (let i = 0; i < 6; i += 1) {
      for (let j = 0; j < 6; j += 1) {
        let sum = 0.0;
        for (let m = 0; m < 6; m += 1) {
          sum += IKHP[i * 6 + m] * IKH[j * 6 + m];
        }
        for (let c = 0; c < dof; c += 1) {
          sum += K[i * dof + c] * rDiag[c] * K[j * dof + c];
        }
        PNew[i * 6 + j] = sum;
      }
    }

    for (let i = 0; i < 6; i += 1) {
      P[i * 6 + i] = PNew[i * 6 + i];
      for (let j = i + 1; j < 6; j += 1) {
        const avg = 0.5 * (PNew[i * 6 + j] + PNew[j * 6 + i]);
        P[i * 6 + j] = avg;
        P[j * 6 + i] = avg;
      }
    }

    let nis = 0.0;
    for (let i = 0; i < dof; i += 1) {
      let rowSum = 0.0;
      for (let j = 0; j < dof; j += 1) {
        rowSum += SInv[i * dof + j] * y[j];
      }
      nis += y[i] * rowSum;
    }
    return { nis, dof };
  }
}

/**
 * Preprocess and memoize typed arrays for a v2.0 drive object.
 * Converts null alt_m / yaw_rad to NaN.
 */
export function prepareDriveData(driveData) {
  let prep = drivePrepCache.get(driveData);
  if (prep) return prep;

  const nSteps = driveData.n_steps | 0;
  const dt = Number(driveData.dt_sec);
  const imu = driveData.imu_50hz;
  const gt = driveData.gt_1hz;

  const a1 = imu.a_long_1d instanceof Float64Array ? imu.a_long_1d : Float64Array.from(imu.a_long_1d);
  const a2 = imu.a_long_2d instanceof Float64Array ? imu.a_long_2d : Float64Array.from(imu.a_long_2d);
  const w2 = imu.w_yaw_2d instanceof Float64Array ? imu.w_yaw_2d : Float64Array.from(imu.w_yaw_2d);

  const gapMask = new Uint8Array(nSteps);
  const gapIndices = imu.imu_gap_indices || [];
  for (let i = 0; i < gapIndices.length; i += 1) {
    gapMask[gapIndices[i] | 0] = 1;
  }

  const nGt = gt.grid_idx.length;
  const gridIdx = Int32Array.from(gt.grid_idx);
  const gtAtStep = new Int32Array(nSteps);
  gtAtStep.fill(-1);
  for (let j = 0; j < nGt; j += 1) {
    gtAtStep[gridIdx[j]] = j;
  }

  const t1hz = Float64Array.from(gt.t_sec);
  const s1hz = Float64Array.from(gt.s_m);
  const e1hz = Float64Array.from(gt.e_m);
  const n1hz = Float64Array.from(gt.n_m);
  const v1hz = Float64Array.from(gt.v_mps);

  const alt1hz = new Float64Array(nGt);
  const yaw1hz = new Float64Array(nGt);
  for (let j = 0; j < nGt; j += 1) {
    alt1hz[j] = toFiniteOrNaN(gt.alt_m[j]);
    yaw1hz[j] = toFiniteOrNaN(gt.yaw_rad[j]);
  }

  const routeFull = new RoutePolyline(s1hz, e1hz, n1hz);

  prep = {
    route_id: driveData.route_id,
    nSteps,
    dt,
    a1,
    a2,
    w2,
    gapMask,
    nGt,
    gridIdx,
    gtAtStep,
    t1hz,
    s1hz,
    e1hz,
    n1hz,
    alt1hz,
    v1hz,
    yaw1hz,
    routeFull,
  };
  drivePrepCache.set(driveData, prep);
  return prep;
}

function normalizeKf1dParams(rawParams, defaults) {
  const def = defaults?.kf_1d || {};
  const src = rawParams || {};
  return {
    q_accel: Number(src.q_accel ?? def.q_accel ?? 1.5),
    q_bias: Number(src.q_bias ?? def.q_bias ?? 0.002),
    r_pos_std_m: Number(src.r_pos_std_m ?? def.r_pos_std_m ?? 3.0),
    r_vel_std_mps: Number(src.r_vel_std_mps ?? def.r_vel_std_mps ?? 0.4),
    dt_sec: Number(src.dt_sec ?? defaults?.dt_sec ?? 0.02),
    p0_diag: Array.from(src.p0_diag ?? def.p0_diag ?? [25.0, 4.0, 0.25], Number),
    imu_gap_cov_scale: Number(src.imu_gap_cov_scale ?? def.imu_gap_cov_scale ?? 10.0),
  };
}

function normalizeEkf2dParams(rawParams, defaults) {
  const def = defaults?.ekf_2d || {};
  const src = rawParams || {};
  return {
    q_accel: Number(src.q_accel ?? def.q_accel ?? 1.5),
    q_gyro: Number(src.q_gyro ?? def.q_gyro ?? 0.03),
    q_ba: Number(src.q_ba ?? def.q_ba ?? 0.002),
    q_bg: Number(src.q_bg ?? def.q_bg ?? 8e-5),
    r_pos_std_m: Number(src.r_pos_std_m ?? def.r_pos_std_m ?? 3.0),
    r_vel_std_mps: Number(src.r_vel_std_mps ?? def.r_vel_std_mps ?? 0.4),
    r_yaw_std_deg: Number(src.r_yaw_std_deg ?? def.r_yaw_std_deg ?? 5.0),
    yaw_update_min_speed_mps: Number(src.yaw_update_min_speed_mps ?? def.yaw_update_min_speed_mps ?? 2.0),
    dt_sec: Number(src.dt_sec ?? defaults?.dt_sec ?? 0.02),
    p0_diag: Array.from(src.p0_diag ?? def.p0_diag ?? [25.0, 25.0, 4.0, 0.25, 0.25, 0.0004], Number),
    imu_gap_cov_scale: Number(src.imu_gap_cov_scale ?? def.imu_gap_cov_scale ?? 10.0),
  };
}

/**
 * Run 1D KF continuously from t=0 across the drive (cached by route_id + params JSON).
 */
export function runOpenSky1D(driveData, kf1dParams, storeFullP = true) {
  const prep = prepareDriveData(driveData);
  const normParams = normalizeKf1dParams(kf1dParams, { dt_sec: prep.dt });
  const cacheKey = `${prep.route_id}|${JSON.stringify(normParams)}|${storeFullP ? 1 : 0}`;
  const cached = openSky1dCache.get(cacheKey);
  if (cached) return cached;

  const kf = new LeanKF1D(normParams);
  const n = prep.nSteps;
  const a1 = prep.a1;
  const gapMask = prep.gapMask;
  const gtAtStep = prep.gtAtStep;
  const s1hz = prep.s1hz;
  const v1hz = prep.v1hz;

  kf.reset(s1hz[0], v1hz[0], 0.0);

  const xHist = new Float64Array(n * 3);
  const pDiagHist = new Float64Array(n * 3);
  const PHist = storeFullP ? new Float64Array(n * 9) : null;

  xHist[0] = kf.x[0];
  xHist[1] = kf.x[1];
  xHist[2] = kf.x[2];
  pDiagHist[0] = kf.P[0];
  pDiagHist[1] = kf.P[4];
  pDiagHist[2] = kf.P[8];
  if (PHist) {
    PHist.set(kf.P, 0);
  }

  for (let k = 1; k < n; k += 1) {
    kf.predict(a1[k], gapMask[k] === 1);
    const gi = gtAtStep[k];
    if (gi >= 0) {
      const zs = s1hz[gi];
      const zv = v1hz[gi];
      if (Number.isFinite(zs) && Number.isFinite(zv)) {
        kf.update(zs, zv);
      }
    }
    const base3 = k * 3;
    xHist[base3] = kf.x[0];
    xHist[base3 + 1] = kf.x[1];
    xHist[base3 + 2] = kf.x[2];
    pDiagHist[base3] = kf.P[0];
    pDiagHist[base3 + 1] = kf.P[4];
    pDiagHist[base3 + 2] = kf.P[8];
    if (PHist) {
      PHist.set(kf.P, k * 9);
    }
  }

  const res = { x: xHist, pDiag: pDiagHist, P: PHist };
  setLruCache(openSky1dCache, cacheKey, res);
  return res;
}

/**
 * Replay 1D KF across pre-roll, outage, and post-roll recovery.
 */
export function runScenario1D(driveData, kf1dParams, openSkyCache, oStart, oEnd, preSteps, postSteps) {
  const prep = prepareDriveData(driveData);
  const normParams = normalizeKf1dParams(kf1dParams, { dt_sec: prep.dt });
  const kf = new LeanKF1D(normParams);

  const preStart = Math.max(0, oStart - preSteps);
  const postEnd = Math.min(prep.nSteps, oEnd + postSteps);
  const totalN = postEnd - preStart;
  const preN = oStart - preStart;

  const xHist = new Float64Array(totalN * 3);
  const pDiagHist = new Float64Array(totalN * 3);

  xHist.set(openSkyCache.x.subarray(preStart * 3, oStart * 3), 0);
  pDiagHist.set(openSkyCache.pDiag.subarray(preStart * 3, oStart * 3), 0);

  const initIdx = Math.max(0, oStart - 1);
  const i3 = initIdx * 3;
  kf.reset(
    openSkyCache.x[i3],
    openSkyCache.x[i3 + 1],
    openSkyCache.x[i3 + 2],
    openSkyCache.P,
    initIdx * 9
  );

  const a1 = prep.a1;
  const gapMask = prep.gapMask;
  const gtAtStep = prep.gtAtStep;
  const s1hz = prep.s1hz;
  const v1hz = prep.v1hz;

  for (let k = oStart; k < postEnd; k += 1) {
    kf.predict(a1[k], gapMask[k] === 1);
    if (k >= oEnd) {
      const gi = gtAtStep[k];
      if (gi >= 0) {
        const zs = s1hz[gi];
        const zv = v1hz[gi];
        if (Number.isFinite(zs) && Number.isFinite(zv)) {
          kf.update(zs, zv);
        }
      }
    }
    const rel3 = (k - preStart) * 3;
    xHist[rel3] = kf.x[0];
    xHist[rel3 + 1] = kf.x[1];
    xHist[rel3 + 2] = kf.x[2];
    pDiagHist[rel3] = kf.P[0];
    pDiagHist[rel3 + 1] = kf.P[4];
    pDiagHist[rel3 + 2] = kf.P[8];
  }

  return {
    preStart,
    postEnd,
    outageStartRel: preN,
    outageEndRel: oEnd - preStart,
    recoveryStartRel: oEnd - preStart,
    totalN,
    x: xHist,
    pDiag: pDiagHist,
  };
}

/**
 * Run 6-state 2D EKF continuously from t=0 across the drive (cached by route_id + params JSON).
 */
export function runOpenSky2D(driveData, ekf2dParams, storeFullP = true) {
  const prep = prepareDriveData(driveData);
  const normParams = normalizeEkf2dParams(ekf2dParams, { dt_sec: prep.dt });
  const cacheKey = `${prep.route_id}|${JSON.stringify(normParams)}|${storeFullP ? 1 : 0}`;
  const cached = openSky2dCache.get(cacheKey);
  if (cached) return cached;

  const ekf = new EKF2D6State(normParams);
  const n = prep.nSteps;
  const a2 = prep.a2;
  const w2 = prep.w2;
  const gapMask = prep.gapMask;
  const gtAtStep = prep.gtAtStep;
  const e1hz = prep.e1hz;
  const n1hz = prep.n1hz;
  const v1hz = prep.v1hz;
  const yaw1hz = prep.yaw1hz;

  let psi0 = 0.0;
  for (let j = 0; j < yaw1hz.length; j += 1) {
    if (Number.isFinite(yaw1hz[j])) {
      psi0 = yaw1hz[j];
      break;
    }
  }
  ekf.reset(e1hz[0], n1hz[0], v1hz[0], psi0, 0.0, 0.0);

  const xHist = new Float64Array(n * 6);
  const pEnHist = new Float64Array(n * 4);
  const PHist = storeFullP ? new Float64Array(n * 36) : null;

  xHist.set(ekf.x, 0);
  pEnHist[0] = ekf.P[0];
  pEnHist[1] = ekf.P[1];
  pEnHist[2] = ekf.P[6];
  pEnHist[3] = ekf.P[7];
  if (PHist) {
    PHist.set(ekf.P, 0);
  }

  for (let k = 1; k < n; k += 1) {
    ekf.predict(a2[k], w2[k], gapMask[k] === 1);
    const gi = gtAtStep[k];
    if (gi >= 0) {
      const ze = e1hz[gi];
      const zn = n1hz[gi];
      const zv = v1hz[gi];
      if (Number.isFinite(ze) && Number.isFinite(zn) && Number.isFinite(zv)) {
        ekf.update(ze, zn, zv, yaw1hz[gi]);
      }
    }
    const base6 = k * 6;
    xHist[base6] = ekf.x[0];
    xHist[base6 + 1] = ekf.x[1];
    xHist[base6 + 2] = ekf.x[2];
    xHist[base6 + 3] = ekf.x[3];
    xHist[base6 + 4] = ekf.x[4];
    xHist[base6 + 5] = ekf.x[5];

    const base4 = k * 4;
    pEnHist[base4] = ekf.P[0];
    pEnHist[base4 + 1] = ekf.P[1];
    pEnHist[base4 + 2] = ekf.P[6];
    pEnHist[base4 + 3] = ekf.P[7];

    if (PHist) {
      PHist.set(ekf.P, k * 36);
    }
  }

  const res = { x: xHist, pEn: pEnHist, P: PHist };
  setLruCache(openSky2dCache, cacheKey, res);
  return res;
}

/**
 * Replay 6-state 2D EKF across pre-roll, outage, and post-roll recovery.
 */
export function runScenario2D(driveData, ekf2dParams, openSkyCache, oStart, oEnd, preSteps, postSteps) {
  const prep = prepareDriveData(driveData);
  const normParams = normalizeEkf2dParams(ekf2dParams, { dt_sec: prep.dt });
  const ekf = new EKF2D6State(normParams);

  const preStart = Math.max(0, oStart - preSteps);
  const postEnd = Math.min(prep.nSteps, oEnd + postSteps);
  const totalN = postEnd - preStart;
  const preN = oStart - preStart;

  const xHist = new Float64Array(totalN * 6);
  const pEnHist = new Float64Array(totalN * 4);

  xHist.set(openSkyCache.x.subarray(preStart * 6, oStart * 6), 0);
  pEnHist.set(openSkyCache.pEn.subarray(preStart * 4, oStart * 4), 0);

  const initIdx = Math.max(0, oStart - 1);
  const i6 = initIdx * 6;
  ekf.reset(
    openSkyCache.x[i6],
    openSkyCache.x[i6 + 1],
    openSkyCache.x[i6 + 2],
    openSkyCache.x[i6 + 3],
    openSkyCache.x[i6 + 4],
    openSkyCache.x[i6 + 5],
    openSkyCache.P,
    initIdx * 36
  );

  const a2 = prep.a2;
  const w2 = prep.w2;
  const gapMask = prep.gapMask;
  const gtAtStep = prep.gtAtStep;
  const e1hz = prep.e1hz;
  const n1hz = prep.n1hz;
  const v1hz = prep.v1hz;
  const yaw1hz = prep.yaw1hz;

  for (let k = oStart; k < postEnd; k += 1) {
    ekf.predict(a2[k], w2[k], gapMask[k] === 1);
    if (k >= oEnd) {
      const gi = gtAtStep[k];
      if (gi >= 0) {
        const ze = e1hz[gi];
        const zn = n1hz[gi];
        const zv = v1hz[gi];
        if (Number.isFinite(ze) && Number.isFinite(zn) && Number.isFinite(zv)) {
          ekf.update(ze, zn, zv, yaw1hz[gi]);
        }
      }
    }
    const rel6 = (k - preStart) * 6;
    xHist[rel6] = ekf.x[0];
    xHist[rel6 + 1] = ekf.x[1];
    xHist[rel6 + 2] = ekf.x[2];
    xHist[rel6 + 3] = ekf.x[3];
    xHist[rel6 + 4] = ekf.x[4];
    xHist[rel6 + 5] = ekf.x[5];

    const rel4 = (k - preStart) * 4;
    pEnHist[rel4] = ekf.P[0];
    pEnHist[rel4 + 1] = ekf.P[1];
    pEnHist[rel4 + 2] = ekf.P[6];
    pEnHist[rel4 + 3] = ekf.P[7];
  }

  return {
    preStart,
    postEnd,
    outageStartRel: preN,
    outageEndRel: oEnd - preStart,
    recoveryStartRel: oEnd - preStart,
    totalN,
    x: xHist,
    pEn: pEnHist,
  };
}

function sigmaPos2d(pEnFlat, totalN) {
  const out = new Float64Array(totalN);
  for (let i = 0; i < totalN; i += 1) {
    const base = i * 4;
    const a = pEnFlat[base];
    const b = pEnFlat[base + 1];
    const d = pEnFlat[base + 3];
    const tr = a + d;
    const diff = a - d;
    const disc = Math.sqrt(Math.max(diff * diff + 4.0 * b * b, 0.0));
    const lamMax = 0.5 * (tr + disc);
    out[i] = Math.sqrt(Math.max(lamMax, 0.0));
  }
  return out;
}

function computeKf1dMetrics(prep, kfRes, oStart, oEnd) {
  const gtAtStep = prep.gtAtStep;
  const s1hz = prep.s1hz;
  const e1hz = prep.e1hz;
  const n1hz = prep.n1hz;
  const v1hz = prep.v1hz;
  const yaw1hz = prep.yaw1hz;
  const preStart = kfRes.preStart;
  const postEnd = kfRes.postEnd;

  const outK = [];
  for (let k = oStart; k < oEnd; k += 1) {
    if (gtAtStep[k] >= 0) outK.push(k);
  }
  const mCount = outK.length;
  const xOutS = new Float64Array(mCount);
  const sGt = new Float64Array(mCount);
  const eGt = new Float64Array(mCount);
  const nGt = new Float64Array(mCount);
  const psiGt = new Float64Array(mCount);
  const finitePsi = [];

  let pe1dSqSum = 0.0;
  let veSqSum = 0.0;
  let maxPe1d = 0.0;
  let covCount = 0;

  for (let i = 0; i < mCount; i += 1) {
    const k = outK[i];
    const gi = gtAtStep[k];
    const rel = k - preStart;
    const xs = kfRes.x[rel * 3];
    const xv = kfRes.x[rel * 3 + 1];
    const pss = kfRes.pDiag[rel * 3];

    xOutS[i] = xs;
    sGt[i] = s1hz[gi];
    eGt[i] = e1hz[gi];
    nGt[i] = n1hz[gi];
    psiGt[i] = yaw1hz[gi];
    if (Number.isFinite(yaw1hz[gi])) {
      finitePsi.push(yaw1hz[gi]);
    }

    const pe = Math.abs(xs - s1hz[gi]);
    const ve = Math.abs(xv - v1hz[gi]);
    const sStd = Math.sqrt(Math.max(pss, 0.0));

    pe1dSqSum += pe * pe;
    veSqSum += ve * ve;
    if (pe > maxPe1d) maxPe1d = pe;
    if (pe <= 3.0 * sStd) covCount += 1;
  }

  const [eEst, nEst] = prep.routeFull.xyAt(xOutS);
  const hasFinitePsi = finitePsi.length > 0;
  const medPsi = hasFinitePsi ? medianSortedCopy(finitePsi) : 0.0;

  let pos2dSqSum = 0.0;
  let maxPos2d = 0.0;
  let alongSqSum = 0.0;
  let crossSqSum = 0.0;

  for (let i = 0; i < mCount; i += 1) {
    const dE = eEst[i] - eGt[i];
    const dN = nEst[i] - nGt[i];
    const err2d = Math.hypot(dE, dN);
    pos2dSqSum += err2d * err2d;
    if (err2d > maxPos2d) maxPos2d = err2d;

    if (hasFinitePsi) {
      const psiSafe = Number.isFinite(psiGt[i]) ? psiGt[i] : medPsi;
      const c = Math.cos(psiSafe);
      const s = Math.sin(psiSafe);
      const along = dE * c + dN * s;
      const cross = -dE * s + dN * c;
      alongSqSum += along * along;
      crossSqSum += cross * cross;
    }
  }

  const pos2dRmse = Math.sqrt(pos2dSqSum / mCount);
  const alongRmse = hasFinitePsi ? Math.sqrt(alongSqSum / mCount) : pos2dRmse;
  const crossRmse = hasFinitePsi ? Math.sqrt(crossSqSum / mCount) : 0.0;

  const recGtLocal = [];
  for (let k = oEnd; k < postEnd; k += 1) {
    if (gtAtStep[k] >= 0) recGtLocal.push(k - oEnd);
  }
  const recErrsAt = (secIdx) => {
    if (recGtLocal.length === 0) return [0.0, 0.0];
    const pick = recGtLocal[Math.min(secIdx, recGtLocal.length - 1)];
    const sR = kfRes.x[(kfRes.recoveryStartRel + pick) * 3];
    const [er, nr] = prep.routeFull.xyAt(sR);
    const giR = gtAtStep[oEnd + pick];
    return [
      Math.abs(sR - s1hz[giR]),
      Math.hypot(er - e1hz[giR], nr - n1hz[giR]),
    ];
  };

  const [rec5_1d, rec5_2d] = recErrsAt(5);
  const [rec15_1d, rec15_2d] = recErrsAt(15);

  return {
    ba_entry_mps2: kfRes.x[kfRes.outageStartRel * 3 + 2],
    velocity_rmse_mps: Math.sqrt(veSqSum / mCount),
    pos_1d_rmse_m: Math.sqrt(pe1dSqSum / mCount),
    max_pos_1d_err_m: maxPe1d,
    pos_2d_rmse_m: pos2dRmse,
    along_track_rmse_m: alongRmse,
    cross_track_rmse_m: crossRmse,
    max_pos_2d_err_m: maxPos2d,
    max_pos_err_m: maxPos2d,
    pos_1d_3sigma_cov_pct: (covCount / mCount) * 100.0,
    rec_5s_pos_1d_err_m: rec5_1d,
    rec_15s_pos_1d_err_m: rec15_1d,
    rec_5s_pos_2d_err_m: rec5_2d,
    rec_15s_pos_2d_err_m: rec15_2d,
  };
}

function computeEkf2dMetrics(prep, ekfRes, oStart, oEnd) {
  const gtAtStep = prep.gtAtStep;
  const e1hz = prep.e1hz;
  const n1hz = prep.n1hz;
  const v1hz = prep.v1hz;
  const yaw1hz = prep.yaw1hz;
  const preStart = ekfRes.preStart;
  const postEnd = ekfRes.postEnd;

  const outK = [];
  for (let k = oStart; k < oEnd; k += 1) {
    if (gtAtStep[k] >= 0) outK.push(k);
  }
  const mCount = outK.length;

  let pos2dSqSum = 0.0;
  let veSqSum = 0.0;
  let alongSqSum = 0.0;
  let crossSqSum = 0.0;
  let yawSqSum = 0.0;
  let yawCount = 0;
  let maxPos2d = 0.0;
  let covCount = 0;

  for (let i = 0; i < mCount; i += 1) {
    const k = outK[i];
    const gi = gtAtStep[k];
    const rel = k - preStart;
    const rel6 = rel * 6;
    const rel4 = rel * 4;

    const xe = ekfRes.x[rel6];
    const xn = ekfRes.x[rel6 + 1];
    const xv = ekfRes.x[rel6 + 2];
    const xpsi = ekfRes.x[rel6 + 3];

    const dE = xe - e1hz[gi];
    const dN = xn - n1hz[gi];
    const err2d = Math.hypot(dE, dN);
    const ve = Math.abs(xv - v1hz[gi]);

    pos2dSqSum += err2d * err2d;
    veSqSum += ve * ve;
    if (err2d > maxPos2d) maxPos2d = err2d;

    const psiGt = yaw1hz[gi];
    const psiFinite = Number.isFinite(psiGt);
    const psiSafe = psiFinite ? psiGt : xpsi;
    const c = Math.cos(psiSafe);
    const s = Math.sin(psiSafe);
    const along = dE * c + dN * s;
    const cross = -dE * s + dN * c;
    alongSqSum += along * along;
    crossSqSum += cross * cross;

    if (psiFinite) {
      const yawErrDeg = Math.abs(wrapAngle(xpsi - psiGt)) * RAD_TO_DEG;
      yawSqSum += yawErrDeg * yawErrDeg;
      yawCount += 1;
    }

    const p00 = Math.max(ekfRes.pEn[rel4], 1e-9);
    const p01 = ekfRes.pEn[rel4 + 1];
    const p11 = Math.max(ekfRes.pEn[rel4 + 3], 1e-9);
    const det = Math.max(p00 * p11 - p01 * p01, 1e-12);
    const m2 = (p11 * dE * dE - 2.0 * p01 * dE * dN + p00 * dN * dN) / det;
    const mDist = Math.sqrt(Math.max(m2, 0.0));
    if (mDist <= 3.0) covCount += 1;
  }

  const recGtLocal = [];
  for (let k = oEnd; k < postEnd; k += 1) {
    if (gtAtStep[k] >= 0) recGtLocal.push(k - oEnd);
  }
  const recErrAt = (secIdx) => {
    if (recGtLocal.length === 0) return 0.0;
    const pick = recGtLocal[Math.min(secIdx, recGtLocal.length - 1)];
    const rx = (ekfRes.recoveryStartRel + pick) * 6;
    const giR = gtAtStep[oEnd + pick];
    return Math.hypot(ekfRes.x[rx] - e1hz[giR], ekfRes.x[rx + 1] - n1hz[giR]);
  };

  return {
    ba_entry_mps2: ekfRes.x[ekfRes.outageStartRel * 6 + 4],
    bg_entry_rps: ekfRes.x[ekfRes.outageStartRel * 6 + 5],
    velocity_rmse_mps: Math.sqrt(veSqSum / mCount),
    heading_rmse_deg: yawCount > 0 ? Math.sqrt(yawSqSum / yawCount) : 0.0,
    pos_2d_rmse_m: Math.sqrt(pos2dSqSum / mCount),
    along_track_rmse_m: Math.sqrt(alongSqSum / mCount),
    cross_track_rmse_m: Math.sqrt(crossSqSum / mCount),
    max_pos_2d_err_m: maxPos2d,
    pos_2d_3sigma_cov_pct: (covCount / mCount) * 100.0,
    rec_5s_pos_2d_err_m: recErrAt(5),
    rec_15s_pos_2d_err_m: recErrAt(15),
  };
}

/**
 * Run both filters on a v2.0 drive + scenarioEntry + parameter overrides,
 * producing an exact v1.0-compatible scenario bundle + computeMs timing.
 */
export function simulateScenario(driveData, scenarioEntry, params, defaults) {
  const tPerfStart = typeof performance !== "undefined" ? performance.now() : Date.now();
  const prep = prepareDriveData(driveData);

  const dt = Number(defaults?.dt_sec ?? prep.dt ?? 0.02);
  const rateHz = Number(defaults?.rate_hz ?? driveData.rate_hz ?? 50);
  const preRollSec = Number(scenarioEntry.pre_roll_sec ?? defaults?.pre_roll_sec ?? 45);
  const postRollSec = Number(scenarioEntry.post_roll_sec ?? defaults?.post_roll_sec ?? 30);
  const preSteps = Math.round(preRollSec / dt);
  const postSteps = Math.round(postRollSec / dt);

  const oStart = scenarioEntry.o_start | 0;
  const oEnd = scenarioEntry.o_end | 0;
  const t0 = Number(scenarioEntry.t0_sec);
  const dur = Number(scenarioEntry.duration_sec);

  const kfParams = normalizeKf1dParams(params?.kf1d ?? params?.kf_1d, defaults);
  const ekfParams = normalizeEkf2dParams(params?.ekf2d ?? params?.ekf_2d, defaults);

  const cache1d = runOpenSky1D(driveData, kfParams, true);
  const cache2d = runOpenSky2D(driveData, ekfParams, true);

  const kfRes = runScenario1D(driveData, kfParams, cache1d, oStart, oEnd, preSteps, postSteps);
  const ekfRes = runScenario2D(driveData, ekfParams, cache2d, oStart, oEnd, preSteps, postSteps);

  const preStart = ekfRes.preStart;
  const postEnd = ekfRes.postEnd;
  const nSamples = ekfRes.totalN;

  const tRel = new Float64Array(nSamples);
  const gtE50 = new Float64Array(nSamples);
  const gtN50 = new Float64Array(nSamples);
  const gtS50 = new Float64Array(nSamples);
  const gtV50 = new Float64Array(nSamples);

  const t1hz = prep.t1hz;
  const s1hz = prep.s1hz;
  const e1hz = prep.e1hz;
  const n1hz = prep.n1hz;
  const v1hz = prep.v1hz;
  const nGt = prep.nGt;

  let jHi = 0;
  for (let i = 0; i < nSamples; i += 1) {
    const tWin = (preStart + i) * dt;
    tRel[i] = tWin - t0;

    if (tWin <= t1hz[0]) {
      gtE50[i] = e1hz[0];
      gtN50[i] = n1hz[0];
      gtS50[i] = s1hz[0];
      gtV50[i] = v1hz[0];
    } else if (tWin >= t1hz[nGt - 1]) {
      const last = nGt - 1;
      gtE50[i] = e1hz[last];
      gtN50[i] = n1hz[last];
      gtS50[i] = s1hz[last];
      gtV50[i] = v1hz[last];
    } else {
      while (jHi < nGt - 1 && t1hz[jHi] < tWin) {
        jHi += 1;
      }
      const jLo = Math.max(0, jHi - 1);
      const dtGt = t1hz[jHi] - t1hz[jLo];
      const frac = dtGt > 0 ? (tWin - t1hz[jLo]) / dtGt : 0;
      gtE50[i] = e1hz[jLo] + frac * (e1hz[jHi] - e1hz[jLo]);
      gtN50[i] = n1hz[jLo] + frac * (n1hz[jHi] - n1hz[jLo]);
      gtS50[i] = s1hz[jLo] + frac * (s1hz[jHi] - s1hz[jLo]);
      gtV50[i] = v1hz[jLo] + frac * (v1hz[jHi] - v1hz[jLo]);
    }
  }

  // Extract 1D KF 50 Hz arrays
  const kfS50 = new Float64Array(nSamples);
  const kfV50 = new Float64Array(nSamples);
  const kfSigma50 = new Float64Array(nSamples);
  let kfSMin = Infinity;
  let kfSMax = -Infinity;
  for (let i = 0; i < nSamples; i += 1) {
    const sVal = kfRes.x[i * 3];
    kfS50[i] = sVal;
    kfV50[i] = kfRes.x[i * 3 + 1];
    kfSigma50[i] = Math.sqrt(Math.max(kfRes.pDiag[i * 3], 0.0));
    if (sVal < kfSMin) kfSMin = sVal;
    if (sVal > kfSMax) kfSMax = sVal;
  }

  const [kfE50, kfN50] = prep.routeFull.xyAt(kfS50);
  const kfErr50 = new Float64Array(nSamples);
  for (let i = 0; i < nSamples; i += 1) {
    kfErr50[i] = Math.hypot(kfE50[i] - gtE50[i], kfN50[i] - gtN50[i]);
  }

  // Extract EKF 2D 50 Hz arrays
  const ekfE50 = new Float64Array(nSamples);
  const ekfN50 = new Float64Array(nSamples);
  const ekfV50 = new Float64Array(nSamples);
  const ekfPsi50 = new Float64Array(nSamples);
  const ekfErr50 = new Float64Array(nSamples);
  const ekfSigma50 = sigmaPos2d(ekfRes.pEn, nSamples);
  for (let i = 0; i < nSamples; i += 1) {
    const b6 = i * 6;
    const ee = ekfRes.x[b6];
    const en = ekfRes.x[b6 + 1];
    ekfE50[i] = ee;
    ekfN50[i] = en;
    ekfV50[i] = ekfRes.x[b6 + 2];
    ekfPsi50[i] = ekfRes.x[b6 + 3];
    ekfErr50[i] = Math.hypot(ee - gtE50[i], en - gtN50[i]);
  }

  // Route slice matching Python export.py lines 335-351
  const tSliceLo = Math.max(0.0, t0 - preRollSec - 15.0);
  const tSliceHi = t0 + dur + postRollSec + 15.0;
  const sNeedHi = kfSMax + 200.0;
  const sNeedLo = kfSMin - 50.0;

  let iLo = searchSortedLeft(t1hz, tSliceLo);
  while (iLo > 0 && s1hz[iLo] > sNeedLo) {
    iLo -= 1;
  }
  const iHiT = searchSortedRight(t1hz, tSliceHi);
  const iHiS = searchSortedRight(s1hz, sNeedHi);
  const iHi = Math.min(nGt, Math.max(iHiT, iHiS, iLo + 2));

  const routeSlice = new RoutePolyline(
    s1hz.subarray(iLo, iHi),
    e1hz.subarray(iLo, iHi),
    n1hz.subarray(iLo, iHi)
  );
  const routeS = routeSlice.s_m;
  const routeE = routeSlice.e_m;
  const routeN = routeSlice.n_m;

  const sEntryM = s1hz[prep.gtAtStep[oStart]];
  const sExitM = s1hz[prep.gtAtStep[oEnd]];

  // Out-of-tunnel native 1 Hz GPS fixes inside [preStart, postEnd)
  const gpsTRel = [];
  const gpsEM = [];
  const gpsNM = [];
  const gridIdx = prep.gridIdx;
  for (let j = 0; j < nGt; j += 1) {
    const k = gridIdx[j];
    if (k < preStart) continue;
    if (k >= postEnd) break;
    if (oStart <= k && k < oEnd) continue;
    const tr = k * dt - t0;
    if (tr >= 0.0 && tr < dur) continue;
    gpsTRel.push(tr);
    gpsEM.push(e1hz[j]);
    gpsNM.push(n1hz[j]);
  }

  // Tunnel exit callout (200 m before exit, or 25% of tunnel length if < 800 m)
  const tunnelLenM = sExitM - sEntryM;
  const dBefore = Math.min(200.0, 0.25 * tunnelLenM);
  const sTriggerM = sExitM - dBefore;
  const [eTrig, nTrig] = prep.routeFull.xyAt(sTriggerM);

  const outGtEnd = oEnd - preStart + 1;
  const tGtRel = firstCrossingTime(
    tRel.subarray(kfRes.outageStartRel, outGtEnd),
    gtS50.subarray(kfRes.outageStartRel, outGtEnd),
    sTriggerM
  );

  // Strictly GPS-denied outage samples [oStart, oEnd) and tunnel-corridor polyline
  const tunS = [];
  const tunE = [];
  const tunN = [];
  for (let i = 0; i < routeS.length; i += 1) {
    if (routeS[i] >= sEntryM - 50.0 && routeS[i] <= sExitM + 50.0) {
      tunS.push(routeS[i]);
      tunE.push(routeE[i]);
      tunN.push(routeN[i]);
    }
  }
  const tunnelPoly = tunS.length >= 2 ? new RoutePolyline(tunS, tunE, tunN) : routeSlice;

  const calloutFor = (tArr, sArr, errArr) => {
    const tEst = firstCrossingTime(tArr, sArr, sTriggerM);
    if (tEst === null || tGtRel === null) return null;
    return {
      t_est_rel: tEst,
      timing_err_sec: tEst - tGtRel,
      pos_err_at_callout_m: interp1Sorted(tEst, tRel, errArr),
    };
  };

  const inOutStart = kfRes.outageStartRel;
  const inOutEnd = kfRes.outageEndRel;
  const kf1dCallout = calloutFor(
    tRel.subarray(inOutStart, inOutEnd),
    kfS50.subarray(inOutStart, inOutEnd),
    kfErr50
  );
  const ekfSProjDur = tunnelPoly.projectS(
    ekfE50.subarray(inOutStart, inOutEnd),
    ekfN50.subarray(inOutStart, inOutEnd)
  );
  const ekf2dCallout = calloutFor(
    tRel.subarray(inOutStart, inOutEnd),
    ekfSProjDur,
    ekfErr50
  );

  const kf1dMetrics = computeKf1dMetrics(prep, kfRes, oStart, oEnd);
  const ekf2dMetrics = computeEkf2dMetrics(prep, ekfRes, oStart, oEnd);

  const bundle = {
    schema_version: "1.0",
    scenario: {
      id: scenarioEntry.id,
      route_id: scenarioEntry.route_id,
      drive_id: scenarioEntry.drive_id || driveData.drive_id,
      split: scenarioEntry.split || driveData.split,
      t0_sec: t0,
      duration_sec: dur,
      pre_roll_sec: preRollSec,
      post_roll_sec: postRollSec,
      tags: Array.isArray(scenarioEntry.tags) ? [...scenarioEntry.tags] : [],
      properties: {
        length_m: Number(scenarioEntry.properties?.length_m ?? tunnelLenM),
        mean_speed_mps: Number(scenarioEntry.properties?.mean_speed_mps ?? 0),
        heading_span_deg: Number(scenarioEntry.properties?.heading_span_deg ?? 0),
        max_abs_grade_pct: Number(scenarioEntry.properties?.max_abs_grade_pct ?? 0),
      },
    },
    time: {
      rate_hz: rateHz,
      t_start_rel: tRel[0],
      n_samples: nSamples,
    },
    route: {
      s_m: routeS,
      e_m: routeE,
      n_m: routeN,
      s_entry_m: sEntryM,
      s_exit_m: sExitM,
    },
    gt: {
      e_m: gtE50,
      n_m: gtN50,
      s_m: gtS50,
      v_mps: gtV50,
    },
    sensors: {
      a_long_mps2: prep.a2.subarray(preStart, postEnd),
      w_yaw_rps: prep.w2.subarray(preStart, postEnd),
    },
    gps_fixes: {
      t_rel: gpsTRel,
      e_m: gpsEM,
      n_m: gpsNM,
    },
    callout: {
      distance_before_exit_m: dBefore,
      s_trigger_m: sTriggerM,
      e_m: eTrig,
      n_m: nTrig,
      t_gt_rel: tGtRel,
      kf1d: kf1dCallout,
      ekf2d: ekf2dCallout,
    },
    estimators: {
      kf1d: {
        label: "1D KF",
        e_m: kfE50,
        n_m: kfN50,
        s_m: kfS50,
        v_mps: kfV50,
        sigma_pos_m: kfSigma50,
        err_m: kfErr50,
      },
      ekf2d: {
        label: "EKF 2D",
        e_m: ekfE50,
        n_m: ekfN50,
        v_mps: ekfV50,
        heading_rad: ekfPsi50,
        sigma_pos_m: ekfSigma50,
        err_m: ekfErr50,
      },
    },
    metrics: {
      kf1d: kf1dMetrics,
      ekf2d: ekf2dMetrics,
    },
  };

  const tPerfEnd = typeof performance !== "undefined" ? performance.now() : Date.now();
  return { bundle, computeMs: tPerfEnd - tPerfStart };
}
