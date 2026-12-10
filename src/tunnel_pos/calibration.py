"""Pre-tunnel IMU axis calibration for 1D KF and 6-state 2D EKF."""

from __future__ import annotations

import math
from typing import Any

import numpy as np
import pandas as pd

from .io_sync import wrap_angle


def calibrate_axes_1d(
    df: pd.DataFrame,
    cal_sec: float = 45.0,
    dt: float = 0.02,
) -> tuple[np.ndarray, dict[str, Any]]:
    """
    Estimate static gravity g_vec and horizontal forward axis f_hat from the first moving
    `cal_sec` window, returning (a_long_1d_float32, info_dict) without mutating `df`.
    """
    win_n = int(round(cal_sec / dt))
    acc_all = df[["accel_x", "accel_y", "accel_z"]].to_numpy(dtype=np.float64)

    g_vec = np.nanmean(acc_all[:win_n], axis=0)
    g_hat = g_vec / max(np.linalg.norm(g_vec), 1e-6)
    a_lin = acc_all - g_vec
    a_horiz = a_lin - np.outer(a_lin @ g_hat, g_hat)

    gt_idx = np.flatnonzero(df["has_gt_fix"].to_numpy())
    t_1hz = df["t_sec"].to_numpy()[gt_idx]
    v_1hz = df["gt_speed_mps"].to_numpy(dtype=np.float64)[gt_idx]

    dv_1hz = np.diff(v_1hz) / np.maximum(np.diff(t_1hz), 1e-6)
    a_horiz_1hz = np.array([a_horiz[gt_idx[j] : gt_idx[j + 1]].mean(axis=0) for j in range(len(gt_idx) - 1)])

    win_1hz = int(round(cal_sec))
    start_j = 0
    for j in range(0, max(1, len(dv_1hz) - win_1hz), max(1, win_1hz // 2)):
        if np.std(v_1hz[j : j + win_1hz]) > 1.5:
            start_j = j
            break

    a_h_win = a_horiz_1hz[start_j : start_j + win_1hz]
    dv_win = dv_1hz[start_j : start_j + win_1hz]

    f_raw = (a_h_win * dv_win[:, None]).mean(axis=0)
    f_raw = f_raw - np.dot(f_raw, g_hat) * g_hat
    if np.linalg.norm(f_raw) < 1e-6:
        _, _, vh = np.linalg.svd(a_h_win, full_matrices=False)
        f_raw = vh[0] - np.dot(vh[0], g_hat) * g_hat
    f_hat = f_raw / np.linalg.norm(f_raw)

    a_long = a_lin @ f_hat
    a_long_win_1hz = a_h_win @ f_hat
    corr = float(np.corrcoef(a_long_win_1hz, dv_win)[0, 1]) if np.std(dv_win) > 1e-4 else 0.0
    if corr < 0:
        a_long = -a_long
        corr = -corr

    info = {
        "g_norm": round(float(np.linalg.norm(g_vec)), 3),
        "a_long_dv_1hz_corr": round(corr, 3),
    }
    return a_long.astype(np.float32), info


def calibrate_axes_2d(
    df: pd.DataFrame,
    cal_max_sec: float = 120.0,
    dt: float = 0.02,
) -> tuple[np.ndarray, np.ndarray, dict[str, Any]]:
    """
    Pre-tunnel causal calibration of g0_vec, vertical w_yaw, and Procrustes a_long.
    Returns (a_long_2d_float32, w_yaw_2d_float32, info_dict) without mutating `df`.
    """
    acc_all = df[["accel_x", "accel_y", "accel_z"]].to_numpy(dtype=np.float64)
    gyr_all = df[["gyro_x", "gyro_y", "gyro_z"]].to_numpy(dtype=np.float64)
    t_all = df["t_sec"].to_numpy(dtype=np.float64)

    g_win = int(min(len(df), round(45.0 / dt)))
    gyr_mag_45 = np.linalg.norm(gyr_all[:g_win] - np.median(gyr_all[:g_win], axis=0), axis=1)
    calm_45 = gyr_mag_45 < 0.05
    g0_vec = np.mean(acc_all[:g_win][calm_45], axis=0) if calm_45.sum() >= 100 else np.mean(acc_all[:g_win], axis=0)
    g0_norm = float(np.linalg.norm(g0_vec))
    g0_hat = g0_vec / max(g0_norm, 1e-6)

    w_yaw_all = gyr_all @ g0_hat

    ref_v = np.array([1.0, 0.0, 0.0]) if abs(g0_hat[0]) < 0.8 else np.array([0.0, 1.0, 0.0])
    e1 = ref_v - np.dot(ref_v, g0_hat) * g0_hat
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(g0_hat, e1)
    e2 /= np.linalg.norm(e2)

    gt_idx = np.flatnonzero(df["has_gt_fix"].to_numpy())
    gt_idx_cal = gt_idx[t_all[gt_idx] <= cal_max_sec]
    if len(gt_idx_cal) < 30:
        gt_idx_cal = gt_idx[:min(len(gt_idx), 120)]

    t_1hz = t_all[gt_idx_cal]
    v_1hz = df["gt_speed_mps"].to_numpy(dtype=np.float64)[gt_idx_cal]
    yaw_1hz = df["gt_yaw_rad"].to_numpy(dtype=np.float64)[gt_idx_cal]

    if np.std(v_1hz) < 1.5 and len(gt_idx) > len(gt_idx_cal):
        for end_k in range(len(gt_idx_cal) + 15, len(gt_idx), 15):
            if np.std(df["gt_speed_mps"].to_numpy(dtype=np.float64)[gt_idx[:end_k]]) > 1.5:
                gt_idx_cal = gt_idx[:end_k]
                t_1hz = t_all[gt_idx_cal]
                v_1hz = df["gt_speed_mps"].to_numpy(dtype=np.float64)[gt_idx_cal]
                yaw_1hz = df["gt_yaw_rad"].to_numpy(dtype=np.float64)[gt_idx_cal]
                break

    dt_1hz = np.maximum(np.diff(t_1hz), 1e-6)
    dv_1hz = np.diff(v_1hz) / dt_1hz
    dpsi_1hz = wrap_angle(np.diff(yaw_1hz)) / dt_1hz
    v_mid_1hz = 0.5 * (v_1hz[:-1] + v_1hz[1:])

    a_lin = acc_all - g0_vec
    a_h_1hz = np.array([a_lin[gt_idx_cal[j] : gt_idx_cal[j + 1]].mean(axis=0) for j in range(len(gt_idx_cal) - 1)])
    wy_raw_1hz = np.array([w_yaw_all[gt_idx_cal[j] : gt_idx_cal[j + 1]].mean() for j in range(len(gt_idx_cal) - 1)])

    mov_y = (v_mid_1hz >= 2.0) & np.isfinite(dpsi_1hz)
    yaw_corr = (
        float(np.corrcoef(wy_raw_1hz[mov_y], dpsi_1hz[mov_y])[0, 1])
        if mov_y.sum() > 10 and np.std(dpsi_1hz[mov_y]) > 1e-4
        else 1.0
    )
    yaw_sign = -1.0 if yaw_corr < 0.0 else 1.0
    w_yaw_all = yaw_sign * w_yaw_all
    wy_raw_1hz = yaw_sign * wy_raw_1hz
    yaw_corr = abs(yaw_corr)

    bg_cal_est = float(np.median(wy_raw_1hz[mov_y] - dpsi_1hz[mov_y])) if mov_y.sum() > 5 else 0.0
    a_lat_ref_1hz = v_mid_1hz * (wy_raw_1hz - bg_cal_est)

    p = a_h_1hz @ e1
    q = a_h_1hz @ e2
    mov = v_mid_1hz >= 1.5
    if mov.sum() < 15:
        mov = np.ones_like(v_mid_1hz, dtype=bool)

    p_c = p[mov] - np.mean(p[mov])
    q_c = q[mov] - np.mean(q[mov])
    c_c = dv_1hz[mov] - np.mean(dv_1hz[mov])
    d_c = a_lat_ref_1hz[mov] - np.mean(a_lat_ref_1hz[mov])

    alpha = math.atan2(float(np.sum(q_c * c_c - p_c * d_c)), float(np.sum(p_c * c_c + q_c * d_c)))
    f_hat = math.cos(alpha) * e1 + math.sin(alpha) * e2
    f_hat /= np.linalg.norm(f_hat)
    l_hat = np.cross(g0_hat, f_hat)
    l_hat /= np.linalg.norm(l_hat)

    fwd_corr = float(np.corrcoef(a_h_1hz[mov] @ f_hat, dv_1hz[mov])[0, 1]) if np.std(dv_1hz[mov]) > 1e-4 else 0.0
    lat_corr = (
        float(np.corrcoef(a_h_1hz[mov] @ l_hat, a_lat_ref_1hz[mov])[0, 1])
        if np.std(a_lat_ref_1hz[mov]) > 1e-4
        else 0.0
    )

    a_long_2d = (a_lin @ f_hat).astype(np.float32)
    w_yaw_2d = w_yaw_all.astype(np.float32)

    info = {
        "g0_norm": round(g0_norm, 3),
        "cal_used_sec": round(float(t_1hz[-1]), 1),
        "fwd_1hz_corr": round(fwd_corr, 3),
        "lat_1hz_corr": round(lat_corr, 3),
        "yaw_rate_1hz_corr": round(yaw_corr, 3),
        "bg_cal_ref_rps": round(bg_cal_est, 5),
    }
    return a_long_2d, w_yaw_2d, info
