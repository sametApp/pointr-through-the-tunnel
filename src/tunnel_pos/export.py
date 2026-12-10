"""Metrics, exit callout, .js bundle export, validation, and Kaggle parity checks."""

from __future__ import annotations

import copy
import json
import math
from pathlib import Path
from typing import Any

import numpy as np
import pandas as pd

from .calibration import calibrate_axes_1d, calibrate_axes_2d
from .corridors import (
    RoutePolyline,
    ScenarioSpec,
    describe_window,
    extract_clean_corridors,
    plan_scenarios,
)
from .ekf2d import EKF2D6State, run_open_sky_2d, run_scenario_2d
from .io_sync import (
    discover_drives,
    load_and_sync_drive_50hz,
    load_config,
    load_tags,
    wrap_angle,
)
from .kf1d import LeanKF1D, run_open_sky_1d, run_scenario_1d

_CITY_NAMES = {
    "MTV": "Mountain View",
    "SJC": "San Jose",
    "LAX": "Los Angeles",
}

_JS_HEADER = "window.__TUNNEL_DATA__ = window.__TUNNEL_DATA__ || { index: null, scenarios: {} };"
_JS_HEADER_V2 = "window.__TUNNEL_DATA__ = window.__TUNNEL_DATA__ || { index: null, drives: {}, scenarios: {} };"


def make_scenario_id(route_id: str, t0: float, dur: int) -> str:
    return f"{route_id}__t{int(round(t0)):04d}__d{int(dur):03d}"


def format_route_label(route_id: str) -> str:
    """Format e.g. '2021-03-16-US-MTV-3' -> 'Mountain View · 2021-03-16 (MTV-3)'."""
    parts = route_id.split("-")
    if len(parts) >= 6:
        date_str = "-".join(parts[:3])
        city_code = parts[4]
        num = "-".join(parts[5:])
        city = _CITY_NAMES.get(city_code, city_code)
        return f"{city} · {date_str} ({city_code}-{num})"
    return route_id


def format_scenario_label(dur: int, tags: list[str]) -> str:
    """Format e.g. (60, ['gentle_curve', 'flat']) -> '60 s · Gentle Curve · Flat'."""
    pretty = [t.replace("_", " ").title() for t in tags[:2]]
    if pretty:
        return f"{int(dur)} s · " + " · ".join(pretty)
    return f"{int(dur)} s · Custom"


def mahalanobis_2d(dE: np.ndarray, dN: np.ndarray, P_en: np.ndarray) -> np.ndarray:
    """Compute 2D Mahalanobis distance sqrt(e^T P_en^-1 e) for each step."""
    out = np.zeros(len(dE), dtype=np.float64)
    for i in range(len(dE)):
        p00 = max(float(P_en[i, 0, 0]), 1e-9)
        p11 = max(float(P_en[i, 1, 1]), 1e-9)
        p01 = float(P_en[i, 0, 1])
        det = max(p00 * p11 - p01 * p01, 1e-12)
        e0, e1 = float(dE[i]), float(dN[i])
        m2 = (p11 * e0 * e0 - 2.0 * p01 * e0 * e1 + p00 * e1 * e1) / det
        out[i] = math.sqrt(max(m2, 0.0))
    return out


def _sigma_pos_2d(p_en: np.ndarray) -> np.ndarray:
    """Compute sqrt(lambda_max(P_EN)) for 2x2 position covariance sequence."""
    a = p_en[:, 0, 0]
    b = p_en[:, 0, 1]
    d = p_en[:, 1, 1]
    tr = a + d
    diff = a - d
    disc = np.sqrt(np.maximum(diff * diff + 4.0 * b * b, 0.0))
    lam_max = 0.5 * (tr + disc)
    return np.sqrt(np.maximum(lam_max, 0.0))


def _first_crossing_time(t_arr: np.ndarray, val_arr: np.ndarray, threshold: float) -> float | None:
    """Return linearly interpolated first time where val_arr >= threshold, or None."""
    hits = np.flatnonzero(val_arr >= threshold)
    if len(hits) == 0:
        return None
    i = int(hits[0])
    if i == 0:
        return float(t_arr[0])
    v0 = float(val_arr[i - 1])
    v1 = float(val_arr[i])
    if v1 > v0:
        frac = (threshold - v0) / (v1 - v0)
        return float(t_arr[i - 1] + frac * (t_arr[i] - t_arr[i - 1]))
    return float(t_arr[i])


def _make_kf1d(cfg: dict[str, Any]) -> LeanKF1D:
    k_cfg = cfg["kf_1d"]
    dt = float(cfg["synchronizer"]["dt_sec"])
    return LeanKF1D(
        q_accel=k_cfg["q_accel"],
        q_bias=k_cfg["q_bias"],
        r_pos_std=k_cfg["r_pos_std_m"],
        r_vel_std=k_cfg["r_vel_std_mps"],
        dt=dt,
        p0_diag=k_cfg["p0_diag"],
        imu_gap_cov_scale=k_cfg["imu_gap_cov_scale"],
    )


def _make_ekf2d(cfg: dict[str, Any]) -> EKF2D6State:
    e_cfg = cfg["ekf_2d"]
    dt = float(cfg["synchronizer"]["dt_sec"])
    return EKF2D6State(
        q_accel=e_cfg["q_accel"],
        q_gyro=e_cfg["q_gyro"],
        q_ba=e_cfg["q_ba"],
        q_bg=e_cfg["q_bg"],
        r_pos_std=e_cfg["r_pos_std_m"],
        r_vel_std=e_cfg["r_vel_std_mps"],
        r_yaw_std_deg=e_cfg["r_yaw_std_deg"],
        yaw_min_speed=e_cfg["yaw_update_min_speed_mps"],
        dt=dt,
        p0_diag=e_cfg["p0_diag"],
        imu_gap_cov_scale=e_cfg["imu_gap_cov_scale"],
    )


def compute_ekf2d_metrics(
    df: pd.DataFrame,
    ekf_res: dict[str, Any],
    o_start: int,
    o_end: int,
) -> dict[str, float]:
    """Compute native 1 Hz outage and recovery metrics for 6-state 2D EKF."""
    gt_flag = df["has_gt_fix"].to_numpy()
    gt_e_full = df["gt_e_m"].to_numpy()
    gt_n_full = df["gt_n_m"].to_numpy()
    gt_v_full = df["gt_speed_mps"].to_numpy(dtype=np.float64)
    gt_yaw_full = df["gt_yaw_rad"].to_numpy()

    sl_out = ekf_res["outage_slice"]
    sl_rec = ekf_res["recovery_slice"]
    m_out = gt_flag[o_start:o_end]

    e_gt = gt_e_full[o_start:o_end][m_out]
    n_gt = gt_n_full[o_start:o_end][m_out]
    v_gt = gt_v_full[o_start:o_end][m_out]
    psi_gt = gt_yaw_full[o_start:o_end][m_out]

    x_out = ekf_res["x"][sl_out][m_out]
    p_en_out = ekf_res["p_en"][sl_out][m_out]

    dE = x_out[:, 0] - e_gt
    dN = x_out[:, 1] - n_gt
    pos_2d_err = np.hypot(dE, dN)
    ve = np.abs(x_out[:, 2] - v_gt)

    valid_psi = np.isfinite(psi_gt)
    psi_safe = np.where(valid_psi, psi_gt, x_out[:, 3])
    along_err = dE * np.cos(psi_safe) + dN * np.sin(psi_safe)
    cross_err = -dE * np.sin(psi_safe) + dN * np.cos(psi_safe)
    yaw_err_deg = np.degrees(np.abs(wrap_angle(x_out[:, 3] - psi_gt)))
    heading_rmse_deg = float(np.sqrt(np.mean(yaw_err_deg[valid_psi] ** 2))) if valid_psi.any() else 0.0

    m_dist = mahalanobis_2d(dE, dN, p_en_out)
    cov_3sig_2d = float(np.mean(m_dist <= 3.0) * 100.0)

    rec_gt_local = np.flatnonzero(gt_flag[o_end : ekf_res["post_end"]])

    def rec_err_at(sec_idx: int) -> float:
        if len(rec_gt_local) == 0:
            return 0.0
        pick = int(rec_gt_local[min(sec_idx, len(rec_gt_local) - 1)])
        rx = ekf_res["x"][sl_rec.start + pick]
        return float(math.hypot(rx[0] - gt_e_full[o_end + pick], rx[1] - gt_n_full[o_end + pick]))

    return {
        "ba_entry_mps2": float(ekf_res["x"][sl_out.start, 4]),
        "bg_entry_rps": float(ekf_res["x"][sl_out.start, 5]),
        "velocity_rmse_mps": float(np.sqrt(np.mean(ve ** 2))),
        "heading_rmse_deg": heading_rmse_deg,
        "pos_2d_rmse_m": float(np.sqrt(np.mean(pos_2d_err ** 2))),
        "along_track_rmse_m": float(np.sqrt(np.mean(along_err ** 2))),
        "cross_track_rmse_m": float(np.sqrt(np.mean(cross_err ** 2))),
        "max_pos_2d_err_m": float(np.max(pos_2d_err)),
        "pos_2d_3sigma_cov_pct": cov_3sig_2d,
        "rec_5s_pos_2d_err_m": rec_err_at(5),
        "rec_15s_pos_2d_err_m": rec_err_at(15),
    }


def compute_kf1d_metrics(
    df: pd.DataFrame,
    kf_res: dict[str, Any],
    route: RoutePolyline,
    o_start: int,
    o_end: int,
) -> dict[str, float]:
    """Compute native 1 Hz and lifted 2D outage/recovery metrics for 1D KF."""
    gt_flag = df["has_gt_fix"].to_numpy()
    gt_s_full = df["gt_s_m"].to_numpy()
    gt_e_full = df["gt_e_m"].to_numpy()
    gt_n_full = df["gt_n_m"].to_numpy()
    gt_v_full = df["gt_speed_mps"].to_numpy(dtype=np.float64)
    gt_yaw_full = df["gt_yaw_rad"].to_numpy()

    sl_out = kf_res["outage_slice"]
    sl_rec = kf_res["recovery_slice"]
    m_out = gt_flag[o_start:o_end]

    s_gt = gt_s_full[o_start:o_end][m_out]
    e_gt = gt_e_full[o_start:o_end][m_out]
    n_gt = gt_n_full[o_start:o_end][m_out]
    v_gt = gt_v_full[o_start:o_end][m_out]
    psi_gt = gt_yaw_full[o_start:o_end][m_out]

    x_out = kf_res["x"][sl_out][m_out]
    s_std_out = np.sqrt(np.maximum(kf_res["p_diag"][sl_out, 0][m_out], 0.0))

    pe_1d = np.abs(x_out[:, 0] - s_gt)
    ve = np.abs(x_out[:, 1] - v_gt)
    cov_3sig_1d = float(np.mean(pe_1d <= 3.0 * s_std_out) * 100.0)

    e_est, n_est = route.xy_at(x_out[:, 0])
    dE = e_est - e_gt
    dN = n_est - n_gt
    pos_2d_err = np.hypot(dE, dN)

    valid_psi = np.isfinite(psi_gt)
    if valid_psi.any():
        psi_safe = np.where(valid_psi, psi_gt, np.nanmedian(psi_gt[valid_psi]))
        along_err = dE * np.cos(psi_safe) + dN * np.sin(psi_safe)
        cross_err = -dE * np.sin(psi_safe) + dN * np.cos(psi_safe)
        along_rmse = float(np.sqrt(np.mean(along_err ** 2)))
        cross_rmse = float(np.sqrt(np.mean(cross_err ** 2)))
    else:
        along_rmse = float(np.sqrt(np.mean(pos_2d_err ** 2)))
        cross_rmse = 0.0

    rec_gt_local = np.flatnonzero(gt_flag[o_end : kf_res["post_end"]])

    def rec_errs_at(sec_idx: int) -> tuple[float, float]:
        if len(rec_gt_local) == 0:
            return 0.0, 0.0
        pick = int(rec_gt_local[min(sec_idx, len(rec_gt_local) - 1)])
        s_r = float(kf_res["x"][sl_rec.start + pick, 0])
        er, nr = route.xy_at(s_r)
        err_1d = abs(s_r - float(gt_s_full[o_end + pick]))
        err_2d = math.hypot(er - float(gt_e_full[o_end + pick]), nr - float(gt_n_full[o_end + pick]))
        return float(err_1d), float(err_2d)

    rec5_1d, rec5_2d = rec_errs_at(5)
    rec15_1d, rec15_2d = rec_errs_at(15)

    return {
        "ba_entry_mps2": float(kf_res["x"][sl_out.start, 2]),
        "velocity_rmse_mps": float(np.sqrt(np.mean(ve ** 2))),
        "pos_1d_rmse_m": float(np.sqrt(np.mean(pe_1d ** 2))),
        "max_pos_1d_err_m": float(np.max(pe_1d)),
        "pos_2d_rmse_m": float(np.sqrt(np.mean(pos_2d_err ** 2))),
        "along_track_rmse_m": along_rmse,
        "cross_track_rmse_m": cross_rmse,
        "max_pos_2d_err_m": float(np.max(pos_2d_err)),
        "max_pos_err_m": float(np.max(pos_2d_err)),
        "pos_1d_3sigma_cov_pct": cov_3sig_1d,
        "rec_5s_pos_1d_err_m": rec5_1d,
        "rec_15s_pos_1d_err_m": rec15_1d,
        "rec_5s_pos_2d_err_m": rec5_2d,
        "rec_15s_pos_2d_err_m": rec15_2d,
    }


def build_scenario_bundle(
    df: pd.DataFrame,
    a_long_1d: np.ndarray,
    a_long_2d: np.ndarray,
    w_yaw_2d: np.ndarray,
    kf_model: LeanKF1D,
    ekf_model: EKF2D6State,
    cache_1d: dict[str, Any],
    cache_2d: dict[str, Any],
    spec: ScenarioSpec,
    tags: list[str],
    cfg: dict[str, Any],
) -> dict[str, Any]:
    """Run both filters on `spec` and assemble the full-precision 50 Hz bundle dict."""
    dt = float(cfg["synchronizer"]["dt_sec"])
    rate_hz = int(cfg["export"]["rate_hz"])
    pre_roll_sec = int(cfg["scenario"]["pre_roll_sec"])
    post_roll_sec = int(cfg["scenario"]["post_roll_sec"])
    pre_steps = int(round(pre_roll_sec / dt))
    post_steps = int(round(post_roll_sec / dt))

    kf_res = run_scenario_1d(df, a_long_1d, kf_model, cache_1d, spec.o_start, spec.o_end, pre_steps, post_steps)
    ekf_res = run_scenario_2d(
        df, a_long_2d, w_yaw_2d, ekf_model, cache_2d, spec.o_start, spec.o_end, pre_steps, post_steps
    )

    pre_start = int(ekf_res["pre_start"])
    post_end = int(ekf_res["post_end"])
    n_samples = post_end - pre_start

    t_full = df["t_sec"].to_numpy()
    t_win = t_full[pre_start:post_end]
    t_rel = t_win - spec.t0

    gt_flag = df["has_gt_fix"].to_numpy()
    gt_idx_all = np.flatnonzero(gt_flag)
    t_1hz_all = t_full[gt_idx_all]
    s_1hz_all = df["gt_s_m"].to_numpy()[gt_idx_all]
    e_1hz_all = df["gt_e_m"].to_numpy()[gt_idx_all]
    n_1hz_all = df["gt_n_m"].to_numpy()[gt_idx_all]
    v_1hz_all = df["gt_speed_mps"].to_numpy(dtype=np.float64)[gt_idx_all]

    route_full = RoutePolyline(s_1hz_all, e_1hz_all, n_1hz_all)

    # 50 Hz GT arrays for playback & callout interpolation (filters never see interpolated GT)
    gt_e_50 = np.interp(t_win, t_1hz_all, e_1hz_all)
    gt_n_50 = np.interp(t_win, t_1hz_all, n_1hz_all)
    gt_s_50 = np.interp(t_win, t_1hz_all, s_1hz_all)
    gt_v_50 = np.interp(t_win, t_1hz_all, v_1hz_all)

    # Route slice covering [t0 - pre_roll - 15, max(t0 + dur + post_roll + 15, s >= max(kf1d_s) + 200)]
    t_slice_lo = max(0.0, spec.t0 - pre_roll_sec - 15.0)
    t_slice_hi = spec.t0 + spec.dur + post_roll_sec + 15.0
    s_need_hi = float(np.max(kf_res["x"][:, 0])) + 200.0
    s_need_lo = float(np.min(kf_res["x"][:, 0])) - 50.0

    i_lo = int(np.searchsorted(t_1hz_all, t_slice_lo, side="left"))
    while i_lo > 0 and s_1hz_all[i_lo] > s_need_lo:
        i_lo -= 1
    i_hi_t = int(np.searchsorted(t_1hz_all, t_slice_hi, side="right"))
    i_hi_s = int(np.searchsorted(s_1hz_all, s_need_hi, side="right"))
    i_hi = min(len(gt_idx_all), max(i_hi_t, i_hi_s, i_lo + 2))

    route_slice = RoutePolyline(s_1hz_all[i_lo:i_hi], e_1hz_all[i_lo:i_hi], n_1hz_all[i_lo:i_hi])
    route_s = route_slice.s_m
    route_e = route_slice.e_m
    route_n = route_slice.n_m

    s_entry_m = float(df["gt_s_m"].iloc[spec.o_start])
    s_exit_m = float(df["gt_s_m"].iloc[spec.o_end])

    # Lift 1D KF to 2D via RoutePolyline
    kf_s_50 = kf_res["x"][:, 0]
    kf_e_50, kf_n_50 = route_full.xy_at(kf_s_50)
    kf_v_50 = kf_res["x"][:, 1]
    kf_sigma_50 = np.sqrt(np.maximum(kf_res["p_diag"][:, 0], 0.0))
    kf_err_50 = np.hypot(kf_e_50 - gt_e_50, kf_n_50 - gt_n_50)

    # EKF 2D 50 Hz outputs
    ekf_e_50 = ekf_res["x"][:, 0]
    ekf_n_50 = ekf_res["x"][:, 1]
    ekf_v_50 = ekf_res["x"][:, 2]
    ekf_psi_50 = ekf_res["x"][:, 3]
    ekf_sigma_50 = _sigma_pos_2d(ekf_res["p_en"])
    ekf_err_50 = np.hypot(ekf_e_50 - gt_e_50, ekf_n_50 - gt_n_50)

    # Out-of-tunnel native 1 Hz GPS fixes inside [pre_start, post_end)
    fix_idx = [
        k for k in range(pre_start, post_end)
        if bool(gt_flag[k]) and not (spec.o_start <= k < spec.o_end) and not (0.0 <= (t_full[k] - spec.t0) < spec.dur)
    ]
    gps_t_rel = [float(t_full[k] - spec.t0) for k in fix_idx]
    gps_e_m = [float(df["gt_e_m"].iloc[k]) for k in fix_idx]
    gps_n_m = [float(df["gt_n_m"].iloc[k]) for k in fix_idx]

    # Tunnel exit callout (200 m before exit, or 25% of tunnel length if < 800 m)
    tunnel_len_m = s_exit_m - s_entry_m
    d_before = min(200.0, 0.25 * tunnel_len_m)
    s_trigger_m = s_exit_m - d_before
    e_trig, n_trig = route_full.xy_at(s_trigger_m)

    out_gt_slice = slice(spec.o_start - pre_start, spec.o_end - pre_start + 1)
    t_gt_rel = _first_crossing_time(t_rel[out_gt_slice], gt_s_50[out_gt_slice], s_trigger_m)

    # Strictly GPS-denied outage samples [o_start, o_end) and tunnel-corridor polyline for EKF projection
    in_outage = slice(spec.o_start - pre_start, spec.o_end - pre_start)
    m_tun = (route_s >= s_entry_m - 50.0) & (route_s <= s_exit_m + 50.0)
    tunnel_poly = RoutePolyline(route_s[m_tun], route_e[m_tun], route_n[m_tun]) if m_tun.sum() >= 2 else route_slice

    def _callout_for(t_arr: np.ndarray, s_arr: np.ndarray, err_arr: np.ndarray) -> dict[str, float] | None:
        t_est = _first_crossing_time(t_arr, s_arr, s_trigger_m)
        if t_est is None or t_gt_rel is None:
            return None
        return {
            "t_est_rel": t_est,
            "timing_err_sec": t_est - t_gt_rel,
            "pos_err_at_callout_m": float(np.interp(t_est, t_rel, err_arr)),
        }

    kf1d_callout = _callout_for(t_rel[in_outage], kf_s_50[in_outage], kf_err_50)
    ekf_s_proj_dur = tunnel_poly.project_s(ekf_e_50[in_outage], ekf_n_50[in_outage])
    ekf2d_callout = _callout_for(t_rel[in_outage], ekf_s_proj_dur, ekf_err_50)

    win_props = describe_window(df, spec.o_start, spec.o_end, cfg)
    kf1d_metrics = compute_kf1d_metrics(df, kf_res, route_full, spec.o_start, spec.o_end)
    ekf2d_metrics = compute_ekf2d_metrics(df, ekf_res, spec.o_start, spec.o_end)

    route_id = spec.drive_id.split("/")[0]
    scen_id = make_scenario_id(route_id, spec.t0, spec.dur)

    bundle: dict[str, Any] = {
        "schema_version": "1.0",
        "scenario": {
            "id": scen_id,
            "route_id": route_id,
            "drive_id": spec.drive_id,
            "split": spec.split,
            "t0_sec": float(spec.t0),
            "duration_sec": int(spec.dur),
            "pre_roll_sec": pre_roll_sec,
            "post_roll_sec": post_roll_sec,
            "tags": list(tags),
            "properties": {
                "length_m": float(win_props["length_m"]),
                "mean_speed_mps": float(win_props["mean_speed_mps"]),
                "heading_span_deg": float(win_props["heading_span_deg"]),
                "max_abs_grade_pct": float(win_props["max_abs_grade_pct"]),
            },
        },
        "time": {
            "rate_hz": rate_hz,
            "t_start_rel": float(t_rel[0]),
            "n_samples": int(n_samples),
        },
        "route": {
            "s_m": route_s.tolist(),
            "e_m": route_e.tolist(),
            "n_m": route_n.tolist(),
            "s_entry_m": s_entry_m,
            "s_exit_m": s_exit_m,
        },
        "gt": {
            "e_m": gt_e_50.tolist(),
            "n_m": gt_n_50.tolist(),
            "s_m": gt_s_50.tolist(),
            "v_mps": gt_v_50.tolist(),
        },
        "sensors": {
            "a_long_mps2": np.asarray(a_long_2d[pre_start:post_end], dtype=np.float64).tolist(),
            "w_yaw_rps": np.asarray(w_yaw_2d[pre_start:post_end], dtype=np.float64).tolist(),
        },
        "gps_fixes": {
            "t_rel": gps_t_rel,
            "e_m": gps_e_m,
            "n_m": gps_n_m,
        },
        "callout": {
            "distance_before_exit_m": float(d_before),
            "s_trigger_m": float(s_trigger_m),
            "e_m": float(e_trig),
            "n_m": float(n_trig),
            "t_gt_rel": t_gt_rel,
            "kf1d": kf1d_callout,
            "ekf2d": ekf2d_callout,
        },
        "estimators": {
            "kf1d": {
                "label": "1D KF",
                "e_m": kf_e_50.tolist(),
                "n_m": kf_n_50.tolist(),
                "s_m": kf_s_50.tolist(),
                "v_mps": kf_v_50.tolist(),
                "sigma_pos_m": kf_sigma_50.tolist(),
                "err_m": kf_err_50.tolist(),
            },
            "ekf2d": {
                "label": "EKF 2D",
                "e_m": ekf_e_50.tolist(),
                "n_m": ekf_n_50.tolist(),
                "v_mps": ekf_v_50.tolist(),
                "heading_rad": ekf_psi_50.tolist(),
                "sigma_pos_m": ekf_sigma_50.tolist(),
                "err_m": ekf_err_50.tolist(),
            },
        },
        "metrics": {
            "kf1d": kf1d_metrics,
            "ekf2d": ekf2d_metrics,
        },
    }
    return bundle


def write_js_scenario(out_dir: Path, bundle: dict[str, Any]) -> Path:
    """Write 2-line .js wrapper for one scenario bundle (full precision, no NaN/Inf)."""
    scen_id = bundle["scenario"]["id"]
    scen_dir = out_dir / "scenarios"
    scen_dir.mkdir(parents=True, exist_ok=True)
    out_path = scen_dir / f"{scen_id}.js"
    payload = json.dumps(bundle, separators=(",", ":"), allow_nan=False)
    out_path.write_text(
        f'{_JS_HEADER}\nwindow.__TUNNEL_DATA__.scenarios[{json.dumps(scen_id)}] = {payload};\n',
        encoding="utf-8",
    )
    return out_path


def write_js_index(out_dir: Path, index_obj: dict[str, Any]) -> Path:
    """Write 2-line .js wrapper for index.js."""
    out_dir.mkdir(parents=True, exist_ok=True)
    out_path = out_dir / "index.js"
    header = _JS_HEADER_V2 if index_obj.get("schema_version") == "2.0" else _JS_HEADER
    payload = json.dumps(index_obj, separators=(",", ":"), allow_nan=False)
    out_path.write_text(
        f"{header}\nwindow.__TUNNEL_DATA__.index = {payload};\n",
        encoding="utf-8",
    )
    return out_path


def write_js_drive(out_dir: Path, drive_obj: dict[str, Any]) -> Path:
    """Write 2-line .js wrapper for one v2.0 live runtime drive bundle."""
    route_id = drive_obj["route_id"]
    drives_dir = out_dir / "drives"
    drives_dir.mkdir(parents=True, exist_ok=True)
    out_path = drives_dir / f"{route_id}.js"
    payload = json.dumps(drive_obj, separators=(",", ":"), allow_nan=False)
    out_path.write_text(
        f"{_JS_HEADER_V2}\nwindow.__TUNNEL_DATA__.drives[{json.dumps(route_id)}] = {payload};\n",
        encoding="utf-8",
    )
    return out_path


def parse_js_payload(js_path: str | Path) -> dict[str, Any]:
    """Parse a 2-line `window.__TUNNEL_DATA__` .js file back into its JSON dict."""
    text = Path(js_path).read_text(encoding="utf-8").strip()
    lines = [ln.strip() for ln in text.splitlines() if ln.strip()]
    if len(lines) < 2 or not lines[0].startswith("window.__TUNNEL_DATA__"):
        raise ValueError(f"Invalid .js bundle header in {js_path}")
    assign_line = lines[1]
    eq_idx = assign_line.find("=")
    if eq_idx < 0:
        raise ValueError(f"Missing assignment in {js_path}")
    rhs = assign_line[eq_idx + 1 :].strip()
    if rhs.endswith(";"):
        rhs = rhs[:-1].strip()
    return json.loads(rhs)


def _check_all_finite(obj: Any, path: str = "root") -> None:
    if isinstance(obj, bool):
        return
    if isinstance(obj, (int, float)):
        if not math.isfinite(obj):
            raise ValueError(f"Non-finite number at {path}: {obj}")
        return
    if isinstance(obj, list):
        for i, item in enumerate(obj):
            _check_all_finite(item, f"{path}[{i}]")
        return
    if isinstance(obj, dict):
        for k, v in obj.items():
            _check_all_finite(v, f"{path}.{k}")


def validate_bundle_dict(bundle: dict[str, Any]) -> None:
    """Validate schema, array lengths, finite numbers, rate_hz==50, and zero in-tunnel GPS fixes."""
    if bundle.get("schema_version") != "1.0":
        raise ValueError(f"Unexpected schema_version: {bundle.get('schema_version')!r}")

    required = ["scenario", "time", "route", "gt", "sensors", "gps_fixes", "callout", "estimators", "metrics"]
    for key in required:
        if key not in bundle:
            raise ValueError(f"Missing top-level key: {key!r}")

    _check_all_finite(bundle)

    if bundle["time"].get("rate_hz") != 50:
        raise ValueError(f"Expected rate_hz == 50, got {bundle['time'].get('rate_hz')!r}")
    n_samples = int(bundle["time"]["n_samples"])
    if n_samples <= 0:
        raise ValueError(f"n_samples must be positive, got {n_samples}")

    arrays_50hz = [
        ("gt.e_m", bundle["gt"]["e_m"]),
        ("gt.n_m", bundle["gt"]["n_m"]),
        ("gt.s_m", bundle["gt"]["s_m"]),
        ("gt.v_mps", bundle["gt"]["v_mps"]),
        ("sensors.a_long_mps2", bundle["sensors"]["a_long_mps2"]),
        ("sensors.w_yaw_rps", bundle["sensors"]["w_yaw_rps"]),
        ("estimators.kf1d.e_m", bundle["estimators"]["kf1d"]["e_m"]),
        ("estimators.kf1d.n_m", bundle["estimators"]["kf1d"]["n_m"]),
        ("estimators.kf1d.s_m", bundle["estimators"]["kf1d"]["s_m"]),
        ("estimators.kf1d.v_mps", bundle["estimators"]["kf1d"]["v_mps"]),
        ("estimators.kf1d.sigma_pos_m", bundle["estimators"]["kf1d"]["sigma_pos_m"]),
        ("estimators.kf1d.err_m", bundle["estimators"]["kf1d"]["err_m"]),
        ("estimators.ekf2d.e_m", bundle["estimators"]["ekf2d"]["e_m"]),
        ("estimators.ekf2d.n_m", bundle["estimators"]["ekf2d"]["n_m"]),
        ("estimators.ekf2d.v_mps", bundle["estimators"]["ekf2d"]["v_mps"]),
        ("estimators.ekf2d.heading_rad", bundle["estimators"]["ekf2d"]["heading_rad"]),
        ("estimators.ekf2d.sigma_pos_m", bundle["estimators"]["ekf2d"]["sigma_pos_m"]),
        ("estimators.ekf2d.err_m", bundle["estimators"]["ekf2d"]["err_m"]),
    ]
    for name, arr in arrays_50hz:
        if len(arr) != n_samples:
            raise ValueError(f"Length mismatch for {name}: {len(arr)} != {n_samples}")

    for est_name in ("kf1d", "ekf2d"):
        est = bundle["estimators"][est_name]
        if any(v < 0.0 for v in est["sigma_pos_m"]):
            raise ValueError(f"Negative sigma_pos_m in {est_name}")
        if any(v < 0.0 for v in est["v_mps"]):
            raise ValueError(f"Negative v_mps in {est_name}")

    route = bundle["route"]
    if not (len(route["s_m"]) == len(route["e_m"]) == len(route["n_m"]) >= 2):
        raise ValueError("Route polyline arrays must have matching length >= 2")
    if any(route["s_m"][i] >= route["s_m"][i + 1] for i in range(len(route["s_m"]) - 1)):
        raise ValueError("Route s_m must be strictly increasing")

    gps = bundle["gps_fixes"]
    if not (len(gps["t_rel"]) == len(gps["e_m"]) == len(gps["n_m"])):
        raise ValueError("gps_fixes arrays must have equal length")
    dur = float(bundle["scenario"]["duration_sec"])
    bad_fixes = [t for t in gps["t_rel"] if 0.0 <= t < dur]
    if bad_fixes:
        raise ValueError(f"Found {len(bad_fixes)} GPS fixes inside outage [0, {dur}): {bad_fixes[:3]}")


def rebuild_index_from_scenarios_dir(out_dir: Path, cfg: dict[str, Any]) -> dict[str, Any]:
    """Scan `out_dir/scenarios/*.js` and build a consistent `index.js` dict."""
    scen_dir = out_dir / "scenarios"
    bundles: list[dict[str, Any]] = []
    for js_file in sorted(scen_dir.glob("*.js")):
        bundles.append(parse_js_payload(js_file))

    manifest_order: list[str] = []
    for sp in cfg["scenario"]["export_splits"]:
        for entry in cfg["data"]["split_manifest"].get(sp, []):
            manifest_order.append(entry.split("/")[0])
    rank = {rid: idx for idx, rid in enumerate(manifest_order)}

    bundles.sort(
        key=lambda b: (
            rank.get(b["scenario"]["route_id"], 999),
            b["scenario"]["route_id"],
            int(b["scenario"]["duration_sec"]),
            float(b["scenario"]["t0_sec"]),
        )
    )

    routes_map: dict[str, dict[str, Any]] = {}
    scenarios_list: list[dict[str, Any]] = []

    for b in bundles:
        sc = b["scenario"]
        rid = sc["route_id"]
        sid = sc["id"]
        if rid not in routes_map:
            routes_map[rid] = {
                "route_id": rid,
                "drive_id": sc["drive_id"],
                "label": format_route_label(rid),
                "split": sc["split"],
                "scenario_ids": [],
            }
        routes_map[rid]["scenario_ids"].append(sid)

        kf_m = b["metrics"]["kf1d"]
        ekf_m = b["metrics"]["ekf2d"]
        c_kf = b["callout"]["kf1d"]
        c_ekf = b["callout"]["ekf2d"]

        scenarios_list.append({
            "id": sid,
            "route_id": rid,
            "label": format_scenario_label(sc["duration_sec"], sc["tags"]),
            "duration_sec": int(sc["duration_sec"]),
            "tags": sc["tags"],
            "js": f"scenarios/{sid}.js",
            "summary": {
                "ekf_pos_2d_rmse_m": float(ekf_m["pos_2d_rmse_m"]),
                "kf1d_pos_2d_rmse_m": float(kf_m["pos_2d_rmse_m"]),
                "kf1d_pos_1d_rmse_m": float(kf_m["pos_1d_rmse_m"]),
                "ekf_callout_err_sec": float(c_ekf["timing_err_sec"]) if c_ekf is not None else None,
                "kf1d_callout_err_sec": float(c_kf["timing_err_sec"]) if c_kf is not None else None,
            },
        })

    index_obj = {
        "routes": list(routes_map.values()),
        "scenarios": scenarios_list,
    }
    write_js_index(out_dir, index_obj)
    return index_obj


def _check_finite_number_list(arr: Any, name: str, expected_len: int | None = None) -> None:
    if not isinstance(arr, list):
        raise ValueError(f"{name} must be a list")
    if expected_len is not None and len(arr) != expected_len:
        raise ValueError(f"Length mismatch for {name}: {len(arr)} != {expected_len}")
    for i, v in enumerate(arr):
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            raise ValueError(f"Non-finite or invalid number at {name}[{i}]: {v!r}")


def validate_drive_dict(drive: dict[str, Any]) -> None:
    """Validate a v2.0 live runtime drive dict (`schema_version == '2.0'`)."""
    if drive.get("schema_version") != "2.0":
        raise ValueError(f"Unexpected drive schema_version: {drive.get('schema_version')!r}")

    required = ["schema_version", "route_id", "drive_id", "split", "dt_sec", "rate_hz", "n_steps", "imu_50hz", "gt_1hz"]
    for key in required:
        if key not in drive:
            raise ValueError(f"Missing top-level drive key: {key!r}")

    _check_all_finite(drive)

    if drive.get("rate_hz") != 50:
        raise ValueError(f"Expected rate_hz == 50, got {drive.get('rate_hz')!r}")
    if float(drive["dt_sec"]) <= 0.0:
        raise ValueError(f"dt_sec must be positive, got {drive['dt_sec']!r}")
    n_steps = int(drive["n_steps"])
    if n_steps <= 0:
        raise ValueError(f"n_steps must be positive, got {n_steps}")

    imu = drive["imu_50hz"]
    for field in ("a_long_1d", "a_long_2d", "w_yaw_2d"):
        _check_finite_number_list(imu.get(field), f"imu_50hz.{field}", expected_len=n_steps)

    gap_indices = imu.get("imu_gap_indices")
    if not isinstance(gap_indices, list):
        raise ValueError("imu_50hz.imu_gap_indices must be a list")
    prev_gap = -1
    for i, k in enumerate(gap_indices):
        if isinstance(k, bool) or not isinstance(k, int) or not (0 <= k < n_steps):
            raise ValueError(f"Invalid imu_gap_indices[{i}]: {k!r}")
        if k <= prev_gap:
            raise ValueError(f"imu_gap_indices must be strictly increasing at index {i}")
        prev_gap = k

    gt = drive["gt_1hz"]
    gt_keys = ("grid_idx", "t_sec", "s_m", "e_m", "n_m", "alt_m", "v_mps", "yaw_rad")
    for key in gt_keys:
        if key not in gt or not isinstance(gt[key], list):
            raise ValueError(f"gt_1hz.{key} must be a list")

    n_gt = len(gt["grid_idx"])
    if n_gt < 2:
        raise ValueError(f"gt_1hz must have at least 2 entries, got {n_gt}")
    for key in gt_keys:
        if len(gt[key]) != n_gt:
            raise ValueError(f"gt_1hz.{key} length {len(gt[key])} != {n_gt}")

    prev_idx = -1
    for i, k in enumerate(gt["grid_idx"]):
        if isinstance(k, bool) or not isinstance(k, int) or not (0 <= k < n_steps):
            raise ValueError(f"Invalid gt_1hz.grid_idx[{i}]: {k!r}")
        if k <= prev_idx:
            raise ValueError(f"gt_1hz.grid_idx must be strictly increasing at index {i}")
        prev_idx = k

    for key in ("t_sec", "s_m", "e_m", "n_m", "v_mps"):
        _check_finite_number_list(gt[key], f"gt_1hz.{key}", expected_len=n_gt)
    if any(v < 0.0 for v in gt["v_mps"]):
        raise ValueError("Negative v_mps in gt_1hz")

    for key in ("alt_m", "yaw_rad"):
        for i, v in enumerate(gt[key]):
            if v is not None and (isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)):
                raise ValueError(f"Invalid gt_1hz.{key}[{i}]: {v!r}")


def validate_data_dir(data_dir: str | Path) -> list[str]:
    """Validate `index.js` and its v1.0 `scenarios/*.js` or v2.0 `drives/*.js` files."""
    data_dir = Path(data_dir)
    index_path = data_dir / "index.js"
    if not index_path.exists():
        raise FileNotFoundError(f"Missing index.js in {data_dir}")

    index_obj = parse_js_payload(index_path)
    schema_ver = index_obj.get("schema_version", "1.0")
    routes = index_obj.get("routes", [])
    scenarios = index_obj.get("scenarios", [])
    if not scenarios:
        raise ValueError("index.js contains 0 scenarios")

    route_scen_ids = [sid for r in routes for sid in r.get("scenario_ids", [])]
    index_scen_ids = [s["id"] for s in scenarios]
    if set(route_scen_ids) != set(index_scen_ids) or len(route_scen_ids) != len(index_scen_ids):
        raise ValueError("Mismatch between routes[].scenario_ids and scenarios[].id in index.js")

    if schema_ver == "1.0":
        validated_ids: list[str] = []
        for entry in scenarios:
            js_rel = entry["js"]
            js_file = data_dir / js_rel
            if not js_file.exists():
                raise FileNotFoundError(f"Missing scenario bundle {js_file}")
            bundle = parse_js_payload(js_file)
            validate_bundle_dict(bundle)
            if bundle["scenario"]["id"] != entry["id"]:
                raise ValueError(f"ID mismatch: {bundle['scenario']['id']} != {entry['id']}")
            if bundle["scenario"]["duration_sec"] != entry["duration_sec"]:
                raise ValueError(f"Duration mismatch for {entry['id']}")
            validated_ids.append(entry["id"])
        return validated_ids

    if schema_ver == "2.0":
        _check_all_finite(index_obj)
        defaults = index_obj.get("defaults")
        if not isinstance(defaults, dict) or "kf_1d" not in defaults or "ekf_2d" not in defaults:
            raise ValueError("v2.0 index.js missing defaults.kf_1d or defaults.ekf_2d")

        drives_by_route: dict[str, dict[str, Any]] = {}
        for route in routes:
            drive_rel = route.get("drive_js")
            if not drive_rel:
                raise ValueError(f"Route {route.get('route_id')!r} missing drive_js")
            drive_file = data_dir / drive_rel
            if not drive_file.exists():
                raise FileNotFoundError(f"Missing drive bundle {drive_file}")
            drive_obj = parse_js_payload(drive_file)
            validate_drive_dict(drive_obj)
            if drive_obj["route_id"] != route["route_id"]:
                raise ValueError(f"Drive route_id mismatch: {drive_obj['route_id']} != {route['route_id']}")
            if drive_obj["drive_id"] != route["drive_id"]:
                raise ValueError(f"Drive drive_id mismatch: {drive_obj['drive_id']} != {route['drive_id']}")
            drives_by_route[route["route_id"]] = drive_obj

        validated_ids = []
        for entry in scenarios:
            rid = entry["route_id"]
            if rid not in drives_by_route:
                raise ValueError(f"Scenario {entry['id']} references unknown route_id {rid!r}")
            n_steps = int(drives_by_route[rid]["n_steps"])
            o_start = int(entry["o_start"])
            o_end = int(entry["o_end"])
            if not (0 <= o_start < o_end < n_steps):
                raise ValueError(
                    f"Invalid outage bounds for {entry['id']}: o_start={o_start}, o_end={o_end}, n_steps={n_steps}"
                )
            ds = entry.get("default_summary")
            if not isinstance(ds, dict):
                raise ValueError(f"Scenario {entry['id']} missing default_summary")
            for mkey in ("kf1d_pos_rmse_m", "ekf2d_pos_rmse_m", "ekf2d_vel_rmse_mps"):
                if mkey not in ds:
                    raise ValueError(f"Scenario {entry['id']} default_summary missing {mkey!r}")
            validated_ids.append(entry["id"])
        return validated_ids

    raise ValueError(f"Unsupported schema_version in index.js: {schema_ver!r}")


def _route_polyline_from_df(df: pd.DataFrame) -> RoutePolyline:
    gt_idx = np.flatnonzero(df["has_gt_fix"].to_numpy())
    return RoutePolyline(
        df["gt_s_m"].to_numpy()[gt_idx],
        df["gt_e_m"].to_numpy()[gt_idx],
        df["gt_n_m"].to_numpy()[gt_idx],
    )


def build_drive_bundle(
    df: pd.DataFrame,
    route_id: str,
    drive_id: str,
    split: str,
    a_long_1d: np.ndarray,
    a_long_2d: np.ndarray,
    w_yaw_2d: np.ndarray,
    cfg: dict[str, Any],
) -> dict[str, Any]:
    """Assemble v2.0 live runtime drive input bundle (50 Hz calibrated IMU + 1 Hz GT)."""
    gt_idx = np.flatnonzero(df["has_gt_fix"].to_numpy())
    alt_arr = df["gt_alt_m"].to_numpy(dtype=np.float64)[gt_idx]
    yaw_arr = df["gt_yaw_rad"].to_numpy(dtype=np.float64)[gt_idx]
    return {
        "schema_version": "2.0",
        "route_id": route_id,
        "drive_id": drive_id,
        "split": split,
        "dt_sec": float(cfg["synchronizer"]["dt_sec"]),
        "rate_hz": int(cfg["synchronizer"]["target_hz"]),
        "n_steps": int(len(df)),
        "imu_50hz": {
            "a_long_1d": np.asarray(a_long_1d, dtype=np.float64).tolist(),
            "a_long_2d": np.asarray(a_long_2d, dtype=np.float64).tolist(),
            "w_yaw_2d": np.asarray(w_yaw_2d, dtype=np.float64).tolist(),
            "imu_gap_indices": [int(k) for k in np.flatnonzero(df["imu_gap"].to_numpy())],
        },
        "gt_1hz": {
            "grid_idx": [int(k) for k in gt_idx],
            "t_sec": df["t_sec"].to_numpy(dtype=np.float64)[gt_idx].tolist(),
            "s_m": df["gt_s_m"].to_numpy(dtype=np.float64)[gt_idx].tolist(),
            "e_m": df["gt_e_m"].to_numpy(dtype=np.float64)[gt_idx].tolist(),
            "n_m": df["gt_n_m"].to_numpy(dtype=np.float64)[gt_idx].tolist(),
            "alt_m": [float(v) if math.isfinite(v) else None for v in alt_arr],
            "v_mps": df["gt_speed_mps"].to_numpy(dtype=np.float64)[gt_idx].tolist(),
            "yaw_rad": [float(v) if math.isfinite(v) else None for v in yaw_arr],
        },
    }


def _build_v2_scenario_entry(
    df: pd.DataFrame,
    a_long_1d: np.ndarray,
    a_long_2d: np.ndarray,
    w_yaw_2d: np.ndarray,
    kf_model: LeanKF1D,
    ekf_model: EKF2D6State,
    cache_1d: dict[str, Any],
    cache_2d: dict[str, Any],
    spec: ScenarioSpec,
    tags: list[str],
    cfg: dict[str, Any],
    route_full: RoutePolyline | None = None,
) -> dict[str, Any]:
    dt = float(cfg["synchronizer"]["dt_sec"])
    pre_roll_sec = int(cfg["scenario"]["pre_roll_sec"])
    post_roll_sec = int(cfg["scenario"]["post_roll_sec"])
    pre_steps = int(round(pre_roll_sec / dt))
    post_steps = int(round(post_roll_sec / dt))

    kf_res = run_scenario_1d(df, a_long_1d, kf_model, cache_1d, spec.o_start, spec.o_end, pre_steps, post_steps)
    ekf_res = run_scenario_2d(
        df, a_long_2d, w_yaw_2d, ekf_model, cache_2d, spec.o_start, spec.o_end, pre_steps, post_steps
    )
    poly = route_full if route_full is not None else _route_polyline_from_df(df)
    kf1d_metrics = compute_kf1d_metrics(df, kf_res, poly, spec.o_start, spec.o_end)
    ekf2d_metrics = compute_ekf2d_metrics(df, ekf_res, spec.o_start, spec.o_end)
    win_props = describe_window(df, spec.o_start, spec.o_end, cfg)

    route_id = spec.drive_id.split("/")[0]
    scen_id = make_scenario_id(route_id, spec.t0, spec.dur)
    max_grade = float(win_props["max_abs_grade_pct"])
    return {
        "id": scen_id,
        "route_id": route_id,
        "drive_id": spec.drive_id,
        "split": spec.split,
        "label": format_scenario_label(spec.dur, tags),
        "t0_sec": float(spec.t0),
        "duration_sec": int(spec.dur),
        "o_start": int(spec.o_start),
        "o_end": int(spec.o_end),
        "pre_roll_sec": pre_roll_sec,
        "post_roll_sec": post_roll_sec,
        "tags": list(tags),
        "properties": {
            "length_m": float(win_props["length_m"]),
            "mean_speed_mps": float(win_props["mean_speed_mps"]),
            "heading_span_deg": float(win_props["heading_span_deg"]),
            "max_abs_grade_pct": max_grade if math.isfinite(max_grade) else 0.0,
        },
        "default_summary": {
            "kf1d_pos_rmse_m": float(kf1d_metrics["pos_2d_rmse_m"]),
            "ekf2d_pos_rmse_m": float(ekf2d_metrics["pos_2d_rmse_m"]),
            "ekf2d_vel_rmse_mps": float(ekf2d_metrics["velocity_rmse_mps"]),
        },
    }


def _build_v2_index(scenarios: list[dict[str, Any]], cfg: dict[str, Any]) -> dict[str, Any]:
    manifest_order: list[str] = []
    for sp in cfg["scenario"]["export_splits"]:
        for entry in cfg["data"]["split_manifest"].get(sp, []):
            manifest_order.append(entry.split("/")[0])
    rank = {rid: idx for idx, rid in enumerate(manifest_order)}

    ordered = sorted(
        scenarios,
        key=lambda sc: (
            rank.get(sc["route_id"], 999),
            sc["route_id"],
            int(sc["duration_sec"]),
            float(sc["t0_sec"]),
        ),
    )

    routes_map: dict[str, dict[str, Any]] = {}
    for sc in ordered:
        rid = sc["route_id"]
        if rid not in routes_map:
            routes_map[rid] = {
                "route_id": rid,
                "drive_id": sc["drive_id"],
                "label": format_route_label(rid),
                "split": sc["split"],
                "drive_js": f"drives/{rid}.js",
                "scenario_ids": [],
            }
        routes_map[rid]["scenario_ids"].append(sc["id"])

    return {
        "schema_version": "2.0",
        "defaults": {
            "dt_sec": float(cfg["synchronizer"]["dt_sec"]),
            "rate_hz": int(cfg["synchronizer"]["target_hz"]),
            "pre_roll_sec": int(cfg["scenario"]["pre_roll_sec"]),
            "post_roll_sec": int(cfg["scenario"]["post_roll_sec"]),
            "kf_1d": copy.deepcopy(cfg["kf_1d"]),
            "ekf_2d": copy.deepcopy(cfg["ekf_2d"]),
        },
        "routes": list(routes_map.values()),
        "scenarios": ordered,
    }


def _prepare_single_drive_and_spec(
    cfg: dict[str, Any],
    drive: str,
    t0_req: float,
    dur: int,
) -> tuple[pd.DataFrame, str, str, str, np.ndarray, np.ndarray, np.ndarray, LeanKF1D, EKF2D6State, dict[str, Any], dict[str, Any], ScenarioSpec, list[str]]:
    tags_map = load_tags(cfg["export"]["tags_file"])
    phone = cfg["data"]["phone_model"]

    drives = discover_drives(cfg)
    match = next((d for d in drives if d["drive_id"] == drive or d["route_id"] == drive), None)
    if match is not None:
        did = match["drive_id"]
        route_id = match["route_id"]
        split_name = match["split"]
        dpath = match["path"]
    else:
        route_id = drive.split("/")[0]
        did = drive if "/" in drive else f"{drive}/{phone}"
        split_name = "custom"
        dpath = Path(cfg["data"]["root"]) / did

    df, _ = load_and_sync_drive_50hz(dpath, did, cfg)
    a1, _ = calibrate_axes_1d(df, cfg["kf_1d"]["cal_sec"], cfg["synchronizer"]["dt_sec"])
    a2, w2, _ = calibrate_axes_2d(df, cfg["ekf_2d"]["cal_max_sec"], cfg["synchronizer"]["dt_sec"])

    kf_model = _make_kf1d(cfg)
    ekf_model = _make_ekf2d(cfg)
    cache_1d = run_open_sky_1d(df, a1, kf_model, store_full_P=True)
    cache_2d = run_open_sky_2d(df, a2, w2, ekf_model, store_full_P=True)

    t_full = df["t_sec"].to_numpy()
    gt_indices = np.flatnonzero(df["has_gt_fix"].to_numpy())
    gt_times = t_full[gt_indices]

    o_start = int(gt_indices[np.argmin(np.abs(gt_times - t0_req))])
    t0 = float(t_full[o_start])
    o_end = int(gt_indices[np.argmin(np.abs(gt_times - (t0 + dur)))])

    spec = ScenarioSpec(did, split_name, int(dur), t0, o_start, o_end)
    scen_id = make_scenario_id(route_id, t0, dur)
    tags = tags_map.get(scen_id, ["custom"])
    return df, route_id, did, split_name, a1, a2, w2, kf_model, ekf_model, cache_1d, cache_2d, spec, tags


def export_live_drives(cfg: dict[str, Any], out_dir: Path | None = None) -> dict[str, Any]:
    """Export v2.0 live runtime 50 Hz drive `.js` files + `index.js`."""
    out_dir = Path(out_dir or cfg["export"]["out_dir"])
    tags_map = load_tags(cfg["export"]["tags_file"])
    drives = discover_drives(cfg)
    export_splits = set(cfg["scenario"]["export_splits"])

    synced: dict[str, pd.DataFrame] = {}
    calib_1d: dict[str, np.ndarray] = {}
    calib_2d: dict[str, tuple[np.ndarray, np.ndarray]] = {}
    cache_1d: dict[str, Any] = {}
    cache_2d: dict[str, Any] = {}
    routes_full: dict[str, RoutePolyline] = {}

    kf_model = _make_kf1d(cfg)
    ekf_model = _make_ekf2d(cfg)

    for d in drives:
        if d["split"] not in export_splits:
            continue
        did = d["drive_id"]
        df, _ = load_and_sync_drive_50hz(d["path"], did, cfg)
        a1, _ = calibrate_axes_1d(df, cfg["kf_1d"]["cal_sec"], cfg["synchronizer"]["dt_sec"])
        a2, w2, _ = calibrate_axes_2d(df, cfg["ekf_2d"]["cal_max_sec"], cfg["synchronizer"]["dt_sec"])
        drive_obj = build_drive_bundle(df, d["route_id"], did, d["split"], a1, a2, w2, cfg)
        validate_drive_dict(drive_obj)
        write_js_drive(out_dir, drive_obj)

        synced[did] = df
        calib_1d[did] = a1
        calib_2d[did] = (a2, w2)
        cache_1d[did] = run_open_sky_1d(df, a1, kf_model, store_full_P=True)
        cache_2d[did] = run_open_sky_2d(df, a2, w2, ekf_model, store_full_P=True)
        routes_full[did] = _route_polyline_from_df(df)

    specs = plan_scenarios(synced, cfg)
    scenarios_list: list[dict[str, Any]] = []
    for spec in specs:
        did = spec.drive_id
        route_id = did.split("/")[0]
        scen_id = make_scenario_id(route_id, spec.t0, spec.dur)
        tags = tags_map.get(scen_id, ["custom"])
        a2, w2 = calib_2d[did]
        scenarios_list.append(
            _build_v2_scenario_entry(
                synced[did],
                calib_1d[did],
                a2,
                w2,
                kf_model,
                ekf_model,
                cache_1d[did],
                cache_2d[did],
                spec,
                tags,
                cfg,
                route_full=routes_full[did],
            )
        )

    index_obj = _build_v2_index(scenarios_list, cfg)
    write_js_index(out_dir, index_obj)
    return index_obj


def export_live_single_scenario(
    cfg: dict[str, Any],
    drive: str,
    t0_req: float,
    dur: int,
    out_dir: Path | None = None,
) -> dict[str, Any]:
    """Export/refresh one drive `.js` and insert/update the scenario in v2.0 `index.js`."""
    out_dir = Path(out_dir or cfg["export"]["out_dir"])
    df, route_id, did, split_name, a1, a2, w2, kf_model, ekf_model, cache_1d, cache_2d, spec, tags = (
        _prepare_single_drive_and_spec(cfg, drive, t0_req, dur)
    )
    drive_obj = build_drive_bundle(df, route_id, did, split_name, a1, a2, w2, cfg)
    validate_drive_dict(drive_obj)
    write_js_drive(out_dir, drive_obj)

    entry = _build_v2_scenario_entry(df, a1, a2, w2, kf_model, ekf_model, cache_1d, cache_2d, spec, tags, cfg)
    index_path = out_dir / "index.js"
    if index_path.exists():
        existing = parse_js_payload(index_path)
        if existing.get("schema_version") != "2.0":
            raise ValueError(f"Cannot insert v2.0 scenario into schema_version={existing.get('schema_version')!r}")
        scenarios = [s for s in existing.get("scenarios", []) if s["id"] != entry["id"]]
        scenarios.append(entry)
    else:
        scenarios = [entry]

    index_obj = _build_v2_index(scenarios, cfg)
    write_js_index(out_dir, index_obj)
    return entry


def export_all_scenarios(cfg: dict[str, Any], out_dir: Path | None = None) -> dict[str, Any]:
    """Run 1D KF and 6-state 2D EKF across all planned scenarios and write v1.0 `.js` bundles + `index.js`."""
    out_dir = Path(out_dir or cfg["export"]["out_dir"])
    tags_map = load_tags(cfg["export"]["tags_file"])
    drives = discover_drives(cfg)
    export_splits = set(cfg["scenario"]["export_splits"])

    synced: dict[str, pd.DataFrame] = {}
    calib_1d: dict[str, np.ndarray] = {}
    calib_2d: dict[str, tuple[np.ndarray, np.ndarray]] = {}
    cache_1d: dict[str, Any] = {}
    cache_2d: dict[str, Any] = {}

    kf_model = _make_kf1d(cfg)
    ekf_model = _make_ekf2d(cfg)

    for d in drives:
        if d["split"] not in export_splits:
            continue
        did = d["drive_id"]
        df, _ = load_and_sync_drive_50hz(d["path"], did, cfg)
        a1, _ = calibrate_axes_1d(df, cfg["kf_1d"]["cal_sec"], cfg["synchronizer"]["dt_sec"])
        a2, w2, _ = calibrate_axes_2d(df, cfg["ekf_2d"]["cal_max_sec"], cfg["synchronizer"]["dt_sec"])
        synced[did] = df
        calib_1d[did] = a1
        calib_2d[did] = (a2, w2)
        cache_1d[did] = run_open_sky_1d(df, a1, kf_model, store_full_P=True)
        cache_2d[did] = run_open_sky_2d(df, a2, w2, ekf_model, store_full_P=True)

    specs = plan_scenarios(synced, cfg)
    for spec in specs:
        did = spec.drive_id
        route_id = did.split("/")[0]
        scen_id = make_scenario_id(route_id, spec.t0, spec.dur)
        tags = tags_map.get(scen_id, ["custom"])
        a2, w2 = calib_2d[did]
        bundle = build_scenario_bundle(
            synced[did],
            calib_1d[did],
            a2,
            w2,
            kf_model,
            ekf_model,
            cache_1d[did],
            cache_2d[did],
            spec,
            tags,
            cfg,
        )
        validate_bundle_dict(bundle)
        write_js_scenario(out_dir, bundle)

    return rebuild_index_from_scenarios_dir(out_dir, cfg)


def export_single_scenario(
    cfg: dict[str, Any],
    drive: str,
    t0_req: float,
    dur: int,
    out_dir: Path | None = None,
) -> dict[str, Any]:
    """Export one v1.0 live/custom scenario (`--drive`, `--t0`, `--duration`) and rebuild `index.js`."""
    out_dir = Path(out_dir or cfg["export"]["out_dir"])
    df, _, _, _, a1, a2, w2, kf_model, ekf_model, cache_1d, cache_2d, spec, tags = (
        _prepare_single_drive_and_spec(cfg, drive, t0_req, dur)
    )
    bundle = build_scenario_bundle(df, a1, a2, w2, kf_model, ekf_model, cache_1d, cache_2d, spec, tags, cfg)
    validate_bundle_dict(bundle)
    write_js_scenario(out_dir, bundle)
    rebuild_index_from_scenarios_dir(out_dir, cfg)
    return bundle


def verify_kaggle_parity(cfg: dict[str, Any], kaggle_dir: Path = Path("kaggle")) -> dict[str, Any]:
    """Run P1-P7 numerical parity checks against read-only Kaggle reference CSVs."""
    ekf_csv_dir = kaggle_dir / "EKF_WithGyro" / "out_2d_ekf_v2_results" / "data"
    kf_csv_dir = kaggle_dir / "1D_KF_WithoutGyro" / "out_results" / "data"

    drives = discover_drives(cfg)
    synced: dict[str, pd.DataFrame] = {}
    metas: dict[str, dict[str, Any]] = {}
    cals_1d: dict[str, tuple[np.ndarray, dict[str, Any]]] = {}
    cals_2d: dict[str, tuple[np.ndarray, np.ndarray, dict[str, Any]]] = {}

    for d in drives:
        did = d["drive_id"]
        df, meta = load_and_sync_drive_50hz(d["path"], did, cfg)
        synced[did] = df
        metas[did] = meta
        cals_1d[did] = calibrate_axes_1d(df, cfg["kf_1d"]["cal_sec"], cfg["synchronizer"]["dt_sec"])
        cals_2d[did] = calibrate_axes_2d(df, cfg["ekf_2d"]["cal_max_sec"], cfg["synchronizer"]["dt_sec"])

    # P1 & P2: Sync & 2D calibration (8 drives)
    ref_p12 = pd.read_csv(ekf_csv_dir / "02_sync_and_calib_quality.csv")
    for _, row in ref_p12.iterrows():
        did = row["drive_id"]
        m, cal2 = metas[did], cals_2d[did][2]
        assert abs(m["total_duration_s"] - row["total_duration_s"]) <= 0.06, f"P1 dur {did}"
        assert abs(m["imu_gap_ratio"] - row["imu_gap_ratio"]) <= 1e-5, f"P1 gap {did}"
        assert abs(m["has_gt_fix_ratio"] - row["has_gt_fix_ratio"]) <= 1e-5, f"P1 gt_ratio {did}"
        assert abs(m["bearing_vs_track_mae_deg"] - row["bearing_vs_track_mae_deg"]) <= 0.011, f"P1 bearing {did}"
        for col in ("g0_norm", "cal_used_sec", "fwd_1hz_corr", "lat_1hz_corr", "yaw_rate_1hz_corr"):
            tol = 0.06 if col == "cal_used_sec" else 0.0011
            assert abs(cal2[col] - row[col]) <= tol, f"P2 {col} {did}: {cal2[col]} vs {row[col]}"
        assert abs(cal2["bg_cal_ref_rps"] - row["bg_cal_ref_rps"]) <= 1e-5, f"P2 bg {did}"

    # P3: 1D calibration (8 drives)
    ref_p3 = pd.read_csv(kf_csv_dir / "02_sync_quality.csv")
    for _, row in ref_p3.iterrows():
        did = row["drive_id"]
        cal1 = cals_1d[did][1]
        assert abs(cal1["g_norm"] - row["g_norm"]) <= 0.0011, f"P3 g_norm {did}"
        assert abs(cal1["a_long_dv_1hz_corr"] - row["a_long_dv_1hz_corr"]) <= 0.0011, f"P3 corr {did}"

    # P4: 1D open-sky train (3 drives)
    kf_model = _make_kf1d(cfg)
    ref_p4 = pd.read_csv(kf_csv_dir / "03_kf_open_sky_check.csv")
    for _, row in ref_p4.iterrows():
        did = row["drive_id"]
        res = run_open_sky_1d(synced[did], cals_1d[did][0], kf_model, store_full_P=False)
        mean_nis = float(np.mean(res["nis"][10:]))
        pos_rmse = float(np.sqrt(np.mean(res["prior_pos_errs"][10:] ** 2)))
        vel_rmse = float(np.sqrt(np.mean(res["prior_vel_errs"][10:] ** 2)))
        ba_mean = float(np.mean(res["x"][:, 2]))
        ba_std = float(np.std(res["x"][:, 2]))
        assert abs(mean_nis - row["mean_nis"]) <= 0.0011, f"P4 nis {did}"
        assert abs(pos_rmse - row["prior_1hz_pos_rmse_m"]) <= 0.0011, f"P4 pos {did}"
        assert abs(vel_rmse - row["prior_1hz_vel_rmse_mps"]) <= 0.0011, f"P4 vel {did}"
        assert abs(ba_mean - row["ba_mean_mps2"]) <= 1e-4, f"P4 ba_mean {did}"
        assert abs(ba_std - row["ba_std_mps2"]) <= 1e-4, f"P4 ba_std {did}"

    # P5: 2D open-sky train (3 drives)
    ekf_model = _make_ekf2d(cfg)
    ref_p5 = pd.read_csv(ekf_csv_dir / "03_2d_ekf_open_sky_check.csv")
    for _, row in ref_p5.iterrows():
        did = row["drive_id"]
        res = run_open_sky_2d(synced[did], cals_2d[did][0], cals_2d[did][1], ekf_model, store_full_P=False)
        mean_nis = float(np.mean(res["nis_per_dof"][10:]))
        pos_rmse = float(np.sqrt(np.mean(res["prior_pos2d_errs"][10:] ** 2)))
        vel_rmse = float(np.sqrt(np.mean(res["prior_vel_errs"][10:] ** 2)))
        ba_mean = float(np.mean(res["x"][:, 4]))
        ba_std = float(np.std(res["x"][:, 4]))
        bg_mean = float(np.mean(res["x"][:, 5]))
        bg_std = float(np.std(res["x"][:, 5]))
        assert abs(mean_nis - row["mean_nis_per_dof"]) <= 0.0011, f"P5 nis {did}"
        assert abs(pos_rmse - row["prior_1hz_pos2d_rmse_m"]) <= 0.0011, f"P5 pos {did}"
        assert abs(vel_rmse - row["prior_1hz_vel_rmse_mps"]) <= 0.0011, f"P5 vel {did}"
        assert abs(ba_mean - row["ba_mean_mps2"]) <= 0.0011, f"P5 ba_mean {did}"
        assert abs(ba_std - row["ba_std_mps2"]) <= 0.0011, f"P5 ba_std {did}"
        assert abs(bg_mean - row["bg_mean_rps"]) <= 1e-5, f"P5 bg_mean {did}"
        assert abs(bg_std - row["bg_std_rps"]) <= 1e-5, f"P5 bg_std {did}"

    # P6: Corridors & 49 scenario set
    ref_cor = pd.read_csv(ekf_csv_dir / "04_2d_ekf_corridors.csv")
    eval_synced = {d["drive_id"]: synced[d["drive_id"]] for d in drives if d["split"] in cfg["scenario"]["export_splits"]}
    got_cor = []
    for did, df in eval_synced.items():
        cinfo = extract_clean_corridors(df, cfg)
        for idx, (cs, ce, cd) in enumerate(cinfo["corridors"], 1):
            got_cor.append((did, idx, cs, ce, cd))
    assert len(got_cor) == len(ref_cor), f"P6 corridor count {len(got_cor)} != {len(ref_cor)}"
    for (did, idx, cs, ce, cd), (_, r) in zip(got_cor, ref_cor.iterrows()):
        assert did == r["drive_id"] and idx == r["corridor_idx"]
        assert abs(cs - r["t_start_s"]) <= 0.06 and abs(ce - r["t_end_s"]) <= 0.06 and abs(cd - r["duration_s"]) <= 0.06

    specs = plan_scenarios(eval_synced, cfg)
    ref_p7 = pd.read_csv(ekf_csv_dir / "05_2d_ekf_replay_metrics.csv")
    got_set = {(s.drive_id, int(s.dur), round(s.t0, 1)) for s in specs}
    ref_set = {(r["drive_id"], int(r["outage_sec"]), round(float(r["start_t_sec"]), 1)) for _, r in ref_p7.iterrows()}
    assert got_set == ref_set, f"P6 scenario set mismatch: {got_set ^ ref_set}"

    # P7: 49 EKF replay metric rows
    pre_steps = int(round(cfg["scenario"]["pre_roll_sec"] / cfg["synchronizer"]["dt_sec"]))
    post_steps = int(round(cfg["scenario"]["post_roll_sec"] / cfg["synchronizer"]["dt_sec"]))
    cache_2d = {
        did: run_open_sky_2d(synced[did], cals_2d[did][0], cals_2d[did][1], ekf_model, store_full_P=True)
        for did in eval_synced
    }
    max_rel_err = 0.0
    for spec, (_, row) in zip(specs, ref_p7.iterrows()):
        assert spec.drive_id == row["drive_id"] and spec.dur == int(row["outage_sec"])
        df = synced[spec.drive_id]
        wprops = describe_window(df, spec.o_start, spec.o_end, cfg)
        ekf_res = run_scenario_2d(
            df, cals_2d[spec.drive_id][0], cals_2d[spec.drive_id][1],
            ekf_model, cache_2d[spec.drive_id], spec.o_start, spec.o_end, pre_steps, post_steps,
        )
        m = compute_ekf2d_metrics(df, ekf_res, spec.o_start, spec.o_end)
        checks = {
            "n_eval_1hz_pts": (wprops["n_eval_1hz_pts"], 0.0, 0.0),
            "mean_speed_mps": (wprops["mean_speed_mps"], 0.06, 0.0),
            "heading_span_deg": (wprops["heading_span_deg"], 0.06, 0.0),
            "max_abs_grade_pct": (wprops["max_abs_grade_pct"], 0.01, 1e-3),
            "ba_entry_mps2": (m["ba_entry_mps2"], 1e-3, 0.0),
            "bg_entry_rps": (m["bg_entry_rps"], 2e-5, 0.0),
            "velocity_rmse_mps": (m["velocity_rmse_mps"], 0.01, 0.025),
            "heading_rmse_deg": (m["heading_rmse_deg"], 0.2, 0.07),
            "pos_2d_rmse_m": (m["pos_2d_rmse_m"], 0.1, 0.035),
            "along_track_rmse_m": (m["along_track_rmse_m"], 0.1, 0.065),
            "cross_track_rmse_m": (m["cross_track_rmse_m"], 0.1, 0.035),
            "max_pos_2d_err_m": (m["max_pos_2d_err_m"], 0.1, 0.035),
            "pos_2d_3sigma_cov_pct": (m["pos_2d_3sigma_cov_pct"], 2.0, 0.0),
            "rec_5s_pos_2d_err_m": (m["rec_5s_pos_2d_err_m"], 0.025, 0.0),
            "rec_15s_pos_2d_err_m": (m["rec_15s_pos_2d_err_m"], 0.025, 0.0),
        }
        for col, (got_v, abs_floor, rtol) in checks.items():
            ref_v = float(row[col])
            tol = max(rtol * abs(ref_v), abs_floor)
            diff = abs(got_v - ref_v)
            assert diff <= tol, f"P7 {spec.drive_id} d={spec.dur} t0={spec.t0} {col}: {got_v} vs {ref_v}"
            if abs(ref_v) > 1e-6:
                max_rel_err = max(max_rel_err, diff / abs(ref_v))

    return {
        "P1_sync_drives": len(ref_p12),
        "P2_calib2d_drives": len(ref_p12),
        "P3_calib1d_drives": len(ref_p3),
        "P4_opensky1d_drives": len(ref_p4),
        "P5_opensky2d_drives": len(ref_p5),
        "P6_corridors": len(got_cor),
        "P6_scenarios": len(specs),
        "P7_replay_rows": len(ref_p7),
        "P7_max_rel_err": max_rel_err,
    }
