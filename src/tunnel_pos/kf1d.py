"""Continuous 1D along-track Linear Kalman Filter: state [s, v, b_a]."""

from __future__ import annotations

from typing import Any

import numpy as np
import pandas as pd


class LeanKF1D:
    """1D along-track Linear Kalman Filter with state [s, v, b_a]."""

    def __init__(
        self,
        q_accel: float,
        q_bias: float,
        r_pos_std: float,
        r_vel_std: float,
        dt: float = 0.02,
        p0_diag: list[float] | None = None,
        imu_gap_cov_scale: float = 10.0,
    ):
        self.q_accel = float(q_accel)
        self.q_bias = float(q_bias)
        self.dt = float(dt)

        self.F = np.array([
            [1.0, dt, -0.5 * dt * dt],
            [0.0, 1.0, -dt],
            [0.0, 0.0, 1.0],
        ], dtype=np.float64)
        self.B = np.array([0.5 * dt * dt, dt, 0.0], dtype=np.float64)
        self.H = np.array([
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
        ], dtype=np.float64)

        self.Q = np.outer(self.B, self.B) * (self.q_accel ** 2)
        self.Q[2, 2] += (self.q_bias ** 2) * dt
        self.R = np.diag([r_pos_std ** 2, r_vel_std ** 2])

        self.p0_diag = list(p0_diag) if p0_diag is not None else [25.0, 4.0, 0.25]
        self.imu_gap_cov_scale = float(imu_gap_cov_scale)

        self.x = np.zeros(3, dtype=np.float64)
        self.P = np.diag(self.p0_diag).astype(np.float64)

    def reset(self, s0: float, v0: float, ba0: float = 0.0, P0: np.ndarray | None = None) -> None:
        self.x = np.array([s0, v0, ba0], dtype=np.float64)
        self.P = P0.astype(np.float64).copy() if P0 is not None else np.diag(self.p0_diag).astype(np.float64)

    def predict(self, a_long: float, imu_gap: bool = False) -> None:
        """50 Hz linear time update with non-negative forward speed constraint."""
        self.x = self.F @ self.x + self.B * a_long
        self.x[1] = max(0.0, self.x[1])

        self.P = self.F @ self.P @ self.F.T + self.Q
        if imu_gap:
            self.P = self.P * self.imu_gap_cov_scale

    def update(self, z_s: float, z_v: float) -> float:
        """Native 1 Hz linear measurement update (Joseph form); returns NIS."""
        z = np.array([z_s, z_v], dtype=np.float64)
        y = z - (self.H @ self.x)
        S = self.H @ self.P @ self.H.T + self.R
        S_inv = np.linalg.inv(S)
        K = self.P @ self.H.T @ S_inv

        self.x = self.x + K @ y
        self.x[1] = max(0.0, self.x[1])

        I_KH = np.eye(3) - K @ self.H
        self.P = I_KH @ self.P @ I_KH.T + K @ self.R @ K.T
        return float(y.T @ S_inv @ y)


def run_open_sky_1d(
    df: pd.DataFrame,
    a_long_1d: np.ndarray,
    kf: LeanKF1D,
    store_full_P: bool = False,
) -> dict[str, Any]:
    """Run the 1D KF continuously from t=0 with 50 Hz predict and native 1 Hz updates."""
    n = len(df)
    kf.reset(float(df["gt_s_m"].iloc[0]), float(df["gt_speed_mps"].iloc[0]), ba0=0.0)

    a_arr = np.asarray(a_long_1d)
    gap_arr = df["imu_gap"].to_numpy()
    gt_flag = df["has_gt_fix"].to_numpy()
    gt_s = df["gt_s_m"].to_numpy()
    gt_v = df["gt_speed_mps"].to_numpy()

    x_hist = np.zeros((n, 3), dtype=np.float64)
    p_diag_hist = np.zeros((n, 3), dtype=np.float64)
    P_hist = np.zeros((n, 3, 3), dtype=np.float64) if store_full_P else None

    nis_list: list[float] = []
    prior_pos_errs: list[float] = []
    prior_vel_errs: list[float] = []

    x_hist[0] = kf.x
    p_diag_hist[0] = np.diag(kf.P)
    if store_full_P:
        P_hist[0] = kf.P

    for k in range(1, n):
        kf.predict(float(a_arr[k]), imu_gap=bool(gap_arr[k]))
        if gt_flag[k] and np.isfinite(gt_s[k]) and np.isfinite(gt_v[k]):
            prior_pos_errs.append(float(kf.x[0] - gt_s[k]))
            prior_vel_errs.append(float(kf.x[1] - gt_v[k]))
            nis_list.append(kf.update(float(gt_s[k]), float(gt_v[k])))

        x_hist[k] = kf.x
        p_diag_hist[k] = np.diag(kf.P)
        if store_full_P:
            P_hist[k] = kf.P

    return {
        "x": x_hist,
        "p_diag": p_diag_hist,
        "P": P_hist,
        "nis": nis_list,
        "prior_pos_errs": np.asarray(prior_pos_errs, dtype=np.float64),
        "prior_vel_errs": np.asarray(prior_vel_errs, dtype=np.float64),
    }


def run_scenario_1d(
    df: pd.DataFrame,
    a_long_1d: np.ndarray,
    kf: LeanKF1D,
    open_sky_cache: dict[str, Any],
    o_start: int,
    o_end: int,
    pre_steps: int,
    post_steps: int,
) -> dict[str, Any]:
    """
    Replay 1D KF across 3 seamless phases:
      [pre_start, o_start) open sky, [o_start, o_end) outage, [o_end, post_end) recovery.
    """
    pre_start = max(0, o_start - pre_steps)
    post_end = min(len(df), o_end + post_steps)
    total_n = post_end - pre_start
    pre_n = o_start - pre_start

    x_hist = np.zeros((total_n, 3), dtype=np.float64)
    p_diag_hist = np.zeros((total_n, 3), dtype=np.float64)

    x_hist[:pre_n] = open_sky_cache["x"][pre_start:o_start]
    p_diag_hist[:pre_n] = open_sky_cache["p_diag"][pre_start:o_start]

    init_idx = max(0, o_start - 1)
    kf.reset(
        s0=float(open_sky_cache["x"][init_idx, 0]),
        v0=float(open_sky_cache["x"][init_idx, 1]),
        ba0=float(open_sky_cache["x"][init_idx, 2]),
        P0=open_sky_cache["P"][init_idx],
    )

    a_arr = np.asarray(a_long_1d)
    gap_arr = df["imu_gap"].to_numpy()
    gt_flag = df["has_gt_fix"].to_numpy()
    gt_s = df["gt_s_m"].to_numpy()
    gt_v = df["gt_speed_mps"].to_numpy()

    for k in range(o_start, post_end):
        kf.predict(float(a_arr[k]), imu_gap=bool(gap_arr[k]))
        if k >= o_end and gt_flag[k] and np.isfinite(gt_s[k]) and np.isfinite(gt_v[k]):
            kf.update(float(gt_s[k]), float(gt_v[k]))

        rel_i = k - pre_start
        x_hist[rel_i] = kf.x
        p_diag_hist[rel_i] = np.diag(kf.P)

    return {
        "pre_start": pre_start,
        "post_end": post_end,
        "outage_slice": slice(pre_n, o_end - pre_start),
        "recovery_slice": slice(o_end - pre_start, total_n),
        "x": x_hist,
        "p_diag": p_diag_hist,
    }
