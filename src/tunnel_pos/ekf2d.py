"""Continuous 6-state 2D Extended Kalman Filter: state [E, N, v, psi, b_a, b_g]."""

from __future__ import annotations

import math
from typing import Any

import numpy as np
import pandas as pd

from .io_sync import wrap_angle


class EKF2D6State:
    """6-state 2D Extended Kalman Filter: x = [E, N, v, psi, b_a, b_g]."""

    def __init__(
        self,
        q_accel: float,
        q_gyro: float,
        q_ba: float,
        q_bg: float,
        r_pos_std: float,
        r_vel_std: float,
        r_yaw_std_deg: float,
        yaw_min_speed: float = 2.0,
        dt: float = 0.02,
        p0_diag: list[float] | None = None,
        imu_gap_cov_scale: float = 10.0,
    ):
        self.q_accel_sq = float(q_accel) ** 2
        self.q_gyro_sq = float(q_gyro) ** 2
        self.q_ba_step = (float(q_ba) ** 2) * dt
        self.q_bg_step = (float(q_bg) ** 2) * dt
        self.dt = float(dt)

        self.yaw_min_speed = float(yaw_min_speed)
        self.p0_diag = list(p0_diag) if p0_diag is not None else [25.0, 25.0, 4.0, 0.25, 0.25, 0.0004]
        self.imu_gap_cov_scale = float(imu_gap_cov_scale)

        self.H3 = np.zeros((3, 6), dtype=np.float64)
        self.H3[0, 0] = 1.0
        self.H3[1, 1] = 1.0
        self.H3[2, 2] = 1.0

        self.H4 = np.zeros((4, 6), dtype=np.float64)
        self.H4[0, 0] = 1.0
        self.H4[1, 1] = 1.0
        self.H4[2, 2] = 1.0
        self.H4[3, 3] = 1.0

        r_yaw_rad = math.radians(r_yaw_std_deg)
        self.R3 = np.diag([r_pos_std ** 2, r_pos_std ** 2, r_vel_std ** 2])
        self.R4 = np.diag([r_pos_std ** 2, r_pos_std ** 2, r_vel_std ** 2, r_yaw_rad ** 2])
        self.I6 = np.eye(6, dtype=np.float64)

        self.x = np.zeros(6, dtype=np.float64)
        self.P = np.diag(self.p0_diag).astype(np.float64)

    def reset(
        self,
        e0: float,
        n0: float,
        v0: float,
        psi0: float,
        ba0: float = 0.0,
        bg0: float = 0.0,
        P0: np.ndarray | None = None,
    ) -> None:
        psi0_clean = float(wrap_angle(psi0)) if np.isfinite(psi0) else 0.0
        self.x = np.array([e0, n0, v0, psi0_clean, ba0, bg0], dtype=np.float64)
        self.P = P0.astype(np.float64).copy() if P0 is not None else np.diag(self.p0_diag).astype(np.float64)

    @staticmethod
    def step_kinematics(x: np.ndarray, a_long: float, w_yaw: float, dt: float) -> np.ndarray:
        """Evaluate 1-step midpoint nonlinear kinematics without clamping v or wrapping psi."""
        dt2_half = 0.5 * dt * dt
        E, N, v, psi, ba, bg = x
        a_eff = a_long - ba
        w_eff = w_yaw - bg
        psi_mid = psi + 0.5 * w_eff * dt
        ds = v * dt + dt2_half * a_eff
        return np.array([
            E + ds * math.cos(psi_mid),
            N + ds * math.sin(psi_mid),
            v + a_eff * dt,
            psi + w_eff * dt,
            ba,
            bg,
        ], dtype=np.float64)

    @staticmethod
    def jacobian_F(x: np.ndarray, a_long: float, w_yaw: float, dt: float) -> np.ndarray:
        """Compute analytic 6x6 state-transition Jacobian F_k."""
        dt2_half = 0.5 * dt * dt
        _, _, v, psi, ba, bg = x
        a_eff = a_long - ba
        w_eff = w_yaw - bg
        psi_mid = psi + 0.5 * w_eff * dt
        c_mid = math.cos(psi_mid)
        s_mid = math.sin(psi_mid)
        ds = v * dt + dt2_half * a_eff

        F = np.eye(6, dtype=np.float64)
        F[0, 2] = dt * c_mid
        F[0, 3] = -ds * s_mid
        F[0, 4] = -dt2_half * c_mid
        F[0, 5] = 0.5 * ds * dt * s_mid

        F[1, 2] = dt * s_mid
        F[1, 3] = ds * c_mid
        F[1, 4] = -dt2_half * s_mid
        F[1, 5] = -0.5 * ds * dt * c_mid

        F[2, 4] = -dt
        F[3, 5] = -dt
        return F

    def predict(self, a_long: float, w_yaw: float, imu_gap: bool = False) -> None:
        """50 Hz nonlinear midpoint kinematics + analytic 6x6 Jacobian & Q propagation."""
        dt = self.dt
        dt2_half = 0.5 * dt * dt

        E, N, v, psi, ba, bg = self.x
        a_eff = a_long - ba
        w_eff = w_yaw - bg

        psi_mid = psi + 0.5 * w_eff * dt
        c_mid = math.cos(psi_mid)
        s_mid = math.sin(psi_mid)
        ds = v * dt + dt2_half * a_eff

        F = self.jacobian_F(self.x, a_long, w_yaw, dt)

        self.x[0] = E + ds * c_mid
        self.x[1] = N + ds * s_mid
        self.x[2] = max(0.0, v + a_eff * dt)
        self.x[3] = float(wrap_angle(psi + w_eff * dt))

        ga0 = dt2_half * c_mid
        ga1 = dt2_half * s_mid
        ga2 = dt
        gw0 = -0.5 * ds * dt * s_mid
        gw1 = 0.5 * ds * dt * c_mid
        gw3 = dt

        qa2 = self.q_accel_sq
        qw2 = self.q_gyro_sq
        Q = np.zeros((6, 6), dtype=np.float64)

        Q[0, 0] = ga0 * ga0 * qa2 + gw0 * gw0 * qw2
        Q[0, 1] = ga0 * ga1 * qa2 + gw0 * gw1 * qw2
        Q[1, 0] = Q[0, 1]
        Q[0, 2] = ga0 * ga2 * qa2
        Q[2, 0] = Q[0, 2]
        Q[0, 3] = gw0 * gw3 * qw2
        Q[3, 0] = Q[0, 3]

        Q[1, 1] = ga1 * ga1 * qa2 + gw1 * gw1 * qw2
        Q[1, 2] = ga1 * ga2 * qa2
        Q[2, 1] = Q[1, 2]
        Q[1, 3] = gw1 * gw3 * qw2
        Q[3, 1] = Q[1, 3]

        Q[2, 2] = ga2 * ga2 * qa2
        Q[3, 3] = gw3 * gw3 * qw2
        Q[4, 4] = self.q_ba_step
        Q[5, 5] = self.q_bg_step

        self.P = F @ self.P @ F.T + Q
        if imu_gap:
            self.P = self.P * self.imu_gap_cov_scale

    def update(self, z_e: float, z_n: float, z_v: float, z_psi: float = np.nan) -> tuple[float, int]:
        """Native 1 Hz EKF update (Joseph form); returns (nis, dof)."""
        use_yaw = np.isfinite(z_psi) and (z_v >= self.yaw_min_speed)
        if use_yaw:
            H, R = self.H4, self.R4
            y = np.array([
                z_e - self.x[0],
                z_n - self.x[1],
                z_v - self.x[2],
                float(wrap_angle(z_psi - self.x[3])),
            ], dtype=np.float64)
            dof = 4
        else:
            H, R = self.H3, self.R3
            y = np.array([
                z_e - self.x[0],
                z_n - self.x[1],
                z_v - self.x[2],
            ], dtype=np.float64)
            dof = 3

        S = H @ self.P @ H.T + R
        S_inv = np.linalg.inv(S)
        K = self.P @ H.T @ S_inv

        self.x = self.x + K @ y
        self.x[2] = max(0.0, self.x[2])
        self.x[3] = float(wrap_angle(self.x[3]))

        I_KH = self.I6 - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        nis = float(y.T @ S_inv @ y)
        return nis, dof


def run_open_sky_2d(
    df: pd.DataFrame,
    a_long_2d: np.ndarray,
    w_yaw_2d: np.ndarray,
    ekf: EKF2D6State,
    store_full_P: bool = False,
) -> dict[str, Any]:
    """Run the 6-state 2D EKF continuously from t=0 with 50 Hz predict and native 1 Hz updates."""
    n = len(df)
    gt_e = df["gt_e_m"].to_numpy()
    gt_n = df["gt_n_m"].to_numpy()
    gt_v = df["gt_speed_mps"].to_numpy()
    gt_yaw = df["gt_yaw_rad"].to_numpy()

    valid_y = np.flatnonzero(np.isfinite(gt_yaw))
    psi0 = float(gt_yaw[valid_y[0]]) if len(valid_y) > 0 else 0.0
    ekf.reset(float(gt_e[0]), float(gt_n[0]), float(gt_v[0]), psi0, ba0=0.0, bg0=0.0)

    a_arr = np.asarray(a_long_2d, dtype=np.float64)
    w_arr = np.asarray(w_yaw_2d, dtype=np.float64)
    gap_arr = df["imu_gap"].to_numpy()
    gt_flag = df["has_gt_fix"].to_numpy()

    x_hist = np.zeros((n, 6), dtype=np.float64)
    p_en_hist = np.zeros((n, 2, 2), dtype=np.float64)
    P_hist = np.zeros((n, 6, 6), dtype=np.float64) if store_full_P else None

    nis_norm_list: list[float] = []
    prior_pos2d_errs: list[float] = []
    prior_vel_errs: list[float] = []

    x_hist[0] = ekf.x
    p_en_hist[0] = ekf.P[:2, :2]
    if store_full_P:
        P_hist[0] = ekf.P

    for k in range(1, n):
        ekf.predict(a_arr[k], w_arr[k], imu_gap=bool(gap_arr[k]))
        if gt_flag[k] and np.isfinite(gt_e[k]) and np.isfinite(gt_n[k]) and np.isfinite(gt_v[k]):
            prior_pos2d_errs.append(math.hypot(ekf.x[0] - gt_e[k], ekf.x[1] - gt_n[k]))
            prior_vel_errs.append(float(ekf.x[2] - gt_v[k]))
            nis, dof = ekf.update(float(gt_e[k]), float(gt_n[k]), float(gt_v[k]), float(gt_yaw[k]))
            nis_norm_list.append(nis / dof)

        x_hist[k] = ekf.x
        p_en_hist[k] = ekf.P[:2, :2]
        if store_full_P:
            P_hist[k] = ekf.P

    return {
        "x": x_hist,
        "p_en": p_en_hist,
        "P": P_hist,
        "nis_per_dof": nis_norm_list,
        "prior_pos2d_errs": np.asarray(prior_pos2d_errs, dtype=np.float64),
        "prior_vel_errs": np.asarray(prior_vel_errs, dtype=np.float64),
    }


def run_scenario_2d(
    df: pd.DataFrame,
    a_long_2d: np.ndarray,
    w_yaw_2d: np.ndarray,
    ekf: EKF2D6State,
    open_sky_cache: dict[str, Any],
    o_start: int,
    o_end: int,
    pre_steps: int,
    post_steps: int,
) -> dict[str, Any]:
    """
    Replay 6-state 2D EKF across 3 seamless phases:
      [pre_start, o_start) open sky, [o_start, o_end) outage, [o_end, post_end) recovery.
    """
    pre_start = max(0, o_start - pre_steps)
    post_end = min(len(df), o_end + post_steps)
    total_n = post_end - pre_start
    pre_n = o_start - pre_start

    x_hist = np.zeros((total_n, 6), dtype=np.float64)
    p_en_hist = np.zeros((total_n, 2, 2), dtype=np.float64)

    x_hist[:pre_n] = open_sky_cache["x"][pre_start:o_start]
    p_en_hist[:pre_n] = open_sky_cache["p_en"][pre_start:o_start]

    init_idx = max(0, o_start - 1)
    x_init = open_sky_cache["x"][init_idx]
    ekf.reset(
        e0=float(x_init[0]),
        n0=float(x_init[1]),
        v0=float(x_init[2]),
        psi0=float(x_init[3]),
        ba0=float(x_init[4]),
        bg0=float(x_init[5]),
        P0=open_sky_cache["P"][init_idx],
    )

    a_arr = np.asarray(a_long_2d, dtype=np.float64)
    w_arr = np.asarray(w_yaw_2d, dtype=np.float64)
    gap_arr = df["imu_gap"].to_numpy()
    gt_flag = df["has_gt_fix"].to_numpy()
    gt_e = df["gt_e_m"].to_numpy()
    gt_n = df["gt_n_m"].to_numpy()
    gt_v = df["gt_speed_mps"].to_numpy()
    gt_yaw = df["gt_yaw_rad"].to_numpy()

    for k in range(o_start, post_end):
        ekf.predict(a_arr[k], w_arr[k], imu_gap=bool(gap_arr[k]))
        if k >= o_end and gt_flag[k] and np.isfinite(gt_e[k]) and np.isfinite(gt_n[k]) and np.isfinite(gt_v[k]):
            ekf.update(float(gt_e[k]), float(gt_n[k]), float(gt_v[k]), float(gt_yaw[k]))

        rel_i = k - pre_start
        x_hist[rel_i] = ekf.x
        p_en_hist[rel_i] = ekf.P[:2, :2]

    return {
        "pre_start": pre_start,
        "post_end": post_end,
        "outage_slice": slice(pre_n, o_end - pre_start),
        "recovery_slice": slice(o_end - pre_start, total_n),
        "x": x_hist,
        "p_en": p_en_hist,
    }
