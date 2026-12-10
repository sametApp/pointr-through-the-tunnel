"""Kaggle reference CSV parity tests (P1-P7)."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pandas as pd
import pytest

from tunnel_pos.calibration import calibrate_axes_1d, calibrate_axes_2d
from tunnel_pos.corridors import describe_window, extract_clean_corridors, plan_scenarios
from tunnel_pos.ekf2d import EKF2D6State, run_open_sky_2d, run_scenario_2d
from tunnel_pos.export import compute_ekf2d_metrics
from tunnel_pos.io_sync import discover_drives, load_and_sync_drive_50hz
from tunnel_pos.kf1d import LeanKF1D, run_open_sky_1d


@pytest.fixture(scope="module")
def parity_bundle(default_cfg: dict, repo_root: Path) -> dict:
    drives = discover_drives(default_cfg)
    synced = {}
    metas = {}
    cals_1d = {}
    cals_2d = {}
    for d in drives:
        did = d["drive_id"]
        df, meta = load_and_sync_drive_50hz(d["path"], did, default_cfg)
        synced[did] = df
        metas[did] = meta
        cals_1d[did] = calibrate_axes_1d(df, default_cfg["kf_1d"]["cal_sec"], default_cfg["synchronizer"]["dt_sec"])
        cals_2d[did] = calibrate_axes_2d(df, default_cfg["ekf_2d"]["cal_max_sec"], default_cfg["synchronizer"]["dt_sec"])
    return {
        "cfg": default_cfg,
        "drives": drives,
        "synced": synced,
        "metas": metas,
        "cals_1d": cals_1d,
        "cals_2d": cals_2d,
        "ekf_dir": repo_root / "kaggle" / "EKF_WithGyro" / "out_2d_ekf_v2_results" / "data",
        "kf_dir": repo_root / "kaggle" / "1D_KF_WithoutGyro" / "out_results" / "data",
    }


@pytest.mark.parity
@pytest.mark.data
def test_p1_sync_meta_8_drives(parity_bundle: dict) -> None:
    ref = pd.read_csv(parity_bundle["ekf_dir"] / "02_sync_and_calib_quality.csv")
    assert len(ref) == 8
    for _, row in ref.iterrows():
        m = parity_bundle["metas"][row["drive_id"]]
        assert m["total_duration_s"] == pytest.approx(row["total_duration_s"], abs=0.06)
        assert m["imu_gap_ratio"] == pytest.approx(row["imu_gap_ratio"], abs=1e-5)
        assert m["has_gt_fix_ratio"] == pytest.approx(row["has_gt_fix_ratio"], abs=1e-5)
        assert m["bearing_vs_track_mae_deg"] == pytest.approx(row["bearing_vs_track_mae_deg"], abs=0.011)


@pytest.mark.parity
@pytest.mark.data
def test_p2_calib_2d_8_drives(parity_bundle: dict) -> None:
    ref = pd.read_csv(parity_bundle["ekf_dir"] / "02_sync_and_calib_quality.csv")
    for _, row in ref.iterrows():
        cal2 = parity_bundle["cals_2d"][row["drive_id"]][2]
        assert cal2["g0_norm"] == pytest.approx(row["g0_norm"], abs=0.0011)
        assert cal2["cal_used_sec"] == pytest.approx(row["cal_used_sec"], abs=0.06)
        assert cal2["fwd_1hz_corr"] == pytest.approx(row["fwd_1hz_corr"], abs=0.0011)
        assert cal2["lat_1hz_corr"] == pytest.approx(row["lat_1hz_corr"], abs=0.0011)
        assert cal2["yaw_rate_1hz_corr"] == pytest.approx(row["yaw_rate_1hz_corr"], abs=0.0011)
        assert cal2["bg_cal_ref_rps"] == pytest.approx(row["bg_cal_ref_rps"], abs=1e-5)


@pytest.mark.parity
@pytest.mark.data
def test_p3_calib_1d_8_drives(parity_bundle: dict) -> None:
    ref = pd.read_csv(parity_bundle["kf_dir"] / "02_sync_quality.csv")
    assert len(ref) == 8
    for _, row in ref.iterrows():
        cal1 = parity_bundle["cals_1d"][row["drive_id"]][1]
        assert cal1["g_norm"] == pytest.approx(row["g_norm"], abs=0.0011)
        assert cal1["a_long_dv_1hz_corr"] == pytest.approx(row["a_long_dv_1hz_corr"], abs=0.0011)


@pytest.mark.parity
@pytest.mark.data
def test_p4_1d_open_sky_train_3_drives(parity_bundle: dict) -> None:
    cfg = parity_bundle["cfg"]
    k_cfg = cfg["kf_1d"]
    kf = LeanKF1D(
        k_cfg["q_accel"], k_cfg["q_bias"], k_cfg["r_pos_std_m"], k_cfg["r_vel_std_mps"],
        dt=cfg["synchronizer"]["dt_sec"], p0_diag=k_cfg["p0_diag"], imu_gap_cov_scale=k_cfg["imu_gap_cov_scale"],
    )
    ref = pd.read_csv(parity_bundle["kf_dir"] / "03_kf_open_sky_check.csv")
    assert len(ref) == 3
    for _, row in ref.iterrows():
        did = row["drive_id"]
        res = run_open_sky_1d(parity_bundle["synced"][did], parity_bundle["cals_1d"][did][0], kf)
        assert np.mean(res["nis"][10:]) == pytest.approx(row["mean_nis"], abs=0.0011)
        assert np.sqrt(np.mean(res["prior_pos_errs"][10:] ** 2)) == pytest.approx(row["prior_1hz_pos_rmse_m"], abs=0.0011)
        assert np.sqrt(np.mean(res["prior_vel_errs"][10:] ** 2)) == pytest.approx(row["prior_1hz_vel_rmse_mps"], abs=0.0011)
        assert np.mean(res["x"][:, 2]) == pytest.approx(row["ba_mean_mps2"], abs=1e-4)
        assert np.std(res["x"][:, 2]) == pytest.approx(row["ba_std_mps2"], abs=1e-4)


@pytest.mark.parity
@pytest.mark.data
def test_p5_2d_open_sky_train_3_drives(parity_bundle: dict) -> None:
    cfg = parity_bundle["cfg"]
    e_cfg = cfg["ekf_2d"]
    ekf = EKF2D6State(
        e_cfg["q_accel"], e_cfg["q_gyro"], e_cfg["q_ba"], e_cfg["q_bg"],
        e_cfg["r_pos_std_m"], e_cfg["r_vel_std_mps"], e_cfg["r_yaw_std_deg"],
        yaw_min_speed=e_cfg["yaw_update_min_speed_mps"], dt=cfg["synchronizer"]["dt_sec"],
        p0_diag=e_cfg["p0_diag"], imu_gap_cov_scale=e_cfg["imu_gap_cov_scale"],
    )
    ref = pd.read_csv(parity_bundle["ekf_dir"] / "03_2d_ekf_open_sky_check.csv")
    assert len(ref) == 3
    for _, row in ref.iterrows():
        did = row["drive_id"]
        a2, w2, _ = parity_bundle["cals_2d"][did]
        res = run_open_sky_2d(parity_bundle["synced"][did], a2, w2, ekf)
        assert np.mean(res["nis_per_dof"][10:]) == pytest.approx(row["mean_nis_per_dof"], abs=0.0011)
        assert np.sqrt(np.mean(res["prior_pos2d_errs"][10:] ** 2)) == pytest.approx(row["prior_1hz_pos2d_rmse_m"], abs=0.0011)
        assert np.sqrt(np.mean(res["prior_vel_errs"][10:] ** 2)) == pytest.approx(row["prior_1hz_vel_rmse_mps"], abs=0.0011)
        assert np.mean(res["x"][:, 4]) == pytest.approx(row["ba_mean_mps2"], abs=0.0011)
        assert np.std(res["x"][:, 4]) == pytest.approx(row["ba_std_mps2"], abs=0.0011)
        assert np.mean(res["x"][:, 5]) == pytest.approx(row["bg_mean_rps"], abs=1e-5)
        assert np.std(res["x"][:, 5]) == pytest.approx(row["bg_std_rps"], abs=1e-5)


@pytest.mark.parity
@pytest.mark.data
def test_p6_corridors_and_49_scenario_set(parity_bundle: dict) -> None:
    cfg = parity_bundle["cfg"]
    eval_synced = {
        d["drive_id"]: parity_bundle["synced"][d["drive_id"]]
        for d in parity_bundle["drives"]
        if d["split"] in cfg["scenario"]["export_splits"]
    }
    ref_cor = pd.read_csv(parity_bundle["ekf_dir"] / "04_2d_ekf_corridors.csv")
    got_cor = []
    for did, df in eval_synced.items():
        cinfo = extract_clean_corridors(df, cfg)
        for idx, (cs, ce, cd) in enumerate(cinfo["corridors"], 1):
            got_cor.append((did, idx, cs, ce, cd))
    assert len(got_cor) == len(ref_cor)
    for (did, idx, cs, ce, cd), (_, r) in zip(got_cor, ref_cor.iterrows()):
        assert did == r["drive_id"] and idx == r["corridor_idx"]
        assert cs == pytest.approx(r["t_start_s"], abs=0.06)
        assert ce == pytest.approx(r["t_end_s"], abs=0.06)
        assert cd == pytest.approx(r["duration_s"], abs=0.06)

    specs = plan_scenarios(eval_synced, cfg)
    assert len(specs) == 49
    ref_rep = pd.read_csv(parity_bundle["ekf_dir"] / "05_2d_ekf_replay_metrics.csv")
    got_set = {(s.drive_id, int(s.dur), round(s.t0, 1)) for s in specs}
    ref_set = {(r["drive_id"], int(r["outage_sec"]), round(float(r["start_t_sec"]), 1)) for _, r in ref_rep.iterrows()}
    assert got_set == ref_set


@pytest.mark.parity
@pytest.mark.data
def test_p7_ekf_49_replay_metrics(parity_bundle: dict) -> None:
    cfg = parity_bundle["cfg"]
    e_cfg = cfg["ekf_2d"]
    ekf = EKF2D6State(
        e_cfg["q_accel"], e_cfg["q_gyro"], e_cfg["q_ba"], e_cfg["q_bg"],
        e_cfg["r_pos_std_m"], e_cfg["r_vel_std_mps"], e_cfg["r_yaw_std_deg"],
        yaw_min_speed=e_cfg["yaw_update_min_speed_mps"], dt=cfg["synchronizer"]["dt_sec"],
        p0_diag=e_cfg["p0_diag"], imu_gap_cov_scale=e_cfg["imu_gap_cov_scale"],
    )
    eval_synced = {
        d["drive_id"]: parity_bundle["synced"][d["drive_id"]]
        for d in parity_bundle["drives"]
        if d["split"] in cfg["scenario"]["export_splits"]
    }
    specs = plan_scenarios(eval_synced, cfg)
    ref_rep = pd.read_csv(parity_bundle["ekf_dir"] / "05_2d_ekf_replay_metrics.csv")
    assert len(specs) == len(ref_rep) == 49

    pre_steps = int(round(cfg["scenario"]["pre_roll_sec"] / cfg["synchronizer"]["dt_sec"]))
    post_steps = int(round(cfg["scenario"]["post_roll_sec"] / cfg["synchronizer"]["dt_sec"]))
    cache_2d = {
        did: run_open_sky_2d(df, parity_bundle["cals_2d"][did][0], parity_bundle["cals_2d"][did][1], ekf, store_full_P=True)
        for did, df in eval_synced.items()
    }

    for spec, (_, row) in zip(specs, ref_rep.iterrows()):
        assert spec.drive_id == row["drive_id"]
        assert spec.dur == int(row["outage_sec"])
        df = eval_synced[spec.drive_id]
        wprops = describe_window(df, spec.o_start, spec.o_end, cfg)
        a2, w2, _ = parity_bundle["cals_2d"][spec.drive_id]
        ekf_res = run_scenario_2d(df, a2, w2, ekf, cache_2d[spec.drive_id], spec.o_start, spec.o_end, pre_steps, post_steps)
        m = compute_ekf2d_metrics(df, ekf_res, spec.o_start, spec.o_end)

        assert wprops["n_eval_1hz_pts"] == int(row["n_eval_1hz_pts"])
        assert wprops["mean_speed_mps"] == pytest.approx(row["mean_speed_mps"], abs=0.06)
        assert wprops["heading_span_deg"] == pytest.approx(row["heading_span_deg"], abs=0.06)
        assert wprops["max_abs_grade_pct"] == pytest.approx(row["max_abs_grade_pct"], abs=0.01, rel=1e-3)
        assert m["ba_entry_mps2"] == pytest.approx(row["ba_entry_mps2"], abs=1e-3)
        assert m["bg_entry_rps"] == pytest.approx(row["bg_entry_rps"], abs=2e-5)
        assert m["velocity_rmse_mps"] == pytest.approx(row["velocity_rmse_mps"], abs=0.01, rel=0.025)
        assert m["heading_rmse_deg"] == pytest.approx(row["heading_rmse_deg"], abs=0.2, rel=0.07)
        assert m["pos_2d_rmse_m"] == pytest.approx(row["pos_2d_rmse_m"], abs=0.1, rel=0.035)
        assert m["along_track_rmse_m"] == pytest.approx(row["along_track_rmse_m"], abs=0.1, rel=0.065)
        assert m["cross_track_rmse_m"] == pytest.approx(row["cross_track_rmse_m"], abs=0.1, rel=0.035)
        assert m["max_pos_2d_err_m"] == pytest.approx(row["max_pos_2d_err_m"], abs=0.1, rel=0.035)
        assert m["pos_2d_3sigma_cov_pct"] == pytest.approx(row["pos_2d_3sigma_cov_pct"], abs=2.0)
        assert m["rec_5s_pos_2d_err_m"] == pytest.approx(row["rec_5s_pos_2d_err_m"], abs=0.025)
        assert m["rec_15s_pos_2d_err_m"] == pytest.approx(row["rec_15s_pos_2d_err_m"], abs=0.025)
