"""Unit tests for tunnel_pos core positioning, geometry, .js export, and live CLI."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pandas as pd
import pytest

from tunnel_pos import __version__
from tunnel_pos.__main__ import main as cli_main
from tunnel_pos.corridors import RoutePolyline
from tunnel_pos.ekf2d import EKF2D6State
from tunnel_pos.export import (
    parse_js_payload,
    validate_bundle_dict,
    validate_data_dir,
    validate_drive_dict,
    write_js_drive,
    write_js_index,
    write_js_scenario,
)
from tunnel_pos.io_sync import load_and_sync_drive_50hz, load_config
from tunnel_pos.kf1d import LeanKF1D


def test_config_and_tags_smoke(repo_root: Path, default_cfg: dict, scenario_tags: dict) -> None:
    assert __version__ == "0.2.0"
    assert default_cfg["version"] == "0.2.0"
    assert default_cfg["seed"] == 42
    assert default_cfg["corridors"]["min_warmup_sec"] == 90.0
    assert default_cfg["export"]["rate_hz"] == 50
    assert len(scenario_tags) == 49

    overridden = load_config(
        repo_root / "configs" / "default_config.json",
        overrides=["ekf_2d.q_gyro=0.10", "export.rate_hz=50", "display.sigma_multiplier=2.5"],
    )
    assert overridden["ekf_2d"]["q_gyro"] == pytest.approx(0.10)
    assert overridden["display"]["sigma_multiplier"] == pytest.approx(2.5)


def test_zoh_causality_and_imu_gap(tmp_path: Path, default_cfg: dict) -> None:
    """Verify causal ZOH never peeks into future IMU samples and flags > max_imu_gap_sec."""
    t0_ms = 1_700_000_000_000
    gt = pd.DataFrame({
        "UnixTimeMillis": [t0_ms, t0_ms + 1000, t0_ms + 2000],
        "LatitudeDegrees": [37.4000, 37.4002, 37.4004],
        "LongitudeDegrees": [-122.1000, -122.1000, -122.1000],
        "AltitudeMeters": [10.0, 10.0, 10.0],
        "SpeedMps": [20.0, 20.0, 20.0],
        "BearingDegrees": [0.0, 0.0, 0.0],
    })
    gt.to_csv(tmp_path / "ground_truth.csv", index=False)

    # Place a step change at t = 1.000 s (exactly step 50) and a 0.50 s gap between t=0.10 s and t=0.60 s
    acc_times = [t0_ms, t0_ms + 100, t0_ms + 600, t0_ms + 1000, t0_ms + 2000]
    acc_vals = [1.0, 2.0, 3.0, 99.0, 100.0]
    rows = []
    for t_ms, v in zip(acc_times, acc_vals):
        rows.append({"MessageType": "UncalAccel", "utcTimeMillis": t_ms, "MeasurementX": v, "MeasurementY": 0.0, "MeasurementZ": 9.81})
        rows.append({"MessageType": "UncalGyro", "utcTimeMillis": t_ms, "MeasurementX": 0.0, "MeasurementY": 0.0, "MeasurementZ": 0.0})
    pd.DataFrame(rows).to_csv(tmp_path / "device_imu.csv", index=False)

    df, _ = load_and_sync_drive_50hz(tmp_path, "SYNTH/Phone", default_cfg)
    # Before t=1.000s (step 49 -> t=0.98s), accel_x must be 3.0, NEVER 99.0 (strictly causal)
    assert df["accel_x"].iloc[49] == pytest.approx(3.0)
    assert df["accel_x"].iloc[50] == pytest.approx(99.0)
    # At t=0.50s (step 25), last sample was t=0.10s -> 0.40s > 0.25s => imu_gap=True
    assert bool(df["imu_gap"].iloc[25]) is True
    assert bool(df["imu_gap"].iloc[5]) is False


def test_route_polyline_interpolation_extrapolation_and_projection() -> None:
    # Include a duplicate zero-ds point in the middle to verify deduplication
    s = np.array([0.0, 10.0, 10.0, 20.0])
    e = np.array([0.0, 10.0, 10.0, 10.0])
    n = np.array([0.0, 0.0, 0.0, 10.0])
    poly = RoutePolyline(s, e, n)
    assert len(poly.s_m) == 3

    # Exact interior & midpoint interpolation
    e_mid, n_mid = poly.xy_at(5.0)
    assert (e_mid, n_mid) == pytest.approx((5.0, 0.0))
    e_turn, n_turn = poly.xy_at(15.0)
    assert (e_turn, n_turn) == pytest.approx((10.0, 5.0))

    # Endpoint tangent extrapolation below s_min and above s_max
    assert poly.xy_at(-5.0) == pytest.approx((-5.0, 0.0))
    assert poly.xy_at(25.0) == pytest.approx((10.0, 15.0))

    # Vectorized nearest-point projection
    s_proj = poly.project_s(np.array([4.0, 12.0]), np.array([1.0, 6.0]))
    assert s_proj[0] == pytest.approx(4.0)
    assert s_proj[1] == pytest.approx(16.0)


def test_ekf_analytic_jacobian_vs_finite_difference() -> None:
    dt = 0.02
    eps = 1e-6
    rng = np.random.default_rng(42)
    for _ in range(10):
        x = np.array([
            rng.uniform(-1000, 1000),
            rng.uniform(-1000, 1000),
            rng.uniform(2.0, 35.0),
            rng.uniform(-math.pi, math.pi),
            rng.uniform(-0.5, 0.5),
            rng.uniform(-0.02, 0.02),
        ], dtype=np.float64)
        a_long = float(rng.uniform(-3.0, 3.0))
        w_yaw = float(rng.uniform(-0.2, 0.2))

        F_analytic = EKF2D6State.jacobian_F(x, a_long, w_yaw, dt)
        F_num = np.zeros((6, 6), dtype=np.float64)
        for j in range(6):
            dx = np.zeros(6, dtype=np.float64)
            dx[j] = eps
            f_plus = EKF2D6State.step_kinematics(x + dx, a_long, w_yaw, dt)
            f_minus = EKF2D6State.step_kinematics(x - dx, a_long, w_yaw, dt)
            F_num[:, j] = (f_plus - f_minus) / (2.0 * eps)

        assert np.allclose(F_analytic, F_num, atol=1e-6, rtol=1e-6)


def test_kf1d_and_ekf2d_covariance_psd_and_nonnegative_speed() -> None:
    kf = LeanKF1D(1.5, 0.002, 3.0, 0.4)
    kf.reset(0.0, 1.0, 0.0)
    for k in range(200):
        kf.predict(-5.0, imu_gap=(k == 50))
        assert kf.x[1] >= 0.0
        if k % 50 == 0:
            kf.update(float(kf.x[0]), 0.5)
            assert kf.x[1] >= 0.0
        assert np.allclose(kf.P, kf.P.T, atol=1e-10)
        assert np.min(np.linalg.eigvalsh(kf.P)) >= -1e-12

    ekf = EKF2D6State(1.5, 0.03, 0.002, 0.00008, 3.0, 0.4, 5.0)
    ekf.reset(0.0, 0.0, 1.0, 0.3)
    for k in range(200):
        ekf.predict(-5.0, 0.05, imu_gap=(k == 50))
        assert ekf.x[2] >= 0.0
        if k % 50 == 0:
            ekf.update(float(ekf.x[0]), float(ekf.x[1]), 0.5, 0.3)
            assert ekf.x[2] >= 0.0
        assert np.allclose(ekf.P, ekf.P.T, atol=1e-10)
        assert np.min(np.linalg.eigvalsh(ekf.P)) >= -1e-12


def _make_minimal_bundle(n: int = 5) -> dict:
    zeros = [0.0] * n
    ones = [1.0] * n
    return {
        "schema_version": "1.0",
        "scenario": {
            "id": "SYNTH__t0010__d002",
            "route_id": "SYNTH",
            "drive_id": "SYNTH/Phone",
            "split": "custom",
            "t0_sec": 10.0,
            "duration_sec": 2,
            "pre_roll_sec": 1,
            "post_roll_sec": 1,
            "tags": ["custom"],
            "properties": {"length_m": 20.0, "mean_speed_mps": 10.0, "heading_span_deg": 0.0, "max_abs_grade_pct": 0.0},
        },
        "time": {"rate_hz": 50, "t_start_rel": -1.0, "n_samples": n},
        "route": {"s_m": [0.0, 50.0], "e_m": [0.0, 50.0], "n_m": [0.0, 0.0], "s_entry_m": 10.0, "s_exit_m": 30.0},
        "gt": {"e_m": zeros, "n_m": zeros, "s_m": zeros, "v_mps": ones},
        "sensors": {"a_long_mps2": zeros, "w_yaw_rps": zeros},
        "gps_fixes": {"t_rel": [-1.0, 2.0], "e_m": [0.0, 30.0], "n_m": [0.0, 0.0]},
        "callout": {
            "distance_before_exit_m": 5.0, "s_trigger_m": 25.0, "e_m": 25.0, "n_m": 0.0,
            "t_gt_rel": 1.5, "kf1d": None, "ekf2d": None,
        },
        "estimators": {
            "kf1d": {"label": "1D KF", "e_m": zeros, "n_m": zeros, "s_m": zeros, "v_mps": ones, "sigma_pos_m": ones, "err_m": zeros},
            "ekf2d": {"label": "EKF 2D", "e_m": zeros, "n_m": zeros, "v_mps": ones, "heading_rad": zeros, "sigma_pos_m": ones, "err_m": zeros},
        },
        "metrics": {"kf1d": {"pos_2d_rmse_m": 0.0}, "ekf2d": {"pos_2d_rmse_m": 0.0}},
    }


def _make_minimal_drive(n_steps: int = 10) -> dict:
    zeros = [0.0] * n_steps
    return {
        "schema_version": "2.0",
        "route_id": "SYNTH",
        "drive_id": "SYNTH/Phone",
        "split": "custom",
        "dt_sec": 0.02,
        "rate_hz": 50,
        "n_steps": n_steps,
        "imu_50hz": {
            "a_long_1d": list(zeros),
            "a_long_2d": list(zeros),
            "w_yaw_2d": list(zeros),
            "imu_gap_indices": [],
        },
        "gt_1hz": {
            "grid_idx": [0, 5, 9],
            "t_sec": [0.0, 0.1, 0.18],
            "s_m": [0.0, 10.0, 18.0],
            "e_m": [0.0, 10.0, 18.0],
            "n_m": [0.0, 0.0, 0.0],
            "alt_m": [10.0, None, 10.2],
            "v_mps": [10.0, 10.0, 10.0],
            "yaw_rad": [0.0, None, 0.0],
        },
    }


def test_js_roundtrip_and_validation_errors(tmp_path: Path, default_cfg: dict) -> None:
    # v1.0 offline bundle roundtrip & errors
    v1_dir = tmp_path / "v1"
    bundle = _make_minimal_bundle()
    validate_bundle_dict(bundle)

    js_path = write_js_scenario(v1_dir, bundle)
    parsed = parse_js_payload(js_path)
    assert parsed == bundle

    index_v1 = {
        "routes": [{"route_id": "SYNTH", "drive_id": "SYNTH/Phone", "label": "SYNTH", "split": "custom", "scenario_ids": ["SYNTH__t0010__d002"]}],
        "scenarios": [{"id": "SYNTH__t0010__d002", "route_id": "SYNTH", "label": "2 s · Custom", "duration_sec": 2, "tags": ["custom"], "js": "scenarios/SYNTH__t0010__d002.js", "summary": {}}],
    }
    write_js_index(v1_dir, index_v1)
    assert validate_data_dir(v1_dir) == ["SYNTH__t0010__d002"]

    bad_nan = _make_minimal_bundle()
    bad_nan["gt"]["e_m"][0] = float("nan")
    with pytest.raises(ValueError, match="Non-finite"):
        validate_bundle_dict(bad_nan)

    bad_gps = _make_minimal_bundle()
    bad_gps["gps_fixes"]["t_rel"].append(1.0)
    bad_gps["gps_fixes"]["e_m"].append(15.0)
    bad_gps["gps_fixes"]["n_m"].append(0.0)
    with pytest.raises(ValueError, match="inside outage"):
        validate_bundle_dict(bad_gps)

    # v2.0 live drive roundtrip & errors
    v2_dir = tmp_path / "v2"
    drive = _make_minimal_drive(n_steps=10)
    validate_drive_dict(drive)
    drive_path = write_js_drive(v2_dir, drive)
    assert parse_js_payload(drive_path) == drive

    index_v2 = {
        "schema_version": "2.0",
        "defaults": {
            "dt_sec": default_cfg["synchronizer"]["dt_sec"],
            "rate_hz": default_cfg["synchronizer"]["target_hz"],
            "pre_roll_sec": default_cfg["scenario"]["pre_roll_sec"],
            "post_roll_sec": default_cfg["scenario"]["post_roll_sec"],
            "kf_1d": default_cfg["kf_1d"],
            "ekf_2d": default_cfg["ekf_2d"],
        },
        "routes": [{
            "route_id": "SYNTH",
            "drive_id": "SYNTH/Phone",
            "label": "SYNTH",
            "split": "custom",
            "drive_js": "drives/SYNTH.js",
            "scenario_ids": ["SYNTH__t0000__d001"],
        }],
        "scenarios": [{
            "id": "SYNTH__t0000__d001",
            "route_id": "SYNTH",
            "drive_id": "SYNTH/Phone",
            "split": "custom",
            "label": "1 s · Custom",
            "t0_sec": 0.0,
            "duration_sec": 1,
            "o_start": 2,
            "o_end": 7,
            "pre_roll_sec": 1,
            "post_roll_sec": 1,
            "tags": ["custom"],
            "properties": {"length_m": 10.0, "mean_speed_mps": 10.0, "heading_span_deg": 0.0, "max_abs_grade_pct": 0.0},
            "default_summary": {"kf1d_pos_rmse_m": 1.0, "ekf2d_pos_rmse_m": 1.0, "ekf2d_vel_rmse_mps": 0.1},
        }],
    }
    write_js_index(v2_dir, index_v2)
    assert validate_data_dir(v2_dir) == ["SYNTH__t0000__d001"]

    bad_drive = _make_minimal_drive(n_steps=10)
    bad_drive["imu_50hz"]["a_long_2d"][0] = float("nan")
    with pytest.raises(ValueError, match="Non-finite"):
        validate_drive_dict(bad_drive)

    bad_grid = _make_minimal_drive(n_steps=10)
    bad_grid["gt_1hz"]["grid_idx"] = [0, 5, 5]
    with pytest.raises(ValueError, match="strictly increasing"):
        validate_drive_dict(bad_grid)

    bad_idx_dir = tmp_path / "v2_bad_bounds"
    write_js_drive(bad_idx_dir, drive)
    index_bad = dict(index_v2)
    index_bad["scenarios"] = [dict(index_v2["scenarios"][0], o_end=10)]
    write_js_index(bad_idx_dir, index_bad)
    with pytest.raises(ValueError, match="Invalid outage bounds"):
        validate_data_dir(bad_idx_dir)


@pytest.mark.data
def test_live_single_scenario_cli_with_set_override(tmp_path: Path) -> None:
    # 1. Default v2.0 live drive export + --set defaults + preserving existing scenarios
    v2_default = tmp_path / "v2_default"
    v2_tuned = tmp_path / "v2_tuned"

    rc1 = cli_main([
        "export", "--drive", "2021-03-16-US-MTV-3", "--t0", "420", "--duration", "60",
        "--out", str(v2_default),
    ])
    rc2 = cli_main([
        "export", "--drive", "2021-03-16-US-MTV-3", "--t0", "420", "--duration", "60",
        "--out", str(v2_tuned), "--set", "ekf_2d.q_gyro=0.10",
    ])
    assert rc1 == 0 and rc2 == 0
    assert validate_data_dir(v2_default) == ["2021-03-16-US-MTV-3__t0420__d060"]
    assert validate_data_dir(v2_tuned) == ["2021-03-16-US-MTV-3__t0420__d060"]

    idx1 = parse_js_payload(v2_default / "index.js")
    idx2 = parse_js_payload(v2_tuned / "index.js")
    assert idx1["schema_version"] == "2.0"
    assert idx1["defaults"]["ekf_2d"]["q_gyro"] == pytest.approx(0.03)
    assert idx2["defaults"]["ekf_2d"]["q_gyro"] == pytest.approx(0.10)
    assert idx1["scenarios"][0]["tags"] == ["custom"]
    assert (v2_default / "drives" / "2021-03-16-US-MTV-3.js").exists()

    # Inserting a second scenario preserves the existing one
    rc3 = cli_main([
        "export", "--drive", "2021-03-16-US-MTV-3", "--t0", "700", "--duration", "30",
        "--out", str(v2_default),
    ])
    assert rc3 == 0
    assert validate_data_dir(v2_default) == [
        "2021-03-16-US-MTV-3__t0700__d030",
        "2021-03-16-US-MTV-3__t0420__d060",
    ]

    # 2. Legacy v1.0 --offline-bundles export + --set override
    v1_default = tmp_path / "v1_default"
    v1_tuned = tmp_path / "v1_tuned"

    rc4 = cli_main([
        "export", "--offline-bundles", "--drive", "2021-03-16-US-MTV-3", "--t0", "420", "--duration", "60",
        "--out", str(v1_default),
    ])
    rc5 = cli_main([
        "export", "--offline-bundles", "--drive", "2021-03-16-US-MTV-3", "--t0", "420", "--duration", "60",
        "--out", str(v1_tuned), "--set", "ekf_2d.q_gyro=0.10",
    ])
    assert rc4 == 0 and rc5 == 0
    assert validate_data_dir(v1_default) == ["2021-03-16-US-MTV-3__t0420__d060"]
    assert validate_data_dir(v1_tuned) == ["2021-03-16-US-MTV-3__t0420__d060"]

    b1 = parse_js_payload(v1_default / "scenarios" / "2021-03-16-US-MTV-3__t0420__d060.js")
    b2 = parse_js_payload(v1_tuned / "scenarios" / "2021-03-16-US-MTV-3__t0420__d060.js")
    assert b1["scenario"]["tags"] == ["custom"]
    # Higher q_gyro must increase predicted position uncertainty sigma_pos_m inside the outage
    assert max(b2["estimators"]["ekf2d"]["sigma_pos_m"]) > max(b1["estimators"]["ekf2d"]["sigma_pos_m"])
