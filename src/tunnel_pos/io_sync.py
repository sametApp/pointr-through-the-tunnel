"""I/O, configuration loading, coordinate transforms, and causal 50 Hz IMU synchronization."""

from __future__ import annotations

import copy
import json
import math
from pathlib import Path
from typing import Any

import numpy as np
import pandas as pd


def _parse_override_value(raw: str) -> Any:
    low = raw.strip().lower()
    if low == "true":
        return True
    if low == "false":
        return False
    try:
        return json.loads(raw)
    except json.JSONDecodeError:
        return raw


def load_config(path: str | Path, overrides: list[str] | None = None) -> dict[str, Any]:
    """Load JSON config as a plain dict and apply optional dotted `a.b=val` overrides."""
    with open(path, encoding="utf-8") as f:
        cfg: dict[str, Any] = json.load(f)
    cfg = copy.deepcopy(cfg)

    for item in overrides or []:
        if "=" not in item:
            raise ValueError(f"Override must be 'key=val', got: {item!r}")
        key_path, raw_val = item.split("=", 1)
        parts = [p.strip() for p in key_path.split(".") if p.strip()]
        if not parts:
            raise ValueError(f"Empty override key in: {item!r}")
        cur: Any = cfg
        for part in parts[:-1]:
            if part not in cur or not isinstance(cur[part], dict):
                raise KeyError(f"Config key path not found: {key_path!r}")
            cur = cur[part]
        cur[parts[-1]] = _parse_override_value(raw_val)

    return cfg


def load_tags(path: str | Path) -> dict[str, list[str]]:
    """Load curated scenario tags dictionary."""
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    if not isinstance(data, dict):
        raise ValueError(f"Expected JSON object in {path}")
    return {str(k): [str(t) for t in v] for k, v in data.items()}


def discover_drives(cfg: dict[str, Any]) -> list[dict[str, Any]]:
    """Return ordered list of drive metadata dicts from config split_manifest."""
    data_cfg = cfg["data"]
    root = Path(data_cfg["root"])
    phone = data_cfg["phone_model"]
    manifest = data_cfg["split_manifest"]

    drives: list[dict[str, Any]] = []
    seen_drives: set[str] = set()
    seen_routes: set[str] = set()

    for split_name, entries in manifest.items():
        for entry in entries:
            if "/" in entry:
                route_id, dev = entry.split("/", 1)
                drive_id = entry
            else:
                route_id = entry
                drive_id = f"{entry}/{phone}"
            if drive_id in seen_drives or route_id in seen_routes:
                raise ValueError(f"Duplicate drive/route across splits: {drive_id}")
            seen_drives.add(drive_id)
            seen_routes.add(route_id)
            drives.append({
                "split": split_name,
                "route_id": route_id,
                "drive_id": drive_id,
                "path": root / drive_id,
            })
    return drives


def wrap_angle(angle: float | np.ndarray) -> float | np.ndarray:
    """Wrap angle (scalar or ndarray) to [-pi, pi]."""
    return (angle + np.pi) % (2.0 * np.pi) - np.pi


def latlon_to_enu_m(lat_deg: np.ndarray, lon_deg: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Convert WGS-84 lat/lon arrays (deg) to local East/North meters anchored at index 0."""
    lat0 = float(lat_deg[0])
    lon0 = float(lon_deg[0])
    lat0_rad = math.radians(lat0)
    m_per_deg_lat = (
        111_132.954
        - 559.822 * math.cos(2.0 * lat0_rad)
        + 1.175 * math.cos(4.0 * lat0_rad)
    )
    m_per_deg_lon = (
        111_412.84 * math.cos(lat0_rad)
        - 93.5 * math.cos(3.0 * lat0_rad)
    )
    east_m = (lon_deg - lon0) * m_per_deg_lon
    north_m = (lat_deg - lat0) * m_per_deg_lat
    return east_m, north_m


def legacy_arclength_m(lat_deg: np.ndarray, lon_deg: np.ndarray) -> np.ndarray:
    """Compute 1D KF cumulative along-track arc length (m) using 111_320 m/deg."""
    dlat = np.diff(lat_deg, prepend=lat_deg[0]) * 111_320.0
    dlon = np.diff(lon_deg, prepend=lon_deg[0]) * 111_320.0 * np.cos(np.deg2rad(lat_deg))
    return np.cumsum(np.hypot(dlat, dlon))


def load_and_sync_drive_50hz(
    drive_path: str | Path,
    drive_id: str,
    cfg: dict[str, Any],
) -> tuple[pd.DataFrame, dict[str, Any]]:
    """
    Synchronize 50 Hz IMU (UncalAccel + UncalGyro only) onto a uniform causal grid
    while keeping 1 Hz ground_truth strictly native (NaN between fixes).
    """
    drive_path = Path(drive_path)
    sync_cfg = cfg["synchronizer"]
    dt = float(sync_cfg["dt_sec"])
    max_gap = float(sync_cfg["max_imu_gap_sec"])

    imu = pd.read_csv(
        drive_path / "device_imu.csv",
        usecols=["MessageType", "utcTimeMillis", "MeasurementX", "MeasurementY", "MeasurementZ"],
    ).dropna()
    acc = imu[imu["MessageType"] == "UncalAccel"].sort_values("utcTimeMillis")
    gyr = imu[imu["MessageType"] == "UncalGyro"].sort_values("utcTimeMillis")

    gt_cols = [
        "UnixTimeMillis",
        "LatitudeDegrees",
        "LongitudeDegrees",
        "AltitudeMeters",
        "SpeedMps",
        "BearingDegrees",
    ]
    gt = pd.read_csv(drive_path / "ground_truth.csv", usecols=gt_cols)
    gt = gt.dropna(subset=["UnixTimeMillis", "LatitudeDegrees", "LongitudeDegrees", "SpeedMps"])
    gt = gt.sort_values("UnixTimeMillis").reset_index(drop=True)

    imu_start_ms = int(max(acc["utcTimeMillis"].iloc[0], gyr["utcTimeMillis"].iloc[0]))
    imu_end_ms = int(min(acc["utcTimeMillis"].iloc[-1], gyr["utcTimeMillis"].iloc[-1]))
    gt = gt[(gt["UnixTimeMillis"] >= imu_start_ms) & (gt["UnixTimeMillis"] <= imu_end_ms)].reset_index(drop=True)

    t0_ms = int(gt["UnixTimeMillis"].iloc[0])
    t1_ms = int(gt["UnixTimeMillis"].iloc[-1])
    n_steps = int(round(((t1_ms - t0_ms) * 1e-3) / dt)) + 1
    grid_t = np.arange(n_steps, dtype=np.float64) * dt

    def causal_zoh(df_imu: pd.DataFrame) -> tuple[np.ndarray, np.ndarray]:
        raw_t = (df_imu["utcTimeMillis"].to_numpy(dtype=np.int64) - t0_ms) * 1e-3
        raw_xyz = df_imu[["MeasurementX", "MeasurementY", "MeasurementZ"]].to_numpy(dtype=np.float32)
        idx = np.clip(np.searchsorted(raw_t, grid_t, side="right") - 1, 0, len(raw_t) - 1)
        gap = (grid_t - raw_t[idx]) > max_gap
        return raw_xyz[idx], gap

    acc_50, acc_gap = causal_zoh(acc)
    gyr_50, gyr_gap = causal_zoh(gyr)
    imu_gap = acc_gap | gyr_gap

    gt_t = (gt["UnixTimeMillis"].to_numpy(dtype=np.int64) - t0_ms) * 1e-3
    lat = gt["LatitudeDegrees"].to_numpy(dtype=np.float64)
    lon = gt["LongitudeDegrees"].to_numpy(dtype=np.float64)
    alt_1hz = gt["AltitudeMeters"].to_numpy(dtype=np.float64)
    e_1hz, n_1hz = latlon_to_enu_m(lat, lon)
    s_1hz = legacy_arclength_m(lat, lon)
    v_1hz = gt["SpeedMps"].to_numpy(dtype=np.float32)

    bearing_deg = gt["BearingDegrees"].to_numpy(dtype=np.float64)
    yaw_1hz = wrap_angle(0.5 * np.pi - np.deg2rad(bearing_deg))
    dE = np.diff(e_1hz, prepend=e_1hz[0])
    dN = np.diff(n_1hz, prepend=n_1hz[0])
    track_yaw = np.arctan2(dN, dE)
    nan_b = ~np.isfinite(yaw_1hz)
    yaw_1hz[nan_b] = np.where(np.hypot(dE[nan_b], dN[nan_b]) > 1.0, track_yaw[nan_b], np.nan)

    gt_grid_idx = np.clip(np.round(gt_t / dt).astype(np.int64), 0, n_steps - 1)

    has_gt_fix = np.zeros(n_steps, dtype=bool)
    gt_e_m = np.full(n_steps, np.nan, dtype=np.float64)
    gt_n_m = np.full(n_steps, np.nan, dtype=np.float64)
    gt_alt_m = np.full(n_steps, np.nan, dtype=np.float64)
    gt_speed_mps = np.full(n_steps, np.nan, dtype=np.float32)
    gt_yaw_rad = np.full(n_steps, np.nan, dtype=np.float64)
    gt_s_m = np.full(n_steps, np.nan, dtype=np.float64)

    has_gt_fix[gt_grid_idx] = True
    gt_e_m[gt_grid_idx] = e_1hz
    gt_n_m[gt_grid_idx] = n_1hz
    gt_alt_m[gt_grid_idx] = alt_1hz
    gt_speed_mps[gt_grid_idx] = v_1hz
    gt_yaw_rad[gt_grid_idx] = yaw_1hz
    gt_s_m[gt_grid_idx] = s_1hz

    df = pd.DataFrame({
        "t_sec": grid_t,
        "accel_x": acc_50[:, 0],
        "accel_y": acc_50[:, 1],
        "accel_z": acc_50[:, 2],
        "gyro_x": gyr_50[:, 0],
        "gyro_y": gyr_50[:, 1],
        "gyro_z": gyr_50[:, 2],
        "has_gt_fix": has_gt_fix,
        "imu_gap": imu_gap,
        "gt_e_m": gt_e_m,
        "gt_n_m": gt_n_m,
        "gt_alt_m": gt_alt_m,
        "gt_speed_mps": gt_speed_mps,
        "gt_yaw_rad": gt_yaw_rad,
        "gt_s_m": gt_s_m,
    })

    mov_b = (v_1hz >= 3.0) & np.isfinite(yaw_1hz) & (np.hypot(dE, dN) > 2.0)
    bearing_mae_deg = (
        float(np.degrees(np.mean(np.abs(wrap_angle(yaw_1hz[mov_b] - track_yaw[mov_b])))))
        if mov_b.any()
        else np.nan
    )

    meta = {
        "drive_id": drive_id,
        "total_duration_s": round(float(grid_t[-1]), 1),
        "imu_gap_ratio": round(float(imu_gap.mean()), 5),
        "has_gt_fix_ratio": round(float(has_gt_fix.mean()), 5),
        "avg_ref_hz": round(float(has_gt_fix.sum() / max(grid_t[-1], 1e-6)), 3),
        "bearing_vs_track_mae_deg": round(bearing_mae_deg, 2) if np.isfinite(bearing_mae_deg) else np.nan,
    }
    return df, meta
