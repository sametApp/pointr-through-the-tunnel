"""Clean highway corridor extraction, scenario planning, window stats, and RoutePolyline."""

from __future__ import annotations

from typing import Any, NamedTuple

import numpy as np
import pandas as pd

from .io_sync import wrap_angle


class ScenarioSpec(NamedTuple):
    drive_id: str
    split: str
    dur: int
    t0: float
    o_start: int
    o_end: int


def extract_clean_corridors(df: pd.DataFrame, cfg: dict[str, Any]) -> dict[str, Any]:
    """Scan native 1 Hz GT across the drive and return contiguous U-turn-free highway corridors."""
    cor_cfg = cfg["corridors"]
    min_speed = float(cor_cfg["min_speed_mps"])
    max_yr = float(cor_cfg["max_yaw_rate_dps"])
    turn_buf = float(cor_cfg["turn_buffer_sec"])
    min_len = float(cor_cfg["min_corridor_len_sec"])

    m = df["has_gt_fix"].to_numpy()
    gt_t = df["t_sec"].to_numpy()[m]
    gt_e = df["gt_e_m"].to_numpy()[m]
    gt_n = df["gt_n_m"].to_numpy()[m]
    gt_v = df["gt_speed_mps"].to_numpy(dtype=np.float64)[m]
    gt_yaw = df["gt_yaw_rad"].to_numpy()[m]

    dt_1hz = np.maximum(np.diff(gt_t, prepend=gt_t[0] - 1.0), 1e-6)
    dyaw_deg = np.abs(np.degrees(wrap_angle(np.diff(gt_yaw, prepend=gt_yaw[0]))))
    dyaw_dps_raw = dyaw_deg / dt_1hz
    dyaw_dps_raw[0] = 0.0
    dyaw_dps = (
        np.convolve(dyaw_dps_raw, np.ones(3) / 3.0, mode="same")
        if len(dyaw_dps_raw) >= 3
        else dyaw_dps_raw
    )

    bad = (gt_v < min_speed) | (dyaw_dps > max_yr) | (~np.isfinite(gt_yaw))

    buf_n = int(round(turn_buf))
    if buf_n > 0 and bad.any():
        kernel = np.ones(2 * buf_n + 1, dtype=np.int32)
        bad_dilated = np.convolve(bad.astype(np.int32), kernel, mode="same") > 0
    else:
        bad_dilated = bad.copy()

    clean_mask = ~bad_dilated
    padded = np.concatenate(([False], clean_mask, [False]))
    diff = np.diff(padded.astype(np.int8))
    starts = np.flatnonzero(diff == 1)
    ends = np.flatnonzero(diff == -1) - 1

    corridors: list[tuple[float, float, float]] = []
    for s_i, e_i in zip(starts, ends):
        dur = float(gt_t[e_i] - gt_t[s_i])
        if dur >= min_len:
            corridors.append((float(gt_t[s_i]), float(gt_t[e_i]), dur))

    return {
        "gt_t": gt_t,
        "gt_e": gt_e,
        "gt_n": gt_n,
        "gt_v": gt_v,
        "gt_yaw": gt_yaw,
        "dyaw_dps": dyaw_dps,
        "bad_raw": bad,
        "clean_mask": clean_mask,
        "corridors": corridors,
    }


def select_corridor_starts(
    cinfo: dict[str, Any],
    dur: int,
    max_t: float,
    cfg: dict[str, Any],
) -> list[float]:
    """Select up to `starts_per_drive` well-spaced tunnel start timestamps (t0) for `dur`."""
    cor_cfg = cfg["corridors"]
    lo_allowed = float(cor_cfg["min_warmup_sec"])
    post_rec = float(cfg["scenario"]["post_roll_sec"])
    max_span = float(cor_cfg["max_heading_span_deg"])
    max_yr_cfg = float(cor_cfg["max_yaw_rate_dps"])
    starts_per_drive = int(cor_cfg["starts_per_drive"])

    gt_t = cinfo["gt_t"]
    gt_yaw = cinfo["gt_yaw"]
    dyaw_dps = cinfo["dyaw_dps"]
    clean_mask = cinfo["clean_mask"]

    hi_allowed = max_t - dur - post_rec - 5.0
    if hi_allowed < lo_allowed:
        return []

    valid_t0: list[float] = []
    for i in range(len(gt_t)):
        t0 = float(gt_t[i])
        if t0 < lo_allowed or t0 > hi_allowed or not clean_mask[i]:
            continue
        j = int(np.searchsorted(gt_t, t0 + dur, side="left"))
        if j >= len(gt_t) or abs(gt_t[j] - (t0 + dur)) > 2.0:
            continue
        if not np.all(clean_mask[i : j + 1]):
            continue

        seg_unw_deg = np.degrees(np.unwrap(gt_yaw[i : j + 1]))
        heading_span = float(np.max(seg_unw_deg) - np.min(seg_unw_deg))
        max_yr = float(np.max(dyaw_dps[i : j + 1]))

        if heading_span <= max_span and max_yr <= max_yr_cfg:
            valid_t0.append(t0)

    if len(valid_t0) == 0:
        return []

    valid_arr = np.asarray(valid_t0, dtype=np.float64)
    min_sep = max(20.0, 0.5 * dur)
    if len(valid_arr) == 1 or (valid_arr[-1] - valid_arr[0]) < 15.0:
        return [float(valid_arr[len(valid_arr) // 2])]

    if len(valid_arr) >= 25:
        lo_i = int(round(0.08 * (len(valid_arr) - 1)))
        hi_i = int(round(0.92 * (len(valid_arr) - 1)))
        cand_indices = np.linspace(lo_i, hi_i, starts_per_drive).round().astype(int)
    else:
        cand_indices = np.linspace(0, len(valid_arr) - 1, starts_per_drive).round().astype(int)

    picked: list[float] = []
    for ci in cand_indices:
        t_cand = float(valid_arr[ci])
        if all(abs(t_cand - p) >= min_sep for p in picked):
            picked.append(t_cand)
    if len(picked) == 0:
        picked = [float(valid_arr[len(valid_arr) // 2])]
    return picked


def compute_window_grade_stats(
    e_1hz: np.ndarray,
    n_1hz: np.ndarray,
    alt_1hz: np.ndarray,
) -> tuple[float, float]:
    """Compute post-hoc road grade (%) mean and max-abs from native 1 Hz ENU + AltitudeMeters."""
    ds = np.hypot(np.diff(e_1hz), np.diff(n_1hz))
    dh = np.diff(alt_1hz)
    valid = (ds > 3.0) & np.isfinite(dh)
    if not valid.any():
        return np.nan, np.nan
    grade_pct = (dh[valid] / ds[valid]) * 100.0
    if len(grade_pct) >= 3:
        grade_smooth = np.convolve(grade_pct, np.ones(3) / 3.0, mode="valid")
    else:
        grade_smooth = grade_pct
    return float(np.mean(grade_smooth)), float(np.max(np.abs(grade_smooth)))


def describe_window(
    df: pd.DataFrame,
    o_start: int,
    o_end: int,
    cfg: dict[str, Any],
) -> dict[str, Any]:
    """Compute factual numeric geometry, speed, and grade properties for outage window [o_start, o_end)."""
    gt_flag = df["has_gt_fix"].to_numpy()
    m_out = gt_flag[o_start:o_end]

    e_gt = df["gt_e_m"].to_numpy()[o_start:o_end][m_out]
    n_gt = df["gt_n_m"].to_numpy()[o_start:o_end][m_out]
    alt_gt = df["gt_alt_m"].to_numpy()[o_start:o_end][m_out]
    v_gt = df["gt_speed_mps"].to_numpy(dtype=np.float64)[o_start:o_end][m_out]
    psi_gt = df["gt_yaw_rad"].to_numpy()[o_start:o_end][m_out]

    # Include exit endpoint if it has a GT fix so length_m covers full [entry, exit] span
    s_entry = float(df["gt_s_m"].iloc[o_start])
    if o_end < len(df) and bool(gt_flag[o_end]):
        s_exit = float(df["gt_s_m"].iloc[o_end])
        e_span = np.append(e_gt, float(df["gt_e_m"].iloc[o_end]))
        n_span = np.append(n_gt, float(df["gt_n_m"].iloc[o_end]))
    else:
        s_exit = float(df["gt_s_m"].to_numpy()[o_start:o_end][m_out][-1])
        e_span, n_span = e_gt, n_gt

    length_m = float(s_exit - s_entry) if np.isfinite(s_entry) and np.isfinite(s_exit) else float(
        np.sum(np.hypot(np.diff(e_span), np.diff(n_span)))
    )

    valid_psi = np.isfinite(psi_gt)
    psi_safe = psi_gt[valid_psi] if valid_psi.any() else np.zeros(len(e_gt), dtype=np.float64)
    psi_unw_deg = np.degrees(np.unwrap(psi_safe))
    heading_span_deg = float(np.max(psi_unw_deg) - np.min(psi_unw_deg)) if len(psi_unw_deg) > 0 else 0.0
    net_turn_deg = float(abs(np.degrees(wrap_angle(psi_safe[-1] - psi_safe[0])))) if len(psi_safe) > 1 else 0.0
    max_yaw_rate_dps = (
        float(np.max(np.abs(np.degrees(wrap_angle(np.diff(psi_safe)))))) if len(psi_safe) > 1 else 0.0
    )

    mean_grade_pct, max_abs_grade_pct = compute_window_grade_stats(e_gt, n_gt, alt_gt)
    stop_thr = float(cfg["corridors"]["stop_speed_threshold_mps"])
    stop_ratio_pct = float(np.mean(v_gt < stop_thr) * 100.0) if len(v_gt) > 0 else 0.0
    mean_speed_mps = float(np.mean(v_gt)) if len(v_gt) > 0 else 0.0

    return {
        "n_eval_1hz_pts": int(m_out.sum()),
        "length_m": length_m,
        "stop_ratio_pct": stop_ratio_pct,
        "mean_speed_mps": mean_speed_mps,
        "heading_span_deg": heading_span_deg,
        "net_turn_deg": net_turn_deg,
        "max_yaw_rate_dps": max_yaw_rate_dps,
        "mean_grade_pct": mean_grade_pct,
        "max_abs_grade_pct": max_abs_grade_pct,
    }


def plan_scenarios(
    synced_drives: dict[str, pd.DataFrame],
    cfg: dict[str, Any],
) -> list[ScenarioSpec]:
    """Select the 49 common-corridor (drive_id, split, dur, t0, o_start, o_end) specs."""
    phone = cfg["data"]["phone_model"]
    manifest = cfg["data"]["split_manifest"]
    export_splits = cfg["scenario"]["export_splits"]
    outage_durs = cfg["scenario"]["outage_durations_sec"]

    specs: list[ScenarioSpec] = []
    for split_name in export_splits:
        for entry in manifest[split_name]:
            drive_id = entry if "/" in entry else f"{entry}/{phone}"
            if drive_id not in synced_drives:
                continue
            df = synced_drives[drive_id]
            cinfo = extract_clean_corridors(df, cfg)
            t_full = df["t_sec"].to_numpy()
            max_t = float(t_full[-1])
            gt_indices = np.flatnonzero(df["has_gt_fix"].to_numpy())
            gt_times = t_full[gt_indices]

            for dur in outage_durs:
                t0_list = select_corridor_starts(cinfo, int(dur), max_t, cfg)
                for t0_req in t0_list:
                    o_start = int(gt_indices[np.argmin(np.abs(gt_times - t0_req))])
                    t0 = float(t_full[o_start])
                    o_end = int(gt_indices[np.argmin(np.abs(gt_times - (t0 + dur)))])
                    specs.append(ScenarioSpec(drive_id, split_name, int(dur), t0, o_start, o_end))
    return specs


class RoutePolyline:
    """Piecewise-linear route polyline mapping between 1D arc-length `s` and 2D `(E, N)`."""

    def __init__(self, s_m: np.ndarray, e_m: np.ndarray, n_m: np.ndarray):
        s_arr = np.asarray(s_m, dtype=np.float64)
        e_arr = np.asarray(e_m, dtype=np.float64)
        n_arr = np.asarray(n_m, dtype=np.float64)
        if len(s_arr) < 2:
            raise ValueError("RoutePolyline requires at least 2 vertices")

        keep = [0]
        for i in range(1, len(s_arr)):
            if s_arr[i] > s_arr[keep[-1]] + 1e-9:
                keep.append(i)
        if len(keep) < 2:
            raise ValueError("RoutePolyline requires at least 2 strictly increasing vertices")

        self.s_m = s_arr[keep]
        self.e_m = e_arr[keep]
        self.n_m = n_arr[keep]

        ds = np.diff(self.s_m)
        de = np.diff(self.e_m)
        dn = np.diff(self.n_m)
        self._seg_ds = ds
        self._seg_de = de
        self._seg_dn = dn
        self._seg_len2 = de * de + dn * dn

    def xy_at(self, s: float | np.ndarray) -> tuple[float | np.ndarray, float | np.ndarray]:
        """Interpolate `(E, N)` at `s`, linearly extrapolating along endpoint tangents outside bounds."""
        scalar = np.ndim(s) == 0
        s_q = np.atleast_1d(np.asarray(s, dtype=np.float64))

        e_out = np.interp(s_q, self.s_m, self.e_m)
        n_out = np.interp(s_q, self.s_m, self.n_m)

        lo = s_q < self.s_m[0]
        if lo.any():
            slope_e = self._seg_de[0] / self._seg_ds[0]
            slope_n = self._seg_dn[0] / self._seg_ds[0]
            delta = s_q[lo] - self.s_m[0]
            e_out[lo] = self.e_m[0] + delta * slope_e
            n_out[lo] = self.n_m[0] + delta * slope_n

        hi = s_q > self.s_m[-1]
        if hi.any():
            slope_e = self._seg_de[-1] / self._seg_ds[-1]
            slope_n = self._seg_dn[-1] / self._seg_ds[-1]
            delta = s_q[hi] - self.s_m[-1]
            e_out[hi] = self.e_m[-1] + delta * slope_e
            n_out[hi] = self.n_m[-1] + delta * slope_n

        if scalar:
            return float(e_out[0]), float(n_out[0])
        return e_out, n_out

    def project_s(self, e: float | np.ndarray, n: float | np.ndarray) -> float | np.ndarray:
        """Project 2D `(E, N)` query points onto the nearest polyline segment, returning along-route `s`."""
        scalar = np.ndim(e) == 0 and np.ndim(n) == 0
        e_q = np.atleast_1d(np.asarray(e, dtype=np.float64))[:, None]
        n_q = np.atleast_1d(np.asarray(n, dtype=np.float64))[:, None]

        e0 = self.e_m[:-1][None, :]
        n0 = self.n_m[:-1][None, :]
        de = self._seg_de[None, :]
        dn = self._seg_dn[None, :]
        len2 = np.maximum(self._seg_len2[None, :], 1e-12)

        u = np.clip(((e_q - e0) * de + (n_q - n0) * dn) / len2, 0.0, 1.0)
        d2 = (e_q - (e0 + u * de)) ** 2 + (n_q - (n0 + u * dn)) ** 2

        best = np.argmin(d2, axis=1)
        rows = np.arange(len(best))
        s_proj = self.s_m[best] + u[rows, best] * self._seg_ds[best]

        if scalar:
            return float(s_proj[0])
        return s_proj
