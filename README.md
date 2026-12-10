# PointR — Through the Tunnel Case Study

An offline-ready smartphone inertial dead-reckoning engine and interactive visual tunnel simulator built for the **PointR "Sr. R&D Engineer, Positioning — Through the Tunnel"** case study ([`docs/Sr. R&D Engineer, Positioning - Case Study.pdf`](<docs/Sr. R&D Engineer, Positioning - Case Study.pdf>)).

> [!IMPORTANT]
> **Experimental work was done on Kaggle.** The solutions were developed in the notebooks below and then ported into this repository:
> - **1D KF** (ported to the simulator): https://www.kaggle.com/code/sametkirca/pointr-1d-kf-through-the-tunnel-case-study
> - **2D EKF (6-state)** (ported to the simulator, primary model): https://www.kaggle.com/code/sametkirca/pointr-6stateekf-through-the-tunnel-case-stu
> - **GRU (machine learning)** (NOT ported to the simulator; kept as an experimental study on Kaggle only): https://www.kaggle.com/code/sametkirca/pointr-gru-through-the-tunnel-case-stu
>
> Local copies of the notebooks and outputs: `kaggle/1D_KF_WithoutGyro/`, `kaggle/EKF_WithGyro/`, `kaggle/GRU_1D_WithoutGyro/`.

The project evaluates a controlled **two-filter ablation** across **49 common-corridor scenarios** (`30 s`, `60 s`, `120 s`, and `300 s` GPS outages) extracted from real smartphone driving traces (`SamsungGalaxyS20Ultra`, GSDC 2022):

- **Method 1 — 1D Linear KF (`[s, v, b_a]`):** Longitudinal accelerometer dead-reckoning lifted onto the road polyline (`RoutePolyline`) for 2D comparison.
- **Method 2 — 6-State 2D EKF (`[E, N, v, ψ, b_a, b_g]`):** *(Selected primary estimator)* Map-free nonlinear 2D dead-reckoning fusing calibrated longitudinal acceleration and vertical yaw rate with analytical Jacobian propagation.

> **Technical Write-up:** See [`docs/WRITEUP.md`](docs/WRITEUP.md) for the full 3–5 page engineering analysis (approach, assumptions, simulator design, 49-scenario benchmark tables, failure modes, and real-device roadmap).

---

## Quick Start — Zero-Install Visual Simulator

No build step, package manager, or internet connection is required to run the simulator (`0` external network requests):

1. **Live Web Demo (GitHub Pages):** https://sametapp.github.io/pointr-through-the-tunnel/
2. **Direct file open (local, zero-install):** Double-click [`simulator/index.html`](simulator/index.html) (opens via `file://`).
3. **Or local static HTTP server:**
   ```bash
   python -m http.server --directory simulator 8000
   ```
   Then open `http://localhost:8000` in any modern browser.

All 49 scenarios run live in-browser from the **v2.0** drive-input dataset in [`simulator/data/`](simulator/data/) (`index.js` + 5 `drives/<route_id>.js` files, `24,989,562 bytes` / `~23.83 MiB` total). Separately, [`artifacts/offline_saved_by_python/`](artifacts/offline_saved_by_python/) archives the 49 Python-computed `50 Hz` unrounded v1.0 golden bundles (`index.js` + `scenarios/*.js`) and [`QR_PARAMETERS.txt`](artifacts/offline_saved_by_python/QR_PARAMETERS.txt) (`137,334,823 bytes` / `~131.0 MiB` across 51 files) as a verifiable reference baseline.

### Live In-Browser `Q` & `R` Tuning (No Terminal Needed)

- Two separate sidebar parameter cards — **`1D KF Parameters (Q & R)`** (`q_accel`, `q_bias`, `r_pos_std_m`, `r_vel_std_mps`) and **`2D EKF Parameters (Q & R)`** (`q_accel`, `q_gyro`, `q_ba`, `q_bg`, `r_pos_std_m`, `r_vel_std_mps`, `r_yaw_std_deg`) — initialize to the offline Python defaults (`index.defaults.kf_1d`, `index.defaults.ekf_2d`).
- Editing any field (pressing `Enter` / blurring, or clicking `Play`) re-runs `LeanKF1D` and `EKF2D6State` live in JavaScript (`simulator/js/filters.js`, 64-bit `Float64Array`, open-sky cached per `(route_id, params)`) and updates the trajectory, `3σ` halos, error/sensor charts, exit callout timing, metrics table, and the HUD compute badge (`Live JS · X.X ms`).
- Each card has a **`Reset Values`** button (`resetKf1dParamsBtn`, `resetEkf2dParamsBtn`) at the top to restore the exact offline Python defaults for that filter.

---

## Architecture & Directory Layout

- **Python Engine (`src/tunnel_pos/`):** 7 flat Python modules (`__init__.py`, `io_sync.py`, `calibration.py`, `kf1d.py`, `ekf2d.py`, `corridors.py`, `export.py`, `__main__.py`) using only `numpy` and `pandas`.
- **Visual Simulator (`simulator/js/`):** **6 flat Vanilla JS ES modules** (`loader.js`, `filters.js`, `playback.js`, `map.js`, `charts.js`, `main.js`) loading v2.0 `drives/<route_id>.js` via `<script>` injection, executing `LeanKF1D` and `EKF2D6State` live in-browser, and rendering a fixed-camera Canvas2D blueprint map, true-scale `3σ` uncertainty halos, `50 Hz` phone sensor telemetry (`a_long`, `w_yaw`, `1 Hz` GPS lock/denied), editable `Q`/`R` tuning cards, and in-tunnel exit callout timing.
- **Archived Python Golden Reference (`artifacts/offline_saved_by_python/`):** 49 Python-computed `50 Hz` unrounded v1.0 bundles (`index.js` + `scenarios/*.js`) plus `QR_PARAMETERS.txt`, cross-checked against live JS across all 49 scenarios (`maxTrajDiff = 1.099e-9`, `maxMetricDiff = 2.971e-10`, `maxCalloutDiff = 2.373e-12`).

```text
pointr-through-the-tunnel/
├── pyproject.toml                   # Minimal package metadata (numpy, pandas; dev: pytest)
├── configs/
│   ├── default_config.json          # Single source of truth for filter & corridor parameters
│   └── scenario_tags.json           # Curated geometry/grade/boundary tags for all 49 scenarios
├── src/tunnel_pos/
│   ├── __init__.py
│   ├── io_sync.py                   # GSDC CSV ingestion, 50 Hz causal ZOH, ENU & legacy arc-length
│   ├── calibration.py               # Pre-tunnel 1D (45 s) & 2D Procrustes (<=120 s) calibration
│   ├── kf1d.py                      # LeanKF1D ([s, v, b_a]) + open-sky / scenario runners
│   ├── ekf2d.py                     # EKF2D6State ([E, N, v, psi, b_a, b_g]) + Jacobian & Q_k
│   ├── corridors.py                 # Common corridor selection & RoutePolyline 1D->2D lift
│   ├── export.py                    # Metrics, exit callout timing, validation, v2.0 drive & v1.0 .js bundles
│   └── __main__.py                  # CLI: export (--drive/--t0/--duration/--set/--offline-bundles), parity, validate
├── simulator/
│   ├── index.html                   # Offline blueprint Canvas2D simulator (file:// or http://)
│   ├── css/theme.css                # Light paper-blue blueprint theme + Okabe-Ito palette
│   ├── js/{loader,filters,playback,map,charts,main}.js
│   ├── data/{index.js, drives/*.js} # v2.0 live drive-input dataset (6 files, ~23.83 MiB)
│   └── tests/
│       ├── playback.test.mjs        # Node test runner for playback/viewport/loader pure helpers
│       └── filters.parity.test.mjs  # 49/49 JS vs Python golden reference parity & Q/R tuning tests
├── artifacts/
│   └── offline_saved_by_python/     # Archived Python golden reference (51 files, ~131.0 MiB) + QR_PARAMETERS.txt
├── tests/                           # Pytest unit, data, and Kaggle parity test suite
├── docs/                            # Case study PDF, requirements, architecture, decisions, write-up
├── kaggle/                          # Read-only reference notebooks (1D KF, EKF, GRU) & parity CSVs
└── data/                            # Read-only 8-drive GSDC 2022 SamsungGalaxyS20Ultra slice
```

---

## Python Engine, Verification & Live Interview CLI

### Environment Setup

```powershell
py -3.13 -m venv --system-site-packages .venv
.venv\Scripts\Activate.ps1
pip install --no-build-isolation --no-deps -e .
```

*(On Linux/macOS, activate with `source .venv/bin/activate`.)*

### Verification Suite

| Check | Command | Expected Result |
|---|---|---|
| Python unit, data & parity tests | `pytest -q` | `14 passed` |
| Kaggle reference parity (`P1`–`P7`) | `python -m tunnel_pos parity` | `All P1-P7 parity checks PASSED.` |
| Exported v2.0 live drive integrity | `python -m tunnel_pos validate simulator/data` | `Validated 49 scenarios in simulator/data: ALL OK.` |
| Archived v1.0 Python golden integrity | `python -m tunnel_pos validate artifacts/offline_saved_by_python` | `Validated 49 scenarios in artifacts/offline_saved_by_python: ALL OK.` |
| Simulator JS unit & 49/49 parity tests | `node --test simulator/tests/playback.test.mjs simulator/tests/filters.parity.test.mjs` | `10/10 passed` (`maxTrajDiff = 1.099e-9`, `maxMetricDiff = 2.971e-10`, `maxCalloutDiff = 2.373e-12`) |

### Regenerating Live Drive Inputs & Archived Python Golden Bundles

```bash
# Default: export v2.0 live drive inputs (index.js + 5 drives/*.js) into simulator/data/
python -m tunnel_pos export
python -m tunnel_pos validate simulator/data

# On demand: regenerate the 49 v1.0 Python-computed offline golden bundles
python -m tunnel_pos export --offline-bundles --out artifacts/offline_saved_by_python
python -m tunnel_pos validate artifacts/offline_saved_by_python
```

### Live Interview Workflow (In-Browser Tuning + Optional CLI Cuts)

- **Parameter changes (`Q` & `R`):** Adjust any `1D KF` or `2D EKF` parameter directly in the simulator sidebar and press `Enter` or click `Play` — no terminal required (`Reset Values` restores offline Python defaults).
- **Custom scenario (`t0` / duration):** During a live walkthrough, any new drive slice or outage duration can be added to `simulator/data/` in seconds and reloaded in the browser (`F5`):

```bash
# Export a custom 90 s tunnel at t0 = 420 s into v2.0 simulator/data/
python -m tunnel_pos export --drive 2021-03-16-US-MTV-3 --t0 420 --duration 90
```

---

## Key Results & Limitations Summary

Evaluated across **49 common-corridor scenarios** (`10 validation + 39 test`, `t0 >= 121.0 s > cal_max_sec` so zero calibration-tunnel overlap; **44/49** strictly within `537 m – 3,662 m` inside the `500 m – 5 km` target range, plus `1` tagged `short_<500m` at `297 m` and `4` `300 s` `stress_>5km` runs at `8.25–8.95 km`):

| Outage | n | 1D KF Lifted 2D RMSE Mean / Med | EKF 2D RMSE Mean / Med | EKF Yaw RMSE | EKF 3σ Coverage |
|---|---:|---:|---:|---:|---:|
| **30 s** | 15 | 24.69 m / 18.39 m | 24.90 m / 20.30 m | 0.68° | 84.00% |
| **60 s** | 15 | 77.11 m / 66.83 m | **63.73 m / 43.81 m** | 1.18° | 81.78% |
| **120 s** | 15 | 212.30 m / 170.77 m | **170.63 m / 115.28 m** | 1.85° | 86.67% |
| **300 s** *(stress)* | 4 | 1390.92 m / 1575.48 m | **1382.21 m / 684.76 m** | 5.70° | 76.17% |

- **In-Tunnel Exit Callout (`min(200 m, 0.25 * length)` before exit):** EKF 2D reached `39/49` triggers inside the outage (`|timing_err|` mean `5.983 s`, median `2.112 s`) vs. `40/49` for 1D KF (`|timing_err|` mean `9.533 s`, median `2.956 s`).
- **Primary Failure Mode (Road Grade Gravity Leakage):** Static pre-tunnel gravity calibration leaks `g * sin(θ)` into `a_long` on slopes (`>= 3%` grade), jumping `120 s` EKF 2D RMSE from `95.73 m` (flat, `n=8`, `100.00%` 3σ) to `256.23 m` (graded, `n=7`, `71.43%` 3σ).
- **Explicit Scope Limits:** Single phone model (`SamsungGalaxyS20Ultra`, 8 drives), synthetic GPS cutoffs, noise-free `1 Hz` GT-as-GPS fixes outside the tunnel (`synthetic_gps_noise = false`), no ZUPT or dynamic pitch estimation, and map-constrained 1D KF (`cross_track ≈ 0` by construction). See [`docs/future-improvements.md`](docs/future-improvements.md) and [`docs/WRITEUP.md`](docs/WRITEUP.md).

---

## Dataset Attribution & Redistribution Note

The raw traces in [`data/gsdc_s20ultra_8drives_data/`](data/gsdc_s20ultra_8drives_data/) are an 8-drive `SamsungGalaxyS20Ultra` subset of the **Google Smartphone Decimeter Challenge (GSDC) 2022** dataset from Kaggle (`https://www.kaggle.com/competitions/smartphone-decimeter-2022`). They are included in this repository solely for offline reproducibility of the parity checks and `50 Hz` exports, and remain subject to the original GSDC 2022 competition dataset terms and license.

---

## AI Usage Disclosure

AI coding agents were used throughout this project for requirements decomposition, porting the two reference Kaggle notebooks into `src/tunnel_pos/`, authoring the unit/parity test suites, building the Canvas2D simulator UI, and drafting documentation. Every numerical output, parity check, and architectural boundary was directly verified by the engineer.

**Concrete Decisions Where the Engineer Overruled / Corrected AI Suggestions:**

1. **Rejected Over-Engineered GRU (`Δv`) Pipeline:** An earlier AI-assisted proposal (`kaggle/KAGGLE_WORKFLOW.md`, now marked `SUPERSEDED`) introduced PyTorch GRU training, pickle-free `.pt` weights, and `artifacts/` orchestration. The engineer overruled this in favor of a focused, transparent two-filter physics ablation (`LeanKF1D` vs. `EKF2D6State`) matching the two reference Kaggle notebooks (`DD-04`).
2. **Rejected Artificial GPS Noise & Fake Visual Recovery Blending:** AI proposals included adding synthetic GPS noise and a JS-side post-tunnel visual blending layer (`blend.js`) to smooth exit jumps. The engineer explicitly rejected both (`DD-06`) so the simulator stays strictly faithful to the clean `1 Hz` GT-as-GPS reference experiments and exposes true Kalman exit snap behavior honestly.
3. **Moved Scenario Classification Out of Engine Code:** Rather than letting AI hardcode geometry/grade heuristics inside `src/tunnel_pos/`, the engineer enforced an externally curated lookup table ([`configs/scenario_tags.json`](configs/scenario_tags.json), `DD-08`) audited directly against the 49 corridors.
4. **Rejected `10 Hz` Downsampling & Evolved to Dual-Mode Live JS + Archived Python Reference:** To shrink `simulator/data/`, AI initially suggested downsampling exports to `10 Hz` and rounding arrays. The engineer first overruled this to preserve full-precision `50 Hz` outputs (`DD-07`), and subsequently directed evolving the simulator from precomputed playback to **live in-browser JS KF/EKF execution** (`simulator/js/filters.js`) with **editable `1D KF` / `2D EKF` `Q` & `R` cards and per-filter `Reset Values` buttons** (`DD-10`). This reduced `simulator/data/` to compact v2.0 drive inputs (`24,989,562 bytes` / `~23.83 MiB`) while preserving all 49 full-precision Python-computed `50 Hz` golden bundles and `QR_PARAMETERS.txt` in [`artifacts/offline_saved_by_python/`](artifacts/offline_saved_by_python/) (`137,334,823 bytes` / `~131.0 MiB`) with automated 49/49 JS↔Python parity verification.
5. **Stripped Boilerplate & UI Bloat:** Removed `Protocol`/adapter indirection in Python, synthetic fixture generators, and multi-language i18n layers in favor of 7 flat Python modules, 6 Vanilla JS ES modules, and a single-language English simulator UI (`DD-09`).
