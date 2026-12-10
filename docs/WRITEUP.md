# Through the Tunnel — Technical Case Study Write-up

**Repository:** `pointr-through-the-tunnel` · **Simulator:** [`simulator/index.html`](../simulator/index.html) · **Engine:** [`src/tunnel_pos/`](../src/tunnel_pos/)

---

## 1. Problem & Two-Filter Ablation

When a vehicle enters a long tunnel, GNSS signals disappear for tens of seconds to several minutes while a navigation app must still:

1. Track the vehicle continuously along the road with calibrated uncertainty (`3σ`),
2. Trigger an **in-tunnel exit callout** ahead of the exit portal (`200 m` prior, or at `75%` length for tunnels shorter than `800 m`), and
3. Recover cleanly onto the GPS trajectory once the vehicle exits into open sky.

Rather than jumping straight to an opaque learned model, we structured the solution as a controlled **two-filter dead-reckoning ablation** using only smartphone inertial sensors (`UncalAccel` + `UncalGyro`, no magnetometer) and pre-tunnel GPS fixes:

| Estimator | State Vector | Sensors Used | Map Dependency | Role in Case Study |
|---|---|---|---|---|
| **1D Linear KF** ([`kf1d.py`](../src/tunnel_pos/kf1d.py)) | `[s, v, b_a]` | `UncalAccel` (`a_long`) | **Map-constrained** (lifted onto `RoutePolyline`) | Baseline; isolates longitudinal acceleration + bias drift |
| **6-State 2D EKF** ([`ekf2d.py`](../src/tunnel_pos/ekf2d.py)) | `[E, N, v, ψ, b_a, b_g]` | `UncalAccel` + `UncalGyro` (`a_long`, `w_yaw`) | **Map-free** (2D ENU dead-reckoning) | **Primary estimator**; tracks turns and heading independently |

### 1.1 Method 1 — 1D Linear Kalman Filter (`LeanKF1D`)
- **Calibration ([`calibrate_axes_1d`](../src/tunnel_pos/calibration.py)):** Uses the first moving `45 s` (`std(v) > 1.5 m/s`) window to estimate the static gravity vector `g_vec`, project residual linear acceleration onto the horizontal plane, and correlate horizontal acceleration against `dv/dt` to identify the forward unit vector `f_hat` (`a_long`).
- **Propagation & Update:** Constant-acceleration linear dynamics (`dt = 0.02 s`) with an explicit `v >= 0` non-negative speed clamp, `10×` covariance scaling on IMU gaps (`> 0.25 s`), and Joseph-form 1 Hz measurement updates (`[s, v]`, `R = diag(3.0^2, 0.4^2)`).
- **2D Comparison Lift:** Scalar arc-length `s` (`111,320 m/°` legacy projection) is mapped onto `(E, N)` via linear interpolation along the ground-truth `RoutePolyline` (`xy_at(s)` in [`corridors.py`](../src/tunnel_pos/corridors.py)), extending along end tangents if `s` overshoots. By construction, 1D KF has `cross_track ≈ 0` whenever the vehicle stays on the single-lane road.

### 1.2 Method 2 — 6-State 2D Extended Kalman Filter (`EKF2D6State`)
- **Calibration ([`calibrate_axes_2d`](../src/tunnel_pos/calibration.py)):** Within `cal_max_sec = 120.0 s`, estimates `g0_vec` from calm gyro samples (`< 0.05 rad/s`) in the first `45 s`, projects `UncalGyro` onto `g0_hat` (with sign disambiguation against `dψ/dt`), computes a median yaw-bias reference `bg_cal_est`, and solves a 2D Procrustes alignment in the horizontal plane against `[dv/dt, v * (w_yaw - bg_cal_est)]` to obtain `a_long` and `w_yaw`.
- **Propagation & Update:** Midpoint nonlinear kinematics (`psi_mid = psi + 0.5 * (w_yaw - b_g) * dt`), analytical `6×6` Jacobian `F_k`, and input-mapped process noise `Q_k` (`q_accel = 1.5`, `q_gyro = 0.03`, `q_ba = 0.002`, `q_bg = 0.00008`). Outside the tunnel, 1 Hz updates apply a `4D` Joseph update (`[E, N, v, ψ]`, `r_yaw = 5.0°`) when `v >= 2.0 m/s`, dropping to `3D` (`[E, N, v]`) at low speed where GPS course heading is unreliable.

### 1.3 Continuous Pre-Tunnel & Recovery Execution
Both filters execute continuously from `t = 0` under open-sky GPS, hand off the state and covariance at `o_start - 1` into the synthetic tunnel (predict-only during the outage), and immediately resume 1 Hz Joseph updates at `o_end` without artificial post-exit smoothing.

---

## 2. Data, Sensor Modeling & Explicit Assumptions

- **Dataset & Zero-Overlap Split:** 8 `SamsungGalaxyS20Ultra` drives from the Google Smartphone Decimeter Challenge (GSDC) 2022 (`3 train / 1 validation / 4 test`, zero route overlap). The 3 training drives (`2021-12-08-US-LAX-3`, `2021-07-19-US-MTV-1`, `2021-12-15-US-MTV-1`) validate open-sky filter consistency; all 49 tunnel evaluations come exclusively from the held-out `validation` (1 drive) and `test` (4 drives) splits.
- **50 Hz Causal Sensor Sync ([`io_sync.py`](../src/tunnel_pos/io_sync.py)):** `UncalAccel` and `UncalGyro` are resampled onto a uniform `50 Hz` (`dt = 0.02 s`) grid via strictly causal zero-order hold (`np.searchsorted(..., side="right") - 1` on `utcTimeMillis`, flagging `imu_gap = True` when the interval exceeds `0.25 s`). `UncalMag` is intentionally unused.
- **1 Hz GT-as-GPS (No Artificial Noise):** Native `1 Hz` `ground_truth.csv` fixes are fed directly as pre- and post-tunnel GPS observations (`synthetic_gps_noise = false`, `gt_upsampling_enabled = false`). This isolates pure inertial dead-reckoning drift and filter recovery dynamics without confounding synthetic GNSS noise models, while acknowledging that real tunnels suffer multipath degradation before portal entry.
- **Static Phone Mount & Zero Calibration Overlap:** Both calibrations assume the smartphone remains rigidly mounted relative to the vehicle after warm-up. Every exported scenario starts at `t0 >= 121.0 s > cal_max_sec (120.0 s)` while 1D calibration uses `[0 s, 45 s]`, guaranteeing zero overlap between calibration and tunnel outage windows.
- **49 Common-Corridor Scenarios & `500 m – 5 km` Scope:** Clean driving corridors are extracted with EKF notebook criteria (`min_speed >= 2.0 m/s`, `|dyaw/dt| <= 6°/s`, `15 s` turn buffer, `>= 35 s` length, `min_warmup_sec = 90 s`, `heading_span <= 100°`), yielding **49 scenarios** (`10 validation + 39 test`) across outage durations `[30, 60, 120, 300] s` (with `45 s` pre-roll and `30 s` post-roll):
  - **44/49 scenarios** strictly satisfy the case study's `500 m – 5 km` tunnel length constraint (`537 m – 3,662 m`).
  - **5 boundary/stress scenarios** are retained and explicitly tagged in [`configs/scenario_tags.json`](../configs/scenario_tags.json): 1 slow urban approach (`2021-12-08-US-LAX-1__t1174__d030`, `297 m`, `short_<500m`) and 4 five-minute endurance stress tests (`300 s`, `8,254 m – 8,948 m`, `stress_>5km`).
- **Curated External Tags:** Road geometry (`straight`, `gentle_curve`, `curvy`, `s_curve`), elevation (`flat < 3%`, `graded >= 3%`), speed (`variable_speed`), and boundary flags live in [`configs/scenario_tags.json`](../configs/scenario_tags.json) rather than classification thresholds in `src/tunnel_pos/`.

---

## 3. Visual Simulator & Exit Callout Design

The simulator ([`simulator/index.html`](../simulator/index.html)) is a zero-install, offline-first web application built with **6 Vanilla JS ES modules** ([`loader.js`](../simulator/js/loader.js), [`filters.js`](../simulator/js/filters.js), [`playback.js`](../simulator/js/playback.js), [`map.js`](../simulator/js/map.js), [`charts.js`](../simulator/js/charts.js), [`main.js`](../simulator/js/main.js)) and zero external network requests or build steps:

- **Live Client-Side JS Filter Execution (`filters.js`):** Rather than playing back static pre-baked trajectories, [`loader.js`](../simulator/js/loader.js) injects the selected route's `50 Hz` calibrated IMU and `1 Hz` GT dataset (`drives/<route_id>.js`) via `<script>` tags, and [`filters.js`](../simulator/js/filters.js) executes `LeanKF1D` and `EKF2D6State` live in 64-bit `Float64Array` arithmetic (`simulateScenario`), caching open-sky runs per `(route_id, params)` (`MAX_OPENSKY_CACHE_ENTRIES = 32`). Across all 49 scenarios, worst-case full-drive cold execution measured `86.74 ms` (`36.38 ms` warm, well below the `200 ms` parity gate), displayed live in the HUD (`Live JS · X.X ms`).
- **Interactive In-Browser `Q` & `R` Tuning + `Reset Values`:** Two dedicated sidebar cards — **`1D KF Parameters (Q & R)`** (`q_accel`, `q_bias`, `r_pos_std_m`, `r_vel_std_mps`) and **`2D EKF Parameters (Q & R)`** (`q_accel`, `q_gyro`, `q_ba`, `q_bg`, `r_pos_std_m`, `r_vel_std_mps`, `r_yaw_std_deg`) — initialize to the offline Python defaults (`index.defaults.kf_1d`, `index.defaults.ekf_2d`). Editing any parameter or pressing Play re-runs the filters immediately to expose covariance growth, callout shifts, and recovery snaps during live interviews without touching a terminal; each card's **`Reset Values`** button (`resetKf1dParamsBtn`, `resetEkf2dParamsBtn`) restores the exact offline Python defaults.
- **Fixed-Camera Blueprint Canvas:** Uses a light paper-blue blueprint palette (`#EEF4FB`) with Okabe-Ito colors so the fixed-size black Ground Truth marker (`●`, always rendered on top) remains unmistakable against `1D KF` (`◆`, `#D55E00`) and `EKF 2D` (`■`, `#0072B2`). The camera is locked to the union bounding box of GT and estimator traces (`fitViewport`) so playback never shifts perspective.
- **True-Scale `3σ` Uncertainty Halos:** Draws world-scaled `3σ` circles (`3 * sqrt(P_ss)` for 1D KF; `3 * sqrt(lambda_max(P_EN))` for EKF 2D) that expand super-linearly inside the yellow-faded `NO GPS ZONE` and snap back upon GPS recovery. On `300 s` stress runs where `3σ` exceeds the viewport, halos are clipped with an explicit numeric radius label.
- **50 Hz Phone Sensor Telemetry & Error Charts:** Synchronized Canvas2D strip charts plot instantaneous `Position Error & 3σ Bound (m)` alongside **50 Hz phone sensor telemetry** (`a_long`, `w_yaw`, and the `1 Hz` GPS lock/denied band).
- **In-Tunnel Exit Callout:** An `EXIT CALLOUT` trigger is placed at `d_before = min(200 m, 0.25 * length)` before the tunnel exit (`s_trigger_m`). The HUD reports live phase (`PRE-ROLL / IN TUNNEL / RECOVERED`), callout timing error (`t_est_rel - t_gt_rel`), and unblended post-tunnel recovery metrics.
- **Dual-Mode 50 Hz Data & Archived Python Golden Reference:** [`simulator/data/`](../simulator/data/) stores the compact v2.0 live drive-input dataset (`index.js` + 5 `drives/<route_id>.js` files, `24,989,562 bytes` / `~23.83 MiB` total). Separately, [`artifacts/offline_saved_by_python/`](../artifacts/offline_saved_by_python/) archives the 49 Python-computed `50 Hz` unrounded v1.0 golden bundles (`index.js` + `scenarios/*.js`) and [`QR_PARAMETERS.txt`](../artifacts/offline_saved_by_python/QR_PARAMETERS.txt) (`137,334,823 bytes` / `~131.0 MiB` across 51 files), reproducible on demand via `python -m tunnel_pos export --offline-bundles --out artifacts/offline_saved_by_python`. Arbitrary new `t0`/`duration` tunnel cuts can still be added to `simulator/data/` via `python -m tunnel_pos export --drive ... --t0 ... --duration ...`.

---

## 4. Quantitative Results (49 Common-Corridor Scenarios)

### 4.1 Overall Ablation: 1D Linear KF (Lifted) vs. 6-State 2D EKF

| Outage | n | 1D KF 1D RMSE Mean (m) | 1D KF Lifted 2D RMSE Mean / Med (m) | 1D KF Vel RMSE (m/s) | 1D KF 3σ Cov (%) | EKF 2D RMSE Mean / Med (m) | EKF Along / Cross Mean (m) | EKF Vel RMSE (m/s) | EKF Yaw RMSE (°) | EKF 3σ Cov (%) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **30 s** | 15 | 24.72 | 24.69 / 18.39 | 1.92 | 85.78 | 24.90 / 20.30 | 23.65 / 6.99 | 1.91 | 0.68 | 84.00 |
| **60 s** | 15 | 77.23 | 77.11 / 66.83 | 3.30 | 79.89 | **63.73 / 43.81** | 58.65 / 19.08 | 2.75 | 1.18 | 81.78 |
| **120 s** | 15 | 213.97 | 212.30 / 170.77 | 4.64 | 87.56 | **170.63 / 115.28** | 147.46 / 64.69 | 3.39 | 1.85 | 86.67 |
| **300 s** *(stress)* | 4 | 2189.81 | 1390.92 / 1575.48 | 17.73 | 50.67 | **1382.21 / 684.76** | 1122.41 / 742.62 | 10.07 | 5.70 | 76.17 |

- At **30 s**, both filters perform similarly (~25 m mean 2D RMSE) because the road corridors are relatively gentle and accelerometer bias dominates short outages.
- At **60 s and 120 s** (the core `1.4–3.7 km` tunnel regime), the 2D EKF outperforms the 1D KF in both mean/median 2D RMSE (`63.73 m` vs `77.11 m` at 60 s; `170.63 m` vs `212.30 m` at 120 s) and velocity RMSE (`3.39 m/s` vs `4.64 m/s` at 120 s), while keeping yaw RMSE at `1.85°` even without map constraints.
- Note that at **300 s**, 1D KF's lifted 2D RMSE (`1390.92 m`) appears closer to EKF's (`1382.21 m`) only because projecting an oversized `s` onto an S-curved polyline folds distance error along the route; its native 1D RMSE (`2189.81 m`) and `3σ` coverage collapse (`50.67%` vs EKF's `76.17%`) expose the breakdown.

### 4.2 Flat (`< 3%` Grade) vs. Graded (`>= 3%` Grade) EKF Stratification

| Outage | Flat (`< 3%` grade) n | Flat EKF 2D RMSE Mean / Med (m) | Flat 3σ Cov (%) | Graded (`>= 3%` grade) n | Graded EKF 2D RMSE Mean / Med (m) | Graded 3σ Cov (%) |
|---|---:|---:|---:|---:|---:|---:|
| **30 s** | 11 | 19.95 / 20.30 | 91.82 | 4 | 38.53 / 30.98 | 62.50 |
| **60 s** | 9 | 77.35 / 55.90 | 73.52 | 6 | 43.31 / 35.32 | 94.17 |
| **120 s** | 8 | **95.73 / 95.57** | **100.00** | 7 | **256.23 / 226.71** | **71.43** |
| **300 s** *(stress)* | 1 | 727.22 | 100.00 | 3 | 1600.54 / 642.29 | 68.22 |

### 4.3 In-Tunnel Exit Callout & Post-Tunnel Recovery
- **Exit Callout (`d_before = min(200 m, 0.25 * length)`):**
  - **EKF 2D:** Reached the callout trigger inside the outage window in **39/49** scenarios (`|timing_err|` mean **`5.983 s`**, median **`2.112 s`**; medians by duration: `30 s: 0.943 s`, `60 s: 1.037 s`, `120 s: 4.111 s`).
  - **1D KF:** Reached **40/49** scenarios (`|timing_err|` mean **`9.533 s`**, median **`2.956 s`**; medians by duration: `30 s: 0.968 s`, `60 s: 3.129 s`, `120 s: 8.407 s`).
  - **Unreached cases (`10/49` EKF, `9/49` 1D KF):** Occur when the estimator under-estimates traveled distance (`s_est < s_trigger`) before the physical vehicle exits the tunnel and GPS turns back on.
- **Post-Tunnel Recovery (All 49 Scenarios):**
  - **5 s after exit (`rec_5s_pos_2d_err_m`):** 1D KF mean `0.17 m` (med `0.16 m`, max `0.43 m`); EKF 2D mean `0.38 m` (med `0.28 m`, max `1.75 m`).
  - **15 s after exit (`rec_15s_pos_2d_err_m`):** 1D KF mean `0.26 m` (med `0.23 m`, max `0.64 m`); EKF 2D mean `0.31 m` (med `0.24 m`, max `0.85 m`).
  - Because post-exit GPS fixes are clean `1 Hz` GT (`r_pos_std = 3.0 m`) while tunnel-exit covariance `P` has grown large, the Kalman gain approaches `1` and snaps both filters back within sub-meter accuracy inside 5 seconds.
- **Reproducibility & Parity (`P1`–`P7` & JS↔Python 49/49):**
  - **Python↔Kaggle (`P1`–`P7`):** Local engine math matches the Kaggle reference notebooks to `1e-15`; minor CSV differences against pre-saved Kaggle outputs (e.g., `ba_mean` `0.1178` vs `0.1179` on `2021-12-15-US-MTV-1`, up to `2.89%` on one 60 s replay row) trace solely to `pandas.DataFrame.sort_values("utcTimeMillis")` default `quicksort` tie-breaking on 23–37 duplicate IMU timestamps per drive between Kaggle pandas 2.2 and local pandas 2.3.3.
  - **Live JS↔Archived Python (`simulator/tests/filters.parity.test.mjs`):** Across all **49 scenarios**, live browser JS execution (`simulateScenario` on `simulator/data/drives/*.js`) matches the archived Python golden reference in [`artifacts/offline_saved_by_python/`](../artifacts/offline_saved_by_python/) within `maxMetricDiff = 2.971e-10`, `maxCalloutDiff = 2.373e-12`, and `maxTrajDiff = 1.099e-9` (well inside the `1e-6` assertion threshold, with worst cold full-drive execution `86.74 ms` and worst warm execution `36.38 ms`).

---

## 5. Failure Modes & Why It Breaks

1. **Road Grade Gravity Leakage (`g * sin(θ)`):** Both filters subtract a **static** pre-tunnel gravity vector (`g0_vec`). Whenever a tunnel climbs or descends (`graded`, `>= 3%` grade), a longitudinal gravity component `±g * sin(θ)` (~`0.3 m/s²` at `3%` grade) leaks directly into `a_long`. Over `120 s`, this unmodeled acceleration drives EKF 2D RMSE from `95.73 m` (flat, `100.00%` 3σ coverage) to `256.23 m` (graded, `71.43%` 3σ coverage) — a **2.68× error jump**.
2. **Quadratic Accelerometer-Bias Drift (`0.5 * δa * t²`):** Even a small residual bias `δb_a` or uncompensated pitch offset grows quadratically with outage time. Across `300 s` (`8.25–8.95 km`, `stress_>5km`), EKF mean 2D RMSE reaches `1382.21 m` and 1D KF 1D RMSE hits `2189.81 m` with `50.67%` `3σ` coverage — well past single-exit navigation utility without external aiding.
3. **Lack of Zero-Velocity Updates (ZUPT):** In stop-and-go tunnel congestion, clamping `v >= 0` prevents backward motion, but uncompensated positive bias still creeps forward (`v > 0`) because no stationary detector resets `v = 0` and calibrates `b_a`.
4. **1D KF Map & Single-Lane Dependency:** Projecting `s` onto `RoutePolyline` masks lateral drift (`cross_track ≈ 0`), making 1D KF look artificially accurate on gentle curves while offering zero awareness of lane departures, ramp forks, or heading divergence.
5. **Clean-GPS & Single-Device Scope:** Because open-sky and post-exit fixes use noise-free `1 Hz` GT from a single phone model (`SamsungGalaxyS20Ultra`, 8 drives), the simulator tests pure IMU dead-reckoning rather than portal GNSS multipath or cross-device sensor variance.

---

## 6. What Next with Real Devices

Tracked in [`docs/future-improvements.md`](future-improvements.md) in priority order for production smartphone deployment:

1. **Dynamic 3D AHRS / Pitch Estimation:** Track roll and pitch continuously (instead of freezing `g0_vec`) to remove `g * sin(θ)` leakage on graded tunnels — directly targeting the `~2.7×` graded vs. flat gap at `120 s`.
2. **Zero-Velocity Updates (ZUPT):** Detect stationary periods from gyro/accel variance to clamp `v = 0` and re-observe `b_a` during tunnel traffic jams.
3. **Realistic GNSS Degradation & Portal Outlier Rejection:** Model pre-portal multipath, DOP inflation, delayed TTFF on exit, and chi-squared/NIS innovation gating instead of clean `1 Hz` GT fixes.
4. **EKF + Lateral Map Matching:** Retain the 6-state 2D EKF's heading tracking while softly projecting cross-track drift (`64.69 m` mean at `120 s`) onto road-network geometry.
5. **Magnetometer (`UncalMag`) Fusion with Distortion Rejection:** Bound long-duration heading drift (`5.70°` yaw RMSE at `300 s`) outside steel-reinforced segments while gating out tunnel magnetic anomalies via innovation checks.
6. **Multi-Device / Multi-Vehicle Dataset Expansion:** Validate calibration and noise covariances across diverse handsets, mounting orientations (pocket, vent mount, cupholder), and real underground tunnel captures.
