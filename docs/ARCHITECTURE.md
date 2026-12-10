# Sistem Mimarisi, Sözleşme ve Tasarım

## 1. Yüksek Seviye Veri Akışı

```text
data/gsdc_s20ultra_8drives_data/ (salt-okunur CSV: UncalAccel, UncalGyro, 1 Hz GT)
        │
        ▼
ENGINE (Python · src/tunnel_pos/ · yalnızca numpy + pandas)
  io_sync.py ─► calibration.py ─┬─► kf1d.py  (1D KF: [s, v, b_a])
                                └─► ekf2d.py (6-State EKF: [E, N, v, ψ, b_a, b_g])
  corridors.py (EKF koridor seçimi + RoutePolyline 1D→2D lift)
  configs/scenario_tags.json (kürasyonlu etiketler)
        │
        ├─► export.py (varsayılan v2.0) ─► simulator/data/{index.js, drives/<route_id>.js}
        │                                  (50 Hz kalibreli IMU + 1 Hz GT, 6 dosya, ~23.83 MiB)
        │
        └─► export.py --offline-bundles ─► artifacts/offline_saved_by_python/
                                           {index.js, scenarios/*.js, QR_PARAMETERS.txt}
                                           (49 v1.0 altın referans çıktısı, 51 dosya, ~131.0 MiB)
        │
        ▼
SIMULATOR (statik HTML + 6 Vanilla JS ES modülü + Canvas2D · build yok · ağ yok)
  loader.js ─► filters.js (LeanKF1D + EKF2D6State · Float64Array · canlı Q/R ayarı ─► runtime bundle)
                   │
                   ▼
             playback.js ─► map.js + charts.js + main.js
```

---

## 2. Hedef Dosya Yapısı

```text
pointr-through-the-tunnel/
├── pyproject.toml                  # yalnızca numpy, pandas (+ dev: pytest)
├── configs/
│   ├── default_config.json         # tüm filtre ve koridor parametreleri (tek kaynak)
│   └── scenario_tags.json          # 49 senaryo için kürasyonlu etiket sözlüğü
├── src/tunnel_pos/
│   ├── __init__.py
│   ├── io_sync.py                  # GSDC CSV okuma, 50 Hz causal ZOH, ENU & legacy s
│   ├── calibration.py              # calibrate_axes_1d, calibrate_axes_2d
│   ├── kf1d.py                     # LeanKF1D + run_open_sky_1d / run_scenario_1d
│   ├── ekf2d.py                    # EKF2D6State + run_open_sky_2d / run_scenario_2d
│   ├── corridors.py                # koridor çıkarımı/seçimi, pencere istatistikleri, RoutePolyline
│   ├── export.py                   # metrikler, callout, doğrulama, v2.0 drive & v1.0 .js bundle yazımı
│   └── __main__.py                 # CLI: export (--drive/--t0/--duration/--set/--offline-bundles), parity, validate
├── simulator/
│   ├── index.html
│   ├── css/theme.css
│   ├── js/{loader,filters,playback,map,charts,main}.js
│   ├── data/{index.js, drives/*.js} # v2.0 canlı sürüş girdileri (6 dosya, ~23.83 MiB)
│   └── tests/                      # node --test (playback + 49/49 JS↔Python filtre parity testleri)
├── artifacts/
│   └── offline_saved_by_python/    # v1.0 arşivlenmiş Python altın referans (51 dosya, ~131.0 MiB) + QR_PARAMETERS.txt
├── tests/                          # pytest (birim + data + parity testleri)
├── docs/                           # dokümantasyon
├── kaggle/                         # SALT-OKUNUR referans notebook'lar ve CSV çıktıları
└── data/                           # SALT-OKUNUR GSDC ham verisi
```

---

## 3. Python Modülleri ve Algoritma Özeti (Notebook Referanslı)

Sayısal davranış `kaggle/EKF_WithGyro/...ipynb` ve `kaggle/1D_KF_WithoutGyro/...ipynb` ile birebir aynıdır:

1. **`io_sync.py`:** `device_imu.csv` içinden yalnızca `UncalAccel` ve `UncalGyro` (`UncalMag` yok sayılır), `ground_truth.csv` içinden 1 Hz GT okunur; IMU örtüşme aralığına kırpılır. `utcTimeMillis` üzerinden `dt = 0.02 s` ızgarasına **causal ZOH** (`np.searchsorted(..., side="right") - 1`) ile örneklenir; aralık `> 0.25 s` ise `imu_gap = True`. GT yalnızca `has_gt_fix = True` adımlarında doludur. Koordinatlar: `latlon_to_enu_m` (ilk nokta orijin) ve 1D için `legacy_arclength_m` (`111_320 m/°` sabiti).
2. **`calibration.py`:**
   - `calibrate_axes_1d`: İlk hareketli `45 s` (`std(v) > 1.5`) penceresinden statik yerçekimi + ileri yön `f_hat` → `a_long`.
   - `calibrate_axes_2d`: İlk `45 s` sakin gyro (`< 0.05 rad/s`) ile `g0_vec`, ilk `≤ 120 s` içinde Procrustes ile `f_hat`, `l_hat` ve `bg_cal_ref` → `a_long`, `w_yaw`.
3. **`kf1d.py` (`LeanKF1D`):** Durum `[s, v, b_a]`; sabit `F, B, H, Q, R`; `v ≥ 0` kısıtı; `imu_gap` anında `P *= 10`; Joseph form güncellemesi. Open-sky koşusundan `o_start - 1` durumu devralınıp tünelde yalnızca `predict`, çıkışta `update` çalışır.
4. **`ekf2d.py` (`EKF2D6State`):** Durum `[E, N, v, ψ, b_a, b_g]`; orta-nokta nonlineer kinematik; analitik 6×6 Jacobian `F_k` ve giriş-eşlemeli `Q_k`; `v ≥ 2.0 m/s` iken 4B (yaw dahil), altında 3B Joseph güncellemesi.
5. **`corridors.py` & `RoutePolyline`:** 1 Hz GT'de `v < 2.0` veya 3 s ort. `|dψ/dt| > 6°/s` olan adımlar `15 s` tamponla elenir; `≥ 35 s` temiz koridorlar çıkarılır. Her `(drive, duration)` için `t0 ≥ 90 s`, `heading_span ≤ 100°` şartıyla en fazla 3 başlangıç seçilir. `RoutePolyline(s_m, e_m, n_m)` doğrusal enterpolasyon (`xy_at(s)`) ile 1D çıktıyı 2D haritaya taşır; dışarı taşarsa uç teğetinde uzatır.
6. **`export.py`:**
   - Varsayılan modda (`export_live_drives`, `export_live_single_scenario`) 5 validation+test sürüşünün tam 50 Hz kalibreli IMU + 1 Hz GT verilerini `build_drive_bundle` ile `simulator/data/drives/<route_id>.js` olarak ve 49 senaryonun `o_start`/`o_end`/özet metriklerini + `defaults.{kf_1d, ekf_2d}` sözlüğünü **v2.0** `simulator/data/index.js` içine yazar.
   - `--offline-bundles` modunda (`export_all_scenarios`, `export_single_scenario`) çift filtreyi 49 senaryoda koşturup tam 50 Hz **v1.0** `.js` bundle'larını ve `index.js` dosyasını (`artifacts/offline_saved_by_python/`) üretir; native metrikleri (`pos_2d_rmse`, `along/cross`, `velocity_rmse`, `heading_rmse`, native `3σ` kapsamı, `rec_5s/15s`), `callout` zamanlama hatasını (`s_trigger_m`) ve `RoutePolyline` lift'ini hesaplar.
   - `validate_data_dir` hem `schema_version == "2.0"` (`validate_drive_dict`, `drives/*.js`) hem de `schema_version == "1.0"` (`validate_bundle_dict`, `scenarios/*.js`) dizinlerini doğrular (NaN/Inf yok, dizi uzunlukları tutarlı, tünelde GPS fix yok).

---

## 4. Konfigürasyon (`configs/default_config.json` v0.2)

Düz JSON sözlüğü olarak yüklenir (dataclass karmaşıklığı yok; CLI `--set ekf_2d.q_gyro=0.1` ile ezilebilir):

```jsonc
{
  "project": "pointr-through-the-tunnel",
  "version": "0.2.0",
  "seed": 42,
  "data": {
    "root": "data/gsdc_s20ultra_8drives_data/train",
    "phone_model": "SamsungGalaxyS20Ultra",
    "split_manifest": {
      "train":      ["2021-12-08-US-LAX-3", "2021-07-19-US-MTV-1", "2021-12-15-US-MTV-1"],
      "validation": ["2021-12-08-US-LAX-1"],
      "test":       ["2021-03-16-US-MTV-3", "2021-04-02-US-SJC-1", "2021-12-28-US-MTV-1", "2021-12-09-US-LAX-2"]
    }
  },
  "synchronizer": { "target_hz": 50, "dt_sec": 0.02, "max_imu_gap_sec": 0.25 },
  "kf_1d": {
    "q_accel": 1.5, "q_bias": 0.002, "r_pos_std_m": 3.0, "r_vel_std_mps": 0.4,
    "p0_diag": [25.0, 4.0, 0.25], "imu_gap_cov_scale": 10.0, "cal_sec": 45.0
  },
  "ekf_2d": {
    "q_accel": 1.5, "q_gyro": 0.03, "q_ba": 0.002, "q_bg": 0.00008,
    "r_pos_std_m": 3.0, "r_vel_std_mps": 0.4, "r_yaw_std_deg": 5.0,
    "yaw_update_min_speed_mps": 2.0, "p0_diag": [25.0, 25.0, 4.0, 0.25, 0.25, 0.0004],
    "imu_gap_cov_scale": 10.0, "cal_max_sec": 120.0
  },
  "scenario": {
    "outage_durations_sec": [30, 60, 120, 300],
    "pre_roll_sec": 45, "post_roll_sec": 30,
    "export_splits": ["validation", "test"]
  },
  "corridors": {
    "min_speed_mps": 2.0, "max_yaw_rate_dps": 6.0, "turn_buffer_sec": 15.0,
    "max_heading_span_deg": 100.0, "min_corridor_len_sec": 35.0,
    "min_warmup_sec": 90.0, "starts_per_drive": 3, "stop_speed_threshold_mps": 0.5
  },
  "export": { "rate_hz": 50, "out_dir": "simulator/data", "tags_file": "configs/scenario_tags.json" },
  "display": { "sigma_multiplier": 3.0 }
}
```

---

## 5. Veri Sözleşmesi (`.js` Sarmalayıcı, v2.0 Sürüş Girdisi → Runtime / Arşiv v1.0 Bundle)

Engine tüm veri dosyalarını `<script>` etiketiyle `file://` altında çalışacak iki satırlık `window.__TUNNEL_DATA__` `.js` sarmalayıcısı olarak yazar (Python/Node testleri atama satırını ayırıp `JSON.parse` ile okur):

### A. Canlı Sürüş-Girdi Sözleşmesi (`simulator/data/`, `schema_version: "2.0"`, 6 dosya / `24,989,562 bytes` ≈ `23.83 MiB`)
- **`simulator/data/index.js`** → `window.__TUNNEL_DATA__.index`:
  - `schema_version: "2.0"`
  - `defaults`: `{ dt_sec: 0.02, rate_hz: 50, pre_roll_sec: 45, post_roll_sec: 30, kf_1d: {...}, ekf_2d: {...} }`
  - `routes[]`: `{ route_id, drive_id, label ("Mountain View · 2021-03-16 (MTV-3)"), split, drive_js ("drives/<route_id>.js"), scenario_ids }`
  - `scenarios[]`: `{ id, route_id, drive_id, split, label, t0_sec, duration_sec, o_start, o_end, pre_roll_sec, post_roll_sec, tags, properties, default_summary }`
- **`simulator/data/drives/<route_id>.js`** → `window.__TUNNEL_DATA__.drives["<route_id>"]`:
  - `schema_version: "2.0"`, `route_id`, `drive_id`, `split`, `dt_sec: 0.02`, `rate_hz: 50`, `n_steps`
  - `imu_50hz`: `{ a_long_1d: [...], a_long_2d: [...], w_yaw_2d: [...], imu_gap_indices: [...] }` (tam hassasiyetli 50 Hz kalibreli IMU)
  - `gt_1hz`: `{ grid_idx: [...], t_sec: [...], s_m: [...], e_m: [...], n_m: [...], alt_m: [...], v_mps: [...], yaw_rad: [...] }` (1 Hz yer gerçeği olayları)

### B. Runtime & Arşiv Senaryo Bundle Sözleşmesi (`simulateScenario()` çıktısı & `artifacts/offline_saved_by_python/`, `schema_version: "1.0"`)
Tarayıcıda `filters.js` içindeki `simulateScenario(driveData, scenarioEntry, params, defaults)` çağrısı, `artifacts/offline_saved_by_python/scenarios/<id>.js` dosyalarıyla birebir aynı şemada (`~131.0 MiB` / `137,334,823 bytes`, 51 dosya, `QR_PARAMETERS.txt` dahil) v1.0 uyumlu senaryo nesnesi üretir:

```jsonc
{
  "schema_version": "1.0",
  "scenario": {
    "id": "2021-03-16-US-MTV-3__t0156__d060", "route_id": "2021-03-16-US-MTV-3",
    "drive_id": "2021-03-16-US-MTV-3/SamsungGalaxyS20Ultra", "split": "test",
    "t0_sec": 156.0, "duration_sec": 60, "pre_roll_sec": 45, "post_roll_sec": 30,
    "tags": ["gentle_curve", "flat"],      // configs/scenario_tags.json'dan
    "properties": { "length_m": ..., "mean_speed_mps": ..., "heading_span_deg": ..., "max_abs_grade_pct": ... }
  },
  "time": { "rate_hz": 50, "t_start_rel": -45.0, "n_samples": 6751 },
  "route": { "s_m": [...], "e_m": [...], "n_m": [...], "s_entry_m": ..., "s_exit_m": ... },
  "gt": { "e_m": [...], "n_m": [...], "s_m": [...], "v_mps": [...] },             // 50 Hz tam hassasiyet
  "sensors": { "a_long_mps2": [...], "w_yaw_rps": [...] },                        // 50 Hz tam hassasiyet
  "gps_fixes": { "t_rel": [...], "e_m": [...], "n_m": [...] },                    // yalnızca tünel dışı 1 Hz
  "callout": {
    "distance_before_exit_m": 200.0, "s_trigger_m": ..., "e_m": ..., "n_m": ...,
    "t_gt_rel": ...,
    "kf1d":  { "t_est_rel": ..., "timing_err_sec": ..., "pos_err_at_callout_m": ... },
    "ekf2d": { "t_est_rel": ..., "timing_err_sec": ..., "pos_err_at_callout_m": ... }
  },
  "estimators": {
    "kf1d":  { "label": "1D KF",  "e_m": [...], "n_m": [...], "s_m": [...], "v_mps": [...], "sigma_pos_m": [...], "err_m": [...] },
    "ekf2d": { "label": "EKF 2D", "e_m": [...], "n_m": [...], "v_mps": [...], "heading_rad": [...], "sigma_pos_m": [...], "err_m": [...] }
  },
  "metrics": { "kf1d": { ... }, "ekf2d": { ... } }
}
```

**Belirsizlik (`sigma_pos_m`):** 1D KF için `√P_ss`; EKF 2D için `√λ_max(P_EN)`. Çizilen halo yarıçapı `3 · sigma_pos_m` (dünya ölçeğinde m → px).

---

## 6. Simülatör Tasarımı ve Modülleri

### Modüller (6 sade Vanilla JS ES dosyası)
- **`loader.js`:** `<script>` enjeksiyonu ile `index.js` ve seçilen v2.0 `drives/<route_id>.js` dosyasını (`loadDrive`) yükleyip önbelleğe alır (ayrıca v1.0 `loadScenario` yardımcısını içerir).
- **`filters.js`:** Saf DOM-bağımsız 50 Hz sayısal motor (`RoutePolyline`, `LeanKF1D`, `EKF2D6State`, `prepareDriveData`, `runOpenSky1D`, `runOpenSky2D`, `runScenario1D`, `runScenario2D`, `simulateScenario`). 64-bit `Float64Array` kullanır ve open-sky geçişini `(route_id, params)` anahtarıyla LRU önbelleğinde (`MAX_OPENSKY_CACHE_ENTRIES = 32`) tutarak anlık yeniden hesaplama sağlar.
- **`playback.js`:** Saf saat (`tick`, `seek`, hız `0.5/1/2/5/10`), `stateAt(bundle, tRel)` (50 Hz dizilerde lineer ara değer) ve `fitViewport` (GT ∪ tahmin noktalarına göre sabit kamera). `node --test` ile test edilir.
- **`map.js`:** Blueprint ızgara → yol bandı → sarı fade tünel (`ENTRY · GPS lost`, `EXIT · GPS returns`, `EXIT CALLOUT`, `NO GPS ZONE`) → izler → büyüyen `3σ` haleleri → GPS fix'leri → `1D KF` (◆) ve `EKF` (■) → **en üstte sabit boyutlu siyah GT noktası**.
- **`charts.js`:** İki küçük senkron grafik: (1) Hata & `3σ` grafiği, (2) Telefon Sensör Telemetri grafiği (`a_long`, `w_yaw`, GPS lock/denied bandı).
- **`main.js`:** Route / Tunnel dropdown'ları, `1D KF | EKF | Both` mod seçici, transport/slider, **Live HUD** (`Live JS · X.X ms` hesaplama rozeti `liveComputeBadge` + callout bildirimi), etiket chip'leri, metrik tablosu, *About / Limitations* modalı ve **Canlı Q & R Ayar Kartları**:
  - **`1D KF Parameters (Q & R)`:** `q_accel`, `q_bias`, `r_pos_std_m`, `r_vel_std_mps` + durum rozeti (`kf1dStatusPill`: `Default` / `Modified`) + üstte **`Reset Values`** (`resetKf1dParamsBtn`).
  - **`2D EKF Parameters (Q & R)`:** `q_accel`, `q_gyro`, `q_ba`, `q_bg`, `r_pos_std_m`, `r_vel_std_mps`, `r_yaw_std_deg` + durum rozeti (`ekf2dStatusPill`: `Default` / `Modified`) + üstte **`Reset Values`** (`resetEkf2dParamsBtn`).
  - Parametreler `index.defaults.kf_1d` / `index.defaults.ekf_2d` ile başlatılır; giriş değişikliği (`change`/`Enter`) veya bekleyen düzenleme varken `Play` basıldığında `simulateScenario` canlı çalışır.

### Görsel Palet (Açık Blueprint — Siyah GT Görünürlüğü + Okabe-Ito)
- Zemin `--paper: #EEF4FB`, ızgara `rgba(0,82,155,0.10 / 0.22)`, yol bandı `#D4E3F4`, merkez çizgisi `#0B3A66`.
- GT: `#000000` (6 px sabit, beyaz kenarlıklı) · 1D KF: `#D55E00` (◆) · EKF: `#0072B2` (■) · GPS fix: `#009E73` · Tünel sarı fade: `#F0E442`.
- Sayılar ekranda yuvarlanarak (`tabular-nums`, `0.1 m`), 300 s uzun senaryolarda ekran dışına taşan haleler kırpılıp kenarda sayısal `r = … km` etiketi gösterilir.
