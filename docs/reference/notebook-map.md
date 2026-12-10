# Notebook Haritası, Baseline Sonuçlar ve Bulgular

> Kaynak notebook'lar **salt-okunurdur**. Hücre numaraları 0 tabanlıdır (`ipynb` içindeki `cells[i]`).

## 1. Notebook → Modül Eşlemesi

### EKF — `kaggle/EKF_WithGyro/pointr-6stateekf-through-the-tunnel-case-stu.ipynb`

| Hücre | İçerik | Hedef modül |
|---|---|---|
| 2 | Seed, `out/` dizini | — (`export.py` çıktı yolları) |
| 4 | `CONFIG`, `SPLIT_MANIFEST`, drive inventory | `configs/default_config.json`, `io_sync.py` |
| 6 | `wrap_angle`, `latlon_to_enu_m`, `load_and_sync_drive_50hz`, `calibrate_2d_imu_axes_pretunnel` | `io_sync.py`, `calibration.py` |
| 8 | `EKF2D6State`, `run_ekf_open_sky`, `run_ekf_continuous_scenario` | `ekf2d.py` |
| 10 | `extract_clean_corridors`, `select_corridor_starts`, `mahalanobis_2d`, `compute_window_grade_stats`, `evaluate_ekf_replays`, `plot_trace_gallery` | `corridors.py`, `export.py` (grafikler yerine simülatör) |
| 12 | Zip paketleme | — |

### 1D KF — `kaggle/1D_KF_WithoutGyro/pointr-1d-kf-through-the-tunnel-case-study.ipynb`

| Hücre | İçerik | Hedef modül |
|---|---|---|
| 2 | Seed, `out/` | — |
| 4 | `CONFIG`, `SPLIT_MANIFEST`, `EDA_NONSTOP_WINDOWS`, inventory | `configs/default_config.json`, `tests/` (eski pencereler yalnızca referans) |
| 6 | `load_and_sync_drive_50hz` (`gt_s_m`), `add_static_longitudinal_accel` | `io_sync.py`, `calibration.py` |
| 8 | `LeanKF1D`, `run_kf_open_sky`, `run_kf_continuous_scenario` | `kf1d.py` |
| 10 | `select_nonstop_starts`, `evaluate_kf_replays`, grafikler | `export.py` (yeni ortak koridorlarda 1D replay) |
| 11–12 | Zip; `diagnose_window` (eğim etkisi teşhisi) | — (`WRITEUP.md` / `graded` analizi) |

## 2. Referans (Parity Hedefi) Dosyaları

| Dosya | İçerik |
|---|---|
| `kaggle/EKF_WithGyro/out_2d_ekf_v2_results/data/01…05_*.csv` | inventory · sync+kalibrasyon kalitesi · open-sky check · koridorlar · **replay metrikleri** |
| `kaggle/EKF_WithGyro/out_2d_ekf_v2_results/models/run_summary.json` | CONFIG, split, açık-gökyüzü özeti, test özetleri (mean/median, eğim tabakalaması) |
| `kaggle/1D_KF_WithoutGyro/out_results/data/01…04_*.csv` | inventory · sync kalitesi · open-sky check · **replay metrikleri** |
| `kaggle/1D_KF_WithoutGyro/out_results/models/run_summary.json` | CONFIG, split, EDA pencereleri, test özeti |

## 3. Baseline Sonuçlar (sağlama için; test sürüşleri, outage süresine göre ortalama)

> Pencereler **farklı** olduğundan 1D ve EKF satırları birebir kıyaslanamaz (DD-03); Faz 3 aynı koridorlarda yeni 1D sayılarını üretir.

**1D KF** (`legacy` nonstop pencereler; native metrik = along-track):

| Outage | Vel RMSE (m/s) | Pos RMSE (m) | Max err (m) | 3σ cov (%) | Rec@5 s (m) |
|---|---|---|---|---|---|
| 30 s | 3.07 | 36.75 | 75.07 | 83.1 | 0.23 |
| 60 s | 5.03 | 132.33 | 260.08 | 70.0 | 0.20 |
| 120 s | 8.43 | 414.40 | 853.10 | 62.3 | 0.16 |
| 300 s | 14.30 | 1821.44 | 3667.16 | 51.1 | 0.25 |

**EKF 2D** (koridor senaryoları; 2B konum):

| Outage | n | Vel RMSE | Pos 2D RMSE (mean / **median**) | Along (mean) | Cross (mean) | Heading RMSE (°) | 3σ cov (%) |
|---|---|---|---|---|---|---|---|
| 30 s | 12 | 1.96 | 25.27 / **16.56** | 23.86 | 7.45 | 0.58 | 80.0 |
| 60 s | 12 | 2.39 | 50.09 / **26.26** | 44.26 | 19.73 | 0.89 | 89.5 |
| 120 s | 12 | 3.96 | 195.52 / **146.32** | 175.88 | 66.85 | 1.71 | 83.3 |
| 300 s | 3 | 12.98 | 1604.92 / **639.24** | 1406.03 | 772.13 | 3.60 | 68.1 |

EKF eğim tabakalaması (30 s): flat 18.65 m (n=8) ↔ graded 38.52 m (n=4); 120 s: flat 110.26 ↔ graded 256.41 → **eğim etiketi anlamlı** (R-05).

**Open-sky check (train, 3 sürüş):** 1D `mean_nis` = 0.867 / 1.848 / 0.683; EKF `mean_nis_per_dof` = 0.221 / 0.455 / 0.143 (konservatif; smartphone-grade R).

## 4. Bulgular (notebook ↔ dokümanlar ↔ veri; agent'lar buraya ekler)

| # | Bulgu | Etki | Karar |
|---|---|---|---|
| F1 | Yerel `device_imu.csv` kolonları: `MessageType, utcTimeMillis, MeasurementX/Y/Z, BiasX/Y/Z` — **`elapsedRealtimeNanos` yok**. Notebook'lar `utcTimeMillis` kullanır | Eski `KAGGLE_WORKFLOW.md` (monotonic saat) geçersiz | DD-04 |
| F2 | EKF notebook markdown'ı koridor tampon süresini "10 s" der, kod/CONFIG **15 s** | Parity | Kod normatif: `turn_buffer_sec = 15` |
| F3 | EKF kalibrasyonu ilk 120 s GT'yi, koridor seçimi ≥ 90 s'yi kullanır; 1D kalibrasyonu "ilk hareketli 45 s penceresini" seçer | **Doğrulandı (çakışma yok)** | 49 senaryonun tamamında `start_t_sec ≥ 121.0 s > 120.0 s`; val/test 1D cal `[0, 45 s]`. Tek config (`90 s`) yeterli — DD-05 |
| F4 | 1D ve EKF notebook'larının yükleyicileri GT için farklı kolon alt kümeleri okur (`dropna` kapsamı), aynı satırları üretmeleri beklenir | Parity | Tek yükleyici (`io_sync.py`); P1/P3 ile doğrula |
| F5 | 1D `gt_s_m` `111_320` sabitiyle, EKF ENU yerel formülle hesaplanır (≤ %0.5 fark) | 1D lift ölçeği | DD-02, R-01 |
| F6 | EKF `p_rad_std = √(P_EE+P_NN)` yalnızca grafik içindir; bundle `sigma_pos_m` = `√λ_max` | Gösterim tutarlılığı | `ARCHITECTURE.md` §5 |
| F7 | 300 s outage yalnızca 4 senaryoda (3 test + 1 val) mümkün ve `8.3–8.9 km` uzunluğunda (`500 m – 5 km` PDF aralığının üzerinde) | Stres senaryosu | `stress_>5km` etiketiyle ayrıca işaretlenir; istatistiksel genelleme iddia edilmez |
| F8 | `pre_outage_plot_sec = 30` yalnızca çizim penceresi; filtre t=0'dan sürekli koşar | Pre-roll serbestçe 45 s seçilebilir | `scenario.pre_roll_sec = 45` |

_(Yeni bulgular F9, F10 … olarak eklenir.)_
