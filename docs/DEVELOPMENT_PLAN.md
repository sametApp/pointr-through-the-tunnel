# Development Plan — Through the Tunnel

> **Referanslar:** Gereksinimler → [`REQUIREMENTS.md`](REQUIREMENTS.md) · Mimari & Sözleşme → [`ARCHITECTURE.md`](ARCHITECTURE.md) · Kararlar → [`DECISIONS.md`](DECISIONS.md)

## 1. Geliştirme Fazları (5 Faz)

### Faz 1 — Ortam, Konfigürasyon ve Etiket Kataloğu
- **Kapsam:** `pyproject.toml` (`numpy`, `pandas`, `dev: pytest`; `torch`/`pyarrow` kaldırılır), `.venv`, `.gitattributes`, `tests/conftest.py` (data/parity skip desteği).
- **Konfigürasyon:** `configs/default_config.json` v0.2'ye güncellenir; [`reference/scenario-tags.md`](reference/scenario-tags.md) kataloğu `configs/scenario_tags.json` olarak kaydedilir.
- **Doğrulama:** `pytest` smoke testi geçer; config ve 49 etiket yüklenir.

### Faz 2 — Engine Çekirdeği ve Kaggle Parity (`src/tunnel_pos/`)
- **Kapsam:** `io_sync.py` → `calibration.py` → `kf1d.py` → `ekf2d.py` → `corridors.py` (`RoutePolyline` dahil).
- **Kurallar:** Doğrudan okunabilir fonksiyonlar (`Protocol`/adapter/legacy yok); her modül için sentetik birim testi + Kaggle CSV parity testi.
- **Parity Matrisi (`kaggle/**/out*/data/` salt-okunur referansları):**

| # | Kontrol | Referans CSV | Kapsam | Tolerans |
|---|---|---|---|---|
| **P1** | Sync meta (`dur`, `gap_ratio`, `gt_ratio`, `bearing_mae`) | EKF `02_sync_and_calib_quality.csv` | 8 sürüş | 0.06 s / 1e-5 / 1e-5 / 0.011° |
| **P2** | 2D kalibrasyon (`g0_norm`, `cal_used`, `corr`, `bg_cal`) | EKF `02_sync_and_calib_quality.csv` | 8 sürüş | 0.0011 / 1e-5 (`bg`) |
| **P3** | 1D kalibrasyon (`g_norm`, `a_long_dv_corr`) | 1D `02_sync_quality.csv` | 8 sürüş | 0.0011 |
| **P4** | 1D open-sky (`mean_nis`, `prior_*`, `ba_*`) | 1D `03_kf_open_sky_check.csv` | 3 train | 0.0011 (`ba`: 1e-4) |
| **P5** | 2D open-sky (`nis_per_dof`, `prior_*`, `ba/bg_*`) | EKF `03_2d_ekf_open_sky_check.csv` | 3 train | 0.0011 (`bg`: 1e-5) |
| **P6** | Koridorlar + 49 seçilen `(drive, dur, t0)` | EKF `04_*` + `05_*` | val + test | 0.06 s + **küme eşit** |
| **P7** | EKF replay metrikleri (49 senaryo) | EKF `05_2d_ekf_replay_metrics.csv` | 49 senaryo | rtol 1e-3 / CSV yuvarlama |

### Faz 3 — Metrikler, `callout`, Çift Modlu 50 Hz `.js` Export ve CLI
- **Kapsam:** `export.py` + `__main__.py`.
- **İşler:** 49 senaryonun tamamında 1D KF + 2D EKF replay; `callout` zamanlama hatası; 1D lift; varsayılan **v2.0** canlı sürüş-girdi export'u (`simulator/data/{index.js, drives/*.js}`, `24,989,562 bytes` / `~23.83 MiB`) ve `--offline-bundles` ile **v1.0** tam 50 Hz (yuvarlama yok) altın referans arşivi (`artifacts/offline_saved_by_python/{index.js, scenarios/*.js, QR_PARAMETERS.txt}`, `137,334,823 bytes` / `~131.0 MiB`); `python -m tunnel_pos export` (`--drive/--t0/--duration/--set/--offline-bundles`), `parity`, `validate`.
- **Doğrulama:** `python -m tunnel_pos parity` çıkış kodu `0` (`P1`–`P7`); `python -m tunnel_pos validate simulator/data` ve `python -m tunnel_pos validate artifacts/offline_saved_by_python` 49 senaryoda `ALL OK` verir; NaN/Inf yok; tünel içi GPS fix yok.

### Faz 4 — Canlı Tarayıcı İçi Statik Simülatör (`simulator/`)
- **Kapsam:** `index.html`, `css/theme.css`, **6 JS modülü** `js/{loader,filters,playback,map,charts,main}.js`, `simulator/tests/{playback,filters.parity}.test.mjs`.
- **Özellikler:** `loader.js` ile v2.0 `drives/<route_id>.js` yükleme + `filters.js` içinde canlı 64-bit `Float64Array` `LeanKF1D` & `EKF2D6State` çalıştırma (`(route_id, params)` open-sky önbelleği), `1D KF Parameters (Q & R)` ve `2D EKF Parameters (Q & R)` canlı ayar kartları + per-filter **`Reset Values`** düğmeleri (`resetKf1dParamsBtn`, `resetEkf2dParamsBtn`), `Live JS · X.X ms` rozeti, Blueprint harita, Route/Tunnel dropdown (49 senaryo), sarı fade tünel + portallar + `EXIT CALLOUT`, sabit siyah GT noktası (en üstte), `1D KF` / `EKF` / `Both` + büyüyen `3σ` haleleri, hız (`×0.5…×10`) + scrubber, durum rozeti, **Hata/3σ grafiği**, **Telefon Sensör Telemetri grafiği** (`a_long`, `w_yaw`, GPS), etiket chip'leri, metrik tablosu ve *About* modalı.
- **Doğrulama:** `node --test simulator/tests/playback.test.mjs simulator/tests/filters.parity.test.mjs` (`10/10 passed`, 49/49 JS↔Python parity `maxTrajDiff = 1.099e-9`, `maxMetricDiff = 2.971e-10`, `maxCalloutDiff = 2.373e-12`); `file://` ile çift tıkta açılır, DevTools Network'te sıfır dış istek, 1080p'de akıcı oynatma, 300 s senaryosunda kırpma + sayısal `r` çalışır.

### Faz 5 — Write-up, README, Lisans ve Final Teslim
- **Kapsam:**
  - `docs/WRITEUP.md`: Yaklaşım (1D KF ↔ EKF ablasyonu), varsayımlar (`500 m–5 km`: 44/49 + 5 sınır, GT-as-GPS, sabit tutucu), canlı JS simülasyonu + `Q`/`R` ayarı, sonuçlar, JS↔Python parity, sınırlamalar ve sonraki adımlar.
  - `README.md`: Kurulum, simülatörü açma, canlı `Q`/`R` ayarı, CLI komutları, doğrulama tablosu, `AI Usage Disclosure`.
  - `kaggle/KAGGLE_WORKFLOW.md` en üstüne `SUPERSEDED` notu eklenir.
  - **Lisans kontrolü (R-07):** GSDC/Kaggle yeniden dağıtım kuralları `README.md` içinde belgelenir.
  - `simulator/data/` ve `artifacts/offline_saved_by_python/` dahil tüm proje doğrulanıp commit'lenir.

---

## 2. Canlı Mülakat Playbook'u (PDF: *"ask for new scenarios and parameter changes live"*)

45–60 dakikalık görüşmede canlı değişiklik istendiğinde:
- **Canlı `Q` / `R` parametre ayarları (terminal gerektirmez):** Yan paneldeki **`1D KF Parameters (Q & R)`** (`q_accel`, `q_bias`, `r_pos_std_m`, `r_vel_std_mps`) ve **`2D EKF Parameters (Q & R)`** (`q_accel`, `q_gyro`, `q_ba`, `q_bg`, `r_pos_std_m`, `r_vel_std_mps`, `r_yaw_std_deg`) kutucuklarından herhangi biri doğrudan tarayıcıda düzenlenir; `Enter` / alan dışı tıklama veya `Play` anında filtreler milisaniyeler içinde (`Live JS · X.X ms`) yeniden çalışıp harita, `3σ` haleleri, callout zamanlaması ve metrik tablosunu günceller. Her kartın üstündeki **`Reset Values`** düğmesi (`resetKf1dParamsBtn` / `resetEkf2dParamsBtn`) Python altın referans varsayılanlarına anında geri döner.
- **Keyfi yeni senaryo / `t0` / süre kesiti:** Mevcut 49 senaryo dışından yeni bir tünel kesiti istendiğinde CLI ile v2.0 export çalıştırılıp tarayıcıda `F5` ile yenilenir:
  ```bash
  python -m tunnel_pos export --drive 2021-03-16-US-MTV-3 --t0 420 --duration 90
  ```
- *(İsteğe bağlı CLI override:)* Aynı komut `--set ekf_2d.q_gyro=0.10 --set ekf_2d.r_pos_std_m=5.0` ile varsayılanları da güncelleyebilir; ancak canlı mülakat akışında `Q`/`R` keşfi doğrudan tarayıcı içinden yapılır.

---

## 3. Mülakat Demo Akışı ve Manuel QA Özeti

1. **Straight · Flat · 60 s (`Both`, ×1):** GPS açıkken iki filtre GT'ye yapışık (`r ≈ GPS R`); sensör grafiğinde `a_long`, `w_yaw` ve 1 Hz GPS çizgisi görünür.
2. **Tünel Girişi:** Rozet `GPS DENIED`, yalnızca IMU, haleler büyür (süper-lineer).
3. **Çıkış Anonsu (`Exit Callout`):** Çıkışa 200 m kala `EXIT CALLOUT` tetiklenir; EKF'in zamanlama hatası gösterilir.
4. **Çıkış & Toparlanma:** GPS dönünce hata ~0.3 m'ye iner, haleler küçülür.
5. **Curvy & Graded Senaryolar:** `Curvy`'de 1D harita-bağımlılığı vs EKF 2D serbestliği; `Graded`'da statik yerçekimi sızması nedeniyle oluşan büyük drift dürüstçe gösterilir.
6. **About (`ⓘ`):** Sınırlar (`GPS = 1 Hz GT`, sentetik tünel, `500 m–5 km` notu, 8 sürüş / tek telefon) özetlenir.

---

## 4. Riskler

| ID | Risk | Azaltma |
|---|---|---|
| **R-01** | Kaggle parity farkı | Aşamalı kontrol: önce P1 (sync) → P2/P3 (kalibrasyon) → P4/P5 (open-sky) → P6 (koridor) → P7 (replay). |
| **R-02** | Yerel `device_imu.csv`'de `elapsedRealtimeNanos` yok | Notebook'lar zaten `utcTimeMillis` kullanıyor; `io_sync.py` buna uyar (DD-04). |
| **R-03** | Eğimli yollarda (`graded ≥ 3%`) yüksek hata | Gizlenmez; `graded` etiketiyle seçilebilir, nedeni `WRITEUP.md` ve *About*'ta açıklanır. |
| **R-04** | 300 s'de km mertebesi haleler (`stress_>5km`) | Sabit viewport GT ∪ tahmin bbox'ına göre kurulur; taşan halo kırpılır ve HUD'da sayısal `r` yazılır. |
| **R-05** | 50 Hz × 49 `.js` dosyası repo boyutunu büyütür | Çift `.json` yazılmaz (yalnızca `.js`), böylece boyut yarıda tutulur ve tam 50 Hz hassasiyet korunur. |
| **R-06** | Python 3.14 + numpy/pandas uyumu | Faz 1'de `.venv` ile doğrulanır; gerekirse `py -3.12` venv açılır. |
| **R-07** | GSDC verisinin (177 MB) yeniden dağıtım lisansı | Faz 5'te yarışma kuralları kontrol edilip gerekirse kullanıcıya `data/` çıkarma önerisi verilir. |
