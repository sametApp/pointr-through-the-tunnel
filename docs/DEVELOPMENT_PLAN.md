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

### Faz 3 — Metrikler, `callout`, 50 Hz `.js` Export ve CLI
- **Kapsam:** `export.py` + `__main__.py`.
- **İşler:** 49 senaryonun tamamında 1D KF + 2D EKF replay; `callout` zamanlama hatası; 1D lift; **50 Hz tam hassasiyetli** (yuvarlama yok) `.js` bundle + `index.js` üretimi; `python -m tunnel_pos export` (canlı mülakat için `--drive/--t0/--duration/--set`), `parity`, `validate`.
- **Doğrulama:** `python -m tunnel_pos parity` çıkış kodu `0`; `validate` tüm 49 bundle'da geçer; NaN/Inf yok; tünel içi GPS fix yok.

### Faz 4 — Statik Simülatör (`simulator/`)
- **Kapsam:** `index.html`, `css/theme.css`, `js/{loader,playback,map,charts,main}.js`, `simulator/tests/*.test.mjs`.
- **Özellikler:** Blueprint harita, Route/Tunnel dropdown (49 senaryo), sarı fade tünel + portallar + `EXIT CALLOUT`, sabit siyah GT noktası (en üstte), `1D KF` / `EKF` / `Both` + büyüyen `3σ` haleleri, hız (`×0.5…×10`) + scrubber, durum rozeti, **Hata/3σ grafiği**, **Telefon Sensör Telemetri grafiği** (`a_long`, `w_yaw`, GPS), etiket chip'leri, metrik tablosu ve *About* modalı.
- **Doğrulama:** `node --test simulator/tests` yeşil; `file://` ile çift tıkta açılır, DevTools Network'te sıfır dış istek, 1080p'de akıcı oynatma, 300 s senaryosunda kırpma + sayısal `r` çalışır.

### Faz 5 — Write-up, README, Lisans ve Final Teslim
- **Kapsam:**
  - `docs/WRITEUP.md`: Yaklaşım (1D KF ↔ EKF ablasyonu), varsayımlar (`500 m–5 km`: 44/49 + 5 sınır, GT-as-GPS, sabit tutucu), simülasyon, sonuçlar, sınırlamalar ve sonraki adımlar.
  - `README.md`: Kurulum, simülatörü açma, CLI komutları, `AI Usage Disclosure`, ekran görüntüleri (`docs/img/`).
  - `kaggle/KAGGLE_WORKFLOW.md` en üstüne `SUPERSEDED` notu eklenir.
  - **Lisans kontrolü (R-07):** GSDC/Kaggle yeniden dağıtım kuralları kontrol edilir; gerekirse `data/` git'ten çıkarma önerisi kullanıcıya sunulur.
  - `simulator/data/` dahil tüm proje git'e commit'lenir ve temiz klonda test edilir.

---

## 2. Canlı Mülakat Playbook'u (PDF: *"ask for new scenarios and parameter changes live"*)

45–60 dakikalık görüşmede yeni bir senaryo veya parametre değişikliği istendiğinde:
- **Yeni senaryo / süre:** `python -m tunnel_pos export --drive 2021-03-16-US-MTV-3 --t0 420 --duration 90`
- **Parametre değiştirme:** `python -m tunnel_pos export --drive 2021-03-16-US-MTV-3 --t0 420 --duration 90 --set ekf_2d.q_gyro=0.10 --set ekf_2d.r_pos_std_m=5.0`
- Ardından tarayıcıda `F5` ile yenilenir (~3–5 s içinde güncellenmiş senaryo ve grafikler görünür).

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
