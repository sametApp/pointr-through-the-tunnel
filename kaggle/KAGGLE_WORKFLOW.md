> **SUPERSEDED:** Bu doküman ertelenen GRU planına aittir ve geçersizdir. Güncel mimari ve geliştirme planı için bkz. [docs/DEVELOPMENT_PLAN.md](../docs/DEVELOPMENT_PLAN.md) ve [docs/REQUIREMENTS.md](../docs/REQUIREMENTS.md).

# KAGGLE_WORKFLOW.md — Kaggle → Lokal Teknik Çalışma Rehberi (v3 Lean MVP)

Bu doküman, tek bir bağımsız Kaggle Notebook'unda (GSDC mini-kesit) yapılacak tüm işlemleri ve bu işlemlerden çıkan **pickle-free** artifact'ların lokal repoya (`artifacts/`, `kaggle/`) aktarılmasını tanımlar.

> **Kaynak-of-truth kuralı:** Tüm parametre adları ve varsayılan değerler [`configs/default_config.json`](../configs/default_config.json) dosyasından alınmıştır. Bu rehberde `config.<bölüm>.<anahtar>` biçiminde yazılan her şey o dosyadaki alan adıdır. Config'te **olmayan** ama notebook için gereken alanlar §0.2'de "önerilen ek alanlar" olarak açıkça işaretlenmiştir.

---

## 0. Ön Notlar

### 0.1 `default_config.json` ↔ Bu Rehber Eşleşme Tablosu

| Config alanı | Varsayılan | Rehberde kullanıldığı yer |
|---|---|---|
| `synchronizer.target_hz` | `50` | Blok 2 (sabit ızgara), Blok 5 (pencereleme), scaler `sample_rate_hz` |
| `synchronizer.dt_sec` | `0.02` | Blok 2 (`Ts = 20 ms`), EKF `Δt` |
| `synchronizer.single_initial_offset` | `true` | Blok 2 (tek sabit saat ofseti) |
| `synchronizer.max_imu_gap_sec` | `0.25` | Blok 2 (`imu_gap` eşiği), Blok 5 (pencere dışlama) |
| `warmup.duration_sec` | `45` | Blok 3, Blok 4 (warm-up), Blok 6 |
| `warmup.min_duration_sec` / `max_duration_sec` | `30` / `60` | Blok 4 warm-up ablasyon aralığı |
| `ekf_1d.state` | `["s","v","b_a"]` | Blok 4 |
| `ekf_1d.process_noise_accel` | `0.5` | Blok 4 → `ekf_params.json` `Q` |
| `ekf_1d.process_noise_bias` | `0.01` | Blok 4 → `ekf_params.json` `Q` |
| `ekf_1d.gps_pos_noise_std_m` | `3.0` | Blok 4 → `ekf_params.json` `R` |
| `ekf_1d.gps_vel_noise_std_mps` | `0.5` | Blok 4 → `ekf_params.json` `R` |
| `gru.target` | `"delta_v"` | Blok 5 |
| `gru.window_sec` / `window_steps` | `2.0` / `100` | Blok 5 → scaler `window_size` |
| `gru.hidden_size` / `num_layers` / `dropout` | `64` / `1` / `0.1` | Blok 5 |
| `gru.integration` | `"trapezoidal"` | Blok 6 |
| `map_matching.mode` / `enabled` | `"lateral_projection"` / `true` | Kaggle'da kullanılmaz (lokal simülatör); `config.json` içinde aynen taşınır |
| `gps_recovery.required_valid_fixes` / `blend_duration_sec` | `3` / `5.0` | Kaggle'da kullanılmaz (lokal); `config.json` içinde aynen taşınır |
| `dataset.source` | `"gsdc_mini_slice"` | Bölüm 2 |
| `dataset.target_drive_count_min` / `max` | `6` / `8` | Bölüm 2 |

### 0.2 Config'te Olmayan, Notebook İçin Önerilen Ek Alanlar

Bu alanlar **şu an `default_config.json` içinde yoktur**. Kod aşamasına geçilirken `default_config.json`'a eklenmeli; eklenene kadar notebook'ta `config["training"]` altında tanımlanır ve `artifacts/config.json`'a **birebir** yazılır. Mevcut alanların adı/değeri değiştirilmez.

```jsonc
"training": {                     // ÖNERİLEN — mevcut config'te yok
  "seed": 42,
  "feature_names": ["accel_x","accel_y","accel_z","gyro_x","gyro_y","gyro_z"],
  "batch_size": 256,
  "max_epochs": 60,
  "early_stopping_patience": 8,
  "learning_rate": 1e-3,
  "loss": "huber",
  "huber_delta": 0.5
},
"ekf_1d_extra": {                 // ÖNERİLEN
  "imu_gap_cov_scale": 10.0,      // imu_gap anında P'ye uygulanacak çarpan
  "p0_diag": [25.0, 4.0, 0.01]    // [s, v, b_a] başlangıç kovaryansı
},
"outage_durations_sec": [30, 60, 120, 300]  // ÖNERİLEN
```

### 0.3 Dikkat: Config ↔ İstek Arasındaki Farklar

- **`imu_gap` eşiği:** Config'te `synchronizer.max_imu_gap_sec = 0.25` (250 ms). Eşik tek yerde tanımlı olmalıdır; rehber **config değerini (0.25 s)** esas alır. Daha sıkı `100 ms` isteniyorsa önce config güncellenmeli, notebook'ta sabit yazılmamalıdır.
- **Repo klonlama:** `README.md` Kaggle için `git clone` + `pip install -e .` tarif eder. Bu rehberdeki akış ise **repo klonlamadan** (PAT gerektirmeden) bağımsız çalışır; ortak mantık notebook içine inline kopyalanır ve skew koruması §1.2 ile sağlanır. `README.md` bu adımda değiştirilmedi.
- **Veri şeması "v3 Ek A":** Bu dosyaya erişim yoktu; Blok 2'deki Parquet kolonları aşağıda "önerilen" olarak listelenmiştir ve Ek A ile **eşleştirilmelidir**.

---

## Bölüm 1 — Genel Akış Şeması (Kaggle → Lokal)

```text
┌──────────────────────────────────────────────────────────────────────────┐
│ 1) GSDC veri seçimi: 2–3 telefon modeli, 6–8 sürüş (dataset.source =      │
│    gsdc_mini_slice)                                                      │
└───────────────┬──────────────────────────────────────────────────────────┘
                v
┌──────────────────────────────────────────────────────────────────────────┐
│ 2) Nedensel 50 Hz SensorSynchronizer (monotonic Δt, tek sabit ofset,      │
│    has_new_gps, imu_gap)  ──►  <drive_id>_synced_50hz.parquet             │
└───────────────┬──────────────────────────────────────────────────────────┘
                v
┌──────────────────────────────────────────────────────────────────────────┐
│ 3) Sürüş/telefon bazlı split  (train 4 | val 1 | test 2)                  │
│    Rastgele pencere bölmesi YASAK                                        │
└───────────────┬──────────────────────────────────────────────────────────┘
                v
┌──────────────────────────────────────────────────────────────────────────┐
│ 4) EKF kalibrasyonu (warm-up dahil) ─► ekf_params.json                    │
│    GRU (Δv) eğitimi (train-only scaler) ─► gru_best_state_dict.pt         │
│    Val replay'den ampirik σ_ML(t) ─► ml_uncertainty.json                  │
└───────────────┬──────────────────────────────────────────────────────────┘
                v
┌──────────────────────────────────────────────────────────────────────────┐
│ 5) GPS-denied replay: 30 / 60 / 120 / 300 s  EKF vs. GRU                  │
│    ─► offline_benchmark_results.json                                     │
└───────────────┬──────────────────────────────────────────────────────────┘
                v
┌──────────────────────────────────────────────────────────────────────────┐
│ 6) Pickle-free export + .ipynb indirme                                    │
│    ─► lokal artifacts/  ve  kaggle/<notebook_adi>.ipynb                   │
└──────────────────────────────────────────────────────────────────────────┘
```

### 1.1 Bağımsız Kaggle Notebook

- Notebook **private repoyu klonlamaz** (PAT/SSH key yok). Senkronizör, EKF, GRU, replay kodu notebook hücrelerine inline yazılır.
- İş bittiğinde çalıştırılmış `.ipynb` Kaggle'dan indirilir ve lokal `kaggle/<notebook_adi>.ipynb` altına kopyalanır; çıktılar `artifacts/` altına kopyalanır.
- `src/tunnel_pos/` ile notebook aynı algoritmayı içermek zorundadır; fark oluşursa kaynak Kaggle'daki çalıştırılmış notebook'tur (artifact'ları üreten kod odur).

### 1.2 Training–Serving Skew Koruması

Lokal simülatör aşağıdaki değerleri **kodda sabitlemez**, yalnızca artifact'lardan okur. Kaggle'da bunlar `config`'ten okunur ve export'ta birebir yazılır:

| Kilitlenen öğe | Kaynak (Kaggle) | Sözleşme dosyası (lokal) |
|---|---|---|
| Pencere boyutu (`100` adım / `2.0` s) | `config.gru.window_steps`, `window_sec` | `scaler.json: window_size`, `config.json` |
| Örnekleme hızı `50 Hz`, `dt = 0.02` | `config.synchronizer.target_hz`, `dt_sec` | `scaler.json: sample_rate_hz`, `config.json` |
| Özellik sırası `accel_x/y/z`, `gyro_x/y/z` | `training.feature_names` | `scaler.json: feature_names` |
| Scaler `mean`/`std` (yalnızca train) | Blok 5 | `scaler.json` |
| EKF `Q`, `R`, `P0`, `warmup_sec`, `imu_gap_cov_scale` | Blok 4 | `ekf_params.json` |
| GRU mimarisi (`hidden_size`, `num_layers`, `dropout`) | `config.gru` | `config.json` |

**Kural:** Lokal yükleyici `feature_names` sırasını, `window_size`'ı ve `sample_rate_hz`'i `config.json` ile karşılaştırır; uyuşmazlıkta hata verir (sessiz düzeltme yok).

---

## Bölüm 2 — Kaggle Ortam Ayarları ve Veri Seti Seçimi

### 2.1 Notebook Kurulumu

| Ayar | Değer |
|---|---|
| Accelerator | GPU **T4** (varsa) veya **P100**; yalnızca GRU eğitimi için gerekli, EKF/replay CPU |
| Internet | Gerekmiyorsa kapalı (veri Kaggle Dataset olarak eklenir) |
| Paketler | `numpy`, `pandas`, `torch`, `pyarrow` (Kaggle imajında hazır; ek `pip install` gerekmez) |
| Seed | `training.seed = 42` → `random`, `numpy`, `torch`, `torch.cuda` hepsi seed'lenir; `torch.backends.cudnn.deterministic = True` |

**Doğrulama:** İlk hücre `torch.__version__`, `torch.cuda.is_available()`, seed ve paket sürümlerini yazdırır; bu çıktı notebook'ta kalır.

### 2.2 Birincil Veri Seti

**Google Smartphone Decimeter Challenge (GSDC)** — 2022 veya 2023–2024. Sürüş başına kullanılacak dosyalar:

| Dosya | Kritik kolonlar | Kullanım |
|---|---|---|
| `device_imu.csv` | `MessageType` (`UncalAccel`, `UncalGyro`), `utcTimeMillis`, `elapsedRealtimeNanos`, `MeasurementX/Y/Z` | 6 eksen IMU. **Not:** GSDC'de IMU "long" biçimdedir; `MessageType`'a göre ayrıştırılır. `UncalMag` **okunmaz** (manyetometre aktif kestirimde kullanılmaz). |
| `device_gnss.csv` | `Cn0DbHz`, uydu bilgisi (`Svid`, `ConstellationType`), `utcTimeMillis` | Kalite özeti (ort. `Cn0DbHz`, görünür uydu sayısı); açık-yol GPS güvenilirliği filtresi |
| `ground_truth.csv` | `LatitudeDegrees`, `LongitudeDegrees`, `SpeedMps`, zaman kolonu | Referans konum; GRU hedefi `Δv`'nin `SpeedMps`'i |

> **GPS fix kaynağı:** `device_gnss.csv` ham ölçümdür, konum içermez. EKF'in `has_new_gps` güncellemeleri için konum/hız fix'i gerekir; GSDC'deki telefon fix dosyası (`device_fix.csv`, `Provider == "GPS"`) kullanılır. Bu dosya bu görev metnindeki listede yoktur; veri setinde yoksa Blok 1'de karar notu düşülür (ör. `ground_truth` 1 Hz'e gürültü eklenerek sentetik fix — bu durumda raporda açıkça belirtilir).

### 2.3 Kontrollü Mini Kesit Seçim Kriterleri

`dataset.target_drive_count_min = 6`, `target_drive_count_max = 8` sürüş; **2–3 farklı telefon modeli**. Her sürüş şu kriterleri sağlar:

- [ ] Değişken hız, hızlanma/yavaşlama ve en az bir dur-kalk bölümü içerir.
- [ ] `UncalAccel` ve `UncalGyro` kayıtları kesintisiz (ardışık aralık > `max_imu_gap_sec` oranı < %1).
- [ ] Süre ≥ `warmup.duration_sec` + 300 s (+ pencere payı) → ≥ ~7 dk; 300 s outage koşulabilmeli.
- [ ] GPS ground truth boşluksuz, açık yol (kentsel kanyon ağırlıklı olmayan) segment içerir.

### 2.4 Data Leakage Yasağı ve Split Planı

**Rastgele pencere bölmesi kesinlikle yasaktır.** Bölme birimi sürüştür (mümkünse telefon bazlı). Pencereler split atandıktan **sonra** üretilir.

Örnek plan (7 sürüş, 3 telefon; `<drive_id>` GSDC `tarih-bölge-no/telefon` biçimli):

| Split | Sürüş | Telefon | Amaç |
|---|---|---|---|
| train | D1 | P1 | EKF kalibrasyonu + GRU eğitimi + scaler |
| train | D2 | P1 | " |
| train | D3 | P2 | " |
| train | D4 | P2 | " |
| validation | D5 | P2 | Early stopping, σ_ML(t) kalibrasyonu, Blok 6 replay |
| **test** | D6 | **P3 (eğitimde hiç görülmeyen telefon)** | Dokunulmamış nihai kıyas |
| **test** | D7 | P1 (eğitimde görülmeyen sürüş) | Dokunulmamış nihai kıyas |

Kurallar: Test sürüşleri hiçbir kalibrasyon/scaler/early stopping kararında kullanılmaz; test metrikleri **yalnızca bir kez**, tüm hiperparametreler dondurulduktan sonra hesaplanır. Split tablosu notebook'ta `split_manifest` olarak yazdırılır ve `offline_benchmark_results.json` içine kaydedilir.

### 2.5 Kısa Takvim Yedeği (PVS)

> **Yedek plan — 2–3 günlük dar takvimde PVS veri setine geçilirse 3 zorunlu kural:**
> 1. **1 Hz forward-fill GPS'i ayrık event'e böl:** Tekrarlanan satırlar yalnızca değer değiştiğinde `has_new_gps = True` olur; forward-fill konum 50 Hz'e kopya ölçüm sayılmaz.
> 2. **Rota bazlı split:** Aynı rotanın farklı bölümleri train ve test'e dağılmaz; bölme rota (veya sürüş) bazında yapılır.
> 3. **Sentetik eğim/outlier enjeksiyonu:** Gerçek zorluk eksikliğini kapatmak için sabit seed ile eğim (pitch bias) ve GPS outlier enjekte edilir; raporda "sentetik" olarak ayrıca etiketlenir.

---

## Bölüm 3 — Notebook Hücre Planı (Blok 1 → Blok 8)

Her blok: **Girdi → İşlem → Doğrulama → Çıktı**.

### Blok 1 — Konfigürasyon & Veri Keşfi

- **Girdi:** `default_config.json` içeriği (notebook'a JSON string olarak gömülür), Kaggle input'taki GSDC sürüş klasörleri.
- **İşlem:**
  1. `CONFIG` sözlüğü, `default_config.json` ile **aynı anahtar adlarıyla** tanımlanır; `training`, `ekf_1d_extra`, `outage_durations_sec` (§0.2) eklenir.
  2. Seçilen 6–8 sürüş taranır: telefon modeli, süre, `device_imu` satır sayısı (`UncalAccel`/`UncalGyro`), ham IMU örnekleme hızı (`1/median(diff(elapsedRealtimeNanos))`), eksik değer sayısı, GPS fix sayısı, ort. `Cn0DbHz`.
  3. §2.4'teki `split_manifest` tanımlanır.
- **Doğrulama:** Sürüş sayısı `6 ≤ n ≤ 8`; en az 2 telefon modeli; her sürüşte `accel` ve `gyro` kayıtları var; manifestte sürüş kimlikleri kesişmiyor (`set(train) ∩ set(val) ∩ set(test) = ∅` ikili olarak).
- **Çıktı:** `drive_inventory` tablosu (drive_id, phone, süre_s, imu_hz_raw, gps_fix_count, mean_cn0, NaN_oranı) + `split_manifest`.

### Blok 2 — Basitleştirilmiş Nedensel `SensorSynchronizer`

- **Girdi:** Sürüş başına `device_imu.csv` (+ GPS fix kaynağı §2.2).
- **İşlem (tümü nedensel — gelecek örnek kullanılmaz):**
  1. **Monotonik `Δt`:** Zaman ekseni `elapsedRealtimeNanos` (saniyeye çevrilir, `t0` çıkarılır). `utcTimeMillis` saat ekseni olarak **kullanılmaz** (atlama/senkron riski).
  2. **Tek sabit saat ofseti** (`synchronizer.single_initial_offset = true`): Akışın başındaki **ilk geçerli** IMU↔GPS eşleşmesinden `offset = utcTimeMillis_gps·1e6 − elapsedRealtimeNanos_imu_eşleşen` bir kez hesaplanır ve sürüş boyunca **sabit** tutulur; sonradan güncellenmez.
  3. **50 Hz nedensel lineer interpolasyon:** `synchronizer.target_hz = 50` (`Ts = dt_sec = 0.02 s`) ızgarasında her `t_k` için yalnızca `t ≤ t_k` olan, tampon (buffer) içindeki **son iki ham örnek** `(t_{i-1}, t_i)` kullanılır; değer bu iki geçmiş noktadan geçen doğruyla hesaplanır. `t_k − t_i` bir ham IMU periyodunu aşarsa değer son örnekten taşınır (hold). `t_k`'dan sonraki hiçbir örnek okunmaz. **`pandas.merge_asof` ve iki yönlü (geleceğe bakan) interpolasyon yasak.** Kanallar: `accel_x/y/z`, `gyro_x/y/z`.
  4. **Ayrık GPS:** 1 Hz GPS 50 Hz'e **kopyalanmaz**. GPS alanları (`gps_lat`, `gps_lon`, `gps_speed`) yalnızca yeni fix'in düştüğü ızgara adımında dolu, diğer adımlarda `NaN`; aynı adımda `has_new_gps = True`.
  5. **Stale-data koruması:** Ardışık ham IMU aralığı `> synchronizer.max_imu_gap_sec` (config: `0.25` s) ise o aralığı kapsayan ızgara adımlarında `imu_gap = True`; interpolasyonla "uydurma" veri üretilmez, değerler son geçerli örnekten taşınır ve flag ile işaretlenir.
- **Önerilen Parquet kolonları** (v3 Ek A ile eşleştirilecek): `t_sec`, `accel_x`, `accel_y`, `accel_z`, `gyro_x`, `gyro_y`, `gyro_z`, `has_new_gps`, `imu_gap`, `gps_lat`, `gps_lon`, `gps_speed`, `gt_lat`, `gt_lon`, `gt_speed_mps`, `drive_id`.
- **Doğrulama:**
  - `diff(t_sec)` tüm satırlarda `0.02 ± 1e-9`.
  - `t_sec` monoton artan.
  - Nedensellik testi: bir satırın çıktısı, o satırdan sonraki ham veriler değiştirilince değişmemeli (birim test: ham akışın kuyruğunu kes/boz, öncesi aynı kalsın).
  - Ofset sürüş başına tek skaler olarak kaydedilmiş.
- **Çıktı:** `<drive_id>_synced_50hz.parquet` (her sürüş için) + **kalite özeti tablosu**: `drive_id`, `toplam_süre_s`, `imu_gap_oranı`, `ort_GPS_Hz` (≈1), `has_new_gps_oranı` (≈0.02), `clock_offset_ms`.

### Blok 3 — Statik Eksen/Yerçekimi Hizalaması (Sabit Tutucu Varsayımı)

- **Varsayım:** Telefon sürüş boyunca araca göre sabit tutuluyor (dinamik 3B AHRS MVP dışı).
- **Girdi:** Sürüşün ilk `warmup.duration_sec` (45 s) penceresi; bu pencerede düşük-hız/stabil segment.
- **İşlem:**
  1. Warm-up penceresindeki ortalama accel vektöründen statik yerçekimi yönü `ĝ` kestirilir (`g` vektörü sabit; sürüş boyunca güncellenmez).
  2. İleri (yol) ekseni: yatay düzlemde, warm-up GPS hız yönü / ivme yönüyle en iyi hizalanan eksen; `a_long = R · (accel − g)` projeksiyonu sabit `R` ile hesaplanır.
  3. Gyro için dönüş ekseni `ĝ` etrafındaki bileşene (`yaw rate`) projekte edilir.
  4. `R`, `ĝ` sürüş başına sabit olarak kaydedilir.
- **Doğrulama:** Warm-up sonrası `a_long`'un ortalaması ≈ 0 (|ortalama| < 0.1 m/s²); `a_long` ile GPS hız türevi arasında korelasyon raporlanır (hedef pozitif ve anlamlı).
- **Çıktı:** Sürüş başına `R`, `ĝ`, `a_long` serisi; Blok 4 (EKF girişi) için. **Not:** GRU girişi ham 6 kanaldır (§Blok 5); hizalama yalnızca EKF içindir.

### Blok 4 — Yalın 1D EKF (`[s, v, b_a]`) Kalibrasyonu ve Warm-Up Testi

- **Girdi:** Train split 50 Hz Parquet'leri, Blok 3 `a_long`.
- **İşlem:**
  1. **Model:** `ekf_1d.state = ["s","v","b_a"]`; tahmin `a_long − b_a` ile, güncelleme `has_new_gps = True` adımlarında konum (`gps_pos_noise_std_m`) ve hız (`gps_vel_noise_std_mps`) ölçümüyle.
  2. **Kalibrasyon:** Başlangıç değerleri config'ten: `process_noise_accel = 0.5`, `process_noise_bias = 0.01`, `gps_pos_noise_std_m = 3.0`, `gps_vel_noise_std_mps = 0.5`. Train sürüşlerinde açık-yol GPS güncellemeleriyle küçük bir grid/arama ile `Q`, `R`, bias süreç gürültüsü ayarlanır (hedef: innovasyonların normalleştirilmiş kare ortalaması (NIS) ≈ ölçüm boyutu). Kalibrasyonda validation/test kullanılmaz.
  3. **`imu_gap` davranışı:** `imu_gap = True` adımlarında `P` kovaryansı `ekf_1d_extra.imu_gap_cov_scale` ile çarpılır.
  4. **Warm-Up vs. Cold-Start:** Aynı sürüşlerde (a) `warmup.duration_sec = 45 s` pre-tunnel GPS-destekli warm-up ile, (b) warm-up'sız cold-start (`b_a = 0`, büyük `P0`) ile outage başlatılır; ayrıca `warmup.min_duration_sec = 30` ve `max_duration_sec = 60` s ile duyarlılık gösterilir. Karşılaştırma: `b_a` yakınsaması ve outage sonrası konum hatası.
  5. **ZUPT yok:** Dur-kalk sürüşlerde ZUPT olmadan oluşan bias kayması **gözlemlenir ve raporlanır** (düzeltilmez).
- **Doğrulama:** NIS ortalaması makul (≈ 1–3 aralığı); `P` pozitif tanımlı kalıyor; warm-up açık durumda `b_a` outage başlangıcında cold-start'a göre daha sabit.
- **Çıktı:** `ekf_params.json` (§Bölüm 4), warm-up vs. cold-start karşılaştırma tablosu, dur-kalk bias kayması notu.

### Blok 5 — Feature Hazırlama & Tek Odaklı GRU (`Δv`) Eğitimi

- **Girdi:** 50 Hz Parquet'ler + `split_manifest`.
- **İşlem:**
  1. **Scaler (sızıntısız):** `mean`/`std` **yalnızca train** sürüşlerinin 6 kanalı üzerinden hesaplanır → `scaler.json`. Val/test aynı değerlerle dönüştürülür.
  2. **Pencereleme:** `gru.window_steps = 100` adım (`2.0 s`; MVP aralığı 1–2 s / 50–100 adım) kayan pencere, 6 kanal sırası `accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z`. İçinde herhangi bir `imu_gap = True` adımı bulunan pencere **dışlanır**.
  3. **Hedef (`gru.target = "delta_v"`):** `Δv = v_gt(t_end) − v_gt(t_start)`; `v_gt = ground_truth SpeedMps`'in 50 Hz ızgaraya nedensel taşınmış hali. Mutlak hız yerine `Δv` kullanılır (mutlak hız IMU'dan gözlenemez; `Δv` hız-bağımsız/Galilei değişmez bir büyüklüktür).
  4. **Model:** GRU, `hidden_size = 64`, `num_layers = 1`, `dropout = 0.1` (tek katmanda PyTorch'un dahili GRU dropout'u etkisizdir → dropout GRU çıkışından sonra, linear head'den önce uygulanır). Çıkış: skaler `Δv`.
  5. **Eğitim:** Loss Huber (`training.loss`, `huber_delta`) veya MSE; Adam; early stopping validation loss üzerinden (`early_stopping_patience`); en iyi epoch ağırlıkları saklanır.
  6. *(Opsiyonel ablasyon)* Vakit kalırsa aynı split/seed ile tek bir `GRU (direct_speed)` koşulur; sabit hız genelleme farkı (ör. farklı hız bantlarında RMSE) tek tabloda gösterilir. Ana akışın parçası değildir ve ek artifact üretmez.
- **Doğrulama:**
  - Scaler istatistiklerinin yalnızca train'den hesaplandığını gösteren assert (kullanılan `drive_id` listesi yazdırılır).
  - Dışlanan pencere oranı raporlanır.
  - Val loss düşüyor ve train/val farkı aşırı değil; sıfır-tahmin (`Δv = 0`) baseline'ından val MAE belirgin düşük.
- **Çıktı:** `gru_best_state_dict.pt` (yalnızca `state_dict`), `scaler.json`, eğitim/val loss eğrisi.

### Blok 6 — Offline GPS-Denied Replay ve Ampirik Belirsizlik `σ_ML(t)`

- **Girdi:** Val + test sürüşleri, `ekf_params`, eğitilmiş GRU, `scaler`.
- **İşlem:**
  1. **Outage senaryoları:** Her val/test sürüşünde warm-up (`45 s`) sonrası GPS ölçümü (`has_new_gps` güncellemeleri) `30 s`, `60 s`, `120 s`, `300 s` boyunca kapatılır (birden fazla başlangıç noktası; sabit seed ile; hareket halindeki segmentler tercih edilir).
  2. **EKF replay:** Outage boyunca yalnızca IMU ile propagate (güncelleme yok).
  3. **GRU replay:** Her pencerede `Δv` tahmini → `v_k = v_{k−1} + Δv̂` → **trapezoidal** konum entegrasyonu (`gru.integration = "trapezoidal"`): `s_k = s_{k−1} + 0.5·(v_{k−1} + v_k)·dt`. Başlangıç `s, v` outage anındaki GPS-destekli EKF durumundan alınır. Pencere kaydırma adımı ile `Δv`'nin tekrar sayılmaması için örtüşme kuralı (ör. stride = pencere uzunluğu veya `Δv`/stride ölçeklemesi) notebook'ta açıkça belgelenir.
  4. **Metrikler** (outage süresi ve yöntem bazında, test ve val ayrı): **Velocity RMSE**, **Position RMSE**, **Max Position Error**, outage süresine göre drift eğrisi (`hata(t)`), **CPU inference latency** (`ms/adım`, GPU kapalı, `torch.set_num_threads(1)`, ısınma sonrası medyan).
  5. **`σ_ML(t)` kalibrasyonu:** Yalnızca **validation** replay artıklarından, outage'a geçen süre `t` için sabit genişlikli (ör. 5 s) bin'lerde konum ve hız hatasının RMS'i alınır; `σ(t) = a + b·t + c·t²` (negatif olmayan, `t ≥ 0` için monoton) en küçük kareler ile uydurulur. Katsayılar JSON'a yazılır. (Quantile/ensemble tabanlı yaklaşım MVP dışı.)
- **Doğrulama:** Test replay'inde 300 s sonunda hataların fiziksel olarak makul olduğu (§Bölüm 5 kriterleri); `σ_ML(t)` kapsama kontrolü: test hatalarının kabaca ≥ %60–70'i `σ_ML(t)` içinde (bilgi amaçlı, tek seferlik rapor; test'e göre yeniden uydurma yapılmaz).
- **Çıktı:** `ml_uncertainty.json`, `offline_benchmark_results.json`.

### Blok 7 — Görsel Doğrulama Grafikleri (Sanity Checks)

En az şu 4 grafik zorunludur (notebook çıktısında kalır, PNG olarak da kaydedilebilir):

1. **Senkronize IMU + ayrık GPS zaman çizelgesi:** `accel`/`gyro` 50 Hz çizgi + `has_new_gps = True` adımları dikey işaret; `imu_gap` bölgeleri gölge.
2. **Warm-up vs. Cold-start EKF bias yakınsaması:** `b_a(t)` iki koşul için üst üste; warm-up süresi dikey çizgi.
3. **Gerçek hız vs. EKF vs. GRU zaman serisi:** Test sürüşünde bir outage penceresi için `SpeedMps`, EKF `v`, GRU `v`.
4. **Outage süresine (30–300 s) göre konum drift kutu/çizgi grafiği:** x ekseni outage süresi, y ekseni konum hatası, EKF ve GRU ayrı renk.

**Doğrulama:** Grafik 1'de GPS noktaları ~1 s aralıklı seyrek; Grafik 4'te drift outage ile artıyor (monoton eğilim).

### Blok 8 — Pickle-Free Export Paketi

- **`pickle` ve `joblib` KESİNLİKLE YASAK** (`.pkl`, `.joblib`, `.npy` allow_pickle yok; scaler/EKF/config/metrikler yalnızca JSON; tablo verisi Parquet).
- **İşlem:**
  1. `torch.save(model.state_dict(), "gru_best_state_dict.pt")` — **yalnızca `state_dict`** (tüm `nn.Module` nesnesi veya optimizer kaydedilmez). Not: `torch.save` formatı dahili olarak serileştirme kullanır; bu nedenle lokalde yükleme **her zaman** `torch.load(path, map_location="cpu", weights_only=True)` ile yapılır.
  2. `scaler.json`, `ekf_params.json`, `ml_uncertainty.json`, `offline_benchmark_results.json`, `config.json` (**eğitimde kullanılan `CONFIG`'in birebir dökümü**) yazılır.
  3. Test split'inden **1–2 gerçek telefon sürüşü** (önerilen: D6 ve D7) hafifletilerek `sample_test_drives/<drive_id>/` altına yazılır: `raw_imu.parquet` (yalnızca `UncalAccel/UncalGyro` + zaman kolonları), `raw_gps.parquet`, `synced_50hz.parquet`; Parquet için `compression="zstd"`, float32; hedef toplam boyut ≲ 50 MB.
  4. Her JSON'a `schema_version`, `created_utc`, `seed`, `source_notebook` alanları eklenir.
  5. Çıktılar `/kaggle/working/artifacts/` altına yazılır; `.ipynb` Kaggle'da *Save Version → Run All* sonrası indirilir.
- **Doğrulama:** Tüm JSON'lar `json.load` ile açılır; `grep -ri "pickle\|joblib"` notebook kaynağında yalnızca bu yasak notları çıkarır (import yok); round-trip testi Bölüm 5 madde 5.
- **Çıktı:** Bölüm 4'teki tüm dosyalar.

---

## Bölüm 4 — Lokale İndirilecek Zorunlu Artifact Listesi

| ☐ | Dosya | Hedef klasör | Format | İçerik / şema |
|---|---|---|---|---|
| ☐ | `gru_best_state_dict.pt` | `artifacts/` | PyTorch `state_dict` (yalnızca ağırlıklar) | `gru.*` ve `head.*` tensörleri; mimari `config.gru` (`hidden_size=64`, `num_layers=1`, `dropout=0.1`) ile uyumlu |
| ☐ | `scaler.json` | `artifacts/` | JSON | `feature_names` (`["accel_x","accel_y","accel_z","gyro_x","gyro_y","gyro_z"]`), `mean` (6), `std` (6), `window_size` (`100`), `sample_rate_hz` (`50`) |
| ☐ | `ekf_params.json` | `artifacts/` | JSON | `Q`, `R`, `P0`, `warmup_sec` (`45`), `imu_gap_cov_scale`; `Q`/`R` değerleri `process_noise_accel`, `process_noise_bias`, `gps_pos_noise_std_m`, `gps_vel_noise_std_mps` kalibre sonuçlarıyla eşlenir |
| ☐ | `ml_uncertainty.json` | `artifacts/` | JSON | `σ_ML(t)` ampirik eğri: `form` (`"a + b*t + c*t^2"`), `pos` {`a`,`b`,`c`}, `vel` {`a`,`b`,`c`}, `bin_width_sec`, `t_max_sec`, `fit_split: "validation"` |
| ☐ | `config.json` | `artifacts/` | JSON | Eğitimde kullanılan `CONFIG`'in birebir kopyası (`default_config.json` alanları + §0.2 ek alanları) |
| ☐ | `offline_benchmark_results.json` | `artifacts/` | JSON | `split_manifest`; outage `30/60/120/300` s için EKF ve GRU: `velocity_rmse`, `position_rmse`, `max_position_error`, `cpu_latency_ms_per_step`, (opsiyonel) `direct_speed` ablasyonu |
| ☐ | `sample_test_drives/` | `artifacts/sample_test_drives/<drive_id>/` | Parquet | Test split'inden 1–2 gerçek sürüş: `raw_imu.parquet`, `raw_gps.parquet`, `synced_50hz.parquet` (Blok 2 kolonları) |
| ☐ | `<notebook_adi>.ipynb` | `kaggle/` | Jupyter Notebook | Kaggle'da çalıştırılmış, çıktıları (grafikler, tablolar) içeren kopya |

**Yerel kopyalama sonrası kontrol (PowerShell):**

```powershell
Get-ChildItem artifacts -Recurse | Select-Object FullName, Length
Get-ChildItem kaggle\*.ipynb
```

---

## Bölüm 5 — Lokale Geçmeden Önce Go / No-Go Doğrulama Listesi

Kaggle oturumunu kapatmadan önce hepsi işaretlenmelidir:

- [ ] **1. Leakage yok:** `train ∩ val ∩ test` sürüş kümeleri ikili kesişmiyor; scaler yalnızca train `drive_id`'lerinden hesaplanmış (notebook çıktısında listelenmiş); test hiçbir kararda kullanılmamış.
- [ ] **2. `has_new_gps` oranı ≈ %2:** Her sürüşte `has_new_gps.mean()` `0.015–0.025` arasında (1 Hz / 50 Hz = 0.02); ortalama GPS frekansı ≈ 1 Hz.
- [ ] **3. Zaman ızgarası:** Tüm 50 Hz Parquet'lerde `diff(t_sec) = 0.02 s`; `imu_gap` oranı sürüş başına < %1 (üstündeyse sürüş gözden geçirilir/çıkarılır).
- [ ] **4. Pickle-free:** `.pkl`/`.joblib` dosyası yok; notebook'ta `import pickle`/`joblib` yok; `.pt` yalnızca `state_dict` anahtarları içeriyor.
- [ ] **5. Round-trip forward-pass:** Yeni bir oturumda, yalnızca `gru_best_state_dict.pt` (`weights_only=True`) + `scaler.json` + `config.json` ile model sıfırdan kurulup test sürüşünden bir pencere beslenir; çıktı Kaggle'daki kayıtlı tahminle `|fark| < 1e-5` (CPU, `float32`).
- [ ] **6. Drift makul:** 300 s outage'da test sürüşlerinde EKF ve GRU konum hataları fiziksel aralıkta (sonlu, `NaN/inf` yok; hata outage ile artıyor); sonuçlar `offline_benchmark_results.json`'da var. Beklenmeyen devasa değerlerde (ör. > birkaç km) hata nedeni notla açıklanmadan lokale geçilmez.
- [ ] **7. Warm-up etkisi görülebilir:** Warm-up açık vs. cold-start EKF karşılaştırması tabloda mevcut; dur-kalk bias kayması notu yazılmış.
- [ ] **8. Dosya bütünlüğü:** Bölüm 4'teki 8 öğenin tamamı indirildi; `sample_test_drives/` içindeki Parquet'ler `pd.read_parquet` ile açılıyor, beklenen kolonlara sahip; JSON'lar `json.load` ile okunuyor; `config.json` ile `feature_names`/`window_size`/`sample_rate_hz` tutarlı.

**Karar:** 8/8 → **GO** (lokale geç). Herhangi biri ✗ → **NO-GO**, Kaggle oturumunda düzelt.

---

## Bölüm 6 — Kapsam Dışı / Future Improvements

v3 MVP gereği Kaggle aşamasında **bilinçli olarak yapılmayanlar** (ayrıntılar `docs/` altındaki "Future Possible Improvements" belgesinde tutulur):

- **ZUPT:** Uygulanmaz; dur-kalk sürüşlerdeki bias kayması gözlem olarak raporlanır, düzeltilmez.
- **Dinamik 3B AHRS / quaternion:** Yok; sabit tutucu + statik hizalama (Blok 3) kullanılır. Aktif manyetometre füzyonu ve `UncalMag` kullanımı da yok.
- **LSTM / hibrit ML, deep ensemble / quantile belirsizlik:** Yalnızca tek GRU (`Δv`) ve ampirik `σ_ML(t)`; eğrilik tabanlı boylamsal map matching ve dinamik kayan medyan saat filtresi de MVP dışıdır.
- **Geniş çoklu cihaz/araç veri havuzu:** 2–3 telefon, 6–8 sürüş; sonuçlar bu nedenle genelleme iddiası taşımaz.

**Final write-up'ta raporlama:** Bu maddeler "Limitations" altında listelenir; her biri için beklenen etki yönü (ör. ZUPT → dur-kalkta bias düşer) ve `docs/` altındaki Future Improvements referansı verilir. Sonuçlar "2–3 telefon, 6–8 sürüşlük mini kesitte, GPS-denied replay ile" çerçevesinde sunulur; küçük örneklem ve test sürüşü sayısı (1–2) nedeniyle istatistiksel güven iddia edilmez.
