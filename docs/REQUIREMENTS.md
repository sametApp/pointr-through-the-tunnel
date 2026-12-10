# Gereksinimler — Through the Tunnel Case Study

Kaynak: [`Sr. R&D Engineer, Positioning - Case Study.pdf`](<Sr. R&D Engineer, Positioning - Case Study.pdf>).

---

## 1. Case Study Problem ve Kapsamı

| Konu | PDF Beklentisi | Bu Projedeki Karşılığı |
|---|---|---|
| **Problem** | Uzun tünelde GPS birkaç dakika kesilir; uygulama konumu göstermeye devam etmeli, **tünel içinde çıkışı doğru anda anons etmeli** ve çıkışta temiz toparlanmalı. | GSDC 2022 verisinde 30–300 s sentetik GPS kesintileri açılır; 1D KF ve 6-state 2D EKF ile konum/belirsizlik tahmini yapılır, çıkışa `200 m` kala anons kontrolü ölçülür. |
| **Yaklaşımlar** | GPS yokken konum kestirimi için bir veya birkaç yöntem önerme. | **1D Lineer KF** (`[s, v, b_a]`, gyro yok, rota-bağımlı baseline) ve **6-State 2D EKF** (`[E, N, v, ψ, b_a, b_g]`, gyro+ivme, serbest 2B — seçilen ana model). |
| **Simülatör** | Yol + tünel + içinden geçen araçlar + **yol boyunca telefonun kaydettiği sensör verileri** + gerçek konum ile tahmin yan yana. | İnternetsiz blueprint haritalı HTML/Canvas simülatör: 5 sürüşten **49 senaryo**, tarayıcıda canlı JavaScript 1D KF / 2D EKF çalıştırma + canlı `Q`/`R` ayarı, sabit siyah GT noktası, büyüyen `3σ` haleli tahmin noktaları, **50 Hz telefon sensör grafiği** (`a_long`, `w_yaw`, GPS). |
| **Değerlendirme** | Nasıl çalıştığını, **nerede bozulduğunu ve nedenini** gösterme. | Flat/straight başarılı senaryolar ile `graded` (eğimde yerçekimi sızması → hata ~2×) ve `300 s` (karesel bias drift'i) kırılma senaryoları doğrudan seçilip kıyaslanır. |
| **Tünel Kısıtı** | Tek şerit, **500 m – 5 km** uzunluk. | Tüm **49** validation+test senaryosu dışa aktarılır: **44/49** senaryo doğrudan `537 m – 3,662 m` aralığındadır; kalan 5 sınır senaryosu açıkça etiketlidir (`short_<500m`: 297 m; `stress_>5km`: 8.3–8.9 km). |

---

## 2. Teknik Gereksinimler

### A. Python Engine (`src/tunnel_pos/`)
1. **Veri & 50 Hz Senkronizasyon:** `UncalAccel` ve `UncalGyro` 50 Hz (`dt = 0.02 s`) nedensel ZOH ile hizalanır (`utcTimeMillis`, `max_imu_gap_sec = 0.25`); `UncalMag` okunmaz. `ground_truth.csv` 1 Hz olarak kalır (upsampling ve yapay GPS gürültüsü yok).
2. **Kalibrasyon:** 1D (`cal_sec = 45 s`) ve 2D (`cal_max_sec = 120 s` Procrustes + yaw-bias) eksen hizalamaları Kaggle notebook'larıyla birebir aynı çalışır.
3. **İki Filtre & Ortak Koridorlar:** `LeanKF1D` ve `EKF2D6State`, EKF notebook'unun koridor kurallarıyla (`min_speed ≥ 2 m/s`, `|dyaw/dt| ≤ 6°/s`, U-turn hariç, `min_warmup_sec = 90 s`) seçilen aynı **49 senaryoda** (`10 validation + 39 test`) koşturulur. *(Not: 49 senaryonun tamamında `t0 ≥ 121.0 s > 120.0 s` olduğundan kalibrasyonla çakışma yoktur.)*
4. **Kaggle Parity:** Sync, kalibrasyon, open-sky check (`train`), koridor listesi ve 49 EKF replay metriği Kaggle çıktı CSV'leriyle tolerans içinde birebir eşleşir.
5. **1D Rota Projeksiyonu (Lift):** 1D KF'in `s` tahmini GT rotasından kurulan polyline üzerinden `(E, N)` koordinatına taşınır; böylece iki filtre aynı haritada kıyaslanır.
6. **Tünel İçi Çıkış Anonsu (`callout`):** Çıkıştan `200 m` önce (`< 800 m` tünellerde `%75` noktasında) bir anons noktası tanımlanır; her filtrenin bu noktayı geçiş zamanı ile GT varış zamanı arasındaki **zamanlama hatası (s)** hesaplanır.
7. **Çift Modlu 50 Hz Export (v2.0 Canlı Sürüş Girdileri + v1.0 Python Altın Referans Arşivi) & Dış Etiketler:**
   - Varsayılan `python -m tunnel_pos export` komutu `simulator/data/` içine **v2.0** canlı sürüş-girdi veri setini yazar (`index.js` içinde varsayılan `kf_1d`/`ekf_2d` parametreleri + 49 senaryo `o_start`/`o_end`/özet bilgileri; 5 adet `drives/<route_id>.js` dosyasında 50 Hz tam hassasiyetli kalibreli IMU girdileri `a_long_1d`, `a_long_2d`, `w_yaw_2d`, `imu_gap_indices` ve 1 Hz `gt_1hz` fix'leri).
   - Python ile hesaplanan 49 adet 50 Hz yuvarlamasız **v1.0** altın referans çıktısı (`index.js` + `scenarios/*.js`) ve başlangıç `Q`/`R`/`P0` değerlerini belgeleyen `QR_PARAMETERS.txt`, talep üzerine `python -m tunnel_pos export --offline-bundles --out artifacts/offline_saved_by_python` ile `artifacts/offline_saved_by_python/` altında arşivlenir (`validate` her iki şemayı da doğrular).
   - Etiketler kodda sınıflandırılmaz; `configs/scenario_tags.json`'dan okunur.
8. **Canlı Mülakat Desteği:** Standart `Q`/`R` parametre değişimleri ek bir terminal veya CLI çalıştırması olmadan doğrudan tarayıcı arayüzünden canlı yapılır; yeni keyfi `t0`/süre kesitleri için CLI ile `python -m tunnel_pos export --drive ... --t0 ... --duration ... [--set ...]` komutu saniyeler içinde v2.0 `index.js` + `drives/<route_id>.js` çıktısını günceller.

### B. Görsel Simülatör (`simulator/`)
9. **Offline, Sıfır Kurulum & Tarayıcı İçi Canlı Filtre Motoru:** Saf HTML + CSS + **6 Vanilla JS ES modülü** (`loader.js`, `filters.js`, `playback.js`, `map.js`, `charts.js`, `main.js`) + Canvas2D; build adımı ve dış ağ isteği yok. `simulator/index.html` doğrudan `file://` üzerinden çift tıkla açılır. `loader.js`, `<script>` enjeksiyonuyla `drives/<route_id>.js` dosyasını yükler; `filters.js` 64-bit `Float64Array` aritmetiği ile `LeanKF1D` ve `EKF2D6State` filtrelerini `(route_id, params)` bazlı open-sky önbelleklemesiyle tarayıcıda canlı çalıştırır.
10. **Blueprint Harita & Sabit Viewport:** Açık kâğıt-mavi blueprint teması; **Route** ve **Tunnel** dropdown'ları; tüm senaryo tek ekranda sığar, oynatma sırasında kamera kaymaz.
11. **Görsel Katmanlar:** Yol bandı, sarı fade'li `NO GPS ZONE` tüneli, giriş/çıkış portalları, `EXIT CALLOUT` işaretçisi, **sabit boyutlu siyah GT noktası** (her zaman en üstte), `1D KF` (◆) ve `EKF` (■) noktaları ile belirsizliğe göre gerçek ölçekte büyüyen `3σ` haleleri, `1D KF | EKF | Both` mod seçimi.
12. **Oynatma, Telemetri & Canlı Q/R Ayarı:** Play/Pause, Reset, hız (`×0.5, ×1, ×2, ×5, ×10`), timeline slider (scrubbing); İngilizce arayüz; durum rozeti (`GPS LOCKED / DENIED / RECOVERED`), `Live JS · X.X ms` hesaplama süresi rozeti, canlı hata & `3σ` değerleri, **Hata / 3σ grafiği**, **Telefon Sensör Telemetri grafiği** (`a_long`, `w_yaw`, GPS durumu), senaryo etiket chip'leri ve final metrik tablosu. Yan panelde iki ayrı parametre kartı — **`1D KF Parameters (Q & R)`** (`q_accel`, `q_bias`, `r_pos_std_m`, `r_vel_std_mps`) ve **`2D EKF Parameters (Q & R)`** (`q_accel`, `q_gyro`, `q_ba`, `q_bg`, `r_pos_std_m`, `r_vel_std_mps`, `r_yaw_std_deg`) — `index.defaults.kf_1d` ve `index.defaults.ekf_2d` ile başlatılır; düzenlendiğinde veya Play'e basıldığında filtreleri canlı yeniden çalıştırır ve her kartın üstündeki **`Reset Values`** düğmesiyle (`resetKf1dParamsBtn`, `resetEkf2dParamsBtn`) Python referans varsayılanlarına geri döner.
13. **JS↔Python Parity Testi & Dürüstlük Sınırları:** `simulator/tests/filters.parity.test.mjs` tüm **49 senaryoda** canlı JS (`simulateScenario`) çıktılarının `artifacts/offline_saved_by_python/scenarios/*.js` referanslarıyla sayısal eşitliğini (`<= 1e-6`) doğrular. *About* panelinde sınırlar açıkça belirtilir (`GPS = 1 Hz GT`, gürültüsüz fix, sentetik tünel, 1D KF harita-bağımlı, tek telefon / 8 sürüş) ve canlı JS çalıştırma özetlenir.

---

## 3. Teslimatlar ve Kapsam Dışı

- **Teslimatlar:** Çalışan kod + kurulum/çalıştırma `README.md` + `docs/WRITEUP.md` + `AI Usage Disclosure` + `simulator/data/` (v2.0 canlı sürüş girdileri) + `artifacts/offline_saved_by_python/` (arşivlenmiş 49 v1.0 Python altın referans çıktısı + `QR_PARAMETERS.txt`).
- **Kapsam Dışı (MVP):** ZUPT, dinamik 3B AHRS/eğim telafisi, manyetometre füzyonu, GRU/ML modelleri, harita tile'ları, yapay GPS gürültüsü, JS'de filtre çıktısını değiştiren görsel recovery yumuşatma, canlı WebSocket sunucusu (bkz. [`future-improvements.md`](future-improvements.md)).
