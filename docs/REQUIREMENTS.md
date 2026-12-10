# Gereksinimler — Through the Tunnel Case Study

Kaynak: [`Sr. R&D Engineer, Positioning - Case Study.pdf`](<Sr. R&D Engineer, Positioning - Case Study.pdf>).

---

## 1. Case Study Problem ve Kapsamı

| Konu | PDF Beklentisi | Bu Projedeki Karşılığı |
|---|---|---|
| **Problem** | Uzun tünelde GPS birkaç dakika kesilir; uygulama konumu göstermeye devam etmeli, **tünel içinde çıkışı doğru anda anons etmeli** ve çıkışta temiz toparlanmalı. | GSDC 2022 verisinde 30–300 s sentetik GPS kesintileri açılır; 1D KF ve 6-state 2D EKF ile konum/belirsizlik tahmini yapılır, çıkışa `200 m` kala anons kontrolü ölçülür. |
| **Yaklaşımlar** | GPS yokken konum kestirimi için bir veya birkaç yöntem önerme. | **1D Lineer KF** (`[s, v, b_a]`, gyro yok, rota-bağımlı baseline) ve **6-State 2D EKF** (`[E, N, v, ψ, b_a, b_g]`, gyro+ivme, serbest 2B — seçilen ana model). |
| **Simülatör** | Yol + tünel + içinden geçen araçlar + **yol boyunca telefonun kaydettiği sensör verileri** + gerçek konum ile tahmin yan yana. | İnternetsiz blueprint haritalı HTML/Canvas simülatör: 5 sürüşten **49 senaryo**, sabit siyah GT noktası, büyüyen `3σ` haleli 1D KF / EKF noktaları, **50 Hz telefon sensör grafiği** (`a_long`, `w_yaw`, GPS). |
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
7. **Tam 50 Hz Export & Dış Etiketler:** Çıktılar **50 Hz tam sayısal hassasiyetle** (yuvarlama sıkıştırması olmadan) tek formatlı `.js` bundle'lar halinde `simulator/data/` içine yazılır ve git'e commit'lenir. Etiketler kodda sınıflandırılmaz; `configs/scenario_tags.json`'dan okunur.
8. **Canlı Mülakat Desteği:** CLI ile `--drive`, `--t0`, `--duration` ve `--set param=değer` verilerek saniyeler içinde tek özel senaryo veya parametre değişikliği dışa aktarılabilir.

### B. Görsel Simülatör (`simulator/`)
9. **Offline & Sıfır Kurulum:** Saf HTML + CSS + Vanilla JS ES modülleri + Canvas2D; build adımı ve dış ağ isteği yok. `simulator/index.html` doğrudan `file://` üzerinden çift tıkla açılır.
10. **Blueprint Harita & Sabit Viewport:** Açık kâğıt-mavi blueprint teması; **Route** ve **Tunnel** dropdown'ları; tüm senaryo tek ekranda sığar, oynatma sırasında kamera kaymaz.
11. **Görsel Katmanlar:** Yol bandı, sarı fade'li `NO GPS ZONE` tüneli, giriş/çıkış portalları, `EXIT CALLOUT` işaretçisi, **sabit boyutlu siyah GT noktası** (her zaman en üstte), `1D KF` (◆) ve `EKF` (■) noktaları ile belirsizliğe göre gerçek ölçekte büyüyen `3σ` haleleri, `1D KF | EKF | Both` mod seçimi.
12. **Oynatma & Telemetri:** Play/Pause, Reset, hız (`×0.5, ×1, ×2, ×5, ×10`), timeline slider (scrubbing); İngilizce arayüz; durum rozeti (`GPS LOCKED / DENIED / RECOVERED`), canlı hata & `3σ` değerleri, **Hata / 3σ grafiği**, **Telefon Sensör Telemetri grafiği** (`a_long`, `w_yaw`, GPS durumu), senaryo etiket chip'leri ve final metrik tablosu.
13. **Dürüstlük & Sınırlar:** *About* panelinde sınırlar açıkça belirtilir (`GPS = 1 Hz GT`, gürültüsüz fix, sentetik tünel, 1D KF harita-bağımlı, tek telefon / 8 sürüş).

---

## 3. Teslimatlar ve Kapsam Dışı

- **Teslimatlar:** Çalışan kod + kurulum/çalıştırma `README.md` + `docs/WRITEUP.md` + `AI Usage Disclosure` + ekran görüntüleri / demo akışı + `simulator/data/` commit'li demo.
- **Kapsam Dışı (MVP):** ZUPT, dinamik 3B AHRS/eğim telafisi, manyetometre füzyonu, GRU/ML modelleri, harita tile'ları, yapay GPS gürültüsü, JS'de filtre çıktısını değiştiren görsel recovery yumuşatma, canlı WebSocket sunucusu (bkz. [`future-improvements.md`](future-improvements.md)).
