# Mimari Karar Kayıtları (Decisions)

| ID | Karar | Gerekçe ve Sonuç |
|---|---|---|
| **DD-01** | **Önceden hesaplanmış `.js` bundle'lar + statik simülatör** | Sıfır kurulum (`file://` çift tıkla açılır), deterministik playback, scrubbing kolay, algoritma tek yerde (`tunnel_pos`) kalır. Canlı mülakat değişiklikleri CLI `export --drive --t0 --duration --set` ile ~5 s'de yeniden üretilir. |
| **DD-02** | **Ortak 2B gösterim + 1D KF rota projeksiyonu (lift)** | 1D KF skaler `s` (legacy `111_320 m/°` arc-length) üretir; GT polyline'ı üzerinde `(E, N)` noktasına taşınır. 1D'nin cross-track hatası tanım gereği ≈ 0'dır (arayüzde dürüstçe not edilir). |
| **DD-03** | **Ortak koridor kriteri = EKF notebook'u** | 1D'nin eski nonstop EDA pencereleri yerine iki filtre de EKF koridor kurallarıyla seçilen aynı **49 senaryoda** (`10 val + 39 test`) kıyaslanır. `legacy` kodu `src/` içine konmaz. |
| **DD-04** | **Kaggle notebook parity'si zorunlu** | `src/tunnel_pos/` doğrudan notebook matematiğini uygular (`utcTimeMillis` + causal ZOH, `max_imu_gap_sec = 0.25`, `UncalMag` yok, `GRU/torch` yok). Çelişkide notebook kodu normatiftir. |
| **DD-05** | **Tek config (`min_warmup_sec = 90 s`), profil ayrımı yok** | Tüm 49 senaryoda `start_t_sec ≥ 121.0 s > cal_max_sec (120 s)` olduğu ve 1D kalibrasyonunun `[0, 45 s]` kullandığı veride doğrulandı. Kalibrasyon–tünel çakışması sıfır olduğundan `release/parity` profil ayrımı kaldırıldı. |
| **DD-06** | **Gürültüsüz 1 Hz GT-as-GPS & manipülesiz filtre çıkışı** | Kullanıcı kararıyla yapay GPS gürültüsü eklenmez ve simülatörde çıkış sıçramasını gizleyen JS görsel yumuşatma (`blend.js`) yapılmaz; gerçek filtre davranışı olduğu gibi gösterilir. Sınırlama *About* ve *Write-up*'ta yazılır. |
| **DD-07** | **50 Hz tam hassasiyet + tek `.js` formatı + git'e commit** | Çift `.json + .js` yerine yalnızca `.js` yazılır; 50 Hz dizilere yuvarlama sıkıştırması **uygulanmaz** (kanıt niteliği taşır). `simulator/data/` git'e commit'lenir. |
| **DD-08** | **Dışarıdan kürasyonlu etiketler (`configs/scenario_tags.json`)** | Kodda eşik/tag sınıflandırıcısı yazılmaz; 49 senaryo veri incelenerek etiketlenmiştir ([`reference/scenario-tags.md`](reference/scenario-tags.md)). |
| **DD-09** | **Açık blueprint tema, İngilizce arayüz, `callout` + `sensors`** | Siyah GT noktasının net görünmesi için açık mavi-beyaz blueprint zemin (Okabe-Ito paleti) ve tek dil İngilizce seçildi. PDF gereksinimleri için `callout` (200 m önce) ve 50 Hz `sensors` grafiği eklendi. |
