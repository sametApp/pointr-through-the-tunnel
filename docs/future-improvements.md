# Future Possible Improvements

MVP kapsamının **dışında** bırakılan, ancak case study'de "sonraki adım" olarak anlatılabilecek konular. (README bu belgeye referans verir.)

| Konu | Neden önemli | Not |
|---|---|---|
| **Eğim (pitch) telafisi / dinamik 3B AHRS** | Eğimli koridorlarda hata 2× artıyor (ör. 120 s: 110 m → 256 m); statik yerçekimi hizalaması sınırı | Notebook'lardaki `graded` tabakalamasına dayanır |
| **ZUPT (zero-velocity update)** | Dur-kalk sürüşlerde bias kayması; ilk 1D çalışmada nonstop pencere seçmeye zorladı | |
| **GPS gürültü/outlier enjeksiyonu** | Gerçekçi tünel girişi (GNSS bozulması) | Kullanıcı kararıyla MVP'de yok (DD-06) |
| **Canlı mod (Python backend + WebSocket)** | Serbest tünel çizimi, parametre oyun alanı (Q/R kaydırıcıları) | CLI canlı senaryo desteğiyle karşılanır (DD-01) |
| **Native belirsizlik şekilleri** | EKF elipsi, 1D kapsülü; bilgi içeriği daha yüksek | Opsiyonel ileri özellik |
| **EKF + lateral projection map matching** | Cross-track hatasını yola izdüşümle azaltma | |
| **Aktif manyetometre füzyonu** | Heading drift'ini sınırlar | `UncalMag` verisi mevcut ama kullanılmıyor |
| **ML tabanlı hız-artışı (GRU `Δv`) / hibrit** | İlk planın konusu; ertelendi | `kaggle/KAGGLE_WORKFLOW.md` (superseded) |
| **Çok cihaz / çok araç veri havuzu** | Genelleme iddiası | Şu an tek telefon, 8 sürüş |
| **Eğrilik tabanlı boylamsal map matching, dinamik saat filtresi** | Daha yüksek doğruluk | |
| **Mini-harita, PNG/GIF dışa aktarma, koyu tema** | UX cilası | |

**Final write-up'ta raporlama:** Bu maddeler "Limitations / Next steps" altında listelenir; her biri için beklenen etki yönü ve ilgili ölçüm (ör. eğim → `graded` senaryolarındaki hata farkı) belirtilir. Sonuçlar "8 sürüş, tek telefon modeli, sentetik tünel, GPS = ground truth" çerçevesinde sunulur.
