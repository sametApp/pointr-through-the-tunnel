# Docs İndeksi — Through the Tunnel

Bu klasör, **PointR "Through the Tunnel"** case study'sinin gereksinimlerini, sadeleştirilmiş mimarisini, geliştirme fazlarını ve referans verilerini içerir.

> **Durum:** Planlama ve sadeleştirme tamamlandı, geliştirmeye hazır.
> **Dil:** Dokümanlar Türkçe (teknik terimler ve dosya/kolon adları İngilizce). Simülatör arayüzü **İngilizce**.

## Klasör Yapısı ve Okuma Sırası

| # | Dosya | İçerik |
|---|---|---|
| 1 | [`REQUIREMENTS.md`](REQUIREMENTS.md) | Case Study PDF'ine dayalı tüm gereksinimler, varsayımlar, teslimatlar ve kapsam dışı |
| 2 | [`ARCHITECTURE.md`](ARCHITECTURE.md) | Sistem mimarisi, `src/tunnel_pos/` modülleri, `simulator/` modülleri, 50 Hz `.js` sözleşmesi, config ve görsel tasarım |
| 3 | [`DECISIONS.md`](DECISIONS.md) | Temel mimari kararları (neden böyle tasarlandı) |
| 4 | [`DEVELOPMENT_PLAN.md`](DEVELOPMENT_PLAN.md) | 5 fazlı geliştirme planı, Kaggle parity toleransları, demo/test kontrol listesi, canlı mülakat playbook'u |
| 5 | [`reference/notebook-map.md`](reference/notebook-map.md) | Kaggle notebook → Python modül eşlemesi, baseline sayılar ve veri bulguları |
| 6 | [`reference/scenario-tags.md`](reference/scenario-tags.md) | 49 senaryo için elle incelenip verilen etiket kataloğu (`configs/scenario_tags.json`) |
| 7 | [`future-improvements.md`](future-improvements.md) | Bilinçli olarak MVP dışında bırakılan konular (*"What next with real devices"*) |
| 8 | [`Sr. R&D Engineer, Positioning - Case Study.pdf`](<Sr. R&D Engineer, Positioning - Case Study.pdf>) | Orijinal case study dokümanı (salt-okunur) |
| — | `WRITEUP.md` *(Faz 5'te yazılacak)* | Mülakat teslimi: teknik rapor (yaklaşım, sonuçlar, kırılma noktaları, sonraki adımlar) |

## Geliştirme Kuralları (Agent / Geliştirici İçin)

1. **`kaggle/` ve `data/` salt-okunurdur:** Referans notebook'lara, Kaggle CSV çıktılarına ve ham GSDC CSV'lerine dokunulmaz.
2. **Parity önceliklidir:** Sayısal ayrıntıda çelişki olursa **Kaggle notebook kodu normatiftir** (`kaggle/EKF_WithGyro/...ipynb`, `kaggle/1D_KF_WithoutGyro/...ipynb`).
3. **50 Hz tam hassasiyet:** Bundle'lardaki 50 Hz dizilere yuvarlama/sıkıştırma **uygulanmaz** (kanıt niteliği taşır).
4. **Kod-dışı etiketler:** `src/tunnel_pos/` içine etiket/tag sınıflandırma kodu konmaz; etiketler `configs/scenario_tags.json` dosyasından okunur.
5. **Yasaklar:** `pickle`, `joblib`, `torch`, dış CDN/tile/ağ istekleri.
6. **Gereksiz karmaşıklık yok:** `Protocol`/adapter kalıpları, sahte fixture motoru veya JS'de filtre çıktısını değiştiren görsel yumuşatma eklenmez.

## İlgili Repo Kaynakları

- [`../kaggle/1D_KF_WithoutGyro/`](../kaggle/1D_KF_WithoutGyro) — 1D Lineer KF referans çalışması
- [`../kaggle/EKF_WithGyro/`](../kaggle/EKF_WithGyro) — 6-State 2D EKF referans çalışması (**seçilen ana model + koridor kriteri**)
- [`../kaggle/KAGGLE_WORKFLOW.md`](../kaggle/KAGGLE_WORKFLOW.md) — Eski GRU planı *(Faz 5'te başına `SUPERSEDED` notu eklenecek)*
- [`../data/gsdc_s20ultra_8drives_data/`](../data/gsdc_s20ultra_8drives_data) — 8 sürüşlük GSDC 2022 ham verisi
