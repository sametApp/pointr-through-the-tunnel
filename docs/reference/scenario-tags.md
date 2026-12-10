# Senaryo Etiketleri (Kürasyonlu Katalog — 49 Senaryo)

> **Tasarım kararı (DD-08):** Senaryo etiketleri için proje kodunda (`src/tunnel_pos/`) **hiçbir eşik veya sınıflandırma algoritması yazılmaz**. Tüm 49 validation + test senaryosu `kaggle/EKF_WithGyro/out_2d_ekf_v2_results/data/05_2d_ekf_replay_metrics.csv` ve ham `ground_truth.csv` verileri incelenerek elle etiketlenmiştir.
> **Faz 1**, bu katalogdaki JSON sözlüğünü `configs/scenario_tags.json` dosyasına kaydeder; `export.py` yalnızca anahtar bazında okur (katalogda olmayan özel/canlı senaryolar için `["custom"]` döner).

## 1. Etiket Sözlüğü

| Etiket | Anlamı | Kullanım |
|---|---|---|
| `straight` | Doğrusal / çok düşük dönme (`heading_span < 10°`) | Birincil geometri (tam 1 adet) |
| `gentle_curve` | Yumuşak otoyol virajı (`10° ≤ heading_span < 30°`) | Birincil geometri (tam 1 adet) |
| `curvy` | Belirgin virajlı kesim (`heading_span ≥ 30°`) | Birincil geometri (tam 1 adet) |
| `flat` | Düz / düşük eğimli yol (`max_abs_grade < 3.0%`) | Birincil eğim (tam 1 adet) |
| `graded` | Eğimli kesim (`max_abs_grade ≥ 3.0%` — statik yerçekimi hizalaması zorlanır) | Birincil eğim (tam 1 adet) |
| `s_curve` | S-viraj (belirgin yön değişimi olup net yön farkının düşük kaldığı kesim) | İkincil özellik |
| `variable_speed` | Belirgin hızlanma/yavaşlama (`Δv ≥ 15 m/s`) | İkincil özellik |
| `short_<500m` | `297 m` — PDF'teki `500 m – 5 km` alt sınırının altında (yavaş kentsel yaklaşım) | Sınır / PDF notu |
| `stress_>5km` | `8.25–8.95 km` (`300 s`) — PDF'teki `5 km` üst sınırının üzerinde stres testi | Sınır / PDF notu |

## 2. Tam İnceleme Tablosu (49 Senaryo)

| # | `scenario_id` | Split | Uzunluk | Hız aralığı | `hspan` / `net` | `max_grade` | Etiketler (`tags`) |
|---|---|---|---|---|---|---|---|
| 1 | `2021-12-08-US-LAX-1__t0198__d030` | val | 760 m | 24.2–25.9 m/s | 0.8° / 0.5° | 1.92% | `straight`, `flat` |
| 2 | `2021-12-08-US-LAX-1__t0613__d030` | val | 825 m | 22.6–29.3 m/s | 0.6° / 0.2° | 1.10% | `straight`, `flat` |
| 3 | `2021-12-08-US-LAX-1__t1174__d030` | val | 297 m | 7.9–11.4 m/s | 0.7° / 0.1° | 2.40% | `straight`, `flat`, `short_<500m` |
| 4 | `2021-12-08-US-LAX-1__t0188__d060` | val | 1519 m | 24.2–26.5 m/s | 26.4° / 26.2° | 2.55% | `gentle_curve`, `flat` |
| 5 | `2021-12-08-US-LAX-1__t0575__d060` | val | 1807 m | 25.4–34.8 m/s | 10.6° / 9.6° | 1.10% | `gentle_curve`, `flat` |
| 6 | `2021-12-08-US-LAX-1__t1154__d060` | val | 537 m | 6.4–11.4 m/s | 1.2° / 0.4° | 2.75% | `straight`, `flat` |
| 7 | `2021-12-08-US-LAX-1__t0170__d120` | val | 3280 m | 24.1–36.1 m/s | 43.4° / 32.5° | 2.55% | `curvy`, `flat` |
| 8 | `2021-12-08-US-LAX-1__t0299__d120` | val | 3492 m | 18.5–35.2 m/s | 3.2° / 0.3° | 1.82% | `straight`, `flat`, `variable_speed` |
| 9 | `2021-12-08-US-LAX-1__t0652__d120` | val | 2544 m | 5.1–32.6 m/s | 4.5° / 0.6° | 1.84% | `straight`, `flat`, `variable_speed` |
| 10 | `2021-12-08-US-LAX-1__t0148__d300` | val | 8480 m | 18.5–36.1 m/s | 44.3° / 17.3° | 2.55% | `curvy`, `flat`, `variable_speed`, `stress_>5km` |
| 11 | `2021-03-16-US-MTV-3__t0170__d030` | test | 846 m | 26.5–29.3 m/s | 8.2° / 7.5° | 0.41% | `straight`, `flat` |
| 12 | `2021-03-16-US-MTV-3__t0654__d030` | test | 892 m | 28.3–31.8 m/s | 16.1° / 15.9° | 2.85% | `gentle_curve`, `flat` |
| 13 | `2021-03-16-US-MTV-3__t1209__d030` | test | 1069 m | 33.2–37.7 m/s | 14.0° / 13.7° | 2.83% | `gentle_curve`, `flat` |
| 14 | `2021-03-16-US-MTV-3__t0156__d060` | test | 1712 m | 26.1–31.3 m/s | 17.9° / 17.4° | 2.83% | `gentle_curve`, `flat` |
| 15 | `2021-03-16-US-MTV-3__t0624__d060` | test | 1762 m | 28.3–31.8 m/s | 22.5° / 22.2° | 2.85% | `gentle_curve`, `flat` |
| 16 | `2021-03-16-US-MTV-3__t1193__d060` | test | 2155 m | 32.9–40.4 m/s | 20.9° / 20.3° | 2.83% | `gentle_curve`, `flat` |
| 17 | `2021-03-16-US-MTV-3__t0128__d120` | test | 3417 m | 25.7–31.3 m/s | 23.0° / 14.1° | 2.83% | `gentle_curve`, `flat` |
| 18 | `2021-03-16-US-MTV-3__t0367__d120` | test | 3652 m | 24.8–35.7 m/s | 20.9° / 8.6° | 2.87% | `gentle_curve`, `flat` |
| 19 | `2021-03-16-US-MTV-3__t0585__d120` | test | 3647 m | 28.3–38.3 m/s | 22.9° / 9.0° | 2.85% | `gentle_curve`, `flat` |
| 20 | `2021-04-02-US-SJC-1__t0263__d030` | test | 762 m | 20.0–29.2 m/s | 42.1° / 30.8° | 3.77% | `curvy`, `graded` |
| 21 | `2021-04-02-US-SJC-1__t1137__d030` | test | 975 m | 29.7–37.2 m/s | 7.2° / 6.9° | 2.69% | `straight`, `flat` |
| 22 | `2021-04-02-US-SJC-1__t2072__d030` | test | 640 m | 19.1–23.5 m/s | 56.5° / 56.5° | 1.96% | `curvy`, `flat` |
| 23 | `2021-04-02-US-SJC-1__t0248__d060` | test | 1465 m | 19.2–29.2 m/s | 69.6° / 39.9° | 4.55% | `curvy`, `graded` |
| 24 | `2021-04-02-US-SJC-1__t1107__d060` | test | 1997 m | 27.0–39.0 m/s | 9.3° / 8.9° | 2.69% | `straight`, `flat` |
| 25 | `2021-04-02-US-SJC-1__t2057__d060` | test | 1383 m | 19.1–29.8 m/s | 60.4° / 26.5° | 3.07% | `curvy`, `graded` |
| 26 | `2021-04-02-US-SJC-1__t0220__d120` | test | 2847 m | 19.1–29.2 m/s | 69.6° / 45.5° | 4.55% | `curvy`, `graded` |
| 27 | `2021-04-02-US-SJC-1__t1047__d120` | test | 3662 m | 24.3–39.0 m/s | 69.3° / 18.3° | 4.43% | `curvy`, `graded` |
| 28 | `2021-04-02-US-SJC-1__t2025__d120` | test | 2891 m | 15.6–35.5 m/s | 61.4° / 46.1° | 3.07% | `curvy`, `graded`, `variable_speed` |
| 29 | `2021-12-28-US-MTV-1__t0320__d030` | test | 843 m | 27.5–29.4 m/s | 4.3° / 0.1° | 3.71% | `straight`, `graded` |
| 30 | `2021-12-28-US-MTV-1__t0728__d030` | test | 828 m | 25.5–30.7 m/s | 5.4° / 5.2° | 1.02% | `straight`, `flat` |
| 31 | `2021-12-28-US-MTV-1__t1319__d030` | test | 837 m | 26.6–30.1 m/s | 4.2° / 3.8° | 3.57% | `straight`, `graded` |
| 32 | `2021-12-28-US-MTV-1__t0310__d060` | test | 1691 m | 26.5–29.7 m/s | 4.6° / 0.1° | 3.71% | `straight`, `graded` |
| 33 | `2021-12-28-US-MTV-1__t0698__d060` | test | 1731 m | 25.5–30.8 m/s | 16.5° / 10.3° | 1.02% | `gentle_curve`, `flat` |
| 34 | `2021-12-28-US-MTV-1__t1188__d060` | test | 1706 m | 25.6–29.5 m/s | 5.2° / 0.6° | 3.74% | `straight`, `graded` |
| 35 | `2021-12-28-US-MTV-1__t0466__d120` | test | 3581 m | 26.3–32.0 m/s | 10.7° / 10.6° | 3.43% | `gentle_curve`, `graded` |
| 36 | `2021-12-28-US-MTV-1__t0645__d120` | test | 3544 m | 24.2–32.1 m/s | 16.5° / 1.2° | 1.54% | `gentle_curve`, `flat`, `s_curve` |
| 37 | `2021-12-28-US-MTV-1__t1101__d120` | test | 3584 m | 28.4–31.8 m/s | 13.2° / 11.8° | 1.57% | `gentle_curve`, `flat` |
| 38 | `2021-12-28-US-MTV-1__t0446__d300` | test | 8948 m | 25.6–32.1 m/s | 28.4° / 3.1° | 3.43% | `gentle_curve`, `graded`, `s_curve`, `stress_>5km` |
| 39 | `2021-12-28-US-MTV-1__t0950__d300` | test | 8819 m | 25.6–31.8 m/s | 28.6° / 2.8° | 3.74% | `gentle_curve`, `graded`, `s_curve`, `stress_>5km` |
| 40 | `2021-12-09-US-LAX-2__t0135__d030` | test | 874 m | 28.8–29.5 m/s | 40.5° / 36.3° | 2.56% | `curvy`, `flat` |
| 41 | `2021-12-09-US-LAX-2__t0646__d030` | test | 621 m | 19.0–22.8 m/s | 12.7° / 12.7° | 1.64% | `gentle_curve`, `flat` |
| 42 | `2021-12-09-US-LAX-2__t0885__d030` | test | 816 m | 24.8–30.0 m/s | 32.8° / 32.3° | 3.78% | `curvy`, `graded` |
| 43 | `2021-12-09-US-LAX-2__t0131__d060` | test | 1748 m | 28.2–29.6 m/s | 40.6° / 0.9° | 2.56% | `curvy`, `flat`, `s_curve` |
| 44 | `2021-12-09-US-LAX-2__t0646__d060` | test | 1389 m | 19.0–29.7 m/s | 26.1° / 12.7° | 3.13% | `gentle_curve`, `graded` |
| 45 | `2021-12-09-US-LAX-2__t0859__d060` | test | 1746 m | 24.8–32.8 m/s | 47.7° / 14.2° | 3.78% | `curvy`, `graded` |
| 46 | `2021-12-09-US-LAX-2__t0121__d120` | test | 3457 m | 26.8–29.6 m/s | 54.4° / 45.1° | 3.42% | `curvy`, `graded` |
| 47 | `2021-12-09-US-LAX-2__t0646__d120` | test | 2975 m | 19.0–29.7 m/s | 31.6° / 0.2° | 3.13% | `curvy`, `graded`, `s_curve` |
| 48 | `2021-12-09-US-LAX-2__t0809__d120` | test | 3617 m | 24.8–33.9 m/s | 47.7° / 14.1° | 3.78% | `curvy`, `graded` |
| 49 | `2021-12-09-US-LAX-2__t0620__d300` | test | 8254 m | 19.0–33.9 m/s | 66.8° / 9.0° | 3.78% | `curvy`, `graded`, `s_curve`, `stress_>5km` |

## 3. `configs/scenario_tags.json` Şeması (Faz 1 oluşturur)

```json
{
  "2021-12-08-US-LAX-1__t0198__d030": ["straight", "flat"],
  "2021-12-08-US-LAX-1__t0613__d030": ["straight", "flat"],
  "2021-12-08-US-LAX-1__t1174__d030": ["straight", "flat", "short_<500m"],
  "2021-12-08-US-LAX-1__t0188__d060": ["gentle_curve", "flat"],
  "2021-12-08-US-LAX-1__t0575__d060": ["gentle_curve", "flat"],
  "2021-12-08-US-LAX-1__t1154__d060": ["straight", "flat"],
  "2021-12-08-US-LAX-1__t0170__d120": ["curvy", "flat"],
  "2021-12-08-US-LAX-1__t0299__d120": ["straight", "flat", "variable_speed"],
  "2021-12-08-US-LAX-1__t0652__d120": ["straight", "flat", "variable_speed"],
  "2021-12-08-US-LAX-1__t0148__d300": ["curvy", "flat", "variable_speed", "stress_>5km"],
  "2021-03-16-US-MTV-3__t0170__d030": ["straight", "flat"],
  "2021-03-16-US-MTV-3__t0654__d030": ["gentle_curve", "flat"],
  "2021-03-16-US-MTV-3__t1209__d030": ["gentle_curve", "flat"],
  "2021-03-16-US-MTV-3__t0156__d060": ["gentle_curve", "flat"],
  "2021-03-16-US-MTV-3__t0624__d060": ["gentle_curve", "flat"],
  "2021-03-16-US-MTV-3__t1193__d060": ["gentle_curve", "flat"],
  "2021-03-16-US-MTV-3__t0128__d120": ["gentle_curve", "flat"],
  "2021-03-16-US-MTV-3__t0367__d120": ["gentle_curve", "flat"],
  "2021-03-16-US-MTV-3__t0585__d120": ["gentle_curve", "flat"],
  "2021-04-02-US-SJC-1__t0263__d030": ["curvy", "graded"],
  "2021-04-02-US-SJC-1__t1137__d030": ["straight", "flat"],
  "2021-04-02-US-SJC-1__t2072__d030": ["curvy", "flat"],
  "2021-04-02-US-SJC-1__t0248__d060": ["curvy", "graded"],
  "2021-04-02-US-SJC-1__t1107__d060": ["straight", "flat"],
  "2021-04-02-US-SJC-1__t2057__d060": ["curvy", "graded"],
  "2021-04-02-US-SJC-1__t0220__d120": ["curvy", "graded"],
  "2021-04-02-US-SJC-1__t1047__d120": ["curvy", "graded"],
  "2021-04-02-US-SJC-1__t2025__d120": ["curvy", "graded", "variable_speed"],
  "2021-12-28-US-MTV-1__t0320__d030": ["straight", "graded"],
  "2021-12-28-US-MTV-1__t0728__d030": ["straight", "flat"],
  "2021-12-28-US-MTV-1__t1319__d030": ["straight", "graded"],
  "2021-12-28-US-MTV-1__t0310__d060": ["straight", "graded"],
  "2021-12-28-US-MTV-1__t0698__d060": ["gentle_curve", "flat"],
  "2021-12-28-US-MTV-1__t1188__d060": ["straight", "graded"],
  "2021-12-28-US-MTV-1__t0466__d120": ["gentle_curve", "graded"],
  "2021-12-28-US-MTV-1__t0645__d120": ["gentle_curve", "flat", "s_curve"],
  "2021-12-28-US-MTV-1__t1101__d120": ["gentle_curve", "flat"],
  "2021-12-28-US-MTV-1__t0446__d300": ["gentle_curve", "graded", "s_curve", "stress_>5km"],
  "2021-12-28-US-MTV-1__t0950__d300": ["gentle_curve", "graded", "s_curve", "stress_>5km"],
  "2021-12-09-US-LAX-2__t0135__d030": ["curvy", "flat"],
  "2021-12-09-US-LAX-2__t0646__d030": ["gentle_curve", "flat"],
  "2021-12-09-US-LAX-2__t0885__d030": ["curvy", "graded"],
  "2021-12-09-US-LAX-2__t0131__d060": ["curvy", "flat", "s_curve"],
  "2021-12-09-US-LAX-2__t0646__d060": ["gentle_curve", "graded"],
  "2021-12-09-US-LAX-2__t0859__d060": ["curvy", "graded"],
  "2021-12-09-US-LAX-2__t0121__d120": ["curvy", "graded"],
  "2021-12-09-US-LAX-2__t0646__d120": ["curvy", "graded", "s_curve"],
  "2021-12-09-US-LAX-2__t0809__d120": ["curvy", "graded"],
  "2021-12-09-US-LAX-2__t0620__d300": ["curvy", "graded", "s_curve", "stress_>5km"]
}
```
