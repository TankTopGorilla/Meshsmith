# Meshsmith Çalışma Notları (`calisma-notlari/`)

Bu klasör, **Meshsmith** projesinde bugüne kadar tamamlanan tüm adımları, aktif olarak üzerinde çalışılan işleri ve projenin güncel mimari/altyapı durumunu insan gözüyle tek bakışta anlaşılır biçimde takip etmek için tutulur.

- **Son Güncelleme:** `2026-12-27`
- **Taban Depo Durumu:** `master` dalı · `169` commit · `HEAD: 8cfcabf` (`2026-12-25`) · En son etiketli sürüm `v0.2.0` (`2026-12-12`, üzerinde `+20` yeni geliştirme commit'i)
- **Aktif Bekleyen İş:** Yok (`02-devam-eden-isler/` temiz)

---

## Klasör Yapısı

```text
calisma-notlari/
├── README.md                                              ← Şu an okuduğunuz ana rehber
├── 01-tamamlanan-adimlar/                                 ← Tamamlanmış tüm proje fazlarının kronolojik kayıtları
│   ├── README.md                                          ← Ana zaman çizelgesi (Faz 1–11, 169/169 commit + güncel çalışma alanı)
│   ├── faz-01-temel-sistem-ve-0-1-4.md                    ← 2026-11-08 – 2026-11-12 (0.1.0 → 0.1.4)
│   ├── faz-02-tanima-formatlar-ve-0-1-5.md                ← 2026-11-13 – 2026-11-18 (R1–R6, çoklu format, 0.1.5)
│   ├── faz-03-rag-acik-kabuklar-ve-0-1-6.md               ← 2026-11-18 – 2026-11-28 (RAG, korpus, açık kabuklar, 0.1.6)
│   ├── faz-04-freeform-nurbs-ve-0-2-0.md                  ← 2026-12-09 – 2026-12-12 (Freeform NURBS, OBJ/PLY, 0.2.0)
│   ├── faz-05-class-a-netocc8-ve-yeni-nesil-motor.md      ← 2026-12-23 – 2026-12-25 (Class-A C2, NetOcc 8, watchdog, yeni nesil motor)
│   ├── faz-06-capraz-platform-paketleme-ve-linux-osr.md   ← 2026-12-25 (net8.0, macOS/Linux CI & paketleme, Linux OSR fix)
│   ├── faz-07-calisma-notlari-klasorunun-kurulumu.md      ← 2026-12-27 (çalışma notları düzeninin kurulumu)
│   ├── faz-08-sapma-isi-haritasi-zebra-ve-metroloji-hatti.md ← 2026-12-27 (±mm sapma ısı haritası, Zebra şeritleri, metroloji hattı)
│   ├── faz-09-stabilizasyon-birimler-delik-koruma-ve-ap242.md ← 2026-12-27 (Wave 1: stabilizasyon, birimler, delik koruma, AP242, 3-2-1 datum, DXF/HTML)
│   ├── faz-10-tarama-duyarli-prismatic-radyus-ve-hibrit-mod.md ← 2026-12-27 (Wave 2: Auto v2 MeshDnaProfiler, Scan-Aware Prismatic v2, FastRansac, FilletBridge, ClusterSalvage, Hybrid mod)
│   └── faz-11-class-a-g2-3mf-mcp-ve-avalonia-desktop.md   ← 2026-12-27 (Wave 3: Class-A G² NURBS, AdaptivePatchRefiner, GenusAwareQuadBudget, .3mf, yerel stdio MCP, Avalonia 11.3.10 Desktop, CI/paketleme)
├── 02-devam-eden-isler/                                   ← Şu an yürütülen aktif işlerin canlı takip alanı
│   └── README.md                                          ← Aktif iş kuralları, şablon ve güncel temiz durum
└── 03-proje-ozeti/                                        ← Projenin bugünkü mimari ve teknik fotoğrafı
    ├── mimari-ve-bilesenler.md                            ← Çözüm yapısı, Core modülleri, IPC izolasyonu, veri akışı
    └── mevcut-durum-ve-altyapi.md                         ← Git tabanı, .csproj/NuGet matrisi, testler, CI ve derleme komutları
```

---

## Çalışma ve Takip Kuralları

Bu klasörün her zaman sade, güncel ve güvenilir kalması için üç temel kural uygulanır:

1. **Devam Eden İşler (`02-devam-eden-isler/`):**
   - Yeni bir iş başladığında yalnızca [`02-devam-eden-isler/`](02-devam-eden-isler/README.md) altında ASCII-uyumlu `kebab-case` bir `.md` dosyası açılır.
   - Bu klasör sadece **gerçekten üzerinde çalışılan** işleri gösterir.
2. **Tamamlanan İşler (`01-tamamlanan-adimlar/`):**
   - Bir iş tamamlanıp doğrulandığında, sonuçları (tarih, commit hash'leri, etkilenen bileşenler ve ölçülen çıktılar) özetlenerek [`01-tamamlanan-adimlar/`](01-tamamlanan-adimlar/README.md) altına aktarılır ve aktif kart `02-devam-eden-isler/` klasöründen kaldırılır.
3. **İptal Kuralı (Kesin Kural):**
   - **İptal edilen işler klasörden silinir.** Vazgeçilen işler `02-devam-eden-isler/` altında bekletilmez, `01-tamamlanan-adimlar/` içine taşınmaz ve ayrı bir "iptal edilenler" arşivi tutulmaz — iptal edildiği anda ilgili dosya klasörden derhal silinir.
   - *(Not: Kodlanmış ve gerçek veriyle ölçülüp geri alınan tarihsel mühendislik deneyleri — örneğin `R5`, `E1`, `R6b`, `RAG` — birer tamamlanmış araştırma adımı oldukları için ilgili geçmiş faz belgelerinde bulgularıyla birlikte yer alır; yukarıdaki kural iptal edilen görev/iş kalemleri içindir.)*

---

## Nereden Başlamalıyım?

| Ne Öğrenmek İstiyorsunuz? | Doğrudan Bağlantı |
| :--- | :--- |
| Bugüne kadar yapılan tüm işlerin kronolojik özetini görmek | [Tamamlanan Adımlar — Ana Zaman Çizelgesi](01-tamamlanan-adimlar/README.md) |
| Şu an devam eden bir iş var mı bakmak veya yeni iş kartı açmak | [Devam Eden İşler](02-devam-eden-isler/README.md) |
| Projenin kod mimarisini, modüllerini ve dönüştürme akışını anlamak | [Mimari ve Bileşen Haritası](03-proje-ozeti/mimari-ve-bilesenler.md) |
| Güncel dal, NuGet sürümleri, test envanteri, CI ve derleme komutlarını görmek | [Mevcut Durum ve Altyapı Özeti](03-proje-ozeti/mevcut-durum-ve-altyapi.md) |

---

## Bölümlere Doğrudan Bağlantılar

### 1. Tamamlanan Adımlar (`01-tamamlanan-adimlar/`)
- [Ana Zaman Çizelgesi ve Faz Dizini](01-tamamlanan-adimlar/README.md)
- [Faz 1 — Temel Sistem, Süreç İzolasyonu, Üretim Dayanıklılığı ve `0.1.4` Tabanı](01-tamamlanan-adimlar/faz-01-temel-sistem-ve-0-1-4.md)
- [Faz 2 — Analitik Tanıma Programı (R1–R6), Çoklu Formatlar, UX ve `0.1.5` Sürümü](01-tamamlanan-adimlar/faz-02-tanima-formatlar-ve-0-1-5.md)
- [Faz 3 — Karmaşık Mesh Araştırmaları, RAG Programı, Açık Analitik Kabuklar ve Sürüm `0.1.6`](01-tamamlanan-adimlar/faz-03-rag-acik-kabuklar-ve-0-1-6.md)
- [Faz 4 — Freeform NURBS Otomatik Yüzeyleme ve Sürüm `0.2.0`](01-tamamlanan-adimlar/faz-04-freeform-nurbs-ve-0-2-0.md)
- [Faz 5 — Class-A C² NURBS, `NetOcc 8`, Takılma Bekçisi ve Yeni Nesil Motorlar](01-tamamlanan-adimlar/faz-05-class-a-netocc8-ve-yeni-nesil-motor.md)
- [Faz 6 — Çapraz Platform `.NET 8`, macOS / Linux Paketleme ve Linux OSR Düzeltmesi](01-tamamlanan-adimlar/faz-06-capraz-platform-paketleme-ve-linux-osr.md)
- [Faz 7 — Çalışma Notları Klasörünün Kurulumu ve Tam Proje Kaydı](01-tamamlanan-adimlar/faz-07-calisma-notlari-klasorunun-kurulumu.md)
- [Faz 8 — Sapma Isı Haritası (±mm), Zebra Yansıma Şeritleri ve Metroloji Hattı](01-tamamlanan-adimlar/faz-08-sapma-isi-haritasi-zebra-ve-metroloji-hatti.md)
- [Faz 9 — Wave 1: Stabilizasyon, Birimler, Akıllı Delik Koruma, STEP AP242, 3-2-1 Datum ve DXF/HTML Raporları](01-tamamlanan-adimlar/faz-09-stabilizasyon-birimler-delik-koruma-ve-ap242.md)
- [Faz 10 — Wave 2: Auto v2 (`MeshDnaProfiler`), Tarama-Duyarlı Prismatic v2, Radyus Köprüleme, Küme Kurtarma ve Gerçek Hibrit Mod](01-tamamlanan-adimlar/faz-10-tarama-duyarli-prismatic-radyus-ve-hibrit-mod.md)
- [Faz 11 — Wave 3: Class-A G² NURBS, Uyarlamalı Yama İyileştirme, `.3mf`, Yerel `stdio` MCP Sunucusu ve Çapraz Platform Avalonia Masaüstü Uygulaması](01-tamamlanan-adimlar/faz-11-class-a-g2-3mf-mcp-ve-avalonia-desktop.md)

### 2. Devam Eden İşler (`02-devam-eden-isler/`)
- [Aktif İş Takibi, Kurallar ve İş Kartı Şablonu](02-devam-eden-isler/README.md)

### 3. Proje Özeti (`03-proje-ozeti/`)
- [Meshsmith Mimari ve Bileşen Haritası](03-proje-ozeti/mimari-ve-bilesenler.md)
- [Meshsmith Mevcut Durum ve Altyapı Özeti](03-proje-ozeti/mevcut-durum-ve-altyapi.md)
