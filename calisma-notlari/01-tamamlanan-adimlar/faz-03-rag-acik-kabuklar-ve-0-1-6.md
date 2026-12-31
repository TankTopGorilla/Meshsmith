# Faz 3 — Karmaşık Mesh Araştırmaları, RAG Programı, Açık Analitik Kabuklar ve Sürüm 0.1.6

| Alan | Değer |
|---|---|
| **Tarih Aralığı** | `2026-11-18` – `2026-11-28` |
| **Commit Aralığı** | `30bf349`..`e6a213f` (`70` commit) |
| **Sürüm** | `0.1.6` (`0.1.5` tabanından yükseltildi) |
| **Kanıt Kaynakları** | `git log 30bf349^..e6a213f`, `CHANGELOG.md` (`[0.1.6]`), `docs/stl-to-step-cars-findings.md`, `docs/editable-surfaces-exploration.md`, `docs/recognition-vs-seam-findings.md`, `docs/brainstorm-remesh-before-recognition.md`, `docs/test-c-corner-attribution-result.md`, `docs/test-d-tolerance-sweep-result.md`, `docs/test-ef-boundary-and-rejection-result.md`, `docs/quality-research-report.md`, `docs/rag-fit-extend-intersect-findings.md`, `docs/rag-phase7-measurement.md`, `docs/rag-attempt-postmortem.md`, `docs/corpus-sweep-recognition-ceiling.md`, `docs/consultant-briefing.md`, `docs/adr-open-shells-phase-abc.md`, `.hermes/plans/2026-11-18_230945-meshsmith-program-skeleton.md`, `.hermes/plans/2026-11-21_153609-rag-fit-extend-intersect.md`, `.hermes/plans/2026-11-22_001407-adr-phase-a-open-shells.md` |

## Özet

Faz 3, Meshsmith'in "çalışıyor" aşamasından ölçüm odaklı ve dürüst raporlayan bir mühendislik hattına evrildiği on günlük yoğun araştırma ve dönüşüm dönemidir. Dönem, otomotiv sınıfı karmaşık bir mesh üzerinde STEP/IGES ve beş düzenlenebilir yüzey yönteminin sınırlarının ölçülmesiyle açılmış; ardından gerçek atölye parçalarında zamanın değil, başarılı analitik uydurma sonrasında dikiş (sewing) ve ya-hep-ya-hiç geri dönüşünün kaliteyi yok ettiği ortaya çıkarılmıştır.

Bu teşhis üzerine önce CLI canlı aşama ilerlemesi ve `delivered_coverage`, `tris_per_face`, `usable_face_share` gibi dürüst teslimat metrikleri eklendi; ardından Blender remesh önerisi ve Test C–F hipotezleri kontrollü deneylerle elenerek **RAG (Region Adjacency Graph — Fit-Extend-Intersect)** programı uçtan uca geliştirildi. RAG programı geometrik mekanizmayı `1e-7` dikiş toleransında kanıtlasa da gerçek parçalarda teslim edilen kapsamayı yükseltmediği için varsayılan kapalı bırakıldı. Bunu izleyen **`1.707` parçalık korpus taraması**, problemin hem tanıma tavanı hem de dikiş sonrası kayıp ekseninde ikiye ayrıldığını gösterdi.

Dönemin kırılma noktası **Açık Analitik Kabuklar (ADR Phase A–D)** çalışması sırasında yaşandı: açık kabukların `SHELL_BASED_SURFACE_MODEL` olarak dışa aktarılması ve alan güvenlik kapısı, yıllardır gizli kalan iki kritik B-Rep hatasını — refleks yay/kırpma kaybını (`1f84cf8`) ve bölge-birleşim köşe bölmesinin eksikliğini (`ce2bb25`) — görünür kıldı. Bu iki düzeltmeyle `Body11-1.STL` `%0.0`'dan **`%96.4`** teslim edilen analitik kaplamaya (`71` yüz, geçerli kapalı katı) sıçradı, 25 parçalık korpusta medyan teslimat **`%33.6` → `%95.4`** oldu ve `ShapeUpgrade_UnifySameDomain` öncesi `BRepLib.BuildCurves3d` ile native `0xC0000005` AV çökmeleri kapatıldı. Son aşamada ekvatoral küre çerçeveleme, ön-dikilmiş fasetli kabuklar ve bölünmemiş CAD duvar/radyus kurtarma ile performans ve kapsam ciddi biçimde güçlendirilerek **Sürüm `0.1.6`** (`Core 223/223`, `App 160/160`) yayınlandı.

---

## 1. Otomotiv ve Karmaşık Mesh Araştırmaları ile Dikiş Kök Neden Analizi (`30bf349`..`08b6ec0`)

Dönem, Sketchfab kaynaklı `URAL-4320 Army.glb` (`226.037` üçgen, `81` adlandırılmış parça, `18` materyal) üzerinde *"karmaşık bir araç modeli 5 dakika altında %90 düzenlenebilir STEP/IGES olarak çıkarılabilir mi?"* sorusunun doğrudan ölçülmesiyle başladı (`30bf349`, `e583a9e`, `c95420f`, `docs/stl-to-step-cars-findings.md`).

- **Girdi gerçeği:** `81` parçanın yalnızca `14`'ü (`25.248` üçgen) su sızdırmazdı; modelde `20.351` açık kenar ve `943` non-manifold kenar vardı. Tek bir kapalı katı varsayan hat daha girdi kapısında eleniyordu.
- **Format ve CAD okuyucu sınırları (SolidWorks 2025 doğrulaması):**
  - OCCT 7.9 AP242 tessellated STEP (`81` parça, `225.933` üçgen) yalnızca `0.48 s` içinde `16.7 MB` olarak yazılıp eksiksiz geri okundu; ancak SolidWorks 2025 saf AP242 tessellation dosyasını `2.6 s` içinde `OPEN_FAILED` ile reddetti.
  - Analitik tek yüzle tohumlanmış (`car_ap242_seeded.step`) dosya açılsa da SolidWorks üçgenleri yalnızca grafik gövde olarak aldı ve yeniden kaydedildiğinde ortaya `24 KB`, tek `ADVANCED_FACE` ve `0` üçgen içeren boş bir sonuç çıktı.
  - IGES ile tessellation aktarımı (`IGESControl_Writer.AddShape`) OCCT çekirdeğini doğrudan çökertti.
  - Evrensel açılan fasetli B-Rep (`Produce.cs`, `5°` `ShapeUpgrade_UnifySameDomain`) tam çözünürlükte `87 s` sürdü (`78.529` yüz, `2.858` kabuk, `297 MB`), `%10` seyreltmede `11.3 s`'ye indi (`22.420` yüz, `116 MB`). Ancak darboğaz dönüştürücü değil okuyucuydu: SolidWorks `200` yüzü `18 s`, `2.000` yüzü `4.5 s`, `20.000` yüzü (`95 MB`) `195 s`'de açarken `22.420` yüzlü (`113 MB`) araç dosyası `4` dakika sonunda hâlâ yüklenmemişti.
- **Beş düzenlenebilir yüzey yönteminin ölçümü (`58a1ded`, `docs/editable-surfaces-exploration.md`):**

| Yöntem | Araç Meshindeki En İyi Ölçüm | Sonuç |
|---|---|---|
| Düzlem (mevcut hat) | `0.5 mm` toleransta `%18.8` alan (`0.10`→`25 mm` taramada `%12.7`→`%38.8`) | Yetersiz; organik yüzeyler düzlemsel değil |
| Silindir (yarıçap korumalı) | Tekerlekte `R=1074 mm`, sapma `283 mm` (`567× tol`) → fit yok (korumasız deneme düzlemleri `r≈1e9` sayıp sahte `%26.8` vermişti) | Başarısız |
| Küresel NURBS (`GeomAPI_PointsToBSplineSurface`) | `p95 = 34.7 mm` (`70× tol`) | Başarısız |
| Yama tabanlı NURBS (`K=4`) | Medyan `p95 = 15.6 mm` (`31× tol`) | Başarısız |
| IGES / AP242 tessellated CAD aktarımı | SolidWorks boş grafik gövde / IGES çekirdek çökmesi | Düzenlenebilir değil |

Bu çalışma iki kalıcı tasarım bulgusu üretti: (1) `tol = clamp(2e-4 · diag, 1e-3, 0.5)` formülündeki `0.5 mm` tavanı `8.844 mm` diyagonalli modelde politikayı kendi kuralından `3.54×` sıkılaştırıyordu (gerçek korpusta `12/1.707` parçada `1.28–1.44×`); (2) çıplak alan kapsamı yanıltıcıydı — `5°` birleştirmedeki `72.128` yüz ortalama `3.13` üçgen/yüz içeriyor ve alanın yalnızca `%6.6`'sı `≥50` üçgenli kullanılabilir yüzlerde toplanıyordu.

- **Tanıma değil dikiş ve çöpe atma kusuru (`767b699`, `08b6ec0`, `docs/recognition-vs-seam-findings.md`):**
  `30` parçalık katmanlı atölye örnekleminde (`26` dönüşen, `4` başarısız) aşama süreleri ayrıştırıldığında, `recognising` aşamasının medyan yalnızca `%1.8` pay (`0.02 s` medyan, `0.10 s` maks; 26 parçada toplam `0.9 s` — toplam sürenin `~%0.5`'i) tükettiği; buna karşın `sewing` aşamasının medyan `%28.0`, `p90` `%61.8` ve toplam `115.9 s` harcadığı görüldü. Daha kritik bulgu, dönüşen `26` parçadan **`16`'sında** analitik yüzlerin başarıyla uydurulup `ConversionPipeline.cs:304` noktasındaki ya-hep-ya-hiç geri dönüşüyle tamamen fasete çevrilmesiydi (ör. `Body (12767t)` `%94.2` kapsama ile `12.765` analitik yüz üretip `12.765` fasetle; `Body217-6` `%76.5` kapsama ile yalnızca `4` serbest kenar yüzünden `1.512` fasetle çıkıyordu).
- **İki önemli düzeltme (`08b6ec0`):** İlk rapordaki `164.7 s / 174.9 s` (`%94.2`) oranı yalnızca dönüşen 26 parçayı içeriyordu; tüm `30` parçalık `707.0 s` sürede analitik çıktı `10.2 s` (`%1.4`), çöpe atılan iş `164.7 s` (`%23.3`), tamamen başarısız olan 4 parça `532.1 s` (`%75.3`) tutuyordu. Maliyet modeli (`t = 0.008079 · tris^0.80`) çöpe atmanın tek başına medyan maliyeti yalnızca `1.12×` artırdığını, asıl zaman krizinin `5.000` üçgen üstündeki ölçeklenme ve `1.188.972` üçgenlik (`56.7 MB`) dev parçada `4` dk / `23.6` dk boyunca CLI'nin tek bayt ilerleme basmaması olduğunu ortaya koydu. Aynı gün `.hermes/plans/2026-11-18_230945-meshsmith-program-skeleton.md` ile `P0`–`P5` program iskeleti çıkarıldı.

---

## 2. CLI Canlı Aşama İlerlemesi ve Zamanlama (`5c7a274`..`4d024cf`)

Uzun dönüşümlerde CLI'nin işlem bitene dek tamamen sessiz kalıp donmuş izlenimi vermesi 5 commit ile giderildi:

- `5c7a274` — **`decimating` aşamasının ayrılması:** `ConversionPipeline.cs` içinde `DecimateAbove = 200.000` üzerindeki seyreltme süresi `recognising` yerine ayrı `decimating` zamanlama anahtarına alındı (`TimingsTests.cs`). Masaüstü uygulamadaki sabit `EtaEstimator.Stages` dizisini bozmamak için aşama yalnızca zamanlama sözlüğüne eklendi.
- `04bb8b5` — **Aşama bazlı canlı ilerleme:** `src/Meshsmith.Cli/Program.cs` içindeki `IProgress` geri çağrısı konsola bağlandı; `33.9 s` süren bir dönüşümde ilk çıktı `0.20 s`'de görünür hale geldi (`CliProgressTests.cs`).
- `2072e8b` — **Büyük STL okuma bayt ilerlemesi:** Büyük dosyalar okunurken tüketilen bayt miktarı onda birlik (decile) adımlarla canlı raporlandı.
- `b8f7b1f` — **`--quiet` bayrağı:** Betik ve test akışlarının temiz çıktı alabilmesi için canlı ilerleme satırlarını kapatma seçeneği eklendi.
- `4d024cf` — **Takip tutarlılığı:** `README.md` içindeki Core test sayısı `150` → `154` olarak güncellendi ve `docs/probes/stage_profile.py` betiğine `decimating` anahtarı eklendi.

---

## 3. Teslim Edilen Geometri Metrikleri ve İlk Tel-Topoloji Dikiş Düzeltmeleri (`d0c7b85`..`80f8be2`)

### 3.1 Dürüst Teslimat Metrikleri (`d0c7b85`..`6cf9294`)

Eski `coverage` metriği yalnızca sınıflandırıcının tanıdığı oranı gösterdiğinden `%76.5` tanınıp `%0.0` analitik teslim eden dosyaları gizliyordu. Dört ardışık commit ile raporlama gerçeğe bağlandı:

- `d0c7b85` — `ConversionResult` üzerine üç metrik eklendi ve CLI özetine (`delivered=`, `tris_per_face=`, `usable=`) basıldı:
  - `DeliveredCoverage` (`1 - FacetedTriangles / TriangleCount`): STEP'e gerçekten analitik olarak ulaşan pay.
  - `TrianglesPerFace` (`TriangleCount / FaceCount`): yüz başına düşen girdi üçgeni sayısı (`~1` ise kırıntı/faset).
  - `UsableFaceShare`: en az `16` üçgen toplayan (`PrimitiveClassifier.MinPieceTriangles`) yüzlerdeki alan payı.
- `399207a` ve `8718c10` — Aynı üç metrik `report.json` (`ConversionReport.cs`) ve `part-faces.json` (`FacesDocument.cs`) çıktılarına eklendi.
- `6cf9294` — `DeliveredGeometryReportTests.cs` ile tanımanın yüksek çıkıp teslimatın `%0.0` olabildiği dürüstlük sözleşmesi kalıcı teste bağlandı (`clamp_body0`: `coverage=57.9%`, `delivered=0.0%`).

### 3.2 Tel-Topoloji Kök Nedeni, B1/B2 Düzeltmeleri ve `SurfaceProperties` Tuzağı (`0f0ab88`..`80f8be2`)

`0f0ab88` ile yapılan derinlemesine serbest kenar incelemesi, önceki "sınır mesh köşelerinden kaymış" varsayımını çürüttü (`docs/recognition-vs-seam-findings.md` §7):

- `faces=` satırı geri dönüşte analitik yüzleri değil fasetli katının yüzlerini sayıyordu (`Body217-6`: `51` analitik yüz yerine fasetli `1.116`).
- `Body217-6`'daki `4/4` serbest kenar analitik↔analitik yüzler arasındaydı ve eşleri `sewTol` içindeydi. Suçlu yüzler **`1` üçgenlik bölgelerden** doğmuş, `UvProjector.Project` kapanış noktasını ekleyince `3` farklı 3B nokta üzerinde `4` kenarlı kendine katlanan bir tel (`self-touching wire`) ve kaynak üçgenin **`203×`**'i büyüklüğünde (`0.0166` → `3.371`) bozuk yüz üretmişti.
- İki hedefli düzeltme `ConversionPipeline.cs` içine alındı:
  - `f8ab296` (**B1**): `MinTrianglesForFittedFace = 2` eşiğiyle `1` üçgenlik bölgelerin analitik yüz üretmesi engellendi (`AddFaceted(counted: false)`).
  - `c61c77b` (**B2**): Dikiş başarısız olduğunda tüm gövdeyi çöpe atmak yerine yalnızca serbest kenara sahip suçlu bölgeler fasetlenip suçsuz analitik bölgeler korundu (`FreeEdgeRegions`, kenar uç noktalarının bölge köşe ızgarasına mesafesiyle atama).
- **Ölçülen sonuçlar (`57910bc`, `80f8be2` — bağımsız doğrulama, `Core 162 / App 159`):**

| Parça | Tür (Önce → Sonra) | Faset (Önce → Sonra) | `delivered` (Önce → Sonra) | `tris/face` | `usable` | Serbest Kenar |
|---|---|---|---:|---:|---:|---:|
| `Body217-6` | `faceted_fallback` → `prismatic` | `1.512` → `392` | `%0.0` → **`%74.1`** | `1.35` → `3.71` | `%0.0` → `%91.8` | `4` → `0` |
| `Ø200` tekerlek | `faceted_fallback` → `prismatic` | `1.340` → `572` | `%0.0` → **`%57.3`** | `3.96` → `2.26` | `%0.0` → `%68.6` | `24` → `0` |
| `clamp_body0` | `faceted_fallback` → `faceted_fallback` | `5.076` → `5.076` | `%0.0` → `%0.0` | `1.34` | `%0.0` | `547` → `509` |
| `Body328-1` | `faceted_fallback` → `faceted_fallback` | `7.914` → `7.914` | `%0.0` → `%0.0` | `1.00` | `%0.0` | `231` → `210` |
| `Body18-5` | `faceted_fallback` → `faceted_fallback` | `10.012` → `10.012` | `%0.0` → `%0.0` | `1.00` | `%0.0` | `124` → `128` |
| 3 referans fikstür (`cylinder`/`cone`/`washer`) | `prismatic` | `0` → `0` | `%100.0` → `%100.0` | `341–512` | `%100.0` | `0` → `0` |

`Body217-6` geri dönüş yolundan kurtulduğu için hızlandı (`2.88 s` → `1.78 s`). Tekerlekte hiç `1` üçgenlik bölge olmamasına rağmen B2 `29` bölgeden `27`'sini kurtardı; buna karşılık gerçek bir çatlak korunduğu için sapma `0.060` → `0.151 mm` (`2.30× tol`) olarak şeffafça kayda geçirildi.

- **Kritik OCCT bağlama tuzağının sabitlenmesi (`80f8be2`):** `Occt.NET 7.9.0` içinde `BRepGProp.SurfaceProperties` metodu yanlışlıkla `LinearProperties`'e bağlıdır ve yüz alanı yerine **çevre uzunluğunu** döndürür (`10×5` dikdörtgende `50.0` yerine `30.0000`). Ayrıca `TopoDS_Face.IsSame` dikiş sonrasında geçersizleşir. Bu keşif, sonraki tüm fazlarda alan hesabı için yalnızca `TopoDS_Shape.Area` kullanılmasının önünü açtı.

---

## 4. Blender Remesh Değerlendirmesi, Test C–F Hipotezleri ve Kalite Araştırma Raporu (`ae4ce53`..`f2c8b60`)

Hâlâ `%0.0` analitik teslimat veren `clamp_body0`, `Body328-1` ve `Body18-5` üzerinde spekülasyon yerine kontrollü yanlışlama deneyleri yürütüldü:

- **Blender Remesh Değerlendirmesi (`ae4ce53`, `docs/brainstorm-remesh-before-recognition.md`):**
  *Birleştir → açı-duyarlı seyrelt → yeniden üçgenle* önerisi Blender `5.2.0 LTS` ile 3 deneyde test edildi ve **reddedildi**:
  1. **Mesh sayımı:** Kalan 3 başarısız parçanın tamamı zaten `0` açık kenar ve `0` non-manifold kenar ile kusursuz su sızdırmaz/manifolddu; onarılacak mesh kusuru yoktu.
  2. **QEM seyreltme (`2.000` üçgene indirme):** `Body328-1` (`7.914`→`2.000`) ve `clamp_body0` (`5.076`→`2.004`) üzerinde `delivered` `%0.0` kaldı.
  3. **Blender `DECIMATE`/`DISSOLVE` + `bmesh.ops.triangulate`:** `≥16` üçgenli düzlemsel yama alanı açı arttıkça monoton olarak düştü (`clamp_body0` `%34.8` → `%15.0` @ `30°`; `Body328-1` `%20.3` → `%14.9`).
- **Test C — Köşe Baskınlığı (`bcbaa5e`, `docs/test-c-corner-attribution-result.md`):**
  `IsSame` dikiş sonrası `0/4.909` eşleşme verdiği için topoloji tabanlı (`>3` kenar) v4 probu ile ölçüldü. Sonuç iki farklı kusur mekanizması ortaya çıkardı: `clamp_body0` üzerinde suçlu analitik bölgeler belirgin biçimde keskin köşelerle çevriliydi (medyan sınır dihedrali `73.9°` vs sağlıklı `40.3°`; `≥60°` payı `%70.8` vs `%24.9`), buna karşın `Body328-1`'de hipotez **tersine döndü** (suçlu bölgeler `13.1°` ile yumuşak sınırlar, sağlıklılar `44.8°`).
- **Test D — Tolerans Taraması (`c18c5d6`, `docs/test-d-tolerance-sweep-result.md`):**
  `Body328-1` (`7.914` üçgen, taban tolerans `0.00375 mm`) üzerinde `1×`, `2×`, `4×`, `8×` tolerans gevşetildi. Dört kademenin tamamında `delivered = %0.0` ve `valid = NO` kaldı; üstelik süre **`54.8 s` → `539.2 s` (`9.8×` artış)** ile patladı çünkü gevşeyen dikiş penceresi OCCT'de aday kenar eşleşmelerini katladı.
- **Test E ve F — Sınır İzleme ve Aşırı Sapmalı Bölge Reddi (`2dbc244`, `acf942e`, `docs/test-ef-boundary-and-rejection-result.md`):**
  - **Test E:** `Body328-1`'in `104` analitik bölgesinde `0` katlanan döngü bulundu; en kötü sınır izleme sapması `0.00696 mm` (`1.9× tol`) ve `102/104` bölge tolerans içindeydi.
  - **Test F:** Tolerans aşan `2` bölgeyi fasete atmak `Body328-1`'de serbest kenarları yalnızca `231` → `213` (`%7.8`), kontrol parçası `clamp_body0`'da `3` bölgeyi atmak `544` → `542` (`%0.4`) azalttı.
  - Böylece `Body328-1` için **altı mekanizma** (çözünürlük, mesh kusuru, köşe keskinliği, fit toleransı, sınır döngüsü, birkaç bozuk yüzün dikişi zehirlemesi) tek tek çürütülmüş oldu.
- **Kalite Araştırma Raporu (`f2c8b60`, `docs/quality-research-report.md`):**
  Denenen tüm yöntemler, SolidWorks açma süreleri ve çürütülen altı hipotez tek raporda toplandı; geriye kalan büyük mimari seçenek olarak *yüzeyleri kesiştirip kırpma (fit-then-trim)* tanımlandı.

---

## 5. RAG (Region Adjacency Graph — Fit-Extend-Intersect) Deney Programı (`cd885cc`..`b3b0a41`)

Kalite raporunun işaret ettiği *fit-then-trim* mimarisini sınamak için `.hermes/plans/2026-11-21_153609-rag-fit-extend-intersect.md` planı altında 7 fazlı, mutasyon kapılı bir deney programı yürütüldü (`19` commit, `23` dosyada `2.494` satır ekleme / `8` silme; `src/Meshsmith.Core/Rag/` altında `8` dosya / `1.307` satır; `7` yeni test dosyasında `24` yeni test).

### 5.1 OCCT Bağlama Gerçekleri ve Uygulanan Bileşenler

- **Faz 0 — `GeomAPI_IntSS` sınırları (`cd885cc`, `f0e85e6`, `1c8f012`):** `docs/probes/ints_probe.cs` ve `docs/rag-fit-extend-intersect-findings.md` ile `Occt.NET 7.9.0` bağlamasının `16` ölçülü sınırı belgelendi. `GeomAPI_IntSS` sonsuz yüzeyleri kesiştiriyor (uzatma adımı bedava), simetrik (`0.000e+00`) ve `3.553e-15` radyal hatayla `Geom_BezierCurve` döndürüyordu; çift maliyeti `plane×plane` için `0.003 ms`, `torus×torus` için `184 ms`'ydi. Buna karşılık `BRepBuilderAPI_MakeEdge`'in çift-pcurve yapıcısı yoktu (gövde yine dikilmek zorundaydı) ve `BRepAlgoAPI_Splitter` bu bağlamada `IsDone=False` / `NullReferenceException` vererek kullanılamaz çıktı.
- **`RegionAdjacencyGraph` (`ffe134a`, `f870cf2`):** Analitik bölgelerin paylaşılan sınır kenarlarından komşuluk grafiği kuruldu. `clamp_body0`'daki `639` analitik bölgenin `597`'si 1-üçgenlik kırıntı olduğu için `MinimumRegionTriangles = 2` (`MinTrianglesForFittedFace`) tabanı konuldu (`639` → `206` düğüm, `722` → `144` kenar).
- **`SurfaceIntersector` ve `PairBudget` (`4764ab3`, `c007e09`, `546442f`):** Çift bazlı kesişim ve saat bütçesi eklendi. Ölçüm iki plan varsayımını düzeltti (`c007e09`): `IntSS(cyl, cyl)` kopya değil `x=+20` çemberini iki yarım-yay halinde bölünmüş döndürüyordu ve `Geom_Curve.IsClosed` uçları `4.899e-15` mesafedeki gerçek çemberlerde bile sistematik **yanlış negatif** (`False`, `583` parçanın `88`'inde) veriyordu.
- **`IntersectionClipper` (`b6eed81`):** Sonsuz kesişim eğrileri iki komşu bölgenin `TriangleGrid` geometrisine göre kırpıldı.
- **`PcurvedEdgeBuilder` ve `BuildCurves3d` sapma tuzağı (`56daeab`, `7166ca1`, `40a1651`, `e0f6549`):**
  - `GeomProjLib.Curve2d` tam eğri aralığını döndürdüğü ve `Geom2d_TrimmedCurve` sarmalayıcısı etkisiz olduğu için kırpmanın `BRepBuilderAPI_MakeEdge(pcurve, surface, p1, p2)` sayısal argümanlarıyla taşınması gerektiği kanıtlandı (`7166ca1`).
  - **Fact 12a (`40a1651`, `e0f6549`):** `BRepLib.BuildCurves3d`'nin varsayılan aşırı yüklemesi 3B eğriyi pcurve üzerinden **`1.475e-6`** hatayla yaklaştırıyordu — hedeflenen `1e-7` dikişten `15×` daha gevşek. `PcurvedEdgeBuilder.CurveTolerance = 1e-9` ile hata `5.891e-10`'a indirildi.
- **`RagFaceAssembler` (`13ec02b`) ve `RagBody` (`c3f5ac4`):** Saf kesişim eğrilerinden oluşan gövde **`1e-7`** dikiş toleransında `FreeEdges == 0`, bant alanı `1256.6371` (gerçek `1256.637061`) ve hacim `12566.3706` (gerçek `12566.370614`) ile kusursuz kapandı.
- **`RagBuilder`, boru hattı ve `--rag` bayrağı (`b30bfd7`, `c2ea9d8`, `3550bab`):** Bütçe çift yerine bölge sayımına çevrildi, derece-0 (komşusuz) düğümler atlandı ve sıkı dikiş yalnızca tüm analitik bölgeler toplandığında etkinleşecek şekilde korundu (kısmi RAG gövdesini `1e-7` ile dikmek `136` serbest kenar üretip teslimatı `%75`→`%0` bozuyordu).

### 5.2 Faz 7 Ölçümü ve Post-Mortem (`3550bab`..`b3b0a41`)

`docs/rag-phase7-measurement.md` ve `docs/rag-attempt-postmortem.md` sonuçları acımasız bir netlikle kayda geçirildi: **RAG programı, bir kalite programı olarak başarısız oldu ve `RagTrim = false` (varsayılan kapalı, yalnızca `--rag` ile erişilebilir) olarak bırakıldı.**

| Parça | Mod | Yüz | Geçerli | Sapma | `delivered` | Süre |
|---|---|---:|---|---:|---:|---:|
| `washer` | taban / `--rag` | `4` / `4` | `True` / `True` | `0.002257` → `0.002006` (`-%11`) | `%100.0` / `%100.0` | `1.78 s` → `1.06 s` |
| `cylinder` | taban / `--rag` | `3` / `3` | `True` / `True` | `0.001506` → `0.001339` (`-%11`) | `%100.0` / `%100.0` | `0.76 s` → `0.83 s` |
| `cone` | taban / `--rag` | `3` / `3` | `True` / `True` | `0.002259` / `0.002259` | `%100.0` / `%100.0` | `1.88 s` → `1.93 s` |
| `cube_10` | taban / `--rag` | `6` / `6` | `True` / `True` | `0.000000` / `0.000000` | `%100.0` / `%100.0` | `0.58 s` → **`6.53 s`** (`11.3×`) |
| `clamp_body0` | taban / `--rag` | `3.788` / `3.788` | `True` / `True` | `0.015130` / `0.015130` | **`%0.0` / `%0.0`** | `41.65 s` → **`57.19 s`** (`1.37×`) |

- **Başarısızlık nedenleri:** `clamp_body0` RAG öncesinde yüzey alanının yalnızca `%47.5`'ini analitik olarak tanıyabiliyordu (`206` düğüm). Bu `206` düğümün `56`'sının `0`, `75`'inin ise yalnızca `1` analitik komşusu vardı; sınırsız koşuda `163 s` harcayarak yalnızca `11/206` bölge (`5.000 ms` bütçede `1/206`) toplanabildi.
- **Süreç kazanımı:** Planın `7` yanlış varsayımı derleme/çalıştırma ile düzeltildi; mutasyon kapıları `5` fazın `3`'ünde gerçek test zafiyeti yakaladı. Son doğrulanan kapı (`b3b0a41`): **`Meshsmith.Core.Tests` `186/186`, `Meshsmith.App.Tests` `159/159`**.

---

## 6. 1.707 Parçalık Korpus Taraması ve Danışman Brifingi (`d3ba4e7`..`2dc737c`)

RAG post-mortem'i tek bir `clamp_body0` parçasına dayanarak büyük kararlar almanın hatasını vurguladı ve `C:\Users\Berke\Desktop\Lastik Solid` altındaki tüm **`1.707`** gerçek STL parçası iki aşamada tarandı (`docs/corpus-sweep-recognition-ceiling.md`):

### 6.1 Pass 1 — Tüm Korpus Tanıma Tavanı (`d3ba4e7`)

`tools/sweep/RecognitionSweep.cs`, OCCT'ye hiç dokunmayan `StlReader → MeshWelder → PrimitiveClassifier → RegionAdjacencyGraph` hattını `16` çekirdekte paralel çalıştırarak `1.707` parçanın tamamını yalnızca **`32` saniyede** alan bazlı sınıflandırdı:

| Alan Kapsama Bandı | Parça Sayısı | Korpus Payı | Medyan İzolasyon Oranı (`0` veya `1` analitik komşu) |
|---|---:|---:|---:|
| **`< %60`** | **`810`** | **`%47.5`** | **`0.667`** |
| `%60–80` | `398` | `%23.3` | `0.250` |
| `≥ %80` | `499` | `%29.2` | `0.136` |

- Dağılım: `p10 = %13.1`, `p25 = %27.9`, **medyan (`p50`) = `%62.7`**, `p75 = %84.6`, `p90 = %96.5`, ortalama = `%56.5`.
- Kırıntı analizi: Kırıntılar düğüm sayısının medyan `%50.0`'sini oluştursa da alan payı medyan yalnızca **`%0.39`** (`0.0039`) çıktı; yani düşük kapsamanın sebebi kırıntılar değil tanımanın yarıda kalmasıydı.
- RAG'ın hitap edebileceği kuramsal üst sınır (`kapsama ≥ %80` ve `izolasyon < 0.5`): `278 / 1.707` (**`%16.3`**).

### 6.2 Pass 2 — Yüksek Kapsamalı 25 Parçada Teslimat Kaybı (`3da8743`)

Yüksek kapsamalı üçte birlik dilimden (`area_coverage ≥ 0.85`, `nodes ≥ 6`, `400–3.000` üçgen) seçilen `25` gerçek parça `tools/rag-sweep-pass2.py` ile CLI'dan geçirildi:

- `14/25` parça tanıdığını teslim ederken **`8/25` parça `%0.0`'a çöktü** (`3/25` ara değer); medyan tanıma **`%97.6`** iken medyan teslimat **`%33.6`**'da kaldı (ortalama kayıp `34.5` puan).
- İki ayrık çökme sınıfı saptandı:
  1. **Karışık sınır dikişi (`Body11-1..6`):** `%97.6` tanınan gövdede `76` serbest kenar kaldı ve ya-hep-ya-hiç kuralı tüm analitik yüzleri sildi (`--rag` bu parçada yalnızca `2/35` bölge toplayıp aynı `76` serbest kenarda kaldı).
  2. **Bozuk girdi (`Body35-1`, `Body35-2`):** `10` non-manifold kenar nedeniyle onarıma rağmen `valid=False` oldu.

### 6.3 Danışman Brifingi (`2dc737c`)

`docs/consultant-briefing.md` içinde `Body11-1.STL` (`992` üçgen, `59` bölge, `%97.58` tanınan alan) uçtan uca ölçüldü: `35` analitik yüz kurulmuş, `76` serbest kenar `0.05`–`0.20` dikiş toleranslarında değişmemiş, suçlu `18/59` bölgeyi fasetleyen kurtarma adımı serbest kenarları `76` → `48` (`-%37`) düşürerek yüzeyin **`%72.6`'sını** (`720/992` üçgen) analitik olarak kurtarmıştı; ancak `ConversionPipeline.cs:396` satırındaki `if (attempt.IsValid && attempt.FreeEdges == 0)` koşulu hepsini çöpe atıyordu. Bu bulgu, bir sonraki ADR kararının doğrudan dayanağı oldu.

---

## 7. Açık Analitik Kabuklar (ADR Phase A–D) ve Kritik B-Rep Düzeltmeleri (`0d69c64`..`8de0114`)

Onaylanan mimari karar (`.hermes/plans/2026-11-22_001407-adr-phase-a-open-shells.md`, sonuç raporu `docs/adr-open-shells-phase-abc.md`) doğrultusunda önce açık analitik kabuk altyapısı kuruldu, ardından bu altyapının görünür kıldığı kök B-Rep kusurları çözüldü.

### 7.1 ADR Phase A–C: Açık Kabuk Dışa Aktarımı, Alan Doğrulaması ve Güvenlik Kapısı (`0d69c64`..`0982227`)

- `0d69c64` — `SolidVerdict.Decide` 5 argümanlı aşırı yüklemesiyle `RequireClosedSolid = false` durumunda açık analitik kabukları kabul edebilir hale getirildi (`OpenShellPolicyTests`).
- `f55a203` — `StepExporter.WriteSurfaceModel`, açık gövdeleri sahte `MANIFOLD_SOLID_BREP` yerine dürüst **`SHELL_BASED_SURFACE_MODEL`** / **`OPEN_SHELL`** olarak yazmaya başladı (`425` yüzlü gerçek gövdede `425/425` yüz korundu, alan farkı `%0.0001`; `OpenShellExportTests`).
- `47491fc` — `ArtifactVerifier.VerifySurfaceModel`: açık gövdelerde hacim geri okumada işaret değiştirdiği için (`+10015.24` → `-11575.65`) doğrulama `TopoDS_Shape.Area` tabanlı yüzey alanına geçirildi (`OpenShellVerifyTests`).
- `dfc7046` — `ConversionOptions.RequireClosedSolid`, `ConversionResult.{IsOpenShell, FreeEdges, Accepted}` ve **`ConversionPipeline.AreaIsSane`** (`bodyArea ≤ 1.5 × meshArea`) eklendi (`Core 199/199`, `App 159/159`).
  - **Kritik yakalama:** Güvenlik kapısı olmasaydı `Body11-1` `%71.4` teslimatla geçecek gibi görünüyordu; ancak ölçüm gövde alanının gerçek mesh alanının **`5.74×`**'i olduğunu (`7.811,91` vs `1.360,06 mm²`, tek bir yüzün `1.869,06 mm²`, sapmanın `0.262 mm` = `44× tol`) kanıtladı. Kapı bozuk çıktıyı reddetti ve Gate 1'i bilinçli olarak durdurdu.
- `0982227` — `admittedOpenShell` kararının fasetli yeniden dikiş sonrasına alınması ve `closed: !admittedOpenShell` düzeltmesiyle `SyntheticMeshes.R2Drum` gibi açık girdilerin geçerli fasetli katıları yanlış açık-kabuk etiketinden kurtarıldı.

### 7.2 Refleks Yay, Bölge-Birleşim Köşesi ve Native AV Çökmesi Düzeltmeleri (`1f84cf8`..`f93c383`)

- **`1f84cf8` — Refleks yay sarma ve kırpma kaybı (`ReflexArcTests`):** `5.74×` alan şişmesinin arkasında birbirini maskeleyen iki hata bulundu:
  1. `CurveFitter2d.TryCircle`, açı sarımında `if (a1 <= a0) a1 += 2*PI` ile her zaman pozitif tarama yaparak `34.1°` (`10.547 mm`) yerine **`325.9°` (`100.942 mm`, `9.6×`)** refleks yayı çiziyordu.
  2. `FaceBuilder.BuildWire`, `MakeEdge(pcurve, surface, v1, v2)` aşırı yüklemesini kullandığı için hesaplanan parametre kırpmasını siliyordu.
  - Açıların sınır boyunca açılması ve 6 argümanlı `MakeEdge(pcurve, surface, v1, v2, first, last)` kullanımıyla `Body11-1` gövde alanı `7.811,92` (`5.74×`) → **`1.373,90 mm²` (`1.0102×`)**, serbest kenar `76` → `24` oldu.
- **`01a82db` — Kırıntı filtresinin geri çekilmesi:** Bir ara deneyde raporlanan `%78.2` kırıntı filtresi sonucu yeniden üretilemediği, `delivered` değerini `%0.0`'dan oynatmadığı ve ikinci şans test sözleşmelerini bozduğu için resmen geri çekildi.
- **`ce2bb25` — Bölge-birleşim köşe bölmesi (`RegionJunctionCornerTests`):** Kalan `24` serbest kenar incelendiğinde uç noktaların `0.0001–0.0002 mm` içinde örtüştüğü, orta noktaların ise **`0.2627 mm`** açıldığı görüldü. Kök neden: pah eğrisi ile düz kenarın **`11.5°`** açıyla birleşip `CurveFitter2d`'nin `20°` köşe eşiğinin altında kalması ve tek çember (`r=17.744 mm`, sagitta `0.2626 mm`) olarak uydurulmasıydı. `BoundaryLoops.ExtractWithCorners` komşu bölge değişim noktalarını (`prevNbReg != nextNbReg`) `forcedCorners` olarak işaretleyip döngüyü bu düğümden başlatınca:
  - **`Body11-1.STL`:** serbest kenar `24` → **`0`**, yüz `638` → **`71`**, `delivered` `%0.0` → **`%96.4`**, `usable` `%98.4`, alan `1.360,74` (`1.0005×`), `valid=True`, `watertight=True`, `artifact=verified`, `0` uyarı, `1.37 s` (açık kabuğa bile gerek kalmadan geçerli kapalı katı).
  - **25 parçalık korpus:** medyan teslimat **`%33.6` → `%95.4`** (ortalama `%43.2` → `%69.9`, sıfıra çöken parça `9` → `2`, çökme `1` → `0`).
- **`f93c383` — Native `0xC0000005` AV çökmesinin giderilmesi:** `BRepBuilderAPI_Sewing`'in böldüğü kenarlar pcurve taşıyıp boş 3B eğri tutabildiği için `ShapeUpgrade_UnifySameDomain.Build()` yerel bellek ihlali (`AccessViolationException`) fırlatıyordu. `SolidBuilder.Sew` içinde `UnifySameDomain.Build()` hemen öncesine `BRepLib.BuildCurves3d(shape)` eklenerek `Body308-1.STL` ve `Body374-1.STL`'deki native çökmeler tamamen giderildi.

### 7.3 ADR Phase D — CLI, Girdi Sınıflandırması ve WPF Arayüzü (`f335e6e`..`8de0114`)

- `f335e6e` — CLI'ya `--strict-solid` bayrağı, dürüst `watertight=`, `free_edges=`, `open_shell=`, `accepted=` satırı ve çıkış kodunun `Accepted` değerine bağlanması eklendi (`CliOpenShellTests`).
- `570e39d` — Non-manifold girdiler jenerik dikiş hatası yerine açık **`INPUT DEFECT`** olarak sınıflandırıldı (`NonManifoldTriageTests`; `Body35-1` üzerinde doğrulandı).
- `6c57527` — WPF arayüzünde `MainViewModel.IsValid` alanı `Accepted` sonucuna bağlandı; kabul edilen açık kabuklar `NOT VALID` yerine **`OPEN SHELL (N FREE EDGES)`** olarak gösterildi (`OpenShellValidityTests`).
- `8de0114` — Gates 1–4 geçişleri belgelendi (`Core 207/207`, `App 160/160`, Gate 5 manuel SolidWorks doğrulaması bekliyor).

---

## 8. Performans, Ölçek, Ekstrüzyon/Radyus Kurtarma ve Sürüm `0.1.6` (`a6d94e7`..`e6a213f`)

`2026-11-28` tarihli son dört mühendislik commiti, gerçek dünya parçalarındaki kalan ölçek, hız ve CAD profil tanıma sorunlarını çözerek `0.1.6` sürümünü hazırladı (`CHANGELOG.md`):

- `a6d94e7` — **Ekvatoral küre çerçeveleme ve açık kabuk STEP geri dönüşü (`OpenShellStepFallbackTests`):**
  - `SurfaceFactory.Create(prim, patchNormal)` açık `SpherePrimitive` yamalarını kutupsal tekillik (`v = ±π/2`) yerine ekvator (`v = 0`) üzerine hizaladı.
  - Bölge bazlı `RegionAreaIsSane` koruması eklendi ve açık kabuk STEP geri okumasında `Mismatch` oluşursa otomatik olarak kesin fasetli katıya geri dönülmesi sağlandı (`clamp.stl`: `rc=5` → `rc=0`, `valid=True`).
- `8b06cfd` — **Ön-dikilmiş fasetli kabuklar, hızlı dikiş yolları ve küçük birim ölçeklemesi (`SewingPerformanceAndScaleTests`):**
  - `FacetedBuilder.BuildShells` fasetli üçgenler arasında ortak köşe ve manifold kenarları önceden dikerek kabuk oluşturdu; `SolidBuilder.TryBuildFromClosedShells` tüm kabuklar zaten kapalıysa `BRepBuilderAPI_Sewing`'i tamamen atladı.
  - `UnifyFaceLimit = 10_000`, yavaş dikiş geri çekilmesi (`1× > 3.0 s` ise `{2×, 4×}` ve ilerlemesiz erken durdurma), `FreeEdgeRegions` içinde `O(E)` `TopTools_IndexedMapOfShape`, tek bileşenli gövdede gereksiz kurtarma atlama ve kurtarma dikişinin yeniden kullanımı eklendi.
  - Tolerans alt sınırı `1e-3`'ten **`1e-7`**'ye indirildi (`diag >= 5.0` parçalar etkilenmeden metre birimli ve mikro detaylı modeller korundu).
- `7b3ec95` — **Bölünmemiş CAD duvar ve radyus kurtarma (`CadExtrusionRecognitionTests`):**
  - `PrimitiveClassifier.SecondChance` artık `1.0°` dihedral açıyla bölünmemiş büyük düzlemsel CAD duvarlarını (ortalama üçgen alanı mesh ortalamasının `≥ 3×`'i olan `2..15` üçgenlik yamalar) kurtarıyor, teğet köprüleri koparıp bitişik radyus şeritlerini `25°` ile temiz silindir/koni olarak uyduruyor.
  - `BoundaryLoops` içine fasetli bölgelerle komşu dikişleri bölme eklendi (`regionIsFaceted`).
- `286939f` — **Karışık tel yönü, kaba ekstrüzyon radyusları ve kapalı kabuk geçersiz-yüz kurtarması:**
  - `FaceBuilder.Orient`, `BRepTools_WireExplorer` + `BRep_Tool.CurveOnSurface` ile gerçek 2B pcurve sarım yönünü ölçüp `BRepCheck_Analyzer` geçerli delik yönünü seçmeye başladı (`Body110-1.STL` `%80.4` teslimat, `valid=True`, `116` yüz).
  - `Fitters.RefineCylinderCrossSection` (2B Kasa kesit iyileştirmesi) uzun ekstrüzyonlardaki kaba `3–5` segmentli radyusları iyileştirdi; dar radyuslarda silindir tercihi, bağlantı bölünmesinde düzlem yeniden uydurma, düzlemsel kapaklar için yerel `uvTol` sıkılaştırması ve `regionIsFaceted` bölmesinin `PlanePrimitive` ile sınırlandırılması eklendi.
  - `RegionAreaIsSane` tavanı `BuildPeriodicBand` şeritleri için `4.0×`'e çekildi; `free_edges=0` olup `BRepCheck_Analyzer`'dan kalan kapalı kabuklar için `InvalidFaceRegions` kurtarması eklendi (`Poşet Taşıma\Model.stl`: `%4.5` → **`%37.8`** teslimat, `valid=True`).

### Sürüm `0.1.6` Ölçülen Sonuçları ve Paket Doğrulaması (`ddd8a8c`, `a47cfc5`, `e6a213f`)

| Ölçüm Kümesi / Parça | Önce | `0.1.6` Sonrası |
|---|---|---|
| `Parça 205 - 45x45 Al Sigma Profile.STL` (`5.004` üçgen, `1.000 mm`) | `52.2 s`, `%1.7` teslimat | **`5.8 s` (`9×` hızlı)**, **`%81.3`** teslimat, `658` yüz, `valid=True`, `artifact=verified` |
| 20 gerçek STL kümesi (`90 s` zaman aşımı) | `6/20` tamamlandı (`rc=0`, `accepted=True`) | **`11/20`** (`Poşet Mandalı` `151.242` üçgen: zaman aşımı → `40.4 s`, **`%83.8`**; `obj_3_Body3`: `23.1 s`→`7.4 s`, `%48.4`→`%70.7`; `merih.stl`: `87.6 s rc=5`→`33.6 s rc=0`, `%83.6` açık kabuk) |
| 25 parçalık korpus (`hi25.txt`) | `38.95 s`, `21/25` geçerli katı | **`27.69 s`**, **`23/25`** geçerli katı, medyan teslimat **`%95.4`**, `0` çökme |
| Test Takımı | `Core 154` / `App 159` (`0.1.5`) | **`Core 223/223`** / **`App 160/160`** (`0` hata) |

`ddd8a8c`, `a47cfc5` ve `e6a213f` ile sürüm `0.1.6`'ya yükseltildi, `CHANGELOG.md` ilk kez depoya eklendi ve `Meshsmith-0.1.6-win-x64.zip` (`169.096.990` bayt, `SHA-256: 99D2F2FF51A423A1755F73FA48449FF97FC41E0D461EC4345E98476EB6A526C6`) temiz zip açılımından `--selftest` ve WPF/Worker `--shot` (`0` binding hatası) ile doğrulandı.

---

## Kazanımlar ve Çıkarılan Dersler

1. **Dürüst metrik her şeyden önce gelir:** `recon_coverage` yerine `delivered_coverage`, `tris_per_face`, `usable_face_share` ve alan oranı güvenlik kapıları (`AreaIsSane`, `RegionAreaIsSane`) gelmeseydi, `5.74×` şişmiş yüzler ve `%94.2` tanınıp `%0` teslim edilen çıktılar "başarı" sanılmaya devam edecekti.
2. **Montaj (assembly) tanıma tavanını aşamaz:** RAG programı `1e-7` toleransta kusursuz kesişim gövdeleri üretmeyi başardı; ancak `1.707` parçalık korpus taraması korpusun `%47.5`'inin `<%60` tanıma tavanında takılıp adalara bölündüğünü gösterdi. Büyük bir mimari yatırımı yapmadan önce tüm korpusun tavanını ölçmek zorunludur.
3. **Çoğu "dikiş" hatası aslında tel-topoloji ve yay-kırpma kusurudur:** Toleransı gevşetmek `Body328-1`'de `%0.0` kazanç karşılığında `9.8×` süre patlaması üretirken, refleks yay açılımı (`1f84cf8`) ve bölge-birleşim köşe bölmesi (`ce2bb25`) tek başına 25 parçalık korpus medyanını **`%33.6` → `%95.4`** sıçrattı.
4. **Üçüncü parti OCCT bağlama varsayımları mutlaka kodla ölçülmelidir:** Bu fazda belgelenen tuzaklar — `BRepGProp.SurfaceProperties`'in çevre döndürmesi, `TopoDS_Face.IsSame`'in dikiş sonrası bozulması, `Geom_Curve.IsClosed` yanlış negatifleri, `BRepLib.BuildCurves3d` varsayılan `1.475e-6` sapması, `MakeEdge` 6 argümanlı kırpma zorunluluğu ve `ShapeUpgrade_UnifySameDomain` öncesi `BuildCurves3d` gerekliliği — projenin en değerli kalıcı mühendislik bilgi tabanı haline geldi.
5. **Olumsuz deneyler ve geri çekmeler kayıt altında tutulduğunda para kazandırır:** Blender remesh'in reddi, Test C–F ile altı hipotezin elenmesi, RAG post-mortem'i ve `%78.2` kırıntı filtresi sonucunun açıkça geri çekilmesi (`01a82db`), sonraki geliştirme dalgalarının çıkmaz yollara yeniden girmesini engelledi.
6. **Mutasyon kapılı testler gerçek test kusurlarını yakalar:** RAG fazlarında her aşamaya uygulanan mutasyon kapıları `5` fazın `3`'ünde kodu değil testin kendi kör noktasını yakaladı; aynı disiplin ADR ve `0.1.6` kapılarında da korundu.
