# Faz 10 — Wave 2: Auto v2 (`MeshDnaProfiler`), Tarama-Duyarlı Prismatic v2, Radyus/Harmanlama Köprüleme, Küme Kurtarma ve Gerçek Hibrit Mod

| Alan | Değer |
| :--- | :--- |
| **Tarih** | `2026-12-27` |
| **Commit Aralığı** | Çalışma dizini geliştirmesi (Wave 2; Faz 9 / Wave 1 çalışma ağacı üzerine eklendi, henüz commit edilmedi; taban `HEAD`: `8cfcabf`) |
| **Sürüm** | `0.3.0-dev` (Wave 2 — Tarama-Duyarlı Prismatic v2, Radyus Köprüleme & Hibrit Yüzeyleme) |
| **Kanıt Kaynakları** | `src/Meshsmith.Core/Freeform/MeshDnaProfile.cs`, `MeshDnaProfiler.cs`, `MeshModeClassifier.cs`, `src/Meshsmith.Core/Fit/ScanAwarePrismaticPreprocessor.cs`, `FilletBridgeRecognizer.cs`, `AxialConstraintRecognizer.cs`, `src/Meshsmith.Core/Seg/FastRansacSegmenter.cs`, `src/Meshsmith.Core/Brep/ClusterSalvage.cs`, `src/Meshsmith.Core/Hybrid/HybridSurfacingEngine.cs`, `src/Meshsmith.Core/Report/MetrologyReportWriter.cs`, `src/Meshsmith.Core/Pipeline/ConversionOptions.cs`, `ConversionResult.cs`, `ConversionPipeline.cs`, `src/Meshsmith.Cli/Program.cs`, `src/Meshsmith.Worker/Program.cs`, `src/Meshsmith.App/*`, `tests/Meshsmith.Core.Tests/MeshDnaProfilerTests.cs`, `ScanAwarePrismaticAndFastRansacTests.cs`, `FilletBridgeAndClusterSalvageTests.cs`, `FlagPoleHybridScanTests.cs`, `HybridSurfacingTests.cs`, `Wave2CliTests.cs`, `tests/Meshsmith.App.Tests/Wave2UiWiringTests.cs` |

---

## Özet

**Wave 2 (Faz 10)**, Meshsmith'in mekanik tarama ve karma (yarı prizmatik / yarı organik) mühendislik parçalarındaki yüzeyleme kapasitesini bir üst sınıfa taşır. Önceki ikili (`Prismatic` / `Freeform`) ayrımını üç yollu akıllı yönlendirmeye ve gerçek bir **`Hybrid`** moduna genişletirken, temiz CAD ağlarında sıfır ek yük ve geriye dönük tam protokol uyumluluğu korur:

1. **Auto v2 (`MeshDnaProfiler` & 3 Yollu Yönlendirme):** `32.000` üçgene kadar tam topoloji, üzerinde Complete-Star uzamsal hücre katmanlaması ile `1M+` üçgenli taramaları **`< 0.5 s`** içinde profilleyerek **`Prismatic`**, **`Hybrid`** ve **`Freeform`** arasında karar verir; gürültü genliğini (`EstimatedNoiseMm`) ve tahmini analitik payı (`EstimatedAnalyticShare`) raporlar.
2. **Tarama-Duyarlı Prismatic v2 (`ScanAwarePrismaticPreprocessor` & `FastRansacSegmenter`):** Gürültülü mekanik taramalarda otomatik devreye giren (temiz CAD ağlarında sıfır ek yükle atlanan; `--scan-aware` / `--no-scan-aware` ile zorlanabilen) kıvrım-kilitli bilateral normal yumuşatma, sınır-kilitli tepe tümleştirmesi, özellik koruyucu desimasyon, gürültüye uyarlanan tolerans ve Schnabel tarzı yerel `CentroidGrid` hızlandırmalı normal-güdümlü hızlı RANSAC.
3. **Radyus/Harmanlama Köprüleme, Eksenel Kısıtlar ve Küme Bazlı Dikiş Kurtarma (`FilletBridgeRecognizer`, `AxialConstraintRecognizer`, `ClusterSalvage`):** Analitik yüzler arasındaki dar fasetli geçiş şeritlerini kesin **silindir/torus radyus** veya düzgün **C² NURBS harmanlama** şeritlerine dönüştürür; dönel/ekstrüzyon parçalarında ortak eksenleri monoton olarak oturtur ve dikiş sonrası açık kenar kümelerini minimum suçlu kümesiyle kurtarır.
4. **Gerçek `Hybrid` Modu (`HybridSurfacingEngine`), 4 Modlu WPF Arayüzü ve IPC/CLI Kablolaması:** `ConversionMode.Hybrid` (`3` tel sırası korunarak), CLI `--mode prismatic|freeform|hybrid|auto` + `--scan-aware` / `--no-scan-aware`, Worker IPC `"Hybrid"` çözünürlüğü, WPF 4 modlu seçici (`Prismatic` / `Freeform` / `Hybrid` / `Auto`), Ayarlar diyaloğunda 3 durumlu Tarama-Duyarlı seçici ve Denetçide birleşik Analitik + NURBS `FaceMix` / `HYBRID` & `SCAN-AWARE` rozetleri.

---

## Tamamlanan Bileşenler

### 1. Auto v2 — `MeshDnaProfiler` ve 3 Yollu Mod Yönlendirme
- **`src/Meshsmith.Core/Freeform/MeshDnaProfile.cs` & `MeshDnaProfiler.cs`:** `32k` üçgen altı ağlarda tam topoloji, `32k` üstünde sabit tohumlu Complete-Star uzamsal ızgara örneklemesiyle (`1M+` üçgende `< 0.5 s`) gürültü genliği (`EstimatedNoiseMm`), gürültü oranı (`NoiseRatio`), analitik pay (`EstimatedAnalyticShare`), çift eğrilikli pürüzsüz pay, ince duvar adaylığı ve manifold sağlık göstergelerini hesaplar.
- **`src/Meshsmith.Core/Freeform/MeshModeClassifier.cs`:** `MeshDnaProfiler` profilini kullanarak `ConversionMode.Auto` isteklerini deterministik olarak `Prismatic`, `Hybrid` veya `Freeform` yoluna yönlendirir; kapalı mekanik ağlarda ön-sınıflanmış bölgeleri boru hattına aktarır.

### 2. Tarama-Duyarlı Prismatic v2 — `ScanAwarePrismaticPreprocessor` & `FastRansacSegmenter`
- **`src/Meshsmith.Core/Fit/ScanAwarePrismaticPreprocessor.cs`:** `ScanAwarePrismatic` seçeneği `null` (varsayılan) iken yalnızca `MeshDnaProfile.IsNoisyScan == true` olduğunda çalışır, temiz CAD modellerini hiç dokunmadan geçer. Etkinleştiğinde isteğe bağlı özellik-koruyucu desimasyon, kıvrım açısına kilitli bilateral normal yumuşatma, sınır-kilitli hafif tepe tümleştirmesi ve gürültüyle ölçeklenen uyarlanabilir uydurma toleransı uygular.
- **`src/Meshsmith.Core/Seg/FastRansacSegmenter.cs`:** Gürültülü/parçalı taramalarda taşma tabanlı bölge büyütmenin böldüğü düzlem, iç/dış silindir, koni, küre ve torus yüzeylerini sabit tohumlu `xorshift64*` ve `CentroidGrid` üzerinde normal-güdümlü hipotezler + `k·sigma` aykırı kırpma ile deterministik biçimde kurtarır.

### 3. Radyus Köprüleme, Eksenel Kısıtlar ve Küme Bazlı Dikiş Kurtarma
- **`src/Meshsmith.Core/Fit/FilletBridgeRecognizer.cs`:** İki farklı analitik yüzey arasında kalan dar fasetli geçiş şeritlerini analiz ederek kesin silindirik radyus (`Cylinder`), toroidal radyus (`Torus`) veya değişken yarıçaplı düzgün **C² NURBS** harmanlama şeritlerine (`BlendStripPrimitive` / `BlendStripsBridged`) yükseltir.
- **`src/Meshsmith.Core/Fit/AxialConstraintRecognizer.cs`:** Tornalanmış/dişli/flanşlı parçalarda ortak dönme eksenlerini ve prizmatik profillerde baskın ekstrüzyon eksenlerini tanır; etkilenen tüm bölgelerin maksimum sapmasını `<= fitTolerance` altında tutan kesin monoton eksen/eşeksen oturtması uygular.
- **`src/Meshsmith.Core/Brep/ClusterSalvage.cs`:** Dikiş sonrası kalan serbest kenarları bağlantılı dikiş kümelerine ayırır, her serbest kenarı yalnızca sınır kenarı çakışan analitik bölgelere atar ve tüm bölgeyi fasetlemek yerine monoton kabul kapısı altında en küçük suçlu alt kümesini arar.

### 4. Gerçek `Hybrid` Yüzeyleme Motoru (`HybridSurfacingEngine`) ve Sözleşmeler
- **`ConversionMode` & `ConversionOptions` & `ConversionResult`:** `ConversionMode` tel sıraları geriye dönük uyumlu biçimde sabitlendi (`Prismatic = 0`, `Freeform = 1`, `Auto = 2`, `Hybrid = 3`). `ConversionOptions` üzerine `ScanAwarePrismatic` (`bool?`), `EnableFilletBridging` (`bool`) ve `EnableClusterSalvage` (`bool`); `ConversionResult` üzerine `ScanAwareApplied`, `EstimatedNoiseMm`, `EstimatedAnalyticShare`, `NurbsFaceCount`, `AnalyticFaceCount` ve `BlendStripsBridged` eklendi.
- **`src/Meshsmith.Core/Hybrid/HybridSurfacingEngine.cs`:** `lock (NativeLoader.OcctGate)` altında 3 aşamalı gerçek hibrit motor — Aşama 1: yapısal analitik çekirdek kilidi (düzlem, silindir, koni, torus, küre) ve saf-analitik (`>= %98`) / sıfır-analitik (`< %3`) delegeleme; Aşama 2: organik kalan bölgelerde sınır-kısıtlı C² NURBS yamaları (`InstantMeshes` + `MotorcyclePatchPacker` + `FairNurbsSurfaceFitter`); Aşama 3: C² dikiş eğrileri üzerinde analitik yüzlerin cerrahi yeniden kırpılması ve birleşik katı/açık kabuk dikişi. `MetrologyReportWriter` üzerinde `HYBRID (Analytic + NURBS)` rozetleri ve karma yüzey dağılımı desteklenir.

### 5. CLI, Worker IPC ve 4 Modlu WPF Arayüzü
- **CLI (`src/Meshsmith.Cli/Program.cs`):** `--mode prismatic|freeform|hybrid|auto`, `--scan-aware`, `--no-scan-aware` eklendi; mevcut tüm `stdout` satırları ve çıkış kodları korunurken `hybrid` çıktılarında `mode=hybrid analytic_faces=... nurbs_faces=... med_dev=... p95_dev=...`, tarama-duyarlı çalışmalarda `scan_aware=true` (+ `noise_mm=...`) ve harmanlama şeritlerinde `blend_strips=...` satırları `InvariantCulture` ile yazdırılır.
- **Worker IPC (`src/Meshsmith.Worker/Program.cs`, `WorkerConversionService.cs`):** `--mode hybrid` ve `--scan-aware true|false|auto` bayrakları işçi süreç ve isimli boru hattında tam desteklenir; `ResolvedMode` alanı `"Hybrid"` değerini canlı ilerleme ve sonuç paketlerinde taşır.
- **WPF Arayüzü (`AppSettings`, `ConversionService`, `MainViewModel`, `SettingsViewModel`, `FaceMix`, `SourcePanel.xaml`, `SettingsDialog.xaml`, `InspectorPanel.xaml`):**
  - `SourcePanel` üzerindeki yüzeyleme modu seçicisi **`Prismatic` / `Freeform` / `Hybrid` / `Auto`** 4 modlu yapıya yükseltildi (`ShowFreeformOptions`: `Prismatic` için gizli, `Freeform`/`Hybrid`/`Auto` için açık); prizmatik/hibrit seçenekleri altına `Scan-aware cleanup (force)` hızlı anahtarı eklendi.
  - `SettingsDialog` içine 3 durumlu **Scan-Aware Prismatic** (`Auto (recommended)` / `Always On` / `Off`) ayarı eklendi ve `AppSettings` JSON kalıcılığında `null`/`true`/`false` ile tel sıraları (`0..3`) doğrulandı.
  - `FaceMix` ve `InspectorPanel`, hibrit sonuçlarda tüm Analitik türleri (`Plane`, `Cylinder`, `Cone`, `Torus`, `Sphere`) ve `NURBS` sayıları ile yüzdelerini tek birleşik çubukta gösterir; başlıkta `HYBRID` ve `SCAN-AWARE` rozetleri ile `analytic · NURBS` özeti ve `Blend strips` ayrıntı satırını yalnızca `Themes/Tokens.xaml` fırçalarıyla sunar.

---

## Doğrulama Sonuçları

- **Derleme (`Debug` & `Release`):**
  - `dotnet build Meshsmith.slnx -c Debug --nologo`: **0 hata**.
  - `dotnet build Meshsmith.slnx -c Release --nologo`: **0 hata** (`src/` altındaki 4 projenin tamamında ve tüm Wave 1 / Wave 2 dosyalarında `0` uyarı; yalnızca dokunulmamış eski test dosyalarında önceden var olan xUnit çözümleyici uyarıları).
- **`Meshsmith.Core.Tests` (Release, `--no-build` — tam kesintisiz paket):** **475 / 475 geçti** (`0` hata, `0` atlanan, `13 m 50 s`):
  - `RealBumperScansIfPresentMeetAutoSurfacingAcceptanceGates`: `1/1` (`6 m 6 s` — S13 & MR2 Class-A gerçek tampon kabul kapıları)
  - Wave 2 yeni test paketleri: `MeshDnaProfilerTests` (`7/7`), `ScanAwarePrismaticAndFastRansacTests` (`9/9`), `FilletBridgeAndClusterSalvageTests` (`9/9`), `FlagPoleHybridScanTests` (`3/3`), `HybridSurfacingTests` (`4/4`), `Wave2CliTests` (`3/3`)
  - Regresyon ve standart kilitleri: `Issue1RegressionTests` (`4/4`), `PrismaticFacetFuseTests` (`6/6`), `LinuxPackagingTests` (`6/6`), `MacOsPackagingTests` (`4/4`), `NoOcctNetNagWrapperTests` (`3/3`), `OpenShellPipelineTests` (`8/8`), `SolidVerdictTests` (`6/6`), `DeviationMetrologyTests` (`11/11`), `Phase5PreviewMeshTests` (`6/6`), `RagPipelineTests` (`3/3`), `CadExtrusionRecognitionTests` (`4/4`)
- **`Meshsmith.App.Tests` (Release, `--no-build` — tam kesintisiz paket):** **242 / 242 geçti** (`0` hata, `0` atlanan, `14.1 s`):
  - `NoNetworkTests` (`1/1`), `ThemeMatchTests` (`7/7`), `ContrastTests` (`22/22`), `AccessibilityTests` (`4/4`), `XamlIntegrityTests` (`4/4`), `ViewportMetrologyTests` (`7/7`), `FreeformUiWiringTests` (`5/5`), `Wave1UiWiringTests` (`14/14`), `Wave2UiWiringTests` (`8/8` — 4 modlu geçiş, `SettingsViewModel` 3 durumlu `ScanAwarePrismatic`, `AppSettings` tel sırası `0..3`, karma Analitik+NURBS `FaceMix`/Denetçi ve gerçek `Meshsmith.Worker.exe` `--mode hybrid --scan-aware true` IPC testi dahil), `WorkerConversionTests` (`8/8`)
- **Genel Toplam (Release, `--no-build`):** **717 / 717 geçen test** (`475` Core + `242` App · `0` hata, `0` atlanan).
- **Ölçülen `Flag_Pole_2_Scan` & Hibrit Doğrulama Metrikleri (Release):**
  - Scan-Aware Prismatic: `9.47 s`, `scanAware=True`, `noise=0.0573 mm`, `5` düzlem + `9` silindir, `free=0`
  - Hybrid (mm): `4.45 s`, `validSolid=True`, `free=0`, `artifact=Verified`, `58` yüz (`5` düzlem + `2` silindir + `50` NURBS, `0` faset), `P50=0.0383 mm`, `P95=0.2145 mm`, `vol=331,616.5 mm³`
  - Hybrid (`in`, `InputUnitMode.Inches`): `4.86 s`, `scale=25.4`, `validSolid=True`, `free=0`, `artifact=Verified`, `58` yüz (`5` düzlem + `2` silindir + `50` NURBS), `P95=0.2140 mm` (`%0.0008` hacim farkı)
  - Auto v2: `4.11 s`, otomatik `hybrid` seçimi, `validSolid=True`, `free=0`, `artifact=Verified`
- **Statik Hijyen ve Değişmez Denetimleri:**
  - `src/` altında sıfır `System.Net*`, sıfır `Occt.NET*` kod/paket referansı ve sıfır `TryReadStepShape`.
  - Depodaki `9/9` `*.yml` / `*.yaml` / `*.sh` dosyasında `0` adet CR (`\r`) baytı (saf LF).
  - Tüm Wave 2 OCCT çağrıları tek birleşik `NativeLoader.OcctGate` kilidi altında; `InputUnitMode` (`0..4`) ve `ConversionMode` (`0..3`) açık tel sıraları korunmuştur.
