# Faz 8 — Sapma Isı Haritası (±mm), Zebra Yansıma Şeritleri ve Metroloji Hattı

| Alan | Değer |
| :--- | :--- |
| **Tarih** | `2026-12-27` |
| **Commit Aralığı** | Çalışma dizini geliştirmesi (henüz commit edilmedi; taban `HEAD`: `8cfcabf`, toplam `169` commit) |
| **Sürüm** | `0.2.0` sonrası metroloji ve 3B görsel kalite yükseltmesi |
| **Kanıt Kaynakları** | `src/Meshsmith.Core/Mesh/TriangleGrid.cs`, `Validation/DeviationChecker.cs`, `Report/PreviewMesh.cs`, `Export/PreviewMeshWriter.cs`, `Pipeline/ConversionResult.cs`, `Pipeline/ConversionPipeline.cs`, `Report/ConversionReport.cs`, `src/Meshsmith.Cli/Program.cs`, `src/Meshsmith.App/*`, `tests/Meshsmith.Core.Tests/DeviationMetrologyTests.cs`, `tests/Meshsmith.App.Tests/ViewportMetrologyTests.cs` |

---

## Özet

Meshsmith'i **Geomagic Design X** ve **Rhino 8 Class-A** metroloji standartlarına taşımak amacıyla, saf `net8.0` çekirdekten (`Meshsmith.Core`, `Meshsmith.Cli`, `Meshsmith.Worker`) Windows WPF 3B görünümüne (`Meshsmith.App`) kadar uçtan uca çalışan **nokta/tepe bazlı işaretli sapma ısı haritası (±mm renk skalası ve dinamik lejand)**, **Zebra yansıma şeritleri (Class-A süreklilik incelemesi)** ve **sapma metroloji istatistik hattı (`MinSigned`, `MaxSigned`, `MaxAbs`, `MeanAbs`, `Rms`, `P50`, `P95`, `P99`, `WithinToleranceShare`, `SampleCount`)** eklendi.

Mevcut tüm public API'ler, eski `report.json` tüketicileri ve `PreviewMeshCodec` **v1 / v2** dosyaları %100 geriye dönük uyumlu korundu; `Meshsmith.Core` / `Meshsmith.Cli` / `Meshsmith.Worker` tamamen saf `net8.0` (Linux/macOS uyumlu) kaldı.

---

## Tamamlanan Bileşenler

### 1. Çekirdek Metroloji ve `PreviewMeshCodec` v3 (`Meshsmith.Core`)
- **`src/Meshsmith.Core/Mesh/TriangleGrid.cs`:**
  - `ClosestPointOnTriangle`, `TryClosestPoint(Vec3, out Vec3, out double, out int)` ve `SignedDistanceToSurface(Vec3 p, Vec3 surfaceNormal)` eklendi (`+` dışa, `−` içe; sıfır normalde en yakın üçgen normaline güvenli geri dönüş; boş ızgara ve `NaN`/`Infinity` için `0.0`).
  - `10.000` üçgen üzeri yoğun taramalarda ızgara çözünürlüğü `32..96` aralığında uyarlamalı ölçeklendi (küçük ağlar `32` sabit korundu; `1.3M` üçgenli tampon taramalarında hücre başı üçgen sayısı ciddi ölçüde azaltıldı).
- **`src/Meshsmith.Core/Validation/DeviationChecker.cs`:**
  - `DeviationStats` kaydı (`MinSigned`, `MaxSigned`, `MaxAbs`, `MeanAbs`, `Rms`, `P50`, `P95`, `P99`, `WithinToleranceShare`, `ToleranceMm`, `SampleCount`, `Empty`, `FromSignedSamples`) eklendi.
  - Mevcut `Compute(...)` korunarak iki-yönlü `ComputeStats(...)` ve serbest yüzey uyumlu `ComputeShapeStats(...)` eklendi; büyük yüzlerde okuma-yalnız `Parallel.For` paralelleştirmesi uygulandı.
- **`src/Meshsmith.Core/Report/PreviewMesh.cs`:**
  - `PreviewDeviationSummary`, `PreviewSurfaceBucket.SignedDeviation` ve `PreviewMeshData.DeviationSummary` eklendi.
  - `PreviewMeshCodec` **v3** (`CurrentVersion = 3`) ile köşe başı `SignedDeviation` ve `PreviewDeviationSummary` ikili serileştirmesi eklendi; v1 ve v2 dosyaları %100 geriye dönük uyumlu okunmaya devam ediyor.
- **`src/Meshsmith.Core/Export/PreviewMeshWriter.cs`:**
  - Mevcut imzalar korunarak `MeshData? sourceMesh, double toleranceMm` aşırı yüklemeleri eklendi; tek `TriangleGrid` üzerinde büyük kovalarda `Parallel.For` ile köşe başı işaretli sapma ve `PreviewDeviationSummary` hesaplanıyor.

### 2. Boru Hattı, Raporlama ve CLI (`ConversionPipeline`, `ConversionReport`, `Meshsmith.Cli`)
- **`src/Meshsmith.Core/Pipeline/ConversionResult.cs`:** Opsiyonel `public DeviationStats? Deviation { get; init; }` eklendi (Worker IPC üzerinden otomatik taşınır).
- **`src/Meshsmith.Core/Report/ConversionReport.cs`:** `JsonIgnore(WhenWritingNull)` ile `deviation_rms`, `deviation_p50`, `deviation_p95`, `deviation_p99`, `deviation_min_signed`, `deviation_max_signed`, `within_tolerance_share` eklendi.
- **`src/Meshsmith.Core/Pipeline/ConversionPipeline.cs`:**
  - **Prismatic:** `DeviationChecker.ComputeStats(...)` ve kaynak `mesh` + `tol` ile `PreviewMeshWriter.WriteFromShape(...)` bağlandı.
  - **Freeform:** Çift mozaikleme ve çift `TriangleGrid` maliyeti olmadan tek geçişte `PreviewMeshWriter.BuildFromShape(finalShape, diag, freeformEvalMesh, freeformTol)` ile hem v3 `part-preview.bin` (PCA hizalaması dahil) hem `freeformStats` üretilip `ConversionResult` ve `report.json` dolduruldu.
- **`src/Meshsmith.Core/Ipc/WorkerProtocol.cs`, `src/Meshsmith.Worker/Program.cs`, `src/Meshsmith.App/Services/WorkerConversionService.cs`:** `WorkerLine` JSON serileştirmesine `AllowNamedFloatingPointLiterals` ve `FormatMetrologyLogSuffix(DeviationStats?)` eklendi; işçi ve ebeveyn tamamlanma günlükleri artık `rms=... p95=... within_tol=...` metroloji özetini taşıyor (`WorkerConversionTests`, `WorkerMessageTranslationTests`).
- **`src/Meshsmith.Cli/Program.cs`:** Mevcut çıktı satırlarına dokunulmadan özet sonuna `InvariantCulture` ile `metrology: rms=... p50=... p95=... p99=... signed=[...,...] within_tol=...` satırı eklendi.

### 3. WPF 3B Görünüm ve Inspector (`Meshsmith.App`)
- **`src/Meshsmith.App/Themes/Tokens.xaml`:** Mevcut tüm renk/kontrast token'ları korunarak 16×16 stroke-only `IconDeviationMap` ve `IconZebra` eklendi.
- **`src/Meshsmith.App/Render/MeshPreview.cs`:** `StepPreviewScene` geriye dönük uyumlu genişletildi (`DeviationSurface`, `ZebraSurface`, `DeviationScaleMm`, `DeviationSummary`); `FromPreviewData(PreviewMeshData)` eklendi; donmuş 5-duraklı Geomagic ±mm `BuildDeviationSurface` (`#2563EB`→`#06B6D4`→`#10B981`→`#F59E0B`→`#EF4444`) ve 12-bantlı yüksek kontrastlı `#10151C`/`#F4F7FB` analitik normal tabanlı `BuildZebraSurface` uygulandı.
- **`src/Meshsmith.App/ViewModels/MainViewModel.cs`:** `ShowDeviationMap` ve `ShowZebraStripes` + `ShowCurvatureMap` / `ShowSourceMesh` karşılıklı dışlayıcılığı, `UpdatePreviewMetrology(...)`, dinamik ±mm lejand metinleri (`ShowDeviationLegend`, `DeviationLegendMaxText`..`MinText`, `DeviationLegendWithinTolText`) ve `InvariantCulture` Inspector metroloji özellikleri (`HasMetrologyStats`, `RmsDeviationText`, `P95DeviationText`, `WithinToleranceText`, `SignedRangeText`) eklendi.
- **`src/Meshsmith.App/Views/ViewportPanel.xaml(.cs)` & `InspectorPanel.xaml`:** `AutomationProperties.Name` erişilebilirlik etiketli iki yeni araç çubuğu geçiş düğmesi, sağ altta `IsHitTestVisible="False"` dinamik 5-duraklı ±mm sapma lejandı ve Inspector `DETAILS` altında `RMS deviation`, `P95 deviation`, `Signed range`, `Within ±tol` satırları kablolandı.

### 4. Otomatik Testler
- **`tests/Meshsmith.Core.Tests/DeviationMetrologyTests.cs` (11 yeni test):** İşaretli mesafe (dış `+`, iç `−`, yüzey `0`, sıfır normal fallback, boş/`NaN`), `DeviationStats.FromSignedSamples`, `ComputeStats`/`ComputeShapeStats`, `PreviewMeshCodec` v3 round-trip + ham v1/v2 geri uyumluluk, `PreviewMeshWriter` ve uçtan uca Prismatic/Freeform `ConversionPipeline` + `report.json` doğrulaması.
- **`tests/Meshsmith.App.Tests/ViewportMetrologyTests.cs` (7 yeni test):** `DeviationSurface` + `ZebraSurface` üretimi ve dondurma (`IsFrozen`), `SignedDeviation == null` geri dönüşü, karşılıklı dışlayıcı görünüm geçişleri, dinamik lejand görünürlüğü, `tr-TR` kültürü altında `InvariantCulture` Inspector biçimlendirmesi, XAML/token doğrulaması ve canlı STA `ViewportPanel` kamera-korumalı mod geçiş testi (`[Collection("WpfApplication")]` ile paralel WPF `Application` yarış koşulu da giderildi).
- **`tests/Meshsmith.Core.Tests/Phase5PreviewMeshTests.cs`:** Başlık sürüm denetimi `PreviewMeshCodec.CurrentVersion` (`>= 2`) ile uyumlu güncellendi.

---

## Doğrulama Sonuçları

- **`dotnet build Meshsmith.slnx -c Debug`:** `0` hata (tüm 6 proje derlendi).
- **`dotnet build Meshsmith.slnx -c Release`:** `0` hata (tüm 6 proje derlendi).
- **`Meshsmith.App.Tests` (Debug):** **216/216 geçti** (`0` hata, `13 s`) — `ThemeMatchTests`, `ContrastTests`, `AccessibilityTests`, `XamlIntegrityTests`, `ViewportClassAInspectionTests` ve `ViewportMetrologyTests` dahil.
- **`Meshsmith.App.Tests` (Release):** **216/216 geçti** (`0` hata, `13 s`).
- **`Meshsmith.Core.Tests` (Release — tam paket):** **355/355 geçti** (`0` hata, `6 m 53 s`) — `DeviationMetrologyTests` (11/11), `Phase5PreviewMeshTests` ve gerçek tampon tarama kabul kapıları (`S13_Custom_Bumper.stl`, `Original_Scan_Border_Style_Front_Bumper.stl`) dahil.
- **Toplam:** **571 / 571** geçen test (`0` hata, `0` atlanan).
