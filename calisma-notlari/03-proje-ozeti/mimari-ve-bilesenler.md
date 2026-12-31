# Meshsmith Mimari ve Bileşen Haritası

Bu belge, `Meshsmith` deposunun `2026-12-27` itibarıyla gerçek kaynak ağacına (`src/`, `native/`, `tests/`, `tools/`, `benchmarks/`, `fixtures/`, `scripts/`, `.github/`, `docs/`, `.hermes/plans/`) dayanarak çözüm yapısını, çekirdek modüllerini, süreç izolasyonu modelini ve dönüştürme hatlarını tek bakışta özetler.

---

## 1. Çözüm Yapısı (`Meshsmith.slnx`) ve Ana Projeler

Çözüm dosyası `Meshsmith.slnx`, `/src/` altında **6 ana uygulama/kütüphane** ve `/tests/` altında **3 test** projesi olmak üzere toplam **9 proje** barındırır:

| Proje | Hedef / Tür | Temel Sorumluluk |
| :--- | :--- | :--- |
| `src/Meshsmith.Core` | `net8.0` · Sınıf Kütüphanesi | 7 biçimli mesh içe aktarma (`.3mf` dahil), birim danışmanı, onarım, özellik-koruyucu sadeleştirme, Prismatic / Scan-Aware analitik tanıma ve 3-2-1 datum hizalama, RAG kesişim kırpma, Hybrid yüzeyleme, Class-A G² Freeform NURBS (`AdaptivePatchRefiner`, `GenusAwareQuadBudget`), OCCT B-Rep üretimi, STEP AP242/AP214 & IGES/DXF/SVG/HTML dışa aktarma, `StepProbe`, disk geri okuma doğrulaması, işaretli sapma ölçümü, `part-preview.bin` v3 kodlayıcısı ve IPC protokolü. |
| `src/Meshsmith.Desktop` | `net8.0` · Avalonia `11.3.10` `WinExe` | Windows (`win-x64`), Linux (`linux-x64`) ve macOS Apple Silicon (`osx-arm64`) üzerinde çalışan çapraz platform koyu CAD masaüstü uygulaması (`MainWindow.axaml`, `CadTokens.axaml`, `MainViewModel`), saf C# z-tamponlu yazılım 3B CAD görüntüleyici (`CadViewportControl`, `CadSoftwareRenderer`, `CadCamera`), süreç içi sıfır OCCT çağrılı `DesktopWorkerService` + `DesktopWorkerWatchdog` NamedPipe IPC istemcisi ve tanılama paketi dışa aktarımı. |
| `src/Meshsmith.App` | `net8.0-windows` · WPF `WinExe` (`x64`) | Windows masaüstü karanlık CAD arayüzü (`MainWindow`, `TopBar`, `SourcePanel`, `ViewportPanel`, `InspectorPanel`, `StatusBarView`, `SettingsDialog`), `HelixToolkit.Wpf` 3B görüntüleyici (sapma ısı haritası, Zebra, eğrilik, 3B yüz Datum Z seçimi), MVVM katmanı (`MainViewModel`, `SettingsViewModel`), ayar/pencere/son dosyalar kalıcılığı, dönen günlük (`meshsmith-app.log`), tanılama paketi (`DiagnosticBundle`) ve IPC istemcisi (`WorkerConversionService`, `WorkerWatchdog`). |
| `src/Meshsmith.Mcp` | `net8.0` · Konsol `Exe` | Sıfır ağ (`0` `System.Net*`, `0` `Occt.NET*`), satır sonu ayrılmış JSON-RPC 2.0 `stdio` Model Context Protocol sunucusu (`Program.cs`, `McpServer.cs`, `FeatureGraphExtractor.cs`). CadQuery, Build123d, FreeCAD, SolidWorks ve yerel yapay zekâ CAD iş akışları için 5 araç (`meshsmith_profile_mesh`, `meshsmith_convert_mesh`, `meshsmith_extract_features`, `meshsmith_export_sections`, `meshsmith_probe_step`) sunar. |
| `src/Meshsmith.Worker` | `net8.0` · Konsol `Exe` | Dönüştürme hattını ayrı bir alt süreçte çalıştıran yalıtılmış işçi süreç. OCCT veya remesher tarafındaki çökme, kilitlenme ve yığın taşmalarını hem WPF (`Meshsmith.App`) hem de Avalonia (`Meshsmith.Desktop`) pencerelerinden izole eder; derleme ve yayında her iki masaüstü uygulamasının yanına kopyalanır ve tek bir yerel OCCT kitaplık kümesini paylaşır. |
| `src/Meshsmith.Cli` | `net8.0` · Konsol `Exe` | Başsız (headless) toplu dönüştürme ve STEP/IGES inceleme aracı (`convert` ve `probe` alt komutları; `Program.cs`, `OcctProbe.cs`). `InvariantCulture` biçimlendirmesi, deterministik çıkış kodları (`0` kabul, `1` mesh biçim hatası, `2` kullanım/argüman hatası, `3`/`4` probe okuma/aktarım hatası, `5` kabul edilmeyen çıktı) ve otomatik geçici klasör temizliği sağlar. |
| `tests/Meshsmith.Core.Tests` | `net8.0` · xUnit Test | Çekirdek geometri, 7 okuyucu (`.3mf` dahil), Class-A G² & uyarlamalı iyileştirme, Hibrit, Scan-Aware, `StepProbe`, `Meshsmith.Mcp` canlı `stdio` oturumu, CLI, çapraz platform paketleme ve `NoOcctNetNagWrapperTests` doğrulama takımı. |
| `tests/Meshsmith.App.Tests` | `net8.0-windows` · xUnit Test | Windows WPF MVVM, tema/kontrast/erişilebilirlik/XAML bütünlüğü, metroloji görünümü, Wave 1–3 UI kablolaması, `WorkerWatchdog` ve `NoNetworkTests` doğrulama takımı. |
| `tests/Meshsmith.Desktop.Tests` | `net8.0` · `Avalonia.Headless.XUnit` Test | Çapraz platform Avalonia masaüstü `MainViewModel` ve başsız pencere testleri, `CadSoftwareRenderer` 3B yazılım tarayıcı piksel testleri, canlı `Meshsmith.Worker` IPC gidiş-dönüş testi ve `DesktopAssemblyAuditTests` (`PEReader` sıfır `Occt.NET*`/`System.Net*`/WPF/doğrudan `NetOcc` denetimi). |

---

## 2. `Meshsmith.Core` Alt Klasör Haritası

`src/Meshsmith.Core` altında **14 alt klasör** ve kökte `NativeLoader.cs` yer alır:

| Konum | Dosya Sayısı | Temel Türler ve Sorumluluk |
| :--- | :---: | :--- |
| `NativeLoader.cs` | 1 | Tek seferlik idempotent OCCT başlatma (`Configure()` ile OCCT stdout yazıcısını susturma), birleşik eşzamanlılık kapısı (`OcctGate`), çalışma zamanı RID algılama (`CurrentRuntimeId`), `Assimp` (`assimp.dll` / `libassimp.dylib` / `libassimp.so`) ve `meshsmith-quadremesh[.exe]` ikililerini bulma ile POSIX çalıştırma izni denetimi. |
| `Import/` | 10 | `IMeshReader`, `MeshReaders` (`MeshReaderRegistry`), `InputUnitMode` (`auto|mm|cm|m|in`), `MeshUnitAdvisor`, `StlMeshReader`, `ObjMeshReader`, `PlyMeshReader`, `GltfMeshReader` (`SharpGLTF.Core`), `FbxMeshReader` (`AssimpNet`), `ThreeMfMeshReader` (saf yönetimli OPC `.3mf` Core 1.2.3 + Production Extension `p:path`, 7 birim, 3×4 afin dönüşüm ve örnekleme). 7 mesh biçimini ortak sözleşme üzerinden okur, tam birim ölçekleme ve dönüşüm öncesi birim danışmanı uyarılarını (`ImportWarnings` / `UnitAdvisoryWarning`) üretir. |
| `Mesh/` | 8 | `MeshData`, `StlReader`, `MeshWelder`, `MeshTopology`, `MeshHealth`, `MeshRepair`, `Decimator`, `TriangleGrid`. Üçgen çorbası kaynaklama (weld), topoloji inşası, manifold/su geçirmezlik sağlık taraması, küçük delik onarımı, özellik-koruyucu / kuadrik sadeleştirme (`> 200k` üçgen -> `60k` hedef) ve işaretli sapma mesafeli uzamsal üçgen ızgarası (`SignedDistanceToSurface`). |
| `Seg/` | 5 | `RegionGrower`, `RansacSegmenter`, `FastRansacSegmenter`, `CentroidGrid`, `HeightSurfaceFitter` (`OriginShiftedPlaneMoments`). Varsayılan taşma tabanlı (flood), `--segmenter ransac` ve gürültülü taramalar için Schnabel tarzı yerel `CentroidGrid` hızlandırmalı normal-güdümlü `FastRansacSegmenter`; kaydırılmış düzlem momentleri ve yerel yükseklik yüzeyi uydurma. |
| `Fit/` | 9 | `Primitive`, `Fitters`, `NonlinearFitters`, `PrimitiveClassifier`, `GlobalConstraintAligner`, `DatumAligner` (3-2-1 mühendislik datum hizalama + `DatumNormalOverride`), `ScanAwarePrismaticPreprocessor` (kıvrım-kilitli bilateral normal yumuşatma, sınır-kilitli tepe tümleştirmesi ve uyarlanabilir tolerans), `FilletBridgeRecognizer` (silindir/torus radyus ve C² NURBS harmanlama şeridi köprüleme), `AxialConstraintRecognizer` (dönme ve ekstrüzyon eksenlerinde monoton hizalama). |
| `Brep/` | 10 | `SurfaceFactory`, `BoundaryLoops`, `UvProjector`, `CurveFitter2d`, `FaceBuilder`, `ClosedFaceBuilder`, `FacetedBuilder`, `SolidBuilder`, `ClusterSalvage` (bağlantılı serbest kenar kümesi bazlı minimal dikiş kurtarma), `OcctCompat`. Analitik OCCT yüzey üretimi, bölge-kavşak köşeli sınır döngüsü çıkarımı, 2B pcurve uydurma, periyodik kapalı yüzler, ön-dikişli faset yedek kabukları, dikiş/birleştirme/kurtarma (`SolidBuilder`) ve `NetOcc 8.0.1.1` uyumluluğu + işbirlikçi iptal köprüsü (`OcctProgressBridge`, `MeshShapeCopy`). |
| `Rag/` | 8 | `RegionAdjacencyGraph`, `RagBuilder`, `SurfaceIntersector`, `IntersectionClipper`, `PcurvedEdgeBuilder`, `RagFaceAssembler`, `RagBody`, `PairBudget`. `--rag` bayrağıyla etkinleştirilen bölge komşuluk grafı ve zaman bütçeli (`PairBudget`) kesin yüzey-yüzey kesişimi kırpma üreticisi. |
| `Freeform/` | 34 | Tam çevrimdışı Class-A G² NURBS otomatik yüzeyleme motoru: `MeshDnaProfile`, `MeshDnaProfiler` (`< 0.5 s` 1M+ üçgende 3 yollu profilleme), `MeshModeClassifier` (`Auto` v2 3 yollu karar), `HoleClassifier` (akıllı montaj deliği koruma), `ScanCleaner` (`LockedHoleCenters` + `DatumNormalOverride` destekli), `ScanCleanOptions`, `SpatialSurfaceIndex`, `ThinWallDetector`, `BoundaryContourCleaner`, `FeatureCreaseDetector`, `SymmetryDetector`, `SymmetryMode`, `GenusAwareQuadBudget` (Euler/genus & sırt duyarlı dörtgen bütçesi), `IQuadRemesher`, `InstantMeshesRemesher`, `QuadMesh`, `QuadMeshQuality`, `QuadTopologySanitizer`, `QuadSingularitySimplifier`, `SpatialQuadGrid`, `CageShrinkwrapFitter`, `CageSolidifier`, `CatmullClarkBezierEvaluator`, `PatchPacker`, `MotorcyclePatchPacker`, `SubdToNurbsBuilder`, `FairNurbsSurfaceFitter` (paralel saf-C# çözüm + eşleştirilmiş G¹/G² `CoupleCrossSeamG2`), `JacobiPcgFairSolver` (`ExecuteParallelDeterministic` + 3. derece `mult == 1` Boehm düğüm ekleme), `AdaptivePatchRefiner` (sapma güdümlü yerel yama iyileştirme & eşleşen sınır düğüm yayılımı), `PlanarPatchPromoter`, `FreeformQualityAuditor` (`G2CurvatureJumpMedian`/`P90`, `C1Mult2InternalKnots`), `FreeformBrepAssembler`, `FreeformAutoSurfacingEngine`, `FreeformOptions`. |
| `Hybrid/` | 1 | `HybridSurfacingEngine`. 3 aşamalı gerçek Hibrit CAD yüzeyleme motoru: kilitli analitik çekirdek (düzlem/silindir/koni/torus/küre), organik kalan bölgelerde sınır-kısıtlı C² NURBS yamaları ve C² dikiş eğrilerinde analitik yüzlerin cerrahi yeniden kırpılması + birleşik B-Rep dikişi. |
| `Pipeline/` | 7 | `ConversionPipeline`, `ConversionOptions`, `ConversionResult`, `AlignmentMode`, `RecognitionStats`, `RegionComponents`, `SolidVerdict`. `OcctGate` eşzamanlılık kilidi altında uçtan uca akış orkestrasyonu, 4 mod yönlendirme (`Prismatic`/`Freeform`/`Hybrid`/`Auto`), tarama-duyarlı ön işleme, aşama süreölçümü ve katı/açık kabuk kabul politikası (`SolidVerdict`). |
| `Export/` | 9 | `StepSchema` (`AP242DIS` varsayılan + `AP214CD`), `StepExporter`, `IgesExporter`, `StepProbe` (`NativeLoader.OcctGate` altında STEP/IGES topoloji & yüzey sayımı), `CrossSectionExporter` (XY/XZ/YZ 2B DXF R12 + SVG kesitler), `StepTextMender`, `ArtifactCheck`, `ArtifactVerifier`, `PreviewMeshWriter`. |
| `Validation/` | 1 | `DeviationChecker`. Çift yönlü işaretli/işaretsiz yüzey sapması (`DeviationStats`: `RMS`, `P50`, `P95`, `P99`, `Min/Max signed`, `WithinToleranceShare`). |
| `Report/` | 4 | `ConversionReport`, `FacesDocument`, `MetrologyReportWriter` (tek dosya çevrimdışı HTML5 metroloji raporu), `PreviewMesh` (`PreviewMeshCodec` v3 işaretli sapma desteğiyle sıfır OCCT bağımlılıklı saf yönetimli `part-preview.bin` okuyucu/yazıcısı). |
| `Ipc/` | 1 | `WorkerProtocol` (`WorkerMessage`, `WorkerLine`). İsimli boru (named pipe) üzerinden satır başı tek JSON nesnesi (NDJSON) haberleşme sözleşmesi. |
| `Geometry/` | 2 | `Vec2`, `Vec3`. Hafif çift hassasiyetli 2B/3B vektör yardımcıları. |

---

## 3. Süreç İzolasyonu, IPC Modeli, Önizleme Hattı ve MCP Sunucusu

Hem Windows WPF (`Meshsmith.App`) hem de çapraz platform Avalonia (`Meshsmith.Desktop`) masaüstü uygulamaları doğrudan OCCT dönüştürme çağrısı yapmaz; tüm yerel CAD ve remeshing işlemleri `WorkerConversionService` / `DesktopWorkerService` aracılığıyla ayrı bir `Meshsmith.Worker` sürecinde çalıştırılır:

- **İsimli Boru (Named Pipe) Protokolü (`WorkerProtocol.cs`):**
  - Ebeveyn (`NamedPipeServerStream`) her çalıştırmada benzersiz `meshsmith-<guid>` borusu açar ve işçiyi (`--pipe`, `--input`, `--work`, `--mode`, `--scan-aware`, `--detail`, `--symmetry`, `--units`, `--step-schema`, `--align-mode`, `--preserve-holes`, `--crease`, `--adaptive-refine`, `--datum-normal`, `--lock-hole`, `--tolerance`, `--thicken`, `--align`, `--repair`, `--verify`, `--iges`) argümanlarıyla başlatır.
  - Protokolün `stdout` yerine boru üzerinden taşınması kasıtlıdır: OCCT dışa aktarıcılarının olası konsol çıktıları IPC akışını bozamaz; ebeveyn işçinin `stdout` ve `stderr` akışlarını eşzamanlı olarak en fazla `8 KB` boyutlu tanılama penceresine boşaltır.
  - İşçi `WorkerLine` ile 5 mesaj türü gönderir: `progress` (aşama, oran, alt ayrıntı, `resolvedMode`, `pid`), `beat` (2 saniyede bir canlılık ve CPU yüzdesi), `result` (`ConversionResult`), `error` ve `cancelled`.
  - `beat` hesabı hem `Meshsmith.Worker` sürecinin hem de o an çalışan `InstantMeshesRemesher.ActiveChildProcessId` alt sürecinin CPU tüketimini birlikte ölçer.

- **Kilitlenme Koruması (`WorkerWatchdog.cs` / `DesktopWorkerWatchdog.cs`):**
  - İki ayrı donma biçimini deterministik olarak izler:
    1. `WorkerSilent`: Borudan hiç `beat` veya `progress` gelmemesi (varsayılan `30 s`).
    2. `ZeroCpuStall`: İlerleme olmadan sürekli `%0` CPU bildirilmesi (varsayılan `90 s`; her `15 s` aralıkla günlüğe uyarı yazar).
  - Eşik aşıldığında `worker.Kill(entireProcessTree: true)` ile süreç ağacı sonlandırılır ve hata `TimeoutException` olarak raporlanır (beklenmedik çökme ile karıştırılmaz).

- **İptal ve Ebeveyn Çökmesi Koruması:**
  - Kullanıcı iptal istediğinde ebeveyn borudan `"cancel"` satırı yazar; işçi `2 s` (`_killAfter`) içinde kapanmazsa (örneğin kesintiye duyarsız yerel bir OCCT çağrısında takılıysa) tüm süreç ağacı zorla sonlandırılır.
  - İşçideki `worker-control` iş parçacığı boru kesildiğinde (EOF — ebeveyn kapandı veya çöktü) iptal bayrağını tetikler ve `2 s` sonra `Environment.Exit(3)` ile çıkarak yetim süreç kalmasını engeller.

- **İşçi-İzole Önizleme (`part-preview.bin` v3):**
  - `PreviewMeshWriter`, dönüştürülmüş `TopoDS_Shape` nesnesini işçi süreç içinde `OcctCompat.MeshShapeCopy` ile uyarlamalı sapma (`AdaptiveDeflection`) kullanarak mozaikler ve çalışma klasörüne `part-preview.bin` (`MSHP` imzalı v3 ikili biçim; v1/v2 geriye uyumlu) yazar.
  - Dosya; 7 yüzey kategorisi (`Plane`, `Cylinder`, `Cone`, `Torus`, `Sphere`, `Nurbs`, `Faceted`) için üçgen konumları, analitik tepe normalleri, işaretli ortalama eğrilik değerleri, tepe başı işaretli ±mm sapma değerleri (`PreviewDeviationSummary`), CAD topolojik sınır kenar segmentleri (`EdgeSegments`) ve NURBS U/V izoparametrik eğrilerini (`IsoSegments`) içerir.
  - `Meshsmith.App` (`HelixToolkit.Wpf`) ve `Meshsmith.Desktop` (`CadSoftwareRenderer` saf-C# BGRA8888 z-tamponlu yazılım tarayıcı) bu dosyayı saf yönetimli `PreviewMeshCodec.Read` ile okur; böylece her iki arayüz süreci **hiçbir OCCT çağrısı yapmadan** 3B katı görünümü, kaynak mesh, CAD kenarları, iso-eğrileri, eğrilik haritası, ±mm sapma ısı haritası ve 12-bant Zebra şeritlerini çizer.

- **Yerel Sıfır-Ağ `stdio` MCP Sunucusu (`Meshsmith.Mcp`):**
  - `NativeLoader.Configure()` çağrısını herhangi bir OCCT türü JIT edilmeden önce çalıştırır, ardından `Console.SetOut(Console.Error)` ile olası bağımlılık loglarının JSON-RPC `stdout` akışını bozmasını engeller.
  - `McpServer` (`2024-11-05`) ve `FeatureGraphExtractor`, `Meshsmith.Core` çekirdeğini (`NativeLoader.OcctGate` altında) yerel süreç içinde kullanarak 5 CAD aracını harici yapay zekâ ve parametrik CAD araçlarına sunar.

---

## 4. Dönüştürme Akışı (`Prismatic` / `Freeform` / `Hybrid` / `Auto` v2)

```text
          Girdi Mesh (.stl / .obj / .ply / .glb / .gltf / .fbx / .3mf)
                                         |
                                         v
             MeshReaderRegistry.Read (auto|mm|cm|m|in + MeshUnitAdvisor)
              --> MeshWelder.Weld --> DatumAligner (3-2-1 / DatumNormalOverride / PCA)
                                         |
             +---------------------------+---------------------------+
             | --mode freeform                                       | --mode prismatic / hybrid / auto
             | (ham kaynaklı mesh doğrudan                           v
             |  ScanCleaner hattına gider)                    MeshRepair.Repair
             |                                                       |
             |                                         +-------------+-------------+
             |                                         | --mode auto (v2)          | --mode prismatic / hybrid
             |                                         v                           |
             |                            MeshDnaProfiler (<0.5 s 1M+ tris)        |
             |                            --> MeshModeClassifier (3 yollu)         |
             |                           /                 |                \      |
             |               Freeform   /                  | Hybrid          \     |
             |<------------------------+                   v                  \    |
             |                                  +--------------------------+   |   |
             |                                  |  HYBRID SURFACING ENGINE |   |   |
             |                                  | 1. Analitik çekirdek     |   |   |
             |                                  |    kilidi (düzlem/sil./  |   |   |
             |                                  |    koni/torus/küre)      |   |   |
             |                                  | 2. Organik kalan parça ->|   |   |
             |                                  |    sınır-kısıtlı C2 NURBS|   |   |
             |                                  | 3. Birleşik Analitik+    |   |   |
             |                                  |    NURBS B-Rep dikişi    |   |   |
             |                                  +------------+-------------+   |   |
             v                                               |                 v   v
  +-------------------------------------+                    |   +-------------------------------------+
  |     FREEFORM AUTO-SURFACING         |                    |   |  PRISMATIC & SCAN-AWARE ANALYTIC    |
  | 1. ScanCleaner + HoleClassifier +   |                    |   | 1. ScanAwarePrismaticPreprocessor   |
  |    LockedHoleCenters (--lock-hole)  |                    |   |    (gürültülü taramada bilateral    |
  | 2. Bağlı bileşen + ThinWallDetector |                    |   |    normal yumuşatma + uyarlanabilir |
  | 3. BoundaryContourCleaner +         |                    |   |    tolerans; temiz CAD'de baypas)   |
  |    FeatureCreaseDetector (sırtlar)  |                    |   | 2. PrimitiveClassifier (Flood) /    |
  | 4. GenusAwareQuadBudget + Symmetry  |                    |   |    FastRansacSegmenter / Ransac     |
  |    + InstantMeshes + Singularity    |                    |   | 3. FilletBridgeRecognizer (silindir |
  | 5. Catmull-Clark shrinkwrap &       |                    |   |    / torus / NURBS harmanlama) +    |
  |    CageSolidifier (--thicken)       |                    |   |    AxialConstraintRecognizer +      |
  | 6. MotorcyclePatchPacker -> paralel |                    |   |    GlobalConstraintAligner          |
  |    FairNurbsSurfaceFitter (G1/G2) + |                    |   | 4. Opsiyonel RagBuilder (--rag)     |
  |    AdaptivePatchRefiner + Planar    |                    |   |    veya BoundaryLoops + FaceBuilder |
  | 7. FreeformBrepAssembler +          |                    |   | 5. SolidBuilder + ClusterSalvage    |
  |    FreeformQualityAuditor (G1/G2)   |                    |   |    (küme bazlı dikiş kurtarma)      |
  +------------------+------------------+                    |   +------------------+------------------+
                     |                                       |                      |
                     +---------------------------------------+----------------------+
                                                             |
                                                             v
              StepExporter (AP242DIS / AP214CD + StepTextMender) & opsiyonel IgesExporter
              Opsiyonel: CrossSectionExporter (2B DXF R12 + SVG) & MetrologyReportWriter (HTML)
                                                             |
                                                             v
              ArtifactVerifier & StepProbe (Zorunlu OCCT disk geri okuma: katı / yüzey modeli)
                                                             |
                                                             v
               PreviewMeshWriter (part-preview.bin v3) + report.json + faces.json
```

---

## 5. Yerel (Native) Bileşenler

| Bileşen | Depodaki Konum / Paket | Rol ve Platform Durumu |
| :--- | :--- | :--- |
| **Instant Meshes (`meshsmith-quadremesh`)** | `native/quadremesh/src/cli_main.cpp`, `native/quadremesh/src/CMakeLists.txt`, `native/quadremesh/LICENSE-InstantMeshes.txt`, `native/quadremesh/win-x64/meshsmith-quadremesh.exe` (`1,055,232` bayt) | Freeform ve Hybrid hatlarında deterministik dörtgen yeniden ağlama (quad remeshing) yapan başsız C++ aracı (BSD 3-Clause). Windows statik MSVC x64 ikilisi depoda hazırdır; Linux (`scripts/linux/build-quadremesh.sh` -> `linux-x64/meshsmith-quadremesh`) ve macOS Apple Silicon (`scripts/macos/build-quadremesh.sh` -> `osx-arm64/meshsmith-quadremesh`) ikilileri ilgili platform betikleri ve CI üzerinde kaynak koddan derlenir. |
| **Open CASCADE Technology (`OCCT 8.0.1`)** | NuGet: `NetOcc 8.0.1.1` + `NetOcc.runtime.<rid>` | B-Rep topolojisi, yüzey/eğri geometrisi, dikiş, geçerlilik denetimi (`BRepCheck_Analyzer`), STEP AP242/AP214 ve IGES 5.3 okuma/yazma çekirdeği. `Directory.Build.props` yalnızca 4 modülü (`FoundationClasses;ModelingData;ModelingAlgorithms;DataExchange`) etkinleştirir; `Directory.Build.targets` derleme ve yayında yabancı RID kütüphanelerini ayıklar. |
| **Avalonia / SkiaSharp / HarfBuzzSharp** | NuGet: `Avalonia.Desktop 11.3.10` (`SkiaSharp 2.88.9`, `HarfBuzzSharp 8.3.1.1`) | `Meshsmith.Desktop` çapraz platform masaüstü pencereleme ve 2B/bit-haritası çizim altyapısı (`win-x64`, `linux-x64`, `osx` evrensel arm64+x86_64 `.dylib`). 3B CAD sahnesi GPU sürücü bağımlılığı olmadan saf C# `CadSoftwareRenderer` ile `WriteableBitmap` üzerine çizilir. |
| **Assimp (`AssimpNet 4.1.0`)** | NuGet: `AssimpNet 4.1.0` + platforma özel yerel kitaplık (`assimp.dll`, `libassimp.so`, `libassimp.dylib`) | Yalnızca `.fbx` içe aktarma için kullanılır (glTF/GLB tarafında `SharpGLTF.Core`, `.3mf` tarafında saf yönetimli `ThreeMfMeshReader` kullanılır). Windows'ta NuGet yerel DLL'i çalışır; Linux (`scripts/linux/build-assimp.sh`) harici `libminizip` bağımlılığı olmayan kendi kendine yeten FBX-only `libassimp.so`, macOS (`scripts/macos/build-assimp.sh`) ise `osx-arm64` için `libassimp.dylib` derler. Kütüphane eksikse `NativeLoader.RequireAssimp()` çökme yerine adlandırılmış `MeshFormatException` fırlatır. |

---

## 6. Yardımcı Dizinler

- **`tools/`:** Toplu doğrulama ve tarama araçları:
  - `tools/corpus-run.py`: Bir klasördeki tüm desteklenen mesh dosyalarını `Meshsmith.Cli` üzerinden çalıştırır; çekirdek çökmelerini (`access violation`) ve zaman aşımlarını yakalayarak Markdown özet tablosu üretir.
  - `tools/rag-sweep-pass2.py`: İkinci aşama RAG tarama betiği.
  - `tools/sweep/RecognitionSweep.csproj` (`RecognitionSweep.cs`): OCCT'ye dokunmadan tüm çekirdeklerde paralel 1. aşama tanıma taraması (TSV çıktısı) çalıştıran saf yönetimli konsol aracı.
- **`benchmarks/`:** `benchmarks/scans/manifest.json` ile SHA-256 doğrulamalı olarak sabitlenmiş iki referans otomotiv tarama modeli (`S13_Custom_Bumper.stl`: `40,376` üçgen kapalı tampon; `Original_Scan_Border_Style_Front_Bumper.stl`: `1,328,217` üçgen ham açık tarama tamponu).
- **`fixtures/`:** Birim ve regresyon test geometrileri. Kökte 6 temel dosya (`clamp_body0.stl`, `cone_r30_r10_h20.stl`, `cube_10.stl`, `cylinder_r20_h30.stl`, `washer_r30_r10_h10.stl`, `reference_sample.step`) ve `fixtures/import/` altında 12 adet glTF/GLB/FBX uç durum örneği (`cube_10.*`, `cube_metres.glb`, `draco.glb`, `empty.fbx`, `strip.gltf`, `fan.gltf`, `inst.gltf`, `moved.gltf`, `points_lines.gltf`) bulunur.
- **`docs/`:** Tasarım ve ölçüm raporları (`adr-open-shells-phase-abc.md`, `quality-research-report.md`, `rag-attempt-postmortem.md`, `recognition-vs-seam-findings.md`, korpus TSV/CSV bulguları dahil 18 kök belge), `docs/images/` (2 arayüz ekran görüntüsü) ve `docs/probes/` (Python/C# deneysel inceleme betikleri).
- **`.hermes/plans/`:** Projenin tarihsel geliştirme planları (kökte `17` plan dosyası) ve faz/alt-plan özetleri (`briefs/` altında `57` dosya).
