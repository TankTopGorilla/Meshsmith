# Faz 5 — Class-A C² NURBS, `NetOcc 8`, Takılma Bekçisi ve Yeni Nesil Motorlar

| Alan | Bilgi |
| :--- | :--- |
| **Tarih Aralığı** | `2026-12-23` – `2026-12-25` |
| **Commit Aralığı** | `9d2b3d8`..`c3c3ad4` (14 commit) |
| **Sürüm** | `0.2.0` sonrası geliştirme (henüz etiketlenmedi) |
| **Kanıt Kaynakları** | `git log --reverse --stat 942e5a3..c3c3ad4`, `git show 3129eb6`, `git show fffbe74`, `git show 946b76a`, `src/Meshsmith.Core/Freeform/*`, `src/Meshsmith.Core/Brep/OcctCompat.cs`, `src/Meshsmith.Core/Export/StepTextMender.cs`, `src/Meshsmith.Core/Fit/*`, `src/Meshsmith.Core/Seg/HeightSurfaceFitter.cs`, `src/Meshsmith.App/Services/WorkerWatchdog.cs`, `tests/*` |

---

## Özet

Faz 5, `0.2.0` sürümünden sonra Meshsmith'in hem matematiksel çekirdeğinde hem de çalışma zamanı güvenilirliğinde en büyük sıçramayı gerçekleştirdi. Üç gün içinde 14 büyük commit ile Freeform boru hattı **%100 C² Class-A** yüzey kalitesine yükseltildi, OCCT çekirdeği `Occt.NET 7.9.0`'dan **`NetOcc 8.0.1.1`**'e taşındı, takılma bekçisi (`WorkerWatchdog`) ve tanı toplama altyapısı eklendi, ISO 10303-21 STEP metin onarıcısı (`StepTextMender`) yazıldı ve hem prizmatik hem freeform motorları temiz-oda (clean-room) yeni nesil çözücülerle (`NonlinearFitters`, `HeightSurfaceFitter`, `GlobalConstraintAligner`, `JacobiPcgFairSolver`, `SpatialQuadGrid`) baştan güçlendirildi.

---

## 1. Class-A Freeform NURBS Boru Hattı ve Önizleme Yükseltmeleri (`9d2b3d8`..`b9bc210`)

`2026-12-23` ve `2026-12-24` tarihlerinde 8 commit ile Freeform yüzeyleme motoru C¹ paketlemeden %100 C² Class-A seviyesine taşındı:

- **Montaj Deliği Koruma ve Testere-Dişsiz Sınır/Quad Temizliği (`9d2b3d8`, `2026-12-23`):**
  - `BoundaryContourCleaner` (785 satır) eklendi; `ScanCleaner`, `ThinWallDetector` ve `QuadTopologySanitizer` (+691 satır) güçlendirildi (`BoundaryAndHolePreservationTests`).
  - İğne deliği kapatma eşiği küçültülerek gerçek montaj delikleri korunmaya başlandı; açık sınır döngülerinde keskin köşeler ayrıştırılıp teğetsel Taubin düzeltmesiyle (boundary fairing) pürüzsüzleştirildi ve dörtgen kafesteki testere-dişi kenar yapıları temizlendi.
- **Histerezis Özellik Sırtları, Bilateral Simetri ve Tekillik Sadeleştirme (`ad33416`, `2026-12-23`):**
  - `FeatureCreaseDetector` (584 satır): histerezis büyümesi ve minimum zincir uzunluğu filtresiyle özellik sırtlarını (feature ridges) uzamsal grafik (`FeatureRidgeGraph`) olarak çıkarır.
  - `SymmetryDetector` (1.119 satır) & `SymmetryMode`: kanonik eksenler ve PCA özvektörleri üzerinden 4 turlu budanmış simetrik ICP + açık sınır topoloji kapısıyla bilateral yansıma düzlemini bulur; tek yarım-uzayı remesh edip merkez hattından kaynaklayarak tam aynalı 2-manifold dörtgen kafes üretir.
  - `QuadSingularitySimplifier` (673 satır): kilitli sırtları, sınırları, 2-manifold link koşullarını, `QuadMeshQuality.QuadScore >= 0.28` sınırını ve opsiyonel ayna simetrisini bozmadan iç `(valence 3, valence 5)` olağanüstü düğüm çiftlerini köşegen çökertme ve kenar döndürmeyle azaltır (`SymmetryAndRidgeTests`).
  - `IQuadRemesher` ve `InstantMeshesRemesher`'a yumuşatma bayrağı eklendi.
- **Analitik Önizleme Normalleri ve Class-A İnceleme Katmanları (`3c194d2`, `2026-12-23`):**
  - `PreviewMeshCodec` sürüm 2'ye (`part-preview.bin` v2, v1 geriye dönük uyumlu) yükseltildi: her yüzey kovasına analitik düğüm normalleri (`Normals`) ve işaretli ortalama eğrilik (`MeanCurvature`), genel önizlemeye ise NURBS U/V izo-parametrik eğri segmentleri (`IsoSegments`) eklendi (`PreviewMesh`, `PreviewMeshWriter`).
  - WPF 3B görünüm araç çubuğuna (`ViewportPanel`) **Iso-curves** (`ShowIsoCurves`) ve **Curvature map** (`ShowCurvatureMap`) inceleme geçişleri ile `CaptureShot` senkronizasyonu eklendi (`ViewportClassAInspectionTests`, `Phase5PreviewMeshTests`).
- **Motorcycle Yama Düzeni, Fair NURBS Fitter, Düzlem Terfisi ve Kalite Denetçisi (`a5973df`, `2026-12-24`):**
  - `MotorcyclePatchPacker` (618 satır): olağanüstü düğümlerden, keskin köşelerden ve T-kavşaklarından kilit adımlı izler başlatarak tekilliksiz dikdörtgen makro-yamalar oluşturur.
  - `FairNurbsSurfaceFitter` (2.135 satır): doğrudan tek parça **%100 C²** derece `3×3` bikübik B-spline yüzeyler (tüm iç düğüm çoklukları kesinlikle `1`, `C1Mult2InternalKnots == 0`) oturtur; dikişler arası G¹ teğet-düzlem sürekliliğini Greville normal hizalamasıyla kurar.
  - `PlanarPatchPromoter` (580 satır): yalnızca keskin sırtlarla (`>= 28°`) veya açık sınırlarla çevrili düzlemsel B-spline yamalarını `BRepCheck` ve alan uyumu (`<= %0.5`) doğrulamasıyla tam analitik `Geom_Plane` yüzlere terfi ettirir.
  - `FreeformQualityAuditor` (221 satır): B-spline/düzlem yüz dağılımı, iç düğüm C²/C¹ sayıları ve dikiş G¹ kırılma açısı dağılımını (`G1KinkMedianDeg`, `P90`, `P95`, `Max`) ölçer.
  - `SubdToNurbsBuilder` içindeki G¹ kutup kilitleme hatası giderildi (`FairNurbsAndLayoutTests`).
- **%100 C² Boru Hattının Bağlanması ve `--symmetry` Arayüzü (`47df507`, `bdced30`, `2026-12-24`):**
  - `47df507`: Tüm Class-A bileşenleri `FreeformAutoSurfacingEngine`, `CageShrinkwrapFitter`, `CageSolidifier`, `FreeformBrepAssembler` ve `ConversionPipeline` içine bağlandı. Varsayılan parametreler rafine edildi (`CreaseAngleDeg: 40° → 35°`, `HardCreaseAngleDeg: 85° → 78°`, `MaxHolePerimeterMm: 80 → 18 mm`, `Coarse` hedef quad `1200 → 1400`, `IntrinsicRemesh = false`, `PromotePlanarFaces = true`, `Symmetry = AutoTopology`).
  - `bdced30`: `--symmetry auto|strict|none` bayrağı CLI, `Meshsmith.Worker` IPC ve WPF `SourcePanel` (**Symmetrize geometry** onay kutusu) katmanlarına bağlandı (`FreeformUiWiringTests`).
- **S13 ve MR2 Class-A Kalite, `BOPAlgo` ve Boolean Kapıları (`946b76a`, `b9bc210`, `2026-12-24`):**
  - `FreeformNurbsTests` üzerindeki gerçek tarama regresyon testlerine sıkı Class-A kabul kapıları eklendi:
    - `S13_Custom_Bumper.stl`: yüz sayısı `<= 520` (0.2.0'da 882 idi), `C1Mult2InternalKnots == 0`, G¹ kırılma ortancası `<= 0.25°`, P90 `<= 2.8°`, `MeshToNurbsMedianMm <= 0.115 mm`, `P95 <= 1.25 mm`, `BOPAlgo_ArgumentAnalyzer` (`SelfInterMode = true`, `ContinuityMode`, `SmallEdgeMode`, `CurveOnSurfaceMode`) + boolean kesim geçerliliği.
    - `MR2` açık yüzey ve `3 mm` katılaştırma testleri: `C1Mult2InternalKnots == 0` ve tam `BOPAlgo` öz-kesişim / boolean doğrulaması.
  - `b9bc210`: `docs/images/meshsmith-freeform-bumper.png` yeni Class-A S13 sonucu ile güncellendi.

---

## 2. OCCT Çekirdek Göçü: `Occt.NET 7.9.0` → `NetOcc 8.0.1.1` (`3129eb6`)

- **Büyük Çekirdek Geçişi (`3129eb6`, `2026-12-25` — 64 dosya, +1.327 / -810 satır):**
  - `Meshsmith.Core.csproj` bağımlılığı `Occt.NET 7.9.0`'dan **`NetOcc 8.0.1.1`**'e yükseltildi; `Directory.Build.props` içine `<NetOccModules>FoundationClasses;ModelingData;ModelingAlgorithms;DataExchange</NetOccModules>` ve ilk `Directory.Build.targets` yerel kırpma kuralı eklendi.
  - `NativeLoader.Configure()` Windows'a özel `AddDllDirectory` yerine standart .NET yerel yüklemesine geçti ve OCCT'nin varsayılan stdout yazıcısını (`Message.DefaultMessenger().ChangePrinters().Clear()`) susturdu.
  - `OcctCompat.cs` eklendi: `TopoDS_Shape.Area()` uzantı metodu, kooperatif `CancellationToken` ve ilerleme geri çağırımlı `OcctCompat.MeshShape(...)` yardımcısı ve `Message_ProgressIndicator` köprüsü `OcctProgressBridge`.
  - Tüm B-Rep, RAG, Freeform, Export, Validation, CLI prob ve test sınıfları `OCC.Core.*` ad alanlarına ve OCCT 8 API imzalarına taşındı (`OcctSmokeTests`).

---

## 3. `Message_ProgressRange` Yaşam Döngüsü ve Takılma Bekçisi (`fffbe74`, `fa1aabb`)

- **Yerel Sarkan İşaretçi (Dangling Pointer) ve İptal Yutma Düzeltmesi (`fffbe74`, `2026-12-25`):**
  - `OcctCompat`, `SolidBuilder`, `FreeformAutoSurfacingEngine`, `FreeformBrepAssembler` ve `PlanarPatchPromoter` içinde `progress.Start()` tarafından döndürülen `Message_ProgressRange` nesnelerinin, üst `OcctProgressBridge` yok edilmeden **önce** `using` ile elden çıkarılması zorunlu kılındı; yerel çağrı istisna attığında sarkan üst işaretçiye erişim riski ortadan kaldırıldı (`OcctSmokeTests`).
  - `ConversionPipeline` içindeki önizleme yazımı bloğunun `OperationCanceledException` istisnasını yutması engellendi (`catch (Exception ex) when (ex is not OperationCanceledException)`).
- **Takılma Bekçisi, İptal Tanısı ve Aşama Günlüğü (`fa1aabb`, `2026-12-25` — 15 dosya, +1.598 satır):**
  - `WorkerWatchdog` (229 satır): zaman açısından saf (test edilebilir) bekçi sınıfı iki ayrı takılma türünü izler:
    1. **0%-CPU takılması (`ZeroCpuStall`):** varsayılan `90 s` boyunca `%0` CPU atımı gelip ilerleme olmaması (`15 s` aralıklarla uyarı günlüğü üretir).
    2. **Sessiz worker (`WorkerSilent`):** varsayılan `30 s` boyunca named pipe üzerinden ne atım ne ilerleme gelmemesi.
  - `WorkerConversionService` bekçi tetiklendiğinde takılan çocuk süreci sonlandırıp zaman aşımı bildirir; `MainViewModel` hem bekçi tetiklenmesinde hem de `15 s` sessizlik (veya 0%-CPU sessizliği) sonrası kullanıcı iptalinde otomatik olarak tanı arşivi (`%TEMP%\meshsmith-diag-*.zip`) yakalar.
  - `StatusBarView.xaml` ve `MainWindow.xaml` içine her zaman erişilebilir **Export Diagnostics** düğmesi ve `Ctrl+Shift+D` kısayolu eklendi (`ExportDiagnosticsCommand`).
  - `WorkerProtocol` (`WorkerMessage`) geriye dönük uyumlu biçimde `detail`, `resolvedMode` ve `pid` alanlarıyla genişletildi; `ActivityClock`, `EtaEstimator`, `DiagnosticBundle`, `DiagnosticService` ve `Meshsmith.Worker` aşama günlüğü ve `%5` eşikli ilerleme kaydıyla güncellendi (`StallWatchdogTests`, `DiagnosticsAndLoggingTests`, `ActivityClockTests`).

---

## 4. Çekirdek Hata Düzeltmeleri, OCCT Korumaları ve `StepTextMender` (`5f0c996`)

- **Geniş Kapsamlı Çekirdek Düzeltme Paketi (`5f0c996`, `2026-12-25` — 20 dosya, +3.680 / -143 satır; `CoreFixesAndMenderTests`):**
  - **Primitif ve Periyodik Yüzey Düzeltmeleri:** eğik/eksen dışı koni oturtma (`Fitters.TryOffsetDirection`), çapraz delinmiş ve gönye kesimli periyodik silindir budama (`FaceBuilder` +679 satır, `UvProjector`), `MeshData.Diagonal` önbellekleme ve `ConversionPipeline.MeanRadius` hesaplaması düzeltildi.
  - **Çok Bölgeli Serbest Kenar ve `Auto` Modu Yönlendirmesi:** `SolidBuilder` içinde serbest kenarların çoklu bölge dikiş ataması iyileştirildi; `MeshModeClassifier` dikenli hortum rakoru (barbed hose fitting) ve onarılabilir delikli mekanik parçaları doğru biçimde `Prismatic`'e, organik kabuk ve tampon taramalarını `Freeform`'a yönlendirecek şekilde kalibre edildi.
  - **`StepTextMender` (1.440 satır):** ISO 10303-21 (Part 21) STEP dışa aktarım sonrasında tek geçişte çalışan, sorun yoksa dosyaya bayt düzeyinde hiç dokunmayan temiz-oda metin onarıcısı `StepExporter`'a bağlandı. Üç bilinen çapraz-CAD OCCT uyumsuzluğunu giderir:
    1. Sol-elli `TOROIDAL_SURFACE` `ADVANCED_FACE` sınır döngüsü yönelim uyuşmazlığı (SolidWorks ve Onshape uyumu).
    2. Sıkıştırılmış 3B `B_SPLINE_CURVE` uç noktalarının `VERTEX_POINT` koordinatlarından `(1e-7, 1e-2] mm` aralığındaki kaymasının yerine oturtulması.
    3. `1e-3 mm`'den kısa ve kiriş sapması `1e-6 mm` altındaki mikro-konik (`HYPERBOLA`/`PARABOLA`) kenarların `LINE` olarak düzleştirilmesi (Fusion 360 uyumu).
  - **OCCT 8.0.1 Savunmacı Korumaları ve İnce İlerleme:** `OcctCompat`, `SolidBuilder`, `PreviewMeshWriter`, `DeviationChecker` ve Freeform sınıflarına savunmacı kontroller, ince taneli ilerleme bildirimleri ve `CancellationToken` kapsaması eklendi.

---

## 5. Temiz-Oda Yeni Nesil Prizmatik Bölütleme ve Doğrusal Olmayan Fitter'lar (`6de742f`)

- **Prizmatik Motorun Yeni Nesil Mimarisi (`6de742f`, `2026-12-25` — 12 dosya, +5.520 / -155 satır; `NextGenPrismaticTests`):**
  - **Mesh ve Topoloji Sertleştirme:** `MeshWelder` simetri düzlemlerindeki IEEE-754 `-0.0` bit desenlerini kanonikleştirir; `MeshTopology` `atan2` tabanlı yüksek hassasiyetli dihedral açılar ve non-manifold radyal fan eşleştirmesi kullanır; `TriangleGrid` içi boş kabuk doğruluğu ve sıkı alt küme sınırlarıyla güncellendi.
  - **`HeightSurfaceFitter` (471 satır) & `RegionGrower`:** `OriginShiftedPlaneMoments` ile dünyadan uzak koordinatlarda O(1) artımlı, felaket iptaline dayanıklı düzlem momentleri; yerel ikinci dereceden yükseklik yüzeyi (`HeightQuadricFit`) ile gürültülü düz yüzeylerin gerçek eğri şeritlerden ayrılması; düzlemsellik-öncelikli tohumlama (flatness-first seeding) ve 2-düzlem EM bölme (`TwoPlaneSplitResult`).
  - **`NonlinearFitters` (2.139 satır):** tekilliksiz sönümlü Gauss-Newton / Levenberg-Marquardt çözücüleri ve yinelemeli GOM tarzı `k·sigma` aykırı değer budaması (`FitWithSigmaClipping`):
    - 5-DOF teğet-düzlem Gauss-Newton silindir (kısmi yaylar dâhil),
    - Tepe-noktasız (apex-free) 6-DOF Gauss-Newton koni (`ApexFreeCone` — `1°` sığ draft ve tek şerit pah yüzeylerinde tepe patlamasını önler),
    - Ağırlık merkezi kaydırılmış Levenberg-Marquardt küre ve yönelimden bağımsız enlem koruması,
    - Kısmi içbükey toroidal radyüs (90° × 90° fillet) fitter'ı.
  - **`PrimitiveClassifier` (+525 satır):** geçiş kenarı soyma (transition rim peeling) ve tam eşeksenli/eşmerkezli yüzey birleştirme.
  - **`GlobalConstraintAligner` (642 satır):** B-Rep yüz inşasından önce neredeyse paralel normal/eksenleri (`0.5°`), dik/kardinal yönleri, eşdüzlemli düzlemleri ve eşeksenli silindir/koni/torusları ortak referanslara oturtur; etkilenen tüm bölgelerin maksimum kalıntısı `<= fitTolerance` kaldığı sürece kabul eden kesinlikle monoton bir kısıt hizalama katmanıdır.

---

## 6. Freeform NURBS Fairing ve `O(N²)` Darboğazlarının Giderilmesi (`c3c3ad4`)

- **3. Fark Coons `JacobiPcgFairSolver` ve `SpatialQuadGrid` (`c3c3ad4`, `2026-12-25` — 9 dosya, +3.446 / -453 satır; `NextGenFreeformTests`):**
  - **`JacobiPcgFairSolver` (765 satır) & `FairNurbsSurfaceFitter` (+665 satır):** yoğun `O(kFree²)` matrisler yerine 7×7 şablonlu (satır başına en fazla 49 girdi, `O(kFree)` bellek) seyrek simetrik şerit operatörü (`BandedPatchNormalOperator`) ve matris-siz Jacobi ön-koşullu eşlenik gradyan (Jacobi-PCG) çözücüsü eklendi. Klasik 2. türev düzleştirmenin yol açtığı tepe/kavis ezilmesini gidermek için **3. bölünmüş fark Coons sapması (3rd divided-difference Coons-departure)** fairing enerjisi ve `>= 30°` burkulmuş köşelerde otomatik G¹ serbest bırakma koruması getirildi.
  - **`SpatialQuadGrid` (560 satır):** CSR hücre dizileri ve büyük dörtgenler için taşma listesi kullanan tekdüze 3B AABB ızgarası + 3B Amanatides-Woo DDA ışın izleme. `QuadMeshQuality` ve `CageSolidifier` içindeki `O(N²)` dörtgen kesişim ve ışın tarama darboğazlarını kaba kuvvetle birebir sonuç eşitliğini koruyarak ortadan kaldırdı.
  - **Artımlı Komşuluk ve Gereksiz Dikişin Kaldırılması:** `QuadTopologySanitizer` artımlı komşuluk güncellemeleriyle ölçeklendirildi; `PlanarPatchPromoter` hızlı ön-eleme (pre-screen) kazanıp gereksiz ara OCCT dikiş (`BRepBuilderAPI_Sewing`) çağrılarını eledi.

---

## Kazanımlar ve Çıkarılan Dersler

- **Matematiksel kalite ölçülebilir kapılara bağlandı:** `FreeformQualityAuditor` ve `BOPAlgo` öz-kesişim/boolean testleri sayesinde Class-A yüzeyleme artık öznel görsel incelemeye değil, sıfır C¹ iç düğüm, `<= 0.25°` ortanca G¹ kırılma ve `<= 520` yama gibi nicel eşiklere dayanıyor.
- **`NetOcc 8.0.1.1` göçü hem kooperatif iptali hem çapraz platform kapısını açtı:** `OcctProgressBridge` OCCT işlemlerini ortasında durdurabilmeyi sağlarken, aynı zamanda `Message_ProgressRange` elden çıkarma sırasının yerel bellek güvenliği için kritik olduğu öğrenildi (`fffbe74`).
- **Sessiz donmalar artık teşhis edilebilir:** `WorkerWatchdog` + 15 saniyelik sessiz iptalde otomatik tanı yakalama + **Export Diagnostics** (`Ctrl+Shift+D`), saha hatalarında karanlıkta kalma sorununu çözdü.
- **Temiz-oda sayısal çözücüler boru hattını geleceğe hazırladı:** Tepe-noktasız koniler, `k·sigma` budama, monoton kısıt hizalama, `O(kFree)` Jacobi-PCG fairing ve `SpatialQuadGrid`, büyük tarama ve filleted mekanik parçalardaki hem doğruluk hem ölçek sınırlarını aşarak Faz 6'daki çoklu platform taşınabilirliğine hazır bir çekirdek bıraktı.
