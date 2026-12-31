# Faz 9 — Wave 1: Stabilizasyon, Tam Birim Sistemi, Akıllı Delik Koruma ve CAD Endüstri Standartları (STEP AP242 / 3-2-1 Datum / DXF·SVG / HTML Rapor)

| Alan | Değer |
| :--- | :--- |
| **Tarih** | `2026-12-27` |
| **Commit Aralığı** | Çalışma dizini geliştirmesi (Wave 1; Faz 8 çalışma ağacı üzerine eklendi, henüz commit edilmedi; taban `HEAD`: `8cfcabf`, toplam `169` commit) |
| **Sürüm** | `0.3.0-dev` (Wave 1 — Faz 0 + Faz 9 + Faz 13 Çekirdek) |
| **Kanıt Kaynakları** | `tests/Meshsmith.Core.Tests/NoOcctNetNagWrapperTests.cs`, `.github/workflows/build-windows.yml`, `README.md`, `CHANGELOG.md`, `src/Meshsmith.Core/Import/InputUnitMode.cs`, `MeshReaders.cs`, `MeshUnitAdvisor.cs`, `src/Meshsmith.Core/Freeform/HoleClassifier.cs`, `ScanCleaner.cs`, `src/Meshsmith.Core/Export/StepSchema.cs`, `StepExporter.cs`, `StepTextMender.cs`, `CrossSectionExporter.cs`, `src/Meshsmith.Core/Fit/DatumAligner.cs`, `src/Meshsmith.Core/Report/MetrologyReportWriter.cs`, `src/Meshsmith.Core/Pipeline/AlignmentMode.cs`, `ConversionPipeline.cs`, `src/Meshsmith.Cli/Program.cs`, `src/Meshsmith.Worker/Program.cs`, `src/Meshsmith.App/*` |

---

## Özet

**Wave 1**, kullanıcı bildirimli sorunları (GitHub Issue #1 `obj_7_Body9`, Reddit `u/Big-Ratio8492` `razor5-Body`, birim uyumsuzlukları, yoğun taramalarda Prismatic faset dikiş kilitlenmesi ve Freeform montaj deliği dolması) kalıcı olarak kapatmak ve Meshsmith'in CAD çıktı/metroloji yığınını güncel endüstri standartlarına yükseltmek için üç ana sütunu tek uyumlu pakette birleştirir:

1. **Faz 0 (Stabilizasyon, Regresyon Kilitleri, Performans ve Windows CI):** `NoOcctNetNagWrapperTests` derleme zamanı koruması, Issue #1 ve `Big-Ratio8492` deterministik regresyon testleri, Freeform bellek içi önizleme mozaikleme optimizasyonu, `Ctrl+Shift+D` tanılama arşivi görünürlüğü, `.github/workflows/build-windows.yml` (saf LF) ve güncel `README.md` / `CHANGELOG.md`.
2. **Faz 9 (Birimler, Ölçek Güvenliği, Akıllı Delik Koruma ve Prismatic Faset Sigortası):** 5 birimli `InputUnitMode` (`auto|mm|cm|m|in`), dönüşüm öncesi `MeshUnitAdvisor` uyarı şeridi, `HoleClassifier` ile işlenmiş montaj deliklerini koruyan akıllı delik doldurma (`--fill-all-holes` kapatma seçeneği), küçük/inç taramalar için ölçek-göreli (`diag`) Freeform güvenlik sınırları ve yoğun organik taramalar için Prismatic faset dikiş sigortası.
3. **Faz 13 Çekirdek (CAD Endüstri Standartları):** Varsayılan **STEP AP242 (`AP242DIS`)** + `--step-schema ap214` geri dönüşü, **3-2-1 Mühendislik Datum Hizalaması** (`DatumAligner`, `--align-mode none|pca|datum`), **2B Kesit Eskiz Dışa Aktarımı** (`CrossSectionExporter`, XY/XZ/YZ **DXF R12 + SVG**, `--export-sections <dir>`) ve sıfır ağ / tek dosya **Çevrimdışı HTML Metroloji Raporu** (`MetrologyReportWriter`, `--html-report <path>`).

Tüm değişiklikler sıfır `System.Net*` ve sıfır `Occt.NET` değişmezlerini, mevcut Faz 8 metroloji/ısı haritası/Zebra özelliklerini, `InvariantCulture` biçimlendirmesini ve tüm `*.yml` / `*.sh` dosyalarında bayt düzeyinde saf LF satır sonlarını korur.

---

## Tamamlanan Bileşenler

### 1. Faz 0 — Derleme Koruması, Regresyon Kilitleri, Bellek İçi Önizleme, Windows CI ve Belgeler
- **`tests/Meshsmith.Core.Tests/NoOcctNetNagWrapperTests.cs`:** `PEReader` + `MetadataReader` ile `Meshsmith.Core.dll`, `Meshsmith.Cli.dll`, `Meshsmith.Worker.dll` ve (Windows'ta derlendiğinde) `Meshsmith.App.dll` meta verilerinde sıfır `Occt.NET` / `Occt.*` referansı garantiler (`referencesSeen > 10` boş geçiş korumasıyla); `src/` ve `tests/` altındaki tüm `.csproj` dosyaları ile `Directory.Build.props`/`targets` dosyalarını XML olarak tarar ve `.github/workflows/build-windows.yml` LF/koruma kurallarını doğrular.
- **Kullanıcı Bildirimli Regresyon Kilitleri (`Issue1RegressionTests`):** GitHub Issue #1 (`obj_7_Body9` dişli hortum rakoru) ve Reddit `u/Big-Ratio8492` (`razor5-Body` yuvalı blok) için sentetik deterministik ağ fikstürleri ile `Prismatic`, `Freeform` ve `Auto` modlarında hızlı, takılmasız, geçerli kapalı katı dönüşüm kilitleri.
- **Freeform Bellek İçi Önizleme Optimizasyonu (`ConversionPipeline.RunFreeform` / `FreeformBrepAssembler`):** Gereksiz ikinci diskten STEP okumasını (`TryReadStepShape`) kaldırarak `PreviewMeshWriter.BuildFromShape` işlemini doğrudan bellekteki doğrulanmış `TopoDS_Shape` üzerinde gerçekleştirir (`GC.KeepAlive` ve tam `DeviationStats` korunarak).
- **`.github/workflows/build-windows.yml` (saf LF):** `windows-latest` üzerinde `.NET 8.0.x` ile `Meshsmith.slnx` `Release` derlemesi, `Meshsmith.Core.Tests` ve `Meshsmith.App.Tests` koşumu, `win-x64` masaüstü yayını (`dist/Meshsmith-win-x64`), yayın paketinde zorunlu ikililerin (`Meshsmith.App.exe`, `Meshsmith.Worker.exe`, `Meshsmith.Core.dll`, `NetOcc.dll`, `quadremesh/meshsmith-quadremesh.exe`) varlığı, sıfır `Occt.NET*` / sıfır `System.Net` CLR meta veri denetimi ve canlı CLI/Worker duman testleri.
- **Tanılama Görünürlüğü ve Belgeler (`README.md`, `CHANGELOG.md`):** UI durum/iptal/hata bildirimlerinde `Export Diagnostics` (`Ctrl+Shift+D`) ve `%TEMP%\meshsmith-diag-*.zip` yolu açıkça gösterilir; `README.md` içindeki eski `OCCT 7.9.0` / `Occt.NET` ifadeleri `Open CASCADE 8.0.1` (`NetOcc 8.0.1.1`) ile güncellendi ve Faz 5/6/8 + Wave 1 yenilikleri `README.md` ve `CHANGELOG.md` (`[Unreleased] / [0.3.0-dev]`) içine işlendi.

### 2. Faz 9 — Tam Birim Sistemi, `MeshUnitAdvisor`, Akıllı Montaj Deliği Koruması ve Prismatic Faset Sigortası
- **5 Birimli `InputUnitMode` (`src/Meshsmith.Core/Import/InputUnitMode.cs`, `MeshReaders.cs` ve 6 okuyucu):** `Auto`, `Millimetres` (`mm`, ×1), `Centimetres` (`cm`, ×10), `Metres` (`m`, ×1000) ve `Inches` (`in`, ×25.4) desteği STL, OBJ, PLY, glTF, GLB ve FBX okuyucularının tamamında eski `TreatNumbersAsMillimetres` / `UnitToMillimetres` uyumluluğu korunarak kablolandı.
- **Dönüşüm Öncesi Birim Danışmanı (`src/Meshsmith.Core/Import/MeshUnitAdvisor.cs`):** `Auto` modunda birimsiz yoğun tarama (`>= 20.000` üçgen ve `diag < 15 mm`, örn. inç ölçekli taramalar), çok küçük (`diag < 2 mm`) veya aşırı büyük (`diag > 20.000 mm`) ağları tespit ederek WPF arayüzünde 1 tıkla birim değiştirme şeridi, CLI/JSON çıktısında ise açık uyarı üretir.
- **Akıllı Montaj Deliği Koruması (`src/Meshsmith.Core/Freeform/HoleClassifier.cs`, `ScanCleaner.cs`):** Açık sınır döngülerini dairesellik (`4πA/P²`), düzlemsellik RMS oranı, kenar/köşe düzenliliği ve kenar sayısına göre sınıflandırır; varsayılan olarak (`PreserveMountingHoles = true`, CLI kapatma `--fill-all-holes`) dairesel/işlenmiş montaj deliklerini korurken düzensiz tarayıcı iğne deliklerini doldurur.
- **Ölçek-Göreli Freeform Güvenliği:** `ScanCleaner` içinde `MaxHolePerimeterMm` eşiği `Math.Min(options.MaxHolePerimeterMm, 0.08 * diag)` ile sınırlandı; `ThinWallDetector`, `CageSolidifier`, `FairNurbsSurfaceFitter` ve `BoundaryContourCleaner` eşikleri küçük/inç ölçekli ağlarda güvenli kalacak şekilde `diag`'a göre ölçeklendi.
- **Prismatic Yoğun Tarama Faset Dikiş Sigortası (`ConversionPipeline.cs`):** Analitik kapsama `< %15` ve fasetli üçgen sayısı `> 15.000` olduğunda çok dakikalık yavaş dikiş/birleştirme döngüsüne girmeden kullanıcıyı `Freeform` moduna yönlendiren uyarı verir ve sınırlı tek geçişli kabuk yolunu kullanır.

### 3. Faz 13 Çekirdek — STEP AP242, 3-2-1 Datum Hizalaması, 2B DXF/SVG Kesitler ve Çevrimdışı HTML Raporu
- **STEP AP242 Varsayılan + AP214 Geri Dönüşü (`StepSchema.cs`, `StepExporter.cs`, `StepTextMender.cs`):** Varsayılan dışa aktarma şeması `AP242DIS` (`StepSchema.Ap242`) yapıldı, `--step-schema ap214` geri dönüşü eklendi, `Interface_Static.SetCVal("write.step.schema", ...)` iş parçacığı güvenli kilitle korundu ve `StepTextMender` + `ArtifactVerifier` ile AP242 gidiş-dönüş uyumluluğu doğrulandı.
- **3-2-1 Mühendislik Datum Hizalaması (`src/Meshsmith.Core/Fit/DatumAligner.cs`, `AlignmentMode.cs`):** Birincil düzlemsel oturma yüzeyi normalini `+Z` (`Z = 0`), ikincil silindir/koni ekseni veya dik düzlemi `+X`/`+Y`, birincil delik ekseni veya datum köşesini `(0, 0, 0)` konumuna hizalar (`det = +1`, ortonormal rijit matris); yeterli özellik yoksa dürüstçe PCA'ya geri döner ve dönüşüm matrisini önizleme ile metrolojiye aktarır.
- **2B Kesit Eskiz Dışa Aktarımı (`src/Meshsmith.Core/Export/CrossSectionExporter.cs`):** OCCT `BRepAlgoAPI_Section` ile XY, XZ ve YZ ana düzlemlerinde kesit alır; CAD uyumlu ASCII **DXF R12** (`LINE`, `CIRCLE`, `ARC`, `POLYLINE`) ve kendi kendine yeten **SVG** dosyaları (`*-xy/xz/yz.{dxf,svg}`) yazar (`--export-sections <dir>`).
- **Tek Dosya Çevrimdışı HTML Metroloji Raporu (`src/Meshsmith.Core/Report/MetrologyReportWriter.cs`):** Sıfır dış bağlantı/CDN/font ve sıfır `System.Net` (saf yönetimli HTML kaçışı) ile koyu/yazdırılabilir mühendislik raporu üretir: dosya/birim/şema/hizalama bilgileri, B-Rep & `ArtifactCheck` kararı, satır içi SVG yüzey dağılım çubuğu, ±mm sapma KPI kartları (`RMS`/`P50`/`P95`/`P99`/`Min·Max`/`Within ±tol %`) ve satır içi SVG işaretli sapma histogramı (`--html-report <path>`).

### 4. CLI, Worker IPC ve WPF Arayüz Kablolaması
- **CLI (`src/Meshsmith.Cli/Program.cs`):** `--units auto|mm|cm|m|in`, `--step-schema ap242|ap214`, `--align-mode none|pca|datum` (`--align` geri uyumlu), `--fill-all-holes`, `--export-sections <dir>`, `--html-report <path>` ve `MeshUnitAdvisor` uyarı çıktıları.
- **Worker IPC (`src/Meshsmith.Worker/Program.cs`, `WorkerProtocol.cs`, `WorkerConversionService.cs`):** Yeni seçenekler ve sonuç metaverileri (`StepSchema`, `AlignmentApplied`, `AlignmentMatrix4x4`, `UnitAdvisoryWarning`, `CrossSectionPaths`, `HtmlReportPath`) geriye dönük uyumlu taşınır.
- **WPF Arayüzü (`src/Meshsmith.App/*`):** 5 birimli seçici, dönüşüm öncesi `MeshUnitAdvisor` 1-tık düzeltme şeridi, AP242/AP214 şema ayarı, 3-2-1 datum hizalama seçimi, *Export 2D Sections* ve *Export Report* eylemleri ile `Ctrl+Shift+D` tanılama arşivi yol geri bildirimi.

---

## Doğrulama Sonuçları

- **`dotnet build Meshsmith.slnx -c Debug --nologo`:** `0` hata (tüm 6 proje derlendi).
- **`dotnet build Meshsmith.slnx -c Release --nologo`:** `0` hata (`0` uyarı, tüm 6 proje derlendi).
- **`Meshsmith.Core.Tests` (Release — tam paket):** **440/440 geçti** (`0` hata, `0` atlanan, `8 m 26 s`) — S13/MR2 Class-A gerçek tampon kabul kapıları, `NoOcctNetNagWrapperTests` (`3`), `LinuxPackagingTests` (`6`), `MacOsPackagingTests` (`4`), `HoleClassifierTests` (`5`), `UnitSystemAndAdvisorTests` (`37`, tüm okuyucular + `MeshWelder`/`MeshRepair`/`MeshData.Bounds` için NaN/Infinity dayanıklılık testi dahil), `ScaleSafetyTests` (`4`), `Issue1RegressionTests` (`4`), `StepAp242Tests` (`5`, 12 iş parçacıklı eşzamanlı AP242/AP214+kesit stres testi dahil), `DatumAlignerTests` (`6`), `CrossSectionExporterTests` (`4`), `MetrologyReportWriterTests` (`5`), `PrismaticFacetFuseTests` (`6`, `>50k` `RebuildAllFaceted` açık kabuk + `<4k`/`5k` `--strict-solid` doğrulama kilitleri dahil), `Wave1CliTests` (`6`, iç içe eksik çıkış klasörü oluşturma ve CLI `--strict-solid` çıkış kodu `5` kilitleri dahil), `DeviationMetrologyTests` (`11`) ve `Phase5PreviewMeshTests` (`6`) dahil.
- **`Meshsmith.App.Tests` (Release — tam paket):** **234/234 geçti** (`0` hata, `0` atlanan, `14 s`) — `NoNetworkTests` (`1`), `ThemeMatchTests` (`7`), `ContrastTests` (`22`), `AccessibilityTests` (`4`), `XamlIntegrityTests` (`4`), `ViewportMetrologyTests` (`7`), `Phase4UiParityTests` (`4`), `Wave1UiWiringTests` (`14`, `0.2.0` eski `settings.json` `inputUnits: 2 -> Metres` geçiş testi dahil) ve `WorkerConversionTests` (`8`) dahil.
- **Toplam:** **674 / 674** geçen test (`0` hata, `0` atlanan).
- **Bayt Düzeyinde LF Denetimi:** Depodaki `9/9` `*.yml`, `*.yaml` ve `*.sh` dosyasında (`.github/workflows/build-windows.yml` dahil) `0` adet `\r` (`0x0D`) ihlali doğrulandı.
- **Windows Yayın & Görsel Doğrulama:** `dotnet publish -c Release -r win-x64` çıktısı (`44` CLR referansı) sıfır `Occt.NET*` ve sıfır `System.Net*` ile doğrulandı; `Meshsmith.Worker.exe` (eksik argüman `exit=4`), `meshsmith-quadremesh.exe --help` (`exit=0`) ve canlı WPF `--shot` ekran görüntüsü görsel olarak onaylandı.
