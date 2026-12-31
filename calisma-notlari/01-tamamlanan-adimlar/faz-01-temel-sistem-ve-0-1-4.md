# Faz 1 — Temel Sistem, Süreç İzolasyonu, Üretim Dayanıklılığı ve `0.1.4` Tabanı

| Alan | Değer |
|---|---|
| **Tarih Aralığı** | `2026-11-08` – `2026-11-12` |
| **Commit Aralığı** | Git depo kökü `e25c522` (`2026-11-12`, `v0.1.4` temel commit'i; `2026-11-08`–`2026-11-11` arası önceki adımlar `.hermes/plans/` ve `HANDBOOK.md` kayıtlarıyla doğrulanmaktadır) |
| **Sürüm** | `0.1.0` → `0.1.1` → `0.1.2` → `0.1.4` (`v0.1.4`) |
| **Kanıt Kaynakları** | `IDEA.md`, `CHANGELOG.md` (`[0.1.4]`), `HANDBOOK.md` (§1–§10 giriş), `.hermes/plans/2026-11-08_*`, `.hermes/plans/2026-11-09_*`, `.hermes/plans/2026-11-10_*`, `git show --stat e25c522` |

---

## Özet

Faz 1, Meshsmith'in `IDEA.md` içindeki tek paragraflık vizyondan tamamen çevrimdışı çalışan, yerel OCCT çökmelerine karşı süreç bazında izole edilmiş, çıktısını diskten geri okuyarak doğrulayan ve 6 gerçek mekanik modelin tamamını sıfır çökmeyle geçerli katıya dönüştüren ilk halka açık masaüstü sürümüne (`0.1.4`) ulaştığı kuruluş dönemidir.

> **Git Geçmişi Notu:** Mevcut depodaki git geçmişi `2026-11-12` tarihli `e25c522` (`Meshsmith 0.1.4`, `146` dosya, `10,933` satır ekleme) kök commit'i ile başlamaktadır. `2026-11-08` ile `2026-11-11` arasındaki ilk kurulum, arayüz tasarımı, işçi süreci izolasyonu, `0.1.1`/`0.1.2` düzeltmeleri ve üretim dayanıklılık fazları (Phase 1, 2, 3, 3b ve 5) bu halka açık taban commit'te birleştirilmiş olup depodaki `.hermes/plans/` uygulama planları ve `HANDBOOK.md` (§1–§10) kayıtlarıyla birebir doğrulanmaktadır.

Bu fazın sonunda (`e25c522` / `v0.1.4`):
- `.NET 8`, `WPF`, `HelixToolkit.Wpf 3.1.2` ve `Occt.NET 7.9.0` tabanlı dört projeli çözüm (`Meshsmith.Core`, `Meshsmith.App`, `Meshsmith.Worker`, `Meshsmith.Cli`) oturtuldu.
- `Meshsmith.Core.Tests` **54**, `Meshsmith.App.Tests` **140** olmak üzere toplam **194** otomatik test yeşile döndü.
- Gerçek parçalardan oluşan 6 dosyalık korpus **6/6 geçerli katı, 0 çökme** ölçümüyle doğrulandı.

---

## 1. Proje Vizyonu ve İlk STL → STEP/IGES Çekirdek Boru Hattı (`2026-11-08`, `0.1.0`)

Projenin çıkış noktası `IDEA.md` ve `2026-11-08_132600-meshsmith-stl-to-step.md` planında netleştirildi: mekanik parçalara ait üçgen ağları (binary ve ASCII STL) hiçbir bulut servisi veya yapay zekâ çağrısı olmadan, tamamen çevrimdışı ve deterministik biçimde gerçek analitik yüzlere sahip düzenlenebilir **STEP AP214** ve **IGES 5.3 (BRep `modecr = 1`)** katılarına dönüştürmek.

İlk çekirdek mimarisi `Meshsmith.Core` altında (`net8.0-windows7.0`, `x64`, `Occt.NET 7.9.0`) kuruldu ve uçtan uca boru hattı (`ConversionPipeline.Run`) şu zincirle şekillendi:

1. **Okuma ve Kaynaklama:** `StlReader` ile üçgen çorbasının (`TriangleSoup`) okunması, `MeshWelder.Weld` ile paylaşımlı köşe ağına (`MeshData`) dönüştürülmesi ve `MeshTopology` ile kenar-komşuluk grafının çıkarılması.
2. **Bölütleme ve Primitif Tanıma:** `RegionGrower` ile dihedral açı tabanlı bölge büyütme ve `PrimitiveClassifier` içinde sırayla `FitPlane` → `FitCylinder` → `FitCone` sığdırması; uymayan bölgelerin `FacetedBuilder` yedek yoluna (fallback) ayrılması. Sığdırma toleransı model köşegenine bağlı olarak `clamp(2e-4 * diagonal, 1e-3, 0.5)` mm kuralına bağlandı.
3. **B-Rep İnşası ve Dikiş:** Her analitik bölge için `SurfaceFactory` → `BoundaryLoops.Extract` → `UvProjector.Project` → `CurveFitter2d` (doğru, yay, B-spline) → `FaceBuilder.Build` zinciriyle 2D pcurve kenarlı budanmış yüzler oluşturuldu; ardından `SolidBuilder.Sew` (`BRepBuilderAPI_Sewing`) ile katıya dikildi.
4. **Dışa Aktarım ve Raporlama:** `StepExporter` (`part.step`, AP214, mm), `IgesExporter` (`part.igs`, IGES 5.3 BRep, mm), `DeviationChecker` (iki yönlü mesh↔model sapma ölçümü), `FacesDocument` (`part-faces.json`) ve `ConversionReport` (`report.json`).

İlk çekirdek doğrulama katmanı **27** `Meshsmith.Core.Tests` testi ve dört yerleşik analitik fikstürle (`fixtures/cube_10.stl`, `fixtures/cylinder_r20_h30.stl`, `fixtures/cone_r30_r10_h20.stl`, `fixtures/washer_r30_r10_h10.stl`) kuruldu.

---

## 2. WPF Koyu CAD Arayüzü, Tema Disiplini ve Erişilebilirlik (`2026-11-08`)

`2026-11-08_151835-meshsmith-ui-redesign.md` planıyla ilk 28 satırlık yer tutucu pencere kaldırıldı ve "graphite instrument panel" (koyu CAD ölçüm aygıtı) yaklaşımıyla test edilebilir bir WPF masaüstü kabuğu kuruldu:

- **Katmanlı MVVM ve Bileşen Ayrımı:** Harici MVVM paketi eklenmeden ~120 satırlık `ObservableObject` ve `RelayCommand` / `AsyncRelayCommand` yazıldı. Tüm durum ve biçimlendirme `MainViewModel` içine alındı; dosya diyalogları (`IFileDialogService`), dönüştürme (`IConversionService`) ve STL probu (`IMeshProbe`) arayüzlerin arkasına çekildi. Pencere beş `UserControl` bileşenine bölündü: `TopBar`, `SourcePanel`, `ViewportPanel` (`HelixToolkit.Wpf 3.1.2` kullanan tek bileşen), `InspectorPanel` ve `StatusBarView`.
- **Tek Token Katmanı ve Otomatik Görsel Testler:** Tüm renk, yazı tipi, simge geometrisi (`StreamGeometry`) ve ölçüler `Themes/Tokens.xaml` ile `Themes/Controls.xaml` içine toplandı.
  - `ContrastTests`: WCAG 2.1 kontrast oranlarını (`TextPrimary` 15.6:1, `TextSecondary` 8.6:1, `Accent` 6.9:1 vb.) testle kilitledi.
  - `ThemeMatchTests`: Lejand renklerinin (`KindPlane`, `KindCylinder`, `KindCone`, `KindFaceted`) `Render/MeshPreview.cs` içindeki 3D materyallerle birebir aynı kalmasını zorunlu kıldı.
  - `XamlIntegrityTests` ve `GridColourTokenTests`: XAML derleme/kaynak bütünlüğünü ve ızgara renklerinin (`GridMinorColor`, `GridMajorColor`) token üzerinden okunmasını güvenceye aldı.
  - `AccessibilityTests`: Yalnızca simge içeren kontrollerde `AutomationProperties.Name` sayısını denetledi.
- **Uygulama Kimliği ve Başsız Kapılar:** `icon/icon_raw.png` kaynağından 10 boyutlu `app.ico` üretildi; `app.manifest` içine `PerMonitorV2` DPI, `longPathAware` ve `asInvoker` eklendi. Terminalden otomasyon ve görsel doğrulama için `--selftest` ve `--shot` başsız çalışma yolları kuruldu; `System.Windows.Data Error` sayısının `0` olması arayüz değişikliklerinin temel kabul kapısı haline getirildi.

Bu adımın ardından uygulama test projesi (`tests/Meshsmith.App.Tests`) oluşturuldu ve temel test toplamı **Core 27 / App 50** seviyesine çıktı.

---

## 3. İptal Desteği, Asenkron Prob ve `Meshsmith.Worker` İzole Süreç Mimarisi (`2026-11-08`)

İlk arayüzün gerçek kullanımında iki kritik mimari açık tespit edildi ve aynı gün art arda kapatıldı:

### 3.1 İptal, UI İş Parçacığı ve Geri Bildirim Düzeltmeleri
`2026-11-08_182513-meshsmith-fix-cancel-probe-export.md` planı ile:
- `CancellationToken`, `ConversionPipeline.Run` → `PrimitiveClassifier.Classify` → `IConversionService` → `MainViewModel` (`CancelCommand`) hattına işlendi (`PipelineCancellationTests`).
- UI iş parçacığını kilitleyen senkron STL probu `LoadFileAsync` ile iş parçacığı havuzuna taşındı; `LOADING` durumu eklendi.
- Çakışan yükleme ve dönüşüm işlemlerinde eski sonuçların ekrana sızmasını ve `Cancel` düğmesinin erken kaybolmasını önlemek için `_busyOperations` sayacı (`BusyOwnershipTests`) ile `_generation` / `_loadGeneration` kuşak denetimleri eklendi.
- Sessiz kalan veya yanlışlıkla `CONVERSION FAILED` başlığıyla gösterilen dışa aktarım hataları `COULD NOT OPEN FILE`, `Export unavailable: …` ve `Export failed: …` biçiminde ayrıştırıldı (`ErrorTitleTests`, `ExportFeedbackTests`).

### 3.2 `Meshsmith.Worker` Süreç İzolasyonu ve Named Pipe IPC
OCCT yerel C++ kodu olduğundan bozuk bir ağda oluşan `AccessViolationException` veya sonsuz döngü .NET içinden yakalanamıyor ve tüm uygulamayı düşürüyordu. `2026-11-08_195134-meshsmith-worker-isolation.md` planı ve `HANDBOOK.md` §3 uyarınca dönüşüm işi tamamen `Meshsmith.Worker.exe` konsol sürecine taşındı:

- **Named Pipe (`InOut`) Protokolü (`Ipc/WorkerProtocol.cs`):** OCCT STEP/IGES yazıcıları `stdout` akışına kendi istatistik çıktılarını bastığı için standart girdi/çıktı yerine rastgele adlandırılmış çift yönlü named pipe üzerinden satır başına bir JSON nesnesi (`progress`, `result`, `error`, `cancelled`) taşındı.
- **Çıkış Kodları:** `0` (sonuç gönderildi), `2` (hata raporlandı), `3` (iptal edildi), `4` (parametre/ebeveyn kaybı).
- **İptal ve Ebeveyn Ölümü Koruması (`WorkerConversionService`):** Uygulama iptal istediğinde pipe üzerinden `cancel` satırı gönderir; yerel OCCT çağrısında takılı kalan işçi **2 saniye** içinde kapanmazsa süreç ağacı sonlandırılır. Uygulama beklenmedik biçimde kapanırsa işçinin kontrol iş parçacığı pipe EOF algılar, iptal belirtecini tetikler ve **2 saniyelik watchdog** `Environment.Exit(3)` ile sahipsiz işçinin CPU tüketmesini engeller.
- **`%TEMP%` Temizliği ve Paylaşılan OCCT Yükü:** İptal edilen veya hata veren çalıştırmalar kendi çalışma klasörünü silerken başarılı çalışmalar kaydetme işlemi için klasörü korur; uygulama açılışında `TempSweeper` 24 saatten eski `%TEMP%\meshsmith-*` klasörlerini temizler (`TempCleanupTests`). Yaklaşık `104` yerel OCCT DLL'inin iki kez kopyalanmaması için `CopyConversionWorker` ve `PublishConversionWorker` MSBuild hedefleri `Meshsmith.Worker.*` dosyalarını doğrudan uygulamanın yanına kopyalayacak şekilde ayarlandı.

---

## 4. `0.1.1` → `0.1.2`: Gerçek Parça Düzeltmeleri ve SolidWorks Eksik Yüz Sorunu (`2026-11-08`–`2026-11-09`)

Gerçek STL dosyalarıyla yapılan ilk denemeler üç temel motor iyileştirmesini tetikledi (`HANDBOOK.md` §7–§9):

- **Tepe Noktası Başına Normal ve Bölge Bazlı Düşüş (`0.1.1`):** 4 üçgenli bir silindir şeridinin 6 köşesi olması nedeniyle üçgen başına normal gönderilen `FitCylinder` çağrısı metin mesh'lerinde `IndexOutOfRangeException` fırlatıyordu. Noktalar ve alan-ağırlıklı normaller benzersiz köşe başına tek döngüde üretilecek şekilde düzeltildi. Ayrıca OCCT'nin budamayı reddettiği tek bir bölgenin tüm parçayı düşürmesi yerine yalnızca o bölgenin fasetli bırakılması (per-region degradation) sağlandı. Bu aşamada `HANDBOOK.md` başlığı **Sürüm `0.1.1` · Core 31 / App 79** olarak kayda geçti.
- **SolidWorks Eksik Yüz Sorunu ve Tam Fasetli Fallback (`0.1.2`):** `0.1.1` çıktısı SolidWorks'te açıldığında eksik yüzler görüldü. Kök neden ölçülerek tespit edildi: kaynak mesh tamamen su geçirmezdi (`14,420` üçgen, `0` açık kenar), ancak sığdırılan analitik yüzeyler ile komşu tam fasetler arasında sığdırma artığı kadar boşluk kaldığından dikiş `27` serbest kenarla açık kabuk bırakıyordu. Dikiş toleransını büyütmek (`27 → 16 → 8 → 32 → 53` serbest kenar) veya budama toleransını daraltmak (`27 → 99` serbest kenar) sorunu çözmedi.
- **Kök Çözüm ve Çökme Koruması:** `SolidBuilder.Sew` sonrası gövde geçersizse tüm mesh'in üçgen başına bir yüz olacak şekilde tam fasetli katı olarak yeniden kurulması (`FACETED FALLBACK`) eklendi. Aynı dönemde `ShapeUpgrade_UnifySameDomain` çağrısının 6 gerçek parçanın 2'sinde geçersiz gövdeler üzerinde `AccessViolationException` ürettiği (yüz sayısı koruması olmadan 1,256 yüzlü gövdede dahi çöktüğü) saptandı ve birleştirme geçişi `BRepCheck_Analyzer` geçerlilik koşuluna bağlandı.

---

## 5. Üretim Dayanıklılık Fazları: Phase 1, 2, 3 ve 3b (`2026-11-09`)

`2026-11-09_213901-meshsmith-production-features.md` ana programıyla Meshsmith'in çıktısını kanıtlayan ve arızaları yeniden üretilebilir kılan dört faz (`Phase 1`, `Phase 2`, `Phase 3`, `Phase 3b`) TDD disipliniyle uygulandı (`Core 34 → 53`, `App 79 → 86`):

### 5.1 Phase 1 — Diskten Geri Okuma Doğrulaması (`ArtifactVerifier`)
- **Plan:** `.hermes/plans/2026-11-09_221447-phase-1-artifact-validation.md`.
- **Uygulama:** `Export/ArtifactCheck.cs` ve `Export/ArtifactVerifier.cs` eklendi. Yazılan STEP/IGES dosyası `STEPControl_Reader` / `IGESControl_Reader` ile diskten geri okunarak yüz sayısı, katı sayısı, hacim (±%0.5 tolerans) ve `BRepCheck_Analyzer` geçerliliği açısından bellek içi gövdeyle karşılaştırıldı (`Verified` / `Mismatch` / `Skipped`).
- **Maliyet ve Sınır:** Geri okuma maliyeti yüz başına yaklaşık **10 ms** ölçüldüğünden (12,767 yüzlü gövdede +120 sn, 7,787 yüzlü gövdede +39 sn), mutlu yolda `ConversionOptions.VerifyFaceLimit = 4,000` sınırı konuldu (`--verify` bayrağı sınırı aşarak doğrulamayı zorlar). İlk korpus koşusunda sıfır uyuşmazlık (`0 mismatch`) gözlendi (`Core 34 → 38`, ardından `40`).

### 5.2 Phase 2 — Otomatik Tanı Paketi (`DiagnosticBundle`)
- **Plan:** `.hermes/plans/2026-11-09_230005-phase-2-diagnostic-bundle.md`.
- **Uygulama:** Hata anında çalışma klasörü silindiği için, kullanıcının ekran görüntüsü göndermek yerine yeniden üretilebilir dosya paylaşabilmesi amacıyla `Services/DiagnosticBundle.cs` ve `Services/DiagnosticService.cs` yazıldı.
- Her dönüştürme veya yükleme hatasında UI iş parçacığı dışında `%TEMP%\meshsmith-diag-<yyyyMMdd-HHmmss>.zip` paketi oluşturulur: `diagnostic.txt` (sürüm, işletim sistemi, .NET, kültür, aşama, tam hata metni ve SHA-256), `log-tail.txt` (`meshsmith-app.log` dosyasının son 200 satırı) ve kaynak mesh ≤100 MB ise `model.stl` (büyükse yol/boyut/hash içeren `model.txt`). `SourcePanel.xaml` hata kartına **Save diagnostic bundle** (`SaveDiagnosticBundleCommand`) düğmesi eklendi (`App 79 → 85`, ardından `86`).

### 5.3 Phase 3 — Mesh Onarımı (`MeshRepair`)
- **Plan:** `.hermes/plans/2026-11-09_231500-phase-3-mesh-repair.md`.
- **Uygulama:** `Mesh/MeshRepair.cs` ile kaynaklama sonrasında ve sınıflandırma öncesinde çalışan, her müdahalesi `RepairReport` ile sayılan ve uyarılara yazılan beş adımlı onarım geçişi eklendi (`ConversionOptions.RepairMesh = true`, `MaxHoleEdges = 64`):
  1. Dejenere üçgenlerin (tekrarlı indeks veya alan ≤ `1e-12 · diagonal²`) atılması.
  2. Sarım yönünden bağımsız birebir kopya yüzlerin temizlenmesi.
  3. Kenar komşuluğu üzerinden BFS paritesi ve işaretli hacim kontrolüyle sarım yönünün (winding) tutarlı hale getirilmesi.
  4. **Yalnızca manifold yüzeylerde** (`NonManifoldEdges == 0`) en fazla 64 kenarlı deliklerin merkez fanıyla kapatılması (non-manifold yüzeyde delik kapatmanın hacmi bozup 20 açık kenarı bırakması ölçüldüğü için engellendi).
  5. Non-manifold kenarların onarılmadan raporlanması.
- Temiz fikstürlerde (`cube`, `cylinder`, `washer`, `cone`) onarımın sıfır değişiklik (`Changed == false`) yaptığı testle kilitlendi (`MeshRepairTests`, `Core 40 → 46`, ardından `47`).

### 5.4 Phase 3b — "Dosya Karardır" (`SolidVerdict`)
- **Plan:** `.hermes/plans/2026-11-09_233500-phase-3b-file-is-the-verdict.md`.
- **Kritik Keşif:** Korpus üzerindeki 6 model zorunlu geri okumayla test edildiğinde, bellek içi `BRepCheck` kontrolünden `valid=False` dönen 3 montaj parçasının (`P1`: 8 katı / `292,884.909 mm³`, `Part 2`: `292,884.922 mm³`, `Part 1`: 12,765 yüz / `907,065.632 mm³`) diske yazılan STEP dosyalarının aslında hatasız ve tam eşleşen yüz/hacim değerleriyle geri okunduğu görüldü. Bu durum, daha önce planlanan P4 dikiş fazının geçerlilik (validity) değil kalite (düzenlenebilir analitik yüz) sorunu olduğunu kanıtladı.
- **Uygulama:** `Pipeline/SolidVerdict.cs` (`SolidVerdict.Decide`) ile nihai karar kuralı getirildi:
  - Dosya doğrulandıysa karar dosyanındır (bellek içi gövde geçersiz olsa bile doğrulanmış dosya `valid=True` verir ve uyuşmazlığı uyarılara not eder; tersine dosya `Mismatch` ise gövde geçerli olsa dahi sonuç başarısız sayılır).
  - **Şüphe halinde doğrula (*verify when in doubt*):** Bellek içi gövde geçersiz göründüğünde `VerifyFaceLimit = 4,000` performans sınırı devre dışı bırakılır ve dosya mutlaka geri okunur; böylece bir performans sınırı asla yanlış ret kararına yol açmaz (`SolidVerdictTests`, 6 tablo durumu, `Core 47 → 53`).

---

## 6. Phase 5 & P5.1 — Kalıcı Ayarlar, Son Dosyalar, Pencere Konumu ve Canlılık (`2026-11-10`–`2026-11-11`)

`2026-11-10_210500-meshsmith-phases-5-6-8-9.md` ve `2026-11-10_212127-phase-5-settings-recent-window.md` planlarıyla uygulamanın masaüstü yazılımı olgunluğuna ulaşmasını sağlayan kalıcılık ve çalışma izleme katmanı eklendi (`Core 53 → 54`, `App 86 → 140`):

- **Ayar Deposu (`AppSettings`, `SettingsStore`):** `%LOCALAPPDATA%\Meshsmith\settings.json` (`version: 1`) üzerinde `repair`, `verifyArtifacts`, `defaultOutputFolder`, `recent` (en fazla 10 kayıt) ve `window` konumu saklandı. Geçici dosya + `File.Move(overwrite: true)` ile çökmeye dayanıklı yazım kullanıldı; bozuk veya eksik JSON hiçbir zaman açılışı engellemez. Seyrek JSON (`{"version":1}`) okunduğunda `bool` alanların sessizce `false` olmasını önlemek için pozisyonel record yerine `init`-özellik varsayılanlı record kullanıldı.
- **Ayarlar İletişim Kutusu ve İşçi Bayrakları (`SettingsDialog`, `SettingsViewModel`, `ConversionSettings`):** İletişim kutusu ayarların bir kopyasını düzenler; **OK** uygular, **Cancel** geri alır. `ConversionSettings` üzerinden `--repair`, `--verify` ve `--tolerance` bayrakları `Meshsmith.Worker.exe` sürecine geçirildi.
- **Son Dosyalar, Pencere Konumu ve Tek Sahip Kuralı (`RecentFiles`, `WindowPlacement`, `SessionSettings`):** Son 10 dosya tekrarları ayıklanarak en yeni başta tutulur; diskten silinmiş bir kayıt seçildiğinde hata fırlatmak yerine listeden düşer ve durum çubuğunda bildirilir. Pencere konumu `MonitorFromRect` / `GetMonitorInfoW` ile etkin monitörün çalışma alanına kıstırılır; `--shot` başsız yolu ayar deposunu asla sahiplenmez (`MainWindow()` deposuz kurucusu). Kapanış işleyicisinin oturum boyunca açılan son dosyaları ezmesini önlemek için `SessionSettings.ForClose` tek sahip kuralı getirildi.
- **Kültüre Dayanıklı Tolerans ve Tek Tıkla Yeniden Çalıştırma (`ToleranceInput`, `ReRunTests`):** Türkçe yerel ayardaki virgül (`0,05`) ve teknik veri sayfalarındaki nokta (`0.05`) biçimlerinin ikisini de kabul eden `ToleranceInput` yazıldı; dosya diyalogunu tekrar açmadan yeni toleransla yeniden dönüştürme (`Re-run`) eklendi.
- **P5.1 Canlılık İzleme (`ActivityClock`):** `386,266` üçgenli gerçek bir parçanın `sewing` aşamasında 10 dakikadan uzun süre %97 CPU harcarken ilerleme çubuğunun `%75` seviyesinde donmuş görünmesi üzerine, durum çubuğuna geçen süre ve 2 saniyelik işçi CPU nabzı eklendi (`2:13 · 97% CPU · no progress update for 1:40` ile gerçekten donmuş `worker silent for 0:08` ayrımı).

---

## 7. `0.1.4` Halka Açık Sürüm Tabanı ve Korpus Sonuçları (`2026-11-12`, `e25c522`)

`2026-11-12` tarihinde tüm bu temel sistem `e25c522` (`v0.1.4`) temel commit'i ile yayımlandı: `146` dosya, `10,933` satır kod, **`Meshsmith.Core` 54 test** ve **`Meshsmith.App` 140 test** yeşildeydi.

`HANDBOOK.md` §10 içinde `tools/corpus-run.py` ile kaydedilen `0.1.4` gerçek model korpus sonuçları (`Desktop\Lastik Solid\BLENDER`):

| Dosya | Üçgen | Süre (sn) | Yüz | Katı | Geçerli | Doğrulama (`artifact`) | Not |
|---|---:|---:|---:|---:|---|---|---|
| `ATLAS.stl` | 3,940 | 23 | 978 | 7 | yes | `verified` | 0.1 mm kabartma harfler, sıfır hacim (gerçek katı yok) |
| `IKI KATLI MONT P1.stl` | 2,784 | 7 | 2,784 | 8 | yes | `verified` | 8 kapalı kabuk; bellek içi kontrol başarısız, dosya doğrulandı |
| `IKI KATLI MONT P2.stl` | 11,636 | 30 | 5,821 | 2 | yes | `skipped` | `0.1.2`'de `AccessViolationException` idi, çözüldü |
| `IKI KATLI MONT Part 1.stl` | 12,765 | 109 | 12,765 | 2 | yes | `verified` | Girdide 23 açık + 21 non-manifold kenar; şüphe halinde doğrulama ~80 sn |
| `IKI KATLI MONT Part 2.stl` | 2,784 | 8 | 2,784 | 8 | yes | `verified` | `P1` ile aynı geometri |
| `IKI KATLI MONT.stl` | 14,420 | 46 | 7,787 | 10 | yes | `skipped` | Tam fasetli fallback (doğru ama hacimli STEP) |

**Sonuç:** **6/6 geçerli, 0 çökme** — Faz 1'in "güvenilir şekilde çalışan ürün" hedefi karşılandı. Bununla birlikte korpustaki dört parçanın hâlâ 1:1 fasetli fallback'e düşmesi, torus/küre primitiflerinin bulunmaması ve 386k üçgenli yoğun modellerin dönüştürülememesi Faz 2'nin doğrudan gündemini oluşturdu.

---

## Kazanımlar ve Çıkarılan Dersler

- **Yerel CAD çekirdeği ana süreçten mutlaka yalıtılmalıdır:** `Meshsmith.Worker` ve named pipe protokolü sayesinde OCCT'nin bellek erişim ihlalleri ve `stdout` çıktıları kullanıcı arayüzünü hiçbir zaman düşürmez veya iletişimi bozmaz.
- **Diske yazılan dosya, bellek içi gövdeden daha dürüst bir karardır:** `ArtifactVerifier` + `SolidVerdict` ayrımı, hem sahte başarısızlıkları (P1/Part 1/Part 2) ortadan kaldırdı hem de bozuk bir STEP dosyasının sessizce başarılı sayılmasını önledi; performans sınırlarının (`VerifyFaceLimit = 4,000`) karar mekanizmasını çarpıtmaması gerektiği kanıtlandı.
- **Geometrik sığdırma hataları tolerans kurcalayarak değil, kök neden ölçülerek çözülür:** Dikiş toleransını büyütmek serbest kenarları sıfırlamıyor (`27 → 16 → 8 → 32 → 53`), budama toleransını sıkmak daha da bozuyor (`27 → 99`); `ShapeUpgrade_UnifySameDomain` ise büyük gövdelerde değil geçersiz gövdelerde çöküyordu.
- **Onarım, temiz veride görünmez; bozuk veride şeffaf olmalıdır:** `MeshRepair` sağlıklı fikstürlerde sıfır değişiklik yapar, non-manifold yüzeylerde delik doldurmaz ve bozuk ağlardaki her değişikliği uyarılarda sayarak bildirir.
- **Yayınlanan paketin kendisi test edilmelidir:** `dotnet publish` kendi dosya listesine sahip olduğundan `occt/x64` (~104 DLL) ve 4 `Meshsmith.Worker.*` dosyasının açık publish hedefiyle paketlenmesi, zip'in Windows `bsdtar` ile sıkıştırılması ve temiz klasöre çıkarılarak `--selftest` çalıştırılması zorunlu yayın kapısı haline geldi.
- **Masaüstü ayrıntıları erken testle kilitlenmelidir:** Çakışan yükleme/dönüşüm durumları için `bool` yerine `_busyOperations` sayacı, seyrek JSON'da `init` varsayılanlı ayar kayıtları, kapanışta tek sahip kuralı (`SessionSettings.ForClose`), Türkçe/İngilizce ondalık ayracı (`ToleranceInput`) ve `{StaticResource}` hatalarını yakalayan sıfır binding-error `--shot` kapısı yüksek geri dönüşlü savunmalar sağladı.
