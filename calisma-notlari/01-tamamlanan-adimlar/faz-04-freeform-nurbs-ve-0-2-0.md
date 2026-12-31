# Faz 4 — Freeform NURBS Otomatik Yüzeyleme ve Sürüm `0.2.0`

| Alan | Bilgi |
| :--- | :--- |
| **Tarih Aralığı** | `2026-12-09` – `2026-12-12` |
| **Commit Aralığı** | `a3a2db5`..`942e5a3` (13 commit) |
| **Sürüm** | `0.2.0` (git etiketi `v0.2.0`) |
| **Kanıt Kaynakları** | `git log --reverse --stat a3a2db5^..942e5a3`, `CHANGELOG.md` (`[0.2.0]`), `README.md`, `src/Meshsmith.Core/Freeform/*`, `src/Meshsmith.Core/Import/*`, `native/quadremesh/*`, `tests/Meshsmith.Core.Tests/*`, `tests/Meshsmith.App.Tests/*` |

---

## Özet

Faz 4, Meshsmith'i yalnızca prizmatik mekanik parçaları tanıyan bir dönüştürücü olmaktan çıkarıp 3B taramaları ve organik geometrileri de doğrudan düzenlenebilir bikübik NURBS `STEP`/`IGES` gövdelerine çevirebilen çift motorlu bir CAD aracına dönüştürdü. Dört gün içinde 13 commit ile uçtan uca çevrimdışı Freeform NURBS boru hattı kuruldu, `.obj` ve `.ply` okuyucuları eklendi, `Prismatic` / `Freeform` / `Auto` modları CLI, `Meshsmith.Worker` ve WPF arayüzüne bağlandı, worker-izole `part-preview.bin` önizleme mimarisi devreye alındı ve toplam **450/450** geçen testle `0.2.0` sürümü yayınlandı.

---

## 1. Çevrimdışı Freeform NURBS Boru Hattı (Freeform Faz 1–5b)

`2026-12-09` ve `2026-12-10` tarihlerinde Freeform yüzeyleme motoru katmanlı biçimde sıfırdan inşa edildi:

- **Tarama Temizleme ve Tanılama (`a3a2db5`, `2026-12-09` — Phase 1):**
  - `ScanCleaner`, `ScanCleanOptions`, `SpatialSurfaceIndex` ve `ThinWallDetector` sınıfları eklendi (6 dosya, +1.990 satır; `ScanCleanerTests`).
  - İki yönlü gürültü giderme (bilateral denoising), yalıtılmış/küçük bileşen temizliği, iğne deliği (pinhole) kapatma, ince duvar (thin-wall) tespiti ve isteğe bağlı kanonik PCA eksen hizalama (`--align`) temelini oluşturdu.
- **Çevrimdışı Deterministik Quad Remesher (`b0ca0e5`, `2026-12-09` — Phase 2):**
  - BSD 3-Clause lisanslı Instant Meshes projesi, harici DLL bağımlılığı olmadan statik MSVC x64 başsız (headless) yürütülebilir dosya olarak derlendi ve depoya eklendi (`native/quadremesh/win-x64/meshsmith-quadremesh.exe`, `native/quadremesh/src/CMakeLists.txt`, `cli_main.cpp`, `LICENSE-InstantMeshes.txt`).
  - C# tarafında `IQuadRemesher`, `InstantMeshesRemesher`, `QuadMesh`, `QuadTopologySanitizer` ve `NativeLoader` entegrasyonu yazıldı (`QuadRemesherTests`).
- **Catmull-Clark Shrinkwrap, Katılaştırma ve Bikübik NURBS B-Rep Montajı (`60ad46c`, `2026-12-09` — Phase 3):**
  - `CageShrinkwrapFitter`, `CatmullClarkBezierEvaluator`, `CageSolidifier`, `PatchPacker`, `SubdToNurbsBuilder`, `FreeformBrepAssembler`, `FreeformOptions` ve `FreeformAutoSurfacingEngine` eklendi (9 dosya, +2.197 satır; `FreeformNurbsTests`).
  - Dörtgen (quad) kafes, Catmull-Clark shrinkwrap ile tarama yüzeyine oturtulup yamalar hâlinde paketlenerek bikübik B-spline yüzeylere ve geçerli OCCT B-Rep kabuk/katılarına dönüştürüldü.
- **CLI Yerel Kütüphane Yayını ve `Auto` Modu Kalibrasyonu (`6a01f28`, `2026-12-10` — Phase 5):**
  - `Meshsmith.Cli.csproj` hedefine OCCT yerel kütüphanelerinin yayınlanması eklendi ve `MeshModeClassifier` ince duvarlı otomotiv tamponları gibi taramaları doğru sınıflandırmak üzere kalibre edildi.
- **SolidWorks Boolean Uyumlu Katlanmasız C¹ NURBS ve Çarpışmasız Katılaştırma (`2231475`, `2026-12-10` — Phase 5b):**
  - `QuadMeshQuality` (695 satır) eklendi; `CageSolidifier`, `CageShrinkwrapFitter`, `SubdToNurbsBuilder` ve `QuadTopologySanitizer` güncellendi (+1.659 / -177 satır).
  - İnce duvarlı kapalı taramaların dış kabuğunu gerçek iç duvar üzerine çarpışmasız biçimde katılaştıran veya açık taramaları `--thicken <mm>` ile kalınlaştıran mekanizma, SolidWorks boolean işlemlerinden temiz geçecek şekilde katlanmasız (fold-free) C¹ NURBS yamaları üretecek biçimde sertleştirildi.

---

## 2. Yeni Girdi Formatları ve Uçtan Uca Bağlantı (Phase 4)

- **`.obj` ve `.ply` Okuyucuları + `Freeform`/`Auto` Kablolaması (`5619c47`, `2026-12-09`):**
  - `ObjMeshReader` ve hem ASCII hem binary (little-endian / big-endian) destekli `PlyMeshReader` sınıfları ortak `IMeshReader` kayıt defterine (`MeshReaders`) eklendi (`ObjPlyReaderTests`). Böylece desteklenen mesh girdi sayısı 6'ya çıktı: `.stl`, `.obj`, `.ply`, `.glb`, `.gltf`, `.fbx`.
  - `MeshModeClassifier`, `ConversionOptions`, `ConversionPipeline`, `ConversionResult`, `FacesDocument`, `Meshsmith.Cli`, `Meshsmith.Worker` IPC ve WPF arayüzü `Prismatic` / `Freeform` / `Auto` akışına bağlandı (26 dosya, +1.700 satır; `PipelineAndClassifierTests`, `FreeformUiWiringTests`).

---

## 3. Kararlılık, CLI Sıkılaştırması ve Masaüstü Arayüz Yenilemesi

`2026-12-10` tarihinde art arda 6 odaklı geliştirme adımıyla hem kararlılık hem de CLI/WPF kullanıcı deneyimi `0.2.0` seviyesine taşındı:

- **Çekirdek, IPC, Ayar ve Tanılama Düzeltmeleri (`d7a19fd`, `2026-12-10` — Phase 1):**
  - `ConversionPipeline`, `FreeformAutoSurfacingEngine`, `FreeformBrepAssembler`, `PlyMeshReader`, `StlMeshReader`, `DeviationChecker`, `DiagnosticBundle`, `EtaEstimator` ve `WorkerConversionService` üzerindeki kenar durumları giderildi (`Phase1StabilityTests`, `Phase1StabilityAppTests`).
- **Sıkı CLI Ayrıştırma ve Yeni Bayraklar (`acda2b4`, `2026-12-10` — Phase 2):**
  - `Meshsmith.Cli` ayrıştırıcısı sıkılaştırıldı; `InvariantCulture` biçimlendirmesi ve otomatik geçici dizin temizliği zorunlu kılındı (`Phase2CliTests`).
  - Yeni CLI bayrakları eklendi: `--mode prismatic|freeform|auto`, `--units auto|mm|m`, `--no-iges`, `--detail coarse|medium|fine`, `--target-quads`, `--crease`, `--hard-crease`, `--fill-holes`, `--denoise`, `--thicken`, `--align`, `--no-repair`, `--no-verify`, `--tolerance`.
  - `tools/corpus-run.py` betiği çoklu mesh formatlarını destekleyecek şekilde güncellendi.
- **Torus / Sphere / NURBS Görsel Göstergeleri (`c3e494f`, `2026-12-10` — Phase 3):**
  - Yüzey göstergesine (Surface Legend), Surface Mix çubuğuna ve 3B önizleme renk paletine `Torus`, `Sphere` ve `NURBS` türleri eklendi; uyarı metinleri için satır kaydırma (wrapping) ve yeni ikonlar tamamlandı (`FaceMixTests`, `ContrastTests`, `ThemeMatchTests`, `XamlIntegrityTests`).
- **Girdi Birimi Seçici, İsteğe Bağlı IGES ve Çocuk Süreç CPU Atımları (`52f5222`, `2026-12-10` — Phase 4):**
  - Kaynak ve ayarlar arayüzüne girdi birimi seçici (`Auto` / `mm` / `m`), isteğe bağlı IGES dışa aktarımı, `Auto-align scan axes (PCA)` seçeneği ve çalıştırma öncesi analitik tolerans geçersiz kılma eklendi.
  - `Meshsmith.Worker` ve `InstantMeshesRemesher` üzerinden çocuk süreç CPU etkinlik atımları (child CPU beats) ile zenginleştirilmiş Inspector metrikleri (NURBS ve duvar kalınlığı) arayüze taşındı (`Phase4UiParityTests`).
- **Worker-İzole `part-preview.bin`, İptal Edilebilir LOD Prob ve 3B Görünüm Araçları (`675c4c8`, `2026-12-10` — Phase 5):**
  - `PreviewMesh` ve `PreviewMeshWriter` ile ikili önizleme formatı (`part-preview.bin`) oluşturuldu; böylece büyük taramalar ve B-Rep önizlemeleri UI iş parçacığında OCCT tessellation çalıştırmadan, worker tarafından önceden üretilip yüklenebilir hâle geldi (`Phase5PreviewMeshTests`).
  - Büyük dosyalar için iptal edilebilir LOD prob (`FileDialogService`) ve 3B görünüm çubuğuna **Before / After** (kaynak mesh ↔ B-Rep katı) ile **CAD Boundary Edges** (topolojik CAD kenar katmanı) geçiş düğmeleri eklendi (`Phase5ViewportAndProbeTests`).
- **Çok Gövdeli Freeform ve `Auto` Modu Analitik Ön Kontrolü (`1555eeb`, `2026-12-10` — Phase 6):**
  - `FreeformAutoSurfacingEngine` çok bileşenli (multi-body) freeform ağlarını bileşen bazında bağımsız yüzeyleyip tek B-Rep içinde birleştirecek şekilde genişletildi; `QuadTopologySanitizer` bileşen başına dörtgen yönelimini düzeltti.
  - `MeshModeClassifier` içine analitik ön kontrol eklenerek `Auto` modunun prizmatik CAD parçaları ile organik 3B taramaları ayırt etme doğruluğu artırıldı (`Phase6FreeformTests`, `PipelineAndClassifierTests`).

---

## 4. Sürüm `0.2.0` Yayını ve Ölçülen Sonuçlar

- **Yayın Commit'i (`942e5a3`, `2026-12-12`):** Sürüm `0.2.0` (`v0.2.0`) etiketlendi, `CHANGELOG.md` güncellendi ve `README.md` iki yeni arayüz vitrin görseliyle (`docs/images/meshsmith-freeform-bumper.png`, `docs/images/meshsmith-prismatic-stand.png`) yenilendi.
- **Gerçek 3B Tarama Ölçümü (`S13_Custom_Bumper.stl`, `40,376` üçgen, `1703 × 400 × 602 mm`):**
  - **`882` bikübik NURBS yüz**, **`1` geçerli kapalı katı**, **`100.0%` teslim edilen geometri** (`0` fasetli yüz).
  - Ortanca sapma **`0.123 mm`** (p95 **`1.499 mm`**), otomatik **`3.00 mm`** ince duvar katılaştırma, `artifact=verified`.
  - Toplam süre: **`11.32 s`** (WPF arayüzü) / **`12.86 s`** (CLI).
- **Gerçek Prizmatik Ölçüm (`test_tube_stand.stl`, `5,188` üçgen):**
  - `20` düzlem, `18` silindir, `8` koni; `1` geçerli kapalı katı; `0.0205 mm` azami sapma; **`3.56 s`**.
- **Test ve Paket Doğrulaması:**
  - `Meshsmith.Core.Tests`: **263/263** (`0.1.6`'daki 223 testten yükseliş).
  - `Meshsmith.App.Tests`: **187/187** (`0.1.6`'daki 160 testten yükseliş).
  - Toplam: **450/450** geçen test (`0` hata).
  - Yayın paketi `Meshsmith-0.2.0-win-x64.zip` (`169,703,135` bayt, `SHA-256: E10FB28273F881999D8926723038C75E503EF3D90DB1A55B143501203B3CEFEE`) temiz arşiv açımından `--selftest` ve WPF/Worker `--shot` ile doğrulandı.

---

## Kazanımlar ve Çıkarılan Dersler

- **Uçtan uca çevrimdışı Freeform mimarisi kanıtlandı:** Tarama temizleme → statik Instant Meshes quad remeshing → Catmull-Clark shrinkwrap → bikübik NURBS paketleme → çarpışmasız katılaştırma zinciri, harici servis veya GPU gerekmeden 11–13 saniyede gerçek otomotiv taramalarını boolean-hazır katılara çevirebildi.
- **UI iş parçacığından OCCT izolasyonu şart:** `part-preview.bin` ile tessellation işinin tamamen `Meshsmith.Worker` tarafına taşınması, hem arayüz donmalarını hem de yerel OCCT çökmelerinin UI sürecini düşürmesini engelledi.
- **Sıkı CLI ve determinizm disiplinli testle korunur:** `InvariantCulture`, katı bayrak doğrulaması ve çok bileşenli/çok formatlı regresyon testleri, 450 testlik güçlü bir taban çizgisi oluşturdu.
- **Sonraki fazlara kalan teknik borç:** `0.2.0`'daki C¹ yama paketlemesi `S13_Custom_Bumper.stl` üzerinde 882 yüz ve p95 `1.499 mm` sapma üretti; daha kompakt, %100 C² sürekliliğe sahip Class-A yüzeyler ve tekillik sadeleştirmesi Faz 5'in ana odak noktası oldu.
