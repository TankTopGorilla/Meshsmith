# Meshsmith Mevcut Durum ve Altyapı Özeti

Bu belge; depo kök yapılandırmaları (`Meshsmith.slnx`, `Directory.Build.props`, `Directory.Build.targets`, `.gitattributes`, `LICENSE`), tüm 9 `.csproj` dosyası, `.github/workflows/*.yml`, `scripts/linux/*`, `scripts/macos/*` ve `git` çıktıları doğrudan incelenerek hazırlanmış güncel taban çizgisidir (`2026-12-27`).

---

## 1. Depo Taban Çizgisi

| Alan | Doğrulanmış Değer |
| :--- | :--- |
| **Aktif Dal ve Uzak Durum** | `master` (`origin/master` üzerinde **20 commit önde**: `## master...origin/master [ahead 20]`, çalışma dizininde Faz 7–11 / Wave 1–3 geliştirmeleri) |
| **Toplam Commit Sayısı** | `169` (`git rev-list --count HEAD`) |
| **Son Commit (`HEAD`)** | `8cfcabf` (`2026-12-25`) — *Avoid ValueTuple<Vector3, Vector3> OSR corruption on Linux .NET 8 in SpatialQuadGrid* |
| **`origin/master` Ucu** | `942e5a3` (`2026-12-12`) — *release: bump to 0.2.0, redesign README with UI showcase, and update CHANGELOG* |
| **En Son Etiketli Sürüm** | `v0.2.0` (`2026-12-12`; önceki etiketler: `v0.1.5` — `2026-11-18`, `v0.1.4` — `2026-11-12`; `CHANGELOG.md` içinde ayrıca `0.1.6` — `2026-11-28` ve `0.3.0-dev` Wave 1–3 kayıtlıdır) |
| **Çözüm Proje Sayısı (`Meshsmith.slnx`)** | **9 proje** (`6` `src/` uygulaması/kütüphanesi + `3` `tests/` projesi) |
| **Sürüm Alanları** | `Meshsmith.App.csproj`: `0.3.0` · `Meshsmith.Desktop.csproj`: `0.3.0` · `Meshsmith.Mcp`: `0.3.0` |

### `v0.2.0` Sonrası ve Wave 1–3 Geliştirme Özeti (`2026-12-23` – `2026-12-27`)

Yayınlanmış `v0.2.0` tabanının üzerine eklenen başlıca yenilikler:

- **OCCT Çekirdek Yükseltmesi (`3129eb6`):** `Occt.NET 7.9.0` yerine **`NetOcc 8.0.1.1`** (OCCT `8.0.1`) geçişi tamamlandı; `OcctCompat` ile işbirlikçi `OcctProgressBridge` iptali, `MeshShapeCopy` izolasyonu ve birleşik `NativeLoader.OcctGate` kilidi eklendi.
- **Class-A C² & G² Freeform NURBS (Faz 5 + Wave 1 + Wave 3):** Montaj deliği (`HoleClassifier` + `--lock-hole`) ve özellik sırtı koruması, çift yönlü simetri (`--symmetry`), `GenusAwareQuadBudget`, `MotorcyclePatchPacker`, paralel `JacobiPcgFairSolver` + eşleştirilmiş G¹/G² `FairNurbsSurfaceFitter` (`G2CurvatureJumpMedian`/`P90`, `C1Mult2InternalKnots == 0`), `AdaptivePatchRefiner` (`--no-adaptive-refine`), `PlanarPatchPromoter`, `FreeformQualityAuditor` ve `BOPAlgo` kalite kapıları.
- **Metroloji, Standartlar & Scan-Aware / Hibrit Motor (Faz 8 + Wave 1 + Wave 2):** `TriangleGrid.SignedDistanceToSurface`, `DeviationStats`, `PreviewMeshCodec` v3 ±mm Sapma Isı Haritası + 12-Bant Zebra Şeritleri, 5 birimli `InputUnitMode` + `MeshUnitAdvisor`, STEP AP242 varsayılanı, 3-2-1 `DatumAligner` (+ `DatumNormalOverride`), 2B DXF R12 / SVG kesitler (`CrossSectionExporter`), çevrimdışı HTML metroloji raporu (`MetrologyReportWriter`), `MeshDnaProfiler` (`< 0.5 s` 1M+ üçgen), `ScanAwarePrismaticPreprocessor`, `FastRansacSegmenter`, `FilletBridgeRecognizer`, `AxialConstraintRecognizer`, `ClusterSalvage` ve gerçek `HybridSurfacingEngine` (`--mode hybrid`).
- **`.3mf`, Yerel `stdio` MCP ve Çapraz Platform Avalonia Masaüstü (Wave 3):** Saf yönetimli `ThreeMfMeshReader`, `StepProbe`, sıfır-ağ 5 araçlı `Meshsmith.Mcp` sunucusu ve Windows/Linux/macOS üzerinde çalışan **Avalonia 11.3.10** `Meshsmith.Desktop` uygulaması + yazılım 3B CAD görüntüleyici.
- **Çapraz Platform ve CI:** `net8.0` çekirdek/MCP/Desktop hedeflemesi, RID duyarlı NetOcc paket kırpma, Linux (`linux-x64`) & macOS (`osx-arm64`) & Windows (`win-x64`) CI iş akışları ve paketleme betikleri (tamamı saf LF).

---

## 2. Proje Bazlı Hedef Çerçeve ve NuGet Bağımlılıkları (9 Proje)

Aşağıdaki tablo `Meshsmith.slnx` içindeki tüm **9** `.csproj` dosyasının doğrudan okunmuş mevcut değerlerini yansıtır:

| Proje | `TargetFramework` | Çıktı / Özellikler | Doğrudan NuGet Paketleri | Proje Referansları |
| :--- | :--- | :--- | :--- | :--- |
| `src/Meshsmith.Core/Meshsmith.Core.csproj` | `net8.0` | Sınıf Kütüphanesi | `NetOcc 8.0.1.1`, `geometry3Sharp 1.0.324`, `SharpGLTF.Core 1.0.7`, `AssimpNet 4.1.0` | — (içerik: `quadremesh/meshsmith-quadremesh[.exe]` ve `LICENSE-InstantMeshes.txt`) |
| `src/Meshsmith.Desktop/Meshsmith.Desktop.csproj` | `net8.0` | `WinExe`, Avalonia `11.3.10`, `Version=0.3.0` | `Avalonia 11.3.10`, `Avalonia.Desktop 11.3.10`, `Avalonia.Themes.Fluent 11.3.10`, `Avalonia.Fonts.Inter 11.3.10` | `Meshsmith.Core` + derleme/yayın bağımlılığı `Meshsmith.Worker` (`ReferenceOutputAssembly=false`) |
| `src/Meshsmith.App/Meshsmith.App.csproj` | `net8.0-windows` | `WinExe`, `UseWPF=true`, `PlatformTarget=x64`, `Version=0.3.0` | `HelixToolkit.Wpf 3.1.2`, `NetOcc 8.0.1.1` | `Meshsmith.Core` + derleme/yayın bağımlılığı `Meshsmith.Worker` (`ReferenceOutputAssembly=false`) |
| `src/Meshsmith.Mcp/Meshsmith.Mcp.csproj` | `net8.0` | `Exe` (yerel `stdio` MCP) | `NetOcc 8.0.1.1` | `Meshsmith.Core` |
| `src/Meshsmith.Worker/Meshsmith.Worker.csproj` | `net8.0` | `Exe` | `NetOcc 8.0.1.1` | `Meshsmith.Core` |
| `src/Meshsmith.Cli/Meshsmith.Cli.csproj` | `net8.0` | `Exe` | `NetOcc 8.0.1.1` | `Meshsmith.Core` |
| `tests/Meshsmith.Core.Tests/Meshsmith.Core.Tests.csproj` | `net8.0` | Test (`IsPackable=false`) | `NetOcc 8.0.1.1`, `Microsoft.NET.Test.Sdk 17.14.1`, `xunit 2.9.3`, `xunit.runner.visualstudio 3.1.4`, `coverlet.collector 6.0.4` | `Meshsmith.Core` |
| `tests/Meshsmith.App.Tests/Meshsmith.App.Tests.csproj` | `net8.0-windows` | Test (`UseWPF=true`, `PlatformTarget=x64`) | `NetOcc 8.0.1.1`, `Microsoft.NET.Test.Sdk 17.14.1`, `xunit 2.9.3`, `xunit.runner.visualstudio 3.1.4`, `coverlet.collector 6.0.4` | `Meshsmith.App` + derleme bağımlılığı `Meshsmith.Worker` (`ReferenceOutputAssembly=false`) |
| `tests/Meshsmith.Desktop.Tests/Meshsmith.Desktop.Tests.csproj` | `net8.0` | Test (`IsPackable=false`) | `Avalonia.Headless.XUnit 11.3.10`, `Microsoft.NET.Test.Sdk 17.14.1`, `xunit 2.9.3`, `xunit.runner.visualstudio 3.1.4` | `Meshsmith.Desktop`, `Meshsmith.Core` + derleme bağımlılığı `Meshsmith.Worker` (`ReferenceOutputAssembly=false`) |

*(Not: Çözüm dışındaki yardımcı araç `tools/sweep/RecognitionSweep.csproj` da `net8.0` hedefler ve OCCT olmadan yalnızca `Meshsmith.Core`'a referans verir.)*

> **OCCT ve Ağ Güvenliği Notu:** `NoOcctNetNagWrapperTests` tüm `.csproj` dosyaları ile derlenmiş `Core`, `Cli`, `Worker`, `Mcp`, `Desktop` ve `App` ikililerinde sıfır `Occt.NET*` referansını (ve `Meshsmith.Mcp` için sıfır `System.Net*` kuralını), `NoNetworkTests` WPF/Core/Worker için sıfır `System.Net*` kuralını, `DesktopAssemblyAuditTests` ise `Meshsmith.Desktop` için sıfır `Occt.NET*` / sıfır `System.Net*` / sıfır WPF / sıfır doğrudan `NetOcc` kuralını derleme zamanında doğrular.

---

## 3. Test Takımı Yapısı ve Kapsamı (3 Test Projesi)

Depodaki test altyapısı xUnit (`2.9.3`) üzerine kurulu **üç** test projesinden oluşur:

- **`tests/Meshsmith.Core.Tests/` — toplam `105` `.cs` dosyası (`458` test metodu bildirimi):**
  - 7 dosya biçimi içe aktarma (`.3mf` dahil), birim sistemi ve `MeshUnitAdvisor`, mesh sağlık/onarım/özellik-koruyucu desimasyon, Prismatic/Scan-Aware/`FastRansacSegmenter`/torus/küre/ekstrüzyon/radyus köprüleme/eksenel kısıt tanıma, RAG ve `ClusterSalvage` dikiş merdiveni, açık kabuk politikası, STEP AP242/AP214 & `StepTextMender` & `StepProbe`, 3-2-1 `DatumAligner`, 2B DXF/SVG kesitler, HTML metroloji raporu, Class-A G² Freeform NURBS / `AdaptivePatchRefiner` / `GenusAwareQuadBudget` / `HoleClassifier` / S13 & MR2 tampon kabul kapıları, gerçek `HybridSurfacingEngine` (`Flag_Pole_2_Scan` dahil), canlı `Meshsmith.Mcp` `stdio` oturumu, CLI (`Wave1/2/3CliTests`), çapraz platform `NativeLoader`, `LinuxPackagingTests`, `MacOsPackagingTests` ve `NoOcctNetNagWrapperTests`.

- **`tests/Meshsmith.App.Tests/` — toplam `50` `.cs` dosyası (`217` test metodu bildirimi):**
  - Windows WPF `MainViewModel` eşzamanlılık/iptal/tanılama, `WorkerConversionService` ve `WorkerWatchdog` kilitlenme senaryoları, durum çubuğu ETA ve etkinlik saati, ayar/tercih/pencere konumu kalıcılığı, 3B önizleme ve metroloji/ısı haritası/Zebra/Class-A inceleme, Wave 1/2/3 UI kablolaması (`Wave1UiWiringTests`, `Wave2UiWiringTests`, `Wave3WpfWiringTests`), XAML bütünlüğü, tema/kontrast/erişilebilirlik ve `NoNetworkTests`.

- **`tests/Meshsmith.Desktop.Tests/` — toplam `5` `.cs` dosyası (`17` test metodu bildirimi):**
  - `TestAppBuilder.cs` (Avalonia Headless test sunucusu), `DesktopViewModelTests.cs` (`MainViewModel` + başsız `MainWindow` ve `CadViewportControl` çizimi), `CadSoftwareRendererTests.cs` (tüm 3B görüntüleme/kaplama modları, kamera, yüz seçimi ve bozuk geometri dayanıklılığı), `DesktopWorkerIntegrationTests.cs` (canlı `Meshsmith.Worker` IPC gidiş-dönüş ve v3 `PreviewMeshData` çizimi), `DesktopAssemblyAuditTests.cs` (`PEReader` + kaynak + `.csproj` sıfır `Occt.NET*`/`System.Net*`/WPF/doğrudan `NetOcc` denetimi).

---

## 4. Çapraz Platform Derleme, Paketleme ve CI Altyapısı

### MSBuild RID Seçimi ve Temiz Paketleme (`Directory.Build.props` & `Directory.Build.targets`)

- **`Directory.Build.props`:**
  - `<Deterministic>true</Deterministic>` ve `<NetOccModules>FoundationClasses;ModelingData;ModelingAlgorithms;DataExchange</NetOccModules>` ayarlarını tüm projelere ortak uygular.
  - Verilen `RuntimeIdentifier` değerini (veya RID-bağımsız derlemelerde ana işletim sistemini) 4 hedef NetOcc RID'inden birine (`win-x64`, `win-x86`, `linux-x64`, `osx-arm64`) normalize ederek `_MeshsmithTargetRid` ve `_MeshsmithNetOccRuntimePackage` değişkenlerini hesaplar.
- **`Directory.Build.targets`:**
  - `_MeshsmithTrimForeignNetOcc` (`AfterTargets="ResolvePackageAssets"`): Yalnızca aktif `_MeshsmithTargetRid` ile eşleşen `netocc.runtime.<rid>` paketinin yerel dosyalarını korur; diğer platformlara ait OCCT kütüphanelerini çıktıdan eler.
  - `_MeshsmithSelectQuadRemeshForPublish` (`AfterTargets="ComputeFilesToPublish"`): Windows dışı yayınlarda `meshsmith-quadremesh.exe` dosyasının pakete sızmasını engeller ve diskte varsa hedef RID'e ait `native/quadremesh/<rid>/meshsmith-quadremesh` ikilisini `quadremesh/meshsmith-quadremesh` konumuna ekler.

### Platform Paketleme Betikleri (`scripts/linux/` ve `scripts/macos/`)

Linux (`linux-x64`) ve macOS Apple Silicon (`osx-arm64`) dağıtımları artık **tam çapraz platform masaüstü + MCP + başsız CAD takımını** (`Meshsmith.Desktop` Avalonia 11.3.10 + `Meshsmith.Mcp` + `Meshsmith.Cli` + `Meshsmith.Worker` + `Meshsmith.Core` + paylaşılan yerel OCCT/Avalonia/Assimp/Instant Meshes kütüphaneleri) tek birleşik arşivde sunar. Windows-özel WPF (`Meshsmith.App`) yalnızca Windows (`win-x64`) iş akışında derlenir ve paketlenir. Yukarı akış `NetOcc 8.0.1.1` kısıtı gereği macOS yalnızca Apple Silicon (`osx-arm64`), Linux ise yalnızca `linux-x64` destekler.

| Platform | Betikler | Görev |
| :--- | :--- | :--- |
| **Linux (`linux-x64`)** | `scripts/linux/build-quadremesh.sh`, `scripts/linux/build-assimp.sh`, `scripts/linux/package.sh`, `scripts/linux/publish-linux.ps1` | Instant Meshes ELF x86-64 derleme; harici `libminizip` bağımlılığı olmayan FBX-only Assimp `v4.1.0` (`libassimp.so`) derleme; `Cli` + `Worker` + `Mcp` + `Desktop` birleşik `dist/Meshsmith-linux-x64/` + `.tar.gz` + `.sha256` üretimi (yabancı RID/PDB temizliği, ELF/`ldd`/CLR/sıfır-`Occt.NET` denetimli); Windows üzerinden çapraz yayın (`publish-linux.ps1`). |
| **macOS (`osx-arm64`)** | `scripts/macos/build-quadremesh.sh`, `scripts/macos/build-assimp.sh`, `scripts/macos/package.sh`, `scripts/macos/publish-macos.ps1` | Instant Meshes (`ext/tbb` arm64 uyarlamalı) Mach-O arm64 derleme; FBX-only Assimp `v4.1.0` (`libassimp.dylib`, `zutil.h` SDK yaması, `@rpath` + ad-hoc `codesign`); `Cli` + `Worker` + `Mcp` + `Desktop` birleşik `dist/Meshsmith-osx-arm64/` + `.tar.gz` + `.sha256` üretimi (`AnyCPU` IL, Mach-O `arm64`/`otool -L`/CLR/sıfır-`Occt.NET` denetimli, `xattr -dr com.apple.quarantine` rehberli); Windows üzerinden çapraz yayın (`publish-macos.ps1`). |

### GitHub Actions CI İş Akışları ve Satır Sonu Kuralı

- **`.github/workflows/build-windows.yml`** (`windows-latest`, saf LF):
  - Tam 9-projeli `Meshsmith.slnx` `Release` derlemesi (`fixtures/reference_sample.step` yer tutucu yönetimiyle) -> `Meshsmith.Core.Tests` + `Meshsmith.App.Tests` + `Meshsmith.Desktop.Tests` koşumu -> `Meshsmith.App`, `Meshsmith.Mcp` ve `Meshsmith.Desktop` (`win-x64`) yayını -> üç yayın paketinde zorunlu ikililer ve CLR meta verisinde sıfır `Occt.NET*` / sıfır `System.Net*` denetimi -> canlı Windows CLI/Worker/quadremesh ve **`Meshsmith.Mcp.exe` `stdio` `initialize`/`tools/list`** duman testleri -> `Meshsmith-win-x64.zip`, `Meshsmith-Desktop-win-x64.zip`, `Meshsmith-Mcp-win-x64.zip` (+ `.sha256`) artifact yüklemesi.
- **`.github/workflows/build-linux.yml`** (`ubuntu-latest`, saf LF):
  - `libfontconfig1` dahil araç zinciri kurulumu -> `build-quadremesh.sh` ve `build-assimp.sh` -> `Core`, `Cli`, `Worker`, `Mcp`, `Desktop`, `Core.Tests`, `Desktop.Tests` `Release` derlemesi -> `Meshsmith.Core.Tests` + `Meshsmith.Desktop.Tests` koşumu -> `package.sh` ile birleşik paketleme -> ELF/`ldd`/`readelf` (sıfır `libminizip`), `LinuxPackagingTests`, `Core`/`Cli`/`Worker`/`Mcp`/`Desktop` sıfır `System.Net`/`Occt.NET` ve SHA-256 doğrulaması -> canlı CLI (`cylinder`, `cube`, `washer`, `clamp`, `glb`, `fbx`, `probe`), `meshsmith-quadremesh`, `Meshsmith.Worker` (`exit 4`) ve **`Meshsmith.Mcp` `stdio`** duman testleri -> `Meshsmith-linux-x64` artifact yüklemesi.
- **`.github/workflows/build-macos.yml`** (`macos-latest` / Apple Silicon `arm64`, saf LF):
  - `build-quadremesh.sh` ve `build-assimp.sh` -> `Core`, `Cli`, `Worker`, `Mcp`, `Desktop`, `Core.Tests`, `Desktop.Tests` `Release` derlemesi -> `Meshsmith.Core.Tests` + `Meshsmith.Desktop.Tests` koşumu -> `package.sh` ile birleşik paketleme -> tüm `.dylib` ve ikililerde Mach-O `arm64`, `otool -L` (sıfır `/opt/homebrew/` ve `/usr/local/` sızıntısı), yönetimli CLR ve `Core`/`Cli`/`Worker`/`Mcp`/`Desktop` sıfır `System.Net`/`Occt.NET` denetimi -> canlı CLI (`cylinder`, `probe`, `clamp`, `fbx`), `meshsmith-quadremesh` ve **`Meshsmith.Mcp` `stdio`** duman testleri -> `Meshsmith-osx-arm64` artifact yüklemesi.
- **`.gitattributes`:** Windows'ta `core.autocrlf=true` etkin olsa bile `*.sh`, `*.yml` ve `*.yaml` dosyaları için `text eol=lf` zorunlu kılar. Bu kural `LinuxPackagingTests`, `MacOsPackagingTests` ve `NoOcctNetNagWrapperTests` tarafından bayt düzeyinde test edilir.

---

## 5. Çevrimdışı Çalışma Garantisi ve Lisans

- **Sıfır Ağ ve Sıfır `Occt.NET` Garantisi (`NoNetworkTests`, `NoOcctNetNagWrapperTests`, `DesktopAssemblyAuditTests` & paketleme denetimleri):**
  - `PEReader` ile derlenmiş `Meshsmith.App.dll`, `Meshsmith.Desktop.dll`, `Meshsmith.Mcp.dll`, `Meshsmith.Core.dll`, `Meshsmith.Worker.dll` ve `Meshsmith.Cli.dll` ikililerinin tüm `AssemblyReferences` ve `TypeReferences` meta verileri taranır; doğrudan veya dolaylı herhangi bir `System.Net*` veya `Occt.NET*` referansı görülürse derleme/test başarısız olur.
- **Lisans (`LICENSE`):**
  - **MIT + Commons Clause v1.0** (telif hakkı `2026 Berke Altay`; kaynak kodu açık / *source-available*, OSI anlamında açık kaynak değildir).
  - Ticari işler dahil her amaçla kullanım, değiştirme ve lisans metniyle paylaşım serbesttir; yazılımın kendisini veya değeri büyük ölçüde Meshsmith'ten türeyen bir ürün/hizmeti ücret karşılığı satmak yasaktır.
  - Üçüncü parti bileşenler kendi lisanslarını korur: `OCCT 8.0.1` (`LGPL v2.1 + OCCT Exception v1.0`), `NetOcc` (`MIT`), `Avalonia UI 11.3.10` (`MIT`), `SkiaSharp 2.88.9` (`MIT`), `HarfBuzzSharp 8.3.1.1` (`MIT` / `Old MIT`), `Instant Meshes` (`BSD 3-Clause`), `HelixToolkit.Wpf` (`MIT`), `geometry3Sharp` (`BSL-1.0`), `SharpGLTF.Core` (`MIT`), `AssimpNet` (`MIT`) / `assimp` (`BSD 3-Clause`).

---

## 6. Temel Derleme, Test ve Yayın Komutları

### Windows (PowerShell 5.1 / .NET 8 SDK)

```powershell
# Tüm 9-projeli çözümü derle (WPF + Avalonia Desktop + MCP + Worker + CLI + Core + 3 Test projesi)
dotnet build Meshsmith.slnx -c Release

# Tüm test takımlarını çalıştır (Core.Tests + App.Tests + Desktop.Tests)
dotnet test Meshsmith.slnx -c Release

# Windows paketlerini yayınla (win-x64)
dotnet publish src/Meshsmith.App/Meshsmith.App.csproj -c Release -r win-x64 --self-contained false -o dist/Meshsmith-win-x64
dotnet publish src/Meshsmith.Desktop/Meshsmith.Desktop.csproj -c Release -r win-x64 --self-contained false -o dist/Meshsmith-Desktop-win-x64
dotnet publish src/Meshsmith.Mcp/Meshsmith.Mcp.csproj -c Release -r win-x64 --self-contained false -o dist/Meshsmith-Mcp-win-x64

# Windows'tan Linux veya macOS paketlerini çapraz yayınla
.\scripts\linux\publish-linux.ps1
.\scripts\macos\publish-macos.ps1
```

### Linux (`linux-x64`) ve macOS Apple Silicon (`osx-arm64`)

```bash
# Çapraz platform projeleri derle ve Core + Desktop testlerini koş
dotnet build src/Meshsmith.Core/Meshsmith.Core.csproj -c Release
dotnet build src/Meshsmith.Cli/Meshsmith.Cli.csproj -c Release
dotnet build src/Meshsmith.Worker/Meshsmith.Worker.csproj -c Release
dotnet build src/Meshsmith.Mcp/Meshsmith.Mcp.csproj -c Release
dotnet build src/Meshsmith.Desktop/Meshsmith.Desktop.csproj -c Release
dotnet test tests/Meshsmith.Core.Tests/Meshsmith.Core.Tests.csproj -c Release
dotnet test tests/Meshsmith.Desktop.Tests/Meshsmith.Desktop.Tests.csproj -c Release

# Linux yerel bileşenler + birleşik arşivleme (Desktop + MCP + CLI + Worker)
./scripts/linux/build-quadremesh.sh
./scripts/linux/build-assimp.sh
./scripts/linux/package.sh

# macOS Apple Silicon yerel bileşenler + birleşik arşivleme (Desktop + MCP + CLI + Worker)
bash scripts/macos/build-quadremesh.sh
bash scripts/macos/build-assimp.sh
bash scripts/macos/package.sh
```
