# Faz 6 — Çapraz Platform `.NET 8`, macOS / Linux Paketleme ve Linux OSR Düzeltmesi

| Alan | Bilgi |
| :--- | :--- |
| **Tarih Aralığı** | `2026-12-25` (güncel `HEAD`) |
| **Commit Aralığı** | `9c42742`..`8cfcabf` (6 commit) |
| **Sürüm** | `0.2.0` sonrası geliştirme (güncel `HEAD`: `8cfcabf`) |
| **Kanıt Kaynakları** | `git log --reverse --stat c3c3ad4..HEAD`, `git show 8cfcabf`, `Directory.Build.props`, `Directory.Build.targets`, `.gitattributes`, `src/Meshsmith.Core/NativeLoader.cs`, `native/quadremesh/src/CMakeLists.txt`, `.github/workflows/build-macos.yml`, `.github/workflows/build-linux.yml`, `scripts/macos/*`, `scripts/linux/*`, `tests/Meshsmith.Core.Tests/*` |

---

## Özet

Faz 6, Faz 5'te tamamlanan `NetOcc 8.0.1.1` geçişinin açtığı çapraz platform fırsatını gerçeğe dönüştürdü. Başsız CAD projeleri (`Meshsmith.Core`, `Meshsmith.Cli`, `Meshsmith.Worker`, `Meshsmith.Core.Tests`) Windows'a bağımlı `net8.0-windows7.0` hedefinden saf **`net8.0`** hedefine taşındı; MSBuild, RID-farkında `NetOcc` ve `quadremesh` yerel bileşen seçimiyle donatıldı; hem **macOS Apple Silicon (`osx-arm64`)** hem **Linux (`linux-x64`)** için eksiksiz yerel derleme/paketleme betikleri, GitHub Actions CI iş akışları ve paket doğrulama testleri eklendi. Fazın son commit'inde (`8cfcabf`), Linux x64 `.NET 8` RyuJIT'te keşfedilen `ValueTuple<Vector3, Vector3>` On-Stack Replacement (OSR) bellek bozulması düzeltilerek tüm platformlarda deterministik ve birebir aynı sonuçlar garanti altına alındı.

---

## 1. Yayın Çıktılarının Dışlanması ve Çapraz Platform `net8.0` Hedefleme (`9c42742`, `5600e80`)

- **`dist/` Dışlaması (`9c42742`, `2026-12-25`):** Platform paketleme çıktılarının depo durumunu kirletmemesi için `dist/` dizini `.gitignore` dosyasına eklendi.
- **Çapraz Platform `net8.0` ve RID-Farkında Yerel Paketleme (`5600e80`, `2026-12-25` — 21 dosya, +352 / -175 satır):**
  - **Hedef Çerçeve Ayrımı:** Başsız projeler (`Meshsmith.Core`, `Meshsmith.Cli`, `Meshsmith.Worker`, `Meshsmith.Core.Tests`, `tools/sweep/RecognitionSweep.csproj`) `net8.0-windows7.0` ve sabit `x64` kısıtından çıkarılarak saf `net8.0` hedefine taşındı; WPF masaüstü uygulaması (`Meshsmith.App` ve `Meshsmith.App.Tests`) Windows'a özel kaldı.
  - **MSBuild RID Normalizasyonu (`Directory.Build.props` & `Directory.Build.targets`):**
    - `Directory.Build.props` aktif `RuntimeIdentifier` değerini (veya RID belirtilmemişse konak işletim sistemini) `win-x64`, `win-x86`, `linux-x64` ya da `osx-arm64` hedefine normalize ederek `_MeshsmithNetOccRuntimePackage` değişkenini hesaplar.
    - `Directory.Build.targets` içindeki `_MeshsmithTrimForeignNetOcc` hedefi yalnızca aktif hedef RID'in `netocc.runtime.*` yerel kütüphanelerini tutar (yabancı işletim sistemi kütüphanelerini derleme/yayın çıktısına sızdırmaz); `_MeshsmithSelectQuadRemeshForPublish` hedefi ise POSIX yayınlarına `meshsmith-quadremesh.exe` sızmasını engelleyip ilgili RID'in yerel `quadremesh/meshsmith-quadremesh` ikilisini paketler.
  - **Çapraz Platform `NativeLoader` ve `FbxMeshReader`:**
    - `NativeLoader` işletim sistemine ve mimariye göre `CurrentRuntimeId`, `AssimpLibraryFileName` (`assimp.dll` / `libassimp.dylib` / `libassimp.so`) ve `QuadRemeshFileName` (`meshsmith-quadremesh.exe` / `meshsmith-quadremesh`) değerlerini çözer; macOS (`/opt/homebrew/lib`, `/usr/local/lib`) ve Linux (`/usr/lib/x86_64-linux-gnu`, `/usr/lib64`, `/usr/local/lib`) sistem yollarında ABI uyumlu Assimp 4.x kütüphanelerini de arar.
    - POSIX sistemlerde `RequireQuadRemesh()`, `EnsureExecutableOnPosix` üzerinden çalıştırma bitini (`+x`) otomatik geri yükler (`CrossPlatformNativeLoaderTests`).
    - `FbxMeshReader` çoklu iş parçacığına güvenli `AssimpLoadGate` kilidiyle `AssimpLibrary.Instance.LoadLibrary(assimpPath)` çağrısını doğrudan yönetir.
  - **CMake ve Test Konumlandırıcı:** `native/quadremesh/src/CMakeLists.txt` MSVC dışındaki GCC/Clang (GCC 13+ `-Wno-changes-meaning`, `Threads::Threads`, `CMAKE_DL_LIBS`, isteğe bağlı `MESHSMITH_USE_SYSTEM_TBB`) derlemelerini destekleyecek şekilde genişletildi. Testlerde platform-bağımsız CLI yolu bulmak için `CliTestLocator` eklendi ve 7 test dosyası buna geçirildi.

---

## 2. macOS Apple Silicon (`osx-arm64`) Paketleme ve CI (`fb5eeb5`)

- **macOS Derleme/Paketleme Altyapısı (`fb5eeb5`, `2026-12-25` — 6 dosya, +1.249 satır):**
  - `scripts/macos/build-quadremesh.sh`: `wjakob/instant-meshes` kaynağını derleyip Apple Silicon'dan eski `ext/tbb` için `tbb_machine.h` üzerinde geçici `arm64` → `gcc_generic.h` yamasını uygulayarak `native/quadremesh/osx-arm64/meshsmith-quadremesh` Mach-O ikilisini üretir.
  - `scripts/macos/build-assimp.sh`: NuGet'teki `AssimpNet 4.1.0` yalnızca `osx-x64` yerel kütüphanesi içerdiğinden, Assimp `v4.1.0`'ı yalnızca FBX okuyucusu açık biçimde derler (modern Xcode SDK ile çakışan `contrib/zlib/zutil.h` içindeki `fdopen` makrosunu yamar) ve `native/assimp/osx-arm64/libassimp.dylib` çıktısını üretir.
  - `scripts/macos/package.sh` & `scripts/macos/publish-macos.ps1`: `Meshsmith.Cli` ve `Meshsmith.Worker` projelerini tek bir ortak `NetOcc` `arm64` `.dylib` seti altında birleştirir (`dist/Meshsmith-osx-arm64`), yasal bildirimleri ve `README-macos.txt` dosyasını ekler, `tar.gz` + `.sha256` arşivi oluşturur (`publish-macos.ps1` Windows PowerShell 5.1 uyumlu saf ASCII çapraz yayın yardımcısıdır).
  - `.github/workflows/build-macos.yml`: `macos-latest` (Apple Silicon) runner'ında yerel C++ bileşenleri derler, başsız `.NET` projelerini ve `Meshsmith.Core.Tests` testlerini çalıştırır, paket çıktısında tüm ikili ve `>= 60` `.dylib` dosyasının `Mach-O 64-bit arm64` olduğunu, `otool -L` ile `/opt/homebrew/` veya `/usr/local/` bağımlılığı sızmadığını, Windows/Linux/`.pdb`/`TxLib` sızıntısı ve `System.Net` referansı bulunmadığını denetler; canlı `cylinder_r20_h30.stl`, `clamp_body0.stl`, `cube_10.fbx` ve `meshsmith-quadremesh --help` duman testlerini koşar.
  - `MacOsPackagingTests` (193 satır): betiklerin LF satır sonlarını, `publish-macos.ps1` ASCII uyumluluğunu ve `Directory.Build.props` / iş akışı tutarlılığını doğrular.

---

## 3. Linux (`linux-x64`) Paketleme ve CI (`7e12098`)

- **Linux Derleme/Paketleme Altyapısı (`7e12098`, `2026-12-25` — 6 dosya, +1.554 satır):**
  - `scripts/linux/build-quadremesh.sh`: `meshsmith-quadremesh` ikilisini Linux x86-64 için derleyip `native/quadremesh/linux-x64/meshsmith-quadremesh` yoluna kurar.
  - `scripts/linux/build-assimp.sh`: `AssimpNet 4.1.0` ile birebir ABI uyumlu, yalnızca FBX okuyuculu ve harici `libminizip.so.1` bağımlılığı sıfır olan (kendi zlib/unzip gömülü) `native/assimp/linux-x64/libassimp.so` kütüphanesini derler.
  - `scripts/linux/package.sh` & `scripts/linux/publish-linux.ps1`: `Meshsmith.Cli` ve `Meshsmith.Worker` için tek ortak `NetOcc` `linux-x64` `.so` setli birleşik `dist/Meshsmith-linux-x64` paketini, `README-linux.txt` ve lisans bildirimleriyle üretip `.tar.gz` + `.sha256` oluşturur.
  - `.github/workflows/build-linux.yml`: `ubuntu-latest` üzerinde C++ araç zincirini kurar, `quadremesh` ve `libassimp.so` bileşenlerini derler, `Meshsmith.Core.Tests` paketini çalıştırır, paketlenmiş tüm ikililerde `ELF 64-bit x86-64` ve `ldd` eksik kütüphane (`not found`) sıfır kontrolü ile `readelf -d` üzerinden sıfır `libminizip` doğrulaması yapar; `LinuxPackagingTests` ile CLR metadata / sıfır `System.Net` denetimini koşar ve canlı CLI (`cylinder`, `cube`, `washer`, `clamp`, `glb`, `fbx`), `quadremesh --help` ve `Meshsmith.Worker` (eksik argümanda çıkış kodu `4`) duman testlerini çalıştırır.
  - `LinuxPackagingTests` (278 satır): betik, workflow, MSBuild kırpma ve paket değişmezlerini otomatik olarak test eder.

---

## 4. Satır Sonu Güvencesi (`.gitattributes`) ve Linux `.NET 8` OSR Düzeltmesi (`e88392c`, `8cfcabf`)

- **LF Satır Sonu Zorunluluğu (`e88392c`, `2026-12-25`):**
  - Windows'ta `core.autocrlf=true` açık olsa bile POSIX kabuk betiklerinin ve CI iş akışlarının bozulmaması için `.gitattributes` dosyası eklendi (`*.sh`, `*.yml`, `*.yaml` için `text eol=lf`).
- **Linux `.NET 8` RyuJIT OSR Bozulmasının Giderilmesi (`8cfcabf`, `2026-12-25` — güncel `HEAD`):**
  - **Kök Neden:** `SpatialQuadGrid` ve `QuadMeshQuality` (ve `NextGenFreeformTests` referans kaba-kuvvet yardımcısı) içindeki sıcak döngüler boyunca canlı kalan `ValueTuple<Vector3, Vector3>` (ve üçlü `ValueTuple<Vector3, Vector3, Vector3>`) yerel değişkenleri, Linux x64 `.NET 8` RyuJIT'in On-Stack Replacement (OSR) yığın kopyalama aşamasında veri bozulmasına yol açıyordu.
  - **Çözüm:** `SpatialQuadGrid` içine düz skaler alanlı `internal readonly struct FloatAabb(float minX, float minY, float minZ, float maxX, float maxY, float maxZ)` (statik `FromMinMax`, `FromPoints`, `Overlap` yardımcılarıyla) ve `internal readonly struct Tri3f(Vector3 a, Vector3 b, Vector3 c)` yapıları eklendi; `QuadMeshQuality` ve `SpatialQuadGrid` üzerindeki tüm `ValueTuple<Vector3, ...>` dizileri bu düz yapılara geçirildi.
  - **Doğrulama:** `NextGenFreeformTests` içine kaba kuvvet ile `SpatialQuadGrid` sonuçlarının **soğuk geçişte** (Tier-0 / OSR JIT derlemesi altında, ısınma öncesi) birebir öğe ve sıra eşitliğini zorunlu kılan denetim eklendi ve test yardımcısı da `RefFloatAabb` / `RefTri3f` yapılarına geçirildi.

---

## Kazanımlar ve Çıkarılan Dersler

- **Gerçek üç-platformlu başsız CAD çekirdeği:** Windows WPF masaüstü deneyimini bozmadan `Meshsmith.Core`, `Meshsmith.Cli` ve `Meshsmith.Worker` artık Windows (`win-x64`), macOS Apple Silicon (`osx-arm64`) ve Linux (`linux-x64`) üzerinde derlenip tek pakette dağıtılabilir durumda.
- **Yabancı yerel kütüphane sızıntısı ve bağımlılık sürprizleri CI kapılarıyla engellendi:** `otool -L` (sıfır Homebrew/local yolu), `ldd` (sıfır eksik `.so`), `readelf -d` (sıfır `libminizip`), PE CLR denetimi ve sıfır `System.Net` kontrolleri paketleme hatalarını yayın öncesinde yakalıyor.
- **Gerçek Linux CI koşusu ince bir JIT hatasını ortaya çıkardı:** Windows'ta hiç görünmeyen `.NET 8` Linux x64 RyuJIT OSR `ValueTuple<Vector3, Vector3>` yığın kopyalama hatası ancak gerçek Linux runner üzerinde test koşulmasıyla yakalandı; sıcak döngülerde SIMD vektörlerini `ValueTuple` yerine düz skaler alanlı `readonly struct` içinde tutmak ve soğuk-geçiş (cold-pass) eşitlik testi yazmak kalıcı koruma sağladı.
- **Satır sonu ve yürütme izni ayrıntıları platformlar arası disiplinin parçasıdır:** `.gitattributes` ile LF zorlaması ve `NativeLoader.EnsureExecutableOnPosix` ile `+x` onarımı, Windows geliştirme ortamından POSIX hedeflere geçişte yaşanan klasik kırılmaları kaynağında önledi.
