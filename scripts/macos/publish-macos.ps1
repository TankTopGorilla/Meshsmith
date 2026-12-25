[CmdletBinding()]
param(
    [string]$OutputDir = "",
    [string]$Configuration = "Release"
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

$RepoRoot = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
if ([string]::IsNullOrWhiteSpace($OutputDir)) {
    $OutputDir = Join-Path $RepoRoot "dist\Meshsmith-osx-arm64"
}
$OutputDir = [System.IO.Path]::GetFullPath($OutputDir)

$WorkerStage = Join-Path ([System.IO.Path]::GetTempPath()) ("meshsmith-osx-worker-" + [System.Guid]::NewGuid().ToString("N"))

function Write-Utf8Lf {
    param(
        [Parameter(Mandatory = $true)][string]$Path,
        [Parameter(Mandatory = $true)][string]$Content
    )
    $lf = $Content.Replace("`r`n", "`n").Replace("`r", "`n")
    $utf8NoBom = New-Object System.Text.UTF8Encoding($false)
    [System.IO.File]::WriteAllText($Path, $lf, $utf8NoBom)
}

try {
    Write-Host "[macos-publish] RepoRoot:      $RepoRoot"
    Write-Host "[macos-publish] Configuration: $Configuration"
    Write-Host "[macos-publish] OutputDir:     $OutputDir"

    if (Test-Path $OutputDir) {
        Remove-Item -Path $OutputDir -Recurse -Force
    }
    New-Item -ItemType Directory -Path $OutputDir -Force | Out-Null
    New-Item -ItemType Directory -Path $WorkerStage -Force | Out-Null

    # Clean RID-specific obj folders so PlatformTarget=AnyCPU always emits neutral IL headers.
    $cliRidObj = Join-Path $RepoRoot "src\Meshsmith.Cli\obj\$Configuration\net8.0\osx-arm64"
    $workerRidObj = Join-Path $RepoRoot "src\Meshsmith.Worker\obj\$Configuration\net8.0\osx-arm64"
    if (Test-Path $cliRidObj) { Remove-Item -Path $cliRidObj -Recurse -Force }
    if (Test-Path $workerRidObj) { Remove-Item -Path $workerRidObj -Recurse -Force }

    $cliProj = Join-Path $RepoRoot "src\Meshsmith.Cli\Meshsmith.Cli.csproj"
    $workerProj = Join-Path $RepoRoot "src\Meshsmith.Worker\Meshsmith.Worker.csproj"

    Write-Host "[macos-publish] Publishing Meshsmith.Cli (osx-arm64, framework-dependent)..."
    & dotnet publish $cliProj -c $Configuration -r osx-arm64 --no-self-contained -p:PlatformTarget=AnyCPU -o $OutputDir --nologo
    if ($LASTEXITCODE -ne 0) {
        throw "dotnet publish Meshsmith.Cli failed with exit code $LASTEXITCODE"
    }

    Write-Host "[macos-publish] Publishing Meshsmith.Worker (osx-arm64, framework-dependent)..."
    & dotnet publish $workerProj -c $Configuration -r osx-arm64 --no-self-contained -p:PlatformTarget=AnyCPU -o $WorkerStage --nologo
    if ($LASTEXITCODE -ne 0) {
        throw "dotnet publish Meshsmith.Worker failed with exit code $LASTEXITCODE"
    }

    Write-Host "[macos-publish] Merging Meshsmith.Worker into unified osx-arm64 bundle..."
    $workerRequired = @(
        "Meshsmith.Worker",
        "Meshsmith.Worker.dll",
        "Meshsmith.Worker.deps.json",
        "Meshsmith.Worker.runtimeconfig.json"
    )
    foreach ($fileName in $workerRequired) {
        $src = Join-Path $WorkerStage $fileName
        if (-not (Test-Path $src)) {
            throw "Expected published worker artifact not found: $src"
        }
        Copy-Item -Path $src -Destination (Join-Path $OutputDir $fileName) -Force
    }

    # Copy any extra non-PDB files emitted exclusively by Worker without duplicating shared natives.
    Get-ChildItem -Path $WorkerStage -Recurse -File | ForEach-Object {
        if ($_.Extension -eq ".pdb") { return }
        $rel = $_.FullName.Substring($WorkerStage.Length + 1)
        $dest = Join-Path $OutputDir $rel
        if (-not (Test-Path $dest)) {
            $destParent = Split-Path -Parent $dest
            if (-not (Test-Path $destParent)) {
                New-Item -ItemType Directory -Path $destParent -Force | Out-Null
            }
            Copy-Item -Path $_.FullName -Destination $dest -Force
        }
    }

    # Ensure quadremesh directory and Instant Meshes license, plus native arm64 binary if built.
    $quadDir = Join-Path $OutputDir "quadremesh"
    if (-not (Test-Path $quadDir)) {
        New-Item -ItemType Directory -Path $quadDir -Force | Out-Null
    }
    $imLicenseSrc = Join-Path $RepoRoot "native\quadremesh\LICENSE-InstantMeshes.txt"
    if (Test-Path $imLicenseSrc) {
        Copy-Item -Path $imLicenseSrc -Destination (Join-Path $quadDir "LICENSE-InstantMeshes.txt") -Force
    }
    $quadBinSrc = Join-Path $RepoRoot "native\quadremesh\osx-arm64\meshsmith-quadremesh"
    if (Test-Path $quadBinSrc) {
        Write-Host "[macos-publish] Including native osx-arm64 meshsmith-quadremesh..."
        Copy-Item -Path $quadBinSrc -Destination (Join-Path $quadDir "meshsmith-quadremesh") -Force
    }

    # Include native osx-arm64 libassimp.dylib if built on macOS.
    $assimpSrc = Join-Path $RepoRoot "native\assimp\osx-arm64\libassimp.dylib"
    if (Test-Path $assimpSrc) {
        Write-Host "[macos-publish] Including native osx-arm64 libassimp.dylib..."
        Copy-Item -Path $assimpSrc -Destination (Join-Path $OutputDir "libassimp.dylib") -Force
    }

    # Strip PDB debug symbols and any foreign-platform runtime folders.
    Get-ChildItem -Path $OutputDir -Recurse -File -Filter "*.pdb" | Remove-Item -Force
    foreach ($foreignRid in @("win-x64", "win-x86", "linux-x64", "osx-x64")) {
        $foreignPath = Join-Path $OutputDir ("runtimes\" + $foreignRid)
        if (Test-Path $foreignPath) {
            Remove-Item -Path $foreignPath -Recurse -Force
        }
    }
    $runtimesDir = Join-Path $OutputDir "runtimes"
    if ((Test-Path $runtimesDir) -and (@(Get-ChildItem -Path $runtimesDir -Force).Count -eq 0)) {
        Remove-Item -Path $runtimesDir -Force
    }

    # Copy LICENSE.
    $licenseSrc = Join-Path $RepoRoot "LICENSE"
    if (-not (Test-Path $licenseSrc)) {
        throw "Repository LICENSE not found at $licenseSrc"
    }
    Copy-Item -Path $licenseSrc -Destination (Join-Path $OutputDir "LICENSE") -Force

    # Write THIRD-PARTY-NOTICES.txt (including verbatim NetOcc / OCCT notices when available in NuGet cache).
    $noticesHeader = @"
Meshsmith Third-Party Notices (macOS osx-arm64)
===============================================

Meshsmith itself is licensed under MIT + Commons Clause v1.0 (see LICENSE).
This macOS Apple Silicon (osx-arm64) distribution bundles or links the following
third-party software components, each under its own license:

1. Open CASCADE Technology (OCCT) 8.0.1 & NetOcc 8.0.1.1
   - NetOcc managed/native wrapper: MIT License (Copyright (c) 2026 Paul Buchner)
   - OCCT native libraries (libTK*.dylib): GNU LGPL v2.1 with the Open CASCADE
     Exception v1.0, shipped as separate, replaceable shared libraries.
   - Bundled OCCT support libraries: oneTBB (Apache-2.0), FreeType (FTL),
     libpng (PNG Reference Library License), zlib (zlib License),
     bzip2 (bzip2 License), brotli (MIT).

2. Instant Meshes (meshsmith-quadremesh)
   - BSD 3-Clause License (Copyright (c) 2015 Wenzel Jakob et al.)
   - Full license text: quadremesh/LICENSE-InstantMeshes.txt

3. geometry3Sharp 1.0.324
   - Boost Software License 1.0

4. SharpGLTF.Core 1.0.7
   - MIT License

5. AssimpNet 4.1.0 & Open Asset Import Library (Assimp v4.1.0)
   - AssimpNet managed wrapper: MIT License
   - Assimp native library (libassimp.dylib, when bundled): BSD 3-Clause License
"@

    $nugetRoot = if (-not [string]::IsNullOrWhiteSpace($env:NUGET_PACKAGES)) {
        $env:NUGET_PACKAGES
    } else {
        Join-Path $env:USERPROFILE ".nuget\packages"
    }
    $netOccNotices = Join-Path $nugetRoot "netocc.runtime.osx-arm64\8.0.1.1\THIRD-PARTY-NOTICES.txt"
    if (-not (Test-Path $netOccNotices)) {
        $pkgRoot = Join-Path $nugetRoot "netocc.runtime.osx-arm64"
        if (Test-Path $pkgRoot) {
            $candidate = Get-ChildItem -Path $pkgRoot -Recurse -Filter "THIRD-PARTY-NOTICES.txt" -ErrorAction SilentlyContinue | Select-Object -First 1
            if ($null -ne $candidate) {
                $netOccNotices = $candidate.FullName
            }
        }
    }

    $noticesBody = $noticesHeader
    if (Test-Path $netOccNotices) {
        $verbatim = [System.IO.File]::ReadAllText($netOccNotices)
        $noticesBody = $noticesBody + "`n`n==============================================================================`n" +
            "NetOcc / Open CASCADE Technology Verbatim Third-Party Notices`n" +
            "==============================================================================`n`n" +
            $verbatim
    }
    Write-Utf8Lf -Path (Join-Path $OutputDir "THIRD-PARTY-NOTICES.txt") -Content $noticesBody

    # Write README-macos.txt.
    $readmeMacos = @"
Meshsmith for macOS (Apple Silicon / osx-arm64)
===============================================

Platform Support
----------------
- Architecture: Apple Silicon (arm64 / osx-arm64) ONLY.
  NetOcc 8.0.1.1 ships native Open CASCADE Mach-O arm64 libraries and does not
  provide osx-x64 binaries. Intel Macs are not supported.
- Runtime Requirement: .NET 8 Runtime (arm64) - framework-dependent build.
  Download from https://dotnet.microsoft.com/en-us/download/dotnet/8.0
  (or install via Homebrew: ``brew install --cask dotnet-sdk``).

What Is Included (Headless CAD Suite)
-------------------------------------
- Meshsmith.Cli    : Full headless mesh-to-CAD converter (STEP AP214 / IGES 5.3)
                     and B-Rep geometry probe.
- Meshsmith.Worker : Crash-isolated worker process for OCCT and quad remeshing.
- Meshsmith.Core   : Shared CAD recognition, Freeform NURBS, and B-Rep engine.
- NetOcc / OCCT 8.0.1 native arm64 .dylib libraries (single shared copy).
- quadremesh/meshsmith-quadremesh (built on macOS via
  scripts/macos/build-quadremesh.sh): native arm64 Instant Meshes binary for
  Freeform NURBS mode.
- libassimp.dylib (built on macOS via scripts/macos/build-assimp.sh):
  ABI-matched Assimp v4.1.0 FBX-only arm64 library for .fbx import. When
  absent, .stl/.obj/.ply/.glb/.gltf work normally and .fbx fails cleanly with
  an explicit diagnostic message.

Desktop GUI Note
----------------
The interactive desktop GUI (Meshsmith.App) is built on Windows-only WPF
(net8.0-windows) and is NOT included in this macOS package. macOS ships the
complete, production headless CAD suite (Meshsmith.Cli + Meshsmith.Worker +
Meshsmith.Core). A cross-platform GUI (e.g., Avalonia) is not currently
bundled.

First-Run Gatekeeper Quarantine Removal
---------------------------------------
If you copied or downloaded this folder to macOS, clear the Gatekeeper
quarantine attribute and ensure execute bits are set once:

  xattr -dr com.apple.quarantine ./Meshsmith-osx-arm64
  chmod +x ./Meshsmith-osx-arm64/Meshsmith.Cli ./Meshsmith-osx-arm64/Meshsmith.Worker

If quadremesh/meshsmith-quadremesh is present:

  chmod +x ./Meshsmith-osx-arm64/quadremesh/meshsmith-quadremesh

CLI Usage Examples
------------------
  # Prismatic analytic CAD conversion (planes, cylinders, cones, tori, spheres)
  ./Meshsmith.Cli convert part.stl -o part.step

  # Freeform NURBS auto-surfacing (3D scan -> bicubic NURBS STEP, skip IGES)
  ./Meshsmith.Cli convert scan.stl --mode freeform --detail medium --no-iges -o scan.step

  # Auto mode with wall thickening and canonical alignment
  ./Meshsmith.Cli convert open_scan.obj --mode auto --thicken 3.0 --align -o solid.step

  # Inspect an exported STEP or IGES file
  ./Meshsmith.Cli probe part.step

Offline Guarantee & Licensing
-----------------------------
Meshsmith is 100% offline with zero telemetry and zero System.Net dependencies.
See LICENSE (MIT + Commons Clause v1.0) and THIRD-PARTY-NOTICES.txt.
"@
    Write-Utf8Lf -Path (Join-Path $OutputDir "README-macos.txt") -Content $readmeMacos

    # Post-publish sanity assertions.
    $allFiles = @(Get-ChildItem -Path $OutputDir -Recurse -File)
    $forbiddenExe = @($allFiles | Where-Object { $_.Extension -ieq ".exe" })
    $forbiddenSo = @($allFiles | Where-Object { $_.Extension -ieq ".so" })
    $forbiddenPdb = @($allFiles | Where-Object { $_.Extension -ieq ".pdb" })
    $forbiddenTx = @($allFiles | Where-Object { $_.Name -ilike "*TxLib*" })

    if ($forbiddenExe.Count -gt 0) { throw "Forbidden .exe file(s) in osx-arm64 bundle: $($forbiddenExe.Name -join ', ')" }
    if ($forbiddenSo.Count -gt 0) { throw "Forbidden .so file(s) in osx-arm64 bundle: $($forbiddenSo.Name -join ', ')" }
    if ($forbiddenPdb.Count -gt 0) { throw "Forbidden .pdb file(s) in osx-arm64 bundle: $($forbiddenPdb.Name -join ', ')" }
    if ($forbiddenTx.Count -gt 0) { throw "Forbidden TxLib file(s) in osx-arm64 bundle: $($forbiddenTx.Name -join ', ')" }

    $dylibs = @($allFiles | Where-Object { $_.Extension -ieq ".dylib" })
    $dlls = @($allFiles | Where-Object { $_.Extension -ieq ".dll" })
    $totalBytes = ($allFiles | Measure-Object -Property Length -Sum).Sum
    $dylibBytes = ($dylibs | Measure-Object -Property Length -Sum).Sum
    $dllBytes = ($dlls | Measure-Object -Property Length -Sum).Sum

    if ($dylibs.Count -lt 50) {
        throw "Expected NetOcc osx-arm64 dylibs in bundle, found only $($dylibs.Count)"
    }

    $hasQuadRemesh = Test-Path (Join-Path $OutputDir "quadremesh\meshsmith-quadremesh")
    $hasAssimp = Test-Path (Join-Path $OutputDir "libassimp.dylib")

    Write-Host ""
    Write-Host "=== Meshsmith osx-arm64 Bundle Inventory ==="
    Write-Host ("Output Directory : {0}" -f $OutputDir)
    Write-Host ("Total Files      : {0}" -f $allFiles.Count)
    Write-Host ("Total Size       : {0:N2} MB ({1:N0} bytes)" -f ($totalBytes / 1MB), $totalBytes)
    Write-Host ("Mach-O .dylibs   : {0} ({1:N2} MB)" -f $dylibs.Count, ($dylibBytes / 1MB))
    Write-Host ("Managed .dlls    : {0} ({1:N2} MB)" -f $dlls.Count, ($dllBytes / 1MB))
    Write-Host ("Native quadremesh: {0}" -f $(if ($hasQuadRemesh) { "bundled" } else { "not bundled (build on macOS via scripts/macos/build-quadremesh.sh)" }))
    Write-Host ("Native libassimp : {0}" -f $(if ($hasAssimp) { "bundled" } else { "not bundled (build on macOS via scripts/macos/build-assimp.sh)" }))
    Write-Host "============================================"
}
finally {
    if (Test-Path $WorkerStage) {
        Remove-Item -Path $WorkerStage -Recurse -Force -ErrorAction SilentlyContinue
    }
}
