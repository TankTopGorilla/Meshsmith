<#
.SYNOPSIS
    Cross-publishes the unified Linux (linux-x64) headless CAD bundle from Windows.

.DESCRIPTION
    Publishes Meshsmith.Cli and Meshsmith.Worker (-c Release -r linux-x64 --no-self-contained)
    into a single unified output directory sharing one set of NetOcc linux-x64 .so natives,
    overlays native/quadremesh/linux-x64/meshsmith-quadremesh and native/assimp/linux-x64/libassimp.so
    when present, copies LICENSE, THIRD-PARTY-NOTICES.txt, quadremesh/LICENSE-InstantMeshes.txt,
    and README-linux.txt, strips .pdb files and foreign OS binaries, validates bundle invariants,
    and prints a concise inventory.

.PARAMETER OutputDir
    Target directory for the Linux bundle (default: <repo>\dist\Meshsmith-linux-x64).

.PARAMETER Configuration
    Build configuration (default: Release).

.PARAMETER Runtime
    Target Linux RID (default: linux-x64).
#>
[CmdletBinding()]
param(
    [string]$OutputDir = "",
    [string]$Configuration = "Release",
    [string]$Runtime = "linux-x64"
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

$scriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$repoRoot = (Resolve-Path (Join-Path $scriptDir "..\..")).Path

if ([string]::IsNullOrWhiteSpace($OutputDir)) {
    $OutputDir = Join-Path $repoRoot "dist\Meshsmith-$Runtime"
}
$OutputDir = [System.IO.Path]::GetFullPath($OutputDir)

function Invoke-DotNetPublish {
    param(
        [string]$ProjectPath,
        [string]$StageDir
    )
    Write-Host "==> Publishing $(Split-Path -Leaf $ProjectPath) ($Configuration, $Runtime, --no-self-contained)"
    & dotnet publish $ProjectPath -c $Configuration -r $Runtime --no-self-contained -o $StageDir
    if ($LASTEXITCODE -ne 0) {
        throw "dotnet publish failed for $ProjectPath with exit code $LASTEXITCODE"
    }
}

function Write-Utf8LfFile {
    param(
        [string]$Path,
        [string]$Content
    )
    $normalized = $Content.Replace("`r`n", "`n").Replace("`r", "`n")
    $utf8NoBom = New-Object System.Text.UTF8Encoding($false)
    [System.IO.File]::WriteAllText($Path, $normalized, $utf8NoBom)
}

function Test-ClrAssembly {
    param([string]$FilePath)
    $fs = [System.IO.File]::OpenRead($FilePath)
    try {
        $br = New-Object System.IO.BinaryReader($fs)
        if ($fs.Length -lt 64) { return $false }
        if ($br.ReadUInt16() -ne 0x5A4D) { return $false } # MZ
        $fs.Seek(0x3C, [System.IO.SeekOrigin]::Begin) | Out-Null
        $peOffset = $br.ReadUInt32()
        if ($peOffset + 24 -gt $fs.Length) { return $false }
        $fs.Seek($peOffset, [System.IO.SeekOrigin]::Begin) | Out-Null
        if ($br.ReadUInt32() -ne 0x00004550) { return $false } # PE\0\0
        $fs.Seek(16, [System.IO.SeekOrigin]::Current) | Out-Null
        $optSize = $br.ReadUInt16()
        $fs.Seek(2, [System.IO.SeekOrigin]::Current) | Out-Null # Characteristics
        if ($optSize -lt 2) { return $false }
        $optStart = $fs.Position
        $magic = $br.ReadUInt16()
        if ($magic -eq 0x10B) {
            $clrDescOffset = $optStart + 96 + (14 * 8)
        }
        elseif ($magic -eq 0x20B) {
            $clrDescOffset = $optStart + 112 + (14 * 8)
        }
        else {
            return $false
        }
        if ($clrDescOffset + 8 -gt $fs.Length) { return $false }
        $fs.Seek($clrDescOffset, [System.IO.SeekOrigin]::Begin) | Out-Null
        $clrRva = $br.ReadUInt32()
        $clrSize = $br.ReadUInt32()
        return ($clrRva -ne 0 -and $clrSize -ne 0)
    }
    finally {
        $fs.Dispose()
    }
}

function Test-ElfMagic {
    param([string]$FilePath)
    $bytes = New-Object byte[] 4
    $fs = [System.IO.File]::OpenRead($FilePath)
    try {
        if ($fs.Read($bytes, 0, 4) -lt 4) { return $false }
        return ($bytes[0] -eq 0x7F -and $bytes[1] -eq 0x45 -and $bytes[2] -eq 0x4C -and $bytes[3] -eq 0x46)
    }
    finally {
        $fs.Dispose()
    }
}

$stageRoot = Join-Path ([System.IO.Path]::GetTempPath()) ("meshsmith-linux-stage-" + [Guid]::NewGuid().ToString("N"))
$stageCli = Join-Path $stageRoot "cli"
$stageWorker = Join-Path $stageRoot "worker"

try {
    New-Item -ItemType Directory -Path $stageCli -Force | Out-Null
    New-Item -ItemType Directory -Path $stageWorker -Force | Out-Null

    Invoke-DotNetPublish -ProjectPath (Join-Path $repoRoot "src\Meshsmith.Cli\Meshsmith.Cli.csproj") -StageDir $stageCli
    Invoke-DotNetPublish -ProjectPath (Join-Path $repoRoot "src\Meshsmith.Worker\Meshsmith.Worker.csproj") -StageDir $stageWorker

    Write-Host "==> Assembling unified Linux bundle in $OutputDir"
    if (Test-Path $OutputDir) {
        Remove-Item -Path $OutputDir -Recurse -Force
    }
    New-Item -ItemType Directory -Path $OutputDir -Force | Out-Null

    # Copy CLI output as base (includes shared managed DLLs and single set of NetOcc linux-x64 .so natives).
    Copy-Item -Path (Join-Path $stageCli "*") -Destination $OutputDir -Recurse -Force

    # Merge Worker entrypoints + any unique Worker files without duplicating shared natives.
    $workerCoreFiles = @(
        "Meshsmith.Worker",
        "Meshsmith.Worker.dll",
        "Meshsmith.Worker.deps.json",
        "Meshsmith.Worker.runtimeconfig.json"
    )
    foreach ($wf in $workerCoreFiles) {
        $src = Join-Path $stageWorker $wf
        if (Test-Path $src) {
            Copy-Item -Path $src -Destination (Join-Path $OutputDir $wf) -Force
        }
    }

    $stageWorkerPrefix = $stageWorker.TrimEnd('\') + '\'
    Get-ChildItem -Path $stageWorker -Recurse -File | ForEach-Object {
        $rel = $_.FullName.Substring($stageWorkerPrefix.Length)
        $dest = Join-Path $OutputDir $rel
        if (-not (Test-Path $dest)) {
            $destDir = Split-Path -Parent $dest
            if (-not (Test-Path $destDir)) {
                New-Item -ItemType Directory -Path $destDir -Force | Out-Null
            }
            Copy-Item -Path $_.FullName -Destination $dest -Force
        }
    }

    # Ensure quadremesh directory, license, and optional linux-x64 binary overlay.
    $quadDir = Join-Path $OutputDir "quadremesh"
    New-Item -ItemType Directory -Path $quadDir -Force | Out-Null
    Copy-Item -Path (Join-Path $repoRoot "native\quadremesh\LICENSE-InstantMeshes.txt") `
              -Destination (Join-Path $quadDir "LICENSE-InstantMeshes.txt") -Force

    $quadOverlay = Join-Path $repoRoot "native\quadremesh\$Runtime\meshsmith-quadremesh"
    $hasQuadOverlay = $false
    if (Test-Path $quadOverlay) {
        Write-Host "==> Overlaying native quadremesh binary: $quadOverlay"
        Copy-Item -Path $quadOverlay -Destination (Join-Path $quadDir "meshsmith-quadremesh") -Force
        $hasQuadOverlay = $true
    }

    # Optional self-contained libassimp.so overlay.
    $assimpOverlay = Join-Path $repoRoot "native\assimp\$Runtime\libassimp.so"
    $hasAssimpOverlay = $false
    if (Test-Path $assimpOverlay) {
        Write-Host "==> Overlaying self-contained libassimp.so: $assimpOverlay"
        Copy-Item -Path $assimpOverlay -Destination (Join-Path $OutputDir "libassimp.so") -Force
        $staleAssimp = Join-Path $OutputDir "runtimes\$Runtime\native\libassimp.so"
        if (Test-Path $staleAssimp) {
            Remove-Item -Path $staleAssimp -Force
        }
        $hasAssimpOverlay = $true
    }

    # Strip .pdb files and any foreign OS artifacts.
    Get-ChildItem -Path $OutputDir -Recurse -File | Where-Object {
        $_.Extension -in @(".pdb", ".exe", ".dylib")
    } | Remove-Item -Force

    $runtimesDir = Join-Path $OutputDir "runtimes"
    if (Test-Path $runtimesDir) {
        Get-ChildItem -Path $runtimesDir -Directory | Where-Object {
            $_.Name -like "win*" -or $_.Name -like "osx*"
        } | Remove-Item -Recurse -Force
        # Remove empty directories under runtimes/.
        Get-ChildItem -Path $runtimesDir -Recurse -Directory | Sort-Object { $_.FullName.Length } -Descending | ForEach-Object {
            if (@(Get-ChildItem -Path $_.FullName -Force).Count -eq 0) {
                Remove-Item -Path $_.FullName -Force
            }
        }
        if ((Test-Path $runtimesDir) -and @(Get-ChildItem -Path $runtimesDir -Force).Count -eq 0) {
            Remove-Item -Path $runtimesDir -Force
        }
    }

    # Copy LICENSE (LF normalized).
    $licenseText = [System.IO.File]::ReadAllText((Join-Path $repoRoot "LICENSE"))
    Write-Utf8LfFile -Path (Join-Path $OutputDir "LICENSE") -Content $licenseText

    # Build THIRD-PARTY-NOTICES.txt including NetOcc / OCCT notices from NuGet cache when available.
    $nugetRoot = if ($env:NUGET_PACKAGES) { $env:NUGET_PACKAGES } else { Join-Path $env:USERPROFILE ".nuget\packages" }
    $netOccNoticeFile = $null
    $netOccPkgRoot = Join-Path $nugetRoot "netocc.runtime.$Runtime"
    if (Test-Path $netOccPkgRoot) {
        $found = Get-ChildItem -Path $netOccPkgRoot -Recurse -Filter "THIRD-PARTY-NOTICES.txt" -ErrorAction SilentlyContinue |
            Sort-Object FullName | Select-Object -Last 1
        if ($found) { $netOccNoticeFile = $found.FullName }
    }
    $occtLicenseFile = $null
    $netOccMainRoot = Join-Path $nugetRoot "netocc"
    if (Test-Path $netOccMainRoot) {
        $found = Get-ChildItem -Path $netOccMainRoot -Recurse -Filter "OCCT-LICENSE.txt" -ErrorAction SilentlyContinue |
            Sort-Object FullName | Select-Object -Last 1
        if ($found) { $occtLicenseFile = $found.FullName }
    }

    $noticesBuilder = New-Object System.Text.StringBuilder
    [void]$noticesBuilder.Append(@"
Meshsmith (Linux x86-64) - Third-Party Software Notices
=======================================================

Meshsmith itself is licensed under the MIT License + Commons Clause v1.0
(see LICENSE). The third-party components bundled or referenced in this
distribution retain their respective licenses below.

Component Summary
-----------------
- Open CASCADE Technology (OCCT) 8.0.1 via NetOcc 8.0.1.1
    License: GNU LGPL v2.1 with Open CASCADE Exception v1.0 (OCCT TK* shared
    libraries, shipped as separate unmodified replaceable .so libraries);
    NetOcc wrappers and NetOccRuntime: MIT License.
    Upstream: https://github.com/Open-Cascade-SAS/OCCT
- Instant Meshes (headless CLI: quadremesh/meshsmith-quadremesh)
    License: BSD 3-Clause License (full text in quadremesh/LICENSE-InstantMeshes.txt)
    Upstream: https://github.com/wjakob/instant-meshes
- geometry3Sharp 1.0.324
    License: Boost Software License 1.0 (BSL-1.0)
    Upstream: https://github.com/gradientspace/geometry3Sharp
- SharpGLTF.Core 1.0.7
    License: MIT License
    Upstream: https://github.com/vpenades/SharpGLTF
- AssimpNet 4.1.0 (MIT License) & Open Asset Import Library / assimp 4.1.0 (BSD 3-Clause)
    Upstream: https://github.com/assimp/assimp-net | https://github.com/assimp/assimp

"@)

    if ($netOccNoticeFile -and (Test-Path $netOccNoticeFile)) {
        [void]$noticesBuilder.Append(@"

==============================================================================
NetOcc & Bundled Native Dependency Notices (from NetOcc.runtime.$Runtime)
==============================================================================

"@)
        [void]$noticesBuilder.Append([System.IO.File]::ReadAllText($netOccNoticeFile))
    }
    else {
        [void]$noticesBuilder.Append(@"

==============================================================================
NetOcc / Open CASCADE Technology (OCCT) Notice
==============================================================================

Meshsmith uses NetOcc (MIT) and Open CASCADE Technology (OCCT) libraries (libTK*.so.8.0),
which are licensed under the GNU Lesser General Public License version 2.1 with the
Open CASCADE Exception version 1.0, shipped as separate, replaceable shared libraries.
NetOcc is not affiliated with, endorsed by, or sponsored by Open Cascade SAS.
"Open CASCADE" and "Open CASCADE Technology" are trademarks of Open Cascade SAS.
Corresponding OCCT source: https://github.com/Open-Cascade-SAS/OCCT (tag V8_0_1).
Supporting vcpkg libraries shipped alongside OCCT: FreeType (FTL), zlib (zlib),
libpng (PNG Reference License), brotli (MIT), bzip2 (bzip2), fontconfig (MIT-style),
expat (MIT), oneTBB (Apache 2.0), hwloc (BSD 3-Clause).
"@)
    }

    if ($occtLicenseFile -and (Test-Path $occtLicenseFile)) {
        [void]$noticesBuilder.Append(@"


==============================================================================
Open CASCADE Technology License (GNU LGPL v2.1 + OCCT Exception v1.0)
==============================================================================

"@)
        [void]$noticesBuilder.Append([System.IO.File]::ReadAllText($occtLicenseFile))
    }

    Write-Utf8LfFile -Path (Join-Path $OutputDir "THIRD-PARTY-NOTICES.txt") -Content $noticesBuilder.ToString()

    # Write README-linux.txt.
    $readmeLinux = @"
Meshsmith for Linux (linux-x64)
===============================

Offline Mesh -> Editable CAD (STEP AP214 / IGES 5.3) Converter.
Zero cloud, zero telemetry, zero network dependencies.

What Is Included
----------------
This Linux package ships the complete headless CAD suite:
  - Meshsmith.Cli             Headless CLI converter & STEP/IGES probe
  - Meshsmith.Worker          Crash-isolated worker process (Unix-domain NamedPipe IPC)
  - Meshsmith.Core.dll        Prismatic analytic fitting & Freeform NURBS B-Rep engine
  - libNetOcc*.so / libTK*    Open CASCADE Technology (OCCT 8.0.1) linux-x64 natives
  - libassimp.so              FBX mesh importer native library (Assimp 4.1.0)
  - quadremesh/               Offline Instant Meshes quad remesher + BSD-3-Clause license

Note on Desktop GUI
-------------------
Meshsmith.App is a Windows-only WPF desktop application and is intentionally NOT
included in this Linux distribution. Linux ships the full headless CAD engine
(Meshsmith.Cli and Meshsmith.Worker). A future native Linux desktop UI would be
built on a true cross-platform framework such as Avalonia rather than faking WPF.

System Requirements
-------------------
  1. Linux x86-64 (glibc; tested on Ubuntu 24.04 / 26.04 LTS).
     Note: linux-arm64 is not currently provided because upstream NetOcc 8.0.1.1
     only publishes linux-x64 native binaries.
  2. .NET 8 Runtime (x64) - this package is framework-dependent:
       Ubuntu/Debian:  sudo apt-get install -y dotnet-runtime-8.0
       User-space:     curl -fsSL https://dot.net/v1/dotnet-install.sh | \
                         bash -s -- --channel 8.0 --runtime dotnet
  3. Core shared libraries (installed by default on standard distros):
       libstdc++6, zlib1g, libx11-6, libxcb1
  4. Globalization (minimal containers / WSL without libicu):
       Install libicu (e.g. libicu74), OR run with:
         DOTNET_SYSTEM_GLOBALIZATION_INVARIANT=1 ./Meshsmith.Cli ...
  5. FBX support:
       Release archives built on native Linux CI embed a self-contained Assimp 4.1.0
       (zero external libminizip dependency). If you cross-published from Windows
       using NuGet's stock libassimp.so, install libminizip1t64 (or libminizip1)
       for .fbx input, or build native/assimp/linux-x64/libassimp.so with
       scripts/linux/build-assimp.sh.

Quick Start
-----------
  chmod +x ./Meshsmith.Cli ./Meshsmith.Worker
  [ -f ./quadremesh/meshsmith-quadremesh ] && chmod +x ./quadremesh/meshsmith-quadremesh

  # Convert a prismatic mechanical STL to STEP AP214 (+ IGES)
  ./Meshsmith.Cli convert part.stl -o part.step

  # Convert a 3D scan / organic mesh to bicubic NURBS STEP (skip IGES)
  ./Meshsmith.Cli convert scan.stl --mode freeform --detail medium --no-iges -o scan.step

  # Auto-detect mode with wall thickening for an open scan
  ./Meshsmith.Cli convert open_scan.obj --mode auto --thicken 3.0 --align -o solid.step

  # Convert glTF / GLB / FBX / OBJ / PLY
  ./Meshsmith.Cli convert model.glb -o model.step

  # Inspect an exported STEP or IGES file
  ./Meshsmith.Cli probe part.step

License & Notices
-----------------
  - LICENSE                               Meshsmith license (MIT + Commons Clause v1.0)
  - THIRD-PARTY-NOTICES.txt               NetOcc / OCCT (LGPL 2.1 + OCCT Exception) & deps
  - quadremesh/LICENSE-InstantMeshes.txt  Instant Meshes (BSD 3-Clause)
"@
    Write-Utf8LfFile -Path (Join-Path $OutputDir "README-linux.txt") -Content $readmeLinux

    # Validate invariants before reporting success.
    Write-Host "==> Verifying bundle invariants"
    foreach ($req in @("Meshsmith.Cli", "Meshsmith.Worker", "Meshsmith.Core.dll", "LICENSE", "THIRD-PARTY-NOTICES.txt", "README-linux.txt", "quadremesh\LICENSE-InstantMeshes.txt")) {
        $p = Join-Path $OutputDir $req
        if (-not (Test-Path $p)) {
            throw "Required bundle file missing: $req"
        }
    }

    foreach ($elfBin in @("Meshsmith.Cli", "Meshsmith.Worker")) {
        $p = Join-Path $OutputDir $elfBin
        if (-not (Test-ElfMagic -FilePath $p)) {
            throw "Expected ELF binary header on $elfBin"
        }
    }

    $allFiles = @(Get-ChildItem -Path $OutputDir -Recurse -File)
    $forbidden = @($allFiles | Where-Object { $_.Extension -in @(".exe", ".dylib", ".pdb") -or $_.Name -like "*TxLib*" })
    if ($forbidden.Count -gt 0) {
        $names = ($forbidden | ForEach-Object { $_.Name }) -join ", "
        throw "Forbidden files found in Linux bundle: $names"
    }

    $dllFiles = @($allFiles | Where-Object { $_.Extension -ieq ".dll" })
    $nativeDlls = @($dllFiles | Where-Object { -not (Test-ClrAssembly -FilePath $_.FullName) })
    if ($nativeDlls.Count -gt 0) {
        $names = ($nativeDlls | ForEach-Object { $_.Name }) -join ", "
        throw "Native Windows DLL(s) leaked into Linux bundle: $names"
    }

    $soFiles = @($allFiles | Where-Object { $_.Name -like "*.so" -or $_.Name -like "*.so.*" })
    if ($soFiles.Count -eq 0) {
        throw "No Linux .so native libraries found in $OutputDir"
    }

    $totalBytes = ($allFiles | Measure-Object -Property Length -Sum).Sum
    $totalMB = [Math]::Round($totalBytes / 1MB, 2)

    Write-Host ""
    Write-Host "=== Meshsmith Linux ($Runtime) Bundle Inventory ==="
    Write-Host "  Output Dir       : $OutputDir"
    Write-Host "  Total Files      : $($allFiles.Count)"
    Write-Host "  Total Size       : $totalMB MB ($totalBytes bytes)"
    Write-Host "  ELF Executables  : Meshsmith.Cli, Meshsmith.Worker$(if ($hasQuadOverlay) { ', quadremesh/meshsmith-quadremesh' } else { '' })"
    Write-Host "  Managed .NET DLL : $($dllFiles.Count) (0 native Windows DLLs)"
    Write-Host "  Linux .so Libs   : $($soFiles.Count)"
    Write-Host "  QuadRemesh Bin   : $(if ($hasQuadOverlay) { 'bundled (native overlay)' } else { 'not present on Windows host (built on Linux via scripts/linux/build-quadremesh.sh)' })"
    Write-Host "  Assimp Native    : $(if ($hasAssimpOverlay) { 'bundled (self-contained v4.1.0 overlay)' } else { 'NuGet stock libassimp.so (run scripts/linux/build-assimp.sh on Linux for zero-minizip)' })"
    Write-Host "  Notices & Docs   : LICENSE, THIRD-PARTY-NOTICES.txt, README-linux.txt, quadremesh/LICENSE-InstantMeshes.txt"
    Write-Host "==================================================="
}
finally {
    if (Test-Path $stageRoot) {
        Remove-Item -Path $stageRoot -Recurse -Force -ErrorAction SilentlyContinue
    }
}
