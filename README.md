<div align="center">

<img src="icon/icon_raw.png" alt="Meshsmith Logo" width="196" />

# Meshsmith

**Offline Mesh → Editable CAD (`STEP AP242` / `IGES` / `2D DXF·SVG`) Converter, Metrology Suite & Local MCP Server**

[![Latest Release](https://img.shields.io/github/v/release/TankTopGorilla/Meshsmith?style=for-the-badge&color=0ea5e9&label=Release)](https://github.com/TankTopGorilla/Meshsmith/releases/latest)
[![Platform](https://img.shields.io/badge/Windows%20%C2%B7%20Linux%20%C2%B7%20macOS%20Desktop%20%2B%20CLI%20%2B%20MCP-.NET%208-2563eb?style=for-the-badge)](https://github.com/TankTopGorilla/Meshsmith/releases/latest)
[![Kernel](https://img.shields.io/badge/OCCT%208.0.1-NetOcc%208.0.1.1-0284c7?style=for-the-badge)](#third-party-components)
[![Tests](https://img.shields.io/badge/Tests-824%20Passing-10b981?style=for-the-badge)](#build-from-source)
[![Offline](https://img.shields.io/badge/100%25%20Offline-Zero%20Network-6366f1?style=for-the-badge)](#offline--verified-by-design)
[![License](https://img.shields.io/badge/License-MIT%20%2B%20Commons%20Clause-475569?style=for-the-badge)](#license)

<p>
  <a href="https://github.com/TankTopGorilla/Meshsmith/releases/latest"><strong>⬇ Download Release</strong></a>
  &nbsp;·&nbsp;
  <a href="#showcase">UI Showcase</a>
  &nbsp;·&nbsp;
  <a href="#features">Features</a>
  &nbsp;·&nbsp;
  <a href="#cli-usage">CLI Usage</a>
  &nbsp;·&nbsp;
  <a href="#local-mcp-server-meshsmithmcp">MCP Server</a>
  &nbsp;·&nbsp;
  <a href="CHANGELOG.md">Changelog</a>
</p>

</div>

---

**Meshsmith** turns triangle meshes (**`.stl` · `.obj` · `.ply` · `.glb` · `.gltf` · `.fbx` · `.3mf`**) into clean, editable **STEP AP242** (with `--step-schema ap214` legacy fallback) and **IGES 5.3** B-Rep geometry ready for SolidWorks, Fusion, FreeCAD, Inventor, NX, CadQuery, or Build123d — powered by **Open CASCADE 8.0.1** via **`NetOcc 8.0.1.1`**.

- **Prismatic & Scan-Aware CAD parts** → fits exact analytic surfaces (**planes, cylinders, cones, tori, spheres**), bridges fillet/blend strips (`Cylinder`/`Torus`/`NURBS`), snaps revolution/extrusion axes, aligns to **3-2-1 engineering datums** (including interactive face **Datum Z** selection & `--datum-normal`), and automatically engages **Scan-Aware Prismatic** preprocessing (`--scan-aware`) on noisy 3D scans without touching clean CAD meshes.
- **True Hybrid CAD parts (`--mode hybrid`)** → locks exact analytic primitives for mounting planes, bores, and bosses while surfacing smooth organic/cast transitions with boundary-constrained **C² NURBS** patches in a single B-Rep body.
- **Class-A G² Freeform NURBS & 3D scans** → cleans scans with **smart mounting-hole preservation** (`--lock-hole`), scales quad budgets via **genus- & feature-aware topology analysis**, fits fold-free **coupled multi-patch G¹/G² fair bicubic NURBS** (`C1Mult2InternalKnots == 0`, audited `G2CurvatureJumpMedian`/`P90`), refines local outlier zones via **deviation-driven adaptive patch refinement** (`--no-adaptive-refine`), and solidifies thin-walled scans automatically.
- **Cross-Platform Desktop UI, Metrology & Local MCP Server** → native **Avalonia 11.3.10 Desktop App (`Meshsmith.Desktop`)** on **Windows, Linux (`linux-x64`), and macOS Apple Silicon (`osx-arm64`)** (plus Windows WPF `Meshsmith.App`) with interactive software-rendered **3D CAD Viewport** (**Solid**, **Source Mesh**, **Edges**, **Iso-Curves**, **Curvature**, **±mm Deviation Heatmap**, **12-Band Zebra Stripes**), **2D DXF R12 / SVG cross-sections**, standalone **offline HTML metrology reports**, and a **zero-network local `stdio` MCP server (`Meshsmith.Mcp`)** exposing 5 CAD tools for AI & programmatic CAD workflows.
- **Zero cloud, zero account, zero telemetry** — deterministic local processing with mandatory disk read-back verification on every export.

---

## Showcase

### Freeform Class-A C² NURBS Auto-Surfacing — 3D-Scanned Automotive Bumper
> `S13_Custom_Bumper.stl` (`40,376` triangles) → **`471` 100% C² Class-A bicubic NURBS faces** (`0` C¹ internal knots), **`1` valid watertight solid**, **`0.112 mm` median deviation (`1.133 mm` P95)**, automatic `3.00 mm` thin-wall solidification, `0` BOP self-intersections, CAD Boolean-cut verified.

![Meshsmith Freeform Class-A C2 NURBS surfacing S13_Custom_Bumper.stl into 471 bicubic NURBS faces and 1 valid watertight solid](docs/images/meshsmith-freeform-bumper.png)

### Prismatic Analytic CAD — Multi-Primitive Mechanical Part
> `test_tube_stand.stl` (`5,188` triangles) → exact **20 planes, 18 cylinders, 8 cones** recognized with CAD boundary edges overlaid, **`1` valid watertight solid**, **`0.0205 mm` max deviation** in **`3.56 s`**.

![Meshsmith Prismatic analytic CAD conversion of test_tube_stand.stl recognizing planes, cylinders, and cones into a valid solid in 3.56 seconds](docs/images/meshsmith-prismatic-stand.png)

---

## Features

| Capability | Details |
| :--- | :--- |
| **4-Mode Surfacing Engine (`Auto` v2 + `Hybrid`)** | Switch between **`Prismatic`** (analytic CAD primitives), **`Freeform`** (Class-A G² fair bicubic NURBS), **`Hybrid`** (locked analytic primitives + C² NURBS transitions via `HybridSurfacingEngine`), or **`Auto`** (fast `MeshDnaProfiler` profiling `1M+` tris in `< 0.5 s` for 3-way routing across `Prismatic`, `Hybrid`, and `Freeform`). Includes a **Prismatic dense-scan facet sewing fuse** for low-recognition scans. |
| **Class-A G² Fairing, Adaptive Local Refinement & Genus-Aware Quad Budget** | Coupled multi-patch **G¹/G² cross-seam fairing** with deterministic parallel pure-C# Jacobi-PCG solves, audited cross-seam curvature-jump metrics (**`G2CurvatureJumpMedian`**, **`G2CurvatureJumpP90`**) and strictly **`C1Mult2InternalKnots == 0`**. **`AdaptivePatchRefiner`** (on by default; opt-out with **`--no-adaptive-refine`**) enriches only high-P95 outlier patches via matched boundary `mult == 1` knot insertion while preserving watertightness (`FreeEdges == 0`). **`GenusAwareQuadBudget`** scales automatic quad budgets using Euler characteristic / topological genus, boundary loop count, ridge length, and curvature complexity while keeping smooth scan presets lean. |
| **Scan-Aware Prismatic v2, Fillets & Seam Salvage** | **`ScanAwarePrismaticPreprocessor`** (`--scan-aware` / `--no-scan-aware`, automatic on noisy scans with zero-overhead clean-CAD bypass) adds crease-locked bilateral normal smoothing, feature-preserving decimation, adaptive noise-scaled tolerance, and **`FastRansacSegmenter`** normal-guided RANSAC recovery. **`FilletBridgeRecognizer`** upgrades transition strips to cylindrical/toroidal fillets or smooth NURBS blends, **`AxialConstraintRecognizer`** enforces monotone revolution/extrusion axes, and **`ClusterSalvage`** minimizes per-cluster seam fallback. |
| **Interactive Controls & 3-2-1 Engineering Datum Alignment** | Tune **Crease Angle (°)** (`--crease`), **Preserve Mounting Holes** (`--fill-all-holes`), **Adaptive Refinement** (`--no-adaptive-refine`), custom **Locked Hole Centers** (`--lock-hole <x,y,z>`), and **3-2-1 Datum Alignment** (`--align-mode none\|pca\|datum`, `--datum-normal <x,y,z>`). In the desktop UI, pick any face directly in the 3D viewport or Inspector (**"Use Selected Face as Datum Z"** / `Shift+Click`) to override the primary `+Z` resting datum without falling back to PCA. |
| **7 Mesh Formats incl. `.3mf`, Full Units & Unit Advisor** | Opens **`.stl`**, **`.obj`**, **`.ply`** (ASCII & binary), **`.glb`**, **`.gltf`**, **`.fbx`**, and **`.3mf`** (**3D Manufacturing Format** — pure managed OPC Core 1.2.3 + Production Extension `p:path` external component models, declared units across `mm`/`cm`/`m`/`in`/`ft`/`μm`, nested 3×4 affine transforms, mirror winding preservation, and instancing). Explicit unit scaling (**`auto`**, **`mm`**, **`cm`**, **`m`**, **`in`**) paired with pre-run **`MeshUnitAdvisor`** mismatch detection. |
| **Cross-Platform Avalonia 11.3.10 Desktop App & 3D CAD Viewport** | Native dark CAD desktop app (**`Meshsmith.Desktop`**, Avalonia 11.3.10) running on **Windows (`win-x64`)**, **Linux (`linux-x64`)**, and **macOS Apple Silicon (`osx-arm64`)** alongside the Windows WPF shell (**`Meshsmith.App`**). Features a pure-C# z-buffered software-rendered interactive **3D CAD Viewport** (`CadViewportControl` / `CadSoftwareRenderer`, zero GPU driver fragility) supporting **Solid surface categories**, **Before/After Source Mesh**, **CAD Boundary Edges**, **NURBS Iso-Curves**, **Mean Curvature**, **±mm Deviation Heatmap (5-stop legend + RMS/P50/P95/P99)**, and **12-Band Zebra Reflection Stripes**. |
| **Local Zero-Network `stdio` MCP Server (`Meshsmith.Mcp`)** | Strictly offline JSON-RPC 2.0 `stdio` Model Context Protocol server exposing **5 CAD tools** (`meshsmith_profile_mesh`, `meshsmith_convert_mesh`, `meshsmith_extract_features`, `meshsmith_export_sections`, `meshsmith_probe_step`) for **CadQuery**, **Build123d**, **FreeCAD**, **SolidWorks**, and local AI IDE agents — zero network sockets, zero `System.Net*`, pure JSON-RPC `stdout`. |
| **STEP AP242, 2D DXF/SVG Sections & Offline HTML Report** | Exports **STEP AP242 (`AP242DIS`)** by default (`--step-schema ap214` fallback) and optional **IGES 5.3**, slices B-Rep solids along XY/XZ/YZ datum planes into CAD-importable **DXF R12 + SVG** sketches (`--export-sections <dir>`), and generates single-file **offline HTML metrology reports** (`--html-report <path>`) with inline SVG surface-mix and signed-deviation histograms. |
| **Crash Isolation & Diagnostics** | All OCCT & remeshing work runs out-of-process in **`Meshsmith.Worker`** over `NamedPipeServerStream` (zero in-process OCCT in either WPF or Avalonia UI processes), guarded by **`WorkerWatchdog`** stall detection and one-click diagnostics archive export (`Ctrl+Shift+D`). |

---

## Quick Download & Install

### Windows (`win-x64`)
1. Download the release archive from [**Latest Release**](https://github.com/TankTopGorilla/Meshsmith/releases/latest) (or CI artifacts: `Meshsmith-win-x64.zip` WPF, `Meshsmith-Desktop-win-x64.zip` Avalonia, `Meshsmith-Mcp-win-x64.zip` MCP server).
2. Extract anywhere and launch **`Meshsmith.App.exe`** (WPF) or **`Meshsmith.Desktop.exe`** (Avalonia).
3. Drop any `.stl`, `.obj`, `.ply`, `.glb`, `.gltf`, `.fbx`, or `.3mf` file onto the window, verify units if **`MeshUnitAdvisor`** flags a mismatch, and click **Convert** (`F5`).

### Linux (`linux-x64`) & macOS Apple Silicon (`osx-arm64`)
- Unified cross-platform bundles (**`Meshsmith.Desktop`** Avalonia GUI + **`Meshsmith.Mcp`** + **`Meshsmith.Cli`** + **`Meshsmith.Worker`** + `NetOcc` OCCT 8.0.1 natives + static `meshsmith-quadremesh` + FBX-only `libassimp`) are built, audited, and published in GitHub Actions (`build-linux.yml`, `build-macos.yml`).
- Extract the `.tar.gz` archive:
  - **macOS (`osx-arm64`):** Clear Gatekeeper quarantine once (`xattr -dr com.apple.quarantine ./Meshsmith-osx-arm64`), then launch `./Meshsmith.Desktop` or run `./Meshsmith.Cli` / `./Meshsmith.Mcp`.
  - **Linux (`linux-x64`):** Run `./Meshsmith.Desktop` for the native GUI, or `./Meshsmith.Cli` / `./Meshsmith.Mcp` headlessly.

### Requirements
- **Windows:** Windows 10/11 (64-bit) + [**.NET 8 Desktop Runtime (x64)**](https://dotnet.microsoft.com/download/dotnet/8.0) (for WPF `Meshsmith.App`) or [**.NET 8 Runtime (x64)**](https://dotnet.microsoft.com/download/dotnet/8.0) (for Avalonia `Meshsmith.Desktop`, CLI & MCP)
- **Linux (`x64`) / macOS (`arm64`):** [**.NET 8 Runtime**](https://dotnet.microsoft.com/download/dotnet/8.0) (plus `libfontconfig1` on Linux desktop systems)
- **Bundled natively:** **Open CASCADE 8.0.1** (via `NetOcc 8.0.1.1`), Avalonia/SkiaSharp natives, Assimp (FBX-only), and the headless Instant Meshes quad remesher are included inside the release package.

---

## How It Works

```text
  Input Mesh (.stl / .obj / .ply / .glb / .gltf / .fbx / .3mf)
                         │
        Unit Scaling (auto|mm|cm|m|in) + MeshUnitAdvisor
        Alignment (--align-mode none|pca|datum · --datum-normal)
        Auto v2: MeshDnaProfiler (<0.5 s on 1M+ tris -> 3-way route)
                         │
       ┌─────────────────┼─────────────────┐
       ▼                 ▼                 ▼
  PRISMATIC MODE    HYBRID MODE       FREEFORM MODE
  1. Weld, repair &  1. Lock exact     1. Scan clean, denoise,
     optional           analytic          HoleClassifier & --lock-hole
     Scan-Aware         primitives     2. GenusAwareQuadBudget +
     bilateral       2. Partition &       Instant Meshes quad remesh
     preprocess         surface organic3. Motorcycle packing + coupled
  2. Flood/FastRansac   remainder with    multi-patch G¹/G² fair C² NURBS
     + FilletBridge +   C² NURBS          (C1Mult2InternalKnots == 0)
     AxialConstraint 3. Sew unified    4. AdaptivePatchRefiner (local P95
  3. Trim, Cluster-     Analytic+NURBS    enrichment, matched seams)
     Salvage & sew      B-Rep body     5. Scale-safe thin-wall solidify
       └─────────────────┼─────────────────┘
                         ▼
   Export STEP AP242 (or AP214) + optional IGES 5.3
   Optional: 2D DXF/SVG Sections · Offline HTML Report · MCP JSON-RPC
                         │
                         ▼
   ±mm Deviation Metrology & Mandatory Disk Read-Back (StepProbe)
   (RMS/P50/P95/P99 · G¹/G² continuity · volume · watertightness)
```

---

## CLI Usage

```bash
# Analytic mechanical part (.stl or .3mf) -> STEP AP242 (default prismatic mode)
Meshsmith.Cli convert part.stl -o part.step
Meshsmith.Cli convert assembly.3mf -o assembly.step

# 3-2-1 engineering datum alignment with explicit primary face normal override
Meshsmith.Cli convert bracket.stl --align-mode datum --datum-normal 0,0,1 -o bracket.step

# Inch-scaled 3D scan -> Class-A G2 Freeform NURBS STEP + locked hole + HTML report
Meshsmith.Cli convert scan_in.stl --mode freeform --units in --detail medium --no-iges \
  --crease 35 --lock-hole 12.5,0,4.0 --html-report report.html -o scan.step

# Disable adaptive local patch refinement for a fixed-patch-grid Freeform export
Meshsmith.Cli convert scan.stl --mode freeform --no-adaptive-refine --no-iges -o scan.step

# True Hybrid mode (locked analytic faces + C² NURBS transitions) with 2D sections & HTML report
Meshsmith.Cli convert cast_bracket.stl --mode hybrid --export-sections ./sections \
  --html-report report.html -o cast_bracket.step

# Force Scan-Aware Prismatic preprocessing on a noisy mechanical 3D scan
Meshsmith.Cli convert noisy_housing.stl --mode prismatic --scan-aware -o housing.step

# Auto-detect mode (3-way Prismatic / Hybrid / Freeform via MeshDnaProfiler) with wall thickening
Meshsmith.Cli convert open_scan.obj --mode auto --thicken 3.0 --align --fill-all-holes -o solid.step

# Require a watertight solid (refuse open shells) with legacy STEP AP214 schema
Meshsmith.Cli convert part.ply --strict-solid --step-schema ap214 --units cm -o part.step

# Inspect an exported STEP or IGES file
Meshsmith.Cli probe part.step
```

Key flags:
- `--mode prismatic|freeform|hybrid|auto` — surfacing engine selection (default `prismatic`)
- `--scan-aware` / `--no-scan-aware` — force or disable Scan-Aware Prismatic preprocessing (default automatic via `MeshDnaProfiler`)
- `--units auto|mm|cm|m|in` — explicit coordinate unit scaling (default `auto`; honours declared `<model unit="...">` on `.3mf`)
- `--step-schema ap242|ap214` — STEP export schema (default `ap242` / `AP242DIS`)
- `--align-mode none|pca|datum` — rigid alignment mode (`--align` remains shorthand for `pca`)
- `--datum-normal <x,y,z>` — override 3-2-1 primary datum plane normal (auto-enables `datum` alignment)
- `--lock-hole <x,y,z>` — lock a 3D hole center (mm) against Freeform scan hole-filling (repeatable)
- `--no-adaptive-refine` — disable deviation-driven adaptive local NURBS patch refinement (enabled by default)
- `--export-sections <dir>` — write XY/XZ/YZ 2D cross-section sketches as DXF R12 and SVG
- `--html-report <path>` — write a single-file offline HTML metrology & inspection report
- `--detail coarse|medium|fine`, `--target-quads <N>`, `--crease <deg>`, `--hard-crease <deg>`, `--thicken <mm>`, `--symmetry auto|strict|none`, `--fill-all-holes`, `--fill-holes <mm>`, `--denoise <N>`
- `--tolerance <mm>`, `--no-iges`, `--strict-solid`, `--segmenter flood|ransac`, `--decimate`, `--quiet`

---

## Local MCP Server (`Meshsmith.Mcp`)

**`Meshsmith.Mcp`** is a strictly offline, zero-network Model Context Protocol server speaking newline-delimited JSON-RPC 2.0 (`protocolVersion: 2024-11-05`) over `stdin`/`stdout` (with all diagnostics routed to `stderr`). It connects local AI assistants and programmatic CAD scripts (**CadQuery**, **Build123d**, **FreeCAD**, **SolidWorks**) directly to Meshsmith's OCCT 8.0.1 engine:

| MCP Tool | Purpose |
| :--- | :--- |
| `meshsmith_profile_mesh` | Inspects any local mesh (`.stl`, `.obj`, `.ply`, `.glb`, `.gltf`, `.fbx`, `.3mf`): bounds, triangle/vertex counts, manifold health, `MeshUnitAdvisor` warnings, `MeshDnaProfiler` noise/analytic DNA, and recommended surfacing mode. |
| `meshsmith_convert_mesh` | Converts a local mesh into verified **STEP AP242/AP214** (plus optional IGES, 2D DXF/SVG sections, and offline HTML metrology report) with full deviation statistics. |
| `meshsmith_extract_features` | Extracts a structured analytic **CAD Feature Graph** (planes, cylinders, cones, tori, spheres, shared revolution/extrusion axes, global constraint snaps, and classified mounting holes) for direct parametric reconstruction in CadQuery / Build123d / FreeCAD. |
| `meshsmith_export_sections` | Slices an existing STEP file along orthogonal XY, XZ, and YZ planes (with optional mm offsets) into ASCII **DXF R12** and **SVG** sketches. |
| `meshsmith_probe_step` | Inspects any local `.step`/`.stp`/`.igs`/`.iges` file via `StepProbe`, returning schema, solid/shell/face/edge/free-edge counts, validity verdict, volume, surface area, bounding box, and surface-type census. |

Example MCP client configuration (Claude Desktop / Cursor / local AI IDEs):

```json
{
  "mcpServers": {
    "meshsmith": {
      "command": "/path/to/Meshsmith.Mcp",
      "args": []
    }
  }
}
```

---

## Offline & Verified by Design

- **Zero network code (`NoNetworkTests`, `DesktopAssemblyAuditTests`, `NoOcctNetNagWrapperTests` & packaging audits):** Automated `PEReader` metadata tests inspect compiled `Meshsmith.App.dll`, `Meshsmith.Desktop.dll`, `Meshsmith.Mcp.dll`, `Meshsmith.Core.dll`, `Meshsmith.Worker.dll`, and `Meshsmith.Cli.dll` binaries and fail the build if any shipped assembly references `System.Net*`. Generated HTML metrology reports are 100% self-contained with zero external links, scripts, fonts, or CDNs.
- **Zero nag-wrapper guard (`NoOcctNetNagWrapperTests`):** Automated PE metadata and `.csproj` tests verify zero `Occt.NET` references anywhere in the solution; all geometry runs on **Open CASCADE 8.0.1** through **`NetOcc 8.0.1.1`**.
- **No silent bad exports:** Every STEP file is read back from disk via OCCT (`ArtifactVerifier` / `StepProbe`) and checked against the in-memory B-Rep (face count, solid count, volume/area, and validity) before Meshsmith reports success.
- **Diagnostics on demand (`Ctrl+Shift+D`):** Export logs, timings, and crash/stall context into a local `%TEMP%\meshsmith-*-diag-*.zip` bundle directly from either the WPF or Avalonia desktop UI.

---

## Build from Source

### Windows (Full Solution: WPF + Avalonia Desktop + MCP + CLI/Worker)
```powershell
# Build full 9-project solution (Release)
dotnet build Meshsmith.slnx -c Release

# Run all 3 test suites (Core.Tests + App.Tests + Desktop.Tests)
dotnet test Meshsmith.slnx -c Release

# Publish Windows bundles (win-x64)
dotnet publish src/Meshsmith.App/Meshsmith.App.csproj -c Release -r win-x64 --self-contained false -o dist/Meshsmith-win-x64
dotnet publish src/Meshsmith.Desktop/Meshsmith.Desktop.csproj -c Release -r win-x64 --self-contained false -o dist/Meshsmith-Desktop-win-x64
dotnet publish src/Meshsmith.Mcp/Meshsmith.Mcp.csproj -c Release -r win-x64 --self-contained false -o dist/Meshsmith-Mcp-win-x64
```

### Linux (`linux-x64`) & macOS Apple Silicon (`osx-arm64`)
```bash
# Build cross-platform Desktop, MCP, CLI, Worker & run Core + Desktop tests
dotnet build src/Meshsmith.Core/Meshsmith.Core.csproj -c Release
dotnet build src/Meshsmith.Cli/Meshsmith.Cli.csproj -c Release
dotnet build src/Meshsmith.Worker/Meshsmith.Worker.csproj -c Release
dotnet build src/Meshsmith.Mcp/Meshsmith.Mcp.csproj -c Release
dotnet build src/Meshsmith.Desktop/Meshsmith.Desktop.csproj -c Release
dotnet test tests/Meshsmith.Core.Tests/Meshsmith.Core.Tests.csproj -c Release
dotnet test tests/Meshsmith.Desktop.Tests/Meshsmith.Desktop.Tests.csproj -c Release

# Build native quadremesh/assimp and package unified tarball (Desktop + MCP + CLI + Worker)
./scripts/linux/build-quadremesh.sh && ./scripts/linux/build-assimp.sh && ./scripts/linux/package.sh
# or on macOS Apple Silicon (osx-arm64):
bash scripts/macos/build-quadremesh.sh && bash scripts/macos/build-assimp.sh && bash scripts/macos/package.sh
```

### Project Layout (9 Projects in `Meshsmith.slnx`)

```text
src/Meshsmith.Core       7 mesh readers (incl. .3mf), unit advisor, repair, analytic fitting,
                         3-2-1 datum aligner, Hybrid engine, Class-A G² NURBS + AdaptivePatchRefiner
                         + GenusAwareQuadBudget, STEP AP242/IGES/DXF/SVG/HTML exporters & StepProbe
src/Meshsmith.Desktop    Cross-platform Avalonia 11.3.10 dark CAD Desktop App (Windows/Linux/macOS)
                         with pure-C# z-buffered 3D viewport (Heatmap/Zebra/Curvature/Edges) & Worker IPC
src/Meshsmith.App        Windows WPF dark CAD desktop shell, HelixToolkit 3D viewport & Worker IPC
src/Meshsmith.Mcp        Zero-network local stdio MCP server (JSON-RPC 2.0, 5 CAD tools)
src/Meshsmith.Worker     Isolated net8.0 child process running OCCT & quad remeshing safely out-of-process
src/Meshsmith.Cli        Cross-platform net8.0 headless CLI converter and STEP/IGES probe
native/quadremesh        Offline headless Instant Meshes quad remesher (C++ source + platform binaries)
scripts/                 Linux (linux-x64) and macOS (osx-arm64) native build & packaging scripts
.github/workflows/       Automated Windows, Linux, and macOS CI build, test, and binary-audit pipelines
tests/                   Meshsmith.Core.Tests + Meshsmith.App.Tests + Meshsmith.Desktop.Tests
fixtures/                Unit & regression test meshes
tools/                   Corpus benchmark runner and evaluation scripts
```

---

## Known Limits

- **Very dense meshes in Prismatic mode:** Meshes above `200k` triangles are automatically quadric-decimated to `60k` before analytic classification; dense organic scans with low analytic recognition (`< 15%` analytic area share and `> 15k` faceted triangles) trigger the bounded facet sewing fuse and recommend switching to `Freeform` mode.
- **Broken / non-manifold meshes:** Severe input defects (self-intersections, non-manifold edges) are surfaced honestly as input defects rather than silently exporting invalid solids.
- **CPU architectures:** Upstream `NetOcc 8.0.1.1` provides native OCCT 8.0.1 binaries for `win-x64`, `linux-x64`, and `osx-arm64` (Apple Silicon); Intel macOS (`osx-x64`) and `linux-arm64` are not currently shipped.

---

## Third-Party Components

- [**Open CASCADE Technology (OCCT) 8.0.1**](https://dev.opencascade.org/) — LGPL 2.1 with OCCT exception (shipped as separate unmodified native libraries) via [**NetOcc 8.0.1.1**](https://www.nuget.org/packages/NetOcc) (MIT).
- [**Avalonia UI 11.3.10**](https://avaloniaui.net/) (MIT), [**SkiaSharp 2.88.9**](https://github.com/mono/SkiaSharp) (MIT), and [**HarfBuzzSharp 8.3.1.1**](https://github.com/mono/SkiaSharp) (MIT / Old MIT) — cross-platform desktop UI (`Meshsmith.Desktop`).
- [**Instant Meshes**](https://github.com/wjakob/instant-meshes) — BSD 3-Clause (static headless CLI in `quadremesh/meshsmith-quadremesh[.exe]`).
- [**HelixToolkit.Wpf 3.1.2**](https://github.com/helix-toolkit/helix-toolkit) — MIT (Windows WPF shell `Meshsmith.App`).
- [**geometry3Sharp 1.0.324**](https://github.com/gradientspace/geometry3Sharp) — Boost Software License 1.0.
- [**SharpGLTF.Core 1.0.7**](https://github.com/vpenades/SharpGLTF) — MIT.
- [**AssimpNet 4.1.0**](https://github.com/assimp/assimp-net) (MIT) & [**Open Asset Import Library (assimp)**](https://github.com/assimp/assimp) (BSD 3-Clause).

Full notices and licence texts are shipped in `THIRD-PARTY-NOTICES.txt` and `licenses/` inside every release package.

---

## License

**Source-available, free to use — not free to sell.** MIT plus the [**Commons Clause**](https://commonsclause.com/) condition (see [LICENSE](LICENSE)):

- ✅ **Use it for anything, including commercial work** — run it in your shop, company, on client parts, or modify it for your own use.
- ✅ **Share it** with the licence attached.
- ❌ **Don't sell it** — not the app, not a bundle containing it, and not a paid service whose value derives substantially from Meshsmith itself.
