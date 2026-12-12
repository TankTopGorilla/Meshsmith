<div align="center">

<img src="icon/icon_raw.png" alt="Meshsmith Logo" width="196" />

# Meshsmith

**Offline Mesh → Editable CAD (`STEP` / `IGES`) Converter for Mechanical Parts & 3D Scans**

[![Latest Release](https://img.shields.io/github/v/release/TankTopGorilla/Meshsmith?style=for-the-badge&color=0ea5e9&label=Release)](https://github.com/TankTopGorilla/Meshsmith/releases/latest)
[![Platform](https://img.shields.io/badge/Windows-x64%20%C2%B7%20.NET%208-2563eb?style=for-the-badge&logo=windows)](https://github.com/TankTopGorilla/Meshsmith/releases/latest)
[![Tests](https://img.shields.io/badge/Tests-450%20Passing-10b981?style=for-the-badge)](#build-from-source)
[![Offline](https://img.shields.io/badge/100%25%20Offline-Zero%20Network-6366f1?style=for-the-badge)](#offline--verified-by-design)
[![License](https://img.shields.io/badge/License-MIT%20%2B%20Commons%20Clause-475569?style=for-the-badge)](#license)

<p>
  <a href="https://github.com/TankTopGorilla/Meshsmith/releases/latest"><strong>⬇ Download Windows Release</strong></a>
  &nbsp;·&nbsp;
  <a href="#showcase">UI Showcase</a>
  &nbsp;·&nbsp;
  <a href="#features">Features</a>
  &nbsp;·&nbsp;
  <a href="#cli-usage">CLI Usage</a>
  &nbsp;·&nbsp;
  <a href="CHANGELOG.md">Changelog</a>
</p>

</div>

---

**Meshsmith** turns triangle meshes (**`.stl` · `.obj` · `.ply` · `.glb` · `.gltf` · `.fbx`**) into clean, editable **STEP AP214** and **IGES 5.3** B-Rep geometry ready for SolidWorks, Fusion, FreeCAD, Inventor, or NX.

- **Prismatic CAD parts** → fits exact analytic surfaces (**planes, cylinders, cones, tori, spheres**), trims and sews them into watertight solids.
- **3D scans & organic shapes** → cleans, quad-remeshes, and fits fold-free **C¹ bicubic NURBS** patches with automatic thin-wall solidification.
- **Zero cloud, zero account, zero telemetry** — deterministic local processing with mandatory disk read-back verification on every export.

---

## Showcase

### Freeform NURBS Auto-Surfacing — 3D-Scanned Automotive Bumper
> `S13_Custom_Bumper.stl` (`40,376` triangles) → **`882` bicubic NURBS faces**, **`1` valid watertight solid**, **`0.123 mm` median deviation**, automatic `3.00 mm` thin-wall solidification, STEP verified in **`11.32 s`**.

![Meshsmith Freeform NURBS surfacing S13_Custom_Bumper.stl into 882 bicubic NURBS faces and 1 valid solid in 11.32 seconds](docs/images/meshsmith-freeform-bumper.png)

### Prismatic Analytic CAD — Multi-Primitive Mechanical Part
> `test_tube_stand.stl` (`5,188` triangles) → exact **20 planes, 18 cylinders, 8 cones** recognized with CAD boundary edges overlaid, **`1` valid watertight solid**, **`0.0205 mm` max deviation** in **`3.56 s`**.

![Meshsmith Prismatic analytic CAD conversion of test_tube_stand.stl recognizing planes, cylinders, and cones into a valid solid in 3.56 seconds](docs/images/meshsmith-prismatic-stand.png)

---

## Features

| Capability | Details |
| :--- | :--- |
| **Dual Surfacing Engine** | Switch between **`Prismatic`** (analytic CAD primitives), **`Freeform`** (packed bicubic NURBS), or **`Auto`** (curvature & analytic pre-check auto-detection). |
| **Analytic Primitive Fitting** | Recognizes **planes, cylinders, cones, tori, and spheres**, splits region-junction boundaries cleanly, and falls back honestly to verified `SHELL_BASED_SURFACE_MODEL` open shells or exact faceted solids when a seam cannot close. |
| **Freeform NURBS Auto-Surfacing** | Built-in scan cleaning, bilateral denoising, offline deterministic **Instant Meshes** quad remeshing, Catmull-Clark shrinkwrap, fold-free C¹ bicubic NURBS packing, multi-body handling, PCA axis alignment, and collision-free thin-wall solidification (`--thicken`). |
| **6 Mesh Input Formats** | Opens **`.stl`**, **`.obj`**, **`.ply`** (ASCII & binary), **`.glb`**, **`.gltf`**, and **`.fbx`** with explicit unit handling (`Auto`, `mm`, `m`). glTF metres (`×1000`) are applied automatically; ambiguous FBX units surface an explicit warning rather than guessing. |
| **Interactive 3D CAD Viewport** | Color-coded surface legend & mix bar, **Before / After** source mesh comparison toggle, **CAD boundary edges** overlay, turntable orbit, ViewCube, and worker-isolated binary preview loading (`part-preview.bin`). |
| **Crash-Isolated Architecture** | All OCCT & remeshing work runs in an isolated `Meshsmith.Worker` child process over IPC with live stage ETA, child CPU beats, mid-read cancellation, and one-click diagnostic bundles (`%TEMP%\meshsmith-diag-*.zip`). |
| **Headless CLI** | Full automation & batch scripting via `Meshsmith.Cli.exe` with deterministic `InvariantCulture` output and explicit exit codes. |

---

## Quick Download & Install

1. Download **`Meshsmith-0.2.0-win-x64.zip`** from the [**Latest Release**](https://github.com/TankTopGorilla/Meshsmith/releases/latest).
2. Extract anywhere and run **`Meshsmith.App.exe`**.
3. Drop any `.stl`, `.obj`, `.ply`, `.glb`, `.gltf`, or `.fbx` file onto the window and click **Convert** (`F5`).

### Requirements
- **Windows 10 or 11 (64-bit)**
- [**.NET 8 Desktop Runtime (x64)**](https://dotnet.microsoft.com/download/dotnet/8.0) — the app is framework-dependent; OCCT 7.9.0, Assimp, and the Instant Meshes quad remesher are bundled inside the zip.

---

## How It Works

```text
  Input Mesh (.stl / .obj / .ply / .glb / .gltf / .fbx)
                         │
            ┌────────────┴────────────┐
            ▼                         ▼
     PRISMATIC MODE             FREEFORM MODE
  1. Weld & repair mesh       1. Scan clean, denoise & fill pinholes
  2. Segment & fit analytic   2. Offline quad remesh (Instant Meshes)
     planes/cyls/cones/       3. Catmull-Clark shrinkwrap & C1 bicubic
     tori/spheres                NURBS patch packing
  3. Trim & sew B-Rep         4. Thin-wall solidification / multi-body
     solid (or honest open       B-Rep assembly
     shell / faceted solid)
            └────────────┬────────────┘
                         ▼
       Export STEP AP214 (+ optional IGES 5.3)
                         │
                         ▼
     Mandatory Disk Read-Back & Artifact Verification
   (face count · volume · watertightness · surface deviation)
```

---

## CLI Usage

```bash
# Analytic mechanical part (default prismatic mode)
Meshsmith.Cli.exe convert part.stl -o part.step

# 3D scan / organic bumper -> bicubic NURBS STEP (skip IGES)
Meshsmith.Cli.exe convert scan.stl --mode freeform --detail medium --no-iges -o scan.step

# Auto-detect mode with wall thickening for an open scan
Meshsmith.Cli.exe convert open_scan.obj --mode auto --thicken 3.0 --align -o solid.step

# Require a watertight solid (refuse open shells) and override units
Meshsmith.Cli.exe convert part.ply --strict-solid --units mm -o part.step

# Inspect an exported STEP or IGES file
Meshsmith.Cli.exe probe part.step
```

Key flags: `--mode prismatic|freeform|auto`, `--detail coarse|medium|fine`, `--thicken <mm>`, `--align`, `--units auto|mm|m`, `--tolerance <mm>`, `--no-iges`, `--strict-solid`, `--segmenter flood|ransac`, `--decimate`, `--quiet`.

---

## Offline & Verified by Design

- **Zero network code:** An automated test inspects the compiled assemblies' metadata and fails the build if any shipped binary ever references `System.Net`.
- **No silent bad exports:** Every STEP file is read back from disk via OCCT and checked against the in-memory B-Rep (face count, solid count, volume/area, and validity) before Meshsmith reports success.
- **Deterministic output:** Same input and settings produce repeatable results without cloud services or GPU dependencies.

---

## Build from Source

```bash
# Build solution (Debug or Release)
dotnet build Meshsmith.slnx -c Release

# Run full test suite (450 tests: 263 Core + 187 App)
dotnet test Meshsmith.slnx -c Release

# Publish self-contained folder (includes Worker, OCCT 7.9.0 natives, and quadremesh)
dotnet publish src/Meshsmith.App/Meshsmith.App.csproj -c Release -o dist/Meshsmith
```

### Project Layout

```text
src/Meshsmith.Core      mesh readers, repair, analytic fitting, Freeform NURBS engine, B-Rep & verification
src/Meshsmith.App       WPF dark CAD desktop shell, HelixToolkit 3D viewport, view models, IPC client
src/Meshsmith.Worker    isolated child process that runs OCCT and quad remeshing safely out-of-process
src/Meshsmith.Cli       headless CLI converter and STEP/IGES probe
native/quadremesh       offline headless Instant Meshes quad remesher (C++ source + win-x64 static binary)
tests/                  Meshsmith.Core.Tests (263) + Meshsmith.App.Tests (187)
fixtures/               unit & regression test meshes
tools/                  corpus benchmark runner and evaluation scripts
```

---

## Known Limits

- **Very dense meshes (`> 200k` triangles in Prismatic mode):** Automatically quadric-decimated to `60k` triangles before analytic classification to stay within bounded memory/time.
- **Broken / non-manifold meshes:** Severe input defects (self-intersections, non-manifold edges) are surfaced honestly as input defects rather than silently exporting invalid solids.
- **Single conversion at a time:** One active job per app window; exports STEP AP214 and IGES 5.3.

---

## Third-Party Components

- [**Open CASCADE Technology (OCCT) 7.9.0**](https://dev.opencascade.org/) via [**Occt.NET**](https://www.nuget.org/packages/Occt.NET) — LGPL 2.1 with OCCT exception (shipped as separate unmodified native DLLs).
- [**Instant Meshes**](https://github.com/wjakob/instant-meshes) — BSD 3-Clause (static headless CLI in `quadremesh/meshsmith-quadremesh.exe`).
- [**HelixToolkit.Wpf 3.1.2**](https://github.com/helix-toolkit/helix-toolkit) — MIT.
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
