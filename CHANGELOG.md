# Changelog

All notable changes to Meshsmith are documented in this file. Every benchmark and claim below is measured against the shipped Release binaries.

---

## [0.3.0] - 2026-12-31

### Wave 3 — Class-A G² NURBS, Adaptive Refinement, `.3mf`, Local `stdio` MCP Server & Cross-Platform Avalonia Desktop (Faz 12, Faz 13B, Faz 14)
- **Class-A G² Coupled Multi-Patch Fairing, Adaptive Local Refinement & Genus-Aware Quad Budget (Faz 12):**
  - **Coupled Multi-Patch G¹/G² Fairing (`JacobiPcgFairSolver`, `FairNurbsSurfaceFitter`, `FreeformQualityAuditor`):** Added deterministic pure-C# parallel per-patch Jacobi-PCG solves (`ExecuteParallelDeterministic`), cross-seam normal-curvature harmonization (`CoupleCrossSeamG2`) across smooth macro-patch seams with foldback/opposite-wall/deviation rollback guards, and `FreeformQualityAuditor` cross-seam curvature-jump metrics (**`G2CurvatureJumpMedian`**, **`G2CurvatureJumpP90`**) while preserving strictly **`C1Mult2InternalKnots == 0`**.
  - **Deviation-Driven Adaptive Local Patch Refinement (`AdaptivePatchRefiner`):** Enabled by default (`FreeformOptions.AdaptiveRefinement = true`, opt-out via `--no-adaptive-refine`), evaluates per-patch P95 deviation in parallel and refines only outlier patches via degree-3 `mult == 1` knot insertion + Jacobi-PCG interior refitting with matched neighbor seam knot propagation (`FreeEdges == 0`, `C1Mult2InternalKnots == 0`) and 5% P95 improvement / foldback / clearance rollback guards.
  - **Genus- & Feature-Aware Quad Budget (`GenusAwareQuadBudget`) & Tightened Ridge/Hole Projection:** Computes Euler characteristic (`chi = V - E + F`), topological genus, boundary loop count, feature ridge length ratio, and integrated dihedral curvature complexity to scale automatic quad budgets conservatively (`<= 1.65x`, `<= 6500` cap) for high-genus/multi-hole mechanical scans while keeping smooth bumper presets lean.
  - **Interactive Controls (`DatumNormalOverride`, `LockedHoleCenters`, Crease Angle & Adaptive Refinement):** Added `--datum-normal <x,y,z>`, repeatable `--lock-hole <x,y,z>`, `--no-adaptive-refine`, and `--crease <deg>` across Core, CLI, and Worker IPC; added WPF & Avalonia UI controls for **Crease Angle (°)**, **Preserve Mounting Holes**, **Adaptive Refinement**, and interactive 3D face selection (**"Use Selected Face as Datum Z"**).
- **`.3mf` 3D Manufacturing Format Import, `StepProbe` & Local Zero-Network `stdio` MCP Server (Faz 13B):**
  - **`.3mf` Reader (`ThreeMfMeshReader`):** Pure managed `ZipArchive` + DTD-prohibited/size-bounded streaming `XmlReader` supporting OPC Core 1.2.3 + Production Extension `p:path` external component models, cumulative DAG-expansion / decompression-bomb and OPC path-traversal guards, declared `<model unit="...">` scaling (`millimeter`, `centimeter`, `meter`, `inch`, `foot`, `micron`) with explicit `InputUnitMode` overrides, per-model unit-scaled nested 3×4 affine transform composition, negative-determinant mirror winding preservation, instancing, cycle detection, and NaN/Inf index-slot preservation.
  - **`StepProbe` (`src/Meshsmith.Core/Export/StepProbe.cs`):** Thread-safe OCCT STEP/IGES inspector serialized under `NativeLoader.OcctGate` reporting protocol schema, solid/shell/face/edge/free-edge counts, validity verdict, volume, surface area, bounds, and per-surface-type census.
  - **`Meshsmith.Mcp` (`src/Meshsmith.Mcp`):** Strictly offline, zero-network (`0` `System.Net*`, `0` `Occt.NET*`) newline-delimited JSON-RPC 2.0 `stdio` MCP server exposing 5 tools — **`meshsmith_profile_mesh`**, **`meshsmith_convert_mesh`**, **`meshsmith_extract_features`**, **`meshsmith_export_sections`**, and **`meshsmith_probe_step`** — for CadQuery, Build123d, FreeCAD, SolidWorks, and local AI CAD workflows.
- **Cross-Platform Avalonia 11.3.10 Desktop App (`Meshsmith.Desktop`) & Unified Cross-Platform CI/Packaging (Faz 14):**
  - Added **`src/Meshsmith.Desktop`** (`net8.0`, Avalonia 11.3.10) and **`tests/Meshsmith.Desktop.Tests`** (`Avalonia.Headless.XUnit`) to `Meshsmith.slnx` (now 9 projects), bringing Meshsmith's dark CAD desktop experience natively to **Windows (`win-x64`)**, **Linux (`linux-x64`)**, and **macOS Apple Silicon (`osx-arm64`)** alongside the Windows WPF shell (`Meshsmith.App`).
  - Runs all OCCT and remeshing work out-of-process in **`Meshsmith.Worker`** over `NamedPipeServerStream` (zero in-process OCCT, zero `System.Net*`, zero `Occt.NET*`, audited via `DesktopAssemblyAuditTests`) and renders models via a pure-C# z-buffered interactive software **3D CAD Viewport** (`CadViewportControl` / `CadSoftwareRenderer`) supporting **Solid surface categories**, **Before/After Source Mesh**, **CAD Boundary Edges**, **NURBS Iso-Curves**, **Mean Curvature**, **±mm Deviation Heatmap (5-stop legend)**, and **12-Band Zebra Reflection Stripes**.
  - Updated `.github/workflows/build-windows.yml`, `build-linux.yml`, `build-macos.yml`, `scripts/linux/package.sh`, and `scripts/macos/package.sh` (strict LF) to build, run `Meshsmith.Desktop.Tests`, audit `Meshsmith.Mcp.dll` and `Meshsmith.Desktop.dll`, run live `Meshsmith.Mcp` `stdio` smoke tests, and package `Meshsmith.Desktop` and `Meshsmith.Mcp` alongside `Meshsmith.Cli` and `Meshsmith.Worker`.

### Wave 2 — Auto v2, Scan-Aware Prismatic v2, Fillet Bridging, Cluster Salvage & True Hybrid Mode (Faz 10)
- **Auto v2 Geometric DNA Profiler (`MeshDnaProfiler` / `MeshModeClassifier`):**
  - Replaced slow global curvature scans with an `O(N)` / spatially-stratified Complete-Star profiler that classifies `1M+` triangle scans in **`< 0.5 s`** and performs 3-way routing across **`Prismatic`**, **`Hybrid`**, and **`Freeform`** while capturing noise amplitude (`EstimatedNoiseMm`) and analytic share (`EstimatedAnalyticShare`).
- **Scan-Aware Prismatic v2 (`ScanAwarePrismaticPreprocessor` & `FastRansacSegmenter`):**
  - Added automatic scan-aware preprocessing (`--scan-aware` to force on, `--no-scan-aware` to force off, default `Auto` with zero-overhead clean-CAD bypass): crease-locked bilateral normal smoothing, gentle boundary-locked vertex integration, feature-preserving decimation, and adaptive noise-scaled tolerance.
  - Added Schnabel-style localized `CentroidGrid`-accelerated normal-guided **`FastRansacSegmenter`** for deterministic analytic recovery on noisy or fragmented mechanical scans.
- **Fillet/Blend Strip Bridging, Axial Constraints & Per-Cluster Seam Salvage:**
  - **`FilletBridgeRecognizer`:** Upgrades narrow faceted transition strips between adjacent analytic surfaces into exact **`Cylinder`** / **`Torus`** fillets or smooth C² **`NURBS`** blend strips (`BlendStripsBridged`).
  - **`AxialConstraintRecognizer`:** Detects shared revolution axes on turned/barbed/flanged parts and dominant extrusion axes on prismatic profiles, enforcing strictly monotone alignments (`<= fitTolerance`).
  - **`ClusterSalvage`:** Groups free edges on failed/open sewn B-Reps into connected seam clusters and minimizes per-cluster region blame before falling back to whole-region faceting.
- **True `Hybrid` Surfacing Mode (`HybridSurfacingEngine`), 4-Mode UI & IPC:**
  - Added **`ConversionMode.Hybrid`** (explicit wire ordinal `3`, preserving `Prismatic=0, Freeform=1, Auto=2`) locking exact analytic primitives alongside boundary-constrained C² NURBS patches in a unified B-Rep body.
  - Expanded CLI (`--mode prismatic|freeform|hybrid|auto`, `--scan-aware`, `--no-scan-aware`, plus `mode=hybrid` and `scan_aware=true` summaries), Worker IPC (`--mode hybrid`, `--scan-aware true|false|auto`, `"Hybrid"` `ResolvedMode`), and WPF Desktop UI: 4-mode selector (**`Prismatic` / `Freeform` / `Hybrid` / `Auto`**), Scan-Aware setting (`Auto (recommended)` / `Always On` / `Off` in Settings + quick toggle in Source panel), and mixed Analytic + NURBS `FaceMix` / `InspectorPanel` presentation with `HYBRID` and `SCAN-AWARE` badges.

### Wave 1 — Stabilization, Units, Smart Hole Preservation & CAD Industry Standards (Faz 0, Faz 9 & Faz 13 Core)
- **Build Guards & User-Reported Regression Locks:**
  - Added `NoOcctNetNagWrapperTests` scanning compiled CLR metadata (`Meshsmith.Core.dll`, `Meshsmith.Cli.dll`, `Meshsmith.Worker.dll`, `Meshsmith.App.dll`) and all `.csproj` / MSBuild files to guarantee zero `Occt.NET` nag-wrapper references.
  - Added deterministic synthetic mesh fixtures and end-to-end regression tests locking GitHub Issue #1 (`obj_7_Body9` barbed garden hose fitting) and Reddit `u/Big-Ratio8492` (`razor5-Body` slotted block) across `Prismatic`, `Freeform`, and `Auto` modes.
- **Freeform In-Memory Preview Optimization:** Eliminated the redundant STEP disk re-read (`TryReadStepShape`) in `ConversionPipeline.RunFreeform` by tessellating `PreviewMeshWriter` directly from the live in-memory verified B-Rep shape while preserving `GC.KeepAlive` safety, full `DeviationStats`, and all S13/MR2 Class-A gates.
- **Full 5-Unit System (`mm` / `cm` / `m` / `in` / `auto`) & `MeshUnitAdvisor`:**
  - Expanded `InputUnitMode` across all 6 mesh readers (`.stl`, `.obj`, `.ply`, `.glb`, `.gltf`, `.fbx`), CLI (`--units auto|mm|cm|m|in`), Worker IPC, and WPF UI (`Auto`, `mm` ×1, `cm` ×10, `m` ×1000, `in` ×25.4) with full backwards compatibility for legacy `MeshReadOptions`.
  - Added `MeshUnitAdvisor` to detect probable unit mismatches on `Auto`-unit imports (e.g., inch- or metre-scaled unitless scans), surfacing a non-blocking pre-run warning banner with 1-click unit switch in WPF and explicit warnings in CLI stdout and `report.json`.
- **Smart Mounting-Hole Preservation (`HoleClassifier`) & Scale-Relative Freeform Safety:**
  - Added `HoleClassifier` wired into `ScanCleaner.FillSmallHoles` using circularity, planarity RMS ratio, boundary smoothness/corner regularity, and edge count so circular/machined mounting holes are preserved by default (`--fill-all-holes` opt-out) while jagged scanner pinholes are filled.
  - Clamped `MaxHolePerimeterMm` against `0.08 × diag` and made Freeform tolerances/clearances scale-relative across `ScanCleaner`, `ThinWallDetector`, `CageSolidifier`, `FairNurbsSurfaceFitter`, and `BoundaryContourCleaner` so small or inch-scaled meshes stay safe.
- **Prismatic Dense-Scan Facet Sewing Fuse:** Detects low-recognition dense scans (`analyticAreaShare < 0.15` and `facetedTriangles > 15,000`) right after Prismatic classification, emits an actionable warning recommending `Freeform` mode, and routes through a bounded fast-path shell build instead of multi-minute iterative sewing hangs.
- **STEP AP242 Default (`AP242DIS`) + AP214 Fallback:** Switched default STEP export to **`STEP AP242`** (`StepSchema.Ap242`) with `--step-schema ap214` legacy fallback across Core, CLI, Worker, and WPF Settings, with thread-safe OCCT static schema configuration and AP242-verified `StepTextMender` + `ArtifactVerifier` round-trip checks.
- **3-2-1 Engineering Datum Alignment (`DatumAligner`):** Added `AlignmentMode` (`None`, `Pca`, `Datum321`) and `--align-mode none|pca|datum` (keeping `--align` backwards-compatible for PCA) to align mechanical parts to primary planar face (`+Z` / `Z = 0`), secondary cylinder/orthogonal axis (`X`/`Y`), and primary bore/datum origin `(0, 0, 0)` with honest PCA fallback and rigid orthonormal matrix propagation to preview and metrology.
- **2D Cross-Section Sketch Export (`CrossSectionExporter`):** Slices converted B-Rep shapes along XY/XZ/YZ datum planes via OCCT `BRepAlgoAPI_Section` and writes CAD-importable ASCII **DXF R12** (`LINE`, `CIRCLE`, `ARC`, `POLYLINE`) and self-contained **SVG** files (`--export-sections <dir>` in CLI and *Export 2D Sections* in WPF).
- **Standalone Offline HTML Metrology Report (`MetrologyReportWriter`):** Generates single-file, zero-external-dependency HTML5 inspection reports (`--html-report <path>` in CLI and *Export Report* in WPF) with dark/print-friendly styling, file/unit/schema metadata, B-Rep `ArtifactCheck` verdict, inline SVG surface-mix bar, ±mm deviation KPIs, and inline SVG signed-deviation histogram.
- **Diagnostics Visibility & Windows CI:** Surfaced `Export Diagnostics` (`Ctrl+Shift+D`) and auto-captured `%TEMP%\meshsmith-diag-*.zip` paths directly in UI status/cancel/error feedback; added `.github/workflows/build-windows.yml` (strict LF) verifying Release build, `Core.Tests` + `App.Tests`, live CLI/Worker smoke checks, and published `win-x64` output (`Meshsmith.App.exe`, `Meshsmith.Worker.exe`, `Meshsmith.Core.dll`, `NetOcc.dll`, zero `Occt.NET*`, zero `System.Net`).

### Viewport Deviation Heatmap (±mm), Zebra Stripes & Metrology Pipeline (Faz 8)
- **Signed Deviation Metrology (`TriangleGrid`, `DeviationChecker`):** Added `TriangleGrid.SignedDistanceToSurface` (adaptive grid resolution on dense scans) and `DeviationStats` (`MinSigned`, `MaxSigned`, `MaxAbs`, `MeanAbs`, `Rms`, `P50`, `P95`, `P99`, `WithinToleranceShare`, `SampleCount`) across both Prismatic and Freeform pipelines.
- **`PreviewMeshCodec` v3 & Single-Pass Wiring:** Extended binary preview format to v3 with per-vertex signed deviations and `PreviewDeviationSummary` (100% backwards-compatible with v1/v2), added `deviation_*` fields to `report.json`, and printed `metrology:` summaries in CLI and worker logs.
- **WPF Viewport Heatmap & Zebra Inspection:** Added 5-stop Geomagic-style ±mm **Deviation Heatmap** with dynamic legend, 12-band high-contrast **Zebra Reflection Stripes**, mutually exclusive inspection toggles, and `InvariantCulture` Inspector metrology metrics.

### Cross-Platform `.NET 8`, Linux / macOS CI & Linux OSR Fix (Faz 6)
- Retargeted headless projects (`Meshsmith.Core`, `Meshsmith.Cli`, `Meshsmith.Worker`, `Meshsmith.Core.Tests`) to pure `net8.0` with RID-aware `NetOcc` native trimming and cross-RID quadremesh selection (`Directory.Build.props`, `Directory.Build.targets`).
- Added native build & packaging pipelines for **Linux (`linux-x64`)** and **macOS Apple Silicon (`osx-arm64`)** (`scripts/linux/*`, `scripts/macos/*`, `.github/workflows/build-linux.yml`, `.github/workflows/build-macos.yml`), LF line-ending enforcement (`.gitattributes`), and packaging/CLR/zero-network tests (`LinuxPackagingTests`, `MacOsPackagingTests`).
- Fixed Linux `.NET 8` JIT OSR corruption on `ValueTuple<Vector3, Vector3>` in `SpatialQuadGrid`.

### Class-A C² NURBS, `NetOcc 8.0.1.1` Migration & Next-Gen Engines (Faz 5)
- Migrated from `Occt.NET` (`OCCT 7.9.0`) to **`NetOcc 8.0.1.1` (`OCCT 8.0.1`)** with cooperative `OcctProgressBridge` cancellation and `MeshShapeCopy` isolation.
- Upgraded Freeform surfacing to **Class-A C² fair NURBS** (`MotorcyclePatchPacker`, 3rd-difference Coons `JacobiPcgFairSolver`, `FairNurbsSurfaceFitter`, `PlanarPatchPromoter`, `QuadSingularitySimplifier`, bilateral symmetry `--symmetry`, hysteresis ridge preservation, `BOPAlgo` quality gates, and analytic-normal / iso-curve / mean-curvature viewport inspection).
- Added next-generation prismatic fitting (`HeightSurfaceFitter`, `NonlinearFitters`, `GlobalConstraintAligner`), `StepTextMender`, and `WorkerWatchdog` stall detection (`ZeroCpuStall` / `WorkerSilent`) with cancel diagnostics capture.

### Tests & Verification (`0.3.0`)
- **`Meshsmith.Core.Tests`:** **542 / 542** passing (`0` failed, `0` skipped — incl. S13 & MR2 Class-A + `BOPAlgo` + Boolean Cut gates, `FlagPoleHybridScanTests`, `Issue1RegressionTests`, `NoOcctNetNagWrapperTests`, `ThreeMfMeshReaderTests`, `MeshsmithMcpServerTests`, `LinuxPackagingTests`, `MacOsPackagingTests`).
- **`Meshsmith.App.Tests`:** **251 / 251** passing (`0` failed, `0` skipped — incl. `NoNetworkTests`, `ViewportMetrologyTests`, `Wave1/2/3` UI wiring).
- **`Meshsmith.Desktop.Tests`:** **31 / 31** passing (`0` failed, `0` skipped — incl. `DesktopAssemblyAuditTests`, `CadSoftwareRendererTests`, `DesktopWorkerIntegrationTests`).
- **Grand Total:** **824 / 824** passing (`0` errors, `0` Release warnings, `0` `System.Net*`, `0` `Occt.NET*`), hardened by 48 adversarial SVL defect remediations across Waves 1–3.

---

## [0.2.0] - 2026-12-12

### Freeform NURBS Auto-Surfacing (3D Scans & Organic Geometry)
- **Full offline Freeform NURBS pipeline:** Meshsmith now converts organic shapes and 3D scans (such as automotive bumpers and thin-walled shells) into editable bicubic NURBS STEP/IGES bodies — completely offline and deterministically:
  - **Scan cleaning & diagnostics (`ScanCleaner`, `SpatialSurfaceIndex`, `ThinWallDetector`):** bilateral denoising, isolated/small component cleanup, pinhole filling, thin-wall detection, and optional canonical PCA alignment (`--align`).
  - **Offline deterministic quad remesher (`native/quadremesh/meshsmith-quadremesh.exe`):** static MSVC x64 headless Instant Meshes build (BSD 3-Clause, zero external DLL dependencies) paired with `QuadTopologySanitizer` and per-component quad orientation.
  - **Catmull-Clark shrinkwrap & bicubic NURBS fitting (`CageShrinkwrapFitter`, `CatmullClarkBezierEvaluator`, `PatchPacker`, `SubdToNurbsBuilder`, `FreeformBrepAssembler`):** packs quad strips into fold-free C¹ bicubic B-spline patches and assembles valid OCCT B-Rep shells/solids.
  - **Collision-free thin-wall solidification (`CageSolidifier`):** detects thin-walled closed scans and solidifies the remeshed outer skin onto the real inner wall (or thickens open scans with `--thicken <mm>`) for SolidWorks-clean boolean operations.
  - **Multi-body freeform & `Auto` mode:** handles multi-component freeform meshes independently and adds `Auto` surfacing mode (`MeshModeClassifier`) with analytic pre-checks to automatically pick between Prismatic and Freeform NURBS.
  - **Measured on `S13_Custom_Bumper.stl` (`40,376` triangles, `1703 × 400 × 602 mm`):** **`882` bicubic NURBS faces, `1` valid closed solid, `100.0%` delivered (`0` faceted), median deviation `0.123 mm` (p95 `1.499 mm`), `3.00 mm` thin-wall solidified, `artifact=verified` in `11.32 s`** (UI) / `12.86 s` (CLI).

### New Input Formats
- **Added `.obj` (`ObjMeshReader`) and `.ply` (`PlyMeshReader` — ASCII & binary little/big endian)** alongside `.stl`, `.glb`, `.gltf`, and `.fbx` through the unified `IMeshReader` registry.

### Desktop UI & Viewport Overhaul
- **Surfacing Mode controls:** `Prismatic` / `Freeform` / `Auto` mode selector in the Source panel with Freeform detail presets (`Coarse` / `Medium` / `Fine`), `Thicken open · mm`, `Auto-align scan axes (PCA)`, and pre-run analytic tolerance override.
- **Before / After & CAD Boundary Edges:** new floating viewport toolbar toggles to compare the original source mesh against the converted B-Rep solid and overlay CAD boundary edges.
- **Worker-isolated preview (`part-preview.bin`) & cancellable LOD probe:** large scans load asynchronously with cancellation support and never require in-process OCCT tessellation on the UI thread.
- **Expanded Surface Legend & Inspector:** added Torus, Sphere, and NURBS entries to the Surface Legend, Surface Mix bar, and preview colors; added input unit selector (`Auto` / `mm` / `m`), optional IGES export toggle, child-process CPU activity beats, warning text wrapping, and rich NURBS/wall-thickness Inspector metrics.

### CLI & Pipeline Hardening
- **Strict CLI parsing & new flags:** added `--mode prismatic|freeform|auto`, `--units auto|mm|m`, `--no-iges`, `--detail coarse|medium|fine`, `--target-quads`, `--crease`, `--hard-crease`, `--fill-holes`, `--denoise`, `--thicken`, `--align`, `--no-repair`, `--no-verify`, and `--tolerance`; enforced `InvariantCulture` formatting and automatic temp-directory cleanup.
- **Stability & IPC fixes:** resolved pipeline, IPC, settings persistence, reader, and diagnostic bundle edge cases; published OCCT natives alongside the CLI target.

### Tests & Verification
- `Meshsmith.Core.Tests`: **263/263** passing (up from 223 in `0.1.6`)
- `Meshsmith.App.Tests`: **187/187** passing (up from 160 in `0.1.6`)
- Total: **450/450** passing (`0` failures).
- Published package `Meshsmith-0.2.0-win-x64.zip` (`169,703,135` bytes, `SHA-256: E10FB28273F881999D8926723038C75E503EF3D90DB1A55B143501203B3CEFEE`) verified from a clean zip extraction (`--selftest` + WPF/Worker `--shot`).

---

## [0.1.6] - 2026-11-28

### Analytic Surface Delivery & B-Rep Seam Quality
- **Region-junction boundary splitting (`ce2bb25`):** `BoundaryLoops.ExtractWithCorners` now marks vertices where adjacent analytic regions change, preventing `CurveFitter2d` from merging straight chords and adjacent chamfers into bulging circles. On `Body11-1.STL`, delivered analytic coverage jumped from `0.0%` to **`96.4%`** (`71` faces, valid closed solid); on the 25-part high-coverage corpus, median delivered coverage rose from `33.6%` to **`95.4%`**.
- **Reflex-arc wrap & trim range fix (`1f84cf8`):** `CurveFitter2d.TryCircle` unwraps sampled angles along the boundary instead of picking the reflex complement arc, and `FaceBuilder.BuildWire` uses the 6-argument `MakeEdge(pcurve, surface, v1, v2, first, last)` overload so shared vertices and exact parameter trims are preserved together.
- **Mixed-wire winding & multi-hole orientation (`286939f`):** `FaceBuilder.Orient` now measures actual 2D pcurve winding via `BRepTools_WireExplorer` + `BRep_Tool.CurveOnSurface` and prefers `BRepCheck_Analyzer`-valid hole orientations, restoring `Body110-1.STL` to `80.4%` delivered (`valid=True`, `116` faces).
- **Per-region area guard & equatorial sphere framing (`a6d94e7`, `286939f`):** `SurfaceFactory.Create(prim, patchNormal)` frames open `SpherePrimitive` patches equatorially instead of near the polar singularity. `RegionAreaIsSane` guards individual fitted faces against runaway `> 4x` area inflation without rejecting legitimate `BuildPeriodicBand` strips.
- **Invalid-face salvage on closed shells (`286939f`):** Added `InvalidFaceRegions` salvage when a sewn shell is closed (`free_edges=0`) yet fails `BRepCheck_Analyzer`, faceting only the offending faces instead of discarding all valid analytic regions (`Poşet Taşıma\Model.stl`: `4.5% -> 37.8%` delivered, `valid=True`).

### Open Analytic Shells & Honest Reporting
- **Open-shell export as `SHELL_BASED_SURFACE_MODEL` (`0d69c64`, `f55a203`, `47491fc`, `dfc7046`, `0982227`):** When a salvaged body keeps real analytic faces (`AreaIsSane <= 1.5x` mesh area) but still has open edges, Meshsmith exports an honest STEP surface model (`SHELL_BASED_SURFACE_MODEL`) verified by surface area (`VerifySurfaceModel`) instead of a mislabelled solid. If an open shell fails STEP round-trip verification, it automatically falls back to the exact faceted solid (`clamp.stl`: `rc=5 -> rc=0, valid=True`).
- **CLI & UI transparency (`f335e6e`, `570e39d`, `6c57527`):**
  - Added `--strict-solid` to the CLI to refuse open shells and require a watertight solid.
  - CLI now prints explicit `watertight=`, `free_edges=`, `open_shell=`, and `accepted=` lines and keys its exit code on `Accepted`.
  - Non-manifold inputs are classified explicitly as an `INPUT DEFECT` rather than a sewing failure.
  - The WPF Inspector reports admitted open shells as **`OPEN SHELL`** instead of `NOT VALID`.

### CAD Extrusion & Coarse-Fillet Recognition
- **Unsubdivided CAD wall & fillet recovery (`7b3ec95`, `286939f`):**
  - `PrimitiveClassifier.SecondChance` recovers large un-subdivided planar CAD walls (`1.0°` dihedral) and severs tangent bridges so adjacent fillet strips (`25°`) fit cleanly as cylinders/cones.
  - Added `Fitters.RefineCylinderCrossSection` (2D Kasa cross-section refit) for coarse 3–5 segment fillets on long extrusions, narrow-fillet cylinder preference over loose plane fits, plane refitting on multi-piece connectivity splits, and face-local `uvTol` clamping for planar end caps.
  - Scoped `regionIsFaceted` chord-splitting to `PlanePrimitive` faces so planar caps meet faceted walls cleanly without fragmenting curved analytic trims.
  - Measured on `Parça 205 - 45x45 Al Sigma Profile.STL` (`5,004` tris, `1,000 mm` length): **`52.2s -> 5.8s` (9× faster)**, delivered analytic coverage **`1.7% -> 81.3%`**, `658` faces, `valid=True`, `artifact=verified`.

### Performance & Scale
- **Pre-stitched faceted shells & sewing fast paths (`8b06cfd`):**
  - `FacetedBuilder.BuildShells` shares vertices and manifold edges across faceted triangles, and `SolidBuilder.TryBuildFromClosedShells` bypasses `BRepBuilderAPI_Sewing` when all shells are already closed.
  - Added `UnifyFaceLimit = 10,000`, slow-sew tolerance backoff (`1x > 3.0s`), `O(E)` `TopTools_IndexedMapOfShape` in `FreeEdgeRegions`, single-component skip in per-body salvage, and reuse of the salvage sew result.
  - Lowered the tolerance clamp floor from `1e-3` to `1e-7` so metre-unit and fine-detail models preserve geometry without shifting `diag >= 5.0` parts.
  - Measured across 20 real-world STLs (`90s` timeout): completions (`rc=0`, `accepted=True`) rose from **`6/20` to `11/20`** (`Poşet Mandalı` `151,242` tris: `timeout -> 40.4s`, **`83.8%`** analytic, `valid=True`; `obj_3_Body3`: `23.1s -> 7.4s`, `48.4% -> 70.7%`; `merih.stl`: `87.6s rc=5 -> 33.6s rc=0`, `83.6%` open shell verified).
  - Measured on the 25-part corpus (`hi25.txt`): total runtime dropped **`38.95s -> 27.69s`**, valid solids rose **`21/25 -> 23/25`**, median delivered **`95.4%`**, `0` crashes.

### Stability & Crash Prevention
- **Fixed `ShapeUpgrade_UnifySameDomain` native `0xC0000005` crash (`f93c383`):** Calling `BRepLib.BuildCurves3d(shape)` before `ShapeUpgrade_UnifySameDomain.Build()` materializes missing 3D curves on sewing-split edges, eliminating native access-violation crashes on `Body308-1.STL` and `Body374-1.STL` (both now `rc=0, valid=True`).

### Tests & Verification
- `Meshsmith.Core.Tests`: **223/223** passing (up from 154 in `0.1.5`)
- `Meshsmith.App.Tests`: **160/160** passing (up from 159 in `0.1.5`)
- Published package `Meshsmith-0.1.6-win-x64.zip` (`169,096,990` bytes, `SHA-256: 99D2F2FF51A423A1755F73FA48449FF97FC41E0D461EC4345E98476EB6A526C6`) verified from a clean zip extraction (`--selftest` + WPF/Worker `--shot`, `0` binding errors).

---

## [0.1.5] - 2026-11-18
- Added `.glb`, `.gltf`, and `.fbx` import via unified `IMeshReader` registry with explicit unit reporting and warnings.
- Added stage-duration ETA estimation, mid-read cancellation, rotating app logs (`meshsmith-app.1.log`), one-click `Copy diagnostics`, and a build-time test banning `System.Net` references.
- Added torus & sphere primitive recognition, second-chance residual classification, `ShapeFix_Shell` merge recovery (`clamp.stl` `valid=True`), bounded quadric decimation above 200,000 triangles, and opt-in `--segmenter ransac`.
- `Meshsmith.Core` 154 tests, `Meshsmith.App` 159 tests.

---

## [0.1.4] - 2026-11-12
- Initial public release: offline Windows desktop app (WPF, .NET 8, OCCT 7.9.0 via Occt.NET) with isolated conversion worker process, STL to STEP AP214 / IGES 5.3 export, and disk read-back artifact verification.
- `Meshsmith.Core` 54 tests, `Meshsmith.App` 140 tests.
