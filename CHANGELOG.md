# Changelog

All notable changes to Meshsmith are documented in this file. Every benchmark and claim below is measured against the shipped Release binaries.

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
- Published package `Meshsmith-0.1.6-win-x64.zip` (`169,096,990` bytes, `SHA-256: 430DF0D5DF000180268E899AB5AE1FA0F59A415FBE7D5C04A1500E6E663B10A8`) verified from a clean zip extraction (`--selftest` + WPF/Worker `--shot`, `0` binding errors).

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
