# Meshsmith — quality research report: every method tried, and what it actually delivered

**Date:** 2026-11-21 · **Tree:** HEAD `acf942e`, suite **Core 162 / App 159**, clean
**Purpose:** consolidate every quality-improvement method that was researched or attempted in this
project, with its *measured* result, so a larger-model push starts from evidence instead of from
memory.

**Every number in this report was produced by running the code on this machine.** Where a method was
researched but never implemented, it says so explicitly. Where a hypothesis was refuted, the
refutation is kept — those are the most expensive results to obtain and the easiest to lose.

---

## 1. The end goal

Turn a mesh (STL / GLB / glTF / FBX) into a **STEP or IGES file whose geometry is editable CAD
surfaces** — planes, cylinders, cones, tori, spheres that a machinist or designer can dimension,
trim, and re-model — and do it **in under 5 minutes**, covering **90 % of the model**.

Two clauses in that goal need separating, because they are measured very differently:

| clause | precise meaning | current status |
|---|---|---|
| **"90 % of the model"** | 90 % of surface area represented in the file | **met** — delivered geometry equals 100 % of surface area (as facets when fits fail) |
| **"90 % editable"** | 90 % of surface area as analytic CAD surfaces | **not met** on hard parts; met on simple ones |

That distinction is the single most important fact in this report. A faceted BRep represents 100 % of
the surface and opens in every CAD package, but nobody can dimension it. The product's real quality
metric is therefore **`delivered_coverage`** = the share of triangles that reached the file as analytic
surfaces rather than facets. It was added to the tool during this work precisely because the old
`coverage` field measured recognition and could read 76.5 % while shipping 0 % analytic geometry.

**Where quality actually stands, measured today on the real binary:**

| part | triangles | coverage (old, misleading) | **delivered (honest)** | tris/face | usable share |
|---|---|---|---|---|---|
| washer_r30_r10_h10 | 2,048 | 100.0 % | **100.0 %** | 512.00 | 100.0 % |
| cylinder_r20_h30 | 1,024 | 100.0 % | **100.0 %** | 341.33 | 100.0 % |
| cone_r30_r10_h20 | 1,024 | 100.0 % | **100.0 %** | 341.33 | 100.0 % |
| Body217-6 (shop) | 1,512 | 76.5 % | **74.1 %** | 3.71 | 91.8 % |
| Ø200 wheel (shop) | 1,340 | 64.2 % | **57.3 %** | 2.26 | 68.6 % |
| clamp_body0 (shop) | 5,076 | 57.9 % | **0.0 %** | 1.34 | 0.0 % |
| Body328-1 (shop) | 7,914 | 24.5 % | **0.0 %** | 1.00 | 0.0 % |
| Body18-5 (shop) | 10,012 | 28.8 % | **0.0 %** | 1.00 | 0.0 % |

Read that table as the current baseline: **clean primitives convert perfectly; three real shop parts
deliver nothing analytic at all.**

---

## 2. Methods tried, and their actual results

Ordered by category. Each entry states what it was, what was expected, and what the measurement said.

### 2.1 Primitive fitting (the shipped approach)

| method | expected | **actual result** |
|---|---|---|
| Plane fitting to grown regions | most mechanical faces are flat | **works**: 100 % delivered on flat/round fixtures |
| Cylinder, cone, sphere, torus fits | cover turned parts | **works on clean primitives**; sphere/torus added in R3 |
| Radius guard on cylinder fits | stop planes being fitted as huge cylinders | **required** — without it a plane fits as a cylinder of r≈1e9 and reported a false 26.8 % coverage |
| `MinPieceTriangles = 16` floor | stop crumbs being counted as faces | **works**, but only applied in `Refine`; `SplitByConnectivity` has no floor, which caused a later bug (see 2.4) |
| Second-chance segmentation (12°/6°/3° ladder) | recover faces the first pass missed | **works on clamp**; no effect on four torus fixtures |

**Result on the car-class GLB (226,037 triangles):** plane coverage by the pipeline's own rule is
**12.7 % at 0.1 mm → 17.5 % at 0.5 mm → 38.8 % at 25 mm**. No tolerance reaches 90 %.
Source: `docs/stl-to-step-cars-findings.md`.

### 2.2 NURBS surface fitting

| method | expected | **actual result** |
|---|---|---|
| Global B-spline fit (`GeomAPI_PointsToBSplineSurface`) on a part | one smooth surface per part | **p95 deviation 34.7 mm = 70× tolerance** — fails |
| Patch-based NURBS (K×K patches, own plane parameterisation per patch) | fixing the global fit's folding would reach tolerance | **median p95 15.6 mm = 31× tolerance** — still fails |

**Why it fails, and this is a real finding:** the achievable tolerance is bounded by **mesh spacing**,
not by the fitter. A chord of width *w* deviates by *w²/8R*; with median edges ~26 mm, reconstructing a
4 m radius surface to 0.5 mm needs edges under ~4 mm. The samples are not present in the mesh. Fitting
to triangle **centroids** rather than vertices adds a second error: on a 500 mm wheel at 32 segments the
sagitta is 2.4 mm ≈ 5× tolerance, which rejects genuine cylinders — a mistake made and corrected here.

### 2.3 Mesh pre-processing (Blender-based remesh)

Proposed: merge vertices → angle-aware decimate → retriangulate → recognise. Two of the four steps
already existed (`MeshWelder.Weld` at 1e-6·diag; `Decimator.Decimate` QEM above 200k triangles).

| test | expected | **actual result** |
|---|---|---|
| Mesh census on the 3 still-broken parts | they have holes/non-manifold edges a remesh could fix | **all 3 are watertight and manifold**: 0 boundary edges, 0 non-manifold edges. Nothing to repair |
| QEM decimate to 2,000 triangles | fewer triangles → cleaner recognition | Body328-1 `faceted=7914→2000`, **delivered stays 0.0 %**; clamp `5076→2004`, **delivered stays 0.0 %** |
| Blender `DECIMATE`/`DISSOLVE` (the angle-aware merge itself), then retriangulate | merge coplanar triangles into large planar patches → more to recognise | **the metric gets worse monotonically**: area in ≥16-face planar patches drops clamp **34.8 % → 15.0 %** at 30°, Body328-1 **20.3 % → 14.9 %** |

**Verdict: rejected.** It targets a defect the failing parts do not have, is insensitive to triangle
count, and actively destroys the patches recognition depends on. Blender retains one legitimate use —
an optional repair pre-flight (`holes_fill`, `remove_doubles`) for genuinely broken third-party input.

### 2.4 The seam: keeping a successful fit instead of discarding it

This was the single largest quality win measured in the whole project.

**The defect:** when the sewn analytic body did not close, the *entire* analytic result for that part
was replaced by one flat triangle per mesh triangle. Measured on a 30-part stratified sample: **16 of
26 converted parts** did this; a 12,767-triangle part reported 94.2 % coverage and shipped 12,765 facets.

| method | expected | **actual result** |
|---|---|---|
| Degenerate-region guard (`MinTrianglesForFittedFace = 2`) | 1-triangle regions emit a self-touching boundary wire (4 edges over 3 points) that no tolerance can pair | **Body217-6 free edges 4 → 0, valid False → True** |
| Per-region salvage on a failed sew | keep the analytic regions that never took part in a bad seam | **Ø200 wheel free edges 24 → 0**, `delivered` 0.0 % → **57.3 %** |
| Both together | recover the parts whose fit succeeded | **Body217-6** `delivered` 0.0 % → **74.1 %**; wheel → **57.3 %** |

**Measured cost, disclosed not buried:** the wheel's `deviation` rises **0.060 → 0.151 mm = 2.30×
tolerance** (clean fixtures sit at 0.12–0.13×), because the salvage keeps a body containing a real
crack. The old file had zero analytic geometry and could not reveal that error at all.

**Recognition is not where the time goes.** Per-stage timings from the same sample:
`recognising` **1.8 % median share, 0.9 s across all 26 converted parts**; `sewing` **28 % median,
61.8 % p90, 115.9 s total**. A perfect, zero-cost recogniser would save **0.5 %** of wall clock.

### 2.5 Tolerance policy

| method | expected | **actual result** |
|---|---|---|
| Relax the fit tolerance on a fine-featured part | blamed regions there are *gentle* (13.1°), so a looser fit should help | **0.0 % delivered at 1×, 2×, 4× and 8×**; runtime **54.8 s → 539.2 s (9.8×)**. Actively harmful |
| Loosen a *sewing* tolerance | close residual gaps | previously measured **identical output at 1×–16×** on Body217-6; the seam is topological, not a sub-tolerance gap |

**A separate, smaller finding:** the tolerance expression `clamp(2e-4·diag, 1e-3, 0.5)` caps at 0.5 mm,
so above a 2,500 mm diagonal the pipeline runs stricter than its own relative rule. Measured blast
radius: **12 of 1,707 shop parts**, 1.28–1.44× stricter than intended. Small, real, still unfixed.

### 2.6 Honest reporting as a quality method

Not a geometry change — but it changed what the product says, which is the difference between a tool
that lies and one that does not.

| field added | what it answers | measured effect |
|---|---|---|
| `delivered_coverage` | what actually shipped as analytic geometry | clamp reads `coverage=57.9 %` but `delivered=0.0 %` |
| `tris_per_face` | are faces real or crumbs? | clean cylinder 341.33; clamp 1.34 (= one face per triangle) |
| `usable_face_share` | share of area in faces ≥16 triangles | washer 100 %; clamp 0 % |
| live CLI progress | a long job is not a frozen tool | first line at **0.20 s** of a 33.9 s run, previously silent until exit |

A test now pins the honesty property (`6cf9294`) so a high-recognition/low-delivered result can never
silently return.

### 2.7 Export formats (quality that survives the CAD import)

The best converter output is worthless if the target CAD rejects it.

| format | expected | **actual result (SolidWorks 2025 / rev 33.5)** |
|---|---|---|
| AP242 tessellated, 81 named parts, 225,933 tris, 16.7 MB | modern CAD reads tessellation | **OPEN_FAILED in 2.6 s** |
| AP242 tessellated + one analytic seed face | seed the importer so it accepts the mesh | opens, but re-saving yields **24 KB, 1 face, 0 triangles** — an empty graphics body |
| Faceted BRep, 200 planar faces | universally readable | **opens in 18 s**, 200 `ADVANCED_FACE` on re-export |
| Faceted BRep, 2,000 faces | scales | **opens in 4.5 s** |
| Faceted BRep, 20,000 faces, 95 MB | scales further | **opens in 195 s** |
| Faceted BRep, 22,420 faces, 113 MB | acceptable for a car | **still loading after 4 minutes** |
| IGES with tessellation | IGES alternative | **hard OCCT kernel crash** in `IGESControl_Writer.AddShape` |

**The binding constraint is face count, not converter runtime.** A full-resolution faceted car built in
**87 s** produced **78,529 faces / 297 MB**; the same at 10 % decimation was **11.3 s / 22,420 faces /
113 MB**. SolidWorks reader cost is super-linear and no schema choice rescues it (AP242 192.6 s vs
AP214 195.1 s for the same 20k-face body).

### 2.8 Research: not implemented, and labelled as such

| method | claim | status |
|---|---|---|
| Parametric-sequence prediction (CAD-Recode / BrepGen / meshgpt class) | predicts sketch → extrude/revolve instead of fitting surfaces, so a car door becomes a few dozen parameters | **NOT TRIED.** Needs a pretrained model + GPU; non-deterministic, against this repo's same-input-same-output contract. Recommended as a contained spike on one part (`Hood`, 264 tris), never run |
| Fit-then-trim (boolean intersection of fitted surfaces) | removes the seam instead of closing it, so it is insensitive to all six refuted mechanisms | **NOT TRIED.** The strongest untried option; a real project with a runtime gate |
| Analytic extraction via OCCT `ShapeCustom` | convert B-spline faces to analytic | **partly unavailable**: the BRep-level `ShapeCustom` conversion class is not wrapped in this binding; the per-item `ShapeCustom_Surface` exists but needs a rebuild path |

---

## 3. What the measurements agree on

Four conclusions hold across every test and are the ones a bigger model should be built on.

**1. Clean, mechanical geometry already works.** Every fixture with a genuine primitive converts at
100 % delivered coverage, and two real shop parts now deliver 74.1 % and 57.3 %. The engine is not
broken; its *scope* is mechanical parts.

**2. The failures are in assembly, not in recognition or fitting.** For Body328-1, six mechanisms have
been individually ruled out and each refutation is measured:

| # | mechanism ruled out | by |
|---|---|---|
| 1 | mesh resolution | decimate to 2,000 tris — delivered still 0.0 % |
| 2 | mesh defects | 0 boundary edges, 0 non-manifold edges |
| 3 | corner sharpness | blamed regions are the *gentle* ones (13.1° vs 44.8° healthy) |
| 4 | fit tolerance | 0.0 % across 1×–8×, cost 9.8× |
| 5 | boundary trace / folded loops | 0 folded loops, worst trace 1.9× tol |
| 6 | a few bad faces poisoning the sew | 231 → 213 free edges (7.8 %), control clamp 0.4 % |

The pattern in all six: **every hypothesis that blames a small number of bad entities returns a small
number.** What remains is a property of the assembly — 104 analytic faces sewn to ~5,974 facets at a
1/5,000 tolerance.

**3. Organic meshes cannot be recovered locally.** Three unrelated methods (planes 18.8 %, cylinders
none — the wheel fit gives R=1074 mm at 567× tolerance — NURBS p95 34.7 mm / 31× tol) fail together on
the car. When methods that agree on nothing else agree on failure, the cause is the input, not the
method: the surface samples are not there.

**4. Runtime is dominated by sewing, and it degrades sharply with size.** 26 of 26 converted parts ran
under 5 minutes (p50 1.09 s, p90 13.02 s, max 68.13 s), so the 5-minute target is met for parts that
convert. The largest real shop part — **1,188,972 triangles** — produced **0 bytes of output in 4
minutes** and **no result in 23.6 minutes**; it is filtered by `DecimateAbove = 200,000` and still does
not complete. Sew cost scales ~linearly with face count at 1.04 ln-ln slope, and a *failed* sew costs
1.24 s per 1k triangles against 0.53 s for a successful one, because four widening rungs all run.

---

## 4. The quality lever that is already known and unbuilt

Ranked by measured support per unit of effort.

| rank | lever | evidence | effort |
|---|---|---|---|
| **1** | Corner-aware tolerance, scoped to large sharp-cornered parts | clamp's blamed regions are **70.8 % sharp-bounded vs 24.9 %** healthy (+46 points, median 73.9° vs 40.3°) | small — a per-region tolerance policy |
| **2** | Fit-then-trim booleans | would remove the seam; the only untried architecture insensitive to all six refuted mechanisms | **large** — a phase, needs a runtime gate |
| **3** | Reject regions whose own fit exceeds tolerance | measured to change free edges by only 7.8 % (clamp 0.4 %) | *not worth it* — measured |
| **4** | Tolerance-cap fix (`clamp(…, 1e-3, max(0.5, 0.02·diag))`) | 12 of 1,707 parts run 1.28–1.44× stricter than intended | tiny |
| **5** | Parametric prediction (CAD-Recode class) | the only family that addresses organic/art meshes | research spike, GPU, non-deterministic |

Note the honest ordering: **the two cheapest levers are both small, and the big lever is expensive.**
There is no cheap path to a large quality jump on the hard parts — that is what six refutations
established.

---

## 5. What a "bigger model" should expect

If the next target is a larger asset — a car-class model of a few hundred thousand triangles — the
measured ground truth is:

| question | measured answer |
|---|---|
| Will it convert at all? | **Yes** — the full 226k-triangle car builds a faceted BRep in **87 s** |
| Will it be editable CAD? | **No** — plane ceiling 38.8 % even at a 25 mm tolerance; cylinders absent; NURBS 31–70× tolerance |
| Will it open in SolidWorks? | **Only at low face counts** — 2,000 faces 4.5 s; 20,000 faces 195 s; 78,529 faces impractical |
| Under 5 minutes? | **Yes for the build** (87 s), **no for the downstream CAD open** |
| What does 90 % mean here? | **100 % representation as facets** is achievable; **90 % editable** is not |

The one untested path that could change that answer for organic models is parametric-sequence
prediction. It should be run as a bounded spike on a single part, judged on the same
`delivered_coverage` metric, before any programme is built around it.

---

## 6. Sources

Every figure above is reproducible from a committed probe or document:

- `docs/stl-to-step-cars-findings.md` — car tolerance sweep, plane/cylinder/NURBS measurements, SolidWorks open times
- `docs/editable-surfaces-exploration.md` — five methods, mesh-spacing bound, face-size analysis
- `docs/recognition-vs-seam-findings.md` — per-stage timings, the discard defect, the 1.19M-triangle part
- `docs/brainstorm-remesh-before-recognition.md` — Blender remesh tests, census, dissolve results
- `docs/test-c-corner-attribution-result.md` — corner domination, split by part
- `docs/test-d-tolerance-sweep-result.md` — 1×–8× sweep, the 9.8× cost finding
- `docs/test-ef-boundary-and-rejection-result.md` — boundary trace, region rejection, six refutations
- `docs/export-verdicts.html` — CAD acceptance table
- `docs/probes/` — 31 runnable probes including `remesh_census.py`, `blender_remesh.py`, `corner_attribution_probe.cs`, `boundary_trace_probe.cs`, `region_rejection_probe.cs`, `tolerance_sweep_probe.cs`

**Not verified by me** and excluded from the claims above: SolidWorks behaviour of the 0.1.5 build
(the export verdicts were measured on the 226k car in this session); Inventor/Fusion import (COM
automation failed with `Server execution failed`); any parametric-prediction result (never run).
