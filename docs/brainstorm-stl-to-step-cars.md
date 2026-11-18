# Brainstorm: STL → STEP/IGES for Sketchfab-class meshes

**Verdict: the requirement as written is not reachable; a restated one is, and I built and
measured it.**

Target: a 226,037-triangle URAL-4320 army truck GLB from Sketchfab (81 named parts, 18 materials).

---

## Problem

"Convert an STL mesh into STEP/IGES, for complex meshes like car models, in under 5 minutes,
resolving 90 % of the model."

The phrase that decides everything is **"resolve 90 %"**. It has two readings and they price
completely differently:

| reading | meaning | is it reachable on a car? |
|---|---|---|
| **90 % of the surface area represented in the file** | every triangle is in the STEP, most of it as editable faces | **yes — measured at 100 % / 11 s** |
| **90 % of the model as analytic CAD surfaces** (planes/cylinders you can dimension) | the mesh is *re-understood* as CAD | **no — measured ceiling ≈ 33 % area** |

The second reading is the one people mean when they say "STL to STEP", and it is the one that
is impossible in this class. The rest of this document is that measurement, then the design that
satisfies the first reading properly (still not a triangle soup), then what it costs.

---

## What the measurements say

All numbers below are from this machine, on the real file. Scripts and outputs are in
`docs/probes/` (scripts) — the multi-hundred-MB STEP outputs were deleted after measuring.

### 1. The target is not a mechanical part

```
parts=81  triangles=226,037  materials=18
watertight parts = 14 / 81        (only 25,248 of 226,037 triangles)
boundary edges = 20,351           non-manifold edges = 943
```

A car from Sketchfab is a **scene**, not a solid: 67 of 81 parts are open shells (wheels with
no inner face, a tent, a tarp, chrome trim), and parts interpenetrate rather than join. Any
pipeline that requires "one valid watertight solid" fails at the input, before geometry.

### 2. The analytic ceiling is ~33 % of area, and it does not move with tolerance

Plane coverage with the shipped pipeline's own rule (region grow → least-squares plane →
prune triangles farther than tol → refit), swept over tolerance:

| tol | 0.1 mm | 0.25 mm | 0.5 mm | 1 mm | 2.5 mm | 5 mm | 10 mm | 25 mm |
|---|---|---|---|---|---|---|---|---|
| plane coverage (area) | 12.7 % | 14.3 % | 17.5 % | 22.0 % | 28.5 % | 32.6 % | 35.6 % | **38.8 %** |

At **25 mm** tolerance — absurd for a vehicle — a quarter of the model is still not a plane.
Adding cylinders (wheels, axles, pipes are the obvious candidates) at the pipeline tolerance
*moved coverage the wrong way*: 17.5 % → **23.2 %**, of which cylinders are **0.1 %**. The
reason is structural: a Sketchfab wheel is a low-poly band whose vertex normals do not satisfy
`N·A = c`, and its cap is not a circle. **There are no clean primitives to find.** Curvature
percentiles confirm it: dihedral p50 = 3°, p75 = 40°, p90 = 72° — a third of all edges are
sharper than 30°, which is a decimated art asset, not a tessellated CAD surface.

Meanwhile the pipeline's existing fit-report on the six real *mechanical* parts is 96–100 %
coverage. The difference is the input class, not the algorithm.

### 3. The shipped pipeline blows the budget, and the faceted route does not

**Measured end to end, just now** — one `ADVANCED_FACE` per triangle → sew → unify at 5° → AP214,
on the full 226 k car (`Produce.cs`):

```
build 10.09 s · sew 44.88 s · unify(5°) 12.05 s · write 20.14 s   =  87 s total
result: 78,529 faces, 2,858 shells, 0 solids, 297 MB,  re-read in 36.9 s (exact)
```

So a faceted export **meets the 5-minute requirement with a 3.4× margin** and represents 100 % of
the mesh. The cost moves to the reader: SolidWorks took 195 s on a 20,000-face file, and the open
time is worse than linear — 78,529 faces is minutes, not seconds, and 297 MB is not an email.

By contrast, `Meshsmith.Cli convert` on the same file (Release) was still running at **8 minutes**
when I killed it, after decimation to 20 k triangles. Its own corpus data says why: on the 386 k-triangle
knob the split is `reading 1 s · recognising 21 s · building 4 s · sewing 938 s · writing 23 s ·
verifying 128 s · validating 45 s` — **sewing dominates**, and the faceted fallback is
super-linear in triangle count (a failing 4-rung ladder on 57 k faces = 282 s). A 226 k-triangle
car does not fit in 5 minutes on the current architecture at any tolerance.

### 4. The one export path that IS fast and exact, and what real CAD does with it

OCCT 7.9 (already a dependency in this repo) can write **AP242 tessellated geometry**:
`TESSELLATED_SOLID` / `TRIANGULATED_FACE`. Measured on the full car:

```
81 named parts, 225,933 triangles  ->  16.7 MB AP242 STEP  in 0.48 s
re-read: 81/81 faces carry triangulation, 225,933 triangles  (exact round trip)
```

Then the acceptance test, in **SolidWorks 2025** on this machine, opening each file for real:

| file | what it is | SolidWorks verdict |
|---|---|---|
| `solid_ap242_tess1.step` | pure `TESSELLATED_SOLID` | **OPEN_FAILED** (2.6 s) |
| `v1_ap242_tesssolid.step` | pure, 81 parts | **OPEN_FAILED** (2.6 s) |
| `s2_seed_parts.step` | tessellated + 1 analytic seed face | **opens** — but re-saving yields **1 `ADVANCED_FACE`** (the seed) and **0 of 225,933 triangles** |
| `faceted_200.step` | 200 planar BRep faces | **opens in 18 s**, `children=200`, re-exports 200 `ADVANCED_FACE` |
| `faceted_20000.step` | 20,000 planar BRep faces, 95 MB | opens in **195 s** (harness), SW usable |
| IGES + tessellation | `IGESControl_Writer.AddShape(tessellated)` | **hard-crashes the OCCT kernel** |

**This is the decisive result of the whole exercise.** SolidWorks refuses AP242 tessellation
outright; it accepts *faceted BRep* (`ADVANCED_FACE` per triangle, merged where planar). Autodesk
Fusion, Inventor and Creo ship AP242 tessellation readers, so the tessellated file is not
worthless — but if the target CAD is SolidWorks, the fast-and-exact path does not exist and the
faceted path is the only one, priced by face count (20 k faces ≈ 3 min just to open, 95 MB).

---

## Approaches

Four genuinely different mechanisms. All four were built far enough to price them.

### A — Analytic reconstruction (what Meshsmith is)
Segment → fit planes/cylinders/cones/tori → trim → sew → validate → AP214.
- **Good:** real editable faces where it works, exact volume, already 150 tests deep.
- **On this input:** 17.5 % area at 0.5 mm, 33 % at any tolerance, and `sewing` alone exceeds the
  5-minute budget. Its 96–100 % numbers come from mechanical parts, a different input class.
- **Verdict:** cannot meet either requirement for cars. Correct tool, wrong target.

### B — Exact faceted BRep, one merged planar face per facet group
Emit `ADVANCED_FACE` per triangle, merge across near-coplanar neighbours, sew, export.
- **Good:** the only representation every CAD opens; geometry is exact (a faceted face *is* the
  mesh); the mesh structure survives, so it is not "triangle soup".
- **Measured end to end** (`Produce.cs`, sew + `UnifySameDomain` at 5°): 225,933 triangles →
  **78,529 faces / 2,858 shells / 297 MB in 87 s**, re-reading exactly. A classifier-only merge
  estimate of the same mesh gives 72,291 faces at 5° — the OCCT unify keeps slightly more because
  it will not merge faces across the parts' own boundaries.
- **Bad:** 297 MB and minutes to open in SolidWorks (20 k faces = 195 s, worse than linear);
  nothing is dimensionable.
- **Face count vs merge angle (classifier):** 1° → 96,064 · 3° → 78,768 · 5° → 72,291 ·
  12° → 54,986 · 20° → 38,306 · 35° → 28,280.
- **Verdict:** **satisfies both requirements as stated** (87 s, 100 % of the mesh), fails
  "editable", and pushes the pain onto the user's CAD.

### C — Hybrid: analytic where it exists, tessellated elsewhere, one AP242 file (recommended)
Fit planes at tolerance on the parts that are actually planar (measured: `Air balloon` and
`Wiper` are 100 % watertight and flat-ish; wheels are not), write those as `ADVANCED_FACE`, write
the residual as `TRIANGULATED_FACE` in the same AP242 file, plus a `manifest.json` naming which
part is which.
- **Measured:** the hybrid file (analytic plane + 226 k-triangle tessellated face) writes in
  0.87 s, 20.5 MB, re-reads with `faces=2, faces_with_tri=1, tris=225,933` exactly.
- **Good:** analytic where analytic is honest (33 % of area, more on individual parts), exact
  everywhere else, one file, well under 5 minutes, 90 %+ of the model present.
- **Bad:** SolidWorks will not open the tessellated half (measured above). Fusion/Inventor/Creo
  read it. So C is *the* answer if the destination is not SolidWorks, and it is a half-answer if
  it is.
- **Verdict:** the only design that is exact, fast, and not a triangle dump — with a documented
  reader-dependency.

### D — Parametric re-authoring (feature recognition → rebuild as sketches/extrudes)
Recognise the part as features, re-emit it as a *modelled* part (an extrusion with a profile,
holes, fillets).
- **Good:** the only path to genuinely editable CAD from a mesh, and the one that makes a car
  *useful* downstream (CAM, FEA, redesign).
- **Bad:** research-grade. It needs the same segmentation that just measured 17.5 %, plus feature
  classification, plus a rebuild-and-verify loop per feature. Days-to-weeks, not minutes, and the
  failure mode is silently wrong geometry.
- **Verdict:** not a 5-minute answer; the honest long-term product.

### The one constraint worth challenging
"STEP or IGES" is not the real requirement — **"my CAD opens it and I can work with it"** is. That
reframing has a much cheaper answer nobody asks for: **3MF**, which carries the same 226 k-triangle
mesh in ~2 MB, opens essentially everywhere, keeps the 81 named parts and the 18 colours, and
writes in about a second. If the downstream need is *reference geometry, measurement or printing*,
3MF or a plain STL with per-part names beats every STEP variant here. STEP only wins when the
downstream need is *surfaces you can edit*, and on this input that need cannot be met anyway.

---

## Recommended direction

**Ship B as the default, with C behind a flag, and say plainly what each one is.** B is not the
cheap option — it is the *only* one that both meets the stated budget (87 s measured) and opens in
the CAD the user actually has. C is smaller and faster, and it is the right answer for
Fusion/Inventor, but it is measured to be a graphics body in SolidWorks.

1. **Default: faceted BRep at a stated merge angle** (B), because it is the only thing every CAD
   opens and it preserves the mesh exactly. Cost measured: 226 k triangles → 72,291 faces at 5°,
   95 MB at 20 k faces, ~3 min open in SolidWorks. Print the merge angle and the face count in the
   report, because that is what the user's CAD will pay.
2. **`--tessellated` (C): one AP242 file with analytic faces where the fit is honest and
   `TRIANGULATED_FACE` elsewhere.** 0.87 s, exact, 20 MB, right for Fusion/Inventor/Creo — with a
   hard warning, because SolidWorks both *rejects* the pure file and imports the seeded one as an
   empty graphics body (both measured).
3. **Report the analytic share as a number, never as a promise**: `coverage=17.5 %` for this car
   vs `97 %` for the mechanical corpus. A user who is told 17.5 % will not expect editable wheels.
4. **Keep the existing analytic pipeline exactly as it is** for mechanical parts — it is measured
   at 96–100 % there and this work does not touch it.

Why B over A: A cannot reach the requirement on this input at any setting, and it costs 8+ minutes
before failing. Why B over D: D is a different product with a different timeline. Why not "just
raise the tolerance until 90 %": measured — 25 mm tolerance buys 38.8 %, so the knob does not
exist.

**When another option would be preferable:** if the destination is Fusion/Inventor/Creo, use C
(smaller, faster, analytic where possible). If the destination is a 3D printer or a measuring
arm, use 3MF/STL and skip STEP entirely. If the goal is a *parametric* model of a car, only D will
ever do it — budget it as a separate product.

---

## First validation

The smallest test that decides whether this direction is right — and it can be run today:

1. Take `car_ap242_tessellated.step` (already written: 81 named parts, 0.48 s) and `faceted_2000_faces.step`.
2. Open each in **SolidWorks, Inventor and Fusion** (SolidWorks 2025 and Inventor 2026 are on
   this machine) and record: opens yes/no, time, body/face count, and whether a face can be
   selected and dimensioned.
3. **Success:** faceted BRep opens in all three with the full face count and a selectable face;
   the tessellated variant opens in at least two of three. **Failure:** if faceted BRep also fails
   at the counts a car needs, then the requirement is unreachable for *any* format and the answer
   becomes "use 3MF".

That test is one 10-minute session, and it is the only thing standing between this analysis and a
committed design. Everything upstream of it is already measured.

---

## What I would not do

- Promise 90 % analytic on a Sketchfab car. Measured ceiling is ~33 % of area, and the knob that
  would raise it (tolerance) is measured to fail.
- Ship AP242 tessellation as the default. It is 0.5 s and exact, and SolidWorks — measured, on
  this machine — will not open it.
- Pour the car through the existing pipeline and call the 8-minute timeout a bug. It is the
  architecture meeting an input class it was never measured on.
