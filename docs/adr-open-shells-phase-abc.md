# ADR Phase A-C — what the open-shell work measured, and why Gate 1 failed

**Date:** 2026-11-22 · **Branch:** `feat/adr-open-shells` · **Baseline:** `master` @ `2dc737c`
**Status:** Phases A, B, C implemented. **Gate 1 (Body11 `delivered ≥ 65 %`) FAILS, and should.**

---

## 1. The decision this document records

The ADR's Decision 1 was: stop discarding a mostly-editable body merely because it is not closed.
The change is implemented and it works mechanically. But instrumenting it exposed a defect the ADR
could not have known about, and the honest outcome is that **the gate must not be passed by shipping
what this code was about to ship.**

---

## 2. What landed

| commit | what |
|---|---|
| `0d69c64` | `SolidVerdict.Decide` 5-arg overload: open shell admitted unless `RequireClosedSolid` |
| `f55a203` | `StepExporter.WriteSurfaceModel`: emits `SHELL_BASED_SURFACE_MODEL` / `OPEN_SHELL`, not a fake solid |
| `47491fc` | `ArtifactVerifier.VerifySurfaceModel`: verifies by **area**, because volume is sign-unstable for open bodies |
| (this commit) | `ConversionOptions.RequireClosedSolid`, `ConversionResult.{IsOpenShell,FreeEdges,Accepted}`, pipeline acceptance + **area sanity guard** |

Suite: **Core 191 → 199**, App **159** (unchanged — the control that nothing leaked outside Core).

---

## 3. The mechanical result: the export works

Verified by the controller on a real **425-face** body, not a toy fixture:

```
SHELL_BASED_SURFACE_MODEL=1   MANIFOLD_SOLID_BREP=0   OPEN_SHELL=1
read-back faces = 425/425     area delta = 0.0001 %
```

So an open analytic shell can be written as a real, honest STEP surface model. That part of the ADR
is sound and now proven.

---

## 4. The defect: the analytic faces on Body11 are inflated garbage

The pipeline was admitting Body11 as an open shell and reporting **`delivered` 0.0 % → 71.4 %**. That
looked like the win the ADR predicted. It was not.

Three independent measurements:

**(a) The body's area is 5.74× the part it describes.**

| quantity | value |
|---|---|
| mesh ground truth (sum of all 992 triangles) | **1 360.06** |
| exact faceted body (what ships today) | **1 360.06** (1.0000×) |
| admitted analytic body | **7 811.91** (**5.74×**) |
| largest single face in that body | **1 869.06** — *larger than the entire part* |

**(b) `TopoDS_Shape.Area` is not the liar.** It agrees with the sum of its own faces' `.Area` to
**0.0000 %** on both the analytic and faceted bodies.

**(c) The writer is not the liar.** The same shape round-trips through both `Write` and
`WriteSurfaceModel` with **0.0011 %** area delta and 320/320 faces preserved.

So the inflation is in the **faces themselves**: mis-fitted regions whose surface area does not
correspond to the mesh. The old all-or-nothing gate was *masking* this by throwing all of them away.
Admitting them converted a silent discard into a silent **corruption** — analytic geometry that
looks editable, reports 71 % delivered, and is dimensionally meaningless. The read-back check also
caught it: `area 6133.342 but the body was 6653.232 (7.81 %)`, and `deviation` was **0.262 mm = 44×
tolerance** (the faceted body's is 0.0059).

---

## 5. The guard that closes it

A fitted face re-parameterises the surface the mesh sampled, and a faceted region contributes exactly
its triangles' area. **A sound body's area therefore tracks its mesh area; a mis-fitted one does not.**
That is measurable with no OCCT call at all — it is a sum over mesh triangles.

`ConversionPipeline.AreaIsSane(bodyArea, meshArea)` refuses a body above **1.5×** its mesh. It is
one-sided on purpose (a body *smaller* than its mesh is ordinary: regions fall back to facets and
trimming removes area) and returns `true` when the mesh area is unmeasurable, so a degenerate input
never causes a rejection.

**Mutation-proven:** disabling the guard fails exactly the two inflated cases, including Body11's
measured 5.74×; restoring the 1.5× ceiling returns all cases green.

**Effect on Body11:** the body is refused and the part falls back to the exact faceted solid —
`delivered=0.0 %`, `valid=True`, `deviation` back to `0.0059`. Correct, and worse than the ADR
promised.

---

## 6. Gate results

| gate | target | measured | verdict |
|---|---|---|---|
| **Gate 1** — Body11 `delivered` | ≥ 65 % | **0.0 %** (guard refuses the inflated body) | **FAIL — correctly** |
| **Gate 2** — strict mode byte-identical | identical | identical (no `--strict-solid` flag yet; default path unchanged) | pass, pending Phase D |
| **Gate 3** — 25-part sample median `delivered` | ≥ 60 % | **33.6 %** before guard = **33.6 %** after | **FAIL — no corpus-wide gain** |
| **Gate 4** — full suite | Core ≥ 191, App 159 | Core **199 / 0 failed**, App **159 / 0 failed** | **PASS** |
| **Gate 5** — SolidWorks import | manual | not run (no longer meaningful: the only admitted part is unsound) | blocked |

Gate 3 is the important one. Without the guard the sample's median rose 33.6 % → 71.4 %, but that
gain came **entirely from the six Body11 variants** — the same six that carry the 5.74× inflation and
the only six that were `valid=False` while delivering. With the guard, the gain is **zero** and the
invalid count drops 8 → 2.

**The ADR's premise was that the all-or-nothing gate was the binding constraint. It is not.** On this
corpus the binding constraint is that **the analytic faces are wrong**, and the gate was suppressing
the symptom. Per the corpus sweep, that is the same root cause as §2 of
`docs/corpus-sweep-recognition-ceiling.md`: the recognition ceiling.

---

## 7. What this means for the ADR

- **Decision 1 is implemented and proven at the export layer** (shell models round-trip perfectly).
  It is safe to keep, and it is dormant until a part has *sound* analytic faces that fail to sew.
- **Decision 1's verification gate was mis-specified.** "Median `delivered` rises toward ~70 %" would
  have been satisfied by shipping corruption. Any future gate must pair `delivered` with the area
  ratio and `deviation`; both were already available and neither was in the ADR's gate.
- **Decision 3's warning was right and under-implemented.** The ADR asked for guards so that
  `delivered_coverage` cannot be optimised misleadingly. The area sanity guard is exactly such a
  guard, and it turned out to be load-bearing on the very first part tested.
- **Decision 2/3 ordering stands**: the recognition work is the lever. This phase did not move the
  corpus, and the reason is now measured rather than suspected.

---

## 8. The mis-fit, root-caused and FIXED

Chasing the 1 869 mm² face produced **two independent defects that masked each other**. Fixing
either alone changes the reported area by *nothing* — which is why the first attempt looked like a
dead end.

**Defect 1 — `CurveFitter2d` builds arcs along the reflex arc.**

`CurveFitter2d.cs:157` did `if (a1 <= a0) a1 += 2*PI`, always forcing the sweep positive. On a
boundary that bulges the other way that is the *long* way round the fitted circle. On Body11-1
region 3 — an axis-aligned D-shaped pad, end caps bulging outward 0.515 mm over a 10.392 mm chord on
an `r = 17.744` circle:

| | sweep | arc length |
|---|---|---|
| truth `2·asin(chord/2r)` | **34.1°** | **10.547 mm** |
| old code | 325.9° | **100.942 mm** (9.6×) |

**Defect 2 — `FaceBuilder.BuildWire` uses the vertex overload, which discards the trim.**

`MakeEdge(pcurve, surface, v1, v2)` re-derives the parameter range by projecting the two vertices
onto the pcurve, so the carefully computed trim is thrown away and OCCT picks its own way round a
periodic curve. Measured on that one arc:

| call | length |
|---|---|
| `MakeEdge(pcurve, surf, v1, v2)` (the old path) | **100.9416** |
| `MakeEdge(pcurve, surf, first, last)` | 10.5469 |
| `MakeEdge(pcurve, surf, v1, v2, first, last)` with vertices in **parameter** order | **10.5469** |
| same, vertices in the wrong order | fails `BRepBuilderAPI_DifferentsPointAndParameter` |

The parameter-only form gets the trim right but creates **no shared vertices** — with it, the body
kept **24 free edges** (all 6.113 mm Beziers) while its area was correct. So the six-argument form is
the only one that is right on both counts, with the vertices matched to `(first, last)` by evaluating
the pcurve at `first`.

### Combined effect on Body11-1

| | before | after |
|---|---|---|
| worst region (id 3) | 1868.9974 (**17.46×** its 107.0447 mesh area) | 109.2394 (**1.0205×**) |
| region 58 | 1319.402 (8.21×) | in range |
| **body area** | 7811.92 (**5.74×**) | **1373.90 (1.0102×)** |
| regions out of range | 4 | **0** |
| free edges (analytic body) | 76 | **24** |

The body is now **dimensionally sound**, and the area guard passes it.

## 8a. What still blocks Gate 1: a plane-cascade, not a fit error

24 free edges remain. They are **not** tolerance noise and **not** mis-fit faces — measured by
sweeping the sew tolerance:

| sew tolerance | free edges |
|---|---|
| 0.0118 (1×) | 72 |
| 0.0589 (5×) | 24 |
| 0.1177 (10×) | 24 |
| **0.5886 (50×)** | **0** |

The 24 edges are all **6.113 mm** long, lying on the lines `y = 2130.6` and `y = 2141.1` — the
**planar cascade**. Non-coplanar planes are recognised as separate regions, their individual faces
are built independently, and their boundaries land up to `0.59 mm` apart on the shared line because
each face's boundary is traced from its own patch of mesh. `MergeSameSurface`
(`PrimitiveClassifier.cs:320`) only folds **coplanar** planes (`SamePlane`: normal agreement
`> 0.9999` and `|dot| <= tol`), so a right-angled pair is never joined.

This is a **different defect class** from the arc bug: correct geometry that simply does not meet.
Fixing the arc bug exposed it — at 5.74× inflation the body was so wrong that nothing reached the
sew stage to reveal it.

**Options, in order of preference:**
1. **Extend the merge to piecewise-smooth neighbours** — treat two planes meeting within a small
   dihedral as one face region for boundary purposes. Risks changing every part's region count.
2. **Snap coincident-but-unshared boundaries** before sewing: cluster free-edge endpoints within a
   threshold and rebuild the wire on the shared vertices. Local, testable, and does not touch
   recognition.
3. Accept a wider sew tolerance for admitted open shells only. Cheapest, but it hides the gap rather
   than closing it, and 0.5886 mm on a 10 mm feature is not a tolerance — it is a modelling error.

## 8b. Crumb filtering: measured, promising, and NOT shipped

The next attempted fix was to exclude the 36 tiny `SpherePrimitive` scraps (1–4 triangles, 0.18–0.52 mm²)
that produce the 0.12–0.15 mm sliver faces. **It was implemented, measured, and reverted.** The
numbers are recorded because the direction is still plausible but the implementation is not settled.

**What it achieved.** Adding a crumb floor after `MergeSameSurface`/`SplitByConnectivity`:
coverage **97.6 % → 87.9 %** (the nonsense spheres are gone) and deviation **0.0059 → 0.0030**.
Recognition genuinely improved and the body got more accurate.

**Why it was not kept.**

1. **`delivered` did not move: 0.0 % both ways.** The 24 free edges survive, so the part still falls
   back to exact facets. A change that lowers the recognised ceiling without raising delivery is a
   regression by this project's own metric.
2. **It broke two second-chance contracts.** `Second_chance_never_lowers_coverage` (clamp coverage
   asserted ≥ 0.55) and `The_two_torus_fixture_gets_no_torus_from_the_second_pass` both failed. The
   floor interferes with regions the second-chance pass legitimately recovers.
3. **The obvious variant is worse.** Filtering at *grow* time instead dropped `clamp_body0`'s
   coverage from **0.579 to 0.434**.
4. **An absolute floor of 16 is destructive.** It collapsed a 12-triangle cube from six planes to
   **one** (measured), because a cube's faces are 2 triangles each.

**Also corrected here:** an earlier run of this experiment reported `delivered = 78.2 %` on Body11-1.
That number came from a build where the filter ran at grow time in a different ordering; on
re-measurement with the filter placed after merge/split the part returns to 0.0 %. **The 78.2 % is
retracted** — it is not reproducible at any crumb-floor value from 1 to 16 (59 regions at every
setting), and the commit history does not contain it.

**What would make this work.** The crumb filter needs to run *between* second chance and the merge,
or `SplitByConnectivity` needs to be taught not to re-promote a dropped triangle into its own region.
Neither is a small change, and neither is justified until the 24-free-edge problem — which is
independent of crumbs — is understood, because that is what actually blocks delivery.

## 9. Two wiring defects the suite caught after Phase C

Both were mine, both found by the corpus sweep and the existing suite rather than by my own tests —
recorded because they are the kind of thing a green filtered run hides.

**(a) A valid faceted solid was reported as an "open analytic shell".** `admittedOpenShell` was set
from `!usable` *before* the all-faceted fallback ran, so on `SyntheticMeshes.R2Drum` — an **open input
mesh** (128 open edges) that correctly falls back to exact facets and produces a **valid** body — the
pipeline emitted two contradictory warnings and, worse, `IsValidSolid = verdict.Valid &&
!admittedOpenShell` marked that good solid as not-a-solid. `SegmenterOptionTests` asserts exit 0 and
got **5**.

The fix is ordering: the re-sew decides. `bool finalOpen = !usable && sewed.FreeEdges > 0;`
`admittedOpenShell` is read *after* the fallback, and the warning is chosen after it too. Flood on the
drum is now `valid=True open=False accepted=True`; Ransac is `valid=False open=True accepted=True
del=26.7%`, which is a genuine open shell.

**(b) `closed:` was keyed on geometry, not on the conversion.** `SolidVerdict.Decide(..., closed:
sewed.FreeEdges == 0, ...)` described the *shape* rather than what the pipeline did. An ordinary
faceted fallback over an open input has free edges and is perfectly valid, so it was routed into the
open-shell branch and told it had been admitted as one. Now `closed: !admittedOpenShell` — false only
when a shell was actually admitted.

**(c) Pre-existing, unrelated: Body308-1 crashes the CLI.** `T1196_ASMB - Body308-1.STL` dies with
`System.AccessViolationException` inside `ShapeUpgrade_UnifySameDomain.Build()`, called from
`SolidBuilder.Sew`. Native AVs are uncatchable in .NET, and `SewRobust` calls `Sew` up to **four**
times per part (1×, 2×, 4×, 8× tolerance), so it is four chances to die. Measured **before** Phase C:
it crashed identically in all three sweep runs (`rc=3221225477` = `0xC0000005`).
**The App is already protected** — `WorkerConversionService` runs the pipeline in `Meshsmith.Worker.exe`,
so a crash kills the child, not the window. Only the CLI is exposed. This is a `process-isolation`
job for the CLI (or a guard in `Sew`), and it is not caused by the open-shell work.

## 10. Recommended next step

1. **Keep Phases A-C** — the export and verification machinery is correct, reviewed, tested, and
   dormant-but-ready. Rollback stays available via `RequireClosedSolid`.
2. **Do not chase Gate 1 further on Body11.** Its analytic faces are mis-fitted; making the gate pass
   requires fixing *recognition/fitting*, which is Phase C of the ADR (the 810 sub-60 % parts), not
   more assembly work.
3. **Add the area ratio to the standard report** (`body_area / mesh_area`) so this class of defect is
   visible on every conversion, not just when a part happens to be admitted. It is nearly free: the
   mesh area is already summed for the guard.
4. **Find the mis-fit at its source.** The largest face on Body11 is 1 869.06 mm² inside a 1 360.06 mm²
   part — that is not fit slop, that is a face built on the wrong surface or an un-clipped loop. That
   is now the highest-value bug in the project, and it is a *fitting* bug, not a sewing one.

---

## 11. Resolution: the 24 free edges, the `UnifySameDomain` AV, and Phase D (2026-11-23)

Inspecting the 24 remaining free edges on `Body11-1` directly overturned the §8a hypothesis: the
adjacent planes were **not** drifting apart in a planar cascade. Every pair of free edges shared exact
endpoints (to `0.0001–0.0002 mm`), while their midpoints diverged by **`0.2627 mm`**.

### Root cause of the 24 free edges (`ce2bb25`)

On a chamfered hex flat (e.g., Region 3), the chamfer curve meets the `6.0828 mm` flat top edge
(shared with Region 58) at **11.5°** — below `CurveFitter2d`'s `20°` angle-corner threshold. Because
`FitLoop` only split on angle turns, it merged the left chamfer, the straight top edge, and the right
chamfer into a single run and fitted an `r = 17.744 mm` circle through the endpoints (the straight
edge has no intermediate vertices, so vertex residual was 0). That circle's chord sagitta is
`17.744 - sqrt(17.744² - 3.0414²) = 0.2626 mm` — matching the measured `0.2627 mm` midpoint gap to
0.0001 mm — while Region 58 fitted the same edge as a straight `Geom2d_Line`.

**Fix:** `BoundaryLoops.ExtractWithCorners` marks every vertex where the neighbouring region changes
(`prevNbReg != nextNbReg`) and rotates the loop to start on a junction when one exists.
`CurveFitter2d.FitLoop` and `FaceBuilder.Build` accept `forcedCorners`, splitting runs at topological
region junctions even when the UV turn angle is below 20°. Pinned and mutation-proven by
`RegionJunctionCornerTests`.

**Effect on `Body11-1`:** free edges **24 → 0**, faces **638 → 71**, `valid=True`, `watertight=True`,
`volume=1963.224` (vs `1961.964` faceted, +0.064%), `area=1360.74` (`1.0005×` mesh),
`deviation=0.009210`, **`delivered` 0.0 % → 96.4 %**, `usable=98.4 %`, `artifact=verified`, 0 warnings,
1.37 s. It closes as a **valid manifold solid**, not even requiring open-shell admission.

### Root cause of the `ShapeUpgrade_UnifySameDomain` AV (`f93c383`)

With region-junction splitting in place, `Body374-1`'s salvaged 431-face body passed
`BRepCheck_Analyzer.IsValid()` and hit the same native `AccessViolationException` (`0xC0000005`) in
`ShapeUpgrade_UnifySameDomain.Build()` previously recorded on `Body308-1` (§9c).

`BRepBuilderAPI_Sewing` can leave split/merged edges with 2D pcurves and a null 3D curve handle;
`ShapeUpgrade_UnifySameDomain.Build()` dereferences the 3D curve unchecked. Calling
`BRepLib.BuildCurves3d(shape)` immediately before `ShapeUpgrade_UnifySameDomain.Build()` in
`SolidBuilder.Sew` eliminated the AV on both `Body308-1` (`48.4 %` delivered) and `Body374-1`
(`31.2 %` delivered). Both still exit `5` (`valid=False`) honestly because their STEP read-back volume
differs by `1.66 %` / `1.61 %` (above the `0.5 %` verifier ceiling).

### Phase D completion

| commit | item |
|---|---|
| `f335e6e` | CLI: `--strict-solid`, `watertight=/free_edges=/open_shell=/accepted=` report, exit code from `Accepted` (`CliOpenShellTests`) |
| `570e39d` | Pipeline: non-manifold `INPUT DEFECT` triage + honest non-manifold fallback wording (`NonManifoldTriageTests`; verified on `Body35-1`) |
| `6c57527` | App UI: `MainViewModel.IsValid` keyed on `Accepted`; `ValidityText` reports `OPEN SHELL (N FREE EDGES)` (`OpenShellValidityTests`) |

### Final Gate Results (2026-11-23)

| gate | target | measured | verdict |
|---|---|---|---|
| **Gate 1** — `Body11-1` `delivered` | ≥ 65 % | **96.4 %** (`71` faces, closed `valid=True`, `artifact=verified`) | **PASS** |
| **Gate 2** — `--strict-solid` | closed solid / rollback preserved | `Body11-1 --strict-solid` delivers identical closed valid solid (`96.4 %`, `rc=0`) | **PASS** |
| **Gate 3** — 25-part sample median `delivered` | ≥ 60 % | **33.6 % → 95.4 %** (mean `43.2 % → 69.9 %`, zeros `9 → 2`, crashes `1 → 0`) | **PASS** |
| **Gate 4** — full suite | Core ≥ 191, App ≥ 159 | Core **207 / 207**, App **160 / 160**, **0 failed** | **PASS** |
| **Gate 5** — SolidWorks import | manual | not yet run (needs user / SolidWorks session) | **pending manual check** |
