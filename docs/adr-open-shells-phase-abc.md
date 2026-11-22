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

## 8. The mis-fit, traced to its source (and where the trail stops)

Chasing the 1 869 mm² face produced a concrete, reproducible defect — and one that is **fixed and
verified at the edge level but does not yet fix the face**.

**The boundary arcs are built along the reflex arc.** On Body11-1 region 3 — an axis-aligned D-shaped
pad — the end-cap arcs were fitted to `r = 17.668` over a `10.392 mm` chord with a `0.515 mm`
sagitta. The true sweep is `2·asin(chord / 2r) = 34.1°`, so each arc should be **10.5 mm**. The
built edges measured **100.94 mm** — a **5.2×** over-length — because
`CurveFitter2d.cs:157` (`if (a1 <= a0) a1 += 2·PI`) forces the sweep positive, which selects the
remainder of the circle (**326°**) instead of the sampled arc.

Verified fix, measured on the built edge: unwrapping the sampled angles in order and using that
sweep gives `sweep 0.5944 rad`, `r 17.744`, `expected 10.5469`, **actual 3D edge length 10.5469,
ratio 1.000×**. Two such edges are 21.1 mm instead of 201.9 mm.

**But the face still measures 1 868.997 — to the digit, unchanged.** So the face inflation has a
second, independent cause that the arc fix does not address; the region's face is not simply
"the loop, correctly sized". The arc fix was therefore **reverted rather than shipped**: it is
correct in isolation but unproven as a change, and shipping a geometry change whose effect on the
reported area is exactly zero would be a claim, not a result.

**What to do next, in order:**
1. Re-apply the arc fix (it is verified) **together with** a probe that explains why the face area
   does not follow the edge length. The likely next suspect is `BRepBuilderAPI_MakeFace(surface, wire)`
   on a plane whose wire is now correct — i.e. the face is built over the surface's *unbounded*
   parameter range and the wire is treated as a hole/partial rather than the trim.
2. Pin the arc fix with a unit test on `CurveFitter2d.FitCircle` asserting the sweep for a known
   sagitta, so the reflex regression cannot return. That test is cheap and independent of the face
   question.
3. Only then re-run Gate 1. Until the face inflation is explained, `delivered` must stay 0 % for this
   part.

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
