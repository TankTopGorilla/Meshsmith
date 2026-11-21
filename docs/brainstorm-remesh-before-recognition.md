# Brainstorm: remesh before recognition (merge → angle-aware decimate → retriangulate)

**Date:** 2026-11-20 · **Trees state:** HEAD `80f8be2`, suite Core 162 / App 159, tree clean
**Trigger:** proposal to use Blender's mesh editing (merge vertices, angle-aware decimation,
retriangulation) as a pre-processing stage before the existing face-identification pipeline.

**Verdict up front:** the idea was measured three ways and does not work for the parts that are
still failing — because those parts have no mesh defect to repair. The measurements below are the
deliverable; the negative result is worth more than the proposal.

---

## Problem

Meshsmith converts a mesh to analytic CAD surfaces by fitting planes/cylinders/cones/tori/spheres
to regions, building those as faces, and sewing them to the exact facets beside them. After the
seam work of 2026-11-20, 2 of 4 previously broken parts now deliver real analytic geometry:

| part | delivered before | delivered after |
|---|---|---|
| Body217-6 | 0.0 % | **74.1 %** |
| Ø200 wheel | 0.0 % | **57.3 %** |

But three parts still deliver **0.0 %**: `clamp_body0`, `Body328-1`, `Body18-5`. The question this
brainstorm answers: **would a Blender-based remesh stage unblock them?**

The proposal's four steps were: merge vertices → angle-aware decimate → retriangulate → recognise.

**Two of those four already exist in the pipeline and were not counted as new:**
`MeshWelder.Weld` merges vertices at `1e-6 × diag`; `Decimator.Decimate` runs a quadric-error
metric reducer (geometry3Sharp) above `DecimateAbove = 200,000` triangles. So the genuinely new
content is **angle-aware merging** and **retriangulation**.

---

## Approaches considered

The brainstorm standard is to generate genuinely different options before judging them. Five:

### A. Remesh as proposed (merge → angle-aware decimate → retriangulate → recognise)
**Mechanism:** reduce and regularise the tessellation so recognition sees fewer, larger, cleaner
patches. **Distinct because** it changes the *input* rather than the fitter.
**Benefit:** would help if failures were caused by mesh noise or over-tessellation.

### B. Repair-only use of Blender (holes fill, doubles removal) — not a stage, a pre-flight
**Mechanism:** close boundary loops and weld coincident vertices, then hand the mesh to the existing
pipeline unchanged. **Distinct because** it is a repair pass on genuine defects, not a resample.
**Benefit:** fixes watertightness problems without touching geometry that is already correct.

### C. Corner-aware tolerance (no remeshing)
**Mechanism:** keep one mesh; let the tolerance vary per region so a sharp corner is not judged by a
tolerance sized for a large flat face. **Distinct because** it changes the *fitting policy*, which is
where the measurements point.

### D. Fit-then-trim (real surface–surface intersection instead of sewing)
**Mechanism:** intersect the fitted surfaces mathematically, trim each face to the true intersection
curve, then sew. **Distinct because** it eliminates the seam as a concept rather than trying to close
it. This is the classical CAD approach.

### E. Do nothing on the mesh; accept and document the ceiling
**Mechanism:** leave the three parts faceted and make the report honest about it (already done:
`delivered_coverage` now reads 0.0 % on them). **Distinct because** it costs nothing and may be
correct if those parts are not representative of the user's work.

---

## What was measured

Three independent experiments. All on real files, real Blender 5.2.0 LTS, real CLI.

### Experiment 1 — do the still-broken parts have a mesh defect at all?

Census over welded topology: boundary edges (used by 1 triangle) and non-manifold edges (>2).

| part | triangles | boundary edges | non-manifold edges | classification |
|---|---|---|---|---|
| **clamp_body0** | 5,076 | **0** | **0** | **CLEAN** |
| **Body328-1** | 7,912 | **0** | **0** | **CLEAN** |
| **Body18-5** | 10,012 | **0** | **0** | **CLEAN** |
| Body217-6 (fixed) | 1,512 | 0 | 0 | CLEAN |
| washer (control) | 2,048 | 0 | 0 | CLEAN |

**All three broken parts are already watertight and manifold.** There is no hole to fill, no
non-manifold edge to dissolve, nothing for a vertex merge to repair by definition. Approach B has no
target on these parts, and approach A's merge step is a no-op.

### Experiment 2 — does resolution matter? (QEM decimation, already in the pipeline)

| part | as-is | decimated to 2,000 triangles |
|---|---|---|
| Body328-1 | `faceted=7914, delivered=0.0 %` | `faceted=2000, delivered=0.0 %` |
| clamp_body0 | `faceted=5076, delivered=0.0 %` | `faceted=2004, delivered=0.0 %` |

**Removing 75 % of the triangles changed nothing.** Delivered analytic geometry stayed at 0.0 %.
The failure is insensitive to triangle count, so no amount of decimation — QEM or angle-aware — can
address it.

### Experiment 3 — does *angle-aware* merging behave differently? (Blender, real binary)

Blender's `DECIMATE` modifier in `DISSOLVE` mode with `angle_limit` is exactly the "angle-aware"
merge proposed: it dissolves edges below a dihedral threshold, fusing coplanar triangles into ngons.
Applied, then retriangulated with `bmesh.ops.triangulate` — i.e. the proposal's pipeline exactly.

Metric: **area sitting in planar patches of ≥16 faces**, because `PrimitiveClassifier.MinPieceTriangles
= 16` is the repo's own floor for "this is a face, not a crumb". Higher is better for recognition.

| operation | clamp polys | **area in 16+ patches** | Body328-1 polys | **area in 16+ patches** |
|---|---|---|---|---|
| as-is | 5,076 | **34.8 %** | 7,912 | **20.3 %** |
| dissolve 1° | 4,858 | 34.7 % | 7,490 | 19.5 % |
| dissolve 5° | 3,486 | **23.6 %** | 5,654 | 19.5 % |
| dissolve 15° | 2,430 | 23.3 % | 2,320 | 15.8 % |
| dissolve 30° | 854 | **15.0 %** | 1,208 | **14.9 %** |

**Angle-aware merging makes the target metric worse, monotonically.** On clamp it drops 34.8 % →
15.0 %; on Body328-1, 20.3 % → 14.9 %. It reduces triangle count by merging nearly-coplanar
triangles into slightly-warped ngons, which destroys the clean planar patches recognition relies on.
This is the opposite of the intended effect, and it is not a parameter-tuning problem — the trend is
consistent across all four angles and both parts.

### Why it fails — the actual mechanism

Dihedral distribution on the broken parts:

| part | dihedral p50 | p90 | share of edges < 12° |
|---|---|---|---|
| clamp_body0 | **90.0°** | 178.0° | **12.8 %** |
| Body328-1 | **90.0°** | 180.0° | **15.5 %** |
| washer (control) | 91.3° | 180.0° | 8.4 % |

These are **box-like** parts, not smooth tessellations. And the tolerance scale is extreme:

- clamp_body0: tolerance `0.0119 mm` on a `59.7 mm` part — a ratio of **1 / 5,000**
- Body328-1: tolerance `0.0037 mm` on an `18.7 mm` part — a ratio of **1 / 5,000**

At that ratio, a flat face is fitted to a precision finer than the mesh can express, and the seam
beside a sharp corner cannot close: earlier measurement showed clamp's free edges reaching
**9.45 mm ≈ 794× tolerance**. Remeshing cannot close a 9.45 mm gap, and no tolerance sweep does
either — the seam was previously proven **topological**, identical output at 1× through 16×.

---

## Trade-offs

| approach | value if it works | complexity | feasibility | risk | verdict |
|---|---|---|---|---|---|
| **A. Remesh stage** | low | medium (Blender dependency, new IO path) | high | **measured to make the metric worse** | **reject** |
| **B. Repair-only Blender** | none on these parts | low | high | none | keep as pre-flight only; no target here |
| **C. Corner-aware tolerance** | medium–high | low (policy, one file) | high | needs a corner metric | **best next step** |
| **D. Fit-then-trim booleans** | high | high (real surface intersection, trim loops) | medium | OCCT trim failures; affects every part | strongest but largest |
| **E. Accept + document** | zero | zero | high | may under-serve real work | already partially done |

Note on A's hidden cost: adding Blender introduces an external executable dependency, a second
geometry kernel with its own tolerance semantics, and a subprocess boundary — for a stage that
measured as harmful. The cost is not justified by the benefit.

---

## Recommended direction

**Do not add a remesh stage.** It targets a defect the failing parts do not have (Experiment 1),
is insensitive to triangle count (Experiment 2), and actively degrades the metric it aims to improve
(Experiment 3).

**Next step: C, corner-aware tolerance**, because the measurements point at tolerance-vs-feature
scale, not at the mesh. The discriminating fact is that clamp and Body328-1 both sit at a
1/5,000 tolerance-to-size ratio and fail at their sharp corners while flat faces fit cleanly.

**Then, if C is insufficient: D, fit-then-trim.** That is the classical CAD answer and the only
option that removes the seam instead of trying to close it. It is a larger change and should be
scoped as its own phase, not entered casually.

**Keep Blender, but only as repair (B)** — a pre-flight that fills genuine holes and welds doubles
for genuinely defective input. That is valuable for third-party STLs and costs nothing when the mesh
is already clean. It should never be on the critical path for parts that are already watertight.

---

## First validation

**For C (corner-aware tolerance)** — the smallest test that settles it:

Take `clamp_body0` and `Body328-1`. For each region, compute the dihedral angle at its boundary
edges. If the failing regions are the ones adjacent to edges above ~60°, then corner-aware tolerance
is confirmed as the mechanism. Concretely:

1. Run the existing `FreeEdgeRegions` attribution on both parts and record which regions own the
   free edges.
2. For each blamed region, report the maximum dihedral on its boundary.
3. **Success criterion:** the blamed regions are dominated by high-dihedral boundaries — i.e. the
   failure concentrates at corners rather than being distributed across flat regions.

Cost: roughly 30–60 minutes with the existing diagnostic probe. **If the blamed regions are NOT
corner-dominated, then C is wrong too**, and the honest next move is D or E — and this brainstorm
should be revised rather than having C implemented on faith.

**For D (fit-then-trim)** — do not build it until C's measurement has been read. D is expensive
enough that it must be justified by the diagnosis, not by process of elimination.

---

## What this brainstorm deliberately did not do

- It did not implement anything. No pipeline code was touched; the tree is unchanged by this work.
- It did not test Blender's `COLLAPSE` (QEM) mode separately, because the pipeline already runs QEM
  and Experiment 2 measured that reducing triangles does not help. Re-testing the same algorithm
  through a different binary would have added no information.
- It did not evaluate mesh-repair on genuinely broken third-party assets, which is a different
  question with a different answer — approach B is retained for exactly that case.
