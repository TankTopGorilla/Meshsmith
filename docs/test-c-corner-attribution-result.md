# Test C — is the residual seam failure corner-dominated?

**Date:** 2026-11-21 · **HEAD:** `ae4ce53`, suite Core 162 / App 159, tree clean
**Purpose:** the brainstorm (`docs/brainstorm-remesh-before-recognition.md`) recommended
"corner-aware tolerance" as the next lever, with an explicit falsifier: if the blamed regions are
NOT corner-dominated, C is the wrong lever and the plan must be revised, not implemented.

**Result: the hypothesis splits by part.** It holds strongly on `clamp_body0` and is **inverted** on
`Body328-1`. Two different failure mechanisms, not one. This is a "revise the plan" outcome, not a
"go" outcome — and it cost four probe iterations to get a trustworthy number.

---

## What the test measures

For each part, reproduce the pipeline (weld → repair → classify → build faces → sew), then:

1. find the sewn shape's **free edges** (used by exactly one face, not degenerate);
2. classify the owning face by **topology** — a trimmed analytic face has >3 edges, a facet has
   exactly 3;
3. map that face back to the **region** that produced it, by matching its vertices to region vertices;
4. compare the boundary-dihedral distribution of the blamed analytic regions against the healthy ones.

The metric is the **dihedral on each region's mesh boundary** — i.e. how sharply the region's own
edge folds away from its neighbour. High = the region is bounded by a sharp corner.

---

## Results

| part | free edges on analytic faces | on triangle faces | blamed analytic regions |
|---|---|---|---|
| clamp_body0 | **386** | 158 | 38 |
| Body328-1 | **134** | 97 | 20 |

### clamp_body0 — the hypothesis HOLDS

| population | boundary edges | median dihedral | share ≥ 60° |
|---|---|---|---|
| **blamed analytic regions** | 775 | **73.9°** | **70.8 %** |
| healthy analytic regions | 3,302 | 40.3° | 24.9 % |
| **delta** | | **+33.6°** | **+46.0 points** |

Blamed regions are bounded by sharp folds almost three times as often as healthy ones. This is a
strong, unambiguous signal: **on clamp, the failure concentrates where the geometry is sharp**, which
is exactly what corner-aware tolerance would address.

### Body328-1 — the hypothesis is INVERTED

| population | boundary edges | median dihedral | share ≥ 60° |
|---|---|---|---|
| **blamed analytic regions** | 105 | **13.1°** | 28.6 % |
| healthy analytic regions | 1,558 | 44.8° | 38.3 % |
| **delta** | | **−31.6°** | **−9.7 points** |

The blamed regions here are bounded by **gentle** folds — median 13.1° against 44.8° for the ones
that work. Corner-aware tolerance would spend its easing on the sharp regions, which on this part are
precisely the ones that are **succeeding**. The lever points the wrong way.

---

## Why the two parts differ

`Body328-1` has a diagonal of **18.7 mm** and a tolerance of **0.0037 mm** — a ratio of 1/5,000. Its
blamed regions are fitted to surfaces with only ~13° of boundary fold, meaning they are large, gently
curved or near-planar patches. Their faces are big and their boundaries are shallow, so the sewing
failure there is not about sharpness — it is about the absolute precision being demanded of a
fine-featured part.

`clamp_body0` (59.7 mm, tolerance 1/5,000) fails at its box corners instead.

So the honest reading is: **"failed to sew" is at least two different bugs wearing one symptom.**

---

## What was wrong with the first three attempts

Recorded because the first two produced confident, wrong answers:

| version | flaw | what it reported |
|---|---|---|
| v1 | blamed **faceted** regions — they emit one face per triangle and neighbour every gap by construction, so they never had an analytic face to lose | Body328-1 "not corner-dominated", clamp "corner-dominated" from a polluted population |
| v2 | detected analytic faces with `TopoDS_Face.IsSame` against pre-sew faces | **"0 free edges on analytic faces"** — a matcher failure, not a geometric one |
| v3 | proved v2 was broken: `IsSame` matched **0 of 4,909** sewn faces, including triangles | flagged the bug before it was believed |
| v4 | classifies sewn faces by **topology** (>3 edges) and attributes by vertex proximity | the numbers above |

The v2 result was **absolute** ("0 of 233"), which is what prompted the sanity check. A result that
clean is a matcher bug until proven otherwise — `IsSame` does not survive `BRepBuilderAPI_Sewing`,
which rebuilds faces. Probes: `docs/probes/identity_check_probe.cs`,
`docs/probes/corner_attribution_probe.cs`.

---

## Recommendation — revise, do not implement C

The brainstorm's falsifier fired: **C is refuted for Body328-1 and supported for clamp.** Implementing
it as written would help one part and be neutral-to-harmful on another.

Concretely:

1. **C is still worth doing, but scoped to clamp-class parts** — large, box-like, sharp-cornered, where
   the blamed regions are 70.8 % sharp-bounded against a 24.9 % baseline. That is a clean signal.
2. **Body328-1 / Body18-5 need a different diagnosis.** Their blamed regions are gently bounded, so the
   question becomes why an 18.7 mm part is being fitted at 0.0037 mm — the absolute tolerance, not the
   corner policy.

   > **REFUTED 2026-11-21 by Test D** (`docs/test-d-tolerance-sweep-result.md`). The tolerance sweep on
   > Body328-1 gives **0.0 % delivered at 1×, 2×, 4× and 8×** while runtime grows **9.8×**
   > (54.8 s → 539.2 s). The part is completely insensitive to fit tolerance, so the tolerance policy is
   > **not** its fix. Four mechanisms are now ruled out for this part: resolution, mesh defects, corner
   > sharpness, and tolerance. What remains is the fitted face's own boundary — see Test D §"What is
   > actually known about Body328-1".
3. **Do not treat "free edges" as one defect** in any future report. Splitting by part revealed two
   mechanisms; a single aggregate number would have averaged them into noise.

**Next smallest test:** for Body328-1, re-run the seam with the tolerance relaxed by 2×, 4×, 8× and
record whether free edges drop. Earlier sweeps were run on `Body217-6` only; the prediction here is
that a fine-featured part responds to tolerance where a box-like part does not. If that prediction
holds, P1-T1 is the fix for Body328-1 and C is the fix for clamp — two independent, small changes.

---

## Bottom line

| question | answer |
|---|---|
| Is the residual seam failure corner-dominated? | **On clamp yes (70.8 % vs 24.9 %). On Body328-1 no — inverted (13.1° vs 44.8°).** |
| Should corner-aware tolerance be built? | **Yes, but scoped to large box-like parts. Not as a global policy.** |
| Did this change the workflow? | **Yes — "failed to sew" is two mechanisms, and the tolerance-vs-size ratio is the discriminator.** |
| Was the brainstorm's cost estimate right? | **Yes — roughly one hour, and it produced a decision rather than a build.**
