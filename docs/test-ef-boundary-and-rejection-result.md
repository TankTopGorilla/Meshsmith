# Test E/F — the boundary is clean, and rejecting over-tolerance regions does not help

**Date:** 2026-11-21 · **HEAD:** `c18c5d6`, suite Core 162 / App 159, tree clean
**Follows:** `docs/test-d-tolerance-sweep-result.md`

Two hypotheses died here. Both were mine, and both were plausible before measurement.

---

## Test E — does the fitted face's boundary trace the mesh boundary?

**Hypothesis:** Body328-1's blamed regions are the *gentle* ones (13.1° vs 44.8° healthy). That is
the signature of a fitted face that does not match the mesh it came from, rather than a failure at a
sharp edge. So the boundary itself would be the bug.

**Measured on all 104 analytic regions** (fitted geometry only — no sewing, no OCCT faces built):

| check | result |
|---|---|
| analytic regions measured | 104 |
| surface/loop construction failures | **0** |
| regions whose boundary loop **folds on itself** | **0** |
| worst boundary round-trip trace error | **0.00696 mm = 1.9× tol** |
| regions whose own fit exceeds tolerance | **2** (region 24 at 1.86×, region 12 at 1.04×) |

The `traceMax` column and the `dev` column are **identical on every region**. That is a meaningful
cross-check, not a coincidence: the round-trip error of a boundary vertex projected onto the fitted
surface and back equals that vertex's own fit deviation. It means the boundary genuinely traces the
mesh — there is no separate boundary error to find.

**Verdict: refuted.** No folded loops, no boundary displacement, 102 of 104 regions fit inside
tolerance. The boundary is not the bug.

---

## Test F — does rejecting the 2 over-tolerance regions close the body?

**Hypothesis:** one bad face poisons the whole sew. Two regions fit beyond tolerance on a 104-region
part; reject those two to facets and the remaining 102 should sew.

Two builds over the same face set, real pipeline stages, `SewRobust` with unify on:

| build | faces fed | free edges | valid |
|---|---|---|---|
| **A. baseline** (all regions analytic) | 6,078 | **231** | False |
| **B. reject > tol** (2 regions → facets) | 6,179 | **213** | False |

**7.8 % reduction. Not closed.**

**Verdict: refuted.** Rejecting the over-tolerance regions buys almost nothing. The hypothesis that a
couple of bad faces poison the sewn body is wrong.

### Control: clamp_body0 behaves the same way

| build | analytic regions | over tolerance | free edges before | after | reduction |
|---|---|---|---|---|---|
| clamp_body0 | 639 | 3 (1.08×, 1.04×, 1.27×) | 544 | 542 | **0.4 %** |

Same answer on both parts, so this is not a Body328-1 quirk.

---

## A flaw in my own attribution, recorded

The first run of Test F reported **"blamed regions = 2"** for Body328-1, where Test C had found
**20**. That gap was mine, not the geometry's:

- Test F passed `unify: false` while the pipeline passes `unify: !closedFaces` (on). Re-running with
  `unify: true` produced **identical numbers** — 231 → 213 free edges, 7.8 %, `blamedRegions=2`,
  `valid=False` in both states. So the unify flag is not what makes the counts thin; the mapping is.
- The real problem: my sewn-face → built-face mapping uses nearest face centroid, and after
  `UnifySameDomain` rebuilds faces that mapping silently fails. Instrumenting it showed
  **130 of the 231 free-edge face references had no built partner.**

So the region counts in Test F are **unreliable** and should not be quoted. The **free-edge counts
(231 → 213, 544 → 542) are reliable**, because they are measured directly from the sewn shape and do
not depend on that mapping. This is the second time an attribution step in one of my probes has
produced a confident wrong number; the rule that keeps paying is "measure the effect directly, do not
measure it through a mapping you have not validated."

---

## Where this leaves the investigation

Six mechanisms are now ruled out for Body328-1:

| # | mechanism | ruled out by |
|---|---|---|
| 1 | mesh resolution | Test A (decimate to 2,000 tris: delivered still 0.0 %) |
| 2 | mesh defects (holes, non-manifold) | census (0 boundary, 0 non-manifold edges) |
| 3 | corner sharpness | Test C (blamed regions are the *gentle* ones) |
| 4 | fit tolerance | Test D (0.0 % across 1×–8×, cost 9.8×) |
| 5 | boundary trace / folded loops | Test E (0 folded, worst trace 1.9× tol) |
| 6 | a few over-tolerance faces poisoning the sew | Test F (231 → 213, 7.8 %) |

The pattern across all six is consistent and worth naming: **nothing local to a region or a pair of
regions explains this part.** Every hypothesis that tries to blame a small number of bad faces
returns a small number. What is left is a property of the *assembly* of 104 analytic faces plus
~5,974 facets — that is, the sewing as a whole, or the sheer number of distinct seam curves OCCT has
to pair at a 1/5,000 tolerance.

**Recommendation: stop diagnosing Body328-1 and Body18-5 by hypothesis.** Six refuted hypotheses is
the point at which a different kind of evidence should be gathered, not a seventh theory. Concretely,
the option that has never been tried on these parts is the architectural one from the original
brainstorm: **fit-then-trim (option D)** — intersect the fitted surfaces mathematically and trim each
face to the true intersection, instead of sewing 104 trimmed faces to 5,974 facets and hoping the
edges pair. That removes the seam rather than closing it, so it is the first approach that is not
sensitive to any of the six mechanisms above.

That is a real project, not an experiment. It should be scoped as its own phase, and it should carry a
runtime gate because the same slope was measured in Test D: cost grows sharply as the tolerance and
the face count grow.

**The honest alternative** is to accept these two parts as faceted-only, document them, and spend the
effort on the parts that already work. `delivered_coverage` now reports 0.0 % on them truthfully,
which is the outcome the earlier honesty work was for.

---

## Bottom line

| question | answer |
|---|---|
| Is the fitted boundary the bug? | **No** — 0 folded loops, worst trace 1.9× tol, 102/104 within tolerance |
| Do 2 over-tolerance faces poison the body? | **No** — 231 → 213 free edges, 7.8 % |
| Is that clamp-specific? | **No** — clamp showed the same 0.4 % |
| How many mechanisms are ruled out for Body328-1? | **Six** |
| What should happen next? | **Stop theorising.** Either scope fit-then-trim as a phase, or accept these parts as faceted and document them. |
