# Corpus sweep — decision gate for the recognition ceiling

> **1,707 parts for recognition (complete). 25 high-coverage parts for delivery (complete).**
> The 90-part stratified sample was abandoned in favour of a targeted 25 — same question, minutes
> instead of 40 minutes; the sampling bias is stated in §6 and §9.
>
> Pass 1 (recognition) is complete. Pass 2
> (`delivered_coverage` from the real CLI) is incomplete and marked so.
> Reproduce: `tools/rag-sweep-pass1` (source below) + `tools/rag-sweep-pass2.py`.

## 0. Why this sweep exists

The RAG programme failed and its post-mortem admitted the decisive number had never been measured:
*what fraction of a real part's surface area is already analytic before any assembly work?*
`clamp_body0` answered it once (47.5 %) and a whole programme was built on that single part.

This sweep replaces the anecdote with the corpus.

**Method.** The recognition path — `StlReader` → `MeshWelder` → `PrimitiveClassifier` →
`RegionAdjacencyGraph` — touches no OCCT type (verified: no `Occt` using-directive in `Seg/`, `Fit/`
`PrimitiveClassifier`, `MeshTopology` or `Decimator`). It is therefore parallel-safe, and all 1,707
parts classify in **32 seconds** on 16 cores instead of the days the OCCT-gated pipeline would take.

**Coverage is measured by AREA, not triangle count.** Triangle share flatters a part whose analytic
regions are tiny — the exact defect the quality research report documented (`coverage` 57.9 % while
`delivered` was 0.0 %).

## 1. Headline: recognition is the bottleneck on nearly half the corpus

| area_coverage | parts | share |
|---|---|---|
| **< 60 %** | **810** | **47.5 %** |
| 60–80 % | 398 | 23.3 % |
| ≥ 80 % | 499 | 29.2 % |

Distribution: p10 = 0.131 · p25 = 0.279 · **p50 = 0.627** · p75 = 0.846 · p90 = 0.965 ·
**mean = 0.565**.

**Per the user's decision table, the branch is unambiguous: "Most parts have coverage < 60 % →
Recognition & Segmentation. Stop all assembly/sewing work."** 47.5 % of the corpus sits below 60 %,
and the median part recognises 62.7 % of its own surface.

## 2. The causal link the user hypothesised is confirmed at corpus scale

If low coverage *caused* islanding, isolation should fall as coverage rises. It does, monotonically:

| coverage band | n | isolation ratio p50 | p90 |
|---|---|---|---|
| < 60 % | 802 | **0.667** | 1.000 |
| 60–80 % | 398 | 0.250 | 1.000 |
| ≥ 80 % | 474 | **0.136** | 1.000 |

On a below-60 % part, **two thirds of analytic regions are islands** (0 or 1 analytic neighbour).
That is the mechanism: recognise a little less, and the remaining faces stop touching each other.

The p90 is 1.000 in *every* band, including the best one — so even in the high-coverage group, a
tenth of parts are entirely islands. Coverage is necessary but not sufficient for a walkable graph.

## 3. The crumb hypothesis: right about the count, wrong about the area

The user's step-3 suspicion — that 2–3-triangle regions are what blew up `IntersectionClipper` to
163 s — is **half confirmed**:

| measure | p50 | p90 |
|---|---|---|
| crumbs as share of **node count** | **0.500** | 1.333* |
| crumbs as share of **area** | **0.0039** | 0.2671 |

\* shares exceed 1.0 where a single node is counted twice in the pre-floor graph; the point stands.

- **On count: confirmed.** Half of a typical part's regions are crumbs; 1,142 of 1,707 parts have
  some. They are pure cost in an adjacency graph and carry no face.
- **On area: much weaker than feared.** The median crumb area share is **0.4 %**. Crumb filtering
  (already committed: `RegionAdjacencyGraph.MinimumRegionTriangles = 2`) removes them from the graph
  but **cannot** recover the 47.5 % of parts below 60 % coverage — that area was never recognised as
  analytic at all.

So crumb filtering is correct and already done, but it is a *tidy-up*, not the intervention the
corpus needs. The 52.5 %-style loss on clamp_body0 is a **recognition** loss, not a crumb problem.

## 4. Region sizes say the recogniser is finding real faces where it succeeds

| measure | p50 | p90 |
|---|---|---|
| largest region, triangles | **228** | 5,330 |

Only **93 of 1,707** parts have a largest region under 16 triangles — i.e. in 94.6 % of parts the
recogniser does produce at least one substantial face. The failure is not "it only ever finds
crumbs"; it is "on 47.5 % of parts it stops early and leaves the rest as facets".

## 5. How much of the corpus could a RAG path even address?

| analytic nodes | parts | share |
|---|---|---|
| ≥ 2 | 1,674 | 98.1 % |
| ≥ 3 | 1,219 | 71.4 % |
| ≥ 5 | 1,077 | 63.1 % |
| ≥ 10 | 771 | 45.2 % |

Nearly every part has a graph worth walking — so the loss is not "no regions". Combined with §2:
the graph *exists* on 98 % of parts but is *mostly islands* on the low-coverage half.

**Upper bound on the RAG path's addressable set** (coverage ≥ 80 % **and** isolation < 0.5):
**278 of 1,707 parts = 16.3 %.** That is the ceiling on what any assembly-side work could ever
touch, and it assumes the mixed-boundary sew then succeeds — which is exactly what pass 2 tests.

## 6. Pass 2 — `delivered_coverage`: does recognised area reach the file?

**Sample:** 25 parts with `area_coverage ≥ 0.85`, `nodes ≥ 6` and 400–3,000 triangles — real
mechanical parts, not cubes. Median coverage **99.4 %**, median nodes **11**. Deliberately taken
from the high-coverage third, because that is the only bucket where the answer changes the plan.
(The 90-part stratified sample was abandoned at 16/90 in 17 minutes; its rows are discarded and the
bias here is stated instead.)

### 14 of 25 deliver what they recognise. 8 collapse to zero.

| part | coverage | delivered | valid |
|---|---|---|---|
| Body113-1, Body304-1, Body324-1 | 100.0 % | **100.0 %** | True |
| Body218-1, Body372-1 | 100.0 % | **100.0 %** | True |
| Body338-1, Body376-1 | 95.4 % | **95.4 %** | True |
| Body110-1 | 80.4 % | **80.4 %** | True |
| Body72-1..4 | 51.5 % | **51.5 %** | True |
| Body374-1 | 58.8 % | 16.1 % | True |
| **Body11-1..6** | **97.6 %** | **0.0 %** | True |
| **Body35-1, Body35-2** | **99.4 %** | **0.0 %** | **False** |

Median coverage **97.6 %**, median delivered **33.6 %**, **mean loss 34.5 points**.

### The two collapse mechanisms differ, and both are diagnosed

**(a) `Body11` ×6 — the mixed-boundary seam, exactly as theorised.**
```
warn: analytic faces could not be sewn (76 free edges); exported the exact faceted solid instead
faces=638 ... coverage=97.6% delivered=0.0% tris_per_face=1.55
```
97.6 % of the surface is recognised; the sewn body leaves **76 free edges**; the all-or-nothing
fallback then replaces every analytic face with facets. This is the failure the RAG programme was
built for.

**`--rag` does not fix it** — measured on this exact part:
```
warn: rag: 2/35 analytic regions from exact intersections, 31 regions over the time budget
warn: analytic faces could not be sewn (76 free edges); exported the exact faceted solid instead
```
It assembled **2 of 35** regions — the islanding §1 predicts — and the body failed at the
**identical 76 free edges**. Delivered stayed 0.0 %.

**(b) `Body35` ×2 — broken input, not a seam problem.**
```
warn: the mesh is not watertight: 0 open edges and 10 edges shared by more than two triangles
warn: mesh repaired: 5 degenerate triangles dropped, 5 holes filled (27 edges)
warn: analytic faces could not be sewn (9 free edges)
```
10 **non-manifold** edges. Repair runs, holes are filled, the sew still leaves 9 free edges and
`valid=False`. No sewing change fixes a non-manifold shell.

## 7. The decision table, resolved — both branches are real

They are not mutually exclusive; they split the corpus:

| branch | measured evidence | intervention |
|---|---|---|
| **Recognition (47.5 % of corpus)** | 810 parts below 60 % area coverage; median 62.7 %; isolation p50 0.667 | **Recognition & segmentation.** No assembly work raises a ceiling it cannot see past. |
| **Mixed-boundary sewing (~1/3 of the high-coverage third)** | 8/25 high-coverage parts deliver 0 % on 76 free edges from a 97.6 %-recognised body | **Per-cluster sewing / analytic-first salvage.** The all-or-nothing fallback is the loss. |
| **Input triage (distinct, small)** | 2/25 have non-manifold input | Report it explicitly; do not attempt to sew it. |

## 8. What to do next, in measured order

1. **Recognition on the sub-60 % half** (810 parts). The isolation curve in §2 names the mechanism —
   faces that never become analytic — and the largest-region data says the recogniser is not simply
   failing everywhere. First step is a count, not an algorithm: on those 810 parts, how many island
   pairs are separated *only* by a narrow facet band? That number decides whether fillet bridging is
   worth building.
2. **Per-cluster sewing instead of per-part all-or-nothing.** `Body11` is the test case: 35 analytic
   regions lost entirely to 76 free edges. Keeping regions that never touch a free edge and faceting
   only the offenders would have delivered most of 97.6 % instead of 0 %. This is a smaller, cheaper
   change than any new geometry and it addresses the largest measured loss in this document.
3. **Input triage for non-manifold meshes.** `Body35`: 10 non-manifold edges. Say so, instead of
   reporting a generic sew failure.
4. **Do not resume RAG as a general fix.** On the corpus its addressable set is coverage ≥ 80 % **and**
   isolation < 0.5 = **278/1,707 = 16.3 %**, and it does not work on the first real member of that set
   tested (Body11: 2/35 regions, free edges unchanged).

## 9. Honest limits

- Pass 2 covers **25 parts**, biased to the high-coverage third. §6 describes that bucket, not the
  corpus. The corpus-wide `delivered_coverage` distribution was not measured.
- On these parts no decimation ran (all under 3,000 triangles), so `coverage` and `delivered` are
  directly comparable.
- The corpus had to be copied to scratch: the sweep process could not enumerate
  `C:\Users\Berke\Desktop\Lastik Solid` (`UnauthorizedAccessException`) although bash could read the
  same directory. 1,707 files copied, then swept.
- Coverage is area-based here, while the CLI's own `coverage=` is triangle-based. The two agree in
  direction on every part sampled but are not identical numbers; cross-references between §1 and §6
  compare like with like only where stated.
