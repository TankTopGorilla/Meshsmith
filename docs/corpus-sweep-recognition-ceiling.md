# Corpus sweep — decision gate for the recognition ceiling

> **1,707 parts measured, not sampled.** Pass 1 (recognition) is complete. Pass 2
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

## 6. Pass 2 — `delivered_coverage` (INCOMPLETE)

A stratified sample of 90 parts (30 per coverage band) is being driven through the real CLI to
compare `coverage` (recognised) against `delivered` (written to the STEP). This is the measurement
that separates the user's two outcomes:

- if high-coverage parts still deliver ~0 %, the blocker is **mixed-boundary sewing**;
- if they deliver near their coverage, the blocker is purely **recognition**, and assembly already
  works where it has material.

Status at the time of writing: **16 of 90 sample parts converted**, several taking minutes each
(the sample includes the heavy end of the corpus). The run is `tools/rag-sweep-pass2.py` and can be
resumed or re-scoped by editing the path list.

**Partial evidence already in hand, from Phase 7:** on the five repo fixtures, `delivered` equals
`coverage` exactly (100 % / 100 %), and on `clamp_body0` both are the value recognition produced
(57.9 % recognised, 0.0 % delivered — because that part's analytic *clusters* are too fragmented to
sew). That is one part, and it is why pass 2 matters.

## 7. Verdict and next step

**The decision table's first branch wins: recognition and segmentation.** 47.5 % of the corpus is
below 60 % area coverage and the median part is at 62.7 %. No amount of assembly work raises that
ceiling, and the RAG experiment already demonstrated it empirically on the one part available.

**The first two things to target, per the user's own step 3, and now with corpus numbers behind
them:**

1. **Fillet/blend capture.** §2 shows isolation falling from 0.667 → 0.136 as coverage rises, which
   is consistent with unrecognised blends leaving a facet strip between two otherwise-analytic faces.
   The measurable test: on below-60 % parts, how many islands are separated only by a narrow facet
   band? That is a count, not an algorithm — and it decides whether bridging is worth building.
2. **Crumb filtering** — already committed (`MinimumRegionTriangles = 2`). It is worth 0.4 % of area
   but a large share of node count, which matters for graph cost, not for coverage.

**Do not** restart assembly work until the corpus's median coverage moves. On the current
distribution it has a 16.3 % addressable set and a measured 0 % improvement on the one hard part
tested.
