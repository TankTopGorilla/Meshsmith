# Consultant briefing — Meshsmith analytic conversion

**Audience:** an external AI consultant asked to set direction.
**Purpose:** everything measured about this converter, what has been ruled out, and the one change
the evidence points at first. No prior context assumed.

**Date:** 2026-11-21 · **Tree:** `master` @ `3da8743`, suite Core 186 / App 159, all green
**Stack:** C# / .NET 8 / WPF, OCCT 7.9 via `Occt.NET`, Windows.

---

## 1. The product and its one real metric

Meshsmith turns a mesh (STL / GLB / glTF / FBX) into a STEP or IGES file. The goal is not a faceted
solid — any converter does that — but **editable analytic CAD surfaces**: planes, cylinders, cones,
tori and spheres that a machinist can dimension and re-model.

Two numbers matter, and they are different:

- **`coverage`** — share of the mesh the classifier *recognised* as an analytic primitive. This is
  a statement about recognition and it can flatter.
- **`delivered_coverage`** — share of the surface that actually reached the file *as analytic
  geometry* rather than facets. This is the honest one. `coverage = 97.6 %` with
  `delivered = 0.0 %` is a real, common outcome.

Every claim below is measured on this machine by running the CLI or a committed probe. Where
something is not measured it says so.

---

## 2. Current measured state

### 2.1 The corpus

1,707 STL parts in a real shop corpus. All of them were classified — the recognition path
(`StlReader` → `MeshWelder` → `PrimitiveClassifier` → adjacency graph) touches no OCCT type, so it
is parallel-safe and the entire corpus classifies in **32 seconds**.

| area coverage (recognition ceiling) | parts | share |
|---|---|---|
| **< 60 %** | **810** | **47.5 %** |
| 60–80 % | 398 | 23.3 % |
| ≥ 80 % | 499 | 29.2 % |

p10 = 0.131 · p25 = 0.279 · **p50 = 0.627** · p75 = 0.846 · p90 = 0.965 · **mean = 0.565**

**Half the corpus recognisably cannot reach 60 % of its own surface.** That is the dominant fact in
this document.

### 2.2 Recognition failure and fragmentation are the same failure

Isolation = share of analytic regions with 0 or 1 analytic neighbour (an island cannot bound a face).

| coverage band | n | isolation p50 | p90 |
|---|---|---|---|
| < 60 % | 802 | **0.667** | 1.000 |
| 60–80 % | 398 | 0.250 | 1.000 |
| ≥ 80 % | 474 | **0.136** | 1.000 |

Monotonic. Recognise less surface and the faces that remain stop touching each other. p90 is 1.000
in every band, so even high coverage does not guarantee a connected graph.

### 2.3 Delivery on the high-coverage third

25 real parts (400–3,000 triangles, median coverage 99.4 %, median 11 nodes):

| outcome | parts |
|---|---|
| `delivered` == `coverage` | **14 / 25** |
| collapsed to `delivered` = 0 % | **8 / 25** |
| intermediate | 3 / 25 |

Median coverage **97.6 %**, median delivered **33.6 %**, **mean loss 34.5 points**.

### 2.4 Two distinct collapse mechanisms, both diagnosed

**(a) Mixed-boundary sewing** — `Body11` ×6. 97.6 % recognised; the sewn body leaves **76 free
edges**; an all-or-nothing fallback replaces every analytic face with facets.

**(b) Broken input** — `Body35` ×2. 10 **non-manifold** edges in the mesh. Repair runs, the sew
still fails, `valid=False`. No sewing change fixes this; it needs input triage.

---

## 3. What has already been tried and what it measured

This is the most valuable section: it is a list of things **not to re-attempt**.

| method | expected | measured result |
|---|---|---|
| **Primitive fitting** (shipped) | most mechanical faces are flat/round | works on clean parts: 100 % delivered on fixtures. Plane ceiling **38.8 %** on a car-class mesh even at 25 mm tolerance |
| **Global NURBS fit** | one smooth surface per part | p95 deviation **34.7 mm = 70× tolerance** |
| **Patch-based NURBS** | fixing the global fit would reach tolerance | median p95 **15.6 mm = 31× tolerance** |
| **Blender remesh pre-pass** | merge coplanar triangles, cleaner recognition | metric gets **worse monotonically**; area in ≥16-triangle patches drops 34.8 % → 15.0 % |
| **Tolerance relaxation** | looser fit helps gentle regions | **0.0 % delivered at 1×, 2×, 4×, 8×**; runtime **×9.8** |
| **Sew-tolerance relaxation** | close residual gaps | identical output at 1×–16×. The seam is topological, not sub-tolerance |
| **Decimation to 2,000 triangles** | fewer triangles, cleaner recognition | delivered stays **0.0 %** |
| **RAG fit-extend-intersect** (this month) | build faces from exact surface intersections | mechanism proven (§4) but **0 % delivered improvement** on every part tested |

### 3.1 The RAG experiment, and why it failed

The idea: build each face from the exact intersection of its neighbours' fitted surfaces
(`GeomAPI_IntSS`) rather than tracing the mesh boundary, so seams are coincident by construction and
the body sews at **1e-7** instead of 1e-3.

**It works geometrically and fails operationally:**

- A body of pure exact-intersection faces sews **closed at 1e-7** with `FreeEdges == 0`, band area
  `1256.6371` vs exact `1256.637061`, volume `12566.3706` vs exact `12566.370614`. Proven by tests.
- On real parts it assembles almost nothing: `clamp_body0` had 206 analytic regions of which **56 had
  no analytic neighbour at all** and 75 had exactly one. It assembled **2 of 35** regions on
  `Body11` — the very part it was designed for — and the body failed at the **identical 76 free
  edges**.
- Its corpus-addressable set is coverage ≥ 80 % **and** isolation < 0.5 = **278 / 1,707 = 16.3 %**,
  and it does not work on the first real member of that set tested.

It ships disabled behind `--rag`. Full detail: `docs/rag-attempt-postmortem.md`.

**Conclusion: assembly cannot raise a ceiling recognition set.** That is now measured, not argued.

---

## 4. What is proven to work

Worth stating so the consultant does not assume everything is broken:

- **Clean primitives convert perfectly.** Every fixture with a genuine primitive reaches **100 %
  delivered coverage** at 1× tolerance.
- **Two real shop parts** deliver 74.1 % and 57.3 %.
- **Face construction from exact intersections works** (above) — the failure is coverage of
  *material*, not correctness of *geometry*.
- **The tight sew is achievable** when a body is entirely analytic: 1e-7, zero free edges, exact
  volume.

---

## 5. The decisive measurement the direction should be built on

`Body11-1.STL` (992 triangles, 59 regions, 97.58 % recognised area) — the canonical mixed-boundary
failure, instrumented end to end:

```
analytic faces built = 35        (no construction failures)
sew at tol 0.01177   = 76 free edges, 1 shell, valid = False
blamed regions       = 18 / 59   (30.5 %)
                        |
salvage the blamed regions (facet them, keep the other 41 analytic)
                        v
sew again            = 48 free edges  (76 -> 48, -37 %)
analytic triangles that would survive = 720 / 992 = 72.6 %
pipeline verdict     = REJECTED, because it demands valid AND free == 0
```

**And the free-edge count is tolerance-invariant:**

| sew tolerance | free edges | shells | valid |
|---|---|---|---|
| 0.0010 | 168 | 14 | False |
| 0.0100 | 128 | 1 | False |
| 0.0500 | 76 | 1 | False |
| 0.1000 | 76 | 1 | False |
| 0.2000 | 76 | 1 | False |

Doubling the tolerance 20× stops helping at 76. **The residual is topological, not a gap.** Chasing
tolerance is already documented as a losing strategy in this repo and this re-confirms it.

### The finding

**72.6 % of this part's surface is analytic, constructible, and thrown away by one policy:**

```csharp
// src/Meshsmith.Core/Pipeline/ConversionPipeline.cs:396
if (attempt.IsValid && attempt.FreeEdges == 0)   // <- all-or-nothing
```

The salvage already exists and already improves things (76 → 48 free edges). It is rejected because
it is still held to the standard of a *perfect closed solid*, and the alternative — exact facets —
is treated as strictly better than a body that is 72.6 % editable. For this product's stated purpose
that trade is wrong: a file the user can dimension 72 % of is worth far more than one they can
dimension none of.

---

## 6. Recommended direction (in the order the evidence supports)

### Priority 1 — Admit partial analytic output instead of discarding it

**What:** when salvage reduces free edges but does not reach zero, **write the salvaged body anyway**
and report it honestly (`delivered_coverage`, `free_edges`, a warning naming the count). Do not
silently fall back to all-faceted.

**Why this first:** it is the cheapest change in the document (one policy decision plus a report
field), it needs no new geometry, and it converts the largest measured loss in the corpus — 8 of 25
high-coverage parts going 97.6 % → 0 %.

**What must be solved with it:** an open shell is not a valid solid, and some CAD readers reject an
open body. So this needs a decision on output shape: an open `TopoDS_Shell` in the STEP, a compound
of the closed analytic sub-bodies plus facets, or multi-shell. **This is the open question for the
consultant.**

**Falsifiable prediction:** on the 25-part sample, `delivered` should rise from median 33.6 % toward
the ~70 % that salvage preserves, with no change to `valid` semantics for bodies that already close.

### Priority 2 — Per-cluster (not per-region) salvage

The current attribution blames 18 of 59 regions and facets all of them. Blaming is by free-edge
endpoint proximity, so a single bad seam blames both neighbours and cascades. Clustering the *blamed
set* — keep an analytic region if it shares no edge with a free edge, facet only the boundary layer —
should preserve more than 72.6 %. **Measure before building**: recompute `Body11` with cluster-level
attribution and report the free-edge count and surviving area.

### Priority 3 — Recognition on the sub-60 % half (810 parts)

This is the biggest prize and the hardest. Two sub-problems the data separates:

- **Fillets/blends not captured.** The isolation curve (§2.2) is consistent with unrecognised blends
  leaving a facet strip between two otherwise-analytic faces. **First step is a count, not an
  algorithm:** on the 810 low-coverage parts, how many island pairs are separated only by a narrow
  facet band? If it is most of them, fillet capture/bridging is the intervention. If not, the
  problem is elsewhere and bridging would be wasted work.
- **Region growing stops early.** Largest region is 228 triangles at p50 and only 93 of 1,707 parts
  have no region ≥ 16 triangles, so the recogniser is not merely finding crumbs — it stops. Why it
  stops on a given part is not yet diagnosed.

### Priority 4 — Input triage

`Body35`: 10 non-manifold edges. Detect and say so explicitly rather than reporting a generic sew
failure. Small, independent, and it stops a whole class of confusing output.

### Do not

- Do not raise the tolerance (measured: no effect past 76 free edges, and ×9.8 cost elsewhere).
- Do not re-run RAG as a general fix (§3.1).
- Do not pursue NURBS fitting for organic meshes: three unrelated methods fail together because the
  surface samples are not in the mesh (`p95 34.7 mm` = 70× tolerance).

---

## 7. What the consultant is being asked for

1. **A decision on Priority 1's output shape.** Is an open analytic shell with honest reporting
   acceptable product output, or must the file always be a closed solid? If the latter, the
   alternative is a compound of closed sub-bodies — which changes the metric from "surface coverage"
   to "closed bodies covered". This is a product decision, not a geometry one, and it gates
   everything else.
2. **A judgement on Priority 2 vs Priority 3 ordering** given that Priority 2 is cheap but bounded
   (§5 is one part) and Priority 3 is expensive but affects 47.5 % of the corpus.
3. **A critique of the measurement basis.** Everything here rests on area coverage, isolation ratio
   and `delivered_coverage`. If a better-defined success metric exists for "editable CAD output",
   say so — several past efforts optimised a number that read well and shipped nothing.

---

## 8. Where the evidence lives

| file | contents |
|---|---|
| `docs/quality-research-report.md` | every quality method tried, with measured results |
| `docs/rag-attempt-postmortem.md` | the RAG programme: 19 commits, 7 falsified assumptions, verdict |
| `docs/rag-fit-extend-intersect-findings.md` | 16 measured facts about the OCCT binding (traps included) |
| `docs/corpus-sweep-recognition-ceiling.md` | the 1,707-part sweep and the 25-part delivery sample |
| `docs/corpus-sweep-pass1.tsv` | the raw per-part data (1,707 rows) |
| `docs/corpus-sweep-pass2-highcoverage.csv` | the 25-part delivered-coverage sample |
| `tools/sweep/RecognitionSweep.cs` | pass 1 — classifies a corpus in seconds, no OCCT |
| `tools/rag-sweep-pass2.py` | pass 2 — drives the real CLI and parses `faces=` |

**Reproduce the key number:**

```bash
dotnet build -c Release tools/sweep/RecognitionSweep.csproj
tools/sweep/bin/Release/net8.0-windows7.0/RecognitionSweep.exe "<corpus-dir>" out.tsv
python tools/rag-sweep-pass2.py <paths.txt> out.csv --timeout 120
```

---

## 9. Honest limits of this briefing

- §2.3's 25 parts are **biased to the high-coverage third** deliberately. The corpus-wide
  `delivered_coverage` distribution was not measured; pass 2 on all 1,707 parts would take hours.
- §5 is **one part**, chosen because it is a clean example of the mixed-boundary failure. The 8-of-25
  count in §2.3 is the evidence that it generalises; the 72.6 % figure is Body11-specific.
- Recognition **area** coverage (this document) and the CLI's `coverage=` (triangle-based) agree in
  direction on every part sampled but are not the same number.
- The corpus had to be copied to scratch before sweeping — the process could not enumerate the
  original directory (`UnauthorizedAccessException`) although a shell could read it. Not a product
  defect; recorded so a re-run is not confused by it.
