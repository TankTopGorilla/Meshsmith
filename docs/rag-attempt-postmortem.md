# RAG fit-extend-intersect — attempt post-mortem

**Verdict: FAILED as a quality programme.** The mechanism was built, proven, and delivered
**zero improvement in delivered coverage on every part tested.** It ships disabled.

**Date:** 2026-11-21 · **Tree:** `f2c8b60` → `eaa2056` (clean) · **Suite:** Core 162 → 186, App 159 → 159
— **Core 186/186 and App 159/159, both green, verified by a full `dotnet test Meshsmith.slnx` on the
final tree.** No pre-existing test was modified, skipped or deleted; the App suite's unchanged count
is the evidence that nothing outside `Meshsmith.Core` moved.
**Scale:** 19 commits, 2,494 lines added / 8 removed across 23 files, 7 phases, 24 new tests in
7 new test files, every phase mutation-gated.

This document exists to be handed to a larger model. It records what was attempted, what the
measurements actually said, which of the *plan's own assumptions* turned out to be false, and what
is still genuinely open. It deliberately does not soften the result.

---

## 1. What was attempted

Turn mesh regions into exact B-Rep faces by **intersecting fitted analytic surfaces**, instead of
tracing the mesh boundary:

```
Region Adjacency Graph  →  GeomAPI_IntSS on neighbouring pairs  →  clip the curve to both regions
  →  chain clipped arcs into UV loops  →  FaceBuilder trims  →  sew at 1e-7 instead of 1e-3
```

The premise (from `docs/quality-research-report.md` §4, lever 2): the *sewing* failure on real shop
parts is caused by a fitted surface meeting exact facets under a tight tolerance. Remove the mesh
boundary from the face entirely, and the seam closes by construction.

**The premise about sewing is correct. The conclusion that it would raise coverage is not.**

---

## 2. Headline result: delivered coverage did not move

Measured with the built CLI, five fixtures, base vs `--rag`:

| part | faces | valid | volume | deviation | **delivered** | time |
|---|---|---|---|---|---|---|
| washer — base | 4 | True | 25132.461 | 0.002257 | **100.0 %** | 1.78 s |
| washer — `--rag` | 4 | True | 25132.321 | **0.002006** | **100.0 %** | 1.06 s |
| clamp_body0 — base | 3788 | True | 5694.257 | 0.015130 | **0.0 %** | 41.65 s |
| clamp_body0 — `--rag` | 3788 | True | 5694.257 | 0.015130 | **0.0 %** | **57.19 s** |
| cylinder — base | 3 | True | 37698.691 | 0.001506 | **100.0 %** | 0.76 s |
| cylinder — `--rag` | 3 | True | 37698.481 | **0.001339** | **100.0 %** | 0.83 s |
| cone — base | 3 | True | 27226.897 | 0.002259 | **100.0 %** | 1.88 s |
| cone — `--rag` | 3 | True | 27226.927 | 0.002259 | **100.0 %** | 1.93 s |
| cube_10 — base | 6 | True | 1000.000 | 0.000000 | **100.0 %** | 0.58 s |
| cube_10 — `--rag` | 6 | True | 1000.000 | 0.000000 | **100.0 %** | **6.53 s** |

**`delivered` is identical in every row.** The column that the entire programme existed to move did
not move once. Cost went up where the path engaged at all (cube **×11.3**, clamp **×1.37**).

---

## 3. Why it failed — two independent reasons, both measured

### 3.1 Recognition is the ceiling, and assembly cannot lift it

`clamp_body0` reaches only **47.5 %** of its surface area as analytic regions **before the RAG pass
runs** (206 nodes / 144 edges at the crumb floor). The other 52.5 % is a single faceted region the
classifier had already abandoned.

A face-assembly stage operates on the 47.5 %. It has no access to the rest. So the best conceivable
outcome is 47.5 %, and the baseline already delivers 0 % — meaning the ceiling is real but the
feature cannot approach it either, because of §3.2.

### 3.2 Most regions have nothing to intersect with

Measured degree distribution of `clamp_body0`'s RAG, and how many assembled:

| analytic neighbours | regions | assembled |
|---|---|---|
| **0** | **56** | **0** |
| 1 | 75 | 1 |
| 2 | 48 | 2 |
| 3 | 18 | 4 |
| 4 | 6 | 1 |
| 5+ | 3 | 3 |
| **total** | **206** | **11** |

**56 regions have no analytic neighbour at all** — their entire boundary is faceted or mesh
boundary, so there is nothing to intersect and the assembler correctly returns null. A further 75
have exactly one, which is not enough to bound a face.

The pass assembles **11 of 206** unbounded, and takes **163 s** to do it. Under the 5,000 ms budget
it assembles **1 of 206**. The slowest single region took **18.0 s**; ten regions of 2–3 triangles
took ~3 s each — the cost is in per-piece clipping against two `TriangleGrid`s, not in the
intersection itself.

So on the one real part available: the feature engages on 5 % of regions and produces a body that
does not close. The pipeline correctly detects this (the tight sew is keyed on *all* regions
assembling) and falls back — which is why delivered coverage is unchanged rather than worse.

---

## 4. What the programme DID prove (carry this forward)

These are positive results and should not be re-derived:

1. **The mechanism is sound.** `GeomAPI_IntSS` → clipped arcs → pcurved edges → trimmed face → a
   body that sews **closed at 1e-7** with `FreeEdges == 0`, band area **1256.6371** vs exact
   **1256.637061**, volume **12566.3706** vs exact **12566.370614**. Proven by `RagBodyTests`, with
   a mutation that reproduces the planning bug (936.637) and turns it red.
2. **Where it applies, the geometry is slightly better.** The washer's outer circle comes from an
   exact intersection (`29.999749`) rather than a mesh fit (`30.000000327`); deviation drops **11 %**
   on washer and cylinder.
3. **The tight sew works** when the body is entirely exact-intersection faces. 1e-7 is achievable;
   it is not achievable on a *mixed* body, which is what real parts produce.

---

## 5. Plan assumptions that turned out to be false — seven of them

**This is the most expensive section, and the most valuable to a next attempt.** Each was corrected
by compiling or running, not by reading.

| # | The plan asserted | Measured reality |
|---|---|---|
| 1 | `IntSS(cyl,cyl)` returns duplicates → dedupe is mandatory | 3 lines for 3 **distinct** loci; `x=+20` arrives as two half-arcs meeting end-to-end. No duplicates found in 268 multi-line pairs. |
| 2 | `Geom_Curve.IsClosed` is usable | **Systematic false negative** — `False` on a real circle whose ends are 4.9e-15 apart, including *every* cylinder×plane circle. |
| 3 | The `Geom2d_TrimmedCurve` wrapper carries the trim | **The numeric arguments carry it**; `MakeEdge(pcurve, surf, p1, p2)` re-trims and the wrapper is inert. Verified across 5 combinations. |
| 4 | `readonly` fields are assignable from a shared `Build` | **CS0191.** They are not. Fields must drop `readonly`. |
| 5 | A 5,000 ms budget will never fire | Fires on `clamp_body0`; the pass costs **163 s** unbounded. |
| 6 | `BRepLib.BuildCurves3d` with no tolerance is fine | Default overload **approximates** at **1.475e-6** — 15× looser than the 1e-7 sew. Made the gate unpassable until fixed. |
| 7 | Tight sew keyed on `AssembledRegions > 0` | Makes a part **worse** (0.75 → 0.00 delivered): a partial RAG body at 1e-7 yields 136 free edges and the whole part facets. Must key on *all* regions. |

**Two were cross-phase defects** that would have silently broken later work — #6 was a latent bug in
already-committed code, and #7 inverted the flag's own contract.

Additionally, **three of five mutation gates found a real defect in the tests**, not the code:

- A refine test bounded the arc from one side only, so an **unrefined** arc passed it.
- A band-area assertion was blind to a missing `BuildCurves3d` (area measured 628.318531 both ways).
- `Assert.Equal(expected, actual, 1)` in xunit is **decimal places**, not an absolute tolerance — a
  20× tighter gate than the comment claimed.

The lesson generalises: **a test written by the same mind that wrote the code certifies almost
nothing until a mutation proves it can fail.**

---

## 6. What is NOT disproven (do not over-read this failure)

- **The seam theory stands.** Tight-tolerance sewing of a *fully* analytic body does work. The
  failure is that real parts do not produce fully analytic bodies.
- **The mechanism was not given a fair part.** The three shop parts the research report names
  (`Body328-1`, `Body18-5`, `Ø200 wheel`) **do not exist as STLs on this machine** — only
  `.SLDPRT`. The negative result rests on `clamp_body0` plus a structural argument. A corpus with
  parts that are *mostly* analytic would be the fair test, and it was not run.
- **The 1,707-part corpus was never swept.** `C:\Users\Berke\Desktop\Lastik Solid` holds 1,707
  STLs; the Phase 7 gate named three parts that turned out to be absent, and no sweep was run.

---

## 7. What a larger model should do differently

Ordered by measured leverage, not by interest.

1. **Do not build assembly before measuring the recognition ceiling on the target corpus.** The
   single most important number — what fraction of a real part's area is *already* analytic before
   any of this work — was never measured across the 1,707 parts. It is one CLI run with
   `coverage=` and would have predicted this outcome in an hour. **Measure it first.**
2. **Sweep the corpus for parts where recognition already delivers > 80 %.** Those are the only
   parts this feature can help. If that subset is empty, the feature has no customer and the effort
   belongs in recognition instead.
3. **The 163 s cost must come down before anything else.** 11 of 206 regions is not a coverage
   failure, it is a throughput failure — the pass is too slow to attempt the regions it could
   handle. The cost is in `IntersectionClipper` (64 samples × 2 TriangleGrid distance queries per
   arc), not in `IntSS`.
4. **Keep the seven corrections in §5 as ground truth.** They are all one-line traps that cost a
   full phase each to find.
5. **Mutation-gate every phase, permanently.** It cost 5 minutes per phase and found 3 real test
   defects in 5 phases.

**Do not** re-run this programme unchanged on the same fixtures — it will produce the same table in
§2 and the same conclusion.

---

## 8. Repository state

`RagTrim` defaults to **false**; the path is reachable only via `--rag`. Nothing existing changed
behaviour: verified by driving five fixtures through the pre-change and post-change CLI with the
flag off — `faces=` lines identical, and STEP files differing only in the `FILE_NAME` timestamp
(SHA-256 identical with that line filtered).

**Final gate, run on `eaa2056`:** `dotnet test Meshsmith.slnx` →

```
Passed!  - Failed: 0, Passed: 159, Skipped: 0, Total: 159  - Meshsmith.App.Tests.dll
Passed!  - Failed: 0, Passed: 186, Skipped: 0, Total: 186  - Meshsmith.Core.Tests.dll
```

App is 159 before and after — the untouched project is the control that says the flag-off path
really did not change behaviour.

New code: `src/Meshsmith.Core/Rag/` (8 files, 1,307 lines), 24 tests across 7 test files, plus
`docs/rag-fit-extend-intersect-findings.md` (16 measured facts about the OCCT binding) and
`docs/rag-phase7-measurement.md`.

The findings doc is the reusable asset. The feature is not.
