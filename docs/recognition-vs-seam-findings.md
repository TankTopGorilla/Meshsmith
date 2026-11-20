# Can better geometry recognition make Meshsmith more accurate and faster?

**Short answer: it can make it more accurate. It cannot meaningfully make it faster — and the
thing that is actually costing both accuracy and speed is not recognition at all. It is that the
analytic body is thrown away *after* recognition has already succeeded.**

Measured on a 30-part stratified sample of the real shop corpus (5 size bands, 6 per band),
plus the repo's own fixtures. Probe: `docs/probes/stage_profile.py`.

---

## 1. Recognition is not the bottleneck. It is 0.5 % of the time.

The pipeline prints a per-stage timings line. Parsed across the sample:

| stage | median share | p90 share | total across sample |
|---|---|---|---|
| reading | 1.0 % | 1.6 % | 0.4 s |
| **recognising** | **1.8 %** | **3.5 %** | **0.9 s** |
| building | 13.8 % | 37.9 % | 7.7 s |
| **sewing** | **28.0 %** | **61.8 %** | **115.9 s** |
| writing | 6.1 % | 8.2 % | 9.3 s |
| verifying | 11.9 % | 21.1 % | 29.3 s |
| validating | 12.2 % | 51.9 % | 11.3 s |

`recognising` costs **0.02 s median**, **0.10 s maximum**, **0.9 s across all 26 converted parts**.
A perfect recognition stage that took zero seconds would save **0.5 %** of total time.

Make recognition *better* and it gets **slower**, not faster: more primitives (loft, sweep, extrusion),
more hypotheses, and RANSAC-style search all add work to the one stage that is currently free.

**This is not the intuitive answer, so here is the check.** ATLAS — the densest part that used to
crash the kernel — runs `recognising=0.06s` against `sewing=13.94s`. The ratio holds across the
whole sample. Recognition is 237× to 700× cheaper than the sewing stage on real parts.

---

## 2. The real defect: recognition succeeds, then the result is discarded

This is the finding that matters, and it is worth more than any recognition improvement.

| | count |
|---|---|
| parts converted | 26 / 30 |
| parts where the analytic body survived to the file | **10** |
| parts where it was **built and then thrown away** | **16** |

Concrete cases, all with a *successful* fit that never reached the file:

| part | triangles | fitted faces | reported coverage | shipped as |
|---|---|---|---|---|
| Body (12767t) | 12,767 | 12,765 | **94.2 %** | **12,765 faceted triangles** |
| Body (5684t) | 5,684 | 4,780 | 58.9 % | 5,684 faceted |
| Body217-6 | 1,512 | 1,116 | 76.5 % | 1,512 faceted — **4 free edges** |
| Ø200×10 wheel | 1,340 | 338 | 64.2 % | 1,340 faceted — **24 free edges** |
| Body (2384t) | 2,384 | 2,065 | 63.9 % | 2,384 faceted |

The 1116-face body failed to close on **four free edges** and lost all 1,116 analytic faces.

### The mechanism, in code

`ConversionPipeline.cs:304` — if the sewn analytic body is not valid, the *entire* analytic result is
replaced by the exact faceted solid:

```csharp
if (!sewed.IsValid && (!perBodyRebuilt || sewed.FreeEdges > 0))
{
    warnings.Add($"analytic faces could not be sewn ({sewed.FreeEdges} free edges); " +
                 "exported the exact faceted solid instead");
```

So one unclosed seam discards every fitted face in that body. **94.2 % coverage and 12,765 analytic
faces — replaced by 12,765 flat triangles.**

### Why the seams do not close

`solid` faces are fitted, then `SolidBuilder.SewRobust` runs four tolerance rungs (1×, 2×, 4×, 8×).
Where the analytic face meets the exact facets beside it, the two do not share an edge — this is the
same class of bug already documented in the issue log for `42daf37` ("the fitted faces and the exact
facets beside it did not meet"). It was fixed for the *whole-body* case; the per-region fallback still
exposes it.

**The seams are not a recognition problem.** Recognition found the surfaces. The seam is between a
*fitted* face and an *exact* facet — two representations that must share one topological edge.

---

## 3. It is also the performance problem — a double cost

Failing to close is not free; it is the most expensive path in the program.

| | median total | median sewing |
|---|---|---|
| parts that closed | **0.93 s** | **0.21 s** |
| parts that were discarded | **2.66 s** | **1.27 s** |

**164.7 s of the sample's 174.9 s wall clock (94.2 %) is spent on work that is thrown away.** The
program fits the whole part, sews it four times at widening tolerance, fails, and then builds all
12,765 faceted triangles anyway.

Sew time scales with face count at **ln-ln slope 1.04** (r = 0.845) — essentially linear, so the cost
is proportional to the faces produced. But a *failed* sew costs **1.24 s per 1k triangles** against
**0.53 s per 1k** for a successful one, because the four rungs all run.

### What this means for the 5-minute target

| requirement | measured | verdict |
|---|---|---|
| under 5 minutes | **26/26 converted parts**: p50 1.09 s, p90 13.02 s, max 68.13 s | **met for parts that convert** |
| under 5 minutes, failures included | 3 parts fail after 29–148 s; **1 part (1.19 M tris) hit the probe's 300 s cap** | **not met** |
| resolve 90 % of the model | *not* met — 16/26 discarded their analytic body | **this is the gap** |

Speed is not the problem *for parts that convert*. Accuracy-as-delivered is. And they have the same fix.

**Correction to the wall-clock figure I first reported.** The earlier "164.7 s of 174.9 s (94.2 %)"
counted only the **26 parts that converted**. The full 30-part sample is **707.0 s**, and the four
failures account for **532.1 s** of it. The honest breakdown:

| | seconds | share |
|---|---|---|
| shipped analytic geometry | **10.2 s** | 1.4 % |
| built then discarded | 164.7 s | 23.3 % |
| failed outright | 532.1 s | 75.3 % |

**98.6 % of all wall clock produces nothing that reaches the file.**

Two further facts: the three `rc=5` parts are not crashes — the CLI writes a **~20 MB STEP** and exits
0 with `artifact=mismatch` ("the imported body fails the solid check"), so `corpus-run.py`'s
`rc != 0` counts them as failures while the geometry is still delivered. And `rc` is not a reliable
success signal there; read `artifact=` instead.

### Second correction: the discard is NOT systematically expensive

I first claimed discarding the analytic body is what makes parts slow. That is **wrong on the
median** and I am retracting it. Fitting a cost model to the parts that *kept* their body
(`t = 0.008079 · tris^0.80`, r = 0.894) and comparing (`docs/probes/failure_cost.py`):

| verdict | n | median cost vs model |
|---|---|---|
| discarded its analytic body | 14 | **1.12×** |
| kept it | 8 | 1.02× |

The discard itself costs ~10 % extra, not 4×. What is real is a **scale problem**, visible only at the
top end of the sample:

| triangles | actual | predicted | over model |
|---|---|---|---|
| 1,512 | 2.62 s | 2.83 s | 0.93× |
| 5,684 | 45.99 s | 8.15 s | **5.64×** |
| 6,078 | 17.45 s | 8.60 s | 2.03× |
| 12,767 | 68.13 s | 15.58 s | **4.37×** |

Three parts carry almost all the excess. So the honest statement is: **speed is fine for small and
medium parts and degrades sharply above ~5 k triangles** — roughly `tris^0.8` until something else
takes over.

---

## 4. What actually improves both

Ordered by measured leverage. All three are seam/representation work, not recognition work.

**A. Make the fitted face share topology with the facet beside it.** Highest leverage by far, and
the tolerance sweep above narrows it to exactly one mechanism.
- **Primary: build the boundary from real mesh vertices.** `FaceBuilder.Build`
  (`src/Meshsmith.Core/Brep/FaceBuilder.cs:9`) projects the region's boundary into parameter space
  and returns points on the fitted surface. Those points are *not* the mesh vertices, so the fitted
  face's edge and the neighbouring facet's edge are two distinct curves that happen to be close. Pass
  the region's actual vertex positions as the wire's corner points (projected for parameterisation,
  but emitted at the mesh vertex), so the two faces are topologically adjacent before sewing. This is
  the only option the measurements support.
- **Also required: keep the analytic body when `region fallbacks` is 0.** The sweep shows recognition
  succeeding completely (`0` fallbacks at 2× and 4×) while every triangle ships faceted. Whatever
  discards the body after a clean fit is a separate bug from the seam and must be found at
  `ConversionPipeline.cs:304`.
- **Demoted — measured not to work:** bridging the seam within tolerance, and loosening the sew. A
  16× tolerance produced byte-identical `faces`/`faceted` output. Do not spend time here.

**B. Report the delivered number, not the classification number.** `recon_coverage` is computed at
classify time; `faceted` counts what survived. A part can report **94.2 % coverage and ship 100 %
faceted** — that is a reporting bug that makes the product look like it works. Emit
`delivered_coverage = 1 − faceted/triangles` and `tris_per_face` alongside it. This is nearly free
and it is what makes A's improvement visible.

**C. Only then consider recognition breadth.** With more primitives, `coverage` would start higher on
organic parts — but those parts have no analytic form to recover (measured previously: 18.8 % plane
ceiling, cylinders absent, NURBS 31× tol). Extra primitives raise a number that is already being
discarded downstream. **Do C last, or not at all.**

---

## 5. The honest projection

If A works on the sample's discarded parts, the realistic gain is:

- **delivered analytic share**: from 10/26 parts to plausibly 18–22/26 — i.e. most parts that *fit*
  actually *ship* fitted. That is the "90 % of the model" requirement, finally measurable.
- **runtime**: the 94.2 % of wall clock spent on discarded work mostly disappears, because the
  second faceted build is never reached. p90 should drop well under 10 s.
- **recognition time**: unchanged, because recognition was never the cost.

**SETTLED — and it ends the tolerance hypothesis.** I drove the **real pipeline** (`ConversionPipeline.Run`,
not a stand-in model) over the same part at five fit tolerances, 1× to 16× base
(`docs/probes/SeamProbe.cs`, scratch build):

| tol (mm) | ×base | faces | faceted | region fallbacks | valid | time |
|---|---|---|---|---|---|---|
| 0.5000 | 1× | 1116 | 1512 | 9 | yes | 3.24 s |
| 1.0000 | 2× | 1116 | 1512 | 0 | yes | 3.14 s |
| 2.0000 | 4× | 1116 | 1512 | **0** | yes | 4.25 s |
| 4.0000 | 8× | 1116 | 1512 | **0** | yes | 5.27 s |
| 8.0000 | 16× | 1116 | 1512 | 22 | yes | 13.09 s |

**Identical output at every tolerance, up to 16×.** A 16× looser sew closes nothing, so the free
edges are **not** a sub-tolerance displacement and **bridging/snapping the seam will not fix it.**

Two further facts fall out of that table:
- `region fallbacks` drops to **0** at 2× and 4× — recognition is *succeeding completely* — yet
  `faceted` stays at 1512 of 1512 triangles. The 1,116 analytic faces are built and then discarded.
- The `faceted` count is **312 higher** than the analytic face count (1512 vs 1116), so the fallback
  emits more geometry than the fit did: it is strictly more expensive, never cheaper.

**So the seam is structural: the fitted face and the exact facet beside it do not share topology,
and no sewing tolerance can invent a shared edge.** The fix is not a stitch and not a looser sew — it
is to make the two representations share vertices **by construction**, in `FaceBuilder`: build the
boundary wire from the region's actual mesh vertices projected onto the surface, so the fitted face
and the facet beside it are topologically adjacent before `BRepBuilderAPI_Sewing` ever runs. That is
option 3 in list A, promoted to the primary approach; the bridge and per-region-keep options are
demoted, because this table shows they cannot work.

My earlier `seam_stitchable.py` verdict ("0 % stitchable → refit/redesign") is confirmed *in
direction* by this table but remains **invalid as evidence** — it reproduced 39.2 % coverage where
the pipeline reports 76.5 %, because it models planes only. The tolerance sweep above is the real
evidence. `seam_stitchable.py` should not be used.

---

## 6. Bottom line

**Can geometry recognition make Meshsmith more accurate and faster?** No — not in any way that matters.
Recognition is 1.8 % of runtime and it is already finding the surfaces. The accuracy is being lost
*downstream of a successful fit*, in a seam that does not close and a fallback that throws the work
away.

### But the question exposed a bigger problem than either recognition or the seam

The 5-minute target is **not** met across the corpus, and the failure mode is not slowness — it is
**no feedback at all**:

- The largest real shop part (**1,188,972 triangles**, 56.7 MB) ran **4 minutes with 0 bytes of
  output** and was killed. A second attempt ran **23.6 minutes** and also produced no `faces=` line.
- `DecimateAbove` is **200,000**, so this part must decimate to 60,000 before anything else happens —
  meaning the time is spent before the pipeline's first stage completes and can be reported.
- **The CLI prints nothing until the whole conversion finishes** (`Program.cs:118-138`; every value,
  including `timings:`, is emitted after `Run` returns). A user watching a 20-minute conversion sees
  a frozen tool with no stage, no percentage, no ETA.

So the two real defects, in priority order, are:

1. **No progress output on long conversions.** The pipeline already computes per-stage `Mark()`
   timings (`ConversionPipeline.cs:40`) and already takes an `IProgress` callback — the CLI simply
   never wires it to the console. This is close to free and it is what makes a 20-minute run usable.
2. **The seam that discards a successful fit** (§5). Accuracy, and the reported-vs-delivered gap.

Neither of them is geometry recognition. **Fix the seam and the feedback, in that order of value.
Do not invest in more primitives** — it raises a number that is already discarded downstream, and it
makes the one cheap stage more expensive.

If a genuinely faster path is wanted later, the measured lever is `DecimateTarget`: R4 recorded that
lowering 60 k → 20 k cuts the sew ~linearly. That is a knob, not an algorithm.

---

## 7. Correction: the seam is a wire-topology defect, not a displaced boundary

**Measured 2026-11-20 at `6cf9294`** with a read-only probe outside the repo
(`.hermes/plans/briefs/task2-seam-probe.cs`), which reproduces the pipeline's build loop and its
sew exactly — its baseline free-edge counts match the CLI's on every part.

§5 above promoted "build the boundary from real mesh vertices" to the primary fix, on the strength of
the tolerance sweep. **The sweep proved what the seam is *not* (a sub-tolerance displacement); it did
not identify what it *is*.** Per-free-edge geometry does, and it displaces that recommendation.

### 7.1 `faces=` never reported an analytic face count

`ConversionResult.FaceCount` ← `sewed.Faces` ← `CountFaces(shape)` in `SolidBuilder.Sew`. When the
analytic attempt fails and the pipeline rebuilds the part as facets, the *next* sew counts the
**faceted** solid. On Body217-6 the pipeline builds **51** analytic faces and prints `faces=1116`,
which is the faceted body (1512 triangles → 1116 after `UnifySameDomain`). That is why the row in §5
is identical at all five tolerances: it is the same faceted solid, and would be identical even if the
seam were perfect. Compare `faceted`, `kind` and `delivered_coverage` — never `faces` v `faceted`.
`delivered_coverage` now exists for exactly this.

### 7.2 There is one defect, not two

`region_fallbacks` counts regions that **lost** a face during the build loop. `region_fallbacks=0` at
2×–4× is correct and consistent: no region lost anything, the faces were built and then discarded
wholesale by the fallback. There is no second, independent bug to find at the discard site — the
discard is the seam's own consequence.

### 7.3 The free edges are analytic↔analytic, and their owners' wires double back on themselves

Per free edge, Body217-6 (probe, verbatim):

```
4 free edges, all length 0.9646
  owner face: 4 wire edges, 8 vertex occurrences, 3 DISTINCT 3D points  <== self-touching wire
  PARTNER   : dist=0.019686 = 0.97x fit-tol (0.0203) = 0.49x sewTol (0.0406)
```

- **4 of 4** free edges have a partner within `sewTol`. Zero are analytic↔faceted. So this is not a
  fitted-vs-facet mismatch and not a gap.
- The owning faces come from regions of **exactly 1 source triangle**, and the face is **203×** the
  area of that triangle (3.371 from 0.0166). A 3-point loop reaches `CurveFitter2d.FitLoop` as 4
  points because `UvProjector.Project` appends a closing point; on a sliver the run collapses and
  `FaceBuilder.BuildWire` emits a **closed 4-edge wire over 3 distinct points** — a patch that
  overlaps itself and cannot pair with anything at any tolerance.
- Dropping those faces and re-sewing closes the body: `free 0, valid True, shells 1`.

The defect is the **wire topology**, not the vertex coordinates. Measured across 280 corners of the 51
analytic faces on this part, 62.9 % of wire corners are already exactly at a mesh vertex (≤1e-6) and
94.3 % are within fit-tol — so rebuilding the wire *from* the mesh vertices (the §5 recommendation)
would change the coordinates of the ~6 % that are not the problem, and would not remove the doubling.

### 7.4 The two classes of part, and why no single fix covers both

| part | analytic regions | of which 1-triangle | free edges | with partner in sewTol | no partner |
|---|---|---|---|---|---|
| Body217-6 | 47 | **36** | 4 | **4** | 0 |
| Body328-1 | 104 | 55 | 231 | 101 | **130** |
| clamp_body0 | 639 | 433 | 547 | 76 | **468** |
| Ø200 wheel | 20 | **0** | 24 | **0** | **24** |

- **Body217-6 is the degenerate-owner case.** Every offender is a fitted face from a 1-triangle region.
  The smallest fix that removes them is to refuse to fit a face for a region that cannot carry one.
- **clamp and the wheel are genuine gap cases.** clamp: 468 of 544 free edges have no partner within
  `sewTol`, p50 gap 0.112 mm (9× tol), **max 9.45 mm (794× tol)**. Its offenders are 3-edge wires over
  3 points — correctly-formed *facets*, not degenerate analytic faces. The wheel: 24 of 24 free edges
  have **no** partner, p50 gap **81 mm** — three orders of magnitude beyond any tolerance, and it has
  zero 1-triangle regions, so the degenerate-region guard cannot touch it. *(§5/A2 of the subplan
  predicted "coincident" for the wheel; the measured answer is 24/24 with no partner. Reported as
  measured.)*
- **Body18-5 is unmeasured.** The probe dies with a native `AccessViolationException` (process death,
  no managed catch) inside `BRepGProp`/sew on this part. Treat it as hazardous; do not let a probe run
  on it block a measurement.

**Consequence for the plan:** "bridge the seam / loosen the sew" stays dead. "Build the wire from mesh
vertices" is demoted — measured to move nothing on the parts that fail. The live fix is to stop
*emitting* the degenerate fitted face, and it fixes exactly the Body217-6 class.

---

## 8. The fix, measured

Two changes, both in `ConversionPipeline.cs`, one commit each. **Neither touches recognition**: the
`coverage=` column is byte-identical before and after on every part. Every gain below is in what
*shipped*, which is what `delivered=` measures.

**B1 — a 1-triangle region cannot carry a fitted face** (`MinTrianglesForFittedFace = 2`, with
`AddFaceted(counted: false)` so `region_fallbacks` keeps counting only real losses). §7.3 is the
mechanism: the 3-point loop arrives at `CurveFitter2d.FitLoop` as 4 points and the emitted wire
doubles back on itself.

**B2 — keep the analytic regions a failed seam did not blame.** When the analytic body will not sew,
blame the regions whose faces own a free edge, re-facet only those, and keep the result **only if it
is a valid closed solid**. Attribution is by edge-endpoint distance against the region's own mesh
vertices — deliberately not `IsSame` (does not survive `BRepBuilderAPI_Sewing`) and not area (this
wrapper's `BRepGProp.SurfaceProperties` binds to `LinearProperties` and returns the **perimeter**).

### The before/after table

Measured through the CLI, no `--decimate` (so no `decimating=` key exists in either column; every
part here is far under `DecimateAbove = 200,000`). `free` is the sewer's own count from the warning
line, `0` where it printed no warning.

| part | kind before → after | faceted before → after | **delivered before → after** | tris/face before → after | usable before → after | valid before → after | free before → after |
|---|---|---|---|---|---|---|---|
| **Body217-6** | faceted_fallback → **prismatic** | 1512 → **392** | **0.0 % → 74.1 %** | 1.35 → **3.71** | 0.0 % → **91.8 %** | True → True | **4 → 0** |
| **Ø200 wheel** | faceted_fallback → **prismatic** | 1340 → **572** | **0.0 % → 57.3 %** | 3.96 → **2.26** | 0.0 % → **68.6 %** | True → True | **24 → 0** |
| clamp_body0 | faceted_fallback → faceted_fallback | 5076 → 5076 | 0.0 % → 0.0 % | 1.34 → 1.34 | 0.0 % → 0.0 % | True → True | 547 → 509 |
| Body328-1 | faceted_fallback → faceted_fallback | 7914 → 7914 | 0.0 % → 0.0 % | 1.00 → 1.00 | 0.0 % → 0.0 % | False → False | 231 → 210 |
| Body18-5 | faceted_fallback → faceted_fallback | 10012 → 10012 | 0.0 % → 0.0 % | 1.00 → 1.00 | 0.0 % → 0.0 % | False → False | 124 → 128 |
| cylinder_r20_h30 | prismatic → prismatic | 0 → 0 | **100.0 % → 100.0 %** | 341.33 → 341.33 | 100 % → 100 % | True → True | 0 → 0 |
| cone_r30_r10_h20 | prismatic → prismatic | 0 → 0 | **100.0 % → 100.0 %** | 341.33 → 341.33 | 100 % → 100 % | True → True | 0 → 0 |
| washer_r30_r10_h10 | prismatic → prismatic | 0 → 0 | **100.0 % → 100.0 %** | 512.00 → 512.00 | 100 % → 100 % | True → True | 0 → 0 |

**The three fixtures are byte-identical**: `faces=3 / 3 / 4`, `faceted=0`, `valid=True`,
`artifact=verified`, and the same volume to three decimals (37698.691 / 27226.897 / 25132.461). The
gate holds.

### What each part actually did

- **Body217-6 — fixed.** 36 of its 47 analytic regions were 1 triangle. Facetting exactly those
  removes both self-touching faces, the body sews clean (`free 4 → 0`), and the analytic body ships:
  `faceted 1512 → 392`, `delivered 0.0 % → 74.1 %`, `tris_per_face 1.35 → 3.71`. The 392 remaining
  faceted triangles are the 11 legitimate 1-triangle regions plus the parts of the mesh that were
  never recognised. Volume 35922.878 → 35966.223 (**+0.12 %** vs the faceted body — the fitted planes
  now sit where they were fitted instead of where the facets were).
- **Ø200 wheel — fixed, and this was not predicted.** §7.4 called it a gap case (`24 of 24` free
  edges with no partner, p50 81 mm) and concluded the degenerate-region guard could not reach it —
  which is true: it has **zero** 1-triangle regions. It fell to **B2** instead. The wheel is 29
  regions; B1 had left 27 of them with a face, and keeping those 27 while faceting the 2 that owned
  the free edges closes the body: `free 24 → 0`, `faceted 1340 → 572`, `delivered 0.0 % → 57.3 %`,
  `kind` → `prismatic`, `artifact=verified`.
  **Caveat, stated rather than buried:** `deviation` rises 0.060 → 0.151 mm (**0.9× → 2.3× tol**).
  It is not a measurement artefact — the total surface area is identical in both states (214811.5),
  so the analytic faces replace facets over the same area, and every kept face's own fit residual is
  ≤ 0.91× tol. The excess is concentrated at the seam where the 2 faceted regions meet the 27
  analytic ones. The old output had **zero** analytic geometry and so could not show it. This is a
  real accuracy cost against the old file on this part, and a later task should look at it.
- **clamp_body0 — unchanged, and that is the honest result.** B1 removes 38 free edges (547 → 509)
  and B2 attempts the salvage, but the survivor is still not a valid closed solid, so the exact
  faceted solid is exported exactly as before. §7.4 explains why: 468 of its 544 free edges have no
  partner within `sewTol`, max gap **9.45 mm = 794× tol**. That is a crack in the geometry, not a
  topology that can be re-shared. `faceted` stays 5076.
- **Body328-1 — unchanged.** Free 231 → 210, still invalid, still exports facets. It also still
  reports `artifact=mismatch`, which is a **different** defect (the written STEP does not re-import
  to the same body) and is out of scope here.
- **Body18-5 — unchanged, and slightly worse on free edges** (124 → 128). B1 facets 40 1-triangle
  regions, which removes their degenerate faces but exposes 4 more free edges from regions that were
  previously covered. `delivered` stays 0.0 % because the body still does not close. Net: no harm to
  the output, no gain. 90 of its 124 free edges have no partner within `sewTol` (max 0.819 mm).

### Timing — an observation, not a claim

Body217-6 got **faster** because the discard path is no longer walked: `sewing 1.46 s → 0.53 s`,
`total 2.88 s → 1.78 s`. The wheel got **slower** (`total 2.24 s → 3.61 s`) because B2 adds a salvage
sew before the fallback it still has to do on the 2 blamed regions. clamp went 28.09 s → 32.15 s for
the same reason, on a part that gains nothing. **The salvage costs one extra sew on every part that
reaches it and only pays off when its survivor is valid.** On clamp and Body328 that is pure cost
(≈ 4 s and ≈ 3 s). If that matters, the cheap guard is to skip the attempt when the blamed fraction
is large — but that is a tuning decision, not part of this fix, and it is not measured.

### What is still broken

1. **clamp_body0 and Body328-1** — genuine gaps (9.45 mm and 1.03 mm) that no tolerance or topology
   change closes. They need a mesh-repair or bridging strategy, which §5 measured as not working at
   16× tol on the seam class it tested.
2. **Body18-5** — mixed, and the probe's native `AccessViolationException` on this part makes it the
   most expensive of the four to investigate.
3. **`artifact=mismatch` on Body328-1 and Body18-5** — the written STEP does not re-import to the
   same body. Independent of the seam, untouched here.
4. **The wheel's 2.3× tol deviation** — new, caused by B2 keeping a body with a real crack in it.

---

## 7. Independent verification of the seam fix (controller, 2026-11-20)

The implementer's report was checked against the tree rather than trusted. Everything below was
re-run by hand at HEAD `57910bc`.

**Reproduced exactly:**

| claim | my measurement | verdict |
|---|---|---|
| Body217-6 `faceted` 1512 → 392 | `faceted=392` | confirmed |
| Body217-6 `delivered` 0.0 % → 74.1 % | `delivered=74.1%` | confirmed |
| Body217-6 free edges 4 → 0 | no free-edge warning emitted | confirmed |
| wheel `faceted` 1340 → 572 | `faceted=572` | confirmed |
| wheel `delivered` 0.0 % → 57.3 % | `delivered=57.3%` | confirmed |
| fixtures held | cylinder/cone/washer `delivered=100%`, `faceted=0` | confirmed |
| suite green, App/Worker/tests untouched | Core 162 / App 159; `git diff` empty for those paths | confirmed |

**One claim in the report was contradicted by its own tooling and then vindicated.** The completion
message carried a leftover background result showing the wheel at `faceted=1340, delivered=0.0%,
24 free edges` — the *before* state. I re-ran the part myself and got `faceted=572, delivered=57.3%`.
The stale output came from a run against the pre-fix binary; the report's table is the correct one.
Recording this because the notification actively contradicted the summary, and the summary was right.

**The wrapper API trap is real, and I verified it directly.** The implementer reported that the
plan's B2 helper would have matched faces by `BRepGProp.SurfaceProperties`, which in Occt.NET is
bound to linear (not surface) properties. I compiled a standalone probe against the installed
`Occt.NET 7.9.0`: for a 10×5 rectangle (true area 50, true perimeter 30),

```
SurfaceProperties.Mass = 30.0000      <- the PERIMETER
LinearProperties.Mass  = 30.0000      <- also the perimeter
```

So `SurfaceProperties` returns **perimeter** in this binding. A helper keyed on it would have
silently blamed the wrong regions — no exception, just wrong attribution. The shipped
`FreeEdgeRegions` (`ConversionPipeline.cs:610`) instead attributes by edge-endpoint distance to a
bucketed region grid, which is correct and also avoids the native `AccessViolationException` the
plan's probe hit. **Any future code needing a face's area must not call `SurfaceProperties` in this
wrapper.**

**The disclosed cost stands, and it is a real trade.** The wheel's `deviation` rises 0.060 → 0.151 mm
= **2.30× tol**, against 0.12–0.13× for the clean fixtures. That is the price of keeping a body with
a genuine crack in it. It is stated in the report and in §5 above, not hidden, and the alternative
was the old file with zero analytic geometry that could not reveal the error at all.

**Still not fixed, and correctly so:** clamp (5076 faceted, 468/544 free edges have no partner
within 9.45 mm ≈ 794× tol — a real crack topology cannot close) and Body328-1 (7914 faceted, invalid,
`artifact=mismatch`). Body18-5 went from 124 to 128 free edges with no output change; noted, no harm.
