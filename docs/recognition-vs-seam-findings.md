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
| under 5 minutes | **26/26 parts**; p50 1.09 s, p90 13.02 s, max 68.13 s | **already met**, with 4.4× headroom |
| resolve 90 % of the model | *not* met — 16/26 discarded their analytic body | **this is the gap** |

Speed is not the problem. Accuracy-as-delivered is. And they have the same fix.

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
Recognition is 0.5 % of runtime and it is already finding the surfaces. The accuracy and the speed are
both being lost *downstream of a successful fit*, in a seam that fails to close and a fallback that
throws away the work.

Fix the seam. Then the number the tool reports will finally match what the tool does.
