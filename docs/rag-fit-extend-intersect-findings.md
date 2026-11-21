# RAG fit-extend-intersect — measured findings

> Measured 2026-11-21 from `f2c8b60`. Facts 10-14 are traps: read them before writing face-construction code.
>
> **Reproducibility, stated honestly.** `dotnet run --project docs/probes/IntsProbe.csproj`
> reproduces facts **1, 4, 5, 6, 8** (lines 1-5) and facts **10, 11, 12** (line 6). The other rows
> were measured by throwaway probes during the planning session and are **not** in the tree — the
> `Evidence` column says which. Treat an unreproduced row as a strong lead to re-measure, not as a
> proven fact: facts 3, 7, 9, 13, 14, 15 and 16 are all one small probe away, and fact 14 in
> particular (`BRepAlgoAPI_Splitter` unusable) is the kind of claim that costs a day if wrong.

## The binding's real capabilities — measured, not assumed

Each of these was verified by reflection over
`~/.nuget/packages/occt.net/7.9.0/lib/net8.0-windows7.0/x64/Occt.NET.dll` and by running code.
**Read this table before writing a line: three of the items are traps that cost the whole feature if
missed.**

| # | Fact | Evidence |
|---|---|---|
| 1 | `GeomAPI_IntSS` **exists**: `new GeomAPI_IntSS(Geom_Surface, Geom_Surface, double)`, `.IsDone`, `.NbLines`, `.Line(int)` (1-based) | compiled and ran |
| 2 | It returns **`Geom_BezierCurve`**, never `Geom_Circle` — exact (radial error **3.553e-15** over 200 samples) but not analytic | probe A |
| 3 | **No extension step is needed.** `IntSS` intersects the *infinite* analytic surfaces, so "slightly extended" is free | plane at z=5 cut a cylinder that spans 0..10 |
| 4 | `IntSS(a,b)` ≡ `IntSS(b,a)`: identical spans, **0.000e+00** point-set distance over 16×64 samples | probe A |
| 5 | Zero intersections is **not an error**: parallel planes → `IsDone=True, NbLines=0`; coincident planes → `0`; sphere×cylinder that miss → `0` | probe C, D |
| 6 | **CORRECTED.** `IntSS(cyl, cyl)` returns **3 lines for 2 loci**: `x=-20` as one closed curve, `x=+20` as that circle **split into two half-arcs that meet end-to-end** (end gap 2.8e-15). They are NOT duplicates — the plan originally called them duplicates and was wrong. A dedupe filter is cheap insurance, not a fix for an observed bug. | re-measured 2026-11-21: pairwise max distance between all 3 pieces is 17-40 mm, i.e. disjoint |
| 7 | **`BRepBuilderAPI_MakeEdge` has NO two-pcurve constructor** in this binding. Edges cannot be shared between two faces; the body must be **sewn**. | reflection: 5-arg `(Geom2d_Curve, Geom_Surface, Geom2d_Curve, Geom_Surface, …)` ABSENT |
| 8 | **TRAP, and it is narrower than it looks.** `GeomProjLib.Curve2d(c, t0, t1, s)` returns the pcurve over the **FULL** curve span — its `FirstParameter`/`LastParameter` are *not* `t0..t1`. **But the `Geom2d_TrimmedCurve` wrapper is inert on this path**: the 4-arg `MakeEdge(pcurve, surface, p1, p2)` re-trims the basis to `p1, p2`, so it is the **numeric arguments** that govern the stored edge. Measured: wrapper spans of `2π`, `π`, `π/2` and bare, all with `args=(0, π)`, store an identical pcurve `[0, 3.141593]`. The trap bites when you pass `pcurve.FirstParameter, pcurve.LastParameter` **as the arguments** — then the edge is the whole circle (`[0, 6.283185]`). | re-measured 2026-11-21, 5 combinations |
| 8a | `BRepBuilderAPI_MakeEdge(pcurve, surface, p1, p2)` **re-trims**: the stored pcurve span equals `[p1, p2]` whatever the wrapper was. So the safe rule is "**arguments carry the trim**", and a wrapper that disagrees with them is silently ignored — not an error. | measured, same 5 combinations |
| 9 | `Value(t)` on that pcurve **shares the 3D curve's parameter domain** (u=t verified at 9 sample points), so the correct trim is the **original** `t0..t1` | probe 11 |
| 10 | **`MakeFace(surface, wire)` DOES trim a curved surface** — a quarter cylinder band came out **628.3185** vs the exact `π·20·10 = 628.3185` | probe 16(a) |
| 11 | …but **only if every wire edge carries a pcurve on that same surface.** Plain 3D seam lines (`MakeEdge(gp_Pnt, gp_Pnt)`) give **area 0.0000, valid=False** | probe 6, probe 10 |
| 11a | **`Geom_Curve.IsClosed` is a systematic FALSE NEGATIVE.** It reports `False` on a genuine cylinder×plane circle whose endpoints coincide to **4.899e-15** (radial error 3.553e-15). Measured over 583 kernel pieces from the test suite: false on 88 pieces with ends ≤5e-15 apart, **including every cylinder×plane circle**. Never observed `True` with the ends apart, so endpoint proximity is strictly tighter. | re-measured 2026-11-21 on `IntSS(cyl r=20, plane z=5)` |
| 12 | `MakeEdge(2dCurve, surface, t0, t1)` builds an edge with **no 3D curve** — `BRepLib.Curve(edge, …)` returns span `[0,0]`. **`BRepLib.BuildCurves3d(wire)` is required.** | probe 11 |
| 12a | **`BRepLib.BuildCurves3d`'s DEFAULT overload is an approximation, not a lift.** It re-derives the 3D curve from the pcurve and lands **1.475e-6** off an r=20 circle — 15x looser than the 1e-7 sew this feature targets, so a body of such edges cannot close at 1e-7 whatever the face arrangement. Measured on one exact half-arc: default **1.475e-6**, `1e-7` **6.052e-9**, `1e-9` **5.891e-10**. Always pass a tolerance at least an order tighter than the sew. | re-measured 2026-11-21; `PcurvedEdgeBuilder.CurveTolerance = 1e-9` |
| 13 | `MakeFace(existingFace, wire)` (trim-by-wire) returns **area 0** — do not use it | probe 12 |
| 14 | **`BRepAlgoAPI_Splitter` is unusable**: `SetArguments`/`SetTools` don't exist (they are properties `Arguments`/`Tools`), and with those `Build()` returns `IsDone=False` and `.Shape` throws `NullReferenceException` | probe 16(b) |
| 15 | End-to-end **`free=0, shells=1, valid=True` at sew tolerance `1e-7`** (vs the pipeline's `max(2·tol, 1e-3)`) | probe 18 |
| 16 | `NativeLoader.Configure()` must be called from a method that touches **no Occt types** — violating it reproduces the repo's own `FileNotFoundException` | probe 1 failed exactly this way |

**Cost per pair** (200 reps, warmed): plane×plane 0.003 ms · plane×cyl 0.006 · plane×sphere 0.009 ·
cyl×sphere 0.004 · cyl×torus 0.054 · cyl×cyl 3.15 · **plane×torus 3.73** · **torus×torus 184**.
A 300-pair part is ~15 ms — except torus×torus, which is the one pair needing a budget.

## Raw probe output

`dotnet run --project docs/probes/IntsProbe.csproj -v q`, from `f2c8b60`:

```
1) IsDone=True NbLines=1 type=Geom_BezierCurve radialError=3.553E-015
2) symmetryWorst=0.000E+000 (0 means one call per pair)
3) parallel IsDone=True NbLines=0 | coincident IsDone=True NbLines=0
4) cycNbLines=3 (2 curves exist -> dedupe required)
5) Curve2d asked (0,pi) reported=[0.0000,6.2832] (trim at the ORIGINAL t0..t1, not this)
6) quarterBand IsDone=True area=628.3185 (exact 628.3185)
```

Lines 1-5 are facts 1, 4, 5, 6 and 8 respectively; line 6 is facts 10-12 in one shot.

## Execution outcome (2026-11-21) — what running the whole program actually produced

Nineteen commits, 2,460 lines, suite 162 → 186. Every phase was mutation-gated, and **the mutations
found a real test defect in three of the five phases that had one.**

**The plan's own measured facts were wrong five times, each corrected by compiling or running:**

| plan claim | measured reality |
|---|---|
| fact 6: `IntSS(cyl,cyl)` returns duplicates | 3 lines for 3 **distinct** loci (`x=+20` split into two half-arcs) |
| `Geom_Curve.IsClosed` is trustworthy | **systematic false negative** — `False` on a real circle (ends 4.9e-15 apart) |
| fact 8: the pcurve *wrapper* carries the trim | the **arguments** carry it; the wrapper is inert (`MakeEdge` re-trims) |
| `readonly` assignable from a shared `Build` | **CS0191** — not allowed; fields must drop `readonly` |
| a 5,000 ms budget never fires | fires on `clamp_body0`; the pass costs **163 s** unbounded |
| `BuildCurves3d` with no tolerance is fine | default overload approximates at **1.475e-6** — 15× looser than the 1e-7 sew |

**Two of those were cross-phase defects that would have silently broken later work:** the
`BuildCurves3d` tolerance made Phase 5b's gate unpassable, and it was a latent bug in already-
committed Phase 4 code.

**The feature ships OFF, on measured grounds** — see `docs/rag-phase7-measurement.md`. Delivered
coverage does not move on any part, because `clamp_body0` reaches only 47.5 % of its area as
analytic regions before the RAG pass runs, and 56 of its 206 RAG nodes have no analytic neighbour.
Where it does apply, the geometry is slightly better (washer radius 29.999749 exact vs 30.000000327
fitted; deviation −11 %), but it costs more time than it saves (cube 0.58 s → 6.53 s).

**What this program proved, positively:** `GeomAPI_IntSS` → clipped arcs → pcurved edges → trimmed
face → a body that sews closed at **1e-7** with `FreeEdges == 0`, exact area and exact volume. That
was the plan's open question and it is now answered yes, with a test that fails on the specific
planning bug (band area 936.637 instead of 1256.637).

**What it disproved:** that better assembly can raise delivered coverage when recognition is the
ceiling. That is the same conclusion `quality-research-report.md` §4 reached from the other side.
