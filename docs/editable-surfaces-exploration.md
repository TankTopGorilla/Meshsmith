# Is there a useful way to get editable surfaces from complex shapes?

Short answer: **not for a car's body, and the measurements now say why — it is not the
algorithm, it is that the input has no surfaces to recover.** There IS a narrow, real
win available, and one method that has never been tried here that is worth a spike.

All numbers below were produced in this session. Scripts: `docs/probes/`.

---

## What was tested, and all three agree

| method | best result on the car | verdict |
|---|---|---|
| planes (the existing pipeline) | **18.8 %** of area at 0.5 mm | too little |
| cylinders, radius-guarded, multi-start | **no fit** on a Wheel: R=1074 mm, dev **283 mm** (567× tol) | none present |
| cylinders, *unguarded* (my earlier probe) | 26.8 % — **artifact**: a plane passes as a cylinder of r≈1e9 | discarded |
| global NURBS (B-spline) fit | p95 **34.7 mm** (70× tol) | fails |
| patch-based NURBS (K=4, own plane per patch) | median p95 **15.6 mm** (31× tol) | fails |
| IGES / AP242 tessellated import to CAD | SolidWorks: empty graphics body | not editable |

Three methods that agree on nothing else agree that this mesh does not contain
recoverable analytic surfaces at anything near the pipeline's tolerance.

## The reason — and it is a real, specific finding

**The tolerance policy is mis-scaled for large models, and the mesh is coarse.**

`tol = clamp(2e-4 · diagonal, 1e-3, 0.5)` mm. On an 8.8 m model:

```
relative rule 2e-4 x 8844 mm = 1.769 mm      <- what the policy intends
cap                           = 0.500 mm      <- what is applied
=> the pipeline runs 3.54x STRICTER than its own policy
```

Measured consequence: **18.8 %** at 0.5 mm → **~25 %** at the intended 1.77 mm (the
tolerance sweep 0.1→5 mm goes 12.7 → 32.6 %). So a strict cap designed to protect small
parts silently over-tightens every large one.

**And even at the honest tolerance, the mesh cannot carry the surfaces.** Median edge
length is **26 mm**; the sagitta over an edge is `w²/8R`, so reconstructing a 4 m radius
surface to 0.5 mm needs edges under ~4 mm. The samples are not there. NURBS fitting
returns the deviation the sampling permits, which is why every method lands 15–35 mm out.

## The harder truth: area coverage was the wrong metric

`ShapeUpgrade_UnifySameDomain` merges 226 k triangles into 72 k faces at 5° — that looks
like progress and is useless for editing, because it is **3.1 triangles per face**. Counting
faces hides it; counting *usable* faces exposes it:

| merge | faces | tris/face | ≥20 tris | ≥50 tris | ≥200 tris | **area in usable (≥50) faces** |
|---|---|---|---|---|---|---|
| 3° | 78,920 | 2.86 | 859 | 234 | 0 | **5.7 %** |
| 5° | 72,128 | 3.13 | 1,049 | 279 | 0 | **6.6 %** |
| 12° | 55,040 | 4.10 | 1,652 | 397 | 8 | **15.1 %** |
| 20° | 38,335 | 5.89 | 2,233 | 603 | 19 | **25.2 %** |
| 35° | 28,273 | 7.99 | 2,404 | 807 | 76 | **35.6 %** |

The car's mesh is dominated by long thin strips (tessellated bands), so its "planar regions"
are slivers. **Face count was always flattering; face size is what decides editability.**
Any future coverage gate on this project must report `tris/face` and the ≥50-triangle
share, or it will certify a 72 k-face model as a success that nobody can dimension.

## What IS genuinely usable, per part

Parts ≥ 70 % planar at 0.5 mm — these can ship as editable planar faces **today**, with
no new algorithm:

| part | planar | triangles |
|---|---|---|
| Mirror | 100.0 % | 40 |
| Number.001 | 82.9 % | 504 |
| Body bake.001 | 81.4 % | 52 |
| Light.003 | 80.7 % | 492 |
| **Frame** | 72.3 % | 8,400 |
| Light.003 | 71.1 % | 880 |

Six parts, ~10 k of 226 k triangles. `Frame` at 8,400 triangles is the only one that is
more than a detail. The rest of the car is not recoverable by any primitive.

---

## The one method not yet tried, and worth a spike

Everything tested here is **local**: grow a region, fit a primitive, check the residual.
The tool that actually solves this class (*Undo-Rounding / CAD-Recode / BrepGen /
meshgpt*) does not fit regions — it **predicts the CAD construction sequence** (sketch →
profile → extrude/revolve) with a learned model, then verifies against the mesh.

Why that is a different bet, and the evidence for it:
- The failure above is *representation mismatch*, not fitting accuracy: a car door is a
  **lofted/swept** surface, and no plane/cylinder/NURBS patch describes it parsimoniously.
- A parametric sequence describes it in **a few dozen parameters**, and any residual is
  then a genuine modelling error, not a sampling limit.
- It is measurable with the gates already built in this session: tris/face, ≥50-triangle
  share, and two-way deviation.

Cost, honestly: a pretrained model plus a rebuild-verify loop. Days-to-weeks, GPU, and
non-deterministic — the opposite of this repo's "same input, same output" contract. My
recommendation is a **contained spike on one part** (`Hood`, 264 triangles, 0.6 % planar —
if any method can make a hood editable, this class of tool can), gated on the same
deviation metric. Not a phase of the main program.

## Recommendation

1. **Fix the tolerance cap** (small, independent, tonight's win): make it relative above
   some diagonal, e.g. `clamp(2e-4·diag, 1e-3, 0.02·diag)`. Measured: 18.8 → ~25 % on
   the car, and it brings large mechanical parts back onto their intended tolerance.
2. **Report `tris/face` and usable-face share, never bare coverage.** This session's
   biggest reusable lesson.
3. **Scope the product honestly**: mechanical parts → editable (96–100 % measured);
   organic/Sketchfab assets → exact faceted geometry, explicitly not editable.
4. **Spike the parametric approach** on `Hood` if editable cars are actually wanted.

## What I would not repeat

- Fitting to triangle centroids on a curved surface (sagitta at n=32 on a 500 mm wheel is
  2.4 mm, ~5× tol — it rejects real cylinders). Fit to vertices.
- A cylinder fit without a radius guard: a plane passes exactly, as radius ~1e9. It
  produced a confident, wrong 26.8 %.
- Trusting a chord-length CV as a "is this a tessellation" test: the repo's own genuine CAD
  exports score as badly as the car (planes and caps dominate the edge set), so the metric
  does not discriminate. Reported as measured, not used as a conclusion.
