# Test D — does the fine-featured part respond to tolerance?

**Date:** 2026-11-21 · **HEAD:** `bcbaa5e`, suite Core 162 / App 159, tree clean
**Follows:** `docs/test-c-corner-attribution-result.md`

**Prediction being tested:** Test C split the residual seam failures into two mechanisms by
tolerance-to-size ratio. clamp_body0 (59.7 mm, tol 1/5,000) is corner-dominated; Body328-1
(18.7 mm, tol 1/5,000) is *inverted* — its blamed regions are bounded by shallow folds (median
13.1°) rather than sharp ones. The stated next test was: relax the tolerance on the fine-featured
part and see whether it responds.

**Result: it does not respond at all.** Delivered analytic geometry stays at **0.0 %** from 1× to
8× tolerance, while runtime grows **9.8×**. The prediction is refuted.

---

## Measurement

Real pipeline (`ConversionPipeline.Run`) with `ToleranceOverride`, which is the same code path the
CLI uses. Probe: `docs/probes/tolerance_sweep_probe.cs`.

### Body328-1 — 7,914 triangles, base tolerance 0.00375 mm

| ×base | tol (mm) | faces | faceted | fac % | **delivered %** | region_fallbacks | valid | seconds | vs 1× |
|---|---|---|---|---|---|---|---|---|---|
| 1.0 | 0.00375 | 7914 | 7914 | 100.0 | **0.0** | 0 | NO | 54.8 | 1.0× |
| 2.0 | 0.00750 | 7914 | 7914 | 100.0 | **0.0** | 0 | NO | 94.4 | 1.7× |
| 4.0 | 0.01499 | 7914 | 7914 | 100.0 | **0.0** | 0 | NO | 174.5 | 3.2× |
| 8.0 | 0.02999 | 7914 | 7914 | 100.0 | **0.0** | 1 | NO | **539.2** | **9.8×** |

The 16× rung was not run: the trend was already decisive, and at the observed growth rate it would
have cost roughly 20–30 minutes for another guaranteed 0.0 %.

**Three things are true at once, and only one of them was expected:**

1. **Delivered coverage is exactly 0.0 % at every rung.** An 8× looser fit tolerance does not let a
   single analytic face ship. The failure is completely insensitive to the tolerance.
2. **`valid` is `NO` at every rung**, including 1×. This part does not merely fall back — the
   analytic body that gets built never passes the solid check either. That is a stronger statement
   than the earlier report gave ("unchanged output"), and it matches the `artifact=mismatch` seen
   through the CLI.
3. **Loosening the tolerance makes the part slower, dramatically.** 54.8 s → 539.2 s for zero
   change in output. This is the opposite of the usual intuition and it matters: a looser sewing
   tolerance means *more* edge pairs fall inside the candidate window, so OCCT's `BRepBuilderAPI_Sewing`
   does more work and still fails.

The last point has a direct practical consequence: **any future attempt to "just relax the
tolerance" on a part like this costs 10× the runtime and buys nothing.** That is worth knowing
before someone tries it in production.

---

## What this does to the Test C recommendation

Test C recommended: "build corner-aware tolerance scoped to large sharp-cornered parts; diagnose
Body328-1 via tolerance instead."

**The second half of that is now refuted.** Body328-1 does not respond to tolerance, so the
tolerance policy — the queued **P1-T1** item — is *not* the fix for it, and implementing P1-T1 with
this part as the motivation would be wasted work.

| claim from Test C | status after Test D |
|---|---|
| clamp is corner-dominated (+33.6° median delta) | unchanged — still supported |
| Body328-1 is inverted (−31.6° median delta) | unchanged — still supported |
| Body328-1 needs the absolute tolerance revisited | **REFUTED** — 0.0 % delivered across a 8× sweep |
| corner-aware tolerance helps clamp | **still untested directly** — attribution is not a fix |

So the state is: one part (clamp) has a well-supported *hypothesis* with no implementation, and the
other part has no hypothesis at all left standing.

---

## What is actually known about Body328-1

Facts, not theories:

- 7,914 triangles, 18.7 mm diagonal, tolerance 0.00375 mm (ratio 1/5,000)
- watertight and manifold (0 boundary edges, 0 non-manifold edges)
- 105 analytic faces resolve from 104 analytic regions, **0 build failures** — the fit stage succeeds
- 231 free edges after sewing; 134 of them land on analytic faces, 97 on triangle faces
- blamed analytic regions are gently bounded (median 13.1°) against 44.8° for the healthy ones
- the sewn body is `valid=NO` at every tolerance from 1× to 8×
- 0.0 % delivered geometry at every tolerance

**What has been excluded:** resolution (decimation test), mesh defects (census), corner sharpness
(Test C, inverted), and now tolerance (Test D). Four mechanisms ruled out.

**What remains, untested:** the geometry of the *fit* itself — specifically whether the analytic
faces are being built with the correct boundary. Body328-1's blamed regions are the *gentle* ones,
which is the signature of a region whose fitted face does not match the mesh it came from, rather
than a region that fails at a sharp edge. That points at `FaceBuilder`'s boundary handling for
large, gently-curved regions, not at any global policy.

---

## Recommendation

1. **Do not treat P1-T1 (tolerance policy) as the fix for Body328-1 or Body18-5.** This test
   removed the basis for that. P1-T1 may still be correct on its own measured merits (12 of 1,707
   parts are 1.28–1.44× stricter than intended) — but not for these two parts.
2. **clamp is the only part with a live, testable hypothesis.** Corner-aware tolerance is supported
   by a +46-point sharp-share delta. It is the smallest next build.
3. **Body328-1 needs one more diagnostic before any code**: compare a blamed gentle region's fitted
   face against its source mesh (area, boundary vertex count, deviation). If the face's boundary
   does not trace the mesh boundary, that is the bug and it is a `FaceBuilder` issue; if it traces
   correctly, the two faces are genuinely disjoint and the part is a candidate for "document as
   unfixable" like the wheel's crack.
4. **Record the cost finding.** A loose tolerance on a fine-featured part is 10× slower for no
   gain. If any future change touches the tolerance policy, it must be gated by a runtime check.

---

## Bottom line

| question | answer |
|---|---|
| Does Body328-1 respond to tolerance? | **No. 0.0 % delivered at 1×, 2×, 4×, 8×.** |
| Did loosening the tolerance help at all? | **No — and it cost 9.8× the runtime.** |
| Does P1-T1 fix Body328-1 / Body18-5? | **No. That basis is removed.** |
| Does corner-aware tolerance still look right for clamp? | **Yes — the attribution result stands, but it is still unbuilt and untested as a fix.** |
| How many mechanisms have been ruled out for Body328-1? | **Four: resolution, mesh defects, corner sharpness, tolerance.** |
