"""Is the sewed-body DISCARD causing the slowness, or the fallback itself?

The pipeline's costly shape is: fit -> sew (4 widening rungs) -> fails -> rebuild every triangle
as a facet -> sew the facets. The last step is the same either way, so the waste is the FAILED
ANALYTIC LADDER, not the faceted body.

Test without OCCT: time the mesh-side work that is thrown away. The discriminator is whether
cost scales with triangles or with free edges - a failing ladder costs 4x a succeeding one, so a
part that fails should cost ~4x what its triangle count predicts.

Uses the corpus results already collected: for each part, does total time exceed the triangle
count's prediction from the SUCCESSFUL parts?
"""
import json, os
import numpy as np

rs = json.load(open(os.environ.get('TMPDIR', '/tmp') + '/corpusprobe/results.json'))
ok = [r for r in rs if r.get('rc') == 0 and 'timings' in r and 'fields' in r]


def fac(r):
    try:
        return int(r['fields'].get('faceted', 0) or 0)
    except Exception:
        return 0


rows = []
for r in ok:
    tris = r.get('tris', 0)
    if tris < 200:
        continue
    t = r['timings']['total']
    sew = r['timings']['sewing']
    failed = fac(r) / max(tris, 1) > 0.95
    rows.append((tris, t, sew, failed))

succeeded = [(x, y) for x, y, _s, f in rows if not f]
failed = [(x, y) for x, y, _s, f in rows if f]

if len(succeeded) >= 3:
    xs = np.log([a for a, _ in succeeded])
    ys = np.log([b for _, b in succeeded])
    slope, icept = np.polyfit(xs, ys, 1)
    print(f'cost model from SUCCESSFUL parts: t = {np.exp(icept):.6f} * tris^{slope:.2f}')
    print(f'  (r={np.corrcoef(xs, ys)[0,1]:.3f}, n={len(succeeded)})')
    print()
    print(f'{"tris":>7s} {"actual_s":>9s} {"predicted":>10s} {"ratio":>7s}  verdict')
    for tris, t, sew, f in sorted(rows):
        pred = np.exp(icept) * tris ** slope
        print(f'{tris:7d} {t:9.2f} {pred:10.2f} {t/max(pred,1e-9):7.2f}x  {"DISCARDED" if f else ""}')
    print()
    over = [(t, p) for (tris, t, s, f) in rows if f
            for p in [np.exp(icept) * tris ** slope]]
    if over:
        ratios = [t / p for t, p in over]
        print(f'parts that discarded their analytic body: {len(over)}, median cost over model '
              f'{np.median(ratios):.2f}x, max {max(ratios):.2f}x')
        print(f'parts that kept it                      : {len(succeeded)}, '
              f'median {np.median([t / (np.exp(icept) * tris ** slope) for tris, t in succeeded]):.2f}x')
