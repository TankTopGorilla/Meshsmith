"""DO NOT USE - this probe is invalid as evidence.

It models the pipeline with a single 12-degree region grow and PLANE fits only, and on
Body217-6 it reports 39.2 % analytic coverage where the real pipeline reports 76.5 %.
A model that mis-classifies the part cannot be trusted about its seams.

Kept only to record the attempt. The real evidence is docs/probes/SeamProbe.cs, which drives
ConversionPipeline.Run over a 1x..16x tolerance sweep: identical output at every tolerance
proves the failed seam is topological, not a sub-tolerance displacement.
See docs/recognition-vs-seam-findings.md section 5.
"""

import json, struct, sys, math
from collections import defaultdict
import numpy as np

COMP = {5120: ('b', 1), 5121: ('B', 1), 5122: ('h', 2), 5123: ('H', 2), 5125: ('I', 4), 5126: ('f', 4)}
NCOMP = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4}


def load_stl(path):
    data = open(path, 'rb').read()
    n = struct.unpack('<I', data[80:84])[0]
    d = np.frombuffer(data, dtype=np.uint8, offset=84).reshape(-1, 50)[:, 12:48].copy().view('<f4').reshape(-1, 3, 3)
    V = d.reshape(-1, 3).astype(np.float64)
    Vw, inv = np.unique(np.round(V, 5), axis=0, return_inverse=True)
    F = inv.reshape(-1, 3)
    return Vw, F


def fit_plane(V, F, tol):
    """Max-residual plane fit, same acceptance rule as Fitters.FitPlane."""
    P = V[np.unique(F)]
    if len(P) < 3:
        return None
    mu = P.mean(0)
    Q = P - mu
    _, _, Vt = np.linalg.svd(Q, full_matrices=False)
    n = Vt[-1]
    if np.abs(Q @ n).max() <= tol:
        return mu, n
    return None


def main(stl):
    V, F = load_stl(stl)
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    cr = np.cross(b - a, c - a)
    ar = 0.5 * np.linalg.norm(cr, axis=1)
    ok = ar > 1e-9
    F, ar = F[ok], ar[ok]
    nrm = cr[ok] / (2 * ar[:, None])
    diag = float(np.linalg.norm(V.max(0) - V.min(0)))
    tol = min(max(2e-4 * diag, 1e-3), 0.5)
    print(f'{stl.split("/")[-1]}: {len(F)} tris, diag={diag:.1f} mm, tol={tol:.4f} mm')

    # adjacency + dihedral
    em = defaultdict(list)
    for t, (i, j, k) in enumerate(F):
        for u, v in ((i, j), (j, k), (k, i)):
            em[(min(u, v), max(u, v))].append(t)
    adj = defaultdict(list)
    for ts in em.values():
        if len(ts) == 2 and ts[0] != ts[1]:
            ang = math.degrees(math.acos(max(-1.0, min(1.0, float(nrm[ts[0]] @ nrm[ts[1]])))))
            adj[ts[0]].append((ts[1], ang))
            adj[ts[1]].append((ts[0], ang))

    # grow regions at 12 deg (the classifier's primary threshold)
    cosg = math.cos(math.radians(12.0))
    seen = np.zeros(len(F), bool)
    regions = []
    for t0 in np.argsort(-ar):
        if seen[t0]:
            continue
        stack = [t0]; seen[t0] = True; mem = []
        n0 = nrm[t0]
        while stack:
            t = stack.pop(); mem.append(t)
            for s, _a in adj[t]:
                if not seen[s] and float(nrm[s] @ n0) >= cosg:
                    seen[s] = True; stack.append(s)
        regions.append(np.array(mem))

    accept = {}
    fits = 0
    for ri, R in enumerate(regions):
        if len(R) < 16:                      # MinPieceTriangles
            accept[ri] = False
            continue
        f = fit_plane(V, F[R], tol)
        accept[ri] = f is not None
        fits += accept[ri]
    owner = np.full(len(F), -1)
    for ri, R in enumerate(regions):
        owner[R] = ri
    analytic_tris = sum(len(regions[ri]) for ri in range(len(regions)) if accept[ri])
    print(f'  regions={len(regions)}  analytic={fits}  analytic_tris={analytic_tris} '
          f'({analytic_tris/len(F)*100:.1f}%)')

    # analytic-faceted boundary edges
    border = []
    for (u, v), ts in em.items():
        if len(ts) != 2 or ts[0] == ts[1]:
            continue
        au, av = accept.get(owner[ts[0]], False), accept.get(owner[ts[1]], False)
        if au != av:
            border.append((u, v, ts[0] if au else ts[1], ts[1] if au else ts[0]))
    print(f'  analytic-faceted boundary edges={len(border)}')

    # does each have a partner facet edge within 2*tol?
    facet_edges = []
    for (u, v), ts in em.items():
        if len(ts) == 2 and ts[0] != ts[1]:
            if not accept.get(owner[ts[0]], False) and not accept.get(owner[ts[1]], False):
                facet_edges.append((V[u], V[v]))
    ft = 2.0 * tol
    stitchable = structural = 0
    for (u, v, ai, fi) in border:
        p, q = V[u], V[v]
        found = False
        for (s, e) in facet_edges:
            if (np.linalg.norm(s - p) <= ft and np.linalg.norm(e - q) <= ft) or \
               (np.linalg.norm(s - q) <= ft and np.linalg.norm(e - p) <= ft):
                found = True
                break
        if found:
            stitchable += 1
        else:
            structural += 1

    print(f'\n  === VERDICT ===')
    print(f'  boundary edges with a partner within 2*tol : {stitchable}')
    print(f'  boundary edges with NO partner             : {structural}')
    if stitchable + structural:
        pct = stitchable / (stitchable + structural) * 100
        print(f'  stitchable share: {pct:.1f}%')
        print(f'  => {"STITCH JOB" if pct >= 70 else "REFIT/REDESIGN" if pct < 40 else "MIXED - measure per part"}')


if __name__ == '__main__':
    main(sys.argv[1])
