"""THE HYPOTHESIS that explains all three failures at once.

Planes claim 18.8 % of the car, cylinders ~0 %, NURBS lands 15-35 mm away. They agree
on nothing except that they all fail. If the cause were the fitting method, some method
would do better. If the cause is the INPUT, all of them must fail by a predictable amount.

The claim: the achievable tolerance is bounded by the MESH SPACING, not by the model
diagonal. A chord of width w across a surface of radius R deviates by the sagitta
    s = w^2 / (8R)
so with edges ~100 mm across, NO method can reconstruct a surface to 0.5 mm - the samples
are not there. The pipeline's tolerance is `clamp(2e-4 * diagonal, 1e-3, 0.5)` mm, which on
an 8.8 m model pins to 0.5 mm regardless of how coarse the mesh is.

Test: measure per-part edge length, derive the tolerance the spacing supports, and re-measure
plane coverage at THAT tolerance. If coverage jumps, the ceiling was a tolerance-policy
artifact - fixable with no new algorithm.
"""
import json, struct, sys, math
from collections import defaultdict
import numpy as np

COMP = {5120: ('b', 1), 5121: ('B', 1), 5122: ('h', 2), 5123: ('H', 2), 5125: ('I', 4), 5126: ('f', 4)}
NCOMP = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4}

with open(sys.argv[1], 'rb') as f:
    magic, ver, length = struct.unpack('<III', f.read(12))
    ch = []
    while f.tell() < length:
        clen, ctype = struct.unpack('<II', f.read(8))
        ch.append((ctype, f.read(clen)))
js = json.loads([d for t, d in ch if t == 0x4E4F534A][0])
blob = [d for t, d in ch if t == 0x004E4942][0]


def acc(i):
    a = js['accessors'][i]
    bv = js['bufferViews'][a['bufferView']]
    fmt, size = COMP[a['componentType']]
    n = NCOMP[a['type']]
    off = bv.get('byteOffset', 0) + a.get('byteOffset', 0)
    stride = bv.get('byteStride') or (size * n)
    return np.array([struct.unpack_from('<' + fmt * n, blob, off + k * stride) for k in range(a['count'])])


def nmat(nd):
    if 'matrix' in nd:
        return np.array(nd['matrix'], float).reshape(4, 4).T
    t = nd.get('translation', [0, 0, 0]); x, y, z, w = nd.get('rotation', [0, 0, 0, 1])
    s = nd.get('scale', [1, 1, 1])
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    m = np.eye(4); m[:3, :3] = R * np.array(s); m[:3, 3] = t
    return m


parts = []


def walk(idx, parent):
    nd = js['nodes'][idx]
    m = parent @ nmat(nd)
    if 'mesh' in nd:
        for pr in js['meshes'][nd['mesh']]['primitives']:
            if pr.get('mode', 4) != 4:
                continue
            pos = acc(pr['attributes']['POSITION'])
            pos = ((m[:3, :3] @ pos.T).T + m[:3, 3]) * 1000.0
            idxs = acc(pr['indices']).ravel().astype(np.int64) if 'indices' in pr else np.arange(len(pos))
            parts.append((nd.get('name') or f'part{idx}', pos, idxs.reshape(-1, 3)))
    for c in nd.get('children', []):
        walk(c, m)


for n in js['scenes'][js.get('scene', 0)].get('nodes', []):
    walk(n, np.eye(4))

Vall = np.vstack([p for _, p, _ in parts])
diag_all = float(np.linalg.norm(Vall.max(0) - Vall.min(0)))
TOL_CURRENT = min(max(2e-4 * diag_all, 1e-3), 0.5)
print(f'model diagonal={diag_all:.1f} mm   current pipeline tolerance={TOL_CURRENT:.4f} mm')


def plane_cover(V, F, tol):
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    cr = np.cross(b - a, c - a)
    ar = 0.5 * np.linalg.norm(cr, axis=1)
    ok = ar > 1e-9
    F, a, b, c, ar = F[ok], a[ok], b[ok], c[ok], ar[ok]
    if len(F) < 8:
        return 0.0, 0.0, 0
    nr = cr[ok] / (2 * ar[:, None])
    cent = (a + b + c) / 3.0
    em = defaultdict(list)
    for t, (i, j, k) in enumerate(F):
        for u, v in ((i, j), (j, k), (k, i)):
            em[(min(u, v), max(u, v))].append(t)
    adj = defaultdict(list)
    for ts in em.values():
        if len(ts) == 2 and ts[0] != ts[1]:
            adj[ts[0]].append(ts[1]); adj[ts[1]].append(ts[0])
    cosg = math.cos(math.radians(12.0))
    seen = np.zeros(len(F), bool)
    got = 0.0; faces = 0
    for t0 in np.argsort(-ar):
        if seen[t0]:
            continue
        n0 = nr[t0]; stack = [t0]; seen[t0] = True; mem = []
        while stack:
            t = stack.pop(); mem.append(t)
            for s in adj[t]:
                if not seen[s] and float(nr[s] @ n0) >= cosg:
                    seen[s] = True; stack.append(s)
        cur = np.array(mem)
        for _ in range(3):
            p = cent[cur]; w = ar[cur]
            mu = (p * w[:, None]).sum(0) / w.sum()
            q = p - mu
            lam, vec = np.linalg.eigh((q * w[:, None]).T @ q / w.sum())
            n = vec[:, 0]
            keep = np.abs(q @ n) <= tol
            if keep.sum() < 8 or keep.all():
                break
            cur = cur[keep]
        p = cent[cur]; w = ar[cur]
        mu = (p * w[:, None]).sum(0) / w.sum()
        q = p - mu
        lam, vec = np.linalg.eigh((q * w[:, None]).T @ q / w.sum())
        n = vec[:, 0]
        if len(cur) >= 8 and np.abs(q @ n).max() <= tol:
            got += ar[cur].sum(); faces += 1
    return got, ar.sum(), faces


print(f'\n{"part":24s} {"tris":>6s} {"med_edge":>9s} {"cover@0.5":>10s} {"cover@spacing/2":>15s} {"faces":>6s}')
rows = []
for name, P, T in parts:
    F = T[(T[:, 0] != T[:, 1]) & (T[:, 1] != T[:, 2]) & (T[:, 0] != T[:, 2])]
    if len(F) < 8:
        continue
    # median edge length of this part
    el = []
    for (i, j, k) in F[:6000]:
        for u, v in ((i, j), (j, k), (k, i)):
            el.append(float(np.linalg.norm(P[u] - P[v])))
    el = np.array(el)
    med = float(np.median(el))
    tol_spacing = max(med / 2.0, 1e-3)      # the tolerance the sampling supports
    c0, tot, f0 = plane_cover(P, F, TOL_CURRENT)
    c1, _, f1 = plane_cover(P, F, tol_spacing)
    if tot <= 0:
        continue
    rows.append((name, len(F), med, c0 / tot * 100, c1 / tot * 100, tot, f1, tol_spacing))

rows.sort(key=lambda r: -r[5])
tot_area = sum(r[5] for r in rows)
w0 = sum(r[5] * r[3] / 100 for r in rows)
w1 = sum(r[5] * r[4] / 100 for r in rows)
for name, tris, med, a0, a1, area, f1, ts in rows[:18]:
    print(f'{name[:24]:24s} {tris:6d} {med:8.1f} {a0:9.1f}% {a1:14.1f}% {f1:6d}  (spacing tol={ts:.1f})')

print(f'\n=== MODEL ===')
print(f'coverage @ pipeline tol {TOL_CURRENT:.3f} mm : {w0/tot_area*100:5.1f} %')
print(f'coverage @ spacing-derived tol      : {w1/tot_area*100:5.1f} %')
sp = np.median([r[2] for r in rows])
print(f'median edge length across the model: {sp:.1f} mm '
      f'-> sagitta-limited reconstruction tolerance is ~{sp*sp/(8*4000):.2f} mm for R=4 m')
