"""Where does the tolerance dial have to sit for a car to become mostly analytic?

Plane coverage vs tolerance, measured on the real 226k-triangle mesh. This is the
number that decides whether '90 % analytic' is reachable at all, and at what cost
in fidelity - so it is measured, not assumed."""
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


P, T, base = [], [], [0]


def walk(idx, parent):
    nd = js['nodes'][idx]
    m = parent @ nmat(nd)
    if 'mesh' in nd:
        for pr in js['meshes'][nd['mesh']]['primitives']:
            if pr.get('mode', 4) != 4:
                continue
            pos = acc(pr['attributes']['POSITION'])
            P.append((m[:3, :3] @ pos.T).T + m[:3, 3])
            idxs = acc(pr['indices']).ravel().astype(np.int64) if 'indices' in pr else np.arange(len(pos))
            T.append(idxs.reshape(-1, 3) + base[0]); base[0] += len(pos)
    for c in nd.get('children', []):
        walk(c, m)


for n in js['scenes'][js.get('scene', 0)].get('nodes', []):
    walk(n, np.eye(4))
keys = np.round(np.vstack(P), 5)
V, inv = np.unique(keys, axis=0, return_inverse=True)
F = inv[np.vstack(T)]
F = F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])]
a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
cr = np.cross(b - a, c - a)
ar = 0.5 * np.linalg.norm(cr, axis=1)
ok = ar > 1e-12
F, a, b, c, ar = F[ok], a[ok], b[ok], c[ok], ar[ok]
nr = cr[ok] / (2 * ar[:, None])
cent = (a + b + c) / 3.0
total = ar.sum()

em = defaultdict(list)
for t, (i, j, k) in enumerate(F):
    for u, v in ((i, j), (j, k), (k, i)):
        em[(min(u, v), max(u, v))].append(t)
adj = defaultdict(list)
for ts in em.values():
    if len(ts) == 2 and ts[0] != ts[1]:
        adj[ts[0]].append(ts[1]); adj[ts[1]].append(ts[0])

results = []
for tol_mm in (0.1, 0.25, 0.5, 1.0, 2.5, 5.0, 10.0, 25.0):
    tol = tol_mm / 1000.0
    cosg = math.cos(math.radians(12.0))
    seen = np.zeros(len(F), bool)
    claimed = 0.0
    faces = 0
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
            claimed += ar[cur].sum(); faces += 1
    pct = claimed / total * 100
    results.append((tol_mm, pct, faces))
    print(f'tol={tol_mm:6.2f} mm  plane_coverage={pct:5.1f}%  faces={faces}', flush=True)
