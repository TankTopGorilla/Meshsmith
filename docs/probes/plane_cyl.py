"""Is 90 % of a Sketchfab car resolvable by analytic surfaces at all? Per connected
component: try plane, then cylinder (cars are full of them: wheels, axles, pipes).
Prune-and-refit, accept on max deviation <= tol. Reports honest area coverage."""
import json, struct, sys, math
from collections import defaultdict
import numpy as np

COMP = {5120: ('b', 1), 5121: ('B', 1), 5122: ('h', 2), 5123: ('H', 2), 5125: ('I', 4), 5126: ('f', 4)}
NCOMP = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4}


def load(path):
    with open(path, 'rb') as f:
        magic, ver, length = struct.unpack('<III', f.read(12))
        ch = []
        while f.tell() < length:
            clen, ctype = struct.unpack('<II', f.read(8))
            ch.append((ctype, f.read(clen)))
    return (json.loads([d for t, d in ch if t == 0x4E4F534A][0]),
            [d for t, d in ch if t == 0x004E4942][0])


def acc(js, blob, i):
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


js, blob = load(sys.argv[1])
P, T, base = [], [], [0]


def walk(idx, parent):
    nd = js['nodes'][idx]
    m = parent @ nmat(nd)
    if 'mesh' in nd:
        for pr in js['meshes'][nd['mesh']]['primitives']:
            if pr.get('mode', 4) != 4:
                continue
            pos = acc(js, blob, pr['attributes']['POSITION'])
            P.append((m[:3, :3] @ pos.T).T + m[:3, 3])
            idxs = acc(js, blob, pr['indices']).ravel().astype(np.int64) if 'indices' in pr else np.arange(len(pos))
            T.append(idxs.reshape(-1, 3) + base[0]); base[0] += len(pos)
    for c in nd.get('children', []):
        walk(c, m)


for n in js['scenes'][js.get('scene', 0)].get('nodes', []):
    walk(n, np.eye(4))
Vw = np.vstack(P)
_, inv = np.unique(np.round(Vw, 5), axis=0, return_inverse=True)
V = np.unique(np.round(Vw, 5), axis=0)
F = inv[np.vstack(T)]
F = F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])]
a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
cr = np.cross(b - a, c - a)
ar = 0.5 * np.linalg.norm(cr, axis=1)
ok = ar > 1e-12
F, a, b, c, cr, ar = F[ok], a[ok], b[ok], c[ok], cr[ok], ar[ok]
nr = cr / (2 * ar)[:, None]
cent = (a + b + c) / 3.0
total = ar.sum()
diag = float(np.linalg.norm(V.max(0) - V.min(0)))
tol = min(max(2e-4 * diag * 1000, 1e-3), 0.5) / 1000.0
print(f'tris={len(F)} area={total:.3f} diag={diag*1000:.0f}mm tol={tol*1000:.2f}mm')

# connectivity over EDGE adjacency
parent = list(range(len(F)))


def find(x):
    while parent[x] != x:
        parent[x] = parent[parent[x]]
        x = parent[x]
    return x


def union(x, y):
    rx, ry = find(x), find(y)
    if rx != ry:
        parent[ry] = rx


em = defaultdict(list)
for t, (i, j, k) in enumerate(F):
    for u, v in ((i, j), (j, k), (k, i)):
        em[(min(u, v), max(u, v))].append(t)
for ts in em.values():
    for s in ts[1:]:
        union(ts[0], s)
comp = defaultdict(list)
for t in range(len(F)):
    comp[find(t)].append(t)

adj = defaultdict(list)
for ts in em.values():
    if len(ts) == 2 and ts[0] != ts[1]:
        adj[ts[0]].append(ts[1]); adj[ts[1]].append(ts[0])


def fit_plane(ts):
    if len(ts) < 4:
        return ('plane', np.array([0., 0, 1.]), np.zeros(3), 1e9, None)
    p = cent[ts]; w = ar[ts]
    mu = (p * w[:, None]).sum(0) / w.sum()
    q = p - mu
    lam, vec = np.linalg.eigh((q * w[:, None]).T @ q / w.sum())
    n = vec[:, 0]
    return ('plane', n, mu, float(np.abs(q @ n).max()), None)


def fit_cyl(ts):
    if len(ts) < 8:
        return ('cylinder', np.array([0., 0, 1.]), np.zeros(3), 1e9, 0.0)
    N = nr[ts]; Pc = cent[ts]
    best = None
    for fixed in range(3):
        idx = [i for i in range(3) if i != fixed]
        A, *_ = np.linalg.lstsq(N[:, idx], -N[:, fixed], rcond=None)
        ax = np.zeros(3); ax[idx] = A; ax[fixed] = 1.0
        res = np.abs(N @ ax).max()
        if best is None or res < best[1]:
            best = (ax / np.linalg.norm(ax), res)
    ax = best[0]
    e1 = np.array([1.0, 0, 0]) if abs(ax[0]) < 0.9 else np.array([0, 1.0, 0])
    e1 = e1 - ax * (e1 @ ax); e1 /= np.linalg.norm(e1)
    e2 = np.cross(ax, e1)
    M = np.column_stack([N @ e1, N @ e2, np.ones(len(N))])
    rhs = np.einsum('ij,ij->i', N, Pc)
    sol, *_ = np.linalg.lstsq(M, rhs, rcond=None)
    if sol.shape[0] < 3:
        pad = np.zeros(3); pad[:sol.shape[0]] = sol; sol = pad
    c1, c2, r = sol
    C = c1 * e1 + c2 * e2
    radial = (Pc - C) - np.outer((Pc - C) @ ax, ax)
    return ('cylinder', ax, C, float(np.abs(np.linalg.norm(radial, axis=1) - abs(r)).max()), abs(r))


cosg = math.cos(math.radians(1.0))
claimed = 0.0
kinds = defaultdict(float)
faces = 0
for k, ts in comp.items():
    if len(ts) < 16:
        continue
    remaining = set(ts)
    while remaining:
        seed = max(remaining, key=lambda t: ar[t])
        seen = {seed}; stack = [seed]; n0 = nr[seed]
        while stack:
            t = stack.pop()
            for s in adj[t]:
                if s in remaining and s not in seen and float(nr[s] @ n0) >= cosg:
                    seen.add(s); stack.append(s)
        mem = np.array(sorted(seen))
        best = None
        for fitter in (fit_plane, fit_cyl):
            cur = mem.copy()
            for _ in range(3):
                got = fitter(cur)
                dev = got[3]
                keep = cur[dev <= tol] if False else cur
                # recompute per-triangle deviation
                if got[0] == 'plane':
                    n = got[1]; mu = got[2]
                    d = np.abs((cent[cur] - mu) @ n)
                else:
                    ax = got[1]; C = got[2]; r = got[4]
                    rad = (cent[cur] - C) - np.outer((cent[cur] - C) @ ax, ax)
                    d = np.abs(np.linalg.norm(rad, axis=1) - r)
                keep = d <= tol
                if keep.sum() < 8 or keep.all():
                    break
                cur = cur[keep]
            got = fitter(cur)
            if got[0] == 'plane':
                n = got[1]; mu = got[2]
                d = np.abs((cent[cur] - mu) @ n)
            else:
                ax = got[1]; C = got[2]; r = got[4]
                rad = (cent[cur] - C) - np.outer((cent[cur] - C) @ ax, ax)
                d = np.abs(np.linalg.norm(rad, axis=1) - r)
            if len(cur) >= 8 and d.max() <= tol:
                best = (got[0], cur, d.max())
                break
        if best is None:
            remaining.discard(seed); continue
        kind, cur, dev = best
        claimed += ar[cur].sum(); faces += 1
        kinds[kind] += ar[cur].sum()
        remaining -= set(cur.tolist())

print(f'PLANE+CYL per-component coverage = {claimed/total*100:.1f}% of area, faces={faces}')
for kk, v in kinds.items():
    print(f'  {kk:9s} {v/total*100:5.1f}%')
print(f'  unattributed {100 - claimed/total*100:5.1f}%')
