"""What can the plane fitter honestly claim per connected component, and how many
components does a Sketchfab car actually have? This decides whether '90 % of the
model' means 90 % of AREA (reachable) or 90 % of parts analytically (not)."""
import json, struct, sys, math
from collections import defaultdict
import numpy as np

sys.path.insert(0, 'C:/Users/Berke/AppData/Local/hermes/profiles/self-rewarding/cache/scratch/mesh')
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
keys = np.round(Vw, 5)
V, inv = np.unique(keys, axis=0, return_inverse=True)
F = inv[np.vstack(T)]
F = F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])]
a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
cr = np.cross(b - a, c - a)
ar = 0.5 * np.linalg.norm(cr, axis=1)
ok = ar > 1e-12
F, a, b, c, ar = F[ok], a[ok], b[ok], c[ok], ar[ok]
nr = cr[ok] / (2 * ar)[:, None]
cent = (a + b + c) / 3.0
total = ar.sum()
diag = float(np.linalg.norm(V.max(0) - V.min(0)))
tol = min(max(2e-4 * diag * 1000, 1e-3), 0.5) / 1000.0
print(f'FULL: tris={len(F)} area={total:.3f} diag={diag*1000:.0f}mm tol={tol*1000:.2f}mm')

# --- connected components over EDGE adjacency ---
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


em = {}
for t, (i, j, k) in enumerate(F):
    for u, v in ((i, j), (j, k), (k, i)):
        em.setdefault((min(u, v), max(u, v)), []).append(t)
for ts in em.values():
    for s in ts[1:]:
        union(ts[0], s)
comp = defaultdict(list)
for t in range(len(F)):
    comp[find(t)].append(t)
sizes = sorted((len(v), k) for k, v in comp.items())
print(f'components={len(comp)} sizes={[s for s, _ in sizes[-8:]]} ... '
      f'smallest={sizes[0][0] if sizes else 0}')
big = [k for s, k in sizes if s >= 16]
big_area = sum(ar[comp[k]].sum() for k in big)
print(f'components>=16 tris: {len(big)}/{len(comp)}  area_share={big_area/total*100:.1f}%')

# --- plane fit per big component, prune-and-refit, report the honest coverage ---
cos12 = math.cos(math.radians(1.0))
adj = defaultdict(list)
for (u, v), ts in em.items():
    if len(ts) == 2 and ts[0] != ts[1]:
        adj[ts[0]].append(ts[1]); adj[ts[1]].append(ts[0])

claimed = 0.0
faces = 0
for k in big:
    ts = set(comp[k])
    remaining = set(ts)
    while remaining:
        seed = max(remaining, key=lambda t: ar[t])
        seen = {seed}; stack = [seed]; mem = []; n0 = nr[seed]
        while stack:
            t = stack.pop()
            for s in adj[t]:
                if s in remaining and s not in seen and float(nr[s] @ n0) >= cos12:
                    seen.add(s); stack.append(s)
        mem = np.array(sorted(seen))
        for _ in range(3):
            p = cent[mem]; w = ar[mem]
            mu = (p * w[:, None]).sum(0) / w.sum()
            q = p - mu
            lam, vec = np.linalg.eigh((q * w[:, None]).T @ q / w.sum())
            n = vec[:, 0]
            keep = np.abs(q @ n) <= tol
            if keep.sum() < 4 or keep.all():
                break
            mem = mem[keep]
        p = cent[mem]; w = ar[mem]
        mu = (p * w[:, None]).sum(0) / w.sum()
        q = p - mu
        lam, vec = np.linalg.eigh((q * w[:, None]).T @ q / w.sum())
        n = vec[:, 0]
        if len(mem) >= 4 and np.abs(q @ n).max() <= tol and lam[0] < 1e-16:
            claimed += ar[mem].sum(); faces += 1
            remaining -= set(mem.tolist())
        else:
            remaining.discard(seed)
print(f'PLANE per-component coverage area={claimed/total*100:.1f}% faces={faces}')
