"""The metric that actually determines editability: FACE SIZE distribution.

Area coverage flatters a fragmented model. 226k triangles merging to 72k faces is
~3 triangles per face - technically 'planar', useless for editing. A CAD user can
dimension a face of 50+ triangles; they cannot use a 3-triangle patch.

Reports, per merge angle: face count, and how many faces clear 20 / 50 / 200 / 1000
triangles, plus how much AREA those usable faces actually cover.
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


P, T, base = [], [], [0]


def walk(idx, parent):
    nd = js['nodes'][idx]
    m = parent @ nmat(nd)
    if 'mesh' in nd:
        for pr in js['meshes'][nd['mesh']]['primitives']:
            if pr.get('mode', 4) != 4:
                continue
            pos = acc(pr['attributes']['POSITION'])
            P.append(((m[:3, :3] @ pos.T).T + m[:3, 3]) * 1000.0)
            idxs = acc(pr['indices']).ravel().astype(np.int64) if 'indices' in pr else np.arange(len(pos))
            T.append(idxs.reshape(-1, 3) + base[0]); base[0] += len(pos)
    for c in nd.get('children', []):
        walk(c, m)


for n in js['scenes'][js.get('scene', 0)].get('nodes', []):
    walk(n, np.eye(4))
Vw = np.vstack(P)
V, inv = np.unique(np.round(Vw, 5), axis=0, return_inverse=True)
F = inv[np.vstack(T)]
F = F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])]
a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
cr = np.cross(b - a, c - a)
ar = 0.5 * np.linalg.norm(cr, axis=1)
ok = ar > 1e-9
F, ar = F[ok], ar[ok]
nr = cr[ok] / (2 * ar[:, None])
total = ar.sum()

em = defaultdict(list)
for t, (i, j, k) in enumerate(F):
    for u, v in ((i, j), (j, k), (k, i)):
        em[(min(u, v), max(u, v))].append(t)
adj = defaultdict(list)
dih = {}
for ts in em.values():
    if len(ts) == 2 and ts[0] != ts[1]:
        d = math.degrees(math.acos(max(-1.0, min(1.0, float(nr[ts[0]] @ nr[ts[1]])))))
        dih[(ts[0], ts[1])] = d
        adj[ts[0]].append((ts[1], d)); adj[ts[1]].append((ts[0], d))

print(f'triangles={len(F)} area={total:.0f} mm2')
print(f'\n{"merge":>6s} {"faces":>7s} {"tris/face":>9s} {">=20":>7s} {">=50":>7s} {">=200":>7s} '
      f'{"area in >=50":>13s}')
for angle in (3, 5, 12, 20, 35):
    seen = np.zeros(len(F), bool)
    sizes, areas = [], []
    for t0 in np.argsort(-ar):
        if seen[t0]:
            continue
        stack = [t0]; seen[t0] = True; mem = []
        while stack:
            t = stack.pop(); mem.append(t)
            for s, d in adj[t]:
                if not seen[s] and d <= angle:
                    seen[s] = True; stack.append(s)
        sizes.append(len(mem)); areas.append(ar[mem].sum())
    sizes = np.array(sizes); areas = np.array(areas)
    usable = sizes >= 50
    print(f'{angle:5d}deg {len(sizes):7d} {len(F)/len(sizes):9.2f} '
          f'{(sizes>=20).sum():7d} {usable.sum():7d} {(sizes>=200).sum():7d} '
          f'{areas[usable].sum()/total*100:12.1f}%')
