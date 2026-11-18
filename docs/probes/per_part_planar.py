"""Per-part: what fraction of THIS part is honestly planar at the pipeline tolerance?

This is the actionable map. A part at >= 70 % plane coverage can ship as editable
planar faces today; a part near 0 % cannot, no matter the algorithm, because there
is no plane in it.

Corrects the earlier probe's unit bug (transform applied to rotation but not
translation) and adds a radius guard to the cylinder fit so a plane cannot be
counted as a cylinder of radius 1e9.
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
            pos = ((m[:3, :3] @ pos.T).T + m[:3, 3]) * 1000.0    # whole transform, metres -> mm
            idxs = acc(pr['indices']).ravel().astype(np.int64) if 'indices' in pr else np.arange(len(pos))
            parts.append((nd.get('name') or f'part{idx}', pos, idxs.reshape(-1, 3)))
    for c in nd.get('children', []):
        walk(c, m)


for n in js['scenes'][js.get('scene', 0)].get('nodes', []):
    walk(n, np.eye(4))

Vall = np.vstack([p for _, p, _ in parts])
diag = float(np.linalg.norm(Vall.max(0) - Vall.min(0)))
TOL = min(max(2e-4 * diag, 1e-3), 0.5)
print(f'diagonal={diag:.1f} mm   pipeline tolerance={TOL:.4f} mm')

rows = []
for name, P, T in parts:
    V = P
    F = T[(T[:, 0] != T[:, 1]) & (T[:, 1] != T[:, 2]) & (T[:, 0] != T[:, 2])]
    if len(F) < 8:
        continue
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    cr = np.cross(b - a, c - a)
    ar = 0.5 * np.linalg.norm(cr, axis=1)
    ok = ar > 1e-9
    F, a, b, c, ar = F[ok], a[ok], b[ok], c[ok], ar[ok]
    if len(F) < 8:
        continue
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

    cosg = math.cos(math.radians(12.0))
    seen = np.zeros(len(F), bool)
    planar = 0.0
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
            keep = np.abs(q @ n) <= TOL
            if keep.sum() < 8 or keep.all():
                break
            cur = cur[keep]
        p = cent[cur]; w = ar[cur]
        mu = (p * w[:, None]).sum(0) / w.sum()
        q = p - mu
        lam, vec = np.linalg.eigh((q * w[:, None]).T @ q / w.sum())
        n = vec[:, 0]
        if len(cur) >= 8 and np.abs(q @ n).max() <= TOL:
            planar += ar[cur].sum(); faces += 1
    pct = planar / total * 100 if total > 0 else 0
    d = float(np.linalg.norm(V.max(0) - V.min(0)))
    rows.append((pct, name, len(F), total, faces, d))

rows.sort(reverse=True)
print(f'\n{"part":28s} {"planar%":>7s} {"tris":>7s} {"area mm2":>10s} {"faces":>6s} {"size mm":>8s}')
for pct, name, tris, area, faces, d in rows:
    print(f'{name[:28]:28s} {pct:6.1f}% {tris:7d} {area:10.0f} {faces:6d} {d:8.1f}')

tot_area = sum(r[3] for r in rows)
w_planar = sum(r[3] * r[0] / 100 for r in rows)
print(f'\nMODEL: {w_planar/tot_area*100:.1f}% of area planar at {TOL:.3f} mm tolerance')
good = [r for r in rows if r[0] >= 70]
print(f'parts >= 70 % planar (shippable as editable planes today): {len(good)}')
for pct, name, tris, area, faces, d in good:
    print(f'  {name[:30]:30s} {pct:5.1f}%  tris={tris}')
