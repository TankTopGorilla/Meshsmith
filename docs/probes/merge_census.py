"""What does a merged-facet STEP actually look like on the car?

For a sweep of coplanar-merge angles, report: face count, area share merged,
and the boundary-loop census of the merged regions (a planar face needs ONE
simple outer loop; regions with holes or several loops need more work)."""
import json, struct, sys, math
from collections import defaultdict
import numpy as np

path = sys.argv[1]
COMP = {5120: ('b', 1), 5121: ('B', 1), 5122: ('h', 2), 5123: ('H', 2), 5125: ('I', 4), 5126: ('f', 4)}
NCOMP = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4}
with open(path, 'rb') as f:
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
ok = ar > 1e-11
F, a, b, c, cr, ar = F[ok], a[ok], b[ok], c[ok], cr[ok], ar[ok]
nr = cr / (2 * ar)[:, None]
total = ar.sum()
dih = {}
em = defaultdict(list)
for t, (i, j, k) in enumerate(F):
    for u, v in ((i, j), (j, k), (k, i)):
        em[(min(u, v), max(u, v))].append(t)
for ts in em.values():
    if len(ts) == 2:
        d = math.degrees(math.acos(max(-1, min(1, float(nr[ts[0]] @ nr[ts[1]])))))
        dih[(ts[0], ts[1])] = d


def merge(angle):
    """Flood over adjacency keeping edges whose dihedral <= angle.

    NOTE: this is a *greedy seed* flood like the pipeline's - the seed triangle
    decides membership, so it is an upper bound on what a plane fit can claim."""
    seen = np.zeros(len(F), bool); regs = []
    for t0 in np.argsort(-ar):
        if seen[t0]:
            continue
        stack = [t0]; seen[t0] = True; mem = []
        while stack:
            t = stack.pop(); mem.append(t)
            for s, d in adj[t]:
                if not seen[s] and d <= angle:
                    seen[s] = True; stack.append(s)
        regs.append(mem)
    return regs


adj = [[] for _ in range(len(F))]
for (t1, t2), d in dih.items():
    adj[t1].append((t2, d)); adj[t2].append((t1, d))

print(f'triangles={len(F)} area={total:.3f} m2')
for angle in (1, 3, 5, 12, 20, 35):
    regs = merge(angle)
    merged_area = sum(ar[r].sum() for r in regs if len(r) > 1)
    # boundary-loop census per region, on the welded mesh
    loops_hist = defaultdict(int); holed = 0
    for r in regs:
        if len(r) == 1:
            loops_hist[1] += 1; continue
        local = defaultdict(int)
        for t in r:
            i, j, k = F[t]
            for u, v in ((i, j), (j, k), (k, i)):
                local[(min(u, v), max(u, v))] += 1
        bnd = [e for e, cnt in local.items() if cnt == 1]
        if not bnd:
            loops_hist[0] += 1        # closed patch (sphere/torus band)
            continue
        nxt = defaultdict(list)
        for u, v in bnd:
            nxt[u].append(v); nxt[v].append(u)
        unseen = set(nxt)
        loops = 0
        while unseen:
            s = unseen.pop(); stack = [s]
            while stack:
                x = stack.pop()
                for y in nxt[x]:
                    if y in unseen:
                        unseen.discard(y); stack.append(y)
            loops += 1
        loops_hist[loops] += 1
        if loops > 1:
            holed += 1
    print(f'angle={angle:2d} faces={len(regs):6d} merged_area={merged_area/total*100:5.1f}% '
          f'loops{ dict(sorted(loops_hist.items())) } multi_loop_regions={holed}')
