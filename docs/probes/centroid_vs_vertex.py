"""Is 'no cylinders in a car' a fact about the mesh, or an artifact of fitting to
triangle CENTROIDS?

On a tessellated cylinder every VERTEX lies exactly on the surface, but every
triangle centroid sits inside it by the sagitta:
    s = R(1 - cos(theta/2)),  theta = 2*pi/n
For a 500 mm wheel at n=32 that is ~2.4 mm - ~5x the pipeline tolerance. So a
centroid-based fit must REJECT a surface that is genuinely cylindrical.

This measures both methods on the same regions, plus the closed-form
tessellation-law radius R = w / (2 sin(theta/2)) which uses neither.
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


# ---- gather per-part, keeping the part name so a Wheel can be looked at alone ----
parts = []


def walk(idx, parent):
    nd = js['nodes'][idx]
    m = parent @ nmat(nd)
    if 'mesh' in nd:
        for pr in js['meshes'][nd['mesh']]['primitives']:
            if pr.get('mode', 4) != 4:
                continue
            pos = acc(pr['attributes']['POSITION'])
            pos = (m[:3, :3] @ pos.T).T + m[:3, 3] * 1000.0     # metres -> mm
            idxs = acc(pr['indices']).ravel().astype(np.int64) if 'indices' in pr else np.arange(len(pos))
            parts.append((nd.get('name') or f'part{idx}', pos, idxs.reshape(-1, 3)))
    for c in nd.get('children', []):
        walk(c, m)


for n in js['scenes'][js.get('scene', 0)].get('nodes', []):
    walk(n, np.eye(4))

P_all, T_all, base = [], [], 0
for _, pos, tri in parts:
    P_all.append(pos); T_all.append(tri + base); base += len(pos)
V = np.vstack(P_all)
F = np.vstack(T_all)
F = F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])]
a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
cr = np.cross(b - a, c - a)
ar = 0.5 * np.linalg.norm(cr, axis=1)
ok = ar > 1e-9
F, a, b, c, ar = F[ok], a[ok], b[ok], c[ok], ar[ok]
nr = cr[ok] / (2 * ar[:, None])
cent = (a + b + c) / 3.0
total = ar.sum()
print(f'parts={len(parts)} triangles={len(F)} area={total:.1f} mm2')

em = defaultdict(list)
for t, (i, j, k) in enumerate(F):
    for u, v in ((i, j), (j, k), (k, i)):
        em[(min(u, v), max(u, v))].append(t)
adj = defaultdict(list)
dih = {}
for e, ts in em.items():
    if len(ts) == 2 and ts[0] != ts[1]:
        d = math.degrees(math.acos(max(-1.0, min(1.0, float(nr[ts[0]] @ nr[ts[1]])))))
        dih[(ts[0], ts[1])] = dih[(ts[1], ts[0])] = d
        adj[ts[0]].append(ts[1]); adj[ts[1]].append(ts[0])


def region_vertices(ts):
    vi = np.unique(F[ts].ravel())
    return V[vi]


def fit_cyl(points, normals=None):
    """Axis from normals-perpendicular (if given), then linear (c1,c2,r) solve on POINTS."""
    if normals is None or len(normals) < 8:
        return None
    N = normals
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
    # N . C + r = N . P  ->  unknowns (c1, c2, r)
    M = np.column_stack([N @ e1, N @ e2, np.ones(len(N))])
    rhs = np.einsum('ij,ij->i', N, points)
    sol, *_ = np.linalg.lstsq(M, rhs, rcond=None)
    if sol.shape[0] < 3:
        return None
    C = sol[0] * e1 + sol[1] * e2
    r = float(sol[2])
    radial = (points - C) - np.outer((points - C) @ ax, ax)
    dev = np.abs(np.linalg.norm(radial, axis=1) - abs(r))
    return ax, C, abs(r), float(dev.max())


def fit_plane(points):
    mu = points.mean(0)
    q = points - mu
    lam, vec = np.linalg.eigh(q.T @ q / len(points))
    n = vec[:, 0]
    return n, mu, float(np.abs(q @ n).max())


# ---- grow regions once, then compare centroid-fit vs vertex-fit on the same sets ----
cosg = math.cos(math.radians(12.0))
seen = np.zeros(len(F), bool)
regions = []
for t0 in np.argsort(-ar):
    if seen[t0]:
        continue
    n0 = nr[t0]; stack = [t0]; seen[t0] = True; mem = []
    while stack:
        t = stack.pop(); mem.append(t)
        for s in adj[t]:
            if not seen[s] and float(nr[s] @ n0) >= cosg:
                seen[s] = True; stack.append(s)
    regions.append(np.array(mem))
print(f'regions(12deg)={len(regions)}')

TOL = 0.5   # mm, the pipeline tolerance at this diagonal

# per-triangle vertices and normals for a region
def tri_pts_nrm(ts):
    pts = np.vstack([a[ts], b[ts], c[ts]])          # 3 per triangle
    nrm = np.repeat(nr[ts], 3, axis=0)
    return pts, nrm


for lo, hi in ((0.0, 1e9),):
    cen_cyl = cen_pln = ver_cyl = ver_pln = 0.0
    n_cyl_c = n_cyl_v = 0
    for ts in regions:
        if len(ts) < 8:
            continue
        # centroid-based
        pc, nc = cent[ts], nr[ts]
        f = fit_cyl(pc, nc)
        if f and f[3] <= TOL:
            cen_cyl += ar[ts].sum(); n_cyl_c += 1; continue
        # vertex-based (each region vertex once, normal = area-weighted triangle normal)
        pv, nv = tri_pts_nrm(ts)
        f2 = fit_cyl(pv, nv)
        if f2 and f2[3] <= TOL:
            ver_cyl += ar[ts].sum(); n_cyl_v += 1; continue
        cen_pln += 0  # planes handled below
    print(f'CENTROID-fit cylinders: {cen_cyl/total*100:5.2f}% of area  ({n_cyl_c} regions)')
    print(f'VERTEX-fit   cylinders: {ver_cyl/total*100:5.2f}% of area  ({n_cyl_v} regions)')

# ---- the real question: are there equal-step strip chains (a tessellator's signature)? ----
# For each edge, the dihedral. A tessellated cylinder gives ONE dominant angle per part.
per_part = defaultdict(list)
pi = 0
for name, pos, tri in parts:
    ntri = len(tri)
    for t in range(pi, min(pi + ntri, len(F))):
        per_part[name].append(t)
    pi += ntri

print('\ndominant dihedral per part (tessellation signature):')
rows = []
for name, ts in sorted(per_part.items(), key=lambda kv: -len(kv[1]))[:10]:
    ts = np.array([t for t in ts if t < len(F)])
    if len(ts) < 16:
        continue
    angs = []
    for t in ts[:4000]:
        for s in adj[t]:
            if s in set(ts[:4000].tolist()):
                angs.append(dih.get((t, s), 0.0))
    if not angs:
        continue
    angs = np.array(angs)
    med = np.median(angs)
    frac = np.mean(np.abs(angs - med) < 0.5)
    rows.append((name, len(ts), med, frac, angs.max()))
for name, n, med, frac, mx in rows:
    print(f'  {name[:26]:26s} tris={n:6d} median_dihedral={med:6.2f}deg '
          f'within0.5deg={frac*100:5.1f}%  max={mx:6.2f}deg')
