"""The decisive test the user's question actually needs.

Q: is there ANY cylinder in a Sketchfab car, and does the mesh carry the
   'tessellation law' (equal chord widths, equal angles) that the CAD-inverse
   methods exploit?

Three independent probes on the Wheel part alone:
 1. radius-guarded cylinder fit (reject r > 10*diag - the plane-as-giant-cylinder trap)
 2. unconstrained multi-start axis search: best achievable cylinder residual
 3. chord-width dispersion along the strip chains: a CAD tessellation gives
    constant w and constant theta; a remodelled art asset does not.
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


target = sys.argv[2] if len(sys.argv) > 2 else "Wheel"
parts = []


def walk(idx, parent):
    nd = js['nodes'][idx]
    m = parent @ nmat(nd)
    if 'mesh' in nd:
        for pr in js['meshes'][nd['mesh']]['primitives']:
            if pr.get('mode', 4) != 4:
                continue
            pos = acc(pr['attributes']['POSITION'])
            pos = ((m[:3, :3] @ pos.T).T + m[:3, 3]) * 1000.0   # whole transform is metres -> mm
            idxs = acc(pr['indices']).ravel().astype(np.int64) if 'indices' in pr else np.arange(len(pos))
            parts.append((nd.get('name') or f'part{idx}', pos, idxs.reshape(-1, 3)))
    for c in nd.get('children', []):
        walk(c, m)


for n in js['scenes'][js.get('scene', 0)].get('nodes', []):
    walk(n, np.eye(4))

Vall = np.vstack([p for _, p, _ in parts])
diag = float(np.linalg.norm(Vall.max(0) - Vall.min(0)))
print(f'model diagonal={diag:.1f} mm   target part="{target}"')

sel = [(n, p, t) for n, p, t in parts if n == target]
if not sel:
    names = sorted({n for n, _, _ in parts})
    print('no such part. available:', names[:20]); sys.exit(0)
name, P, T = sel[0]
V = P
F = T[(T[:, 0] != T[:, 1]) & (T[:, 1] != T[:, 2]) & (T[:, 0] != T[:, 2])]
a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
cr = np.cross(b - a, c - a)
ar = 0.5 * np.linalg.norm(cr, axis=1)
ok = ar > 1e-9
F, a, b, c, ar = F[ok], a[ok], b[ok], c[ok], ar[ok]
nr = cr[ok] / (2 * ar[:, None])
print(f'part: verts={len(V)} tris={len(F)} area={ar.sum():.1f} mm2')

# ---- 1. vertices on a cylinder? multi-start axis + linear radius solve ----
def cyl_residual(axis, pts):
    axis = axis / np.linalg.norm(axis)
    # project out the axis, then Kasa circle in the perpendicular plane
    q = pts - (pts @ axis)[:, None] * axis
    A = np.column_stack([2 * q[:, 0], 2 * q[:, 1], 2 * q[:, 2], np.ones(len(q))])
    rhs = np.einsum('ij,ij->i', q, q)
    sol, *_ = np.linalg.lstsq(A, rhs, rcond=None)
    cx, cy, cz, k = sol
    C = np.array([cx, cy, cz])
    C = C - (C @ axis) * axis
    r2 = k + C @ C
    if r2 <= 0:
        return None
    R = math.sqrt(r2)
    radial = (pts - C) - np.outer((pts - C) @ axis, axis)
    dev = np.abs(np.linalg.norm(radial, axis=1) - R)
    return R, float(dev.max()), float(np.percentile(dev, 95))

best = None
rng = np.random.default_rng(0)
starts = []
for d in ([0, 0, 1], [0, 1, 0], [1, 0, 0]):
    starts.append(np.array(d, float))
for _ in range(300):
    v = rng.normal(size=3); starts.append(v / np.linalg.norm(v))
for ax in starts:
    got = cyl_residual(ax, V)
    if got is None:
        continue
    R, mx, p95 = got
    if R <= 1e-6 or R > 10 * diag:
        continue
    if best is None or mx < best[1]:
        best = (R, mx, p95)
TOL = 0.5
if best:
    R, mx, p95 = best
    print(f'\n[1] best radius-guarded cylinder: R={R:.2f} mm  max_dev={mx:.3f} mm  p95={p95:.3f} mm '
          f'(tol={TOL}) -> {"FITS" if mx <= TOL else "NO FIT"}')
    print(f'    naive sagitta for this R at n=32 spokes: {R*(1-math.cos(math.pi/32)):.2f} mm')
else:
    print('\n[1] no radius-guarded cylinder found')

# ---- 2. how planar is it instead? ----
mu = V.mean(0)
q = V - mu
lam, vec = np.linalg.eigh(q.T @ q / len(V))
n = vec[:, 0]
dev = np.abs(q @ n)
print(f'[2] best plane: max_dev={dev.max():.2f} mm  p95={np.percentile(dev,95):.2f} mm')
print(f'    singular values (mm2): {lam[0]:.1f} {lam[1]:.1f} {lam[2]:.1f}')

# ---- 3. chord widths + dihedral dispersion (the tessellation law) ----
em = defaultdict(list)
for t, (i, j, k) in enumerate(F):
    for u, v in ((i, j), (j, k), (k, i)):
        em[(min(u, v), max(u, v))].append(t)
# dihedral per shared edge
angs = []
for e, ts in em.items():
    if len(ts) == 2:
        angs.append(math.degrees(math.acos(max(-1.0, min(1.0, float(nr[ts[0]] @ nr[ts[1]]))))))
angs = np.array(angs)
print(f'\n[3] dihedral: n={len(angs)} median={np.median(angs):.2f} '
      f'p10={np.percentile(angs,10):.2f} p90={np.percentile(angs,90):.2f} max={angs.max():.2f}')
# chord lengths of edges
lens = []
for (u, v) in em:
    lens.append(float(np.linalg.norm(V[u] - V[v])))
lens = np.array(lens)
cv = lens.std() / lens.mean()
print(f'    chord length: mean={lens.mean():.2f} mm  std={lens.std():.2f}  CV={cv:.3f}')
print(f'    -> a CAD tessellation of a cylinder gives CV ~ 0 and one dihedral; CV={cv:.3f} is '
      f'{"consistent" if cv < 0.05 else "NOT consistent"} with a law-driven tessellation')
