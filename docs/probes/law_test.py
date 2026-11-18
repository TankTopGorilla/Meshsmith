"""Which surface-fitting method can actually produce EDITABLE faces - decided by
input class, not by algorithm.

Part A: radius-guarded cylinder coverage on the car, centroid vs vertex fitting.
        (The earlier 26.84 % came from an unguarded fit: a plane passes as a
        cylinder of radius ~1e9. The guard is r <= 10 * diagonal.)
Part B: the tessellation-law signature, measured on the SAME code path, for
        (a) the car and (b) the repo's genuine CAD exports (cube/cylinder/cone/washer).
        A CAD tessellation has constant chord width and one dominant dihedral
        (CV ~ 0). If the car's CV is ~1, the closed-form inverse cannot apply to it
        and the method is mis-matched to the input, not broken.
"""
import json, struct, sys, math, glob, os
from collections import defaultdict
import numpy as np

COMP = {5120: ('b', 1), 5121: ('B', 1), 5122: ('h', 2), 5123: ('H', 2), 5125: ('I', 4), 5126: ('f', 4)}
NCOMP = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4}


def read_stl(path):
    """Binary or ASCII STL -> (V, F)."""
    with open(path, 'rb') as f:
        head = f.read(84)
        if len(head) < 84:
            return None
        ntri = struct.unpack('<I', head[80:84])[0]
        if 84 + ntri * 50 == os.path.getsize(path):
            data = np.fromfile(path, dtype=np.uint8, offset=84).reshape(-1, 50)
            tri = data[:, 12:48].copy().view('<f4').reshape(-1, 3, 3).astype(np.float64)
            V = tri.reshape(-1, 3)
            F = np.arange(len(V)).reshape(-1, 3)
            return V, F
    # ascii
    vals = []
    for line in open(path, encoding='utf-8', errors='ignore'):
        p = line.split()
        if p and p[0] == 'vertex':
            vals.append([float(p[1]), float(p[2]), float(p[3])])
    if not vals:
        return None
    V = np.array(vals)
    return V, np.arange(len(V)).reshape(-1, 3)


def law_signature(V, F, label):
    """chord-length CV + dihedral dispersion: the 'is this a tessellation' test."""
    F = F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])]
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    cr = np.cross(b - a, c - a)
    ar = 0.5 * np.linalg.norm(cr, axis=1)
    ok = ar > 1e-12
    F, a, b, c, ar = F[ok], a[ok], b[ok], c[ok], ar[ok]
    if len(F) < 8:
        print(f'  {label:34s} too few triangles'); return
    nr = cr[ok] / (2 * ar[:, None])
    em = defaultdict(list)
    for t, (i, j, k) in enumerate(F):
        for u, v in ((i, j), (j, k), (k, i)):
            em[(min(u, v), max(u, v))].append(t)
    angs, lens = [], []
    for e, ts in em.items():
        lens.append(float(np.linalg.norm(V[e[0]] - V[e[1]])))
        if len(ts) == 2:
            angs.append(math.degrees(math.acos(max(-1.0, min(1.0, float(nr[ts[0]] @ nr[ts[1]]))))))
    lens = np.array(lens); angs = np.array(angs) if angs else np.array([0.0])
    cv = lens.std() / lens.mean() if lens.mean() > 0 else 0
    # a law-driven tessellation: >= 60 % of edges at one dihedral within 0.25 deg
    med = np.median(angs)
    frac = float(np.mean(np.abs(angs - med) < 0.25))
    diag = float(np.linalg.norm(V.max(0) - V.min(0)))
    print(f'  {label:34s} tris={len(F):7d} diag={diag:9.1f} chordCV={cv:5.3f} '
          f'median_dih={med:6.2f} at_median={frac*100:5.1f}% '
          f'{"LAW-LIKE" if cv < 0.08 and frac > 0.5 else "not law-driven"}')


print('=== PART B: is the input a law-driven tessellation? ===')
print('genuine CAD exports from this repo:')
for p in sorted(glob.glob(r'C:/Users/Berke/Desktop/Meshsmith/fixtures/*.stl')):
    got = read_stl(p)
    if got:
        law_signature(got[0], got[1], os.path.basename(p))

# the car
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

print('the car (Sketchfab, remodelled art asset):')
for nm, P, T in parts:
    if nm in ('Wheel', 'Axle_rear', 'Air balloon', 'Frame'):
        law_signature(P, T, nm[:32])
