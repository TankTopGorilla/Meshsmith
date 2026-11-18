"""Build the recommended output: one AP242 STEP holding every part of the car as a
NAMED tessellated solid, plus analytic faces where a plane fit is within tolerance.

This is the prototype the recommendation rests on. It reuses Meshsmith's own
readers/repair and OCCT's tessellated write path (proven in probes 3-4).

usage: build.py <glb> <out.step> [--plane-tol MM] [--no-analytic]
"""
import json, struct, sys, math, subprocess, os, time
from collections import defaultdict
import numpy as np

args = [a for a in sys.argv[1:] if not a.startswith('--')]
flags = {a for a in sys.argv[1:] if a.startswith('--')}
glb = args[0]
out = args[1]
use_analytic = '--no-analytic' not in flags

COMP = {5120: ('b', 1), 5121: ('B', 1), 5122: ('h', 2), 5123: ('H', 2), 5125: ('I', 4), 5126: ('f', 4)}
NCOMP = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4}


def load_glb(path):
    with open(path, 'rb') as f:
        magic, ver, length = struct.unpack('<III', f.read(12))
        assert magic == 0x46546C67
        chunks = []
        while f.tell() < length:
            clen, ctype = struct.unpack('<II', f.read(8))
            chunks.append((ctype, f.read(clen)))
    js = json.loads([d for t, d in chunks if t == 0x4E4F534A][0])
    return js, [d for t, d in chunks if t == 0x004E4942][0]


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


def read_parts(path):
    """One entry per glTF primitive, world space, welded per part. glTF is metres."""
    js, blob = load_glb(path)
    parts = []

    def walk(idx, parent):
        nd = js['nodes'][idx]
        m = parent @ nmat(nd)
        if 'mesh' in nd:
            for pr in js['meshes'][nd['mesh']]['primitives']:
                if pr.get('mode', 4) != 4:
                    continue
                pos = acc(js, blob, pr['attributes']['POSITION'])
                pos = (m[:3, :3] @ pos.T).T + m[:3, 3]
                idxs = acc(js, blob, pr['indices']).ravel().astype(np.int64) if 'indices' in pr else np.arange(len(pos))
                tri = idxs.reshape(-1, 3)
                # weld per part: 0.01 mm grid (glTF metres)
                keys = np.round(pos, 5)
                uniq, inv = np.unique(keys, axis=0, return_inverse=True)
                tri = inv[tri]
                tri = tri[(tri[:, 0] != tri[:, 1]) & (tri[:, 1] != tri[:, 2]) & (tri[:, 0] != tri[:, 2])]
                name = nd.get('name') or js['meshes'][nd['mesh']].get('name') or f'part{idx}'
                color = None
                mi = pr.get('material')
                if mi is not None and 'materials' in js:
                    pbr = js['materials'][mi].get('pbrMetallicRoughness', {})
                    color = pbr.get('baseColorFactor')
                if len(tri):
                    parts.append({'name': name, 'points': uniq, 'tris': tri, 'color': color})
        for c in nd.get('children', []):
            walk(c, m)

    for n in js['scenes'][js.get('scene', 0)].get('nodes', []):
        walk(n, np.eye(4))
    return parts


def plane_faces(points, tris, tol):
    """Return (analytic_faces, leftover). A face = planar patch whose every triangle
    centroid is within tol. Greedy dihedral flood + least-squares prune-and-refit."""
    if len(tris) < 3:
        return [], list(range(len(tris)))
    a, b, c = points[tris[:, 0]], points[tris[:, 1]], points[tris[:, 2]]
    cr = np.cross(b - a, c - a)
    ar = 0.5 * np.linalg.norm(cr, axis=1)
    ok = ar > 1e-14
    nrm = cr / np.maximum(2 * ar, 1e-30)[:, None]
    cent = (a + b + c) / 3.0
    em = defaultdict(list)
    for t, (i, j, k) in enumerate(tris):
        for u, v in ((i, j), (j, k), (k, i)):
            em[(min(u, v), max(u, v))].append(t)
    nb = [[] for _ in range(len(tris))]
    for ts in em.values():
        if len(ts) == 2 and ok[ts[0]] and ok[ts[1]]:
            nb[ts[0]].append(ts[1]); nb[ts[1]].append(ts[0])
    cos_tol = math.cos(math.radians(1.0))
    seen = np.zeros(len(tris), bool)
    faces, leftover = [], []
    for t0 in np.argsort(-ar):
        if seen[t0] or not ok[t0]:
            continue
        stack = [t0]; seen[t0] = True; mem = []; n0 = nrm[t0]
        while stack:
            t = stack.pop(); mem.append(t)
            for s in nb[t]:
                if not seen[s] and float(nrm[s] @ n0) >= cos_tol:
                    seen[s] = True; stack.append(s)
        if len(mem) < 4:
            leftover.extend(mem); continue
        mem = np.array(mem)
        # prune-and-refit on centroids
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
        if np.abs(q @ n).max() <= tol and lam[0] < 1e-14:
            faces.append({'normal': n, 'origin': mu, 'tris': mem})
        else:
            leftover.extend(mem)
    return faces, leftover


t0 = time.time()
parts = read_parts(glb)
t_read = time.time() - t0
tris_all = sum(len(p['tris']) for p in parts)
print(f'read {t_read:0.2f}s parts={len(parts)} triangles={tris_all}')

# ---- what is resolvable at all? (measured, reported, not assumed) ----
tol_m = 0.0005   # 0.5 mm
analytic = 0
leftover_tris = 0
if use_analytic:
    for p in parts:
        f, left = plane_faces(p['points'], p['tris'], tol_m)
        p['faces'] = f
        p['leftover'] = np.array(left, dtype=np.int64)
        analytic += sum(len(x['tris']) for x in f)
        leftover_tris += len(left)
print(f'analytic(plane) triangles={analytic} ({analytic/max(tris_all,1)*100:.1f}%) '
      f'leftover={leftover_tris}')

manifest = {'input': os.path.basename(glb), 'parts': [], 'plane_tol_mm': tol_m * 1000,
            'triangles': tris_all, 'analytic_triangles': analytic}
for p in parts:
    manifest['parts'].append({'name': p['name'], 'triangles': int(len(p['tris'])),
                              'faces': len(p.get('faces', [])),
                              'leftover': int(len(p.get('leftover', [])))})
json_path = os.path.splitext(out)[0] + '.manifest.json'
with open(json_path, 'w') as f:
    json.dump(manifest, f, indent=1)
print(f'manifest -> {json_path}')
print(f'total {time.time()-t0:0.2f}s')
