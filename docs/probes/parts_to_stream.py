"""Generate the prototype part list for the STEP writer: a compact binary stream of
NAMED parts (name, points, triangles, colour) read by the C# writer.

Format: a header 'MSP1', then per part:
  int32 nameLen, utf8 name, int32 pointCount, pointCount*3 float64,
  int32 triCount, triCount*3 int32, 3 float32 colour (or -1,-1,-1 none)
"""
import json, struct, sys, os
import numpy as np
from collections import defaultdict
import math

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def load_glb(path):
    with open(path, 'rb') as f:
        magic, ver, length = struct.unpack('<III', f.read(12))
        chunks = []
        while f.tell() < length:
            clen, ctype = struct.unpack('<II', f.read(8))
            chunks.append((ctype, f.read(clen)))
    return (json.loads([d for t, d in chunks if t == 0x4E4F534A][0]),
            [d for t, d in chunks if t == 0x004E4942][0])


COMP = {5120: ('b', 1), 5121: ('B', 1), 5122: ('h', 2), 5123: ('H', 2), 5125: ('I', 4), 5126: ('f', 4)}
NCOMP = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4}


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
                keys = np.round(pos, 5)          # 0.01 mm weld in metres
                uniq, inv = np.unique(keys, axis=0, return_inverse=True)
                tri = inv[tri]
                tri = tri[(tri[:, 0] != tri[:, 1]) & (tri[:, 1] != tri[:, 2]) & (tri[:, 0] != tri[:, 0])]
                tri = inv[idxs.reshape(-1, 3)]
                tri = tri[(tri[:, 0] != tri[:, 1]) & (tri[:, 1] != tri[:, 2]) & (tri[:, 0] != tri[:, 2])]
                color = None
                mi = pr.get('material')
                if mi is not None and 'materials' in js:
                    color = js['materials'][mi].get('pbrMetallicRoughness', {}).get('baseColorFactor')
                if len(tri):
                    parts.append({'name': nd.get('name') or js['meshes'][nd['mesh']].get('name') or f'part{idx}',
                                  'points': uniq, 'tris': tri, 'color': color})
        for c in nd.get('children', []):
            walk(c, m)

    for n in js['scenes'][js.get('scene', 0)].get('nodes', []):
        walk(n, np.eye(4))
    return parts


glb, out = sys.argv[1], sys.argv[2]
parts = read_parts(glb)
with open(out, 'wb') as f:
    f.write(b'MSP1')
    f.write(struct.pack('<i', len(parts)))
    for p in parts:
        name = p['name'].encode('utf-8')
        f.write(struct.pack('<i', len(name)))
        f.write(name)
        pts = np.asarray(p['points'], dtype=np.float64) * 1000.0   # metres -> millimetres
        f.write(struct.pack('<i', len(pts)))
        f.write(pts.astype('<f8').tobytes())
        tris = np.asarray(p['tris'], dtype='<i4')
        f.write(struct.pack('<i', len(tris)))
        f.write(tris.tobytes())
        col = p['color'] or [-1.0, -1.0, -1.0]
        f.write(struct.pack('<3f', *(col[:3])))
print(f'parts={len(parts)} triangles={sum(len(p["tris"]) for p in parts)} -> {out} '
      f'({os.path.getsize(out)/1e6:.1f} MB)')
