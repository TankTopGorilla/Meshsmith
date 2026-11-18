"""Grounded census of a GLB car model: per-part watertightness, bbox, edge usage.
No external deps - raw GLB parse. Prints facts the brainstorm rests on."""
import json, struct, sys, math
from collections import Counter, defaultdict

path = sys.argv[1]
with open(path, 'rb') as f:
    magic, ver, length = struct.unpack('<III', f.read(12))
    assert magic == 0x46546C67, 'not a GLB'
    chunks = []
    while f.tell() < length:
        clen, ctype = struct.unpack('<II', f.read(8))
        data = f.read(clen)
        chunks.append((ctype, data))
js = json.loads([d for t, d in chunks if t == 0x4E4F534A][0])
bin_blob = [d for t, d in chunks if t == 0x004E4942][0]

COMP = {5120: ('b', 1), 5121: ('B', 1), 5122: ('h', 2), 5123: ('H', 2),
        5125: ('I', 4), 5126: ('f', 4)}
NCOMP = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4, 'MAT4': 16}


def read_accessor(i):
    a = js['accessors'][i]
    bv = js['bufferViews'][a['bufferView']]
    fmt, size = COMP[a['componentType']]
    n = NCOMP[a['type']]
    off = bv.get('byteOffset', 0) + a.get('byteOffset', 0)
    stride = bv.get('byteStride') or (size * n)
    out = []
    for k in range(a['count']):
        base = off + k * stride
        out.append(struct.unpack_from('<' + fmt * n, bin_blob, base))
    return out


def node_matrix(node):
    import itertools
    if 'matrix' in node:
        m = node['matrix']  # column-major
        return [[m[c * 4 + r] for c in range(4)] for r in range(4)]
    t = node.get('translation', [0, 0, 0])
    r = node.get('rotation', [0, 0, 0, 1])
    s = node.get('scale', [1, 1, 1])
    x, y, z, w = r
    rot = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
           [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
           [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    m = [[rot[i][j] * s[j] for j in range(3)] + [t[i]] for i in range(3)]
    m.append([0, 0, 0, 1])
    return m


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def apply(m, p):
    return tuple(sum(m[i][j] * p[j] for j in range(3)) + m[i][3] for i in range(3))


parts = []  # (name, verts, tris, closed, boundary, nonmanifold, area, volume)

def walk(idx, parent, acc):
    node = js['nodes'][idx]
    m = matmul(parent, node_matrix(node))
    if 'mesh' in node:
        mesh = js['meshes'][node['mesh']]
        for pr in mesh['primitives']:
            if pr.get('mode', 4) != 4:
                continue
            pos = [apply(m, p) for p in read_accessor(pr['attributes']['POSITION'])]
            if 'indices' in pr:
                tri = [v[0] for v in read_accessor(pr['indices'])]
            else:
                tri = list(range(len(pos)))
            tris = [tuple(tri[i:i + 3]) for i in range(0, len(tri), 3)]
            # weld by rounded coordinate so split vertices are one vertex
            key = {}
            remap = []
            for p in pos:
                k = (round(p[0], 5), round(p[1], 5), round(p[2], 5))
                remap.append(key.setdefault(k, len(key)))
            edges = Counter()
            area = 0.0
            vol = 0.0
            degenerate = 0
            for (a, b, c) in tris:
                A, B, C = pos[a], pos[b], pos[c]
                remap_a, remap_b, remap_c = remap[a], remap[b], remap[c]
                if remap_a == remap_b or remap_b == remap_c or remap_a == remap_c:
                    degenerate += 1
                    continue
                for u, v in ((remap_a, remap_b), (remap_b, remap_c), (remap_c, remap_a)):
                    edges[(min(u, v), max(u, v))] += 1
                ux, uy, uz = B[0] - A[0], B[1] - A[1], B[2] - A[2]
                vx, vy, vz = C[0] - A[0], C[1] - A[1], C[2] - A[2]
                cx, cy, cz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
                area += 0.5 * math.sqrt(cx * cx + cy * cy + cz * cz)
                vol += (A[0] * (B[1] * C[2] - B[2] * C[1])
                        - A[1] * (B[0] * C[2] - B[2] * C[0])
                        + A[2] * (B[0] * C[1] - B[1] * C[0])) / 6.0
            boundary = sum(1 for e, c in edges.items() if c == 1)
            nonman = sum(1 for e, c in edges.items() if c > 2)
            parts.append({'name': node.get('name') or mesh.get('name') or f'node{idx}',
                          'tris': len(tris), 'verts': len(key),
                          'boundary': boundary, 'nonmanifold': nonman, 'degenerate': degenerate,
                          'area': area, 'volume': vol})
    for ch in node.get('children', []):
        walk(ch, m, acc)


ident = [[1 if i == j else 0 for j in range(4)] for i in range(4)]
scene = js['scenes'][js.get('scene', 0)]
for n in scene.get('nodes', []):
    walk(n, ident, None)

total_t = sum(p['tris'] for p in parts)
total_area = sum(p['area'] for p in parts)
total_vol = sum(p['volume'] for p in parts)
closed = [p for p in parts if p['boundary'] == 0 and p['nonmanifold'] == 0]
print(f'file={path}')
print(f'parts={len(parts)} triangles={total_t} area={total_area:.1f} signed_volume={total_vol:.1f}')
print(f'watertight_parts={len(closed)}/{len(parts)}  '
      f'tris_in_watertight={sum(p["tris"] for p in closed)}')
print(f'boundary_edges_total={sum(p["boundary"] for p in parts)} '
      f'nonmanifold_total={sum(p["nonmanifold"] for p in parts)} '
      f'degenerate_total={sum(p["degenerate"] for p in parts)}')
big = sorted(parts, key=lambda p: -p['tris'])[:12]
print('\ntop parts by triangle count:')
for p in big:
    print(f"  {p['tris']:7d} tris  bnd={p['boundary']:5d} nm={p['nonmanifold']:4d} "
          f"vol={p['volume']:12.1f}  {p['name'][:60]}")
areas = sorted((p['area'] for p in parts), reverse=True)
print(f'\nlargest part area share={areas[0] / total_area:.3f} '
      f'top10_area_share={sum(areas[:10]) / total_area:.3f}')
print(f'parts_with_zero_volume={sum(1 for p in parts if abs(p["volume"]) < 1e-6)}')
