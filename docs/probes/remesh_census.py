"""Does the proposed remesh actually target the parts that are still broken?

The proposal: merge vertices -> angle-aware decimate -> retriangulate -> recognise.
Two of those already exist (MeshWelder.Weld, Decimator.Decimate via g3 QEM). The
open question is whether the parts that STILL fail are broken in a way a remesh can fix.

Three failure classes need different tools:
  HOLES        -> boundary edges. Blender holes_fill can close these. Remesh CAN help.
  GAPS         -> no boundary edges, but faces that should meet do not. Merge-by-distance can
                  help only if the gap is small relative to the part.
  NON-MANIFOLD -> edges shared by >2 triangles. Dissolve/re-triangulate can make this worse.
  CLEAN        -> watertight and manifold. Nothing in a remesh can help; the problem is
                  downstream (fit/sew), not the mesh.

So: census each part. If the failures are CLEAN, the idea solves a problem that does not exist.
"""
import struct, sys, os
import numpy as np
from collections import defaultdict

PARTS = [
    ("Body217-6 (FIXED, delivered 74.1%)", r"C:/Users/Berke/Desktop/Lastik Solid/T1196/STL/T1196_ASMB - Body217-6.STL"),
    ("clamp_body0 (STILL BROKEN)",          r"C:/Users/Berke/Desktop/Meshsmith/fixtures/clamp_body0.stl"),
    ("Body328-1 (STILL BROKEN)",            r"C:/Users/Berke/Desktop/Lastik Solid/T1196/STL/T1196_ASMB - Body328-1.STL"),
    ("Body18-5 (STILL BROKEN)",             r"C:/Users/Berke/Desktop/Lastik Solid/T1196/STL/T1196_ASMB - Body18-5.STL"),
    ("washer (CLEAN CONTROL)",              r"C:/Users/Berke/Desktop/Meshsmith/fixtures/washer_r30_r10_h10.stl"),
]


def load_stl(path):
    data = open(path, "rb").read()
    n = struct.unpack("<I", data[80:84])[0]
    if 84 + n * 50 != len(data):
        raise ValueError("not a binary STL")
    d = np.frombuffer(data, dtype=np.uint8, offset=84).reshape(-1, 50)[:, 12:48]
    V = d.copy().view("<f4").reshape(-1, 3).astype(np.float64)
    return V


def census(name, path):
    V = load_stl(path)
    diag = float(np.linalg.norm(V.max(0) - V.min(0)))
    # weld at the pipeline's own tolerance: 1e-6 * soup diagonal
    soup_diag = diag
    weld = max(1e-9, 1e-6 * soup_diag)
    key = np.round(V / weld).astype(np.int64)
    _, inv, counts = np.unique(key, axis=0, return_inverse=True, return_counts=True)
    U = np.unique(key, axis=0).astype(np.float64) * weld
    F = inv.reshape(-1, 3)
    degenerate = (F[:, 0] == F[:, 1]) | (F[:, 1] == F[:, 2]) | (F[:, 0] == F[:, 2])
    F = F[~degenerate]

    em = defaultdict(int)
    for (i, j, k) in F:
        for u, v in ((i, j), (j, k), (k, i)):
            em[(min(u, v), max(u, v))] += 1
    boundary = sum(1 for c in em.values() if c == 1)
    nonman = sum(1 for c in em.values() if c > 2)

    # edge length stats - the gap a merge-by-distance would have to close
    lens = []
    for (u, v) in em:
        lens.append(float(np.linalg.norm(U[u] - U[v])))
    lens = np.array(lens) if lens else np.array([0.0])

    cls = "CLEAN" if boundary == 0 and nonman == 0 else ("HOLES" if boundary else "NON-MANIFOLD")
    print(f"\n{name}")
    print(f"  tris={len(F):6d}  verts={len(U):6d}  diag={diag:8.1f} mm  tris/vert={len(F)/max(len(U),1):.2f}")
    print(f"  boundary_edges={boundary:5d}   non_manifold_edges={nonman:5d}   -> {cls}")
    print(f"  edge_len: p1={np.percentile(lens,1):6.3f}  p50={np.percentile(lens,50):6.3f}  "
          f"p99={np.percentile(lens,99):6.3f}  max={lens.max():7.3f} mm")
    return cls, boundary, nonman, len(F), diag


print("=" * 78)
print("Is a remesh aimed at the RIGHT problem?  (mesh-only census)")
print("=" * 78)
rows = []
for name, p in PARTS:
    if not os.path.exists(p):
        print(f"\n{name}: FILE MISSING ({p})")
        continue
    rows.append((name,) + census(name, p))

print("\n" + "=" * 78)
print("VERDICT")
print("=" * 78)
broken = [r for r in rows if "BROKEN" in r[0]]
for r in broken:
    name, cls = r[0], r[1]
    print(f"  {name:42s} {cls}")
print()
clean_broken = [r for r in broken if r[1] == "CLEAN"]
if clean_broken:
    print(f"  {len(clean_broken)} of {len(broken)} broken parts are WATERTIGHT + MANIFOLD.")
    print("  A vertex-merge / decimate / retriangulate pass has no defect to repair there.")
    print("  Their failure is downstream (fit + sew), not in the mesh.")
else:
    print(f"  All broken parts carry mesh defects a remesh COULD address.")
