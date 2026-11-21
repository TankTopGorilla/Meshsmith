"""Does ANGLE-AWARE (planar) decimation beat QEM on the parts that still fail?

The proposal's real bet is not "decimate" (the pipeline already does QEM, and I measured that
dropping Body328-1 from 7914 to 2000 triangles changed delivered=0.0% to delivered=0.0%).
The bet is "decimate in a way that PRESERVES PLANAR REGIONS", so that face identification has
large clean patches to find instead of a fine tessellation to aggregate.

Blender's Decimate modifier has:
  COLLAPSE (QEM, what the pipeline already uses)
  UNSUBDIV  (un-subdivide pairs)
  DISSOLVE / 'DISSOLVE' with delimit=ANGLE  -> THIS is angle-aware planar merging: it dissolves
             edges whose dihedral is below `angle_limit`, merging coplanar triangles into ngons.

So: run Blender DISSOLVE with several angle limits, export, and compare:
  triangles before/after, and how much AREA ends up in large planar patches.
That is the metric that decides whether recognition has more to work with.
"""
import bpy, bmesh, sys, os, math
from mathutils import Vector

PARTS = [
    ("clamp_body0", r"C:/Users/Berke/Desktop/Meshsmith/fixtures/clamp_body0.stl"),
    ("Body328-1",   r"C:/Users/Berke/Desktop/Lastik Solid/T1196/STL/T1196_ASMB - Body328-1.STL"),
]
ANGLES = [1, 5, 15, 30]

out_dir = os.path.join(os.environ.get("TMPDIR", "/tmp"), "blender_remesh")
os.makedirs(out_dir, exist_ok=True)


def clear():
    bpy.ops.wm.read_factory_settings(use_empty=True)


def load_stl(path):
    bpy.ops.wm.stl_import(filepath=path)


def patch_stats(obj):
    """Largest connected coplanar patches: BFS over faces joined when normals agree within 1 deg."""
    me = obj.data
    me.calc_loop_triangles()
    # face adjacency via edges
    import collections
    edge_faces = collections.defaultdict(list)
    for p in me.polygons:
        for ek in p.edge_keys:
            edge_faces[tuple(sorted(ek))].append(p.index)
    adj = collections.defaultdict(list)
    for fs in edge_faces.values():
        if len(fs) == 2:
            adj[fs[0]].append(fs[1]); adj[fs[1]].append(fs[0])
    nrm = [p.normal.copy() for p in me.polygons]
    area = [p.area for p in me.polygons]
    cosl = math.cos(math.radians(1.0))
    seen = [False] * len(me.polygons)
    patches = []
    for i in range(len(me.polygons)):
        if seen[i]:
            continue
        stack = [i]; seen[i] = True; tot = 0.0; cnt = 0
        while stack:
            k = stack.pop(); tot += area[k]; cnt += 1
            for s in adj[k]:
                if not seen[s] and nrm[s].dot(nrm[k]) >= cosl:
                    seen[s] = True; stack.append(s)
        patches.append((tot, cnt))
    total_area = sum(area)
    patches.sort(reverse=True)
    big = sum(a for a, c in patches if c >= 16)
    return len(me.polygons), total_area, len(patches), big / total_area * 100 if total_area else 0


def report(tag, obj):
    nfaces, area, npatches, bigshare = patch_stats(obj)
    me = obj.data
    me.calc_loop_triangles()
    print(f"  {tag:22s} polys={nfaces:6d} tris={len(me.loop_triangles):6d} "
          f"patches={npatches:6d} area_in_16+poly_patches={bigshare:5.1f}%")


print("=" * 90)
print("BLENDER angle-aware planar dissolve vs the mesh as-is")
print("=" * 90)

for name, path in PARTS:
    if not os.path.exists(path):
        print(f"\n{name}: MISSING"); continue
    print(f"\n--- {name}")
    clear()
    load_stl(path)
    obj = bpy.context.selected_objects[0]
    report("as-is", obj)

    for ang in ANGLES:
        clear()
        load_stl(path)
        obj = bpy.context.selected_objects[0]
        bpy.context.view_layer.objects.active = obj
        m = obj.modifiers.new(name="dec", type='DECIMATE')
        m.decimate_type = 'DISSOLVE'
        m.angle_limit = math.radians(ang)
        bpy.ops.object.modifier_apply(modifier=m.name)
        # ngons -> triangles, as any downstream triangulated consumer would see it
        bm = bmesh.new(); bm.from_mesh(obj.data)
        bmesh.ops.triangulate(bm, faces=bm.faces[:])
        bm.to_mesh(obj.data); bm.free()
        report(f"dissolve {ang}deg", obj)

print("\nInterpretation: 'area_in_16+poly_patches' is how much surface sits in planar patches of")
print(">=16 faces - the size the pipeline's MinPieceTriangles=16 floor considers a real face.")
