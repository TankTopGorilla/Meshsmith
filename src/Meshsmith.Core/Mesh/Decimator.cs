using Meshsmith.Core.Geometry;

namespace Meshsmith.Core.Mesh;

/// <summary>
/// Bounded decimation for meshes too dense to classify. The classifer's fits are per-triangle and
/// its region growing is quadratic-ish in the triangle count, so a 386 k-triangle part never
/// finishes; a reduced mesh still carries the surfaces the fits have to see, which is why the
/// reduction happens BEFORE recognition and not after it.
///
/// geometry3Sharp's <see cref="g3.Reducer"/> is a quadric-error collapse: it minimizes the
/// deviation it introduces (that is the point of the quadric), preserves boundary shape, and keeps
/// the mesh closed on a closed input - measured on the 386,266-triangle knob: 60,000 triangles in
/// 1.08 s, still closed, one body.
/// </summary>
public static class Decimator
{
    /// <summary>Reduce to at most <paramref name="targetTriangles"/> triangles and re-establish the
    /// mesh invariants g3 can break at a collapse boundary (degenerate triangles, winding). The
    /// caller gets a mesh the rest of the pipeline can treat exactly like a read one.
    /// When <paramref name="preserveFeatureEdges"/> is <c>true</c>, open boundary edges and sharp
    /// dihedral creases (<c>&gt;= featureCreaseAngleDeg</c>) are constrained on the g3 mesh before
    /// quadric collapse so mechanical edges (flanges, bore rims, steps) remain crisp.</summary>
    public static MeshData Decimate(
        MeshData mesh,
        int targetTriangles,
        RepairOptions? repair = null,
        bool preserveFeatureEdges = false,
        double featureCreaseAngleDeg = 35.0)
    {
        if (mesh.TriangleCount == 0) return mesh;

        // Nothing to do below ~8 triangles: a collapse that far has no surfaces left to fit, and g3
        // dislikes targets it cannot reach.
        int target = Math.Max(8, Math.Min(targetTriangles, mesh.TriangleCount));
        if (target >= mesh.TriangleCount) return mesh;

        var dm = new g3.DMesh3();
        foreach (var v in mesh.Vertices) dm.AppendVertex(new g3.Vector3d(v.X, v.Y, v.Z));
        for (int t = 0; t < mesh.TriangleCount; t++)
            dm.AppendTriangle(mesh.Indices[t * 3], mesh.Indices[t * 3 + 1], mesh.Indices[t * 3 + 2]);

        if (!preserveFeatureEdges)
        {
            // One ReduceToTriangleCount call drains g3's collapse queue and can stop short of the target
            // (measured: a 16,384-triangle torus asked for 8,192 stopped at 8,502). A fresh reducer
            // rebuilds the queue on the collapsed topology and keeps it going; the loop stops the moment
            // a pass makes no progress, so a mesh that genuinely cannot collapse further is returned as
            // it is.
            for (int pass = 0; pass < 8 && dm.TriangleCount > target; pass++)
            {
                int before = dm.TriangleCount;
                var reducer = new g3.Reducer(dm)
                {
                    PreserveBoundaryShape = true,
                    MinimizeQuadricPositionError = true
                };
                reducer.ReduceToTriangleCount(target);
                if (dm.TriangleCount >= before) break;
            }
        }
        else
        {
            double creaseDeg = double.IsFinite(featureCreaseAngleDeg)
                ? Math.Clamp(featureCreaseAngleDeg, 1.0, 179.0)
                : 35.0;
            double creaseRad = creaseDeg * Math.PI / 180.0;

            // Phase 1: Strictly lock open boundary edges and sharp creases (NoFlip | NoCollapse)
            // with pinned endpoints so planar/cylindrical interiors simplify while every sharp edge
            // and bore rim remains intact.
            for (int pass = 0; pass < 6 && dm.TriangleCount > target; pass++)
            {
                int before = dm.TriangleCount;
                var constraints = BuildFeatureConstraints(dm, creaseRad, lockCreaseCollapse: true);
                var reducer = new g3.Reducer(dm)
                {
                    PreserveBoundaryShape = true,
                    MinimizeQuadricPositionError = true
                };
                reducer.SetExternalConstraints(constraints);
                reducer.ReduceToTriangleCount(target);
                if (dm.TriangleCount >= before) break;
            }

            // Phase 2: If strict crease locking stalled above target (e.g. a very densely subdivided
            // box reduced aggressively), allow quadric-guided collapses ALONG smooth 2-valent crease
            // chains (same FixedSetID) while keeping all corner vertices pinned, all open boundaries
            // locked, and cross-crease collapses/flips forbidden.
            for (int pass = 0; pass < 4 && dm.TriangleCount > target; pass++)
            {
                int before = dm.TriangleCount;
                var constraints = BuildFeatureConstraints(dm, creaseRad, lockCreaseCollapse: false);
                var reducer = new g3.Reducer(dm)
                {
                    PreserveBoundaryShape = true,
                    MinimizeQuadricPositionError = true,
                    AllowCollapseFixedVertsWithSameSetID = true
                };
                reducer.SetExternalConstraints(constraints);
                reducer.ReduceToTriangleCount(target);
                if (dm.TriangleCount >= before) break;
            }
        }

        // g3 keeps the vertices it collapsed away as dead slots; compact them so the index space
        // matches the vertex array the rest of the core expects.
        var vertices = new List<Vec3>(dm.VertexCount);
        var map = new int[dm.MaxVertexID];
        Array.Fill(map, -1);
        foreach (int vid in dm.VertexIndices())
        {
            var p = dm.GetVertex(vid);
            map[vid] = vertices.Count;
            vertices.Add(new Vec3(p.x, p.y, p.z));
        }

        var indices = new List<int>(dm.TriangleCount * 3);
        foreach (int ti in dm.TriangleIndices())
        {
            var tri = dm.GetTriangle(ti);
            indices.Add(map[tri.a]);
            indices.Add(map[tri.b]);
            indices.Add(map[tri.c]);
        }

        var reduced = new MeshData { Vertices = vertices.ToArray(), Indices = indices.ToArray() };

        // A quadric collapse can leave a sliver triangle where two collapses met. The existing repair
        // already drops degenerates, restores winding and closes what it can, so the decimated mesh
        // goes through the same door as a read one instead of a second, weaker path.
        var (repaired, _) = MeshRepair.Repair(reduced, repair ?? new RepairOptions());
        return repaired;
    }

    private static g3.MeshConstraints BuildFeatureConstraints(
        g3.DMesh3 dm,
        double creaseAngleRad,
        bool lockCreaseCollapse)
    {
        var constraints = new g3.MeshConstraints();
        var boundaryEdges = new List<int>();
        var creaseEdges = new List<int>();

        foreach (int eid in dm.EdgeIndices())
        {
            if (dm.IsBoundaryEdge(eid))
            {
                boundaryEdges.Add(eid);
                continue;
            }

            var et = dm.GetEdgeT(eid);
            if (et.a < 0 || et.b < 0) continue;

            var g0 = dm.GetTriNormal(et.a);
            var g1 = dm.GetTriNormal(et.b);
            var n0 = new Vec3(g0.x, g0.y, g0.z);
            var n1 = new Vec3(g1.x, g1.y, g1.z);
            if (MeshTopology.UnsignedDihedralRad(n0, n1) >= creaseAngleRad)
                creaseEdges.Add(eid);
        }

        var lockedEdge = new g3.EdgeConstraint(g3.EdgeRefineFlags.NoFlip | g3.EdgeRefineFlags.NoCollapse);

        if (lockCreaseCollapse)
        {
            foreach (int eid in boundaryEdges)
            {
                constraints.SetOrUpdateEdgeConstraint(eid, lockedEdge);
                var ev = dm.GetEdgeV(eid);
                constraints.SetOrUpdateVertexConstraint(ev.a, g3.VertexConstraint.Pinned);
                constraints.SetOrUpdateVertexConstraint(ev.b, g3.VertexConstraint.Pinned);
            }

            foreach (int eid in creaseEdges)
            {
                constraints.SetOrUpdateEdgeConstraint(eid, lockedEdge);
                var ev = dm.GetEdgeV(eid);
                constraints.SetOrUpdateVertexConstraint(ev.a, g3.VertexConstraint.Pinned);
                constraints.SetOrUpdateVertexConstraint(ev.b, g3.VertexConstraint.Pinned);
            }

            return constraints;
        }

        // Relaxed smooth-chain mode: keep open boundaries and crease corners strictly pinned,
        // while letting 2-valent smooth crease chains collapse along their shared crease set ID.
        var isBoundaryV = new HashSet<int>();
        foreach (int eid in boundaryEdges)
        {
            constraints.SetOrUpdateEdgeConstraint(eid, lockedEdge);
            var ev = dm.GetEdgeV(eid);
            isBoundaryV.Add(ev.a);
            isBoundaryV.Add(ev.b);
            constraints.SetOrUpdateVertexConstraint(ev.a, g3.VertexConstraint.Pinned);
            constraints.SetOrUpdateVertexConstraint(ev.b, g3.VertexConstraint.Pinned);
        }

        if (creaseEdges.Count == 0) return constraints;

        var vCreaseEdges = new Dictionary<int, List<int>>(creaseEdges.Count);
        foreach (int eid in creaseEdges)
        {
            var ev = dm.GetEdgeV(eid);
            if (!vCreaseEdges.TryGetValue(ev.a, out var la)) vCreaseEdges[ev.a] = la = new List<int>(2);
            la.Add(eid);
            if (!vCreaseEdges.TryGetValue(ev.b, out var lb)) vCreaseEdges[ev.b] = lb = new List<int>(2);
            lb.Add(eid);
        }

        var isCorner = new HashSet<int>();
        foreach (var (vid, inc) in vCreaseEdges)
        {
            if (isBoundaryV.Contains(vid) || inc.Count != 2)
            {
                isCorner.Add(vid);
                constraints.SetOrUpdateVertexConstraint(vid, g3.VertexConstraint.Pinned);
                continue;
            }

            // Pin sharp bends along a 2-valent crease chain.
            var p = dm.GetVertex(vid);
            var e0 = dm.GetEdgeV(inc[0]);
            var e1 = dm.GetEdgeV(inc[1]);
            int o0 = e0.a == vid ? e0.b : e0.a;
            int o1 = e1.a == vid ? e1.b : e1.a;
            var p0 = dm.GetVertex(o0);
            var p1 = dm.GetVertex(o1);
            var d0 = new Vec3(p.x - p0.x, p.y - p0.y, p.z - p0.z).Normalized();
            var d1 = new Vec3(p1.x - p.x, p1.y - p.y, p1.z - p.z).Normalized();
            if (d0.Length < 0.5 || d1.Length < 0.5 || MeshTopology.UnsignedDihedralRad(d0, d1) >= creaseAngleRad)
            {
                isCorner.Add(vid);
                constraints.SetOrUpdateVertexConstraint(vid, g3.VertexConstraint.Pinned);
            }
        }

        var visitedEdge = new HashSet<int>(creaseEdges.Count);
        var queue = new Queue<int>();
        foreach (int seedEdge in creaseEdges)
        {
            if (!visitedEdge.Add(seedEdge)) continue;

            int setId = constraints.AllocateSetID();
            var chainEdgeConstraint = new g3.EdgeConstraint(g3.EdgeRefineFlags.NoFlip)
            {
                TrackingSetID = setId
            };
            var chainVtxConstraint = new g3.VertexConstraint(true, setId);

            queue.Enqueue(seedEdge);
            while (queue.Count > 0)
            {
                int eid = queue.Dequeue();
                constraints.SetOrUpdateEdgeConstraint(eid, chainEdgeConstraint);

                var ev = dm.GetEdgeV(eid);
                for (int end = 0; end < 2; end++)
                {
                    int vid = end == 0 ? ev.a : ev.b;
                    if (isCorner.Contains(vid)) continue;
                    constraints.SetOrUpdateVertexConstraint(vid, chainVtxConstraint);
                    if (!vCreaseEdges.TryGetValue(vid, out var inc)) continue;
                    foreach (int nextEdge in inc)
                        if (visitedEdge.Add(nextEdge))
                            queue.Enqueue(nextEdge);
                }
            }
        }

        return constraints;
    }
}
