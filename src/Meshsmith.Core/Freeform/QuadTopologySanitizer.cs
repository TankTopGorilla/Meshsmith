using Meshsmith.Core.Geometry;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Enforces strict 2-manifold pure-quad invariants on remesher output before SubD / NURBS surfacing:
/// drops degenerate quads, eliminates non-manifold edges, retains significant connected components,
/// unifies CCW winding, splits bowtie pinch vertices, and collapses degenerate valence-2 interior vertices.
/// </summary>
public static class QuadTopologySanitizer
{
    public static QuadMesh Sanitize(QuadMesh input, bool keepLargestComponentOnly = true)
    {
        if (input.Quads.Length == 0 || input.Vertices.Length == 0)
            return input;

        // 1. Drop degenerate or non-finite quads
        var valid = new List<int[]>(input.Quads.Length);
        foreach (var q in input.Quads)
        {
            if (q.Length != 4) continue;
            if (q[0] < 0 || q[1] < 0 || q[2] < 0 || q[3] < 0 ||
                q[0] >= input.Vertices.Length || q[1] >= input.Vertices.Length ||
                q[2] >= input.Vertices.Length || q[3] >= input.Vertices.Length)
                continue;
            if (q[0] == q[1] || q[1] == q[2] || q[2] == q[3] || q[3] == q[0] || q[0] == q[2] || q[1] == q[3])
                continue;
            var v0 = input.Vertices[q[0]];
            var v1 = input.Vertices[q[1]];
            var v2 = input.Vertices[q[2]];
            var v3 = input.Vertices[q[3]];
            if (!v0.IsFinite || !v1.IsFinite || !v2.IsFinite || !v3.IsFinite) continue;
            double area = 0.5 * (Vec3.Cross(v1 - v0, v2 - v0).Length + Vec3.Cross(v2 - v0, v3 - v0).Length);
            if (area <= 1e-12) continue;
            valid.Add((int[])q.Clone());
        }

        if (valid.Count == 0)
            return new QuadMesh([], []);

        // 2. Drop quads causing non-manifold edges (> 2 incident faces)
        var edgeFaces = new Dictionary<(int, int), List<int>>(valid.Count * 2);
        for (int qi = 0; qi < valid.Count; qi++)
        {
            var q = valid[qi];
            for (int e = 0; e < 4; e++)
            {
                var key = QuadMesh.EdgeKey(q[e], q[(e + 1) & 3]);
                if (!edgeFaces.TryGetValue(key, out var list))
                    edgeFaces[key] = list = new List<int>(2);
                list.Add(qi);
            }
        }

        var drop = new bool[valid.Count];
        foreach (var kv in edgeFaces)
        {
            if (kv.Value.Count > 2)
            {
                for (int k = 2; k < kv.Value.Count; k++)
                    drop[kv.Value[k]] = true;
            }
        }

        var kept = new List<int[]>(valid.Count);
        for (int i = 0; i < valid.Count; i++)
            if (!drop[i]) kept.Add(valid[i]);

        // 3. Connected components + unified BFS winding per component
        edgeFaces.Clear();
        for (int qi = 0; qi < kept.Count; qi++)
        {
            var q = kept[qi];
            for (int e = 0; e < 4; e++)
            {
                var key = QuadMesh.EdgeKey(q[e], q[(e + 1) & 3]);
                if (!edgeFaces.TryGetValue(key, out var list))
                    edgeFaces[key] = list = new List<int>(2);
                list.Add(qi);
            }
        }

        var visited = new bool[kept.Count];
        var comps = new List<List<int>>();
        var dq = new Queue<int>();

        for (int s = 0; s < kept.Count; s++)
        {
            if (visited[s]) continue;
            var comp = new List<int>();
            visited[s] = true;
            dq.Enqueue(s);
            while (dq.Count > 0)
            {
                int u = dq.Dequeue();
                comp.Add(u);
                var q = kept[u];
                for (int e = 0; e < 4; e++)
                {
                    int a = q[e], b = q[(e + 1) & 3];
                    var key = QuadMesh.EdgeKey(a, b);
                    foreach (int nb in edgeFaces[key])
                    {
                        if (visited[nb]) continue;
                        var nq = kept[nb];
                        bool sameDir = false;
                        for (int ne = 0; ne < 4; ne++)
                            if (nq[ne] == a && nq[(ne + 1) & 3] == b) { sameDir = true; break; }
                        if (sameDir) Array.Reverse(nq);
                        visited[nb] = true;
                        dq.Enqueue(nb);
                    }
                }
            }
            comps.Add(comp);
        }

        comps.Sort((a, b) => b.Count.CompareTo(a.Count));
        var oriented = new List<int[]>();
        int maxCount = comps.Count > 0 ? comps[0].Count : 0;
        for (int ci = 0; ci < comps.Count; ci++)
        {
            if (ci > 0 && (keepLargestComponentOnly || comps[ci].Count < Math.Max(16, (int)(maxCount * 0.05))))
                continue;
            foreach (int idx in comps[ci])
                oriented.Add(kept[idx]);
        }

        // 4. Split bowtie (vertex-non-manifold) vertices so every vertex has ONE single fan
        var verts = new List<Vec3>(input.Vertices);
        var vQuads = new Dictionary<int, List<int>>(verts.Count);
        for (int qi = 0; qi < oriented.Count; qi++)
        {
            foreach (int v in oriented[qi])
            {
                if (!vQuads.TryGetValue(v, out var list))
                    vQuads[v] = list = new List<int>(4);
                list.Add(qi);
            }
        }

        foreach (var (v, qList) in vQuads)
        {
            if (qList.Count <= 1) continue;
            var localSeen = new HashSet<int>();
            var fans = new List<List<int>>();
            foreach (int sq in qList)
            {
                if (!localSeen.Add(sq)) continue;
                var fan = new List<int>();
                dq.Enqueue(sq);
                while (dq.Count > 0)
                {
                    int cq = dq.Dequeue();
                    fan.Add(cq);
                    var (prev, next) = NeighborsInQuad(oriented[cq], v);
                    foreach (int oq in qList)
                    {
                        if (localSeen.Contains(oq)) continue;
                        var (op, on) = NeighborsInQuad(oriented[oq], v);
                        if (op == next || on == prev || op == prev || on == next)
                        {
                            localSeen.Add(oq);
                            dq.Enqueue(oq);
                        }
                    }
                }
                fans.Add(fan);
            }
            if (fans.Count > 1)
            {
                for (int fi = 1; fi < fans.Count; fi++)
                {
                    int newV = verts.Count;
                    // Nudge the split bowtie vertex slightly toward its own fan centroid so the two
                    // disconnected corners do not sit at identical 3D coordinates (which becomes a
                    // zero-thickness non-manifold pinch in Parasolid/SolidWorks when solidified).
                    var fanCenter = Vec3.Zero;
                    int fanPts = 0;
                    foreach (int qi in fans[fi])
                    {
                        foreach (int c in oriented[qi])
                        {
                            if (c == v) continue;
                            fanCenter += verts[c];
                            fanPts++;
                        }
                    }
                    var nudged = verts[v];
                    if (fanPts > 0)
                    {
                        var dir = (fanCenter / fanPts) - verts[v];
                        double dLen = dir.Length;
                        if (dLen > 1e-6)
                            nudged = verts[v] + dir * Math.Min(0.15, 0.8 / dLen);
                    }
                    verts.Add(nudged);
                    foreach (int qi in fans[fi])
                        for (int c = 0; c < 4; c++)
                            if (oriented[qi][c] == v) oriented[qi][c] = newV;
                }
            }
        }

        // 5. Compact unused vertices and build topology
        var result = Compact(verts, oriented);

        // 6. Collapse any interior valence-2 doublet vertices (2 quads sharing 2 adjacent edges at v)
        result = CollapseInteriorDoublets(result);

        // 7. For each closed quad component independently, ensure positive signed volume (outward normals)
        OrientClosedComponentsOutward(result);

        return result;
    }

    private static QuadMesh CollapseInteriorDoublets(QuadMesh qm)
    {
        // A doublet is an interior vertex of valence 2: two quads (v, a, c, b) and (v, b, d, a)
        // share both edges (v, a) and (v, b). Merging them into one quad (a, c, b, d) removes the
        // singular valence-2 vertex cleanly.
        bool anyDoublet = false;
        for (int v = 0; v < qm.Vertices.Length; v++)
        {
            if (qm.VertexUsed[v] && !qm.IsBoundaryVertex[v] && qm.VertexValence[v] == 2 && qm.RingQuads[v].Length == 2)
            {
                anyDoublet = true;
                break;
            }
        }
        if (!anyDoublet) return qm;

        var removed = new bool[qm.Quads.Length];
        var added = new List<int[]>();
        for (int v = 0; v < qm.Vertices.Length; v++)
        {
            if (!qm.VertexUsed[v] || qm.IsBoundaryVertex[v] || qm.VertexValence[v] != 2 || qm.RingQuads[v].Length != 2)
                continue;
            int q0 = qm.RingQuads[v][0];
            int q1 = qm.RingQuads[v][1];
            if (removed[q0] || removed[q1]) continue;

            // q0 has corners (v, a, c, b), q1 has corners (v, b, d, a)
            int a = qm.RingP[v][0];
            int b = qm.RingP[v][1];
            int c = qm.RingQ[v][0];
            int d = qm.RingQ[v][1];
            if (a == b || a == c || a == d || b == c || b == d || c == d) continue;

            removed[q0] = true;
            removed[q1] = true;
            added.Add([a, c, b, d]);
        }

        if (added.Count == 0) return qm;

        var nextQuads = new List<int[]>(qm.Quads.Length);
        for (int i = 0; i < qm.Quads.Length; i++)
            if (!removed[i]) nextQuads.Add((int[])qm.Quads[i].Clone());
        nextQuads.AddRange(added);

        return Compact(qm.Vertices, nextQuads);
    }

    private static void OrientClosedComponentsOutward(QuadMesh qm)
    {
        int nQuads = qm.Quads.Length;
        if (nQuads == 0) return;

        var edgeToQuads = new Dictionary<(int, int), List<int>>(nQuads * 2);
        for (int qi = 0; qi < nQuads; qi++)
        {
            var q = qm.Quads[qi];
            for (int e = 0; e < 4; e++)
            {
                var key = QuadMesh.EdgeKey(q[e], q[(e + 1) & 3]);
                if (!edgeToQuads.TryGetValue(key, out var list))
                    edgeToQuads[key] = list = new List<int>(2);
                list.Add(qi);
            }
        }

        var visited = new bool[nQuads];
        var queue = new Queue<int>();
        var comp = new List<int>();
        bool anyFlipped = false;

        for (int seed = 0; seed < nQuads; seed++)
        {
            if (visited[seed]) continue;
            comp.Clear();
            visited[seed] = true;
            queue.Enqueue(seed);
            bool hasOpenEdge = false;

            while (queue.Count > 0)
            {
                int u = queue.Dequeue();
                comp.Add(u);
                var q = qm.Quads[u];
                for (int e = 0; e < 4; e++)
                {
                    var list = edgeToQuads[QuadMesh.EdgeKey(q[e], q[(e + 1) & 3])];
                    if (list.Count != 2) hasOpenEdge = true;
                    foreach (int nb in list)
                    {
                        if (!visited[nb])
                        {
                            visited[nb] = true;
                            queue.Enqueue(nb);
                        }
                    }
                }
            }

            if (!hasOpenEdge && SignedVolume(qm.Vertices, qm.Quads, comp) < 0)
            {
                foreach (int qi in comp) Array.Reverse(qm.Quads[qi]);
                anyFlipped = true;
            }
        }

        if (anyFlipped)
            qm.RebuildTopology();
    }

    private static double SignedVolume(Vec3[] vertices, int[][] quads, List<int> componentQuads)
    {
        double v = 0;
        foreach (int qi in componentQuads)
        {
            var q = quads[qi];
            var p0 = vertices[q[0]];
            var p1 = vertices[q[1]];
            var p2 = vertices[q[2]];
            var p3 = vertices[q[3]];
            v += Vec3.Dot(p0, Vec3.Cross(p1, p2)) + Vec3.Dot(p0, Vec3.Cross(p2, p3));
        }
        return v / 6.0;
    }

    private static (int Prev, int Next) NeighborsInQuad(int[] q, int v)
    {
        for (int i = 0; i < 4; i++)
            if (q[i] == v) return (q[(i + 3) & 3], q[(i + 1) & 3]);
        throw new InvalidOperationException($"Vertex {v} not found in quad.");
    }

    private static QuadMesh Compact(IReadOnlyList<Vec3> verts, IReadOnlyList<int[]> quads)
    {
        var remap = new Dictionary<int, int>(verts.Count);
        var finalVerts = new List<Vec3>(verts.Count);
        var finalQuads = new int[quads.Count][];

        for (int qi = 0; qi < quads.Count; qi++)
        {
            var q = quads[qi];
            var nq = new int[4];
            for (int c = 0; c < 4; c++)
            {
                if (!remap.TryGetValue(q[c], out int nv))
                {
                    nv = finalVerts.Count;
                    remap[q[c]] = nv;
                    finalVerts.Add(verts[q[c]]);
                }
                nq[c] = nv;
            }
            finalQuads[qi] = nq;
        }
        return new QuadMesh(finalVerts.ToArray(), finalQuads);
    }
}
