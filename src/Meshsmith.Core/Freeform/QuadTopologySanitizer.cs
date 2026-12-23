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

        var verts = new List<Vec3>(input.Vertices);

        // 0. Pre-drop sawtooth-free repair: weld collapsed/pinched boundary degenerate quads
        //    (e.g., [a, a, b, c], [a, b, a, d], or zero-area pinched boundary quads) along the
        //    boundary rather than deleting them and biting rectangular notches out of openings.
        var preQuads = new List<int[]>(input.Quads.Length);
        foreach (var q in input.Quads)
        {
            if (q.Length != 4) continue;
            if (q[0] < 0 || q[1] < 0 || q[2] < 0 || q[3] < 0 ||
                q[0] >= verts.Count || q[1] >= verts.Count ||
                q[2] >= verts.Count || q[3] >= verts.Count)
                continue;
            if (!verts[q[0]].IsFinite || !verts[q[1]].IsFinite ||
                !verts[q[2]].IsFinite || !verts[q[3]].IsFinite)
                continue;
            preQuads.Add((int[])q.Clone());
        }

        if (preQuads.Count == 0)
            return new QuadMesh([], []);

        CollapseBoundaryDoubletsAndDegenerateQuads(verts, preQuads);

        // 1. Drop any remaining unrepairable degenerate or zero-area quads
        var valid = new List<int[]>(preQuads.Count);
        foreach (var q in preQuads)
        {
            if (q[0] == q[1] || q[1] == q[2] || q[2] == q[3] || q[3] == q[0] || q[0] == q[2] || q[1] == q[3])
                continue;
            var v0 = verts[q[0]];
            var v1 = verts[q[1]];
            var v2 = verts[q[2]];
            var v3 = verts[q[3]];
            if (!v0.IsFinite || !v1.IsFinite || !v2.IsFinite || !v3.IsFinite) continue;
            double area = 0.5 * (Vec3.Cross(v1 - v0, v2 - v0).Length + Vec3.Cross(v2 - v0, v3 - v0).Length);
            if (area <= 1e-12) continue;
            valid.Add(q);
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

        // 6. Collapse interior valence-2 doublets and boundary-touching pinched doublets iteratively
        for (int pass = 0; pass < 6; pass++)
        {
            int beforeQuads = result.Quads.Length;
            result = CollapseInteriorDoublets(result);
            result = CollapsePinchedBoundaryDoublets(result);
            if (result.Quads.Length == beforeQuads)
                break;
        }

        // 7. For each closed quad component independently, ensure positive signed volume (outward normals)
        OrientClosedComponentsOutward(result);

        return result;
    }

    /// <summary>
    /// Repairs degenerate quads with 2 adjacent repeated vertices (<c>[a, a, b, c]</c>),
    /// opposite repeated vertices (<c>[a, b, a, d]</c>), or boundary-touching zero-area/pinched
    /// quads by welding the short degenerate edge along the boundary rather than deleting the quad
    /// and biting a rectangular notch out of an opening.
    /// </summary>
    internal static void CollapseBoundaryDoubletsAndDegenerateQuads(List<Vec3> verts, List<int[]> quads)
    {
        if (quads.Count == 0) return;

        var alive = new bool[quads.Count];
        Array.Fill(alive, true);

        // Compute average positive edge length for scale-invariant short-edge thresholds
        double edgeSum = 0.0;
        int edgeCnt = 0;
        for (int qi = 0; qi < quads.Count; qi++)
        {
            var q = quads[qi];
            for (int e = 0; e < 4; e++)
            {
                int u = q[e], v = q[(e + 1) & 3];
                if (u == v) continue;
                double l = (verts[v] - verts[u]).Length;
                if (l > 1e-12) { edgeSum += l; edgeCnt++; }
            }
        }
        double avgEdge = edgeCnt > 0 ? edgeSum / edgeCnt : 1.0;
        double shortEps = Math.Max(avgEdge * 1e-4, 1e-6);

        // Fast path: skip adjacency construction when every quad is already valid and non-degenerate.
        bool anyCandidate = false;
        for (int qi = 0; qi < quads.Count; qi++)
        {
            var q = quads[qi];
            if (q[0] == q[1] || q[1] == q[2] || q[2] == q[3] || q[3] == q[0] || q[0] == q[2] || q[1] == q[3])
            {
                anyCandidate = true;
                break;
            }
            if (QuadAreaRaw(verts, q) <= 1e-12)
            {
                anyCandidate = true;
                break;
            }
            for (int e = 0; e < 4; e++)
            {
                if ((verts[q[(e + 1) & 3]] - verts[q[e]]).Length <= shortEps)
                {
                    anyCandidate = true;
                    break;
                }
            }
            if (anyCandidate) break;
        }
        if (!anyCandidate) return;

        for (int pass = 0; pass < 8; pass++)
        {
            bool changed = false;

            var edgeToQuads = BuildEdgeMap(quads, alive);

            for (int qi = 0; qi < quads.Count; qi++)
            {
                if (!alive[qi]) continue;
                var q = quads[qi];

                // Case 1: Quad with 2 adjacent repeated vertices -> 3-vertex collapsed quad [a, a, b, c]
                if (TryExtractThreeDistinctVertices(q, out int u, out int v, out int w))
                {
                    if (TryRepairCollapsedTriangleQuad(qi, u, v, w, verts, quads, alive, edgeToQuads))
                    {
                        changed = true;
                        edgeToQuads = BuildEdgeMap(quads, alive);
                    }
                    continue;
                }

                // Case 2: Opposite repeated vertices [a, b, a, d] (or [b, a, d, a])
                if (q[0] == q[2] || q[1] == q[3])
                {
                    int shared = q[0] == q[2] ? q[0] : q[1];
                    int o0 = q[0] == q[2] ? q[1] : q[0];
                    int o1 = q[0] == q[2] ? q[3] : q[2];
                    if (o0 != o1 && o0 != shared && o1 != shared &&
                        CountOtherQuadsOnEdge(edgeToQuads, shared, o0, qi) >= 1 &&
                        CountOtherQuadsOnEdge(edgeToQuads, shared, o1, qi) >= 1 &&
                        TryWeldVertices(o0, o1, (verts[o0] + verts[o1]) * 0.5, qi, -1, shared, verts, quads, alive, edgeToQuads))
                    {
                        changed = true;
                        edgeToQuads = BuildEdgeMap(quads, alive);
                    }
                    else
                    {
                        alive[qi] = false;
                        changed = true;
                        edgeToQuads = BuildEdgeMap(quads, alive);
                    }
                    continue;
                }

                // Case 3: 4 distinct vertices — check if zero-area or collapsed short boundary edge
                double area = QuadAreaRaw(verts, q);
                double minEdge = double.MaxValue;
                int minEdgeIdx = 0;
                for (int e = 0; e < 4; e++)
                {
                    double l = (verts[q[(e + 1) & 3]] - verts[q[e]]).Length;
                    if (l < minEdge) { minEdge = l; minEdgeIdx = e; }
                }

                if (area > 1e-12 && minEdge > shortEps)
                    continue;

                if (TryRepairDegenerateFourVertexQuad(qi, q, minEdgeIdx, shortEps, avgEdge, verts, quads, alive, edgeToQuads))
                {
                    changed = true;
                    edgeToQuads = BuildEdgeMap(quads, alive);
                }
            }

            if (!changed) break;
        }

        int write = 0;
        for (int qi = 0; qi < quads.Count; qi++)
            if (alive[qi]) quads[write++] = quads[qi];
        if (write < quads.Count)
            quads.RemoveRange(write, quads.Count - write);
    }

    private static Dictionary<(int, int), List<int>> BuildEdgeMap(List<int[]> quads, bool[] alive)
    {
        var map = new Dictionary<(int, int), List<int>>(quads.Count * 2);
        for (int qi = 0; qi < quads.Count; qi++)
        {
            if (!alive[qi]) continue;
            var q = quads[qi];
            for (int e = 0; e < 4; e++)
            {
                int a = q[e], b = q[(e + 1) & 3];
                if (a == b) continue;
                var k = QuadMesh.EdgeKey(a, b);
                if (!map.TryGetValue(k, out var list))
                    map[k] = list = new List<int>(2);
                if (!list.Contains(qi)) list.Add(qi);
            }
        }
        return map;
    }

    private static bool TryExtractThreeDistinctVertices(int[] q, out int u, out int v, out int w)
    {
        u = v = w = -1;
        // Find adjacent equal pair q[i] == q[(i+1)&3] with remaining two vertices distinct
        for (int i = 0; i < 4; i++)
        {
            int a = q[i];
            int b = q[(i + 1) & 3];
            if (a != b) continue;
            int c = q[(i + 2) & 3];
            int d = q[(i + 3) & 3];
            if (c != a && d != a && c != d)
            {
                u = a; v = c; w = d;
                return true;
            }
            return false;
        }
        return false;
    }

    private static int CountOtherQuadsOnEdge(Dictionary<(int, int), List<int>> edgeToQuads, int a, int b, int excludeA, int excludeB = -1)
    {
        if (!edgeToQuads.TryGetValue(QuadMesh.EdgeKey(a, b), out var list))
            return 0;
        int cnt = 0;
        for (int i = 0; i < list.Count; i++)
        {
            int qi = list[i];
            if (qi != excludeA && qi != excludeB) cnt++;
        }
        return cnt;
    }

    private static bool TryRepairCollapsedTriangleQuad(
        int qi, int u, int v, int w,
        List<Vec3> verts, List<int[]> quads, bool[] alive,
        Dictionary<(int, int), List<int>> edgeToQuads)
    {
        // Three edges of collapsed triangle (u, v, w):
        // (u, v) opposite w, (v, w) opposite u, (w, u) opposite v.
        ReadOnlySpan<(int P, int Q, int Opp)> edges = [(u, v, w), (v, w, u), (w, u, v)];
        int openCount = 0;
        int openIdx = -1;
        for (int i = 0; i < 3; i++)
        {
            if (CountOtherQuadsOnEdge(edgeToQuads, edges[i].P, edges[i].Q, qi) == 0)
            {
                openCount++;
                openIdx = i;
            }
        }

        // Subcase 1A: Exact 1 open boundary edge (p, q) and 2 interior edges (p, opp), (q, opp).
        // Welding p and q together into their midpoint closes the triangle seamlessly along (m, opp).
        if (openCount == 1)
        {
            var (p, q, opp) = edges[openIdx];
            var mid = (verts[p] + verts[q]) * 0.5;
            if (TryWeldVertices(p, q, mid, qi, -1, opp, verts, quads, alive, edgeToQuads))
                return true;
        }

        // Subcase 1B: Protruding triangular ear (>= 2 open edges) -> remove cleanly (zero notch).
        if (openCount >= 2)
        {
            alive[qi] = false;
            return true;
        }

        // Subcase 1C: Adjacent collapsed 3-vertex quad sharing an edge (p, q) -> merge into 1 valid quad!
        for (int i = 0; i < 3; i++)
        {
            var (p, q, opp) = edges[i];
            if (!edgeToQuads.TryGetValue(QuadMesh.EdgeKey(p, q), out var list)) continue;
            if (list.Count != 2) continue;
            int nb = list[0] == qi ? list[1] : list[0];
            if (!alive[nb]) continue;
            if (!TryExtractThreeDistinctVertices(quads[nb], out int nu, out int nv, out int nw)) continue;

            int nbOpp = -1;
            if ((nu == p && nv == q) || (nu == q && nv == p)) nbOpp = nw;
            else if ((nv == p && nw == q) || (nv == q && nw == p)) nbOpp = nu;
            else if ((nw == p && nu == q) || (nw == q && nu == p)) nbOpp = nv;
            if (nbOpp < 0 || nbOpp == opp || nbOpp == p || nbOpp == q) continue;

            int[] merged = [opp, p, nbOpp, q];
            if (QuadAreaRaw(verts, merged) > 1e-12)
            {
                quads[qi] = merged;
                alive[nb] = false;
                return true;
            }
        }

        return false;
    }

    private static bool TryRepairDegenerateFourVertexQuad(
        int qi, int[] q, int minEdgeIdx, double shortEps, double avgEdge,
        List<Vec3> verts, List<int[]> quads, bool[] alive,
        Dictionary<(int, int), List<int>> edgeToQuads)
    {
        // Check if qi has 2 adjacent open edges meeting at an isolated corner c: [a, b, c, d]
        for (int ci = 0; ci < 4; ci++)
        {
            int a = q[(ci + 2) & 3];
            int b = q[(ci + 3) & 3];
            int c = q[ci];
            int d = q[(ci + 1) & 3];
            bool bcOpen = CountOtherQuadsOnEdge(edgeToQuads, b, c, qi) == 0;
            bool cdOpen = CountOtherQuadsOnEdge(edgeToQuads, c, d, qi) == 0;
            bool abInt = CountOtherQuadsOnEdge(edgeToQuads, a, b, qi) >= 1;
            bool daInt = CountOtherQuadsOnEdge(edgeToQuads, d, a, qi) >= 1;
            if (!bcOpen || !cdOpen || !abInt || !daInt) continue;

            // Corner c must not be used by any other quad
            if (VertexUsedByOtherQuad(c, qi, quads, alive)) continue;

            // Weld pinched diagonal (b, d) together so neighbors on (a, b) and (d, a) seam cleanly
            if ((verts[b] - verts[d]).Length <= avgEdge * 0.65 || QuadAreaRaw(verts, q) <= 1e-12)
            {
                if (TryWeldVertices(b, d, (verts[b] + verts[d]) * 0.5, qi, -1, a, verts, quads, alive, edgeToQuads))
                    return true;
            }
        }

        // Check for a collapsed boundary edge (u, v) whose opposite edge (w, z) is also open (pinched bridge)
        // or flat zero-height boundary sliver sitting on interior edge (w, z)
        int u = q[minEdgeIdx];
        int v = q[(minEdgeIdx + 1) & 3];
        int w = q[(minEdgeIdx + 2) & 3];
        int z = q[(minEdgeIdx + 3) & 3];

        bool uvOpen = CountOtherQuadsOnEdge(edgeToQuads, u, v, qi) == 0;
        bool wzOpen = CountOtherQuadsOnEdge(edgeToQuads, w, z, qi) == 0;
        bool vwOpen = CountOtherQuadsOnEdge(edgeToQuads, v, w, qi) == 0;
        bool zuOpen = CountOtherQuadsOnEdge(edgeToQuads, z, u, qi) == 0;

        // Flat sliver ear sticking out along interior edge (w, z) with 3 open edges
        if (uvOpen && vwOpen && zuOpen && !wzOpen)
        {
            alive[qi] = false;
            return true;
        }

        // Zero-height boundary sliver: (u, v) open, (w, z) interior, (u, z) & (v, w) both ultra-short
        if (uvOpen && !wzOpen &&
            (verts[u] - verts[z]).Length <= shortEps &&
            (verts[v] - verts[w]).Length <= shortEps)
        {
            if (TryDoubleWeldVertices(z, u, verts[z], w, v, verts[w], qi, verts, quads, alive, edgeToQuads))
                return true;
        }

        // Pinched slit quad with both (u, v) and (w, z) open and both short
        if (uvOpen && wzOpen && !vwOpen && !zuOpen &&
            (verts[u] - verts[v]).Length <= avgEdge * 0.45 &&
            (verts[w] - verts[z]).Length <= avgEdge * 0.45)
        {
            if (TryDoubleWeldVertices(u, v, (verts[u] + verts[v]) * 0.5, z, w, (verts[z] + verts[w]) * 0.5, qi, verts, quads, alive, edgeToQuads))
                return true;
        }

        return false;
    }

    private static bool VertexUsedByOtherQuad(int v, int excludeQi, List<int[]> quads, bool[] alive)
    {
        for (int qi = 0; qi < quads.Count; qi++)
        {
            if (!alive[qi] || qi == excludeQi) continue;
            var q = quads[qi];
            if (q[0] == v || q[1] == v || q[2] == v || q[3] == v) return true;
        }
        return false;
    }

    private static bool TryWeldVertices(
        int keepV, int dropV, Vec3 mergedPos,
        int excludeA, int excludeB, int allowedCommonNeighbor,
        List<Vec3> verts, List<int[]> quads, bool[] alive,
        Dictionary<(int, int), List<int>> edgeToQuads)
    {
        if (keepV == dropV) return false;

        // Collect all neighbors of keepV and dropV in remaining alive quads
        var keepNeighbors = new HashSet<int>();
        var dropNeighbors = new HashSet<int>();
        var affectedQuads = new List<int>();

        for (int qi = 0; qi < quads.Count; qi++)
        {
            if (!alive[qi] || qi == excludeA || qi == excludeB) continue;
            var q = quads[qi];
            bool hasKeep = q[0] == keepV || q[1] == keepV || q[2] == keepV || q[3] == keepV;
            bool hasDrop = q[0] == dropV || q[1] == dropV || q[2] == dropV || q[3] == dropV;
            if (hasKeep && hasDrop) return false; // Would collapse another quad!
            if (!hasKeep && !hasDrop) continue;

            affectedQuads.Add(qi);
            for (int e = 0; e < 4; e++)
            {
                int a = q[e], b = q[(e + 1) & 3];
                if (a == keepV && b != keepV) keepNeighbors.Add(b);
                else if (b == keepV && a != keepV) keepNeighbors.Add(a);
                if (a == dropV && b != dropV) dropNeighbors.Add(b);
                else if (b == dropV && a != dropV) dropNeighbors.Add(a);
            }
        }

        // Prevent creating non-manifold edges or pinching across holes
        foreach (int nb in dropNeighbors)
        {
            if (keepNeighbors.Contains(nb))
            {
                if (nb != allowedCommonNeighbor)
                    return false;
                int combined = CountOtherQuadsOnEdge(edgeToQuads, keepV, nb, excludeA, excludeB) +
                               CountOtherQuadsOnEdge(edgeToQuads, dropV, nb, excludeA, excludeB);
                if (combined > 2)
                    return false;
            }
        }

        // Verify every affected quad remains valid, non-degenerate, and non-inverted
        foreach (int qi in affectedQuads)
        {
            var q = quads[qi];
            var oldN = QuadNormalRaw(verts, q);
            var p0 = q[0] == keepV || q[0] == dropV ? mergedPos : verts[q[0]];
            var p1 = q[1] == keepV || q[1] == dropV ? mergedPos : verts[q[1]];
            var p2 = q[2] == keepV || q[2] == dropV ? mergedPos : verts[q[2]];
            var p3 = q[3] == keepV || q[3] == dropV ? mergedPos : verts[q[3]];
            double newArea = 0.5 * (Vec3.Cross(p1 - p0, p2 - p0).Length + Vec3.Cross(p2 - p0, p3 - p0).Length);
            if (!double.IsFinite(newArea) || newArea <= 1e-12)
                return false;
            if (oldN.Length > 0.5)
            {
                var newN = Vec3.Cross(p2 - p0, p3 - p1).Normalized();
                if (newN.Length < 0.5 || Vec3.Dot(oldN, newN) <= 0.0)
                    return false;
            }
        }

        // Apply weld cleanly
        verts[keepV] = mergedPos;
        foreach (int qi in affectedQuads)
        {
            var q = quads[qi];
            for (int c = 0; c < 4; c++)
                if (q[c] == dropV) q[c] = keepV;
        }
        if (excludeA >= 0) alive[excludeA] = false;
        if (excludeB >= 0) alive[excludeB] = false;
        return true;
    }

    private static bool TryDoubleWeldVertices(
        int keep1, int drop1, Vec3 pos1,
        int keep2, int drop2, Vec3 pos2,
        int excludeQi,
        List<Vec3> verts, List<int[]> quads, bool[] alive,
        Dictionary<(int, int), List<int>> edgeToQuads)
    {
        if (keep1 == drop1 || keep2 == drop2 || keep1 == keep2 || keep1 == drop2 || drop1 == keep2 || drop1 == drop2)
            return false;

        var affectedQuads = new List<int>();
        var edgeCounts = new Dictionary<(int, int), int>();

        for (int qi = 0; qi < quads.Count; qi++)
        {
            if (!alive[qi] || qi == excludeQi) continue;
            var q = quads[qi];
            int m0 = Remap(q[0]), m1 = Remap(q[1]), m2 = Remap(q[2]), m3 = Remap(q[3]);
            bool touched = m0 != q[0] || m1 != q[1] || m2 != q[2] || m3 != q[3] ||
                           q[0] == keep1 || q[1] == keep1 || q[2] == keep1 || q[3] == keep1 ||
                           q[0] == keep2 || q[1] == keep2 || q[2] == keep2 || q[3] == keep2;
            if (!touched) continue;

            if (m0 == m1 || m1 == m2 || m2 == m3 || m3 == m0 || m0 == m2 || m1 == m3)
                return false;

            var oldN = QuadNormalRaw(verts, q);
            var p0 = Pos(m0); var p1 = Pos(m1); var p2 = Pos(m2); var p3 = Pos(m3);
            double newArea = 0.5 * (Vec3.Cross(p1 - p0, p2 - p0).Length + Vec3.Cross(p2 - p0, p3 - p0).Length);
            if (!double.IsFinite(newArea) || newArea <= 1e-12)
                return false;
            if (oldN.Length > 0.5)
            {
                var newN = Vec3.Cross(p2 - p0, p3 - p1).Normalized();
                if (newN.Length < 0.5 || Vec3.Dot(oldN, newN) <= 0.0)
                    return false;
            }

            affectedQuads.Add(qi);
            int[] mq = [m0, m1, m2, m3];
            for (int e = 0; e < 4; e++)
            {
                var k = QuadMesh.EdgeKey(mq[e], mq[(e + 1) & 3]);
                edgeCounts[k] = edgeCounts.TryGetValue(k, out int c) ? c + 1 : 1;
            }
        }

        // Verify no non-manifold edges on any remapped edge
        foreach (var (k, c) in edgeCounts)
        {
            if (c > 2) return false;
            // Also check unaffected quads sharing the same edge (only possible when neither endpoint was drop1/drop2)
            if (k.Item1 != keep1 && k.Item1 != keep2 && k.Item2 != keep1 && k.Item2 != keep2)
                continue;
            if (edgeToQuads.TryGetValue(k, out var existing))
            {
                int extra = 0;
                foreach (int eqi in existing)
                    if (alive[eqi] && eqi != excludeQi && !affectedQuads.Contains(eqi))
                        extra++;
                if (c + extra > 2) return false;
            }
        }

        verts[keep1] = pos1;
        verts[keep2] = pos2;
        foreach (int qi in affectedQuads)
        {
            var q = quads[qi];
            for (int c = 0; c < 4; c++) q[c] = Remap(q[c]);
        }
        alive[excludeQi] = false;
        return true;

        int Remap(int v) => v == drop1 ? keep1 : v == drop2 ? keep2 : v;
        Vec3 Pos(int v) => v == keep1 ? pos1 : v == keep2 ? pos2 : verts[v];
    }

    private static double QuadAreaRaw(IReadOnlyList<Vec3> verts, int[] q)
    {
        var v0 = verts[q[0]]; var v1 = verts[q[1]]; var v2 = verts[q[2]]; var v3 = verts[q[3]];
        return 0.5 * (Vec3.Cross(v1 - v0, v2 - v0).Length + Vec3.Cross(v2 - v0, v3 - v0).Length);
    }

    private static Vec3 QuadNormalRaw(IReadOnlyList<Vec3> verts, int[] q)
    {
        return Vec3.Cross(verts[q[2]] - verts[q[0]], verts[q[3]] - verts[q[1]]).Normalized();
    }

    /// <summary>
    /// Collapses boundary-touching pinched V-slit doublets (2 boundary quads meeting at a pinched
    /// boundary apex <c>v</c> whose boundary arms fold back tightly) and pinched 2-open-edge
    /// boundary diamond quads by welding the pinched boundary pair rather than dropping quads.
    /// </summary>
    private static QuadMesh CollapsePinchedBoundaryDoublets(QuadMesh qm)
    {
        if (qm.OpenEdgeCount == 0 || qm.Quads.Length < 2)
            return qm;

        double edgeSum = 0.0;
        int edgeCnt = 0;
        for (int qi = 0; qi < qm.Quads.Length; qi++)
        {
            var q = qm.Quads[qi];
            for (int e = 0; e < 4; e++)
            {
                edgeSum += (qm.Vertices[q[(e + 1) & 3]] - qm.Vertices[q[e]]).Length;
                edgeCnt++;
            }
        }
        double avgEdge = edgeCnt > 0 ? edgeSum / edgeCnt : 1.0;
        double cosPinch = Math.Cos(35.0 * Math.PI / 180.0);

        var verts = new List<Vec3>(qm.Vertices);
        var quads = new List<int[]>(qm.Quads.Length);
        for (int qi = 0; qi < qm.Quads.Length; qi++)
            quads.Add((int[])qm.Quads[qi].Clone());
        var alive = new bool[quads.Count];
        Array.Fill(alive, true);

        var edgeToQuads = BuildEdgeMap(quads, alive);
        var touchedVert = new bool[verts.Count];
        bool changed = false;

        // 1. Pinched V-slit boundary doublet: boundary vertex v with exactly 2 incident quads
        //    q0 = [v, bOut, x, u] and q1 = [v, u, y, bIn] where (v->bOut) and (v->bIn) form an
        //    acute pinched slit (< 35 deg) with short gap |bOut - bIn| < 0.45 * avgEdge.
        //    Weld bOut <-> bIn into midpoint m and merge q0 + q1 into single quad [u, y, m, x].
        for (int v = 0; v < qm.Vertices.Length; v++)
        {
            if (touchedVert[v] || !qm.VertexUsed[v] || !qm.IsBoundaryVertex[v] || qm.RingQuads[v].Length != 2)
                continue;
            if (qm.RingP[v].Length != 3 || qm.RingQ[v].Length != 2)
                continue;

            int q0 = qm.RingQuads[v][0];
            int q1 = qm.RingQuads[v][1];
            if (!alive[q0] || !alive[q1]) continue;

            int bOut = qm.RingP[v][0];
            int u = qm.RingP[v][1];
            int bIn = qm.RingP[v][2];
            int x = qm.RingQ[v][0];
            int y = qm.RingQ[v][1];
            if (touchedVert[bOut] || touchedVert[bIn] || touchedVert[u] || touchedVert[x] || touchedVert[y])
                continue;
            if (bOut == bIn || bOut == u || bOut == x || bOut == y ||
                bIn == u || bIn == x || bIn == y || u == x || u == y || x == y)
                continue;

            // Guarantee edges of the merged quad [u, y, bOut, x] stay strictly 2-manifold
            if (CountOtherQuadsOnEdge(edgeToQuads, bOut, y, q0, q1) +
                CountOtherQuadsOnEdge(edgeToQuads, bIn, y, q0, q1) > 1)
                continue;
            if (CountOtherQuadsOnEdge(edgeToQuads, bOut, x, q0, q1) +
                CountOtherQuadsOnEdge(edgeToQuads, bIn, x, q0, q1) > 1)
                continue;

            var dOut = (verts[bOut] - verts[v]).Normalized();
            var dIn = (verts[bIn] - verts[v]).Normalized();
            if (dOut.Length < 0.5 || dIn.Length < 0.5) continue;

            double gap = (verts[bOut] - verts[bIn]).Length;
            bool isAcutePinch = Vec3.Dot(dOut, dIn) > cosPinch && gap < 0.45 * avgEdge;
            if (!isAcutePinch) continue;

            var mid = (verts[bOut] + verts[bIn]) * 0.5;
            var oldN = (QuadNormalRaw(verts, quads[q0]) + QuadNormalRaw(verts, quads[q1])).Normalized();
            var pU = verts[u]; var pY = verts[y]; var pX = verts[x];
            double mergedArea = 0.5 * (Vec3.Cross(pY - pU, mid - pU).Length + Vec3.Cross(mid - pU, pX - pU).Length);
            if (mergedArea <= 1e-12) continue;
            var newN = Vec3.Cross(mid - pU, pX - pY).Normalized();
            if (oldN.Length > 0.5 && (newN.Length < 0.5 || Vec3.Dot(oldN, newN) <= 0.1)) continue;

            if (!TryWeldVertices(bOut, bIn, mid, q0, q1, allowedCommonNeighbor: -1, verts, quads, alive, edgeToQuads))
                continue;

            // Replace q0 with the merged quad [u, y, bOut, x] (q1 stays dead)
            quads[q0] = [u, y, bOut, x];
            alive[q0] = true;
            touchedVert[v] = touchedVert[bOut] = touchedVert[bIn] = touchedVert[u] = touchedVert[x] = touchedVert[y] = true;
            changed = true;
            edgeToQuads = BuildEdgeMap(quads, alive);
        }

        // 2. Pinched 2-open-edge boundary diamond quad [a, b, c, d]:
        //    (b, c) and (c, d) open, c belongs only to qi, and diagonal |b - d| is severely pinched
        //    (< 0.30 * min(|a-b|, |a-d|)) or concave/zero-score -> weld b <-> d along boundary!
        for (int qi = 0; qi < quads.Count; qi++)
        {
            if (!alive[qi]) continue;
            var q = quads[qi];
            for (int ci = 0; ci < 4; ci++)
            {
                int a = q[(ci + 2) & 3];
                int b = q[(ci + 3) & 3];
                int c = q[ci];
                int d = q[(ci + 1) & 3];
                if (CountOtherQuadsOnEdge(edgeToQuads, b, c, qi) != 0) continue;
                if (CountOtherQuadsOnEdge(edgeToQuads, c, d, qi) != 0) continue;
                if (CountOtherQuadsOnEdge(edgeToQuads, a, b, qi) != 1) continue;
                if (CountOtherQuadsOnEdge(edgeToQuads, d, a, qi) != 1) continue;
                if (VertexUsedByOtherQuad(c, qi, quads, alive)) continue;

                double sideMin = Math.Min((verts[b] - verts[a]).Length, (verts[d] - verts[a]).Length);
                double diagLen = (verts[b] - verts[d]).Length;
                bool pinched = (sideMin > 1e-9 && diagLen < 0.30 * sideMin) && diagLen < 0.45 * avgEdge;
                if (!pinched) continue;

                if (TryWeldVertices(b, d, (verts[b] + verts[d]) * 0.5, qi, -1, a, verts, quads, alive, edgeToQuads))
                {
                    changed = true;
                    edgeToQuads = BuildEdgeMap(quads, alive);
                }
                break;
            }
        }

        if (!changed)
            return qm;

        var kept = new List<int[]>(quads.Count);
        for (int qi = 0; qi < quads.Count; qi++)
            if (alive[qi]) kept.Add(quads[qi]);

        return Compact(verts, kept);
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
            int[] merged = [a, c, b, d];
            if (QuadAreaRaw(qm.Vertices, merged) <= 1e-12) continue;

            removed[q0] = true;
            removed[q1] = true;
            added.Add(merged);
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
