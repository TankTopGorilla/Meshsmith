using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Brep;

public sealed record BoundaryLoop(int[] Vertices, bool[] Corners);

public static class BoundaryLoops
{
    /// <summary>Ordered vertex-index loops around a set of triangles, in mesh winding order.</summary>
    public static List<int[]> Extract(MeshData mesh, MeshTopology topo, int[] triangles)
    {
        var inside = new HashSet<int>(triangles);
        var next = new Dictionary<int, List<int>>();

        foreach (var t in triangles)
            for (int e = 0; e < 3; e++)
            {
                int a = mesh.Indices[t * 3 + e];
                int b = mesh.Indices[t * 3 + (e + 1) % 3];
                if (a == b) continue;
                int nb = topo.Neighbor[t * 3 + e];
                if (nb >= 0 && inside.Contains(nb)) continue;
                if (!next.TryGetValue(a, out var list)) next[a] = list = new List<int>(1);
                list.Add(b);
            }

        var loops = new List<int[]>();
        while (next.Count > 0)
        {
            int start = next.Keys.First();
            int cur = start;
            var loop = new List<int> { start };

            while (true)
            {
                if (!next.TryGetValue(cur, out var outs) || outs.Count == 0)
                    throw new InvalidOperationException($"open boundary at vertex {cur}");

                int nxt = outs[^1];
                outs.RemoveAt(outs.Count - 1);
                if (outs.Count == 0) next.Remove(cur);

                if (nxt == start) break;
                loop.Add(nxt);
                cur = nxt;
                if (loop.Count > 5_000_000) throw new InvalidOperationException("runaway boundary walk");
            }
            loops.Add(loop.ToArray());
        }
        return loops;
    }

    /// <summary>
    /// Ordered boundary loops together with topological corner flags: <c>Corners[i]</c> is true where
    /// the neighbouring region across the incoming boundary edge differs from the neighbouring region
    /// across the outgoing edge, or where either adjacent region is marked faceted in
    /// <paramref name="regionIsFaceted"/>. When a loop has at least one such junction, it is rotated to
    /// start on one so smooth runs are never artificially split at an arbitrary start vertex.
    /// </summary>
    public static List<BoundaryLoop> ExtractWithCorners(
        MeshData mesh, MeshTopology topo, int[] triangles, int[] triangleRegion,
        bool[]? regionIsFaceted = null)
    {
        var inside = new HashSet<int>(triangles);
        var next = new Dictionary<int, List<(int To, int NeighborRegion)>>();

        foreach (var t in triangles)
            for (int e = 0; e < 3; e++)
            {
                int a = mesh.Indices[t * 3 + e];
                int b = mesh.Indices[t * 3 + (e + 1) % 3];
                if (a == b) continue;
                int nb = topo.Neighbor[t * 3 + e];
                if (nb >= 0 && inside.Contains(nb)) continue;
                int nbReg = nb >= 0 ? triangleRegion[nb] : -1;
                if (!next.TryGetValue(a, out var list)) next[a] = list = new List<(int, int)>(1);
                list.Add((b, nbReg));
            }

        var loops = new List<BoundaryLoop>();
        while (next.Count > 0)
        {
            int start = next.Keys.First();
            int cur = start;
            var verts = new List<int> { start };
            var edgeNb = new List<int>();

            while (true)
            {
                if (!next.TryGetValue(cur, out var outs) || outs.Count == 0)
                    throw new InvalidOperationException($"open boundary at vertex {cur}");

                var (nxt, nbReg) = outs[^1];
                outs.RemoveAt(outs.Count - 1);
                if (outs.Count == 0) next.Remove(cur);

                edgeNb.Add(nbReg);
                if (nxt == start) break;
                verts.Add(nxt);
                cur = nxt;
                if (verts.Count > 5_000_000) throw new InvalidOperationException("runaway boundary walk");
            }

            int n = verts.Count;
            var corners = new bool[n];
            for (int i = 0; i < n; i++)
            {
                int prevNb = edgeNb[(i - 1 + n) % n];
                int nextNb = edgeNb[i];
                if (prevNb != nextNb ||
                    (regionIsFaceted is not null &&
                     ((prevNb >= 0 && prevNb < regionIsFaceted.Length && regionIsFaceted[prevNb]) ||
                      (nextNb >= 0 && nextNb < regionIsFaceted.Length && regionIsFaceted[nextNb]))))
                {
                    corners[i] = true;
                }
            }

            int firstCorner = Array.IndexOf(corners, true);
            if (firstCorner > 0)
            {
                var rv = new int[n];
                var rc = new bool[n];
                for (int i = 0; i < n; i++)
                {
                    rv[i] = verts[(firstCorner + i) % n];
                    rc[i] = corners[(firstCorner + i) % n];
                }
                loops.Add(new BoundaryLoop(rv, rc));
            }
            else
            {
                loops.Add(new BoundaryLoop(verts.ToArray(), corners));
            }
        }
        return loops;
    }
}
