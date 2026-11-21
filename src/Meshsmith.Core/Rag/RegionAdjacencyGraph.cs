using Meshsmith.Core.Fit;
using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Rag;

/// <summary>
/// The graph the rest of this namespace walks: one node per ANALYTIC region, one edge per pair of
/// regions that share at least one mesh boundary edge. Two regions are adjacent when a mesh edge is
/// a boundary half-edge of both - the same rule RegionComponents.Group already uses to decide which
/// regions belong to one body, deliberately, so the two cannot disagree about what "touching" means.
/// </summary>
public sealed class RegionAdjacencyGraph
{
    /// <summary>Region ids that carry an analytic primitive, ascending.</summary>
    public required IReadOnlyList<int> Nodes { get; init; }

    /// <summary>(a, b, sharedBoundaryEdges) with a &lt; b, ordered by (a, b).</summary>
    public required IReadOnlyList<(int A, int B, int SharedEdges)> Edges { get; init; }

    public IEnumerable<int> Neighbours(int region) =>
        Edges.Where(e => e.A == region || e.B == region)
             .Select(e => e.A == region ? e.B : e.A);

    public static RegionAdjacencyGraph Build(MeshData mesh, MeshTopology topo,
                                             IReadOnlyList<ClassifiedRegion> regions)
    {
        var owner = Enumerable.Repeat(-1, mesh.TriangleCount).ToArray();
        for (int r = 0; r < regions.Count; r++)
            foreach (int t in regions[r].Triangles) owner[t] = r;

        var shared = new Dictionary<(int, int), int>();

        for (int r = 0; r < regions.Count; r++)
        {
            // A faceted region has no surface to intersect, so it is not a node and contributes no
            // edge. Its neighbours fall back to the mesh boundary - which is what they did before.
            if (regions[r].Primitive is FacetedPrimitive) continue;

            foreach (int t in regions[r].Triangles)
            {
                for (int e = 0; e < 3; e++)
                {
                    int nb = topo.Neighbor[t * 3 + e];
                    if (nb < 0) continue;                       // mesh boundary, not a seam
                    int other = owner[nb];
                    if (other < 0 || other == r) continue;       // interior to this region
                    if (regions[other].Primitive is FacetedPrimitive) continue;

                    var key = r < other ? (r, other) : (other, r);
                    shared[key] = shared.TryGetValue(key, out int n) ? n + 1 : 1;
                }
            }
        }

        return new RegionAdjacencyGraph
        {
            Nodes = Enumerable.Range(0, regions.Count)
                              .Where(r => regions[r].Primitive is not FacetedPrimitive)
                              .ToArray(),
            Edges = shared.Keys
                          .OrderBy(k => k.Item1).ThenBy(k => k.Item2)
                          .Select(k => (k.Item1, k.Item2, shared[k]))
                          .ToArray()
        };
    }
}
