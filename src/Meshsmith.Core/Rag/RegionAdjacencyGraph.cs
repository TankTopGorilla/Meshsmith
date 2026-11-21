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
    /// <summary>
    /// A region below this many triangles is not a node. 2 is the pipeline's own
    /// <c>MinTrianglesForFittedFace</c> (ConversionPipeline.cs:30): a 1-triangle region's boundary
    /// loop is 3 points, UvProjector closes it to 4, and the wire doubles back on itself, so no
    /// tolerance can sew it into a face. Such a region can never carry an analytic face, so a pair
    /// involving it has no consumer.
    ///
    /// <para>Measured on clamp_body0 (5,076 triangles): 639 analytic regions, of which 597 are
    /// 1-triangle crumbs. The graph is 639 nodes / 722 edges unfiltered and 206 / 144 at this floor,
    /// covering 48.2 % and 47.5 % of the part's area respectively - the crumbs are 0.7 points of area
    /// for 433 pairs and 1,224 phantom nodes.</para>
    ///
    /// <para>Deliberately NOT the 16 used by <c>UsableFaceTriangles</c>: that is the threshold for a
    /// face being *worth reporting*, not for being *constructible*. A cube's faces are 2 triangles
    /// each, so a floor of 16 empties the graph completely (measured: 0 nodes on cube_10).</para>
    /// </summary>
    public const int MinimumRegionTriangles = 2;

    /// <summary>Region ids that carry an analytic primitive and enough triangles, ascending.</summary>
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

        // A node needs BOTH: an analytic surface to intersect, and enough triangles to become a
        // face. Both halves are the pipeline's own rules, reused rather than restated.
        bool IsNode(int r) => regions[r].Primitive is not FacetedPrimitive
                              && regions[r].Triangles.Length >= MinimumRegionTriangles;

        for (int r = 0; r < regions.Count; r++)
        {
            // A faceted region has no surface to intersect, so it is not a node and contributes no
            // edge. Its neighbours fall back to the mesh boundary - which is what they did before.
            if (!IsNode(r)) continue;

            foreach (int t in regions[r].Triangles)
            {
                for (int e = 0; e < 3; e++)
                {
                    int nb = topo.Neighbor[t * 3 + e];
                    if (nb < 0) continue;                       // mesh boundary, not a seam
                    int other = owner[nb];
                    if (other < 0 || other == r) continue;       // interior to this region
                    if (!IsNode(other)) continue;

                    var key = r < other ? (r, other) : (other, r);
                    shared[key] = shared.TryGetValue(key, out int n) ? n + 1 : 1;
                }
            }
        }

        return new RegionAdjacencyGraph
        {
            Nodes = Enumerable.Range(0, regions.Count).Where(IsNode).ToArray(),
            Edges = shared.Keys
                          .OrderBy(k => k.Item1).ThenBy(k => k.Item2)
                          .Select(k => (k.Item1, k.Item2, shared[k]))
                          .ToArray()
        };
    }
}
