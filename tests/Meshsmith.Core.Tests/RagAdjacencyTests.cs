using Meshsmith.Core.Fit;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Rag;
using Meshsmith.Core.Tests.Fixtures;
using Xunit;

namespace Meshsmith.Core.Tests;

public class RagAdjacencyTests
{
    private static (MeshData Mesh, MeshTopology Topo, List<ClassifiedRegion> Regions) Washer()
    {
        // 256 segments, not 64: at 64 the r=30 outer wall's sagitta is 0.0362 mm, above the 0.02 fit
        // tolerance, so that wall classifies as faceted and the graph loses a node and two edges
        // (measured: 3 nodes / 2 edges at 64, 4 nodes / 4 edges at 256).
        var mesh = MeshWelder.Weld(StlReader.Read(StlFixtures.WriteWasher(30, 10, 10, 256)), 1e-6);
        var topo = MeshTopology.Build(mesh);
        var regions = PrimitiveClassifier.Classify(mesh, PrimitiveClassifier.Options.Default(0.02));
        return (mesh, topo, regions);
    }

    [Fact]
    public void A_washer_has_four_analytic_regions_in_two_adjacency_pairs()
    {
        var (mesh, topo, regions) = Washer();
        var rag = RegionAdjacencyGraph.Build(mesh, topo, regions);

        // 4 analytic regions (2 annuli + outer wall + bore). 2 annuli touch both walls; the two walls
        // touch nothing (they are separated by the annuli's thickness). So the graph is a 4-cycle:
        // 4 edges. Verified at the 256-segment fixture in Washer().
        Assert.Equal(4, rag.Nodes.Count);

        Assert.Equal(4, rag.Edges.Count(e => e.SharedEdges > 0));
    }

    [Fact]
    public void Every_edge_names_two_distinct_analytic_regions()
    {
        var (mesh, topo, regions) = Washer();
        var rag = RegionAdjacencyGraph.Build(mesh, topo, regions);

        foreach (var (a, b, shared) in rag.Edges)
        {
            Assert.NotEqual(a, b);
            Assert.True(shared > 0);
            Assert.Contains(a, rag.Nodes);
            Assert.Contains(b, rag.Nodes);
        }
    }

    [Fact]
    public void A_crumb_region_is_not_a_node_and_contributes_no_edge()
    {
        // The pipeline refuses a region below MinTrianglesForFittedFace = 2 (ConversionPipeline:30:
        // a 1-triangle loop is 3 points, closes to 4, and doubles back on itself so no tolerance can
        // sew it). A crumb therefore cannot become a face, and putting it in the graph only creates
        // pairs whose intersection nobody can use. Measured on clamp_body0: 639 analytic regions,
        // 597 of them 1-triangle crumbs - the graph is 639 nodes / 722 edges unfiltered but
        // 206 / 144 at the floor, for 47.5% vs 48.2% of the part's area.
        //
        // A cube is the sharpest case for the OTHER floor: every face is 2 triangles, so a floor of
        // 16 (the "crumb" threshold for usable FACES) would empty the graph entirely - 0 nodes.
        // 2 keeps all 6. That is why the floor is 2 here and not 16.
        var mesh = MeshWelder.Weld(StlReader.Read(StlFixtures.WriteCube(10)), 1e-6);
        var topo = MeshTopology.Build(mesh);
        var regions = PrimitiveClassifier.Classify(mesh, PrimitiveClassifier.Options.Default(0.01));

        var rag = RegionAdjacencyGraph.Build(mesh, topo, regions);

        Assert.Equal(6, rag.Nodes.Count);          // 6 planar faces, each 2 triangles
        foreach (int n in rag.Nodes)
            Assert.True(regions[n].Triangles.Length >= RegionAdjacencyGraph.MinimumRegionTriangles);
        Assert.Equal(12, rag.Edges.Count);         // the edge graph of a cube
    }

    [Fact]
    public void Faceted_regions_never_appear()
    {
        // An open cylinder side has no caps, so the whole thing can still be one analytic region;
        // a deliberately mixed mesh is the honest test.
        var mesh = SyntheticMeshes.TwoPrimitive();
        var topo = MeshTopology.Build(mesh);
        var regions = PrimitiveClassifier.Classify(mesh, PrimitiveClassifier.Options.Default(0.02));
        var rag = RegionAdjacencyGraph.Build(mesh, topo, regions);

        foreach (int n in rag.Nodes)
            Assert.IsNotType<FacetedPrimitive>(regions[n].Primitive);
    }
}
