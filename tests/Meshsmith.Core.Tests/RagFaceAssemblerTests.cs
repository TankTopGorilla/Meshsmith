using Meshsmith.Core.Brep;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Rag;
using Meshsmith.Core.Tests.Fixtures;
using OCC.Core.BRepCheck;
using Xunit;

namespace Meshsmith.Core.Tests;

public class RagFaceAssemblerTests
{
    [Fact]
    public void A_capped_cylinder_wall_gets_its_face_from_two_exact_circles()
    {
        // A real region pair: the side wall of a cylinder, bounded above and below by two planes.
        var mesh = MeshWelder.Weld(StlReader.Read(StlFixtures.WriteCylinder(20, 10, 64)), 1e-6);
        var topo = MeshTopology.Build(mesh);
        var regions = PrimitiveClassifier.Classify(mesh, PrimitiveClassifier.Options.Default(0.05));
        var rag = RegionAdjacencyGraph.Build(mesh, topo, regions);

        int wall = regions.ToList().FindIndex(r => r.Primitive is CylinderPrimitive);
        Assert.True(wall >= 0, "the cylinder wall was not recognised as a cylinder");

        var assembled = RagFaceAssembler.Build(wall, mesh, topo, regions, rag, tol: 0.05);

        Assert.NotNull(assembled);
        Assert.NotEmpty(assembled!.Value.Faces);

        // The wall's analytic area is 2*pi*r*h = 1256.637; a half-period split gives two faces.
        // 1.0 is a TOLERANCE (+-1.0), so the argument is written as a double: the int overload of
        // Assert.Equal means "to this many DECIMAL PLACES", which is a 0.05 band here and cannot
        // accommodate the fitter's own 0.00268 mm radius bias (measured fitted radius 19.997319,
        // so the exact area of the fitted band is 1256.468607 - the correct answer for this surface).
        double area = assembled.Value.Faces.Sum(f => f.Area());
        Assert.Equal(2 * Math.PI * 20 * 10, area, 1.0);

        foreach (var f in assembled.Value.Faces)
            Assert.True(new BRepCheck_Analyzer(f).IsValid());
    }

    [Fact]
    public void A_region_whose_clip_yields_nothing_returns_null_rather_than_a_bad_face()
    {
        var mesh = MeshWelder.Weld(StlReader.Read(StlFixtures.WriteCylinder(20, 10, 64)), 1e-6);
        var topo = MeshTopology.Build(mesh);
        var regions = PrimitiveClassifier.Classify(mesh, PrimitiveClassifier.Options.Default(0.05));
        var rag = RegionAdjacencyGraph.Build(mesh, topo, regions);

        // tolerance 0 makes every clip empty: no face must be produced, and nothing may throw.
        var assembled = RagFaceAssembler.Build(0, mesh, topo, regions, rag, tol: 0.0);
        Assert.Null(assembled);
    }
}
