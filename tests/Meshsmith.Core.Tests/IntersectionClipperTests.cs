using Meshsmith.Core.Brep;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Rag;
using Meshsmith.Core.Tests.Fixtures;
using Occt;
using Xunit;

namespace Meshsmith.Core.Tests;

public class IntersectionClipperTests
{
    /// <summary>
    /// A flat z=0 grid over an EXPLICIT x/y range. <c>SyntheticMeshes.Plane(size, nx, ny)</c> spans
    /// 0..size - one quadrant only - so it does not cover a disc centred at the origin, and using it
    /// here makes the "whole circle survives" case fail for the wrong reason. Written locally rather
    /// than changing the shared fixture, which other suites depend on.
    /// </summary>
    private static MeshData Grid(double x0, double x1, double y0, double y1, int nx, int ny)
    {
        var v = new List<Vec3>();
        var idx = new List<int>();
        for (int j = 0; j <= ny; j++)
            for (int i = 0; i <= nx; i++)
                v.Add(new Vec3(x0 + (x1 - x0) * i / nx, y0 + (y1 - y0) * j / ny, 0));

        int Id(int i, int j) => j * (nx + 1) + i;
        for (int j = 0; j < ny; j++)
            for (int i = 0; i < nx; i++)
            {
                idx.AddRange(new[] { Id(i, j), Id(i + 1, j), Id(i + 1, j + 1) });
                idx.AddRange(new[] { Id(i, j), Id(i + 1, j + 1), Id(i, j + 1) });
            }
        return new MeshData { Vertices = v.ToArray(), Indices = idx.ToArray() };
    }

    [Fact]
    public void A_full_circle_on_both_regions_survives_whole()
    {
        // A cylinder r=20 h=10, its bottom cap plane at z=0, and the disc it closes.
        var cyl = new CylinderPrimitive
        { PointOnAxis = new Vec3(0, 0, 0), Axis = new Vec3(0, 0, 1), Radius = 20 };
        var cap = new PlanePrimitive { Point = new Vec3(0, 0, 0), Normal = new Vec3(0, 0, 1) };

        var wall = SyntheticMeshes.CylinderSide(20, 10, 64, 1);
        var disc = Grid(-25, 25, -25, 25, 10, 10);      // covers r=20 with clearance

        var pieces = SurfaceIntersector.Intersect(cyl, cap,
            SurfaceFactory.Create(cyl), SurfaceFactory.Create(cap));
        var piece = Assert.Single(pieces);

        var arcs = IntersectionClipper.Clip(piece, new TriangleGrid(wall), new TriangleGrid(disc), tol: 0.5);

        // The wall carries the whole circle and the disc covers it: one arc, whole span.
        var arc = Assert.Single(arcs);
        Assert.Equal(piece.T0, arc.T0, 6);
        Assert.Equal(piece.T1, arc.T1, 6);
    }

    [Fact]
    public void A_locus_that_misses_one_region_is_rejected_entirely()
    {
        var cyl = new CylinderPrimitive
        { PointOnAxis = new Vec3(0, 0, 0), Axis = new Vec3(0, 0, 1), Radius = 20 };
        // A cap plane at z = 100: the cylinder's triangles are nowhere near it.
        var far = new PlanePrimitive { Point = new Vec3(0, 0, 100), Normal = new Vec3(0, 0, 1) };

        var wall = SyntheticMeshes.CylinderSide(20, 10, 64, 1);
        var plane = Grid(-2, 2, -2, 2, 2, 2);

        var piece = Assert.Single(SurfaceIntersector.Intersect(cyl, far,
            SurfaceFactory.Create(cyl), SurfaceFactory.Create(far)));

        var arcs = IntersectionClipper.Clip(piece, new TriangleGrid(wall), new TriangleGrid(plane), tol: 0.5);
        Assert.Empty(arcs);
    }

    [Fact]
    public void A_half_covered_locus_is_clipped_and_its_endpoints_refined()
    {
        var cyl = new CylinderPrimitive
        { PointOnAxis = new Vec3(0, 0, 0), Axis = new Vec3(0, 0, 1), Radius = 20 };
        var cap = new PlanePrimitive { Point = new Vec3(0, 0, 0), Normal = new Vec3(0, 0, 1) };

        // Only x >= 0: the locus survives for roughly half the circle, so there ARE endpoints to
        // refine. (A fully covered locus has no endpoint and exercises nothing.)
        var half = Grid(0, 25, -25, 25, 10, 10);
        var wall = SyntheticMeshes.CylinderSide(20, 10, 64, 1);

        var piece = Assert.Single(SurfaceIntersector.Intersect(cyl, cap,
            SurfaceFactory.Create(cyl), SurfaceFactory.Create(cap)));

        var arcs = IntersectionClipper.Clip(piece, new TriangleGrid(wall), new TriangleGrid(half),
                                            tol: 0.5, refine: true);
        Assert.NotEmpty(arcs);
        Assert.All(arcs, a => Assert.True(a.T1 > a.T0));

        // Every retained sample lies at x >= -tol: the clip is on the right side of the boundary.
        foreach (var arc in arcs)
            for (int k = 0; k <= 8; k++)
            {
                double t = arc.T0 + (arc.T1 - arc.T0) * k / 8.0;
                Assert.True(arc.Curve.Value(t).X >= -0.5 - 1e-6,
                            $"arc sample at x={arc.Curve.Value(t).X.ToString("F3", System.Globalization.CultureInfo.InvariantCulture)} is outside the covered half");
            }

        // ...and the OTHER side of the same coin, which is what refinement is for: the arc must
        // REACH the boundary, not merely stay on the safe side of it. Unrefined, an arc stops on the
        // nearest 1/64th sample, so the deepest retained point here is x = 0.000 - a 0.500 mm gap to
        // the true corner at x = -tol (measured; 1/64 of this circle is 1.96 mm of arc). With
        // bisection the end lands on the tolerance, so the deepest retained point is -tol to within
        // 1e-3. Asserting only the >= half (above) passes with Refine deleted, which is why this
        // assertion exists.
        double minX = double.PositiveInfinity;
        foreach (var arc in arcs)
            for (int k = 0; k <= 32; k++)
            {
                double t = arc.T0 + (arc.T1 - arc.T0) * k / 32.0;
                minX = Math.Min(minX, arc.Curve.Value(t).X);
            }

        Assert.True(Math.Abs(minX + 0.5) <= 1e-3,
                    $"deepest retained x={minX.ToString("F6", System.Globalization.CultureInfo.InvariantCulture)}; " +
                    $"a refined arc must reach the corner at x=-0.5, an unrefined one stops at the nearest 1/64 sample");
    }
}
