using Meshsmith.Core.Brep;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using OCC.Core.Geom2d;
using Xunit;

namespace Meshsmith.Core.Tests;

/// <summary>
/// Pins the topological boundary-splitting defect that left 24 free edges on Body11-1 after the
/// reflex-arc fix (1f84cf8): on a chamfered hex flat, the chamfer meets the flat top edge at 11.5 deg
/// (below CurveFitter2d's 20 deg corner threshold), so FitLoop merged the left chamfer, the 6.08 mm
/// straight top chord, and the right chamfer into a single circular arc whose midpoint bulged 0.263 mm
/// away from the flat top face's straight line. Splitting at region-junction vertices keeps every
/// shared mesh boundary fitted to the exact same sub-chain on both neighbouring faces.
/// </summary>
public sealed class RegionJunctionCornerTests
{
    [Fact]
    public void ExtractWithCorners_marks_only_vertices_where_the_neighbouring_region_changes()
    {
        // Region 0 is a 2x1 strip of 4 triangles along x in [0,2], y in [0,1].
        // Top edge (0,1)->(1,1) borders Region 1; top edge (1,1)->(2,1) borders Region 2.
        // Vertex (1,1) is therefore a region junction (1 != 2) even though the top boundary is
        // completely straight (0 deg turn). Bottom edge (0,0)->(1,0)->(2,0) borders -1 (open) on both
        // halves, so (1,0) is NOT a region junction.
        var verts = new[]
        {
            new Vec3(0, 0, 0), new Vec3(1, 0, 0), new Vec3(2, 0, 0),   // 0, 1, 2 (bottom)
            new Vec3(0, 1, 0), new Vec3(1, 1, 0), new Vec3(2, 1, 0),   // 3, 4, 5 (top of R0)
            new Vec3(0, 2, 0), new Vec3(1, 2, 0), new Vec3(2, 2, 0)    // 6, 7, 8 (top of R1/R2)
        };
        var indices = new[]
        {
            // Region 0 (tris 0..3): two quads forming [0,2]x[0,1]
            0, 1, 4,  0, 4, 3,
            1, 2, 5,  1, 5, 4,
            // Region 1 (tri 4): above [0,1]
            3, 4, 7,
            // Region 2 (tri 5): above [1,2]
            4, 5, 8
        };
        var mesh = new MeshData { Vertices = verts, Indices = indices };
        var topo = MeshTopology.Build(mesh);
        var triReg = new[] { 0, 0, 0, 0, 1, 2 };

        var loops = BoundaryLoops.ExtractWithCorners(mesh, topo, new[] { 0, 1, 2, 3 }, triReg);
        Assert.Single(loops);
        var loop = loops[0];

        int idxTopMid = Array.IndexOf(loop.Vertices, 4);
        int idxBotMid = Array.IndexOf(loop.Vertices, 1);
        Assert.True(idxTopMid >= 0 && idxBotMid >= 0);

        Assert.True(loop.Corners[idxTopMid], "vertex 4 sits between region 1 and region 2 and must be a corner");
        Assert.False(loop.Corners[idxBotMid], "vertex 1 borders the same neighbour (-1) on both sides");
        Assert.True(loop.Corners[0], "loop should be rotated to start on a forced corner when one exists");
    }

    [Fact]
    public void FitLoop_splits_at_forced_corners_even_below_the_angle_threshold()
    {
        NativeLoader.Configure();
        RunFitLoopForcedCornerAssertion();
    }

    private static void RunFitLoopForcedCornerAssertion()
    {
        // Exact Body11-1 Region 3 top profile (y_offset vs z_offset): chamfer curves on both sides
        // meet the 6.0828 mm flat top edge (v=-3.0414 -> v=+3.0414 at u=-5.2500) at 11.5 deg < 20 deg.
        var loop = new (double U, double V)[]
        {
            (-4.7349, -5.1962),
            (-4.9302, -4.4815),
            (-5.1047, -3.7543),
            (-5.2500, -3.0414),   // index 3: junction chamfer -> flat top
            (-5.2500,  3.0414),   // index 4: junction flat top -> chamfer
            (-5.1328,  3.6257),
            (-4.9512,  4.3993),
            (-4.8767,  4.6857),
            (-4.7349,  5.1962),
            ( 4.7349,  5.1962),   // bottom right
            ( 4.7349, -5.1962),   // bottom left
            (-4.7349, -5.1962),   // close
        };
        var forced = new bool[loop.Length];
        forced[3] = true;
        forced[4] = true;

        // Without forced corners, the 11.5 deg turn is ignored and the flat edge is absorbed into a circle.
        var withoutForced = CurveFitter2d.FitLoop(loop, uvTol: 0.0059, cornerDeg: 20);
        Assert.DoesNotContain(withoutForced, s =>
            s.Curve is Geom2d_Line &&
            Math.Abs(s.Start.U - (-5.2500)) < 1e-3 &&
            Math.Abs(s.End.U - (-5.2500)) < 1e-3 &&
            Math.Abs(Math.Abs(s.End.V - s.Start.V) - 6.0828) < 1e-2);

        // With forced corners at indices 3 and 4, the shared 6.0828 mm edge MUST be a straight line
        // with zero midpoint bulge.
        var withForced = CurveFitter2d.FitLoop(loop, uvTol: 0.0059, cornerDeg: 20, forcedCorners: forced);
        var topLine = withForced.FirstOrDefault(s =>
            s.Curve is Geom2d_Line &&
            Math.Abs(s.Start.U - (-5.2500)) < 1e-3 &&
            Math.Abs(s.End.U - (-5.2500)) < 1e-3 &&
            Math.Abs(Math.Abs(s.End.V - s.Start.V) - 6.0828) < 1e-2);
        Assert.NotNull(topLine);
        var mid = topLine!.Curve.Value(0.5 * (topLine.First + topLine.Last));
        Assert.True(Math.Abs(mid.X() - (-5.2500)) < 1e-6, $"midpoint drifted to U={mid.X():F4}, expected -5.2500");
    }
}
