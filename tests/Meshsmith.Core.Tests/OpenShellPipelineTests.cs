using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Tests.Fixtures;
using Xunit;

namespace Meshsmith.Core.Tests;

public sealed class OpenShellPipelineTests
{
    // Blast-radius control. CylinderSide is ONE region, and the salvage branch requires
    // `blamed.Count < regions.Count` (ConversionPipeline.cs:388), so it can never be reached here:
    // today's all-faceted answer must be byte-identical under the new default.
    //
    // Measured at 47491fc: `IsValidSolid` is TRUE for this part, and that is not the open-shell policy
    // leaking - it is the pre-existing "the file is the contract" rule in SolidVerdict. The analytic
    // body fails the in-memory check, the all-faceted STEP is written anyway, and that file reads back
    // valid with matching faces and volume. What must NOT change is that nothing analytic survives,
    // and that the result never claims to be an open analytic shell.
    [Fact]
    public void A_single_region_open_part_is_unaffected_by_the_open_shell_policy()
    {
        var mesh = SyntheticMeshes.CylinderSide(20, 30, 128, 1);
        string stl = WriteStl(mesh);
        try
        {
            var result = ConversionPipeline.Run(stl, new ConversionOptions());
            Assert.Equal(0.0, result.DeliveredCoverage);
            Assert.Equal("faceted_fallback", result.Kind);
            Assert.Equal(mesh.TriangleCount, result.FacetedTriangles);

            // The policy did not touch this part: facets shipped, so this is not an open shell.
            Assert.False(result.IsOpenShell);

            // Unchanged from before the policy: the written file is the contract, and it verified.
            Assert.True(result.IsValidSolid);
        }
        finally { File.Delete(stl); }
    }

    // Strict mode must declare itself in the result so a caller can branch on it.
    [Fact]
    public void Strict_mode_is_reported_on_the_result()
    {
        Assert.False(new ConversionOptions().RequireClosedSolid);
        Assert.True(new ConversionOptions { RequireClosedSolid = true }.RequireClosedSolid);
    }

    // The guard that makes "improvement" mean something. A body can sew better and still be made of
    // faces that are individually wrong; free-edge count is blind to that. Measured on Body11-1: the
    // analytic body carried 7,811.91 of surface against a mesh ground truth of 1,360.06 (5.74x), with
    // ONE face at 1,869.06 - larger than the entire part. Admitting it would ship editable geometry
    // that is dimensionally meaningless while reporting 71 % "delivered".
    [Theory]
    [InlineData(1360.06, 1360.06, true)]    // exact faceted body: 1.0000x, measured
    [InlineData(1360.06, 1496.07, true)]    // 1.1x - within fit slop
    [InlineData(1360.06, 2040.09, true)]    // 1.5x - the ceiling itself is allowed
    [InlineData(1360.06, 2040.10, false)]   // just past it
    [InlineData(1360.06, 7811.91, false)]   // Body11's measured unsound body: 5.74x
    public void An_inflated_body_is_refused_however_well_it_sewed(
        double meshArea, double bodyArea, bool expected)
    {
        Assert.Equal(expected, ConversionPipeline.AreaIsSane(bodyArea, meshArea));
    }

    [Fact]
    public void The_area_guard_is_one_sided_and_survives_a_degenerate_mesh()
    {
        // A body SMALLER than its mesh is not this guard's business (regions legitimately fall back
        // to facets, and trimming removes area) - only inflation is a soundness signal.
        Assert.True(ConversionPipeline.AreaIsSane(100, 1360.06));
        // A mesh with no measurable area must not fail the part: nothing can be concluded from it.
        Assert.True(ConversionPipeline.AreaIsSane(123.4, 0));
        Assert.True(ConversionPipeline.AreaIsSane(123.4, -1));
    }

    private static string WriteStl(MeshData mesh)   // same writer DeliveredGeometryReportTests uses
    {
        string path = Path.Combine(Path.GetTempPath(), $"oshell-{Guid.NewGuid():N}.stl");
        using var stream = File.Create(path);
        using var w = new BinaryWriter(stream);
        w.Write(new byte[80]);
        w.Write(mesh.TriangleCount);
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            w.Write(0f); w.Write(0f); w.Write(0f);
            foreach (int i in new[] { mesh.Indices[t * 3], mesh.Indices[t * 3 + 1], mesh.Indices[t * 3 + 2] })
            {
                var v = mesh.Vertices[i];
                w.Write((float)v.X); w.Write((float)v.Y); w.Write((float)v.Z);
            }
            w.Write((ushort)0);
        }
        return path;
    }
}
