using System.Diagnostics;
using System.Globalization;
using Meshsmith.Core.Brep;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using OCC.Core.TopoDS;
using Xunit;
using Xunit.Abstractions;

namespace Meshsmith.Core.Tests;

public sealed class SewingPerformanceAndScaleTests
{
    private readonly ITestOutputHelper _output;

    public SewingPerformanceAndScaleTests(ITestOutputHelper output) => _output = output;

    [Fact]
    public void Metre_scale_box_converts_to_six_plane_valid_solid()
    {
        var mesh = BuildBoxMesh(0.20, 0.12, 0.02);
        string stl = WriteStl(mesh);
        string work = Path.Combine(Path.GetTempPath(), $"metre-box-{Guid.NewGuid():N}");
        Directory.CreateDirectory(work);
        try
        {
            var result = ConversionPipeline.Run(stl, new ConversionOptions { WorkingDirectory = work });
            Assert.True(result.IsValidSolid, string.Join("; ", result.Warnings));
            Assert.Equal(6, result.FaceCount);
            Assert.Equal(1.0, result.DeliveredCoverage, 6);
            Assert.True(result.FitTolerance < 1e-4,
                string.Create(CultureInfo.InvariantCulture, $"expected FitTolerance < 1e-4, got {result.FitTolerance:G6}"));
            Assert.Equal(0.20 * 0.12 * 0.02, result.Volume, 5);
        }
        finally
        {
            if (File.Exists(stl)) File.Delete(stl);
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }

    [Fact]
    public void Mixed_analytic_and_faceted_shell_sews_closed()
    {
        NativeLoader.Configure();
        RunMixedAnalyticAndFacetedShellSewsClosed();
    }

    private static void RunMixedAnalyticAndFacetedShellSewsClosed()
    {
        var shapes = new List<TopoDS_Shape>();

        // Five analytic plane faces of a [0, 10]^3 box (missing the +Z top face).
        shapes.AddRange(BuildAnalyticPlaneFace(
            new Vec3(0, 0, 0), new Vec3(0, 0, -1),
            new[] { new Vec3(0, 0, 0), new Vec3(0, 10, 0), new Vec3(10, 10, 0), new Vec3(10, 0, 0) }));
        shapes.AddRange(BuildAnalyticPlaneFace(
            new Vec3(0, 0, 0), new Vec3(0, -1, 0),
            new[] { new Vec3(0, 0, 0), new Vec3(10, 0, 0), new Vec3(10, 0, 10), new Vec3(0, 0, 10) }));
        shapes.AddRange(BuildAnalyticPlaneFace(
            new Vec3(10, 0, 0), new Vec3(1, 0, 0),
            new[] { new Vec3(10, 0, 0), new Vec3(10, 10, 0), new Vec3(10, 10, 10), new Vec3(10, 0, 10) }));
        shapes.AddRange(BuildAnalyticPlaneFace(
            new Vec3(0, 10, 0), new Vec3(0, 1, 0),
            new[] { new Vec3(10, 10, 0), new Vec3(0, 10, 0), new Vec3(0, 10, 10), new Vec3(10, 10, 10) }));
        shapes.AddRange(BuildAnalyticPlaneFace(
            new Vec3(0, 0, 0), new Vec3(-1, 0, 0),
            new[] { new Vec3(0, 10, 0), new Vec3(0, 0, 0), new Vec3(0, 0, 10), new Vec3(0, 10, 10) }));

        // Top face (+Z at z=10) built as a 2-triangle faceted shell.
        var topMesh = new MeshData
        {
            Vertices = new[]
            {
                new Vec3(0, 0, 10), new Vec3(10, 0, 10), new Vec3(10, 10, 10), new Vec3(0, 10, 10)
            },
            Indices = new[] { 0, 1, 2, 0, 2, 3 }
        };
        shapes.AddRange(FacetedBuilder.BuildShells(topMesh, new[] { 0, 1 }));

        var result = SolidBuilder.Sew(shapes, 1e-3);

        Assert.Equal(1, result.Shells);
        Assert.Equal(0, result.FreeEdges);
        Assert.True(result.IsValid);
        Assert.Equal(1000.0, result.Volume, 2);
    }

    [Fact]
    public void Dense_20k_triangle_faceted_mesh_sews_in_under_five_seconds()
    {
        NativeLoader.Configure();
        RunDense20kFacetedMeshSew();
    }

    private void RunDense20kFacetedMeshSew()
    {
        var sphere = TorusFitTests.Sphere(20, 101, 100);
        Assert.Equal(20_000, sphere.TriangleCount);
        var allTriangles = Enumerable.Range(0, sphere.TriangleCount).ToArray();

        var sw = Stopwatch.StartNew();
        var shapes = FacetedBuilder.BuildShells(sphere, allTriangles);
        double tBuild = sw.Elapsed.TotalSeconds;
        var result = SolidBuilder.SewRobust(shapes, 1e-3);
        sw.Stop();

        _output.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"20k build={tBuild:F3}s, sew={sw.Elapsed.TotalSeconds - tBuild:F3}s, total={sw.Elapsed.TotalSeconds:F3}s ({sw.ElapsedMilliseconds} ms), shells={result.Shells}, faces={result.Faces}, free={result.FreeEdges}, valid={result.IsValid}"));

        Assert.Equal(0, result.FreeEdges);
        Assert.True(result.IsValid);
        Assert.True(sw.Elapsed.TotalSeconds < 5.0,
            string.Create(CultureInfo.InvariantCulture, $"expected < 5.0s, took {sw.Elapsed.TotalSeconds:F3}s"));
    }

    private static List<TopoDS_Face> BuildAnalyticPlaneFace(Vec3 point, Vec3 normal, Vec3[] loopPts)
    {
        var prim = new PlanePrimitive { Point = point, Normal = normal };
        var surface = SurfaceFactory.Create(prim, normal);
        var uv = UvProjector.Project(surface, loopPts);
        var center = Vec3.Mean(loopPts);
        return FaceBuilder.Build(surface, prim, new[] { uv }, 1e-4, center, normal);
    }

    private static MeshData BuildBoxMesh(double dx, double dy, double dz)
    {
        var v = new[]
        {
            new Vec3(0, 0, 0), new Vec3(dx, 0, 0), new Vec3(dx, dy, 0), new Vec3(0, dy, 0),
            new Vec3(0, 0, dz), new Vec3(dx, 0, dz), new Vec3(dx, dy, dz), new Vec3(0, dy, dz)
        };
        var idx = new[]
        {
            0, 2, 1, 0, 3, 2,
            4, 5, 6, 4, 6, 7,
            0, 1, 5, 0, 5, 4,
            1, 2, 6, 1, 6, 5,
            2, 3, 7, 2, 7, 6,
            3, 0, 4, 3, 4, 7
        };
        return new MeshData { Vertices = v, Indices = idx };
    }

    private static string WriteStl(MeshData mesh)
    {
        string path = Path.Combine(Path.GetTempPath(), $"perf-scale-{Guid.NewGuid():N}.stl");
        using var stream = File.Create(path);
        using var w = new BinaryWriter(stream);
        w.Write(new byte[80]);
        w.Write((uint)mesh.TriangleCount);
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            var n = mesh.Normal(t);
            w.Write((float)n.X); w.Write((float)n.Y); w.Write((float)n.Z);
            for (int k = 0; k < 3; k++)
            {
                var p = mesh.V(t, k);
                w.Write((float)p.X); w.Write((float)p.Y); w.Write((float)p.Z);
            }
            w.Write((ushort)0);
        }
        return path;
    }
}
