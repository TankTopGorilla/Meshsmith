using System.Globalization;
using Meshsmith.Core.Brep;
using Meshsmith.Core.Export;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using OCC.Core.Geom;
using OCC.Core.GeomAPI;
using Xunit;

namespace Meshsmith.Core.Tests;

public sealed class OpenShellStepFallbackTests
{
    private const string ClampPath = @"C:\Users\Berke\Downloads\clamp.stl";

    [Fact]
    public void A_polar_spherical_patch_with_equatorial_framing_round_trips_through_STEP()
    {
        NativeLoader.Configure();
        RunPolarSphericalPatchRoundTrip();
    }

    private static void RunPolarSphericalPatchRoundTrip()
    {
        // Shallow R = 170 mm spherical cap centred at the +Z pole: the exact geometry that
        // exploded to 4*pi*R^2 (~372,334 mm2) on STEP read-back under hardcoded (0,0,1) polar framing.
        const double radius = 170.0;
        const double patchRadius = 8.0;
        var center = new Vec3(0, 0, -radius);
        var sphere = new SpherePrimitive { Center = center, Radius = radius };
        var sampleNormal = new Vec3(0, 0, 1);
        var samplePoint = new Vec3(0, 0, 0);

        const int segments = 16;
        var boundary = new Vec3[segments];
        for (int i = 0; i < segments; i++)
        {
            double a = 2 * Math.PI * i / segments;
            double x = patchRadius * Math.Cos(a);
            double y = patchRadius * Math.Sin(a);
            double z = Math.Sqrt(radius * radius - x * x - y * y) - radius;
            boundary[i] = new Vec3(x, y, z);
        }

        var surface = SurfaceFactory.Create(sphere, sampleNormal);
        var uv = UvProjector.Project(surface, boundary);
        double uvTol = UvProjector.UvTolerance(sphere, 0.01, patchRadius);
        var built = FaceBuilder.Build(surface, sphere, new[] { uv }, uvTol, samplePoint, sampleNormal);

        Assert.True(built.Count == 1, $"expected 1 face, got {built.Count}");
        double expectedArea = 2 * Math.PI * radius * (radius - Math.Sqrt(radius * radius - patchRadius * patchRadius));
        double builtArea = built[0].Area();
        Assert.True(Math.Abs(builtArea - expectedArea) <= 0.05 * expectedArea,
            string.Create(CultureInfo.InvariantCulture,
                $"built cap area {builtArea:F3} differed from expected {expectedArea:F3}"));

        string stepPath = Path.Combine(Path.GetTempPath(), $"polar-sphere-{Guid.NewGuid():N}.step");
        try
        {
            StepExporter.WriteSurfaceModel(built, stepPath);
            var check = ArtifactVerifier.VerifySurfaceModel(stepPath, built.Count, builtArea);
            Assert.Equal(ArtifactStatus.Verified, check.Status);
            Assert.Equal(1, check.Faces);
        }
        finally
        {
            if (File.Exists(stepPath)) File.Delete(stepPath);
        }
    }

    [Fact]
    public void Equatorial_framing_places_sample_normal_on_equator_and_delegates_other_primitives()
    {
        NativeLoader.Configure();
        RunEquatorialFramingAssertions();
    }

    private static void RunEquatorialFramingAssertions()
    {
        const double radius = 50.0;
        var center = new Vec3(10, -20, 30);
        var sphere = new SpherePrimitive { Center = center, Radius = radius };

        var normals = new[]
        {
            new Vec3(0, 0, 1),
            new Vec3(0, 0, -1),
            new Vec3(1, 0, 0),
            new Vec3(0, 1, 0),
            new Vec3(1, 2, 3).Normalized()
        };

        foreach (var n in normals)
        {
            var surf = Assert.IsType<Geom_SphericalSurface>(SurfaceFactory.Create(sphere, n));
            var samplePt = center + n * radius;
            var proj = new GeomAPI_ProjectPointOnSurf(samplePt.ToPnt(), surf);
            Assert.True(proj.IsDone() && proj.NbPoints() > 0);
            double u = 0, v = 0;
            proj.Parameters(1, ref u, ref v);
            Assert.True(Math.Abs(v) < 1e-9,
                string.Create(CultureInfo.InvariantCulture, $"expected equatorial v~0 for normal {n}, got v={v:G6}"));
        }

        // Null or degenerate normal falls back to default framing.
        Assert.IsType<Geom_SphericalSurface>(SurfaceFactory.Create(sphere, null));
        Assert.IsType<Geom_SphericalSurface>(SurfaceFactory.Create(sphere, Vec3.Zero));

        // Other primitives delegate unchanged.
        var plane = new PlanePrimitive { Point = Vec3.Zero, Normal = new Vec3(0, 0, 1) };
        var cyl = new CylinderPrimitive { PointOnAxis = Vec3.Zero, Axis = new Vec3(0, 0, 1), Radius = 10 };
        Assert.IsType<Geom_Plane>(SurfaceFactory.Create(plane, new Vec3(0, 0, 1)));
        Assert.IsType<Geom_CylindricalSurface>(SurfaceFactory.Create(cyl, new Vec3(1, 0, 0)));
    }

    [Theory]
    [InlineData(100.0, 100.0, true)]
    [InlineData(400.0, 100.0, true)]
    [InlineData(400.01, 100.0, false)]
    [InlineData(500.0, 0.0, true)]
    [InlineData(500.0, -1.0, true)]
    public void Per_region_area_guard_rejects_faces_above_four_times_region_area(
        double builtArea, double regionArea, bool expected)
    {
        Assert.Equal(expected, ConversionPipeline.RegionAreaIsSane(builtArea, regionArea));
    }

    [Fact]
    public void A_synthetic_open_shell_with_polar_spherical_cap_succeeds_through_the_pipeline()
    {
        var mesh = BuildOpenPolarSphericalDomeMesh();
        string stl = WriteStl(mesh);
        string work = Path.Combine(Path.GetTempPath(), $"oshell-sphere-pipe-{Guid.NewGuid():N}");
        Directory.CreateDirectory(work);
        try
        {
            var result = ConversionPipeline.Run(stl, new ConversionOptions { WorkingDirectory = work });
            Assert.True(result.Accepted, string.Join("; ", result.Warnings));
            Assert.NotEqual(ArtifactStatus.Mismatch, result.Artifact.Status);
            Assert.DoesNotContain(result.Warnings,
                w => w.StartsWith("the written STEP does not match", StringComparison.Ordinal));
        }
        finally
        {
            if (File.Exists(stl)) File.Delete(stl);
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }

    [Fact]
    public void Open_shell_STEP_mismatch_triggers_faceted_fallback_and_still_succeeds()
    {
        NativeLoader.Configure();
        RunOpenShellOverwriteAndClampAssertions();
    }

    private static void RunOpenShellOverwriteAndClampAssertions()
    {
        // Unconditional verification that overwriting an open-shell surface-model STEP with a faceted
        // solid STEP at the same path cleans up the stale surface model and passes solid verification.
        string work = Path.Combine(Path.GetTempPath(), $"oshell-fallback-{Guid.NewGuid():N}");
        Directory.CreateDirectory(work);
        try
        {
            string stepPath = Path.Combine(work, "part.step");
            StepExporter.WriteSurfaceModel(OpenShellFixture.TwoFacesMeetingOnOneEdge(), stepPath);
            var badCheck = ArtifactVerifier.VerifySurfaceModel(stepPath, expectedFaces: 2, expectedArea: 999.0);
            Assert.Equal(ArtifactStatus.Mismatch, badCheck.Status);

            var boxMesh = BuildBoxMesh(10, 10, 10);
            var faceted = FacetedBuilder.Build(boxMesh, Enumerable.Range(0, boxMesh.TriangleCount).ToArray());
            var sewed = SolidBuilder.SewRobust(faceted, 1e-3);
            StepExporter.Write(sewed.Shape, stepPath);

            var solidCheck = ArtifactVerifier.Verify(stepPath, sewed.Faces, sewed.Shells, sewed.Volume);
            Assert.Equal(ArtifactStatus.Verified, solidCheck.Status);
            var verdict = SolidVerdict.Decide(sewed.IsValid, solidCheck, closed: true, freeEdges: sewed.FreeEdges, requireClosedSolid: false);
            Assert.True(verdict.Valid);
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }

        if (File.Exists(ClampPath))
        {
            string clampWork = Path.Combine(Path.GetTempPath(), $"clamp-test-{Guid.NewGuid():N}");
            Directory.CreateDirectory(clampWork);
            try
            {
                var result = ConversionPipeline.Run(ClampPath, new ConversionOptions { WorkingDirectory = clampWork });
                Assert.True(result.Accepted, string.Join("; ", result.Warnings));
                Assert.NotEqual(ArtifactStatus.Mismatch, result.Artifact.Status);
                Assert.DoesNotContain(result.Warnings,
                    w => w.StartsWith("the written STEP does not match", StringComparison.Ordinal));

                if (!result.IsOpenShell)
                {
                    Assert.True(result.IsValidSolid);
                    Assert.Equal(0, result.FreeEdges);
                    if (result.Kind == "faceted_fallback")
                        Assert.Equal(result.TriangleCount, result.FacetedTriangles);
                    else
                        Assert.True(result.FacetedTriangles < result.TriangleCount);
                    Assert.DoesNotContain(result.Warnings,
                        w => w.StartsWith("exported an OPEN analytic shell:", StringComparison.Ordinal));
                }
                else
                {
                    Assert.Equal(ArtifactStatus.Verified, result.Artifact.Status);
                }

                var strict = ConversionPipeline.Run(ClampPath, new ConversionOptions
                {
                    WorkingDirectory = Path.Combine(clampWork, "strict"),
                    RequireClosedSolid = true
                });
                Assert.True(strict.Accepted, string.Join("; ", strict.Warnings));
                Assert.True(strict.IsValidSolid);
            }
            finally
            {
                if (Directory.Exists(clampWork)) Directory.Delete(clampWork, true);
            }
        }
    }

    private static MeshData BuildOpenPolarSphericalDomeMesh()
    {
        // A shallow R=170 spherical cap at the +Z pole joined to an open cylindrical skirt below it.
        const double sphereR = 170.0;
        const double rimR = 30.0;
        const double skirtHeight = 20.0;
        const int slices = 32;
        const int capRings = 6;
        const int skirtStacks = 4;

        var v = new List<Vec3>();
        var idx = new List<int>();

        double poleZ = 0.0;
        v.Add(new Vec3(0, 0, poleZ)); // vertex 0: +Z pole

        double maxAlpha = Math.Asin(rimR / sphereR);
        for (int r = 1; r <= capRings; r++)
        {
            double alpha = maxAlpha * r / capRings;
            double rr = sphereR * Math.Sin(alpha);
            double zz = sphereR * Math.Cos(alpha) - sphereR;
            for (int i = 0; i < slices; i++)
            {
                double th = 2 * Math.PI * i / slices;
                v.Add(new Vec3(rr * Math.Cos(th), rr * Math.Sin(th), zz));
            }
        }

        double rimZ = sphereR * Math.Cos(maxAlpha) - sphereR;
        for (int s = 1; s <= skirtStacks; s++)
        {
            double zz = rimZ - skirtHeight * s / skirtStacks;
            for (int i = 0; i < slices; i++)
            {
                double th = 2 * Math.PI * i / slices;
                v.Add(new Vec3(rimR * Math.Cos(th), rimR * Math.Sin(th), zz));
            }
        }

        int Ring(int r, int i) => 1 + (r - 1) * slices + (i % slices);

        for (int i = 0; i < slices; i++)
            idx.AddRange(new[] { 0, Ring(1, i), Ring(1, i + 1) });

        for (int r = 1; r < capRings + skirtStacks; r++)
        {
            for (int i = 0; i < slices; i++)
            {
                idx.AddRange(new[] { Ring(r, i), Ring(r + 1, i), Ring(r + 1, i + 1) });
                idx.AddRange(new[] { Ring(r, i), Ring(r + 1, i + 1), Ring(r, i + 1) });
            }
        }

        return new MeshData { Vertices = v.ToArray(), Indices = idx.ToArray() };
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
        string path = Path.Combine(Path.GetTempPath(), $"oshell-fallback-{Guid.NewGuid():N}.stl");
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
