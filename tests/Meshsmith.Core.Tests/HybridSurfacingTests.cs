using System.Globalization;
using System.Text.Json;
using Meshsmith.Core.Export;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Report;
using Xunit;
using Xunit.Abstractions;

namespace Meshsmith.Core.Tests;

public sealed class HybridSurfacingTests(ITestOutputHelper output)
{
    private static string TempWorkDir(string prefix)
    {
        var dir = Path.Combine(Path.GetTempPath(), $"meshsmith-{prefix}-{Guid.NewGuid():N}");
        Directory.CreateDirectory(dir);
        return dir;
    }

    private static MeshData BuildCleanBox(double lx, double ly, double lz, int nx, int ny, int nz)
    {
        var verts = new List<Vec3>();
        var idx = new List<int>();
        var map = new Dictionary<(int, int, int), int>();

        int V(int ix, int iy, int iz)
        {
            var key = (ix, iy, iz);
            if (!map.TryGetValue(key, out int id))
            {
                id = verts.Count;
                map[key] = id;
                verts.Add(new Vec3(-0.5 * lx + lx * ix / nx, -0.5 * ly + ly * iy / ny, lz * iz / nz));
            }
            return id;
        }

        void Quad(int a, int b, int c, int d)
        {
            idx.Add(a); idx.Add(b); idx.Add(c);
            idx.Add(a); idx.Add(c); idx.Add(d);
        }

        for (int iy = 0; iy < ny; iy++)
        for (int ix = 0; ix < nx; ix++)
        {
            Quad(V(ix, iy, 0), V(ix, iy + 1, 0), V(ix + 1, iy + 1, 0), V(ix + 1, iy, 0));
            Quad(V(ix, iy, nz), V(ix + 1, iy, nz), V(ix + 1, iy + 1, nz), V(ix, iy + 1, nz));
        }
        for (int iz = 0; iz < nz; iz++)
        for (int ix = 0; ix < nx; ix++)
        {
            Quad(V(ix, 0, iz), V(ix + 1, 0, iz), V(ix + 1, 0, iz + 1), V(ix, 0, iz + 1));
            Quad(V(ix, ny, iz), V(ix, ny, iz + 1), V(ix + 1, ny, iz + 1), V(ix + 1, ny, iz));
        }
        for (int iz = 0; iz < nz; iz++)
        for (int iy = 0; iy < ny; iy++)
        {
            Quad(V(0, iy, iz), V(0, iy, iz + 1), V(0, iy + 1, iz + 1), V(0, iy + 1, iz));
            Quad(V(nx, iy, iz), V(nx, iy + 1, iz), V(nx, iy + 1, iz + 1), V(nx, iy, iz + 1));
        }

        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }

    private static MeshData BuildOrganicBlob(double radius, int latSteps, int lonSteps, double amplitude)
    {
        double R(double phi, double theta) =>
            radius + amplitude * Math.Sin(3.0 * theta) * Math.Sin(2.0 * phi)
                   + 0.4 * amplitude * Math.Cos(2.0 * theta + phi) * Math.Sin(phi);

        var verts = new List<Vec3> { new(0, 0, R(0, 0)) };
        for (int j = 1; j < latSteps; j++)
        {
            double phi = Math.PI * j / latSteps;
            double sp = Math.Sin(phi), cp = Math.Cos(phi);
            for (int i = 0; i < lonSteps; i++)
            {
                double theta = 2.0 * Math.PI * i / lonSteps;
                double r = R(phi, theta);
                verts.Add(new Vec3(r * sp * Math.Cos(theta), r * sp * Math.Sin(theta), r * cp));
            }
        }
        int south = verts.Count;
        verts.Add(new Vec3(0, 0, -R(Math.PI, 0)));

        var idx = new List<int>();
        for (int i = 0; i < lonSteps; i++) { idx.Add(0); idx.Add(1 + i); idx.Add(1 + (i + 1) % lonSteps); }
        for (int j = 0; j < latSteps - 2; j++)
        {
            int r0 = 1 + j * lonSteps, r1 = r0 + lonSteps;
            for (int i = 0; i < lonSteps; i++)
            {
                int ni = (i + 1) % lonSteps;
                idx.Add(r0 + i); idx.Add(r1 + i); idx.Add(r1 + ni);
                idx.Add(r0 + i); idx.Add(r1 + ni); idx.Add(r0 + ni);
            }
        }
        int last = 1 + (latSteps - 2) * lonSteps;
        for (int i = 0; i < lonSteps; i++) { idx.Add(last + i); idx.Add(south); idx.Add(last + (i + 1) % lonSteps); }

        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }

    private static MeshData BuildOpenHybridShell()
    {
        // Take the clean watertight Flag_Pole hybrid fixture and remove its bottom mounting face (z == 0)
        // so it is a genuine open hybrid shell (top flange + 4 side walls + 2 bores + organic sculpted collar, open bottom).
        var full = FlagPoleHybridScanTests.BuildFlagPoleScanFixture(noiseAmplitudeMm: 0.0);
        var keptIdx = new List<int>(full.Indices.Length);
        for (int t = 0; t < full.TriangleCount; t++)
        {
            var (a, b, c) = full.Tri(t);
            if (a.Z <= 1e-4 && b.Z <= 1e-4 && c.Z <= 1e-4) continue;
            keptIdx.Add(full.Indices[t * 3]);
            keptIdx.Add(full.Indices[t * 3 + 1]);
            keptIdx.Add(full.Indices[t * 3 + 2]);
        }
        return new MeshData { Vertices = full.Vertices, Indices = keptIdx.ToArray() };
    }

    // =========================================================================
    // 1. Pure-Analytic Delegation in Hybrid Mode
    // =========================================================================

    [Fact]
    public void HybridMode_DelegatesPureAnalyticCadBoxCleanlyWithoutRemeshing()
    {
        var work = TempWorkDir("hybrid-pure-analytic");
        try
        {
            var box = BuildCleanBox(60.0, 40.0, 20.0, nx: 6, ny: 4, nz: 3);
            string stl = FlagPoleHybridScanTests.WriteBinaryStl(Path.Combine(work, "box.stl"), box);

            var result = ConversionPipeline.Run(stl, new ConversionOptions
            {
                WorkingDirectory = Path.Combine(work, "out"),
                Mode = ConversionMode.Hybrid,
                WriteIges = false
            });

            output.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"Pure Analytic Delegation: kind={result.Kind}, faces={result.FaceCount}, validSolid={result.IsValidSolid}, faceted={result.FacetedTriangles}, analytic={result.AnalyticFaceCount}, nurbs={result.NurbsFaceCount}"));

            Assert.True(result.Accepted);
            Assert.True(result.IsValidSolid);
            Assert.Equal(0, result.FreeEdges);
            Assert.Equal(0, result.FacetedTriangles);
            Assert.Equal(ArtifactStatus.Verified, result.Artifact.Status);
            Assert.True(result.AnalyticFaceCount >= 6);
            Assert.Equal(0, result.NurbsFaceCount);
            Assert.Equal("prismatic", result.Kind);
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }

    // =========================================================================
    // 2. Zero-Analytic Delegation in Hybrid Mode
    // =========================================================================

    [Fact]
    public void HybridMode_DelegatesZeroAnalyticOrganicBlobToFreeformClassA()
    {
        var work = TempWorkDir("hybrid-zero-analytic");
        try
        {
            var blob = BuildOrganicBlob(radius: 40.0, latSteps: 22, lonSteps: 40, amplitude: 6.0);
            string stl = FlagPoleHybridScanTests.WriteBinaryStl(Path.Combine(work, "blob.stl"), blob);

            var result = ConversionPipeline.Run(stl, new ConversionOptions
            {
                WorkingDirectory = Path.Combine(work, "out"),
                Mode = ConversionMode.Hybrid,
                WriteIges = false,
                Freeform = new Meshsmith.Core.Freeform.FreeformOptions(TargetQuads: 480)
            });

            output.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"Zero Analytic Delegation: kind={result.Kind}, faces={result.FaceCount}, validSolid={result.IsValidSolid}, nurbs={result.NurbsFaceCount}, artifact={result.Artifact.Status}"));

            Assert.Equal("freeform", result.Kind);
            Assert.True(result.Accepted);
            Assert.True(result.IsValidSolid);
            Assert.Equal(0, result.FreeEdges);
            Assert.True(result.NurbsFaceCount > 0);
            Assert.Equal(ArtifactStatus.Verified, result.Artifact.Status);
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }

    // =========================================================================
    // 3. Open Hybrid Fixture: Strict-Solid Refusal vs Honest Open Surface Model
    // =========================================================================

    [Fact]
    public void HybridMode_OpenFixture_HonorsStrictSolidRefusalAndOpenShellExport()
    {
        var work = TempWorkDir("hybrid-open-shell");
        try
        {
            var openMesh = BuildOpenHybridShell();
            var health = MeshHealth.Measure(openMesh, MeshTopology.Build(openMesh));
            Assert.False(health.IsWatertight);

            string stl = FlagPoleHybridScanTests.WriteBinaryStl(Path.Combine(work, "open_hybrid.stl"), openMesh);

            // 1) RequireClosedSolid = true -> honestly refused
            var strictRes = ConversionPipeline.Run(stl, new ConversionOptions
            {
                WorkingDirectory = Path.Combine(work, "out-strict"),
                Mode = ConversionMode.Hybrid,
                RequireClosedSolid = true,
                WriteIges = false
            });

            output.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"Open Hybrid (strict): kind={strictRes.Kind}, accepted={strictRes.Accepted}, validSolid={strictRes.IsValidSolid}, openShell={strictRes.IsOpenShell}, free={strictRes.FreeEdges}"));

            Assert.Equal("hybrid", strictRes.Kind);
            Assert.False(strictRes.Accepted);
            Assert.False(strictRes.IsValidSolid);
            Assert.True(strictRes.IsOpenShell);
            Assert.True(strictRes.FreeEdges > 0);

            // 2) RequireClosedSolid = false -> honest SHELL_BASED_SURFACE_MODEL
            var openRes = ConversionPipeline.Run(stl, new ConversionOptions
            {
                WorkingDirectory = Path.Combine(work, "out-open"),
                Mode = ConversionMode.Hybrid,
                RequireClosedSolid = false,
                WriteIges = false
            });

            output.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"Open Hybrid (relaxed): kind={openRes.Kind}, accepted={openRes.Accepted}, validSolid={openRes.IsValidSolid}, openShell={openRes.IsOpenShell}, free={openRes.FreeEdges}, analytic={openRes.AnalyticFaceCount}, nurbs={openRes.NurbsFaceCount}"));

            Assert.Equal("hybrid", openRes.Kind);
            Assert.True(openRes.Accepted);
            Assert.True(openRes.IsOpenShell);
            Assert.False(openRes.IsValidSolid);
            Assert.True(openRes.FreeEdges > 0);
            Assert.True(openRes.AnalyticFaceCount >= 1);
            Assert.True(openRes.NurbsFaceCount >= 1);
            string stepText = File.ReadAllText(openRes.StepPath);
            Assert.Contains("SHELL_BASED_SURFACE_MODEL", stepText, StringComparison.Ordinal);
            Assert.DoesNotContain("MANIFOLD_SOLID_BREP", stepText, StringComparison.Ordinal);
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }

    // =========================================================================
    // 4. End-to-End Hybrid Preview v3 + AP242 + Datum321 + Cross-Sections + HTML Report
    // =========================================================================

    [Fact]
    public void HybridMode_EndToEnd_MixedPreviewV3_Ap242_Datum321_CrossSections_And_HtmlReport()
    {
        var work = TempWorkDir("hybrid-e2e");
        try
        {
            var mesh = FlagPoleHybridScanTests.BuildFlagPoleScanFixture(noiseAmplitudeMm: 0.0);
            string stl = FlagPoleHybridScanTests.WriteBinaryStl(Path.Combine(work, "clean_flagpole.stl"), mesh);
            string sectionsDir = Path.Combine(work, "sections");
            string htmlPath = Path.Combine(work, "hybrid-report.html");

            var result = ConversionPipeline.Run(stl, new ConversionOptions
            {
                WorkingDirectory = Path.Combine(work, "out"),
                Mode = ConversionMode.Hybrid,
                StepSchema = StepSchema.Ap242,
                Alignment = AlignmentMode.Datum321,
                CrossSectionsDirectory = sectionsDir,
                HtmlReportPath = htmlPath,
                WriteIges = false
            });

            output.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"Hybrid E2E: kind={result.Kind} | validSolid={result.IsValidSolid} | free={result.FreeEdges} | align={result.AlignmentApplied} | schema={result.StepSchema} | analytic={result.AnalyticFaceCount}, nurbs={result.NurbsFaceCount} | sections={result.CrossSectionPaths.Count}"));

            Assert.Equal("hybrid", result.Kind);
            Assert.True(result.Accepted, string.Join("; ", result.Warnings));
            Assert.True(result.IsValidSolid, string.Join("; ", result.Warnings));
            Assert.Equal(0, result.FreeEdges);
            Assert.Equal(ArtifactStatus.Verified, result.Artifact.Status);
            Assert.True(result.AnalyticFaceCount >= 3);
            Assert.True(result.NurbsFaceCount >= 1);

            // AP242 STEP schema verification
            Assert.Equal("AP242DIS", result.StepSchema);
            string stepHeader = File.ReadAllText(result.StepPath);
            Assert.Contains("AP242", stepHeader, StringComparison.OrdinalIgnoreCase);

            // Datum321 alignment verification
            Assert.NotEqual("none", result.AlignmentApplied);
            Assert.NotNull(result.AlignmentMatrix4x4);
            Assert.Equal(16, result.AlignmentMatrix4x4!.Length);

            // Mixed Preview v3 verification (BOTH analytic bucket(s) AND NURBS bucket + DeviationSummary)
            Assert.False(string.IsNullOrWhiteSpace(result.PreviewPath));
            Assert.True(File.Exists(result.PreviewPath));
            var preview = PreviewMeshCodec.Read(result.PreviewPath!);
            Assert.Contains(preview.Buckets, b =>
                b.Kind is PreviewSurfaceKind.Plane or PreviewSurfaceKind.Cylinder or PreviewSurfaceKind.Cone
                    or PreviewSurfaceKind.Torus or PreviewSurfaceKind.Sphere);
            Assert.Contains(preview.Buckets, b => b.Kind == PreviewSurfaceKind.Nurbs);
            Assert.NotNull(preview.DeviationSummary);
            Assert.True(preview.DeviationSummary!.SampleCount > 0);

            // 2D Cross-Section export (DXF + SVG across XY/XZ/YZ)
            Assert.True(result.CrossSectionPaths.Count >= 6,
                $"Expected >= 6 DXF/SVG cross-section files, got {result.CrossSectionPaths.Count}");
            Assert.Contains(result.CrossSectionPaths, p => p.EndsWith(".dxf", StringComparison.OrdinalIgnoreCase) && File.Exists(p));
            Assert.Contains(result.CrossSectionPaths, p => p.EndsWith(".svg", StringComparison.OrdinalIgnoreCase) && File.Exists(p));

            // Offline HTML Metrology Report verification
            Assert.Equal(htmlPath, result.HtmlReportPath);
            Assert.True(File.Exists(htmlPath));
            string html = File.ReadAllText(htmlPath);
            Assert.Contains("HYBRID (Analytic + NURBS)", html);
            Assert.Contains("Planes", html);
            Assert.Contains("Cylinders", html);
            Assert.Contains("NURBS", html);
            Assert.Contains("<svg", html);
            Assert.DoesNotContain("http://", html, StringComparison.OrdinalIgnoreCase);
            Assert.DoesNotContain("https://", html, StringComparison.OrdinalIgnoreCase);

            // report.json telemetry verification
            string reportPath = Path.Combine(work, "out", "report.json");
            Assert.True(File.Exists(reportPath));
            var report = JsonSerializer.Deserialize<ConversionReport>(File.ReadAllText(reportPath))!;
            Assert.Equal("hybrid", report.ResultKind);
            Assert.True(report.SurfaceTypes.GetValueOrDefault("NURBS") >= 1);
            Assert.True(report.SurfaceTypes.GetValueOrDefault("CYLINDER") >= 2);
            Assert.True(report.SurfaceTypes.GetValueOrDefault("PLANE") >= 1);
            Assert.NotNull(report.EstimatedAnalyticShare);
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }
}
