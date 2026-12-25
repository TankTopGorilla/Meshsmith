using System.Diagnostics;
using Meshsmith.Core.Export;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using OCC.Core.BOPAlgo;
using OCC.Core.BRepAdaptor;
using OCC.Core.BRepAlgoAPI;
using OCC.Core.BRepCheck;
using OCC.Core.BRepGProp;
using OCC.Core.BRepPrimAPI;
using OCC.Core.GProp;
using OCC.Core.IFSelect;
using OCC.Core.STEPControl;
using OCC.Core.TopAbs;
using OCC.Core.TopExp;
using OCC.Core.TopoDS;
using OCC.Core.gp;
using Xunit;
using Xunit.Abstractions;

namespace Meshsmith.Core.Tests.Freeform;

public sealed class FreeformNurbsTests(ITestOutputHelper output)
{
    private static MeshData MakeUvSphere(double radius, int latSteps, int lonSteps)
    {
        var verts = new List<Vec3> { new(0, 0, radius) };
        for (int j = 1; j < latSteps; j++)
        {
            double phi = Math.PI * j / latSteps;
            double sp = Math.Sin(phi), cp = Math.Cos(phi);
            for (int i = 0; i < lonSteps; i++)
            {
                double theta = 2.0 * Math.PI * i / lonSteps;
                verts.Add(new Vec3(radius * sp * Math.Cos(theta), radius * sp * Math.Sin(theta), radius * cp));
            }
        }
        int southPole = verts.Count;
        verts.Add(new Vec3(0, 0, -radius));

        var idx = new List<int>();
        for (int i = 0; i < lonSteps; i++)
        {
            idx.Add(0); idx.Add(1 + i); idx.Add(1 + (i + 1) % lonSteps);
        }
        for (int j = 0; j < latSteps - 2; j++)
        {
            int row0 = 1 + j * lonSteps, row1 = row0 + lonSteps;
            for (int i = 0; i < lonSteps; i++)
            {
                int ni = (i + 1) % lonSteps;
                int a = row0 + i, b = row0 + ni, c = row1 + ni, d = row1 + i;
                idx.Add(a); idx.Add(d); idx.Add(c);
                idx.Add(a); idx.Add(c); idx.Add(b);
            }
        }
        int lastRow = 1 + (latSteps - 2) * lonSteps;
        for (int i = 0; i < lonSteps; i++)
        {
            idx.Add(lastRow + i); idx.Add(southPole); idx.Add(lastRow + (i + 1) % lonSteps);
        }
        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }

    private static MeshData MakeTorus(double majorR, double minorR, int uSteps, int vSteps)
    {
        var verts = new List<Vec3>(uSteps * vSteps);
        var idx = new List<int>(uSteps * vSteps * 6);
        for (int i = 0; i < uSteps; i++)
        {
            double u = 2.0 * Math.PI * i / uSteps;
            double cu = Math.Cos(u), su = Math.Sin(u);
            for (int j = 0; j < vSteps; j++)
            {
                double v = 2.0 * Math.PI * j / vSteps;
                double cv = Math.Cos(v), sv = Math.Sin(v);
                double r = majorR + minorR * cv;
                verts.Add(new Vec3(r * cu, r * su, minorR * sv));
            }
        }
        for (int i = 0; i < uSteps; i++)
        {
            int ni = (i + 1) % uSteps;
            for (int j = 0; j < vSteps; j++)
            {
                int nj = (j + 1) % vSteps;
                int a = i * vSteps + j;
                int b = ni * vSteps + j;
                int c = ni * vSteps + nj;
                int d = i * vSteps + nj;
                idx.Add(a); idx.Add(b); idx.Add(c);
                idx.Add(a); idx.Add(c); idx.Add(d);
            }
        }
        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }

    private static MeshData MakeCurvedSheet(int nx, int ny, double width, double height)
    {
        var verts = new List<Vec3>();
        var idx = new List<int>();
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            double u = (double)i / nx - 0.5;
            double v = (double)j / ny - 0.5;
            double x = u * width;
            double y = v * height;
            double z = 35.0 * Math.Cos(u * Math.PI * 0.8) + 12.0 * Math.Sin(v * Math.PI);
            verts.Add(new Vec3(x, y, z));
        }
        int cols = nx + 1;
        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            int a = j * cols + i, b = a + 1, c = a + cols + 1, d = a + cols;
            idx.Add(a); idx.Add(b); idx.Add(c);
            idx.Add(a); idx.Add(c); idx.Add(d);
        }
        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }

    private static MeshData MakeThinCurvedShell(int nx, int ny, double width, double height, double thick)
    {
        // Closed thin-walled curved bumper-like shell: outer sheet + inner sheet + perimeter rim
        var verts = new List<Vec3>();
        var idx = new List<int>();
        int cols = nx + 1;
        int nSheetVerts = (nx + 1) * (ny + 1);

        // Outer sheet
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            double u = (double)i / nx - 0.5;
            double v = (double)j / ny - 0.5;
            double z = 30.0 * Math.Cos(u * Math.PI * 0.7);
            verts.Add(new Vec3(u * width, v * height, z));
        }
        // Inner sheet shifted by -thick along Z
        for (int k = 0; k < nSheetVerts; k++)
            verts.Add(verts[k] - new Vec3(0, 0, thick));

        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            int a = j * cols + i, b = a + 1, c = a + cols + 1, d = a + cols;
            // Outer (+Z)
            idx.Add(a); idx.Add(b); idx.Add(c);
            idx.Add(a); idx.Add(c); idx.Add(d);
            // Inner (-Z)
            int ia = a + nSheetVerts, ib = b + nSheetVerts, ic = c + nSheetVerts, id = d + nSheetVerts;
            idx.Add(ia); idx.Add(ic); idx.Add(ib);
            idx.Add(ia); idx.Add(id); idx.Add(ic);
        }

        void AddRim(int a, int b)
        {
            int ia = a + nSheetVerts, ib = b + nSheetVerts;
            idx.Add(b); idx.Add(a); idx.Add(ia);
            idx.Add(b); idx.Add(ia); idx.Add(ib);
        }
        for (int i = 0; i < nx; i++) AddRim(i, i + 1);
        for (int j = 0; j < ny; j++) AddRim(j * cols + nx, (j + 1) * cols + nx);
        for (int i = nx; i > 0; i--) AddRim(ny * cols + i, ny * cols + i - 1);
        for (int j = ny; j > 0; j--) AddRim(j * cols, (j - 1) * cols);

        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }

    private static string TempFile(string ext) =>
        Path.Combine(Path.GetTempPath(), $"meshsmith-ff-test-{Guid.NewGuid():N}{ext}");

    [Fact]
    public void SphereConvertsToWatertightPackedNurbsSolidStep()
    {
        NativeLoader.Configure();
        var sphere = MakeUvSphere(radius: 50.0, latSteps: 28, lonSteps: 56);
        string stepPath = TempFile(".step");
        try
        {
            var engine = new FreeformAutoSurfacingEngine();
            var res = engine.Convert(sphere, stepPath, new FreeformOptions(
                TargetQuads: 320, DenoiseIterations: 0, RefitInteriorPoles: true));

            output.WriteLine($"Sphere: quads={res.QuadCount} faces={res.NurbsFaceCount} knotsRemoved={res.InternalKnotsRemoved} refitted={res.PatchesRefitted} vol={res.VolumeMm3:F0} med={res.Deviation.CombinedMedianMm:F3} p95={res.Deviation.CombinedP95Mm:F3}mm");

            Assert.True(res.IsSolid);
            Assert.Equal(1, res.SolidCount);
            Assert.Equal(0, res.FreeEdgeCount);
            Assert.True(res.IsValid);
            Assert.Equal(ArtifactStatus.Verified, res.Artifact.Status);
            Assert.True(res.NurbsFaceCount < res.QuadCount, "PatchPacker should reduce face count below quad count");
            Assert.True(res.Deviation.CombinedMedianMm < 0.25, $"Median deviation too high: {res.Deviation.CombinedMedianMm:F3} mm");
            Assert.True(res.Deviation.CombinedP95Mm < 0.55, $"P95 deviation too high: {res.Deviation.CombinedP95Mm:F3} mm");

            double exactVol = 4.0 / 3.0 * Math.PI * 50.0 * 50.0 * 50.0;
            double volErrPct = Math.Abs(res.VolumeMm3 - exactVol) / exactVol * 100.0;
            Assert.True(volErrPct < 2.0, $"Volume error {volErrPct:F2}% exceeds 2%");

            string step = File.ReadAllText(stepPath);
            Assert.Contains("B_SPLINE_SURFACE_WITH_KNOTS", step);
            Assert.Contains("MANIFOLD_SOLID_BREP", step);
            Assert.DoesNotContain("SHELL_BASED_SURFACE_MODEL", step);
            AssertCadBooleanEditableAndC1Clean(stepPath);
        }
        finally
        {
            if (File.Exists(stepPath)) File.Delete(stepPath);
        }
    }

    [Fact]
    public void TorusConvertsToWatertightPackedNurbsSolidStep()
    {
        NativeLoader.Configure();
        var torus = MakeTorus(majorR: 60.0, minorR: 20.0, uSteps: 48, vSteps: 28);
        string stepPath = TempFile(".step");
        try
        {
            var engine = new FreeformAutoSurfacingEngine();
            var res = engine.Convert(torus, stepPath, new FreeformOptions(
                TargetQuads: 480, DenoiseIterations: 0, RefitInteriorPoles: true));

            output.WriteLine($"Torus: quads={res.QuadCount} faces={res.NurbsFaceCount} knotsRemoved={res.InternalKnotsRemoved} vol={res.VolumeMm3:F0} med={res.Deviation.CombinedMedianMm:F3} p95={res.Deviation.CombinedP95Mm:F3}mm");

            Assert.True(res.IsSolid);
            Assert.Equal(1, res.SolidCount);
            Assert.Equal(0, res.FreeEdgeCount);
            Assert.True(res.IsValid);
            Assert.Equal(ArtifactStatus.Verified, res.Artifact.Status);
            Assert.True(res.Deviation.CombinedMedianMm < 0.35);
            Assert.True(res.Deviation.CombinedP95Mm < 0.80);
            AssertCadBooleanEditableAndC1Clean(stepPath);
        }
        finally
        {
            if (File.Exists(stepPath)) File.Delete(stepPath);
        }
    }

    [Fact]
    public void OpenCurvedSheetProducesHonestSurfaceModelAndSolidifiesWithThicken()
    {
        NativeLoader.Configure();
        var sheet = MakeCurvedSheet(36, 24, width: 320.0, height: 180.0);
        string surfPath = TempFile(".step");
        string solidPath = TempFile(".step");
        try
        {
            var engine = new FreeformAutoSurfacingEngine();

            // 1. Default open surface model
            var surf = engine.Convert(sheet, surfPath, new FreeformOptions(
                TargetQuads: 280, DenoiseIterations: 0, RefitInteriorPoles: true));

            output.WriteLine($"OpenSheet surface: quads={surf.QuadCount} faces={surf.NurbsFaceCount} free={surf.FreeEdgeCount} area={surf.SurfaceAreaMm2:F0}/{surf.OriginalAreaMm2:F0} med={surf.Deviation.CombinedMedianMm:F3} p95={surf.Deviation.CombinedP95Mm:F3}mm");

            Assert.False(surf.IsSolid);
            Assert.True(surf.IsValid);
            Assert.Equal(ArtifactStatus.Verified, surf.Artifact.Status);
            Assert.True(surf.Deviation.CombinedMedianMm < 0.25);
            Assert.True(surf.Deviation.CombinedP95Mm < 0.70);
            double areaRatio = surf.SurfaceAreaMm2 / surf.OriginalAreaMm2;
            Assert.InRange(areaRatio, 0.94, 1.06);

            string surfStep = File.ReadAllText(surfPath);
            Assert.Contains("B_SPLINE_SURFACE_WITH_KNOTS", surfStep);
            Assert.Contains("SHELL_BASED_SURFACE_MODEL", surfStep);
            Assert.DoesNotContain("MANIFOLD_SOLID_BREP", surfStep);

            // 2. Thickened 3.0 mm solid body via CageSolidifier
            var solid = engine.Convert(sheet, solidPath, new FreeformOptions(
                TargetQuads: 280, DenoiseIterations: 0, ThickenMm: 3.0, RefitInteriorPoles: true));

            output.WriteLine($"OpenSheet thickened 3mm: quads={solid.QuadCount} faces={solid.NurbsFaceCount} solids={solid.SolidCount} free={solid.FreeEdgeCount} vol={solid.VolumeMm3:F0} m2sMed={solid.Deviation.MeshToNurbsMedianMm:F3}mm");

            Assert.True(solid.IsSolid);
            Assert.Equal(1, solid.SolidCount);
            Assert.Equal(0, solid.FreeEdgeCount);
            Assert.True(solid.IsValid);
            Assert.Equal(ArtifactStatus.Verified, solid.Artifact.Status);
            double expectedVol = surf.OriginalAreaMm2 * 3.0;
            Assert.InRange(solid.VolumeMm3, expectedVol * 0.85, expectedVol * 1.15);

            string solidStep = File.ReadAllText(solidPath);
            Assert.Contains("MANIFOLD_SOLID_BREP", solidStep);
            AssertCadBooleanEditableAndC1Clean(solidPath);
        }
        finally
        {
            if (File.Exists(surfPath)) File.Delete(surfPath);
            if (File.Exists(solidPath)) File.Delete(solidPath);
        }
    }

    [Fact]
    public void ThinWalledClosedShellAutoDetectsAndProducesWatertightSolidStep()
    {
        NativeLoader.Configure();
        var thin = MakeThinCurvedShell(28, 16, width: 300.0, height: 150.0, thick: 3.0);
        string stepPath = TempFile(".step");
        try
        {
            var engine = new FreeformAutoSurfacingEngine();
            var res = engine.Convert(thin, stepPath, new FreeformOptions(
                TargetQuads: 260, DenoiseIterations: 0, RefitInteriorPoles: true));

            output.WriteLine($"ThinShell: detected={res.ThinWallDetected} thick={res.AppliedThicknessMm:F2}mm faces={res.NurbsFaceCount} solids={res.SolidCount} free={res.FreeEdgeCount} med={res.Deviation.CombinedMedianMm:F3} p95={res.Deviation.CombinedP95Mm:F3}mm");

            Assert.True(res.ThinWallDetected);
            Assert.True(res.IsSolid);
            Assert.Equal(1, res.SolidCount);
            Assert.Equal(0, res.FreeEdgeCount);
            Assert.True(res.IsValid);
            Assert.Equal(ArtifactStatus.Verified, res.Artifact.Status);
            Assert.True(res.Deviation.CombinedMedianMm < 0.35);
            AssertCadBooleanEditableAndC1Clean(stepPath);
        }
        finally
        {
            if (File.Exists(stepPath)) File.Delete(stepPath);
        }
    }

    [Fact]
    public void FreeformExportsVerifiedIges()
    {
        NativeLoader.Configure();
        var sphere = MakeUvSphere(radius: 40.0, latSteps: 20, lonSteps: 40);
        string igesPath = TempFile(".igs");
        try
        {
            var engine = new FreeformAutoSurfacingEngine();
            var res = engine.Convert(sphere, igesPath, new FreeformOptions(
                TargetQuads: 200, DenoiseIterations: 0, RefitInteriorPoles: true));

            Assert.True(res.IsSolid);
            Assert.True(res.IsValid);
            Assert.Equal(ArtifactStatus.Verified, res.Artifact.Status);
        }
        finally
        {
            if (File.Exists(igesPath)) File.Delete(igesPath);
        }
    }

    [Fact]
    [Trait("Category", "Benchmark")]
    public void RealBumperScansIfPresentMeetAutoSurfacingAcceptanceGates()
    {
        NativeLoader.Configure();
        string? repoRoot = FindRepoRoot();
        if (repoRoot is null) return;

        var engine = new FreeformAutoSurfacingEngine();

        string s13Path = Path.Combine(repoRoot, "benchmarks", "scans", "S13_Custom_Bumper.stl");
        if (File.Exists(s13Path))
        {
            string outS13 = TempFile(".step");
            try
            {
                var sw = Stopwatch.StartNew();
                var mesh = MeshWelder.Weld(StlReader.Read(s13Path), 1e-4);
                var res = engine.Convert(mesh, outS13, new FreeformOptions(
                    Detail: FreeformDetailPreset.Medium, DenoiseIterations: 0, RefitInteriorPoles: true));

                var s13Shape = ReadStepShape(outS13);
                var s13Audit = FreeformQualityAuditor.Audit(s13Shape);
                output.WriteLine($"S13 ({sw.Elapsed.TotalSeconds:F2}s): thin={res.ThinWallDetected} quads={res.QuadCount} faces={res.NurbsFaceCount} (bspline={s13Audit.BsplineFaces}, plane={s13Audit.PlaneFaces}) ({mesh.TriangleCount / Math.Max(1, res.NurbsFaceCount)} tris/face) solids={res.SolidCount} free={res.FreeEdgeCount} valid={res.IsValid} art={res.Artifact.Status} area={res.SurfaceAreaMm2 / res.OriginalAreaMm2:F3}x m2s=({res.Deviation.MeshToNurbsMedianMm:F3}/{res.Deviation.MeshToNurbsP95Mm:F3}/{res.Deviation.MeshToNurbsMaxMm:F2}) s2m=({res.Deviation.NurbsToMeshMedianMm:F3}/{res.Deviation.NurbsToMeshP95Mm:F3}/{res.Deviation.NurbsToMeshMaxMm:F2}) mm | G1 smoothSeams={s13Audit.SmoothSeamCount} med={s13Audit.G1KinkMedianDeg:F3}deg p90={s13Audit.G1KinkP90Deg:F3}deg p95={s13Audit.G1KinkP95Deg:F3}deg max={s13Audit.G1KinkMaxDeg:F2}deg >1deg={s13Audit.SeamsOver1Deg} >3deg={s13Audit.SeamsOver3Deg} | knots C2={s13Audit.C2InternalKnots} C1mult2={s13Audit.C1Mult2InternalKnots}");

                Assert.True(res.ThinWallDetected);
                Assert.True(res.IsSolid);
                Assert.Equal(1, res.SolidCount);
                Assert.Equal(0, res.FreeEdgeCount);
                Assert.True(res.IsValid);
                Assert.Equal(ArtifactStatus.Verified, res.Artifact.Status);
                Assert.True(res.NurbsFaceCount <= 520, $"Expected compact Class-A face count <= 520, got {res.NurbsFaceCount}");
                Assert.Equal(0, s13Audit.C1Mult2InternalKnots);
                Assert.True(s13Audit.G1KinkMedianDeg <= 0.25, $"Expected G1 kink median <= 0.25 deg, got {s13Audit.G1KinkMedianDeg:F3} deg");
                Assert.True(s13Audit.G1KinkP90Deg <= 2.8, $"Expected G1 kink P90 <= 2.8 deg, got {s13Audit.G1KinkP90Deg:F3} deg");
                Assert.True(res.Deviation.MeshToNurbsMedianMm <= 0.115, $"Expected m2s median <= 0.115 mm, got {res.Deviation.MeshToNurbsMedianMm:F3} mm");
                Assert.True(res.Deviation.MeshToNurbsP95Mm <= 1.25, $"Expected m2s P95 <= 1.25 mm, got {res.Deviation.MeshToNurbsP95Mm:F3} mm");
                AssertCadBooleanEditableAndC1Clean(outS13, checkSelfInter: true);
            }
            finally
            {
                if (File.Exists(outS13)) File.Delete(outS13);
            }
        }

        string mr2Path = Path.Combine(repoRoot, "benchmarks", "scans", "Original_Scan_Border_Style_Front_Bumper.stl");
        if (File.Exists(mr2Path))
        {
            string outSurf = TempFile(".step");
            string outSolid = TempFile(".step");
            try
            {
                var sw = Stopwatch.StartNew();
                var mesh = MeshWelder.Weld(StlReader.Read(mr2Path), 1e-4);

                var surf = engine.Convert(mesh, outSurf, new FreeformOptions(
                    Detail: FreeformDetailPreset.Medium, DenoiseIterations: 1, RefitInteriorPoles: true));
                var mr2SurfAudit = FreeformQualityAuditor.Audit(ReadStepShape(outSurf));
                output.WriteLine($"MR2 surface ({sw.Elapsed.TotalSeconds:F2}s): quads={surf.QuadCount} faces={surf.NurbsFaceCount} (bspline={mr2SurfAudit.BsplineFaces}, plane={mr2SurfAudit.PlaneFaces}) ({mesh.TriangleCount / Math.Max(1, surf.NurbsFaceCount)} tris/face) free={surf.FreeEdgeCount} valid={surf.IsValid} art={surf.Artifact.Status} area={surf.SurfaceAreaMm2 / surf.OriginalAreaMm2:F3}x m2s=({surf.Deviation.MeshToNurbsMedianMm:F3}/{surf.Deviation.MeshToNurbsP95Mm:F3}) s2m=({surf.Deviation.NurbsToMeshMedianMm:F3}/{surf.Deviation.NurbsToMeshP95Mm:F3}) mm | G1 med={mr2SurfAudit.G1KinkMedianDeg:F3}deg p90={mr2SurfAudit.G1KinkP90Deg:F3}deg C2={mr2SurfAudit.C2InternalKnots} C1mult2={mr2SurfAudit.C1Mult2InternalKnots}");

                Assert.False(surf.IsSolid);
                Assert.True(surf.IsValid);
                Assert.Equal(ArtifactStatus.Verified, surf.Artifact.Status);
                Assert.Equal(0, mr2SurfAudit.C1Mult2InternalKnots);
                Assert.True(surf.NurbsFaceCount < 1600);
                Assert.True(surf.Deviation.MeshToNurbsMedianMm < 0.75, $"MR2 m2sMed={surf.Deviation.MeshToNurbsMedianMm:F3}");
                Assert.True(surf.Deviation.NurbsToMeshMedianMm < 0.75, $"MR2 s2mMed={surf.Deviation.NurbsToMeshMedianMm:F3}");
                AssertC1ContinuityAndNoSmallEdges(outSurf);

                sw.Restart();
                var solid = engine.Convert(mesh, outSolid, new FreeformOptions(
                    Detail: FreeformDetailPreset.Medium, DenoiseIterations: 1, ThickenMm: 3.0, RefitInteriorPoles: true));
                var mr2SolidAudit = FreeformQualityAuditor.Audit(ReadStepShape(outSolid));
                output.WriteLine($"MR2 solid 3mm ({sw.Elapsed.TotalSeconds:F2}s): quads={solid.QuadCount} faces={solid.NurbsFaceCount} (bspline={mr2SolidAudit.BsplineFaces}, plane={mr2SolidAudit.PlaneFaces}) solids={solid.SolidCount} free={solid.FreeEdgeCount} valid={solid.IsValid} art={solid.Artifact.Status} vol={solid.VolumeMm3 / 1e6:F3} L m2s=({solid.Deviation.MeshToNurbsMedianMm:F3}/{solid.Deviation.MeshToNurbsP95Mm:F3}) mm | G1 med={mr2SolidAudit.G1KinkMedianDeg:F3}deg p90={mr2SolidAudit.G1KinkP90Deg:F3}deg C2={mr2SolidAudit.C2InternalKnots} C1mult2={mr2SolidAudit.C1Mult2InternalKnots}");

                Assert.True(solid.IsSolid);
                Assert.Equal(1, solid.SolidCount);
                Assert.Equal(0, solid.FreeEdgeCount);
                Assert.True(solid.IsValid);
                Assert.Equal(ArtifactStatus.Verified, solid.Artifact.Status);
                Assert.Equal(0, mr2SolidAudit.C1Mult2InternalKnots);
                Assert.True(solid.VolumeMm3 > 1e6);
                AssertCadBooleanEditableAndC1Clean(outSolid, checkSelfInter: true);
            }
            finally
            {
                if (File.Exists(outSurf)) File.Delete(outSurf);
                if (File.Exists(outSolid)) File.Delete(outSolid);
            }
        }
    }

    private static TopoDS_Shape ReadStepShape(string stepPath)
    {
        var reader = new STEPControl_Reader();
        Assert.Equal(IFSelect_ReturnStatus.IFSelect_RetDone, reader.ReadFile(stepPath));
        reader.TransferRoots();
        var shape = reader.OneShape();
        Assert.False(shape.IsNull());
        return shape;
    }

    private void AssertC1ContinuityAndNoSmallEdges(string stepPath, bool checkSelfInter = false)
    {
        var shape = ReadStepShape(stepPath);
        var aa = new BOPAlgo_ArgumentAnalyzer();
        aa.SetShape1(shape);
        aa.ArgumentTypeMode() = false;
        aa.SelfInterMode() = checkSelfInter;
        aa.SmallEdgeMode() = true;
        aa.RebuildFaceMode() = false;
        aa.TangentMode() = false;
        aa.MergeVertexMode() = false;
        aa.MergeEdgeMode() = false;
        aa.ContinuityMode() = true;
        aa.CurveOnSurfaceMode() = true;
        aa.Perform();
        if (aa.HasFaulty())
        {
            var flags = new List<string>();
            void TestFlag(string name, Action<BOPAlgo_ArgumentAnalyzer> cfg)
            {
                var sub = new BOPAlgo_ArgumentAnalyzer();
                sub.SetShape1(shape);
                sub.ArgumentTypeMode() = false;
                sub.SelfInterMode() = false;
                sub.SmallEdgeMode() = false;
                sub.RebuildFaceMode() = false;
                sub.TangentMode() = false;
                sub.MergeVertexMode() = false;
                sub.MergeEdgeMode() = false;
                sub.ContinuityMode() = false;
                sub.CurveOnSurfaceMode() = false;
                cfg(sub);
                sub.Perform();
                if (sub.HasFaulty()) flags.Add(name);
            }
            TestFlag("Continuity", x => x.ContinuityMode() = true);
            TestFlag("SmallEdge", x => x.SmallEdgeMode() = true);
            TestFlag("PCurve", x => x.CurveOnSurfaceMode() = true);
            if (checkSelfInter && flags.Count == 0) flags.Add("SelfInter");

            var details = new List<string>();
            int idx = 0;
            foreach (var item in aa.GetCheckResult())
            {
                if (idx < 10)
                {
                    var fList = new List<string>();
                    foreach (var fs in item.GetFaultyShapes1())
                    {
                        if (fs.IsNull()) { fList.Add("null"); continue; }
                        if (fs.ShapeType() == TopAbs_ShapeEnum.TopAbs_FACE)
                        {
                            var f = TopoDS.Face(fs);
                            var sp = new GProp_GProps();
                            BRepGProp.SurfaceProperties(f, sp, 1e-4);
                            var ad = new BRepAdaptor_Surface(f, true);
                            fList.Add($"Face(area={sp.Mass():F1}, u=[{ad.FirstUParameter():F0},{ad.LastUParameter():F0}], v=[{ad.FirstVParameter():F0},{ad.LastVParameter():F0}])");
                        }
                        else
                        {
                            fList.Add(fs.ShapeType().ToString());
                        }
                    }
                    details.Add($"[{idx}] {item.GetCheckStatus()}: {string.Join(" | ", fList)}");
                }
                idx++;
            }
            output.WriteLine($"  BOPAlgo CheckResult count={idx}:");
            foreach (var d in details) output.WriteLine($"    {d}");
            Assert.Fail($"BOPAlgo_ArgumentAnalyzer flagged [{string.Join(", ", flags)}] faults in {Path.GetFileName(stepPath)}");
        }
    }

    private void AssertCadBooleanEditableAndC1Clean(string stepPath, bool checkSelfInter = false)
    {
        AssertC1ContinuityAndNoSmallEdges(stepPath, checkSelfInter);
        var shape = ReadStepShape(stepPath);
        var origProps = new GProp_GProps();
        BRepGProp.VolumeProperties(shape, origProps, true);
        double origVol = Math.Abs(origProps.Mass());
        Assert.True(origVol > 0);

        // Pick the largest NURBS face midpoint so the boolean cut always intersects a real wall
        // regardless of model coordinate orientation.
        TopoDS_Face? bestFace = null;
        double bestArea = -1.0;
        var fex = new TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_FACE);
        while (fex.More())
        {
            var f = TopoDS.Face(fex.Current());
            var sp = new GProp_GProps();
            BRepGProp.SurfaceProperties(f, sp, 1e-4);
            if (sp.Mass() > bestArea)
            {
                bestArea = sp.Mass();
                bestFace = f;
            }
            fex.Next();
        }
        Assert.NotNull(bestFace);
        var adapt = new BRepAdaptor_Surface(bestFace!, true);
        var mid = adapt.Value(
            0.5 * (adapt.FirstUParameter() + adapt.LastUParameter()),
            0.5 * (adapt.FirstVParameter() + adapt.LastVParameter()));
        double half = Math.Clamp(Math.Sqrt(bestArea) * 0.25, 8.0, 35.0);

        var tool = new BRepPrimAPI_MakeBox(
            new gp_Pnt(mid.X() - half, mid.Y() - half, mid.Z() - half),
            new gp_Pnt(mid.X() + half, mid.Y() + half, mid.Z() + half)).Shape();
        var cut = new BRepAlgoAPI_Cut(shape, tool);
        Assert.True(cut.IsDone(), $"OCCT BRepAlgoAPI_Cut failed on {Path.GetFileName(stepPath)}");
        Assert.False(cut.HasErrors(), $"OCCT BRepAlgoAPI_Cut reported errors on {Path.GetFileName(stepPath)}");
        var cutShape = cut.Shape();
        Assert.True(new BRepCheck_Analyzer(cutShape).IsValid(), $"Boolean cut result failed BRepCheck_Analyzer on {Path.GetFileName(stepPath)}");

        var cutProps = new GProp_GProps();
        BRepGProp.VolumeProperties(cutShape, cutProps, true);
        double cutVol = Math.Abs(cutProps.Mass());
        Assert.True(cutVol > 0 && cutVol < origVol * 0.9999,
            $"Expected boolean cut to remove material cleanly (orig={origVol:F1}, cut={cutVol:F1} mm^3)");
        output.WriteLine($"  CAD Boolean Cut OK ({Path.GetFileName(stepPath)}): {origVol:F0} -> {cutVol:F0} mm^3 (-{origVol - cutVol:F0} mm^3)");
    }

    private static string? FindRepoRoot()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null)
        {
            if (File.Exists(Path.Combine(dir.FullName, "Meshsmith.slnx"))) return dir.FullName;
            dir = dir.Parent;
        }
        return null;
    }
}
