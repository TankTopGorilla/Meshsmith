using System.Text;
using Meshsmith.Core.Brep;
using Meshsmith.Core.Export;
using OCC.Core.BRepBuilderAPI;
using OCC.Core.BRepGProp;
using OCC.Core.BRepPrimAPI;
using OCC.Core.Geom;
using OCC.Core.GProp;
using OCC.Core.gp;
using OCC.Core.IFSelect;
using OCC.Core.STEPControl;
using OCC.Core.TColgp;
using OCC.Core.TColStd;
using OCC.Core.TopAbs;
using OCC.Core.TopExp;
using OCC.Core.TopoDS;
using Xunit;

namespace Meshsmith.Core.Tests;

public sealed class StepAp242Tests
{
    private static string ExtractFileSchemaSection(string stepText)
    {
        int start = stepText.IndexOf("FILE_SCHEMA", StringComparison.OrdinalIgnoreCase);
        Assert.True(start >= 0, "STEP header is missing FILE_SCHEMA.");
        int end = stepText.IndexOf(';', start);
        Assert.True(end > start, "Unterminated FILE_SCHEMA statement.");
        return stepText.Substring(start, end - start + 1);
    }

    [Fact]
    public void Write_defaults_to_AP242_schema_and_roundtrips_solid()
    {
        NativeLoader.Configure();
        var box = new BRepPrimAPI_MakeBox(10, 20, 30).Solid();
        string path = Path.Combine(Path.GetTempPath(), $"meshsmith-ap242-default-{Guid.NewGuid():N}.step");
        try
        {
            StepExporter.Write(box, path);

            string text = File.ReadAllText(path, Encoding.UTF8);
            string schemaStmt = ExtractFileSchemaSection(text);
            Assert.Contains("AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF", schemaStmt, StringComparison.OrdinalIgnoreCase);
            Assert.DoesNotContain("AUTOMOTIVE_DESIGN", schemaStmt, StringComparison.OrdinalIgnoreCase);

            var check = ArtifactVerifier.Verify(path, expectedFaces: 6, expectedSolids: 1, expectedVolume: 6000.0);
            Assert.Equal(ArtifactStatus.Verified, check.Status);
            Assert.True(check.IsValid);

            var reader = new STEPControl_Reader();
            Assert.Equal(IFSelect_ReturnStatus.IFSelect_RetDone, reader.ReadFile(path));
            Assert.True(reader.TransferRoots() > 0);
            var back = reader.OneShape();
            var props = new GProp_GProps();
            BRepGProp.VolumeProperties(back, props);
            Assert.Equal(6000.0, props.Mass(), 2);
        }
        finally
        {
            if (File.Exists(path)) File.Delete(path);
        }
    }

    [Fact]
    public void Write_switches_deterministically_between_AP214_and_AP242()
    {
        NativeLoader.Configure();
        var box = new BRepPrimAPI_MakeBox(12, 15, 8).Solid();
        string p214a = Path.Combine(Path.GetTempPath(), $"meshsmith-ap214a-{Guid.NewGuid():N}.step");
        string p242 = Path.Combine(Path.GetTempPath(), $"meshsmith-ap242-{Guid.NewGuid():N}.step");
        string p214b = Path.Combine(Path.GetTempPath(), $"meshsmith-ap214b-{Guid.NewGuid():N}.step");
        try
        {
            StepExporter.Write(box, p214a, StepSchema.Ap214);
            StepExporter.Write(box, p242, StepSchema.Ap242);
            StepExporter.Write(box, p214b, StepSchema.Ap214);

            string s214a = ExtractFileSchemaSection(File.ReadAllText(p214a));
            string s242 = ExtractFileSchemaSection(File.ReadAllText(p242));
            string s214b = ExtractFileSchemaSection(File.ReadAllText(p214b));

            Assert.Contains("AUTOMOTIVE_DESIGN", s214a, StringComparison.OrdinalIgnoreCase);
            Assert.DoesNotContain("AP242", s214a, StringComparison.OrdinalIgnoreCase);

            Assert.Contains("AP242", s242, StringComparison.OrdinalIgnoreCase);
            Assert.DoesNotContain("AUTOMOTIVE_DESIGN", s242, StringComparison.OrdinalIgnoreCase);

            Assert.Contains("AUTOMOTIVE_DESIGN", s214b, StringComparison.OrdinalIgnoreCase);

            Assert.Equal(ArtifactStatus.Verified, ArtifactVerifier.Verify(p214a, 6, 1, 1440.0).Status);
            Assert.Equal(ArtifactStatus.Verified, ArtifactVerifier.Verify(p242, 6, 1, 1440.0).Status);
            Assert.Equal(ArtifactStatus.Verified, ArtifactVerifier.Verify(p214b, 6, 1, 1440.0).Status);
        }
        finally
        {
            foreach (var p in new[] { p214a, p242, p214b })
                if (File.Exists(p)) File.Delete(p);
        }
    }

    [Fact]
    public void WriteSurfaceModel_supports_AP242_default_and_AP214_fallback()
    {
        NativeLoader.Configure();
        var poly1 = new BRepBuilderAPI_MakePolygon(
            new gp_Pnt(0, 0, 0), new gp_Pnt(10, 0, 0), new gp_Pnt(10, 10, 0), new gp_Pnt(0, 10, 0), true);
        var poly2 = new BRepBuilderAPI_MakePolygon(
            new gp_Pnt(10, 0, 0), new gp_Pnt(10, 10, 0), new gp_Pnt(10, 10, 10), new gp_Pnt(10, 0, 10), true);
        var faces = new[]
        {
            new BRepBuilderAPI_MakeFace(poly1.Wire()).Face(),
            new BRepBuilderAPI_MakeFace(poly2.Wire()).Face()
        };

        string path242 = Path.Combine(Path.GetTempPath(), $"meshsmith-open-ap242-{Guid.NewGuid():N}.step");
        string path214 = Path.Combine(Path.GetTempPath(), $"meshsmith-open-ap214-{Guid.NewGuid():N}.step");
        try
        {
            StepExporter.WriteSurfaceModel(faces, path242);
            StepExporter.WriteSurfaceModel(faces, path214, StepSchema.Ap214);

            string text242 = File.ReadAllText(path242);
            string text214 = File.ReadAllText(path214);

            Assert.Contains("AP242", ExtractFileSchemaSection(text242), StringComparison.OrdinalIgnoreCase);
            Assert.Contains("SHELL_BASED_SURFACE_MODEL", text242, StringComparison.Ordinal);
            Assert.Contains("OPEN_SHELL", text242, StringComparison.Ordinal);
            Assert.DoesNotContain("MANIFOLD_SOLID_BREP", text242, StringComparison.Ordinal);

            Assert.Contains("AUTOMOTIVE_DESIGN", ExtractFileSchemaSection(text214), StringComparison.OrdinalIgnoreCase);
            Assert.Contains("SHELL_BASED_SURFACE_MODEL", text214, StringComparison.Ordinal);

            Assert.Equal(ArtifactStatus.Verified, ArtifactVerifier.VerifySurfaceModel(path242, expectedFaces: 2, expectedArea: 200.0).Status);
            Assert.Equal(ArtifactStatus.Verified, ArtifactVerifier.VerifySurfaceModel(path214, expectedFaces: 2, expectedArea: 200.0).Status);
        }
        finally
        {
            if (File.Exists(path242)) File.Delete(path242);
            if (File.Exists(path214)) File.Delete(path214);
        }
    }

    [Fact]
    public void StepTextMender_preserves_AP242_header_on_noop_and_mended_torus_and_bspline()
    {
        NativeLoader.Configure();
        var torus = new BRepPrimAPI_MakeTorus(10.0, 3.0).Solid();
        string torusPath = Path.Combine(Path.GetTempPath(), $"meshsmith-ap242-torus-{Guid.NewGuid():N}.step");
        string bsplinePath = Path.Combine(Path.GetTempPath(), $"meshsmith-ap242-bspline-{Guid.NewGuid():N}.step");
        try
        {
            // 1. Torus AP242: clean is no-op; inverted bound is mended while keeping AP242 FILE_SCHEMA verbatim.
            StepExporter.Write(torus, torusPath, StepSchema.Ap242);
            string cleanTorus = File.ReadAllText(torusPath);
            string origSchema = ExtractFileSchemaSection(cleanTorus);
            Assert.Contains("AP242", origSchema, StringComparison.OrdinalIgnoreCase);
            Assert.False(StepTextMender.Mend(cleanTorus).Changed);

            int fbIdx = cleanTorus.IndexOf("FACE_OUTER_BOUND(", StringComparison.Ordinal);
            if (fbIdx < 0) fbIdx = cleanTorus.IndexOf("FACE_BOUND(", StringComparison.Ordinal);
            Assert.True(fbIdx > 0);
            int semiIdx = cleanTorus.IndexOf(';', fbIdx);
            string origStmt = cleanTorus.Substring(fbIdx, semiIdx - fbIdx + 1);
            string flippedStmt = origStmt.Contains(",.T.);", StringComparison.Ordinal)
                ? origStmt.Replace(",.T.);", ",.F.);", StringComparison.Ordinal)
                : origStmt.Replace(",.F.);", ",.T.);", StringComparison.Ordinal);
            string brokenTorus = cleanTorus.Substring(0, fbIdx) + flippedStmt + cleanTorus.Substring(semiIdx + 1);

            var fixedTorus = StepTextMender.Mend(brokenTorus);
            Assert.True(fixedTorus.Changed);
            Assert.Equal(1, fixedTorus.TorusLoopsFixed);
            Assert.Equal(origSchema, ExtractFileSchemaSection(fixedTorus.Text));
            Assert.False(StepTextMender.Mend(fixedTorus.Text).Changed);

            File.WriteAllText(torusPath, fixedTorus.Text, new UTF8Encoding(false));
            double expectedTorusVol = 2.0 * Math.PI * Math.PI * 10.0 * 3.0 * 3.0;
            Assert.Equal(ArtifactStatus.Verified, ArtifactVerifier.Verify(torusPath, 1, 1, expectedTorusVol).Status);

            // 2. Clamped B-Spline AP242: drifted control point snapped cleanly while keeping AP242 header intact.
            var poles = new TColgp_Array1OfPnt(1, 4);
            poles.SetValue(1, new gp_Pnt(0, 0, 0));
            poles.SetValue(2, new gp_Pnt(3, 1.5, 0));
            poles.SetValue(3, new gp_Pnt(7, 1.5, 0));
            poles.SetValue(4, new gp_Pnt(10, 0, 0));
            var knots = new TColStd_Array1OfReal(1, 2);
            knots.SetValue(1, 0.0); knots.SetValue(2, 1.0);
            var mults = new TColStd_Array1OfInteger(1, 2);
            mults.SetValue(1, 4); mults.SetValue(2, 4);
            var bs = new Geom_BSplineCurve(poles, knots, mults, 3);

            var v0 = new BRepBuilderAPI_MakeVertex(new gp_Pnt(0, 0, 0)).Vertex();
            var v1 = new BRepBuilderAPI_MakeVertex(new gp_Pnt(10, 0, 0)).Vertex();
            var v2 = new BRepBuilderAPI_MakeVertex(new gp_Pnt(10, 10, 0)).Vertex();
            var v3 = new BRepBuilderAPI_MakeVertex(new gp_Pnt(0, 10, 0)).Vertex();
            var wire = new BRepBuilderAPI_MakeWire(
                new BRepBuilderAPI_MakeEdge(bs, v0, v1).Edge(),
                new BRepBuilderAPI_MakeEdge(v1, v2).Edge(),
                new BRepBuilderAPI_MakeEdge(v2, v3).Edge(),
                new BRepBuilderAPI_MakeEdge(v3, v0).Edge()).Wire();
            var face = new BRepBuilderAPI_MakeFace(wire, true).Face();

            StepExporter.WriteSurfaceModel(new[] { face }, bsplinePath, StepSchema.Ap242);
            string cleanBs = File.ReadAllText(bsplinePath);
            string bsSchema = ExtractFileSchemaSection(cleanBs);
            Assert.Contains("AP242", bsSchema, StringComparison.OrdinalIgnoreCase);

            int bsIdx = cleanBs.IndexOf("B_SPLINE_CURVE_WITH_KNOTS(", StringComparison.Ordinal);
            Assert.True(bsIdx > 0);
            int cpStart = cleanBs.IndexOf("(#", bsIdx, StringComparison.Ordinal);
            int comma = cleanBs.IndexOf(',', cpStart);
            string firstCpRef = cleanBs.Substring(cpStart + 1, comma - cpStart - 1).Trim();
            int cpDecl = cleanBs.IndexOf($"{firstCpRef} = CARTESIAN_POINT(", StringComparison.Ordinal);
            Assert.True(cpDecl > 0);
            int cpSemi = cleanBs.IndexOf(';', cpDecl);

            string drifted = cleanBs.Substring(0, cpDecl)
                + $"{firstCpRef} = CARTESIAN_POINT('',(0.0005,0.,0.));"
                + cleanBs.Substring(cpSemi + 1);

            var fixedBs = StepTextMender.Mend(drifted);
            Assert.True(fixedBs.Changed);
            Assert.Equal(1, fixedBs.BSplineEndpointsSnapped);
            Assert.Equal(bsSchema, ExtractFileSchemaSection(fixedBs.Text));
            Assert.False(StepTextMender.Mend(fixedBs.Text).Changed);

            File.WriteAllText(bsplinePath, fixedBs.Text, new UTF8Encoding(false));
            Assert.Equal(ArtifactStatus.Verified, ArtifactVerifier.VerifySurfaceModel(bsplinePath, 1, face.Area()).Status);
        }
        finally
        {
            if (File.Exists(torusPath)) File.Delete(torusPath);
            if (File.Exists(bsplinePath)) File.Delete(bsplinePath);
        }
    }

    [Fact]
    public void Concurrent_AP242_AP214_exports_and_cross_sections_have_zero_schema_crosstalk()
    {
        NativeLoader.Configure();
        string workDir = Path.Combine(Path.GetTempPath(), $"meshsmith-step-race-{Guid.NewGuid():N}");
        Directory.CreateDirectory(workDir);
        try
        {
            const int threads = 12;
            var exceptions = new System.Collections.Concurrent.ConcurrentBag<Exception>();
            Parallel.For(0, threads, new ParallelOptions { MaxDegreeOfParallelism = 4 }, i =>
            {
                try
                {
                    var schema = (i % 2 == 0) ? StepSchema.Ap242 : StepSchema.Ap214;
                    var box = new BRepPrimAPI_MakeBox(10 + i, 12, 8).Solid();
                    string stepPath = Path.Combine(workDir, $"part_{i}.step");
                    StepExporter.Write(box, stepPath, schema);

                    string schemaStmt = ExtractFileSchemaSection(File.ReadAllText(stepPath, Encoding.UTF8));
                    if (schema == StepSchema.Ap242)
                    {
                        Assert.Contains("AP242", schemaStmt, StringComparison.OrdinalIgnoreCase);
                        Assert.DoesNotContain("AUTOMOTIVE_DESIGN", schemaStmt, StringComparison.OrdinalIgnoreCase);
                    }
                    else
                    {
                        Assert.Contains("AUTOMOTIVE_DESIGN", schemaStmt, StringComparison.OrdinalIgnoreCase);
                        Assert.DoesNotContain("AP242", schemaStmt, StringComparison.OrdinalIgnoreCase);
                    }

                    if (i % 3 == 0)
                    {
                        string secDir = Path.Combine(workDir, $"sec_{i}");
                        var sec = CrossSectionExporter.ExportFromStepFile(stepPath, secDir, $"p{i}");
                        Assert.Equal(6, sec.WrittenFiles.Count);
                        Assert.True(sec.TotalEntities >= 12);
                    }
                }
                catch (Exception ex)
                {
                    exceptions.Add(ex);
                }
            });

            Assert.Empty(exceptions);
        }
        finally
        {
            if (Directory.Exists(workDir)) Directory.Delete(workDir, true);
        }
    }
}
