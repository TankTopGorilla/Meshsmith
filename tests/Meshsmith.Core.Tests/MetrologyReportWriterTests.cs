using System.Text.Json;
using Meshsmith.Core.Export;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Report;
using Meshsmith.Core.Validation;
using Xunit;

namespace Meshsmith.Core.Tests;

public sealed class MetrologyReportWriterTests
{
    private static ConversionResult MakeSampleResult(string? previewPath = null, bool withDeviation = true) => new()
    {
        StepPath = @"C:\work\bracket.step",
        IgesPath = @"C:\work\bracket.igs",
        FacesPath = @"C:\work\faces.json",
        PreviewPath = previewPath,
        FaceCount = 24,
        SolidCount = 1,
        IsValidSolid = true,
        Volume = 41234.567,
        SurfaceDeviation = 0.042,
        FitTolerance = 0.05,
        ElapsedSeconds = 1.84,
        FacetedTriangles = 0,
        Edges = 64,
        TriangleCount = 4800,
        Kind = "prismatic",
        ReconCoverage = 1.0,
        UsableFaceShare = 0.98,
        IsOpenShell = false,
        FreeEdges = 0,
        Accepted = true,
        Artifact = new ArtifactCheck(ArtifactStatus.Verified, 24, 1, 41234.55, 0.0001, true, "ok"),
        SourceFormat = "STL",
        UnitNote = "STL · millimetres · ×1",
        AppliedScale = 1.0,
        StepSchema = "AP242DIS",
        AlignmentApplied = "datum321",
        AlignmentMatrix4x4 = new[]
        {
            1.0, 0.0, 0.0, -10.0,
            0.0, 1.0, 0.0, -5.0,
            0.0, 0.0, 1.0, 0.0,
            0.0, 0.0, 0.0, 1.0
        },
        UnitAdvisoryWarning = "Model diagonal is 0.45 mm; check if source units were meters.",
        CrossSectionPaths = new[] { @"C:\work\sections\part-xy.dxf", @"C:\work\sections\part-xy.svg" },
        Deviation = withDeviation
            ? new DeviationStats(
                MinSigned: -0.031,
                MaxSigned: 0.042,
                MaxAbs: 0.042,
                MeanAbs: 0.008,
                Rms: 0.0112,
                P50: 0.0061,
                P95: 0.0245,
                P99: 0.0368,
                WithinToleranceShare: 0.992,
                ToleranceMm: 0.05,
                SampleCount: 12000)
            : null,
        ImportWarnings = new List<string> { "Welded 12 duplicate vertices." },
        Warnings = new List<string> { "Minor fillet trimmed conservatively." }
    };

    private static FacesDocument MakeSampleFacesDoc() => new()
    {
        Kind = "prismatic",
        Tolerance = 0.05,
        Summary = new Summary
        {
            Faces = 24,
            Triangles = 4800,
            Planes = 12,
            Cylinders = 7,
            Cones = 2,
            Toruses = 2,
            Spheres = 0,
            Nurbs = 1,
            FacetedTriangles = 0,
            ReconCoverage = 1.0,
            Edges = 64
        }
    };

    [Fact]
    public void BuildHtml_contains_metadata_kpis_svgs_and_zero_external_network_references()
    {
        var result = MakeSampleResult();
        var facesDoc = MakeSampleFacesDoc();

        string html = MetrologyReportWriter.BuildHtml(result, "bracket_v2.stl", facesDoc);

        Assert.Contains("<!DOCTYPE html>", html);
        Assert.Contains("bracket_v2.stl", html);
        Assert.Contains("AP242DIS", html);
        Assert.Contains("datum321", html);
        Assert.Contains("VERIFIED", html);
        Assert.Contains("VALID SOLID", html);
        Assert.Contains("RMS", html);
        Assert.Contains("0.0112 mm", html);
        Assert.Contains("P50", html);
        Assert.Contains("0.0061 mm", html);
        Assert.Contains("P95", html);
        Assert.Contains("0.0245 mm", html);
        Assert.Contains("P99", html);
        Assert.Contains("0.0368 mm", html);
        Assert.Contains("99.2%", html);
        Assert.Contains("Surface Type Mix", html);
        Assert.Contains("Planes", html);
        Assert.Contains("Cylinders", html);
        Assert.Contains("<svg", html);
        Assert.Contains("@media print", html);
        Assert.Contains("Unit Scale Advisory", html);

        // Strict 100% offline self-contained guarantee: zero external links, scripts, CDNs, or URLs.
        Assert.DoesNotContain("http://", html, StringComparison.OrdinalIgnoreCase);
        Assert.DoesNotContain("https://", html, StringComparison.OrdinalIgnoreCase);
        Assert.DoesNotContain("<link", html, StringComparison.OrdinalIgnoreCase);
        Assert.DoesNotContain("<script", html, StringComparison.OrdinalIgnoreCase);
        Assert.DoesNotContain("@import", html, StringComparison.OrdinalIgnoreCase);
        Assert.DoesNotContain("fonts.googleapis", html, StringComparison.OrdinalIgnoreCase);
        Assert.DoesNotContain("cdn.", html, StringComparison.OrdinalIgnoreCase);
    }

    [Fact]
    public void BuildHtml_escapes_script_and_html_injection_in_filenames_and_warnings()
    {
        var result = MakeSampleResult();
        result.Warnings.Add("<script>alert('xss')</script>");
        result.ImportWarnings.Add("Bad \"name\" & <img src=x onerror=alert(1)>");

        string html = MetrologyReportWriter.BuildHtml(
            result,
            sourceFileName: "<script>evil()</script>part.stl",
            facesDoc: MakeSampleFacesDoc());

        Assert.DoesNotContain("<script>", html, StringComparison.OrdinalIgnoreCase);
        Assert.DoesNotContain("<img ", html, StringComparison.OrdinalIgnoreCase);
        Assert.Contains("&lt;script&gt;evil()&lt;/script&gt;part.stl", html);
        Assert.Contains("&lt;script&gt;alert(&#39;xss&#39;)&lt;/script&gt;", html);
        Assert.Contains("Bad &quot;name&quot; &amp; &lt;img src=x onerror=alert(1)&gt;", html);
    }

    [Fact]
    public void WriteReport_reads_preview_signed_deviations_for_histogram_and_loads_faces_json()
    {
        string workDir = Path.Combine(Path.GetTempPath(), $"meshsmith-report-{Guid.NewGuid():N}");
        Directory.CreateDirectory(workDir);
        try
        {
            string previewPath = Path.Combine(workDir, "part-preview.bin");
            string facesPath = Path.Combine(workDir, "faces.json");
            string reportPath = Path.Combine(workDir, "report.html");

            var signedDevs = new float[]
            {
                -0.06f, -0.04f, -0.02f, -0.01f, -0.005f, 0.0f, 0.002f, 0.008f, 0.015f, 0.03f, 0.07f
            };
            var positions = new float[signedDevs.Length * 3];
            var indices = new[] { 0, 1, 2 };
            var bucket = new PreviewSurfaceBucket(
                PreviewSurfaceKind.Plane, positions, indices,
                SignedDeviation: signedDevs);
            PreviewMeshCodec.Write(previewPath, new PreviewMeshData(new[] { bucket }, Array.Empty<float>()));

            File.WriteAllText(facesPath, JsonSerializer.Serialize(MakeSampleFacesDoc()));

            var result = MakeSampleResult(previewPath: previewPath);
            MetrologyReportWriter.WriteReport(result, reportPath, sourceFileName: "housing.stl", facesJsonPath: facesPath);

            Assert.True(File.Exists(reportPath));
            string html = File.ReadAllText(reportPath);
            Assert.Contains("Signed Surface Deviation Histogram", html);
            Assert.Contains("11 preview samples", html);
            Assert.Contains("housing.stl", html);
            Assert.Contains("Toruses", html);
            Assert.DoesNotContain("http://", html, StringComparison.OrdinalIgnoreCase);
            Assert.DoesNotContain("https://", html, StringComparison.OrdinalIgnoreCase);
        }
        finally
        {
            if (Directory.Exists(workDir)) Directory.Delete(workDir, true);
        }
    }

    [Fact]
    public void BuildHtml_handles_missing_preview_and_null_deviation_gracefully()
    {
        var result = MakeSampleResult(previewPath: @"C:\nonexistent\missing-preview.bin", withDeviation: false);
        string html = MetrologyReportWriter.BuildHtml(result, sourceFileName: "plain.stl", facesDoc: null);

        Assert.Contains("plain.stl", html);
        Assert.Contains("Deviation Percentile Summary Distribution", html);
        Assert.Contains("<svg", html);
        Assert.DoesNotContain("NaN", html);
    }

    [Fact]
    public void BuildHtml_sanitizes_nan_infinity_negative_zero_and_escapes_all_metadata_fields()
    {
        var result = new ConversionResult
        {
            StepPath = @"C:\work\part.step",
            IgesPath = "",
            FacesPath = "",
            FaceCount = 4,
            SolidCount = 1,
            IsValidSolid = true,
            Volume = double.NaN,
            SurfaceDeviation = double.PositiveInfinity,
            FitTolerance = double.NaN,
            ElapsedSeconds = double.NaN,
            FacetedTriangles = 0,
            Edges = 8,
            TriangleCount = 100,
            Kind = "<svg onload=alert(1)>",
            Artifact = new ArtifactCheck(ArtifactStatus.Verified, 4, 1, 10, 0, true, "<script>bad()</script>"),
            SourceFormat = "<b>STL</b>",
            UnitNote = "mm\"'><script>",
            AppliedScale = double.NaN,
            StepSchema = "AP242<script>",
            AlignmentApplied = "datum\"><img src=x>",
            AlignmentMatrix4x4 = new[]
            {
                1.0, -0.0, double.NaN, -1e-12,
                0.0, 1.0, 0.0, double.PositiveInfinity,
                0.0, 0.0, 1.0, double.NegativeInfinity,
                0.0, 0.0, 0.0, 1.0
            },
            UnitAdvisoryWarning = "<iframe srcdoc='<script>alert(1)</script>'>",
            CrossSectionPaths = new[] { @"C:\work\<script>x.dxf" },
            Deviation = new DeviationStats(
                MinSigned: -0.000001,
                MaxSigned: double.NaN,
                MaxAbs: double.NaN,
                MeanAbs: double.NaN,
                Rms: double.PositiveInfinity,
                P50: double.NaN,
                P95: double.NaN,
                P99: double.NaN,
                WithinToleranceShare: double.NaN,
                ToleranceMm: double.NaN,
                SampleCount: 10),
            Warnings = new List<string>()
        };

        string html = MetrologyReportWriter.BuildHtml(result, "evil<img>.stl", facesDoc: null);

        Assert.DoesNotContain("NaN", html, StringComparison.OrdinalIgnoreCase);
        Assert.DoesNotContain("Infinity", html, StringComparison.OrdinalIgnoreCase);
        Assert.DoesNotContain("-0.000000", html, StringComparison.Ordinal);
        Assert.DoesNotContain("-0.0000", html, StringComparison.Ordinal);
        Assert.DoesNotContain("<script>", html, StringComparison.OrdinalIgnoreCase);
        Assert.DoesNotContain("<iframe", html, StringComparison.OrdinalIgnoreCase);
        Assert.DoesNotContain("<img", html, StringComparison.OrdinalIgnoreCase);
        Assert.DoesNotContain("http://", html, StringComparison.OrdinalIgnoreCase);
        Assert.DoesNotContain("https://", html, StringComparison.OrdinalIgnoreCase);
    }
}
