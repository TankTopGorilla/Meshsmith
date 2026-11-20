using System.Diagnostics;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Tests.Fixtures;
using Xunit;

namespace Meshsmith.Core.Tests;

/// <summary>
/// The report must describe what SURVIVED to the STEP, not what the classifier recognised.
/// recon_coverage is computed at classify time (RecognitionStats.Compute) and a recognised region
/// can still be thrown away by the sew or the solid check, so the two numbers can disagree
/// completely - measured: clamp_body0 57.9 % recognised, 0 % delivered. These tests pin the
/// honest number and the size signal that area coverage cannot see.
/// </summary>
public class DeliveredGeometryReportTests
{
    [Fact]
    public void Delivered_coverage_is_the_complement_of_the_faceted_share()
    {
        var result = ConversionPipeline.Run(StlFixtures.WriteWasher(30, 10, 10, 256),
                                            new ConversionOptions { KeepTemporaryFiles = true });

        Assert.Equal(2048, result.TriangleCount);
        Assert.Equal(0, result.FacetedTriangles);
        Assert.Equal(1.0, result.DeliveredCoverage, 6);
        Assert.Equal(1.0, result.ReconCoverage, 6);      // agree only when nothing was discarded
    }

    [Fact]
    public void Triangles_per_face_is_zero_when_there_is_no_face()
    {
        // The guard matters: an empty body must not divide by zero, and 0 is the honest answer.
        var result = new ConversionResult
        {
            StepPath = "", IgesPath = "", FacesPath = "",
            FaceCount = 0, SolidCount = 0, IsValidSolid = false,
            Volume = 0, SurfaceDeviation = 0, FitTolerance = 0, ElapsedSeconds = 0,
            FacetedTriangles = 0, Edges = 0, TriangleCount = 100, Kind = "prismatic",
            Artifact = Meshsmith.Core.Export.ArtifactCheck.Skipped("test")
        };
        Assert.Equal(0.0, result.TrianglesPerFace);
    }

    [Fact]
    public void Triangles_per_face_is_triangles_over_faces()
    {
        var result = ConversionPipeline.Run(StlFixtures.WriteCylinder(20, 30, 256),
                                            new ConversionOptions { KeepTemporaryFiles = true });

        Assert.Equal(1024, result.TriangleCount);
        Assert.Equal(3, result.FaceCount);
        Assert.Equal(1024.0 / 3.0, result.TrianglesPerFace, 6);
    }

    [Fact]
    public void Usable_face_share_counts_only_faces_of_at_least_sixteen_triangles()
    {
        // A washer is 4 faces of 512 triangles: every face is a real patch, so all the area is usable.
        var washer = ConversionPipeline.Run(StlFixtures.WriteWasher(30, 10, 10, 256),
                                            new ConversionOptions { KeepTemporaryFiles = true });
        Assert.Equal(1.0, washer.UsableFaceShare, 6);

        // The cube is 12 triangles over 6 faces of 2: no face reaches the 16-triangle floor, so
        // NONE of its area is usable. That is correct by definition and is the documented reason
        // this field must be read next to tris_per_face and TriangleCount.
        var cube = ConversionPipeline.Run(StlFixtures.WriteCube(10),
                                          new ConversionOptions { KeepTemporaryFiles = true });
        Assert.Equal(0.0, cube.UsableFaceShare);
    }

    [Fact]
    public void The_cli_summary_line_reports_delivered_coverage_and_face_size()
    {
        string exe = Path.Combine(CliOutputDirectory(), "Meshsmith.Cli.exe");
        Assert.True(File.Exists(exe), $"no CLI at {exe} - build the solution first");

        string work = Path.Combine(Path.GetTempPath(), $"meshsmith-delivered-{Guid.NewGuid():N}");
        Directory.CreateDirectory(work);
        try
        {
            string raw = Run(exe, StlFixtures.WriteCylinder(20, 30, 256), Path.Combine(work, "c.step"));
            var line = raw.Split('\n').FirstOrDefault(l => l.StartsWith("faces=", StringComparison.Ordinal));
            Assert.True(line is not null, "the CLI printed no faces= line:\n" + raw);

            // Invariant culture on both sides: a Turkish machine writes 341,33 and the gate greps 341.33.
            Assert.Contains("delivered=100.0%", line);
            Assert.Contains("tris_per_face=341.33", line);
            Assert.Contains("usable=100.0%", line);
        }
        finally
        {
            try { Directory.Delete(work, true); } catch (IOException) { }
        }
    }

    [Fact]
    public void The_report_json_carries_the_delivered_numbers_and_derives_coverage()
    {
        var report = new Meshsmith.Core.Report.ConversionReport
        {
            Triangles = 5076, FacetedTriangles = 5076, OutputFaces = 3788, UsableFaceShare = 0.0
        };

        // Derived: the complement of the faceted share, recomputed from the fields beside it.
        Assert.Equal(0.0, report.DeliveredCoverage);
        Assert.Equal(5076.0 / 3788.0, report.TrianglesPerFace, 6);

        string json = System.Text.Json.JsonSerializer.Serialize(report);
        foreach (string key in new[] { "triangles", "delivered_coverage", "tris_per_face", "usable_face_share" })
            Assert.Contains($"\"{key}\"", json);

        // A report that shipped nothing analytic must never read as covered.
        Assert.Equal(0.0, report.DeliveredCoverage);
        report.FacetedTriangles = 0;
        Assert.Equal(1.0, report.DeliveredCoverage);
    }

    [Fact]
    public void The_faces_json_summary_carries_the_delivered_numbers()
    {
        var doc = new Meshsmith.Core.Report.FacesDocument
        {
            Summary = new Meshsmith.Core.Report.Summary
            {
                Faces = 4, Triangles = 2048, FacetedTriangles = 0, ReconCoverage = 1.0,
                UsableFaceShare = 1.0
            }
        };
        string json = System.Text.Json.JsonSerializer.Serialize(doc).Replace(" ", "");
        Assert.Contains("\"delivered_coverage\":1", json);
        Assert.Contains("\"tris_per_face\":512", json);
        Assert.Contains("\"usable_face_share\":1", json);

        // An OLD faces.json (schema 1, no new keys) still deserialises, and derives 0 from 0/0
        // rather than throwing or dividing by zero.
        var old = System.Text.Json.JsonSerializer.Deserialize<Meshsmith.Core.Report.FacesDocument>(
            "{\"schema\":1,\"summary\":{\"faces\":0,\"triangles\":0,\"faceted_triangles\":0}}");
        Assert.NotNull(old);
        Assert.Equal(0.0, old!.Summary.DeliveredCoverage);
        Assert.Equal(0.0, old.Summary.TrianglesPerFace);
        Assert.Equal(0.0, old.Summary.UsableFaceShare);
    }

    [Fact]
    public void Recognition_can_succeed_and_deliver_nothing_so_the_two_numbers_must_disagree()
    {
        // The honesty property, pinned. A cylinder side wall with no caps: the classifier recognises
        // the wall completely (coverage 1.0), but no closed solid can be sewn from an open shell, so
        // every analytic face is discarded and the export is the exact faceted solid.
        // Measured at 08b6ec0: coverage=1.0, faceted=256/256, faces=256, kind=faceted_fallback.
        var mesh = SyntheticMeshes.CylinderSide(20, 30, 128, 1);
        Assert.Equal(256, mesh.TriangleCount);

        string stl = WriteStl(mesh);
        var result = ConversionPipeline.Run(stl, new ConversionOptions { KeepTemporaryFiles = true });

        // Recognition says everything.
        Assert.Equal(1.0, result.ReconCoverage, 6);

        // Delivery says nothing. If a future change makes this open shell sew, both assertions fail
        // loudly and the case must be re-measured - that is the point: the pair is the contract.
        Assert.Equal(256, result.FacetedTriangles);
        Assert.Equal(0.0, result.DeliveredCoverage);
        Assert.Equal("faceted_fallback", result.Kind);

        // And the ordering can never invert: delivered can never exceed recognised.
        Assert.True(result.DeliveredCoverage <= result.ReconCoverage);

        // The size signal agrees that nothing usable was delivered.
        Assert.Equal(1.0, result.TrianglesPerFace, 6);   // 256 triangles / 256 faces
        Assert.Equal(0.0, result.UsableFaceShare);

        File.Delete(stl);
    }

    // ---- helpers ---------------------------------------------------------------

    private static string WriteStl(MeshData mesh)
    {
        string path = Path.Combine(Path.GetTempPath(), $"delivered-{Guid.NewGuid():N}.stl");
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

    private static string Run(string exe, string input, string output)
    {
        var start = new ProcessStartInfo(exe)
        {
            WorkingDirectory = Path.GetDirectoryName(exe)!,
            UseShellExecute = false, CreateNoWindow = true,
            RedirectStandardOutput = true, RedirectStandardError = true
        };
        start.ArgumentList.Add("convert");
        start.ArgumentList.Add(input);
        start.ArgumentList.Add("-o");
        start.ArgumentList.Add(output);

        using var process = Process.Start(start) ?? throw new InvalidOperationException("no CLI process");
        string stdout = process.StandardOutput.ReadToEnd();
        string stderr = process.StandardError.ReadToEnd();
        process.WaitForExit(600_000);
        return stdout + stderr;
    }

    /// <summary>The CLI's own output directory, found above the test binary by the solution marker.</summary>
    private static string CliOutputDirectory()
    {
        var directory = new DirectoryInfo(AppContext.BaseDirectory);
        while (directory is not null && !File.Exists(Path.Combine(directory.FullName, "Meshsmith.slnx")))
            directory = directory.Parent;
        if (directory is null) throw new InvalidOperationException("Meshsmith.slnx not found above " + AppContext.BaseDirectory);

        var configuration = new DirectoryInfo(AppContext.BaseDirectory).Parent!.Name;
        return Path.Combine(directory.FullName, "src", "Meshsmith.Cli", "bin", configuration,
                            "net8.0-windows7.0");
    }
}
