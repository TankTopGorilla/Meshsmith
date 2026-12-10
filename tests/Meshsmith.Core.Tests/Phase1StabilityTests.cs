using System.Globalization;
using System.Text;
using System.Text.Json;
using Meshsmith.Core.Export;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Import;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Report;
using Xunit;

namespace Meshsmith.Core.Tests;

public sealed class Phase1StabilityTests
{
    private static string WriteSmallSphereObj()
    {
        string path = Path.Combine(Path.GetTempPath(), $"meshsmith-p1-sphere-{Guid.NewGuid():N}.obj");
        const int latSteps = 16, lonSteps = 32;
        const double radius = 35.0;
        var verts = new List<(double X, double Y, double Z)> { (0, 0, radius) };
        for (int j = 1; j < latSteps; j++)
        {
            double phi = Math.PI * j / latSteps;
            double sp = Math.Sin(phi), cp = Math.Cos(phi);
            for (int i = 0; i < lonSteps; i++)
            {
                double theta = 2.0 * Math.PI * i / lonSteps;
                verts.Add((radius * sp * Math.Cos(theta), radius * sp * Math.Sin(theta), radius * cp));
            }
        }
        int south = verts.Count;
        verts.Add((0, 0, -radius));

        using var sw = new StreamWriter(path, false, Encoding.ASCII);
        foreach (var v in verts)
            sw.WriteLine(string.Create(CultureInfo.InvariantCulture, $"v {v.X:G12} {v.Y:G12} {v.Z:G12}"));
        for (int i = 0; i < lonSteps; i++)
            sw.WriteLine($"f 1 {2 + i} {2 + (i + 1) % lonSteps}");
        for (int j = 0; j < latSteps - 2; j++)
        {
            int r0 = 2 + j * lonSteps, r1 = r0 + lonSteps;
            for (int i = 0; i < lonSteps; i++)
            {
                int ni = (i + 1) % lonSteps;
                sw.WriteLine($"f {r0 + i} {r1 + i} {r1 + ni}");
                sw.WriteLine($"f {r0 + i} {r1 + ni} {r0 + ni}");
            }
        }
        int last = 2 + (latSteps - 2) * lonSteps;
        for (int i = 0; i < lonSteps; i++)
            sw.WriteLine($"f {last + i} {south + 1} {last + (i + 1) % lonSteps}");
        return path;
    }

    [Fact]
    public void Freeform_honors_verify_off_repair_off_reports_edges_and_emits_sewing_once()
    {
        NativeLoader.Configure();
        string objPath = WriteSmallSphereObj();
        string work = Path.Combine(Path.GetTempPath(), $"meshsmith-p1-ff-{Guid.NewGuid():N}");
        try
        {
            var stages = new List<string>();
            var res = ConversionPipeline.Run(objPath, new ConversionOptions
            {
                WorkingDirectory = work,
                Mode = ConversionMode.Freeform,
                VerifyArtifacts = false,
                RepairMesh = false,
                Freeform = new FreeformOptions(TargetQuads: 180, DenoiseIterations: 0),
                Progress = (stage, _) => stages.Add(stage)
            });

            Assert.Equal("freeform", res.Kind);
            Assert.Equal(ArtifactStatus.Skipped, res.Artifact.Status);
            Assert.True(res.Accepted);
            Assert.True(res.IsValidSolid);
            Assert.True(res.Edges > 0);
            Assert.Equal(1, stages.Count(s => s == "sewing"));

            var facesDoc = JsonSerializer.Deserialize<FacesDocument>(File.ReadAllText(res.FacesPath));
            Assert.NotNull(facesDoc);
            Assert.Equal(res.FaceCount, facesDoc!.Faces.Count);
            Assert.All(facesDoc.Faces, f => Assert.Equal("nurbs", f.Category));

            var reportDoc = JsonSerializer.Deserialize<ConversionReport>(
                File.ReadAllText(Path.Combine(work, "report.json")));
            Assert.NotNull(reportDoc);
            Assert.True(reportDoc!.Repair.ContainsKey("degenerate_dropped"));
        }
        finally
        {
            try { File.Delete(objPath); } catch { }
            try { if (Directory.Exists(work)) Directory.Delete(work, recursive: true); } catch { }
        }
    }

    [Fact]
    public void Ply_malformed_header_and_vertex_throw_MeshFormatException()
    {
        string badHeader = Path.Combine(Path.GetTempPath(), $"meshsmith-badhdr-{Guid.NewGuid():N}.ply");
        string badVertex = Path.Combine(Path.GetTempPath(), $"meshsmith-badvtx-{Guid.NewGuid():N}.ply");
        try
        {
            File.WriteAllText(badHeader, "ply\nformat ascii 1.0\nelement vertex notanumber\nend_header\n");
            Assert.Throws<MeshFormatException>(() => MeshReaderRegistry.Read(badHeader));

            File.WriteAllText(badVertex,
                "ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\nproperty float y\nproperty float z\n" +
                "element face 1\nproperty list uchar int vertex_indices\nend_header\n1.0 abc 3.0\n3 0 0 0\n");
            Assert.Throws<MeshFormatException>(() => MeshReaderRegistry.Read(badVertex));
        }
        finally
        {
            try { File.Delete(badHeader); } catch { }
            try { File.Delete(badVertex); } catch { }
        }
    }

    [Fact]
    public void Stl_honors_metres_override_while_default_stays_millimetres()
    {
        string cube = StlFixtures.WriteCube(10);
        var defaultRead = MeshReaderRegistry.Read(cube, new MeshReadOptions());
        Assert.Equal(1.0, defaultRead.AppliedScale);
        Assert.Contains("millimetres", defaultRead.UnitNote);

        var metresRead = MeshReaderRegistry.Read(cube, new MeshReadOptions { TreatNumbersAsMillimetres = false });
        Assert.Equal(1000.0, metresRead.AppliedScale);
        Assert.Contains("×1000", metresRead.UnitNote);

        var meshDefault = MeshWelder.Weld(defaultRead.Soup, 1e-6);
        var meshMetres = MeshWelder.Weld(metresRead.Soup, 1e-3);
        Assert.Equal(meshDefault.Diagonal * 1000.0, meshMetres.Diagonal, precision: 3);
    }
}
