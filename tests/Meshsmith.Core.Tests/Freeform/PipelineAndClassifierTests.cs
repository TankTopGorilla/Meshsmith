using System.Globalization;
using System.Text;
using System.Text.Json;
using Meshsmith.Core.Export;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Report;
using Xunit;

namespace Meshsmith.Core.Tests.Freeform;

public sealed class PipelineAndClassifierTests
{
    private static string WriteUvSphereObj(double radius, int latSteps, int lonSteps, double organicAmplitude = 0.0)
    {
        string path = Path.Combine(Path.GetTempPath(), $"meshsmith-sphere-{Guid.NewGuid():N}.obj");
        double RadiusAt(double phi, double theta) =>
            organicAmplitude == 0.0
                ? radius
                : radius + organicAmplitude * Math.Sin(3.0 * theta) * Math.Sin(2.0 * phi)
                         + 0.4 * organicAmplitude * Math.Cos(2.0 * theta + phi) * Math.Sin(phi);

        var verts = new List<Vec3> { new(0, 0, RadiusAt(0, 0)) };
        for (int j = 1; j < latSteps; j++)
        {
            double phi = Math.PI * j / latSteps;
            double sp = Math.Sin(phi), cp = Math.Cos(phi);
            for (int i = 0; i < lonSteps; i++)
            {
                double theta = 2.0 * Math.PI * i / lonSteps;
                double r = RadiusAt(phi, theta);
                verts.Add(new Vec3(r * sp * Math.Cos(theta), r * sp * Math.Sin(theta), r * cp));
            }
        }
        int south = verts.Count;
        verts.Add(new Vec3(0, 0, -RadiusAt(Math.PI, 0)));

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

    private static string WriteTorusObj(double majorRadius, double minorRadius, int majorSteps, int minorSteps)
    {
        string path = Path.Combine(Path.GetTempPath(), $"meshsmith-torus-{Guid.NewGuid():N}.obj");
        using var sw = new StreamWriter(path, false, Encoding.ASCII);
        for (int i = 0; i < majorSteps; i++)
        {
            double u = 2.0 * Math.PI * i / majorSteps;
            double cu = Math.Cos(u), su = Math.Sin(u);
            for (int j = 0; j < minorSteps; j++)
            {
                double v = 2.0 * Math.PI * j / minorSteps;
                double r = majorRadius + minorRadius * Math.Cos(v);
                double x = r * cu, y = r * su, z = minorRadius * Math.Sin(v);
                sw.WriteLine(string.Create(CultureInfo.InvariantCulture, $"v {x:G12} {y:G12} {z:G12}"));
            }
        }
        int Idx(int i, int j) => 1 + (i % majorSteps) * minorSteps + (j % minorSteps);
        for (int i = 0; i < majorSteps; i++)
        {
            for (int j = 0; j < minorSteps; j++)
            {
                int a = Idx(i, j), b = Idx(i + 1, j), c = Idx(i + 1, j + 1), d = Idx(i, j + 1);
                sw.WriteLine($"f {a} {b} {c}");
                sw.WriteLine($"f {a} {c} {d}");
            }
        }
        return path;
    }

    [Fact]
    public void ClassifierRoutesAnalyticPrimitivesToPrismaticAndOrganicShellToFreeform()
    {
        var cube = MeshWelder.Weld(StlReader.Read(StlFixtures.WriteCube(10)), 1e-6);
        Assert.Equal(ConversionMode.Prismatic, MeshModeClassifier.Classify(cube).Mode);

        var cyl = MeshWelder.Weld(StlReader.Read(StlFixtures.WriteCylinder(20, 30, 64)), 1e-6);
        Assert.Equal(ConversionMode.Prismatic, MeshModeClassifier.Classify(cyl).Mode);

        var washer = MeshWelder.Weld(StlReader.Read(StlFixtures.WriteWasher(30, 10, 10, 64)), 1e-6);
        Assert.Equal(ConversionMode.Prismatic, MeshModeClassifier.Classify(washer).Mode);

        string sphereObj = WriteUvSphereObj(50.0, 24, 48);
        string torusObj = WriteTorusObj(40.0, 12.0, 36, 20);
        string organicObj = WriteUvSphereObj(45.0, 24, 48, organicAmplitude: 6.0);
        try
        {
            var sphere = MeshWelder.Weld(Core.Import.MeshReaderRegistry.Read(sphereObj).Soup, 1e-5);
            Assert.Equal(ConversionMode.Prismatic, MeshModeClassifier.Classify(sphere).Mode);

            var torus = MeshWelder.Weld(Core.Import.MeshReaderRegistry.Read(torusObj).Soup, 1e-5);
            Assert.Equal(ConversionMode.Prismatic, MeshModeClassifier.Classify(torus).Mode);

            var organic = MeshWelder.Weld(Core.Import.MeshReaderRegistry.Read(organicObj).Soup, 1e-5);
            Assert.Equal(ConversionMode.Freeform, MeshModeClassifier.Classify(organic).Mode);
        }
        finally
        {
            if (File.Exists(sphereObj)) File.Delete(sphereObj);
            if (File.Exists(torusObj)) File.Delete(torusObj);
            if (File.Exists(organicObj)) File.Delete(organicObj);
        }
    }

    [Fact]
    public void ConversionPipelineAutoRoutesCubeToPrismaticAndOrganicObjToFreeform()
    {
        NativeLoader.Configure();

        // 1. Cube in Auto -> Prismatic (6 planar faces)
        var cubeStl = StlFixtures.WriteCube(10);
        var cubeRes = ConversionPipeline.Run(cubeStl, new ConversionOptions { Mode = ConversionMode.Auto });
        Assert.Equal("prismatic", cubeRes.Kind);
        Assert.Equal(6, cubeRes.FaceCount);
        Assert.True(cubeRes.IsValidSolid);

        // 2. Organic sculpted shell OBJ in Auto -> Freeform NURBS (valid solid STEP + IGES + faces.json with Nurbs)
        string organicObj = WriteUvSphereObj(45.0, 22, 44, organicAmplitude: 5.5);
        try
        {
            var stages = new List<string>();
            var res = ConversionPipeline.Run(organicObj, new ConversionOptions
            {
                Mode = ConversionMode.Auto,
                Freeform = new FreeformOptions(TargetQuads: 280, DenoiseIterations: 0),
                Progress = (s, _) => stages.Add(s)
            });

            Assert.Equal("freeform", res.Kind);
            Assert.Equal("OBJ", res.SourceFormat);
            Assert.True(res.Accepted);
            Assert.True(res.IsValidSolid);
            Assert.Equal(0, res.FreeEdges);
            Assert.Equal(ArtifactStatus.Verified, res.Artifact.Status);
            Assert.True(File.Exists(res.StepPath));
            Assert.True(File.Exists(res.IgesPath));
            Assert.True(File.Exists(res.FacesPath));
            Assert.Contains("reading", stages);
            Assert.Contains("building", stages);
            Assert.Contains("validating", stages);

            var doc = JsonSerializer.Deserialize<FacesDocument>(File.ReadAllText(res.FacesPath));
            Assert.NotNull(doc);
            Assert.Equal("freeform", doc!.Kind);
            Assert.Equal(res.FaceCount, doc.Summary.Nurbs);
        }
        finally
        {
            if (File.Exists(organicObj)) File.Delete(organicObj);
        }
    }
}
