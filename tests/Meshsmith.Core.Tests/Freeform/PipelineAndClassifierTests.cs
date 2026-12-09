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
    private static string WriteUvSphereObj(double radius, int latSteps, int lonSteps)
    {
        string path = Path.Combine(Path.GetTempPath(), $"meshsmith-sphere-{Guid.NewGuid():N}.obj");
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
        int south = verts.Count;
        verts.Add(new Vec3(0, 0, -radius));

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
    public void ClassifierRoutesMechanicalPrimitivesToPrismaticAndSphereToFreeform()
    {
        var cube = MeshWelder.Weld(StlReader.Read(StlFixtures.WriteCube(10)), 1e-6);
        Assert.Equal(ConversionMode.Prismatic, MeshModeClassifier.Classify(cube).Mode);

        var cyl = MeshWelder.Weld(StlReader.Read(StlFixtures.WriteCylinder(20, 30, 64)), 1e-6);
        Assert.Equal(ConversionMode.Prismatic, MeshModeClassifier.Classify(cyl).Mode);

        var washer = MeshWelder.Weld(StlReader.Read(StlFixtures.WriteWasher(30, 10, 10, 64)), 1e-6);
        Assert.Equal(ConversionMode.Prismatic, MeshModeClassifier.Classify(washer).Mode);

        string sphereObj = WriteUvSphereObj(50.0, 24, 48);
        try
        {
            var sphere = MeshWelder.Weld(Core.Import.MeshReaderRegistry.Read(sphereObj).Soup, 1e-5);
            Assert.Equal(ConversionMode.Freeform, MeshModeClassifier.Classify(sphere).Mode);
        }
        finally
        {
            File.Delete(sphereObj);
        }
    }

    [Fact]
    public void ConversionPipelineAutoRoutesCubeToPrismaticAndSphereObjToFreeform()
    {
        NativeLoader.Configure();

        // 1. Cube in Auto -> Prismatic (6 planar faces)
        var cubeStl = StlFixtures.WriteCube(10);
        var cubeRes = ConversionPipeline.Run(cubeStl, new ConversionOptions { Mode = ConversionMode.Auto });
        Assert.Equal("prismatic", cubeRes.Kind);
        Assert.Equal(6, cubeRes.FaceCount);
        Assert.True(cubeRes.IsValidSolid);

        // 2. Sphere OBJ in Auto -> Freeform NURBS (valid solid STEP + IGES + faces.json with Nurbs)
        string sphereObj = WriteUvSphereObj(45.0, 22, 44);
        try
        {
            var stages = new List<string>();
            var res = ConversionPipeline.Run(sphereObj, new ConversionOptions
            {
                Mode = ConversionMode.Auto,
                Freeform = new FreeformOptions(TargetQuads: 260, DenoiseIterations: 0),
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
            File.Delete(sphereObj);
        }
    }
}
