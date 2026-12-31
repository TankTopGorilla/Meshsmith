using System.Globalization;
using System.IO.Compression;
using System.Text;
using Meshsmith.Core.Export;
using Meshsmith.Core.Import;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Xunit;

namespace Meshsmith.Core.Tests.Import;

public sealed class ThreeMfMeshReaderTests
{
    private static string TempFile(string ext) =>
        Path.Combine(Path.GetTempPath(), $"meshsmith-3mf-{Guid.NewGuid():N}{ext}");

    private static void WriteThreeMf(
        string path,
        string modelXml,
        string modelEntryPath = "3D/3dmodel.model",
        string? relsXml = null,
        Dictionary<string, string>? extraEntries = null)
    {
        using var fs = File.Create(path);
        using var zip = new ZipArchive(fs, ZipArchiveMode.Create, leaveOpen: false);

        void AddText(string entryName, string text)
        {
            var entry = zip.CreateEntry(entryName, CompressionLevel.Fastest);
            using var sw = new StreamWriter(entry.Open(), new UTF8Encoding(false));
            sw.Write(text);
        }

        string effectiveRels = relsXml ?? $"""
            <?xml version="1.0" encoding="UTF-8"?>
            <Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
              <Relationship Target="/{modelEntryPath.TrimStart('/')}" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel" />
            </Relationships>
            """;

        AddText("_rels/.rels", effectiveRels);
        AddText(modelEntryPath.TrimStart('/'), modelXml);

        if (extraEntries is not null)
        {
            foreach (var (k, v) in extraEntries)
                AddText(k.TrimStart('/'), v);
        }
    }

    private static string UnitCubeModelXml(string? unitAttr, double size = 1.0)
    {
        string unitPart = string.IsNullOrEmpty(unitAttr) ? "" : $" unit=\"{unitAttr}\"";
        string s = size.ToString("G17", CultureInfo.InvariantCulture);
        return $"""
            <?xml version="1.0" encoding="UTF-8"?>
            <model{unitPart} xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
              <resources>
                <object id="1" type="model">
                  <mesh>
                    <vertices>
                      <vertex x="0" y="0" z="0" />
                      <vertex x="{s}" y="0" z="0" />
                      <vertex x="{s}" y="{s}" z="0" />
                      <vertex x="0" y="{s}" z="0" />
                      <vertex x="0" y="0" z="{s}" />
                      <vertex x="{s}" y="0" z="{s}" />
                      <vertex x="{s}" y="{s}" z="{s}" />
                      <vertex x="0" y="{s}" z="{s}" />
                    </vertices>
                    <triangles>
                      <triangle v1="0" v2="3" v3="2" />
                      <triangle v1="0" v2="2" v3="1" />
                      <triangle v1="4" v2="5" v3="6" />
                      <triangle v1="4" v2="6" v3="7" />
                      <triangle v1="0" v2="1" v3="5" />
                      <triangle v1="0" v2="5" v3="4" />
                      <triangle v1="1" v2="2" v3="6" />
                      <triangle v1="1" v2="6" v3="5" />
                      <triangle v1="2" v2="3" v3="7" />
                      <triangle v1="2" v2="7" v3="6" />
                      <triangle v1="3" v2="0" v3="4" />
                      <triangle v1="3" v2="4" v3="7" />
                    </triangles>
                  </mesh>
                </object>
              </resources>
              <build>
                <item objectid="1" />
              </build>
            </model>
            """;
    }

    [Theory]
    [InlineData(null, 1.0, 10.0)]
    [InlineData("millimeter", 1.0, 10.0)]
    [InlineData("centimeter", 10.0, 100.0)]
    [InlineData("meter", 1000.0, 10_000.0)]
    [InlineData("inch", 25.4, 254.0)]
    [InlineData("foot", 304.8, 3048.0)]
    [InlineData("micron", 0.001, 0.01)]
    public void Auto_mode_honors_declared_3mf_model_units(string? unitAttr, double expectedScale, double expectedSizeMm)
    {
        string path = TempFile(".3mf");
        WriteThreeMf(path, UnitCubeModelXml(unitAttr, size: 10.0));
        try
        {
            var res = MeshReaderRegistry.Read(path, new MeshReadOptions { UnitMode = InputUnitMode.Auto });
            Assert.Equal("3MF", res.Format);
            Assert.Equal(expectedScale, res.AppliedScale, 9);
            Assert.Equal(12, res.Soup.TriangleCount);
            Assert.Contains("3MF", res.UnitNote);

            var mesh = MeshWelder.Weld(res.Soup, Math.Max(1e-9, expectedSizeMm * 1e-6));
            var (mn, mx) = mesh.Bounds();
            Assert.Equal(expectedSizeMm, mx.X - mn.X, 4);
            Assert.Equal(expectedSizeMm, mx.Y - mn.Y, 4);
            Assert.Equal(expectedSizeMm, mx.Z - mn.Z, 4);
        }
        finally
        {
            File.Delete(path);
        }
    }

    [Fact]
    public void Explicit_unit_mode_overrides_declared_3mf_unit_and_reports_note()
    {
        string path = TempFile(".3mf");
        WriteThreeMf(path, UnitCubeModelXml("inch", size: 2.0));
        try
        {
            var mmOverride = MeshReaderRegistry.Read(path, new MeshReadOptions { UnitMode = InputUnitMode.Millimetres });
            Assert.Equal(1.0, mmOverride.AppliedScale, 9);
            Assert.Contains("user override", mmOverride.UnitNote, StringComparison.OrdinalIgnoreCase);
            Assert.Contains("inch", mmOverride.UnitNote, StringComparison.OrdinalIgnoreCase);

            var meshMm = MeshWelder.Weld(mmOverride.Soup, 1e-6);
            var (mn1, mx1) = meshMm.Bounds();
            Assert.Equal(2.0, mx1.X - mn1.X, 4);

            var cmOverride = MeshReaderRegistry.Read(path, new MeshReadOptions { UnitMode = InputUnitMode.Centimetres });
            Assert.Equal(10.0, cmOverride.AppliedScale, 9);
            var meshCm = MeshWelder.Weld(cmOverride.Soup, 1e-5);
            var (mn2, mx2) = meshCm.Bounds();
            Assert.Equal(20.0, mx2.X - mn2.X, 4);
        }
        finally
        {
            File.Delete(path);
        }
    }

    [Fact]
    public void Nested_components_and_build_item_transforms_expand_instances_with_row_vector_composition()
    {
        string path = TempFile(".3mf");
        // Object 1: [0,10]^3 cube.
        // Object 2: two component instances of Object 1:
        //   comp A: identity -> [0,10] in X
        //   comp B: translate +20 in X -> [20,30] in X
        // Build items referencing Object 2:
        //   item 1: scale 2x + translate +5 in Y -> X in [0,20] & [40,60], Y in [5,25], Z in [0,20]
        //   item 2: mirror X (-1, 0, 0) + translate +100 in X -> X in [90,100] & [70,80], Y in [0,10], Z in [0,10]
        string xml = """
            <?xml version="1.0" encoding="UTF-8"?>
            <model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
              <resources>
                <object id="1" type="model">
                  <mesh>
                    <vertices>
                      <vertex x="0" y="0" z="0" />
                      <vertex x="10" y="0" z="0" />
                      <vertex x="10" y="10" z="0" />
                      <vertex x="0" y="10" z="0" />
                      <vertex x="0" y="0" z="10" />
                      <vertex x="10" y="0" z="10" />
                      <vertex x="10" y="10" z="10" />
                      <vertex x="0" y="10" z="10" />
                    </vertices>
                    <triangles>
                      <triangle v1="0" v2="3" v3="2" />
                      <triangle v1="0" v2="2" v3="1" />
                      <triangle v1="4" v2="5" v3="6" />
                      <triangle v1="4" v2="6" v3="7" />
                      <triangle v1="0" v2="1" v3="5" />
                      <triangle v1="0" v2="5" v3="4" />
                      <triangle v1="1" v2="2" v3="6" />
                      <triangle v1="1" v2="6" v3="5" />
                      <triangle v1="2" v2="3" v3="7" />
                      <triangle v1="2" v2="7" v3="6" />
                      <triangle v1="3" v2="0" v3="4" />
                      <triangle v1="3" v2="4" v3="7" />
                    </triangles>
                  </mesh>
                </object>
                <object id="2" type="model">
                  <components>
                    <component objectid="1" />
                    <component objectid="1" transform="1 0 0 0 1 0 0 0 1 20 0 0" />
                  </components>
                </object>
              </resources>
              <build>
                <item objectid="2" transform="2 0 0 0 2 0 0 0 2 0 5 0" />
                <item objectid="2" transform="-1 0 0 0 1 0 0 0 1 100 0 0" />
              </build>
            </model>
            """;

        WriteThreeMf(path, xml);
        try
        {
            var res = MeshReaderRegistry.Read(path);
            Assert.Equal("3MF", res.Format);
            Assert.Equal(48, res.Soup.TriangleCount);
            Assert.Equal(3, res.InstancesExpanded);
            Assert.Contains(res.Warnings, w => w.Contains("expanded", StringComparison.OrdinalIgnoreCase));

            var mesh = MeshWelder.Weld(res.Soup, 1e-5);
            var (mn, mx) = mesh.Bounds();
            Assert.Equal(0.0, mn.X, 4);
            Assert.Equal(100.0, mx.X, 4);
            Assert.Equal(0.0, mn.Y, 4);
            Assert.Equal(25.0, mx.Y, 4);
            Assert.Equal(0.0, mn.Z, 4);
            Assert.Equal(20.0, mx.Z, 4);

            // Both normal and mirrored cubes must preserve positive outward volume:
            // two 20^3 cubes (16,000) + two 10^3 mirrored cubes (2,000) = 18,000 mm^3.
            Assert.Equal(18_000.0, mesh.SignedVolume(), 1);
        }
        finally
        {
            File.Delete(path);
        }
    }

    [Fact]
    public void Production_extension_external_component_and_custom_rels_target_are_loaded()
    {
        string path = TempFile(".3mf");
        string externalCube = """
            <?xml version="1.0" encoding="UTF-8"?>
            <model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
              <resources>
                <object id="7" type="model">
                  <mesh>
                    <vertices>
                      <vertex x="0" y="0" z="0" />
                      <vertex x="15" y="0" z="0" />
                      <vertex x="15" y="15" z="0" />
                      <vertex x="0" y="15" z="0" />
                      <vertex x="0" y="0" z="15" />
                      <vertex x="15" y="0" z="15" />
                      <vertex x="15" y="15" z="15" />
                      <vertex x="0" y="15" z="15" />
                    </vertices>
                    <triangles>
                      <triangle v1="0" v2="3" v3="2" />
                      <triangle v1="0" v2="2" v3="1" />
                      <triangle v1="4" v2="5" v3="6" />
                      <triangle v1="4" v2="6" v3="7" />
                      <triangle v1="0" v2="1" v3="5" />
                      <triangle v1="0" v2="5" v3="4" />
                      <triangle v1="1" v2="2" v3="6" />
                      <triangle v1="1" v2="6" v3="5" />
                      <triangle v1="2" v2="3" v3="7" />
                      <triangle v1="2" v2="7" v3="6" />
                      <triangle v1="3" v2="0" v3="4" />
                      <triangle v1="3" v2="4" v3="7" />
                    </triangles>
                  </mesh>
                </object>
              </resources>
              <build />
            </model>
            """;

        string rootModel = """
            <?xml version="1.0" encoding="UTF-8"?>
            <model unit="millimeter"
                   xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
                   xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06">
              <resources>
                <object id="10" type="model">
                  <components>
                    <component p:path="/3D/Objects/part_cube.model" objectid="7" transform="1 0 0 0 1 0 0 0 1 5 0 0" />
                  </components>
                </object>
              </resources>
              <build>
                <item objectid="10" />
              </build>
            </model>
            """;

        WriteThreeMf(
            path,
            rootModel,
            modelEntryPath: "3D/CustomAssembly.model",
            extraEntries: new Dictionary<string, string>
            {
                ["3D/Objects/part_cube.model"] = externalCube
            });

        try
        {
            var res = MeshReaderRegistry.Read(path);
            Assert.Equal("3MF", res.Format);
            Assert.Equal(12, res.Soup.TriangleCount);
            var mesh = MeshWelder.Weld(res.Soup, 1e-5);
            var (mn, mx) = mesh.Bounds();
            Assert.Equal(5.0, mn.X, 4);
            Assert.Equal(20.0, mx.X, 4);
            Assert.Equal(15.0, mx.Y - mn.Y, 4);
            Assert.Equal(15.0, mx.Z - mn.Z, 4);
        }
        finally
        {
            File.Delete(path);
        }
    }

    [Fact]
    public void Non_finite_vertices_preserve_index_slots_and_skip_only_affected_triangles()
    {
        string path = TempFile(".3mf");
        // Vertex 0 is NaN, vertex 1 is Infinity; vertices 2..9 form a valid 10x10x10 cube.
        // If vertex slots shifted on invalid vertices, triangles referencing v=2..9 would break or go out of bounds!
        string xml = """
            <?xml version="1.0" encoding="UTF-8"?>
            <model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
              <resources>
                <object id="1" type="model">
                  <mesh>
                    <vertices>
                      <vertex x="NaN" y="0" z="0" />
                      <vertex x="0" y="Infinity" z="0" />
                      <vertex x="0" y="0" z="0" />
                      <vertex x="10" y="0" z="0" />
                      <vertex x="10" y="10" z="0" />
                      <vertex x="0" y="10" z="0" />
                      <vertex x="0" y="0" z="10" />
                      <vertex x="10" y="0" z="10" />
                      <vertex x="10" y="10" z="10" />
                      <vertex x="0" y="10" z="10" />
                    </vertices>
                    <triangles>
                      <triangle v1="0" v2="2" v3="3" />
                      <triangle v1="1" v2="3" v3="4" />
                      <triangle v1="2" v2="5" v3="4" />
                      <triangle v1="2" v2="4" v3="3" />
                      <triangle v1="6" v2="7" v3="8" />
                      <triangle v1="6" v2="8" v3="9" />
                      <triangle v1="2" v2="3" v3="7" />
                      <triangle v1="2" v2="7" v3="6" />
                      <triangle v1="3" v2="4" v3="8" />
                      <triangle v1="3" v2="8" v3="7" />
                      <triangle v1="4" v2="5" v3="9" />
                      <triangle v1="4" v2="9" v3="8" />
                      <triangle v1="5" v2="2" v3="6" />
                      <triangle v1="5" v2="6" v3="9" />
                    </triangles>
                  </mesh>
                </object>
              </resources>
              <build>
                <item objectid="1" />
              </build>
            </model>
            """;

        WriteThreeMf(path, xml);
        try
        {
            var res = MeshReaderRegistry.Read(path);
            Assert.Equal(12, res.Soup.TriangleCount);
            Assert.Contains(res.Warnings, w => w.Contains("non-finite", StringComparison.OrdinalIgnoreCase));

            var mesh = MeshWelder.Weld(res.Soup, 1e-5);
            Assert.Equal(1000.0, mesh.SignedVolume(), 2);
            var health = MeshHealth.Measure(mesh, MeshTopology.Build(mesh));
            Assert.True(health.IsWatertight);
        }
        finally
        {
            File.Delete(path);
        }
    }

    [Fact]
    public void Malformed_empty_missing_and_cyclic_archives_throw_named_MeshFormatException()
    {
        string corruptPath = TempFile(".3mf");
        string emptyZipPath = TempFile(".3mf");
        string badXmlPath = TempFile(".3mf");
        string emptyBuildPath = TempFile(".3mf");
        string cyclicPath = TempFile(".3mf");
        string plainZipPath = TempFile(".zip");

        try
        {
            File.WriteAllText(corruptPath, "definitely not a zip archive");
            var exCorrupt = Assert.Throws<MeshFormatException>(() => MeshReaderRegistry.Read(corruptPath));
            Assert.Equal("malformed 3mf", exCorrupt.Feature);

            using (var fs = File.Create(emptyZipPath))
            using (var zip = new ZipArchive(fs, ZipArchiveMode.Create))
            {
                var entry = zip.CreateEntry("readme.txt");
                using var sw = new StreamWriter(entry.Open());
                sw.Write("no model part");
            }
            var exMissing = Assert.Throws<MeshFormatException>(() => MeshReaderRegistry.Read(emptyZipPath));
            Assert.Equal("missing 3dmodel", exMissing.Feature);

            WriteThreeMf(badXmlPath, "<model><unclosed>");
            var exXml = Assert.Throws<MeshFormatException>(() => MeshReaderRegistry.Read(badXmlPath));
            Assert.Equal("malformed 3mf", exXml.Feature);

            WriteThreeMf(emptyBuildPath, """
                <?xml version="1.0" encoding="UTF-8"?>
                <model xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
                  <resources />
                  <build />
                </model>
                """);
            var exEmpty = Assert.Throws<MeshFormatException>(() => MeshReaderRegistry.Read(emptyBuildPath));
            Assert.Equal("no triangle geometry", exEmpty.Feature);

            WriteThreeMf(cyclicPath, """
                <?xml version="1.0" encoding="UTF-8"?>
                <model xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
                  <resources>
                    <object id="1"><components><component objectid="2" /></components></object>
                    <object id="2"><components><component objectid="1" /></components></object>
                  </resources>
                  <build><item objectid="1" /></build>
                </model>
                """);
            var exCyclic = Assert.Throws<MeshFormatException>(() => MeshReaderRegistry.Read(cyclicPath));
            Assert.Equal("cyclic components", exCyclic.Feature);

            // Unrelated ZIP must NOT be claimed by ThreeMfMeshReader.
            using (var fs = File.Create(plainZipPath))
            using (var zip = new ZipArchive(fs, ZipArchiveMode.Create))
            {
                var entry = zip.CreateEntry("notes.txt");
                using var sw = new StreamWriter(entry.Open());
                sw.Write("ordinary zip");
            }
            var exPlain = Assert.Throws<MeshFormatException>(() => MeshReaderRegistry.Read(plainZipPath));
            Assert.Equal("unrecognised format", exPlain.Feature);

            // Renamed .3mf file with non-.3mf extension IS sniffed safely via PK\x03\x04 + 3MF part check.
            string renamed3mf = TempFile(".pkg");
            try
            {
                WriteThreeMf(renamed3mf, UnitCubeModelXml("millimeter", size: 5.0));
                var sniffed = MeshReaderRegistry.Read(renamed3mf);
                Assert.Equal("3MF", sniffed.Format);
                Assert.Equal(12, sniffed.Soup.TriangleCount);
            }
            finally
            {
                if (File.Exists(renamed3mf)) File.Delete(renamed3mf);
            }
        }
        finally
        {
            foreach (string p in new[] { corruptPath, emptyZipPath, badXmlPath, emptyBuildPath, cyclicPath, plainZipPath })
                if (File.Exists(p)) File.Delete(p);
        }
    }

    [Fact]
    public void End_to_end_ConversionPipeline_converts_inch_3mf_to_valid_AP242_STEP_solid()
    {
        string inputPath = TempFile(".3mf");
        string workDir = Path.Combine(Path.GetTempPath(), $"meshsmith-3mf-pipe-{Guid.NewGuid():N}");
        WriteThreeMf(inputPath, UnitCubeModelXml("inch", size: 1.0));
        try
        {
            var result = ConversionPipeline.Run(
                inputPath,
                new ConversionOptions
                {
                    WorkingDirectory = workDir,
                    WriteIges = false,
                    StepSchema = StepSchema.Ap242
                });

            Assert.Equal("3MF", result.SourceFormat);
            Assert.Equal(25.4, result.AppliedScale, 6);
            Assert.True(result.IsValidSolid, "Converted 3MF cube must be a valid closed B-Rep solid.");
            Assert.Equal(1, result.SolidCount);
            Assert.Equal(6, result.FaceCount);
            Assert.Equal("AP242DIS", result.StepSchema);

            double expectedVolumeMm3 = 25.4 * 25.4 * 25.4;
            Assert.InRange(result.Volume, expectedVolumeMm3 - 1.0, expectedVolumeMm3 + 1.0);
            Assert.True(File.Exists(result.StepPath));

            // Cross-verify the generated STEP using StepProbe under NativeLoader.OcctGate.
            var probe = StepProbe.Inspect(result.StepPath);
            Assert.Equal("STEP", probe.Format);
            Assert.Contains("AP242", probe.Schema, StringComparison.OrdinalIgnoreCase);
            Assert.Equal(1, probe.Solids);
            Assert.Equal(6, probe.Faces);
            Assert.Equal(0, probe.FreeEdges);
            Assert.True(probe.IsValid);
            Assert.InRange(probe.VolumeMm3, expectedVolumeMm3 - 1.0, expectedVolumeMm3 + 1.0);
            Assert.True(probe.SurfaceTypeCounts.TryGetValue("plane", out int planeCount) && planeCount == 6);
        }
        finally
        {
            if (File.Exists(inputPath)) File.Delete(inputPath);
            if (Directory.Exists(workDir)) Directory.Delete(workDir, recursive: true);
        }
    }
}
