using System.Diagnostics;
using System.Globalization;
using System.IO.Compression;
using System.Text;
using System.Text.Json;
using Meshsmith.Core.Import;
using Meshsmith.Core.Mesh;
using Xunit;

namespace Meshsmith.Core.Tests;

/// <summary>
/// Regression tests for Stage 3 Cluster C defects (TM-1 through TM-7) across
/// <see cref="ThreeMfMeshReader"/> and <c>Meshsmith.Mcp</c>.
/// </summary>
public sealed class SvlClusterCRegressionTests
{
    private static string TempFile(string ext) =>
        Path.Combine(Path.GetTempPath(), $"meshsmith-svlc-{Guid.NewGuid():N}{ext}");

    private static string McpExecutableName =>
        OperatingSystem.IsWindows() ? "Meshsmith.Mcp.exe" : "Meshsmith.Mcp";

    private static string LocateMcpExe()
    {
        string repoRoot = CliTestLocator.RepoRoot();
        string config = CliTestLocator.Configuration();

        string baseDir = Path.Combine(repoRoot, "src", "Meshsmith.Mcp", "bin", config, "net8.0");
        string direct = Path.Combine(baseDir, McpExecutableName);
        if (File.Exists(direct)) return direct;

        string ridSub = Path.Combine(baseDir, NativeLoader.CurrentRuntimeId, McpExecutableName);
        if (File.Exists(ridSub)) return ridSub;

        Assert.Fail($"Meshsmith.Mcp executable not found at '{direct}' — build src/Meshsmith.Mcp/Meshsmith.Mcp.csproj first.");
        return direct;
    }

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
                AddText(k, v);
        }
    }

    private static string UnitCubeObjectXml(string id, double size = 1.0)
    {
        string s = size.ToString("G17", CultureInfo.InvariantCulture);
        return $"""
            <object id="{id}" type="model">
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
            """;
    }

    // -------------------------------------------------------------------------
    // TM-1: 30-level binary component DAG bomb -> "zip bomb" + missing-object warning dedup/cap
    // -------------------------------------------------------------------------

    [Fact]
    public void TM1_thirty_level_component_dag_bomb_fails_fast_with_zip_bomb()
    {
        string path = TempFile(".3mf");
        var sb = new StringBuilder();
        sb.AppendLine("""<?xml version="1.0" encoding="UTF-8"?>""");
        sb.AppendLine("""<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">""");
        sb.AppendLine("  <resources>");
        // Leaf object 0 has empty mesh (0 triangles), so triangle cap alone would never fire.
        sb.AppendLine("""    <object id="0" type="model"><mesh><vertices /><triangles /></mesh></object>""");
        for (int level = 1; level <= 30; level++)
        {
            string lvl = level.ToString(CultureInfo.InvariantCulture);
            string prev = (level - 1).ToString(CultureInfo.InvariantCulture);
            sb.AppendLine($"    <object id=\"{lvl}\" type=\"model\"><components><component objectid=\"{prev}\" /><component objectid=\"{prev}\" /></components></object>");
        }
        sb.AppendLine("  </resources>");
        sb.AppendLine("""  <build><item objectid="30" /></build>""");
        sb.AppendLine("</model>");

        WriteThreeMf(path, sb.ToString());
        try
        {
            var sw = Stopwatch.StartNew();
            var ex = Assert.Throws<MeshFormatException>(() => MeshReaderRegistry.Read(path));
            sw.Stop();

            Assert.Equal("zip bomb", ex.Feature);
            Assert.True(sw.Elapsed < TimeSpan.FromSeconds(10),
                $"DAG bomb took too long to abort: {sw.Elapsed.TotalSeconds.ToString("F2", CultureInfo.InvariantCulture)}s");
        }
        finally
        {
            if (File.Exists(path)) File.Delete(path);
        }
    }

    [Fact]
    public void TM1_missing_object_warnings_are_deduplicated_and_capped()
    {
        string path = TempFile(".3mf");
        var sb = new StringBuilder();
        sb.AppendLine("""<?xml version="1.0" encoding="UTF-8"?>""");
        sb.AppendLine("""<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">""");
        sb.AppendLine("  <resources>");
        sb.AppendLine(UnitCubeObjectXml("1", size: 10.0));
        sb.AppendLine("  </resources>");
        sb.AppendLine("  <build>");
        sb.AppendLine("""    <item objectid="1" />""");
        // Reference the same missing id 50 times, plus 50 distinct missing ids.
        for (int i = 0; i < 50; i++)
            sb.AppendLine("""    <item objectid="missing_dup" />""");
        for (int i = 0; i < 50; i++)
            sb.AppendLine($"    <item objectid=\"missing_{i.ToString(CultureInfo.InvariantCulture)}\" />");
        sb.AppendLine("  </build>");
        sb.AppendLine("</model>");

        WriteThreeMf(path, sb.ToString());
        try
        {
            var res = MeshReaderRegistry.Read(path);
            Assert.Equal(12, res.Soup.TriangleCount);

            int dupCount = res.Warnings.Count(w => w.Contains("missing_dup", StringComparison.Ordinal));
            Assert.Equal(1, dupCount);

            int missingPerObjWarnings = res.Warnings.Count(w => w.Contains("3MF skipped missing object", StringComparison.Ordinal));
            Assert.True(missingPerObjWarnings <= 32, $"Expected <= 32 per-object missing warnings, got {missingPerObjWarnings}.");
            Assert.Contains(res.Warnings, w => w.Contains("suppressed", StringComparison.OrdinalIgnoreCase));
        }
        finally
        {
            if (File.Exists(path)) File.Delete(path);
        }
    }

    // -------------------------------------------------------------------------
    // TM-3: Archive-wide XML byte cap, external-part cap, and CancellationToken abort
    // -------------------------------------------------------------------------

    [Fact]
    public void TM3_external_model_part_count_bomb_throws_zip_bomb()
    {
        string path = TempFile(".3mf");
        var extraEntries = new Dictionary<string, string>();
        var rootSb = new StringBuilder();
        rootSb.AppendLine("""<?xml version="1.0" encoding="UTF-8"?>""");
        rootSb.AppendLine("""<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06">""");
        rootSb.AppendLine("  <resources />");
        rootSb.AppendLine("  <build>");

        const int externalCount = 260;
        for (int i = 0; i < externalCount; i++)
        {
            string partPath = $"3D/Parts/p{i.ToString(CultureInfo.InvariantCulture)}.model";
            extraEntries[partPath] = """
                <?xml version="1.0" encoding="UTF-8"?>
                <model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
                  <resources><object id="1"><mesh><vertices /><triangles /></mesh></object></resources>
                  <build />
                </model>
                """;
            rootSb.AppendLine($"    <item p:path=\"/{partPath}\" objectid=\"1\" />");
        }

        rootSb.AppendLine("  </build>");
        rootSb.AppendLine("</model>");

        WriteThreeMf(path, rootSb.ToString(), extraEntries: extraEntries);
        try
        {
            var ex = Assert.Throws<MeshFormatException>(() => MeshReaderRegistry.Read(path));
            Assert.Equal("zip bomb", ex.Feature);
        }
        finally
        {
            if (File.Exists(path)) File.Delete(path);
        }
    }

    [Fact]
    public void TM3_multi_entry_cumulative_xml_byte_bomb_throws_zip_bomb()
    {
        string path = TempFile(".3mf");
        try
        {
            // 5 external parts of 60 MiB each (each < 256 MiB individually, 300 MiB total > 256 MiB archive cap).
            using (var fs = File.Create(path))
            using (var zip = new ZipArchive(fs, ZipArchiveMode.Create, leaveOpen: false))
            {
                void WriteText(string name, string content)
                {
                    var e = zip.CreateEntry(name, CompressionLevel.Fastest);
                    using var sw = new StreamWriter(e.Open(), new UTF8Encoding(false));
                    sw.Write(content);
                }

                WriteText("_rels/.rels", """
                    <?xml version="1.0" encoding="UTF-8"?>
                    <Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
                      <Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel" />
                    </Relationships>
                    """);

                WriteText("3D/3dmodel.model", """
                    <?xml version="1.0" encoding="UTF-8"?>
                    <model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06">
                      <resources />
                      <build>
                        <item p:path="/3D/p0.model" objectid="1" />
                        <item p:path="/3D/p1.model" objectid="1" />
                        <item p:path="/3D/p2.model" objectid="1" />
                        <item p:path="/3D/p3.model" objectid="1" />
                        <item p:path="/3D/p4.model" objectid="1" />
                      </build>
                    </model>
                    """);

                byte[] header = Encoding.UTF8.GetBytes("""<?xml version="1.0" encoding="UTF-8"?><model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"><resources><object id="1"><mesh><vertices /><triangles /></mesh></object></resources><build />""");
                byte[] footer = Encoding.UTF8.GetBytes("</model>");
                byte[] spaceChunk = new byte[64 * 1024];
                Array.Fill(spaceChunk, (byte)' ');
                const int chunksPerEntry = 960; // 60 MiB of spaces per entry

                for (int p = 0; p < 5; p++)
                {
                    var e = zip.CreateEntry($"3D/p{p.ToString(CultureInfo.InvariantCulture)}.model", CompressionLevel.Fastest);
                    using var s = e.Open();
                    s.Write(header);
                    for (int c = 0; c < chunksPerEntry; c++)
                        s.Write(spaceChunk);
                    s.Write(footer);
                }
            }

            var ex = Assert.Throws<MeshFormatException>(() => MeshReaderRegistry.Read(path));
            Assert.Equal("zip bomb", ex.Feature);
        }
        finally
        {
            if (File.Exists(path)) File.Delete(path);
        }
    }

    [Fact]
    public void TM3_cancellation_aborts_streaming_3mf_read()
    {
        string path = TempFile(".3mf");
        try
        {
            // Build a valid 3MF with a 40 MiB whitespace-padded model so streaming reads many chunks.
            using (var fs = File.Create(path))
            using (var zip = new ZipArchive(fs, ZipArchiveMode.Create, leaveOpen: false))
            {
                var rels = zip.CreateEntry("_rels/.rels", CompressionLevel.Fastest);
                using (var sw = new StreamWriter(rels.Open(), new UTF8Encoding(false)))
                {
                    sw.Write("""
                        <?xml version="1.0" encoding="UTF-8"?>
                        <Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
                          <Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel" />
                        </Relationships>
                        """);
                }

                var model = zip.CreateEntry("3D/3dmodel.model", CompressionLevel.Fastest);
                using var s = model.Open();
                byte[] head = Encoding.UTF8.GetBytes(
                    $"""<?xml version="1.0" encoding="UTF-8"?><model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"><resources>{UnitCubeObjectXml("1", 10.0)}</resources><build><item objectid="1" /></build>""");
                byte[] tail = Encoding.UTF8.GetBytes("</model>");
                byte[] chunk = new byte[64 * 1024];
                Array.Fill(chunk, (byte)' ');
                s.Write(head);
                for (int i = 0; i < 640; i++) // 40 MiB
                    s.Write(chunk);
                s.Write(tail);
            }

            using var preCanceled = new CancellationTokenSource();
            preCanceled.Cancel();
            Assert.ThrowsAny<OperationCanceledException>(
                () => MeshReaderRegistry.Read(path, new MeshReadOptions(), byteProgress: null, preCanceled.Token));

            // Cancel mid-read as soon as byteProgress reports 0.0 (just before streaming XML).
            using var midReadCts = new CancellationTokenSource();
            var progress = new ImmediateProgress(_ => midReadCts.Cancel());
            Assert.ThrowsAny<OperationCanceledException>(
                () => MeshReaderRegistry.Read(path, new MeshReadOptions(), progress, midReadCts.Token));
        }
        finally
        {
            if (File.Exists(path)) File.Delete(path);
        }
    }

    private sealed class ImmediateProgress : IProgress<double>
    {
        private readonly Action<double> _cb;
        public ImmediateProgress(Action<double> cb) => _cb = cb;
        public void Report(double value) => _cb(value);
    }

    // -------------------------------------------------------------------------
    // TM-4: Mixed-unit mm root + inch external part transform composition
    // -------------------------------------------------------------------------

    [Fact]
    public void TM4_mm_root_placing_inch_external_part_at_tx100_shifts_by_100mm_not_2540mm()
    {
        string path = TempFile(".3mf");
        string externalInchCube = $"""
            <?xml version="1.0" encoding="UTF-8"?>
            <model unit="inch" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
              <resources>
                {UnitCubeObjectXml("7", size: 1.0)}
              </resources>
              <build />
            </model>
            """;

        string rootMmModel = """
            <?xml version="1.0" encoding="UTF-8"?>
            <model unit="millimeter"
                   xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
                   xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06">
              <resources />
              <build>
                <item p:path="/3D/Objects/inch_cube.model" objectid="7" transform="1 0 0 0 1 0 0 0 1 100 0 0" />
              </build>
            </model>
            """;

        WriteThreeMf(
            path,
            rootMmModel,
            extraEntries: new Dictionary<string, string>
            {
                ["3D/Objects/inch_cube.model"] = externalInchCube
            });

        try
        {
            var res = MeshReaderRegistry.Read(path, new MeshReadOptions { UnitMode = InputUnitMode.Auto });
            Assert.Equal(12, res.Soup.TriangleCount);

            var mesh = MeshWelder.Weld(res.Soup, 1e-5);
            var (mn, mx) = mesh.Bounds();

            // 1-inch cube = [0, 25.4]^3 mm, shifted by +100 mm in X -> X in [100.0, 125.4].
            Assert.Equal(100.0, mn.X, 4);
            Assert.Equal(125.4, mx.X, 4);
            Assert.Equal(0.0, mn.Y, 4);
            Assert.Equal(25.4, mx.Y, 4);
            Assert.Equal(0.0, mn.Z, 4);
            Assert.Equal(25.4, mx.Z, 4);
        }
        finally
        {
            if (File.Exists(path)) File.Delete(path);
        }
    }

    // -------------------------------------------------------------------------
    // TM-5: Path traversal, %5C encoded backslash, drive/UNC, and TargetMode="External"
    // -------------------------------------------------------------------------

    [Theory]
    [InlineData("../../escape.model")]
    [InlineData("/../escape.model")]
    [InlineData("Objects%5Cpart.model")]
    [InlineData("Objects\\part.model")]
    [InlineData("C:/Windows/win.ini")]
    [InlineData("/C:/Windows/win.ini")]
    [InlineData("//server/share/part.model")]
    public void TM5_malicious_component_paths_throw_malformed_3mf(string badPath)
    {
        string path = TempFile(".3mf");
        string rootXml = $"""
            <?xml version="1.0" encoding="UTF-8"?>
            <model unit="millimeter"
                   xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
                   xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06">
              <resources />
              <build>
                <item p:path="{badPath}" objectid="1" />
              </build>
            </model>
            """;

        WriteThreeMf(path, rootXml);
        try
        {
            var ex = Assert.Throws<MeshFormatException>(() => MeshReaderRegistry.Read(path));
            Assert.Equal("malformed 3mf", ex.Feature);
        }
        finally
        {
            if (File.Exists(path)) File.Delete(path);
        }
    }

    [Fact]
    public void TM5_rels_targetmode_external_throws_malformed_3mf()
    {
        string path = TempFile(".3mf");
        string externalRels = """
            <?xml version="1.0" encoding="UTF-8"?>
            <Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
              <Relationship Target="/3D/3dmodel.model" TargetMode="External" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel" />
            </Relationships>
            """;

        string modelXml = $"""
            <?xml version="1.0" encoding="UTF-8"?>
            <model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
              <resources>{UnitCubeObjectXml("1", 10.0)}</resources>
              <build><item objectid="1" /></build>
            </model>
            """;

        WriteThreeMf(path, modelXml, relsXml: externalRels);
        try
        {
            var ex = Assert.Throws<MeshFormatException>(() => MeshReaderRegistry.Read(path));
            Assert.Equal("malformed 3mf", ex.Feature);
        }
        finally
        {
            if (File.Exists(path)) File.Delete(path);
        }
    }

    // -------------------------------------------------------------------------
    // TM-6: Case-insensitive OPC part paths for instancing & cycle detection
    // -------------------------------------------------------------------------

    [Fact]
    public void TM6_case_differing_external_part_paths_report_exact_instances_expanded()
    {
        string path = TempFile(".3mf");
        string partXml = $"""
            <?xml version="1.0" encoding="UTF-8"?>
            <model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
              <resources>{UnitCubeObjectXml("1", 10.0)}</resources>
              <build />
            </model>
            """;

        string rootXml = """
            <?xml version="1.0" encoding="UTF-8"?>
            <model unit="millimeter"
                   xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
                   xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06">
              <resources />
              <build>
                <item p:path="/3D/Part.model" objectid="1" />
                <item p:path="/3d/part.model" objectid="1" transform="1 0 0 0 1 0 0 0 1 20 0 0" />
              </build>
            </model>
            """;

        WriteThreeMf(
            path,
            rootXml,
            extraEntries: new Dictionary<string, string>
            {
                ["3D/Part.model"] = partXml
            });

        try
        {
            var res = MeshReaderRegistry.Read(path);
            Assert.Equal(24, res.Soup.TriangleCount);
            Assert.Equal(1, res.InstancesExpanded);
        }
        finally
        {
            if (File.Exists(path)) File.Delete(path);
        }
    }

    [Fact]
    public void TM6_case_differing_external_part_cycle_is_detected_immediately()
    {
        string path = TempFile(".3mf");
        string partXml = """
            <?xml version="1.0" encoding="UTF-8"?>
            <model unit="millimeter"
                   xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
                   xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06">
              <resources>
                <object id="1" type="model">
                  <components>
                    <component p:path="/3d/part.model" objectid="1" />
                  </components>
                </object>
              </resources>
              <build />
            </model>
            """;

        string rootXml = """
            <?xml version="1.0" encoding="UTF-8"?>
            <model unit="millimeter"
                   xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
                   xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06">
              <resources />
              <build>
                <item p:path="/3D/Part.model" objectid="1" />
              </build>
            </model>
            """;

        WriteThreeMf(
            path,
            rootXml,
            extraEntries: new Dictionary<string, string>
            {
                ["3D/Part.model"] = partXml
            });

        try
        {
            var ex = Assert.Throws<MeshFormatException>(() => MeshReaderRegistry.Read(path));
            Assert.Equal("cyclic components", ex.Feature);
        }
        finally
        {
            if (File.Exists(path)) File.Delete(path);
        }
    }

    // -------------------------------------------------------------------------
    // TM-2 & TM-7: MCP server non-finite/overflow/large id + invalid requests/ids
    // -------------------------------------------------------------------------

    [Fact]
    public void TM2_and_TM7_mcp_server_validates_ids_and_methods_and_survives_overflow_numbers()
    {
        string mcpExe = LocateMcpExe();
        string tempDir = Path.Combine(Path.GetTempPath(), $"meshsmith-svlc-mcp-{Guid.NewGuid():N}");
        Directory.CreateDirectory(tempDir);
        string sentinelStep = Path.Combine(tempDir, "must_not_be_created.step");
        string cylStl = StlFixtures.WriteCylinder(radius: 10.0, height: 20.0, segments: 32);
        var stderrBuilder = new StringBuilder();

        try
        {
            var psi = new ProcessStartInfo
            {
                FileName = mcpExe,
                UseShellExecute = false,
                RedirectStandardInput = true,
                RedirectStandardOutput = true,
                RedirectStandardError = true,
                StandardOutputEncoding = Encoding.UTF8,
                StandardErrorEncoding = Encoding.UTF8,
                CreateNoWindow = true
            };

            using var proc = Process.Start(psi);
            Assert.NotNull(proc);
            proc!.ErrorDataReceived += (_, e) =>
            {
                if (e.Data is not null)
                    lock (stderrBuilder) stderrBuilder.AppendLine(e.Data);
            };
            proc.BeginErrorReadLine();

            using var stdin = new StreamWriter(
                proc.StandardInput.BaseStream,
                new UTF8Encoding(false),
                bufferSize: 4096,
                leaveOpen: false)
            {
                AutoFlush = true,
                NewLine = "\n"
            };

            JsonDocument SendAndRead(string jsonLine)
            {
                stdin.WriteLine(jsonLine);
                var task = proc.StandardOutput.ReadLineAsync();
                Assert.True(task.Wait(TimeSpan.FromSeconds(30)),
                    $"MCP server did not reply to '{jsonLine}'. stderr:\n{stderrBuilder}");
                string? reply = task.Result;
                Assert.NotNull(reply);
                return JsonDocument.Parse(reply!);
            }

            // TM-2: Overflowing non-finite JSON number id (1e400) -> -32600 with id:null, server stays alive.
            using (var overflowDoc = SendAndRead("""{"jsonrpc":"2.0","id":1e400,"method":"ping"}"""))
            {
                Assert.Equal(JsonValueKind.Null, overflowDoc.RootElement.GetProperty("id").ValueKind);
                Assert.Equal(-32600, overflowDoc.RootElement.GetProperty("error").GetProperty("code").GetInt32());
            }

            // TM-2: Server must still be alive and preserve large 64-bit integer id precision (> 2^53).
            using (var bigIntDoc = SendAndRead("""{"jsonrpc":"2.0","id":9007199254740993,"method":"ping"}"""))
            {
                Assert.Equal(9007199254740993L, bigIntDoc.RootElement.GetProperty("id").GetInt64());
                Assert.Equal(JsonValueKind.Object, bigIntDoc.RootElement.GetProperty("result").ValueKind);
            }

            // TM-7: Missing method without id ({}) -> -32600 with id:null.
            using (var emptyObjDoc = SendAndRead("{}"))
            {
                Assert.Equal(JsonValueKind.Null, emptyObjDoc.RootElement.GetProperty("id").ValueKind);
                Assert.Equal(-32600, emptyObjDoc.RootElement.GetProperty("error").GetProperty("code").GetInt32());
            }

            // TM-7: Non-string method without id -> -32600 with id:null.
            using (var nonStrMethodDoc = SendAndRead("""{"jsonrpc":"2.0","method":123}"""))
            {
                Assert.Equal(JsonValueKind.Null, nonStrMethodDoc.RootElement.GetProperty("id").ValueKind);
                Assert.Equal(-32600, nonStrMethodDoc.RootElement.GetProperty("error").GetProperty("code").GetInt32());
            }

            // TM-7: Present id with invalid ValueKind (true, false, {}, [], null) -> -32600 WITHOUT executing tools!
            string escapedIn = JsonSerializer.Serialize(cylStl);
            string escapedOut = JsonSerializer.Serialize(sentinelStep);
            string[] badIds = ["true", "false", "{}", "[]", "null"];
            foreach (string badId in badIds)
            {
                string req = $"{{\"jsonrpc\":\"2.0\",\"id\":{badId},\"method\":\"tools/call\",\"params\":{{\"name\":\"meshsmith_convert_mesh\",\"arguments\":{{\"inputPath\":{escapedIn},\"outputStepPath\":{escapedOut}}}}}}}";
                using var resp = SendAndRead(req);
                Assert.Equal(JsonValueKind.Null, resp.RootElement.GetProperty("id").ValueKind);
                Assert.Equal(-32600, resp.RootElement.GetProperty("error").GetProperty("code").GetInt32());
                Assert.False(File.Exists(sentinelStep), $"Tool should NOT have executed for invalid id={badId}.");
            }

            // Valid notification without id stays silent; next ping proves no stray output preceded it.
            stdin.WriteLine("""{"jsonrpc":"2.0","method":"notifications/initialized"}""");
            using (var finalPing = SendAndRead("""{"jsonrpc":"2.0","id":"final-ok","method":"ping"}"""))
            {
                Assert.Equal("final-ok", finalPing.RootElement.GetProperty("id").GetString());
                Assert.Equal(JsonValueKind.Object, finalPing.RootElement.GetProperty("result").ValueKind);
            }

            stdin.Close();
            Assert.True(proc.WaitForExit(15_000), "MCP server did not exit cleanly after stdin EOF.");
            Assert.Equal(0, proc.ExitCode);
        }
        finally
        {
            if (File.Exists(cylStl)) File.Delete(cylStl);
            if (Directory.Exists(tempDir)) Directory.Delete(tempDir, recursive: true);
        }
    }
}
