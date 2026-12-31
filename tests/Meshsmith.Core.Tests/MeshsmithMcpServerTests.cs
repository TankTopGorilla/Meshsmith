using System.Diagnostics;
using System.Globalization;
using System.Text;
using System.Text.Json;
using Xunit;

namespace Meshsmith.Core.Tests;

public sealed class MeshsmithMcpServerTests
{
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

    /// <summary>
    /// Writes an open planar plate (100x100 mm on Z=0) with a clean circular 16 mm diameter
    /// mounting hole centered at (50, 50, 0) in ASCII OBJ so <c>HoleClassifier</c> detects it.
    /// </summary>
    private static string WritePlateWithCircularHoleObj(string path, double plateSize = 100.0, double holeRadius = 8.0, int segments = 32)
    {
        var inv = CultureInfo.InvariantCulture;
        var sb = new StringBuilder();
        double cx = plateSize * 0.5;
        double cy = plateSize * 0.5;

        // Inner circular hole ring: vertices 1..segments
        for (int i = 0; i < segments; i++)
        {
            double a = 2.0 * Math.PI * i / segments;
            double x = cx + holeRadius * Math.Cos(a);
            double y = cy + holeRadius * Math.Sin(a);
            sb.AppendFormat(inv, "v {0:G17} {1:G17} 0\n", x, y);
        }

        // Outer concentric ring (radius 40 mm): vertices (segments+1)..(2*segments)
        double outerRadius = plateSize * 0.45;
        for (int i = 0; i < segments; i++)
        {
            double a = 2.0 * Math.PI * i / segments;
            double x = cx + outerRadius * Math.Cos(a);
            double y = cy + outerRadius * Math.Sin(a);
            sb.AppendFormat(inv, "v {0:G17} {1:G17} 0\n", x, y);
        }

        for (int i = 0; i < segments; i++)
        {
            int next = (i + 1) % segments;
            int in0 = 1 + i;
            int in1 = 1 + next;
            int out0 = 1 + segments + i;
            int out1 = 1 + segments + next;
            sb.AppendFormat(inv, "f {0} {1} {2}\n", in0, out0, out1);
            sb.AppendFormat(inv, "f {0} {1} {2}\n", in0, out1, in1);
        }

        File.WriteAllText(path, sb.ToString(), new UTF8Encoding(false));
        return path;
    }

    [Fact]
    public void Stdio_json_rpc_session_exercises_lifecycle_errors_and_all_five_tools_with_pure_stdout()
    {
        string mcpExe = LocateMcpExe();
        string tempDir = Path.Combine(Path.GetTempPath(), $"meshsmith-mcp-test-{Guid.NewGuid():N}");
        Directory.CreateDirectory(tempDir);

        string cylStl = StlFixtures.WriteCylinder(radius: 15.0, height: 30.0, segments: 96);
        string plateObj = WritePlateWithCircularHoleObj(Path.Combine(tempDir, "plate_hole.obj"), plateSize: 100.0, holeRadius: 8.0, segments: 32);
        string outStep = Path.Combine(tempDir, "converted_cyl.step");
        string outHtml = Path.Combine(tempDir, "inspection.html");
        string outSectionsDir = Path.Combine(tempDir, "sections");

        var allStdoutLines = new List<string>();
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

            using var stdinWriter = new StreamWriter(
                proc.StandardInput.BaseStream,
                new UTF8Encoding(encoderShouldEmitUTF8Identifier: false),
                bufferSize: 4096,
                leaveOpen: false)
            {
                AutoFlush = true,
                NewLine = "\n"
            };

            string ReadJsonRpcLine()
            {
                var readTask = proc.StandardOutput.ReadLineAsync();
                Assert.True(readTask.Wait(TimeSpan.FromSeconds(60)),
                    $"Timed out waiting for MCP server stdout line. stderr:\n{stderrBuilder}");
                string? line = readTask.Result;
                Assert.NotNull(line);
                allStdoutLines.Add(line!);
                return line!;
            }

            JsonDocument SendAndRead(string jsonLine)
            {
                stdinWriter.WriteLine(jsonLine);
                string reply = ReadJsonRpcLine();
                return JsonDocument.Parse(reply);
            }

            // 1. initialize
            using (var initDoc = SendAndRead("""{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2024-11-05","capabilities":{},"clientInfo":{"name":"xunit","version":"1.0"}}}"""))
            {
                var root = initDoc.RootElement;
                Assert.Equal("2.0", root.GetProperty("jsonrpc").GetString());
                Assert.Equal(1, root.GetProperty("id").GetInt32());
                var res = root.GetProperty("result");
                Assert.Equal("2024-11-05", res.GetProperty("protocolVersion").GetString());
                Assert.Equal("meshsmith", res.GetProperty("serverInfo").GetProperty("name").GetString());
                Assert.Equal(JsonValueKind.Object, res.GetProperty("capabilities").GetProperty("tools").ValueKind);
            }

            // 2. notifications/initialized (must NOT produce any response!) + 3. ping
            stdinWriter.WriteLine("""{"jsonrpc":"2.0","method":"notifications/initialized"}""");
            using (var pingDoc = SendAndRead("""{"jsonrpc":"2.0","id":2,"method":"ping"}"""))
            {
                Assert.Equal(2, pingDoc.RootElement.GetProperty("id").GetInt32());
                Assert.Equal(JsonValueKind.Object, pingDoc.RootElement.GetProperty("result").ValueKind);
            }

            // 4. tools/list — assert all 5 tools with inputSchema
            using (var listDoc = SendAndRead("""{"jsonrpc":"2.0","id":3,"method":"tools/list"}"""))
            {
                Assert.Equal(3, listDoc.RootElement.GetProperty("id").GetInt32());
                var tools = listDoc.RootElement.GetProperty("result").GetProperty("tools");
                Assert.Equal(5, tools.GetArrayLength());

                var names = new HashSet<string>(StringComparer.Ordinal);
                foreach (var tool in tools.EnumerateArray())
                {
                    names.Add(tool.GetProperty("name").GetString()!);
                    Assert.Equal(JsonValueKind.Object, tool.GetProperty("inputSchema").ValueKind);
                }

                Assert.Contains("meshsmith_profile_mesh", names);
                Assert.Contains("meshsmith_convert_mesh", names);
                Assert.Contains("meshsmith_extract_features", names);
                Assert.Contains("meshsmith_export_sections", names);
                Assert.Contains("meshsmith_probe_step", names);
            }

            // 5. Malformed JSON -> -32700 Parse error
            using (var parseErrDoc = SendAndRead("{not-valid-json"))
            {
                Assert.Equal(JsonValueKind.Null, parseErrDoc.RootElement.GetProperty("id").ValueKind);
                Assert.Equal(-32700, parseErrDoc.RootElement.GetProperty("error").GetProperty("code").GetInt32());
            }

            // 6. Unknown method -> -32601 Method not found
            using (var unknownDoc = SendAndRead("""{"jsonrpc":"2.0","id":4,"method":"meshsmith/unknown_method"}"""))
            {
                Assert.Equal(4, unknownDoc.RootElement.GetProperty("id").GetInt32());
                Assert.Equal(-32601, unknownDoc.RootElement.GetProperty("error").GetProperty("code").GetInt32());
            }

            // 6b. Invalid params on tools/call (missing name) -> -32602
            using (var badParamsDoc = SendAndRead("""{"jsonrpc":"2.0","id":40,"method":"tools/call","params":{}}"""))
            {
                Assert.Equal(40, badParamsDoc.RootElement.GetProperty("id").GetInt32());
                Assert.Equal(-32602, badParamsDoc.RootElement.GetProperty("error").GetProperty("code").GetInt32());
            }

            // 6c. Unknown tool name -> -32602
            using (var unknownToolDoc = SendAndRead("""{"jsonrpc":"2.0","id":41,"method":"tools/call","params":{"name":"meshsmith_no_such_tool","arguments":{}}}"""))
            {
                Assert.Equal(41, unknownToolDoc.RootElement.GetProperty("id").GetInt32());
                Assert.Equal(-32602, unknownToolDoc.RootElement.GetProperty("error").GetProperty("code").GetInt32());
            }

            // 7. tools/call: meshsmith_profile_mesh
            string profileReq = JsonSerializer.Serialize(new
            {
                jsonrpc = "2.0",
                id = 5,
                method = "tools/call",
                @params = new
                {
                    name = "meshsmith_profile_mesh",
                    arguments = new { path = cylStl }
                }
            });
            using (var resp = SendAndRead(profileReq))
            {
                var result = resp.RootElement.GetProperty("result");
                Assert.False(result.GetProperty("isError").GetBoolean());
                string payloadText = result.GetProperty("content")[0].GetProperty("text").GetString()!;
                using var payload = JsonDocument.Parse(payloadText);
                var p = payload.RootElement;
                Assert.Equal("STL", p.GetProperty("format").GetString());
                Assert.True(p.GetProperty("health").GetProperty("isWatertight").GetBoolean());
                Assert.Equal("prismatic", p.GetProperty("recommendation").GetProperty("mode").GetString());
                Assert.InRange(p.GetProperty("bounds").GetProperty("sizeMm")[2].GetDouble(), 29.9, 30.1);
            }

            // 8a. tools/call: meshsmith_extract_features on cylinder STL
            string featCylReq = JsonSerializer.Serialize(new
            {
                jsonrpc = "2.0",
                id = 6,
                method = "tools/call",
                @params = new
                {
                    name = "meshsmith_extract_features",
                    arguments = new { path = cylStl }
                }
            });
            using (var resp = SendAndRead(featCylReq))
            {
                var result = resp.RootElement.GetProperty("result");
                Assert.False(result.GetProperty("isError").GetBoolean());
                using var payload = JsonDocument.Parse(result.GetProperty("content")[0].GetProperty("text").GetString()!);
                var p = payload.RootElement;
                Assert.Equal(2, p.GetProperty("planes").GetArrayLength());
                Assert.Equal(1, p.GetProperty("cylinders").GetArrayLength());
                double cylRadius = p.GetProperty("cylinders")[0].GetProperty("radiusMm").GetDouble();
                Assert.InRange(cylRadius, 14.9, 15.1);
            }

            // 8b. tools/call: meshsmith_extract_features on plate with circular mounting hole
            string featHoleReq = JsonSerializer.Serialize(new
            {
                jsonrpc = "2.0",
                id = 7,
                method = "tools/call",
                @params = new
                {
                    name = "meshsmith_extract_features",
                    arguments = new { path = plateObj }
                }
            });
            using (var resp = SendAndRead(featHoleReq))
            {
                var result = resp.RootElement.GetProperty("result");
                Assert.False(result.GetProperty("isError").GetBoolean());
                using var payload = JsonDocument.Parse(result.GetProperty("content")[0].GetProperty("text").GetString()!);
                var holes = payload.RootElement.GetProperty("mountingHoles");
                Assert.True(holes.GetArrayLength() >= 1, "Expected HoleClassifier to detect the 16 mm circular mounting hole.");
                var hole0 = holes[0];
                Assert.InRange(hole0.GetProperty("diameterMm").GetDouble(), 15.5, 16.5);
                Assert.True(hole0.GetProperty("circularity").GetDouble() > 0.9);
            }

            // 9. tools/call: meshsmith_convert_mesh (AP242 STEP + IGES)
            string convertReq = JsonSerializer.Serialize(new
            {
                jsonrpc = "2.0",
                id = 8,
                method = "tools/call",
                @params = new
                {
                    name = "meshsmith_convert_mesh",
                    arguments = new
                    {
                        inputPath = cylStl,
                        outputStepPath = outStep,
                        mode = "prismatic",
                        stepSchema = "ap242",
                        writeIges = true,
                        htmlReportPath = outHtml
                    }
                }
            });
            using (var resp = SendAndRead(convertReq))
            {
                var result = resp.RootElement.GetProperty("result");
                Assert.False(result.GetProperty("isError").GetBoolean());
                using var payload = JsonDocument.Parse(result.GetProperty("content")[0].GetProperty("text").GetString()!);
                var p = payload.RootElement;
                Assert.True(p.GetProperty("valid").GetBoolean());
                Assert.Equal(1, p.GetProperty("solids").GetInt32());
                Assert.Equal(3, p.GetProperty("faces").GetInt32());
                Assert.Equal("AP242DIS", p.GetProperty("stepSchema").GetString());
                Assert.True(File.Exists(outStep), "Converted STEP file must exist.");
                Assert.True(File.Exists(Path.ChangeExtension(outStep, ".igs")), "Converted IGES file must exist.");
                Assert.True(File.Exists(outHtml), "HTML metrology report must exist.");
                Assert.Equal(JsonValueKind.Object, p.GetProperty("deviation").ValueKind);
            }

            // 10. tools/call: meshsmith_probe_step
            string probeReq = JsonSerializer.Serialize(new
            {
                jsonrpc = "2.0",
                id = 9,
                method = "tools/call",
                @params = new
                {
                    name = "meshsmith_probe_step",
                    arguments = new { path = outStep }
                }
            });
            using (var resp = SendAndRead(probeReq))
            {
                var result = resp.RootElement.GetProperty("result");
                Assert.False(result.GetProperty("isError").GetBoolean());
                using var payload = JsonDocument.Parse(result.GetProperty("content")[0].GetProperty("text").GetString()!);
                var p = payload.RootElement;
                Assert.Equal("STEP", p.GetProperty("format").GetString());
                Assert.Contains("AP242", p.GetProperty("schema").GetString()!, StringComparison.OrdinalIgnoreCase);
                Assert.Equal(1, p.GetProperty("solids").GetInt32());
                Assert.Equal(3, p.GetProperty("faces").GetInt32());
                Assert.Equal(0, p.GetProperty("freeEdges").GetInt32());
                Assert.True(p.GetProperty("isValid").GetBoolean());
                double expectedVol = Math.PI * 15.0 * 15.0 * 30.0;
                Assert.InRange(p.GetProperty("volumeMm3").GetDouble(), expectedVol * 0.99, expectedVol * 1.01);
                Assert.Equal(2, p.GetProperty("surfaceTypeCounts").GetProperty("plane").GetInt32());
                Assert.Equal(1, p.GetProperty("surfaceTypeCounts").GetProperty("cylinder").GetInt32());
            }

            // 10b. tools/call: meshsmith_probe_step on IGES sibling
            string probeIgesReq = JsonSerializer.Serialize(new
            {
                jsonrpc = "2.0",
                id = 90,
                method = "tools/call",
                @params = new
                {
                    name = "meshsmith_probe_step",
                    arguments = new { path = Path.ChangeExtension(outStep, ".igs") }
                }
            });
            using (var resp = SendAndRead(probeIgesReq))
            {
                var result = resp.RootElement.GetProperty("result");
                Assert.False(result.GetProperty("isError").GetBoolean());
                using var payload = JsonDocument.Parse(result.GetProperty("content")[0].GetProperty("text").GetString()!);
                var p = payload.RootElement;
                Assert.Equal("IGES", p.GetProperty("format").GetString());
                Assert.Equal(3, p.GetProperty("faces").GetInt32());
            }

            // 11. tools/call: meshsmith_export_sections
            string sectionsReq = JsonSerializer.Serialize(new
            {
                jsonrpc = "2.0",
                id = 10,
                method = "tools/call",
                @params = new
                {
                    name = "meshsmith_export_sections",
                    arguments = new
                    {
                        stepPath = outStep,
                        outputDir = outSectionsDir,
                        baseName = "cyl"
                    }
                }
            });
            using (var resp = SendAndRead(sectionsReq))
            {
                var result = resp.RootElement.GetProperty("result");
                Assert.False(result.GetProperty("isError").GetBoolean());
                using var payload = JsonDocument.Parse(result.GetProperty("content")[0].GetProperty("text").GetString()!);
                var p = payload.RootElement;
                var files = p.GetProperty("writtenFiles");
                Assert.Equal(6, files.GetArrayLength());
                Assert.True(p.GetProperty("totalEntities").GetInt32() > 0);
                foreach (var f in files.EnumerateArray())
                    Assert.True(File.Exists(f.GetString()!), $"Missing exported section file: {f.GetString()}");
            }

            // 12. Tool error returns isError=true without crashing server
            string missingReq = JsonSerializer.Serialize(new
            {
                jsonrpc = "2.0",
                id = 11,
                method = "tools/call",
                @params = new
                {
                    name = "meshsmith_profile_mesh",
                    arguments = new { path = Path.Combine(tempDir, "does-not-exist.stl") }
                }
            });
            using (var resp = SendAndRead(missingReq))
            {
                var result = resp.RootElement.GetProperty("result");
                Assert.True(result.GetProperty("isError").GetBoolean());
            }

            // Close stdin and verify clean exit with zero stray non-JSON stdout output.
            stdinWriter.Close();
            Assert.True(proc.WaitForExit(15_000), "MCP server did not exit cleanly after stdin EOF.");
            Assert.Equal(0, proc.ExitCode);

            string trailing = proc.StandardOutput.ReadToEnd();
            Assert.True(string.IsNullOrWhiteSpace(trailing),
                $"Unexpected trailing non-JSON-RPC output on stdout: '{trailing}'");

            // Every single stdout line emitted during the entire session must be valid JSON-RPC 2.0.
            Assert.Equal(15, allStdoutLines.Count);
            foreach (string rawLine in allStdoutLines)
            {
                using var check = JsonDocument.Parse(rawLine);
                Assert.Equal("2.0", check.RootElement.GetProperty("jsonrpc").GetString());
            }
        }
        finally
        {
            if (File.Exists(cylStl)) File.Delete(cylStl);
            if (Directory.Exists(tempDir)) Directory.Delete(tempDir, recursive: true);
        }
    }
}
