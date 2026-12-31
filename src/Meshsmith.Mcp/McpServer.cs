using System.Globalization;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Text.Json.Serialization;
using Meshsmith.Core.Export;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Import;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;

namespace Meshsmith.Mcp;

/// <summary>
/// Strictly offline, zero-network local <c>stdio</c> Model Context Protocol (MCP) server
/// speaking newline-delimited JSON-RPC 2.0 over <see cref="TextReader"/> / <see cref="TextWriter"/>.
/// All diagnostics and error messages are routed exclusively to <c>stderr</c>.
/// </summary>
public sealed class McpServer
{
    public const string ProtocolVersion = "2024-11-05";
    public const string ServerName = "meshsmith";
    public const string ServerVersion = "0.3.0";

    private const int ErrParseError = -32700;
    private const int ErrInvalidRequest = -32600;
    private const int ErrMethodNotFound = -32601;
    private const int ErrInvalidParams = -32602;
    private const int ErrInternalError = -32603;

    private static readonly JsonSerializerOptions JsonOptions = new()
    {
        WriteIndented = false,
        PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        DefaultIgnoreCondition = JsonIgnoreCondition.WhenWritingNull
    };

    private readonly TextReader _input;
    private readonly TextWriter _output;
    private readonly TextWriter _stderr;

    public McpServer(TextReader input, TextWriter output, TextWriter stderr)
    {
        _input = input ?? throw new ArgumentNullException(nameof(input));
        _output = output ?? throw new ArgumentNullException(nameof(output));
        _stderr = stderr ?? throw new ArgumentNullException(nameof(stderr));
    }

    public int Run(CancellationToken cancellationToken = default)
    {
        try
        {
            while (!cancellationToken.IsCancellationRequested)
            {
                string? line = _input.ReadLine();
                if (line is null)
                    break;

                if (string.IsNullOrWhiteSpace(line))
                    continue;

                HandleLine(line, cancellationToken);
            }
            return 0;
        }
        catch (OperationCanceledException)
        {
            return 0;
        }
        catch (Exception ex)
        {
            _stderr.WriteLine($"[meshsmith-mcp] fatal error: {ex}");
            return 1;
        }
    }

    internal void HandleLine(string line, CancellationToken cancellationToken)
    {
        try
        {
            JsonDocument doc;
            try
            {
                doc = JsonDocument.Parse(line);
            }
            catch (JsonException ex)
            {
                WriteError(idElem: null, ErrParseError, $"Parse error: {ex.Message}");
                return;
            }

            using (doc)
            {
                var root = doc.RootElement;
                if (root.ValueKind != JsonValueKind.Object)
                {
                    WriteError(idElem: null, ErrInvalidRequest, "Invalid Request: expected a JSON object.");
                    return;
                }

                bool hasId = root.TryGetProperty("id", out var idProp);
                JsonElement? idElem = null;
                if (hasId)
                {
                    if (!TryCreateIdNode(idProp, out _))
                    {
                        WriteError(idElem: null, ErrInvalidRequest, "Invalid Request: 'id' must be a string or finite number.");
                        return;
                    }
                    idElem = idProp;
                }

                if (!root.TryGetProperty("method", out var methodProp) || methodProp.ValueKind != JsonValueKind.String)
                {
                    WriteError(idElem, ErrInvalidRequest, "Invalid Request: missing string 'method'.");
                    return;
                }

                string method = methodProp.GetString() ?? "";

                JsonElement? paramsElem = null;
                if (root.TryGetProperty("params", out var p))
                {
                    if (p.ValueKind != JsonValueKind.Object && p.ValueKind != JsonValueKind.Null)
                    {
                        if (hasId)
                            WriteError(idElem, ErrInvalidParams, "Invalid params: expected object.");
                        return;
                    }
                    if (p.ValueKind == JsonValueKind.Object)
                        paramsElem = p;
                }

                // Notifications (no id, or MCP notifications/*) never receive a JSON-RPC response.
                if (method.Equals("notifications/initialized", StringComparison.Ordinal) ||
                    method.StartsWith("notifications/", StringComparison.Ordinal))
                {
                    return;
                }

                if (!hasId)
                    return;

                try
                {
                    switch (method)
                    {
                        case "initialize":
                            WriteResult(idElem, new
                            {
                                protocolVersion = ProtocolVersion,
                                capabilities = new { tools = new { } },
                                serverInfo = new { name = ServerName, version = ServerVersion }
                            });
                            break;

                        case "ping":
                            WriteResult(idElem, new { });
                            break;

                        case "tools/list":
                            WriteResult(idElem, new { tools = BuildToolCatalog() });
                            break;

                        case "tools/call":
                            HandleToolsCall(idElem, paramsElem, cancellationToken);
                            break;

                        default:
                            WriteError(idElem, ErrMethodNotFound, $"Method not found: '{method}'.");
                            break;
                    }
                }
                catch (OperationCanceledException)
                {
                    WriteError(idElem, ErrInternalError, "Request cancelled.");
                }
                catch (Exception ex)
                {
                    _stderr.WriteLine($"[meshsmith-mcp] unhandled exception in '{method}': {ex}");
                    WriteError(idElem, ErrInternalError, $"Internal error: {ex.Message}");
                }
            }
        }
        catch (OperationCanceledException)
        {
            throw;
        }
        catch (Exception ex)
        {
            _stderr.WriteLine($"[meshsmith-mcp] unhandled protocol error: {ex}");
            WriteError(idElem: null, ErrInternalError, $"Internal error: {ex.Message}");
        }
    }

    private void HandleToolsCall(JsonElement? idElem, JsonElement? paramsElem, CancellationToken cancellationToken)
    {
        if (paramsElem is not { } p)
        {
            WriteError(idElem, ErrInvalidParams, "Invalid params: 'tools/call' requires a params object.");
            return;
        }

        if (!p.TryGetProperty("name", out var nameProp) || nameProp.ValueKind != JsonValueKind.String)
        {
            WriteError(idElem, ErrInvalidParams, "Invalid params: 'tools/call' requires string 'name'.");
            return;
        }

        string toolName = nameProp.GetString() ?? "";
        JsonElement args = default;
        bool hasArgs = false;
        if (p.TryGetProperty("arguments", out var argsProp))
        {
            if (argsProp.ValueKind == JsonValueKind.Object)
            {
                args = argsProp;
                hasArgs = true;
            }
            else if (argsProp.ValueKind != JsonValueKind.Null)
            {
                WriteError(idElem, ErrInvalidParams, "Invalid params: 'arguments' must be an object.");
                return;
            }
        }

        if (!IsKnownTool(toolName))
        {
            WriteError(idElem, ErrInvalidParams, $"Unknown tool: '{toolName}'.");
            return;
        }

        try
        {
            object payload = toolName switch
            {
                "meshsmith_profile_mesh" => ExecuteProfileMesh(args, hasArgs, cancellationToken),
                "meshsmith_convert_mesh" => ExecuteConvertMesh(args, hasArgs, cancellationToken),
                "meshsmith_extract_features" => ExecuteExtractFeatures(args, hasArgs, cancellationToken),
                "meshsmith_export_sections" => ExecuteExportSections(args, hasArgs, cancellationToken),
                "meshsmith_probe_step" => ExecuteProbeStep(args, hasArgs, cancellationToken),
                _ => throw new ArgumentException($"Unknown tool '{toolName}'.")
            };

            string jsonText = JsonSerializer.Serialize(payload, JsonOptions);
            WriteResult(idElem, new
            {
                content = new[] { new { type = "text", text = jsonText } },
                isError = false
            });
        }
        catch (Exception ex) when (ex is not OperationCanceledException)
        {
            _stderr.WriteLine($"[meshsmith-mcp] tool '{toolName}' failed: {ex.Message}");
            WriteResult(idElem, new
            {
                content = new[] { new { type = "text", text = ex.Message } },
                isError = true
            });
        }
    }

    private static bool IsKnownTool(string name) => name is
        "meshsmith_profile_mesh"
        or "meshsmith_convert_mesh"
        or "meshsmith_extract_features"
        or "meshsmith_export_sections"
        or "meshsmith_probe_step";

    private static object ExecuteProfileMesh(JsonElement args, bool hasArgs, CancellationToken ct)
    {
        string path = RequireString(args, hasArgs, "path");
        if (!File.Exists(path))
            throw new FileNotFoundException($"Mesh file not found: '{path}'.", path);

        var unitMode = ParseUnitMode(GetOptionalString(args, hasArgs, "units"));

        var read = MeshReaderRegistry.Read(
            path,
            new MeshReadOptions
            {
                UnitMode = unitMode,
                TreatNumbersAsMillimetres = unitMode.ToTreatAsMillimetres()
            },
            byteProgress: null,
            ct);

        double soupDiag = FeatureGraphExtractor.ComputeSoupDiagonal(read.Soup);
        var mesh = MeshWelder.Weld(read.Soup, Math.Max(1e-9, 1e-6 * soupDiag));
        var (bMin, bMax) = mesh.Bounds();
        var size = bMax - bMin;
        var topo = MeshTopology.Build(mesh);
        var health = MeshHealth.Measure(mesh, topo);
        var advisory = MeshUnitAdvisor.Analyze(mesh, read.Format, unitMode);
        var classification = MeshModeClassifier.Classify(mesh, ct);
        var dna = classification.Profile ?? MeshDnaProfiler.Profile(mesh, ct);

        return new
        {
            path,
            format = read.Format,
            unitNote = read.UnitNote,
            appliedScale = Safe(read.AppliedScale),
            instancesExpanded = read.InstancesExpanded,
            importWarnings = read.Warnings,
            triangles = mesh.TriangleCount,
            vertices = mesh.Vertices.Length,
            rawSoupTriangles = read.Soup.TriangleCount,
            bounds = new
            {
                min = new[] { Safe(bMin.X), Safe(bMin.Y), Safe(bMin.Z) },
                max = new[] { Safe(bMax.X), Safe(bMax.Y), Safe(bMax.Z) },
                sizeMm = new[] { Safe(size.X), Safe(size.Y), Safe(size.Z) },
                diagonalMm = Safe(mesh.Diagonal)
            },
            health = new
            {
                isWatertight = health.IsWatertight,
                openEdges = health.OpenEdges,
                nonManifoldEdges = health.NonManifoldEdges,
                bodies = health.Bodies
            },
            unitAdvisory = advisory is null
                ? null
                : new
                {
                    message = advisory.Message,
                    diagonalMm = Safe(advisory.DiagonalMm),
                    suggestedUnit = advisory.SuggestedUnit.ToCliToken(),
                    alternateSuggestedUnit = advisory.AlternateSuggestedUnit?.ToCliToken()
                },
            dna = new
            {
                topologyClass = dna.TopologyClass.ToString(),
                diagonalMm = Safe(dna.DiagonalMm),
                estimatedNoiseMm = Safe(dna.EstimatedNoiseMm),
                noiseRatio = Safe(dna.NoiseRatio),
                isNoisyScan = dna.IsNoisyScan,
                estimatedAnalyticShare = Safe(dna.EstimatedAnalyticShare),
                doublyCurvedSmoothShare = Safe(dna.DoublyCurvedSmoothShare),
                isThinWallCandidate = dna.IsThinWallCandidate,
                openEdgeRatio = Safe(dna.OpenEdgeRatio),
                hasNonManifoldDefect = dna.HasNonManifoldDefect,
                flatEdgeShare = Safe(dna.FlatEdgeShare),
                coplanarEdgeShare = Safe(dna.CoplanarEdgeShare),
                looksCadTessellated = dna.LooksCadTessellated,
                summary = dna.Summary
            },
            recommendation = new
            {
                mode = classification.Mode.ToString().ToLowerInvariant(),
                scanAware = classification.ScanAware,
                reason = classification.Reason
            }
        };
    }

    private static object ExecuteConvertMesh(JsonElement args, bool hasArgs, CancellationToken ct)
    {
        string inputPath = RequireString(args, hasArgs, "inputPath");
        string outputStepPath = RequireString(args, hasArgs, "outputStepPath");
        if (!File.Exists(inputPath))
            throw new FileNotFoundException($"Input mesh file not found: '{inputPath}'.", inputPath);

        var mode = ParseConversionMode(GetOptionalString(args, hasArgs, "mode"));
        var units = ParseUnitMode(GetOptionalString(args, hasArgs, "units"));
        var detail = ParseDetailPreset(GetOptionalString(args, hasArgs, "detail"));
        var stepSchema = ParseStepSchema(GetOptionalString(args, hasArgs, "stepSchema"));
        var alignMode = ParseAlignmentMode(GetOptionalString(args, hasArgs, "alignMode"));
        double? thickenMm = GetOptionalPositiveDouble(args, hasArgs, "thickenMm");
        double? toleranceMm = GetOptionalPositiveDouble(args, hasArgs, "toleranceMm");
        bool? scanAware = GetOptionalBool(args, hasArgs, "scanAware");
        bool writeIges = GetOptionalBool(args, hasArgs, "writeIges") ?? false;
        bool strictSolid = GetOptionalBool(args, hasArgs, "strictSolid") ?? false;
        string? exportSectionsDir = GetOptionalString(args, hasArgs, "exportSectionsDir");
        string? htmlReportPath = GetOptionalString(args, hasArgs, "htmlReportPath");

        string workDir = Path.Combine(Path.GetTempPath(), $"meshsmith-mcp-{Guid.NewGuid():N}");
        Directory.CreateDirectory(workDir);
        try
        {
            var freeformOpts = new FreeformOptions(
                Detail: detail,
                ThickenMm: thickenMm,
                AutoAlign: alignMode == AlignmentMode.Pca,
                Alignment: alignMode,
                StepSchema: stepSchema);

            var options = new ConversionOptions
            {
                WorkingDirectory = workDir,
                Mode = mode,
                InputUnits = units,
                TreatNumbersAsMillimetres = units.ToTreatAsMillimetres(),
                StepSchema = stepSchema,
                Alignment = alignMode,
                ToleranceOverride = toleranceMm,
                ScanAwarePrismatic = scanAware,
                WriteIges = writeIges,
                RequireClosedSolid = strictSolid,
                CrossSectionsDirectory = exportSectionsDir,
                HtmlReportPath = htmlReportPath,
                Freeform = freeformOpts
            };

            // ConversionPipeline.Run acquires NativeLoader.OcctGate internally.
            var result = ConversionPipeline.Run(inputPath, options, ct);

            CopyToDestination(result.StepPath, outputStepPath);

            string? outputIgesPath = null;
            if (writeIges && !string.IsNullOrWhiteSpace(result.IgesPath) && File.Exists(result.IgesPath))
            {
                outputIgesPath = Path.ChangeExtension(outputStepPath, ".igs");
                CopyToDestination(result.IgesPath, outputIgesPath);
            }

            var combinedWarnings = new List<string>(result.ImportWarnings.Count + result.Warnings.Count);
            combinedWarnings.AddRange(result.ImportWarnings);
            foreach (string w in result.Warnings)
            {
                if (!combinedWarnings.Contains(w, StringComparer.Ordinal))
                    combinedWarnings.Add(w);
            }
            if (!string.IsNullOrWhiteSpace(result.UnitAdvisoryWarning) &&
                !combinedWarnings.Contains(result.UnitAdvisoryWarning, StringComparer.Ordinal))
            {
                combinedWarnings.Add(result.UnitAdvisoryWarning);
            }

            var dev = result.Deviation;
            return new
            {
                inputPath,
                outputStepPath,
                outputIgesPath,
                sourceFormat = result.SourceFormat,
                kind = result.Kind,
                accepted = result.Accepted,
                faces = result.FaceCount,
                solids = result.SolidCount,
                edges = result.Edges,
                freeEdges = result.FreeEdges,
                valid = result.IsValidSolid,
                isOpenShell = result.IsOpenShell,
                volume = Safe(result.Volume),
                fitTolerance = Safe(result.FitTolerance),
                surfaceDeviation = Safe(result.SurfaceDeviation),
                analyticFaces = result.AnalyticFaceCount,
                nurbsFaces = result.NurbsFaceCount,
                facetedTriangles = result.FacetedTriangles,
                reconCoverage = Safe(result.ReconCoverage),
                deliveredCoverage = Safe(result.DeliveredCoverage),
                deviation = dev is null
                    ? new
                    {
                        rms = Safe(result.SurfaceDeviation),
                        p50 = Safe(result.MedianDeviation),
                        p95 = Safe(result.P95Deviation),
                        p99 = Safe(result.SurfaceDeviation),
                        maxAbs = Safe(result.SurfaceDeviation),
                        meanAbs = Safe(result.MedianDeviation),
                        minSigned = 0.0,
                        maxSigned = Safe(result.SurfaceDeviation),
                        withinToleranceShare = result.SurfaceDeviation <= result.FitTolerance ? 1.0 : 0.0,
                        toleranceMm = Safe(result.FitTolerance),
                        sampleCount = 0
                    }
                    : new
                    {
                        rms = Safe(dev.Rms),
                        p50 = Safe(dev.P50),
                        p95 = Safe(dev.P95),
                        p99 = Safe(dev.P99),
                        maxAbs = Safe(dev.MaxAbs),
                        meanAbs = Safe(dev.MeanAbs),
                        minSigned = Safe(dev.MinSigned),
                        maxSigned = Safe(dev.MaxSigned),
                        withinToleranceShare = Safe(dev.WithinToleranceShare),
                        toleranceMm = Safe(dev.ToleranceMm),
                        sampleCount = dev.SampleCount
                    },
                stepSchema = result.StepSchema,
                alignmentApplied = result.AlignmentApplied,
                unitNote = result.UnitNote,
                appliedScale = Safe(result.AppliedScale),
                scanAwareApplied = result.ScanAwareApplied,
                thinWallDetected = result.ThinWallDetected,
                appliedThicknessMm = result.AppliedThicknessMm is { } th ? Safe(th) : (double?)null,
                crossSectionPaths = result.CrossSectionPaths,
                htmlReportPath = result.HtmlReportPath,
                artifact = new
                {
                    status = result.Artifact.Status.ToString().ToLowerInvariant(),
                    faces = result.Artifact.Faces,
                    solids = result.Artifact.Solids,
                    volume = Safe(result.Artifact.Volume),
                    volumeDeltaPercent = Safe(result.Artifact.VolumeDeltaPercent),
                    valid = result.Artifact.IsValid,
                    detail = result.Artifact.Detail
                },
                elapsedSeconds = Safe(result.ElapsedSeconds),
                warnings = combinedWarnings
            };
        }
        finally
        {
            try
            {
                if (Directory.Exists(workDir))
                    Directory.Delete(workDir, recursive: true);
            }
            catch
            {
                // Best-effort temporary workspace cleanup.
            }
        }
    }

    private static object ExecuteExtractFeatures(JsonElement args, bool hasArgs, CancellationToken ct)
    {
        string path = RequireString(args, hasArgs, "path");
        var units = ParseUnitMode(GetOptionalString(args, hasArgs, "units"));
        double? toleranceMm = GetOptionalPositiveDouble(args, hasArgs, "toleranceMm");
        bool? scanAware = GetOptionalBool(args, hasArgs, "scanAware");

        return FeatureGraphExtractor.Extract(path, units, toleranceMm, scanAware, ct);
    }

    private static object ExecuteExportSections(JsonElement args, bool hasArgs, CancellationToken ct)
    {
        string stepPath = RequireString(args, hasArgs, "stepPath");
        string outputDir = RequireString(args, hasArgs, "outputDir");
        string baseName = GetOptionalString(args, hasArgs, "baseName")
            ?? Path.GetFileNameWithoutExtension(stepPath);
        if (string.IsNullOrWhiteSpace(baseName))
            baseName = "section";

        double[]? offsets = GetOptionalDoubleArray(args, hasArgs, "offsetsMm");

        // CrossSectionExporter.ExportFromStepFile acquires NativeLoader.OcctGate internally.
        var res = CrossSectionExporter.ExportFromStepFile(stepPath, outputDir, baseName, offsets, ct);

        return new
        {
            stepPath,
            outputDir,
            baseName,
            writtenFiles = res.WrittenFiles,
            totalEntities = res.TotalEntities,
            entitiesPerPlane = res.EntitiesPerPlane
        };
    }

    private static object ExecuteProbeStep(JsonElement args, bool hasArgs, CancellationToken ct)
    {
        string path = RequireString(args, hasArgs, "path");

        // StepProbe.Inspect acquires NativeLoader.OcctGate internally.
        return StepProbe.Inspect(path, ct);
    }

    private void WriteResult(JsonElement? idElem, object result)
    {
        var envelope = new JsonObject
        {
            ["jsonrpc"] = "2.0",
            ["id"] = CloneIdNode(idElem),
            ["result"] = JsonSerializer.SerializeToNode(result, JsonOptions)
        };
        _output.WriteLine(envelope.ToJsonString(JsonOptions));
    }

    private void WriteError(JsonElement? idElem, int code, string message)
    {
        var envelope = new JsonObject
        {
            ["jsonrpc"] = "2.0",
            ["id"] = CloneIdNode(idElem),
            ["error"] = new JsonObject
            {
                ["code"] = code,
                ["message"] = message
            }
        };
        _output.WriteLine(envelope.ToJsonString(JsonOptions));
    }

    private static bool TryCreateIdNode(JsonElement idProp, out JsonNode? idNode)
    {
        switch (idProp.ValueKind)
        {
            case JsonValueKind.String:
                idNode = JsonValue.Create(idProp.GetString());
                return true;

            case JsonValueKind.Number:
                if (idProp.TryGetInt64(out long l))
                {
                    idNode = JsonValue.Create(l);
                    return true;
                }
                if (idProp.TryGetUInt64(out ulong ul))
                {
                    idNode = JsonValue.Create(ul);
                    return true;
                }
                if (idProp.TryGetDecimal(out decimal dec))
                {
                    idNode = JsonValue.Create(dec);
                    return true;
                }
                if (idProp.TryGetDouble(out double d) && double.IsFinite(d))
                {
                    idNode = JsonValue.Create(d);
                    return true;
                }
                idNode = null;
                return false;

            default:
                idNode = null;
                return false;
        }
    }

    private static JsonNode? CloneIdNode(JsonElement? idElem)
    {
        if (idElem is not { } el) return null;
        return TryCreateIdNode(el, out var node) ? node : null;
    }

    private static void CopyToDestination(string sourcePath, string destinationPath)
    {
        string fullSrc = Path.GetFullPath(sourcePath);
        string fullDst = Path.GetFullPath(destinationPath);
        if (string.Equals(fullSrc, fullDst, StringComparison.OrdinalIgnoreCase))
            return;

        string? dir = Path.GetDirectoryName(fullDst);
        if (!string.IsNullOrEmpty(dir))
            Directory.CreateDirectory(dir);

        File.Copy(fullSrc, fullDst, overwrite: true);
    }

    private static string RequireString(JsonElement args, bool hasArgs, string name)
    {
        string? val = GetOptionalString(args, hasArgs, name);
        if (string.IsNullOrWhiteSpace(val))
            throw new ArgumentException($"Missing required string argument '{name}'.");
        return val;
    }

    private static string? GetOptionalString(JsonElement args, bool hasArgs, string name)
    {
        if (!hasArgs || !args.TryGetProperty(name, out var prop) || prop.ValueKind == JsonValueKind.Null)
            return null;
        if (prop.ValueKind != JsonValueKind.String)
            throw new ArgumentException($"Argument '{name}' must be a string.");
        return prop.GetString();
    }

    private static bool? GetOptionalBool(JsonElement args, bool hasArgs, string name)
    {
        if (!hasArgs || !args.TryGetProperty(name, out var prop) || prop.ValueKind == JsonValueKind.Null)
            return null;
        if (prop.ValueKind == JsonValueKind.True) return true;
        if (prop.ValueKind == JsonValueKind.False) return false;
        throw new ArgumentException($"Argument '{name}' must be a boolean.");
    }

    private static double? GetOptionalPositiveDouble(JsonElement args, bool hasArgs, string name)
    {
        if (!hasArgs || !args.TryGetProperty(name, out var prop) || prop.ValueKind == JsonValueKind.Null)
            return null;
        if (prop.ValueKind != JsonValueKind.Number || !prop.TryGetDouble(out double val) || !double.IsFinite(val) || val <= 0.0)
            throw new ArgumentException($"Argument '{name}' must be a positive finite number.");
        return val;
    }

    private static double[]? GetOptionalDoubleArray(JsonElement args, bool hasArgs, string name)
    {
        if (!hasArgs || !args.TryGetProperty(name, out var prop) || prop.ValueKind == JsonValueKind.Null)
            return null;
        if (prop.ValueKind != JsonValueKind.Array)
            throw new ArgumentException($"Argument '{name}' must be an array of numbers.");

        var list = new List<double>();
        foreach (var item in prop.EnumerateArray())
        {
            if (item.ValueKind != JsonValueKind.Number || !item.TryGetDouble(out double val) || !double.IsFinite(val))
                throw new ArgumentException($"Argument '{name}' must contain only finite numbers.");
            list.Add(val);
        }
        return list.Count > 0 ? list.ToArray() : null;
    }

    private static InputUnitMode ParseUnitMode(string? raw)
    {
        if (string.IsNullOrWhiteSpace(raw)) return InputUnitMode.Auto;
        if (InputUnitModeExtensions.TryParseCliToken(raw, out var mode))
            return mode;
        throw new ArgumentException($"Invalid units '{raw}': expected auto, mm, cm, m, or in.");
    }

    private static ConversionMode ParseConversionMode(string? raw)
    {
        if (string.IsNullOrWhiteSpace(raw)) return ConversionMode.Prismatic;
        return raw.Trim().ToLowerInvariant() switch
        {
            "prismatic" => ConversionMode.Prismatic,
            "freeform" => ConversionMode.Freeform,
            "hybrid" => ConversionMode.Hybrid,
            "auto" => ConversionMode.Auto,
            _ => throw new ArgumentException($"Invalid mode '{raw}': expected prismatic, freeform, hybrid, or auto.")
        };
    }

    private static FreeformDetailPreset ParseDetailPreset(string? raw)
    {
        if (string.IsNullOrWhiteSpace(raw)) return FreeformDetailPreset.Medium;
        return raw.Trim().ToLowerInvariant() switch
        {
            "coarse" => FreeformDetailPreset.Coarse,
            "medium" => FreeformDetailPreset.Medium,
            "fine" => FreeformDetailPreset.Fine,
            _ => throw new ArgumentException($"Invalid detail '{raw}': expected coarse, medium, or fine.")
        };
    }

    private static StepSchema ParseStepSchema(string? raw)
    {
        if (string.IsNullOrWhiteSpace(raw)) return StepSchema.Ap242;
        if (StepSchemaExtensions.TryParseCliToken(raw, out var schema))
            return schema;
        throw new ArgumentException($"Invalid stepSchema '{raw}': expected ap242 or ap214.");
    }

    private static AlignmentMode ParseAlignmentMode(string? raw)
    {
        if (string.IsNullOrWhiteSpace(raw)) return AlignmentMode.None;
        if (AlignmentModeExtensions.TryParseCliToken(raw, out var align))
            return align;
        throw new ArgumentException($"Invalid alignMode '{raw}': expected none, pca, or datum.");
    }

    private static double Safe(double value) =>
        double.IsFinite(value) ? (value == 0.0 ? 0.0 : value) : 0.0;

    private static object[] BuildToolCatalog() =>
    [
        new
        {
            name = "meshsmith_profile_mesh",
            description = "Inspect a local 3D mesh (STL, OBJ, PLY, glTF, GLB, FBX, 3MF) offline: computes bounds, triangle/vertex counts, manifold health, unit mismatch advisory, geometric DNA noise/analytic profile, and recommended CAD surfacing mode.",
            inputSchema = new
            {
                type = "object",
                properties = new Dictionary<string, object>
                {
                    ["path"] = new { type = "string", description = "Local file path to the input mesh (.stl, .obj, .ply, .glb, .gltf, .fbx, .3mf)." },
                    ["units"] = new { type = "string", @enum = new[] { "auto", "mm", "cm", "m", "in" }, description = "Optional input coordinate unit override (default: auto)." }
                },
                required = new[] { "path" },
                additionalProperties = false
            }
        },
        new
        {
            name = "meshsmith_convert_mesh",
            description = "Convert a local 3D mesh (STL, OBJ, PLY, glTF, GLB, FBX, 3MF) offline into an ISO 10303-21 STEP (AP242 or AP214) B-Rep CAD model with optional IGES export, 2D DXF/SVG cross-sections, and standalone HTML metrology report.",
            inputSchema = new
            {
                type = "object",
                properties = new Dictionary<string, object>
                {
                    ["inputPath"] = new { type = "string", description = "Local path to the input mesh file." },
                    ["outputStepPath"] = new { type = "string", description = "Destination file path for the generated STEP (.step/.stp) file." },
                    ["mode"] = new { type = "string", @enum = new[] { "prismatic", "freeform", "hybrid", "auto" }, description = "Surfacing engine mode (default: prismatic)." },
                    ["units"] = new { type = "string", @enum = new[] { "auto", "mm", "cm", "m", "in" }, description = "Input coordinate unit override (default: auto)." },
                    ["detail"] = new { type = "string", @enum = new[] { "coarse", "medium", "fine" }, description = "Freeform NURBS detail density preset (default: medium)." },
                    ["stepSchema"] = new { type = "string", @enum = new[] { "ap242", "ap214" }, description = "STEP Application Protocol schema (default: ap242)." },
                    ["alignMode"] = new { type = "string", @enum = new[] { "none", "pca", "datum" }, description = "Coordinate alignment applied prior to surfacing (default: none)." },
                    ["thickenMm"] = new { type = "number", description = "Optional wall thickness in millimetres to solidify an open freeform shell." },
                    ["toleranceMm"] = new { type = "number", description = "Optional analytic fit tolerance override in millimetres." },
                    ["scanAware"] = new { type = "boolean", description = "Optional Scan-Aware Prismatic preprocessing toggle (null = auto)." },
                    ["writeIges"] = new { type = "boolean", description = "When true, also writes a sibling .igs IGES 5.3 file beside outputStepPath (default: false)." },
                    ["strictSolid"] = new { type = "boolean", description = "When true, refuses open analytic shells and requires a closed watertight solid (default: false)." },
                    ["exportSectionsDir"] = new { type = "string", description = "Optional directory to export XY/XZ/YZ 2D DXF R12 and SVG cross-sections." },
                    ["htmlReportPath"] = new { type = "string", description = "Optional file path for a standalone offline HTML metrology inspection report." }
                },
                required = new[] { "inputPath", "outputStepPath" },
                additionalProperties = false
            }
        },
        new
        {
            name = "meshsmith_extract_features",
            description = "Extract an exact analytic CAD Feature Graph (planes, cylinders, cones, tori, spheres, revolution/extrusion axes, global constraint snaps, and classified mounting holes) from a local mesh for CadQuery, Build123d, FreeCAD, SolidWorks, or local AI workflows.",
            inputSchema = new
            {
                type = "object",
                properties = new Dictionary<string, object>
                {
                    ["path"] = new { type = "string", description = "Local file path to the input mesh." },
                    ["units"] = new { type = "string", @enum = new[] { "auto", "mm", "cm", "m", "in" }, description = "Optional input unit override (default: auto)." },
                    ["toleranceMm"] = new { type = "number", description = "Optional analytic primitive fit tolerance override in millimetres." },
                    ["scanAware"] = new { type = "boolean", description = "Optional Scan-Aware preprocessing toggle (null = auto)." }
                },
                required = new[] { "path" },
                additionalProperties = false
            }
        },
        new
        {
            name = "meshsmith_export_sections",
            description = "Slice an existing STEP file along the orthogonal XY, XZ, and YZ planes and export CAD-importable ASCII DXF R12 and engineering SVG drawings in millimetres.",
            inputSchema = new
            {
                type = "object",
                properties = new Dictionary<string, object>
                {
                    ["stepPath"] = new { type = "string", description = "Local path to the input STEP (.step/.stp) file." },
                    ["outputDir"] = new { type = "string", description = "Destination directory where DXF and SVG files will be written." },
                    ["baseName"] = new { type = "string", description = "Optional base filename prefix (defaults to input STEP stem)." },
                    ["offsetsMm"] = new
                    {
                        type = "array",
                        items = new { type = "number" },
                        description = "Optional plane offsets in millimetres: [zOffsetForXY, yOffsetForXZ, xOffsetForYZ]."
                    }
                },
                required = new[] { "stepPath", "outputDir" },
                additionalProperties = false
            }
        },
        new
        {
            name = "meshsmith_probe_step",
            description = "Inspect a local STEP or IGES B-Rep file using Open CASCADE and report protocol schema, solid/shell/face/edge/free-edge counts, validity verdict, volume, surface area, bounding box, and per-surface-type census.",
            inputSchema = new
            {
                type = "object",
                properties = new Dictionary<string, object>
                {
                    ["path"] = new { type = "string", description = "Local path to the .step, .stp, .igs, or .iges file." }
                },
                required = new[] { "path" },
                additionalProperties = false
            }
        }
    ];
}
