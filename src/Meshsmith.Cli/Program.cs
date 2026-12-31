using System.Globalization;
using Meshsmith.Core;
using Meshsmith.Core.Export;
using Meshsmith.Core.Import;
using Meshsmith.Core.Pipeline;

internal static class Program
{
    /// <summary>Invariant culture: a Turkish machine formats 33.6 as "33,6" and the gate greps "33.6".</summary>
    private static string Percent(double fraction) =>
        (fraction * 100).ToString("0.0", CultureInfo.InvariantCulture) + "%";

    /// <summary>Same rule as <see cref="Percent"/>: an interpolated ":0.00" would use the current
    /// culture and print 341,33 here.</summary>
    private static string Fixed(double value) =>
        value.ToString("0.00", CultureInfo.InvariantCulture);

    /// <summary>The prefix of every live-progress line: matched by no consumer (tools/corpus-run.py
    /// selects `faces=` / `warn: ` / `artifactDetail=`, stage_profile.py parses `timings:`).</summary>
    private const string ProgressPrefix = "progress: ";

    private static int Main(string[] args)
    {
        NativeLoader.Configure();          // no Occt types in this method
        return Run(args);                  // Occt types appear only below
    }

    private static int Run(string[] args)
    {
        if (args.Length >= 2 && args[0] == "probe")
            return OcctProbe.PrintCensus(args[1]);

        if (args.Length >= 2 && args[0] == "convert")
            return Convert(args);

        Console.Error.WriteLine("usage: meshsmith probe <file.step|file.igs>");
        Console.Error.WriteLine("       meshsmith convert <file.stl|obj|ply|glb|gltf|fbx|3mf> [-o out.step] [--iges out.igs] [--no-iges] [--faces report.json]");
        Console.Error.WriteLine("                        [--mode prismatic|freeform|hybrid|auto]  surfacing mode (default prismatic)");
        Console.Error.WriteLine("                        [--scan-aware]                    force Scan-Aware Prismatic preprocessing (bilateral smoothing + noise-scaled fit)");
        Console.Error.WriteLine("                        [--no-scan-aware]                 disable automatic Scan-Aware Prismatic preprocessing (clean-CAD path only)");
        Console.Error.WriteLine("                        [--units auto|mm|cm|m|in]         input coordinate unit override (default auto)");
        Console.Error.WriteLine("                        [--step-schema ap242|ap214]       STEP AP schema (default ap242)");
        Console.Error.WriteLine("                        [--tolerance <mm>]                override analytic fit tolerance in mm");
        Console.Error.WriteLine("                        [--no-repair]                     skip pre-conversion mesh repair / scan clean");
        Console.Error.WriteLine("                        [--no-verify]                     skip STEP round-trip artifact verification");
        Console.Error.WriteLine("                        [--verify]                        read the export back even for a big body (slow)");
        Console.Error.WriteLine("                        [--detail coarse|medium|fine]     freeform NURBS density (default medium)");
        Console.Error.WriteLine("                        [--target-quads <N>]              override freeform quad cage target");
        Console.Error.WriteLine("                        [--crease <deg>]                  freeform crease angle (default 35)");
        Console.Error.WriteLine("                        [--hard-crease <deg>]             freeform hard styling crease angle (default 78)");
        Console.Error.WriteLine("                        [--no-adaptive-refine]            disable adaptive local NURBS patch refinement (on by default)");
        Console.Error.WriteLine("                        [--fill-holes <mm>]               freeform pinhole max perimeter (default 18)");
        Console.Error.WriteLine("                        [--fill-all-holes]                fill all freeform holes (disable smart mounting-hole preservation)");
        Console.Error.WriteLine("                        [--lock-hole <x,y,z>]             lock a hole center (mm) against scan hole-filling (repeatable)");
        Console.Error.WriteLine("                        [--denoise <N>]                   freeform bilateral denoise passes (default 1)");
        Console.Error.WriteLine("                        [--thicken <mm>]                  solidify open freeform scan with wall thickness");
        Console.Error.WriteLine("                        [--symmetry auto|strict|none]     freeform bilateral symmetry mode (default auto)");
        Console.Error.WriteLine("                        [--align]                         canonical PCA alignment shorthand");
        Console.Error.WriteLine("                        [--align-mode none|pca|datum]     coordinate alignment: none, pca, or 3-2-1 datum (default none)");
        Console.Error.WriteLine("                        [--datum-normal <x,y,z>]          override 3-2-1 datum primary plane normal (auto-enables datum align)");
        Console.Error.WriteLine("                        [--export-sections <dir>]         export orthogonal XY/XZ/YZ 2D sections (DXF + SVG) to directory");
        Console.Error.WriteLine("                        [--html-report <path>]            write standalone offline HTML metrology inspection report");
        Console.Error.WriteLine("                        [--decimate]                      force quadric decimation before classification");
        Console.Error.WriteLine("                        [--decimate-target <N>]           target triangle count for decimation (default 60000)");
        Console.Error.WriteLine("                        [--segmenter flood|ransac]        region producer (default flood)");
        Console.Error.WriteLine("                        [--rag]                           build faces from exact surface intersections (off by default)");
        Console.Error.WriteLine("                        [--strict-solid]                  refuse an open shell; require a closed solid");
        Console.Error.WriteLine("                        [--quiet]                         no live progress lines on stdout (results unchanged)");
        return 2;
    }

    private static string RequireArg(string[] args, ref int index, string flag)
    {
        if (index + 1 >= args.Length)
            throw new ArgumentException($"missing value for {flag}");
        return args[++index];
    }

    private static int Convert(string[] args)
    {
        string input = args[1];
        string? output = null, report = null, iges = null;
        string? exportSectionsDir = null;
        string? htmlReportPath = null;
        bool verifyAll = false;
        bool verifyArtifacts = true;
        bool repairMesh = true;
        bool writeIges = true;
        bool decimate = false;
        bool rag = false;
        bool strictSolid = false;
        bool quiet = false;
        int decimateTarget = 60_000;
        double? toleranceOverride = null;
        var inputUnits = InputUnitMode.Auto;
        var stepSchema = StepSchema.Ap242;
        var segmenter = Meshsmith.Core.Pipeline.SegmenterKind.Flood;
        var mode = Meshsmith.Core.Pipeline.ConversionMode.Prismatic;
        bool? scanAwarePrismatic = null;
        var detail = Meshsmith.Core.Freeform.FreeformDetailPreset.Medium;
        int? targetQuads = null;
        double creaseDeg = 35.0;
        double hardCreaseDeg = 78.0;
        bool adaptiveRefinement = true;
        double fillHolesMm = 18.0;
        bool preserveMountingHoles = true;
        int denoiseIters = 1;
        double? thickenMm = null;
        bool autoAlign = false;
        AlignmentMode? explicitAlignMode = null;
        double[]? datumNormalOverride = null;
        List<double[]>? lockedHoleCenters = null;
        var symmetry = Meshsmith.Core.Freeform.SymmetryMode.AutoTopology;

        try
        {
            var inv = CultureInfo.InvariantCulture;
            for (int i = 2; i < args.Length; i++)
            {
                string flag = args[i];
                switch (flag)
                {
                    case "-o": output = RequireArg(args, ref i, flag); break;
                    case "--iges": iges = RequireArg(args, ref i, flag); break;
                    case "--no-iges": writeIges = false; break;
                    case "--faces": report = RequireArg(args, ref i, flag); break;
                    case "--verify": verifyAll = true; verifyArtifacts = true; break;
                    case "--no-verify": verifyArtifacts = false; break;
                    case "--no-repair": repairMesh = false; break;
                    case "--decimate": decimate = true; break;
                    case "--rag": rag = true; break;
                    case "--strict-solid": strictSolid = true; break;
                    case "--quiet": quiet = true; break;
                    case "--align": autoAlign = true; break;
                    case "--fill-all-holes": preserveMountingHoles = false; break;
                    case "--no-adaptive-refine": adaptiveRefinement = false; break;
                    case "--scan-aware": scanAwarePrismatic = true; break;
                    case "--no-scan-aware": scanAwarePrismatic = false; break;
                    case "--export-sections": exportSectionsDir = RequireArg(args, ref i, flag); break;
                    case "--html-report": htmlReportPath = RequireArg(args, ref i, flag); break;
                    case "--datum-normal":
                        string dnVal = RequireArg(args, ref i, flag);
                        if (!TryParseVector3(dnVal, normalize: true, out var parsedDatumNormal))
                            throw new ArgumentException($"--datum-normal must be a non-zero 3D vector <x,y,z>, not '{dnVal}'");
                        datumNormalOverride = parsedDatumNormal;
                        break;
                    case "--lock-hole":
                        string lhVal = RequireArg(args, ref i, flag);
                        if (!TryParseVector3(lhVal, normalize: false, out var parsedHoleCenter))
                            throw new ArgumentException($"--lock-hole must be a finite 3D coordinate <x,y,z>, not '{lhVal}'");
                        lockedHoleCenters ??= new List<double[]>();
                        lockedHoleCenters.Add(parsedHoleCenter);
                        break;
                    case "--step-schema":
                        string schemaVal = RequireArg(args, ref i, flag);
                        if (!StepSchemaExtensions.TryParseCliToken(schemaVal, out stepSchema))
                            throw new ArgumentException($"--step-schema takes ap242 or ap214, not '{schemaVal}'");
                        break;
                    case "--align-mode":
                        string alignVal = RequireArg(args, ref i, flag);
                        if (!AlignmentModeExtensions.TryParseCliToken(alignVal, out var parsedAlign))
                            throw new ArgumentException($"--align-mode takes none, pca, or datum, not '{alignVal}'");
                        explicitAlignMode = parsedAlign;
                        break;
                    case "--tolerance":
                        if (!double.TryParse(RequireArg(args, ref i, flag), NumberStyles.Float, inv, out double tolVal)
                            || !double.IsFinite(tolVal) || tolVal <= 0)
                            throw new ArgumentException("--tolerance must be a positive number in millimetres");
                        toleranceOverride = tolVal;
                        break;
                    case "--units":
                        string uVal = RequireArg(args, ref i, flag);
                        if (!InputUnitModeExtensions.TryParseCliToken(uVal, out inputUnits))
                            throw new ArgumentException($"--units takes auto, mm, cm, m, or in, not '{uVal}'");
                        break;
                    case "--mode":
                        string mVal = RequireArg(args, ref i, flag);
                        mode = mVal.ToLowerInvariant() switch
                        {
                            "prismatic" => Meshsmith.Core.Pipeline.ConversionMode.Prismatic,
                            "freeform" => Meshsmith.Core.Pipeline.ConversionMode.Freeform,
                            "hybrid" => Meshsmith.Core.Pipeline.ConversionMode.Hybrid,
                            "auto" => Meshsmith.Core.Pipeline.ConversionMode.Auto,
                            _ => throw new ArgumentException($"--mode takes prismatic, freeform, hybrid, or auto, not '{mVal}'")
                        };
                        break;
                    case "--detail":
                        string dVal = RequireArg(args, ref i, flag);
                        detail = dVal.ToLowerInvariant() switch
                        {
                            "coarse" => Meshsmith.Core.Freeform.FreeformDetailPreset.Coarse,
                            "medium" => Meshsmith.Core.Freeform.FreeformDetailPreset.Medium,
                            "fine" => Meshsmith.Core.Freeform.FreeformDetailPreset.Fine,
                            _ => throw new ArgumentException($"--detail takes coarse, medium, or fine, not '{dVal}'")
                        };
                        break;
                    case "--target-quads":
                        if (!int.TryParse(RequireArg(args, ref i, flag), NumberStyles.Integer, inv, out int tq) || tq < 16)
                            throw new ArgumentException("--target-quads must be an integer >= 16");
                        targetQuads = tq;
                        break;
                    case "--crease":
                        if (!double.TryParse(RequireArg(args, ref i, flag), NumberStyles.Float, inv, out creaseDeg) || !double.IsFinite(creaseDeg) || creaseDeg < 0 || creaseDeg > 180)
                            throw new ArgumentException("--crease must be a number in [0, 180]");
                        break;
                    case "--hard-crease":
                        if (!double.TryParse(RequireArg(args, ref i, flag), NumberStyles.Float, inv, out hardCreaseDeg) || !double.IsFinite(hardCreaseDeg) || hardCreaseDeg < 0 || hardCreaseDeg > 180)
                            throw new ArgumentException("--hard-crease must be a number in [0, 180]");
                        break;
                    case "--fill-holes":
                        if (!double.TryParse(RequireArg(args, ref i, flag), NumberStyles.Float, inv, out fillHolesMm) || !double.IsFinite(fillHolesMm) || fillHolesMm < 0)
                            throw new ArgumentException("--fill-holes must be a number >= 0");
                        break;
                    case "--denoise":
                        if (!int.TryParse(RequireArg(args, ref i, flag), NumberStyles.Integer, inv, out denoiseIters) || denoiseIters < 0)
                            throw new ArgumentException("--denoise must be an integer >= 0");
                        break;
                    case "--thicken":
                        if (!double.TryParse(RequireArg(args, ref i, flag), NumberStyles.Float, inv, out double th) || !double.IsFinite(th) || th <= 0)
                            throw new ArgumentException("--thicken must be a positive number in millimetres");
                        thickenMm = th;
                        break;
                    case "--symmetry":
                        string sVal = RequireArg(args, ref i, flag);
                        symmetry = sVal.ToLowerInvariant() switch
                        {
                            "auto" => Meshsmith.Core.Freeform.SymmetryMode.AutoTopology,
                            "strict" => Meshsmith.Core.Freeform.SymmetryMode.StrictSymmetric,
                            "none" => Meshsmith.Core.Freeform.SymmetryMode.None,
                            _ => throw new ArgumentException($"--symmetry takes auto, strict, or none, not '{sVal}'")
                        };
                        break;
                    case "--decimate-target":
                        if (!int.TryParse(RequireArg(args, ref i, flag), NumberStyles.Integer, inv, out decimateTarget) || decimateTarget < 8)
                            throw new ArgumentException("--decimate-target must be an integer >= 8");
                        break;
                    case "--segmenter":
                        string value = RequireArg(args, ref i, flag);
                        segmenter = value switch
                        {
                            "flood" => Meshsmith.Core.Pipeline.SegmenterKind.Flood,
                            "ransac" => Meshsmith.Core.Pipeline.SegmenterKind.Ransac,
                            _ => throw new ArgumentException(
                                $"--segmenter takes flood or ransac, not '{value}'")
                        };
                        break;
                    default:
                        throw new ArgumentException($"unknown option '{flag}'");
                }
            }
        }
        catch (ArgumentException ex)
        {
            // A bad flag value or unknown option is the caller's mistake, not a crash: one line, exit 2.
            Console.Error.WriteLine($"error: {ex.Message}");
            return 2;
        }

        if (!File.Exists(input))
        {
            Console.Error.WriteLine($"no such file: {input}");
            return 2;
        }

        // Live progress. A conversion that prints nothing for twenty minutes is indistinguishable
        // from a hang, and until now every line this CLI printed - `timings:` included - came out
        // after Run returned. One line per report: the pipeline emits at most eight.
        //
        // `progress: ` is a prefix no consumer matches and these lines contain no `=` at all, so
        // tools/corpus-run.py keeps selecting by `faces=` / `warn: ` / `artifactDetail=` and
        // docs/probes/stage_profile.py keeps its `timings:` + `(\w+)=([\d.]+)s` parse unchanged.
        int seenDecile = -1;
        void ShowStage(string stage, double fraction)
        {
            if (!quiet) Console.WriteLine($"{ProgressPrefix}{stage} {Percent(fraction)}");
        }
        void ShowBytes(double fraction)
        {
            if (quiet) return;

            // StlReader reports every 256 triangles - 4,650 times on a 1.19 M-triangle part - so the
            // line is printed once per 10 % of the file rather than once per report.
            double read = double.IsFinite(fraction) ? Math.Clamp(fraction, 0.0, 1.0) : 0.0;
            int decile = (int)(read * 10);
            if (decile <= seenDecile) return;
            seenDecile = decile;
            Console.WriteLine($"{ProgressPrefix}reading {Percent(read)} of its bytes");
        }

        string workDir = Path.Combine(Path.GetTempPath(), $"meshsmith-cli-{Guid.NewGuid():N}");
        try
        {
            var alignment = explicitAlignMode
                ?? (datumNormalOverride is not null
                    ? AlignmentMode.Datum321
                    : (autoAlign ? AlignmentMode.Pca : AlignmentMode.None));
            bool effectiveAutoAlign = alignment == AlignmentMode.Pca;

            Meshsmith.Core.Pipeline.ConversionResult result;
            try
            {
                var freeformOptions = new Meshsmith.Core.Freeform.FreeformOptions(
                    Detail: detail,
                    TargetQuads: targetQuads,
                    CreaseAngleDeg: creaseDeg,
                    HardCreaseAngleDeg: hardCreaseDeg,
                    MaxHolePerimeterMm: fillHolesMm,
                    DenoiseIterations: denoiseIters,
                    ThickenMm: thickenMm,
                    AutoAlign: effectiveAutoAlign,
                    Symmetry: symmetry,
                    PreserveMountingHoles: preserveMountingHoles,
                    Alignment: alignment,
                    StepSchema: stepSchema,
                    AdaptiveRefinement: adaptiveRefinement,
                    DatumNormalOverride: datumNormalOverride,
                    LockedHoleCenters: lockedHoleCenters);

                result = Meshsmith.Core.Pipeline.ConversionPipeline.Run(input,
                    new Meshsmith.Core.Pipeline.ConversionOptions
                    {
                        WorkingDirectory = workDir,
                        ToleranceOverride = toleranceOverride,
                        RepairMesh = repairMesh,
                        VerifyArtifacts = verifyArtifacts,
                        VerifyFaceLimit = verifyAll ? int.MaxValue : 4000,
                        WriteIges = writeIges,
                        TreatNumbersAsMillimetres = inputUnits.ToTreatAsMillimetres(),
                        InputUnits = inputUnits,
                        StepSchema = stepSchema,
                        Alignment = alignment,
                        DatumNormalOverride = datumNormalOverride,
                        LockedHoleCenters = lockedHoleCenters,
                        CrossSectionsDirectory = exportSectionsDir,
                        HtmlReportPath = htmlReportPath,
                        ForceDecimate = decimate,
                        DecimateTarget = decimateTarget,
                        Segmenter = segmenter,
                        RagTrim = rag,
                        RequireClosedSolid = strictSolid,
                        Mode = mode,
                        ScanAwarePrismatic = scanAwarePrismatic,
                        Freeform = freeformOptions,
                        Progress = ShowStage,
                        ByteProgress = new SynchronousProgress(ShowBytes)
                    });
            }
            catch (ArgumentException ex)
            {
                Console.Error.WriteLine($"error: {ex.Message}");
                return 2;
            }
            catch (Exception ex) when (ex is Meshsmith.Core.Import.MeshFormatException
                                            or Meshsmith.Core.Mesh.StlFormatException
                                            or IOException
                                            or UnauthorizedAccessException)
            {
                Console.Error.WriteLine($"error: {ex.Message}");
                return 1;
            }

            try
            {
                output ??= Path.ChangeExtension(input, ".step");
                CopyOutputFile(result.StepPath, output);

                if (writeIges && !string.IsNullOrEmpty(result.IgesPath))
                {
                    iges ??= Path.ChangeExtension(output, ".igs");
                    CopyOutputFile(result.IgesPath, iges);
                }

                if (report is not null) CopyOutputFile(result.FacesPath, report);
            }
            catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or NotSupportedException or ArgumentException)
            {
                Console.Error.WriteLine($"error: {ex.Message}");
                return 1;
            }

            foreach (string warning in result.ImportWarnings)
                Console.WriteLine($"warn: {warning}");

            foreach (string warning in result.Warnings)
                Console.WriteLine($"warn: {warning}");

            if (!string.IsNullOrWhiteSpace(result.UnitAdvisoryWarning) &&
                !result.Warnings.Contains(result.UnitAdvisoryWarning, StringComparer.Ordinal) &&
                !result.ImportWarnings.Contains(result.UnitAdvisoryWarning, StringComparer.Ordinal))
            {
                Console.WriteLine($"warn: {result.UnitAdvisoryWarning}");
            }

            var ic = CultureInfo.InvariantCulture;
            Console.WriteLine("timings: " + string.Join("  ",
                result.Timings.Select(kv => string.Create(ic, $"{kv.Key}={kv.Value:0.00}s"))));
            Console.WriteLine(string.Create(ic,
                $"faces={result.FaceCount} solids={result.SolidCount} valid={result.IsValidSolid} " +
                $"volume={result.Volume:F3} deviation={result.SurfaceDeviation:F6} " +
                $"tol={result.FitTolerance:F4} faceted={result.FacetedTriangles} " +
                $"coverage={Percent(result.ReconCoverage)} " +
                $"delivered={Percent(result.DeliveredCoverage)} " +
                $"tris_per_face={Fixed(result.TrianglesPerFace)} " +
                $"usable={Percent(result.UsableFaceShare)} " +
                $"region_fallbacks={result.RegionFallbacks} " +
                $"artifact={result.Artifact.Status.ToString().ToLowerInvariant()} " +
                $"time={result.ElapsedSeconds:F2}s"));
            Console.WriteLine($"watertight={result.IsValidSolid} free_edges={result.FreeEdges} " +
                              $"open_shell={result.IsOpenShell} accepted={result.Accepted}");
            Console.WriteLine($"format={result.SourceFormat}");
            Console.WriteLine($"units=\"{result.UnitNote}\"");
            Console.WriteLine($"step_schema={result.StepSchema}");
            if (!string.IsNullOrWhiteSpace(result.AlignmentApplied) &&
                !string.Equals(result.AlignmentApplied, "none", StringComparison.OrdinalIgnoreCase))
            {
                Console.WriteLine($"alignment={result.AlignmentApplied}");
            }
            if (result.Kind == "freeform")
            {
                Console.WriteLine(string.Create(ic,
                    $"mode=freeform med_dev={result.MedianDeviation:0.000} p95_dev={result.P95Deviation:0.000} thin_wall={result.ThinWallDetected}"));
            }
            else if (string.Equals(result.Kind, "hybrid", StringComparison.OrdinalIgnoreCase))
            {
                Console.WriteLine(string.Create(ic,
                    $"mode=hybrid analytic_faces={result.AnalyticFaceCount} nurbs_faces={result.NurbsFaceCount} " +
                    $"med_dev={result.MedianDeviation:0.000} p95_dev={result.P95Deviation:0.000}"));
            }
            if (result.ScanAwareApplied)
            {
                if (result.EstimatedNoiseMm is { } noiseMm && double.IsFinite(noiseMm))
                {
                    Console.WriteLine(string.Create(ic, $"scan_aware=true noise_mm={noiseMm:0.0000}"));
                }
                else
                {
                    Console.WriteLine("scan_aware=true");
                }
            }
            if (result.BlendStripsBridged > 0)
            {
                Console.WriteLine(string.Create(ic, $"blend_strips={result.BlendStripsBridged}"));
            }
            if (result.DecimateFromTriangles > 0)
                Console.WriteLine(string.Create(ic,
                    $"decim={result.DecimateDeviation:0.000}x tol (from {result.DecimateFromTriangles} " +
                    $"triangles to {result.TriangleCount})"));
            if (result.Artifact.Status != Meshsmith.Core.Export.ArtifactStatus.Verified)
                Console.WriteLine($"artifactDetail={result.Artifact.Detail}");
            Console.WriteLine($"step={output}");
            if (writeIges && iges is not null)
                Console.WriteLine($"iges={iges}");
            if (result.CrossSectionPaths is { Count: > 0 })
            {
                string secDir = exportSectionsDir ?? Path.GetDirectoryName(result.CrossSectionPaths[0]) ?? "";
                Console.WriteLine(string.Create(ic, $"sections={secDir} ({result.CrossSectionPaths.Count} files)"));
            }
            if (!string.IsNullOrWhiteSpace(result.HtmlReportPath))
                Console.WriteLine($"html_report={result.HtmlReportPath}");
            if (FormatMetrologyLine(result.Deviation) is { } metrologyLine)
                Console.WriteLine(metrologyLine);
            return result.Accepted ? 0 : 5;
        }
        finally
        {
            TryDeleteDirectory(workDir);
        }
    }

    /// <summary>Formats the invariant-culture CLI metrology summary line, or null when no samples
    /// exist. Normalizes near-zero signed values so negative zero never renders as <c>-0.0000</c>.</summary>
    internal static string? FormatMetrologyLine(Meshsmith.Core.Validation.DeviationStats? stats)
    {
        if (stats is not { SampleCount: > 0 } m)
            return null;

        double rms = double.IsFinite(m.Rms) && m.Rms > 0.0 ? m.Rms : 0.0;
        double p50 = double.IsFinite(m.P50) && m.P50 > 0.0 ? m.P50 : 0.0;
        double p95 = double.IsFinite(m.P95) && m.P95 > 0.0 ? m.P95 : 0.0;
        double p99 = double.IsFinite(m.P99) && m.P99 > 0.0 ? m.P99 : 0.0;
        double minSigned = double.IsFinite(m.MinSigned) && Math.Abs(m.MinSigned) >= 0.00005 ? m.MinSigned : 0.0;
        double maxSigned = double.IsFinite(m.MaxSigned) && Math.Abs(m.MaxSigned) >= 0.00005 ? m.MaxSigned : 0.0;
        double withinShare = double.IsFinite(m.WithinToleranceShare)
            ? Math.Clamp(m.WithinToleranceShare, 0.0, 1.0)
            : 0.0;

        return string.Create(CultureInfo.InvariantCulture,
            $"metrology: rms={rms:0.0000} p50={p50:0.0000} p95={p95:0.0000} p99={p99:0.0000} " +
            $"signed=[{minSigned:+0.0000;-0.0000;0.0000},{maxSigned:+0.0000;-0.0000;0.0000}] " +
            $"within_tol={Percent(withinShare)}");
    }

    private static bool TryParseVector3(string text, bool normalize, out double[] vector)
    {
        vector = Array.Empty<double>();
        if (string.IsNullOrWhiteSpace(text)) return false;

        string[] parts = text.Split(',');
        if (parts.Length != 3) return false;

        var inv = CultureInfo.InvariantCulture;
        if (!double.TryParse(parts[0].Trim(), NumberStyles.Float, inv, out double x) || !double.IsFinite(x)) return false;
        if (!double.TryParse(parts[1].Trim(), NumberStyles.Float, inv, out double y) || !double.IsFinite(y)) return false;
        if (!double.TryParse(parts[2].Trim(), NumberStyles.Float, inv, out double z) || !double.IsFinite(z)) return false;

        if (normalize)
        {
            double len = Math.Sqrt(x * x + y * y + z * z);
            if (!double.IsFinite(len) || len <= 1e-12) return false;
            vector = new[] { x / len, y / len, z / len };
            return true;
        }

        vector = new[] { x, y, z };
        return true;
    }

    private static void CopyOutputFile(string sourcePath, string targetPath)
    {
        string fullTarget = Path.GetFullPath(targetPath);
        string? parent = Path.GetDirectoryName(fullTarget);
        if (!string.IsNullOrEmpty(parent))
            Directory.CreateDirectory(parent);
        File.Copy(sourcePath, fullTarget, overwrite: true);
    }

    private static void TryDeleteDirectory(string path)
    {
        try
        {
            if (Directory.Exists(path)) Directory.Delete(path, recursive: true);
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            // Best-effort cleanup of temp working files.
        }
    }

    /// <summary>Synchronous on purpose: <see cref="Progress{T}"/> posts to the thread pool, so its last
    /// report can arrive after the conversion has finished and print in the middle of the result block.
    /// The test-side InlineProgress is the same shape for the same reason.</summary>
    private sealed class SynchronousProgress(Action<double> report) : IProgress<double>
    {
        public void Report(double value) => report(value);
    }
}
