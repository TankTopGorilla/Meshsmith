using System.Globalization;
using Meshsmith.Core;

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
        Console.Error.WriteLine("       meshsmith convert <file.stl|obj|ply|glb|gltf|fbx> [-o out.step] [--iges out.igs] [--no-iges] [--faces report.json]");
        Console.Error.WriteLine("                        [--mode prismatic|freeform|auto]  surfacing mode (default prismatic)");
        Console.Error.WriteLine("                        [--units auto|mm|m]               input coordinate unit override (default auto)");
        Console.Error.WriteLine("                        [--tolerance <mm>]                override analytic fit tolerance in mm");
        Console.Error.WriteLine("                        [--no-repair]                     skip pre-conversion mesh repair / scan clean");
        Console.Error.WriteLine("                        [--no-verify]                     skip STEP round-trip artifact verification");
        Console.Error.WriteLine("                        [--verify]                        read the export back even for a big body (slow)");
        Console.Error.WriteLine("                        [--detail coarse|medium|fine]     freeform NURBS density (default medium)");
        Console.Error.WriteLine("                        [--target-quads <N>]              override freeform quad cage target");
        Console.Error.WriteLine("                        [--crease <deg>]                  freeform crease angle (default 35)");
        Console.Error.WriteLine("                        [--hard-crease <deg>]             freeform hard styling crease angle (default 78)");
        Console.Error.WriteLine("                        [--fill-holes <mm>]               freeform pinhole max perimeter (default 18)");
        Console.Error.WriteLine("                        [--denoise <N>]                   freeform bilateral denoise passes (default 1)");
        Console.Error.WriteLine("                        [--thicken <mm>]                  solidify open freeform scan with wall thickness");
        Console.Error.WriteLine("                        [--symmetry auto|strict|none]     freeform bilateral symmetry mode (default auto)");
        Console.Error.WriteLine("                        [--align]                         canonical PCA alignment in freeform mode");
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
        bool? treatAsMillimetres = null;
        var segmenter = Meshsmith.Core.Pipeline.SegmenterKind.Flood;
        var mode = Meshsmith.Core.Pipeline.ConversionMode.Prismatic;
        var detail = Meshsmith.Core.Freeform.FreeformDetailPreset.Medium;
        int? targetQuads = null;
        double creaseDeg = 35.0;
        double hardCreaseDeg = 78.0;
        double fillHolesMm = 18.0;
        int denoiseIters = 1;
        double? thickenMm = null;
        bool autoAlign = false;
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
                    case "--tolerance":
                        if (!double.TryParse(RequireArg(args, ref i, flag), NumberStyles.Float, inv, out double tolVal)
                            || !double.IsFinite(tolVal) || tolVal <= 0)
                            throw new ArgumentException("--tolerance must be a positive number in millimetres");
                        toleranceOverride = tolVal;
                        break;
                    case "--units":
                        string uVal = RequireArg(args, ref i, flag);
                        treatAsMillimetres = uVal.ToLowerInvariant() switch
                        {
                            "auto" => null,
                            "mm" => true,
                            "m" => false,
                            _ => throw new ArgumentException($"--units takes auto, mm, or m, not '{uVal}'")
                        };
                        break;
                    case "--mode":
                        string mVal = RequireArg(args, ref i, flag);
                        mode = mVal.ToLowerInvariant() switch
                        {
                            "prismatic" => Meshsmith.Core.Pipeline.ConversionMode.Prismatic,
                            "freeform" => Meshsmith.Core.Pipeline.ConversionMode.Freeform,
                            "auto" => Meshsmith.Core.Pipeline.ConversionMode.Auto,
                            _ => throw new ArgumentException($"--mode takes prismatic, freeform, or auto, not '{mVal}'")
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
                        if (!double.TryParse(RequireArg(args, ref i, flag), NumberStyles.Float, inv, out creaseDeg) || creaseDeg < 0 || creaseDeg > 180)
                            throw new ArgumentException("--crease must be a number in [0, 180]");
                        break;
                    case "--hard-crease":
                        if (!double.TryParse(RequireArg(args, ref i, flag), NumberStyles.Float, inv, out hardCreaseDeg) || hardCreaseDeg < 0 || hardCreaseDeg > 180)
                            throw new ArgumentException("--hard-crease must be a number in [0, 180]");
                        break;
                    case "--fill-holes":
                        if (!double.TryParse(RequireArg(args, ref i, flag), NumberStyles.Float, inv, out fillHolesMm) || fillHolesMm < 0)
                            throw new ArgumentException("--fill-holes must be a number >= 0");
                        break;
                    case "--denoise":
                        if (!int.TryParse(RequireArg(args, ref i, flag), NumberStyles.Integer, inv, out denoiseIters) || denoiseIters < 0)
                            throw new ArgumentException("--denoise must be an integer >= 0");
                        break;
                    case "--thicken":
                        if (!double.TryParse(RequireArg(args, ref i, flag), NumberStyles.Float, inv, out double th) || th <= 0)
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
                    AutoAlign: autoAlign,
                    Symmetry: symmetry);

                result = Meshsmith.Core.Pipeline.ConversionPipeline.Run(input,
                    new Meshsmith.Core.Pipeline.ConversionOptions
                    {
                        WorkingDirectory = workDir,
                        ToleranceOverride = toleranceOverride,
                        RepairMesh = repairMesh,
                        VerifyArtifacts = verifyArtifacts,
                        VerifyFaceLimit = verifyAll ? int.MaxValue : 4000,
                        WriteIges = writeIges,
                        TreatNumbersAsMillimetres = treatAsMillimetres,
                        ForceDecimate = decimate,
                        DecimateTarget = decimateTarget,
                        Segmenter = segmenter,
                        RagTrim = rag,
                        RequireClosedSolid = strictSolid,
                        Mode = mode,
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
                                            or Meshsmith.Core.Mesh.StlFormatException)
            {
                Console.Error.WriteLine($"error: {ex.Message}");
                return 1;
            }

            output ??= Path.ChangeExtension(input, ".step");
            File.Copy(result.StepPath, output, overwrite: true);

            if (writeIges && !string.IsNullOrEmpty(result.IgesPath))
            {
                iges ??= Path.ChangeExtension(output, ".igs");
                File.Copy(result.IgesPath, iges, overwrite: true);
            }

            if (report is not null) File.Copy(result.FacesPath, report, overwrite: true);

            foreach (string warning in result.ImportWarnings)
                Console.WriteLine($"warn: {warning}");

            foreach (string warning in result.Warnings)
                Console.WriteLine($"warn: {warning}");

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
            if (result.Kind == "freeform")
            {
                Console.WriteLine(string.Create(ic,
                    $"mode=freeform med_dev={result.MedianDeviation:0.000} p95_dev={result.P95Deviation:0.000} thin_wall={result.ThinWallDetected}"));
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
            return result.Accepted ? 0 : 5;
        }
        finally
        {
            TryDeleteDirectory(workDir);
        }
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
