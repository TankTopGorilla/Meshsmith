using Meshsmith.Core;

internal static class Program
{
    /// <summary>Invariant culture: a Turkish machine formats 33.6 as "33,6" and the gate greps "33.6".</summary>
    private static string Percent(double fraction) =>
        (fraction * 100).ToString("0.0", System.Globalization.CultureInfo.InvariantCulture) + "%";

    /// <summary>Same rule as <see cref="Percent"/>: an interpolated ":0.00" would use the current
    /// culture and print 341,33 here.</summary>
    private static string Fixed(double value) =>
        value.ToString("0.00", System.Globalization.CultureInfo.InvariantCulture);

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
        Console.Error.WriteLine("       meshsmith convert <file.stl> [-o out.step] [--iges out.igs] [--faces report.json]");
        Console.Error.WriteLine("                        [--verify]   read the export back even for a big body (slow)");
        Console.Error.WriteLine("                        [--segmenter flood|ransac]   region producer (default flood)");
        Console.Error.WriteLine("                        [--rag]      build faces from exact surface intersections (off by default)");
        Console.Error.WriteLine("                        [--strict-solid]  refuse an open shell; require a closed solid");
        Console.Error.WriteLine("                        [--quiet]    no live progress lines on stdout (results unchanged)");
        return 2;
    }

    private static int Convert(string[] args)
    {
        string input = args[1];
        string? output = null, report = null, iges = null;
        bool verifyAll = false;
        bool decimate = false;
        bool rag = false;
        bool strictSolid = false;
        bool quiet = false;
        int decimateTarget = 60_000;
        var segmenter = Meshsmith.Core.Pipeline.SegmenterKind.Flood;

        // Every flag is scanned: the old loop stopped one short of the end, so a value-less flag in
        // the last position (e.g. `... --verify`) was silently ignored.
        try
        {
            for (int i = 2; i < args.Length; i++)
            {
                switch (args[i])
                {
                    case "-o" when i + 1 < args.Length: output = args[++i]; break;
                    case "--iges" when i + 1 < args.Length: iges = args[++i]; break;
                    case "--faces" when i + 1 < args.Length: report = args[++i]; break;
                    case "--verify": verifyAll = true; break;
                    case "--decimate": decimate = true; break;
                    case "--rag": rag = true; break;
                    case "--strict-solid": strictSolid = true; break;
                    case "--quiet": quiet = true; break;
                    case "--decimate-target" when i + 1 < args.Length:
                        decimateTarget = int.Parse(args[++i], System.Globalization.CultureInfo.InvariantCulture);
                        break;
                    // An unknown value is an ERROR, never a silent fallback to flood: a flag that
                    // silently does nothing is exactly what a caller cannot detect.
                    case "--segmenter" when i + 1 < args.Length:
                        string value = args[++i];
                        segmenter = value switch
                        {
                            "flood" => Meshsmith.Core.Pipeline.SegmenterKind.Flood,
                            "ransac" => Meshsmith.Core.Pipeline.SegmenterKind.Ransac,
                            _ => throw new ArgumentException(
                                $"--segmenter takes flood or ransac, not '{value}'")
                        };
                        break;
                }
            }
        }
        catch (ArgumentException ex)
        {
            // A bad flag value is the caller's mistake, not a crash: one line, exit 2.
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

        Meshsmith.Core.Pipeline.ConversionResult result;
        try
        {
            result = Meshsmith.Core.Pipeline.ConversionPipeline.Run(input,
                new Meshsmith.Core.Pipeline.ConversionOptions
                {
                    VerifyFaceLimit = verifyAll ? int.MaxValue : 4000,
                    ForceDecimate = decimate,
                    DecimateTarget = decimateTarget,
                    Segmenter = segmenter,
                    RagTrim = rag,
                    RequireClosedSolid = strictSolid,
                    Progress = ShowStage,
                    ByteProgress = new SynchronousProgress(ShowBytes)
                });
        }
        catch (ArgumentException ex)
        {
            // A bad flag value is the caller's mistake, not a crash: one line, exit 2.
            Console.Error.WriteLine($"error: {ex.Message}");
            return 2;
        }
        catch (Exception ex) when (ex is Meshsmith.Core.Import.MeshFormatException
                                        or Meshsmith.Core.Mesh.StlFormatException)
        {
            // An honest failure is one line with a non-zero exit - never a stack trace.
            Console.Error.WriteLine($"error: {ex.Message}");
            return 1;
        }

        output ??= Path.ChangeExtension(input, ".step");
        File.Copy(result.StepPath, output, overwrite: true);

        iges ??= Path.ChangeExtension(output, ".igs");
        File.Copy(result.IgesPath, iges, overwrite: true);

        if (report is not null) File.Copy(result.FacesPath, report, overwrite: true);

        foreach (string warning in result.ImportWarnings)
            Console.WriteLine($"warn: {warning}");

        foreach (string warning in result.Warnings)
            Console.WriteLine($"warn: {warning}");

        Console.WriteLine("timings: " + string.Join("  ",
            result.Timings.Select(kv => $"{kv.Key}={kv.Value:0.00}s")));
        // coverage= is what the classifier RECOGNISED; delivered= is what reached the STEP. They
        // differ whenever a recognised region is discarded by the sew or the solid check, and only
        // the second one describes the file the user just got.
        Console.WriteLine($"faces={result.FaceCount} solids={result.SolidCount} valid={result.IsValidSolid} " +
                          $"volume={result.Volume:F3} deviation={result.SurfaceDeviation:F6} " +
                          $"tol={result.FitTolerance:F4} faceted={result.FacetedTriangles} " +
                          $"coverage={Percent(result.ReconCoverage)} " +
                          $"delivered={Percent(result.DeliveredCoverage)} " +
                          $"tris_per_face={Fixed(result.TrianglesPerFace)} " +
                          $"usable={Percent(result.UsableFaceShare)} " +
                          $"region_fallbacks={result.RegionFallbacks} " +
                          $"artifact={result.Artifact.Status.ToString().ToLowerInvariant()} " +
                          $"time={result.ElapsedSeconds:F2}s");
        Console.WriteLine($"watertight={result.IsValidSolid} free_edges={result.FreeEdges} " +
                          $"open_shell={result.IsOpenShell} accepted={result.Accepted}");
        Console.WriteLine($"format={result.SourceFormat}");
        Console.WriteLine($"units=\"{result.UnitNote}\"");
        if (result.DecimateFromTriangles > 0)
            Console.WriteLine($"decim={result.DecimateDeviation:0.000}x tol (from {result.DecimateFromTriangles} " +
                              $"triangles to {result.TriangleCount})");
        if (result.Artifact.Status != Meshsmith.Core.Export.ArtifactStatus.Verified)
            Console.WriteLine($"artifactDetail={result.Artifact.Detail}");
        Console.WriteLine($"step={output}");
        Console.WriteLine($"iges={iges}");
        return result.Accepted ? 0 : 5;
    }

    /// <summary>Synchronous on purpose: <see cref="Progress{T}"/> posts to the thread pool, so its last
    /// report can arrive after the conversion has finished and print in the middle of the result block.
    /// The test-side InlineProgress is the same shape for the same reason.</summary>
    private sealed class SynchronousProgress(Action<double> report) : IProgress<double>
    {
        public void Report(double value) => report(value);
    }
}
