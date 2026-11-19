using System.Diagnostics;
using System.Text.RegularExpressions;
using Xunit;

namespace Meshsmith.Core.Tests;

/// <summary>
/// The live-progress lines the CLI prints while a conversion runs. Before these existed every line,
/// `timings:` included, was printed after <c>ConversionPipeline.Run</c> returned, so a twenty-minute
/// part looked exactly like a hang.
///
/// <para>Additive by contract: tools/corpus-run.py selects stdout lines by prefix (`faces=`, `warn: `,
/// `artifactDetail=`) and docs/probes/stage_profile.py parses `timings:` with `(\w+)=([\d.]+)s`. A
/// progress line must start with none of those tokens, and must not itself look like a timing pair.</para>
/// </summary>
public class CliProgressTests
{
    private const string Progress = "progress: ";

    [Fact]
    public void Progress_lines_are_printed_before_the_result_lines()
    {
        string exe = Path.Combine(CliOutputDirectory(), "Meshsmith.Cli.exe");
        Assert.True(File.Exists(exe), $"no CLI at {exe} - build the solution first");
        string stl = Path.Combine(RepoRoot(), "fixtures", "cube_10.stl");
        string work = Path.Combine(Path.GetTempPath(), $"meshsmith-progress-{Guid.NewGuid():N}");
        Directory.CreateDirectory(work);
        try
        {
            var run = Run(exe, stl, Path.Combine(work, "out.step"), Array.Empty<string>());
            Assert.Equal(0, run.Exit);

            var lines = run.Stdout.Split('\n').Select(l => l.TrimEnd('\r')).ToList();

            // Every stage the pipeline announces reaches stdout, in the order it announces them.
            int previous = -1;
            foreach (string stage in new[] { "reading", "recognising", "building", "sewing", "validating" })
            {
                int at = lines.FindIndex(l => l.StartsWith($"{Progress}{stage} ", StringComparison.Ordinal));
                Assert.True(at >= 0, $"no `{Progress}{stage}` line:\n{run.Stdout}");
                Assert.True(at > previous, $"`{stage}` arrived out of order:\n{run.Stdout}");
                previous = at;
            }

            // Live, not a summary: the progress lines precede the result block, which is still printed
            // only after Run returns.
            int timings = lines.FindIndex(l => l.StartsWith("timings: ", StringComparison.Ordinal));
            Assert.True(timings > previous, $"the result block arrived before the last stage line:\n{run.Stdout}");

            // ...and every parsed line is still exactly one line in its old shape.
            Assert.Single(lines.Where(l => l.StartsWith("faces=", StringComparison.Ordinal)));
            Assert.Single(lines.Where(l => l.StartsWith("timings: ", StringComparison.Ordinal)));
            Assert.Single(lines.Where(l => l.StartsWith("format=", StringComparison.Ordinal)));
            Assert.Single(lines.Where(l => l.StartsWith("step=", StringComparison.Ordinal)));
            Assert.Single(lines.Where(l => l.StartsWith("iges=", StringComparison.Ordinal)));
            Assert.Contains(lines, l => l.StartsWith("faces=6 ", StringComparison.Ordinal));
            Assert.Contains(lines, l => l.StartsWith("format=STL", StringComparison.Ordinal));

            // The probe's regex still finds every stage on the timings line, and only there.
            var pairs = Regex.Matches(lines[timings], @"(\w+)=([\d.]+)s")
                             .Select(m => m.Groups[1].Value).ToList();
            foreach (string stage in new[] { "reading", "recognising", "building", "sewing",
                                             "writing", "verifying", "validating", "total" })
                Assert.Contains(stage, pairs);

            // A progress line may never be mistakable for a timing pair.
            foreach (string line in lines.Where(l => l.StartsWith(Progress, StringComparison.Ordinal)))
                Assert.False(Regex.IsMatch(line, @"\w+=[\d.]+s"), $"a progress line looks like a timing: {line}");
        }
        finally
        {
            try { Directory.Delete(work, true); } catch (IOException) { }
        }
    }

    [Fact]
    public void Byte_progress_is_printed_once_per_tenth_of_the_file_it_reads()
    {
        // 2,048 triangles / 102,484 bytes: StlReader reports every 256 triangles, so this fixture
        // produces nine distinct deciles of its own rather than one report at each end.
        string exe = Path.Combine(CliOutputDirectory(), "Meshsmith.Cli.exe");
        Assert.True(File.Exists(exe), $"no CLI at {exe} - build the solution first");
        string stl = Path.Combine(RepoRoot(), "fixtures", "washer_r30_r10_h10.stl");
        string work = Path.Combine(Path.GetTempPath(), $"meshsmith-bytes-{Guid.NewGuid():N}");
        Directory.CreateDirectory(work);
        try
        {
            var run = Run(exe, stl, Path.Combine(work, "out.step"), Array.Empty<string>());
            Assert.Equal(0, run.Exit);

            var byteLines = run.Stdout.Split('\n')
                .Select(l => l.TrimEnd('\r'))
                .Where(l => l.StartsWith($"{Progress}reading ", StringComparison.Ordinal)
                         && l.Contains("of its bytes", StringComparison.Ordinal))
                .ToList();

            Assert.True(byteLines.Count >= 5, $"{byteLines.Count} byte lines:\n{run.Stdout}");
            Assert.True(byteLines.Count <= 11, $"{byteLines.Count} byte lines - the 10 % throttle did not hold:\n{run.Stdout}");

            // "progress: reading 12.6% of its bytes" -> 12.6
            var percent = byteLines
                .Select(l => double.Parse(l.Split(' ')[2].TrimEnd('%'),
                                          System.Globalization.CultureInfo.InvariantCulture))
                .ToList();
            Assert.All(percent.Zip(percent.Skip(1)),
                p => Assert.True(p.Second >= p.First, $"byte progress went backwards: {p.First} then {p.Second}"));
        }
        finally
        {
            try { Directory.Delete(work, true); } catch (IOException) { }
        }
    }

    [Fact]
    public void Quiet_suppresses_progress_and_keeps_every_parsed_line()
    {
        string exe = Path.Combine(CliOutputDirectory(), "Meshsmith.Cli.exe");
        Assert.True(File.Exists(exe), $"no CLI at {exe} - build the solution first");
        string stl = Path.Combine(RepoRoot(), "fixtures", "cube_10.stl");
        string work = Path.Combine(Path.GetTempPath(), $"meshsmith-quiet-{Guid.NewGuid():N}");
        Directory.CreateDirectory(work);
        try
        {
            var loud = Run(exe, stl, Path.Combine(work, "loud.step"), Array.Empty<string>());
            var quiet = Run(exe, stl, Path.Combine(work, "quiet.step"), new[] { "--quiet" });

            Assert.Equal(0, quiet.Exit);

            // The flag does something...
            Assert.Contains(loud.Stdout.Split('\n'), l => l.StartsWith(Progress, StringComparison.Ordinal));
            Assert.DoesNotContain(quiet.Stdout.Split('\n'), l => l.StartsWith(Progress, StringComparison.Ordinal));

            // ...and it changes nothing a caller parses: one of each, in the old shape.
            var lines = quiet.Stdout.Split('\n').Select(l => l.TrimEnd('\r')).ToList();
            Assert.Single(lines.Where(l => l.StartsWith("faces=", StringComparison.Ordinal)));
            Assert.Single(lines.Where(l => l.StartsWith("timings: ", StringComparison.Ordinal)));
            Assert.Single(lines.Where(l => l.StartsWith("format=", StringComparison.Ordinal)));
            Assert.Single(lines.Where(l => l.StartsWith("step=", StringComparison.Ordinal)));
            Assert.Single(lines.Where(l => l.StartsWith("iges=", StringComparison.Ordinal)));
            Assert.Contains(lines, l => l.StartsWith("faces=6 ", StringComparison.Ordinal));
        }
        finally
        {
            try { Directory.Delete(work, true); } catch (IOException) { }
        }
    }

    // ---- helpers ---------------------------------------------------------------------------
    // Deliberately duplicated from DecimationOptionsTests / SegmenterOptionTests / PipelineImportTests:
    // those three already carry their own copy, and extracting a shared helper is a refactor no task
    // here was asked to do.

    private readonly record struct CliRun(int Exit, string Stdout, string Stderr);

    private static CliRun Run(string exe, string input, string output, string[] flags)
    {
        var start = new ProcessStartInfo(exe)
        {
            WorkingDirectory = Path.GetDirectoryName(exe)!,
            UseShellExecute = false,
            CreateNoWindow = true,
            RedirectStandardOutput = true,
            RedirectStandardError = true
        };
        start.ArgumentList.Add("convert");
        start.ArgumentList.Add(input);
        start.ArgumentList.Add("-o");
        start.ArgumentList.Add(output);
        foreach (string flag in flags) start.ArgumentList.Add(flag);

        using var process = Process.Start(start) ?? throw new InvalidOperationException("no CLI process");

        // Drain one stream while reading the other: ReadToEnd on both in sequence can wedge the child
        // on a full 4 kB pipe once stdout carries progress lines.
        var stderr = process.StandardError.ReadToEndAsync();
        string stdout = process.StandardOutput.ReadToEnd();
        process.WaitForExit(600_000);
        return new CliRun(process.ExitCode, stdout, stderr.GetAwaiter().GetResult());
    }

    /// <summary>The CLI's own output directory, found above the test binary by the solution marker.</summary>
    private static string CliOutputDirectory()
    {
        var directory = new DirectoryInfo(AppContext.BaseDirectory);
        while (directory is not null && !File.Exists(Path.Combine(directory.FullName, "Meshsmith.slnx")))
            directory = directory.Parent;
        if (directory is null) throw new InvalidOperationException("Meshsmith.slnx not found above " + AppContext.BaseDirectory);

        var configuration = new DirectoryInfo(AppContext.BaseDirectory).Parent!.Name;
        return Path.Combine(directory.FullName, "src", "Meshsmith.Cli", "bin", configuration,
                            "net8.0-windows7.0");
    }

    private static string RepoRoot()
    {
        var directory = new DirectoryInfo(AppContext.BaseDirectory);
        while (directory is not null && !File.Exists(Path.Combine(directory.FullName, "Meshsmith.slnx")))
            directory = directory.Parent;
        if (directory is null) throw new InvalidOperationException("Meshsmith.slnx not found above " + AppContext.BaseDirectory);
        return directory.FullName;
    }
}
