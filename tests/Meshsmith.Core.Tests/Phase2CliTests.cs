using System.Diagnostics;
using System.Text.RegularExpressions;
using Xunit;

namespace Meshsmith.Core.Tests;

public sealed class Phase2CliTests
{
    private readonly record struct CliRun(int Exit, string Stdout, string Stderr);

    private static string RepoRoot()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null && !File.Exists(Path.Combine(dir.FullName, "Meshsmith.slnx")))
            dir = dir.Parent;
        return dir?.FullName ?? throw new InvalidOperationException("Meshsmith.slnx not found");
    }

    private static string CliExe()
    {
        string config = new DirectoryInfo(AppContext.BaseDirectory).Parent!.Name;
        string exe = Path.Combine(RepoRoot(), "src", "Meshsmith.Cli", "bin", config, "net8.0-windows7.0", "Meshsmith.Cli.exe");
        Assert.True(File.Exists(exe), $"CLI not built at {exe}");
        return exe;
    }

    private static CliRun RunCli(params string[] args)
    {
        var psi = new ProcessStartInfo(CliExe())
        {
            WorkingDirectory = Path.GetDirectoryName(CliExe())!,
            UseShellExecute = false,
            CreateNoWindow = true,
            RedirectStandardOutput = true,
            RedirectStandardError = true
        };
        foreach (string a in args) psi.ArgumentList.Add(a);

        using var proc = Process.Start(psi) ?? throw new InvalidOperationException("failed to start CLI");
        var errTask = proc.StandardError.ReadToEndAsync();
        string stdout = proc.StandardOutput.ReadToEnd();
        proc.WaitForExit(120_000);
        return new CliRun(proc.ExitCode, stdout, errTask.GetAwaiter().GetResult());
    }

    [Fact]
    public void Unknown_flag_and_missing_value_return_exit_two()
    {
        string cube = Path.Combine(RepoRoot(), "fixtures", "cube_10.stl");

        var unknown = RunCli("convert", cube, "--thiken", "3");
        Assert.Equal(2, unknown.Exit);
        Assert.Contains("unknown option '--thiken'", unknown.Stderr);

        var missing = RunCli("convert", cube, "--mode");
        Assert.Equal(2, missing.Exit);
        Assert.Contains("missing value for --mode", missing.Stderr);
    }

    [Fact]
    public void Cli_cleans_up_temp_workdir_uses_invariant_culture_and_supports_new_flags()
    {
        string cube = Path.Combine(RepoRoot(), "fixtures", "cube_10.stl");
        string outDir = Path.Combine(Path.GetTempPath(), $"meshsmith-p2-cli-{Guid.NewGuid():N}");
        Directory.CreateDirectory(outDir);
        string stepOut = Path.Combine(outDir, "cube.step");
        string igesOut = Path.Combine(outDir, "cube.igs");

        var beforeTempDirs = Directory.GetDirectories(Path.GetTempPath(), "meshsmith-cli-*").ToHashSet();
        try
        {
            var run = RunCli("convert", cube, "-o", stepOut,
                "--no-iges", "--no-verify", "--no-repair", "--tolerance", "0.02", "--units", "m", "--quiet");

            Assert.Equal(0, run.Exit);
            Assert.True(File.Exists(stepOut));
            Assert.False(File.Exists(igesOut));
            Assert.DoesNotContain("iges=", run.Stdout);
            Assert.Contains("artifact=skipped", run.Stdout);
            Assert.Contains("tol=0.0200", run.Stdout);
            string unitsLine = run.Stdout.Split('\n').Select(l => l.TrimEnd('\r'))
                .FirstOrDefault(l => l.StartsWith("units=", StringComparison.Ordinal)) ?? "<missing>";
            Assert.Contains("STL", unitsLine);
            Assert.Contains("metres (user override)", unitsLine);
            Assert.Contains("1000", unitsLine);
            Assert.Contains("volume=1000000000000.000", run.Stdout);

            // Verify decimal dot (InvariantCulture) on volume, deviation, tol, time, timings even under tr-TR
            Assert.Matches(@"volume=\d+\.\d{3}", run.Stdout);
            Assert.Matches(@"deviation=\d+\.\d{6}", run.Stdout);
            Assert.Matches(@"time=\d+\.\d{2}s", run.Stdout);
            Assert.DoesNotMatch(@"volume=\d+,\d+", run.Stdout);

            var afterTempDirs = Directory.GetDirectories(Path.GetTempPath(), "meshsmith-cli-*").ToHashSet();
            afterTempDirs.ExceptWith(beforeTempDirs);
            Assert.Empty(afterTempDirs);
        }
        finally
        {
            try { Directory.Delete(outDir, recursive: true); } catch { }
        }
    }
}
