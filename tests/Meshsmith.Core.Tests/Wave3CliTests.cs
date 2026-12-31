using System.Diagnostics;
using Xunit;

namespace Meshsmith.Core.Tests;

public sealed class Wave3CliTests
{
    private readonly record struct CliRun(int Exit, string Stdout, string Stderr);

    private static string RepoRoot() => CliTestLocator.RepoRoot();
    private static string CliExe() => CliTestLocator.CliExe();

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
        proc.WaitForExit(180_000);
        return new CliRun(proc.ExitCode, stdout, errTask.GetAwaiter().GetResult());
    }

    [Fact]
    public void Usage_documents_3mf_and_wave3_flags()
    {
        var usage = RunCli();
        Assert.Equal(2, usage.Exit);
        Assert.Contains("<file.stl|obj|ply|glb|gltf|fbx|3mf>", usage.Stderr, StringComparison.Ordinal);
        Assert.Contains("--no-adaptive-refine", usage.Stderr, StringComparison.Ordinal);
        Assert.Contains("--datum-normal", usage.Stderr, StringComparison.Ordinal);
        Assert.Contains("--lock-hole", usage.Stderr, StringComparison.Ordinal);
    }

    [Theory]
    [InlineData("--datum-normal", "0,0,0")]
    [InlineData("--datum-normal", "1,2")]
    [InlineData("--datum-normal", "1,2,3,4")]
    [InlineData("--datum-normal", "1,NaN,0")]
    [InlineData("--datum-normal", "1,Infinity,0")]
    [InlineData("--datum-normal", "not-a-vector")]
    [InlineData("--lock-hole", "5,5")]
    [InlineData("--lock-hole", "5,5,0,1")]
    [InlineData("--lock-hole", "5,NaN,0")]
    [InlineData("--lock-hole", "Infinity,0,0")]
    [InlineData("--lock-hole", "bogus")]
    public void Invalid_datum_normal_or_lock_hole_returns_exit_2_with_single_line_error(string flag, string badValue)
    {
        string cube = Path.Combine(RepoRoot(), "fixtures", "cube_10.stl");
        var run = RunCli("convert", cube, flag, badValue);

        Assert.Equal(2, run.Exit);
        Assert.Contains("error:", run.Stderr, StringComparison.Ordinal);
        Assert.Contains(flag, run.Stderr, StringComparison.Ordinal);
        var lines = run.Stderr.Split(new[] { '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries);
        Assert.Single(lines);
    }

    [Theory]
    [InlineData("--datum-normal")]
    [InlineData("--lock-hole")]
    public void Missing_value_for_datum_normal_or_lock_hole_returns_exit_2(string flag)
    {
        string cube = Path.Combine(RepoRoot(), "fixtures", "cube_10.stl");
        var run = RunCli("convert", cube, flag);

        Assert.Equal(2, run.Exit);
        Assert.Contains("error:", run.Stderr, StringComparison.Ordinal);
        Assert.Contains(flag, run.Stderr, StringComparison.Ordinal);
    }

    [Fact]
    public void Cli_executes_wave3_flags_end_to_end_and_auto_promotes_datum_alignment()
    {
        string cube = Path.Combine(RepoRoot(), "fixtures", "cube_10.stl");
        string outDir = Path.Combine(Path.GetTempPath(), $"meshsmith-w3-cli-{Guid.NewGuid():N}");
        Directory.CreateDirectory(outDir);

        try
        {
            string stepDatum = Path.Combine(outDir, "cube_w3_datum.step");
            var run = RunCli("convert", cube,
                "-o", stepDatum,
                "--no-iges", "--no-verify",
                "--no-adaptive-refine",
                "--datum-normal", "0,1,0",
                "--lock-hole", "5,5,0",
                "--lock-hole", "-5,2.5,1",
                "--quiet");

            Assert.Equal(0, run.Exit);
            Assert.True(File.Exists(stepDatum));
            Assert.Contains("valid=True", run.Stdout, StringComparison.Ordinal);
            Assert.Contains("accepted=True", run.Stdout, StringComparison.Ordinal);
            Assert.Contains("alignment=datum321", run.Stdout, StringComparison.Ordinal);
            Assert.DoesNotMatch(@"volume=\d+,\d+", run.Stdout);

            // Explicit --align-mode pca is respected even when --datum-normal is passed,
            // and non-unit --datum-normal vectors are normalized cleanly.
            string stepPca = Path.Combine(outDir, "cube_w3_pca.step");
            var runPca = RunCli("convert", cube,
                "-o", stepPca,
                "--no-iges", "--no-verify",
                "--align-mode", "pca",
                "--datum-normal", "0,2,0",
                "--quiet");

            Assert.Equal(0, runPca.Exit);
            Assert.True(File.Exists(stepPca));
            Assert.Contains("accepted=True", runPca.Stdout, StringComparison.Ordinal);
            Assert.Contains("alignment=pca", runPca.Stdout, StringComparison.Ordinal);
        }
        finally
        {
            try { Directory.Delete(outDir, recursive: true); } catch { }
        }
    }
}
