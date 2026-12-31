using System.Diagnostics;
using Xunit;

namespace Meshsmith.Core.Tests;

public sealed class Wave2CliTests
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
    public void Usage_documents_hybrid_and_scan_aware_flags_and_rejects_invalid_mode()
    {
        var usage = RunCli();
        Assert.Equal(2, usage.Exit);
        Assert.Contains("--mode prismatic|freeform|hybrid|auto", usage.Stderr, StringComparison.Ordinal);
        Assert.Contains("--scan-aware", usage.Stderr, StringComparison.Ordinal);
        Assert.Contains("--no-scan-aware", usage.Stderr, StringComparison.Ordinal);

        string cube = Path.Combine(RepoRoot(), "fixtures", "cube_10.stl");
        var badMode = RunCli("convert", cube, "--mode", "bogus");
        Assert.Equal(2, badMode.Exit);
        Assert.Contains("--mode", badMode.Stderr, StringComparison.Ordinal);
        Assert.Contains("hybrid", badMode.Stderr, StringComparison.Ordinal);
    }

    [Fact]
    public void Cli_supports_scan_aware_and_no_scan_aware_flags()
    {
        string cube = Path.Combine(RepoRoot(), "fixtures", "cube_10.stl");
        string outDir = Path.Combine(Path.GetTempPath(), $"meshsmith-w2-scanaware-{Guid.NewGuid():N}");
        Directory.CreateDirectory(outDir);

        try
        {
            string stepOn = Path.Combine(outDir, "cube_scan_on.step");
            var runOn = RunCli("convert", cube, "-o", stepOn,
                "--no-iges", "--no-verify", "--scan-aware", "--quiet");
            Assert.Equal(0, runOn.Exit);
            Assert.True(File.Exists(stepOn));
            Assert.Contains("valid=True", runOn.Stdout, StringComparison.Ordinal);
            Assert.Contains("accepted=True", runOn.Stdout, StringComparison.Ordinal);
            Assert.DoesNotMatch(@"volume=\d+,\d+", runOn.Stdout);

            string stepOff = Path.Combine(outDir, "cube_scan_off.step");
            var runOff = RunCli("convert", cube, "-o", stepOff,
                "--no-iges", "--no-verify", "--no-scan-aware", "--quiet");
            Assert.Equal(0, runOff.Exit);
            Assert.True(File.Exists(stepOff));
            Assert.Contains("valid=True", runOff.Stdout, StringComparison.Ordinal);
            Assert.DoesNotContain("scan_aware=true", runOff.Stdout, StringComparison.Ordinal);
        }
        finally
        {
            try { Directory.Delete(outDir, recursive: true); } catch { }
        }
    }

    [Fact]
    public void Cli_supports_hybrid_mode_with_export_sections_and_html_report()
    {
        string cube = Path.Combine(RepoRoot(), "fixtures", "cube_10.stl");
        string outDir = Path.Combine(Path.GetTempPath(), $"meshsmith-w2-hybrid-{Guid.NewGuid():N}");
        string secDir = Path.Combine(outDir, "sections");
        string reportPath = Path.Combine(outDir, "hybrid-report.html");
        string stepOut = Path.Combine(outDir, "cube_hybrid.step");
        Directory.CreateDirectory(outDir);

        try
        {
            var run = RunCli("convert", cube, "-o", stepOut,
                "--mode", "hybrid",
                "--no-iges", "--no-verify",
                "--export-sections", secDir,
                "--html-report", reportPath,
                "--quiet");

            Assert.Equal(0, run.Exit);
            Assert.True(File.Exists(stepOut));
            Assert.Contains("accepted=True", run.Stdout, StringComparison.Ordinal);
            Assert.Contains("step_schema=AP242DIS", run.Stdout, StringComparison.Ordinal);
            Assert.Contains("sections=", run.Stdout, StringComparison.Ordinal);
            Assert.Contains("html_report=", run.Stdout, StringComparison.Ordinal);

            if (run.Stdout.Contains("mode=hybrid", StringComparison.Ordinal))
            {
                Assert.Contains("analytic_faces=", run.Stdout, StringComparison.Ordinal);
                Assert.Contains("nurbs_faces=", run.Stdout, StringComparison.Ordinal);
                Assert.Contains("med_dev=", run.Stdout, StringComparison.Ordinal);
                Assert.Contains("p95_dev=", run.Stdout, StringComparison.Ordinal);
            }

            Assert.True(Directory.Exists(secDir));
            Assert.Equal(3, Directory.GetFiles(secDir, "*.dxf").Length);
            Assert.Equal(3, Directory.GetFiles(secDir, "*.svg").Length);

            Assert.True(File.Exists(reportPath));
            string html = File.ReadAllText(reportPath);
            Assert.Contains("<!DOCTYPE html>", html, StringComparison.OrdinalIgnoreCase);
            Assert.Contains("<svg", html, StringComparison.Ordinal);
            Assert.DoesNotContain("http://", html, StringComparison.OrdinalIgnoreCase);
            Assert.DoesNotContain("https://", html, StringComparison.OrdinalIgnoreCase);
        }
        finally
        {
            try { Directory.Delete(outDir, recursive: true); } catch { }
        }
    }
}
