using System.Diagnostics;
using System.Globalization;
using System.Text.RegularExpressions;
using Xunit;

namespace Meshsmith.Core.Tests;

public sealed class Wave1CliTests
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
    public void Usage_documents_wave1_flags_and_rejects_invalid_values()
    {
        var usage = RunCli();
        Assert.Equal(2, usage.Exit);
        Assert.Contains("--units auto|mm|cm|m|in", usage.Stderr, StringComparison.Ordinal);
        Assert.Contains("--step-schema ap242|ap214", usage.Stderr, StringComparison.Ordinal);
        Assert.Contains("--align-mode none|pca|datum", usage.Stderr, StringComparison.Ordinal);
        Assert.Contains("--fill-all-holes", usage.Stderr, StringComparison.Ordinal);
        Assert.Contains("--export-sections", usage.Stderr, StringComparison.Ordinal);
        Assert.Contains("--html-report", usage.Stderr, StringComparison.Ordinal);

        string cube = Path.Combine(RepoRoot(), "fixtures", "cube_10.stl");

        var badUnits = RunCli("convert", cube, "--units", "yards");
        Assert.Equal(2, badUnits.Exit);
        Assert.Contains("--units", badUnits.Stderr, StringComparison.Ordinal);

        var badSchema = RunCli("convert", cube, "--step-schema", "ap999");
        Assert.Equal(2, badSchema.Exit);
        Assert.Contains("--step-schema", badSchema.Stderr, StringComparison.Ordinal);

        var badAlign = RunCli("convert", cube, "--align-mode", "bogus");
        Assert.Equal(2, badAlign.Exit);
        Assert.Contains("--align-mode", badAlign.Stderr, StringComparison.Ordinal);

        var badCrease = RunCli("convert", cube, "--crease", "NaN");
        Assert.Equal(2, badCrease.Exit);
        Assert.Contains("--crease", badCrease.Stderr, StringComparison.Ordinal);

        var badThicken = RunCli("convert", cube, "--thicken", "Infinity");
        Assert.Equal(2, badThicken.Exit);
        Assert.Contains("--thicken", badThicken.Stderr, StringComparison.Ordinal);

        var badFill = RunCli("convert", cube, "--fill-holes", "NaN");
        Assert.Equal(2, badFill.Exit);
        Assert.Contains("--fill-holes", badFill.Stderr, StringComparison.Ordinal);
    }

    [Fact]
    public void Cli_supports_inches_and_centimetres_unit_overrides()
    {
        string cube = Path.Combine(RepoRoot(), "fixtures", "cube_10.stl");
        string outDir = Path.Combine(Path.GetTempPath(), $"meshsmith-w1-units-{Guid.NewGuid():N}");
        Directory.CreateDirectory(outDir);

        try
        {
            // 10 in cube -> 254 mm cube -> volume 16,387,064 mm³
            var inchRun = RunCli("convert", cube, "-o", Path.Combine(outDir, "cube_in.step"),
                "--no-iges", "--no-verify", "--units", "in", "--quiet");
            Assert.Equal(0, inchRun.Exit);
            Assert.Contains("inches", inchRun.Stdout, StringComparison.OrdinalIgnoreCase);
            double inchVol = ParseVolume(inchRun.Stdout);
            Assert.InRange(inchVol, 16_380_000.0, 16_395_000.0);

            // 10 cm cube -> 100 mm cube -> volume 1,000,000 mm³
            var cmRun = RunCli("convert", cube, "-o", Path.Combine(outDir, "cube_cm.step"),
                "--no-iges", "--no-verify", "--units", "cm", "--quiet");
            Assert.Equal(0, cmRun.Exit);
            Assert.Contains("centimetres", cmRun.Stdout, StringComparison.OrdinalIgnoreCase);
            double cmVol = ParseVolume(cmRun.Stdout);
            Assert.InRange(cmVol, 999_000.0, 1_001_000.0);
        }
        finally
        {
            try { Directory.Delete(outDir, recursive: true); } catch { }
        }
    }

    [Fact]
    public void Cli_supports_step_schema_ap242_and_ap214()
    {
        string cube = Path.Combine(RepoRoot(), "fixtures", "cube_10.stl");
        string outDir = Path.Combine(Path.GetTempPath(), $"meshsmith-w1-schema-{Guid.NewGuid():N}");
        Directory.CreateDirectory(outDir);

        try
        {
            string step242 = Path.Combine(outDir, "cube_242.step");
            var run242 = RunCli("convert", cube, "-o", step242,
                "--no-iges", "--no-verify", "--step-schema", "ap242", "--quiet");
            Assert.Equal(0, run242.Exit);
            Assert.Contains("step_schema=AP242DIS", run242.Stdout, StringComparison.Ordinal);
            Assert.True(File.Exists(step242));
            string text242 = File.ReadAllText(step242);
            Assert.Contains("AP242", text242, StringComparison.OrdinalIgnoreCase);

            string step214 = Path.Combine(outDir, "cube_214.step");
            var run214 = RunCli("convert", cube, "-o", step214,
                "--no-iges", "--no-verify", "--step-schema", "ap214", "--quiet");
            Assert.Equal(0, run214.Exit);
            Assert.Contains("step_schema=AP214CD", run214.Stdout, StringComparison.Ordinal);
            Assert.True(File.Exists(step214));
            string text214 = File.ReadAllText(step214);
            Assert.Contains("AUTOMOTIVE_DESIGN", text214, StringComparison.OrdinalIgnoreCase);
        }
        finally
        {
            try { Directory.Delete(outDir, recursive: true); } catch { }
        }
    }

    [Fact]
    public void Cli_supports_datum_alignment_fill_all_holes_export_sections_and_html_report()
    {
        string cube = Path.Combine(RepoRoot(), "fixtures", "cube_10.stl");
        string outDir = Path.Combine(Path.GetTempPath(), $"meshsmith-w1-all-{Guid.NewGuid():N}");
        string secDir = Path.Combine(outDir, "sections");
        string reportPath = Path.Combine(outDir, "report.html");
        string stepOut = Path.Combine(outDir, "cube_datum.step");
        Directory.CreateDirectory(outDir);

        try
        {
            var run = RunCli("convert", cube, "-o", stepOut,
                "--no-iges", "--no-verify",
                "--align-mode", "datum",
                "--fill-all-holes",
                "--export-sections", secDir,
                "--html-report", reportPath,
                "--quiet");

            Assert.Equal(0, run.Exit);
            Assert.True(File.Exists(stepOut));
            Assert.Contains("step_schema=AP242DIS", run.Stdout, StringComparison.Ordinal);
            Assert.Contains("alignment=", run.Stdout, StringComparison.Ordinal);
            Assert.Contains("sections=", run.Stdout, StringComparison.Ordinal);
            Assert.Contains("html_report=", run.Stdout, StringComparison.Ordinal);

            // 6 section files (XY/XZ/YZ × DXF/SVG) written to secDir.
            Assert.True(Directory.Exists(secDir));
            var dxfFiles = Directory.GetFiles(secDir, "*.dxf");
            var svgFiles = Directory.GetFiles(secDir, "*.svg");
            Assert.Equal(3, dxfFiles.Length);
            Assert.Equal(3, svgFiles.Length);

            // Standalone offline HTML report written to reportPath with zero external URLs.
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

    [Fact]
    public void Cli_creates_missing_parent_directories_for_step_iges_and_faces_outputs()
    {
        string cube = Path.Combine(RepoRoot(), "fixtures", "cube_10.stl");
        string rootDir = Path.Combine(Path.GetTempPath(), $"meshsmith-w1-nested-{Guid.NewGuid():N}");
        string stepOut = Path.Combine(rootDir, "does_not_exist_yet", "nested_step", "out.step");
        string igesOut = Path.Combine(rootDir, "does_not_exist_yet", "nested_iges", "out.igs");
        string facesOut = Path.Combine(rootDir, "does_not_exist_yet", "nested_faces", "faces.json");

        try
        {
            Assert.False(Directory.Exists(rootDir));

            var run = RunCli("convert", cube,
                "-o", stepOut,
                "--iges", igesOut,
                "--faces", facesOut,
                "--no-verify",
                "--quiet");

            Assert.Equal(0, run.Exit);
            Assert.True(File.Exists(stepOut));
            Assert.True(File.Exists(igesOut));
            Assert.True(File.Exists(facesOut));
            Assert.True(new FileInfo(stepOut).Length > 0);
            Assert.True(new FileInfo(igesOut).Length > 0);
            Assert.True(new FileInfo(facesOut).Length > 0);

            // Passing an existing directory as -o must fail cleanly (exit 1 + error:) instead of an unhandled CLR exception.
            var dirErr = RunCli("convert", cube, "-o", rootDir, "--no-iges", "--no-verify", "--quiet");
            Assert.Equal(1, dirErr.Exit);
            Assert.Contains("error:", dirErr.Stderr, StringComparison.Ordinal);
        }
        finally
        {
            try { Directory.Delete(rootDir, recursive: true); } catch { }
        }
    }

    [Fact]
    public void Cli_strict_solid_exits_5_on_open_box_with_and_without_verification()
    {
        string work = Path.Combine(Path.GetTempPath(), $"meshsmith-w1-strict-box-{Guid.NewGuid():N}");
        Directory.CreateDirectory(work);
        try
        {
            string openBoxPath = Path.Combine(work, "open_box_10.stl");
            // 10-triangle open box (top face missing -> 4 free edges)
            File.WriteAllText(openBoxPath, """
                solid openbox
                  facet normal 0 0 -1
                    outer loop
                      vertex 0 0 0
                      vertex 10 10 0
                      vertex 10 0 0
                    endloop
                  endfacet
                  facet normal 0 0 -1
                    outer loop
                      vertex 0 0 0
                      vertex 0 10 0
                      vertex 10 10 0
                    endloop
                  endfacet
                  facet normal 0 -1 0
                    outer loop
                      vertex 0 0 0
                      vertex 10 0 0
                      vertex 10 0 10
                    endloop
                  endfacet
                  facet normal 0 -1 0
                    outer loop
                      vertex 0 0 0
                      vertex 10 0 10
                      vertex 0 0 10
                    endloop
                  endfacet
                  facet normal 1 0 0
                    outer loop
                      vertex 10 0 0
                      vertex 10 10 0
                      vertex 10 10 10
                    endloop
                  endfacet
                  facet normal 1 0 0
                    outer loop
                      vertex 10 0 0
                      vertex 10 10 10
                      vertex 10 0 10
                    endloop
                  endfacet
                  facet normal 0 1 0
                    outer loop
                      vertex 10 10 0
                      vertex 0 10 0
                      vertex 0 10 10
                    endloop
                  endfacet
                  facet normal 0 1 0
                    outer loop
                      vertex 10 10 0
                      vertex 0 10 10
                      vertex 10 10 10
                    endloop
                  endfacet
                  facet normal -1 0 0
                    outer loop
                      vertex 0 10 0
                      vertex 0 0 0
                      vertex 0 0 10
                    endloop
                  endfacet
                  facet normal -1 0 0
                    outer loop
                      vertex 0 10 0
                      vertex 0 0 10
                      vertex 0 10 10
                    endloop
                  endfacet
                endsolid openbox
                """);

            var withVerify = RunCli("convert", openBoxPath,
                "-o", Path.Combine(work, "v.step"),
                "--no-repair", "--no-iges", "--strict-solid", "--quiet");
            Assert.Equal(5, withVerify.Exit);
            Assert.Contains("accepted=False", withVerify.Stdout, StringComparison.Ordinal);

            var noVerify = RunCli("convert", openBoxPath,
                "-o", Path.Combine(work, "nv.step"),
                "--no-repair", "--no-iges", "--no-verify", "--strict-solid", "--quiet");
            Assert.Equal(5, noVerify.Exit);
            Assert.Contains("accepted=False", noVerify.Stdout, StringComparison.Ordinal);
        }
        finally
        {
            try { Directory.Delete(work, recursive: true); } catch { }
        }
    }

    private static double ParseVolume(string stdout)
    {
        var match = Regex.Match(stdout, @"volume=([0-9]+\.[0-9]+)");
        Assert.True(match.Success, $"No volume= found in CLI stdout:\n{stdout}");
        return double.Parse(match.Groups[1].Value, CultureInfo.InvariantCulture);
    }
}
