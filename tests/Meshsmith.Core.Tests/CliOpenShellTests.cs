using System.Diagnostics;
using Xunit;

namespace Meshsmith.Core.Tests;

/// <summary>
/// Pins Phase D Step 10: the CLI exposes --strict-solid, prints honest watertight/free_edges/
/// open_shell/accepted fields so callers never mistake an open shell for a solid, and drives exit
/// code from Accepted.
/// </summary>
public sealed class CliOpenShellTests
{
    [Fact]
    public void Usage_documents_the_strict_solid_flag()
    {
        string exe = CliExe();
        var run = RunRaw(exe);
        Assert.Equal(2, run.Exit);
        Assert.Contains("--strict-solid", run.Stderr, StringComparison.Ordinal);
    }

    [Fact]
    public void Convert_reports_watertight_and_open_shell_status_and_accepts_strict_solid()
    {
        string exe = CliExe();
        string stl = Path.Combine(RepoRoot(), "fixtures", "cube_10.stl");
        string work = Path.Combine(Path.GetTempPath(), $"meshsmith-cli-oshell-{Guid.NewGuid():N}");
        Directory.CreateDirectory(work);
        try
        {
            foreach (var extra in new[] { Array.Empty<string>(), new[] { "--strict-solid" } })
            {
                var args = new List<string> { "convert", stl, "-o", Path.Combine(work, "out.step"), "--quiet" };
                args.AddRange(extra);
                var run = RunRaw(exe, args.ToArray());
                Assert.Equal(0, run.Exit);
                Assert.Contains("watertight=True free_edges=0 open_shell=False accepted=True",
                                run.Stdout, StringComparison.Ordinal);
            }
        }
        finally
        {
            try { Directory.Delete(work, true); } catch (IOException) { }
        }
    }

    private sealed record CliRun(int Exit, string Stdout, string Stderr);

    private static CliRun RunRaw(string exe, params string[] args)
    {
        var start = new ProcessStartInfo(exe)
        {
            WorkingDirectory = Path.GetDirectoryName(exe)!,
            UseShellExecute = false,
            CreateNoWindow = true,
            RedirectStandardOutput = true,
            RedirectStandardError = true
        };
        foreach (string a in args) start.ArgumentList.Add(a);
        using var p = Process.Start(start) ?? throw new InvalidOperationException("no CLI process");
        var stderr = p.StandardError.ReadToEndAsync();
        string stdout = p.StandardOutput.ReadToEnd();
        p.WaitForExit(120_000);
        return new CliRun(p.ExitCode, stdout, stderr.GetAwaiter().GetResult());
    }

    private static string CliExe()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null && !File.Exists(Path.Combine(dir.FullName, "Meshsmith.slnx")))
            dir = dir.Parent;
        if (dir is null) throw new InvalidOperationException("Meshsmith.slnx not found");
        var config = new DirectoryInfo(AppContext.BaseDirectory).Parent!.Name;
        string exe = Path.Combine(dir.FullName, "src", "Meshsmith.Cli", "bin", config,
                                  "net8.0-windows7.0", "Meshsmith.Cli.exe");
        Assert.True(File.Exists(exe), $"no CLI at {exe}");
        return exe;
    }

    private static string RepoRoot()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null && !File.Exists(Path.Combine(dir.FullName, "Meshsmith.slnx")))
            dir = dir.Parent;
        return dir?.FullName ?? throw new InvalidOperationException("Meshsmith.slnx not found");
    }
}
