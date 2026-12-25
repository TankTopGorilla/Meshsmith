namespace Meshsmith.Core.Tests;

internal static class CliTestLocator
{
    public static string CliExecutableName =>
        OperatingSystem.IsWindows() ? "Meshsmith.Cli.exe" : "Meshsmith.Cli";

    public static string RepoRoot()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null && !File.Exists(Path.Combine(dir.FullName, "Meshsmith.slnx")))
            dir = dir.Parent;
        return dir?.FullName
            ?? throw new InvalidOperationException("Meshsmith.slnx not found above " + AppContext.BaseDirectory);
    }

    public static string Configuration()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory.TrimEnd(Path.DirectorySeparatorChar, Path.AltDirectorySeparatorChar));
        while (dir is not null)
        {
            if (dir.Parent is not null && dir.Parent.Name.Equals("bin", StringComparison.OrdinalIgnoreCase))
                return dir.Name;
            dir = dir.Parent;
        }
        return "Release";
    }

    public static string CliOutputDirectory()
    {
        string baseDir = Path.Combine(RepoRoot(), "src", "Meshsmith.Cli", "bin", Configuration(), "net8.0");
        if (File.Exists(Path.Combine(baseDir, CliExecutableName))) return baseDir;

        string ridSub = Path.Combine(baseDir, Meshsmith.Core.NativeLoader.CurrentRuntimeId);
        if (File.Exists(Path.Combine(ridSub, CliExecutableName))) return ridSub;

        return baseDir;
    }

    public static string CliExe()
    {
        string exe = Path.Combine(CliOutputDirectory(), CliExecutableName);
        Assert.True(File.Exists(exe), $"no CLI at {exe} - build Meshsmith.Cli first");
        return exe;
    }
}
