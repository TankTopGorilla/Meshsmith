using System.Reflection.Metadata;
using System.Reflection.PortableExecutable;
using System.Xml.Linq;

namespace Meshsmith.Desktop.Tests;

/// <summary>Strict metadata &amp; source invariants for <c>Meshsmith.Desktop</c>:
/// zero <c>Occt.NET*</c>, zero <c>System.Net*</c>, zero WPF / Windows-only desktop framework
/// references, and zero direct in-process OCCT kernel calls.</summary>
public sealed class DesktopAssemblyAuditTests
{
    [Fact]
    public void Meshsmith_Desktop_assembly_has_zero_OcctNet_SystemNet_Wpf_or_direct_NetOcc_references()
    {
        string desktopDll = Path.Combine(AppContext.BaseDirectory, "Meshsmith.Desktop.dll");
        Assert.True(File.Exists(desktopDll), $"Meshsmith.Desktop.dll not found beside tests: {desktopDll}");

        var offenders = new List<string>();
        int assemblyRefsSeen = 0;

        using var stream = File.OpenRead(desktopDll);
        using var pe = new PEReader(stream);
        Assert.True(pe.PEHeaders.CorHeader is not null, "Meshsmith.Desktop.dll is missing a CLR header.");

        var metadata = pe.GetMetadataReader();

        foreach (var handle in metadata.AssemblyReferences)
        {
            var reference = metadata.GetAssemblyReference(handle);
            string name = metadata.GetString(reference.Name);
            assemblyRefsSeen++;

            if (IsForbiddenAssembly(name))
                offenders.Add($"assembly reference '{name}'");
        }

        foreach (var handle in metadata.TypeReferences)
        {
            var reference = metadata.GetTypeReference(handle);
            if (reference.Namespace.IsNil) continue;

            string ns = metadata.GetString(reference.Namespace);
            string typeName = metadata.GetString(reference.Name);
            if (IsForbiddenNamespace(ns))
                offenders.Add($"type '{ns}.{typeName}'");
        }

        Assert.True(
            assemblyRefsSeen > 10,
            $"Metadata walk saw only {assemblyRefsSeen} assembly references — audit may be vacuous.");

        Assert.True(
            offenders.Count == 0,
            "Meshsmith.Desktop.dll contains forbidden references: " + string.Join(", ", offenders));
    }

    [Fact]
    public void Meshsmith_Desktop_source_files_have_zero_SystemNet_OcctNet_or_Wpf_references()
    {
        string repoRoot = FindRepoRoot();
        string desktopSrcDir = Path.Combine(repoRoot, "src", "Meshsmith.Desktop");
        Assert.True(Directory.Exists(desktopSrcDir), $"Source directory not found: {desktopSrcDir}");

        var offenders = new List<string>();
        int filesScanned = 0;

        foreach (string file in Directory.EnumerateFiles(desktopSrcDir, "*.*", SearchOption.AllDirectories))
        {
            string rel = Path.GetRelativePath(repoRoot, file).Replace('\\', '/');
            if (rel.Contains("/bin/", StringComparison.OrdinalIgnoreCase) ||
                rel.Contains("/obj/", StringComparison.OrdinalIgnoreCase))
                continue;

            string ext = Path.GetExtension(file);
            if (!ext.Equals(".cs", StringComparison.OrdinalIgnoreCase) &&
                !ext.Equals(".axaml", StringComparison.OrdinalIgnoreCase))
                continue;

            filesScanned++;
            string content = File.ReadAllText(file);

            if (content.Contains("System.Net", StringComparison.OrdinalIgnoreCase))
                offenders.Add($"{rel}: contains 'System.Net'");
            if (content.Contains("Occt.NET", StringComparison.OrdinalIgnoreCase))
                offenders.Add($"{rel}: contains 'Occt.NET'");
            if (content.Contains("PresentationFramework", StringComparison.OrdinalIgnoreCase) ||
                content.Contains("PresentationCore", StringComparison.OrdinalIgnoreCase) ||
                content.Contains("WindowsBase", StringComparison.OrdinalIgnoreCase) ||
                content.Contains("System.Windows.Controls", StringComparison.OrdinalIgnoreCase) ||
                content.Contains("System.Windows.Media", StringComparison.OrdinalIgnoreCase) ||
                content.Contains("Microsoft.Win32", StringComparison.OrdinalIgnoreCase))
                offenders.Add($"{rel}: contains WPF / Windows-only reference");
        }

        Assert.True(filesScanned >= 15, $"Expected >= 15 Desktop source files scanned, got {filesScanned}");
        Assert.True(offenders.Count == 0, "Forbidden source references found: " + string.Join("; ", offenders));
    }

    [Fact]
    public void Meshsmith_Desktop_csproj_targets_pure_cross_platform_net80()
    {
        string repoRoot = FindRepoRoot();
        string csprojPath = Path.Combine(repoRoot, "src", "Meshsmith.Desktop", "Meshsmith.Desktop.csproj");
        Assert.True(File.Exists(csprojPath));

        var doc = XDocument.Load(csprojPath);
        string tfm = doc.Descendants("TargetFramework").FirstOrDefault()?.Value.Trim() ?? "";
        Assert.Equal("net8.0", tfm);

        Assert.DoesNotContain(doc.Descendants("UseWPF"), e => e.Value.Equals("true", StringComparison.OrdinalIgnoreCase));
        Assert.DoesNotContain(doc.Descendants(), e =>
            e.Value.Contains("net8.0-windows", StringComparison.OrdinalIgnoreCase) ||
            e.Attributes().Any(a => a.Value.Contains("Occt.NET", StringComparison.OrdinalIgnoreCase)));
    }

    private static bool IsForbiddenAssembly(string name) =>
        name.StartsWith("System.Net", StringComparison.OrdinalIgnoreCase) ||
        name.Contains("Occt.NET", StringComparison.OrdinalIgnoreCase) ||
        name.Equals("NetOcc", StringComparison.OrdinalIgnoreCase) ||
        name.Equals("PresentationFramework", StringComparison.OrdinalIgnoreCase) ||
        name.Equals("PresentationCore", StringComparison.OrdinalIgnoreCase) ||
        name.Equals("WindowsBase", StringComparison.OrdinalIgnoreCase) ||
        name.StartsWith("System.Windows.Forms", StringComparison.OrdinalIgnoreCase);

    private static bool IsForbiddenNamespace(string ns) =>
        ns.StartsWith("System.Net", StringComparison.OrdinalIgnoreCase) ||
        ns.Contains("Occt.NET", StringComparison.OrdinalIgnoreCase) ||
        ns.Equals("Occt", StringComparison.OrdinalIgnoreCase) ||
        ns.StartsWith("Occt.", StringComparison.OrdinalIgnoreCase) ||
        ns.Equals("OCC", StringComparison.OrdinalIgnoreCase) ||
        ns.StartsWith("OCC.", StringComparison.OrdinalIgnoreCase) ||
        ns.StartsWith("System.Windows.Controls", StringComparison.OrdinalIgnoreCase) ||
        ns.StartsWith("System.Windows.Media", StringComparison.OrdinalIgnoreCase) ||
        ns.StartsWith("System.Windows.Forms", StringComparison.OrdinalIgnoreCase);

    private static string FindRepoRoot()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null && !File.Exists(Path.Combine(dir.FullName, "Meshsmith.slnx")))
            dir = dir.Parent;
        Assert.NotNull(dir);
        return dir!.FullName;
    }
}
