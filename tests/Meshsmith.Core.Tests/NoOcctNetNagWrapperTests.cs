using System.Reflection.Metadata;
using System.Reflection.PortableExecutable;
using System.Text.RegularExpressions;
using System.Xml.Linq;

namespace Meshsmith.Core.Tests;

/// <summary>
/// Build-time guard guaranteeing that Meshsmith never re-introduces the <c>Occt.NET</c> nag-screen
/// wrapper (neither in compiled assembly metadata across Core, Cli, Worker, and App nor in any
/// <c>.csproj</c> or central MSBuild file). Meshsmith uses Open CASCADE 8.0.1 via <c>NetOcc</c>
/// exclusively.
/// </summary>
public sealed class NoOcctNetNagWrapperTests
{
    [Fact]
    public void Shipped_assemblies_have_zero_OcctNet_metadata_references()
    {
        var offenders = new List<string>();
        int referencesSeen = 0;
        int assembliesScanned = 0;

        // 1. Meshsmith.Core.dll is always required beside the test assembly.
        string coreDll = Path.Combine(AppContext.BaseDirectory, "Meshsmith.Core.dll");
        Assert.True(File.Exists(coreDll), $"Meshsmith.Core.dll is not beside the tests: {coreDll}");
        referencesSeen += ScanAssemblyMetadata(coreDll, offenders);
        assembliesScanned++;

        // 2. Locate sibling executables/libraries when running inside the repository layout.
        string? repoRoot = TryFindRepoRoot();
        string config = CliTestLocator.Configuration();

        if (repoRoot is not null)
        {
            foreach (string project in new[] { "Meshsmith.Cli", "Meshsmith.Worker", "Meshsmith.Mcp" })
            {
                string? dllPath = ResolveBuiltAssembly(repoRoot, project, "net8.0", config);
                Assert.True(
                    dllPath is not null && File.Exists(dllPath),
                    $"{project}.dll not found beside tests or under src/{project}/bin/{config}/net8.0/ — build the headless projects first.");

                referencesSeen += ScanAssemblyMetadata(dllPath!, offenders);
                assembliesScanned++;
            }

            string? desktopDll = ResolveBuiltAssembly(repoRoot, "Meshsmith.Desktop", "net8.0", config);
            if (desktopDll is not null && File.Exists(desktopDll))
            {
                referencesSeen += ScanAssemblyMetadata(desktopDll, offenders);
                assembliesScanned++;
            }

            if (OperatingSystem.IsWindows())
            {
                string? appDll = ResolveBuiltAssembly(repoRoot, "Meshsmith.App", "net8.0-windows", config);
                if (appDll is not null && File.Exists(appDll))
                {
                    referencesSeen += ScanAssemblyMetadata(appDll, offenders);
                    assembliesScanned++;
                }
            }
        }
        else
        {
            // Outside repo layout (e.g. copied bundle): still scan Cli/Worker/Mcp/Desktop/App if beside tests.
            foreach (string dllName in new[] { "Meshsmith.Cli.dll", "Meshsmith.Worker.dll", "Meshsmith.Mcp.dll", "Meshsmith.Desktop.dll", "Meshsmith.App.dll" })
            {
                string candidate = Path.Combine(AppContext.BaseDirectory, dllName);
                if (File.Exists(candidate))
                {
                    referencesSeen += ScanAssemblyMetadata(candidate, offenders);
                    assembliesScanned++;
                }
            }
        }

        Assert.True(
            offenders.Count == 0,
            "A Meshsmith assembly references forbidden Occt.NET wrapper: " + string.Join(", ", offenders));

        // Guard against a vacuous walk: Core + Cli + Worker + Mcp carry dozens of assembly references.
        Assert.True(
            referencesSeen > 10,
            $"The metadata walk saw only {referencesSeen} assembly references across {assembliesScanned} assemblies — check binary paths.");

        if (repoRoot is not null)
        {
            Assert.True(
                assembliesScanned >= 4,
                $"Expected at least 4 scanned assemblies (Core, Cli, Worker, Mcp) in repo layout, scanned {assembliesScanned}.");
        }
    }

    [Fact]
    public void Meshsmith_Mcp_has_zero_SystemNet_and_zero_OcctNet_references()
    {
        string repoRoot = CliTestLocator.RepoRoot();
        string config = CliTestLocator.Configuration();

        // 1. Source-level guard across src/Meshsmith.Mcp ensuring zero System.Net and zero Occt.NET tokens.
        string mcpSrcDir = Path.Combine(repoRoot, "src", "Meshsmith.Mcp");
        Assert.True(Directory.Exists(mcpSrcDir), $"Missing MCP source directory: {mcpSrcDir}");

        var netRegex = new Regex(@"\bSystem\.Net\b", RegexOptions.CultureInvariant);
        int sourceFilesScanned = 0;
        foreach (string csFile in Directory.EnumerateFiles(mcpSrcDir, "*.cs", SearchOption.AllDirectories))
        {
            string rel = Path.GetRelativePath(repoRoot, csFile).Replace('\\', '/');
            if (rel.Contains("/bin/", StringComparison.OrdinalIgnoreCase)
                || rel.Contains("/obj/", StringComparison.OrdinalIgnoreCase))
                continue;

            sourceFilesScanned++;
            string content = File.ReadAllText(csFile);
            Assert.False(netRegex.IsMatch(content), $"Meshsmith.Mcp source file '{rel}' must not reference System.Net.");
            Assert.DoesNotContain("Occt.NET", content, StringComparison.OrdinalIgnoreCase);
        }
        Assert.True(sourceFilesScanned >= 3, $"Expected at least 3 C# files in src/Meshsmith.Mcp, scanned {sourceFilesScanned}.");

        // 2. Binary PEReader metadata audit on Meshsmith.Mcp.dll.
        string? mcpDll = ResolveBuiltAssembly(repoRoot, "Meshsmith.Mcp", "net8.0", config);
        Assert.True(
            mcpDll is not null && File.Exists(mcpDll),
            $"Meshsmith.Mcp.dll not found under src/Meshsmith.Mcp/bin/{config}/net8.0/ — build Meshsmith.Mcp first.");

        var occtOffenders = new List<string>();
        var netOffenders = new List<string>();
        int referencesSeen = ScanAssemblyMetadata(mcpDll!, occtOffenders, checkNoSystemNet: true, netOffenders);

        Assert.True(
            occtOffenders.Count == 0,
            "Meshsmith.Mcp.dll references forbidden Occt.NET wrapper: " + string.Join(", ", occtOffenders));
        Assert.True(
            netOffenders.Count == 0,
            "Meshsmith.Mcp.dll must be strictly offline with zero System.Net references: " + string.Join(", ", netOffenders));
        Assert.True(
            referencesSeen > 3,
            $"Expected >3 assembly references in Meshsmith.Mcp.dll, saw only {referencesSeen}.");
    }

    [Fact]
    public void Project_files_have_zero_OcctNet_package_or_assembly_references()
    {
        string repoRoot = CliTestLocator.RepoRoot();
        var offenders = new List<string>();
        int csprojScanned = 0;

        string[] roots =
        [
            Path.Combine(repoRoot, "src"),
            Path.Combine(repoRoot, "tests")
        ];

        foreach (string searchRoot in roots)
        {
            if (!Directory.Exists(searchRoot)) continue;

            foreach (string csproj in Directory.EnumerateFiles(searchRoot, "*.csproj", SearchOption.AllDirectories))
            {
                string rel = Path.GetRelativePath(repoRoot, csproj).Replace('\\', '/');
                if (rel.Contains("/bin/", StringComparison.OrdinalIgnoreCase)
                    || rel.Contains("/obj/", StringComparison.OrdinalIgnoreCase))
                    continue;

                csprojScanned++;
                ScanProjectXml(csproj, rel, offenders);
            }
        }

        foreach (string central in new[] { "Directory.Build.props", "Directory.Build.targets" })
        {
            string full = Path.Combine(repoRoot, central);
            if (File.Exists(full))
                ScanProjectXml(full, central, offenders);
        }

        Assert.True(
            csprojScanned >= 6,
            $"Expected at least 6 .csproj files under src/ and tests/, scanned only {csprojScanned}.");

        Assert.True(
            offenders.Count == 0,
            "Forbidden Occt.NET reference found in MSBuild project files: " + string.Join(", ", offenders));
    }

    [Fact]
    public void Windows_ci_workflow_exists_uses_lf_only_and_guards_against_OcctNet()
    {
        string repoRoot = CliTestLocator.RepoRoot();
        string relPath = ".github/workflows/build-windows.yml";
        string fullPath = Path.Combine(repoRoot, relPath.Replace('/', Path.DirectorySeparatorChar));

        Assert.True(File.Exists(fullPath), $"Missing Windows CI workflow: {relPath}");

        byte[] bytes = File.ReadAllBytes(fullPath);
        Assert.True(bytes.Length > 0, $"Empty Windows CI workflow: {relPath}");
        Assert.True(
            Array.IndexOf(bytes, (byte)'\r') < 0,
            $"CRLF (\\r) detected in {relPath}; GitHub Actions workflows must use LF-only line endings.");

        string workflow = System.Text.Encoding.UTF8.GetString(bytes);
        Assert.Contains("runs-on: windows-latest", workflow, StringComparison.Ordinal);
        Assert.Contains("8.0.x", workflow, StringComparison.Ordinal);
        Assert.Contains("Meshsmith.slnx", workflow, StringComparison.Ordinal);
        Assert.Contains("Meshsmith.Core.Tests.csproj", workflow, StringComparison.Ordinal);
        Assert.Contains("Meshsmith.App.Tests.csproj", workflow, StringComparison.Ordinal);
        Assert.Contains("Meshsmith.App.csproj", workflow, StringComparison.Ordinal);
        Assert.Contains("Meshsmith.App.exe", workflow, StringComparison.Ordinal);
        Assert.Contains("Meshsmith.Worker.exe", workflow, StringComparison.Ordinal);
        Assert.Contains("Meshsmith.Core.dll", workflow, StringComparison.Ordinal);
        Assert.Contains("NetOcc.dll", workflow, StringComparison.Ordinal);
        Assert.Contains("Occt.NET", workflow, StringComparison.OrdinalIgnoreCase);
    }

    private static int ScanAssemblyMetadata(
        string assemblyPath,
        List<string> offenders,
        bool checkNoSystemNet = false,
        List<string>? netOffenders = null)
    {
        int referencesSeen = 0;
        string fileName = Path.GetFileName(assemblyPath);

        using FileStream stream = File.OpenRead(assemblyPath);
        using var pe = new PEReader(stream);

        Assert.True(
            pe.PEHeaders.CorHeader is not null,
            $"Assembly '{assemblyPath}' is missing a CLR header (not a managed assembly).");

        MetadataReader metadata = pe.GetMetadataReader();

        foreach (AssemblyReferenceHandle handle in metadata.AssemblyReferences)
        {
            AssemblyReference reference = metadata.GetAssemblyReference(handle);
            string referenced = metadata.GetString(reference.Name);
            referencesSeen++;

            if (IsForbiddenOcctNetName(referenced))
                offenders.Add($"{fileName}: assembly reference '{referenced}'");
            if (checkNoSystemNet && referenced.StartsWith("System.Net", StringComparison.Ordinal))
                netOffenders?.Add($"{fileName}: assembly reference '{referenced}'");
        }

        foreach (TypeReferenceHandle handle in metadata.TypeReferences)
        {
            TypeReference reference = metadata.GetTypeReference(handle);
            if (reference.Namespace.IsNil) continue;

            string ns = metadata.GetString(reference.Namespace);
            if (IsForbiddenOcctNetNamespace(ns))
                offenders.Add($"{fileName}: type '{ns}.{metadata.GetString(reference.Name)}'");
            if (checkNoSystemNet && ns.StartsWith("System.Net", StringComparison.Ordinal))
                netOffenders?.Add($"{fileName}: type '{ns}.{metadata.GetString(reference.Name)}'");
        }

        return referencesSeen;
    }

    private static void ScanProjectXml(string fullPath, string relativePath, List<string> offenders)
    {
        XDocument doc = XDocument.Load(fullPath);

        foreach (XElement elem in doc.Descendants())
        {
            string local = elem.Name.LocalName;
            if (!local.Equals("PackageReference", StringComparison.OrdinalIgnoreCase)
                && !local.Equals("Reference", StringComparison.OrdinalIgnoreCase))
                continue;

            foreach (string attrName in new[] { "Include", "Update" })
            {
                string? val = elem.Attributes()
                    .FirstOrDefault(a => a.Name.LocalName.Equals(attrName, StringComparison.OrdinalIgnoreCase))
                    ?.Value;

                if (!string.IsNullOrWhiteSpace(val) && IsForbiddenOcctNetName(val))
                    offenders.Add($"{relativePath}: <{local} {attrName}=\"{val}\" />");
            }
        }
    }

    private static bool IsForbiddenOcctNetName(string value) =>
        value.Contains("Occt.NET", StringComparison.OrdinalIgnoreCase);

    private static bool IsForbiddenOcctNetNamespace(string ns) =>
        ns.Contains("Occt.NET", StringComparison.OrdinalIgnoreCase)
        || ns.Equals("Occt", StringComparison.OrdinalIgnoreCase)
        || ns.StartsWith("Occt.", StringComparison.OrdinalIgnoreCase);

    private static string? TryFindRepoRoot()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null && !File.Exists(Path.Combine(dir.FullName, "Meshsmith.slnx")))
            dir = dir.Parent;
        return dir?.FullName;
    }

    private static string? ResolveBuiltAssembly(string repoRoot, string projectDir, string tfm, string config)
    {
        string dllName = $"{projectDir}.dll";

        string besideTest = Path.Combine(AppContext.BaseDirectory, dllName);
        if (File.Exists(besideTest))
            return besideTest;

        string projectBin = Path.Combine(repoRoot, "src", projectDir, "bin", config, tfm);
        string direct = Path.Combine(projectBin, dllName);
        if (File.Exists(direct))
            return direct;

        string ridSub = Path.Combine(projectBin, NativeLoader.CurrentRuntimeId, dllName);
        if (File.Exists(ridSub))
            return ridSub;

        if (Directory.Exists(projectBin))
        {
            string? subMatch = Directory
                .EnumerateFiles(projectBin, dllName, SearchOption.AllDirectories)
                .FirstOrDefault(p => !IsReferenceAssemblyPath(p));
            if (subMatch is not null)
                return subMatch;
        }

        // Fall back to any other configuration under src/<projectDir>/bin/<other>/<tfm> if present.
        string binRoot = Path.Combine(repoRoot, "src", projectDir, "bin");
        if (Directory.Exists(binRoot))
        {
            string tfmSegment = $"{Path.DirectorySeparatorChar}{tfm}{Path.DirectorySeparatorChar}";
            string? fallback = Directory
                .EnumerateFiles(binRoot, dllName, SearchOption.AllDirectories)
                .FirstOrDefault(p => p.Contains(tfmSegment, StringComparison.OrdinalIgnoreCase) && !IsReferenceAssemblyPath(p));
            if (fallback is not null)
                return fallback;
        }

        return null;
    }

    private static bool IsReferenceAssemblyPath(string path) =>
        path.Contains($"{Path.DirectorySeparatorChar}ref{Path.DirectorySeparatorChar}", StringComparison.OrdinalIgnoreCase)
        || path.Contains($"{Path.DirectorySeparatorChar}refint{Path.DirectorySeparatorChar}", StringComparison.OrdinalIgnoreCase);
}
