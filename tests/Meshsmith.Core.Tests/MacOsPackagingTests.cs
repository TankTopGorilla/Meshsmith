using System.Reflection.Metadata;
using System.Reflection.PortableExecutable;
using Xunit;

namespace Meshsmith.Core.Tests;

public sealed class MacOsPackagingTests
{
    private static readonly string[] MacOsShellScripts =
    [
        "scripts/macos/build-quadremesh.sh",
        "scripts/macos/build-assimp.sh",
        "scripts/macos/package.sh"
    ];

    private const string MacOsWorkflowPath = ".github/workflows/build-macos.yml";
    private const string MacOsPublishScriptPath = "scripts/macos/publish-macos.ps1";

    [Fact]
    public void MacOs_shell_scripts_and_workflow_exist_and_use_lf_line_endings_only()
    {
        string repoRoot = CliTestLocator.RepoRoot();

        foreach (string relPath in MacOsShellScripts.Append(MacOsWorkflowPath))
        {
            string fullPath = Path.Combine(repoRoot, relPath.Replace('/', Path.DirectorySeparatorChar));
            Assert.True(File.Exists(fullPath), $"Missing macOS packaging file: {relPath}");

            byte[] bytes = File.ReadAllBytes(fullPath);
            Assert.True(bytes.Length > 0, $"Empty macOS packaging file: {relPath}");
            Assert.True(Array.IndexOf(bytes, (byte)'\r') < 0,
                $"CRLF (\\r) detected in {relPath}; macOS shell/YAML files must use LF-only line endings.");
        }

        foreach (string relScript in MacOsShellScripts)
        {
            string text = File.ReadAllText(Path.Combine(repoRoot, relScript.Replace('/', Path.DirectorySeparatorChar)));
            Assert.StartsWith("#!/usr/bin/env bash\n", text, StringComparison.Ordinal);
            Assert.Contains("set -euo pipefail", text, StringComparison.Ordinal);
        }

        string ps1Path = Path.Combine(repoRoot, MacOsPublishScriptPath.Replace('/', Path.DirectorySeparatorChar));
        Assert.True(File.Exists(ps1Path), $"Missing Windows cross-publish helper: {MacOsPublishScriptPath}");
        byte[] ps1Bytes = File.ReadAllBytes(ps1Path);
        Assert.True(Array.TrueForAll(ps1Bytes, b => b < 0x80),
            $"{MacOsPublishScriptPath} must be pure ASCII for Windows PowerShell 5.1 compatibility.");
    }

    [Fact]
    public void Directory_build_props_and_macos_workflow_target_osx_arm64_honestly()
    {
        string repoRoot = CliTestLocator.RepoRoot();

        string props = File.ReadAllText(Path.Combine(repoRoot, "Directory.Build.props"));
        Assert.Contains("IsOSPlatform('OSX')", props, StringComparison.Ordinal);
        Assert.Contains("osx-arm64", props, StringComparison.Ordinal);
        Assert.DoesNotContain("osx-x64", props, StringComparison.Ordinal);

        string workflow = File.ReadAllText(Path.Combine(repoRoot, MacOsWorkflowPath.Replace('/', Path.DirectorySeparatorChar)));
        Assert.Contains("runs-on: macos-latest", workflow, StringComparison.Ordinal);
        Assert.Contains("osx-arm64", workflow, StringComparison.Ordinal);
        Assert.Contains("scripts/macos/build-quadremesh.sh", workflow, StringComparison.Ordinal);
        Assert.Contains("scripts/macos/build-assimp.sh", workflow, StringComparison.Ordinal);
        Assert.Contains("scripts/macos/package.sh", workflow, StringComparison.Ordinal);
        Assert.Contains("tests/Meshsmith.Core.Tests/Meshsmith.Core.Tests.csproj", workflow, StringComparison.Ordinal);
        Assert.Contains("otool -L", workflow, StringComparison.Ordinal);
        Assert.Contains("fixtures/cylinder_r20_h30.stl", workflow, StringComparison.Ordinal);
        Assert.Contains("probe", workflow, StringComparison.Ordinal);
        Assert.DoesNotContain("Meshsmith.App.csproj", workflow, StringComparison.Ordinal);
    }

    [Fact]
    public void MacOs_native_build_and_packaging_scripts_pin_arm64_and_required_artifacts()
    {
        string repoRoot = CliTestLocator.RepoRoot();

        string quadScript = File.ReadAllText(Path.Combine(repoRoot, "scripts", "macos", "build-quadremesh.sh"));
        Assert.Contains("wjakob/instant-meshes", quadScript, StringComparison.Ordinal);
        Assert.Contains("-DCMAKE_OSX_ARCHITECTURES=arm64", quadScript, StringComparison.Ordinal);
        Assert.Contains("-DCMAKE_POLICY_VERSION_MINIMUM=3.5", quadScript, StringComparison.Ordinal);
        Assert.Contains("native/quadremesh/osx-arm64", quadScript, StringComparison.Ordinal);

        string assimpScript = File.ReadAllText(Path.Combine(repoRoot, "scripts", "macos", "build-assimp.sh"));
        Assert.Contains("v4.1.0", assimpScript, StringComparison.Ordinal);
        Assert.Contains("-DASSIMP_BUILD_ALL_IMPORTERS_BY_DEFAULT=OFF", assimpScript, StringComparison.Ordinal);
        Assert.Contains("-DASSIMP_BUILD_FBX_IMPORTER=ON", assimpScript, StringComparison.Ordinal);
        Assert.Contains("-DASSIMP_BUILD_ZLIB=ON", assimpScript, StringComparison.Ordinal);
        Assert.Contains("-DCMAKE_OSX_ARCHITECTURES=arm64", assimpScript, StringComparison.Ordinal);
        Assert.Contains("-DCMAKE_POLICY_VERSION_MINIMUM=3.5", assimpScript, StringComparison.Ordinal);
        Assert.Contains("native/assimp/osx-arm64", assimpScript, StringComparison.Ordinal);
        Assert.Contains("install_name_tool", assimpScript, StringComparison.Ordinal);

        string pkgScript = File.ReadAllText(Path.Combine(repoRoot, "scripts", "macos", "package.sh"));
        Assert.Contains("-r osx-arm64", pkgScript, StringComparison.Ordinal);
        Assert.Contains("--no-self-contained", pkgScript, StringComparison.Ordinal);
        Assert.Contains("Meshsmith.Cli", pkgScript, StringComparison.Ordinal);
        Assert.Contains("Meshsmith.Worker", pkgScript, StringComparison.Ordinal);
        Assert.Contains("THIRD-PARTY-NOTICES.txt", pkgScript, StringComparison.Ordinal);
        Assert.Contains("README-macos.txt", pkgScript, StringComparison.Ordinal);
        Assert.Contains("xattr -dr com.apple.quarantine", pkgScript, StringComparison.Ordinal);
        Assert.Contains(".tar.gz", pkgScript, StringComparison.Ordinal);
        Assert.Contains(".sha256", pkgScript, StringComparison.Ordinal);
    }

    [Fact]
    public void Shipped_headless_assemblies_are_neutral_il_without_required32bit_or_system_net()
    {
        string repoRoot = CliTestLocator.RepoRoot();
        string config = CliTestLocator.Configuration();

        (string Name, string Path)[] assemblies =
        [
            ("Meshsmith.Core.dll", Path.Combine(AppContext.BaseDirectory, "Meshsmith.Core.dll")),
            ("Meshsmith.Cli.dll", ResolveBuiltAssembly(repoRoot, "Meshsmith.Cli", "Meshsmith.Cli.dll", config)),
            ("Meshsmith.Worker.dll", ResolveBuiltAssembly(repoRoot, "Meshsmith.Worker", "Meshsmith.Worker.dll", config))
        ];

        var offenders = new List<string>();
        int referencesSeen = 0;

        foreach (var (name, path) in assemblies)
        {
            Assert.True(File.Exists(path), $"{name} not found at {path} - build the headless projects first.");

            using var stream = File.OpenRead(path);
            using var pe = new PEReader(stream);

            var corHeader = pe.PEHeaders.CorHeader;
            Assert.True(corHeader is not null, $"{name} is missing a CLR header (not a managed assembly).");

            var machine = pe.PEHeaders.CoffHeader.Machine;
            Assert.Equal(Machine.I386, machine);
            Assert.NotEqual(Machine.Amd64, machine);

            var flags = corHeader!.Flags;
            Assert.True((flags & CorFlags.ILOnly) != 0, $"{name} must be ILOnly.");
            Assert.True((flags & CorFlags.Requires32Bit) == 0, $"{name} must not set Requires32Bit.");

            var metadata = pe.GetMetadataReader();

            foreach (var handle in metadata.AssemblyReferences)
            {
                var reference = metadata.GetAssemblyReference(handle);
                string referenced = metadata.GetString(reference.Name);
                referencesSeen++;
                if (referenced.StartsWith("System.Net", StringComparison.Ordinal))
                    offenders.Add($"{name}: assembly reference {referenced}");
            }

            foreach (var handle in metadata.TypeReferences)
            {
                var reference = metadata.GetTypeReference(handle);
                if (reference.Namespace.IsNil) continue;

                string ns = metadata.GetString(reference.Namespace);
                if (ns.StartsWith("System.Net", StringComparison.Ordinal))
                    offenders.Add($"{name}: type {ns}.{metadata.GetString(reference.Name)}");
            }
        }

        Assert.True(offenders.Count == 0,
            "Shipped headless assemblies must not reference System.Net: " + string.Join(", ", offenders));
        Assert.True(referencesSeen > 10,
            $"Expected >10 assembly references across Core+Cli+Worker, saw only {referencesSeen}.");
    }

    private static string ResolveBuiltAssembly(string repoRoot, string projectDir, string dllName, string config)
    {
        string besideTest = Path.Combine(AppContext.BaseDirectory, dllName);
        if (File.Exists(besideTest)) return besideTest;

        string projectBin = Path.Combine(repoRoot, "src", projectDir, "bin", config, "net8.0");
        string ridAgnostic = Path.Combine(projectBin, dllName);
        if (File.Exists(ridAgnostic)) return ridAgnostic;

        string hostRid = Path.Combine(projectBin, NativeLoader.CurrentRuntimeId, dllName);
        if (File.Exists(hostRid)) return hostRid;

        string osxRid = Path.Combine(projectBin, "osx-arm64", dllName);
        if (File.Exists(osxRid)) return osxRid;

        string srcBinRoot = Path.Combine(repoRoot, "src", projectDir, "bin");
        if (Directory.Exists(srcBinRoot))
        {
            string? fallback = Directory
                .EnumerateFiles(srcBinRoot, dllName, SearchOption.AllDirectories)
                .FirstOrDefault(p => !p.Contains($"{Path.DirectorySeparatorChar}ref{Path.DirectorySeparatorChar}", StringComparison.OrdinalIgnoreCase));
            if (fallback is not null) return fallback;
        }

        return ridAgnostic;
    }
}
