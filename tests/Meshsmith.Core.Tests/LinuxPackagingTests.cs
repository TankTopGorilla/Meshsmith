using System.Reflection.Metadata;
using System.Reflection.PortableExecutable;
using System.Text.RegularExpressions;

namespace Meshsmith.Core.Tests;

/// <summary>
/// Fast invariant tests for the Linux (linux-x64) build scripts, native CI workflow,
/// cross-platform project metadata, and zero-network binary guarantee.
/// </summary>
public sealed class LinuxPackagingTests
{
    private static readonly string[] LinuxShellScripts =
    [
        "scripts/linux/build-quadremesh.sh",
        "scripts/linux/build-assimp.sh",
        "scripts/linux/package.sh"
    ];

    private const string LinuxWorkflowPath = ".github/workflows/build-linux.yml";
    private const string LinuxPublishScriptPath = "scripts/linux/publish-linux.ps1";

    [Fact]
    public void Linux_scripts_and_workflow_exist_and_use_lf_line_endings_only()
    {
        string root = CliTestLocator.RepoRoot();

        Assert.True(File.Exists(Path.Combine(root, LinuxPublishScriptPath)),
            $"Missing cross-publish helper: {LinuxPublishScriptPath}");

        foreach (string relPath in LinuxShellScripts.Append(LinuxWorkflowPath))
        {
            string fullPath = Path.Combine(root, relPath);
            Assert.True(File.Exists(fullPath), $"Missing required Linux packaging file: {relPath}");

            byte[] bytes = File.ReadAllBytes(fullPath);
            Assert.True(bytes.Length > 0, $"File is empty: {relPath}");
            Assert.False(Array.IndexOf(bytes, (byte)'\r') >= 0,
                $"File '{relPath}' contains CR (\\r) bytes; Linux scripts and GitHub workflows must be LF-only.");

            if (relPath.EndsWith(".sh", StringComparison.Ordinal))
            {
                string text = System.Text.Encoding.UTF8.GetString(bytes);
                Assert.StartsWith("#!/usr/bin/env bash\n", text, StringComparison.Ordinal);
                Assert.Contains("set -euo pipefail", text, StringComparison.Ordinal);
            }
        }
    }

    [Fact]
    public void Directory_build_props_and_targets_support_linux_x64_and_native_trimming()
    {
        string root = CliTestLocator.RepoRoot();
        string props = File.ReadAllText(Path.Combine(root, "Directory.Build.props"));
        string targets = File.ReadAllText(Path.Combine(root, "Directory.Build.targets"));

        Assert.Contains("IsOSPlatform('Linux')", props, StringComparison.Ordinal);
        Assert.Contains("linux-x64", props, StringComparison.Ordinal);
        Assert.Contains("netocc.runtime.$(_MeshsmithTargetRid)", props, StringComparison.Ordinal);

        Assert.Contains("_MeshsmithTrimForeignNetOcc", targets, StringComparison.Ordinal);
        Assert.Contains("_MeshsmithSelectQuadRemeshForPublish", targets, StringComparison.Ordinal);
        Assert.Contains("meshsmith-quadremesh.exe", targets, StringComparison.Ordinal);
        Assert.Contains("quadremesh/meshsmith-quadremesh", targets, StringComparison.Ordinal);
    }

    [Fact]
    public void Linux_ci_workflow_targets_ubuntu_linux_x64_and_verifies_headless_suite()
    {
        string root = CliTestLocator.RepoRoot();
        string workflow = File.ReadAllText(Path.Combine(root, LinuxWorkflowPath));

        Assert.Contains("runs-on: ubuntu-latest", workflow, StringComparison.Ordinal);
        Assert.Contains("8.0.x", workflow, StringComparison.Ordinal);
        Assert.Contains("build-essential", workflow, StringComparison.Ordinal);
        Assert.Contains("cmake", workflow, StringComparison.Ordinal);
        Assert.Contains("scripts/linux/build-quadremesh.sh", workflow, StringComparison.Ordinal);
        Assert.Contains("scripts/linux/build-assimp.sh", workflow, StringComparison.Ordinal);
        Assert.Contains("Meshsmith.Core.Tests.csproj", workflow, StringComparison.Ordinal);
        Assert.Contains("scripts/linux/package.sh", workflow, StringComparison.Ordinal);
        Assert.Contains("ldd", workflow, StringComparison.Ordinal);
        Assert.Contains("fixtures/cylinder_r20_h30.stl", workflow, StringComparison.Ordinal);
        Assert.Contains("probe", workflow, StringComparison.Ordinal);
        Assert.Contains("Meshsmith-linux-x64.tar.gz", workflow, StringComparison.Ordinal);
        Assert.Contains(".sha256", workflow, StringComparison.Ordinal);

        // Linux ships the complete headless CAD suite; never fake the Windows-only WPF GUI.
        Assert.DoesNotContain("Meshsmith.App.csproj", workflow, StringComparison.Ordinal);
    }

    [Fact]
    public void Linux_scripts_enforce_native_abi_and_packaging_invariants()
    {
        string root = CliTestLocator.RepoRoot();

        string quadScript = File.ReadAllText(Path.Combine(root, "scripts/linux/build-quadremesh.sh"));
        Assert.Contains("wjakob/instant-meshes", quadScript, StringComparison.Ordinal);
        Assert.Contains("-DCMAKE_POLICY_VERSION_MINIMUM=3.5", quadScript, StringComparison.Ordinal);
        Assert.Contains("native/quadremesh/linux-x64/meshsmith-quadremesh", quadScript, StringComparison.Ordinal);
        Assert.Contains("ldd", quadScript, StringComparison.Ordinal);

        string assimpScript = File.ReadAllText(Path.Combine(root, "scripts/linux/build-assimp.sh"));
        Assert.Contains("v4.1.0", assimpScript, StringComparison.Ordinal);
        Assert.Contains("-DASSIMP_BUILD_ALL_IMPORTERS_BY_DEFAULT=OFF", assimpScript, StringComparison.Ordinal);
        Assert.Contains("-DASSIMP_BUILD_FBX_IMPORTER=ON", assimpScript, StringComparison.Ordinal);
        Assert.Contains("-DASSIMP_BUILD_ZLIB=ON", assimpScript, StringComparison.Ordinal);
        Assert.Contains("-DCMAKE_POLICY_VERSION_MINIMUM=3.5", assimpScript, StringComparison.Ordinal);
        Assert.Contains("minizip", assimpScript, StringComparison.Ordinal);
        Assert.Contains("native/assimp/linux-x64/libassimp.so", assimpScript, StringComparison.Ordinal);

        string packageScript = File.ReadAllText(Path.Combine(root, "scripts/linux/package.sh"));
        string publishPs1 = File.ReadAllText(Path.Combine(root, LinuxPublishScriptPath));
        foreach (string script in new[] { packageScript, publishPs1 })
        {
            Assert.Contains("Meshsmith.Cli", script, StringComparison.Ordinal);
            Assert.Contains("Meshsmith.Worker", script, StringComparison.Ordinal);
            Assert.Contains("--no-self-contained", script, StringComparison.Ordinal);
            Assert.Contains("LICENSE", script, StringComparison.Ordinal);
            Assert.Contains("THIRD-PARTY-NOTICES.txt", script, StringComparison.Ordinal);
            Assert.Contains("README-linux.txt", script, StringComparison.Ordinal);
            Assert.Contains("LICENSE-InstantMeshes.txt", script, StringComparison.Ordinal);
            Assert.Contains(".pdb", script, StringComparison.Ordinal);
        }

        Assert.Contains(".tar.gz", packageScript, StringComparison.Ordinal);
        Assert.Contains(".sha256", packageScript, StringComparison.Ordinal);
    }

    [Fact]
    public void Headless_projects_target_cross_platform_net8_without_windows_desktop()
    {
        string root = CliTestLocator.RepoRoot();
        string[] projects =
        [
            "src/Meshsmith.Core/Meshsmith.Core.csproj",
            "src/Meshsmith.Cli/Meshsmith.Cli.csproj",
            "src/Meshsmith.Worker/Meshsmith.Worker.csproj",
            "tests/Meshsmith.Core.Tests/Meshsmith.Core.Tests.csproj"
        ];

        foreach (string relPath in projects)
        {
            string xml = File.ReadAllText(Path.Combine(root, relPath));
            Assert.Contains("<TargetFramework>net8.0</TargetFramework>", xml, StringComparison.Ordinal);
            Assert.DoesNotContain("net8.0-windows", xml, StringComparison.OrdinalIgnoreCase);
            Assert.DoesNotContain("<UseWPF>true</UseWPF>", xml, StringComparison.OrdinalIgnoreCase);
            Assert.DoesNotContain("WindowsDesktop", xml, StringComparison.OrdinalIgnoreCase);
        }
    }

    [Fact]
    public void Headless_assemblies_and_sources_have_zero_system_net_references()
    {
        string root = CliTestLocator.RepoRoot();

        // 1. Source-level guard across Core, Cli, and Worker (always runs even on cold builds).
        var netUsageRegex = new Regex(@"\bSystem\.Net\b", RegexOptions.CultureInvariant);
        string[] srcDirs =
        [
            Path.Combine(root, "src", "Meshsmith.Core"),
            Path.Combine(root, "src", "Meshsmith.Cli"),
            Path.Combine(root, "src", "Meshsmith.Worker")
        ];
        foreach (string dir in srcDirs)
        {
            foreach (string csFile in Directory.EnumerateFiles(dir, "*.cs", SearchOption.AllDirectories))
            {
                string rel = Path.GetRelativePath(root, csFile).Replace('\\', '/');
                if (rel.Contains("/obj/", StringComparison.Ordinal) || rel.Contains("/bin/", StringComparison.Ordinal))
                    continue;
                string content = File.ReadAllText(csFile);
                Assert.False(netUsageRegex.IsMatch(content),
                    $"Headless source file '{rel}' must not reference System.Net.");
            }
        }

        // 2. Binary metadata audit on Meshsmith.Core.dll (always beside test binary)
        //    plus Meshsmith.Cli.dll and Meshsmith.Worker.dll whenever built.
        string coreDll = Path.Combine(AppContext.BaseDirectory, "Meshsmith.Core.dll");
        Assert.True(File.Exists(coreDll), $"Meshsmith.Core.dll not found at {coreDll}");
        int coreRefs = AssertClrAndNoSystemNet(coreDll);
        Assert.True(coreRefs > 5, $"Expected >5 assembly references in Meshsmith.Core.dll, saw {coreRefs}");

        string config = CliTestLocator.Configuration();
        foreach (string project in new[] { "Meshsmith.Cli", "Meshsmith.Worker" })
        {
            string? dll = FindBuiltAssembly(root, project, config);
            if (dll is not null)
            {
                int refs = AssertClrAndNoSystemNet(dll);
                Assert.True(refs > 2, $"Expected >2 assembly references in {project}.dll, saw {refs}");
            }
        }

        // 3. Optional full bundle audit when invoked by CI after scripts/linux/package.sh.
        string? bundleDir = Environment.GetEnvironmentVariable("MESHSMITH_LINUX_BUNDLE_DIR");
        if (!string.IsNullOrWhiteSpace(bundleDir))
        {
            Assert.True(Directory.Exists(bundleDir), $"MESHSMITH_LINUX_BUNDLE_DIR does not exist: {bundleDir}");
            foreach (string shipped in new[] { "Meshsmith.Core.dll", "Meshsmith.Cli.dll", "Meshsmith.Worker.dll" })
            {
                string p = Path.Combine(bundleDir, shipped);
                Assert.True(File.Exists(p), $"Expected '{shipped}' in Linux bundle '{bundleDir}'");
                AssertClrAndNoSystemNet(p);
            }

            foreach (string file in Directory.EnumerateFiles(bundleDir, "*", SearchOption.AllDirectories))
            {
                string name = Path.GetFileName(file);
                string ext = Path.GetExtension(name);
                Assert.False(
                    ext.Equals(".exe", StringComparison.OrdinalIgnoreCase)
                    || ext.Equals(".dylib", StringComparison.OrdinalIgnoreCase)
                    || ext.Equals(".pdb", StringComparison.OrdinalIgnoreCase),
                    $"Forbidden file in Linux bundle: {file}");
                Assert.DoesNotContain("TxLib", name, StringComparison.OrdinalIgnoreCase);

                if (ext.Equals(".dll", StringComparison.OrdinalIgnoreCase))
                {
                    using var fs = File.OpenRead(file);
                    using var pe = new PEReader(fs);
                    Assert.True(pe.PEHeaders.CorHeader is not null,
                        $"Native Windows DLL leaked into Linux bundle: {file}");
                }
            }
        }
    }

    private static string? FindBuiltAssembly(string root, string projectName, string config)
    {
        string baseDir = Path.Combine(root, "src", projectName, "bin", config, "net8.0");
        string direct = Path.Combine(baseDir, $"{projectName}.dll");
        if (File.Exists(direct)) return direct;

        string ridSub = Path.Combine(baseDir, NativeLoader.CurrentRuntimeId, $"{projectName}.dll");
        if (File.Exists(ridSub)) return ridSub;

        return null;
    }

    private static int AssertClrAndNoSystemNet(string assemblyPath)
    {
        var offenders = new List<string>();
        int referencesSeen = 0;

        using var stream = File.OpenRead(assemblyPath);
        using var pe = new PEReader(stream);
        Assert.True(pe.PEHeaders.CorHeader is not null,
            $"Assembly '{assemblyPath}' is not a valid managed CLR PE image.");

        MetadataReader metadata = pe.GetMetadataReader();
        string fileName = Path.GetFileName(assemblyPath);

        foreach (AssemblyReferenceHandle handle in metadata.AssemblyReferences)
        {
            AssemblyReference reference = metadata.GetAssemblyReference(handle);
            string referenced = metadata.GetString(reference.Name);
            referencesSeen++;
            if (referenced.StartsWith("System.Net", StringComparison.Ordinal))
                offenders.Add($"{fileName}: assembly reference {referenced}");
        }

        foreach (TypeReferenceHandle handle in metadata.TypeReferences)
        {
            TypeReference reference = metadata.GetTypeReference(handle);
            if (reference.Namespace.IsNil) continue;

            string ns = metadata.GetString(reference.Namespace);
            if (ns.StartsWith("System.Net", StringComparison.Ordinal))
                offenders.Add($"{fileName}: type {ns}.{metadata.GetString(reference.Name)}");
        }

        Assert.True(offenders.Count == 0,
            "Headless assembly references System.Net: " + string.Join(", ", offenders));

        return referencesSeen;
    }
}
