using System.Globalization;
using System.Text;
using Meshsmith.Core.Export;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Report;
using Meshsmith.Desktop.Controls;
using Meshsmith.Desktop.Services;
using Meshsmith.Desktop.ViewModels;

namespace Meshsmith.Desktop.Tests;

public sealed class DesktopWorkerIntegrationTests
{
    private sealed class NoOpDialogService : IDesktopDialogService
    {
        public Task<string?> PickOpenMeshAsync() => Task.FromResult<string?>(null);
        public Task<string?> PickSaveStepAsync(string suggestedName) => Task.FromResult<string?>(null);
        public Task<string?> PickSaveIgesAsync(string suggestedName) => Task.FromResult<string?>(null);
        public Task<string?> PickSaveHtmlReportAsync(string suggestedName) => Task.FromResult<string?>(null);
        public Task<string?> PickFolderAsync(string title) => Task.FromResult<string?>(null);
    }

    [Fact]
    public async Task Out_of_process_Meshsmith_Worker_converts_synthetic_box_to_verified_STEP_and_v3_preview()
    {
        string workerPath = ResolveWorkerExecutable();
        string tempDir = Path.Combine(Path.GetTempPath(), $"meshsmith-desktop-worker-it-{Guid.NewGuid():N}");
        Directory.CreateDirectory(tempDir);

        try
        {
            string stlPath = Path.Combine(tempDir, "box.stl");
            WriteBoxAsciiStl(stlPath, 100.0, 60.0, 40.0);

            var worker = new DesktopWorkerService(workerPath: workerPath, workRoot: tempDir);
            var probe = new DesktopMeshProbe();
            var vm = new MainViewModel(
                new NoOpDialogService(),
                worker,
                probe,
                new DesktopDiagnosticService(outputDirectory: tempDir));

            await vm.LoadFileAsync(stlPath);
            Assert.True(vm.HasSource);
            Assert.Equal("STL", vm.SourceFormat);
            Assert.Equal("12 tris", vm.SourceTrianglesText);
            Assert.False(vm.ShowUnitAdvisoryBanner);

            await vm.ConvertCommand.ExecuteAsync();

            Assert.Null(vm.ErrorMessage);
            Assert.NotNull(vm.Result);
            Assert.True(vm.Result!.IsValidSolid, $"Expected valid solid, warnings: {string.Join("; ", vm.Result.Warnings)}");
            Assert.True(vm.Result.SolidCount >= 1);
            Assert.Equal(6, vm.Result.FaceCount);
            Assert.Equal(ArtifactStatus.Verified, vm.Result.Artifact.Status);
            Assert.True(File.Exists(vm.Result.StepPath));
            Assert.NotNull(vm.Result.PreviewPath);
            Assert.True(File.Exists(vm.Result.PreviewPath!));

            // Confirm real v3 PreviewMeshData loaded into the ViewModel & renders cleanly via software renderer.
            var preview = PreviewMeshCodec.Read(vm.Result.PreviewPath!);
            Assert.NotEmpty(preview.Buckets);
            Assert.NotEmpty(preview.EdgeSegments);
            Assert.NotNull(vm.ViewportScene);
            Assert.True(vm.HasCadPreview);

            var camera = new CadCamera();
            camera.FitToBounds(vm.ViewportScene!.Bounds);
            var rendered = CadSoftwareRenderer.Render(240, 180, vm.ViewportScene, camera,
                new CadRenderOptions(CadDisplayMode.Solid, ShowBoundaryEdges: true));
            Assert.True(rendered.ShadedPixelCount > 1_000);
            Assert.True(rendered.EdgePixelCount > 40);
        }
        finally
        {
            try { Directory.Delete(tempDir, recursive: true); } catch { /* best effort cleanup */ }
        }
    }

    [Fact]
    public async Task Out_of_process_Meshsmith_Worker_accepts_Wave3_flags_and_reports_progress_over_pipe()
    {
        string workerPath = ResolveWorkerExecutable();
        string tempDir = Path.Combine(Path.GetTempPath(), $"meshsmith-desktop-worker-w3-{Guid.NewGuid():N}");
        Directory.CreateDirectory(tempDir);

        try
        {
            string stlPath = Path.Combine(tempDir, "box-w3.stl");
            WriteBoxAsciiStl(stlPath, 80.0, 50.0, 30.0);

            var worker = new DesktopWorkerService(workerPath: workerPath, workRoot: tempDir);
            var settings = new DesktopConversionSettings(
                Mode: ConversionMode.Prismatic,
                StepSchema: StepSchema.Ap214,
                Alignment: AlignmentMode.Datum321,
                CreaseAngleDeg: 42.0,
                AdaptiveRefinement: false,
                DatumNormalOverride: new[] { 0.0, 1.0, 0.0 },
                WriteIges: false);

            var stages = new List<string>();
            var progress = new Progress<DesktopConversionProgress>(p =>
            {
                if (!p.IsBeat && !string.IsNullOrWhiteSpace(p.Stage))
                {
                    lock (stages) stages.Add(p.Stage);
                }
            });

            var result = await worker.ConvertAsync(stlPath, settings, progress, CancellationToken.None);

            Assert.True(result.IsValidSolid);
            Assert.Equal("AP214CD", result.StepSchema);
            Assert.True(File.Exists(result.StepPath));
            Assert.NotNull(result.PreviewPath);
            Assert.True(File.Exists(result.PreviewPath!));

            await Task.Delay(50);
            lock (stages) Assert.NotEmpty(stages);
        }
        finally
        {
            try { Directory.Delete(tempDir, recursive: true); } catch { /* best effort cleanup */ }
        }
    }

    private static string ResolveWorkerExecutable()
    {
        string exeName = OperatingSystem.IsWindows() ? "Meshsmith.Worker.exe" : "Meshsmith.Worker";
        string dllName = "Meshsmith.Worker.dll";

        string besideExe = Path.Combine(AppContext.BaseDirectory, exeName);
        string besideDll = Path.Combine(AppContext.BaseDirectory, dllName);
        if (File.Exists(besideExe) && File.Exists(besideDll)) return besideExe;
        if (File.Exists(besideDll)) return besideDll;

        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null && !File.Exists(Path.Combine(dir.FullName, "Meshsmith.slnx")))
            dir = dir.Parent;

        Assert.NotNull(dir);
        string config = AppContext.BaseDirectory.Contains($"{Path.DirectorySeparatorChar}Debug{Path.DirectorySeparatorChar}", StringComparison.OrdinalIgnoreCase)
            ? "Debug"
            : "Release";

        foreach (string proj in new[] { "Meshsmith.Desktop", "Meshsmith.Worker" })
        {
            string binDir = Path.Combine(dir!.FullName, "src", proj, "bin", config, "net8.0");
            string candidateExe = Path.Combine(binDir, exeName);
            string candidateDll = Path.Combine(binDir, dllName);
            if (File.Exists(candidateExe) && File.Exists(candidateDll)) return candidateExe;
            if (File.Exists(candidateDll)) return candidateDll;
        }

        throw new FileNotFoundException($"Could not locate built {exeName} or {dllName} under {dir!.FullName}.");
    }

    private static void WriteBoxAsciiStl(string path, double lx, double ly, double lz)
    {
        var sb = new StringBuilder(2048);
        sb.AppendLine("solid box");

        void Quad(
            (double X, double Y, double Z) n,
            (double X, double Y, double Z) a,
            (double X, double Y, double Z) b,
            (double X, double Y, double Z) c,
            (double X, double Y, double Z) d)
        {
            Tri(n, a, b, c);
            Tri(n, a, c, d);
        }

        void Tri(
            (double X, double Y, double Z) n,
            (double X, double Y, double Z) a,
            (double X, double Y, double Z) b,
            (double X, double Y, double Z) c)
        {
            var inv = CultureInfo.InvariantCulture;
            sb.AppendLine(string.Format(inv, "  facet normal {0:R} {1:R} {2:R}", n.X, n.Y, n.Z));
            sb.AppendLine("    outer loop");
            sb.AppendLine(string.Format(inv, "      vertex {0:R} {1:R} {2:R}", a.X, a.Y, a.Z));
            sb.AppendLine(string.Format(inv, "      vertex {0:R} {1:R} {2:R}", b.X, b.Y, b.Z));
            sb.AppendLine(string.Format(inv, "      vertex {0:R} {1:R} {2:R}", c.X, c.Y, c.Z));
            sb.AppendLine("    endloop");
            sb.AppendLine("  endfacet");
        }

        var p000 = (0.0, 0.0, 0.0);
        var p100 = (lx, 0.0, 0.0);
        var p110 = (lx, ly, 0.0);
        var p010 = (0.0, ly, 0.0);
        var p001 = (0.0, 0.0, lz);
        var p101 = (lx, 0.0, lz);
        var p111 = (lx, ly, lz);
        var p011 = (0.0, ly, lz);

        Quad((0, 0, -1), p000, p010, p110, p100);
        Quad((0, 0, 1), p001, p101, p111, p011);
        Quad((0, -1, 0), p000, p100, p101, p001);
        Quad((0, 1, 0), p010, p011, p111, p110);
        Quad((-1, 0, 0), p000, p001, p011, p010);
        Quad((1, 0, 0), p100, p110, p111, p101);

        sb.AppendLine("endsolid box");
        File.WriteAllText(path, sb.ToString(), new UTF8Encoding(false));
    }
}
