using System.IO.Compression;
using Avalonia;
using Avalonia.Headless.XUnit;
using Meshsmith.Core.Export;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Import;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Report;
using Meshsmith.Core.Validation;
using Meshsmith.Desktop.Controls;
using Meshsmith.Desktop.Services;
using Meshsmith.Desktop.ViewModels;
using Meshsmith.Desktop.Views;

namespace Meshsmith.Desktop.Tests;

public sealed class DesktopViewModelTests
{
    private sealed class FakeDialogService : IDesktopDialogService
    {
        public string? OpenMeshResult { get; set; }
        public string? SaveStepResult { get; set; }
        public string? SaveIgesResult { get; set; }
        public string? SaveHtmlResult { get; set; }
        public string? FolderResult { get; set; }

        public Task<string?> PickOpenMeshAsync() => Task.FromResult(OpenMeshResult);
        public Task<string?> PickSaveStepAsync(string suggestedName) => Task.FromResult(SaveStepResult);
        public Task<string?> PickSaveIgesAsync(string suggestedName) => Task.FromResult(SaveIgesResult);
        public Task<string?> PickSaveHtmlReportAsync(string suggestedName) => Task.FromResult(SaveHtmlResult);
        public Task<string?> PickFolderAsync(string title) => Task.FromResult(FolderResult);
    }

    private sealed class FakeMeshProbe : IDesktopMeshProbe
    {
        public Func<string, InputUnitMode, DesktopMeshProbeResult>? Handler { get; set; }
        public List<InputUnitMode> RequestedUnitModes { get; } = new();

        public DesktopMeshProbeResult Probe(string path, InputUnitMode unitMode = InputUnitMode.Auto, CancellationToken cancellationToken = default)
        {
            RequestedUnitModes.Add(unitMode);
            if (Handler is not null)
                return Handler(path, unitMode);

            double scale = unitMode.ExplicitScaleToMillimetres() ?? 1.0;
            var info = new DesktopMeshInfo(25_000, 4.8 * scale, 3.7 * scale, 2.8 * scale);
            var advisory = MeshUnitAdvisor.Analyze(info.TriangleCount, info.SizeX, info.SizeY, info.SizeZ, "STL", unitMode);
            return new DesktopMeshProbeResult(
                info,
                new SourcePreviewMesh(
                    new float[] { 0, 0, 0, 10, 0, 0, 0, 10, 0 },
                    new[] { 0, 1, 2 },
                    info.TriangleCount,
                    1),
                "STL",
                scale,
                $"STL · ×{scale}",
                Array.Empty<string>(),
                advisory);
        }
    }

    private sealed class FakeConversionService : IDesktopConversionService
    {
        public DesktopConversionSettings? LastSettings { get; private set; }
        public ConversionResult? NextResult { get; set; }

        public Task<ConversionResult> ConvertAsync(
            string inputPath,
            DesktopConversionSettings settings,
            IProgress<DesktopConversionProgress> progress,
            CancellationToken cancellationToken)
        {
            LastSettings = settings;
            progress.Report(new DesktopConversionProgress("reading", 0.1));
            progress.Report(new DesktopConversionProgress("", 0, CpuPercent: 85, IsBeat: true));
            progress.Report(new DesktopConversionProgress("sewing", 0.8));

            return Task.FromResult(NextResult ?? CreateSyntheticResult());
        }
    }

    private static ConversionResult CreateSyntheticResult(string? stepPath = null, string? previewPath = null) =>
        new()
        {
            StepPath = stepPath ?? "",
            IgesPath = "",
            FacesPath = "",
            PreviewPath = previewPath,
            FaceCount = 14,
            SolidCount = 1,
            IsValidSolid = true,
            Volume = 240000.0,
            SurfaceDeviation = 0.045,
            FitTolerance = 0.05,
            ElapsedSeconds = 1.42,
            FacetedTriangles = 0,
            Edges = 32,
            TriangleCount = 1200,
            Kind = "hybrid",
            Accepted = true,
            Artifact = new ArtifactCheck(ArtifactStatus.Verified, 14, 1, 240000.0, 0.01, true, "6 planes + 8 NURBS"),
            StepSchema = "AP242DIS",
            AlignmentApplied = "datum321",
            AnalyticFaceCount = 6,
            NurbsFaceCount = 8,
            BlendStripsBridged = 2,
            ScanAwareApplied = true,
            EstimatedNoiseMm = 0.012,
            Deviation = new DeviationStats(-0.031, 0.042, 0.045, 0.011, 0.015, 0.009, 0.032, 0.041, 0.985, 0.05, 500)
        };

    [Fact]
    public void ViewModel_mode_unit_schema_alignment_and_surfacing_toggles_persist_to_settings()
    {
        string tempDir = Path.Combine(Path.GetTempPath(), $"meshsmith-vm-test-{Guid.NewGuid():N}");
        Directory.CreateDirectory(tempDir);
        try
        {
            string settingsPath = Path.Combine(tempDir, "desktop-settings.json");
            var store = new DesktopSettingsStore(settingsPath);
            var vm = new MainViewModel(
                new FakeDialogService(),
                new FakeConversionService(),
                new FakeMeshProbe(),
                new DesktopDiagnosticService(tempDir),
                store);

            vm.Mode = ConversionMode.Hybrid;
            Assert.True(vm.IsModeHybrid);
            Assert.True(vm.ShowFreeformOptions);

            vm.InputUnits = InputUnitMode.Inches;
            vm.StepSchema = StepSchema.Ap214;
            vm.Alignment = AlignmentMode.Datum321;
            vm.FreeformDetail = FreeformDetailPreset.Fine;
            vm.CreaseAngleDeg = 48.5;
            vm.PreserveMountingHoles = false;
            vm.AdaptiveRefinement = false;
            vm.Symmetry = SymmetryMode.StrictSymmetric;
            vm.ScanAwarePrismatic = true;
            vm.WriteIges = false;
            vm.Repair = false;
            vm.VerifyArtifacts = false;

            Assert.True(vm.IsStepAp214);
            Assert.True(vm.IsScanAwareOn);
            Assert.Equal("48.5°", vm.CreaseAngleLabel);

            // Crease angle clamping check.
            vm.CreaseAngleDeg = 999.0;
            Assert.Equal(175.0, vm.CreaseAngleDeg);
            vm.CreaseAngleDeg = -10.0;
            Assert.Equal(5.0, vm.CreaseAngleDeg);
            vm.CreaseAngleDeg = 42.0;

            // Reload from disk to verify JSON round-trip.
            var reloaded = new DesktopSettingsStore(settingsPath).Load();
            Assert.Equal(ConversionMode.Hybrid, reloaded.ConversionMode);
            Assert.Equal(InputUnitMode.Inches, reloaded.InputUnitMode);
            Assert.Equal(StepSchema.Ap214, reloaded.StepSchema);
            Assert.Equal(AlignmentMode.Datum321, reloaded.AlignmentMode);
            Assert.Equal(FreeformDetailPreset.Fine, reloaded.FreeformDetailPreset);
            Assert.Equal(42.0, reloaded.CreaseAngleDeg);
            Assert.False(reloaded.PreserveMountingHoles);
            Assert.False(reloaded.AdaptiveRefinement);
            Assert.Equal(SymmetryMode.StrictSymmetric, reloaded.SymmetryMode);
            Assert.True(reloaded.ScanAwarePrismatic);
            Assert.False(reloaded.WriteIges);
            Assert.False(reloaded.Repair);
            Assert.False(reloaded.VerifyArtifacts);
        }
        finally
        {
            Directory.Delete(tempDir, recursive: true);
        }
    }

    [Fact]
    public void SettingsStore_handles_missing_corrupt_and_future_version_gracefully()
    {
        string tempDir = Path.Combine(Path.GetTempPath(), $"meshsmith-settings-test-{Guid.NewGuid():N}");
        Directory.CreateDirectory(tempDir);
        try
        {
            string missingPath = Path.Combine(tempDir, "missing.json");
            var defaults = new DesktopSettingsStore(missingPath).Load();
            Assert.Equal(DesktopSettings.Default.Repair, defaults.Repair);
            Assert.True(defaults.AdaptiveRefinement);
            Assert.True(defaults.PreserveMountingHoles);

            string corruptPath = Path.Combine(tempDir, "corrupt.json");
            File.WriteAllText(corruptPath, "{not valid json");
            var afterCorrupt = new DesktopSettingsStore(corruptPath).Load();
            Assert.True(afterCorrupt.Repair);
            Assert.Equal(35.0, afterCorrupt.CreaseAngleDeg);

            string futurePath = Path.Combine(tempDir, "future.json");
            File.WriteAllText(futurePath, "{\"version\": 99, \"repair\": false}");
            var futureStore = new DesktopSettingsStore(futurePath);
            var afterFuture = futureStore.Load();
            Assert.True(afterFuture.Repair);
            Assert.False(futureStore.Save(DesktopSettings.Default)); // Read-only protection
        }
        finally
        {
            Directory.Delete(tempDir, recursive: true);
        }
    }

    [Fact]
    public async Task UnitAdvisor_banner_triggers_for_inch_scan_and_one_click_switch_clears_advisory()
    {
        var probe = new FakeMeshProbe();
        var vm = new MainViewModel(
            new FakeDialogService(),
            new FakeConversionService(),
            probe);

        await vm.LoadFileAsync("inch-scan-bracket.stl");

        Assert.True(vm.ShowUnitAdvisoryBanner);
        Assert.NotNull(vm.UnitAdvisory);
        Assert.Equal(InputUnitMode.Inches, vm.UnitAdvisory!.SuggestedUnit);
        Assert.True(vm.ShowSwitchToInchesButton);
        Assert.Contains("inches", vm.UnitAdvisoryMessage, StringComparison.OrdinalIgnoreCase);

        // 1-click switch to Inches
        vm.SwitchToInchesCommand.Execute(null);

        Assert.Equal(InputUnitMode.Inches, vm.InputUnits);
        Assert.False(vm.ShowUnitAdvisoryBanner);

        // Allow async re-probe to complete and verify scaled mm dimensions (~121.9 x 94.0 x 71.1 mm)
        await Task.Delay(150);
        Assert.Contains(InputUnitMode.Inches, probe.RequestedUnitModes);
        Assert.Contains("121.9", vm.SourceDimensionsText, StringComparison.Ordinal);
    }

    [Fact]
    public async Task UnitAdvisor_banner_can_be_dismissed_and_supports_metres_switch()
    {
        var probe = new FakeMeshProbe
        {
            Handler = (_, unitMode) =>
            {
                double scale = unitMode.ExplicitScaleToMillimetres() ?? 1.0;
                var info = new DesktopMeshInfo(2000, 0.08 * scale, 0.05 * scale, 0.03 * scale);
                var advisory = MeshUnitAdvisor.Analyze(info.TriangleCount, info.SizeX, info.SizeY, info.SizeZ, "OBJ", unitMode);
                return new DesktopMeshProbeResult(info, null, "OBJ", scale, "OBJ", Array.Empty<string>(), advisory);
            }
        };

        var vm = new MainViewModel(new FakeDialogService(), new FakeConversionService(), probe);
        await vm.LoadFileAsync("tiny-metres.obj");

        Assert.True(vm.ShowUnitAdvisoryBanner);
        Assert.True(vm.ShowSwitchToMetresButton);
        Assert.True(vm.ShowSwitchToInchesButton);

        vm.DismissUnitAdvisoryCommand.Execute(null);
        Assert.False(vm.ShowUnitAdvisoryBanner);
    }

    [Fact]
    public void BuildArguments_emits_exact_Wave1_Wave2_Wave3_flags_and_stays_clean_on_defaults()
    {
        // Defaults should omit optional flags cleanly.
        var defaultArgs = DesktopWorkerService.BuildArguments("in.stl", "/tmp/work", DesktopConversionSettings.Default, "pipe-1");
        Assert.Contains("--pipe", defaultArgs);
        Assert.Contains("--input", defaultArgs);
        Assert.Contains("--work", defaultArgs);
        Assert.Contains("--repair", defaultArgs);
        Assert.Contains("--verify", defaultArgs);
        Assert.DoesNotContain("--mode", defaultArgs);
        Assert.DoesNotContain("--units", defaultArgs);
        Assert.DoesNotContain("--step-schema", defaultArgs);
        Assert.DoesNotContain("--align-mode", defaultArgs);
        Assert.DoesNotContain("--detail", defaultArgs);
        Assert.DoesNotContain("--crease", defaultArgs);
        Assert.DoesNotContain("--preserve-holes", defaultArgs);
        Assert.DoesNotContain("--adaptive-refine", defaultArgs);
        Assert.DoesNotContain("--symmetry", defaultArgs);
        Assert.DoesNotContain("--scan-aware", defaultArgs);
        Assert.DoesNotContain("--thicken", defaultArgs);
        Assert.DoesNotContain("--tolerance", defaultArgs);
        Assert.DoesNotContain("--datum-normal", defaultArgs);
        Assert.DoesNotContain("--lock-hole", defaultArgs);
        Assert.DoesNotContain("--iges", defaultArgs);

        // Full Wave 1 + Wave 2 + Wave 3 flags.
        var fullSettings = new DesktopConversionSettings(
            Repair: false,
            VerifyArtifacts: false,
            WriteIges: false,
            ToleranceOverride: 0.025,
            Mode: ConversionMode.Hybrid,
            InputUnits: InputUnitMode.Inches,
            StepSchema: StepSchema.Ap214,
            Alignment: AlignmentMode.Datum321,
            FreeformDetail: FreeformDetailPreset.Fine,
            CreaseAngleDeg: 42.5,
            PreserveMountingHoles: false,
            AdaptiveRefinement: false,
            Symmetry: SymmetryMode.StrictSymmetric,
            ScanAwarePrismatic: true,
            ThickenMm: 2.5,
            DatumNormalOverride: new[] { 0.0, 1.0, 0.0 },
            LockedHoleCenters: new[] { new[] { 10.5, 20.0, 0.0 }, new[] { -10.5, 20.0, 0.0 } });

        var fullArgs = DesktopWorkerService.BuildArguments("part.3mf", "/tmp/w", fullSettings, "pipe-2");

        AssertFlagValue(fullArgs, "--repair", "false");
        AssertFlagValue(fullArgs, "--verify", "false");
        AssertFlagValue(fullArgs, "--tolerance", "0.025");
        AssertFlagValue(fullArgs, "--mode", "hybrid");
        AssertFlagValue(fullArgs, "--scan-aware", "true");
        AssertFlagValue(fullArgs, "--detail", "fine");
        AssertFlagValue(fullArgs, "--crease", "42.5");
        AssertFlagValue(fullArgs, "--thicken", "2.5");
        AssertFlagValue(fullArgs, "--align-mode", "datum");
        AssertFlagValue(fullArgs, "--symmetry", "strict");
        AssertFlagValue(fullArgs, "--units", "in");
        AssertFlagValue(fullArgs, "--step-schema", "ap214");
        AssertFlagValue(fullArgs, "--preserve-holes", "false");
        AssertFlagValue(fullArgs, "--adaptive-refine", "false");
        AssertFlagValue(fullArgs, "--datum-normal", "0,1,0");
        AssertFlagValue(fullArgs, "--iges", "false");

        var lockedHoleValues = new List<string>();
        for (int i = 0; i < fullArgs.Count - 1; i++)
        {
            if (fullArgs[i] == "--lock-hole")
                lockedHoleValues.Add(fullArgs[i + 1]);
        }
        Assert.Equal(new[] { "10.5,20,0", "-10.5,20,0" }, lockedHoleValues);
    }

    [Fact]
    public void ResolveWorkerLaunch_handles_windows_unix_and_dll_fallback()
    {
        string tempDir = Path.Combine(Path.GetTempPath(), $"meshsmith-launch-test-{Guid.NewGuid():N}");
        Directory.CreateDirectory(tempDir);
        try
        {
            string dll = Path.Combine(tempDir, "Meshsmith.Worker.dll");
            File.WriteAllText(dll, "stub");

            // Explicit dll -> dotnet <dll>
            var explicitDll = DesktopWorkerService.ResolveWorkerLaunch(dll);
            Assert.Equal("dotnet", explicitDll.FileName);
            Assert.Equal(new[] { dll }, explicitDll.LeadingArguments);

            // Unix with only .dll -> dotnet <dll>
            var unixDll = DesktopWorkerService.ResolveWorkerLaunch(null, tempDir, isWindowsOverride: false);
            Assert.Equal("dotnet", unixDll.FileName);
            Assert.Equal(new[] { dll }, unixDll.LeadingArguments);

            // Unix with apphost -> native apphost
            string unixHost = Path.Combine(tempDir, "Meshsmith.Worker");
            File.WriteAllText(unixHost, "stub");
            var unixNative = DesktopWorkerService.ResolveWorkerLaunch(null, tempDir, isWindowsOverride: false);
            Assert.Equal(unixHost, unixNative.FileName);
            Assert.Empty(unixNative.LeadingArguments);

            // Windows with .exe -> exe
            string winExe = Path.Combine(tempDir, "Meshsmith.Worker.exe");
            File.WriteAllText(winExe, "stub");
            var winNative = DesktopWorkerService.ResolveWorkerLaunch(null, tempDir, isWindowsOverride: true);
            Assert.Equal(winExe, winNative.FileName);
            Assert.Empty(winNative.LeadingArguments);
        }
        finally
        {
            Directory.Delete(tempDir, recursive: true);
        }
    }

    [Fact]
    public async Task ExportHtmlReport_and_ExportDiagnostics_commands_write_verified_files_and_surface_path()
    {
        string tempDir = Path.Combine(Path.GetTempPath(), $"meshsmith-export-test-{Guid.NewGuid():N}");
        Directory.CreateDirectory(tempDir);
        try
        {
            string srcPath = Path.Combine(tempDir, "sample.stl");
            File.WriteAllText(srcPath, "solid sample\nendsolid sample\n");
            string stepPath = Path.Combine(tempDir, "part.step");
            File.WriteAllText(stepPath, "ISO-10303-21;\nEND-ISO-10303-21;\n");
            string htmlPath = Path.Combine(tempDir, "metrology.html");

            var dialogs = new FakeDialogService { SaveHtmlResult = htmlPath };
            var converter = new FakeConversionService { NextResult = CreateSyntheticResult(stepPath) };
            var probe = new FakeMeshProbe();
            var diag = new DesktopDiagnosticService(outputDirectory: tempDir);

            var vm = new MainViewModel(dialogs, converter, probe, diag);
            await vm.LoadFileAsync(srcPath);
            vm.SetCustomDatumNormal(new[] { 0.0, 0.0, 5.0 }, "Plane");
            Assert.Equal(AlignmentMode.Datum321, vm.Alignment);
            Assert.True(vm.HasCustomDatumNormal);

            await vm.ConvertCommand.ExecuteAsync();
            Assert.True(vm.HasResult);
            Assert.Equal("VALID SOLID", vm.VerdictLabel);
            Assert.Equal("STEP VERIFIED", vm.ArtifactBadgeLabel);
            Assert.Equal("14", vm.FacesText);
            Assert.Equal("2", vm.BlendStripsText);

            await vm.ExportHtmlReportCommand.ExecuteAsync();
            Assert.True(File.Exists(htmlPath));
            string html = File.ReadAllText(htmlPath);
            Assert.Contains("sample.stl", html, StringComparison.Ordinal);
            Assert.Contains("AP242DIS", html, StringComparison.Ordinal);
            Assert.Contains("VERIFIED", html, StringComparison.Ordinal);

            await vm.ExportDiagnosticsCommand.ExecuteAsync();
            Assert.True(vm.HasLastDiagnosticPath);
            Assert.NotNull(vm.LastDiagnosticPath);
            Assert.True(File.Exists(vm.LastDiagnosticPath!));
            Assert.Contains("meshsmith-desktop-diag-", Path.GetFileName(vm.LastDiagnosticPath!), StringComparison.Ordinal);
            Assert.Contains(vm.LastDiagnosticPath!, vm.StatusMessage, StringComparison.Ordinal);

            using var zip = ZipFile.OpenRead(vm.LastDiagnosticPath!);
            var entries = zip.Entries.Select(e => e.FullName).ToHashSet(StringComparer.OrdinalIgnoreCase);
            Assert.Contains("diagnostic.txt", entries);
            Assert.Contains("settings.json", entries);
            Assert.Contains("warnings.txt", entries);
            Assert.Contains("model.stl", entries);
        }
        finally
        {
            Directory.Delete(tempDir, recursive: true);
        }
    }

    [Fact]
    public void Watchdog_trips_on_zero_cpu_stall_and_silent_worker()
    {
        var t0 = new DateTime(2026, 12, 27, 12, 0, 0, DateTimeKind.Utc);
        var wdSilent = new DesktopWorkerWatchdog(t0, TimeSpan.FromSeconds(90), TimeSpan.FromSeconds(30));
        Assert.False(wdSilent.TryTrip(t0.AddSeconds(20), out _));
        Assert.True(wdSilent.TryTrip(t0.AddSeconds(31), out var silentTrip));
        Assert.Equal(DesktopWatchdogStallKind.WorkerSilent, silentTrip!.Kind);

        var wdZero = new DesktopWorkerWatchdog(t0, TimeSpan.FromSeconds(60), TimeSpan.FromSeconds(30));
        wdZero.RecordProgress("sewing", 0.75, t0.AddSeconds(2));
        wdZero.RecordBeat(0.0, t0.AddSeconds(4));
        wdZero.RecordBeat(0.0, t0.AddSeconds(40));
        Assert.False(wdZero.TryTrip(t0.AddSeconds(50), out _));
        wdZero.RecordBeat(0.0, t0.AddSeconds(66));
        Assert.True(wdZero.TryTrip(t0.AddSeconds(66), out var zeroTrip));
        Assert.Equal(DesktopWatchdogStallKind.ZeroCpuStall, zeroTrip!.Kind);
    }

    [AvaloniaFact]
    public void Headless_MainWindow_and_CadViewportControl_bind_and_render_cleanly()
    {
        var vm = new MainViewModel(
            new FakeDialogService(),
            new FakeConversionService(),
            new FakeMeshProbe());

        var window = new MainWindow { DataContext = vm };
        window.Show();
        window.Measure(new Size(1280, 800));
        window.Arrange(new Rect(0, 0, 1280, 800));

        Assert.NotNull(window.DataContext);
        Assert.Equal("Ready", vm.StageText);

        vm.Mode = ConversionMode.Freeform;
        vm.IsOrthographic = true;
        vm.DisplayMode = CadDisplayMode.ZebraStripes;
        window.Close();
    }

    private static void AssertFlagValue(IReadOnlyList<string> args, string flag, string expectedValue)
    {
        int idx = -1;
        for (int i = 0; i < args.Count; i++)
        {
            if (args[i] == flag)
            {
                idx = i;
                break;
            }
        }
        Assert.True(idx >= 0 && idx + 1 < args.Count, $"Expected flag '{flag}' in [{string.Join(" ", args)}]");
        Assert.Equal(expectedValue, args[idx + 1]);
    }
}
