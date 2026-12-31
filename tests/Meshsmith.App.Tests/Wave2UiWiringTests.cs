using System.IO;
using System.Text.Json;
using System.Text.RegularExpressions;
using Meshsmith.App.Services;
using Meshsmith.App.ViewModels;
using Meshsmith.Core.Export;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Report;
using Xunit;

namespace Meshsmith.App.Tests;

public sealed class Wave2UiWiringTests
{
    private sealed class InlineProgress(Action<ConversionProgress> onReport) : IProgress<ConversionProgress>
    {
        public void Report(ConversionProgress value) => onReport(value);
    }

    [Fact]
    public void MainViewModel_four_mode_toggle_updates_all_flags_and_gates_freeform_options()
    {
        var vm = new MainViewModel(new FakeFileDialogs(), new FakeConversion(), new FakeMeshProbe());

        // Default is Prismatic: Freeform options hidden, Prismatic options visible.
        Assert.Equal(ConversionMode.Prismatic, vm.Mode);
        Assert.True(vm.IsModePrismatic);
        Assert.True(vm.IsPrismaticMode);
        Assert.False(vm.IsModeFreeform);
        Assert.False(vm.IsModeHybrid);
        Assert.False(vm.IsModeAuto);
        Assert.False(vm.ShowFreeformOptions);
        Assert.True(vm.ShowPrismaticOptions);

        var changed = new HashSet<string>();
        vm.PropertyChanged += (_, e) => { if (e.PropertyName is not null) changed.Add(e.PropertyName); };

        // Switch to Hybrid: both Prismatic and Freeform options visible, all 4 mode flags notified.
        vm.IsModeHybrid = true;
        Assert.Equal(ConversionMode.Hybrid, vm.Mode);
        Assert.True(vm.IsModeHybrid);
        Assert.True(vm.IsHybridMode);
        Assert.False(vm.IsModePrismatic);
        Assert.False(vm.IsModeFreeform);
        Assert.False(vm.IsModeAuto);
        Assert.True(vm.ShowFreeformOptions);
        Assert.True(vm.ShowPrismaticOptions);
        Assert.Equal("Analytic + partition", vm.Stages[1].Name);
        Assert.Contains(nameof(MainViewModel.Mode), changed);
        Assert.Contains(nameof(MainViewModel.IsModePrismatic), changed);
        Assert.Contains(nameof(MainViewModel.IsModeFreeform), changed);
        Assert.Contains(nameof(MainViewModel.IsModeHybrid), changed);
        Assert.Contains(nameof(MainViewModel.IsModeAuto), changed);
        Assert.Contains(nameof(MainViewModel.ShowFreeformOptions), changed);
        Assert.Contains(nameof(MainViewModel.ShowPrismaticOptions), changed);

        // Switch to Freeform: Freeform options visible, Prismatic options hidden.
        vm.IsModeFreeform = true;
        Assert.Equal(ConversionMode.Freeform, vm.Mode);
        Assert.True(vm.ShowFreeformOptions);
        Assert.False(vm.ShowPrismaticOptions);

        // Switch to Auto: both Prismatic and Freeform options visible.
        vm.IsModeAuto = true;
        Assert.Equal(ConversionMode.Auto, vm.Mode);
        Assert.True(vm.ShowFreeformOptions);
        Assert.True(vm.ShowPrismaticOptions);

        // Switch back to Prismatic: Freeform options hidden again.
        vm.IsModePrismatic = true;
        Assert.Equal(ConversionMode.Prismatic, vm.Mode);
        Assert.False(vm.ShowFreeformOptions);
        Assert.True(vm.ShowPrismaticOptions);
    }

    [Fact]
    public async Task MainViewModel_forwards_hybrid_mode_and_scan_aware_settings_into_conversion()
    {
        var conversion = new FakeConversion { Result = Results.Sample(TempFiles.FacesJson()) };
        var vm = new MainViewModel(new FakeFileDialogs(), conversion, new FakeMeshProbe());

        Assert.Null(vm.ScanAwarePrismatic);
        Assert.False(vm.ForceScanAwarePrismatic);

        vm.IsModeHybrid = true;
        vm.ForceScanAwarePrismatic = true;
        Assert.Equal(true, vm.ScanAwarePrismatic);

        await vm.LoadFileAsync(TempFiles.Stl());
        await vm.ConvertAsync();

        Assert.NotNull(conversion.LastSettings);
        Assert.Equal(ConversionMode.Hybrid, conversion.LastSettings!.Mode);
        Assert.Equal(true, conversion.LastSettings.ScanAwarePrismatic);

        // Unchecking ForceScanAwarePrismatic returns to Auto (null).
        vm.ForceScanAwarePrismatic = false;
        Assert.Null(vm.ScanAwarePrismatic);

        // Explicit Off (false) via ApplySettings propagates cleanly.
        vm.ApplySettings(vm.Preferences with { ScanAwarePrismatic = false });
        Assert.Equal(false, vm.ScanAwarePrismatic);
        Assert.False(vm.ForceScanAwarePrismatic);
        Assert.True(vm.IsScanAwareOff);

        await vm.ConvertAsync();
        Assert.Equal(false, conversion.LastSettings!.ScanAwarePrismatic);
    }

    [Fact]
    public void SettingsViewModel_roundtrips_scan_aware_tristate_and_restores_defaults()
    {
        var vm = new SettingsViewModel(AppSettings.Default, new FakeFileDialogs());
        Assert.Null(vm.ScanAwarePrismatic);
        Assert.True(vm.IsScanAwareAuto);
        Assert.False(vm.IsScanAwareOn);
        Assert.False(vm.IsScanAwareOff);

        vm.IsScanAwareOn = true;
        Assert.Equal(true, vm.ScanAwarePrismatic);
        Assert.True(vm.IsScanAwareOn);
        Assert.False(vm.IsScanAwareAuto);
        Assert.False(vm.IsScanAwareOff);
        Assert.Equal(true, vm.Accept().ScanAwarePrismatic);

        vm.IsScanAwareOff = true;
        Assert.Equal(false, vm.ScanAwarePrismatic);
        Assert.True(vm.IsScanAwareOff);
        Assert.False(vm.IsScanAwareOn);
        Assert.False(vm.IsScanAwareAuto);
        Assert.Equal(false, vm.Accept().ScanAwarePrismatic);

        vm.RestoreDefaultsCommand.Execute(null);
        Assert.Null(vm.ScanAwarePrismatic);
        Assert.True(vm.IsScanAwareAuto);
        Assert.Null(vm.Accept().ScanAwarePrismatic);
    }

    [Fact]
    public void Worker_arguments_emit_hybrid_mode_and_scan_aware_flags_only_when_specified()
    {
        var hybridAutoScan = WorkerConversionService.BuildArguments(
            @"C:\part.stl", @"C:\work",
            new ConversionSettings(Mode: ConversionMode.Hybrid, ScanAwarePrismatic: null),
            "pipe-hyb").ToList();

        Assert.Equal("hybrid", hybridAutoScan[hybridAutoScan.IndexOf("--mode") + 1]);
        Assert.DoesNotContain("--scan-aware", hybridAutoScan);

        var scanTrue = WorkerConversionService.BuildArguments(
            @"C:\scan.stl", @"C:\work",
            new ConversionSettings(Mode: ConversionMode.Prismatic, ScanAwarePrismatic: true),
            "pipe-sa-on").ToList();

        Assert.DoesNotContain("--mode", scanTrue);
        Assert.Equal("true", scanTrue[scanTrue.IndexOf("--scan-aware") + 1]);

        var scanFalse = WorkerConversionService.BuildArguments(
            @"C:\cad.stl", @"C:\work",
            new ConversionSettings(Mode: ConversionMode.Hybrid, ScanAwarePrismatic: false),
            "pipe-sa-off").ToList();

        Assert.Equal("hybrid", scanFalse[scanFalse.IndexOf("--mode") + 1]);
        Assert.Equal("false", scanFalse[scanFalse.IndexOf("--scan-aware") + 1]);
    }

    [Fact]
    public void AppSettings_json_preserves_conversion_mode_wire_ordinals_and_roundtrips_scan_aware()
    {
        // Explicit wire ordinal invariants: Prismatic=0, Freeform=1, Auto=2, Hybrid=3.
        Assert.Equal(0, (int)ConversionMode.Prismatic);
        Assert.Equal(1, (int)ConversionMode.Freeform);
        Assert.Equal(2, (int)ConversionMode.Auto);
        Assert.Equal(3, (int)ConversionMode.Hybrid);

        string dir = Path.Combine(Path.GetTempPath(), $"meshsmith-w2-settings-{Guid.NewGuid():N}");
        Directory.CreateDirectory(dir);
        string path = Path.Combine(dir, "settings.json");

        try
        {
            foreach (var (mode, expectedOrdinal) in new[]
            {
                (ConversionMode.Prismatic, 0),
                (ConversionMode.Freeform, 1),
                (ConversionMode.Auto, 2),
                (ConversionMode.Hybrid, 3)
            })
            {
                var store = new SettingsStore(path);
                Assert.True(store.Save(AppSettings.Default with { Mode = mode }));

                string json = File.ReadAllText(path);
                using var doc = JsonDocument.Parse(json);
                Assert.Equal(expectedOrdinal, doc.RootElement.GetProperty("mode").GetInt32());

                var loaded = new SettingsStore(path).Load();
                Assert.Equal(mode, loaded.Mode);
            }

            // Round-trip ScanAwarePrismatic: null -> omitted, true -> true, false -> false.
            Assert.True(new SettingsStore(path).Save(AppSettings.Default with { ScanAwarePrismatic = null }));
            using (var doc = JsonDocument.Parse(File.ReadAllText(path)))
                Assert.False(doc.RootElement.TryGetProperty("scanAwarePrismatic", out _));
            Assert.Null(new SettingsStore(path).Load().ScanAwarePrismatic);

            Assert.True(new SettingsStore(path).Save(AppSettings.Default with { Mode = ConversionMode.Hybrid, ScanAwarePrismatic = true }));
            var loadedTrue = new SettingsStore(path).Load();
            Assert.Equal(ConversionMode.Hybrid, loadedTrue.Mode);
            Assert.Equal(true, loadedTrue.ScanAwarePrismatic);

            Assert.True(new SettingsStore(path).Save(AppSettings.Default with { ScanAwarePrismatic = false }));
            var loadedFalse = new SettingsStore(path).Load();
            Assert.Equal(false, loadedFalse.ScanAwarePrismatic);
        }
        finally
        {
            try { if (Directory.Exists(dir)) Directory.Delete(dir, recursive: true); } catch { }
        }
    }

    [Fact]
    public async Task FaceMix_and_MainViewModel_present_analytic_and_nurbs_together_for_hybrid_results()
    {
        var hybridDoc = new FacesDocument
        {
            Schema = 1,
            Kind = "hybrid",
            Tolerance = 0.025,
            Summary = new Summary
            {
                Faces = 15,
                Triangles = 4200,
                Planes = 4,
                Cylinders = 2,
                Cones = 1,
                Toruses = 1,
                Spheres = 1,
                Nurbs = 6,
                FacetedTriangles = 0,
                Edges = 38
            }
        };

        string facesPath = TempFiles.Json(JsonSerializer.Serialize(hybridDoc));
        var mix = FaceMix.FromFile(facesPath);

        Assert.Equal(4, mix.Planes);
        Assert.Equal(2, mix.Cylinders);
        Assert.Equal(1, mix.Cones);
        Assert.Equal(1, mix.Toruses);
        Assert.Equal(1, mix.Spheres);
        Assert.Equal(6, mix.Nurbs);
        Assert.Equal(9, mix.AnalyticTotal);
        Assert.Equal(15, mix.Total);
        Assert.True(mix.IsHybridMix);
        Assert.Equal(4.0 / 15.0, mix.PlaneShare, 6);
        Assert.Equal(2.0 / 15.0, mix.CylinderShare, 6);
        Assert.Equal(6.0 / 15.0, mix.NurbsShare, 6);
        Assert.Equal(9.0 / 15.0, mix.AnalyticShare, 6);

        // Also verify FaceMix.FromDocument derives mixed counts from Faces[] if Summary counts are omitted.
        var facesOnlyDoc = new FacesDocument
        {
            Kind = "hybrid",
            Faces = new List<FaceRecord>
            {
                new() { Id = 0, Category = "plane" },
                new() { Id = 1, Category = "cylinder" },
                new() { Id = 2, Category = "nurbs" },
                new() { Id = 3, Category = "nurbs" }
            }
        };
        var derived = FaceMix.FromDocument(facesOnlyDoc);
        Assert.Equal(1, derived.Planes);
        Assert.Equal(1, derived.Cylinders);
        Assert.Equal(2, derived.Nurbs);
        Assert.True(derived.IsHybridMix);

        // Verify MainViewModel inspector bindings for a Hybrid + Scan-Aware conversion result.
        var hybridResult = new ConversionResult
        {
            Artifact = ArtifactCheck.Skipped("fake"),
            StepPath = facesPath,
            IgesPath = facesPath,
            FacesPath = facesPath,
            FaceCount = 15,
            SolidCount = 1,
            IsValidSolid = true,
            Accepted = true,
            Volume = 12345.6,
            SurfaceDeviation = 0.035,
            MedianDeviation = 0.012,
            P95Deviation = 0.029,
            FitTolerance = 0.025,
            ElapsedSeconds = 1.9,
            FacetedTriangles = 0,
            Edges = 38,
            TriangleCount = 4200,
            Kind = "hybrid",
            ScanAwareApplied = true,
            EstimatedNoiseMm = 0.042,
            EstimatedAnalyticShare = 0.60,
            AnalyticFaceCount = 9,
            NurbsFaceCount = 6,
            BlendStripsBridged = 3,
            Warnings = new List<string>()
        };

        var vm = new MainViewModel(new FakeFileDialogs(), new FakeConversion { Result = hybridResult }, new FakeMeshProbe());
        await vm.LoadFileAsync(TempFiles.Stl());
        await vm.ConvertAsync();

        Assert.Equal("HYBRID CAD", vm.KindText);
        Assert.True(vm.IsHybridResult);
        Assert.True(vm.ShowHybridBadge);
        Assert.Equal("HYBRID", vm.HybridBadgeText);
        Assert.True(vm.IsScanAwareApplied);
        Assert.Contains("SCAN-AWARE", vm.ScanAwareBadgeText, StringComparison.Ordinal);
        Assert.Contains("0.042", vm.ScanAwareBadgeText, StringComparison.Ordinal);
        Assert.Contains("0.042 mm", vm.ScanAwareDetailText, StringComparison.Ordinal);
        Assert.True(vm.HasHybridMixSummary);
        Assert.Equal("9 analytic · 6 NURBS", vm.HybridMixSummaryText);
        Assert.True(vm.HasBlendStripsBridged);
        Assert.Equal("3", vm.BlendStripsBridgedText);
        Assert.Equal(4, vm.PlaneCount);
        Assert.Equal(2, vm.CylinderCount);
        Assert.Equal(6, vm.NurbsCount);
        Assert.True(vm.ShowNurbsFitDetail);
    }

    [Fact]
    public void Wave2_views_wire_four_mode_scan_aware_and_hybrid_inspector_without_hex_colors()
    {
        string sourceXaml = File.ReadAllText(Path.Combine(RepoRoot.Path, "src", "Meshsmith.App", "Views", "SourcePanel.xaml"));
        string settingsXaml = File.ReadAllText(Path.Combine(RepoRoot.Path, "src", "Meshsmith.App", "Views", "SettingsDialog.xaml"));
        string inspectorXaml = File.ReadAllText(Path.Combine(RepoRoot.Path, "src", "Meshsmith.App", "Views", "InspectorPanel.xaml"));

        Assert.Contains("IsModePrismatic", sourceXaml, StringComparison.Ordinal);
        Assert.Contains("IsModeFreeform", sourceXaml, StringComparison.Ordinal);
        Assert.Contains("IsModeHybrid", sourceXaml, StringComparison.Ordinal);
        Assert.Contains("IsModeAuto", sourceXaml, StringComparison.Ordinal);
        Assert.Contains("ForceScanAwarePrismatic", sourceXaml, StringComparison.Ordinal);

        Assert.Contains("IsScanAwareAuto", settingsXaml, StringComparison.Ordinal);
        Assert.Contains("IsScanAwareOn", settingsXaml, StringComparison.Ordinal);
        Assert.Contains("IsScanAwareOff", settingsXaml, StringComparison.Ordinal);

        Assert.Contains("ShowHybridBadge", inspectorXaml, StringComparison.Ordinal);
        Assert.Contains("IsScanAwareApplied", inspectorXaml, StringComparison.Ordinal);
        Assert.Contains("HybridMixSummaryText", inspectorXaml, StringComparison.Ordinal);
        Assert.Contains("ScanAwareDetailText", inspectorXaml, StringComparison.Ordinal);

        var hexColor = new Regex(@"#[0-9A-Fa-f]{6,8}\b", RegexOptions.Compiled);
        foreach (var (name, xaml) in new[]
        {
            ("SourcePanel.xaml", sourceXaml),
            ("SettingsDialog.xaml", settingsXaml),
            ("InspectorPanel.xaml", inspectorXaml)
        })
        {
            Assert.False(hexColor.IsMatch(xaml), $"{name} must use Tokens.xaml brushes, not hardcoded hex colors.");
        }
    }

    [Fact]
    public async Task Worker_end_to_end_invokes_hybrid_mode_and_scan_aware_over_ipc()
    {
        var workRoot = Path.Combine(Path.GetTempPath(), $"meshsmith-w2-worker-{Guid.NewGuid():N}");
        Directory.CreateDirectory(workRoot);
        var resolvedModes = new List<string>();

        try
        {
            var result = await new WorkerConversionService(workRoot: workRoot).ConvertAsync(
                Path.Combine(RepoRoot.Path, "fixtures", "cube_10.stl"),
                new ConversionSettings(
                    VerifyArtifacts: false,
                    WriteIges: false,
                    Mode: ConversionMode.Hybrid,
                    ScanAwarePrismatic: true),
                new InlineProgress(p =>
                {
                    if (!string.IsNullOrWhiteSpace(p.ResolvedMode))
                    {
                        lock (resolvedModes) resolvedModes.Add(p.ResolvedMode);
                    }
                }),
                CancellationToken.None);

            Assert.True(result.IsValidSolid);
            Assert.True(result.Accepted);
            Assert.True(result.FaceCount >= 6);
            Assert.True(File.Exists(result.StepPath));
            Assert.Contains("Hybrid", resolvedModes, StringComparer.OrdinalIgnoreCase);
        }
        finally
        {
            try { if (Directory.Exists(workRoot)) Directory.Delete(workRoot, recursive: true); } catch { }
        }
    }
}
