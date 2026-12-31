using System.Globalization;
using System.IO;
using System.Text.RegularExpressions;
using Meshsmith.App.Services;
using Meshsmith.App.ViewModels;
using Meshsmith.Core.Export;
using Meshsmith.Core.Import;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Validation;
using Xunit;

namespace Meshsmith.App.Tests;

public sealed class Wave1UiWiringTests
{
    private sealed class CustomProbe(MeshProbeResult result) : IMeshProbe
    {
        public MeshReadOptions? LastOptions { get; private set; }

        public MeshInfo Describe(string path) => result.Info;

        public MeshProbeResult Probe(string path, MeshReadOptions? options = null,
                                     CancellationToken cancellationToken = default)
        {
            LastOptions = options;
            return result;
        }
    }

    private sealed class CapturingDiagnostics(string? returnPath) : IDiagnosticService
    {
        public List<DiagnosticInputs> Captured { get; } = new();

        public string? Capture(DiagnosticInputs inputs)
        {
            Captured.Add(inputs);
            return returnPath;
        }
    }

    private sealed class ScriptedConversion : IConversionService
    {
        private readonly TaskCompletionSource<ConversionResult> _gate =
            new(TaskCreationOptions.RunContinuationsAsynchronously);

        public IProgress<ConversionProgress>? Progress { get; private set; }

        public async Task<ConversionResult> ConvertAsync(string stlPath, ConversionSettings settings,
                                                         IProgress<ConversionProgress> progress,
                                                         CancellationToken cancellationToken)
        {
            Progress = progress;
            using var reg = cancellationToken.Register(() => _gate.TrySetCanceled(cancellationToken));
            return await _gate.Task;
        }
    }

    [Theory]
    [InlineData(InputUnitMode.Millimetres, "mm")]
    [InlineData(InputUnitMode.Centimetres, "cm")]
    [InlineData(InputUnitMode.Metres, "m")]
    [InlineData(InputUnitMode.Inches, "in")]
    public void Worker_arguments_forward_all_explicit_input_units(InputUnitMode units, string expectedToken)
    {
        var args = WorkerConversionService.BuildArguments(
            @"C:\scan.stl", @"C:\work",
            new ConversionSettings(InputUnits: units),
            "pipe-units");

        int idx = args.ToList().IndexOf("--units");
        Assert.True(idx >= 0, $"Expected --units for {units}");
        Assert.Equal(expectedToken, args[idx + 1]);
    }

    [Fact]
    public void Worker_arguments_omit_defaults_and_forward_ap214_alignment_and_preserve_holes()
    {
        var defaults = WorkerConversionService.BuildArguments(
            @"C:\part.stl", @"C:\work", ConversionSettings.Default, "pipe-def");

        Assert.DoesNotContain("--units", defaults);
        Assert.DoesNotContain("--step-schema", defaults);
        Assert.DoesNotContain("--align", defaults);
        Assert.DoesNotContain("--align-mode", defaults);
        Assert.DoesNotContain("--preserve-holes", defaults);

        var datumArgs = WorkerConversionService.BuildArguments(
            @"C:\part.stl", @"C:\work",
            new ConversionSettings(
                StepSchema: StepSchema.Ap214,
                Alignment: AlignmentMode.Datum321,
                PreserveMountingHoles: false),
            "pipe-datum").ToList();

        Assert.Equal("ap214", datumArgs[datumArgs.IndexOf("--step-schema") + 1]);
        Assert.Equal("datum", datumArgs[datumArgs.IndexOf("--align-mode") + 1]);
        Assert.Equal("false", datumArgs[datumArgs.IndexOf("--preserve-holes") + 1]);
        Assert.DoesNotContain("--align", datumArgs);

        var pcaArgs = WorkerConversionService.BuildArguments(
            @"C:\part.stl", @"C:\work",
            new ConversionSettings(Alignment: AlignmentMode.Pca),
            "pipe-pca").ToList();

        Assert.Equal("pca", pcaArgs[pcaArgs.IndexOf("--align-mode") + 1]);
    }

    [Fact]
    public void SettingsViewModel_roundtrips_all_five_units_and_step_schemas()
    {
        foreach (var unit in new[]
        {
            InputUnitMode.Auto,
            InputUnitMode.Millimetres,
            InputUnitMode.Centimetres,
            InputUnitMode.Metres,
            InputUnitMode.Inches
        })
        {
            var vm = new SettingsViewModel(AppSettings.Default, new FakeFileDialogs());
            switch (unit)
            {
                case InputUnitMode.Auto: vm.IsUnitsAuto = true; break;
                case InputUnitMode.Millimetres: vm.IsUnitsMillimetres = true; break;
                case InputUnitMode.Centimetres: vm.IsUnitsCentimetres = true; break;
                case InputUnitMode.Metres: vm.IsUnitsMetres = true; break;
                case InputUnitMode.Inches: vm.IsUnitsInches = true; break;
            }

            Assert.Equal(unit, vm.InputUnits);
            Assert.Equal(unit == InputUnitMode.Auto, vm.IsUnitsAuto);
            Assert.Equal(unit == InputUnitMode.Millimetres, vm.IsUnitsMillimetres);
            Assert.Equal(unit == InputUnitMode.Centimetres, vm.IsUnitsCentimetres);
            Assert.Equal(unit == InputUnitMode.Metres, vm.IsUnitsMetres);
            Assert.Equal(unit == InputUnitMode.Inches, vm.IsUnitsInches);
            Assert.Equal(unit, vm.Accept().InputUnits);
        }

        var schemaVm = new SettingsViewModel(AppSettings.Default, new FakeFileDialogs());
        Assert.True(schemaVm.IsStepAp242);
        Assert.False(schemaVm.IsStepAp214);

        schemaVm.IsStepAp214 = true;
        Assert.Equal(StepSchema.Ap214, schemaVm.StepSchema);
        Assert.True(schemaVm.IsStepAp214);
        Assert.False(schemaVm.IsStepAp242);
        Assert.Equal(StepSchema.Ap214, schemaVm.Accept().StepSchema);

        schemaVm.IsUnitsInches = true;
        schemaVm.RestoreDefaultsCommand.Execute(null);
        Assert.Equal(InputUnitMode.Auto, schemaVm.InputUnits);
        Assert.Equal(StepSchema.Ap242, schemaVm.StepSchema);
        Assert.True(schemaVm.IsStepAp242);
    }

    [Fact]
    public async Task MainViewModel_shows_pre_run_unit_advisor_banner_for_inch_scan_and_switches_in_one_click()
    {
        var inchScanProbe = new CustomProbe(new MeshProbeResult(
            Info: new MeshInfo(25_000, 4.8, 3.7, 2.8),
            Preview: null,
            SourceFormat: "STL",
            AppliedScale: 1.0));

        var conversion = new FakeConversion { Result = Results.Sample(TempFiles.FacesJson()) };
        var vm = new MainViewModel(new FakeFileDialogs(), conversion, inchScanProbe);

        Assert.False(vm.ShowUnitAdvisoryBanner);

        await vm.LoadFileAsync(TempFiles.Stl());

        Assert.True(vm.ShowUnitAdvisoryBanner);
        Assert.Equal(InputUnitMode.Inches, vm.UnitAdvisorySuggestedUnit);
        Assert.True(vm.ShowSwitchToInchesAction);
        Assert.Contains("inches", vm.UnitAdvisoryMessage, StringComparison.OrdinalIgnoreCase);
        Assert.True(vm.SwitchToInchesCommand.CanExecute(null));
        Assert.True(vm.SwitchToSuggestedUnitsCommand.CanExecute(null));

        // 1-click switch to Inches updates InputUnits, rescales dimensions, and dismisses the banner.
        vm.SwitchToInchesCommand.Execute(null);

        Assert.Equal(InputUnitMode.Inches, vm.InputUnits);
        Assert.True(vm.IsUnitsInches);
        Assert.False(vm.ShowUnitAdvisoryBanner);
        Assert.Null(vm.UnitAdvisorySuggestedUnit);
        Assert.Contains("121.9", vm.DimensionsText, StringComparison.Ordinal);

        // Conversion receives the updated Inches selection.
        await vm.ConvertAsync();
        Assert.NotNull(conversion.LastSettings);
        Assert.Equal(InputUnitMode.Inches, conversion.LastSettings!.InputUnits);
    }

    [Fact]
    public async Task MainViewModel_unit_advisor_supports_metre_switch_and_dismiss()
    {
        var tinyMetreProbe = new CustomProbe(new MeshProbeResult(
            Info: new MeshInfo(5_000, 0.08, 0.05, 0.03),
            Preview: null,
            SourceFormat: "STL",
            AppliedScale: 1.0));

        var vm = new MainViewModel(new FakeFileDialogs(), new FakeConversion(), tinyMetreProbe);
        await vm.LoadFileAsync(TempFiles.Stl());

        Assert.True(vm.ShowUnitAdvisoryBanner);
        Assert.Equal(InputUnitMode.Metres, vm.UnitAdvisorySuggestedUnit);
        Assert.True(vm.ShowSwitchToMetresAction);
        Assert.True(vm.ShowSwitchToInchesAction);

        vm.DismissUnitAdvisoryCommand.Execute(null);
        Assert.False(vm.ShowUnitAdvisoryBanner);

        // Reloading re-evaluates and shows banner again; SwitchToMetresCommand switches cleanly.
        await vm.LoadFileAsync(TempFiles.Stl());
        Assert.True(vm.ShowUnitAdvisoryBanner);
        vm.SwitchToMetresCommand.Execute(null);
        Assert.Equal(InputUnitMode.Metres, vm.InputUnits);
        Assert.False(vm.ShowUnitAdvisoryBanner);
    }

    [Fact]
    public async Task MainViewModel_syncs_alignment_autoAlign_stepSchema_and_preserveMountingHoles()
    {
        var conversion = new FakeConversion { Result = Results.Sample(TempFiles.FacesJson()) };
        var vm = new MainViewModel(new FakeFileDialogs(), conversion, new FakeMeshProbe());

        Assert.Equal(AlignmentMode.None, vm.Alignment);
        Assert.False(vm.AutoAlign);
        Assert.Equal(StepSchema.Ap242, vm.StepSchema);
        Assert.True(vm.PreserveMountingHoles);

        // AutoAlign <-> PCA stay synchronized.
        vm.AutoAlign = true;
        Assert.Equal(AlignmentMode.Pca, vm.Alignment);
        Assert.True(vm.IsAlignPca);
        Assert.True(vm.AutoAlign);

        // Switching to 3-2-1 Datum clears AutoAlign without reverting to None.
        vm.IsAlignDatum321 = true;
        Assert.Equal(AlignmentMode.Datum321, vm.Alignment);
        Assert.False(vm.AutoAlign);
        vm.AutoAlign = false; // simulates WPF radio group uncheck of PCA
        Assert.Equal(AlignmentMode.Datum321, vm.Alignment);

        vm.StepSchema = StepSchema.Ap214;
        vm.PreserveMountingHoles = false;

        await vm.LoadFileAsync(TempFiles.Stl());
        await vm.ConvertAsync();

        Assert.NotNull(conversion.LastSettings);
        Assert.Equal(AlignmentMode.Datum321, conversion.LastSettings!.Alignment);
        Assert.False(conversion.LastSettings.AutoAlign);
        Assert.Equal(StepSchema.Ap214, conversion.LastSettings.StepSchema);
        Assert.False(conversion.LastSettings.PreserveMountingHoles);
    }

    [Fact]
    public async Task ExportHtmlReportCommand_writes_real_offline_html_and_ExportSectionsCommand_invokes_exporter()
    {
        string outDir = Path.Combine(Path.GetTempPath(), $"meshsmith-w1-ui-{Guid.NewGuid():N}");
        Directory.CreateDirectory(outDir);
        string reportPath = Path.Combine(outDir, "part-report.html");
        string facesPath = TempFiles.FacesJson(planes: 4, cylinders: 2);

        string? capturedStepPath = null;
        string? capturedSectionDir = null;
        string? capturedBaseName = null;

        var dialogs = new FakeFileDialogs { SavePath = reportPath, FolderPath = outDir };
        var result = new ConversionResult
        {
            Artifact = new ArtifactCheck(ArtifactStatus.Verified, 6, 1, 1000.0, 0.0, true, "6 faces"),
            StepPath = facesPath,
            IgesPath = facesPath,
            FacesPath = facesPath,
            FaceCount = 6,
            SolidCount = 1,
            IsValidSolid = true,
            Accepted = true,
            Volume = 1000.0,
            SurfaceDeviation = 0.012,
            FitTolerance = 0.02,
            ElapsedSeconds = 0.75,
            FacetedTriangles = 0,
            Edges = 12,
            TriangleCount = 120,
            Kind = "prismatic",
            StepSchema = "AP242DIS",
            AlignmentApplied = "datum321",
            Deviation = new DeviationStats(-0.008, 0.012, 0.012, 0.004, 0.005, 0.003, 0.010, 0.011, 0.99, 0.02, 200),
            Warnings = new List<string>()
        };

        var vm = new MainViewModel(
            dialogs,
            new FakeConversion { Result = result },
            new FakeMeshProbe(),
            exportSections: (stepPath, folder, baseName, _) =>
            {
                capturedStepPath = stepPath;
                capturedSectionDir = folder;
                capturedBaseName = baseName;
                return new CrossSectionExportResult(
                    new[]
                    {
                        Path.Combine(folder, $"{baseName}-xy.dxf"),
                        Path.Combine(folder, $"{baseName}-xy.svg")
                    },
                    TotalEntities: 14,
                    EntitiesPerPlane: new Dictionary<string, int> { ["xy"] = 14 });
            });

        try
        {
            // Both export commands are disabled before conversion.
            Assert.False(vm.ExportHtmlReportCommand.CanExecute(null));
            Assert.False(vm.ExportSectionsCommand.CanExecute(null));

            var stl = TempFiles.Stl();
            await vm.LoadFileAsync(stl);
            await vm.ConvertAsync();

            Assert.True(vm.ExportHtmlReportCommand.CanExecute(null));
            Assert.True(vm.ExportSectionsCommand.CanExecute(null));
            Assert.Equal("AP242DIS", vm.StepSchemaText);
            Assert.True(vm.HasAlignmentApplied);
            Assert.Equal("datum321", vm.AlignmentAppliedText);

            // Real offline HTML report generation via MetrologyReportWriter.WriteReport.
            string? writtenHtml = await vm.ExportHtmlReportAsync();
            Assert.Equal(reportPath, writtenHtml);
            Assert.True(File.Exists(reportPath));
            string html = File.ReadAllText(reportPath);
            Assert.Contains("<!DOCTYPE html>", html, StringComparison.OrdinalIgnoreCase);
            Assert.Contains("AP242DIS", html, StringComparison.Ordinal);
            Assert.Contains("datum321", html, StringComparison.Ordinal);
            Assert.Contains("<svg", html, StringComparison.Ordinal);
            Assert.DoesNotContain("http://", html, StringComparison.OrdinalIgnoreCase);
            Assert.DoesNotContain("https://", html, StringComparison.OrdinalIgnoreCase);
            Assert.Equal($"Saved report {Path.GetFileName(reportPath)}", vm.StatusRight);

            // 2D cross-sections export invocation & status feedback.
            var sectionResult = await vm.ExportSectionsAsync();
            Assert.NotNull(sectionResult);
            Assert.Equal(facesPath, capturedStepPath);
            Assert.Equal(outDir, capturedSectionDir);
            Assert.Equal(Path.GetFileNameWithoutExtension(stl), capturedBaseName);
            Assert.Contains("2 section files", vm.StatusRight, StringComparison.Ordinal);
            Assert.Contains("14 entities", vm.StatusRight, StringComparison.Ordinal);
        }
        finally
        {
            try { if (Directory.Exists(outDir)) Directory.Delete(outDir, recursive: true); } catch { }
        }
    }

    [Fact]
    public async Task Diagnostics_capture_surfaces_exact_zip_path_and_shortcut_on_manual_failure_and_stall_cancel()
    {
        var tempZip = Path.Combine(Path.GetTempPath(), $"meshsmith-diag-surface-{Guid.NewGuid():N}.zip");
        File.WriteAllText(tempZip, "zip");

        try
        {
            // 1. Failure auto-capture surfaces exact full path & Ctrl+Shift+D in StatusRight + LastDiagnosticPath + DiagnosticBannerText.
            var failConversion = new FakeConversion
            {
                FailAtStage = "building",
                StageToReport = "building",
                FailureMessage = "synthetic kernel error"
            };
            var failVm = new MainViewModel(
                new FakeFileDialogs(),
                failConversion,
                new FakeMeshProbe(),
                diagnostics: new CapturingDiagnostics(tempZip));

            await failVm.LoadFileAsync(TempFiles.Stl());
            await failVm.ConvertAsync();

            Assert.Equal(tempZip, failVm.LastDiagnosticPath);
            Assert.Contains(tempZip, failVm.StatusRight, StringComparison.Ordinal);
            Assert.Contains("Ctrl+Shift+D", failVm.StatusRight, StringComparison.Ordinal);
            Assert.Contains(tempZip, failVm.DiagnosticBannerText, StringComparison.Ordinal);
            Assert.Contains("Ctrl+Shift+D", failVm.DiagnosticBannerText, StringComparison.Ordinal);

            // 2. Manual ExportDiagnosticsAsync surfaces exact path & Ctrl+Shift+D.
            var manualPath = await failVm.ExportDiagnosticsAsync();
            Assert.Equal(tempZip, manualPath);
            Assert.Equal(tempZip, failVm.LastDiagnosticPath);
            Assert.Contains(tempZip, failVm.StatusRight, StringComparison.Ordinal);
            Assert.Contains("Ctrl+Shift+D", failVm.StatusRight, StringComparison.Ordinal);

            // 3. Cancel-after-stall auto-capture surfaces exact path & Ctrl+Shift+D.
            var now = new DateTime(2026, 12, 27, 14, 0, 0, DateTimeKind.Utc);
            var scripted = new ScriptedConversion();
            var stallVm = new MainViewModel(
                new FakeFileDialogs(),
                scripted,
                new FakeMeshProbe(),
                diagnostics: new CapturingDiagnostics(tempZip),
                utcNow: () => now);

            await stallVm.LoadFileAsync(TempFiles.Stl());
            var running = stallVm.ConvertAsync();
            scripted.Progress!.Report(new ConversionProgress("building", 0.55));
            now = now.AddSeconds(1);
            scripted.Progress.Report(new ConversionProgress("", 0, CpuPercent: 0, IsBeat: true));
            now = now.AddSeconds(12);
            scripted.Progress.Report(new ConversionProgress("", 0, CpuPercent: 0, IsBeat: true));
            stallVm.Cancel();
            await running;

            Assert.Equal(tempZip, stallVm.LastDiagnosticPath);
            Assert.Contains(tempZip, stallVm.StatusRight, StringComparison.Ordinal);
            Assert.Contains("Ctrl+Shift+D", stallVm.StatusRight, StringComparison.Ordinal);
        }
        finally
        {
            if (File.Exists(tempZip)) File.Delete(tempZip);
        }
    }

    [Fact]
    public void Wave1_views_wire_all_controls_with_zero_hardcoded_hex_colors()
    {
        string sourceXaml = File.ReadAllText(Path.Combine(RepoRoot.Path, "src", "Meshsmith.App", "Views", "SourcePanel.xaml"));
        string inspectorXaml = File.ReadAllText(Path.Combine(RepoRoot.Path, "src", "Meshsmith.App", "Views", "InspectorPanel.xaml"));
        string settingsXaml = File.ReadAllText(Path.Combine(RepoRoot.Path, "src", "Meshsmith.App", "Views", "SettingsDialog.xaml"));
        string statusXaml = File.ReadAllText(Path.Combine(RepoRoot.Path, "src", "Meshsmith.App", "Views", "StatusBarView.xaml"));

        // SourcePanel bindings.
        Assert.Contains("ShowUnitAdvisoryBanner", sourceXaml, StringComparison.Ordinal);
        Assert.Contains("UnitAdvisoryMessage", sourceXaml, StringComparison.Ordinal);
        Assert.Contains("SwitchToInchesCommand", sourceXaml, StringComparison.Ordinal);
        Assert.Contains("SwitchToMetresCommand", sourceXaml, StringComparison.Ordinal);
        Assert.Contains("DismissUnitAdvisoryCommand", sourceXaml, StringComparison.Ordinal);
        Assert.Contains("IsUnitsCentimetres", sourceXaml, StringComparison.Ordinal);
        Assert.Contains("IsUnitsInches", sourceXaml, StringComparison.Ordinal);
        Assert.Contains("IsAlignDatum321", sourceXaml, StringComparison.Ordinal);
        Assert.Contains("PreserveMountingHoles", sourceXaml, StringComparison.Ordinal);
        Assert.Contains("DiagnosticBannerText", sourceXaml, StringComparison.Ordinal);

        // SettingsDialog bindings.
        Assert.Contains("IsUnitsCentimetres", settingsXaml, StringComparison.Ordinal);
        Assert.Contains("IsUnitsInches", settingsXaml, StringComparison.Ordinal);
        Assert.Contains("IsStepAp242", settingsXaml, StringComparison.Ordinal);
        Assert.Contains("IsStepAp214", settingsXaml, StringComparison.Ordinal);

        // InspectorPanel bindings.
        Assert.Contains("ExportSectionsCommand", inspectorXaml, StringComparison.Ordinal);
        Assert.Contains("ExportHtmlReportCommand", inspectorXaml, StringComparison.Ordinal);
        Assert.Contains("StepSchemaText", inspectorXaml, StringComparison.Ordinal);

        // StatusBarView shortcut hint.
        Assert.Contains("Ctrl+Shift+D", statusXaml, StringComparison.Ordinal);

        // Zero hardcoded hex colors across all edited view XAML files.
        var hexColor = new Regex(@"#[0-9A-Fa-f]{6,8}\b", RegexOptions.Compiled);
        foreach (var (name, xaml) in new[]
        {
            ("SourcePanel.xaml", sourceXaml),
            ("InspectorPanel.xaml", inspectorXaml),
            ("SettingsDialog.xaml", settingsXaml),
            ("StatusBarView.xaml", statusXaml)
        })
        {
            Assert.False(hexColor.IsMatch(xaml), $"{name} contains a hardcoded hex color instead of a theme token.");
        }
    }

    [Fact]
    public async Task Worker_end_to_end_honors_inches_ap214_and_datum321_over_ipc()
    {
        var workRoot = Path.Combine(Path.GetTempPath(), $"meshsmith-w1-worker-{Guid.NewGuid():N}");
        Directory.CreateDirectory(workRoot);

        try
        {
            var result = await new WorkerConversionService(workRoot: workRoot).ConvertAsync(
                Path.Combine(RepoRoot.Path, "fixtures", "cube_10.stl"),
                new ConversionSettings(
                    VerifyArtifacts: false,
                    WriteIges: false,
                    InputUnits: InputUnitMode.Inches,
                    StepSchema: StepSchema.Ap214,
                    Alignment: AlignmentMode.Datum321),
                new Progress<ConversionProgress>(_ => { }),
                CancellationToken.None);

            Assert.True(result.IsValidSolid);
            Assert.Equal("AP214CD", result.StepSchema);
            Assert.Equal("datum321", result.AlignmentApplied);
            Assert.InRange(result.Volume, 16_380_000.0, 16_395_000.0);
            Assert.True(File.Exists(result.StepPath));
            string stepText = File.ReadAllText(result.StepPath);
            Assert.Contains("AUTOMOTIVE_DESIGN", stepText, StringComparison.OrdinalIgnoreCase);
        }
        finally
        {
            try { if (Directory.Exists(workRoot)) Directory.Delete(workRoot, recursive: true); } catch { }
        }
    }

    [Fact]
    public void Legacy_0_2_0_settings_json_with_inputUnits_2_migrates_to_Metres()
    {
        string dir = Path.Combine(Path.GetTempPath(), $"meshsmith-legacy-units-{Guid.NewGuid():N}");
        Directory.CreateDirectory(dir);
        string path = Path.Combine(dir, "settings.json");
        try
        {
            // In 0.2.0, InputUnitMode was { Auto=0, Millimetres=1, Metres=2 }.
            File.WriteAllText(path, """{"version":1,"inputUnits":2,"repair":true,"verifyArtifacts":true}""");
            var loaded = new SettingsStore(path).Load();
            Assert.Equal(InputUnitMode.Metres, loaded.InputUnits);
            Assert.Equal(StepSchema.Ap242, loaded.StepSchema);
            Assert.Equal(AlignmentMode.None, loaded.AlignmentMode);
            Assert.True(loaded.PreserveMountingHoles);
        }
        finally
        {
            try { if (Directory.Exists(dir)) Directory.Delete(dir, recursive: true); } catch { }
        }
    }
}
