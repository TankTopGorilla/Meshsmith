using System.Globalization;
using System.IO;
using System.Text.Json;
using System.Text.RegularExpressions;
using Meshsmith.App.Services;
using Meshsmith.App.ViewModels;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Report;
using Xunit;

namespace Meshsmith.App.Tests;

public sealed class Wave3WpfWiringTests
{
    [Fact]
    public void FileDialog_MeshFilter_and_probe_include_3mf_format()
    {
        string filter = WpfFileDialogService.MeshFilter;
        string[] parts = filter.Split('|');
        Assert.True(parts.Length >= 2);

        // First combined entry includes *.3mf in both label and pattern.
        Assert.Contains("*.3mf", parts[0], StringComparison.OrdinalIgnoreCase);
        Assert.Contains("*.3mf", parts[1], StringComparison.OrdinalIgnoreCase);

        // Dedicated 3MF entry exists with exact filter pattern.
        Assert.Contains("3MF manufacturing files (*.3mf)|*.3mf", filter, StringComparison.Ordinal);

        IMeshProbe probe = new FakeMeshProbe();
        Assert.Equal("3MF", probe.Probe(@"C:\parts\bracket.3mf").SourceFormat);
        Assert.Equal("3MF", probe.Probe(@"C:\parts\BRACKET.3MF").SourceFormat);
    }

    [Fact]
    public void Worker_BuildArguments_emits_wave3_flags_and_preserves_zero_extra_flags_on_defaults()
    {
        // Backwards compatibility: default ConversionSettings must emit ZERO extra Wave 3 flags.
        var defaults = WorkerConversionService.BuildArguments(
            @"C:\part.stl", @"C:\work", ConversionSettings.Default, "pipe-w3-def");

        Assert.Equal(new[]
        {
            "--pipe", "pipe-w3-def",
            "--input", @"C:\part.stl",
            "--work", @"C:\work",
            "--repair", "true",
            "--verify", "true"
        }, defaults);
        Assert.DoesNotContain("--crease", defaults);
        Assert.DoesNotContain("--adaptive-refine", defaults);
        Assert.DoesNotContain("--datum-normal", defaults);
        Assert.DoesNotContain("--lock-hole", defaults);

        // Non-default Wave 3 flags must emit invariant-culture values even under comma-decimal culture.
        var prevCulture = CultureInfo.CurrentCulture;
        var prevUiCulture = CultureInfo.CurrentUICulture;
        try
        {
            var tr = CultureInfo.GetCultureInfo("tr-TR");
            CultureInfo.CurrentCulture = tr;
            CultureInfo.CurrentUICulture = tr;

            var args = WorkerConversionService.BuildArguments(
                @"C:\scan.3mf", @"C:\work",
                new ConversionSettings(
                    CreaseAngleDeg: 42.5,
                    AdaptiveRefinement: false,
                    DatumNormalOverride: new[] { 0.0, 0.5, 0.866 },
                    LockedHoleCenters: new[]
                    {
                        new[] { 5.25, -3.5, 0.0 },
                        new[] { 12.0, 4.75, 1.5 }
                    }),
                "pipe-w3-all").ToList();

            int creaseIdx = args.IndexOf("--crease");
            Assert.True(creaseIdx >= 0);
            Assert.Equal("42.5", args[creaseIdx + 1]);

            int adaptIdx = args.IndexOf("--adaptive-refine");
            Assert.True(adaptIdx >= 0);
            Assert.Equal("false", args[adaptIdx + 1]);

            int datumIdx = args.IndexOf("--datum-normal");
            Assert.True(datumIdx >= 0);
            Assert.Equal("0,0.5,0.866", args[datumIdx + 1]);

            var holeValues = new List<string>();
            for (int i = 0; i < args.Count - 1; i++)
            {
                if (args[i] == "--lock-hole")
                    holeValues.Add(args[i + 1]);
            }
            Assert.Equal(new[] { "5.25,-3.5,0", "12,4.75,1.5" }, holeValues);
        }
        finally
        {
            CultureInfo.CurrentCulture = prevCulture;
            CultureInfo.CurrentUICulture = prevUiCulture;
        }
    }

    [Fact]
    public async Task MainViewModel_clamps_crease_persists_adaptive_refine_and_forwards_to_conversion()
    {
        string dir = Path.Combine(Path.GetTempPath(), $"meshsmith-w3-settings-{Guid.NewGuid():N}");
        Directory.CreateDirectory(dir);
        string settingsPath = Path.Combine(dir, "settings.json");

        try
        {
            var store = new SettingsStore(settingsPath);
            var conversion = new FakeConversion { Result = Results.Sample(TempFiles.FacesJson()) };
            var vm = new MainViewModel(new FakeFileDialogs(), conversion, new FakeMeshProbe(), settings: store);

            // Defaults match Core contracts.
            Assert.Equal(35.0, vm.CreaseAngleDeg);
            Assert.Equal("35", vm.CreaseAngleInput);
            Assert.True(vm.AdaptiveRefinement);

            // Clamping [5, 175] and ignoring non-finite inputs.
            vm.CreaseAngleDeg = 1.0;
            Assert.Equal(5.0, vm.CreaseAngleDeg);
            Assert.Equal("5", vm.CreaseAngleInput);

            vm.CreaseAngleDeg = 200.0;
            Assert.Equal(175.0, vm.CreaseAngleDeg);
            Assert.Equal("175", vm.CreaseAngleInput);

            vm.CreaseAngleDeg = double.NaN;
            Assert.Equal(175.0, vm.CreaseAngleDeg);

            // Typing with comma separator updates backing CreaseAngleDeg cleanly.
            vm.CreaseAngleInput = "42,5";
            Assert.Equal(42.5, vm.CreaseAngleDeg, 6);

            vm.AdaptiveRefinement = false;
            Assert.False(vm.AdaptiveRefinement);

            // Persisted to AppSettings JSON and survives reload.
            var reloaded = new SettingsStore(settingsPath).Load();
            Assert.Equal(42.5, reloaded.CreaseAngleDeg, 6);
            Assert.False(reloaded.AdaptiveRefinement);

            // Legacy JSON missing Wave 3 fields loads with safe init defaults (35.0 / true).
            string legacyPath = Path.Combine(dir, "legacy-settings.json");
            File.WriteAllText(legacyPath, """{"version":1,"repair":true,"verifyArtifacts":true}""");
            var legacy = new SettingsStore(legacyPath).Load();
            Assert.Equal(35.0, legacy.CreaseAngleDeg);
            Assert.True(legacy.AdaptiveRefinement);

            // SettingsViewModel round-trips and restores defaults cleanly.
            var settingsVm = new SettingsViewModel(reloaded, new FakeFileDialogs());
            Assert.Equal(42.5, settingsVm.CreaseAngleDeg, 6);
            Assert.False(settingsVm.AdaptiveRefinement);
            settingsVm.CreaseAngleDeg = 55.0;
            Assert.Equal(55.0, settingsVm.Accept().CreaseAngleDeg, 6);
            settingsVm.RestoreDefaultsCommand.Execute(null);
            Assert.Equal(35.0, settingsVm.CreaseAngleDeg);
            Assert.True(settingsVm.AdaptiveRefinement);

            // Conversion receives CreaseAngleDeg, AdaptiveRefinement, and LockedHoleCenters.
            await vm.LoadFileAsync(TempFiles.Stl());
            Assert.True(vm.AddLockedHoleCenter(5.0, 5.0, 0.0));
            Assert.True(vm.AddLockedHoleCenter(-5.0, 2.5, 1.0));
            Assert.False(vm.AddLockedHoleCenter(double.NaN, 0, 0));
            Assert.True(vm.HasLockedHoleCenters);

            await vm.ConvertAsync();
            Assert.NotNull(conversion.LastSettings);
            Assert.Equal(42.5, conversion.LastSettings!.CreaseAngleDeg, 6);
            Assert.False(conversion.LastSettings.AdaptiveRefinement);
            Assert.NotNull(conversion.LastSettings.LockedHoleCenters);
            Assert.Equal(2, conversion.LastSettings.LockedHoleCenters!.Count);
            Assert.Equal(new[] { 5.0, 5.0, 0.0 }, conversion.LastSettings.LockedHoleCenters[0]);
            Assert.Equal(new[] { -5.0, 2.5, 1.0 }, conversion.LastSettings.LockedHoleCenters[1]);
        }
        finally
        {
            try { if (Directory.Exists(dir)) Directory.Delete(dir, recursive: true); } catch { }
        }
    }

    [Fact]
    public async Task MainViewModel_interactive_datum_face_selection_sets_custom_datum_switches_alignment_and_clears()
    {
        var prevCulture = CultureInfo.CurrentCulture;
        var prevUiCulture = CultureInfo.CurrentUICulture;
        try
        {
            var tr = CultureInfo.GetCultureInfo("tr-TR");
            CultureInfo.CurrentCulture = tr;
            CultureInfo.CurrentUICulture = tr;

            var doc = new FacesDocument
            {
                Schema = 1,
                Kind = "prismatic",
                Tolerance = 0.02,
                Faces = new List<FaceRecord>
                {
                    new() { Id = 1, Category = "plane", Area = 120.0, Center = new[] { 0.0, 5.0, 0.0 }, Normal = new[] { 0.0, 2.0, 0.0 } },
                    new() { Id = 2, Category = "plane", Area = 80.0, Center = new[] { 0.0, 0.0, 5.0 }, Normal = new[] { 0.0, 0.0, 1.0 } },
                    new() { Id = 3, Category = "cylinder", Area = 40.0, Center = new[] { 5.0, 0.0, 0.0 }, Normal = new[] { 1.0, 0.0, 0.0 } }
                },
                Summary = new Summary { Faces = 3, Planes = 2, Cylinders = 1, Triangles = 64, Edges = 12 }
            };

            string facesPath = TempFiles.Json(JsonSerializer.Serialize(doc));
            var conversion = new FakeConversion { Result = Results.Sample(facesPath) };
            var vm = new MainViewModel(new FakeFileDialogs(), conversion, new FakeMeshProbe());

            Assert.False(vm.HasSelectedFace);
            Assert.False(vm.HasCustomDatumNormal);
            Assert.False(vm.UseSelectedFaceAsDatumCommand.CanExecute(null));
            Assert.False(vm.ClearCustomDatumCommand.CanExecute(null));

            await vm.LoadFileAsync(TempFiles.Stl());
            await vm.ConvertAsync();

            // Faces loaded from faces.json sorted by descending area with normalized normals.
            Assert.Equal(3, vm.InspectedFaces.Count);
            Assert.Equal(1, vm.InspectedFaces[0].Id);

            // Simulate 3D viewport click pick matching Face #1 normal.
            Assert.True(vm.SelectPickedSurface(new[] { 0.0, 1.0, 0.0 }, new[] { 0.0, 5.0, 0.0 }));
            Assert.True(vm.HasSelectedFace);
            Assert.Equal(1, vm.SelectedFaceId);
            Assert.NotNull(vm.SelectedFaceNormal);
            Assert.Equal(0.0, vm.SelectedFaceNormal![0], 6);
            Assert.Equal(1.0, vm.SelectedFaceNormal[1], 6);
            Assert.Equal(0.0, vm.SelectedFaceNormal[2], 6);
            Assert.Contains("Face #1", vm.SelectedFaceLabel, StringComparison.Ordinal);
            Assert.Contains("(0.00, 1.00, 0.00)", vm.SelectedFaceLabel, StringComparison.Ordinal);
            Assert.True(vm.UseSelectedFaceAsDatumCommand.CanExecute(null));

            // Execute "Use Selected Face as Datum Z": sets CustomDatumNormal, switches Alignment -> Datum321, updates status.
            Assert.Equal(AlignmentMode.None, vm.Alignment);
            vm.UseSelectedFaceAsDatumCommand.Execute(null);

            Assert.True(vm.HasCustomDatumNormal);
            Assert.Equal(AlignmentMode.Datum321, vm.Alignment);
            Assert.True(vm.IsAlignDatum321);
            Assert.NotNull(vm.CustomDatumNormal);
            Assert.Equal(0.0, vm.CustomDatumNormal![0], 6);
            Assert.Equal(1.0, vm.CustomDatumNormal[1], 6);
            Assert.Equal(0.0, vm.CustomDatumNormal[2], 6);
            Assert.Equal("Custom Datum Z: (0.00, 1.00, 0.00)", vm.CustomDatumLabel);
            Assert.DoesNotContain("0,00", vm.CustomDatumLabel, StringComparison.Ordinal);
            Assert.Contains("0.00, 1.00, 0.00", vm.StatusRight, StringComparison.Ordinal);
            Assert.True(vm.ClearCustomDatumCommand.CanExecute(null));

            // Re-run forwards DatumNormalOverride + AlignmentMode.Datum321.
            await vm.ConvertAsync();
            Assert.NotNull(conversion.LastSettings);
            Assert.Equal(AlignmentMode.Datum321, conversion.LastSettings!.Alignment);
            Assert.NotNull(conversion.LastSettings.DatumNormalOverride);
            Assert.Equal(1.0, conversion.LastSettings.DatumNormalOverride![1], 6);

            // Clear custom datum resets override cleanly.
            vm.ClearCustomDatumCommand.Execute(null);
            Assert.False(vm.HasCustomDatumNormal);
            Assert.Null(vm.CustomDatumNormal);
            Assert.Equal("", vm.CustomDatumLabel);
            Assert.False(vm.ClearCustomDatumCommand.CanExecute(null));

            await vm.ConvertAsync();
            Assert.Null(conversion.LastSettings!.DatumNormalOverride);
        }
        finally
        {
            CultureInfo.CurrentCulture = prevCulture;
            CultureInfo.CurrentUICulture = prevUiCulture;
        }
    }

    [Fact]
    public void Wave3_views_wire_crease_adaptive_datum_controls_with_tokens_only_and_accessible_names()
    {
        string sourceXaml = File.ReadAllText(Path.Combine(RepoRoot.Path, "src", "Meshsmith.App", "Views", "SourcePanel.xaml"));
        string inspectorXaml = File.ReadAllText(Path.Combine(RepoRoot.Path, "src", "Meshsmith.App", "Views", "InspectorPanel.xaml"));

        Assert.Contains("3MF", sourceXaml, StringComparison.Ordinal);
        Assert.Contains("CreaseAngleInput", sourceXaml, StringComparison.Ordinal);
        Assert.Contains("AdaptiveRefinement", sourceXaml, StringComparison.Ordinal);
        Assert.Contains("CustomDatumLabel", sourceXaml, StringComparison.Ordinal);
        Assert.Contains("ClearCustomDatumCommand", sourceXaml, StringComparison.Ordinal);

        Assert.Contains("InspectedFaces", inspectorXaml, StringComparison.Ordinal);
        Assert.Contains("SelectedFaceLabel", inspectorXaml, StringComparison.Ordinal);
        Assert.Contains("UseSelectedFaceAsDatumCommand", inspectorXaml, StringComparison.Ordinal);
        Assert.Contains("Use Selected Face as Datum Z", inspectorXaml, StringComparison.Ordinal);
        Assert.Contains("CustomDatumLabel", inspectorXaml, StringComparison.Ordinal);
        Assert.Contains("ClearCustomDatumCommand", inspectorXaml, StringComparison.Ordinal);

        var hexColor = new Regex(@"#[0-9A-Fa-f]{6,8}\b", RegexOptions.Compiled);
        Assert.False(hexColor.IsMatch(sourceXaml), "SourcePanel.xaml must not contain hardcoded hex colors.");
        Assert.False(hexColor.IsMatch(inspectorXaml), "InspectorPanel.xaml must not contain hardcoded hex colors.");

        Assert.Contains("AutomationProperties.Name=\"Crease angle in degrees\"", sourceXaml, StringComparison.Ordinal);
        Assert.Contains("AutomationProperties.Name=\"Adaptive NURBS refinement\"", sourceXaml, StringComparison.Ordinal);
        Assert.Contains("AutomationProperties.Name=\"Use Selected Face as Datum Z\"", inspectorXaml, StringComparison.Ordinal);
        Assert.Contains("AutomationProperties.Name=\"Clear custom datum normal\"", inspectorXaml, StringComparison.Ordinal);
        Assert.Contains("AutomationProperties.Name=\"Converted faces list\"", inspectorXaml, StringComparison.Ordinal);
    }

    [Fact]
    public async Task Worker_end_to_end_accepts_wave3_crease_adaptive_datum_and_lock_hole_flags_over_ipc()
    {
        var workRoot = Path.Combine(Path.GetTempPath(), $"meshsmith-w3-worker-{Guid.NewGuid():N}");
        Directory.CreateDirectory(workRoot);

        try
        {
            var result = await new WorkerConversionService(workRoot: workRoot).ConvertAsync(
                Path.Combine(RepoRoot.Path, "fixtures", "cube_10.stl"),
                new ConversionSettings(
                    VerifyArtifacts: false,
                    WriteIges: false,
                    CreaseAngleDeg: 42.0,
                    AdaptiveRefinement: false,
                    DatumNormalOverride: new[] { 0.0, 1.0, 0.0 },
                    LockedHoleCenters: new[] { new[] { 5.0, 5.0, 0.0 } }),
                new Progress<ConversionProgress>(_ => { }),
                CancellationToken.None);

            Assert.True(result.IsValidSolid);
            Assert.True(result.Accepted);
            Assert.Equal("datum321", result.AlignmentApplied);
            Assert.Equal(6, result.FaceCount);
            Assert.True(File.Exists(result.StepPath));
        }
        finally
        {
            try { if (Directory.Exists(workRoot)) Directory.Delete(workRoot, recursive: true); } catch { }
        }
    }
}
