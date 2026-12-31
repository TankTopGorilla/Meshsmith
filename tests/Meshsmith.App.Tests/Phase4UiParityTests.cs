using System.IO;
using Meshsmith.App.Services;
using Meshsmith.App.ViewModels;
using Meshsmith.Core.Export;
using Meshsmith.Core.Import;
using Meshsmith.Core.Pipeline;
using Xunit;

namespace Meshsmith.App.Tests;

public sealed class Phase4UiParityTests
{
    [Fact]
    public void Worker_arguments_forward_units_and_iges_only_when_non_default()
    {
        var args = WorkerConversionService.BuildArguments(
            @"C:\part.fbx", @"C:\work",
            new ConversionSettings(InputUnits: InputUnitMode.Metres, WriteIges: false),
            "pipe-p4");

        Assert.Contains("--units", args);
        Assert.Contains("m", args);
        Assert.Contains("--iges", args);
        Assert.Contains("false", args);

        var defaults = WorkerConversionService.BuildArguments(
            @"C:\part.stl", @"C:\work", ConversionSettings.Default, "pipe-def");
        Assert.DoesNotContain("--units", defaults);
        Assert.DoesNotContain("--iges", defaults);
    }

    [Fact]
    public void SettingsViewModel_roundtrips_input_units_and_write_iges_and_restores_defaults()
    {
        var original = AppSettings.Default with { InputUnits = InputUnitMode.Metres, WriteIges = false };
        var vm = new SettingsViewModel(original, new FakeFileDialogs());

        Assert.True(vm.IsUnitsMetres);
        Assert.False(vm.WriteIges);

        vm.IsUnitsMillimetres = true;
        var accepted = vm.Accept();
        Assert.Equal(InputUnitMode.Millimetres, accepted.InputUnits);
        Assert.False(accepted.WriteIges);

        vm.RestoreDefaultsCommand.Execute(null);
        Assert.True(vm.IsUnitsAuto);
        Assert.True(vm.WriteIges);
    }

    [Fact]
    public async Task ViewModel_exposes_rich_metrics_freeform_labels_and_disables_save_iges_when_skipped()
    {
        var ffResult = new ConversionResult
        {
            Artifact = ArtifactCheck.Skipped("fake"),
            StepPath = TempFiles.FacesJson(),
            IgesPath = "",
            FacesPath = TempFiles.FacesJson(),
            FaceCount = 120,
            SolidCount = 1,
            IsValidSolid = true,
            Accepted = true,
            Volume = 42000,
            SurfaceDeviation = 0.42,
            MedianDeviation = 0.14,
            P95Deviation = 0.42,
            ThinWallDetected = true,
            AppliedThicknessMm = 3.0,
            FitTolerance = 0.05,
            ElapsedSeconds = 2.5,
            FacetedTriangles = 0,
            Edges = 240,
            TriangleCount = 10000,
            Kind = "freeform",
            SourceFormat = "PLY",
            UnitNote = "PLY · millimetres (assumed)",
            Warnings = new List<string>()
        };

        var vm = new MainViewModel(new FakeFileDialogs(), new FakeConversion { Result = ffResult }, new FakeMeshProbe(),
            preferences: AppSettings.Default with { Mode = ConversionMode.Freeform, WriteIges = false, InputUnits = InputUnitMode.Metres });

        Assert.False(vm.ShowPrismaticOptions);
        Assert.True(vm.ShowFreeformOptions);
        Assert.Equal("Clean & remesh", vm.Stages[1].Name);

        await vm.LoadFileAsync(TempFiles.Stl());
        await vm.ConvertAsync();

        Assert.True(vm.IsFreeformResult);
        Assert.Contains("P95 DEVIATION", vm.DeviationLabel);
        Assert.Contains("med 0.140 mm", vm.FreeformDeviationDetailText);
        Assert.Contains("3.00 mm (thin-wall)", vm.WallThicknessText);
        Assert.Equal("PLY · millimetres (assumed)", vm.FormatUnitsText);
        Assert.True(vm.SaveStepCommand.CanExecute(null));
        Assert.False(vm.SaveIgesCommand.CanExecute(null));
    }

    [Fact]
    public void SourcePanel_wires_AutoAlign_and_pre_conversion_ToleranceInput()
    {
        string sourceXaml = File.ReadAllText(Path.Combine(RepoRoot.Path, "src", "Meshsmith.App", "Views", "SourcePanel.xaml"));
        Assert.Contains("Binding AutoAlign", sourceXaml, StringComparison.Ordinal);
        Assert.Contains("Binding ToleranceInput", sourceXaml, StringComparison.Ordinal);
        Assert.Contains("ShowPrismaticOptions", sourceXaml, StringComparison.Ordinal);

        string topBarXaml = File.ReadAllText(Path.Combine(RepoRoot.Path, "src", "Meshsmith.App", "Views", "TopBar.xaml"));
        Assert.Contains("IconSettings", topBarXaml, StringComparison.Ordinal);
        Assert.Contains("IconRecent", topBarXaml, StringComparison.Ordinal);
        Assert.Contains("No recent files", topBarXaml, StringComparison.Ordinal);
        Assert.Contains("Open Mesh", topBarXaml, StringComparison.Ordinal);
    }
}
