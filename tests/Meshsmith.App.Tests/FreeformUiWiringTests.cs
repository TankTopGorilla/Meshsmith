using System.IO;
using System.Text.RegularExpressions;
using Meshsmith.App.Services;
using Meshsmith.App.ViewModels;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Pipeline;
using Xunit;

namespace Meshsmith.App.Tests;

public sealed class FreeformUiWiringTests
{
    [Fact]
    public void Dialog_filter_offers_obj_and_ply_scan_formats()
    {
        string filter = WpfFileDialogService.MeshFilter;
        Assert.Contains("*.obj", filter);
        Assert.Contains("*.ply", filter);
    }

    [Fact]
    public void Worker_arguments_forward_freeform_flags_only_when_non_default()
    {
        var args = WorkerConversionService.BuildArguments(
            @"C:\scan.ply", @"C:\work",
            new ConversionSettings(
                Repair: true,
                VerifyArtifacts: true,
                Mode: ConversionMode.Freeform,
                FreeformDetail: FreeformDetailPreset.Fine,
                ThickenMm: 3.0,
                AutoAlign: true),
            "pipe-ff");

        Assert.Contains("--mode", args);
        Assert.Contains("freeform", args);
        Assert.Contains("--detail", args);
        Assert.Contains("fine", args);
        Assert.Contains("--thicken", args);
        Assert.Contains("3", args);
        Assert.Contains("--align", args);
        Assert.Contains("true", args);
        Assert.DoesNotContain("--symmetry", args);

        var strictArgs = WorkerConversionService.BuildArguments(
            @"C:\scan.ply", @"C:\work",
            new ConversionSettings(
                Mode: ConversionMode.Freeform,
                Symmetry: SymmetryMode.StrictSymmetric),
            "pipe-sym");
        Assert.Contains("--symmetry", strictArgs);
        Assert.Contains("strict", strictArgs);

        var noneArgs = WorkerConversionService.BuildArguments(
            @"C:\scan.ply", @"C:\work",
            new ConversionSettings(
                Mode: ConversionMode.Freeform,
                Symmetry: SymmetryMode.None),
            "pipe-nosym");
        Assert.Contains("--symmetry", noneArgs);
        Assert.Contains("none", noneArgs);
    }

    [Fact]
    public async Task ViewModel_propagates_freeform_mode_detail_and_thicken_into_conversion_settings()
    {
        var conversion = new FakeConversion { Result = Results.Sample(TempFiles.FacesJson()) };
        var vm = new MainViewModel(new FakeFileDialogs(), conversion, new FakeMeshProbe());

        Assert.False(vm.ShowFreeformOptions);
        vm.Mode = ConversionMode.Freeform;
        vm.FreeformDetail = FreeformDetailPreset.Fine;
        vm.ThickenInput = "3.5";
        vm.StrictSymmetry = true;
        Assert.True(vm.ShowFreeformOptions);

        await vm.LoadFileAsync(TempFiles.Stl());
        await vm.ConvertAsync();

        Assert.NotNull(conversion.LastSettings);
        Assert.Equal(ConversionMode.Freeform, conversion.LastSettings!.Mode);
        Assert.Equal(FreeformDetailPreset.Fine, conversion.LastSettings.FreeformDetail);
        Assert.Equal(3.5, conversion.LastSettings.ThickenMm);
        Assert.Equal(SymmetryMode.StrictSymmetric, conversion.LastSettings.Symmetry);
    }

    [Fact]
    public void FaceMix_includes_nurbs_count_and_share()
    {
        var mix = new FaceMix(Planes: 0, Cylinders: 0, Cones: 0, FacetedTriangles: 0, Nurbs: 240);
        Assert.Equal(240, mix.Total);
        Assert.Equal(1.0, mix.NurbsShare);
    }

    [Fact]
    public void Nurbs_legend_swatch_matches_preview_material()
    {
        var tokens = File.ReadAllText(Path.Combine(RepoRoot.Path, "src", "Meshsmith.App", "Themes", "Tokens.xaml"));
        var preview = File.ReadAllText(Path.Combine(RepoRoot.Path, "src", "Meshsmith.App", "Render", "MeshPreview.cs"));

        var swatch = Regex.Match(tokens, @"x:Key=""KindNurbs"" Color=""#FF([0-9A-Fa-f]{6})""");
        Assert.True(swatch.Success, "KindNurbs is missing from Tokens.xaml");

        var material = Regex.Match(preview,
            @"Color Nurbs = Color\.FromRgb\(0x([0-9A-Fa-f]{2}), 0x([0-9A-Fa-f]{2}), 0x([0-9A-Fa-f]{2})\)");
        Assert.True(material.Success, "Nurbs material is missing from MeshPreview.cs");

        string rgb = material.Groups[1].Value + material.Groups[2].Value + material.Groups[3].Value;
        Assert.Equal(swatch.Groups[1].Value, rgb, ignoreCase: true);
    }
}
