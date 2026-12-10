using System.IO;
using System.IO.Compression;
using Meshsmith.App.Services;
using Meshsmith.App.ViewModels;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Pipeline;
using Xunit;

namespace Meshsmith.App.Tests;

public sealed class Phase1StabilityAppTests
{
    [Fact]
    public void OnSettingsRequested_edits_live_ViewModel_preferences_and_ApplySettings_notifies()
    {
        string windowCs = File.ReadAllText(Path.Combine(RepoRoot.Path, "src", "Meshsmith.App", "MainWindow.xaml.cs"));
        Assert.Contains("new SettingsViewModel(ViewModel.Preferences", windowCs, StringComparison.Ordinal);

        var vm = new MainViewModel(new FakeFileDialogs(), new FakeConversion(), new FakeMeshProbe());
        var changed = new HashSet<string>();
        vm.PropertyChanged += (_, e) => { if (e.PropertyName is not null) changed.Add(e.PropertyName); };

        vm.ApplySettings(AppSettings.Default with
        {
            Mode = ConversionMode.Freeform,
            FreeformDetail = FreeformDetailPreset.Fine
        });

        Assert.Equal(ConversionMode.Freeform, vm.Mode);
        Assert.Equal(FreeformDetailPreset.Fine, vm.FreeformDetail);
        Assert.Contains(nameof(MainViewModel.Mode), changed);
        Assert.Contains(nameof(MainViewModel.IsFreeformMode), changed);
        Assert.Contains(nameof(MainViewModel.ShowFreeformOptions), changed);
        Assert.Contains(nameof(MainViewModel.FreeformDetail), changed);
    }

    [Fact]
    public async Task ImportWarnings_are_surfaced_in_MainViewModel_Warnings()
    {
        var result = new ConversionResult
        {
            Artifact = Core.Export.ArtifactCheck.Skipped("fake"),
            StepPath = TempFiles.FacesJson(),
            IgesPath = TempFiles.FacesJson(),
            FacesPath = TempFiles.FacesJson(),
            FaceCount = 6,
            SolidCount = 1,
            IsValidSolid = true,
            Accepted = true,
            Volume = 1000,
            SurfaceDeviation = 0,
            FitTolerance = 0.01,
            ElapsedSeconds = 0.5,
            FacetedTriangles = 0,
            Edges = 12,
            TriangleCount = 12,
            Kind = "prismatic",
            ImportWarnings = new List<string> { "FBX declares no usable unit (UnitScaleFactor=1.0)" },
            Warnings = new List<string> { "mesh repaired: 1 triangle flipped" }
        };

        var vm = new MainViewModel(new FakeFileDialogs(), new FakeConversion { Result = result }, new FakeMeshProbe());
        await vm.LoadFileAsync(TempFiles.Stl());
        await vm.ConvertAsync();

        Assert.Equal(2, vm.Warnings.Count);
        Assert.Contains("FBX declares no usable unit", vm.Warnings[0]);
        Assert.Contains("mesh repaired", vm.Warnings[1]);
    }

    [Fact]
    public async Task CopyDiagnostics_reports_the_failed_stage_not_none()
    {
        var clipboard = new FakeClipboard();
        var conversion = new FakeConversion
        {
            FailAtStage = "building",
            StageToReport = "building",
            FailureMessage = "boom"
        };
        var vm = new MainViewModel(new FakeFileDialogs(), conversion, new FakeMeshProbe(), clipboard: clipboard);

        await vm.LoadFileAsync(TempFiles.Stl());
        await vm.ConvertAsync();

        vm.CopyDiagnosticsCommand.Execute(null);
        Assert.NotNull(clipboard.Last);
        Assert.Contains("stage: building", clipboard.Last!);
        Assert.DoesNotContain("stage: none", clipboard.Last!);
    }

    [Fact]
    public void EtaEstimator_does_not_flag_faceted_fallback_in_freeform_mode()
    {
        var t0 = new DateTime(2026, 12, 10, 12, 0, 0, DateTimeKind.Utc);
        var eta = new EtaEstimator();
        eta.Start(t0, 50_000, ConversionMode.Freeform);
        eta.Report("reading", 0.05, t0);
        eta.Report("recognising", 0.25, t0.AddSeconds(0.5));
        eta.Report("building", 0.55, t0.AddSeconds(4.0));
        eta.Report("sewing", 0.80, t0.AddSeconds(8.0));
        eta.Report("sewing", 0.90, t0.AddSeconds(10.0));

        Assert.False(eta.IsRebaselined);
        Assert.DoesNotContain("faceted fallback", eta.Text(t0.AddSeconds(10.0)));
    }

    [Fact]
    public void DiagnosticBundle_preserves_source_extension_and_records_settings()
    {
        string dir = Path.Combine(Path.GetTempPath(), $"diag-ext-{Guid.NewGuid():N}");
        Directory.CreateDirectory(dir);
        try
        {
            string ply = Path.Combine(dir, "bumper.ply");
            File.WriteAllText(ply, "ply\nend_header\n");
            string zip = Path.Combine(dir, "bundle.zip");

            var inputs = new DiagnosticInputs(
                ply, "CONVERSION FAILED", "error", "building", "0.1.6",
                DateTime.UtcNow, "mode=Freeform detail=Fine thicken=3");

            DiagnosticBundle.Create(zip, inputs, null);

            using var archive = ZipFile.OpenRead(zip);
            var names = archive.Entries.Select(e => e.FullName).ToArray();
            Assert.Contains("model.ply", names);
            Assert.DoesNotContain("model.stl", names);

            using var reader = new StreamReader(archive.GetEntry("diagnostic.txt")!.Open());
            string text = reader.ReadToEnd();
            Assert.Contains("settings: mode=Freeform detail=Fine thicken=3", text);
        }
        finally
        {
            try { Directory.Delete(dir, recursive: true); } catch { }
        }
    }
}
