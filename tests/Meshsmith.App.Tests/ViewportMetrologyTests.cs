using System.Globalization;
using System.IO;
using System.Threading;
using System.Windows;
using System.Windows.Media;
using System.Windows.Media.Media3D;
using System.Windows.Threading;
using System.Xml.Linq;
using HelixToolkit.Wpf;
using Meshsmith.App.ViewModels;
using Meshsmith.App.Views;
using Meshsmith.Core.Export;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Report;
using Meshsmith.Core.Validation;

namespace Meshsmith.App.Tests;

[Collection("WpfApplication")]
public class ViewportMetrologyTests
{
    [Fact]
    public void MeshPreview_FromPreviewData_builds_frozen_deviation_and_zebra_surfaces_with_valid_uvs()
    {
        var summary = new PreviewDeviationSummary(
            MinSignedMm: -0.10f,
            MaxSignedMm: 0.12f,
            MaxAbsMm: 0.12f,
            RmsMm: 0.08f,
            P50Mm: 0.07f,
            P95Mm: 0.115f,
            P99Mm: 0.12f,
            WithinToleranceShare: 0.75f,
            ToleranceMm: 0.05f,
            SampleCount: 4);

        var data = new PreviewMeshData(
            Buckets: new[]
            {
                new PreviewSurfaceBucket(
                    PreviewSurfaceKind.Nurbs,
                    Positions: new float[]
                    {
                        0, 0, 0,
                        10, 0, 0,
                        0, 10, 2,
                        10, 10, 0
                    },
                    Indices: new[] { 0, 1, 2, 1, 3, 2 },
                    Normals: new float[]
                    {
                        0.0f, 0.0f, 1.0f,
                        0.25f, 0.0f, 0.9682f,
                        0.0f, 0.35f, 0.9367f,
                        -0.30f, 0.20f, 0.9327f
                    },
                    MeanCurvature: new float[] { -0.08f, 0.0f, 0.04f, 0.08f },
                    SignedDeviation: new float[] { -0.10f, 0.0f, 0.04f, 0.12f })
            },
            EdgeSegments: new float[] { 0, 0, 0, 10, 0, 0 },
            IsoSegments: new float[] { 5, 0, 0, 5, 10, 1 },
            DeviationSummary: summary);

        var scene = RunSta(() => MeshPreview.FromPreviewData(data));

        Assert.True(scene.Surface.IsFrozen);
        Assert.True(scene.DeviationScaleMm > 0);
        Assert.Equal(summary, scene.DeviationSummary);

        // Deviation heatmap surface.
        Assert.NotNull(scene.DeviationSurface);
        Assert.True(scene.DeviationSurface!.IsFrozen);
        var devModel = Assert.IsType<GeometryModel3D>(Assert.Single(scene.DeviationSurface.Children));
        var devGeom = Assert.IsType<MeshGeometry3D>(devModel.Geometry);
        Assert.Equal(4, devGeom.TextureCoordinates.Count);
        foreach (var uv in devGeom.TextureCoordinates)
        {
            Assert.True(double.IsFinite(uv.X) && double.IsFinite(uv.Y));
            Assert.InRange(uv.X, 0.0, 1.0);
            Assert.InRange(uv.Y, 0.0, 1.0);
        }

        // Negative deviation maps below 0.5, zero at 0.5, positive above 0.5 in monotonic order.
        Assert.True(devGeom.TextureCoordinates[0].X < 0.45);
        Assert.InRange(devGeom.TextureCoordinates[1].X, 0.49, 0.51);
        Assert.True(devGeom.TextureCoordinates[2].X > 0.55);
        Assert.True(devGeom.TextureCoordinates[3].X > devGeom.TextureCoordinates[2].X);

        var devMatGroup = Assert.IsType<MaterialGroup>(devModel.Material);
        var devDiffuse = Assert.IsType<DiffuseMaterial>(devMatGroup.Children[0]);
        var devGradient = Assert.IsType<LinearGradientBrush>(devDiffuse.Brush);
        Assert.Equal(5, devGradient.GradientStops.Count);

        // Zebra reflection stripe surface.
        Assert.NotNull(scene.ZebraSurface);
        Assert.True(scene.ZebraSurface!.IsFrozen);
        var zebraModel = Assert.IsType<GeometryModel3D>(Assert.Single(scene.ZebraSurface.Children));
        var zebraGeom = Assert.IsType<MeshGeometry3D>(zebraModel.Geometry);
        Assert.Equal(4, zebraGeom.TextureCoordinates.Count);
        double minU = double.MaxValue, maxU = double.MinValue;
        foreach (var uv in zebraGeom.TextureCoordinates)
        {
            Assert.True(double.IsFinite(uv.X) && double.IsFinite(uv.Y));
            Assert.InRange(uv.X, 0.0, 1.0);
            Assert.InRange(uv.Y, 0.0, 1.0);
            if (uv.X < minU) minU = uv.X;
            if (uv.X > maxU) maxU = uv.X;
        }
        Assert.True(maxU - minU > 1e-3, "Expected varying analytical normals to produce distinct zebra coordinates.");

        var zebraMatGroup = Assert.IsType<MaterialGroup>(zebraModel.Material);
        var zebraDiffuse = Assert.IsType<DiffuseMaterial>(zebraMatGroup.Children[0]);
        var zebraGradient = Assert.IsType<LinearGradientBrush>(zebraDiffuse.Brush);
        Assert.True(zebraGradient.GradientStops.Count >= 12);

        // File round-trip path agrees with FromPreviewData.
        var path = Path.Combine(Path.GetTempPath(), $"meshsmith-metrology-{Guid.NewGuid():N}.bin");
        try
        {
            PreviewMeshCodec.Write(path, data);
            var fromFile = RunSta(() => MeshPreview.FromPreviewFile(path));
            Assert.NotNull(fromFile.DeviationSurface);
            Assert.True(fromFile.DeviationSurface!.IsFrozen);
            Assert.NotNull(fromFile.ZebraSurface);
            Assert.True(fromFile.ZebraSurface!.IsFrozen);
            Assert.Equal(scene.DeviationScaleMm, fromFile.DeviationScaleMm, 9);
            Assert.Equal(summary, fromFile.DeviationSummary);
        }
        finally
        {
            if (File.Exists(path)) File.Delete(path);
        }
    }

    [Fact]
    public void MeshPreview_FromPreviewData_omits_deviation_surface_when_null_but_still_builds_zebra_surface()
    {
        var dataWithNormals = new PreviewMeshData(
            Buckets: new[]
            {
                new PreviewSurfaceBucket(
                    PreviewSurfaceKind.Cylinder,
                    Positions: new float[]
                    {
                        0, 0, 0,
                        10, 0, 0,
                        0, 10, 0,
                        10, 10, 4
                    },
                    Indices: new[] { 0, 1, 2, 1, 3, 2 },
                    Normals: new float[]
                    {
                        0, 0, 1,
                        0.2f, 0, 0.98f,
                        0, 0.2f, 0.98f,
                        -0.2f, 0.2f, 0.959f
                    },
                    MeanCurvature: null,
                    SignedDeviation: null)
            },
            EdgeSegments: Array.Empty<float>(),
            IsoSegments: null,
            DeviationSummary: null);

        var scene = RunSta(() => MeshPreview.FromPreviewData(dataWithNormals));
        Assert.Null(scene.DeviationSurface);
        Assert.Equal(0.0, scene.DeviationScaleMm);
        Assert.Null(scene.DeviationSummary);
        Assert.Null(scene.CurvatureSurface);

        Assert.NotNull(scene.ZebraSurface);
        Assert.True(scene.ZebraSurface!.IsFrozen);
        var zebraModel = Assert.IsType<GeometryModel3D>(Assert.Single(scene.ZebraSurface.Children));
        var zebraGeom = Assert.IsType<MeshGeometry3D>(zebraModel.Geometry);
        Assert.Equal(4, zebraGeom.TextureCoordinates.Count);
        foreach (var uv in zebraGeom.TextureCoordinates)
        {
            Assert.InRange(uv.X, 0.0, 1.0);
            Assert.InRange(uv.Y, 0.0, 1.0);
        }

        // Even legacy v1 data with null normals still produces a valid frozen ZebraSurface via smooth fallback normals.
        var legacyData = new PreviewMeshData(
            Buckets: new[]
            {
                new PreviewSurfaceBucket(
                    PreviewSurfaceKind.Plane,
                    Positions: new float[] { 0, 0, 0, 10, 0, 0, 0, 10, 0, 10, 10, 5 },
                    Indices: new[] { 0, 1, 2, 1, 3, 2 },
                    Normals: null,
                    MeanCurvature: null,
                    SignedDeviation: null)
            },
            EdgeSegments: Array.Empty<float>());

        var legacyScene = RunSta(() => MeshPreview.FromPreviewData(legacyData));
        Assert.Null(legacyScene.DeviationSurface);
        Assert.NotNull(legacyScene.ZebraSurface);
        Assert.True(legacyScene.ZebraSurface!.IsFrozen);
    }

    [Fact]
    public void MainViewModel_inspection_shading_modes_are_mutually_exclusive()
    {
        var vm = new MainViewModel(new FakeFileDialogs(), new FakeConversion(), new FakeMeshProbe());
        var changed = new List<string?>();
        vm.PropertyChanged += (_, e) => changed.Add(e.PropertyName);

        Assert.False(vm.ShowDeviationMap);
        Assert.False(vm.ShowZebraStripes);
        Assert.False(vm.ShowCurvatureMap);
        Assert.False(vm.ShowSourceMesh);

        // Enabling ShowDeviationMap turns off ShowCurvatureMap, ShowZebraStripes, and ShowSourceMesh.
        vm.ShowCurvatureMap = true;
        Assert.True(vm.ShowCurvatureMap);

        vm.ShowDeviationMap = true;
        Assert.True(vm.ShowDeviationMap);
        Assert.False(vm.ShowCurvatureMap);
        Assert.False(vm.ShowZebraStripes);
        Assert.False(vm.ShowSourceMesh);

        // Enabling ShowZebraStripes turns off ShowDeviationMap and ShowCurvatureMap.
        vm.ShowZebraStripes = true;
        Assert.True(vm.ShowZebraStripes);
        Assert.False(vm.ShowDeviationMap);
        Assert.False(vm.ShowCurvatureMap);
        Assert.False(vm.ShowSourceMesh);

        // Enabling ShowCurvatureMap turns off ShowDeviationMap and ShowZebraStripes.
        vm.ShowCurvatureMap = true;
        Assert.True(vm.ShowCurvatureMap);
        Assert.False(vm.ShowDeviationMap);
        Assert.False(vm.ShowZebraStripes);
        Assert.False(vm.ShowSourceMesh);

        // Enabling ShowDeviationMap after ShowSourceMesh clears ShowSourceMesh.
        vm.ShowSourceMesh = true;
        vm.ShowDeviationMap = true;
        Assert.True(vm.ShowDeviationMap);
        Assert.False(vm.ShowSourceMesh);

        Assert.Contains(nameof(MainViewModel.ShowDeviationMap), changed);
        Assert.Contains(nameof(MainViewModel.ShowZebraStripes), changed);
    }

    [Fact]
    public async Task MainViewModel_UpdatePreviewMetrology_drives_deviation_legend_visibility_and_labels()
    {
        var conv = new FakeConversion { Result = Results.Sample(TempFiles.FacesJson()) };
        var vm = new MainViewModel(new FakeFileDialogs(), conv, new FakeMeshProbe());

        await vm.LoadFileAsync(TempFiles.Stl());
        await vm.ConvertAsync();

        var summary = new PreviewDeviationSummary(
            MinSignedMm: -0.045f,
            MaxSignedMm: 0.062f,
            MaxAbsMm: 0.062f,
            RmsMm: 0.018f,
            P50Mm: 0.010f,
            P95Mm: 0.048f,
            P99Mm: 0.059f,
            WithinToleranceShare: 0.984f,
            ToleranceMm: 0.050f,
            SampleCount: 512);

        vm.UpdatePreviewMetrology(0.200, summary);

        // Legend stays hidden until ShowDeviationMap is turned on.
        Assert.False(vm.ShowDeviationLegend);

        vm.ShowDeviationMap = true;
        Assert.True(vm.ShowDeviationLegend);

        Assert.StartsWith("+", vm.DeviationLegendMaxText);
        Assert.Contains("0.2", vm.DeviationLegendMaxText);
        Assert.Contains("mm", vm.DeviationLegendMaxText);
        Assert.DoesNotContain(",", vm.DeviationLegendMaxText);

        Assert.StartsWith("-", vm.DeviationLegendMinText);
        Assert.Contains("0.2", vm.DeviationLegendMinText);
        Assert.Contains("mm", vm.DeviationLegendMinText);
        Assert.DoesNotContain(",", vm.DeviationLegendMinText);

        Assert.False(string.IsNullOrWhiteSpace(vm.DeviationLegendWithinTolText));
        Assert.Contains("98.4", vm.DeviationLegendWithinTolText);
        Assert.Contains("%", vm.DeviationLegendWithinTolText);
        Assert.DoesNotContain(",", vm.DeviationLegendWithinTolText);

        // Viewing the source mesh hides the deviation legend.
        vm.ShowSourceMesh = true;
        Assert.False(vm.ShowDeviationLegend);

        // Switching to Zebra stripes also hides the deviation legend.
        vm.ShowZebraStripes = true;
        Assert.False(vm.ShowDeviationLegend);

        // Zero scale / cleared metrology keeps the legend hidden even when ShowDeviationMap is active.
        vm.UpdatePreviewMetrology(0.0, null);
        vm.ShowDeviationMap = true;
        Assert.False(vm.ShowDeviationLegend);
    }

    [Fact]
    public async Task MainViewModel_formats_inspector_metrology_stats_with_invariant_culture()
    {
        var previousCulture = CultureInfo.CurrentCulture;
        var previousUiCulture = CultureInfo.CurrentUICulture;
        try
        {
            // Force a comma-decimal culture (tr-TR) to prove metrology strings use InvariantCulture dots.
            var tr = CultureInfo.GetCultureInfo("tr-TR");
            CultureInfo.CurrentCulture = tr;
            CultureInfo.CurrentUICulture = tr;

            var facesPath = TempFiles.FacesJson();
            var stats = new DeviationStats(
                MinSigned: -0.012,
                MaxSigned: 0.018,
                MaxAbs: 0.018,
                MeanAbs: 0.006,
                Rms: 0.008,
                P50: 0.005,
                P95: 0.015,
                P99: 0.017,
                WithinToleranceShare: 0.965,
                ToleranceMm: 0.020,
                SampleCount: 420);

            var conv = new FakeConversion
            {
                Result = new ConversionResult
                {
                    Artifact = ArtifactCheck.Skipped("fake"),
                    StepPath = facesPath,
                    IgesPath = facesPath,
                    FacesPath = facesPath,
                    FaceCount = 6,
                    SolidCount = 1,
                    IsValidSolid = true,
                    Accepted = true,
                    Volume = 1000,
                    SurfaceDeviation = 0.018,
                    FitTolerance = 0.020,
                    ElapsedSeconds = 0.42,
                    FacetedTriangles = 0,
                    Edges = 12,
                    TriangleCount = 128,
                    Kind = "prismatic",
                    Deviation = stats,
                    Warnings = new List<string>()
                }
            };

            var vm = new MainViewModel(new FakeFileDialogs(), conv, new FakeMeshProbe());
            Assert.False(vm.HasMetrologyStats);

            await vm.LoadFileAsync(TempFiles.Stl());
            await vm.ConvertAsync();

            Assert.True(vm.HasMetrologyStats);

            Assert.Contains("0.008", vm.RmsDeviationText);
            Assert.Contains("mm", vm.RmsDeviationText);
            Assert.Contains(".", vm.RmsDeviationText);
            Assert.DoesNotContain(",", vm.RmsDeviationText);

            Assert.Contains("0.015", vm.P95DeviationText);
            Assert.Contains("mm", vm.P95DeviationText);
            Assert.Contains(".", vm.P95DeviationText);
            Assert.DoesNotContain(",", vm.P95DeviationText);

            Assert.Contains("96.5", vm.WithinToleranceText);
            Assert.Contains("%", vm.WithinToleranceText);
            Assert.Contains(".", vm.WithinToleranceText);
            Assert.DoesNotContain(",", vm.WithinToleranceText);

            Assert.Contains("-0.012", vm.SignedRangeText);
            Assert.Contains("+0.018", vm.SignedRangeText);
            Assert.Contains("mm", vm.SignedRangeText);
            Assert.Contains(".", vm.SignedRangeText);
            Assert.DoesNotContain(",", vm.SignedRangeText);
        }
        finally
        {
            CultureInfo.CurrentCulture = previousCulture;
            CultureInfo.CurrentUICulture = previousUiCulture;
        }
    }

    [Fact]
    public void ViewportPanel_Tokens_and_Inspector_xaml_wire_metrology_icons_bindings_and_accessible_names()
    {
        var tokensDoc = RepoRoot.Load(Path.Combine(RepoRoot.Path, "src", "Meshsmith.App", "Themes", "Tokens.xaml"));
        var viewportPath = Path.Combine(RepoRoot.Path, "src", "Meshsmith.App", "Views", "ViewportPanel.xaml");
        var viewportDoc = RepoRoot.Load(viewportPath);
        var viewportText = File.ReadAllText(viewportPath);
        var inspectorText = File.ReadAllText(
            Path.Combine(RepoRoot.Path, "src", "Meshsmith.App", "Views", "InspectorPanel.xaml"));

        // Tokens.xaml exposes stroke-only StreamGeometry icons for Deviation Map and Zebra Stripes.
        string? FindResourceData(XDocument doc, string key) =>
            doc.Descendants()
               .FirstOrDefault(e => e.Name.LocalName == "StreamGeometry"
                                 && e.Attributes().FirstOrDefault(a => a.Name.LocalName == "Key")?.Value == key)
               ?.Value;

        Assert.False(string.IsNullOrWhiteSpace(FindResourceData(tokensDoc, "IconDeviationMap")),
            "IconDeviationMap StreamGeometry is missing from Tokens.xaml.");
        Assert.False(string.IsNullOrWhiteSpace(FindResourceData(tokensDoc, "IconZebra")),
            "IconZebra StreamGeometry is missing from Tokens.xaml.");

        // ViewportPanel.xaml wires both ToggleButtons with their icons and explicit AutomationProperties.Name.
        var toggles = viewportDoc.Descendants().Where(e => e.Name.LocalName == "ToggleButton").ToList();

        var deviationToggle = toggles.FirstOrDefault(t =>
            t.Attribute("IsChecked")?.Value.Contains("ShowDeviationMap", StringComparison.Ordinal) == true);
        Assert.NotNull(deviationToggle);
        Assert.Contains("IconDeviationMap", deviationToggle!.ToString(), StringComparison.Ordinal);
        var deviationName = deviationToggle.Attributes()
            .FirstOrDefault(a => a.Name.LocalName == "AutomationProperties.Name")?.Value;
        Assert.False(string.IsNullOrWhiteSpace(deviationName),
            "ShowDeviationMap ToggleButton must define AutomationProperties.Name.");

        var zebraToggle = toggles.FirstOrDefault(t =>
            t.Attribute("IsChecked")?.Value.Contains("ShowZebraStripes", StringComparison.Ordinal) == true);
        Assert.NotNull(zebraToggle);
        Assert.Contains("IconZebra", zebraToggle!.ToString(), StringComparison.Ordinal);
        var zebraName = zebraToggle.Attributes()
            .FirstOrDefault(a => a.Name.LocalName == "AutomationProperties.Name")?.Value;
        Assert.False(string.IsNullOrWhiteSpace(zebraName),
            "ShowZebraStripes ToggleButton must define AutomationProperties.Name.");

        // ViewportPanel.xaml wires the floating ±mm deviation legend bindings.
        Assert.Contains("ShowDeviationLegend", viewportText, StringComparison.Ordinal);
        Assert.Contains("DeviationLegendMaxText", viewportText, StringComparison.Ordinal);
        Assert.Contains("DeviationLegendMinText", viewportText, StringComparison.Ordinal);
        Assert.Contains("DeviationLegendWithinTolText", viewportText, StringComparison.Ordinal);

        // InspectorPanel.xaml wires the metrology summary bindings.
        Assert.Contains("HasMetrologyStats", inspectorText, StringComparison.Ordinal);
        Assert.Contains("RmsDeviationText", inspectorText, StringComparison.Ordinal);
        Assert.Contains("P95DeviationText", inspectorText, StringComparison.Ordinal);
        Assert.Contains("WithinToleranceText", inspectorText, StringComparison.Ordinal);
        Assert.Contains("SignedRangeText", inspectorText, StringComparison.Ordinal);
    }

    [Fact]
    public void ViewportPanel_switches_between_shaded_deviation_and_zebra_models_without_moving_camera()
    {
        var previewPath = Path.Combine(Path.GetTempPath(), $"meshsmith-vp-metrology-{Guid.NewGuid():N}.bin");
        try
        {
            var summary = new PreviewDeviationSummary(
                MinSignedMm: -0.05f,
                MaxSignedMm: 0.08f,
                MaxAbsMm: 0.08f,
                RmsMm: 0.025f,
                P50Mm: 0.015f,
                P95Mm: 0.06f,
                P99Mm: 0.075f,
                WithinToleranceShare: 0.92f,
                ToleranceMm: 0.05f,
                SampleCount: 4);

            var data = new PreviewMeshData(
                Buckets: new[]
                {
                    new PreviewSurfaceBucket(
                        PreviewSurfaceKind.Nurbs,
                        Positions: new float[] { 0, 0, 0, 10, 0, 0, 0, 10, 2, 10, 10, 0 },
                        Indices: new[] { 0, 1, 2, 1, 3, 2 },
                        Normals: new float[] { 0, 0, 1, 0.2f, 0, 0.98f, 0, 0.2f, 0.98f, 0, 0, 1 },
                        MeanCurvature: new float[] { -0.1f, 0.0f, 0.05f, 0.1f },
                        SignedDeviation: new float[] { -0.05f, 0.0f, 0.03f, 0.08f })
                },
                EdgeSegments: new float[] { 0, 0, 0, 10, 0, 0 },
                IsoSegments: new float[] { 5, 0, 0, 5, 10, 1 },
                DeviationSummary: summary);
            PreviewMeshCodec.Write(previewPath, data);

            var facesPath = TempFiles.FacesJson(planes: 1);
            var stlPath = TempFiles.Stl();

            RunStaWithDispatcher(() =>
            {
                EnsureAppResources();

                var conv = new FakeConversion
                {
                    Result = new ConversionResult
                    {
                        Artifact = ArtifactCheck.Skipped("fake"),
                        StepPath = facesPath,
                        IgesPath = "",
                        FacesPath = facesPath,
                        PreviewPath = previewPath,
                        FaceCount = 1,
                        SolidCount = 1,
                        IsValidSolid = true,
                        Accepted = true,
                        Volume = 100,
                        SurfaceDeviation = 0.08,
                        FitTolerance = 0.05,
                        ElapsedSeconds = 0.5,
                        FacetedTriangles = 0,
                        Edges = 4,
                        TriangleCount = 2,
                        Kind = "freeform",
                        Warnings = new List<string>()
                    }
                };

                var vm = new MainViewModel(
                    new FakeFileDialogs(),
                    conv,
                    new FakeMeshProbe(),
                    SynchronizationContext.Current);

                var panel = new ViewportPanel { DataContext = vm };
                var viewport = FindChild<HelixViewport3D>(panel);
                Assert.NotNull(viewport);

                Pump(vm.LoadFileAsync(stlPath));
                Pump(panel.WaitForPreviewAsync());

                Pump(vm.ConvertAsync());
                var pending = panel.WaitForPreviewAsync();
                Pump(pending);
                Assert.True(pending.IsCompletedSuccessfully);

                var sceneVisual = viewport!.Children.OfType<ModelVisual3D>()
                    .FirstOrDefault(v => v.Content is Model3DGroup g && g.Children.OfType<GeometryModel3D>().Any());
                Assert.NotNull(sceneVisual);
                var shadedContent = Assert.IsType<Model3DGroup>(sceneVisual!.Content);

                var cam = Assert.IsType<PerspectiveCamera>(viewport.Camera);
                var camBefore = cam.Position;

                // Deviation heatmap swaps Model3DGroup, enables legend, and keeps camera fixed.
                Assert.False(vm.ShowDeviationLegend);
                vm.ShowDeviationMap = true;
                var deviationContent = Assert.IsType<Model3DGroup>(sceneVisual.Content);
                Assert.NotSame(shadedContent, deviationContent);
                Assert.True(vm.ShowDeviationLegend);
                Assert.Equal(camBefore, cam.Position);

                // Zebra stripes swap Model3DGroup, mutually exclude deviation map, hide legend, and keep camera fixed.
                vm.ShowZebraStripes = true;
                Assert.False(vm.ShowDeviationMap);
                Assert.False(vm.ShowDeviationLegend);
                var zebraContent = Assert.IsType<Model3DGroup>(sceneVisual.Content);
                Assert.NotSame(shadedContent, zebraContent);
                Assert.NotSame(deviationContent, zebraContent);
                Assert.Equal(camBefore, cam.Position);

                // Turning off Zebra stripes restores the default shaded surface.
                vm.ShowZebraStripes = false;
                Assert.Same(shadedContent, sceneVisual.Content);
                Assert.Equal(camBefore, cam.Position);
            });
        }
        finally
        {
            if (File.Exists(previewPath)) File.Delete(previewPath);
        }
    }

    private static void EnsureAppResources()
    {
        if (Application.Current is null)
            _ = new Application { ShutdownMode = ShutdownMode.OnExplicitShutdown };

        var merged = Application.Current!.Resources.MergedDictionaries;
        if (merged.Count > 0) return;

        var tokensUri = new Uri("pack://application:,,,/Meshsmith.App;component/Themes/Tokens.xaml", UriKind.Absolute);
        var controlsUri = new Uri("pack://application:,,,/Meshsmith.App;component/Themes/Controls.xaml", UriKind.Absolute);
        merged.Add(new ResourceDictionary { Source = tokensUri });
        merged.Add(new ResourceDictionary { Source = controlsUri });
    }

    private static void Pump(Task task)
    {
        if (task.IsCompleted)
        {
            task.GetAwaiter().GetResult();
            return;
        }
        var frame = new DispatcherFrame();
        task.ContinueWith(_ => frame.Continue = false, TaskScheduler.FromCurrentSynchronizationContext());
        Dispatcher.PushFrame(frame);
        task.GetAwaiter().GetResult();
    }

    private static T? FindChild<T>(DependencyObject root) where T : DependencyObject
    {
        foreach (var child in LogicalTreeHelper.GetChildren(root))
        {
            if (child is T match) return match;
            if (child is DependencyObject dep)
            {
                var nested = FindChild<T>(dep);
                if (nested is not null) return nested;
            }
        }
        return null;
    }

    private static T RunSta<T>(Func<T> factory)
    {
        T result = default!;
        Exception? failure = null;

        var thread = new Thread(() =>
        {
            try { result = factory(); }
            catch (Exception ex) { failure = ex; }
        });
        thread.SetApartmentState(ApartmentState.STA);
        thread.Start();
        thread.Join();

        if (failure is not null) throw new InvalidOperationException("STA worker failed", failure);
        return result;
    }

    private static void RunStaWithDispatcher(Action action)
    {
        Exception? failure = null;

        var thread = new Thread(() =>
        {
            var dispatcher = Dispatcher.CurrentDispatcher;
            SynchronizationContext.SetSynchronizationContext(new DispatcherSynchronizationContext(dispatcher));
            try
            {
                action();
            }
            catch (Exception ex)
            {
                failure = ex;
            }
            finally
            {
                dispatcher.InvokeShutdown();
            }
        });
        thread.SetApartmentState(ApartmentState.STA);
        thread.Start();
        thread.Join();

        if (failure is not null) throw new InvalidOperationException("STA dispatcher test failed", failure);
    }
}
