using System.IO;
using System.Threading;
using System.Windows;
using System.Windows.Media;
using System.Windows.Media.Media3D;
using System.Windows.Threading;
using HelixToolkit.Wpf;
using Meshsmith.App.Services;
using Meshsmith.App.ViewModels;
using Meshsmith.App.Views;
using Meshsmith.Core.Export;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Report;

namespace Meshsmith.App.Tests;

[Collection("WpfApplication")]
public class ViewportClassAInspectionTests
{
    [Fact]
    public void MeshPreview_FromPreviewFile_populates_normals_iso_edges_and_curvature_surface()
    {
        var path = Path.Combine(Path.GetTempPath(), $"meshsmith-classa-{Guid.NewGuid():N}.bin");
        try
        {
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
                            0, 0, 1,
                            0.1f, 0, 0.995f,
                            0, 0.1f, 0.995f,
                            0, 0, 1
                        },
                        MeanCurvature: new float[] { -0.08f, 0.0f, 0.04f, 0.08f })
                },
                EdgeSegments: new float[] { 0, 0, 0, 10, 0, 0 },
                IsoSegments: new float[] { 5, 0, 0, 5, 10, 1, 0, 5, 1, 10, 5, 0 });

            PreviewMeshCodec.Write(path, data);
            var scene = RunSta(() => MeshPreview.FromPreviewFile(path));

            Assert.True(scene.Surface.IsFrozen);
            var shadedModel = Assert.IsType<GeometryModel3D>(Assert.Single(scene.Surface.Children));
            var shadedGeom = Assert.IsType<MeshGeometry3D>(shadedModel.Geometry);
            Assert.Equal(4, shadedGeom.Normals.Count);
            foreach (var n in shadedGeom.Normals)
                Assert.InRange(n.Length, 0.995, 1.005);

            Assert.NotNull(scene.IsoEdges);
            Assert.True(scene.IsoEdges!.IsFrozen);
            Assert.Equal(4, scene.IsoEdges.Count);

            Assert.NotNull(scene.CurvatureSurface);
            Assert.True(scene.CurvatureSurface!.IsFrozen);
            var curvModel = Assert.IsType<GeometryModel3D>(Assert.Single(scene.CurvatureSurface.Children));
            var curvGeom = Assert.IsType<MeshGeometry3D>(curvModel.Geometry);
            Assert.Equal(4, curvGeom.Normals.Count);
            Assert.Equal(4, curvGeom.TextureCoordinates.Count);

            // Concave vertex maps below 0.5, flat maps at 0.5, convex maps above 0.5.
            Assert.True(curvGeom.TextureCoordinates[0].X < 0.45);
            Assert.InRange(curvGeom.TextureCoordinates[1].X, 0.49, 0.51);
            Assert.True(curvGeom.TextureCoordinates[3].X > 0.55);

            var matGroup = Assert.IsType<MaterialGroup>(curvModel.Material);
            var diffuse = Assert.IsType<DiffuseMaterial>(matGroup.Children[0]);
            var gradient = Assert.IsType<LinearGradientBrush>(diffuse.Brush);
            Assert.Equal(5, gradient.GradientStops.Count);
        }
        finally
        {
            if (File.Exists(path)) File.Delete(path);
        }
    }

    [Fact]
    public void MeshPreview_FromPreviewFile_computes_smooth_fallback_normals_when_bucket_normals_are_null()
    {
        var path = Path.Combine(Path.GetTempPath(), $"meshsmith-fallback-nrm-{Guid.NewGuid():N}.bin");
        try
        {
            // Bent two-triangle quad sharing diagonal (1,2) so smooth vertex normals tilt off +Z.
            var data = new PreviewMeshData(
                Buckets: new[]
                {
                    new PreviewSurfaceBucket(
                        PreviewSurfaceKind.Nurbs,
                        Positions: new float[]
                        {
                            0, 0, 0,
                            10, 0, 0,
                            0, 10, 0,
                            10, 10, 5
                        },
                        Indices: new[] { 0, 1, 2, 1, 3, 2 },
                        Normals: null,
                        MeanCurvature: null)
                },
                EdgeSegments: Array.Empty<float>());

            PreviewMeshCodec.Write(path, data);
            var scene = RunSta(() => MeshPreview.FromPreviewFile(path));

            var model = Assert.IsType<GeometryModel3D>(Assert.Single(scene.Surface.Children));
            var geom = Assert.IsType<MeshGeometry3D>(model.Geometry);
            Assert.Equal(4, geom.Normals.Count);
            foreach (var n in geom.Normals)
                Assert.InRange(n.Length, 0.995, 1.005);
            Assert.Null(scene.CurvatureSurface);
        }
        finally
        {
            if (File.Exists(path)) File.Delete(path);
        }
    }

    [Fact]
    public void MainViewModel_ShowIsoCurves_and_ShowCurvatureMap_default_false_and_raise_notifications()
    {
        var vm = new MainViewModel(new FakeFileDialogs(), new FakeConversion(), new FakeMeshProbe());
        var changed = new List<string?>();
        vm.PropertyChanged += (_, e) => changed.Add(e.PropertyName);

        Assert.False(vm.ShowIsoCurves);
        Assert.False(vm.ShowCurvatureMap);

        vm.ShowIsoCurves = true;
        vm.ShowCurvatureMap = true;

        Assert.True(vm.ShowIsoCurves);
        Assert.True(vm.ShowCurvatureMap);
        Assert.Contains(nameof(MainViewModel.ShowIsoCurves), changed);
        Assert.Contains(nameof(MainViewModel.ShowCurvatureMap), changed);
    }

    [Fact]
    public void ViewportPanel_xaml_wires_iso_curves_and_curvature_map_toggles()
    {
        var xaml = File.ReadAllText(
            Path.Combine(RepoRoot.Path, "src", "Meshsmith.App", "Views", "ViewportPanel.xaml"));

        Assert.Contains("IsChecked=\"{Binding ShowIsoCurves, Mode=TwoWay}\"", xaml);
        Assert.Contains("IsChecked=\"{Binding ShowCurvatureMap, Mode=TwoWay}\"", xaml);
        Assert.Contains("IconIsoCurves", xaml);
        Assert.Contains("IconCurvatureMap", xaml);
    }

    [Fact]
    public void ViewportPanel_WaitForPreviewAsync_awaits_result_load_and_toggles_iso_and_curvature_overlays()
    {
        var previewPath = Path.Combine(Path.GetTempPath(), $"meshsmith-vp-test-{Guid.NewGuid():N}.bin");
        try
        {
            var data = new PreviewMeshData(
                Buckets: new[]
                {
                    new PreviewSurfaceBucket(
                        PreviewSurfaceKind.Nurbs,
                        Positions: new float[] { 0, 0, 0, 10, 0, 0, 0, 10, 2, 10, 10, 0 },
                        Indices: new[] { 0, 1, 2, 1, 3, 2 },
                        Normals: new float[] { 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1 },
                        MeanCurvature: new float[] { -0.1f, 0.0f, 0.05f, 0.1f })
                },
                EdgeSegments: new float[] { 0, 0, 0, 10, 0, 0 },
                IsoSegments: new float[] { 5, 0, 0, 5, 10, 1 });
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
                        SurfaceDeviation = 0.01,
                        FitTolerance = 0.02,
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

                // Shaded result model should now be loaded in the viewport (skip SunLight's Model3DGroup).
                var sceneVisual = viewport!.Children.OfType<ModelVisual3D>()
                    .FirstOrDefault(v => v.Content is Model3DGroup g && g.Children.OfType<GeometryModel3D>().Any());
                Assert.NotNull(sceneVisual);
                var shadedContent = Assert.IsType<Model3DGroup>(sceneVisual!.Content);

                // Camera before toggling Curvature Map — must remain untouched on toggle.
                var cam = Assert.IsType<PerspectiveCamera>(viewport.Camera);
                var camBefore = cam.Position;

                // Iso-curves default off, attach on toggle with #7DD3FC color.
                Color isoColor = Color.FromRgb(0x7D, 0xD3, 0xFC);
                Assert.DoesNotContain(viewport.Children.OfType<LinesVisual3D>(), l => l.Color == isoColor);

                vm.ShowIsoCurves = true;
                Assert.Contains(viewport.Children.OfType<LinesVisual3D>(), l => l.Color == isoColor);

                // Curvature map swaps Model3DGroup content without moving the camera.
                vm.ShowCurvatureMap = true;
                var curvatureContent = Assert.IsType<Model3DGroup>(sceneVisual.Content);
                Assert.NotSame(shadedContent, curvatureContent);
                Assert.Equal(camBefore, cam.Position);

                // Turning off ShowCurvatureMap restores the shaded result surface.
                vm.ShowCurvatureMap = false;
                Assert.Same(shadedContent, sceneVisual.Content);

                // Toggling ShowSourceMesh hides iso-curves while viewing the source mesh.
                vm.ShowSourceMesh = true;
                Assert.DoesNotContain(viewport.Children.OfType<LinesVisual3D>(), l => l.Color == isoColor);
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
