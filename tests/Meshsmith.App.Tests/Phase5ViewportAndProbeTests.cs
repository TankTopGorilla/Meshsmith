using System.IO;
using Meshsmith.App.Services;
using Meshsmith.App.ViewModels;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Import;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Report;

namespace Meshsmith.App.Tests;

public class Phase5ViewportAndProbeTests
{
    private sealed class CancellableProbe : IMeshProbe
    {
        public TaskCompletionSource<bool> Started { get; } =
            new(TaskCreationOptions.RunContinuationsAsynchronously);

        public MeshInfo Describe(string path) => new(100, 10, 10, 10);

        public MeshProbeResult Probe(string path, MeshReadOptions? options = null,
                                     CancellationToken cancellationToken = default)
        {
            Started.TrySetResult(true);
            cancellationToken.WaitHandle.WaitOne(TimeSpan.FromSeconds(5));
            cancellationToken.ThrowIfCancellationRequested();
            return new MeshProbeResult(new MeshInfo(100, 10, 10, 10));
        }
    }

    [Fact]
    public async Task LoadFileAsync_can_be_cancelled_mid_probe_without_error()
    {
        var probe = new CancellableProbe();
        var vm = new MainViewModel(new FakeFileDialogs(), new FakeConversion(), probe);

        var loading = vm.LoadFileAsync(TempFiles.Stl());
        await probe.Started.Task;

        Assert.True(vm.IsBusy);
        Assert.True(vm.CanCancel);

        vm.Cancel();
        await loading;

        Assert.False(vm.IsBusy);
        Assert.False(vm.CanCancel);
        Assert.False(vm.HasError);
        Assert.Equal("Load cancelled", vm.StatusRight);
        Assert.Equal("READY", vm.StageText);
    }

    [Fact]
    public void MeshProbe_BuildProbeResult_caps_preview_triangles_for_dense_scans()
    {
        const int triCount = 250_000;
        var pts = new Vec3[triCount * 3];
        for (int t = 0; t < triCount; t++)
        {
            double x = t * 0.001;
            pts[t * 3 + 0] = new Vec3(x, 0, 0);
            pts[t * 3 + 1] = new Vec3(x + 0.5, 10, 0);
            pts[t * 3 + 2] = new Vec3(x, 0, 20);
        }

        var result = MeshProbe.BuildProbeResult(new TriangleSoup { Points = pts });

        Assert.Equal(triCount, result.Info.TriangleCount);
        Assert.InRange(result.Info.SizeY, 9.99, 10.01);
        Assert.InRange(result.Info.SizeZ, 19.99, 20.01);
        Assert.NotNull(result.Preview);
        Assert.Equal(triCount, result.Preview!.OriginalTriangleCount);
        Assert.True(result.Preview.PreviewTriangleCount <= MeshProbe.MaxPreviewTriangles);
        Assert.True(result.Preview.PreviewTriangleCount > 0);
        Assert.Equal(result.Preview.PreviewTriangleCount * 9, result.Preview.Positions.Length);
        Assert.Equal(result.Preview.PreviewTriangleCount * 3, result.Preview.Indices.Length);
    }

    [Fact]
    public async Task MainViewModel_viewport_toggles_default_and_reset_ShowSourceMesh_on_new_result()
    {
        var faces = TempFiles.FacesJson(planes: 4);
        var conv = new FakeConversion { Result = Results.Sample(faces) };
        var vm = new MainViewModel(new FakeFileDialogs(), conv, new FakeMeshProbe());

        Assert.False(vm.ShowSourceMesh);
        Assert.True(vm.ShowEdges);

        await vm.LoadFileAsync(TempFiles.Stl());
        vm.ShowSourceMesh = true;
        vm.ShowEdges = false;

        await vm.ConvertAsync();

        // After conversion completes, the newly built B-Rep should be shown first (Before toggle reset)
        // while the user's CAD edges preference stays intact.
        Assert.False(vm.ShowSourceMesh);
        Assert.False(vm.ShowEdges);
    }

    [Fact]
    public void MeshPreview_FromPreviewFile_builds_frozen_surface_and_edges_without_occt()
    {
        var path = Path.Combine(Path.GetTempPath(), $"meshsmith-p5-app-{Guid.NewGuid():N}.bin");
        try
        {
            var data = new PreviewMeshData(
                Buckets: new[]
                {
                    new PreviewSurfaceBucket(PreviewSurfaceKind.Plane, new float[] { 0, 0, 0, 1, 0, 0, 0, 1, 0 }, new[] { 0, 1, 2 }),
                    new PreviewSurfaceBucket(PreviewSurfaceKind.Torus, new float[] { 0, 0, 1, 1, 0, 1, 0, 1, 1 }, new[] { 0, 1, 2 }),
                    new PreviewSurfaceBucket(PreviewSurfaceKind.Sphere, new float[] { 0, 0, 2, 1, 0, 2, 0, 1, 2 }, new[] { 0, 1, 2 }),
                    new PreviewSurfaceBucket(PreviewSurfaceKind.Nurbs, new float[] { 0, 0, 3, 1, 0, 3, 0, 1, 3 }, new[] { 0, 1, 2 })
                },
                EdgeSegments: new float[] { 0, 0, 0, 1, 0, 0, 1, 0, 0, 0, 1, 0 });

            PreviewMeshCodec.Write(path, data);
            var scene = MeshPreview.FromPreviewFile(path);

            Assert.True(scene.Surface.IsFrozen);
            Assert.Equal(4, scene.Surface.Children.Count);
            Assert.True(scene.Edges.IsFrozen);
            Assert.Equal(4, scene.Edges.Count);
        }
        finally
        {
            if (File.Exists(path)) File.Delete(path);
        }
    }

    [Fact]
    public void ViewportPanel_xaml_wires_ShowSourceMesh_and_ShowEdges_toggles()
    {
        var xaml = File.ReadAllText(
            Path.Combine(RepoRoot.Path, "src", "Meshsmith.App", "Views", "ViewportPanel.xaml"));

        Assert.Contains("IsChecked=\"{Binding ShowSourceMesh, Mode=TwoWay}\"", xaml);
        Assert.Contains("IsChecked=\"{Binding ShowEdges, Mode=TwoWay}\"", xaml);
        Assert.Contains("IconCompare", xaml);
        Assert.Contains("IconWireframe", xaml);
    }
}
