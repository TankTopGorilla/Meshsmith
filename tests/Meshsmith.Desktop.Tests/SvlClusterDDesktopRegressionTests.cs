using System.Diagnostics;
using System.IO.Compression;
using System.Numerics;
using System.Reflection;
using System.Text;
using System.Xml.Linq;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Headless.XUnit;
using Avalonia.Input;
using Meshsmith.Core.Export;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Import;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Report;
using Meshsmith.Desktop.Controls;
using Meshsmith.Desktop.Services;
using Meshsmith.Desktop.ViewModels;
using Meshsmith.Desktop.Views;

namespace Meshsmith.Desktop.Tests;

public sealed class SvlClusterDDesktopRegressionTests
{
    private sealed class NoOpDialogService : IDesktopDialogService
    {
        public Task<string?> PickOpenMeshAsync() => Task.FromResult<string?>(null);
        public Task<string?> PickSaveStepAsync(string suggestedName) => Task.FromResult<string?>(null);
        public Task<string?> PickSaveIgesAsync(string suggestedName) => Task.FromResult<string?>(null);
        public Task<string?> PickSaveHtmlReportAsync(string suggestedName) => Task.FromResult<string?>(null);
        public Task<string?> PickFolderAsync(string title) => Task.FromResult<string?>(null);
    }

    private sealed class StubProbe : IDesktopMeshProbe
    {
        public DesktopMeshProbeResult Probe(string path, InputUnitMode unitMode = InputUnitMode.Auto, CancellationToken cancellationToken = default)
        {
            var info = new DesktopMeshInfo(12, 20, 20, 20);
            var preview = new SourcePreviewMesh(
                new float[] { 0, 0, 0, 20, 0, 0, 0, 20, 0 },
                new[] { 0, 1, 2 },
                12,
                1);
            return new DesktopMeshProbeResult(info, preview, "STL", 1.0, "STL · mm", Array.Empty<string>(), null);
        }
    }

    private sealed class ControlledConverter : IDesktopConversionService
    {
        public TaskCompletionSource<bool> Started { get; } = new(TaskCreationOptions.RunContinuationsAsynchronously);
        public TaskCompletionSource<ConversionResult> Release { get; } = new(TaskCreationOptions.RunContinuationsAsynchronously);
        public IProgress<DesktopConversionProgress>? CapturedProgress { get; private set; }
        public bool WasCancelled { get; private set; }

        public async Task<ConversionResult> ConvertAsync(
            string inputPath,
            DesktopConversionSettings settings,
            IProgress<DesktopConversionProgress> progress,
            CancellationToken cancellationToken)
        {
            CapturedProgress = progress;
            progress.Report(new DesktopConversionProgress("recognising", 0.35, Detail: "old-run", ResolvedMode: "Hybrid"));
            Started.TrySetResult(true);

            using var reg = cancellationToken.Register(() =>
            {
                WasCancelled = true;
                Release.TrySetCanceled(cancellationToken);
            });

            return await Release.Task.ConfigureAwait(false);
        }
    }

    // ── DC-2: Clear datum/holes on load & clear; gate --datum-normal on Datum321 ──

    [Fact]
    public async Task DC2_LoadFile_and_Clear_wipe_custom_datum_and_locked_holes()
    {
        var vm = new MainViewModel(new NoOpDialogService(), new ControlledConverter(), new StubProbe());
        await vm.LoadFileAsync("partA.stl");

        vm.SetCustomDatumNormal(new[] { 0.0, 0.0, 1.0 }, "Plane");
        vm.AddLockedHoleCenter(10.0, 20.0, 30.0);
        Assert.True(vm.HasCustomDatumNormal);
        Assert.Equal(1, vm.LockedHoleCount);

        await vm.LoadFileAsync("partB.stl");
        Assert.False(vm.HasCustomDatumNormal);
        Assert.Null(vm.CustomDatumNormal);
        Assert.Equal(0, vm.LockedHoleCount);

        vm.SetCustomDatumNormal(new[] { 1.0, 0.0, 0.0 }, "Plane");
        vm.AddLockedHoleCenter(5.0, 6.0, 7.0);
        Assert.True(vm.HasCustomDatumNormal);
        Assert.Equal(1, vm.LockedHoleCount);

        vm.Clear();
        Assert.False(vm.HasCustomDatumNormal);
        Assert.Null(vm.CustomDatumNormal);
        Assert.Equal(0, vm.LockedHoleCount);
    }

    [Fact]
    public void DC2_DatumNormalOverride_is_gated_on_AlignmentMode_Datum321()
    {
        var vm = new MainViewModel(new NoOpDialogService(), new ControlledConverter(), new StubProbe());
        vm.SetCustomDatumNormal(new[] { 0.0, 1.0, 0.0 }, "Plane");
        Assert.Equal(AlignmentMode.Datum321, vm.Alignment);
        Assert.NotNull(vm.BuildConversionSettings().DatumNormalOverride);

        vm.Alignment = AlignmentMode.None;
        Assert.Null(vm.BuildConversionSettings().DatumNormalOverride);

        vm.Alignment = AlignmentMode.Pca;
        Assert.Null(vm.BuildConversionSettings().DatumNormalOverride);

        var argsNone = DesktopWorkerService.BuildArguments(
            "in.stl", "work",
            new DesktopConversionSettings(Alignment: AlignmentMode.None, DatumNormalOverride: new[] { 0.0, 0.0, 1.0 }),
            "ms-test");
        Assert.DoesNotContain("--datum-normal", argsNone);

        var argsPca = DesktopWorkerService.BuildArguments(
            "in.stl", "work",
            new DesktopConversionSettings(Alignment: AlignmentMode.Pca, DatumNormalOverride: new[] { 0.0, 0.0, 1.0 }),
            "ms-test");
        Assert.DoesNotContain("--datum-normal", argsPca);

        var argsDatum = DesktopWorkerService.BuildArguments(
            "in.stl", "work",
            new DesktopConversionSettings(Alignment: AlignmentMode.Datum321, DatumNormalOverride: new[] { 0.0, 0.0, 1.0 }),
            "ms-test");
        Assert.Contains("--datum-normal", argsDatum);
    }

    // ── DC-3: Extreme projected coordinates > 1e10f do not wrap int bounds or steps ──

    [Fact]
    public void DC3_Extreme_near_plane_projected_coordinates_rasterize_without_int_overflow()
    {
        // Camera at eye = (0, -10, 0) looking along +Y (yaw=-90, pitch=0, target=(0,0,0), distance=10).
        // NearZ = max(10 * 0.002, 1e-4) = 0.02. Place a giant triangle right at y = -10 + 0.021 (just in front of NearZ)
        // with huge X/Z extents so projected screen coordinates exceed 1e10f.
        var camera = new CadCamera
        {
            TargetX = 0,
            TargetY = 0,
            TargetZ = 0,
            Distance = 10.0,
            YawDeg = -90.0,
            PitchDeg = 0.0,
            IsOrthographic = false
        };

        float yNear = -9.978f;
        var bucket = new PreviewSurfaceBucket(
            PreviewSurfaceKind.Plane,
            Positions: new float[]
            {
                -1e8f, yNear, -1e8f,
                 1e8f, yNear, -1e8f,
                 0f,   yNear,  1e8f
            },
            Indices: new[] { 0, 1, 2 },
            Normals: new float[] { 0, -1, 0, 0, -1, 0, 0, -1, 0 });

        var preview = new PreviewMeshData(
            Buckets: new[] { bucket },
            EdgeSegments: new float[] { -1e8f, yNear, 0f, 1e8f, yNear, 0f },
            IsoSegments: new float[] { 0f, yNear, -1e8f, 0f, yNear, 1e8f });

        var source = new SourcePreviewMesh(bucket.Positions, bucket.Indices, 1, 1);
        var scene = new CadSceneData(preview, source);

        var solidResult = CadSoftwareRenderer.Render(120, 90, scene, camera,
            new CadRenderOptions(CadDisplayMode.Solid, ShowBoundaryEdges: true, ShowIsoCurves: true, ShowGrid: false, ShowAxes: false));
        Assert.True(solidResult.ShadedPixelCount > 1000, $"Expected rasterized pixels, got {solidResult.ShadedPixelCount}");
        Assert.True(solidResult.EdgePixelCount > 10, $"Expected clipped edge pixels, got {solidResult.EdgePixelCount}");

        var sourceResult = CadSoftwareRenderer.Render(120, 90, scene, camera,
            new CadRenderOptions(CadDisplayMode.SourceMesh, ShowGrid: false, ShowAxes: false));
        Assert.True(sourceResult.ShadedPixelCount > 1000, $"Expected source mesh pixels, got {sourceResult.ShadedPixelCount}");
    }

    // ── DC-4: Short cross-platform pipe name <= 20 chars ──

    [Fact]
    public void DC4_CreatePipeName_stays_within_20_chars_and_handles_long_unix_tmpdir()
    {
        string winPipe = DesktopWorkerService.CreatePipeName(isWindowsOverride: true);
        Assert.StartsWith("ms-", winPipe, StringComparison.Ordinal);
        Assert.True(winPipe.Length <= 20, $"Expected pipe length <= 20, got {winPipe.Length} ({winPipe})");

        string unixShort = DesktopWorkerService.CreatePipeName(tempPathOverride: "/tmp/", isWindowsOverride: false);
        Assert.StartsWith("ms-", unixShort, StringComparison.Ordinal);
        Assert.True(unixShort.Length <= 20, $"Expected pipe length <= 20, got {unixShort.Length} ({unixShort})");

        string longMacTmp = "/var/folders/ab/cdefghijklmnopqrstuvwxyz0123456789abcdefghijklm/T/subdir123/";
        Assert.True(longMacTmp.Length > 70);
        string unixLong = DesktopWorkerService.CreatePipeName(tempPathOverride: longMacTmp, isWindowsOverride: false);
        Assert.StartsWith("/tmp/ms-", unixLong, StringComparison.Ordinal);
        Assert.True(unixLong.Length <= 20, $"Expected pipe length <= 20, got {unixLong.Length} ({unixLong})");
    }

    // ── DC-5: Pre-connect startup cancel returns fast & removes workDir; window closing cancels VM ──

    [Fact]
    public async Task DC5_Startup_cancellation_returns_quickly_and_removes_workDir()
    {
        string tempRoot = Path.Combine(Path.GetTempPath(), $"meshsmith-dc5-desk-{Guid.NewGuid():N}");
        Directory.CreateDirectory(tempRoot);

        try
        {
            // Create a fake worker script that creates --work dir and sleeps without connecting to the pipe.
            string scriptPath;
            if (OperatingSystem.IsWindows())
            {
                scriptPath = Path.Combine(tempRoot, "hang-worker.cmd");
                File.WriteAllText(
                    scriptPath,
                    "@echo off\r\n" +
                    "mkdir \"%~6\" 2>nul\r\n" +
                    "echo sentinel > \"%~6\\sentinel.txt\"\r\n" +
                    "ping -n 30 127.0.0.1 >nul\r\n",
                    Encoding.ASCII);
            }
            else
            {
                scriptPath = Path.Combine(tempRoot, "hang-worker.sh");
                File.WriteAllText(
                    scriptPath,
                    "#!/bin/sh\n" +
                    "mkdir -p \"$6\" 2>/dev/null\n" +
                    "printf 'sentinel\\n' > \"$6/sentinel.txt\"\n" +
                    "exec sleep 30\n",
                    Encoding.ASCII);
                File.SetUnixFileMode(
                    scriptPath,
                    UnixFileMode.UserRead | UnixFileMode.UserWrite | UnixFileMode.UserExecute |
                    UnixFileMode.GroupRead | UnixFileMode.GroupExecute |
                    UnixFileMode.OtherRead | UnixFileMode.OtherExecute);
            }

            string workRoot = Path.Combine(tempRoot, "workroot");
            Directory.CreateDirectory(workRoot);

            var service = new DesktopWorkerService(
                workerPath: scriptPath,
                connectWithin: TimeSpan.FromSeconds(30),
                workRoot: workRoot,
                log: _ => { });

            using var cts = new CancellationTokenSource(TimeSpan.FromMilliseconds(250));
            var sw = Stopwatch.StartNew();

            await Assert.ThrowsAnyAsync<OperationCanceledException>(() =>
                service.ConvertAsync(
                    "dummy.stl",
                    new DesktopConversionSettings(),
                    new Progress<DesktopConversionProgress>(_ => { }),
                    cts.Token));

            sw.Stop();
            Assert.True(sw.Elapsed < TimeSpan.FromSeconds(3),
                $"Expected fast pre-connect cancellation (< 3s), took {sw.Elapsed.TotalSeconds:0.00}s.");

            // Allow brief process teardown and confirm no work directory remains.
            Assert.Empty(Directory.GetDirectories(workRoot));
        }
        finally
        {
            try { Directory.Delete(tempRoot, recursive: true); } catch { }
        }
    }

    [AvaloniaFact]
    public async Task DC5_MainWindow_closing_cancels_active_conversion()
    {
        var converter = new ControlledConverter();
        var vm = new MainViewModel(new NoOpDialogService(), converter, new StubProbe());
        await vm.LoadFileAsync("model.stl");

        var window = new MainWindow { DataContext = vm };
        window.Show();

        var convertTask = vm.ConvertAsync();
        await converter.Started.Task.WaitAsync(TimeSpan.FromSeconds(2));

        window.Close();
        await convertTask.WaitAsync(TimeSpan.FromSeconds(2));

        Assert.True(converter.WasCancelled);
    }

    // ── DC-6: Loading mid-conversion cancels old run & ignores stale progress ──

    [Fact]
    public async Task DC6_Loading_new_file_mid_conversion_cancels_and_ignores_stale_progress()
    {
        var converter = new ControlledConverter();
        var vm = new MainViewModel(new NoOpDialogService(), converter, new StubProbe());

        await vm.LoadFileAsync("first.stl");
        var convertTask = vm.ConvertAsync();
        await converter.Started.Task.WaitAsync(TimeSpan.FromSeconds(2));

        // Load a new mesh while the first conversion is still active.
        await vm.LoadFileAsync("second.stl");
        await convertTask.WaitAsync(TimeSpan.FromSeconds(2));

        Assert.True(converter.WasCancelled);
        Assert.Equal("second.stl", vm.SourceFileName);
        Assert.Equal("Loaded", vm.StageText);

        // Emit a stale progress update from the cancelled conversion's IProgress instance.
        converter.CapturedProgress!.Report(new DesktopConversionProgress("sewing", 0.92, Detail: "stale", ResolvedMode: "Freeform"));
        await Task.Delay(50);

        Assert.Equal("Loaded", vm.StageText);
        Assert.NotEqual("stale", vm.StageDetailText);
        Assert.Equal("second.stl", vm.SourceFileName);
    }

    // ── DC-7: Collinear opposite KeyLightDir + viewDir renders finite non-black pixels ──

    [Fact]
    public void DC7_Opposite_viewDir_and_KeyLightDir_produces_finite_non_black_pixels()
    {
        // KeyLightDir = Normalize(0.42, -0.58, 0.70).
        // Set camera so viewDir = -KeyLightDir => dirToEye = -KeyLightDir.
        var key = Vector3.Normalize(new Vector3(0.42f, -0.58f, 0.70f));
        var dirToEye = -key;
        double yawDeg = Math.Atan2(dirToEye.Y, dirToEye.X) * (180.0 / Math.PI);
        double pitchDeg = Math.Asin(Math.Clamp(dirToEye.Z, -1f, 1f)) * (180.0 / Math.PI);

        var camera = new CadCamera
        {
            TargetX = 0,
            TargetY = 0,
            TargetZ = 0,
            Distance = 20.0,
            YawDeg = yawDeg,
            PitchDeg = pitchDeg,
            IsOrthographic = true
        };

        // Build a large quad perpendicular to dirToEye centered at the origin.
        var u = Vector3.Normalize(Vector3.Cross(dirToEye, Vector3.UnitZ));
        var v = Vector3.Normalize(Vector3.Cross(u, dirToEye));
        var p0 = (-u - v) * 8f;
        var p1 = (u - v) * 8f;
        var p2 = (u + v) * 8f;
        var p3 = (-u + v) * 8f;

        var bucket = new PreviewSurfaceBucket(
            PreviewSurfaceKind.Plane,
            Positions: new[]
            {
                p0.X, p0.Y, p0.Z,
                p1.X, p1.Y, p1.Z,
                p2.X, p2.Y, p2.Z,
                p3.X, p3.Y, p3.Z
            },
            Indices: new[] { 0, 1, 2, 0, 2, 3 },
            Normals: new[]
            {
                dirToEye.X, dirToEye.Y, dirToEye.Z,
                dirToEye.X, dirToEye.Y, dirToEye.Z,
                dirToEye.X, dirToEye.Y, dirToEye.Z,
                dirToEye.X, dirToEye.Y, dirToEye.Z
            },
            MeanCurvature: new[] { 0.1f, 0.1f, 0.1f, 0.1f },
            SignedDeviation: new[] { 0.05f, 0.05f, 0.05f, 0.05f });

        var preview = new PreviewMeshData(new[] { bucket }, Array.Empty<float>(), Array.Empty<float>());
        var source = new SourcePreviewMesh(bucket.Positions, bucket.Indices, 2, 2);
        var scene = new CadSceneData(preview, source);

        foreach (var mode in new[] { CadDisplayMode.Solid, CadDisplayMode.DeviationHeatmap, CadDisplayMode.MeanCurvature, CadDisplayMode.SourceMesh })
        {
            var res = CadSoftwareRenderer.Render(64, 64, scene, camera,
                new CadRenderOptions(mode, ShowGrid: false, ShowAxes: false, ShowBoundaryEdges: false));
            Assert.True(res.ShadedPixelCount > 100, $"Expected shaded pixels in mode {mode}");

            int centerOffset = (32 * 64 + 32) * 4;
            byte b = res.BgraPixels[centerOffset];
            byte g = res.BgraPixels[centerOffset + 1];
            byte r = res.BgraPixels[centerOffset + 2];
            Assert.True(r > 10 || g > 10 || b > 10,
                $"Expected non-black pixel at center in mode {mode} when viewDir == -KeyLightDir, got RGB=({r},{g},{b})");
        }
    }

    // ── DC-8: Viewport picking maps >2048px bounds, ignores SourceMesh, resets drag on capture lost ──

    [Fact]
    public void DC8_MapPickCoordinates_clamps_and_scales_above_2048px()
    {
        var (px, py, tw, th) = CadViewportControl.MapPickCoordinates(2048.0, 1500.0, 4096.0, 3000.0);
        Assert.Equal(2048, tw);
        Assert.Equal(2048, th);
        Assert.Equal(1024, px);
        Assert.Equal(1024, py);
    }

    [AvaloniaFact]
    public void DC8_SourceMesh_mode_ignores_pick_and_capture_lost_resets_drag()
    {
        var bucket = new PreviewSurfaceBucket(
            PreviewSurfaceKind.Plane,
            Positions: new float[] { -10, -10, 0, 10, -10, 0, 10, 10, 0, -10, 10, 0 },
            Indices: new[] { 0, 1, 2, 0, 2, 3 },
            Normals: new float[] { 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1 });
        var scene = new CadSceneData(
            new PreviewMeshData(new[] { bucket }, Array.Empty<float>(), Array.Empty<float>()),
            new SourcePreviewMesh(bucket.Positions, bucket.Indices, 2, 2));

        var control = new CadViewportControl { Scene = scene, Width = 200, Height = 200 };
        var window = new Window { Content = control, Width = 200, Height = 200 };
        window.Show();
        control.SetViewTop();

        int pickedCount = 0;
        control.SurfaceNormalPicked += (_, _) => pickedCount++;

        // In SourceMesh mode, picking must be skipped.
        control.DisplayMode = CadDisplayMode.SourceMesh;
        Assert.False(control.TryPickAt(new Point(100, 100)));
        Assert.Equal(0, pickedCount);

        // In Solid mode, picking succeeds.
        control.DisplayMode = CadDisplayMode.Solid;
        Assert.True(control.TryPickAt(new Point(100, 100)));
        Assert.Equal(1, pickedCount);

        // Simulate active drag state and fire OnPointerCaptureLost.
        var dragField = typeof(CadViewportControl).GetField("_isDragging", BindingFlags.Instance | BindingFlags.NonPublic)!;
        var panField = typeof(CadViewportControl).GetField("_isPanning", BindingFlags.Instance | BindingFlags.NonPublic)!;
        dragField.SetValue(control, true);
        panField.SetValue(control, true);
        Assert.True(control.IsDragging);
        Assert.True(control.IsPanning);

        var onLost = typeof(CadViewportControl).GetMethod("OnPointerCaptureLost", BindingFlags.Instance | BindingFlags.NonPublic)!;
        var pointer = new Avalonia.Input.Pointer(1, PointerType.Mouse, true);
        onLost.Invoke(control, new object[] { new PointerCaptureLostEventArgs(control, pointer) });

        Assert.False(control.IsDragging);
        Assert.False(control.IsPanning);

        window.Close();
    }

    // ── DC-9: Near-straddling triangle clips, renders, and picks ──

    [Fact]
    public void DC9_Near_straddling_triangle_renders_and_picks_without_vanishing()
    {
        // Camera at eye = (0, -10, 0) looking along +Y, NearZ ~ 0.02.
        var camera = new CadCamera
        {
            TargetX = 0,
            TargetY = 0,
            TargetZ = 0,
            Distance = 10.0,
            YawDeg = -90.0,
            PitchDeg = 0.0,
            IsOrthographic = false
        };

        // Test both 2-inside/1-outside and 1-inside/2-outside near-straddling ramps crossing center ray (0, -5, 0).
        float[][] cases =
        [
            // Case A: 2 vertices in front (vz=+15), 1 behind (vz=-5).
            new float[]
            {
                0f,   -15f, -3f,
               -10f,    5f,  3f,
                10f,    5f,  3f
            },
            // Case B: 1 vertex in front (vz=+15), 2 behind (vz=-5).
            new float[]
            {
               -10f,  -15f, -3f,
                10f,  -15f, -3f,
                 0f,    5f,  3f
            }
        ];

        foreach (var positions in cases)
        {
            var bucket = new PreviewSurfaceBucket(
                PreviewSurfaceKind.Plane,
                Positions: positions,
                Indices: new[] { 0, 1, 2 },
                Normals: new float[] { 0, -0.3f, 0.954f, 0, -0.3f, 0.954f, 0, -0.3f, 0.954f },
                SignedDeviation: new float[] { -0.02f, 0.01f, 0.02f });

            var preview = new PreviewMeshData(new[] { bucket }, Array.Empty<float>(), Array.Empty<float>());
            var source = new SourcePreviewMesh(bucket.Positions, bucket.Indices, 1, 1);
            var scene = new CadSceneData(preview, source);

            var solid = CadSoftwareRenderer.Render(120, 90, scene, camera,
                new CadRenderOptions(CadDisplayMode.Solid, ShowGrid: false, ShowAxes: false, ShowBoundaryEdges: false));
            Assert.True(solid.ShadedPixelCount > 200, $"Expected clipped straddling triangle pixels, got {solid.ShadedPixelCount}");

            var srcRender = CadSoftwareRenderer.Render(120, 90, scene, camera,
                new CadRenderOptions(CadDisplayMode.SourceMesh, ShowGrid: false, ShowAxes: false));
            Assert.True(srcRender.ShadedPixelCount > 200, $"Expected clipped source mesh pixels, got {srcRender.ShadedPixelCount}");

            bool picked = CadSoftwareRenderer.TryPickSurfaceNormal(60, 45, 120, 90, scene, camera, out var normal, out var kind);
            Assert.True(picked, "Expected center pixel of near-straddling triangle to be pickable.");
            Assert.Equal(PreviewSurfaceKind.Plane, kind);
            Assert.True(Math.Abs(normal[2]) > 0.9);
        }
    }

    // ── DC-10: Top-left mode strip and top-right ViewCube occupy non-overlapping *,Auto grid columns ──

    [AvaloniaFact]
    public void DC10_MainWindow_top_overlays_use_star_auto_grid_without_overlap()
    {
        var vm = new MainViewModel(new NoOpDialogService(), new ControlledConverter(), new StubProbe());
        var window = new MainWindow { DataContext = vm, Width = 1040, Height = 680 };
        window.Show();
        window.UpdateLayout();

        var grid = window.FindControl<Grid>("ViewportTopOverlayGrid");
        var leftOverlay = window.FindControl<StackPanel>("DisplayModeOverlay");
        var rightOverlay = window.FindControl<Border>("ViewCubeOverlay");

        Assert.NotNull(grid);
        Assert.NotNull(leftOverlay);
        Assert.NotNull(rightOverlay);
        Assert.Equal(2, grid!.ColumnDefinitions.Count);
        Assert.True(grid.ColumnDefinitions[0].Width.IsStar);
        Assert.True(grid.ColumnDefinitions[1].Width.IsAuto);
        Assert.Equal(0, Grid.GetColumn(leftOverlay!));
        Assert.Equal(1, Grid.GetColumn(rightOverlay!));
        Assert.True(leftOverlay.Bounds.Right <= rightOverlay.Bounds.Left + 0.5,
            $"Left mode strip ({leftOverlay.Bounds.Right:0.##}) overlapped ViewCube ({rightOverlay.Bounds.Left:0.##}) at 1040px.");

        window.Close();
    }

    // ── DC-11: Concurrent SettingsStore.Save & invalid enum fallback ──

    [Fact]
    public async Task DC11_DesktopSettingsStore_concurrent_saves_succeed_and_invalid_enums_fall_back()
    {
        string tempDir = Path.Combine(Path.GetTempPath(), $"meshsmith-dc11-desk-{Guid.NewGuid():N}");
        Directory.CreateDirectory(tempDir);

        try
        {
            string settingsPath = Path.Combine(tempDir, "desktop-settings.json");
            var store = new DesktopSettingsStore(settingsPath);

            var tasks = Enumerable.Range(0, 12).Select(t => Task.Run(() =>
            {
                for (int i = 0; i < 8; i++)
                {
                    bool ok = store.Save(DesktopSettings.Default with
                    {
                        CreaseAngleDeg = 20.0 + ((t + i) % 40)
                    });
                    Assert.True(ok);
                }
            })).ToArray();

            await Task.WhenAll(tasks);

            Assert.True(File.Exists(settingsPath));
            Assert.Empty(Directory.GetFiles(tempDir, "*.tmp"));
            var reloaded = store.Load();
            Assert.InRange(reloaded.CreaseAngleDeg, 20.0, 60.0);

            // Write out-of-range enum values (99) and verify Load falls back to defaults.
            string invalidJson = """
            {
              "version": 1,
              "inputUnitMode": 99,
              "conversionMode": 99,
              "freeformDetailPreset": 99,
              "stepSchema": 99,
              "alignmentMode": 99,
              "symmetryMode": 99,
              "creaseAngleDeg": 45
            }
            """;
            File.WriteAllText(settingsPath, invalidJson, Encoding.UTF8);

            var sanitized = store.Load();
            Assert.Equal(DesktopSettings.Default.InputUnitMode, sanitized.InputUnitMode);
            Assert.Equal(DesktopSettings.Default.ConversionMode, sanitized.ConversionMode);
            Assert.Equal(DesktopSettings.Default.FreeformDetailPreset, sanitized.FreeformDetailPreset);
            Assert.Equal(DesktopSettings.Default.StepSchema, sanitized.StepSchema);
            Assert.Equal(DesktopSettings.Default.AlignmentMode, sanitized.AlignmentMode);
            Assert.Equal(DesktopSettings.Default.SymmetryMode, sanitized.SymmetryMode);
            Assert.Equal(45.0, sanitized.CreaseAngleDeg);
        }
        finally
        {
            try { Directory.Delete(tempDir, recursive: true); } catch { }
        }
    }

    // ── DC-12: Diagnostic export succeeds with concurrently written logs & locked/unreadable model ──

    [Fact]
    public void DC12_Diagnostic_export_handles_concurrent_logs_and_locked_model()
    {
        string tempDir = Path.Combine(Path.GetTempPath(), $"meshsmith-dc12-desk-{Guid.NewGuid():N}");
        Directory.CreateDirectory(tempDir);

        try
        {
            string desktopLog = Path.Combine(tempDir, "desktop.log");
            string workerLog = Path.Combine(tempDir, "worker.log");
            string lockedModel = Path.Combine(tempDir, "locked.stl");
            File.WriteAllText(lockedModel, "solid test\nendsolid test\n");

            // Hold desktop & worker logs open for writing (with ReadWrite sharing) AND lock model exclusively.
            using var dLogStream = new FileStream(desktopLog, FileMode.Create, FileAccess.Write, FileShare.ReadWrite);
            using var dWriter = new StreamWriter(dLogStream, Encoding.UTF8) { AutoFlush = true };
            dWriter.WriteLine("live desktop log line");

            using var wLogStream = new FileStream(workerLog, FileMode.Create, FileAccess.Write, FileShare.ReadWrite);
            using var wWriter = new StreamWriter(wLogStream, Encoding.UTF8) { AutoFlush = true };
            wWriter.WriteLine("live worker log line");

            using var exclusiveModelLock = new FileStream(lockedModel, FileMode.Open, FileAccess.ReadWrite, FileShare.None);

            var diag = new DesktopDiagnosticService(
                outputDirectory: tempDir,
                desktopLogPath: desktopLog,
                workerLogPath: workerLog);

            string zipPath = diag.ExportBundle(new DesktopDiagnosticRequest(
                SourcePath: lockedModel,
                Settings: DesktopSettings.Default,
                Stage: "Diagnosing",
                LastError: null,
                Warnings: Array.Empty<string>(),
                ImportWarnings: Array.Empty<string>()));

            Assert.True(File.Exists(zipPath));

            using var zip = ZipFile.OpenRead(zipPath);
            using (var sr = new StreamReader(zip.GetEntry("desktop-log-tail.txt")!.Open()))
                Assert.Contains("live desktop log line", sr.ReadToEnd());
            using (var sr = new StreamReader(zip.GetEntry("worker-log-tail.txt")!.Open()))
                Assert.Contains("live worker log line", sr.ReadToEnd());
            using (var sr = new StreamReader(zip.GetEntry("diagnostic.txt")!.Open()))
            {
                string summary = sr.ReadToEnd();
                Assert.Contains("model_included: false", summary);
                Assert.Contains("read error", summary);
            }

            Assert.Null(zip.GetEntry("model.stl"));
        }
        finally
        {
            try { Directory.Delete(tempDir, recursive: true); } catch { }
        }
    }
}
