using System.Diagnostics;
using System.IO;
using System.Reflection;
using System.Text;
using System.Threading;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using Meshsmith.App.Services;
using Meshsmith.App.ViewModels;
using Meshsmith.App.Views;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Report;

namespace Meshsmith.App.Tests;

public sealed class SvlClusterDAppRegressionTests
{
    private sealed class InlineProgress : IProgress<ConversionProgress>
    {
        private readonly Action<ConversionProgress> _action;
        public InlineProgress(Action<ConversionProgress> action) => _action = action;
        public void Report(ConversionProgress value) => _action(value);
    }

    // ── DC-5: WorkerConversionService startup cancel returns quickly & removes workDir ──

    [Fact]
    public async Task DC5_WorkerConversionService_startup_cancel_returns_quickly_and_removes_workDir()
    {
        string tempRoot = Path.Combine(Path.GetTempPath(), $"meshsmith-dc5-app-{Guid.NewGuid():N}");
        Directory.CreateDirectory(tempRoot);

        try
        {
            string scriptPath = Path.Combine(tempRoot, "hang-worker.cmd");
            File.WriteAllText(
                scriptPath,
                "@echo off\r\n" +
                "mkdir \"%~6\" 2>nul\r\n" +
                "echo sentinel > \"%~6\\sentinel.txt\"\r\n" +
                "ping -n 30 127.0.0.1 >nul\r\n",
                Encoding.ASCII);

            string workRoot = Path.Combine(tempRoot, "workroot");
            Directory.CreateDirectory(workRoot);

            var service = new WorkerConversionService(
                workerPath: scriptPath,
                connectWithin: TimeSpan.FromSeconds(30),
                workRoot: workRoot,
                log: _ => { });

            using var cts = new CancellationTokenSource(TimeSpan.FromMilliseconds(250));
            var sw = Stopwatch.StartNew();

            await Assert.ThrowsAnyAsync<OperationCanceledException>(() =>
                service.ConvertAsync(
                    "dummy.stl",
                    ConversionSettings.Default,
                    new InlineProgress(_ => { }),
                    cts.Token));

            sw.Stop();
            Assert.True(sw.Elapsed < TimeSpan.FromSeconds(15),
                $"Expected pre-connect cancellation well below 30s connectWithin (< 15s), took {sw.Elapsed.TotalSeconds:0.00}s.");
            Assert.Empty(Directory.GetDirectories(workRoot));
        }
        finally
        {
            try { Directory.Delete(tempRoot, recursive: true); } catch { }
        }
    }

    // ── DC-11: Concurrent SettingsStore.Save calls succeed cleanly with unique temp files ──

    [Fact]
    public async Task DC11_SettingsStore_concurrent_saves_succeed_without_temp_collisions()
    {
        string tempDir = Path.Combine(Path.GetTempPath(), $"meshsmith-dc11-app-{Guid.NewGuid():N}");
        Directory.CreateDirectory(tempDir);

        try
        {
            string settingsPath = Path.Combine(tempDir, "settings.json");
            var store = new SettingsStore(settingsPath);

            var tasks = Enumerable.Range(0, 12).Select(t => Task.Run(() =>
            {
                for (int i = 0; i < 8; i++)
                {
                    bool ok = store.Save(AppSettings.Default with
                    {
                        CreaseAngleDeg = 20.0 + ((t + i) % 40)
                    });
                    Assert.True(ok);
                }
            })).ToArray();

            await Task.WhenAll(tasks);

            Assert.True(File.Exists(settingsPath));
            Assert.Empty(Directory.GetFiles(tempDir, "*.tmp"));
            var loaded = store.Load();
            Assert.InRange(loaded.CreaseAngleDeg, 20.0, 60.0);
        }
        finally
        {
            try { Directory.Delete(tempDir, recursive: true); } catch { }
        }
    }

    // ── DC-13: ViewCube / CoordinateSystem overlay clicks do not trigger face pick ──

    [Fact]
    public void DC13_ViewportPanel_ignores_clicks_from_non_main_viewport_sources()
    {
        RunSta(() =>
        {
            var mainViewport = new Viewport3D();
            var viewCubeViewport = new Viewport3D();
            var overlayBorder = new Border();

            Assert.True(ViewportPanel.IsMainViewportHitSource(mainViewport, mainViewport));
            Assert.False(ViewportPanel.IsMainViewportHitSource(viewCubeViewport, mainViewport));
            Assert.False(ViewportPanel.IsMainViewportHitSource(overlayBorder, mainViewport));
            Assert.False(ViewportPanel.IsMainViewportHitSource(null, mainViewport));
            Assert.False(ViewportPanel.IsMainViewportHitSource(mainViewport, null));

            // Verify live ViewportPanel handler rejects a simulated ViewCube click and leaves _pointerDownPos null.
            var panel = new ViewportPanel();
            var downMethod = typeof(ViewportPanel).GetMethod("OnViewportMouseLeftButtonDown", BindingFlags.Instance | BindingFlags.NonPublic)!;
            var downPosField = typeof(ViewportPanel).GetField("_pointerDownPos", BindingFlags.Instance | BindingFlags.NonPublic)!;

            var args = new MouseButtonEventArgs(Mouse.PrimaryDevice, 0, MouseButton.Left)
            {
                RoutedEvent = UIElement.PreviewMouseLeftButtonDownEvent,
                Source = viewCubeViewport
            };

            downMethod.Invoke(panel, new object[] { panel, args });
            Assert.Null(downPosField.GetValue(panel));
        });
    }

    private static void RunSta(Action action)
    {
        Exception? failure = null;
        var thread = new Thread(() =>
        {
            try
            {
                action();
            }
            catch (Exception ex)
            {
                failure = ex;
            }
        });
        thread.SetApartmentState(ApartmentState.STA);
        thread.Start();
        thread.Join();

        if (failure is not null)
            System.Runtime.ExceptionServices.ExceptionDispatchInfo.Capture(failure).Throw();
    }
}
