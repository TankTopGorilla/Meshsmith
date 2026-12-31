using System.IO;
using System.IO.Compression;
using System.IO.Pipes;
using System.Text;
using Meshsmith.App.Services;
using Meshsmith.App.ViewModels;
using Xunit;

namespace Meshsmith.App.Tests;

[CollectionDefinition("TimingSensitiveWatchdog", DisableParallelization = true)]
public sealed class TimingSensitiveWatchdogCollection;

[Collection("TimingSensitiveWatchdog")]
public sealed class StallWatchdogTests
{
    private static readonly DateTime T0 = new(2026, 12, 25, 12, 0, 0, DateTimeKind.Utc);

    private sealed class InlineProgress : IProgress<ConversionProgress>
    {
        private readonly Action<ConversionProgress> _action;
        public InlineProgress(Action<ConversionProgress> action) => _action = action;
        public void Report(ConversionProgress value) => _action(value);
    }

    [Fact]
    public void Default_watchdog_timeouts_are_90s_zero_cpu_and_30s_silent()
    {
        Assert.Equal(TimeSpan.FromSeconds(90), WorkerWatchdog.DefaultZeroCpuStallTimeout);
        Assert.Equal(TimeSpan.FromSeconds(30), WorkerWatchdog.DefaultSilentWorkerTimeout);
        Assert.Equal(TimeSpan.FromSeconds(90), WorkerConversionService.DefaultZeroCpuStallTimeout);
        Assert.Equal(TimeSpan.FromSeconds(30), WorkerConversionService.DefaultSilentWorkerTimeout);
    }

    [Fact]
    public void Zero_cpu_beats_without_progress_trip_at_90_seconds()
    {
        var watchdog = new WorkerWatchdog(T0);
        watchdog.RecordProgress("building", 0.65, T0.AddSeconds(1));

        // Beats arrive every 2 s with cpu == 0 starting at t=3 s.
        for (int sec = 3; sec <= 91; sec += 2)
        {
            watchdog.RecordBeat(0, T0.AddSeconds(sec));
            Assert.Null(watchdog.Evaluate(T0.AddSeconds(sec)));
        }

        // At t=93 s: zeroCpuFor = 90 s, quietFor = 92 s, silentFor = 0 s -> trips ZeroCpuStall.
        watchdog.RecordBeat(0, T0.AddSeconds(93));
        Assert.True(watchdog.TryTrip(T0.AddSeconds(93), out var trip));
        Assert.NotNull(trip);
        Assert.Equal(WatchdogStallKind.ZeroCpuStall, trip!.Kind);
        Assert.Equal("building", trip.LastStage);
        Assert.Equal(0.65, trip.LastFraction, 3);

        string message = WorkerWatchdog.FormatMessage(trip, workerPid: 4242);
        Assert.Contains("0% CPU", message);
        Assert.Contains("4242", message);
        Assert.Contains("building", message);
        Assert.Contains("65%", message);
        Assert.Contains("elapsed", message);
    }

    [Fact]
    public void Active_cpu_beats_never_trip_zero_cpu_or_silent_watchdog()
    {
        var watchdog = new WorkerWatchdog(T0);
        watchdog.RecordProgress("sewing", 0.75, T0.AddSeconds(2));

        for (int sec = 4; sec <= 300; sec += 2)
        {
            watchdog.RecordBeat(95, T0.AddSeconds(sec));
            Assert.Null(watchdog.Evaluate(T0.AddSeconds(sec)));
        }

        Assert.False(watchdog.IsTripped);
    }

    [Fact]
    public void Progress_updates_reset_the_zero_cpu_stall_timer()
    {
        var watchdog = new WorkerWatchdog(T0, zeroCpuStallTimeout: TimeSpan.FromSeconds(10),
                                          silentWorkerTimeout: TimeSpan.FromSeconds(30));
        watchdog.RecordProgress("building", 0.55, T0.AddSeconds(1));
        watchdog.RecordBeat(0, T0.AddSeconds(2));
        watchdog.RecordBeat(0, T0.AddSeconds(10));
        Assert.Null(watchdog.Evaluate(T0.AddSeconds(10)));

        // Progress advances before 12 s -> resets zero-CPU clock.
        watchdog.RecordProgress("building", 0.60, T0.AddSeconds(11));
        watchdog.RecordBeat(0, T0.AddSeconds(12));
        Assert.Null(watchdog.Evaluate(T0.AddSeconds(20)));

        // Trips once zero-CPU lasts 10 s after the new progress.
        watchdog.RecordBeat(0, T0.AddSeconds(22));
        var trip = watchdog.Evaluate(T0.AddSeconds(22));
        Assert.NotNull(trip);
        Assert.Equal(WatchdogStallKind.ZeroCpuStall, trip!.Kind);
        Assert.Equal(0.60, trip.LastFraction, 3);
    }

    [Fact]
    public void Silent_worker_with_no_beats_or_messages_trips_at_30_seconds()
    {
        var watchdog = new WorkerWatchdog(T0);
        watchdog.RecordProgress("building", 0.55, T0.AddSeconds(2));
        watchdog.RecordBeat(80, T0.AddSeconds(4));

        Assert.Null(watchdog.Evaluate(T0.AddSeconds(33)));
        Assert.True(watchdog.TryTrip(T0.AddSeconds(34), out var trip));
        Assert.NotNull(trip);
        Assert.Equal(WatchdogStallKind.WorkerSilent, trip!.Kind);
        Assert.Equal("building", trip.LastStage);
        Assert.Equal(0.55, trip.LastFraction, 3);

        string message = WorkerWatchdog.FormatMessage(trip, workerPid: 9001);
        Assert.Contains("worker silent", message);
        Assert.Contains("9001", message);
        Assert.Contains("building", message);
        Assert.Contains("55%", message);
        Assert.Contains("quiet for", message);
        Assert.Contains("elapsed", message);
    }

    [Fact]
    public void Zero_cpu_warning_emits_once_per_interval_and_resets_on_activity()
    {
        var watchdog = new WorkerWatchdog(T0, zeroCpuWarningInterval: TimeSpan.FromSeconds(15));
        watchdog.RecordProgress("building", 0.65, T0.AddSeconds(1));
        watchdog.RecordBeat(0, T0.AddSeconds(2));

        Assert.Null(watchdog.ConsumeZeroCpuWarning(T0.AddSeconds(16), 777));

        string? first = watchdog.ConsumeZeroCpuWarning(T0.AddSeconds(17), 777);
        Assert.NotNull(first);
        Assert.Contains("0% CPU stall warning", first!);
        Assert.Contains("pid=777", first);
        Assert.Contains("building", first);
        Assert.Contains("65%", first);

        // Same bucket does not spam.
        Assert.Null(watchdog.ConsumeZeroCpuWarning(T0.AddSeconds(25), 777));

        // Next 15 s bucket fires again.
        Assert.NotNull(watchdog.ConsumeZeroCpuWarning(T0.AddSeconds(32), 777));

        // Positive CPU resets warning state.
        watchdog.RecordBeat(45, T0.AddSeconds(34));
        Assert.Null(watchdog.ConsumeZeroCpuWarning(T0.AddSeconds(50), 777));
    }

    [Fact]
    public async Task Silent_worker_watchdog_kills_stalled_child_and_throws_timeout_exception()
    {
        var stallName = "meshsmith-silent-wd-" + Guid.NewGuid().ToString("N");
        await using var stall = new NamedPipeServerStream(stallName, PipeDirection.Out, 1,
                                                          PipeTransmissionMode.Byte, PipeOptions.Asynchronous);
        var connected = stall.WaitForConnectionAsync();
        var logs = new List<string>();
        // Meshsmith.Worker emits its first heartbeat at 2000 ms after pipe connect; use 1450 ms so
        // parallel xUnit CPU load has ample margin to JIT ConversionPipeline.Run and emit the
        // initial "reading" (5%) progress line before opening the stalled input pipe, while still
        // reliably tripping WorkerSilent well before the 2000 ms beat arrives.
        var service = new WorkerConversionService(
            zeroCpuStallTimeout: TimeSpan.FromSeconds(30),
            silentWorkerTimeout: TimeSpan.FromMilliseconds(1450),
            watchdogPollInterval: TimeSpan.FromMilliseconds(50),
            log: msg => { lock (logs) logs.Add(msg); });

        var running = service.ConvertAsync(@"\\.\pipe\" + stallName, ConversionSettings.Default,
                                           new InlineProgress(_ => { }), CancellationToken.None);

        await connected.WaitAsync(TimeSpan.FromSeconds(20));
        try
        {
            await stall.WriteAsync(Encoding.ASCII.GetBytes("solid silent\n"));
            await stall.FlushAsync();
        }
        catch (IOException)
        {
            // Under heavy parallel CPU load the silent-worker watchdog may already have terminated
            // the child between connect and this write; proceed to assert the TimeoutException.
        }

        var ex = await Assert.ThrowsAsync<TimeoutException>(() => running);
        Assert.Contains("worker silent", ex.Message, StringComparison.OrdinalIgnoreCase);
        Assert.Contains("reading", ex.Message, StringComparison.OrdinalIgnoreCase);
        Assert.Contains("5%", ex.Message, StringComparison.OrdinalIgnoreCase);
        Assert.Contains("elapsed", ex.Message, StringComparison.OrdinalIgnoreCase);
        Assert.Contains("quiet", ex.Message, StringComparison.OrdinalIgnoreCase);
        Assert.Contains(logs, l => l.Contains("watchdog triggered (WorkerSilent)", StringComparison.Ordinal));
    }

    [Fact]
    public async Task Zero_cpu_watchdog_kills_stalled_worker_and_auto_captures_diagnostic_zip_via_viewmodel()
    {
        var stallName = "meshsmith-zerocpu-wd-" + Guid.NewGuid().ToString("N");
        await using var stall = new NamedPipeServerStream(stallName, PipeDirection.Out, 1,
                                                          PipeTransmissionMode.Byte, PipeOptions.Asynchronous);
        var connected = stall.WaitForConnectionAsync();

        var logPath = Path.Combine(Path.GetTempPath(), $"meshsmith-wd-test-{Guid.NewGuid():N}.log");
        var logLock = new object();
        void WriteLog(string line)
        {
            lock (logLock) File.AppendAllText(logPath, line + "\n");
        }

        // Meshsmith.Worker emits beats every 2 s; once blocked on the stalling STL pipe its CPU drops
        // to 0%. A 1.2 s zero-CPU timeout with a 10 s silent timeout triggers ZeroCpuStall reliably.
        var service = new WorkerConversionService(
            zeroCpuStallTimeout: TimeSpan.FromMilliseconds(1200),
            silentWorkerTimeout: TimeSpan.FromSeconds(10),
            watchdogPollInterval: TimeSpan.FromMilliseconds(100),
            log: WriteLog);

        var diagnostics = new DiagnosticService(logPath);
        string? capturedZip = null;
        try
        {
            // Load a real temp file so LoadFileAsync succeeds, then use a small wrapper to point the
            // converter at the stalling pipe while still exercising MainViewModel's full catch(Exception) flow.
            var pipeConverter = new RedirectStlConversion(service, @"\\.\pipe\" + stallName);
            var vm = new MainViewModel(new FakeFileDialogs(), pipeConverter, new FakeMeshProbe(),
                                       diagnostics: diagnostics, log: WriteLog);

            await vm.LoadFileAsync(TempFiles.Stl());
            var running = vm.ConvertAsync();

            await connected.WaitAsync(TimeSpan.FromSeconds(20));
            await stall.WriteAsync(Encoding.ASCII.GetBytes("solid stalled\n"));
            await stall.FlushAsync();

            await running.WaitAsync(TimeSpan.FromSeconds(25));

            Assert.True(vm.HasError);
            Assert.Contains("0% CPU", vm.ErrorText, StringComparison.OrdinalIgnoreCase);
            Assert.Contains("reading", vm.ErrorText, StringComparison.OrdinalIgnoreCase);
            Assert.Contains("5%", vm.ErrorText, StringComparison.OrdinalIgnoreCase);

            Assert.True(vm.HasDiagnostic);
            capturedZip = vm.DiagnosticPath;
            Assert.NotNull(capturedZip);
            Assert.True(File.Exists(capturedZip!));
            Assert.StartsWith("meshsmith-diag-", Path.GetFileName(capturedZip!), StringComparison.Ordinal);

            using var archive = ZipFile.OpenRead(capturedZip!);
            var entries = archive.Entries.Select(e => e.FullName).ToArray();
            Assert.Contains("diagnostic.txt", entries);
            Assert.Contains("report.txt", entries);
            Assert.Contains("log-tail.txt", entries);

            using var reportReader = new StreamReader(archive.GetEntry("report.txt")!.Open());
            string report = reportReader.ReadToEnd();
            Assert.Contains("0% CPU", report);
            Assert.Contains("worker_pid:", report);
            Assert.Contains("stage reading", report);
        }
        finally
        {
            if (capturedZip is not null && File.Exists(capturedZip)) File.Delete(capturedZip);
            if (File.Exists(logPath)) File.Delete(logPath);
        }
    }

    private sealed class RedirectStlConversion(IConversionService inner, string overrideStlPath) : IConversionService
    {
        public Task<Meshsmith.Core.Pipeline.ConversionResult> ConvertAsync(
            string stlPath, ConversionSettings settings, IProgress<ConversionProgress> progress,
            CancellationToken cancellationToken) =>
            inner.ConvertAsync(overrideStlPath, settings, progress, cancellationToken);
    }
}
