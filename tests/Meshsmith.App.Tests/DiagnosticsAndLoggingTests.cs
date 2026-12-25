using System.IO;
using System.IO.Compression;
using Meshsmith.App.Services;
using Meshsmith.App.ViewModels;
using Meshsmith.Core.Ipc;
using Meshsmith.Core.Pipeline;
using Xunit;

namespace Meshsmith.App.Tests;

public sealed class DiagnosticsAndLoggingTests
{
    private sealed class FakeClock
    {
        public DateTime Now { get; set; } = new(2026, 12, 25, 14, 0, 0, DateTimeKind.Utc);
        public void AdvanceSeconds(double seconds) => Now = Now.AddSeconds(seconds);
    }

    private sealed class CapturingDiagnostics : IDiagnosticService
    {
        public List<DiagnosticInputs> Captured { get; } = new();
        public string? ReturnPath { get; set; }

        public string? Capture(DiagnosticInputs inputs)
        {
            Captured.Add(inputs);
            return ReturnPath;
        }
    }

    private sealed class ScriptedConversion : IConversionService
    {
        private readonly TaskCompletionSource<ConversionResult> _gate =
            new(TaskCreationOptions.RunContinuationsAsynchronously);

        public IProgress<ConversionProgress>? Progress { get; private set; }
        public Action<IProgress<ConversionProgress>>? OnStart { get; set; }

        public async Task<ConversionResult> ConvertAsync(string stlPath, ConversionSettings settings,
                                                         IProgress<ConversionProgress> progress,
                                                         CancellationToken cancellationToken)
        {
            Progress = progress;
            OnStart?.Invoke(progress);
            using var reg = cancellationToken.Register(() => _gate.TrySetCanceled(cancellationToken));
            return await _gate.Task;
        }

        public void Complete(ConversionResult result) => _gate.TrySetResult(result);
        public void Fail(Exception ex) => _gate.TrySetException(ex);
    }

    [Fact]
    public async Task Cancel_after_15s_quiet_automatically_captures_diagnostics_and_informs_user()
    {
        var clock = new FakeClock();
        var bundle = Path.Combine(Path.GetTempPath(), $"meshsmith-diag-cancel-{Guid.NewGuid():N}.zip");
        File.WriteAllText(bundle, "zip");
        var diagnostics = new CapturingDiagnostics { ReturnPath = bundle };
        var conversion = new ScriptedConversion();
        var logs = new List<string>();
        var vm = new MainViewModel(new FakeFileDialogs(), conversion, new FakeMeshProbe(),
                                   diagnostics: diagnostics, utcNow: () => clock.Now,
                                   log: msg => { lock (logs) logs.Add(msg); });

        try
        {
            await vm.LoadFileAsync(TempFiles.Stl());
            var running = vm.ConvertAsync();

            conversion.Progress!.Report(new ConversionProgress("reading", 0.05, WorkerPid: 5511));
            clock.AdvanceSeconds(1);
            conversion.Progress.Report(new ConversionProgress("building", 0.65, Detail: "surfacing", ResolvedMode: "Freeform", WorkerPid: 5511));

            // Keep beats arriving with 0% CPU for 18 s with no progress update (exact Issue #1 symptom:
            // first beat at t=3 s starts zero-CPU tracking; 9th beat at t=19 s has zero_cpu=16 s >= 15 s).
            for (int i = 0; i < 9; i++)
            {
                clock.AdvanceSeconds(2);
                conversion.Progress.Report(new ConversionProgress("", 0, CpuPercent: 0, IsBeat: true, WorkerPid: 5511));
            }

            vm.Cancel();
            await running;

            Assert.False(vm.HasError);
            Assert.True(vm.HasDiagnostic);
            Assert.Equal(bundle, vm.DiagnosticPath);
            Assert.Contains(bundle, vm.StatusRight);
            Assert.Contains("cancelled", vm.StatusRight, StringComparison.OrdinalIgnoreCase);

            var inputs = Assert.Single(diagnostics.Captured);
            Assert.Equal("CONVERSION CANCELLED AFTER STALL", inputs.FailureTitle);
            Assert.Equal("building", inputs.Stage);
            Assert.Equal(5511, inputs.WorkerPid);
            Assert.Equal("Freeform", inputs.ResolvedMode);
            Assert.Contains("65%", inputs.FailureText);
            Assert.NotNull(inputs.RunEvents);
            Assert.Contains(inputs.RunEvents!, e => e.Contains("0% CPU stall warning", StringComparison.Ordinal));
            Assert.Contains(inputs.RunEvents!, e => e.Contains("conversion cancelled", StringComparison.Ordinal));
            Assert.Contains(logs, l => l.Contains("conversion cancelled", StringComparison.Ordinal));
        }
        finally
        {
            if (File.Exists(bundle)) File.Delete(bundle);
        }
    }

    [Fact]
    public async Task Cancel_after_zero_cpu_quiet_captures_diagnostics_even_before_15s_general_quiet()
    {
        var clock = new FakeClock();
        var bundle = Path.Combine(Path.GetTempPath(), $"meshsmith-diag-zcpu-{Guid.NewGuid():N}.zip");
        File.WriteAllText(bundle, "zip");
        var diagnostics = new CapturingDiagnostics { ReturnPath = bundle };
        var conversion = new ScriptedConversion();
        var vm = new MainViewModel(new FakeFileDialogs(), conversion, new FakeMeshProbe(),
                                   diagnostics: diagnostics, utcNow: () => clock.Now);

        try
        {
            await vm.LoadFileAsync(TempFiles.Stl());
            var running = vm.ConvertAsync();

            conversion.Progress!.Report(new ConversionProgress("building", 0.55));
            clock.AdvanceSeconds(1);
            conversion.Progress.Report(new ConversionProgress("", 0, CpuPercent: 0, IsBeat: true));
            clock.AdvanceSeconds(11);
            conversion.Progress.Report(new ConversionProgress("", 0, CpuPercent: 0, IsBeat: true));

            vm.Cancel();
            await running;

            Assert.True(vm.HasDiagnostic);
            Assert.Equal(bundle, vm.DiagnosticPath);
            Assert.Contains(bundle, vm.StatusRight);
            Assert.Single(diagnostics.Captured);
        }
        finally
        {
            if (File.Exists(bundle)) File.Delete(bundle);
        }
    }

    [Fact]
    public async Task Quick_non_stalled_cancel_does_not_capture_diagnostics()
    {
        var clock = new FakeClock();
        var diagnostics = new CapturingDiagnostics { ReturnPath = "should-not-happen.zip" };
        var conversion = new ScriptedConversion();
        var vm = new MainViewModel(new FakeFileDialogs(), conversion, new FakeMeshProbe(),
                                   diagnostics: diagnostics, utcNow: () => clock.Now);

        await vm.LoadFileAsync(TempFiles.Stl());
        var running = vm.ConvertAsync();

        conversion.Progress!.Report(new ConversionProgress("building", 0.55));
        clock.AdvanceSeconds(2);
        conversion.Progress.Report(new ConversionProgress("", 0, CpuPercent: 92, IsBeat: true));
        clock.AdvanceSeconds(1);

        vm.Cancel();
        await running;

        Assert.False(vm.HasDiagnostic);
        Assert.Empty(diagnostics.Captured);
        Assert.Equal("Conversion cancelled", vm.StatusRight);
    }

    [Fact]
    public async Task ExportDiagnosticsCommand_is_always_available_and_writes_real_bundle_with_report_and_copies_path()
    {
        var logPath = Path.Combine(Path.GetTempPath(), $"meshsmith-export-test-{Guid.NewGuid():N}.log");
        var logLock = new object();
        void WriteLog(string line)
        {
            lock (logLock) File.AppendAllText(logPath, line + "\n");
        }

        var clipboard = new FakeClipboard();
        var diagnostics = new DiagnosticService(logPath);
        var conversion = new ScriptedConversion();
        var vm = new MainViewModel(new FakeFileDialogs(), conversion, new FakeMeshProbe(),
                                   diagnostics: diagnostics, clipboard: clipboard, log: WriteLog);

        string? idleZip = null;
        string? afterCancelZip = null;
        try
        {
            // Available even before loading a file.
            Assert.True(vm.ExportDiagnosticsCommand.CanExecute(null));
            idleZip = await vm.ExportDiagnosticsAsync();
            Assert.NotNull(idleZip);
            Assert.True(File.Exists(idleZip!));
            Assert.Equal(idleZip, clipboard.Last);
            Assert.Contains(idleZip!, vm.StatusRight);

            // Load a model, cancel quickly, and export diagnostics manually.
            var stl = TempFiles.Stl();
            await vm.LoadFileAsync(stl);
            var running = vm.ConvertAsync();
            conversion.Progress!.Report(new ConversionProgress("reading", 0.05, WorkerPid: 8080));
            vm.Cancel();
            await running;

            Assert.True(vm.ExportDiagnosticsCommand.CanExecute(null));
            afterCancelZip = await vm.ExportDiagnosticsAsync();
            Assert.NotNull(afterCancelZip);
            Assert.True(File.Exists(afterCancelZip!));
            Assert.Equal(afterCancelZip, vm.DiagnosticPath);
            Assert.Equal(afterCancelZip, clipboard.Last);
            Assert.Contains(afterCancelZip!, vm.StatusRight);

            using var archive = ZipFile.OpenRead(afterCancelZip!);
            var entries = archive.Entries.Select(e => e.FullName).ToArray();
            Assert.Contains("diagnostic.txt", entries);
            Assert.Contains("report.txt", entries);
            Assert.Contains("log-tail.txt", entries);
            Assert.Contains("model.stl", entries);

            using var reportReader = new StreamReader(archive.GetEntry("report.txt")!.Open());
            string report = reportReader.ReadToEnd();
            Assert.Contains("requested_mode: Prismatic", report);
            Assert.Contains("worker_pid: 8080", report);
            Assert.Contains("stage reading 5%", report);
            Assert.Contains("conversion cancelled", report);
        }
        finally
        {
            if (idleZip is not null && File.Exists(idleZip)) File.Delete(idleZip);
            if (afterCancelZip is not null && File.Exists(afterCancelZip)) File.Delete(afterCancelZip);
            if (File.Exists(logPath)) File.Delete(logPath);
        }
    }

    [Fact]
    public async Task Reading_stage_and_five_percent_fraction_jumps_are_logged_while_tiny_updates_are_skipped()
    {
        var clock = new FakeClock();
        var logs = new List<string>();
        var conversion = new ScriptedConversion();
        var vm = new MainViewModel(new FakeFileDialogs(), conversion, new FakeMeshProbe(),
                                   utcNow: () => clock.Now,
                                   log: msg => { lock (logs) logs.Add(msg); });

        await vm.LoadFileAsync(TempFiles.Stl());
        var running = vm.ConvertAsync();

        // First real report is "reading 0.05": must be logged (no longer swallowed by pre-set _stage = "reading").
        conversion.Progress!.Report(new ConversionProgress("reading", 0.05, WorkerPid: 1234));
        conversion.Progress.Report(new ConversionProgress("recognising", 0.20, WorkerPid: 1234));
        conversion.Progress.Report(new ConversionProgress("building", 0.55, WorkerPid: 1234));
        conversion.Progress.Report(new ConversionProgress("building", 0.57, WorkerPid: 1234)); // < 5% jump -> skipped
        conversion.Progress.Report(new ConversionProgress("building", 0.60, WorkerPid: 1234)); // >= 5% jump -> logged
        conversion.Progress.Report(new ConversionProgress("building", 0.63, WorkerPid: 1234)); // < 5% jump -> skipped
        conversion.Progress.Report(new ConversionProgress("building", 0.65, WorkerPid: 1234)); // >= 5% jump -> logged

        conversion.Complete(Results.Sample(TempFiles.FacesJson()));
        await running;

        Assert.Contains(logs, l => l.Contains("worker pid=1234", StringComparison.Ordinal));
        Assert.Contains(logs, l => l.Contains("stage reading 5%", StringComparison.Ordinal));
        Assert.Contains(logs, l => l.Contains("stage recognising 20%", StringComparison.Ordinal));
        Assert.Contains(logs, l => l.Contains("stage building 55%", StringComparison.Ordinal));
        Assert.DoesNotContain(logs, l => l.Contains("stage building 57%", StringComparison.Ordinal));
        Assert.Contains(logs, l => l.Contains("stage building 60%", StringComparison.Ordinal));
        Assert.DoesNotContain(logs, l => l.Contains("stage building 63%", StringComparison.Ordinal));
        Assert.Contains(logs, l => l.Contains("stage building 65%", StringComparison.Ordinal));
        Assert.Contains(logs, l => l.Contains("conversion done", StringComparison.Ordinal));
    }

    [Fact]
    public async Task Auto_mode_resolving_to_freeform_updates_pipeline_stage_labels_and_logs_mode()
    {
        var logs = new List<string>();
        var conversion = new ScriptedConversion();
        var vm = new MainViewModel(new FakeFileDialogs(), conversion, new FakeMeshProbe(),
                                   preferences: AppSettings.Default with { Mode = ConversionMode.Auto },
                                   log: msg => { lock (logs) logs.Add(msg); });

        Assert.Equal("Recognise surfaces", vm.Stages[1].Name);
        Assert.Equal("Build faces", vm.Stages[2].Name);
        Assert.Equal("Sew solid", vm.Stages[3].Name);

        await vm.LoadFileAsync(TempFiles.Stl());
        var running = vm.ConvertAsync();

        conversion.Progress!.Report(new ConversionProgress("reading", 0.05));
        // Freeform emits ("recognising", 0.15) for "cleaning" even when ResolvedMode wasn't explicitly set.
        conversion.Progress.Report(new ConversionProgress("recognising", 0.15));

        Assert.Equal("Freeform", vm.ResolvedMode);
        Assert.Equal("Clean & remesh", vm.Stages[1].Name);
        Assert.Equal("Fit & surface", vm.Stages[2].Name);
        Assert.Equal("Sew & export", vm.Stages[3].Name);
        Assert.Contains(logs, l => l.Contains("mode resolved requested=Auto resolved=Freeform", StringComparison.Ordinal));

        vm.Cancel();
        await running;
    }

    [Fact]
    public void WorkerMessage_backward_compatibly_roundtrips_optional_detail_resolvedMode_and_pid()
    {
        // Legacy message without optional fields still deserializes cleanly.
        var legacy = WorkerLine.Read("""{"type":"progress","stage":"building","fraction":0.55}""");
        Assert.NotNull(legacy);
        Assert.Null(legacy!.Detail);
        Assert.Null(legacy.ResolvedMode);
        Assert.Null(legacy.Pid);

        // Extended message serializes and translates cleanly.
        var extended = new WorkerMessage
        {
            Type = WorkerMessage.Progress,
            Stage = "building",
            Fraction = 0.65,
            Detail = "surfacing",
            ResolvedMode = "Freeform",
            Pid = 7331
        };
        string json = WorkerLine.Write(extended);
        var parsed = WorkerLine.Read(json);
        Assert.NotNull(parsed);
        Assert.Equal("surfacing", parsed!.Detail);
        Assert.Equal("Freeform", parsed.ResolvedMode);
        Assert.Equal(7331, parsed.Pid);

        var report = WorkerConversionService.Translate(parsed);
        Assert.NotNull(report);
        Assert.Equal("surfacing", report!.Value.Detail);
        Assert.Equal("Freeform", report.Value.ResolvedMode);
        Assert.Equal(7331, report.Value.WorkerPid);
    }

    [Fact]
    public void Export_diagnostics_action_is_wired_in_window_and_status_bar_xaml()
    {
        string mainWindow = File.ReadAllText(Path.Combine(RepoRoot.Path, "src", "Meshsmith.App", "MainWindow.xaml"));
        string statusBar = File.ReadAllText(Path.Combine(RepoRoot.Path, "src", "Meshsmith.App", "Views", "StatusBarView.xaml"));

        Assert.Contains("ExportDiagnosticsCommand", mainWindow, StringComparison.Ordinal);
        Assert.Contains("Command=\"{Binding ExportDiagnosticsCommand}\"", statusBar, StringComparison.Ordinal);
        Assert.Contains("Export Diagnostics", statusBar, StringComparison.Ordinal);
        Assert.Contains("AutomationProperties.Name=\"Export diagnostics\"", statusBar, StringComparison.Ordinal);
    }
}
