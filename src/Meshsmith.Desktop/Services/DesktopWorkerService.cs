using System.Diagnostics;
using System.Globalization;
using System.IO.Pipes;
using System.Text;
using Meshsmith.Core.Export;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Import;
using Meshsmith.Core.Ipc;
using Meshsmith.Core.Pipeline;

namespace Meshsmith.Desktop.Services;

public sealed record WorkerLaunchSpec(string FileName, IReadOnlyList<string> LeadingArguments);

/// <summary>Cross-platform out-of-process conversion client spawning <c>Meshsmith.Worker</c>
/// over <see cref="NamedPipeServerStream"/> so the Avalonia UI process never loads or executes
/// OCCT conversion kernels in-process.</summary>
public sealed class DesktopWorkerService : IDesktopConversionService
{
    private readonly string? _explicitWorkerPath;
    private readonly string _workRoot;
    private readonly TimeSpan _killAfter;
    private readonly TimeSpan _connectWithin;
    private readonly TimeSpan _zeroCpuStallTimeout;
    private readonly TimeSpan _silentWorkerTimeout;
    private readonly TimeSpan _watchdogPollInterval;
    private readonly Action<string> _log;

    public DesktopWorkerService(
        string? workerPath = null,
        TimeSpan? killAfter = null,
        TimeSpan? connectWithin = null,
        string? workRoot = null,
        TimeSpan? zeroCpuStallTimeout = null,
        TimeSpan? silentWorkerTimeout = null,
        TimeSpan? watchdogPollInterval = null,
        Action<string>? log = null)
    {
        _explicitWorkerPath = workerPath;
        _workRoot = string.IsNullOrWhiteSpace(workRoot) ? Path.GetTempPath() : workRoot;
        _killAfter = killAfter ?? TimeSpan.FromSeconds(2);
        _connectWithin = connectWithin ?? TimeSpan.FromSeconds(30);
        _zeroCpuStallTimeout = zeroCpuStallTimeout ?? DesktopWorkerWatchdog.DefaultZeroCpuStallTimeout;
        _silentWorkerTimeout = silentWorkerTimeout ?? DesktopWorkerWatchdog.DefaultSilentWorkerTimeout;
        _watchdogPollInterval = watchdogPollInterval ?? DefaultPollInterval(_zeroCpuStallTimeout, _silentWorkerTimeout);
        _log = log ?? DesktopLog.Write;
    }

    /// <summary>Resolves the platform-appropriate command to launch <c>Meshsmith.Worker</c>:
    /// <c>Meshsmith.Worker.exe</c> on Windows, <c>Meshsmith.Worker</c> apphost on Linux/macOS,
    /// or <c>dotnet Meshsmith.Worker.dll</c> fallback everywhere.</summary>
    public static WorkerLaunchSpec ResolveWorkerLaunch(
        string? explicitWorkerPath = null,
        string? baseDirectory = null,
        bool? isWindowsOverride = null)
    {
        bool isWindows = isWindowsOverride ?? OperatingSystem.IsWindows();
        string baseDir = string.IsNullOrWhiteSpace(baseDirectory) ? AppContext.BaseDirectory : baseDirectory;

        if (!string.IsNullOrWhiteSpace(explicitWorkerPath))
        {
            if (explicitWorkerPath.EndsWith(".dll", StringComparison.OrdinalIgnoreCase))
                return new WorkerLaunchSpec("dotnet", new[] { explicitWorkerPath });

            return new WorkerLaunchSpec(explicitWorkerPath, Array.Empty<string>());
        }

        string exeCandidate = Path.Combine(baseDir, "Meshsmith.Worker.exe");
        string unixCandidate = Path.Combine(baseDir, "Meshsmith.Worker");
        string dllCandidate = Path.Combine(baseDir, "Meshsmith.Worker.dll");

        if (isWindows)
        {
            if (File.Exists(exeCandidate))
                return new WorkerLaunchSpec(exeCandidate, Array.Empty<string>());
            if (File.Exists(dllCandidate))
                return new WorkerLaunchSpec("dotnet", new[] { dllCandidate });
            return new WorkerLaunchSpec(exeCandidate, Array.Empty<string>());
        }

        if (File.Exists(unixCandidate))
            return new WorkerLaunchSpec(unixCandidate, Array.Empty<string>());
        if (File.Exists(dllCandidate))
            return new WorkerLaunchSpec("dotnet", new[] { dllCandidate });
        return new WorkerLaunchSpec(unixCandidate, Array.Empty<string>());
    }

    /// <summary>Builds the exact worker CLI argument vector covering all Wave 1, Wave 2, and
    /// Wave 3 options. Pure so tests can assert exact parity without spawning a child process.</summary>
    public static IReadOnlyList<string> BuildArguments(
        string inputPath,
        string workDirectory,
        DesktopConversionSettings settings,
        string pipeName)
    {
        ArgumentNullException.ThrowIfNull(settings);

        var args = new List<string>(24)
        {
            "--pipe", pipeName,
            "--input", inputPath,
            "--work", workDirectory,
            "--repair", settings.Repair ? "true" : "false",
            "--verify", settings.VerifyArtifacts ? "true" : "false"
        };

        if (settings.ToleranceOverride is { } tol && double.IsFinite(tol) && tol > 0.0)
        {
            args.Add("--tolerance");
            args.Add(tol.ToString("R", CultureInfo.InvariantCulture));
        }

        if (settings.Mode != ConversionMode.Prismatic)
        {
            args.Add("--mode");
            args.Add(settings.Mode.ToString().ToLowerInvariant());
        }

        if (settings.ScanAwarePrismatic is { } scanAware)
        {
            args.Add("--scan-aware");
            args.Add(scanAware ? "true" : "false");
        }

        if (settings.FreeformDetail != FreeformDetailPreset.Medium)
        {
            args.Add("--detail");
            args.Add(settings.FreeformDetail.ToString().ToLowerInvariant());
        }

        if (double.IsFinite(settings.CreaseAngleDeg) && Math.Abs(settings.CreaseAngleDeg - 35.0) > 1e-6)
        {
            double clamped = Math.Clamp(settings.CreaseAngleDeg, 0.0, 180.0);
            args.Add("--crease");
            args.Add(clamped.ToString("R", CultureInfo.InvariantCulture));
        }

        if (settings.ThickenMm is { } thicken && double.IsFinite(thicken) && thicken > 0.0)
        {
            args.Add("--thicken");
            args.Add(thicken.ToString("R", CultureInfo.InvariantCulture));
        }

        if (settings.Alignment == AlignmentMode.Pca)
        {
            args.Add("--align");
            args.Add("true");
        }

        if (settings.Alignment != AlignmentMode.None)
        {
            args.Add("--align-mode");
            args.Add(settings.Alignment.ToCliToken());
        }

        if (settings.Symmetry != SymmetryMode.AutoTopology)
        {
            args.Add("--symmetry");
            args.Add(settings.Symmetry switch
            {
                SymmetryMode.StrictSymmetric => "strict",
                SymmetryMode.None => "none",
                _ => "auto"
            });
        }

        if (settings.InputUnits != InputUnitMode.Auto)
        {
            args.Add("--units");
            args.Add(settings.InputUnits.ToCliToken());
        }

        if (settings.StepSchema != StepSchema.Ap242)
        {
            args.Add("--step-schema");
            args.Add(settings.StepSchema.ToCliToken());
        }

        if (!settings.PreserveMountingHoles)
        {
            args.Add("--preserve-holes");
            args.Add("false");
        }

        if (!settings.AdaptiveRefinement)
        {
            args.Add("--adaptive-refine");
            args.Add("false");
        }

        if (settings.Alignment == AlignmentMode.Datum321 &&
            TryFormatTriple(settings.DatumNormalOverride, requireNonZero: true, out string? datumToken))
        {
            args.Add("--datum-normal");
            args.Add(datumToken!);
        }

        if (settings.LockedHoleCenters is { Count: > 0 } holes)
        {
            foreach (var hole in holes)
            {
                if (TryFormatTriple(hole, requireNonZero: false, out string? holeToken))
                {
                    args.Add("--lock-hole");
                    args.Add(holeToken!);
                }
            }
        }

        if (!settings.WriteIges)
        {
            args.Add("--iges");
            args.Add("false");
        }

        return args;
    }

    public static DesktopConversionProgress? Translate(WorkerMessage message) => message.Type switch
    {
        WorkerMessage.Progress when message.Stage is not null =>
            new DesktopConversionProgress(
                message.Stage,
                message.Fraction ?? 0.0,
                Detail: message.Detail,
                ResolvedMode: message.ResolvedMode,
                WorkerPid: message.Pid),
        WorkerMessage.Beat =>
            new DesktopConversionProgress(
                "",
                0.0,
                message.Cpu ?? 0.0,
                IsBeat: true,
                Detail: message.Detail,
                ResolvedMode: message.ResolvedMode,
                WorkerPid: message.Pid),
        _ => null
    };

    /// <summary>Creates a short cross-platform pipe name that stays well within macOS's 103-byte
    /// Unix domain socket <c>sun_path</c> limit even when <c>TMPDIR</c> is long.</summary>
    public static string CreatePipeName(string? tempPathOverride = null, bool? isWindowsOverride = null)
    {
        bool isWindows = isWindowsOverride ?? OperatingSystem.IsWindows();
        string suffix = Guid.NewGuid().ToString("N")[..12];
        if (!isWindows)
        {
            string tempPath = string.IsNullOrWhiteSpace(tempPathOverride) ? Path.GetTempPath() : tempPathOverride;
            if (tempPath.Length > 70)
                return "/tmp/ms-" + suffix;
        }
        return "ms-" + suffix;
    }

    public async Task<ConversionResult> ConvertAsync(
        string inputPath,
        DesktopConversionSettings settings,
        IProgress<DesktopConversionProgress> progress,
        CancellationToken cancellationToken)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(inputPath);
        ArgumentNullException.ThrowIfNull(settings);
        ArgumentNullException.ThrowIfNull(progress);
        cancellationToken.ThrowIfCancellationRequested();

        string pipeName = CreatePipeName();
        await using var pipe = new NamedPipeServerStream(
            pipeName,
            PipeDirection.InOut,
            1,
            PipeTransmissionMode.Byte,
            PipeOptions.Asynchronous);

        var launch = ResolveWorkerLaunch(_explicitWorkerPath);
        var start = new ProcessStartInfo(launch.FileName)
        {
            UseShellExecute = false,
            CreateNoWindow = true,
            RedirectStandardOutput = true,
            RedirectStandardError = true
        };

        foreach (string leading in launch.LeadingArguments)
            start.ArgumentList.Add(leading);

        string workDir = Path.Combine(_workRoot, $"meshsmith-desktop-{Guid.NewGuid():N}");
        foreach (string arg in BuildArguments(inputPath, workDir, settings, pipeName))
            start.ArgumentList.Add(arg);

        using var worker = Process.Start(start)
            ?? throw new InvalidOperationException("Could not start the Meshsmith.Worker process.");
        int workerPid = worker.Id;
        _log(string.Create(CultureInfo.InvariantCulture,
            $"worker pid={workerPid} started mode={settings.Mode} input={Path.GetFileName(inputPath)}"));

        var noise = new StringBuilder();
        var drainOut = Task.Run(() => Drain(worker.StandardOutput, noise));
        var drainErr = Task.Run(() => Drain(worker.StandardError, noise));
        var drain = Task.WhenAll(drainOut, drainErr);

        using var connectCts = CancellationTokenSource.CreateLinkedTokenSource(cancellationToken);
        var connecting = pipe.WaitForConnectionAsync(connectCts.Token);
        var exitedEarly = worker.WaitForExitAsync(connectCts.Token);
        var timeoutTask = Task.Delay(_connectWithin, connectCts.Token);
        var winner = await Task.WhenAny(connecting, exitedEarly, timeoutTask).ConfigureAwait(false);
        connectCts.Cancel();

        if (winner != connecting || connecting.IsCanceled || connecting.IsFaulted)
        {
            KillTreeQuietly(worker);
            await Task.WhenAny(drain, Task.Delay(TimeSpan.FromMilliseconds(250))).ConfigureAwait(false);
            TryDeleteDirectory(workDir);

            if (cancellationToken.IsCancellationRequested)
                throw new OperationCanceledException(cancellationToken);

            if (winner == exitedEarly)
            {
                int code = SafeExitCode(worker);
                _log(string.Create(CultureInfo.InvariantCulture, $"worker pid={workerPid} exited before connect (exit {code})"));
                throw new InvalidOperationException(
                    string.Create(CultureInfo.InvariantCulture,
                        $"The conversion worker stopped before connecting (exit code {code}).{Tail(noise)}"));
            }

            if (winner == connecting && connecting.IsFaulted)
                await connecting.ConfigureAwait(false);

            _log(string.Create(CultureInfo.InvariantCulture, $"worker pid={workerPid} timed out connecting after {_connectWithin.TotalSeconds:0.0}s"));
            throw new InvalidOperationException("The conversion worker did not connect in time.");
        }

        _log(string.Create(CultureInfo.InvariantCulture, $"worker pid={workerPid} connected"));

        var reader = new StreamReader(pipe, new UTF8Encoding(false));
        var writer = new StreamWriter(pipe, new UTF8Encoding(false)) { AutoFlush = true };

        var watchdog = new DesktopWorkerWatchdog(DateTime.UtcNow, _zeroCpuStallTimeout, _silentWorkerTimeout);
        var outcome = new TaskCompletionSource<ConversionResult>(TaskCreationOptions.RunContinuationsAsynchronously);
        var reading = Task.Run(() => PumpMessages(reader, progress, outcome, watchdog, workerPid));
        using var watchdogCts = CancellationTokenSource.CreateLinkedTokenSource(cancellationToken);
        var watchdogTask = RunWatchdogAsync(worker, workerPid, watchdog, noise, drain, outcome, watchdogCts.Token, cancellationToken);
        using var cancelReg = cancellationToken.Register(() => StopWorker(worker, workerPid, writer));

        bool keepOutput = false;
        try
        {
            await Task.WhenAny(outcome.Task, worker.WaitForExitAsync()).ConfigureAwait(false);

            if (watchdog.IsTripped)
                await watchdogTask.ConfigureAwait(false);
            else
                watchdogCts.Cancel();

            await Task.WhenAny(reading, Task.Delay(TimeSpan.FromMilliseconds(750))).ConfigureAwait(false);

            if (!outcome.Task.IsCompleted)
            {
                if (cancellationToken.IsCancellationRequested)
                    throw new OperationCanceledException(cancellationToken);

                int code = SafeExitCode(worker);
                _log(string.Create(CultureInfo.InvariantCulture, $"worker pid={workerPid} stopped unexpectedly (exit {code})"));
                throw new InvalidOperationException(
                    string.Create(CultureInfo.InvariantCulture,
                        $"The conversion worker stopped unexpectedly (exit code {code}).{Tail(noise)}"));
            }

            var conversion = await outcome.Task.ConfigureAwait(false);
            string metrologySuffix = WorkerLine.FormatMetrologyLogSuffix(conversion.Deviation);
            _log(string.Create(CultureInfo.InvariantCulture,
                $"worker pid={workerPid} finished mode={settings.Mode} kind={conversion.Kind} faces={conversion.FaceCount} elapsed={conversion.ElapsedSeconds:0.00}s{metrologySuffix}"));
            keepOutput = true;
            return conversion;
        }
        finally
        {
            watchdogCts.Cancel();
            try
            {
                await watchdogTask.ConfigureAwait(false);
            }
            catch
            {
                // Best-effort cleanup.
            }

            if (!worker.HasExited)
                KillTreeQuietly(worker);

            await Task.WhenAny(drain, Task.Delay(TimeSpan.FromMilliseconds(250))).ConfigureAwait(false);

            QuietDispose(reader);
            QuietDispose(writer);

            if (!keepOutput)
                TryDeleteDirectory(workDir);
        }
    }

    private async Task RunWatchdogAsync(
        Process worker,
        int workerPid,
        DesktopWorkerWatchdog watchdog,
        StringBuilder noise,
        Task drain,
        TaskCompletionSource<ConversionResult> outcome,
        CancellationToken watchdogToken,
        CancellationToken userCancellation)
    {
        while (!watchdogToken.IsCancellationRequested && !outcome.Task.IsCompleted)
        {
            try
            {
                await Task.Delay(_watchdogPollInterval, watchdogToken).ConfigureAwait(false);
            }
            catch (OperationCanceledException)
            {
                return;
            }

            if (userCancellation.IsCancellationRequested || outcome.Task.IsCompleted)
                return;

            var now = DateTime.UtcNow;
            if (watchdog.ConsumeZeroCpuWarning(now, workerPid) is { } warning)
                _log(warning);

            if (watchdog.TryTrip(now, out var trip) && trip is not null)
            {
                if (userCancellation.IsCancellationRequested || outcome.Task.IsCompleted)
                    return;

                KillTreeQuietly(worker);
                await Task.WhenAny(drain, Task.Delay(TimeSpan.FromMilliseconds(250))).ConfigureAwait(false);
                string message = DesktopWorkerWatchdog.FormatMessage(trip, workerPid, Tail(noise));
                _log(string.Create(CultureInfo.InvariantCulture, $"worker pid={workerPid} watchdog triggered ({trip.Kind}): {message}"));
                outcome.TrySetException(new TimeoutException(message));
                return;
            }
        }
    }

    private void StopWorker(Process worker, int workerPid, StreamWriter writer)
    {
        _log(string.Create(CultureInfo.InvariantCulture, $"worker pid={workerPid} cancel requested"));
        try
        {
            writer.WriteLine("cancel");
        }
        catch (Exception ex) when (ex is IOException or InvalidOperationException or ObjectDisposedException)
        {
            // Pipe already closed.
        }

        _ = Task.Run(async () =>
        {
            try
            {
                await worker.WaitForExitAsync().WaitAsync(_killAfter).ConfigureAwait(false);
            }
            catch (Exception ex) when (ex is TimeoutException or InvalidOperationException or ObjectDisposedException)
            {
                _log(string.Create(CultureInfo.InvariantCulture, $"worker pid={workerPid} force-killing process tree after grace"));
                KillTreeQuietly(worker);
            }
        });
    }

    private static void PumpMessages(
        StreamReader reader,
        IProgress<DesktopConversionProgress> progress,
        TaskCompletionSource<ConversionResult> outcome,
        DesktopWorkerWatchdog watchdog,
        int workerPid)
    {
        try
        {
            while (reader.ReadLine() is { } line)
            {
                var message = WorkerLine.Read(line);
                if (message is null) continue;

                var now = DateTime.UtcNow;
                switch (message.Type)
                {
                    case WorkerMessage.Progress when Translate(message) is { } report:
                        watchdog.RecordProgress(report.Stage, report.Fraction, now);
                        progress.Report(report with { WorkerPid = report.WorkerPid ?? workerPid });
                        break;

                    case WorkerMessage.Beat when Translate(message) is { } beat:
                        watchdog.RecordBeat(beat.CpuPercent, now);
                        progress.Report(beat with { WorkerPid = beat.WorkerPid ?? workerPid });
                        break;

                    case WorkerMessage.Result when message.ResultBody is { } result:
                        watchdog.RecordActivity(now);
                        outcome.TrySetResult(result);
                        break;

                    case WorkerMessage.Error:
                        watchdog.RecordActivity(now);
                        outcome.TrySetException(
                            new InvalidOperationException(message.Message ?? "The conversion failed."));
                        break;

                    case WorkerMessage.Cancelled:
                        watchdog.RecordActivity(now);
                        outcome.TrySetCanceled();
                        break;
                }
            }
        }
        catch (Exception ex) when (ex is IOException or ObjectDisposedException or InvalidOperationException)
        {
            // Pipe closed; outcome handled by caller.
        }
    }

    private static bool TryFormatTriple(double[]? values, bool requireNonZero, out string? formatted)
    {
        formatted = null;
        if (values is not { Length: 3 })
            return false;

        double x = values[0], y = values[1], z = values[2];
        if (!double.IsFinite(x) || !double.IsFinite(y) || !double.IsFinite(z))
            return false;

        if (requireNonZero)
        {
            double lenSq = x * x + y * y + z * z;
            if (!double.IsFinite(lenSq) || lenSq <= 1e-18)
                return false;
        }

        formatted = string.Create(CultureInfo.InvariantCulture, $"{x:R},{y:R},{z:R}");
        return true;
    }

    private static TimeSpan DefaultPollInterval(TimeSpan zeroCpuTimeout, TimeSpan silentTimeout)
    {
        TimeSpan shortest = TimeSpan.FromSeconds(4);
        if (zeroCpuTimeout > TimeSpan.Zero && zeroCpuTimeout != Timeout.InfiniteTimeSpan && zeroCpuTimeout < shortest)
            shortest = zeroCpuTimeout;
        if (silentTimeout > TimeSpan.Zero && silentTimeout != Timeout.InfiniteTimeSpan && silentTimeout < shortest)
            shortest = silentTimeout;

        double ms = Math.Clamp(shortest.TotalMilliseconds / 4.0, 25.0, 1000.0);
        return TimeSpan.FromMilliseconds(ms);
    }

    private static void Drain(StreamReader source, StringBuilder sink)
    {
        try
        {
            while (source.ReadLine() is { } line)
            {
                lock (sink)
                {
                    if (sink.Length < 8_000)
                        sink.AppendLine(line);
                }
            }
        }
        catch
        {
            // Ignore stream teardown exceptions.
        }
    }

    private static void KillTreeQuietly(Process process)
    {
        try
        {
            if (!process.HasExited)
                process.Kill(entireProcessTree: true);
        }
        catch
        {
            // Already exited.
        }
    }

    private static void QuietDispose(IDisposable disposable)
    {
        try
        {
            disposable.Dispose();
        }
        catch
        {
            // Ignore broken pipe on teardown.
        }
    }

    private static int SafeExitCode(Process process)
    {
        try
        {
            return process.HasExited ? process.ExitCode : -1;
        }
        catch
        {
            return -1;
        }
    }

    private static string Tail(StringBuilder noise)
    {
        string text;
        lock (noise) text = noise.ToString().Trim();
        if (text.Length == 0) return "";
        return " " + (text.Length <= 400 ? text : text[^400..]);
    }

    private static void TryDeleteDirectory(string dir)
    {
        for (int attempt = 0; attempt < 4; attempt++)
        {
            try
            {
                if (Directory.Exists(dir))
                    Directory.Delete(dir, recursive: true);
                return;
            }
            catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
            {
                Thread.Sleep(50);
            }
        }
    }
}
