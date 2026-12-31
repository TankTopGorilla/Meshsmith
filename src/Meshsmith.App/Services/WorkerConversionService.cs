using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.IO.Pipes;
using System.Text;
using Meshsmith.Core.Export;
using Meshsmith.Core.Import;
using Meshsmith.Core.Ipc;
using Meshsmith.Core.Pipeline;

namespace Meshsmith.App.Services;

/// <summary>Runs the conversion in a child process: an OCCT crash, hang or stack overflow then kills
/// the worker instead of the window. Cancellation is a <c>cancel</c> line down the pipe plus a kill
/// after a short grace period, because the one thing a cooperative token cannot do is interrupt a
/// call that never returns.</summary>
public sealed class WorkerConversionService : IConversionService
{
    public static readonly TimeSpan DefaultZeroCpuStallTimeout = WorkerWatchdog.DefaultZeroCpuStallTimeout;
    public static readonly TimeSpan DefaultSilentWorkerTimeout = WorkerWatchdog.DefaultSilentWorkerTimeout;

    private readonly string _workerPath;
    private readonly string _workRoot;
    private readonly TimeSpan _killAfter;
    private readonly TimeSpan _connectWithin;
    private readonly TimeSpan _zeroCpuStallTimeout;
    private readonly TimeSpan _silentWorkerTimeout;
    private readonly TimeSpan _watchdogPollInterval;
    private readonly Action<string> _log;

    /// <param name="workerPath">Defaults to <c>Meshsmith.Worker.exe</c> beside this app. The worker
    /// is a console build of the same Core, so it starts in ~0.3 s instead of paying WPF's startup,
    /// and it shares the app's <c>occt</c> folder rather than shipping a second copy.</param>
    /// <param name="killAfter">How long a cancelled worker may take to unwind before it is killed.</param>
    /// <param name="connectWithin">How long a freshly started worker may take to open the pipe.</param>
    /// <param name="workRoot">Where the per-run working directory is created. Defaults to the
    /// system temp directory; tests point it somewhere they can inspect.</param>
    /// <param name="zeroCpuStallTimeout">Kill and fail if beats report 0% CPU with zero progress for this long (default 90 s).</param>
    /// <param name="silentWorkerTimeout">Kill and fail if zero beats or progress arrive for this long (default 30 s).</param>
    /// <param name="watchdogPollInterval">Override watchdog polling cadence (optional; defaults to a safe fraction of the shortest timeout).</param>
    /// <param name="log">Optional sink for diagnostic log lines; defaults to <see cref="App.Log"/>.</param>
    public WorkerConversionService(string? workerPath = null, TimeSpan? killAfter = null,
                                   TimeSpan? connectWithin = null, string? workRoot = null,
                                   TimeSpan? zeroCpuStallTimeout = null,
                                   TimeSpan? silentWorkerTimeout = null,
                                   TimeSpan? watchdogPollInterval = null,
                                   Action<string>? log = null)
    {
        _workerPath = workerPath ?? Path.Combine(AppContext.BaseDirectory, "Meshsmith.Worker.exe");
        _workRoot = workRoot ?? Path.GetTempPath();
        _killAfter = killAfter ?? TimeSpan.FromSeconds(2);
        _connectWithin = connectWithin ?? TimeSpan.FromSeconds(30);
        _zeroCpuStallTimeout = zeroCpuStallTimeout ?? DefaultZeroCpuStallTimeout;
        _silentWorkerTimeout = silentWorkerTimeout ?? DefaultSilentWorkerTimeout;
        _watchdogPollInterval = watchdogPollInterval ?? DefaultPollInterval(_zeroCpuStallTimeout, _silentWorkerTimeout);
        _log = log ?? App.Log;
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

    /// <summary>Every flag the child understands, in the order it expects them. Pure so the
    /// switches can be asserted without starting a process.</summary>
    public static IReadOnlyList<string> BuildArguments(string stlPath, string work,
                                                       ConversionSettings settings, string pipeName)
    {
        var arguments = new List<string>
        {
            "--pipe", pipeName,
            "--input", stlPath,
            "--work", work,
            "--repair", settings.Repair ? "true" : "false",
            "--verify", settings.VerifyArtifacts ? "true" : "false"
        };

        if (settings.ToleranceOverride is { } tolerance)
        {
            arguments.Add("--tolerance");
            arguments.Add(tolerance.ToString("R", CultureInfo.InvariantCulture));
        }

        if (settings.Mode != ConversionMode.Prismatic)
        {
            arguments.Add("--mode");
            arguments.Add(settings.Mode.ToString().ToLowerInvariant());
        }

        if (settings.ScanAwarePrismatic is { } scanAware)
        {
            arguments.Add("--scan-aware");
            arguments.Add(scanAware ? "true" : "false");
        }

        if (settings.FreeformDetail != Meshsmith.Core.Freeform.FreeformDetailPreset.Medium)
        {
            arguments.Add("--detail");
            arguments.Add(settings.FreeformDetail.ToString().ToLowerInvariant());
        }

        if (settings.ThickenMm is > 0)
        {
            arguments.Add("--thicken");
            arguments.Add(settings.ThickenMm.Value.ToString("R", CultureInfo.InvariantCulture));
        }

        var resolvedAlignment = settings.ResolvedAlignment;
        if (settings.AutoAlign && resolvedAlignment != AlignmentMode.Datum321)
        {
            arguments.Add("--align");
            arguments.Add("true");
        }

        if (resolvedAlignment != AlignmentMode.None)
        {
            arguments.Add("--align-mode");
            arguments.Add(resolvedAlignment.ToCliToken());
        }

        if (settings.Symmetry != Meshsmith.Core.Freeform.SymmetryMode.AutoTopology)
        {
            arguments.Add("--symmetry");
            arguments.Add(settings.Symmetry switch
            {
                Meshsmith.Core.Freeform.SymmetryMode.StrictSymmetric => "strict",
                Meshsmith.Core.Freeform.SymmetryMode.None => "none",
                _ => "auto"
            });
        }

        if (settings.InputUnits != InputUnitMode.Auto)
        {
            arguments.Add("--units");
            arguments.Add(settings.InputUnits.ToCliToken());
        }

        if (settings.StepSchema != StepSchema.Ap242)
        {
            arguments.Add("--step-schema");
            arguments.Add(settings.StepSchema.ToCliToken());
        }

        if (!settings.PreserveMountingHoles)
        {
            arguments.Add("--preserve-holes");
            arguments.Add("false");
        }

        if (!settings.WriteIges)
        {
            arguments.Add("--iges");
            arguments.Add("false");
        }

        if (double.IsFinite(settings.CreaseAngleDeg) && Math.Abs(settings.CreaseAngleDeg - 35.0) > 1e-6)
        {
            arguments.Add("--crease");
            arguments.Add(Math.Clamp(settings.CreaseAngleDeg, 0.0, 180.0).ToString("R", CultureInfo.InvariantCulture));
        }

        if (!settings.AdaptiveRefinement)
        {
            arguments.Add("--adaptive-refine");
            arguments.Add("false");
        }

        if (settings.DatumNormalOverride is { Length: 3 } datumNormal && IsValidNonZeroVector3(datumNormal))
        {
            arguments.Add("--datum-normal");
            arguments.Add(FormatVector3(datumNormal));
        }

        if (settings.LockedHoleCenters is { Count: > 0 } lockedHoles)
        {
            foreach (var hole in lockedHoles)
            {
                if (hole is { Length: 3 } && IsFiniteVector3(hole))
                {
                    arguments.Add("--lock-hole");
                    arguments.Add(FormatVector3(hole));
                }
            }
        }

        return arguments;
    }

    private static bool IsFiniteVector3(double[] v) =>
        double.IsFinite(v[0]) && double.IsFinite(v[1]) && double.IsFinite(v[2]);

    private static bool IsValidNonZeroVector3(double[] v) =>
        IsFiniteVector3(v) && (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) > 1e-24;

    private static string FormatVector3(double[] v) =>
        string.Create(CultureInfo.InvariantCulture, $"{v[0]:R},{v[1]:R},{v[2]:R}");

    public async Task<ConversionResult> ConvertAsync(string stlPath, ConversionSettings settings,
                                                     IProgress<ConversionProgress> progress,
                                                     CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();

        var pipeName = "ms-" + Guid.NewGuid().ToString("N")[..12];
        await using var pipe = new NamedPipeServerStream(pipeName, PipeDirection.InOut, 1,
                                                         PipeTransmissionMode.Byte, PipeOptions.Asynchronous);

        var start = new ProcessStartInfo(_workerPath)
        {
            UseShellExecute = false,
            CreateNoWindow = true,
            RedirectStandardOutput = true,   // OCCT's own chatter, kept for the failure message
            RedirectStandardError = true
        };

        // The work directory is chosen here, so the argument order is fixed in one place and the
        // test can assert the exact strings the child will parse.
        var work = Path.Combine(_workRoot, $"meshsmith-{Guid.NewGuid():N}");
        foreach (var argument in BuildArguments(stlPath, work, settings, pipeName))
            start.ArgumentList.Add(argument);

        using var worker = Process.Start(start)
            ?? throw new InvalidOperationException("could not start the conversion worker");
        int workerPid = worker.Id;
        _log($"worker pid={workerPid} started mode={settings.Mode} input={Path.GetFileName(stlPath)}");

        var noise = new StringBuilder();
        // Drain stdout and stderr concurrently so a child writing >4 KB to stderr before stdout
        // closes cannot deadlock on a full Windows pipe buffer.
        var drainOut = Task.Run(() => Drain(worker.StandardOutput, noise));
        var drainErr = Task.Run(() => Drain(worker.StandardError, noise));
        var drain = Task.WhenAll(drainOut, drainErr);

        // A worker that dies at startup or is cancelled before connecting must settle immediately.
        using var connectCts = CancellationTokenSource.CreateLinkedTokenSource(cancellationToken);
        var connecting = pipe.WaitForConnectionAsync(connectCts.Token);
        var exitedEarly = worker.WaitForExitAsync(connectCts.Token);
        var timeoutTask = Task.Delay(_connectWithin, connectCts.Token);
        var winner = await Task.WhenAny(connecting, exitedEarly, timeoutTask)
                               .ConfigureAwait(false);
        connectCts.Cancel();

        if (winner != connecting || connecting.IsCanceled || connecting.IsFaulted)
        {
            try
            {
                worker.Kill(entireProcessTree: true);
            }
            catch (Exception)
            {
                // Already gone.
            }

            await Task.WhenAny(drain, Task.Delay(TimeSpan.FromMilliseconds(250))).ConfigureAwait(false);
            TryDelete(work);

            if (cancellationToken.IsCancellationRequested) throw new OperationCanceledException(cancellationToken);

            if (winner == exitedEarly)
            {
                _log($"worker pid={workerPid} exited before connect (exit code {ExitCode(worker)})");
                throw new InvalidOperationException(
                    $"The conversion worker stopped before it opened its end (exit code {ExitCode(worker)}).{Tail(noise)}");
            }

            if (winner == connecting && connecting.IsFaulted)
                await connecting.ConfigureAwait(false);

            _log($"worker pid={workerPid} timed out connecting within {_connectWithin.TotalSeconds:0.0}s");
            throw new InvalidOperationException("the conversion worker did not start");
        }

        _log($"worker pid={workerPid} connected");

        var reader = new StreamReader(pipe, new UTF8Encoding(false));
        var writer = new StreamWriter(pipe, new UTF8Encoding(false)) { AutoFlush = true };

        var watchdog = new WorkerWatchdog(DateTime.UtcNow, _zeroCpuStallTimeout, _silentWorkerTimeout);
        var outcome = new TaskCompletionSource<ConversionResult>(TaskCreationOptions.RunContinuationsAsynchronously);
        var reading = Task.Run(() => PumpMessages(reader, progress, outcome, watchdog, workerPid));
        using var watchdogCts = CancellationTokenSource.CreateLinkedTokenSource(cancellationToken);
        var watchdogTask = RunWatchdogAsync(worker, workerPid, watchdog, noise, drain, outcome,
                                            watchdogCts.Token, cancellationToken);
        using var registration = cancellationToken.Register(() => Stop(worker, workerPid, writer));

        // A successful run keeps its directory: Save copies the STEP/IGES out of it. A cancelled or
        // failed one has nothing worth keeping, so it is removed on the way out.
        bool keepOutput = false;

        try
        {
            await Task.WhenAny(outcome.Task, worker.WaitForExitAsync()).ConfigureAwait(false);

            // If the watchdog tripped and killed the worker, wait for it to attach the TimeoutException
            // before inspecting `outcome` so a watchdog kill is never misreported as an unexpected exit.
            if (watchdog.IsTripped)
                await watchdogTask.ConfigureAwait(false);
            else
                watchdogCts.Cancel();

            // The last line can still be in flight when the process exits.
            await Task.WhenAny(reading, Task.Delay(TimeSpan.FromMilliseconds(750))).ConfigureAwait(false);

            if (!outcome.Task.IsCompleted)
            {
                if (cancellationToken.IsCancellationRequested) throw new OperationCanceledException(cancellationToken);

                int code = ExitCode(worker);
                _log($"worker pid={workerPid} stopped unexpectedly (exit code {code})");
                throw new InvalidOperationException(
                    $"The conversion worker stopped unexpectedly (exit code {code}).{Tail(noise)}");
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
            catch (Exception)
            {
                // Watchdog task is best-effort cleanup.
            }

            if (!worker.HasExited)
            {
                try
                {
                    worker.Kill(entireProcessTree: true);
                }
                catch (InvalidOperationException)
                {
                    // It exited between the check and the kill.
                }
            }

            // Give the drains a moment so the message above is complete.
            await Task.WhenAny(drain, Task.Delay(TimeSpan.FromMilliseconds(250))).ConfigureAwait(false);

            Quiet(reader);
            Quiet(writer);

            if (!keepOutput) TryDelete(work);
        }
    }

    private async Task RunWatchdogAsync(Process worker, int workerPid, WorkerWatchdog watchdog,
                                        StringBuilder noise, Task drain,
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

            if (userCancellation.IsCancellationRequested || outcome.Task.IsCompleted) return;

            var now = DateTime.UtcNow;
            if (watchdog.ConsumeZeroCpuWarning(now, workerPid) is { } warning)
                _log(warning);

            if (watchdog.TryTrip(now, out var trip) && trip is not null)
            {
                if (userCancellation.IsCancellationRequested || outcome.Task.IsCompleted) return;

                try
                {
                    if (!worker.HasExited) worker.Kill(entireProcessTree: true);
                }
                catch (Exception)
                {
                    // Already gone.
                }

                await Task.WhenAny(drain, Task.Delay(TimeSpan.FromMilliseconds(250))).ConfigureAwait(false);
                string message = WorkerWatchdog.FormatMessage(trip, workerPid, Tail(noise));
                _log($"worker pid={workerPid} watchdog triggered ({trip.Kind}): {message}");
                outcome.TrySetException(new TimeoutException(message));
                return;
            }
        }
    }

    /// <summary>Removes a working directory the run did not keep. Deleting can lose a race with the
    /// worker's own shutdown, so it retries briefly instead of leaving the directory behind.</summary>
    private static void TryDelete(string directory)
    {
        for (int attempt = 0; attempt < 4; attempt++)
        {
            try
            {
                if (Directory.Exists(directory)) Directory.Delete(directory, recursive: true);
                return;
            }
            catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
            {
                Thread.Sleep(50);
            }
        }
    }

    /// <summary>Disposing a writer over a pipe the worker has already closed throws "pipe is
    /// broken". That is not a reason to fail a conversion that already returned its result.</summary>
    private static void Quiet(IDisposable disposable)
    {
        try
        {
            disposable.Dispose();
        }
        catch (Exception ex) when (ex is IOException or ObjectDisposedException or InvalidOperationException)
        {
            // The other end is gone; nothing to flush to.
        }
    }

    /// <summary>Ask politely, then insist: a worker stuck inside an OCCT call never reads the line.</summary>
    private void Stop(Process worker, int workerPid, StreamWriter writer)
    {
        _log($"worker pid={workerPid} cancel requested");
        try
        {
            writer.WriteLine("cancel");
        }
        catch (Exception ex) when (ex is IOException or InvalidOperationException or ObjectDisposedException)
        {
            // Already gone; the wait below settles it.
        }

        _ = Task.Run(async () =>
        {
            try
            {
                await worker.WaitForExitAsync().WaitAsync(_killAfter).ConfigureAwait(false);
            }
            catch (Exception ex) when (ex is TimeoutException or InvalidOperationException or ObjectDisposedException)
            {
                try
                {
                    _log($"worker pid={workerPid} force-killing process tree after cancel grace");
                    worker.Kill(entireProcessTree: true);
                }
                catch (Exception)
                {
                    // Nothing left to kill.
                }
            }
        });
    }

    /// <summary>Progress and beats become one report type; anything else is not a report.
    /// Public so the mapping is tested without a pipe and a child process.</summary>
    public static ConversionProgress? Translate(WorkerMessage message) => message.Type switch
    {
        WorkerMessage.Progress when message.Stage is not null =>
            new ConversionProgress(message.Stage, message.Fraction ?? 0,
                                   Detail: message.Detail,
                                   ResolvedMode: message.ResolvedMode,
                                   WorkerPid: message.Pid),
        WorkerMessage.Beat =>
            new ConversionProgress("", 0, message.Cpu ?? 0, IsBeat: true,
                                   Detail: message.Detail,
                                   ResolvedMode: message.ResolvedMode,
                                   WorkerPid: message.Pid),
        _ => null
    };

    private static void PumpMessages(StreamReader reader, IProgress<ConversionProgress> progress,
                                     TaskCompletionSource<ConversionResult> outcome,
                                     WorkerWatchdog watchdog, int workerPid)
    {
        try
        {
            while (reader.ReadLine() is { } line)
            {
                var message = WorkerLine.Read(line);
                if (message is null) continue;   // a stray line is not a reason to fail a conversion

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
                            new InvalidOperationException(message.Message ?? "the conversion failed"));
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
            // The pipe broke under us; the exit code and the captured output tell the story.
        }
    }

    private static void Drain(StreamReader source, StringBuilder sink)
    {
        try
        {
            while (source.ReadLine() is { } line)
            {
                lock (sink)
                {
                    // OCCT prints a banner per export; keep a window, not the whole transcript.
                    if (sink.Length < 8_000) sink.AppendLine(line);
                }
            }
        }
        catch (Exception ex) when (ex is IOException or ObjectDisposedException or InvalidOperationException)
        {
        }
    }

    private static int ExitCode(Process worker)
    {
        try
        {
            return worker.HasExited ? worker.ExitCode : -1;
        }
        catch (InvalidOperationException)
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
}
