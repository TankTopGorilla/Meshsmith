using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.IO.Pipes;
using System.Text;
using Meshsmith.Core.Ipc;
using Meshsmith.Core.Pipeline;

namespace Meshsmith.Worker;

/// <summary>The child half of the conversion: a console process that owns nothing but the pipeline.
/// It owns nothing but the pipeline, so an OCCT crash, hang or stack overflow dies with this
/// process instead of taking the window down.
///
/// The protocol rides a named pipe rather than stdout on purpose: the OCCT exporters print their
/// own chatter to stdout, and a shared stream is one interleaved write away from a lost result.
/// The parent cancels by writing <c>cancel</c> down the same pipe; a parent that dies breaks the
/// pipe, which is read here as EOF and treated identically.</summary>
internal static class Program
{
    private const int ExitOk = 0;
    private const int ExitFailed = 2;
    private const int ExitCancelled = 3;
    private const int ExitUsage = 4;

    private static readonly object OutputGate = new();
    private static readonly object LogGate = new();
    private static readonly string WorkerLogPath = Path.Combine(Path.GetTempPath(), "meshsmith-app.log");

    private static int Main(string[] args)
    {
        // Before any Occt type is JITted: the native payload lives in occt/x64 beside this exe.
        Meshsmith.Core.NativeLoader.Configure();

        string? pipeName = null;
        string? input = null;
        string? work = null;
        double? tolerance = null;

        // Absent flag means "as it always was": an older app driving a newer worker must not
        // silently lose repair.
        bool repair = true;
        bool verify = true;
        bool writeIges = true;
        bool? treatAsMillimetres = null;
        var mode = ConversionMode.Prismatic;
        var detail = Meshsmith.Core.Freeform.FreeformDetailPreset.Medium;
        double? thickenMm = null;
        bool autoAlign = false;
        var symmetry = Meshsmith.Core.Freeform.SymmetryMode.AutoTopology;

        for (int i = 0; i < args.Length - 1; i++)
        {
            switch (args[i])
            {
                case "--pipe": pipeName = args[++i]; break;
                case "--input": input = args[++i]; break;
                case "--work": work = args[++i]; break;
                case "--repair": repair = ReadSwitch(args[++i], fallback: true); break;
                case "--verify": verify = ReadSwitch(args[++i], fallback: true); break;
                case "--iges": writeIges = ReadSwitch(args[++i], fallback: true); break;
                case "--units":
                    treatAsMillimetres = args[++i].ToLowerInvariant() switch
                    {
                        "mm" => true,
                        "m" => false,
                        _ => null
                    };
                    break;
                case "--tolerance":
                    if (double.TryParse(args[++i], System.Globalization.CultureInfo.InvariantCulture,
                                        out var value)) tolerance = value;
                    break;
                case "--mode":
                    mode = args[++i].ToLowerInvariant() switch
                    {
                        "freeform" => ConversionMode.Freeform,
                        "auto" => ConversionMode.Auto,
                        _ => ConversionMode.Prismatic
                    };
                    break;
                case "--detail":
                    detail = args[++i].ToLowerInvariant() switch
                    {
                        "coarse" => Meshsmith.Core.Freeform.FreeformDetailPreset.Coarse,
                        "fine" => Meshsmith.Core.Freeform.FreeformDetailPreset.Fine,
                        _ => Meshsmith.Core.Freeform.FreeformDetailPreset.Medium
                    };
                    break;
                case "--thicken":
                    if (double.TryParse(args[++i], System.Globalization.CultureInfo.InvariantCulture,
                                        out var th) && th > 0) thickenMm = th;
                    break;
                case "--align":
                    autoAlign = ReadSwitch(args[++i], fallback: false);
                    break;
                case "--symmetry":
                    symmetry = args[++i].ToLowerInvariant() switch
                    {
                        "strict" => Meshsmith.Core.Freeform.SymmetryMode.StrictSymmetric,
                        "none" => Meshsmith.Core.Freeform.SymmetryMode.None,
                        _ => Meshsmith.Core.Freeform.SymmetryMode.AutoTopology
                    };
                    break;
            }
        }

        if (string.IsNullOrWhiteSpace(pipeName) || string.IsNullOrWhiteSpace(input)) return ExitUsage;

        using var pipe = new NamedPipeClientStream(".", pipeName, PipeDirection.InOut, PipeOptions.Asynchronous);
        try
        {
            pipe.Connect(10_000);
        }
        catch (Exception ex) when (ex is TimeoutException or IOException)
        {
            return ExitUsage;   // the parent never opened its end
        }

        var reader = new StreamReader(pipe, new UTF8Encoding(false));
        var writer = new StreamWriter(pipe, new UTF8Encoding(false)) { AutoFlush = true };

        // A beat is the difference between "slow" and "stuck" on the other end of the pipe: the
        // parent shows the child's CPU share while a stage is running and says so when the beats stop.
        var self = Process.GetCurrentProcess();
        int selfPid = self.Id;
        var lastBeatAt = DateTime.UtcNow;
        var lastCpu = self.TotalProcessorTime;
        int lastChildPid = 0;
        TimeSpan lastChildCpu = TimeSpan.Zero;
        string? resolvedMode = mode == ConversionMode.Auto ? null : mode.ToString();
        string lastStage = "starting";
        double lastFraction = 0;

        LogWorker(selfPid, string.Create(CultureInfo.InvariantCulture,
            $"start mode={mode} detail={detail} repair={repair} verify={verify} iges={writeIges} align={autoAlign} symmetry={symmetry} input={Path.GetFileName(input)}"));

        using var beat = new Timer(_ =>
        {
            try
            {
                self.Refresh();
                var now = DateTime.UtcNow;
                var cpu = self.TotalProcessorTime;
                double wall = (now - lastBeatAt).TotalMilliseconds;
                double used = (cpu - lastCpu).TotalMilliseconds;
                lastBeatAt = now;
                lastCpu = cpu;

                int childPid = Meshsmith.Core.Freeform.InstantMeshesRemesher.ActiveChildProcessId;
                if (childPid > 0)
                {
                    try
                    {
                        using var child = Process.GetProcessById(childPid);
                        var childCpu = child.TotalProcessorTime;
                        if (childPid == lastChildPid && childCpu >= lastChildCpu)
                            used += (childCpu - lastChildCpu).TotalMilliseconds;
                        lastChildPid = childPid;
                        lastChildCpu = childCpu;
                    }
                    catch
                    {
                        lastChildPid = 0;
                        lastChildCpu = TimeSpan.Zero;
                    }
                }
                else
                {
                    lastChildPid = 0;
                    lastChildCpu = TimeSpan.Zero;
                }

                double percent = wall > 1 ? Math.Clamp(used / wall * 100, 0, 999) : 0;
                Emit(writer, new WorkerMessage
                {
                    Type = WorkerMessage.Beat,
                    Cpu = Math.Round(percent),
                    ResolvedMode = Volatile.Read(ref resolvedMode),
                    Pid = selfPid
                });
            }
            catch (Exception)
            {
                // A missing beat costs visibility, never the conversion.
            }
        }, null, TimeSpan.FromSeconds(2), TimeSpan.FromSeconds(2));

        using var cancellation = new CancellationTokenSource();
        var control = new Thread(() => Watch(reader, cancellation, selfPid, () =>
        {
            // The parent is gone, so nobody will ever read our result: give the pipeline a moment
            // to unwind and then leave. Without this, a worker parked in an OCCT call keeps
            // burning CPU for a window that no longer exists.
            LogWorker(selfPid, "parent pipe closed; scheduling exit");
            _ = Task.Delay(2_000).ContinueWith(_ => Environment.Exit(ExitCancelled),
                                               TaskScheduler.Default);
        }))
        {
            IsBackground = true,
            Name = "worker-control"
        };
        control.Start();

        try
        {
            var result = ConversionPipeline.Run(input, new ConversionOptions
            {
                WorkingDirectory = work,
                ToleranceOverride = tolerance,
                RepairMesh = repair,
                VerifyArtifacts = verify,
                WriteIges = writeIges,
                TreatNumbersAsMillimetres = treatAsMillimetres,
                Mode = mode,
                Freeform = new Meshsmith.Core.Freeform.FreeformOptions(
                    Detail: detail,
                    ThickenMm: thickenMm,
                    AutoAlign: autoAlign,
                    Symmetry: symmetry),
                KeepTemporaryFiles = true,
                Progress = (stage, fraction) =>
                {
                    var inferred = InferResolvedMode(mode, Volatile.Read(ref resolvedMode), stage, fraction);
                    if (inferred is not null) Volatile.Write(ref resolvedMode, inferred);
                    string? detailName = InferDetail(inferred, stage, fraction);
                    lastStage = stage;
                    lastFraction = fraction;

                    Emit(writer, new WorkerMessage
                    {
                        Type = WorkerMessage.Progress,
                        Stage = stage,
                        Fraction = fraction,
                        Detail = detailName,
                        ResolvedMode = inferred,
                        Pid = selfPid
                    });
                }
            }, cancellation.Token);

            string finalResolved = string.Equals(result.Kind, "freeform", StringComparison.OrdinalIgnoreCase)
                ? "Freeform"
                : Volatile.Read(ref resolvedMode) ?? "Prismatic";
            LogWorker(selfPid, string.Create(CultureInfo.InvariantCulture,
                $"complete mode={mode} resolved={finalResolved} kind={result.Kind} faces={result.FaceCount} solids={result.SolidCount} valid={result.IsValidSolid} elapsed={result.ElapsedSeconds:0.00}s"));

            beat.Dispose();   // no beat may follow the result line
            Emit(writer, new WorkerMessage
            {
                Type = WorkerMessage.Result,
                ResolvedMode = finalResolved,
                Pid = selfPid,
                ResultBody = result
            });
            return ExitOk;
        }
        catch (OperationCanceledException)
        {
            beat.Dispose();
            LogWorker(selfPid, string.Create(CultureInfo.InvariantCulture,
                $"cancelled mode={mode} resolved={Volatile.Read(ref resolvedMode) ?? "unknown"} last_stage={lastStage} fraction={lastFraction:0.00}"));
            Emit(writer, new WorkerMessage { Type = WorkerMessage.Cancelled, Pid = selfPid });
            return ExitCancelled;
        }
        catch (Exception ex)
        {
            beat.Dispose();
            LogWorker(selfPid, string.Create(CultureInfo.InvariantCulture,
                $"error mode={mode} resolved={Volatile.Read(ref resolvedMode) ?? "unknown"} last_stage={lastStage} fraction={lastFraction:0.00} {ex.GetType().Name}: {ex.Message}"));
            // One line, one message: the parent turns this into the error card.
            Emit(writer, new WorkerMessage { Type = WorkerMessage.Error, Message = ex.Message, Pid = selfPid });
            return ExitFailed;
        }
        finally
        {
            // Both streams sit on the same pipe; disposing one the parent already closed throws
            // "pipe is broken", which would turn an orderly exit into a crash dump.
            Quiet(reader);
            Quiet(writer);
        }
    }

    private static string? InferResolvedMode(ConversionMode requested, string? current, string stage, double fraction)
    {
        if (requested != ConversionMode.Auto) return requested.ToString();

        if (string.Equals(stage, "recognising", StringComparison.OrdinalIgnoreCase))
        {
            if (Math.Abs(fraction - 0.20) > 0.001) return "Freeform";
            return current ?? "Prismatic";
        }

        if (string.Equals(stage, "building", StringComparison.OrdinalIgnoreCase))
        {
            if (fraction < 0.549) return "Freeform";
            return current ?? "Prismatic";
        }

        return current;
    }

    private static string? InferDetail(string? resolvedMode, string stage, double fraction)
    {
        if (string.Equals(resolvedMode, "Freeform", StringComparison.OrdinalIgnoreCase))
        {
            return stage switch
            {
                "recognising" => fraction < 0.249 ? "cleaning" : "remeshing",
                "building" => fraction < 0.649 ? "fitting" : "surfacing",
                "sewing" => "exporting",
                _ => null
            };
        }

        if (string.Equals(resolvedMode, "Prismatic", StringComparison.OrdinalIgnoreCase))
        {
            if (stage == "reading" && fraction >= 0.14) return "decimating";
            if (stage == "sewing" && fraction >= 0.84) return "fallback";
        }

        return null;
    }

    private static void LogWorker(int pid, string message)
    {
        try
        {
            lock (LogGate)
            {
                File.AppendAllText(WorkerLogPath, $"{DateTime.Now:HH:mm:ss.fff} [worker pid={pid}] {message}\n");
            }
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            // A missing log line is never worth affecting the conversion.
        }
    }

    /// <summary>A malformed switch is not worth a usage error: the pipeline's default is the safe
    /// answer, and the parent only ever sends true/false.</summary>
    private static bool ReadSwitch(string text, bool fallback) =>
        bool.TryParse(text, out var value) ? value : fallback;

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

    /// <summary>Reads control lines until the pipe closes. EOF means the parent is gone, so the
    /// conversion is abandoned rather than left running against a dead UI.</summary>
    private static void Watch(StreamReader reader, CancellationTokenSource cancellation, int pid, Action parentGone)
    {
        try
        {
            while (reader.ReadLine() is { } line)
            {
                if (line.Trim().Equals("cancel", StringComparison.OrdinalIgnoreCase))
                {
                    LogWorker(pid, "cancel signal received from parent");
                    cancellation.Cancel();
                    return;
                }
            }
        }
        catch (Exception ex) when (ex is IOException or ObjectDisposedException)
        {
            // The pipe broke; fall through to the same conclusion as EOF.
        }

        try
        {
            cancellation.Cancel();
        }
        catch (ObjectDisposedException)
        {
            // The conversion finished first and disposed the source.
        }

        // Reached only when the pipe ended rather than when a cancel line arrived: the parent died.
        parentGone();
    }

    private static void Emit(StreamWriter writer, WorkerMessage message)
    {
        var line = WorkerLine.Write(message);
        lock (OutputGate)
        {
            try
            {
                writer.WriteLine(line);
            }
            catch (Exception ex) when (ex is IOException or ObjectDisposedException)
            {
                // The parent stopped listening; the next checkpoint abandons the conversion anyway.
            }
        }
    }
}
