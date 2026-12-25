using System.Globalization;

namespace Meshsmith.App.Services;

public enum WatchdogStallKind
{
    None,
    ZeroCpuStall,
    WorkerSilent
}

public sealed record WatchdogTrip(
    WatchdogStallKind Kind,
    string LastStage,
    double LastFraction,
    TimeSpan Elapsed,
    TimeSpan QuietFor,
    TimeSpan SilentFor,
    TimeSpan ZeroCpuFor,
    double LastCpuPercent);

/// <summary>
/// Tracks worker liveness across two distinct failure modes:
/// (1) 0%-CPU stall — the worker keeps sending beats with <c>cpu == 0</c> while making no progress
/// (e.g. a native Win32/COM/driver wait); and
/// (2) silent worker — the worker sends neither beats nor progress over the pipe at all.
/// Pure with respect to time: every method takes <c>nowUtc</c> so transitions can be verified
/// deterministically without sleeping.
/// </summary>
public sealed class WorkerWatchdog
{
    public static readonly TimeSpan DefaultZeroCpuStallTimeout = TimeSpan.FromSeconds(90);
    public static readonly TimeSpan DefaultSilentWorkerTimeout = TimeSpan.FromSeconds(30);
    public static readonly TimeSpan DefaultZeroCpuWarningInterval = TimeSpan.FromSeconds(15);

    private readonly object _gate = new();
    private readonly DateTime _startedUtc;
    private readonly TimeSpan _zeroCpuStallTimeout;
    private readonly TimeSpan _silentWorkerTimeout;
    private readonly TimeSpan _zeroCpuWarningInterval;

    private DateTime _lastMessageUtc;
    private DateTime _lastProgressUtc;
    private DateTime? _zeroCpuSinceUtc;
    private string _lastStage = "starting";
    private double _lastFraction;
    private double _lastCpuPercent;
    private int _lastWarningBucket;
    private WatchdogTrip? _tripped;

    public WorkerWatchdog(DateTime startedUtc,
                          TimeSpan? zeroCpuStallTimeout = null,
                          TimeSpan? silentWorkerTimeout = null,
                          TimeSpan? zeroCpuWarningInterval = null)
    {
        _startedUtc = startedUtc;
        _lastMessageUtc = startedUtc;
        _lastProgressUtc = startedUtc;
        _zeroCpuStallTimeout = zeroCpuStallTimeout ?? DefaultZeroCpuStallTimeout;
        _silentWorkerTimeout = silentWorkerTimeout ?? DefaultSilentWorkerTimeout;
        _zeroCpuWarningInterval = zeroCpuWarningInterval ?? DefaultZeroCpuWarningInterval;
    }

    public bool IsTripped
    {
        get
        {
            lock (_gate) return _tripped is not null;
        }
    }

    public void RecordProgress(string stage, double fraction, DateTime nowUtc)
    {
        lock (_gate)
        {
            if (!string.IsNullOrWhiteSpace(stage)) _lastStage = stage;
            _lastFraction = Math.Clamp(fraction, 0, 1);
            _lastProgressUtc = nowUtc;
            _lastMessageUtc = nowUtc;
            _zeroCpuSinceUtc = null;
            _lastWarningBucket = 0;
        }
    }

    public void RecordBeat(double cpuPercent, DateTime nowUtc)
    {
        lock (_gate)
        {
            _lastMessageUtc = nowUtc;
            _lastCpuPercent = cpuPercent;
            if (cpuPercent <= 0)
            {
                _zeroCpuSinceUtc ??= nowUtc;
            }
            else
            {
                _zeroCpuSinceUtc = null;
                _lastWarningBucket = 0;
            }
        }
    }

    public void RecordActivity(DateTime nowUtc)
    {
        lock (_gate)
        {
            _lastMessageUtc = nowUtc;
        }
    }

    /// <summary>Returns a formatted warning log line once per warning interval when the worker sits
    /// at 0% CPU without progress; returns null otherwise.</summary>
    public string? ConsumeZeroCpuWarning(DateTime nowUtc, int workerPid)
    {
        lock (_gate)
        {
            if (_tripped is not null || !_zeroCpuSinceUtc.HasValue || _zeroCpuWarningInterval <= TimeSpan.Zero)
                return null;

            TimeSpan zeroCpuFor = NonNegative(nowUtc - _zeroCpuSinceUtc.Value);
            if (zeroCpuFor < _zeroCpuWarningInterval) return null;

            int bucket = (int)(zeroCpuFor.Ticks / _zeroCpuWarningInterval.Ticks);
            if (bucket <= _lastWarningBucket) return null;

            _lastWarningBucket = bucket;
            TimeSpan elapsed = NonNegative(nowUtc - _startedUtc);
            TimeSpan quietFor = NonNegative(nowUtc - _lastProgressUtc);
            return string.Create(CultureInfo.InvariantCulture,
                $"worker pid={workerPid} 0% CPU stall warning: stage={_lastStage} progress={_lastFraction * 100:0}% elapsed={elapsed.TotalSeconds:0.0}s quiet={quietFor.TotalSeconds:0.0}s zero_cpu={zeroCpuFor.TotalSeconds:0.0}s");
        }
    }

    public WatchdogTrip? Evaluate(DateTime nowUtc)
    {
        lock (_gate)
        {
            if (_tripped is not null) return _tripped;
            return EvaluateLocked(nowUtc);
        }
    }

    public bool TryTrip(DateTime nowUtc, out WatchdogTrip? trip)
    {
        lock (_gate)
        {
            if (_tripped is not null)
            {
                trip = _tripped;
                return false;
            }

            trip = EvaluateLocked(nowUtc);
            if (trip is null) return false;

            _tripped = trip;
            return true;
        }
    }

    private WatchdogTrip? EvaluateLocked(DateTime nowUtc)
    {
        TimeSpan elapsed = NonNegative(nowUtc - _startedUtc);
        TimeSpan quietFor = NonNegative(nowUtc - _lastProgressUtc);
        TimeSpan silentFor = NonNegative(nowUtc - _lastMessageUtc);
        TimeSpan zeroCpuFor = _zeroCpuSinceUtc is { } since ? NonNegative(nowUtc - since) : TimeSpan.Zero;

        if (IsEnabled(_silentWorkerTimeout) && silentFor >= _silentWorkerTimeout)
        {
            return new WatchdogTrip(
                WatchdogStallKind.WorkerSilent,
                _lastStage,
                _lastFraction,
                elapsed,
                quietFor,
                silentFor,
                zeroCpuFor,
                _lastCpuPercent);
        }

        if (IsEnabled(_zeroCpuStallTimeout) && _zeroCpuSinceUtc.HasValue &&
            zeroCpuFor >= _zeroCpuStallTimeout && quietFor >= _zeroCpuStallTimeout)
        {
            return new WatchdogTrip(
                WatchdogStallKind.ZeroCpuStall,
                _lastStage,
                _lastFraction,
                elapsed,
                quietFor,
                silentFor,
                zeroCpuFor,
                _lastCpuPercent);
        }

        return null;
    }

    public static string FormatMessage(WatchdogTrip trip, int workerPid, string tailNoise = "")
    {
        string stage = string.IsNullOrWhiteSpace(trip.LastStage) ? "starting" : trip.LastStage;
        double pct = Math.Clamp(trip.LastFraction, 0, 1) * 100.0;
        string elapsed = FormatDuration(trip.Elapsed);
        string quiet = FormatDuration(trip.QuietFor);

        string core = trip.Kind switch
        {
            WatchdogStallKind.ZeroCpuStall => string.Create(CultureInfo.InvariantCulture,
                $"Conversion stalled (0% CPU): worker pid {workerPid} made no progress at stage '{stage}' ({pct:0}%) for {quiet} (0% CPU for {FormatDuration(trip.ZeroCpuFor)}, elapsed {elapsed})."),
            WatchdogStallKind.WorkerSilent => string.Create(CultureInfo.InvariantCulture,
                $"Conversion stalled (worker silent): worker pid {workerPid} sent no heartbeat or progress at stage '{stage}' ({pct:0}%) for {FormatDuration(trip.SilentFor)} (quiet for {quiet}, elapsed {elapsed})."),
            _ => string.Create(CultureInfo.InvariantCulture,
                $"Conversion stalled: worker pid {workerPid} at stage '{stage}' ({pct:0}%, quiet for {quiet}, elapsed {elapsed}).")
        };

        return string.IsNullOrEmpty(tailNoise) ? core : core + tailNoise;
    }

    private static bool IsEnabled(TimeSpan timeout) =>
        timeout > TimeSpan.Zero && timeout != Timeout.InfiniteTimeSpan;

    private static TimeSpan NonNegative(TimeSpan span) => span < TimeSpan.Zero ? TimeSpan.Zero : span;

    private static string FormatDuration(TimeSpan span) =>
        span.TotalHours >= 1
            ? string.Create(CultureInfo.InvariantCulture, $"{(int)span.TotalHours}:{span.Minutes:00}:{span.Seconds:00}")
            : span.TotalSeconds < 10
                ? string.Create(CultureInfo.InvariantCulture, $"{span.TotalSeconds:0.0}s")
                : string.Create(CultureInfo.InvariantCulture, $"{span.Minutes}:{span.Seconds:00}");
}
