namespace Meshsmith.App.Services;

/// <summary>
/// Turns the handful of progress messages a conversion emits into a line that moves even when the
/// percentage does not: elapsed time always advances, a worker beat reports how hard the child is
/// actually working, and a long silence is named instead of hidden behind a frozen bar.
/// <para>Pure: every method takes "now", so the rules are testable without waiting on a clock.</para>
/// </summary>
public sealed class ActivityClock
{
    private static readonly TimeSpan QuietAfter = TimeSpan.FromSeconds(10);
    private static readonly TimeSpan SilentAfter = TimeSpan.FromSeconds(6);
    public static readonly TimeSpan DefaultCancelStallAfter = TimeSpan.FromSeconds(15);
    public static readonly TimeSpan DefaultZeroCpuCancelAfter = TimeSpan.FromSeconds(10);

    private readonly object _gate = new();
    private DateTime? _started;
    private DateTime _lastProgress;
    private DateTime _lastBeat;
    private DateTime? _zeroCpuSince;
    private double _cpuPercent;
    private bool _hasBeat;

    public bool Running { get { lock (_gate) return _started.HasValue; } }
    public double LastCpuPercent { get { lock (_gate) return _cpuPercent; } }
    public bool HasReceivedBeat { get { lock (_gate) return _hasBeat; } }

    public void Start(DateTime now)
    {
        lock (_gate)
        {
            _started = now;
            _lastProgress = now;
            _lastBeat = now;
            _zeroCpuSince = null;
            _cpuPercent = 0;
            _hasBeat = false;
        }
    }

    /// <summary>A real progress message: the pipeline moved to another stage or fraction.</summary>
    public void Progress(DateTime now)
    {
        lock (_gate)
        {
            if (!_started.HasValue) return;
            _lastProgress = now;
            _zeroCpuSince = null;
        }
    }

    /// <summary>A heartbeat from the worker process, with its own CPU share since the last beat.</summary>
    public void Beat(double cpuPercent, DateTime now)
    {
        lock (_gate)
        {
            if (!_started.HasValue) return;
            _lastBeat = now;
            _cpuPercent = cpuPercent;
            _hasBeat = true;
            if (cpuPercent <= 0)
                _zeroCpuSince ??= now;
            else
                _zeroCpuSince = null;
        }
    }

    public void Stop()
    {
        lock (_gate)
        {
            _started = null;
            _zeroCpuSince = null;
            _hasBeat = false;
        }
    }

    public TimeSpan Elapsed(DateTime now)
    {
        lock (_gate) return _started is { } started ? NonNegative(now - started) : TimeSpan.Zero;
    }

    public TimeSpan QuietFor(DateTime now)
    {
        lock (_gate) return _started.HasValue ? NonNegative(now - _lastProgress) : TimeSpan.Zero;
    }

    public TimeSpan SilentFor(DateTime now)
    {
        lock (_gate) return _started.HasValue ? NonNegative(now - _lastBeat) : TimeSpan.Zero;
    }

    public TimeSpan ZeroCpuFor(DateTime now)
    {
        lock (_gate) return _started.HasValue && _zeroCpuSince is { } since ? NonNegative(now - since) : TimeSpan.Zero;
    }

    /// <summary>True when the conversion appears stalled at cancel time: no progress update for at
    /// least <paramref name="quietAfter"/> (default 15 s), sustained 0% CPU without progress, or a
    /// silent worker whose heartbeats stopped.</summary>
    public bool IsQuietOrStalled(DateTime now,
                                 TimeSpan? quietAfter = null,
                                 TimeSpan? zeroCpuAfter = null,
                                 TimeSpan? silentAfter = null)
    {
        lock (_gate)
        {
            if (!_started.HasValue) return false;

            TimeSpan quietLimit = quietAfter ?? DefaultCancelStallAfter;
            TimeSpan zeroCpuLimit = zeroCpuAfter ??
                (quietLimit < DefaultZeroCpuCancelAfter ? quietLimit : DefaultZeroCpuCancelAfter);
            TimeSpan silentLimit = silentAfter ?? SilentAfter;

            TimeSpan quietFor = NonNegative(now - _lastProgress);
            TimeSpan silentFor = NonNegative(now - _lastBeat);
            TimeSpan zeroCpuFor = _zeroCpuSince is { } since ? NonNegative(now - since) : TimeSpan.Zero;

            return quietFor >= quietLimit
                || (_zeroCpuSince.HasValue && zeroCpuFor >= zeroCpuLimit && quietFor >= zeroCpuLimit)
                || silentFor > silentLimit;
        }
    }

    private static TimeSpan NonNegative(TimeSpan span) => span < TimeSpan.Zero ? TimeSpan.Zero : span;

    /// <summary>
    /// "" before a conversion; otherwise "2:13 · 97% CPU", with " · no progress update for 1:40"
    /// appended once the last real progress message is old, or "worker silent for 0:08" when the
    /// beats stop — which is the only case that actually means stuck.
    /// </summary>
    public string Describe(DateTime now, TimeSpan? quietAfter = null, TimeSpan? silentAfter = null)
    {
        lock (_gate)
        {
            if (_started is not { } started) return "";

            TimeSpan silence = now - _lastBeat;
            if (silence > (silentAfter ?? SilentAfter))
                return $"worker silent for {Duration(silence)}";

            var parts = new List<string> { Duration(now - started) };
            if (_cpuPercent > 0) parts.Add($"{_cpuPercent:0}% CPU");

            TimeSpan quiet = now - _lastProgress;
            if (quiet > (quietAfter ?? QuietAfter))
                parts.Add($"no progress update for {Duration(quiet)}");

            return string.Join("  ·  ", parts);
        }
    }

    private static string Duration(TimeSpan span) =>
        span.TotalHours >= 1
            ? $"{(int)span.TotalHours}:{span.Minutes:00}:{span.Seconds:00}"
            : $"{span.Minutes}:{span.Seconds:00}";
}
