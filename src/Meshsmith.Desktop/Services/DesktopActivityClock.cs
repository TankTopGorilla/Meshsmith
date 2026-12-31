using System.Globalization;

namespace Meshsmith.Desktop.Services;

/// <summary>Formats elapsed time and worker CPU heartbeat into a live status indicator.</summary>
public sealed class DesktopActivityClock
{
    private static readonly TimeSpan QuietAfter = TimeSpan.FromSeconds(10);
    private static readonly TimeSpan SilentAfter = TimeSpan.FromSeconds(6);

    private readonly object _gate = new();
    private DateTime? _started;
    private DateTime _lastProgress;
    private DateTime _lastBeat;
    private double _cpuPercent;

    public bool Running
    {
        get { lock (_gate) return _started.HasValue; }
    }

    public void Start(DateTime nowUtc)
    {
        lock (_gate)
        {
            _started = nowUtc;
            _lastProgress = nowUtc;
            _lastBeat = nowUtc;
            _cpuPercent = 0.0;
        }
    }

    public void Progress(DateTime nowUtc)
    {
        lock (_gate)
        {
            if (!_started.HasValue) return;
            _lastProgress = nowUtc;
        }
    }

    public void Beat(double cpuPercent, DateTime nowUtc)
    {
        lock (_gate)
        {
            if (!_started.HasValue) return;
            _lastBeat = nowUtc;
            _cpuPercent = double.IsFinite(cpuPercent) ? Math.Max(0.0, cpuPercent) : 0.0;
        }
    }

    public void Stop()
    {
        lock (_gate)
        {
            _started = null;
            _cpuPercent = 0.0;
        }
    }

    public string Describe(DateTime nowUtc)
    {
        lock (_gate)
        {
            if (_started is not { } started) return "";

            TimeSpan silence = NonNegative(nowUtc - _lastBeat);
            if (silence > SilentAfter)
                return $"worker silent {Duration(silence)}";

            var parts = new List<string>(3) { Duration(NonNegative(nowUtc - started)) };
            if (_cpuPercent > 0.0)
                parts.Add(string.Create(CultureInfo.InvariantCulture, $"{_cpuPercent:0}% CPU"));

            TimeSpan quiet = NonNegative(nowUtc - _lastProgress);
            if (quiet > QuietAfter)
                parts.Add($"quiet {Duration(quiet)}");

            return string.Join(" · ", parts);
        }
    }

    private static TimeSpan NonNegative(TimeSpan span) => span < TimeSpan.Zero ? TimeSpan.Zero : span;

    private static string Duration(TimeSpan span) =>
        span.TotalHours >= 1
            ? string.Create(CultureInfo.InvariantCulture, $"{(int)span.TotalHours}:{span.Minutes:00}:{span.Seconds:00}")
            : string.Create(CultureInfo.InvariantCulture, $"{span.Minutes}:{span.Seconds:00}");
}
