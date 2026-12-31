using System.Globalization;
using Meshsmith.Core.Pipeline;

namespace Meshsmith.Desktop.Services;

/// <summary>Stage-duration calibrated ETA estimator for the bottom status bar.</summary>
public sealed class DesktopEtaEstimator
{
    private static readonly string[] Stages =
    {
        "reading", "recognising", "building", "sewing", "writing", "verifying", "validating"
    };

    private static readonly double[][] PriorTable =
    {
        new[] { 0.02, 0.05, 0.40, 1.86, 0.41, 1.06, 2.72 },
        new[] { 0.03, 0.17, 0.48, 39.30, 3.54, 23.36, 16.36 },
        new[] { 0.96, 20.90, 3.66, 938.33, 22.89, 128.36, 44.73 }
    };

    private static readonly long[] AnchorTriangles = { 2_784, 12_767, 386_266 };
    private static readonly long[] BandTop = { 3_000, 15_000, long.MaxValue };

    private readonly Queue<double> _ratios = new();
    private readonly HashSet<string> _done = new(StringComparer.Ordinal);

    private bool _started;
    private long _triangles;
    private ConversionMode _mode = ConversionMode.Prismatic;
    private string? _stage;
    private DateTime _stageStarted;
    private double _fraction;
    private double _lastShown = double.MaxValue;
    private bool _completedAny;
    private int _sewingReports;

    public void SetMode(ConversionMode mode) => _mode = mode;

    public void Start(DateTime nowUtc, long triangles, ConversionMode mode = ConversionMode.Prismatic)
    {
        _ratios.Clear();
        _done.Clear();
        _started = true;
        _triangles = Math.Max(0, triangles);
        _mode = mode;
        _stage = null;
        _stageStarted = nowUtc;
        _fraction = 0;
        _lastShown = double.MaxValue;
        _completedAny = false;
        _sewingReports = 0;
    }

    public void Stop() => _started = false;

    public void Report(string stage, double fraction, DateTime nowUtc)
    {
        if (!_started || string.IsNullOrWhiteSpace(stage)) return;

        string key = stage.Trim().ToLowerInvariant();
        if (key == "sewing")
        {
            _sewingReports++;
            if (_sewingReports > 1 && _mode != ConversionMode.Freeform)
            {
                _stage = key;
                _stageStarted = nowUtc;
                _fraction = fraction;
                _lastShown = double.MaxValue;
                return;
            }
        }
        else
        {
            _sewingReports = 0;
        }

        if (key != _stage)
        {
            if (_stage is not null) Complete(_stage, nowUtc);
            int idx = Array.IndexOf(Stages, key);
            for (int i = 0; i < idx; i++) _done.Add(Stages[i]);

            _stage = key;
            _stageStarted = nowUtc;
            _fraction = fraction;
            _lastShown = double.MaxValue;
            return;
        }

        _fraction = fraction;
    }

    public string Text(DateTime nowUtc)
    {
        if (!_started || _stage is null || !_completedAny || _fraction <= 0.03)
            return "";

        double candidate = Math.Max(0.0, Remaining(nowUtc));
        _lastShown = Math.Min(candidate, _lastShown);
        return Format(_lastShown);
    }

    private double Remaining(DateTime nowUtc)
    {
        double factor = _ratios.Count == 0 ? 1.0 : _ratios.Average();
        double spent = Math.Max(0.0, (nowUtc - _stageStarted).TotalSeconds);
        double total = 0.0;

        foreach (var stage in Stages)
        {
            if (_done.Contains(stage)) continue;
            double predicted = Prior(stage) * factor;
            if (stage == _stage)
            {
                predicted = stage == "reading" && _fraction > 0.03
                    ? predicted * (1.0 - Math.Clamp(_fraction, 0.0, 1.0))
                    : Math.Max(0.0, predicted - spent);
            }
            total += Math.Max(0.0, predicted);
        }

        return total;
    }

    private void Complete(string stage, DateTime nowUtc)
    {
        _done.Add(stage);
        _completedAny = true;

        double prior = Prior(stage);
        if (prior <= 1e-9) return;

        _ratios.Enqueue(Math.Max(0.0, (nowUtc - _stageStarted).TotalSeconds) / prior);
        while (_ratios.Count > 3) _ratios.Dequeue();
    }

    private double Prior(string stage)
    {
        int index = Array.IndexOf(Stages, stage);
        if (index < 0) return 0.0;

        int band = 0;
        while (band < BandTop.Length - 1 && _triangles > BandTop[band]) band++;

        double scale = _triangles > 0 ? (double)_triangles / AnchorTriangles[band] : 1.0;
        return PriorTable[band][index] * scale;
    }

    private static string Format(double seconds)
    {
        if (seconds < 100.0)
        {
            return "~" + Math.Round(seconds, MidpointRounding.AwayFromZero)
                .ToString("0", CultureInfo.InvariantCulture) + " s";
        }

        double minutes = Math.Max(1.0, Math.Round(seconds / 60.0, MidpointRounding.AwayFromZero));
        return "~" + minutes.ToString("0", CultureInfo.InvariantCulture) + " min";
    }
}
