using System.Diagnostics;

namespace Meshsmith.Core.Rag;

/// <summary>
/// A wall-clock ceiling on the intersection stage. Measured costs span five orders of magnitude -
/// plane x plane is 0.003 ms, torus x torus is 184 ms - so a face-count limit would be blind to the
/// one pair that matters. A part that runs out of budget keeps today's mesh-boundary faces for the
/// pairs it did not reach; the report says how many, so a slow part is visible rather than silently
/// degraded.
/// </summary>
public sealed class PairBudget
{
    private readonly double _limitMs;
    private readonly Stopwatch _clock = Stopwatch.StartNew();

    public PairBudget(double milliseconds) => _limitMs = milliseconds;

    public int Refused { get; private set; }

    public bool Exhausted => Refused > 0;

    public bool TryReserve()
    {
        if (_clock.Elapsed.TotalMilliseconds <= _limitMs) return true;
        Refused++;
        return false;
    }
}
