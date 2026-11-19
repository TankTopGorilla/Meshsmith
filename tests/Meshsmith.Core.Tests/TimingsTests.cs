using Meshsmith.Core.Pipeline;
using Xunit;

namespace Meshsmith.Core.Tests;

public class TimingsTests
{
    [Fact]
    public void A_conversion_reports_where_its_time_went()
    {
        var result = ConversionPipeline.Run(StlFixtures.WriteCylinder(20, 30, 256),
            new ConversionOptions { KeepTemporaryFiles = true });

        foreach (string stage in new[] { "reading", "recognising", "building", "sewing", "writing", "validating", "total" })
            Assert.True(result.Timings.ContainsKey(stage), $"missing timing for {stage}");

        Assert.True(result.Timings["total"] > 0);
        Assert.All(result.Timings.Values, seconds => Assert.True(seconds >= 0));

        // The stages are disjoint, so they cannot add up to more than the total the stopwatch saw.
        double sum = result.Timings.Where(kv => kv.Key != "total").Sum(kv => kv.Value);
        Assert.True(sum <= result.Timings["total"] + 0.05, $"sum={sum} total={result.Timings["total"]}");
    }

    [Fact]
    public void Decimation_is_reported_as_its_own_stage()
    {
        // 12,000 triangles forced through the decimator (DecimateTarget 500). Without a mark of its
        // own this block was charged to `recognising`, so a decimating part reported a recognition
        // stage far longer than the same body without it.
        var decimated = ConversionPipeline.Run(StlFixtures.WriteCylinder(20, 30, 3000),
            new ConversionOptions { ForceDecimate = true, DecimateTarget = 500 });

        Assert.True(decimated.Timings.ContainsKey("decimating"),
            "missing timing for decimating: " + string.Join(", ", decimated.Timings.Keys));
        Assert.True(decimated.Timings["decimating"] >= 0);

        // The key is conditional: a part below the threshold must report the stage set it reported
        // before this change, so no existing report or probe gains a zero-second row.
        var plain = ConversionPipeline.Run(StlFixtures.WriteCube(10), new ConversionOptions());
        Assert.False(plain.Timings.ContainsKey("decimating"));
    }
}
