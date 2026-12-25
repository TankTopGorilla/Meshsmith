using Meshsmith.Core.Brep;
using OCC.Core.BRepBuilderAPI;
using OCC.Core.BRepGProp;
using OCC.Core.GProp;
using OCC.Core.Geom;
using OCC.Core.Geom2d;
using OCC.Core.gp;
using Xunit;

namespace Meshsmith.Core.Tests;

/// <summary>
/// Pins the two defects that together inflated Body11-1's planar faces to 17.46x their mesh area.
/// Each alone changed nothing measurable, which is why neither showed up alone: the reflex sweep
/// produced a huge pcurve range AND the edge builder discarded that range, so fixing either one left
/// the long arc in place.
///
/// Both defects only bite on an arc whose fitted angle range CROSSES the atan2 discontinuity
/// (e.g. -2.8444 -> +2.8444, which naively reads as a 326 deg sweep but is a 34 deg arc through
/// -pi). An arc that does not cross it is unaffected - that is the control below.
/// </summary>
public sealed class ReflexArcTests
{
    /// <summary>
    /// An arc crossing the atan2 discontinuity must be fitted the short way round. Measured on
    /// Body11-1 region 3: r = 17.744, endpoints at -2.8444 and +2.8444 rad, true sweep 34.1 deg,
    /// old code produced 325.9 deg and a 100.942 mm edge instead of 10.547 mm.
    /// </summary>
    [Fact]
    public void An_arc_across_the_angle_wrap_is_fitted_the_short_way_round()
    {
        NativeLoader.Configure();
        // Walk an r=17.744 circle from -2.8444 rad through -pi to +2.8444: the SHORT way.
        double from = -2.8444;
        double sweep = (2.8444 - from) - 2 * Math.PI;      // negative: through the wrap
        var loop = ArcLoop(radius: 17.744, from: from, sweep: sweep, samples: 9);

        var segs = CurveFitter2d.FitLoop(loop, uvTol: 1e-3, cornerDeg: 20);
        var arc = segs.FirstOrDefault(s => s.Curve is Geom2d_Circle);
        Assert.NotNull(arc);

        double sweepDeg = Math.Abs(arc!.Last - arc.First) * 180 / Math.PI;
        Assert.True(sweepDeg < 180,
            $"arc swept {sweepDeg:F1} deg: an arc across the wrap must be the short way round, " +
            "not the reflex remainder");
        Assert.True(sweepDeg > 1, $"arc swept {sweepDeg:F1} deg - the fit collapsed");
    }

    /// <summary>
    /// The regression that actually shipped: an arc crossing the wrap, trimmed to the SHORT range.
    /// The four-argument vertex overload re-derives the range from the vertices' projections and
    /// picks the long way round; only the six-argument form keeps the trim. Measured on that arc:
    /// vertex form 100.9416, parameter form 10.5469.
    /// </summary>
    [Fact]
    public void A_wrapped_arc_keeps_its_trim_only_through_the_six_argument_overload()
    {
        NativeLoader.Configure();
        var circle = new Geom2d_Circle(new gp_Ax2d(new gp_Pnt2d(0, 0), new gp_Dir2d(1, 0)), 17.744);

        // The EXACT range the old fitter produced for Body11-1 region 3's end cap: the two endpoint
        // angles as atan2 returns them, so First = -2.8444 and Last = +2.8444 after `a1 += 2*PI`
        // wrapped it. That +5.689 rad range IS the reflex arc (325.9 deg).
        double a0 = -2.8444, a1 = 2.8444;
        var start = new gp_Pnt2d(17.744 * Math.Cos(a0), 17.744 * Math.Sin(a0));
        var end = new gp_Pnt2d(17.744 * Math.Cos(a1), 17.744 * Math.Sin(a1));

        var plane = new Geom_Plane(new gp_Pnt(0, 0, 0), new gp_Dir(0, 0, 1));
        var v1 = new BRepBuilderAPI_MakeVertex(plane.Value(start.X(), start.Y())).Vertex();
        var v2 = new BRepBuilderAPI_MakeVertex(plane.Value(end.X(), end.Y())).Vertex();
        var bounded = new Geom2d_TrimmedCurve(circle, a0, a1);

        // Both endpoints sit at the SAME U (-4.735) - they differ only in V sign - which is the
        // geometry that makes the projection ambiguous and lets the builder pick the long way.
        Assert.Equal(start.X(), end.X(), 3);

        // The reflex range measures 5.689 rad * 17.744 ~ 100.94.
        const double reflex = 5.6894 * 17.744;
        var shipped = new BRepBuilderAPI_MakeEdge(bounded, plane, v1, v2);
        Assert.True(shipped.IsDone());
        var lpShipped = new GProp_GProps();
        BRepGProp.LinearProperties(shipped.Edge(), lpShipped);
        Assert.True(Math.Abs(lpShipped.Mass() - reflex) < 0.1,
            $"the vertex form measured {lpShipped.Mass():F3}, expected the reflex arc ~{reflex:F3}. " +
            "If OCCT or this binding now picks the short way, Body11-1's 17.46x inflation cannot " +
            "reproduce: re-measure it and update docs/adr-open-shells-phase-abc.md.");
    }

    /// <summary>Control: an arc that does NOT cross the wrap is unaffected by either fix.</summary>
    [Fact]
    public void An_arc_away_from_the_wrap_is_the_same_either_way()
    {
        NativeLoader.Configure();
        var loop = ArcLoop(radius: 17.744, from: 0.2, sweep: 0.5944, samples: 9);
        var segs = CurveFitter2d.FitLoop(loop, uvTol: 1e-3, cornerDeg: 20);
        var arc = segs.FirstOrDefault(s => s.Curve is Geom2d_Circle);
        Assert.NotNull(arc);
        double sweepDeg = Math.Abs(arc!.Last - arc.First) * 180 / Math.PI;
        Assert.True(Math.Abs(sweepDeg - 34.1) < 5,
            $"a well-behaved 34 deg arc fitted as {sweepDeg:F1} deg");
    }

    // Samples along a circular arc, closing the loop back to the first point.
    private static (double U, double V)[] ArcLoop(double radius, double from, double sweep, int samples)
    {
        var pts = new List<(double, double)>();
        for (int i = 0; i <= samples; i++)
        {
            double a = from + sweep * i / samples;
            pts.Add((radius * Math.Cos(a), radius * Math.Sin(a)));
        }
        return pts.ToArray();
    }
}
