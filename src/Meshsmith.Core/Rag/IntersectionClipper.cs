using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using OCC.Core.Geom;

namespace Meshsmith.Core.Rag;

/// <summary>A parameter range of an intersection curve that lies on BOTH regions.</summary>
public sealed record ClippedArc(Geom_Curve Curve, double T0, double T1)
{
    public Vec3 Start => Vec3.From(Curve.Value(T0));
    public Vec3 End => Vec3.From(Curve.Value(T1));
    public double Length => (End - Start).Length;
}

public static class IntersectionClipper
{
    /// <summary>Samples per curve. 64 resolves a full circle to 5.6 degrees - finer than the
    /// coarsest fixture (a 64-segment washer is 5.6 degrees too), so the clip cannot be the
    /// limiting resolution on any part this repo tests.</summary>
    private const int Samples = 64;

    /// <summary>Bisection steps used to refine a boundary sample to the tolerance.</summary>
    private const int RefineSteps = 20;

    /// <summary>
    /// Keeps the parameter ranges of <paramref name="piece"/> whose 3D points lie within
    /// <paramref name="tol"/> of BOTH regions' triangles. Distance to the region's own triangles is
    /// the test - the same measurement <see cref="Validation.DeviationChecker"/> already uses - so
    /// there is no second definition of "on the part".
    /// </summary>
    public static List<ClippedArc> Clip(IntersectionPiece piece, TriangleGrid a, TriangleGrid b,
                                        double tol, bool refine = true)
    {
        var inside = new bool[Samples + 1];
        for (int k = 0; k <= Samples; k++)
        {
            double t = piece.T0 + (piece.T1 - piece.T0) * k / Samples;
            var p = Vec3.From(piece.Curve.Value(t));
            inside[k] = a.DistanceToSurface(p) <= tol && b.DistanceToSurface(p) <= tol;
        }

        var arcs = new List<ClippedArc>();
        int start = -1;

        for (int k = 0; k <= Samples; k++)
        {
            if (inside[k] && start < 0) start = k;
            if ((!inside[k] || k == Samples) && start >= 0)
            {
                int end = inside[k] ? k : k - 1;
                if (end > start)
                {
                    double ta = Param(piece, start, Samples);
                    double tb = Param(piece, end, Samples);

                    if (refine)
                    {
                        if (start > 0) ta = Refine(piece, ta, a, b, tol, forward: false);
                        if (end < Samples) tb = Refine(piece, tb, a, b, tol, forward: true);
                    }

                    if (tb > ta) arcs.Add(new ClippedArc(piece.Curve, ta, tb));
                }
                start = -1;
            }
        }
        return arcs;
    }

    private static double Param(IntersectionPiece p, int index, int samples) =>
        p.T0 + (p.T1 - p.T0) * index / samples;

    /// <summary>Bisects between an inside parameter and an outside one, so an arc's end lands on
    /// the tolerance instead of on the nearest 1/64th sample. Without this a clipped arc stops up
    /// to 1.7 mm short of the real corner on a 60 mm part - larger than the sew tolerance by three
    /// orders of magnitude, which is exactly the gap this feature exists to remove.</summary>
    private static double Refine(IntersectionPiece piece, double t, TriangleGrid a, TriangleGrid b,
                                 double tol, bool forward)
    {
        bool Inside(double at)
        {
            var p = Vec3.From(piece.Curve.Value(at));
            return a.DistanceToSurface(p) <= tol && b.DistanceToSurface(p) <= tol;
        }

        double outside = forward
            ? Math.Min(piece.T1, t + (piece.T1 - piece.T0) / Samples)
            : Math.Max(piece.T0, t - (piece.T1 - piece.T0) / Samples);

        if (Inside(outside)) return t;      // the neighbour sample is inside too: nothing to refine

        double insideAt = t;
        for (int i = 0; i < RefineSteps; i++)
        {
            double mid = (insideAt + outside) / 2;
            if (Inside(mid)) insideAt = mid;
            else outside = mid;
        }
        return insideAt;
    }
}
