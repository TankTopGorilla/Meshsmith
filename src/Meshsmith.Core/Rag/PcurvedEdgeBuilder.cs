using OCC.Core.BRepBuilderAPI;
using OCC.Core.BRepLib;
using OCC.Core.Geom;
using OCC.Core.Geom2d;
using OCC.Core.GeomProjLib;
using OCC.Core.TopoDS;
using OCC.Core.gp;

namespace Meshsmith.Core.Rag;

/// <summary>
/// The only measured-correct way to put an exact intersection curve onto a face in this binding.
/// Two facts drive every line:
///
/// 1. THE ARGUMENTS CARRY THE TRIM, not the wrapper. GeomProjLib.Curve2d ignores the (t0, t1) it is
///    given and returns the pcurve over the FULL curve span, so its own FirstParameter/
///    LastParameter are that full span and must never be used as the trim. The pcurve shares the
///    3D curve's parameter domain, so the trim is the ORIGINAL t0..t1.
///    Measured subtlety: BRepBuilderAPI_MakeEdge(pcurve, surface, p1, p2) RE-TRIMS the basis to
///    (p1, p2), so a Geom2d_TrimmedCurve wrapper around it is inert - wrapper spans of 2*pi, pi,
///    pi/2 and bare all store an identical pcurve when the arguments agree. So the danger is not a
///    mismatched wrapper; it is passing pcurve.FirstParameter/LastParameter AS the arguments, which
///    silently yields the whole circle (measured span 6.283185 instead of pi) and a wrong face.
/// 2. BRepBuilderAPI_MakeEdge has no two-pcurve constructor here, so an edge cannot be shared by
///    two faces; each face gets its own edge and the body is sewn. What makes that work is that
///    both edges lie on the same exact 3D curve, so the sew finds coincident edges rather than a
///    fitted surface trying to meet a facet.
/// </summary>
public static class PcurvedEdgeBuilder
{
    /// <summary>
    /// Tolerance handed to <c>BRepLib.BuildCurves3d</c>. It is NOT optional: the default overload
    /// re-derives the 3D curve from the pcurve by approximation and lands **1.475e-6** off on an
    /// r=20 circle - 15x looser than the 1e-7 sew this whole feature exists to reach, so a body of
    /// such edges cannot close at 1e-7 no matter how the faces are arranged. Measured on the same
    /// half-arc:
    ///     default    radial error 1.475e-6
    ///     1e-7       radial error 6.052e-9
    ///     1e-9       radial error 5.891e-10
    /// 1e-9 leaves three decades of headroom under the sew tolerance.
    /// </summary>
    public const double CurveTolerance = 1e-9;

    /// <summary>An edge on <paramref name="surface"/> between two parameters of an exact 3D curve.</summary>
    public static TopoDS_Edge EdgeOn(Geom_Surface surface, Geom_Curve curve, double t0, double t1)
    {
        if (!(t1 > t0)) throw new ArgumentException($"empty range [{t0}, {t1}]");

        var pcurve = GeomProjLib.Curve2d(curve, t0, t1, surface)
                     ?? throw new InvalidOperationException(
                         $"projection of {curve.GetType().Name} onto {surface.GetType().Name} failed");

        // Trim at the ORIGINAL parameters, never at pcurve.FirstParameter/LastParameter (fact 8).
        // Measured caveat: the 4-arg MakeEdge re-trims the basis curve to (p1, p2), so the NUMERIC
        // arguments are what actually govern the stored pcurve - this wrapper's trim is inert here.
        // The trap therefore bites through the arguments: pass the pcurve's reported span and the
        // edge is the whole circle (measured pcurve span 6.283185 instead of pi).
        var trimmed = new Geom2d_TrimmedCurve(pcurve, t0, t1);

        var maker = new BRepBuilderAPI_MakeEdge(trimmed, surface, t0, t1);
        if (!maker.IsDone())
            throw new InvalidOperationException(
                $"pcurved edge failed on {surface.GetType().Name}: {maker.Error()} " +
                $"(pcurve {pcurve.GetType().Name} over [{t0:F6}, {t1:F6}])");

        return maker.Edge();
    }

    /// <summary>
    /// A rectangular (u0..u1) x (v0..v1) band on a surface, as four pcurved edges. This is the
    /// shape a half-period cylinder or cone patch is, and every edge lies in the surface's
    /// parameter rectangle so its pcurve is an exact straight line there.
    /// </summary>
    public static TopoDS_Wire BandWire(Geom_Surface surface, double u0, double u1, double v0, double v1)
    {
        var bottom = Horizontal(surface, v0, u0, u1);
        var right = Vertical(surface, u1, v0, v1);
        var top = Horizontal(surface, v1, u1, u0);
        var left = Vertical(surface, u0, v1, v0);

        var wire = new BRepBuilderAPI_MakeWire();
        wire.Add(bottom);
        wire.Add(right);
        wire.Add(TopoDS.Edge(top.Reversed()));
        wire.Add(TopoDS.Edge(left.Reversed()));

        // Mandatory (fact 12): a pcurve-only edge has no 3D curve, and BRep_Tool.Curve then reports
        // a [0,0] span with empty endpoints - which downstream topology walks read as degenerate.
        // The tolerance is mandatory too: the default overload approximates and is 1.475e-6 off,
        // which is looser than the sew this feature targets. See CurveTolerance.
        if (!wire.IsDone())
            throw new InvalidOperationException($"band wire failed: {wire.Error()}");

        var built = wire.Wire();
        BRepLib.BuildCurves3d(built, CurveTolerance);
        return built;
    }

    private static TopoDS_Edge Horizontal(Geom_Surface s, double v, double u0, double u1)
    {
        double du = u1 - u0;
        var line = new Geom2d_Line(new gp_Pnt2d(u0, v), new gp_Dir2d(du >= 0 ? 1 : -1, 0));
        var maker = new BRepBuilderAPI_MakeEdge(
            new Geom2d_TrimmedCurve(line, 0, Math.Abs(du)), s, 0, Math.Abs(du));
        if (!maker.IsDone()) throw new InvalidOperationException($"horizontal edge failed: {maker.Error()}");
        return maker.Edge();
    }

    private static TopoDS_Edge Vertical(Geom_Surface s, double u, double v0, double v1)
    {
        double dv = v1 - v0;
        var line = new Geom2d_Line(new gp_Pnt2d(u, v0), new gp_Dir2d(0, dv >= 0 ? 1 : -1));
        var maker = new BRepBuilderAPI_MakeEdge(
            new Geom2d_TrimmedCurve(line, 0, Math.Abs(dv)), s, 0, Math.Abs(dv));
        if (!maker.IsDone()) throw new InvalidOperationException($"vertical edge failed: {maker.Error()}");
        return maker.Edge();
    }
}
