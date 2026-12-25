using Meshsmith.Core.Brep;
using OCC.Core.BRepBuilderAPI;
using OCC.Core.BRepCheck;
using OCC.Core.BRepGProp;
using OCC.Core.BRepLib;
using OCC.Core.GProp;
using OCC.Core.Geom;
using OCC.Core.Geom2d;
using OCC.Core.GeomAPI;
using OCC.Core.GeomProjLib;
using OCC.Core.TopAbs;
using OCC.Core.TopExp;
using OCC.Core.TopoDS;
using OCC.Core.gp;

namespace Meshsmith.Core.Rag;

/// <summary>What <see cref="RagBody.Build"/> measured about the body it made.
///
/// <para>A STRUCT, not a class. The gate test reads <c>body.Value.BandArea</c>, and <c>.Value</c>
/// only exists on <c>Nullable&lt;T&gt;</c>, so a record CLASS here is CS1061 on the test. This is
/// the same trap <see cref="RagFace"/> already records - the brief's own listing says
/// <c>sealed record</c>, which cannot compile against the test it ships with.</para>
/// </summary>
public readonly record struct RagBodyResult(
    int Shells, int FreeEdges, bool Valid, double Volume, double BandArea, List<TopoDS_Face> Faces);

/// <summary>
/// Builds a closed body out of exact-intersection faces only. This is the reference implementation
/// the pipeline path is measured against: it takes three surfaces, does the two pairwise
/// intersections, and assembles the result. Nothing here comes from a mesh, so it is the clean test
/// of the geometry and not of the pipeline.
///
/// <para>THE ONE RULE THIS CLASS EXISTS TO GET RIGHT: an intersection curve carries no usable
/// parameter of its own. Its pcurve on the cylinder does, and that parameter is PERIODIC, so a range
/// taken as "min..max of the raw values" silently picks the wrong half - the planning probes
/// measured <c>free=0 / shells=1 / valid=True</c> with a band area of 936.637 instead of 1256.637
/// because the second half-band reused the first half's parameters. Everything below is written so
/// that each half's parameter range is resolved through <see cref="UvCurve.TAt"/>, which returns the
/// curve parameter of a GIVEN u, by bisection on the unwrapped pcurve.</para>
/// </summary>
public static class RagBody
{
    /// <summary>Samples per intersection curve, used only to BRACKET the bisection in
    /// <see cref="UvCurve.TAt"/>. 256 is 0.0245 rad on the r=20 gate circle, and the returned
    /// parameter is still converged to the curve's own machine precision, so the endpoint agreement
    /// this buys is ~1e-14 mm - seven decades below the 1e-7 sew tolerance. A bigger grid buys
    /// nothing; a solver that trusts these samples as the answer (probe 18's mistake, in a different
    /// form) is off by 0.25 mm and would not sew at all.</summary>
    private const int UvSamples = 256;

    private const double TwoPi = 2 * Math.PI;

    /// <summary>Tolerance handed to <c>BRepLib.BuildCurves3d</c>. It must be at least an order tighter
    /// than the tightest sew this body is expected to survive (1e-7), because that call APPROXIMATES
    /// the 3D curve from the pcurve. Measured on the gate circle: default 1.475e-6, 1e-9 gives 3.9e-10,
    /// 1e-12 gives 6.0e-13. 1e-9 leaves two decades of headroom and is nowhere near the point where
    /// the approximation cost or the curve degree starts to blow up.</summary>
    private const double CurveTolerance = 1e-9;

    /// <summary>
    /// A cylinder between two planes, as exact faces: two half-period bands plus one cap on each
    /// plane. <paramref name="sewTolerance"/> is the ONLY tolerance the body closes at; the
    /// pipeline's default is <c>max(2*tol, 1e-3)</c>, two orders looser.
    /// </summary>
    public static RagBodyResult? Build(Geom_Surface cylinder, Geom_Surface bottom, Geom_Surface top,
                                       double sewTolerance = 1e-7)
    {
        if (cylinder is null || bottom is null || top is null) return null;

        var circ = new GeomAPI_IntSS(cylinder, bottom, SurfaceIntersector.Tolerance);
        if (!circ.IsDone() || circ.NbLines() < 1) return null;
        var ell = new GeomAPI_IntSS(cylinder, top, SurfaceIntersector.Tolerance);
        if (!ell.IsDone() || ell.NbLines() < 1) return null;

        var circle = circ.Line(1);
        var ellipse = ell.Line(1);
        if (circle is null || ellipse is null) return null;

        var lower = UvCurve.Project(cylinder, circle);
        var upper = UvCurve.Project(cylinder, ellipse);
        if (lower is null || upper is null) return null;

        double period = Period(cylinder);

        // Both curves must actually go round: a locus that stops short is not a band boundary, and
        // a band built from it is open by exactly the missing arc. 0.75 of a period is the same
        // "spans a full turn" rule FaceBuilder.SpansFullPeriod already uses.
        if (lower.Span < 0.75 * period || upper.Span < 0.75 * period) return null;

        // The band is cut at two OPPOSITE generators. Each arc is cut at its own parameter of those
        // generators, resolved by bisection on its own unwrapped pcurve (UvCurve.TAt) - never by
        // "min..max of the raw values", which is what produced the 936.637 band.
        //
        // The SAME three parameters per curve are used for the caps below. That is not tidiness: a
        // cap built as ONE closed curve has a single vertex, so the sew cannot pair it against the
        // two half-arcs the bands supply and leaves every one of them free (measured: free=6 with
        // four faces of exactly correct area). Cutting the caps at the band's own parameters makes
        // the vertices identical, which is what lets the sew find the pairs.
        double uA = lower.UFirst;
        double uB = uA + period / 2;
        double uC = uA + period;

        var lowerT = new[] { lower.TAt(uA), lower.TAt(uB), lower.TAt(uC) };
        var upperT = new[] { upper.TAt(uA), upper.TAt(uB), upper.TAt(uC) };
        for (int i = 1; i < 3; i++)
            if (!(lowerT[i] > lowerT[i - 1]) || !(upperT[i] > upperT[i - 1])) return null;

        var faces = new List<TopoDS_Face>();
        double bandArea = 0;

        for (int half = 0; half < 2; half++)
        {
            double uStart = half == 0 ? uA : uB;
            double uEnd = half == 0 ? uB : uC;

            var face = BuildBand(cylinder, lower, upper,
                                 lowerT[half], lowerT[half + 1], upperT[half], upperT[half + 1],
                                 uStart, uEnd);
            if (face is null) return null;

            bandArea += face.Area();
            faces.Add(face);
        }

        // Caps: ONE disc each, whose wire is the same two half-arcs the bands were cut at. Both
        // arcs are pcurved on the cap's OWN plane, so each pairs with the band's arc on the cylinder
        // - they are the same 3D curve, which is what the sew matches on.
        var floor = CapFace(bottom, circle, lowerT[0], lowerT[1], lowerT[2]);
        var lid = CapFace(top, ellipse, upperT[0], upperT[1], upperT[2]);
        if (floor is null || lid is null) return null;
        faces.Add(floor);
        faces.Add(lid);

        var sew = new BRepBuilderAPI_Sewing(sewTolerance);
        foreach (var f in faces) sew.Add(f);
        sew.Perform();

        var shells = new List<TopoDS_Shell>();
        for (var ex = new TopExp_Explorer(sew.SewedShape(), TopAbs_ShapeEnum.TopAbs_SHELL); ex.More(); ex.Next())
            shells.Add(TopoDS.Shell(ex.Current()));

        int freeEdges = sew.NbFreeEdges();
        if (shells.Count != 1)
            return new RagBodyResult(shells.Count, freeEdges, false, 0, bandArea, faces);

        var maker = new BRepBuilderAPI_MakeSolid(shells[0]);
        if (!maker.IsDone())
            return new RagBodyResult(1, freeEdges, false, 0, bandArea, faces);

        var solid = maker.Solid();
        bool valid = new BRepCheck_Analyzer(solid).IsValid();

        var props = new GProp_GProps();
        BRepGProp.VolumeProperties(solid, props);

        return new RagBodyResult(1, freeEdges, valid, Math.Abs(props.Mass()), bandArea, faces);
    }

    /// <summary>
    /// One half-period patch: the lower arc, the upper arc, and the two generator lines that join
    /// them at u = uFrom and u = uTo. The seams are 2D lines at CONSTANT u, exactly as
    /// <see cref="PcurvedEdgeBuilder.BandWire"/> builds a rectangle's verticals, which is what makes
    /// their pcurves exact rather than a projection of a 3D segment.
    /// </summary>
    private static TopoDS_Face? BuildBand(Geom_Surface surface, UvCurve lower, UvCurve upper,
                                          double l0, double l1, double u0, double u1,
                                          double uStart, double uEnd)
    {
        if (!(l1 > l0) || !(u1 > u0)) return null;      // an empty range is not a patch

        var bottom = PcurvedEdgeBuilder.EdgeOn(surface, lower.Curve, l0, l1);
        var top = PcurvedEdgeBuilder.EdgeOn(surface, upper.Curve, u0, u1);

        // Walk it: bottom (uFrom -> uTo), right seam (up), top reversed (uTo -> uFrom), left seam
        // (down). Every v is read off the arcs' own pcurves, so the seams start and end on the exact
        // points the arcs do - a seam whose length is recomputed from a formula would leave a crack
        // the size of the formula's disagreement with the projection.
        var startSeam = SeamOn(surface, uStart, upper.VAt(u0), lower.VAt(l0));
        var endSeam = SeamOn(surface, uEnd, lower.VAt(l1), upper.VAt(u1));
        if (startSeam is null || endSeam is null) return null;

        var wire = new BRepBuilderAPI_MakeWire();
        wire.Add(bottom);
        wire.Add(endSeam);
        wire.Add(TopoDS.Edge(top.Reversed()));
        wire.Add(startSeam);

        // Mandatory (fact 12): a pcurve-only edge has no 3D curve, and BRep_Tool.Curve then reports a
        // [0,0] span with empty endpoints, which the sew and the checker read as degenerate.
        //
        // THE TOLERANCE IS NOT OPTIONAL HERE, and the default is what breaks a 1e-7 sew. BuildCurves3d
        // derives the 3D curve FROM the pcurve by approximation, and with its default tolerance that
        // approximation is off by 1.475e-6 on this r=20 circle - measured radial error, i.e. eight
        // times looser than the tolerance the body must close at. The arcs then miss their cap
        // counterparts by that amount and the sew reports every one of them free (measured: free=8 at
        // 1e-7, free=0 at 1e-6 - the missing decade is entirely this). At 1e-9 the error is 3.9e-10.
        if (!wire.IsDone()) return null;
        var builtWire = wire.Wire();
        BRepLib.BuildCurves3d(builtWire, CurveTolerance);

        var maker = new BRepBuilderAPI_MakeFace(surface, builtWire);
        if (!maker.IsDone()) return null;

        // A wire edge without a pcurve on THIS surface yields area 0 with IsDone=True and no
        // exception (fact 11), so the area is the only witness that the trim actually happened.
        var face = maker.Face();
        return face.Area() > 1e-6 ? face : null;
    }

    /// <summary>A generator line at constant u from <paramref name="vFrom"/> to
    /// <paramref name="vTo"/>. Same construction as PcurvedEdgeBuilder.Vertical.
    ///
    /// <para><paramref name="u"/> is used RAW, never folded into [0, period). Measured: folding a
    /// half-band's end seam from 2*pi to 0 puts it on a generator a quarter turn away from where the
    /// arcs end, and the resulting face has area 285.66 instead of 788.32 - with no error and no
    /// exception. A parameter beyond the surface's natural bounds is legitimate here (that is
    /// exactly what FaceBuilder.BuildPeriodicBand builds a full-period band from).</para></summary>
    private static TopoDS_Edge? SeamOn(Geom_Surface surface, double u, double vFrom, double vTo)
    {
        double dv = vTo - vFrom;
        double length = Math.Abs(dv);
        if (length < 1e-12) return null;                 // a zero-length seam is not an edge

        var line = new Geom2d_Line(new gp_Pnt2d(u, vFrom), new gp_Dir2d(0, dv >= 0 ? 1 : -1));
        var maker = new BRepBuilderAPI_MakeEdge(
            new Geom2d_TrimmedCurve(line, 0, length), surface, 0, length);

        if (!maker.IsDone()) return null;
        return maker.Edge();
    }

    /// <summary>
    /// One cap disc: ONE face whose wire is the two half-arcs the bands were cut at.
    ///
    /// <para>Measured, and this is the whole of the free-edge problem. Three constructions were
    /// tried on this exact body, all with the correct area:
    /// <list type="bullet">
    /// <item>one closed curve per cap (1 edge, 1 vertex) - the sew cannot pair a whole circle
    /// against the two half-arcs the bands supply: <c>free=6</c>;</item>
    /// <item>one half-disc per half with an explicit chord (2 edges, 2 vertices) - the halves' two
    /// chords coincide, which the sew resolves as a non-manifold edge: <c>free=8, shells=3</c>;</item>
    /// <item>THIS: one face, two arcs, no chord - the arcs pair 1:1 with the bands' arcs and the
    /// face's two vertices are the bands' seam vertices. <c>free=0</c>.</item>
    /// </list>
    /// The reason the third works is that the cap's boundary is then literally the same two curves
    /// the bands end on, with the same two vertices - no extra edge, and no T-junction for the sew to
    /// cut.</para>
    /// </summary>
    private static TopoDS_Face? CapFace(Geom_Surface plane, Geom_Curve curve,
                                        double tA, double tB, double tC)
    {
        if (!(tB > tA) || !(tC > tB)) return null;

        TopoDS_Edge first, second;
        try
        {
            first = PcurvedEdgeBuilder.EdgeOn(plane, curve, tA, tB);
            second = PcurvedEdgeBuilder.EdgeOn(plane, curve, tB, tC);
        }
        catch (Exception) { return null; }

        var wire = new BRepBuilderAPI_MakeWire();
        wire.Add(first);
        wire.Add(second);
        if (!wire.IsDone()) return null;
        var builtWire = wire.Wire();
        BRepLib.BuildCurves3d(builtWire, CurveTolerance);

        var maker = new BRepBuilderAPI_MakeFace(plane, builtWire);
        if (!maker.IsDone()) return null;

        var face = maker.Face();
        return face.Area() > 1e-6 ? face : null;
    }

    private static double Period(Geom_Surface surface)
    {
        try { if (surface.IsUPeriodic() && surface.UPeriod() > 0) return surface.UPeriod(); }
        catch (Exception) { /* not every surface answers */ }
        return TwoPi;
    }

    /// <summary>
    /// An intersection curve, its pcurve on the band's surface, and the pcurve's u sampled along
    /// the curve's own parameter with the periodic seam unwrapped.
    ///
    /// <para>The record CARRIES the source <see cref="Geom_Curve"/> deliberately. Re-deriving it
    /// from the pcurve is not possible in this binding (a pcurve has no 3D partner), and the trim
    /// the edge needs is a parameter of THAT curve.</para>
    /// </summary>
    private sealed class UvCurve
    {
        private readonly double[] _t;
        private readonly double _period;
        private readonly double[] _u;

        private UvCurve(Geom_Curve curve, Geom2d_Curve pcurve, double[] t, double[] u, double period)
        {
            Curve = curve;
            Pcurve = pcurve;
            _t = t;
            _u = u;
            _period = period;
        }

        public Geom_Curve Curve { get; }
        public Geom2d_Curve Pcurve { get; }

        public double UFirst => _u[0];
        public double Span => _u[^1] - _u[0];

        public static UvCurve? Project(Geom_Surface surface, Geom_Curve curve)
        {
            double t0 = curve.FirstParameter(), t1 = curve.LastParameter();
            if (!(t1 > t0)) return null;

            Geom2d_Curve? pcurve;
            try { pcurve = GeomProjLib.Curve2d(curve, t0, t1, surface); }
            catch (Exception) { return null; }
            if (pcurve is null) return null;

            double period = Period(surface);
            var t = new double[UvSamples];
            var u = new double[UvSamples];

            for (int i = 0; i < UvSamples; i++)
            {
                t[i] = t0 + (t1 - t0) * i / (UvSamples - 1);

                // Value(t) on a Curve2d from Curve2d() shares its parameter domain with the 3D
                // curve (fact 9), so this is the same t the edge will be trimmed at.
                double raw;
                try { raw = pcurve.Value(t[i]).X(); }
                catch (Exception) { return null; }

                u[i] = raw;
                if (i > 0)
                {
                    // Unwrap: a half turn never appears as a wrap from the end of the window back
                    // to its start. Same rule as UvProjector.Unwrap.
                    while (u[i] - u[i - 1] > period / 2) u[i] -= period;
                    while (u[i] - u[i - 1] < -period / 2) u[i] += period;
                }
            }

            // Normalise the traversal direction instead of carrying a sign everywhere: a curve that
            // walks u downwards is the same locus, and every consumer below wants increasing u.
            if (u[^1] < u[0])
            {
                Array.Reverse(t);
                Array.Reverse(u);
            }

            // The bisection in TAt needs a strictly increasing u; a flat spot means the locus is not
            // a graph over u (a tangent or a self-crossing piece) and no band hangs off it.
            for (int i = 1; i < UvSamples; i++)
                if (u[i] - u[i - 1] <= 0) return null;

            return new UvCurve(curve, pcurve, t, u, period);
        }

        /// <summary>The curve parameter at which the pcurve's u equals <paramref name="u"/>.
        ///
        /// <para><paramref name="u"/> is folded into this curve's own window by WHOLE periods, never
        /// past its ends: a caller may ask in any period (the two arcs' windows are offset by
        /// whatever the kernel felt like), but the window's end is a real parameter - the point the
        /// curve returns to its start at - and folding it onto the start would collapse the second
        /// half-band to zero width.</para></summary>
        public double TAt(double u)
        {
            double uu = u;
            while (uu > _u[^1] + 1e-12) uu -= _period;
            while (uu < _u[0] - 1e-12) uu += _period;

            if (uu <= _u[0]) return _t[0];
            if (uu >= _u[^1]) return _t[^1];

            int i = 1;
            while (i < _u.Length - 1 && _u[i] < uu) i++;

            double lo = _t[i - 1], hi = _t[i];
            for (int k = 0; k < 100; k++)
            {
                double mid = 0.5 * (lo + hi);
                if (OnBranch(mid, uu) < uu) lo = mid; else hi = mid;
            }
            return 0.5 * (lo + hi);
        }

        /// <summary>The pcurve's u at <paramref name="t"/>, on the branch nearest
        /// <paramref name="reference"/>. The raw value jumps by a whole period at the seam; snapping
        /// it to the nearest representative is what keeps the bisection monotone ACROSS that seam.</summary>
        private double OnBranch(double t, double reference)
        {
            double raw = Pcurve.Value(t).X();
            return raw + _period * Math.Round((reference - raw) / _period);
        }

        /// <summary>The v of the pcurve at <paramref name="t"/> - the height up the cylinder.</summary>
        public double VAt(double t) => Pcurve.Value(t).Y();
    }
}
