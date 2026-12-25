using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using OCC.Core.BRep;
using OCC.Core.BRepBuilderAPI;
using OCC.Core.BRepCheck;
using OCC.Core.BRepLib;
using OCC.Core.BRepTools;
using OCC.Core.Geom;
using OCC.Core.Geom2d;
using OCC.Core.GeomAPI;
using OCC.Core.TopAbs;
using OCC.Core.TopLoc;
using OCC.Core.TopoDS;
using OCC.Core.gp;

namespace Meshsmith.Core.Brep;

public static class FaceBuilder
{
    public static List<TopoDS_Face> Build(Geom_Surface surface, Primitive prim,
                                    IReadOnlyList<(double U, double V)[]> uvLoops,
                                    double uvTol, Vec3 samplePoint, Vec3 sampleNormal,
                                    IReadOnlyList<bool[]>? forcedCorners = null)
    {
        if (uvLoops.Count == 0) throw new InvalidOperationException("face has no boundary");

        // A face that wraps a full revolution (cylinder/cone band) is split into half-period
        // patches: a single natural-bounds patch has an unpaired seam edge and will not sew.
        if (surface.IsUPeriodic() && uvLoops.Any(l => SpansFullPeriod(l, surface)))
            return BuildPeriodicBand(prim, uvLoops, samplePoint, sampleNormal);

        var wires = new List<TopoDS_Wire>(uvLoops.Count);
        var wireAreas = new List<double>(uvLoops.Count);
        for (int i = 0; i < uvLoops.Count; i++)
        {
            var fc = forcedCorners is not null && i < forcedCorners.Count ? forcedCorners[i] : null;
            var wire = BuildWire(surface, uvLoops[i], uvTol, fc);
            wires.Add(wire);
            double area = Wire2dArea(wire, surface);
            wireAreas.Add(Math.Abs(area) > 1e-18 ? area : SignedArea(uvLoops[i]));
        }

        // Outer wire = largest |signed area| in parameter space; ensure CCW, holes CW using the
        // built wire's actual 2D winding (a 1-segment circle always runs CCW even when the input
        // mesh loop was CW, so checking uvLoops[i] leaves mixed-hole faces with opposite windings).
        var order = Enumerable.Range(0, uvLoops.Count)
            .OrderByDescending(i => Math.Abs(wireAreas[i])).ToArray();

        var outer = Orient(wires[order[0]], wireAreas[order[0]], ccw: true);
        var holes = order.Skip(1).Select(i => Orient(wires[i], wireAreas[i], ccw: false)).ToList();

        TopoDS_Face? face = null;
        if (holes.Count == 0)
        {
            var maker0 = new BRepBuilderAPI_MakeFace(surface, outer);
            if (!maker0.IsDone()) throw new InvalidOperationException($"face build failed: {maker0.Error()}");
            face = maker0.Face();
        }
        else
        {
            // Whether a wire becomes a hole depends on its orientation relative to the
            // surface normal. Try both and prefer a valid candidate that actually subtracts
            // (smaller area); a missed hole reports outer+inner.
            bool bestValid = false;
            foreach (var flip in new[] { false, true })
            {
                var maker = new BRepBuilderAPI_MakeFace(surface, outer);
                foreach (var h in holes) maker.Add(flip ? TopoDS.Wire(h.Reversed()) : h);
                if (!maker.IsDone()) continue;
                var candidate = maker.Face();
                bool valid = new BRepCheck_Analyzer(candidate).IsValid();
                if (face is null
                    || (valid && !bestValid)
                    || (valid == bestValid && candidate.Area() < face.Area()))
                {
                    face = candidate;
                    bestValid = valid;
                }
            }
            if (face is null) throw new InvalidOperationException("face with holes could not be built");
        }

        // Orient against the MESH, not the region average: the average normal of a closed
        // cylinder band is ~zero, so it cannot decide the orientation.
        if (Vec3.Dot(SurfaceNormal(surface, prim, samplePoint), sampleNormal) < 0) face.Reverse();
        return new List<TopoDS_Face> { face };
    }

    /// <summary>Normal of the fitted surface at the projection of a known mesh point.</summary>
    private static Vec3 SurfaceNormal(Geom_Surface surface, Primitive prim, Vec3 p)
    {
        var proj = new GeomAPI_ProjectPointOnSurf(p.ToPnt(), surface);
        if (!proj.IsDone() || proj.NbPoints() < 1) return prim.NormalAt(p);
        double u = 0, v = 0;
        proj.Parameters(1, ref u, ref v);
        return prim.NormalAt(Vec3.From(surface.Value(u, v)));
    }

    private static bool SpansFullPeriod((double U, double V)[] loop, Geom_Surface surface)
    {
        double min = loop.Min(p => p.U), max = loop.Max(p => p.U);
        return (max - min) >= 0.75 * surface.UPeriod();
    }

    private static List<TopoDS_Face> BuildPeriodicBand(Primitive prim, IReadOnlyList<(double U, double V)[]> loops,
                                                       Vec3 samplePoint, Vec3 sampleNormal)
    {
        // All loops of a band must share ONE period window; each loop is unwrapped from its
        // own arbitrary projection angle, so taking a global min/max would span several periods.
        var sharedSurface = SurfaceFactory.Create(prim);   // one handle: UnifySameDomain needs IsSame
        var spanLoop = loops.First(l => SpansFullPeriod(l, sharedSurface));
        double uMin = spanLoop.Min(p => p.U);
        double uMax = uMin + sharedSurface.UPeriod();
        double vMin = loops.Min(l => l.Min(p => p.V));
        double vMax = loops.Max(l => l.Max(p => p.V));

        // Half-period patches: at most PI of u per face, so every seam is shared with the
        // neighbouring patch (a full 2*PI patch leaves its seam edge unpaired).
        int pieces = Math.Max(1, (int)Math.Ceiling((uMax - uMin) / Math.PI));
        double step = (uMax - uMin) / pieces;

        var result = new List<TopoDS_Face>(pieces);
        for (int i = 0; i < pieces; i++)
        {
            double u0 = uMin + i * step;
            double u1 = u0 + step;

            var maker = new BRepBuilderAPI_MakeFace();
            maker.Init(sharedSurface, u0, u1, Math.Min(vMin, vMax), Math.Max(vMin, vMax), 1e-7);

            if (!maker.IsDone()) throw new InvalidOperationException($"periodic face build failed: {maker.Error()}");
            var face = maker.Face();
            if (Vec3.Dot(SurfaceNormal(sharedSurface, prim, samplePoint), sampleNormal) < 0)
                face.Reverse();
            result.Add(face);
        }
        return result;
    }

    private static TopoDS_Wire BuildWire(Geom_Surface surface, (double U, double V)[] loop, double uvTol,
                                         bool[]? forcedCorners = null)
    {
        var segments = CurveFitter2d.FitLoop(loop, uvTol, cornerDeg: 20, forcedCorners);
        if (segments.Count == 0) throw new InvalidOperationException("empty boundary");

        // One shared vertex per segment boundary, so neighbouring edges meet on the SAME vertex.
        var vertices = new TopoDS_Vertex[segments.Count];
        for (int i = 0; i < segments.Count; i++)
        {
            var s = segments[i];
            vertices[i] = new BRepBuilderAPI_MakeVertex(surface.Value(s.Start.U, s.Start.V)).Vertex();
        }

        var maker = new BRepBuilderAPI_MakeWire();
        for (int i = 0; i < segments.Count; i++)
        {
            var s = segments[i];
            var bounded = new Geom2d_TrimmedCurve(s.Curve, s.First, s.Last);
            var v1 = vertices[i];
            var v2 = vertices[(i + 1) % segments.Count];

            // The SIX-argument overload: shared vertices AND the explicit parameter range.
            //
            // Both halves are load-bearing, and each alone is wrong:
            //
            //  * MakeEdge(pcurve, surface, v1, v2) - the four-argument VERTEX form - re-derives the
            //    range by projecting the vertices onto the pcurve. That DISCARDS the trim and lets
            //    OCCT pick its own way round a periodic curve. Measured on Body11-1 region 3, an
            //    end-cap arc of an r=17.744 circle trimmed to a 34.1 deg range: vertex form ->
            //    100.9416 mm (the 325.9 deg reflex arc); parameter form -> 10.5469 mm.
            //
            //  * MakeEdge(pcurve, surface, first, last) - the four-argument PARAMETER form - gets the
            //    trim right but creates no shared vertices, so every neighbouring edge missed and the
            //    body kept 24 free edges (all 6.113 mm Beziers) even though its area was correct.
            //
            // With both, the region builds 109.2394 against a 107.0447 mesh area (1.0205x), the body
            // lands at 1.0102x its mesh instead of 5.74x, and the free-edge count drops 76 -> 24 -> 0.
            //
            // Order matters: OCCT requires vertex v1 to correspond to parameter `first`. Whether the
            // curve's natural direction matches the loop's direction is not something to assume -
            // decide it by evaluating the pcurve AT `first` and taking whichever vertex is nearer.
            var atFirst = s.Curve.Value(s.First);
            double d1 = Dist2(atFirst, s.Start);
            double d2 = Dist2(atFirst, s.End);
            var maker6 = d1 <= d2
                ? new BRepBuilderAPI_MakeEdge(bounded, surface, v1, v2, s.First, s.Last)
                : new BRepBuilderAPI_MakeEdge(bounded, surface, v2, v1, s.First, s.Last);

            if (!maker6.IsDone()) throw new InvalidOperationException(
                $"edge build failed: {maker6.Error()} (seg {i}/{segments.Count} {s.Curve.GetType().Name} " +
                $"({s.Start.U:F3},{s.Start.V:F3})->({s.End.U:F3},{s.End.V:F3}) p=({s.First:F3},{s.Last:F3})" +
                $" atFirst=({atFirst.X():F3},{atFirst.Y():F3}) d1={d1:F2e2} d2={d2:F2e2})");
            maker.Add(maker6.Edge());
        }

        if (!maker.IsDone()) throw new InvalidOperationException($"wire build failed: {maker.Error()}");
        var wire = maker.Wire();
        BRepLib.BuildCurves3d(wire);
        return wire;
    }

    private static double Dist2(gp_Pnt2d a, (double U, double V) b)
    {
        double du = a.X() - b.U, dv = a.Y() - b.V;
        return du * du + dv * dv;
    }

    private static TopoDS_Wire Orient(TopoDS_Wire wire, double signedArea, bool ccw)
    {
        bool isCcw = signedArea > 0;
        return isCcw == ccw ? wire : TopoDS.Wire(wire.Reversed());
    }

    private static double Wire2dArea(TopoDS_Wire wire, Geom_Surface surface)
    {
        var pts = new List<gp_Pnt2d>();
        var loc = new TopLoc_Location();
        var wex = new BRepTools_WireExplorer(wire);
        while (wex.More())
        {
            var edge = wex.Current();
            double first = 0, last = 0;
            var pc = BRep_Tool.CurveOnSurface(edge, surface, loc, ref first, ref last);
            if (pc is not null)
            {
                bool rev = edge.Orientation() == TopAbs_Orientation.TopAbs_REVERSED;
                const int Samples = 8;
                for (int k = 0; k < Samples; k++)
                {
                    double frac = (double)k / Samples;
                    double t = rev ? last - frac * (last - first) : first + frac * (last - first);
                    pts.Add(pc.Value(t));
                }
            }
            wex.Next();
        }
        if (pts.Count < 3) return 0;

        double area = 0;
        for (int i = 0; i < pts.Count; i++)
        {
            var p = pts[i];
            var q = pts[(i + 1) % pts.Count];
            area += p.X() * q.Y() - q.X() * p.Y();
        }
        return area / 2.0;
    }

    private static double SignedArea((double U, double V)[] p)
    {
        double a = 0;
        for (int i = 0; i < p.Length; i++)
        {
            var q = p[(i + 1) % p.Length];
            a += p[i].U * q.V - q.U * p[i].V;
        }
        return a / 2;
    }
}
