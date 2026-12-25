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

        // A face that wraps a full revolution (cylinder/cone/torus band) is split into half-period
        // patches: a single natural-bounds patch has an unpaired seam edge and will not sew.
        // Only take the fast rectangular band shortcut when there are NO interior hole loops AND
        // every boundary cap has nearly constant V (perpendicular to the axis). When side holes or
        // slanted/non-planar trim boundaries are present, clip and trim <= pi half-period faces so
        // every hole and slanted edge is preserved.
        if (surface.IsUPeriodic() && uvLoops.Any(l => SpansFullPeriod(l, surface)))
        {
            if (CanUsePeriodicBandShortcut(surface, prim, uvLoops, uvTol))
                return BuildPeriodicBand(prim, uvLoops, samplePoint, sampleNormal);

            return BuildTrimmedPeriodic(surface, prim, uvLoops, uvTol, samplePoint, sampleNormal, forcedCorners);
        }

        return new List<TopoDS_Face>
        {
            BuildSingleFace(surface, prim, uvLoops, uvTol, samplePoint, sampleNormal, forcedCorners)
        };
    }

    private static TopoDS_Face BuildSingleFace(Geom_Surface surface, Primitive prim,
                                               IReadOnlyList<(double U, double V)[]> uvLoops,
                                               double uvTol, Vec3 samplePoint, Vec3 sampleNormal,
                                               IReadOnlyList<bool[]>? forcedCorners = null)
    {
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
        return face;
    }

    private static bool CanUsePeriodicBandShortcut(
        Geom_Surface surface, Primitive prim,
        IReadOnlyList<(double U, double V)[]> uvLoops, double uvTol)
    {
        if (uvLoops.Count == 0 || uvLoops.Count > 2) return false;

        double vMinAll = double.MaxValue, vMaxAll = double.MinValue;
        foreach (var l in uvLoops)
            foreach (var p in l)
            {
                if (p.V < vMinAll) vMinAll = p.V;
                if (p.V > vMaxAll) vMaxAll = p.V;
            }
        double totalVSpan = vMaxAll - vMinAll;
        double vTol = PeriodicVConstTolerance(prim, uvTol, vMinAll, vMaxAll);
        if (totalVSpan <= vTol) return false;

        if (uvLoops.Count == 2)
        {
            foreach (var l in uvLoops)
            {
                if (!SpansFullPeriod(l, surface)) return false;
                double lvMin = double.MaxValue, lvMax = double.MinValue;
                foreach (var p in l)
                {
                    if (p.V < lvMin) lvMin = p.V;
                    if (p.V > lvMax) lvMax = p.V;
                }
                if (lvMax - lvMin > vTol) return false;
            }
            return true;
        }

        // Single-loop full-period input (e.g. RagFaceAssembler.BandBox): allow the shortcut ONLY
        // when the loop is an exact axis-aligned full-period rectangle with constant-V top/bottom.
        var loop = uvLoops[0];
        if (!SpansFullPeriod(loop, surface)) return false;
        double uMin = double.MaxValue, uMax = double.MinValue;
        foreach (var p in loop)
        {
            if (p.U < uMin) uMin = p.U;
            if (p.U > uMax) uMax = p.U;
        }
        double uTol = Math.Max(4.0 * uvTol, 1e-4);
        if (Math.Abs((uMax - uMin) - surface.UPeriod()) > uTol) return false;
        for (int i = 0; i < loop.Length; i++)
        {
            double v = loop[i].V;
            if (Math.Abs(v - vMinAll) > vTol && Math.Abs(v - vMaxAll) > vTol) return false;
            if (i > 0)
            {
                double du = Math.Abs(loop[i].U - loop[i - 1].U);
                double dv = Math.Abs(loop[i].V - loop[i - 1].V);
                if (du > uTol && dv > vTol) return false;
            }
        }
        return true;
    }

    private static double PeriodicVConstTolerance(Primitive prim, double uvTol, double vMin, double vMax)
    {
        double linearTol = prim switch
        {
            CylinderPrimitive c => uvTol * Math.Max(c.Radius, 1e-6),
            ConePrimitive k => uvTol * Math.Max(
                Math.Abs(Math.Tan(k.HalfAngle) + 0.5 * (vMin + vMax) * Math.Sin(k.HalfAngle)), 1e-3),
            TorusPrimitive or SpherePrimitive => uvTol,
            _ => uvTol
        };
        double vSpan = Math.Max(0.0, vMax - vMin);
        double tol = Math.Max(4.0 * linearTol, 1e-4);
        return vSpan > 1e-6 ? Math.Min(tol, 0.02 * vSpan) : tol;
    }

    private readonly record struct PeriodicLoop(
        (double U, double V)[] Points,
        bool[] Corners,
        bool IsWrapping,
        double NetDu,
        double MeanV,
        double MinU,
        double MaxU);

    private readonly record struct OpenSlabChain(
        List<(double U, double V)> Points,
        List<bool> Corners,
        bool EntryOnRight,
        bool ExitOnRight);

    private readonly record struct WallCrossing(int ChainIndex, bool IsExit, double V);

    private static List<TopoDS_Face> BuildTrimmedPeriodic(
        Geom_Surface surface, Primitive prim,
        IReadOnlyList<(double U, double V)[]> uvLoops,
        double uvTol, Vec3 samplePoint, Vec3 sampleNormal,
        IReadOnlyList<bool[]>? forcedCorners)
    {
        double period = surface.UPeriod();
        if (period <= 0)
            return new List<TopoDS_Face>
            {
                BuildSingleFace(surface, prim, uvLoops, uvTol, samplePoint, sampleNormal, forcedCorners)
            };

        var normalized = NormalizePeriodicLoops(uvLoops, forcedCorners, period);
        int pieces = Math.Max(2, (int)Math.Ceiling(period / Math.PI - 1e-9));
        double step = period / pieces;
        double uCut = PickPeriodicCutMeridian(normalized, period, pieces);

        var result = new List<TopoDS_Face>(pieces);
        for (int pIdx = 0; pIdx < pieces; pIdx++)
        {
            double uLo = uCut + pIdx * step;
            double uHi = uLo + step;

            var (slabLoops, slabCorners) = ClipLoopsToUSlab(normalized, period, uLo, uHi);
            if (slabLoops.Count == 0) continue;

            // Group clipped loops into outer (CCW, area > 0) and hole (CW, area < 0) faces.
            var outers = new List<int>();
            var holes = new List<int>();
            for (int i = 0; i < slabLoops.Count; i++)
            {
                double a = SignedArea(slabLoops[i]);
                if (a >= 0) outers.Add(i);
                else holes.Add(i);
            }

            if (outers.Count == 0)
            {
                // Fallback: treat largest |area| loop as outer.
                result.Add(BuildSingleFace(surface, prim, slabLoops, uvTol, samplePoint, sampleNormal, slabCorners));
                continue;
            }

            if (outers.Count == 1)
            {
                result.Add(BuildSingleFace(surface, prim, slabLoops, uvTol, samplePoint, sampleNormal, slabCorners));
                continue;
            }

            // Multiple disjoint outer polygons in one slab: assign each hole to its smallest enclosing outer.
            var groups = new List<(List<(double U, double V)[]> Loops, List<bool[]> Corners)>(outers.Count);
            foreach (int oi in outers)
                groups.Add((new List<(double U, double V)[]> { slabLoops[oi] }, new List<bool[]> { slabCorners[oi] }));

            foreach (int hi in holes)
            {
                var probe = slabLoops[hi][0];
                int owner = 0;
                double bestArea = double.MaxValue;
                for (int gi = 0; gi < outers.Count; gi++)
                {
                    var outerPoly = slabLoops[outers[gi]];
                    if (PointInPolygon2d(probe, outerPoly))
                    {
                        double a = Math.Abs(SignedArea(outerPoly));
                        if (a < bestArea) { bestArea = a; owner = gi; }
                    }
                }
                groups[owner].Loops.Add(slabLoops[hi]);
                groups[owner].Corners.Add(slabCorners[hi]);
            }

            foreach (var g in groups)
                result.Add(BuildSingleFace(surface, prim, g.Loops, uvTol, samplePoint, sampleNormal, g.Corners));
        }

        if (result.Count == 0)
            throw new InvalidOperationException("trimmed periodic face produced no patches");
        return result;
    }

    private static List<PeriodicLoop> NormalizePeriodicLoops(
        IReadOnlyList<(double U, double V)[]> uvLoops,
        IReadOnlyList<bool[]>? forcedCorners,
        double period)
    {
        var raw = new List<PeriodicLoop>(uvLoops.Count);
        for (int i = 0; i < uvLoops.Count; i++)
        {
            var pts = uvLoops[i];
            if (pts.Length < 3) continue;
            var fc = new bool[pts.Length];
            if (forcedCorners is not null && i < forcedCorners.Count && forcedCorners[i] is { } src)
                Array.Copy(src, fc, Math.Min(src.Length, fc.Length));

            double netDu = pts[^1].U - pts[0].U;
            bool isWrapping = Math.Abs(netDu) > 0.5 * period;
            double sumV = 0, minU = double.MaxValue, maxU = double.MinValue;
            int n = pts.Length - 1;
            for (int k = 0; k < n; k++)
            {
                sumV += pts[k].V;
                if (pts[k].U < minU) minU = pts[k].U;
                if (pts[k].U > maxU) maxU = pts[k].U;
            }
            if (pts[^1].U < minU) minU = pts[^1].U;
            if (pts[^1].U > maxU) maxU = pts[^1].U;
            raw.Add(new PeriodicLoop(pts, fc, isWrapping, netDu, sumV / Math.Max(1, n), minU, maxU));
        }

        static PeriodicLoop ReverseLoop(PeriodicLoop l)
        {
            var rp = ( (double U, double V)[] )l.Points.Clone();
            var rc = (bool[])l.Corners.Clone();
            Array.Reverse(rp);
            Array.Reverse(rc);
            return l with { Points = rp, Corners = rc, NetDu = -l.NetDu };
        }

        var wrappingIndices = new List<int>();
        for (int i = 0; i < raw.Count; i++)
            if (raw[i].IsWrapping) wrappingIndices.Add(i);

        if (wrappingIndices.Count >= 2)
        {
            // Sort wrapping loops by ascending MeanV: the bottom-most wrapping loop must run +U
            // (region above = left) and the top-most must run -U (region below = left).
            wrappingIndices.Sort((a, b) => raw[a].MeanV.CompareTo(raw[b].MeanV));
            bool botIsNeg = raw[wrappingIndices[0]].NetDu < 0;
            bool topIsPos = raw[wrappingIndices[^1]].NetDu > 0;
            if (botIsNeg && topIsPos)
            {
                // Entire surface orientation was reversed (e.g. inner cylindrical bore): flip all loops.
                for (int i = 0; i < raw.Count; i++) raw[i] = ReverseLoop(raw[i]);
            }
            else
            {
                // Normalize individual wrapping directions and ensure contractible holes are CW (< 0).
                for (int idx = 0; idx < wrappingIndices.Count; idx++)
                {
                    int li = wrappingIndices[idx];
                    bool wantPos = (idx & 1) == 0;
                    if ((wantPos && raw[li].NetDu < 0) || (!wantPos && raw[li].NetDu > 0))
                        raw[li] = ReverseLoop(raw[li]);
                }
                for (int i = 0; i < raw.Count; i++)
                {
                    if (!raw[i].IsWrapping && SignedArea(raw[i].Points) > 0)
                        raw[i] = ReverseLoop(raw[i]);
                }
            }
        }
        else if (wrappingIndices.Count == 1)
        {
            int wi = wrappingIndices[0];
            // Single wrapping loop (e.g. cone with apex or open band): keep consistent with any holes.
            double refV = raw[wi].MeanV;
            double holesMeanV = raw.Where((_, idx) => idx != wi).Select(l => l.MeanV).DefaultIfEmpty(refV + 1.0).Average();
            bool wantPos = holesMeanV >= refV;
            if ((wantPos && raw[wi].NetDu < 0) || (!wantPos && raw[wi].NetDu > 0))
                raw[wi] = ReverseLoop(raw[wi]);
            for (int i = 0; i < raw.Count; i++)
                if (i != wi && SignedArea(raw[i].Points) > 0)
                    raw[i] = ReverseLoop(raw[i]);
        }
        else if (raw.Count > 0)
        {
            // No net-wrapping loops (e.g. notched full-wrap cylinder): largest |area| is CCW outer, rest CW holes.
            int outerIdx = 0;
            double maxArea = -1;
            for (int i = 0; i < raw.Count; i++)
            {
                double a = Math.Abs(SignedArea(raw[i].Points));
                if (a > maxArea) { maxArea = a; outerIdx = i; }
            }
            if (SignedArea(raw[outerIdx].Points) < 0) raw[outerIdx] = ReverseLoop(raw[outerIdx]);
            for (int i = 0; i < raw.Count; i++)
                if (i != outerIdx && SignedArea(raw[i].Points) > 0)
                    raw[i] = ReverseLoop(raw[i]);
        }

        return raw;
    }

    private static double PickPeriodicCutMeridian(List<PeriodicLoop> loops, double period, int pieces)
    {
        double step = period / pieces;
        var allVertsU = new List<double>();
        var holeIntervals = new List<(double Lo, double Hi)>();

        foreach (var l in loops)
        {
            for (int i = 0; i < l.Points.Length - 1; i++)
                allVertsU.Add(Mod(l.Points[i].U, period));
            if (!l.IsWrapping && (l.MaxU - l.MinU) < 0.75 * period)
                holeIntervals.Add((l.MinU, l.MaxU));
        }

        bool MeridianCrossesInterval(double uMeridian, double lo, double hi)
        {
            double shift = Math.Floor((lo - uMeridian) / period) * period;
            for (int k = 0; k <= 2; k++)
            {
                double m = uMeridian + shift + k * period;
                if (m >= lo - 1e-6 && m <= hi + 1e-6) return true;
            }
            return false;
        }

        double MinAngularDistToVertex(double uMeridian)
        {
            double best = period;
            for (int i = 0; i < allVertsU.Count; i++)
            {
                double d = Math.Abs(uMeridian - allVertsU[i]);
                d = Math.Min(d, period - d);
                if (d < best) best = d;
            }
            return best;
        }

        double bestCut = 0.0137 * step;
        int bestHoleHits = int.MaxValue;
        double bestClearance = -1.0;

        const int Candidates = 72;
        for (int c = 0; c < Candidates; c++)
        {
            double cand = (c + 0.37) * step / Candidates;
            int hits = 0;
            double clearance = double.MaxValue;

            for (int p = 0; p < pieces; p++)
            {
                double m = Mod(cand + p * step, period);
                foreach (var (lo, hi) in holeIntervals)
                {
                    if (MeridianCrossesInterval(m, lo, hi)) hits++;
                    double dLo = Math.Abs(m - Mod(lo, period)); dLo = Math.Min(dLo, period - dLo);
                    double dHi = Math.Abs(m - Mod(hi, period)); dHi = Math.Min(dHi, period - dHi);
                    clearance = Math.Min(clearance, Math.Min(dLo, dHi));
                }
                clearance = Math.Min(clearance, MinAngularDistToVertex(m));
            }

            if (hits < bestHoleHits || (hits == bestHoleHits && clearance > bestClearance))
            {
                bestHoleHits = hits;
                bestClearance = clearance;
                bestCut = cand;
            }
        }

        // Guarantee no input vertex sits on a cut meridian within 1e-7.
        for (int nudge = 0; nudge < 16; nudge++)
        {
            double minD = double.MaxValue;
            for (int p = 0; p < pieces; p++)
                minD = Math.Min(minD, MinAngularDistToVertex(Mod(bestCut + p * step, period)));
            if (minD > 1e-7) break;
            bestCut = Mod(bestCut + 1.37e-5, step);
        }

        return bestCut;
    }

    private static (List<(double U, double V)[]> Loops, List<bool[]> Corners) ClipLoopsToUSlab(
        List<PeriodicLoop> loops, double period, double uLo, double uHi)
    {
        var closedLoops = new List<(double U, double V)[]>();
        var closedCorners = new List<bool[]>();
        var openChains = new List<OpenSlabChain>();

        foreach (var l in loops)
        {
            int kMin = (int)Math.Floor((uLo - l.MaxU) / period) - 1;
            int kMax = (int)Math.Ceiling((uHi - l.MinU) / period) + 1;

            if (!l.IsWrapping)
            {
                for (int k = kMin; k <= kMax; k++)
                {
                    double shift = k * period;
                    double sMin = l.MinU + shift;
                    double sMax = l.MaxU + shift;
                    if (sMax < uLo - 1e-9 || sMin > uHi + 1e-9) continue;

                    if (sMin > uLo + 1e-9 && sMax < uHi - 1e-9)
                    {
                        var shifted = new (double U, double V)[l.Points.Length];
                        for (int i = 0; i < l.Points.Length; i++)
                            shifted[i] = (l.Points[i].U + shift, l.Points[i].V);
                        closedLoops.Add(shifted);
                        closedCorners.Add((bool[])l.Corners.Clone());
                        continue;
                    }

                    // Contractible loop crossing uLo or uHi: rotate so index 0 lies strictly outside [uLo, uHi].
                    int m = l.Points.Length - 1;
                    int outStart = -1;
                    for (int i = 0; i < m; i++)
                    {
                        double u = l.Points[i].U + shift;
                        if (u < uLo || u > uHi) { outStart = i; break; }
                    }
                    if (outStart < 0) continue;

                    var poly = new (double U, double V)[m + 1];
                    var corn = new bool[m + 1];
                    for (int i = 0; i <= m; i++)
                    {
                        int src = (outStart + i) % m;
                        poly[i] = (l.Points[src].U + shift, l.Points[src].V);
                        corn[i] = l.Corners[src];
                    }
                    ClipPolylineToSlab(poly, corn, uLo, uHi, openChains);
                }
            }
            else
            {
                // Wrapping loop: concatenate consecutive period copies into one continuous unwrapped
                // polyline whose endpoints lie strictly outside [uLo, uHi].
                int m = l.Points.Length - 1;
                int copyCount = kMax - kMin + 1;
                var poly = new List<(double U, double V)>(copyCount * m + 1);
                var corn = new List<bool>(copyCount * m + 1);
                if (l.NetDu > 0)
                {
                    for (int k = kMin; k <= kMax; k++)
                    {
                        double shift = k * period;
                        for (int i = 0; i < m; i++)
                        {
                            poly.Add((l.Points[i].U + shift, l.Points[i].V));
                            corn.Add(l.Corners[i]);
                        }
                    }
                    double lastShift = kMax * period;
                    poly.Add((l.Points[m].U + lastShift, l.Points[m].V));
                    corn.Add(l.Corners[m]);
                }
                else
                {
                    for (int k = kMax; k >= kMin; k--)
                    {
                        double shift = k * period;
                        for (int i = 0; i < m; i++)
                        {
                            poly.Add((l.Points[i].U + shift, l.Points[i].V));
                            corn.Add(l.Corners[i]);
                        }
                    }
                    double lastShift = kMin * period;
                    poly.Add((l.Points[m].U + lastShift, l.Points[m].V));
                    corn.Add(l.Corners[m]);
                }

                ClipPolylineToSlab(poly, corn, uLo, uHi, openChains);
            }
        }

        if (openChains.Count > 0)
            StitchSlabChains(openChains, closedLoops, closedCorners);

        return (closedLoops, closedCorners);
    }

    private static void ClipPolylineToSlab(
        IReadOnlyList<(double U, double V)> poly,
        IReadOnlyList<bool> corners,
        double uLo, double uHi,
        List<OpenSlabChain> openChains)
    {
        List<(double U, double V)>? curPts = null;
        List<bool>? curCorners = null;
        bool curEntryOnRight = false;

        static double InterpV((double U, double V) a, (double U, double V) b, double uWall)
        {
            double du = b.U - a.U;
            if (Math.Abs(du) < 1e-18) return 0.5 * (a.V + b.V);
            double t = (uWall - a.U) / du;
            return a.V + t * (b.V - a.V);
        }

        for (int i = 0; i < poly.Count - 1; i++)
        {
            var a = poly[i];
            var b = poly[i + 1];
            bool inA = a.U > uLo && a.U < uHi;
            bool inB = b.U > uLo && b.U < uHi;

            if (inA && inB)
            {
                if (curPts is not null)
                {
                    curPts.Add(b);
                    curCorners!.Add(corners[i + 1]);
                }
            }
            else if (!inA && !inB)
            {
                if (a.U < uLo && b.U > uHi)
                {
                    openChains.Add(new OpenSlabChain(
                        new List<(double U, double V)> { (uLo, InterpV(a, b, uLo)), (uHi, InterpV(a, b, uHi)) },
                        new List<bool> { true, true },
                        EntryOnRight: false, ExitOnRight: true));
                }
                else if (a.U > uHi && b.U < uLo)
                {
                    openChains.Add(new OpenSlabChain(
                        new List<(double U, double V)> { (uHi, InterpV(a, b, uHi)), (uLo, InterpV(a, b, uLo)) },
                        new List<bool> { true, true },
                        EntryOnRight: true, ExitOnRight: false));
                }
            }
            else if (!inA && inB)
            {
                bool onRight = a.U > uHi;
                double uWall = onRight ? uHi : uLo;
                curPts = new List<(double U, double V)> { (uWall, InterpV(a, b, uWall)), b };
                curCorners = new List<bool> { true, corners[i + 1] };
                curEntryOnRight = onRight;
            }
            else // inA && !inB
            {
                bool onRight = b.U > uHi;
                double uWall = onRight ? uHi : uLo;
                if (curPts is not null)
                {
                    curPts.Add((uWall, InterpV(a, b, uWall)));
                    curCorners!.Add(true);
                    openChains.Add(new OpenSlabChain(curPts, curCorners, curEntryOnRight, onRight));
                    curPts = null;
                    curCorners = null;
                }
            }
        }
    }

    private static void StitchSlabChains(
        List<OpenSlabChain> chains,
        List<(double U, double V)[]> closedLoops,
        List<bool[]> closedCorners)
    {
        var leftEvents = new List<WallCrossing>();
        var rightEvents = new List<WallCrossing>();

        for (int i = 0; i < chains.Count; i++)
        {
            var c = chains[i];
            double vStart = c.Points[0].V;
            double vEnd = c.Points[^1].V;
            if (c.EntryOnRight) rightEvents.Add(new WallCrossing(i, IsExit: false, vStart));
            else leftEvents.Add(new WallCrossing(i, IsExit: false, vStart));

            if (c.ExitOnRight) rightEvents.Add(new WallCrossing(i, IsExit: true, vEnd));
            else leftEvents.Add(new WallCrossing(i, IsExit: true, vEnd));
        }

        // Left wall (u = uLo): walk DOWN (descending V) with interior on left -> pair EXIT -> ENTRY.
        leftEvents.Sort((a, b) => b.V.CompareTo(a.V));
        // Right wall (u = uHi): walk UP (ascending V) with interior on left -> pair EXIT -> ENTRY.
        rightEvents.Sort((a, b) => a.V.CompareTo(b.V));

        var nextChain = new int[chains.Count];
        Array.Fill(nextChain, -1);

        static void PairWall(List<WallCrossing> events, int[] nextChain)
        {
            if ((events.Count & 1) != 0)
                throw new InvalidOperationException($"odd periodic wall crossings ({events.Count})");
            for (int i = 0; i < events.Count; i += 2)
            {
                var first = events[i];
                var second = events[i + 1];
                if (!first.IsExit || second.IsExit)
                    throw new InvalidOperationException("inconsistent periodic wall crossing parity");
                nextChain[first.ChainIndex] = second.ChainIndex;
            }
        }

        PairWall(leftEvents, nextChain);
        PairWall(rightEvents, nextChain);

        var visited = new bool[chains.Count];
        for (int start = 0; start < chains.Count; start++)
        {
            if (visited[start]) continue;
            var pts = new List<(double U, double V)>();
            var corn = new List<bool>();
            int cur = start;
            int guard = 0;
            while (cur >= 0 && !visited[cur] && guard++ <= chains.Count)
            {
                visited[cur] = true;
                var c = chains[cur];
                for (int k = 0; k < c.Points.Count; k++)
                {
                    if (pts.Count > 0 && Dist2Uv(pts[^1], c.Points[k]) < 1e-20)
                    {
                        corn[^1] |= c.Corners[k];
                    }
                    else
                    {
                        pts.Add(c.Points[k]);
                        corn.Add(c.Corners[k]);
                    }
                }
                cur = nextChain[cur];
            }

            if (pts.Count >= 3)
            {
                if (Dist2Uv(pts[^1], pts[0]) < 1e-20)
                {
                    pts[^1] = pts[0];
                    corn[0] |= corn[^1];
                    corn[^1] = corn[0];
                }
                else
                {
                    pts.Add(pts[0]);
                    corn.Add(corn[0]);
                }
                closedLoops.Add(pts.ToArray());
                closedCorners.Add(corn.ToArray());
            }
        }
    }

    private static double Mod(double x, double period)
    {
        double r = x % period;
        return r < 0 ? r + period : r;
    }

    private static double Dist2Uv((double U, double V) a, (double U, double V) b)
    {
        double du = a.U - b.U, dv = a.V - b.V;
        return du * du + dv * dv;
    }

    private static bool PointInPolygon2d((double U, double V) pt, (double U, double V)[] poly)
    {
        bool inside = false;
        int n = poly.Length - 1;
        for (int i = 0; i < n; i++)
        {
            var a = poly[i];
            var b = poly[i + 1];
            if ((a.V > pt.V) != (b.V > pt.V))
            {
                double uCross = a.U + (pt.V - a.V) * (b.U - a.U) / (b.V - a.V);
                if (pt.U < uCross) inside = !inside;
            }
        }
        return inside;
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
