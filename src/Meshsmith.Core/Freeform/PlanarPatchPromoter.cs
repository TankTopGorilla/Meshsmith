using Meshsmith.Core.Brep;
using Meshsmith.Core.Geometry;
using OCC.Core.BRep;
using OCC.Core.BRepAdaptor;
using OCC.Core.BRepBuilderAPI;
using OCC.Core.BRepCheck;
using OCC.Core.BRepGProp;
using OCC.Core.BRepLib;
using OCC.Core.BRepTools;
using OCC.Core.GProp;
using OCC.Core.Geom;
using OCC.Core.Geom2d;
using OCC.Core.Geom2dAPI;
using OCC.Core.GeomAbs;
using OCC.Core.TColStd;
using OCC.Core.TColgp;
using OCC.Core.TopAbs;
using OCC.Core.TopExp;
using OCC.Core.TopLoc;
using OCC.Core.TopTools;
using OCC.Core.TopoDS;
using OCC.Core.gp;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Hybrid analytic plane promoter for freeform B-Rep face collections:
/// identifies B-spline faces bounded exclusively by sharp creases (dihedral &gt;= 28°) or open
/// boundaries so smooth curved G¹ panels are never broken, fits a least-squares plane to all
/// B-spline poles, verifies tight pole and 3D boundary curve planarity, projects boundary edges
/// cleanly onto an exact <see cref="Geom_Plane"/>, and replaces the face only if BRepCheck and
/// area agreement (&lt;= 0.5%) succeed.
/// </summary>
public static class PlanarPatchPromoter
{
    private const double SharpCreaseCutoffDeg = 28.0;
    private const double MaxBoundaryCurveDistMm = 4e-4;
    private const double MaxAreaDeltaRatio = 0.005;

    private sealed class PlanarCandidate
    {
        public required Vec3 Origin { get; init; }
        public required Vec3 Normal { get; init; }
        public required Vec3 FaceNormal { get; init; }
        public required double Area { get; init; }
        public required List<Vec3> Poles { get; init; }
    }

    public static (List<TopoDS_Face> Faces, int PromotedCount) TryPromotePlanarFaces(
        IReadOnlyList<TopoDS_Face> faces,
        double planarityTolMm = 0.08,
        double minAreaMm2 = 150.0,
        CancellationToken cancellationToken = default,
        Action<double>? onProgress = null)
    {
        var (result, promoted, _) = TryPromotePlanarFacesWithSewInfo(
            faces, planarityTolMm, minAreaMm2, cancellationToken, onProgress);
        return (result, promoted);
    }

    internal static (List<TopoDS_Face> Faces, int PromotedCount, int? OriginalFreeEdges) TryPromotePlanarFacesWithSewInfo(
        IReadOnlyList<TopoDS_Face> faces,
        double planarityTolMm = 0.08,
        double minAreaMm2 = 150.0,
        CancellationToken cancellationToken = default,
        Action<double>? onProgress = null)
    {
        ArgumentNullException.ThrowIfNull(faces);
        cancellationToken.ThrowIfCancellationRequested();

        int count = faces.Count;
        var result = new List<TopoDS_Face>(count);
        if (count == 0) return (result, 0, null);

        // 0. Fast geometric pre-screen BEFORE doing any full-model BRepBuilderAPI_Sewing:
        //    reject non-B-splines, curved control-pole nets, and small faces in pure C# math.
        //    When zero candidates exist (typical on curved freeform scans), skip upfront sewing completely!
        var candidates = new PlanarCandidate?[count];
        var isCandidate = new bool[count];
        int candidateCount = 0;

        for (int i = 0; i < count; i++)
        {
            if ((i & 15) == 0) cancellationToken.ThrowIfCancellationRequested();
            if (TryPreScreenPlanarCandidate(faces[i], planarityTolMm, minAreaMm2, out var cand))
            {
                candidates[i] = cand;
                isCandidate[i] = true;
                candidateCount++;
            }
        }

        if (candidateCount == 0)
        {
            for (int i = 0; i < count; i++) result.Add(faces[i]);
            onProgress?.Invoke(1.0);
            return (result, 0, null);
        }

        onProgress?.Invoke(0.15);

        // 1. Pre-sew ONCE to identify candidate faces sharing any smooth seam (< 28 deg dihedral),
        //    simultaneously counting original free edges so callers never need a second sew of the same faces.
        //    Never use TopoDS_Face/TopoDS_Edge as C# Dictionary keys; use TopExp maps only.
        var hasSmoothSeam = DetectFacesWithSmoothSeams(faces, isCandidate, cancellationToken, out int? originalFreeEdges);
        onProgress?.Invoke(0.45);

        int promoted = 0;
        double lastProg = 0.45;
        for (int i = 0; i < count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var origFace = faces[i];
            if (isCandidate[i] && !hasSmoothSeam[i] &&
                TryPromotePreScreenedFace(origFace, candidates[i]!, planarityTolMm, out var planeFace))
            {
                result.Add(planeFace);
                promoted++;
            }
            else
            {
                result.Add(origFace);
            }

            if (onProgress is not null)
            {
                double frac = 0.45 + 0.55 * (i + 1) / count;
                if (i + 1 == count || frac - lastProg >= 0.05)
                {
                    lastProg = frac;
                    onProgress(frac);
                }
            }
        }

        return (result, promoted, originalFreeEdges);
    }

    private static bool TryPreScreenPlanarCandidate(
        TopoDS_Face face,
        double planarityTolMm,
        double minAreaMm2,
        out PlanarCandidate candidate)
    {
        candidate = null!;
        try
        {
            var adapt = new BRepAdaptor_Surface(face, true);
            if (adapt.GetType() != GeomAbs_SurfaceType.GeomAbs_BSplineSurface)
                return false;

            var bs = adapt.BSpline();
            var trsf = adapt.Trsf();
            int nu = bs.NbUPoles(), nv = bs.NbVPoles();
            var poles = new List<Vec3>(nu * nv);
            for (int r = 1; r <= nu; r++)
            for (int c = 1; c <= nv; c++)
                poles.Add(Vec3.From(bs.Pole(r, c).Transformed(trsf)));

            if (!TryFitPlanePca(poles, out var origin, out var normal))
                return false;

            // Fast pole-planarity gate rejects curved freeform patches before expensive BRepGProp integration.
            if (MaxPlaneDistance(poles, origin, normal) > planarityTolMm)
                return false;

            var origProps = new GProp_GProps();
            BRepGProp.SurfaceProperties(face, origProps, 1e-6);
            double origArea = Math.Abs(origProps.Mass());
            if (!double.IsFinite(origArea) || origArea < minAreaMm2)
                return false;

            // Orient fitted plane normal to match the original face's outward normal.
            double uMid = 0.5 * (adapt.FirstUParameter() + adapt.LastUParameter());
            double vMid = 0.5 * (adapt.FirstVParameter() + adapt.LastVParameter());
            var d1p = new gp_Pnt();
            var du = new gp_Vec();
            var dv = new gp_Vec();
            adapt.D1(uMid, vMid, ref d1p, ref du, ref dv);
            var faceN = Vec3.Cross(new Vec3(du.X(), du.Y(), du.Z()), new Vec3(dv.X(), dv.Y(), dv.Z()));
            if (faceN.Length < 1e-12) return false;
            faceN = faceN.Normalized();
            if (face.Orientation() == TopAbs_Orientation.TopAbs_REVERSED) faceN = -faceN;
            if (Vec3.Dot(normal, faceN) < 0) normal = -normal;

            candidate = new PlanarCandidate
            {
                Origin = origin,
                Normal = normal,
                FaceNormal = faceN,
                Area = origArea,
                Poles = poles
            };
            return true;
        }
        catch (Exception ex) when (ex is not OperationCanceledException)
        {
            return false;
        }
    }

    private static bool[] DetectFacesWithSmoothSeams(
        IReadOnlyList<TopoDS_Face> faces,
        bool[] isCandidate,
        CancellationToken cancellationToken,
        out int? originalFreeEdges)
    {
        int count = faces.Count;
        var hasSmooth = new bool[count];
        originalFreeEdges = null;
        if (count <= 1) return hasSmooth;

        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            using var sewer = new BRepBuilderAPI_Sewing(1e-3);
            for (int i = 0; i < count; i++) sewer.Add(faces[i]);
            if (cancellationToken.CanBeCanceled)
            {
                using var prog = new OcctProgressBridge(cancellationToken);
                using var range = prog.Start();
                sewer.Perform(range);
                cancellationToken.ThrowIfCancellationRequested();
            }
            else
            {
                sewer.Perform();
            }
            var sewed = sewer.SewedShape();

            var sewnFaceMap = new TopTools_IndexedMapOfShape();
            TopExp.MapShapes(sewed, TopAbs_ShapeEnum.TopAbs_FACE, sewnFaceMap);
            int sewnCount = sewnFaceMap.Extent();
            var sewnToInput = new int[sewnCount + 1];
            Array.Fill(sewnToInput, -1);

            for (int i = 0; i < count; i++)
            {
                int sIdx = 0;
                if (sewer.IsModified(faces[i]))
                    sIdx = sewnFaceMap.FindIndex(sewer.Modified(faces[i]));
                if (sIdx == 0)
                    sIdx = sewnFaceMap.FindIndex(faces[i]);
                if (sIdx > 0 && sIdx <= sewnCount)
                    sewnToInput[sIdx] = i;
            }

            int freeCount = 0;
            var edgeFaces = new TopTools_IndexedDataMapOfShapeListOfShape();
            TopExp.MapShapesAndAncestors(sewed, TopAbs_ShapeEnum.TopAbs_EDGE, TopAbs_ShapeEnum.TopAbs_FACE, edgeFaces);
            for (int ei = 1; ei <= edgeFaces.Extent(); ei++)
            {
                if ((ei & 63) == 0) cancellationToken.ThrowIfCancellationRequested();
                var edge = TopoDS.Edge(edgeFaces.FindKey(ei));
                if (BRep_Tool.Degenerated(edge)) continue;

                var adj = edgeFaces.FindFromIndex(ei);
                int adjCount = adj.Extent();
                if (adjCount == 1)
                {
                    freeCount++;
                    continue;
                }
                if (adjCount != 2) continue;

                var f1 = TopoDS.Face(adj.First());
                var f2 = TopoDS.Face(adj.Last());
                if (f1.IsSame(f2)) continue;

                int idx1 = sewnFaceMap.FindIndex(f1);
                int idx2 = sewnFaceMap.FindIndex(f2);
                int inp1 = idx1 > 0 && idx1 <= sewnCount ? sewnToInput[idx1] : -1;
                int inp2 = idx2 > 0 && idx2 <= sewnCount ? sewnToInput[idx2] : -1;

                // Skip dihedral evaluation on seams touching zero planar candidates (and already-disqualified ones).
                bool check1 = inp1 >= 0 && isCandidate[inp1] && !hasSmooth[inp1];
                bool check2 = inp2 >= 0 && isCandidate[inp2] && !hasSmooth[inp2];
                if (!check1 && !check2) continue;

                bool measured = FreeformQualityAuditor.TryMeasureEdgeDihedralDeg(edge, f1, f2, out _, out double minDeg);
                if (!measured || minDeg < SharpCreaseCutoffDeg)
                {
                    if (inp1 >= 0) hasSmooth[inp1] = true;
                    if (inp2 >= 0) hasSmooth[inp2] = true;
                }
            }

            originalFreeEdges = freeCount;
            GC.KeepAlive(sewer);
        }
        catch (OperationCanceledException)
        {
            throw;
        }
        catch
        {
            // Conservative fallback: if pre-sewing fails, skip promotion rather than risking broken tangency.
            Array.Fill(hasSmooth, true);
        }

        return hasSmooth;
    }

    private static bool TryPromotePreScreenedFace(
        TopoDS_Face face,
        PlanarCandidate pre,
        double planarityTolMm,
        out TopoDS_Face planeFace)
    {
        planeFace = null!;
        try
        {
            var origin = pre.Origin;
            var normal = pre.Normal;
            var faceN = pre.FaceNormal;
            double origArea = pre.Area;
            var poles = pre.Poles;

            // Collect wires and sample 3D boundary curves to verify <= 4e-4 mm planarity.
            var origWires = new List<TopoDS_Wire>();
            var wEx = new TopExp_Explorer(face, TopAbs_ShapeEnum.TopAbs_WIRE);
            while (wEx.More())
            {
                origWires.Add(TopoDS.Wire(wEx.Current()));
                wEx.Next();
            }
            if (origWires.Count == 0) return false;

            double minBndSigned = double.MaxValue;
            double maxBndSigned = double.MinValue;
            int bndSamples = 0;
            foreach (var wire in origWires)
            {
                var we = new BRepTools_WireExplorer(wire, face);
                while (we.More())
                {
                    var edge = we.Current();
                    if (!BRep_Tool.Degenerated(edge))
                    {
                        var c3d = new BRepAdaptor_Curve(edge);
                        double t0 = c3d.FirstParameter(), t1 = c3d.LastParameter();
                        if (!double.IsFinite(t0) || !double.IsFinite(t1) || Math.Abs(t1 - t0) < 1e-12)
                            return false;
                        for (int s = 0; s <= 16; s++)
                        {
                            double t = t0 + (t1 - t0) * s / 16.0;
                            double sd = Vec3.Dot(Vec3.From(c3d.Value(t)) - origin, normal);
                            if (sd < minBndSigned) minBndSigned = sd;
                            if (sd > maxBndSigned) maxBndSigned = sd;
                            bndSamples++;
                        }
                    }
                    we.Next();
                }
            }
            if (bndSamples == 0) return false;

            double maxBndDist = Math.Max(Math.Abs(minBndSigned), Math.Abs(maxBndSigned));
            if (maxBndDist > MaxBoundaryCurveDistMm)
            {
                // If boundary curves are planar to within tolerance around a slight constant offset,
                // shift plane origin along normal as long as all poles still satisfy planarityTolMm.
                double halfRange = 0.5 * (maxBndSigned - minBndSigned);
                if (halfRange > MaxBoundaryCurveDistMm) return false;
                double shift = 0.5 * (maxBndSigned + minBndSigned);
                var shiftedOrigin = origin + normal * shift;
                if (MaxPlaneDistance(poles, shiftedOrigin, normal) > planarityTolMm)
                    return false;
                origin = shiftedOrigin;
            }

            // Build exact Geom_Plane with right-handed orthonormal basis (uAxis, vAxis, normal).
            var helper = Math.Abs(normal.Z) < 0.9 ? new Vec3(0, 0, 1) : new Vec3(1, 0, 0);
            var uAxis = Vec3.Cross(helper, normal).Normalized();
            var vAxis = Vec3.Cross(normal, uAxis).Normalized();
            var plane = new Geom_Plane(new gp_Ax3(
                origin.ToPnt(),
                new gp_Dir(normal.X, normal.Y, normal.Z),
                new gp_Dir(uAxis.X, uAxis.Y, uAxis.Z)));

            // Project each wire's 3D boundary edges onto Geom_Plane.
            var projectedWires = new List<(TopoDS_Wire Wire, double SignedArea)>(origWires.Count);
            foreach (var origWire in origWires)
            {
                if (!TryProjectWireOntoPlane(origWire, face, plane, origin, uAxis, vAxis, out var newWire))
                    return false;
                double signedArea = ComputeWire2dArea(newWire, plane);
                if (Math.Abs(signedArea) < 1e-9) return false;
                projectedWires.Add((newWire, signedArea));
            }

            // Largest |area| is outer wire (CCW > 0); remaining wires are holes (CW < 0).
            projectedWires.Sort((a, b) => Math.Abs(b.SignedArea).CompareTo(Math.Abs(a.SignedArea)));
            var outer = projectedWires[0].SignedArea > 0
                ? projectedWires[0].Wire
                : TopoDS.Wire(projectedWires[0].Wire.Reversed());

            var faceMaker = new BRepBuilderAPI_MakeFace(plane, outer);
            for (int w = 1; w < projectedWires.Count; w++)
            {
                var hole = projectedWires[w].SignedArea < 0
                    ? projectedWires[w].Wire
                    : TopoDS.Wire(projectedWires[w].Wire.Reversed());
                faceMaker.Add(hole);
            }

            if (!faceMaker.IsDone()) return false;
            var candidate = faceMaker.Face();

            if (!new BRepCheck_Analyzer(candidate).IsValid())
                return false;

            var newProps = new GProp_GProps();
            BRepGProp.SurfaceProperties(candidate, newProps, 1e-6);
            double newArea = Math.Abs(newProps.Mass());
            if (!double.IsFinite(newArea) || Math.Abs(newArea - origArea) / origArea > MaxAreaDeltaRatio)
                return false;

            // Double-check promoted face normal agrees with original outward normal.
            var candAdapt = new BRepAdaptor_Surface(candidate, true);
            var cp0 = new gp_Pnt();
            var cdu = new gp_Vec();
            var cdv = new gp_Vec();
            candAdapt.D1(0.0, 0.0, ref cp0, ref cdu, ref cdv);
            var candN = Vec3.Cross(new Vec3(cdu.X(), cdu.Y(), cdu.Z()), new Vec3(cdv.X(), cdv.Y(), cdv.Z())).Normalized();
            if (candidate.Orientation() == TopAbs_Orientation.TopAbs_REVERSED) candN = -candN;
            if (Vec3.Dot(candN, faceN) < 0.99) return false;

            planeFace = candidate;
            return true;
        }
        catch (Exception ex) when (ex is not OperationCanceledException)
        {
            return false;
        }
    }

    private static bool TryProjectWireOntoPlane(
        TopoDS_Wire origWire,
        TopoDS_Face origFace,
        Geom_Plane plane,
        Vec3 origin,
        Vec3 uAxis,
        Vec3 vAxis,
        out TopoDS_Wire projectedWire)
    {
        projectedWire = null!;

        var edgeData = new List<(TopoDS_Edge Edge, BRepAdaptor_Curve Curve, double T0, double T1, bool Reversed, (double U, double V) StartUv, (double U, double V) EndUv)>();
        var we = new BRepTools_WireExplorer(origWire, origFace);
        while (we.More())
        {
            var edge = we.Current();
            if (!BRep_Tool.Degenerated(edge))
            {
                var c3d = new BRepAdaptor_Curve(edge);
                double t0 = c3d.FirstParameter(), t1 = c3d.LastParameter();
                if (!double.IsFinite(t0) || !double.IsFinite(t1) || Math.Abs(t1 - t0) < 1e-12)
                    return false;

                var p0 = Vec3.From(c3d.Value(t0));
                var p1 = Vec3.From(c3d.Value(t1));
                var vStartPt = Vec3.From(BRep_Tool.Pnt(we.CurrentVertex()));
                double d0 = (vStartPt - p0).Length;
                double d1 = (vStartPt - p1).Length;
                bool rev = (p1 - p0).Length > 1e-7
                    ? d1 < d0
                    : we.Orientation() == TopAbs_Orientation.TopAbs_REVERSED;

                var pStart = rev ? p1 : p0;
                var pEnd = rev ? p0 : p1;
                edgeData.Add((edge, c3d, t0, t1, rev, Project2d(pStart, origin, uAxis, vAxis), Project2d(pEnd, origin, uAxis, vAxis)));
            }
            we.Next();
        }

        if (edgeData.Count == 0) return false;

        // Verify loop closure in 2D and create shared corner vertices exactly on the plane.
        int n = edgeData.Count;
        var verts = new TopoDS_Vertex[n];
        for (int i = 0; i < n; i++)
        {
            var prev = edgeData[(i - 1 + n) % n];
            var cur = edgeData[i];
            double du = prev.EndUv.U - cur.StartUv.U;
            double dv = prev.EndUv.V - cur.StartUv.V;
            if (Math.Sqrt(du * du + dv * dv) > 1e-2) return false;

            double u = 0.5 * (prev.EndUv.U + cur.StartUv.U);
            double v = 0.5 * (prev.EndUv.V + cur.StartUv.V);
            verts[i] = new BRepBuilderAPI_MakeVertex(plane.Value(u, v)).Vertex();
        }

        var wireMaker = new BRepBuilderAPI_MakeWire();
        for (int i = 0; i < n; i++)
        {
            var item = edgeData[i];
            var vStart = verts[i];
            var vEnd = verts[(i + 1) % n];

            if (!TryMakeProjectedEdge(item.Curve, item.T0, item.T1, item.Reversed, plane, origin, uAxis, vAxis, vStart, vEnd, out var newEdge))
                return false;

            wireMaker.Add(newEdge);
        }

        if (!wireMaker.IsDone()) return false;
        projectedWire = wireMaker.Wire();
        BRepLib.BuildCurves3d(projectedWire, 1e-9);
        return true;
    }

    private static bool TryMakeProjectedEdge(
        BRepAdaptor_Curve c3d,
        double t0,
        double t1,
        bool reversed,
        Geom_Plane plane,
        Vec3 origin,
        Vec3 uAxis,
        Vec3 vAxis,
        TopoDS_Vertex vStart,
        TopoDS_Vertex vEnd,
        out TopoDS_Edge edge)
    {
        edge = null!;

        // 1. Check if the projected 2D curve is a straight line within 1e-5 mm.
        var pStart = Vec3.From(BRep_Tool.Pnt(vStart));
        var pEnd = Vec3.From(BRep_Tool.Pnt(vEnd));
        var uvStart = Project2d(pStart, origin, uAxis, vAxis);
        var uvEnd = Project2d(pEnd, origin, uAxis, vAxis);
        double dx = uvEnd.U - uvStart.U;
        double dy = uvEnd.V - uvStart.V;
        double chord = Math.Sqrt(dx * dx + dy * dy);

        if (chord > 1e-7)
        {
            bool isStraight = true;
            for (int s = 1; s < 16; s++)
            {
                double t = t0 + (t1 - t0) * s / 16.0;
                var uv = Project2d(Vec3.From(c3d.Value(t)), origin, uAxis, vAxis);
                double perp = Math.Abs((uv.U - uvStart.U) * dy - (uv.V - uvStart.V) * dx) / chord;
                if (perp > 1e-5) { isStraight = false; break; }
            }
            if (isStraight)
            {
                var line2d = new Geom2d_Line(new gp_Pnt2d(uvStart.U, uvStart.V), new gp_Dir2d(dx / chord, dy / chord));
                var trimmed = new Geom2d_TrimmedCurve(line2d, 0.0, chord);
                var em = new BRepBuilderAPI_MakeEdge(trimmed, plane, vStart, vEnd, 0.0, chord);
                if (!em.IsDone()) return false;
                edge = em.Edge();
                return true;
            }
        }

        // 2. Exact affine projection for 3D B-spline curves (projects poles directly to 2D).
        if (c3d.GetType() == GeomAbs_CurveType.GeomAbs_BSplineCurve)
        {
            var bs3 = c3d.BSpline();
            var trsf = c3d.Trsf();
            int np = bs3.NbPoles();
            var poles2d = new TColgp_Array1OfPnt2d(1, np);
            for (int k = 1; k <= np; k++)
            {
                var pt = Vec3.From(bs3.Pole(k).Transformed(trsf));
                var uv = Project2d(pt, origin, uAxis, vAxis);
                poles2d.SetValue(k, new gp_Pnt2d(uv.U, uv.V));
            }

            int nk = bs3.NbKnots();
            var knots = new TColStd_Array1OfReal(1, nk);
            var mults = new TColStd_Array1OfInteger(1, nk);
            for (int k = 1; k <= nk; k++)
            {
                knots.SetValue(k, bs3.Knot(k));
                mults.SetValue(k, bs3.Multiplicity(k));
            }

            Geom2d_BSplineCurve bs2;
            if (bs3.IsRational())
            {
                var weights = new TColStd_Array1OfReal(1, np);
                for (int k = 1; k <= np; k++) weights.SetValue(k, bs3.Weight(k));
                bs2 = new Geom2d_BSplineCurve(poles2d, weights, knots, mults, bs3.Degree(), bs3.IsPeriodic());
            }
            else
            {
                bs2 = new Geom2d_BSplineCurve(poles2d, knots, mults, bs3.Degree(), bs3.IsPeriodic());
            }

            var trimmed = new Geom2d_TrimmedCurve(bs2, t0, t1);
            var vFirst = reversed ? vEnd : vStart;
            var vLast = reversed ? vStart : vEnd;
            var em = new BRepBuilderAPI_MakeEdge(trimmed, plane, vFirst, vLast, t0, t1);
            if (!em.IsDone()) return false;
            edge = reversed ? TopoDS.Edge(em.Edge().Reversed()) : em.Edge();
            return true;
        }

        // 3. General curve fallback: sample 2D projected points and fit C2 2D B-spline.
        const int Samples = 17;
        var arr = new TColgp_Array1OfPnt2d(1, Samples);
        arr.SetValue(1, new gp_Pnt2d(uvStart.U, uvStart.V));
        arr.SetValue(Samples, new gp_Pnt2d(uvEnd.U, uvEnd.V));
        for (int s = 1; s < Samples - 1; s++)
        {
            double frac = (double)s / (Samples - 1);
            double t = reversed ? t1 - frac * (t1 - t0) : t0 + frac * (t1 - t0);
            var uv = Project2d(Vec3.From(c3d.Value(t)), origin, uAxis, vAxis);
            arr.SetValue(s + 1, new gp_Pnt2d(uv.U, uv.V));
        }

        var fitter = new Geom2dAPI_PointsToBSpline(arr, 3, 8, GeomAbs_Shape.GeomAbs_C2, 1e-6);
        if (!fitter.IsDone()) return false;
        var curve2d = fitter.Curve();
        double f0 = curve2d.FirstParameter(), f1 = curve2d.LastParameter();
        var emGen = new BRepBuilderAPI_MakeEdge(new Geom2d_TrimmedCurve(curve2d, f0, f1), plane, vStart, vEnd, f0, f1);
        if (!emGen.IsDone()) return false;
        edge = emGen.Edge();
        return true;
    }

    private static (double U, double V) Project2d(Vec3 p, Vec3 origin, Vec3 uAxis, Vec3 vAxis)
    {
        var d = p - origin;
        return (Vec3.Dot(d, uAxis), Vec3.Dot(d, vAxis));
    }

    private static double ComputeWire2dArea(TopoDS_Wire wire, Geom_Surface surface)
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
        if (pts.Count < 3) return 0.0;

        double area = 0.0;
        for (int i = 0; i < pts.Count; i++)
        {
            var p = pts[i];
            var q = pts[(i + 1) % pts.Count];
            area += p.X() * q.Y() - q.X() * p.Y();
        }
        return area * 0.5;
    }

    private static double MaxPlaneDistance(List<Vec3> pts, Vec3 origin, Vec3 normal)
    {
        double max = 0.0;
        for (int i = 0; i < pts.Count; i++)
        {
            double d = Math.Abs(Vec3.Dot(pts[i] - origin, normal));
            if (d > max) max = d;
        }
        return max;
    }

    /// <summary>
    /// Exact orientation-invariant least-squares plane fit via 3x3 symmetric covariance Jacobi eigensolver.
    /// </summary>
    private static bool TryFitPlanePca(IReadOnlyList<Vec3> pts, out Vec3 centroid, out Vec3 normal)
    {
        centroid = Vec3.Zero;
        normal = Vec3.Zero;
        if (pts.Count < 3) return false;

        centroid = Vec3.Mean(pts);
        double[,] cov = new double[3, 3];
        for (int i = 0; i < pts.Count; i++)
        {
            var d = pts[i] - centroid;
            cov[0, 0] += d.X * d.X; cov[0, 1] += d.X * d.Y; cov[0, 2] += d.X * d.Z;
            cov[1, 1] += d.Y * d.Y; cov[1, 2] += d.Y * d.Z;
            cov[2, 2] += d.Z * d.Z;
        }
        cov[1, 0] = cov[0, 1];
        cov[2, 0] = cov[0, 2];
        cov[2, 1] = cov[1, 2];

        double[,] V = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
        for (int iter = 0; iter < 32; iter++)
        {
            int p = 0, q = 1;
            double maxOff = Math.Abs(cov[0, 1]);
            if (Math.Abs(cov[0, 2]) > maxOff) { maxOff = Math.Abs(cov[0, 2]); p = 0; q = 2; }
            if (Math.Abs(cov[1, 2]) > maxOff) { maxOff = Math.Abs(cov[1, 2]); p = 1; q = 2; }
            if (maxOff < 1e-18) break;

            double diff = cov[q, q] - cov[p, p];
            double tau = diff / (2.0 * cov[p, q]);
            double t = (tau >= 0.0 ? 1.0 : -1.0) / (Math.Abs(tau) + Math.Sqrt(1.0 + tau * tau));
            double c = 1.0 / Math.Sqrt(1.0 + t * t);
            double s = t * c;

            double app = cov[p, p], aqq = cov[q, q], apq = cov[p, q];
            cov[p, p] = c * c * app - 2.0 * s * c * apq + s * s * aqq;
            cov[q, q] = s * s * app + 2.0 * s * c * apq + c * c * aqq;
            cov[p, q] = cov[q, p] = 0.0;

            int r = 3 - p - q;
            double arp = cov[r, p], arq = cov[r, q];
            cov[r, p] = cov[p, r] = c * arp - s * arq;
            cov[r, q] = cov[q, r] = s * arp + c * arq;

            for (int row = 0; row < 3; row++)
            {
                double vp = V[row, p], vq = V[row, q];
                V[row, p] = c * vp - s * vq;
                V[row, q] = s * vp + c * vq;
            }
        }

        int minCol = 0;
        if (cov[1, 1] < cov[minCol, minCol]) minCol = 1;
        if (cov[2, 2] < cov[minCol, minCol]) minCol = 2;

        // Degenerate collinear point set check: require two substantial in-plane eigenvalues.
        int c1 = (minCol + 1) % 3, c2 = (minCol + 2) % 3;
        if (cov[c1, c1] < 1e-10 || cov[c2, c2] < 1e-10) return false;

        normal = new Vec3(V[0, minCol], V[1, minCol], V[2, minCol]).Normalized();
        return normal.Length > 0.5;
    }
}
