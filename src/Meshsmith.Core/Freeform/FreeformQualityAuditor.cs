using Meshsmith.Core.Geometry;
using OCC.Core.Bnd;
using OCC.Core.BRep;
using OCC.Core.BRepAdaptor;
using OCC.Core.BRepBndLib;
using OCC.Core.GeomAbs;
using OCC.Core.GeomLProp;
using OCC.Core.TopAbs;
using OCC.Core.TopExp;
using OCC.Core.TopTools;
using OCC.Core.TopoDS;
using OCC.Core.gp;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Quantitative Class-A B-Rep surface quality report: face composition (B-spline vs analytic plane),
/// smooth-seam G¹ normal-kink distribution, cross-seam G² dimensionless mean-curvature jump
/// distribution, and internal B-spline knot continuity breakdown.
/// </summary>
public sealed record FreeformQualityReport(
    int TotalFaces,
    int BsplineFaces,
    int PlaneFaces,
    int SmoothSeamCount,
    double G1KinkMedianDeg,
    double G1KinkP90Deg,
    double G1KinkP95Deg,
    double G1KinkMaxDeg,
    int SeamsOver1Deg,
    int SeamsOver3Deg,
    int C2InternalKnots,
    int C1Mult2InternalKnots,
    double G2CurvatureJumpMedian = 0.0,
    double G2CurvatureJumpP90 = 0.0);

/// <summary>
/// Audits an OCCT B-Rep shape for Class-A surface quality:
/// - counts <c>GeomAbs_BSplineSurface</c> and <c>GeomAbs_Plane</c> faces,
/// - counts internal U/V knot multiplicities (<c>mult == 1</c> C² vs <c>mult &gt;= 2</c> C¹/C⁰),
/// - measures oriented normal dihedral angles and dimensionless cross-seam mean-curvature jumps
///   (<c>|H1 - H2| * diag</c>) across every shared 2-face edge at 5 interior sample points,
///   classifying seams below <c>smoothSeamCutoffDeg</c> as smooth G¹/G² seams.
/// </summary>
public static class FreeformQualityAuditor
{
    public static FreeformQualityReport Audit(TopoDS_Shape shape, double smoothSeamCutoffDeg = 28.0)
    {
        ArgumentNullException.ThrowIfNull(shape);

        lock (NativeLoader.OcctGate)
        {
            return AuditCore(shape, smoothSeamCutoffDeg);
        }
    }

    private static FreeformQualityReport AuditCore(TopoDS_Shape shape, double smoothSeamCutoffDeg)
    {
        double shapeDiag = ComputeShapeDiagonal(shape);

        var faceMap = new TopTools_IndexedMapOfShape();
        TopExp.MapShapes(shape, TopAbs_ShapeEnum.TopAbs_FACE, faceMap);
        int totalFaces = faceMap.Extent();
        int bsplineFaces = 0;
        int planeFaces = 0;
        int c2InternalKnots = 0;
        int c1Mult2InternalKnots = 0;

        for (int fi = 1; fi <= totalFaces; fi++)
        {
            var face = TopoDS.Face(faceMap.FindKey(fi));
            try
            {
                var surf = new BRepAdaptor_Surface(face, true);
                if (surf.GetType() == GeomAbs_SurfaceType.GeomAbs_Plane)
                {
                    planeFaces++;
                }
                else if (surf.GetType() == GeomAbs_SurfaceType.GeomAbs_BSplineSurface)
                {
                    bsplineFaces++;
                    var bs = surf.BSpline();
                    for (int i = 2; i < bs.NbUKnots(); i++)
                    {
                        int mult = bs.UMultiplicity(i);
                        if (mult == 1) c2InternalKnots++;
                        else if (mult >= 2) c1Mult2InternalKnots++;
                    }
                    for (int j = 2; j < bs.NbVKnots(); j++)
                    {
                        int mult = bs.VMultiplicity(j);
                        if (mult == 1) c2InternalKnots++;
                        else if (mult >= 2) c1Mult2InternalKnots++;
                    }
                }
            }
            catch
            {
                // Skip unreadable face geometry without failing the audit
            }
        }

        var edgeFaceMap = new TopTools_IndexedDataMapOfShapeListOfShape();
        TopExp.MapShapesAndAncestors(shape, TopAbs_ShapeEnum.TopAbs_EDGE, TopAbs_ShapeEnum.TopAbs_FACE, edgeFaceMap);
        var smoothSeamAngles = new List<double>();
        var smoothSeamG2Jumps = new List<double>();

        for (int ei = 1; ei <= edgeFaceMap.Extent(); ei++)
        {
            var edge = TopoDS.Edge(edgeFaceMap.FindKey(ei));
            if (BRep_Tool.Degenerated(edge)) continue;

            var adj = edgeFaceMap.FindFromIndex(ei);
            if (adj.Extent() != 2) continue;

            var f1 = TopoDS.Face(adj.First());
            var f2 = TopoDS.Face(adj.Last());
            if (f1.IsSame(f2)) continue;

            if (TryMeasureEdgeContinuity(edge, f1, f2, shapeDiag, out double maxDeg, out _, out double g2Jump, out bool hasG2))
            {
                if (maxDeg < smoothSeamCutoffDeg)
                {
                    smoothSeamAngles.Add(maxDeg);
                    if (hasG2 && double.IsFinite(g2Jump) && g2Jump >= 0.0)
                        smoothSeamG2Jumps.Add(g2Jump);
                }
            }
        }

        smoothSeamAngles.Sort();
        smoothSeamG2Jumps.Sort();
        int smoothCount = smoothSeamAngles.Count;
        int over1 = 0, over3 = 0;
        for (int i = 0; i < smoothCount; i++)
        {
            if (smoothSeamAngles[i] > 1.0) over1++;
            if (smoothSeamAngles[i] > 3.0) over3++;
        }

        GC.KeepAlive(shape);

        return new FreeformQualityReport(
            TotalFaces: totalFaces,
            BsplineFaces: bsplineFaces,
            PlaneFaces: planeFaces,
            SmoothSeamCount: smoothCount,
            G1KinkMedianDeg: Percentile(smoothSeamAngles, 0.50),
            G1KinkP90Deg: Percentile(smoothSeamAngles, 0.90),
            G1KinkP95Deg: Percentile(smoothSeamAngles, 0.95),
            G1KinkMaxDeg: smoothCount > 0 ? smoothSeamAngles[^1] : 0.0,
            SeamsOver1Deg: over1,
            SeamsOver3Deg: over3,
            C2InternalKnots: c2InternalKnots,
            C1Mult2InternalKnots: c1Mult2InternalKnots,
            G2CurvatureJumpMedian: Percentile(smoothSeamG2Jumps, 0.50),
            G2CurvatureJumpP90: Percentile(smoothSeamG2Jumps, 0.90));
    }

    internal static double ComputeShapeDiagonal(TopoDS_Shape shape)
    {
        ArgumentNullException.ThrowIfNull(shape);

        lock (NativeLoader.OcctGate)
        {
            try
            {
                var bndBox = new Bnd_Box();
                BRepBndLib.Add(shape, ref bndBox);
                if (!bndBox.IsVoid())
                {
                    double xMin = bndBox.GetXMin();
                    double yMin = bndBox.GetYMin();
                    double zMin = bndBox.GetZMin();
                    double xMax = bndBox.GetXMax();
                    double yMax = bndBox.GetYMax();
                    double zMax = bndBox.GetZMax();
                    GC.KeepAlive(bndBox);
                    GC.KeepAlive(shape);
                    if (double.IsFinite(xMin) && double.IsFinite(yMin) && double.IsFinite(zMin) &&
                        double.IsFinite(xMax) && double.IsFinite(yMax) && double.IsFinite(zMax))
                    {
                        double dx = xMax - xMin, dy = yMax - yMin, dz = zMax - zMin;
                        double diag = Math.Sqrt(dx * dx + dy * dy + dz * dz);
                        if (double.IsFinite(diag) && diag > 1e-6)
                            return diag;
                    }
                }
                else
                {
                    GC.KeepAlive(bndBox);
                }

                var vertMap = new TopTools_IndexedMapOfShape();
                TopExp.MapShapes(shape, TopAbs_ShapeEnum.TopAbs_VERTEX, vertMap);
                int count = vertMap.Extent();
                if (count == 0) return 1.0;

                double minX = double.MaxValue, minY = double.MaxValue, minZ = double.MaxValue;
                double maxX = double.MinValue, maxY = double.MinValue, maxZ = double.MinValue;
                bool any = false;
                for (int i = 1; i <= count; i++)
                {
                    var p = BRep_Tool.Pnt(TopoDS.Vertex(vertMap.FindKey(i)));
                    double x = p.X(), y = p.Y(), z = p.Z();
                    if (!double.IsFinite(x) || !double.IsFinite(y) || !double.IsFinite(z)) continue;
                    any = true;
                    if (x < minX) minX = x;
                    if (y < minY) minY = y;
                    if (z < minZ) minZ = z;
                    if (x > maxX) maxX = x;
                    if (y > maxY) maxY = y;
                    if (z > maxZ) maxZ = z;
                }
                GC.KeepAlive(vertMap);
                GC.KeepAlive(shape);
                if (!any) return 1.0;
                double vdx = maxX - minX, vdy = maxY - minY, vdz = maxZ - minZ;
                double vdiag = Math.Sqrt(vdx * vdx + vdy * vdy + vdz * vdz);
                return double.IsFinite(vdiag) && vdiag > 1e-6 ? vdiag : 1.0;
            }
            catch
            {
                return 1.0;
            }
        }
    }

    /// <summary>
    /// Samples 5 interior points (<c>1/6 .. 5/6</c>) along shared edge <paramref name="edge"/> and
    /// computes the min and max oriented surface-normal dihedral angle in degrees between
    /// <paramref name="f1"/> and <paramref name="f2"/>.
    /// </summary>
    internal static bool TryMeasureEdgeDihedralDeg(
        TopoDS_Edge edge,
        TopoDS_Face f1,
        TopoDS_Face f2,
        out double maxDeg,
        out double minDeg)
    {
        return TryMeasureEdgeContinuity(edge, f1, f2, shapeDiag: 1.0, out maxDeg, out minDeg, out _, out _, measureG2: false);
    }

    private static bool TryMeasureEdgeContinuity(
        TopoDS_Edge edge,
        TopoDS_Face f1,
        TopoDS_Face f2,
        double shapeDiag,
        out double maxDeg,
        out double minDeg,
        out double g2MeanJump,
        out bool hasG2,
        bool measureG2 = true)
    {
        maxDeg = 0.0;
        minDeg = double.MaxValue;
        g2MeanJump = 0.0;
        hasG2 = false;

        try
        {
            var s1 = new BRepAdaptor_Surface(f1, true);
            var s2 = new BRepAdaptor_Surface(f2, true);
            var c1 = new BRepAdaptor_Curve2d(edge, f1);
            var c2 = new BRepAdaptor_Curve2d(edge, f2);

            double t1First = c1.FirstParameter(), t1Last = c1.LastParameter();
            double t2First = c2.FirstParameter(), t2Last = c2.LastParameter();
            if (!double.IsFinite(t1First) || !double.IsFinite(t1Last) || Math.Abs(t1Last - t1First) < 1e-12)
                return false;
            if (!double.IsFinite(t2First) || !double.IsFinite(t2Last) || Math.Abs(t2Last - t2First) < 1e-12)
                return false;

            // Detect whether pcurve 2 runs opposite in parameter to pcurve 1
            bool flip2 = false;
            {
                var uv1q = c1.Value(t1First + 0.25 * (t1Last - t1First));
                var p1 = Vec3.From(s1.Value(uv1q.X(), uv1q.Y()));
                var uv2a = c2.Value(t2First + 0.25 * (t2Last - t2First));
                var uv2b = c2.Value(t2First + 0.75 * (t2Last - t2First));
                double dSame = (p1 - Vec3.From(s2.Value(uv2a.X(), uv2a.Y()))).Length;
                double dFlip = (p1 - Vec3.From(s2.Value(uv2b.X(), uv2b.Y()))).Length;
                if (dFlip < dSame * 0.5) flip2 = true;
            }

            bool rev1 = f1.Orientation() == TopAbs_Orientation.TopAbs_REVERSED;
            bool rev2 = f2.Orientation() == TopAbs_Orientation.TopAbs_REVERSED;

            GeomLProp_SLProps? props1 = null;
            GeomLProp_SLProps? props2 = null;
            if (measureG2)
            {
                try
                {
                    var gs1 = BRep_Tool.Surface(f1);
                    var gs2 = BRep_Tool.Surface(f2);
                    if (gs1 is not null && gs2 is not null)
                    {
                        props1 = new GeomLProp_SLProps(gs1, 2, 1e-6);
                        props2 = new GeomLProp_SLProps(gs2, 2, 1e-6);
                    }
                }
                catch
                {
                    props1 = null;
                    props2 = null;
                }
            }

            int validSamples = 0;
            double g2JumpSum = 0.0;
            int g2ValidCount = 0;
            for (int k = 1; k <= 5; k++)
            {
                double frac = k / 6.0;
                double t1 = t1First + frac * (t1Last - t1First);
                double frac2 = flip2 ? (1.0 - frac) : frac;
                double t2 = t2First + frac2 * (t2Last - t2First);

                var uv1 = c1.Value(t1);
                var uv2 = c2.Value(t2);

                var pt1 = new gp_Pnt();
                var du1 = new gp_Vec();
                var dv1 = new gp_Vec();
                s1.D1(uv1.X(), uv1.Y(), ref pt1, ref du1, ref dv1);
                var n1 = Vec3.Cross(new Vec3(du1.X(), du1.Y(), du1.Z()), new Vec3(dv1.X(), dv1.Y(), dv1.Z()));
                if (n1.Length < 1e-12) continue;
                n1 = n1.Normalized();
                if (rev1) n1 = -n1;

                var pt2 = new gp_Pnt();
                var du2 = new gp_Vec();
                var dv2 = new gp_Vec();
                s2.D1(uv2.X(), uv2.Y(), ref pt2, ref du2, ref dv2);
                var n2 = Vec3.Cross(new Vec3(du2.X(), du2.Y(), du2.Z()), new Vec3(dv2.X(), dv2.Y(), dv2.Z()));
                if (n2.Length < 1e-12) continue;
                n2 = n2.Normalized();
                if (rev2) n2 = -n2;

                double dot = Math.Clamp(Vec3.Dot(n1, n2), -1.0, 1.0);
                double deg = Math.Acos(dot) * (180.0 / Math.PI);
                if (!double.IsFinite(deg)) continue;

                if (deg > maxDeg) maxDeg = deg;
                if (deg < minDeg) minDeg = deg;
                validSamples++;

                if (props1 is not null && props2 is not null)
                {
                    try
                    {
                        props1.SetParameters(uv1.X(), uv1.Y());
                        props2.SetParameters(uv2.X(), uv2.Y());
                        if (props1.IsCurvatureDefined() && props1.IsNormalDefined() &&
                            props2.IsCurvatureDefined() && props2.IsNormalDefined())
                        {
                            double h1 = props1.MeanCurvature();
                            double h2 = props2.MeanCurvature();
                            var pn1 = props1.Normal();
                            var pn2 = props2.Normal();
                            if (Vec3.Dot(new Vec3(pn1.X(), pn1.Y(), pn1.Z()), n1) < 0.0) h1 = -h1;
                            if (Vec3.Dot(new Vec3(pn2.X(), pn2.Y(), pn2.Z()), n2) < 0.0) h2 = -h2;

                            if (double.IsFinite(h1) && double.IsFinite(h2))
                            {
                                double jump = Math.Abs(h1 - h2) * shapeDiag;
                                if (double.IsFinite(jump) && jump < 1e6)
                                {
                                    g2JumpSum += jump;
                                    g2ValidCount++;
                                }
                            }
                        }
                    }
                    catch
                    {
                        // Skip degenerate curvature samples safely
                    }
                }
            }

            if (g2ValidCount > 0)
            {
                g2MeanJump = g2JumpSum / g2ValidCount;
                hasG2 = true;
            }

            return validSamples > 0;
        }
        catch
        {
            return false;
        }
    }

    private static double Percentile(List<double> sorted, double q)
    {
        int n = sorted.Count;
        if (n == 0) return 0.0;
        if (n == 1) return sorted[0];
        double pos = Math.Clamp(q, 0.0, 1.0) * (n - 1);
        int lo = (int)Math.Floor(pos);
        int hi = Math.Min(n - 1, lo + 1);
        double frac = pos - lo;
        return sorted[lo] * (1.0 - frac) + sorted[hi] * frac;
    }
}
