using System.Globalization;
using System.Text;
using Meshsmith.Core.Geometry;

namespace Meshsmith.Core.Export;

/// <summary>
/// Summary of post-export ISO 10303-21 STEP text fixes applied by <see cref="StepTextMender"/>.
/// </summary>
public sealed record StepMendResult(
    string Text,
    int TorusLoopsFixed,
    int BSplineEndpointsSnapped,
    int MicroConicsStraightened)
{
    public bool Changed =>
        TorusLoopsFixed > 0 || BSplineEndpointsSnapped > 0 || MicroConicsStraightened > 0;
}

/// <summary>
/// Clean-room post-export ISO 10303-21 (Part 21) STEP text mender that fixes three known
/// cross-CAD STEP interoperability issues emitted by Open CASCADE while remaining an exact
/// byte-for-byte no-op whenever none of the three issues are present:
/// <list type="number">
/// <item>Left-handed <c>TOROIDAL_SURFACE</c> <c>ADVANCED_FACE</c> boundary loop orientation mismatch
/// (for SolidWorks and Onshape compatibility).</item>
/// <item>Clamped 3D <c>B_SPLINE_CURVE</c> endpoint drift from its <c>VERTEX_POINT</c> coordinates
/// in <c>(1e-7, 1e-2]</c> mm.</item>
/// <item>Micro-conic (<c>HYPERBOLA</c>/<c>PARABOLA</c>) edges shorter than <c>1e-3</c> mm with
/// chord deviation under <c>1e-6</c> mm straightened to <c>LINE</c> (for Fusion 360 compatibility).</item>
/// </list>
/// </summary>
public static class StepTextMender
{
    private const double MinSnapDistMm = 1e-7;
    private const double MaxSnapDistMm = 1e-2;
    private const double MicroConicMaxLengthMm = 1e-3;
    private const double MicroConicMaxChordDevMm = 1e-6;
    private const double MicroConicEndpointFitTolMm = 1e-5;
    private const double MinValidTorusAreaUv = 1e-4;

    private sealed class StepEntity
    {
        public required int Id { get; init; }
        public required int Start { get; init; }
        public required int End { get; init; } // exclusive (just after ';')
        public required string RawBody { get; init; }
        public required bool IsComplex { get; init; }
        public string? TypeName { get; init; }
        public string? RawArgs { get; init; }
        public List<(string TypeName, string RawArgs)>? SubEntities { get; init; }
    }

    private readonly record struct Placement3d(Vec3 Origin, Vec3 X, Vec3 Y, Vec3 Z);

    private readonly record struct BSplineData(
        int Degree,
        List<int> ControlPointIds,
        bool IsClosed,
        List<int> KnotMults,
        List<double> Knots,
        List<double>? Weights);

    /// <summary>
    /// Reads a written STEP file from disk, applies <see cref="Mend(string)"/>, and writes back
    /// ONLY when at least one mend was applied.
    /// </summary>
    public static StepMendResult MendFile(string path)
    {
        string original = File.ReadAllText(path, Encoding.UTF8);
        var result = Mend(original);
        if (result.Changed)
            File.WriteAllText(path, result.Text, new UTF8Encoding(encoderShouldEmitUTF8Identifier: false));
        return result;
    }

    /// <summary>
    /// Applies all three surgical STEP text menders in a single pass. Returns the original string
    /// reference untouched when no entity requires mending.
    /// </summary>
    public static StepMendResult Mend(string stepText)
    {
        ArgumentNullException.ThrowIfNull(stepText);
        if (stepText.Length == 0)
            return new StepMendResult(stepText, 0, 0, 0);

        if (!TryLocateDataSection(stepText, out int dataStart, out int endSecStart))
            return new StepMendResult(stepText, 0, 0, 0);

        var entities = ParseDataEntities(stepText, dataStart, endSecStart, out int maxId, out var refCounts);
        if (entities.Count == 0)
            return new StepMendResult(stepText, 0, 0, 0);

        var replacements = new Dictionary<int, string>();
        var appended = new List<string>();

        int torusFixed = MendLeftHandedTorusLoops(entities, refCounts, replacements);
        int bsplinesSnapped = MendBSplineCurveEndpoints(entities, refCounts, replacements, appended, ref maxId);
        int conicsStraightened = MendMicroConics(entities, refCounts, replacements, appended, ref maxId);

        if (replacements.Count == 0 && appended.Count == 0)
            return new StepMendResult(stepText, 0, 0, 0);

        string mended = ApplyEdits(stepText, entities, endSecStart, replacements, appended);
        return new StepMendResult(mended, torusFixed, bsplinesSnapped, conicsStraightened);
    }

    // =========================================================================
    // Mender (a): Left-handed TOROIDAL_SURFACE ADVANCED_FACE loop orientation
    // =========================================================================

    private static int MendLeftHandedTorusLoops(
        Dictionary<int, StepEntity> entities,
        Dictionary<int, int> refCounts,
        Dictionary<int, string> replacements)
    {
        int fixedCount = 0;

        foreach (var entity in entities.Values)
        {
            if (entity.IsComplex || entity.TypeName != "ADVANCED_FACE") continue;

            var args = SplitTopLevelArgs(entity.RawArgs!);
            if (args.Count < 4) continue;
            if (!TryParseEntityRef(args[2], out int surfId)) continue;
            if (!TryParseStepBool(args[3], out bool faceSameSense)) continue;

            if (!entities.TryGetValue(surfId, out var surfEnt) || surfEnt.IsComplex || surfEnt.TypeName != "TOROIDAL_SURFACE")
                continue;

            var surfArgs = SplitTopLevelArgs(surfEnt.RawArgs!);
            if (surfArgs.Count < 4) continue;
            if (!TryParseEntityRef(surfArgs[1], out int ax2Id)) continue;
            if (!TryParseDouble(surfArgs[2], out double majorR) || !TryParseDouble(surfArgs[3], out double minorR))
                continue;
            if (majorR <= minorR || minorR <= 1e-12) continue;

            if (!TryReadPlacement3d(entities, ax2Id, out var frame))
                continue;

            var boundIds = ParseRefList(args[1]);
            if (boundIds.Count == 0) continue;

            var boundInfos = new List<(int BoundId, bool IsOuter, bool Sense, bool IsClosedUv, double AreaUv, double NetDu, double MeanV)>(boundIds.Count);
            bool allBoundsEvaluated = true;

            foreach (int boundId in boundIds)
            {
                if (!entities.TryGetValue(boundId, out var boundEnt) || boundEnt.IsComplex)
                {
                    allBoundsEvaluated = false;
                    break;
                }
                bool isOuter = boundEnt.TypeName == "FACE_OUTER_BOUND";
                if (!isOuter && boundEnt.TypeName != "FACE_BOUND")
                {
                    allBoundsEvaluated = false;
                    break;
                }

                var bArgs = SplitTopLevelArgs(boundEnt.RawArgs!);
                if (bArgs.Count < 3 || !TryParseEntityRef(bArgs[1], out int loopId) || !TryParseStepBool(bArgs[2], out bool boundSense))
                {
                    allBoundsEvaluated = false;
                    break;
                }

                if (!TrySampleEdgeLoopPoints(entities, loopId, out var pts3d) || pts3d.Count < 3)
                {
                    allBoundsEvaluated = false;
                    break;
                }

                if (!TryProjectAndUnwrapOnTorus(pts3d, frame, majorR, minorR, boundSense,
                        out bool isClosedUv, out double areaUv, out double netDu, out double meanV))
                {
                    allBoundsEvaluated = false;
                    break;
                }

                boundInfos.Add((boundId, isOuter, boundSense, isClosedUv, areaUv, netDu, meanV));
            }

            if (!allBoundsEvaluated || boundInfos.Count == 0) continue;

            bool shouldFlipBounds = false;

            // Case 1: Face with contractible (closed in UV) outer bound (standard fillet patches & half-period torus faces).
            int outerIdx = -1;
            double bestAbsArea = -1.0;
            for (int i = 0; i < boundInfos.Count; i++)
            {
                if (!boundInfos[i].IsClosedUv) continue;
                if (boundInfos[i].IsOuter)
                {
                    outerIdx = i;
                    break;
                }
                double absA = Math.Abs(boundInfos[i].AreaUv);
                if (absA > bestAbsArea)
                {
                    bestAbsArea = absA;
                    outerIdx = i;
                }
            }

            if (outerIdx >= 0)
            {
                double outerArea = boundInfos[outerIdx].AreaUv;
                if (Math.Abs(outerArea) >= MinValidTorusAreaUv)
                {
                    // On a right-handed STEP TOROIDAL_SURFACE, dP/du x dP/dv points outward (+N_nat).
                    // ISO 10303-42 requires outer loops to run CCW around N_face:
                    //   same_sense == .T. => outerArea > 0
                    //   same_sense == .F. => outerArea < 0
                    if ((faceSameSense && outerArea < 0.0) || (!faceSameSense && outerArea > 0.0))
                        shouldFlipBounds = true;
                }
            }
            else if (boundInfos.Count == 2 && !boundInfos[0].IsClosedUv && !boundInfos[1].IsClosedUv)
            {
                // Case 2: Pair of full-revolution wrapping bounds around U at two distinct V latitudes.
                var b0 = boundInfos[0];
                var b1 = boundInfos[1];
                if (Math.Abs(b0.NetDu) > Math.PI && Math.Abs(b1.NetDu) > Math.PI && Math.Abs(b0.MeanV - b1.MeanV) > 1e-4)
                {
                    var bot = b0.MeanV < b1.MeanV ? b0 : b1;
                    var top = b0.MeanV < b1.MeanV ? b1 : b0;
                    // For same_sense == .T., lower-v runs +U and upper-v runs -U; opposite for .F.
                    bool expectedBotPos = faceSameSense;
                    bool actualBotPos = bot.NetDu > 0;
                    bool actualTopNeg = top.NetDu < 0;
                    if (actualBotPos == actualTopNeg && actualBotPos != expectedBotPos)
                        shouldFlipBounds = true;
                }
            }

            if (!shouldFlipBounds) continue;

            // Only flip FACE_BOUND / FACE_OUTER_BOUND entities exclusively owned by this ADVANCED_FACE.
            bool canFlipAll = true;
            foreach (var bi in boundInfos)
            {
                if (refCounts.GetValueOrDefault(bi.BoundId) != 1 || replacements.ContainsKey(bi.BoundId))
                {
                    canFlipAll = false;
                    break;
                }
            }
            if (!canFlipAll) continue;

            foreach (var bi in boundInfos)
            {
                var boundEnt = entities[bi.BoundId];
                var bArgs = SplitTopLevelArgs(boundEnt.RawArgs!);
                string flippedBool = bi.Sense ? ".F." : ".T.";
                replacements[bi.BoundId] = $"#{bi.BoundId} = {boundEnt.TypeName}({bArgs[0]},{bArgs[1]},{flippedBool});";
            }
            fixedCount++;
        }

        return fixedCount;
    }

    private static bool TryProjectAndUnwrapOnTorus(
        List<Vec3> pts3d,
        Placement3d frame,
        double majorR,
        double minorR,
        bool boundSense,
        out bool isClosedUv,
        out double areaUv,
        out double netDu,
        out double meanV)
    {
        isClosedUv = false;
        areaUv = 0.0;
        netDu = 0.0;
        meanV = 0.0;

        int n = pts3d.Count;
        if (n < 3) return false;

        double surfTol = Math.Max(1e-2, 0.05 * minorR);
        var uv = new (double U, double V)[n];
        for (int i = 0; i < n; i++)
        {
            var d = pts3d[i] - frame.Origin;
            double px = Vec3.Dot(d, frame.X);
            double py = Vec3.Dot(d, frame.Y);
            double pz = Vec3.Dot(d, frame.Z);
            double rho = Math.Sqrt(px * px + py * py);
            double tubeDist = Math.Sqrt((rho - majorR) * (rho - majorR) + pz * pz);
            if (Math.Abs(tubeDist - minorR) > surfTol)
                return false;

            double u = Math.Atan2(py, px);
            double v = Math.Atan2(pz, rho - majorR);
            uv[i] = (u, v);
        }

        if (!boundSense)
            Array.Reverse(uv);

        const double TwoPi = 2.0 * Math.PI;
        for (int i = 1; i < n; i++)
        {
            double du = uv[i].U - uv[i - 1].U;
            while (du > Math.PI) { uv[i] = (uv[i].U - TwoPi, uv[i].V); du -= TwoPi; }
            while (du < -Math.PI) { uv[i] = (uv[i].U + TwoPi, uv[i].V); du += TwoPi; }

            double dv = uv[i].V - uv[i - 1].V;
            while (dv > Math.PI) { uv[i] = (uv[i].U, uv[i].V - TwoPi); dv -= TwoPi; }
            while (dv < -Math.PI) { uv[i] = (uv[i].U, uv[i].V + TwoPi); dv += TwoPi; }
        }

        netDu = uv[^1].U - uv[0].U;
        double netDv = uv[^1].V - uv[0].V;
        isClosedUv = Math.Abs(netDu) < Math.PI && Math.Abs(netDv) < Math.PI;

        double sumV = 0.0;
        for (int i = 0; i < n - 1; i++) sumV += uv[i].V;
        meanV = sumV / Math.Max(1, n - 1);

        if (isClosedUv)
        {
            double area2 = 0.0;
            for (int i = 0; i < n - 1; i++)
                area2 += uv[i].U * uv[i + 1].V - uv[i + 1].U * uv[i].V;
            areaUv = 0.5 * area2;
        }
        return true;
    }

    private static bool TrySampleEdgeLoopPoints(
        Dictionary<int, StepEntity> entities,
        int loopId,
        out List<Vec3> loopPoints)
    {
        loopPoints = new List<Vec3>();
        if (!entities.TryGetValue(loopId, out var loopEnt) || loopEnt.IsComplex || loopEnt.TypeName != "EDGE_LOOP")
            return false;

        var lArgs = SplitTopLevelArgs(loopEnt.RawArgs!);
        if (lArgs.Count < 2) return false;
        var orientedEdgeIds = ParseRefList(lArgs[1]);
        if (orientedEdgeIds.Count == 0) return false;

        foreach (int oeId in orientedEdgeIds)
        {
            if (!entities.TryGetValue(oeId, out var oeEnt) || oeEnt.IsComplex || oeEnt.TypeName != "ORIENTED_EDGE")
                return false;
            var oeArgs = SplitTopLevelArgs(oeEnt.RawArgs!);
            if (oeArgs.Count < 5 || !TryParseEntityRef(oeArgs[3], out int ecId) || !TryParseStepBool(oeArgs[4], out bool oeSense))
                return false;

            if (!entities.TryGetValue(ecId, out var ecEnt) || ecEnt.IsComplex || ecEnt.TypeName != "EDGE_CURVE")
                return false;
            var ecArgs = SplitTopLevelArgs(ecEnt.RawArgs!);
            if (ecArgs.Count < 5 ||
                !TryParseEntityRef(ecArgs[1], out int vStartId) ||
                !TryParseEntityRef(ecArgs[2], out int vEndId) ||
                !TryParseEntityRef(ecArgs[3], out int geomId) ||
                !TryParseStepBool(ecArgs[4], out bool ecSameSense))
                return false;

            if (!TryReadVertexPoint(entities, vStartId, out var vStart, out _) ||
                !TryReadVertexPoint(entities, vEndId, out var vEnd, out _))
                return false;

            int curve3dId = UnwrapCurve3dId(entities, geomId);
            Vec3 pFrom = oeSense ? vStart : vEnd;
            Vec3 pTo = oeSense ? vEnd : vStart;
            bool curveForward = oeSense == ecSameSense;

            if (!TrySampleCurve3d(entities, curve3dId, pFrom, pTo, curveForward, out var segPts) || segPts.Count < 2)
                return false;

            for (int i = 0; i < segPts.Count; i++)
            {
                if (loopPoints.Count > 0 && i == 0 && (loopPoints[^1] - segPts[0]).Length < 1e-7)
                    continue;
                loopPoints.Add(segPts[i]);
            }
        }

        // Ensure closing point is present for unwrap & area calculation.
        if (loopPoints.Count >= 3 && (loopPoints[^1] - loopPoints[0]).Length > 1e-7)
            loopPoints.Add(loopPoints[0]);

        return loopPoints.Count >= 4;
    }

    private static bool TrySampleCurve3d(
        Dictionary<int, StepEntity> entities,
        int curveId,
        Vec3 pFrom,
        Vec3 pTo,
        bool curveForward,
        out List<Vec3> pts)
    {
        pts = new List<Vec3>();
        if (!entities.TryGetValue(curveId, out var curveEnt))
            return false;

        if (!curveEnt.IsComplex && curveEnt.TypeName == "LINE")
        {
            const int Steps = 4;
            for (int i = 0; i <= Steps; i++)
            {
                double t = (double)i / Steps;
                pts.Add(pFrom + (pTo - pFrom) * t);
            }
            return true;
        }

        if (!curveEnt.IsComplex && (curveEnt.TypeName == "CIRCLE" || curveEnt.TypeName == "ELLIPSE"))
        {
            var args = SplitTopLevelArgs(curveEnt.RawArgs!);
            bool isCircle = curveEnt.TypeName == "CIRCLE";
            if (isCircle && args.Count < 3) return false;
            if (!isCircle && args.Count < 4) return false;
            if (!TryParseEntityRef(args[1], out int ax2Id)) return false;
            if (!TryReadPlacement3d(entities, ax2Id, out var frame)) return false;

            double r1, r2;
            if (isCircle)
            {
                if (!TryParseDouble(args[2], out r1) || r1 <= 1e-12) return false;
                r2 = r1;
            }
            else
            {
                if (!TryParseDouble(args[2], out r1) || !TryParseDouble(args[3], out r2) || r1 <= 1e-12 || r2 <= 1e-12)
                    return false;
            }

            double AngleOf(Vec3 p)
            {
                var d = p - frame.Origin;
                return Math.Atan2(Vec3.Dot(d, frame.Y) / r2, Vec3.Dot(d, frame.X) / r1);
            }

            double a0 = AngleOf(pFrom);
            double a1 = AngleOf(pTo);
            bool isFullClosed = (pTo - pFrom).Length < 1e-6;
            double sweep;
            if (isFullClosed)
            {
                sweep = curveForward ? 2.0 * Math.PI : -2.0 * Math.PI;
            }
            else if (curveForward)
            {
                sweep = a1 - a0;
                while (sweep <= 1e-9) sweep += 2.0 * Math.PI;
            }
            else
            {
                sweep = a1 - a0;
                while (sweep >= -1e-9) sweep -= 2.0 * Math.PI;
            }

            int steps = Math.Max(8, (int)Math.Ceiling(Math.Abs(sweep) / (Math.PI / 8.0)));
            for (int i = 0; i <= steps; i++)
            {
                double ang = a0 + sweep * i / steps;
                pts.Add(frame.Origin + frame.X * (r1 * Math.Cos(ang)) + frame.Y * (r2 * Math.Sin(ang)));
            }
            return true;
        }

        if (TryParseBSplineCurve(entities, curveEnt, out var bs) && bs.ControlPointIds.Count >= 2)
        {
            var cps = new Vec3[bs.ControlPointIds.Count];
            for (int i = 0; i < cps.Length; i++)
            {
                if (!TryReadCartesianPoint3d(entities, bs.ControlPointIds[i], out cps[i]))
                    return false;
            }

            var flatKnots = BuildFlatKnotVector(bs.KnotMults, bs.Knots);
            if (flatKnots.Length != cps.Length + bs.Degree + 1)
                return false;

            double tMin = flatKnots[bs.Degree];
            double tMax = flatKnots[cps.Length];
            if (tMax <= tMin) return false;

            const int Steps = 12;
            for (int i = 0; i <= Steps; i++)
            {
                double frac = (double)i / Steps;
                double t = curveForward ? tMin + frac * (tMax - tMin) : tMax - frac * (tMax - tMin);
                pts.Add(EvalBSpline3d(cps, bs.Weights, flatKnots, bs.Degree, t));
            }
            return true;
        }

        return false;
    }

    // =========================================================================
    // Mender (b): Clamped B_SPLINE_CURVE endpoint snapping to VERTEX_POINT
    // =========================================================================

    private static int MendBSplineCurveEndpoints(
        Dictionary<int, StepEntity> entities,
        Dictionary<int, int> refCounts,
        Dictionary<int, string> replacements,
        List<string> appended,
        ref int maxId)
    {
        // Count how many EDGE_CURVE entities reference each underlying 3D curve so we never mutate shared curves.
        var curve3dEdgeUses = new Dictionary<int, int>();
        foreach (var ent in entities.Values)
        {
            if (ent.IsComplex || ent.TypeName != "EDGE_CURVE") continue;
            var args = SplitTopLevelArgs(ent.RawArgs!);
            if (args.Count < 5 || !TryParseEntityRef(args[3], out int geomId)) continue;
            int c3d = UnwrapCurve3dId(entities, geomId);
            curve3dEdgeUses[c3d] = curve3dEdgeUses.GetValueOrDefault(c3d) + 1;
        }

        int snapped = 0;
        var curveCpRewrites = new Dictionary<int, (int? NewFirstCpId, int? NewLastCpId)>();

        foreach (var ent in entities.Values)
        {
            if (ent.IsComplex || ent.TypeName != "EDGE_CURVE") continue;
            var args = SplitTopLevelArgs(ent.RawArgs!);
            if (args.Count < 5 ||
                !TryParseEntityRef(args[1], out int vStartId) ||
                !TryParseEntityRef(args[2], out int vEndId) ||
                !TryParseEntityRef(args[3], out int geomId) ||
                !TryParseStepBool(args[4], out bool sameSense))
                continue;

            int curve3dId = UnwrapCurve3dId(entities, geomId);
            if (curve3dEdgeUses.GetValueOrDefault(curve3dId) != 1) continue;
            if (!entities.TryGetValue(curve3dId, out var curveEnt)) continue;
            if (!TryParseBSplineCurve(entities, curveEnt, out var bs)) continue;

            // Only snap open, clamped B-splines (end knot multiplicities >= degree + 1).
            if (bs.IsClosed || bs.ControlPointIds.Count < 2 || bs.KnotMults.Count < 2) continue;
            if (bs.KnotMults[0] < bs.Degree + 1 || bs.KnotMults[^1] < bs.Degree + 1) continue;

            if (!TryReadVertexPoint(entities, vStartId, out var vStart, out _) ||
                !TryReadVertexPoint(entities, vEndId, out var vEnd, out _))
                continue;

            int firstCpId = bs.ControlPointIds[0];
            int lastCpId = bs.ControlPointIds[^1];
            if (!TryReadCartesianPoint3d(entities, firstCpId, out var cpFirst) ||
                !TryReadCartesianPoint3d(entities, lastCpId, out var cpLast))
                continue;

            var targetFirst = sameSense ? vStart : vEnd;
            var targetLast = sameSense ? vEnd : vStart;

            double dFirst = (cpFirst - targetFirst).Length;
            double dLast = (cpLast - targetLast).Length;

            // If either endpoint lies beyond MaxSnapDistMm, this curve may be trimmed/partial: skip safely.
            if (dFirst > MaxSnapDistMm || dLast > MaxSnapDistMm) continue;

            bool snapFirst = dFirst > MinSnapDistMm && dFirst <= MaxSnapDistMm;
            bool snapLast = dLast > MinSnapDistMm && dLast <= MaxSnapDistMm;
            if (!snapFirst && !snapLast) continue;

            // Guard against a closed control-point reference where first == last with distinct target vertices.
            bool sameCpEntity = firstCpId == lastCpId;
            int? newFirstId = null;
            int? newLastId = null;

            if (snapFirst)
            {
                if (!sameCpEntity && refCounts.GetValueOrDefault(firstCpId) == 1 && !replacements.ContainsKey(firstCpId))
                {
                    replacements[firstCpId] = FormatCartesianPointEntity(firstCpId, targetFirst);
                }
                else
                {
                    int freshId = ++maxId;
                    appended.Add(FormatCartesianPointEntity(freshId, targetFirst));
                    newFirstId = freshId;
                }
                snapped++;
            }

            if (snapLast)
            {
                if (!sameCpEntity && refCounts.GetValueOrDefault(lastCpId) == 1 && !replacements.ContainsKey(lastCpId))
                {
                    replacements[lastCpId] = FormatCartesianPointEntity(lastCpId, targetLast);
                }
                else
                {
                    int freshId = ++maxId;
                    appended.Add(FormatCartesianPointEntity(freshId, targetLast));
                    newLastId = freshId;
                }
                snapped++;
            }

            if (newFirstId.HasValue || newLastId.HasValue)
                curveCpRewrites[curve3dId] = (newFirstId, newLastId);
        }

        foreach (var (curveId, (newFirstId, newLastId)) in curveCpRewrites)
        {
            var curveEnt = entities[curveId];
            if (TryRewriteBSplineEndControlPoints(curveEnt, newFirstId, newLastId, out string rewritten))
                replacements[curveId] = rewritten;
        }

        return snapped;
    }

    // =========================================================================
    // Mender (c): Micro-conic (HYPERBOLA / PARABOLA) straightening to LINE
    // =========================================================================

    private static int MendMicroConics(
        Dictionary<int, StepEntity> entities,
        Dictionary<int, int> refCounts,
        Dictionary<int, string> replacements,
        List<string> appended,
        ref int maxId)
    {
        var curve3dEdgeUses = new Dictionary<int, int>();
        foreach (var ent in entities.Values)
        {
            if (ent.IsComplex || ent.TypeName != "EDGE_CURVE") continue;
            var args = SplitTopLevelArgs(ent.RawArgs!);
            if (args.Count < 5 || !TryParseEntityRef(args[3], out int geomId)) continue;
            int c3d = UnwrapCurve3dId(entities, geomId);
            curve3dEdgeUses[c3d] = curve3dEdgeUses.GetValueOrDefault(c3d) + 1;
        }

        int straightened = 0;

        foreach (var ent in entities.Values)
        {
            if (ent.IsComplex || ent.TypeName != "EDGE_CURVE") continue;
            var args = SplitTopLevelArgs(ent.RawArgs!);
            if (args.Count < 5 ||
                !TryParseEntityRef(args[1], out int vStartId) ||
                !TryParseEntityRef(args[2], out int vEndId) ||
                !TryParseEntityRef(args[3], out int geomId) ||
                !TryParseStepBool(args[4], out bool sameSense))
                continue;

            int curve3dId = UnwrapCurve3dId(entities, geomId);
            if (curve3dEdgeUses.GetValueOrDefault(curve3dId) != 1) continue;
            if (replacements.ContainsKey(curve3dId)) continue;
            if (!entities.TryGetValue(curve3dId, out var curveEnt) || curveEnt.IsComplex) continue;
            if (curveEnt.TypeName != "HYPERBOLA" && curveEnt.TypeName != "PARABOLA") continue;
            if (refCounts.GetValueOrDefault(curve3dId) != 1) continue;

            if (!TryReadVertexPoint(entities, vStartId, out var pStart, out _) ||
                !TryReadVertexPoint(entities, vEndId, out var pEnd, out _))
                continue;

            var chordVec = pEnd - pStart;
            double chordLen = chordVec.Length;
            if (chordLen <= 1e-12 || chordLen >= MicroConicMaxLengthMm) continue;

            if (!TryMeasureMicroConicChordDeviation(entities, curveEnt, pStart, pEnd, out double maxChordDev))
                continue;

            if (maxChordDev >= MicroConicMaxChordDevMm) continue;

            var lineOrigin = sameSense ? pStart : pEnd;
            var lineDir = (sameSense ? chordVec : -chordVec) / chordLen;

            int pntId = ++maxId;
            int dirId = ++maxId;
            int vecId = ++maxId;

            appended.Add(FormatCartesianPointEntity(pntId, lineOrigin));
            appended.Add($"#{dirId} = DIRECTION('',({FormatReal(lineDir.X)},{FormatReal(lineDir.Y)},{FormatReal(lineDir.Z)}));");
            appended.Add($"#{vecId} = VECTOR('',#{dirId},1.);");
            replacements[curve3dId] = $"#{curve3dId} = LINE('',#{pntId},#{vecId});";
            straightened++;
        }

        return straightened;
    }

    private static bool TryMeasureMicroConicChordDeviation(
        Dictionary<int, StepEntity> entities,
        StepEntity conicEnt,
        Vec3 pStart,
        Vec3 pEnd,
        out double maxDev)
    {
        maxDev = double.MaxValue;
        var args = SplitTopLevelArgs(conicEnt.RawArgs!);

        if (conicEnt.TypeName == "HYPERBOLA")
        {
            if (args.Count < 4) return false;
            if (!TryParseEntityRef(args[1], out int ax2Id)) return false;
            if (!TryParseDouble(args[2], out double a) || !TryParseDouble(args[3], out double b)) return false;
            if (a <= 1e-12 || b <= 1e-12) return false;
            if (!TryReadPlacement3d(entities, ax2Id, out var frame)) return false;

            double y0 = Vec3.Dot(pStart - frame.Origin, frame.Y);
            double y1 = Vec3.Dot(pEnd - frame.Origin, frame.Y);
            double t0 = Math.Asinh(y0 / b);
            double t1 = Math.Asinh(y1 / b);

            Vec3 Eval(double t) => frame.Origin + frame.X * (a * Math.Cosh(t)) + frame.Y * (b * Math.Sinh(t));

            if ((Eval(t0) - pStart).Length > MicroConicEndpointFitTolMm ||
                (Eval(t1) - pEnd).Length > MicroConicEndpointFitTolMm)
                return false;

            maxDev = 0.0;
            ReadOnlySpan<double> fracs = [0.25, 0.50, 0.75];
            foreach (double frac in fracs)
            {
                var pt = Eval(t0 + frac * (t1 - t0));
                double dev = PointToLineDistance(pt, pStart, pEnd);
                if (dev > maxDev) maxDev = dev;
            }
            return true;
        }

        if (conicEnt.TypeName == "PARABOLA")
        {
            if (args.Count < 3) return false;
            if (!TryParseEntityRef(args[1], out int ax2Id)) return false;
            if (!TryParseDouble(args[2], out double f) || f <= 1e-12) return false;
            if (!TryReadPlacement3d(entities, ax2Id, out var frame)) return false;

            double u0 = Vec3.Dot(pStart - frame.Origin, frame.Y);
            double u1 = Vec3.Dot(pEnd - frame.Origin, frame.Y);

            Vec3 Eval(double u) => frame.Origin + frame.X * (u * u / (4.0 * f)) + frame.Y * u;

            if ((Eval(u0) - pStart).Length > MicroConicEndpointFitTolMm ||
                (Eval(u1) - pEnd).Length > MicroConicEndpointFitTolMm)
                return false;

            maxDev = 0.0;
            ReadOnlySpan<double> fracs = [0.25, 0.50, 0.75];
            foreach (double frac in fracs)
            {
                var pt = Eval(u0 + frac * (u1 - u0));
                double dev = PointToLineDistance(pt, pStart, pEnd);
                if (dev > maxDev) maxDev = dev;
            }
            return true;
        }

        return false;
    }

    private static double PointToLineDistance(Vec3 p, Vec3 a, Vec3 b)
    {
        var ab = b - a;
        double len = ab.Length;
        if (len < 1e-15) return (p - a).Length;
        return Vec3.Cross(p - a, ab).Length / len;
    }

    // =========================================================================
    // ISO 10303-21 Part 21 Parsing, Evaluation & Rewriting Helpers
    // =========================================================================

    private static bool TryLocateDataSection(string text, out int dataBodyStart, out int endSecStart)
    {
        dataBodyStart = -1;
        endSecStart = -1;

        int i = 0;
        int n = text.Length;
        while (i < n)
        {
            i = SkipTrivia(text, i);
            if (i >= n) break;

            if (MatchKeyword(text, i, "DATA"))
            {
                int after = SkipTrivia(text, i + 4);
                // ISO 10303-21 Edition 3 (AP242) permits optional DATA(...) section parameters before ';'.
                if (after < n && text[after] == '(')
                {
                    int depth = 1;
                    after++;
                    while (after < n && depth > 0)
                    {
                        char ch = text[after];
                        if (ch == '\'') { after = SkipStepString(text, after); continue; }
                        if (ch == '/' && after + 1 < n && text[after + 1] == '*') { after = SkipBlockComment(text, after); continue; }
                        if (ch == '(') depth++;
                        else if (ch == ')') depth--;
                        after++;
                    }
                    after = SkipTrivia(text, after);
                }
                if (after < n && text[after] == ';')
                {
                    dataBodyStart = after + 1;
                    break;
                }
            }

            if (text[i] == '\'') i = SkipStepString(text, i);
            else i++;
        }

        if (dataBodyStart < 0) return false;

        i = dataBodyStart;
        while (i < n)
        {
            i = SkipTrivia(text, i);
            if (i >= n) break;

            if (MatchKeyword(text, i, "ENDSEC"))
            {
                int after = SkipTrivia(text, i + 6);
                if (after < n && text[after] == ';')
                {
                    endSecStart = i;
                    return true;
                }
            }

            if (text[i] == '\'') i = SkipStepString(text, i);
            else i++;
        }

        return false;
    }

    private static Dictionary<int, StepEntity> ParseDataEntities(
        string text, int dataStart, int endSecStart,
        out int maxId, out Dictionary<int, int> refCounts)
    {
        var entities = new Dictionary<int, StepEntity>();
        refCounts = new Dictionary<int, int>();
        maxId = 0;

        int i = dataStart;
        while (i < endSecStart)
        {
            i = SkipTrivia(text, i);
            if (i >= endSecStart) break;

            if (text[i] != '#')
            {
                if (text[i] == '\'') i = SkipStepString(text, i);
                else i++;
                continue;
            }

            int stmtStart = i;
            i++; // skip '#'
            int idStart = i;
            while (i < endSecStart && text[i] >= '0' && text[i] <= '9') i++;
            if (i == idStart || !int.TryParse(text.AsSpan(idStart, i - idStart), NumberStyles.Integer, CultureInfo.InvariantCulture, out int id))
                continue;

            i = SkipTrivia(text, i);
            if (i >= endSecStart || text[i] != '=') continue;
            i++; // skip '='
            int rhsStart = i;

            // Scan to terminating ';' outside strings and comments.
            while (i < endSecStart)
            {
                char ch = text[i];
                if (ch == '\'')
                {
                    i = SkipStepString(text, i);
                    continue;
                }
                if (ch == '/' && i + 1 < endSecStart && text[i + 1] == '*')
                {
                    i = SkipBlockComment(text, i);
                    continue;
                }
                if (ch == ';') break;
                i++;
            }
            if (i >= endSecStart || text[i] != ';') break;

            int rhsEnd = i;
            int stmtEnd = i + 1;
            i = stmtEnd;

            string rawBody = text.Substring(rhsStart, rhsEnd - rhsStart).Trim();
            CountEntityReferences(rawBody, refCounts);
            if (id > maxId) maxId = id;

            if (rawBody.Length >= 2 && rawBody[0] == '(' && rawBody[^1] == ')')
            {
                var subs = ParseComplexSubEntities(rawBody.Substring(1, rawBody.Length - 2));
                entities[id] = new StepEntity
                {
                    Id = id,
                    Start = stmtStart,
                    End = stmtEnd,
                    RawBody = rawBody,
                    IsComplex = true,
                    SubEntities = subs
                };
            }
            else
            {
                int openParen = rawBody.IndexOf('(');
                int closeParen = rawBody.LastIndexOf(')');
                if (openParen > 0 && closeParen > openParen)
                {
                    string typeName = rawBody.Substring(0, openParen).Trim().ToUpperInvariant();
                    string rawArgs = rawBody.Substring(openParen + 1, closeParen - openParen - 1);
                    entities[id] = new StepEntity
                    {
                        Id = id,
                        Start = stmtStart,
                        End = stmtEnd,
                        RawBody = rawBody,
                        IsComplex = false,
                        TypeName = typeName,
                        RawArgs = rawArgs
                    };
                }
            }
        }

        return entities;
    }

    private static List<(string TypeName, string RawArgs)> ParseComplexSubEntities(string inner)
    {
        var subs = new List<(string, string)>();
        int i = 0;
        int n = inner.Length;
        while (i < n)
        {
            i = SkipTrivia(inner, i);
            if (i >= n) break;

            int nameStart = i;
            while (i < n && (char.IsLetterOrDigit(inner[i]) || inner[i] == '_')) i++;
            if (i == nameStart) { i++; continue; }
            string typeName = inner.Substring(nameStart, i - nameStart).ToUpperInvariant();

            i = SkipTrivia(inner, i);
            if (i >= n || inner[i] != '(') continue;
            int argsStart = i + 1;
            int depth = 1;
            i++;
            while (i < n && depth > 0)
            {
                char ch = inner[i];
                if (ch == '\'') { i = SkipStepString(inner, i); continue; }
                if (ch == '/' && i + 1 < n && inner[i + 1] == '*') { i = SkipBlockComment(inner, i); continue; }
                if (ch == '(') depth++;
                else if (ch == ')') depth--;
                i++;
            }
            int argsEnd = i - 1;
            if (depth == 0 && argsEnd >= argsStart)
                subs.Add((typeName, inner.Substring(argsStart, argsEnd - argsStart)));
        }
        return subs;
    }

    private static void CountEntityReferences(string rhs, Dictionary<int, int> refCounts)
    {
        int i = 0;
        int n = rhs.Length;
        while (i < n)
        {
            char ch = rhs[i];
            if (ch == '\'') { i = SkipStepString(rhs, i); continue; }
            if (ch == '/' && i + 1 < n && rhs[i + 1] == '*') { i = SkipBlockComment(rhs, i); continue; }
            if (ch == '#')
            {
                i++;
                int start = i;
                while (i < n && rhs[i] >= '0' && rhs[i] <= '9') i++;
                if (i > start && int.TryParse(rhs.AsSpan(start, i - start), NumberStyles.Integer, CultureInfo.InvariantCulture, out int r))
                    refCounts[r] = refCounts.GetValueOrDefault(r) + 1;
                continue;
            }
            i++;
        }
    }

    private static int UnwrapCurve3dId(Dictionary<int, StepEntity> entities, int geomId)
    {
        if (entities.TryGetValue(geomId, out var geomEnt) && !geomEnt.IsComplex &&
            (geomEnt.TypeName == "SURFACE_CURVE" || geomEnt.TypeName == "SEAM_CURVE" || geomEnt.TypeName == "INTERSECTION_CURVE"))
        {
            var args = SplitTopLevelArgs(geomEnt.RawArgs!);
            if (args.Count >= 2 && TryParseEntityRef(args[1], out int innerId))
                return innerId;
        }
        return geomId;
    }

    private static bool TryReadVertexPoint(Dictionary<int, StepEntity> entities, int vertexId, out Vec3 point, out int cartPointId)
    {
        point = Vec3.Zero;
        cartPointId = -1;
        if (!entities.TryGetValue(vertexId, out var ent) || ent.IsComplex || ent.TypeName != "VERTEX_POINT")
            return false;
        var args = SplitTopLevelArgs(ent.RawArgs!);
        if (args.Count < 2 || !TryParseEntityRef(args[1], out cartPointId))
            return false;
        return TryReadCartesianPoint3d(entities, cartPointId, out point);
    }

    private static bool TryReadCartesianPoint3d(Dictionary<int, StepEntity> entities, int ptId, out Vec3 point)
    {
        point = Vec3.Zero;
        if (!entities.TryGetValue(ptId, out var ent) || ent.IsComplex || ent.TypeName != "CARTESIAN_POINT")
            return false;
        var args = SplitTopLevelArgs(ent.RawArgs!);
        if (args.Count < 2) return false;
        var coords = ParseDoubleList(args[1]);
        if (coords.Count != 3) return false;
        point = new Vec3(coords[0], coords[1], coords[2]);
        return point.IsFinite;
    }

    private static bool TryReadDirection3d(Dictionary<int, StepEntity> entities, int dirId, out Vec3 dir)
    {
        dir = Vec3.Zero;
        if (!entities.TryGetValue(dirId, out var ent) || ent.IsComplex || ent.TypeName != "DIRECTION")
            return false;
        var args = SplitTopLevelArgs(ent.RawArgs!);
        if (args.Count < 2) return false;
        var coords = ParseDoubleList(args[1]);
        if (coords.Count != 3) return false;
        var v = new Vec3(coords[0], coords[1], coords[2]);
        if (!v.IsFinite || v.Length < 1e-12) return false;
        dir = v.Normalized();
        return true;
    }

    private static bool TryReadPlacement3d(Dictionary<int, StepEntity> entities, int ax2Id, out Placement3d frame)
    {
        frame = default;
        if (!entities.TryGetValue(ax2Id, out var ent) || ent.IsComplex || ent.TypeName != "AXIS2_PLACEMENT_3D")
            return false;
        var args = SplitTopLevelArgs(ent.RawArgs!);
        if (args.Count < 4) return false;
        if (!TryParseEntityRef(args[1], out int locId) || !TryReadCartesianPoint3d(entities, locId, out var origin))
            return false;

        Vec3 z = new(0, 0, 1);
        if (args[2] != "$")
        {
            if (!TryParseEntityRef(args[2], out int zId) || !TryReadDirection3d(entities, zId, out z))
                return false;
        }

        Vec3 xRef = Math.Abs(z.X) < 0.9 ? new Vec3(1, 0, 0) : new Vec3(0, 1, 0);
        if (args[3] != "$")
        {
            if (!TryParseEntityRef(args[3], out int xId) || !TryReadDirection3d(entities, xId, out xRef))
                return false;
        }

        var xOrth = xRef - z * Vec3.Dot(xRef, z);
        if (xOrth.Length < 1e-12) return false;
        var x = xOrth.Normalized();
        var y = Vec3.Cross(z, x).Normalized();
        frame = new Placement3d(origin, x, y, z);
        return true;
    }

    private static bool TryParseBSplineCurve(Dictionary<int, StepEntity> entities, StepEntity ent, out BSplineData data)
    {
        data = default;
        if (!ent.IsComplex)
        {
            if (ent.TypeName != "B_SPLINE_CURVE_WITH_KNOTS") return false;
            var args = SplitTopLevelArgs(ent.RawArgs!);
            // (name, degree, (cp...), curve_form, closed_curve, self_intersect, (mults...), (knots...), knot_spec)
            if (args.Count < 9) return false;
            if (!int.TryParse(args[1], NumberStyles.Integer, CultureInfo.InvariantCulture, out int deg) || deg < 1)
                return false;
            var cps = ParseRefList(args[2]);
            if (!TryParseStepBool(args[4], out bool closed)) return false;
            var mults = ParseIntList(args[6]);
            var knots = ParseDoubleList(args[7]);
            if (cps.Count < 2 || mults.Count < 2 || mults.Count != knots.Count) return false;
            data = new BSplineData(deg, cps, closed, mults, knots, null);
            return true;
        }

        if (ent.SubEntities is null) return false;
        (string TypeName, string RawArgs)? baseSub = null;
        (string TypeName, string RawArgs)? knotsSub = null;
        (string TypeName, string RawArgs)? ratSub = null;

        foreach (var sub in ent.SubEntities)
        {
            if (sub.TypeName == "B_SPLINE_CURVE") baseSub = sub;
            else if (sub.TypeName == "B_SPLINE_CURVE_WITH_KNOTS") knotsSub = sub;
            else if (sub.TypeName == "RATIONAL_B_SPLINE_CURVE") ratSub = sub;
        }
        if (baseSub is null || knotsSub is null) return false;

        var bArgs = SplitTopLevelArgs(baseSub.Value.RawArgs);
        // (degree, (cp...), curve_form, closed_curve, self_intersect)
        if (bArgs.Count < 5) return false;
        if (!int.TryParse(bArgs[0], NumberStyles.Integer, CultureInfo.InvariantCulture, out int cDeg) || cDeg < 1)
            return false;
        var cCps = ParseRefList(bArgs[1]);
        if (!TryParseStepBool(bArgs[3], out bool cClosed)) return false;

        var kArgs = SplitTopLevelArgs(knotsSub.Value.RawArgs);
        // ((mults...), (knots...), knot_spec)
        if (kArgs.Count < 3) return false;
        var cMults = ParseIntList(kArgs[0]);
        var cKnots = ParseDoubleList(kArgs[1]);
        if (cCps.Count < 2 || cMults.Count < 2 || cMults.Count != cKnots.Count) return false;

        List<double>? weights = null;
        if (ratSub is not null)
        {
            var rArgs = SplitTopLevelArgs(ratSub.Value.RawArgs);
            if (rArgs.Count >= 1)
            {
                weights = ParseDoubleList(rArgs[0]);
                if (weights.Count != cCps.Count) return false;
            }
        }

        data = new BSplineData(cDeg, cCps, cClosed, cMults, cKnots, weights);
        return true;
    }

    private static bool TryRewriteBSplineEndControlPoints(
        StepEntity ent, int? newFirstCpId, int? newLastCpId, out string rewritten)
    {
        rewritten = "";
        static string FormatRefList(List<int> ids)
        {
            var sb = new StringBuilder(ids.Count * 8 + 2);
            sb.Append('(');
            for (int i = 0; i < ids.Count; i++)
            {
                if (i > 0) sb.Append(',');
                sb.Append('#').Append(ids[i].ToString(CultureInfo.InvariantCulture));
            }
            sb.Append(')');
            return sb.ToString();
        }

        if (!ent.IsComplex && ent.TypeName == "B_SPLINE_CURVE_WITH_KNOTS")
        {
            var args = SplitTopLevelArgs(ent.RawArgs!);
            if (args.Count < 9) return false;
            var cps = ParseRefList(args[2]);
            if (cps.Count < 2) return false;
            if (newFirstCpId.HasValue) cps[0] = newFirstCpId.Value;
            if (newLastCpId.HasValue) cps[^1] = newLastCpId.Value;
            args[2] = FormatRefList(cps);
            rewritten = $"#{ent.Id} = B_SPLINE_CURVE_WITH_KNOTS({string.Join(",", args)});";
            return true;
        }

        if (ent.IsComplex && ent.SubEntities is not null)
        {
            var sb = new StringBuilder();
            sb.Append('#').Append(ent.Id.ToString(CultureInfo.InvariantCulture)).Append(" = ( ");
            bool updated = false;
            foreach (var (typeName, rawArgs) in ent.SubEntities)
            {
                if (typeName == "B_SPLINE_CURVE")
                {
                    var args = SplitTopLevelArgs(rawArgs);
                    if (args.Count < 5) return false;
                    var cps = ParseRefList(args[1]);
                    if (cps.Count < 2) return false;
                    if (newFirstCpId.HasValue) cps[0] = newFirstCpId.Value;
                    if (newLastCpId.HasValue) cps[^1] = newLastCpId.Value;
                    args[1] = FormatRefList(cps);
                    sb.Append("B_SPLINE_CURVE(").Append(string.Join(",", args)).Append(") ");
                    updated = true;
                }
                else
                {
                    sb.Append(typeName).Append('(').Append(rawArgs).Append(") ");
                }
            }
            sb.Append(");");
            if (!updated) return false;
            rewritten = sb.ToString();
            return true;
        }

        return false;
    }

    private static double[] BuildFlatKnotVector(List<int> mults, List<double> knots)
    {
        int total = 0;
        for (int i = 0; i < mults.Count; i++) total += mults[i];
        var flat = new double[total];
        int pos = 0;
        for (int i = 0; i < mults.Count; i++)
            for (int k = 0; k < mults[i]; k++)
                flat[pos++] = knots[i];
        return flat;
    }

    private static Vec3 EvalBSpline3d(Vec3[] cps, List<double>? weights, double[] flatKnots, int degree, double t)
    {
        int n = cps.Length;
        double tMin = flatKnots[degree];
        double tMax = flatKnots[n];
        t = Math.Clamp(t, tMin, tMax);

        int span;
        if (t >= tMax)
        {
            span = n - 1;
        }
        else
        {
            int lo = degree, hi = n;
            span = (lo + hi) / 2;
            while (t < flatKnots[span] || t >= flatKnots[span + 1])
            {
                if (t < flatKnots[span]) hi = span;
                else lo = span;
                span = (lo + hi) / 2;
            }
        }

        var basis = new double[degree + 1];
        var left = new double[degree + 1];
        var right = new double[degree + 1];
        basis[0] = 1.0;
        for (int j = 1; j <= degree; j++)
        {
            left[j] = t - flatKnots[span + 1 - j];
            right[j] = flatKnots[span + j] - t;
            double saved = 0.0;
            for (int r = 0; r < j; r++)
            {
                double denom = right[r + 1] + left[j - r];
                double temp = Math.Abs(denom) > 1e-18 ? basis[r] / denom : 0.0;
                basis[r] = saved + right[r + 1] * temp;
                saved = left[j - r] * temp;
            }
            basis[j] = saved;
        }

        if (weights is null)
        {
            var sum = Vec3.Zero;
            for (int j = 0; j <= degree; j++)
                sum += cps[span - degree + j] * basis[j];
            return sum;
        }
        else
        {
            var num = Vec3.Zero;
            double den = 0.0;
            for (int j = 0; j <= degree; j++)
            {
                int idx = span - degree + j;
                double w = basis[j] * weights[idx];
                num += cps[idx] * w;
                den += w;
            }
            return Math.Abs(den) > 1e-18 ? num / den : cps[span];
        }
    }

    private static string ApplyEdits(
        string original,
        Dictionary<int, StepEntity> entities,
        int endSecStart,
        Dictionary<int, string> replacements,
        List<string> appended)
    {
        var editedSpans = new List<(int Start, int End, string Replacement)>(replacements.Count);
        foreach (var (id, repl) in replacements)
        {
            var ent = entities[id];
            editedSpans.Add((ent.Start, ent.End, repl));
        }
        editedSpans.Sort((a, b) => a.Start.CompareTo(b.Start));

        var sb = new StringBuilder(original.Length + appended.Count * 80);
        int cursor = 0;
        foreach (var (start, end, repl) in editedSpans)
        {
            sb.Append(original, cursor, start - cursor);
            sb.Append(repl);
            cursor = end;
        }

        sb.Append(original, cursor, endSecStart - cursor);
        if (appended.Count > 0)
        {
            string nl = original.Contains("\r\n", StringComparison.Ordinal) ? "\r\n" : "\n";
            if (sb.Length > 0 && sb[^1] != '\n')
                sb.Append(nl);
            foreach (string line in appended)
            {
                sb.Append(line);
                sb.Append(nl);
            }
        }
        sb.Append(original, endSecStart, original.Length - endSecStart);
        return sb.ToString();
    }

    private static string FormatCartesianPointEntity(int id, Vec3 p) =>
        $"#{id.ToString(CultureInfo.InvariantCulture)} = CARTESIAN_POINT('',({FormatReal(p.X)},{FormatReal(p.Y)},{FormatReal(p.Z)}));";

    public static string FormatReal(double value)
    {
        if (value == 0.0) return "0.";
        string s = value.ToString("G17", CultureInfo.InvariantCulture);
        if (s.IndexOf('.') >= 0) return s;
        int eIdx = s.IndexOfAny(['E', 'e']);
        return eIdx >= 0 ? s.Insert(eIdx, ".") : s + ".";
    }

    private static List<string> SplitTopLevelArgs(string s)
    {
        var result = new List<string>();
        int depth = 0;
        int start = 0;
        int i = 0;
        int n = s.Length;
        while (i < n)
        {
            char ch = s[i];
            if (ch == '\'') { i = SkipStepString(s, i); continue; }
            if (ch == '/' && i + 1 < n && s[i + 1] == '*') { i = SkipBlockComment(s, i); continue; }
            if (ch == '(') depth++;
            else if (ch == ')') depth--;
            else if (ch == ',' && depth == 0)
            {
                result.Add(s.Substring(start, i - start).Trim());
                start = i + 1;
            }
            i++;
        }
        if (start <= n)
        {
            string tail = s.Substring(start).Trim();
            if (tail.Length > 0 || result.Count > 0) result.Add(tail);
        }
        return result;
    }

    private static bool TryParseEntityRef(string token, out int id)
    {
        id = -1;
        string t = token.Trim();
        return t.Length >= 2 && t[0] == '#' &&
               int.TryParse(t.AsSpan(1), NumberStyles.Integer, CultureInfo.InvariantCulture, out id);
    }

    private static bool TryParseStepBool(string token, out bool value)
    {
        string t = token.Trim().ToUpperInvariant();
        if (t == ".T.") { value = true; return true; }
        if (t == ".F.") { value = false; return true; }
        value = false;
        return false;
    }

    private static bool TryParseDouble(string token, out double value) =>
        double.TryParse(token.Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out value) && double.IsFinite(value);

    private static List<int> ParseRefList(string token)
    {
        var list = new List<int>();
        string t = token.Trim();
        if (t.Length < 2 || t[0] != '(' || t[^1] != ')') return list;
        foreach (string part in SplitTopLevelArgs(t.Substring(1, t.Length - 2)))
            if (TryParseEntityRef(part, out int id)) list.Add(id);
        return list;
    }

    private static List<int> ParseIntList(string token)
    {
        var list = new List<int>();
        string t = token.Trim();
        if (t.Length < 2 || t[0] != '(' || t[^1] != ')') return list;
        foreach (string part in SplitTopLevelArgs(t.Substring(1, t.Length - 2)))
            if (int.TryParse(part.Trim(), NumberStyles.Integer, CultureInfo.InvariantCulture, out int v)) list.Add(v);
        return list;
    }

    private static List<double> ParseDoubleList(string token)
    {
        var list = new List<double>();
        string t = token.Trim();
        if (t.Length < 2 || t[0] != '(' || t[^1] != ')') return list;
        foreach (string part in SplitTopLevelArgs(t.Substring(1, t.Length - 2)))
            if (TryParseDouble(part, out double v)) list.Add(v);
        return list;
    }

    private static int SkipTrivia(string s, int i)
    {
        int n = s.Length;
        while (i < n)
        {
            if (char.IsWhiteSpace(s[i])) { i++; continue; }
            if (s[i] == '/' && i + 1 < n && s[i + 1] == '*') { i = SkipBlockComment(s, i); continue; }
            break;
        }
        return i;
    }

    private static int SkipStepString(string s, int i)
    {
        int n = s.Length;
        i++; // opening quote
        while (i < n)
        {
            if (s[i] == '\'')
            {
                if (i + 1 < n && s[i + 1] == '\'') { i += 2; continue; }
                return i + 1;
            }
            i++;
        }
        return n;
    }

    private static int SkipBlockComment(string s, int i)
    {
        int end = s.IndexOf("*/", i + 2, StringComparison.Ordinal);
        return end < 0 ? s.Length : end + 2;
    }

    private static bool MatchKeyword(string s, int i, string keyword)
    {
        if (i + keyword.Length > s.Length) return false;
        if (i > 0 && (char.IsLetterOrDigit(s[i - 1]) || s[i - 1] == '_')) return false;
        if (!s.AsSpan(i, keyword.Length).Equals(keyword.AsSpan(), StringComparison.OrdinalIgnoreCase)) return false;
        int after = i + keyword.Length;
        if (after < s.Length && (char.IsLetterOrDigit(s[after]) || s[after] == '_')) return false;
        return true;
    }
}
