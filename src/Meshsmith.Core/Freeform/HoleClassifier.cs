using Meshsmith.Core.Geometry;

namespace Meshsmith.Core.Freeform;

/// <summary>Semantic classification of an open boundary loop on a triangle mesh.</summary>
public enum HoleKind
{
    /// <summary>Jagged/irregular scanner dropout or small low-edge tear that should be closed.</summary>
    ScannerPinhole,
    /// <summary>Clean machined circular bolt hole, oblong slot, or regular planar mounting cutout.</summary>
    MountingHole,
    /// <summary>Large structural opening or outer shell rim that must not be blindly capped.</summary>
    FeatureOpening
}

/// <summary>Detailed geometric metrics and classification verdict for a closed 3D boundary loop.</summary>
public sealed record HoleClassification(
    HoleKind Kind,
    double PerimeterMm,
    double AreaMm2,
    double Circularity,
    double PlanarityRmsRatio,
    double CornerRegularity,
    int EdgeCount,
    string Reason);

/// <summary>
/// Geometry-based boundary-loop classifier that distinguishes real machined mounting holes
/// (circular bores on flat or curved shells, stadium slots, and clean machined rectangular cutouts)
/// from irregular/jagged 3D scanner pinholes and tears.
/// </summary>
public static class HoleClassifier
{
    public static HoleClassification Classify(IReadOnlyList<Vec3> loopPoints)
    {
        ArgumentNullException.ThrowIfNull(loopPoints);

        int n = loopPoints.Count;
        if (n < 3)
        {
            return new HoleClassification(
                HoleKind.ScannerPinhole,
                PerimeterMm: 0.0,
                AreaMm2: 0.0,
                Circularity: 0.0,
                PlanarityRmsRatio: 1.0,
                CornerRegularity: 0.0,
                EdgeCount: n,
                Reason: "fewer than 3 boundary edges");
        }

        var edgeLengths = new double[n];
        double perimeter = 0.0;
        var mean = Vec3.Zero;

        for (int i = 0; i < n; i++)
        {
            var p = loopPoints[i];
            var q = loopPoints[(i + 1) % n];
            if (!p.IsFinite || !q.IsFinite)
            {
                return new HoleClassification(
                    HoleKind.ScannerPinhole, 0.0, 0.0, 0.0, 1.0, 0.0, n,
                    "non-finite loop vertex");
            }

            double len = (q - p).Length;
            edgeLengths[i] = len;
            perimeter += len;
            mean += p;
        }

        if (!double.IsFinite(perimeter) || perimeter <= 1e-12)
        {
            return new HoleClassification(
                HoleKind.ScannerPinhole, 0.0, 0.0, 0.0, 1.0, 0.0, n,
                "degenerate zero-perimeter loop");
        }

        mean /= n;

        // Edge length coefficient of variation (measures edge spacing uniformity).
        double meanEdge = perimeter / n;
        double edgeVar = 0.0;
        for (int i = 0; i < n; i++)
        {
            double diff = edgeLengths[i] - meanEdge;
            edgeVar += diff * diff;
        }
        double edgeLengthCv = meanEdge > 1e-12 ? Math.Sqrt(edgeVar / n) / meanEdge : 1.0;

        // Best-fit plane via 3x3 covariance eigendecomposition (Jacobi), with Newell fallback.
        double c00 = 0, c01 = 0, c02 = 0, c11 = 0, c12 = 0, c22 = 0;
        for (int i = 0; i < n; i++)
        {
            var d = loopPoints[i] - mean;
            c00 += d.X * d.X; c01 += d.X * d.Y; c02 += d.X * d.Z;
            c11 += d.Y * d.Y; c12 += d.Y * d.Z; c22 += d.Z * d.Z;
        }

        JacobiEigen3x3(c00, c01, c02, c11, c12, c22, out var evals, out var evecs);

        int minIdx = 0;
        if (evals[1] < evals[minIdx]) minIdx = 1;
        if (evals[2] < evals[minIdx]) minIdx = 2;

        int maxIdx = 0;
        if (evals[1] > evals[maxIdx]) maxIdx = 1;
        if (evals[2] > evals[maxIdx]) maxIdx = 2;
        if (maxIdx == minIdx) maxIdx = (minIdx + 1) % 3;

        var planeNormal = evecs[minIdx].Normalized();
        if (planeNormal.Length < 0.5)
        {
            planeNormal = ComputeNewellNormal(loopPoints);
            if (planeNormal.Length < 0.5)
            {
                return new HoleClassification(
                    HoleKind.ScannerPinhole, perimeter, 0.0, 0.0, 1.0, 0.0, n,
                    "collinear boundary loop");
            }
        }

        var uAxis = evecs[maxIdx] - planeNormal * Vec3.Dot(evecs[maxIdx], planeNormal);
        uAxis = uAxis.Normalized();
        if (uAxis.Length < 0.5)
        {
            var refAxis = Math.Abs(planeNormal.X) < 0.9 ? new Vec3(1, 0, 0) : new Vec3(0, 1, 0);
            uAxis = Vec3.Cross(planeNormal, refAxis).Normalized();
        }
        var vAxis = Vec3.Cross(planeNormal, uAxis).Normalized();

        // Project vertices to the best-fit plane and compute planarity RMS, 2D bounds, and polygon area.
        var px = new double[n];
        var py = new double[n];
        double sumPlaneDistSq = 0.0;
        double maxPlaneDist = 0.0;
        double maxRadiusFromMean = 0.0;
        double minU = double.MaxValue, maxU = double.MinValue;
        double minV = double.MaxValue, maxV = double.MinValue;

        for (int i = 0; i < n; i++)
        {
            var d = loopPoints[i] - mean;
            double zOff = Vec3.Dot(d, planeNormal);
            sumPlaneDistSq += zOff * zOff;
            double absZ = Math.Abs(zOff);
            if (absZ > maxPlaneDist) maxPlaneDist = absZ;

            double u = Vec3.Dot(d, uAxis);
            double v = Vec3.Dot(d, vAxis);
            px[i] = u;
            py[i] = v;

            if (u < minU) minU = u;
            if (u > maxU) maxU = u;
            if (v < minV) minV = v;
            if (v > maxV) maxV = v;

            double r2D = Math.Sqrt(u * u + v * v);
            if (r2D > maxRadiusFromMean) maxRadiusFromMean = r2D;
        }

        double signedArea2D = 0.0;
        for (int i = 0; i < n; i++)
        {
            int next = (i + 1) % n;
            signedArea2D += px[i] * py[next] - px[next] * py[i];
        }
        signedArea2D *= 0.5;

        double areaMm2 = Math.Abs(signedArea2D);
        if (signedArea2D < 0.0)
        {
            // Normalize 2D orientation to CCW so convex exterior turning angles are positive.
            for (int i = 0; i < n; i++)
                py[i] = -py[i];
        }

        double spanU = maxU - minU;
        double spanV = maxV - minV;
        double bboxDiag2D = Math.Sqrt(spanU * spanU + spanV * spanV);
        double loopDiameter = Math.Max(bboxDiag2D, maxRadiusFromMean * 2.0);
        double effRadius = perimeter / (2.0 * Math.PI);

        double rmsPlaneDist = Math.Sqrt(sumPlaneDistSq / n);
        double planarityRmsRatio = loopDiameter > 1e-12 ? rmsPlaneDist / loopDiameter : 1.0;

        double circularity = Math.Clamp(4.0 * Math.PI * areaMm2 / (perimeter * perimeter), 0.0, 1.0);
        double aspectRatio = Math.Min(spanU, spanV) > 1e-12
            ? Math.Max(spanU, spanV) / Math.Min(spanU, spanV)
            : 100.0;

        // Turning angle & corner regularity analysis on the oriented CCW 2D projection.
        double totalAbsTurnRad = 0.0;
        double negTurnSumDeg = 0.0;
        double maxConcaveDeg = 0.0;
        double maxPosTurnDeg = 0.0;
        int concaveCount = 0;
        int sharpCornerCount = 0;
        double cornerErrFrom90Sum = 0.0;
        double maxNonCornerTurnDeg = 0.0;
        int validTurns = 0;

        for (int i = 0; i < n; i++)
        {
            int prev = (i - 1 + n) % n;
            int next = (i + 1) % n;
            double dx1 = px[i] - px[prev];
            double dy1 = py[i] - py[prev];
            double dx2 = px[next] - px[i];
            double dy2 = py[next] - py[i];

            double len1 = Math.Sqrt(dx1 * dx1 + dy1 * dy1);
            double len2 = Math.Sqrt(dx2 * dx2 + dy2 * dy2);
            if (len1 <= 1e-12 || len2 <= 1e-12) continue;

            double cross = dx1 * dy2 - dy1 * dx2;
            double dot = dx1 * dx2 + dy1 * dy2;
            double turnRad = Math.Atan2(cross, dot);
            double turnDeg = turnRad * (180.0 / Math.PI);

            totalAbsTurnRad += Math.Abs(turnRad);
            validTurns++;

            if (turnDeg < 0.0)
            {
                double mag = -turnDeg;
                negTurnSumDeg += mag;
                if (mag > maxConcaveDeg) maxConcaveDeg = mag;
                if (mag > 12.0) concaveCount++;
            }
            else
            {
                if (turnDeg > maxPosTurnDeg) maxPosTurnDeg = turnDeg;
            }

            if (turnDeg >= 45.0)
            {
                sharpCornerCount++;
                cornerErrFrom90Sum += Math.Abs(turnDeg - 90.0);
            }
            else
            {
                double absTurn = Math.Abs(turnDeg);
                if (absTurn > maxNonCornerTurnDeg) maxNonCornerTurnDeg = absTurn;
            }
        }

        double convexityRatio = totalAbsTurnRad > 1e-9
            ? Math.Clamp((2.0 * Math.PI) / Math.Max(2.0 * Math.PI, totalAbsTurnRad), 0.0, 1.0)
            : 0.0;

        // Smooth-curve regularity (high for circular holes & smooth oblong slots, low for jagged loops).
        // Weight edge-length CV moderately because CAD-tessellated stadium slots legitimately pair
        // long straight tangent edges with short curved endcap chords while staying strictly convex and smooth.
        double expectedUniformTurnDeg = 360.0 / Math.Max(3, validTurns);
        double excessTurnDeg = Math.Max(0.0, maxPosTurnDeg - Math.Max(35.0, expectedUniformTurnDeg * 2.2));
        double smoothRegularity = Math.Clamp(
            convexityRatio
            * (1.0 - Math.Min(0.25, edgeLengthCv * 0.25))
            * (1.0 - Math.Min(1.0, excessTurnDeg / 90.0))
            * (1.0 - Math.Min(1.0, negTurnSumDeg / 90.0)),
            0.0, 1.0);

        // Clean machined rectangular cutout check (4 crisp ~90 deg corners + straight runs, >= 8 edges).
        bool isCleanMachinedRect =
            n >= 8 &&
            sharpCornerCount == 4 &&
            concaveCount == 0 &&
            maxConcaveDeg <= 10.0 &&
            maxNonCornerTurnDeg <= 12.0 &&
            (cornerErrFrom90Sum / 4.0) <= 15.0 &&
            aspectRatio <= 4.0;

        double rectRegularity = isCleanMachinedRect
            ? Math.Clamp(
                convexityRatio
                * (1.0 - (cornerErrFrom90Sum / 4.0) / 45.0)
                * (1.0 - maxNonCornerTurnDeg / 30.0),
                0.0, 1.0)
            : 0.0;

        double cornerRegularity = Math.Max(smoothRegularity, rectRegularity);

        // 1. Small low-edge loops (3..7 edges, e.g. single-cell dropouts or small jagged tears) -> ScannerPinhole.
        if (n < 8)
        {
            return new HoleClassification(
                HoleKind.ScannerPinhole, perimeter, areaMm2, circularity, planarityRmsRatio, cornerRegularity, n,
                $"low-edge dropout ({n} edges)");
        }

        // 2. Clean circular machined mounting hole (flat plate or curved shell/cylinder).
        bool planarForCircle = planarityRmsRatio <= 0.08 && maxPlaneDist <= 0.20 * effRadius;
        if (circularity >= 0.78 &&
            planarForCircle &&
            convexityRatio >= 0.88 &&
            concaveCount == 0 &&
            maxConcaveDeg <= 15.0 &&
            edgeLengthCv <= 0.55 &&
            cornerRegularity >= 0.55)
        {
            return new HoleClassification(
                HoleKind.MountingHole, perimeter, areaMm2, circularity, planarityRmsRatio, cornerRegularity, n,
                "clean circular mounting hole");
        }

        // 3. Clean planar machined oblong/stadium slot or machined rectangular cutout.
        // Note: CAD stadium slots often have long unsubdivided straight runs paired with dense arc chords,
        // so allow higher edgeLengthCv when the contour is strictly convex, smooth, and planar.
        bool strictlyPlanar = planarityRmsRatio <= 0.05 && maxPlaneDist <= 0.15 * effRadius;
        bool isCleanSlot =
            circularity >= 0.58 &&
            aspectRatio <= 4.0 &&
            strictlyPlanar &&
            convexityRatio >= 0.90 &&
            concaveCount == 0 &&
            maxConcaveDeg <= 10.0 &&
            maxPosTurnDeg <= 55.0 &&
            (edgeLengthCv <= 0.55 || (convexityRatio >= 0.95 && maxPosTurnDeg <= 45.0 && edgeLengthCv <= 1.50)) &&
            cornerRegularity >= 0.60;

        if (isCleanSlot)
        {
            return new HoleClassification(
                HoleKind.MountingHole, perimeter, areaMm2, circularity, planarityRmsRatio, cornerRegularity, n,
                "clean planar machined mounting slot");
        }

        if (isCleanMachinedRect &&
            circularity >= 0.58 &&
            strictlyPlanar &&
            edgeLengthCv <= 0.45 &&
            cornerRegularity >= 0.70)
        {
            return new HoleClassification(
                HoleKind.MountingHole, perimeter, areaMm2, circularity, planarityRmsRatio, cornerRegularity, n,
                "clean planar machined rectangular cutout");
        }

        // 4. Large macro structural opening / outer shell perimeter.
        if (perimeter > 200.0 && n >= 24 && (planarityRmsRatio > 0.08 || convexityRatio >= 0.70))
        {
            return new HoleClassification(
                HoleKind.FeatureOpening, perimeter, areaMm2, circularity, planarityRmsRatio, cornerRegularity, n,
                "large structural feature opening");
        }

        // 5. Everything else (jagged pinholes, non-planar tears, narrow cracks/slits, irregular cutouts) -> ScannerPinhole.
        string reason = !planarForCircle
            ? "non-planar irregular dropout"
            : circularity < 0.58
                ? "low-circularity jagged pinhole or crack"
                : concaveCount > 0 || convexityRatio < 0.88
                    ? "jagged concave pinhole contour"
                    : "irregular scanner pinhole";

        return new HoleClassification(
            HoleKind.ScannerPinhole, perimeter, areaMm2, circularity, planarityRmsRatio, cornerRegularity, n,
            reason);
    }

    public static bool ShouldFill(HoleClassification classification, bool preserveMountingHoles)
    {
        ArgumentNullException.ThrowIfNull(classification);

        return classification.Kind switch
        {
            HoleKind.ScannerPinhole => true,
            HoleKind.MountingHole => !preserveMountingHoles,
            HoleKind.FeatureOpening => false,
            _ => true
        };
    }

    private static Vec3 ComputeNewellNormal(IReadOnlyList<Vec3> pts)
    {
        double nx = 0, ny = 0, nz = 0;
        int n = pts.Count;
        for (int i = 0; i < n; i++)
        {
            var c = pts[i];
            var next = pts[(i + 1) % n];
            nx += (c.Y - next.Y) * (c.Z + next.Z);
            ny += (c.Z - next.Z) * (c.X + next.X);
            nz += (c.X - next.X) * (c.Y + next.Y);
        }
        return new Vec3(nx, ny, nz).Normalized();
    }

    private static void JacobiEigen3x3(
        double a00, double a01, double a02, double a11, double a12, double a22,
        out double[] evals, out Vec3[] evecs)
    {
        double[,] a = { { a00, a01, a02 }, { a01, a11, a12 }, { a02, a12, a22 } };
        double[,] v = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };

        for (int sweep = 0; sweep < 30; sweep++)
        {
            int p = 0, q = 1;
            double maxOff = Math.Abs(a[0, 1]);
            if (Math.Abs(a[0, 2]) > maxOff) { maxOff = Math.Abs(a[0, 2]); p = 0; q = 2; }
            if (Math.Abs(a[1, 2]) > maxOff) { maxOff = Math.Abs(a[1, 2]); p = 1; q = 2; }
            if (maxOff < 1e-15) break;

            double app = a[p, p], aqq = a[q, q], apq = a[p, q];
            double tau = (aqq - app) / (2.0 * apq);
            double t = tau >= 0 ? 1.0 / (tau + Math.Sqrt(1.0 + tau * tau))
                                : -1.0 / (-tau + Math.Sqrt(1.0 + tau * tau));
            double c = 1.0 / Math.Sqrt(1.0 + t * t);
            double s = t * c;

            a[p, p] = app - t * apq;
            a[q, q] = aqq + t * apq;
            a[p, q] = a[q, p] = 0.0;

            int r = 3 - p - q;
            double arp = a[r, p], arq = a[r, q];
            a[r, p] = a[p, r] = c * arp - s * arq;
            a[r, q] = a[q, r] = s * arp + c * arq;

            for (int k = 0; k < 3; k++)
            {
                double vkp = v[k, p], vkq = v[k, q];
                v[k, p] = c * vkp - s * vkq;
                v[k, q] = s * vkp + c * vkq;
            }
        }

        evals = [a[0, 0], a[1, 1], a[2, 2]];
        evecs =
        [
            new Vec3(v[0, 0], v[1, 0], v[2, 0]),
            new Vec3(v[0, 1], v[1, 1], v[2, 1]),
            new Vec3(v[0, 2], v[1, 2], v[2, 2])
        ];
    }
}
