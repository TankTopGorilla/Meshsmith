using Meshsmith.Core.Geometry;

namespace Meshsmith.Core.Fit;

/// <summary>
/// Apex-free cone representation <c>(Anchor, Axis, LocalRadius, HalfAngleRad)</c>.
/// Smooth across <c>HalfAngleRad -> 0</c> (the cylinder limit), avoiding apex blowup on shallow
/// draft cones, 1-strip chamfers, and conical barbs.
/// </summary>
public sealed record ApexFreeCone(
    Vec3 Anchor,
    Vec3 Axis,
    double LocalRadius,
    double HalfAngleRad,
    double OrthogonalMax,
    double OrthogonalMean,
    double RadialMax,
    double RadialMean)
{
    public double SignedOrthogonalDistance(Vec3 p)
    {
        var d = p - Anchor;
        double t = Vec3.Dot(d, Axis);
        double rho = (d - Axis * t).Length;
        return Math.Cos(HalfAngleRad) * (rho - LocalRadius) - Math.Sin(HalfAngleRad) * t;
    }

    public ConePrimitive? ToConePrimitive(double minHalfAngleRad = 1e-3, double maxHalfAngleRad = 1.4835)
    {
        double phi = HalfAngleRad;
        var axis = Axis;
        if (phi < 0)
        {
            phi = -phi;
            axis = -axis;
        }
        if (phi < minHalfAngleRad || phi > maxHalfAngleRad) return null;
        double tanPhi = Math.Tan(phi);
        if (!double.IsFinite(tanPhi) || tanPhi < 1e-9) return null;

        var apex = Anchor - axis * (LocalRadius / tanPhi);
        if (!apex.IsFinite) return null;

        return new ConePrimitive
        {
            Apex = apex,
            Axis = axis,
            HalfAngle = phi,
            FitMax = RadialMax,
            FitMean = RadialMean
        };
    }
}

/// <summary>Result of iterative GOM-style <c>k·sigma</c> outlier-clipped fitting.</summary>
public sealed record ClippedFitResult<T>(
    T Model,
    int InlierCount,
    int TotalCount,
    double InlierRms,
    double InlierMax,
    double AllMax,
    double AllMean) where T : class;

/// <summary>
/// Clean-room singularity-free nonlinear geometric primitive fitters (damped Gauss-Newton /
/// Levenberg-Marquardt) with iterative <c>k·sigma</c> outlier clipping, tangent-plane
/// parameterizations, apex-free cones, centroid-shifted LM spheres, and alternating-sign
/// normal-offset spine-circle tori.
/// </summary>
public static class NonlinearFitters
{
    private const double MaxConeHalfAngleRad = 1.4835; // ~85 deg

    // =========================================================================
    // 1. Iterative GOM-style k*sigma Outlier Clipping
    // =========================================================================

    public static ClippedFitResult<T>? FitWithSigmaClipping<T>(
        int pointCount,
        int minPoints,
        Func<IReadOnlyList<int>, T?> fitSubset,
        Func<T, int, double> absResidual,
        double sigmaMultiplier = 3.0,
        int maxRounds = 10) where T : class
    {
        if (pointCount < minPoints || minPoints < 1) return null;

        int minKeep = Math.Max(minPoints, (pointCount + 1) / 2);
        var active = new int[pointCount];
        for (int i = 0; i < pointCount; i++) active[i] = i;

        T? bestModel = null;
        int[] bestActive = active;

        for (int round = 0; round < maxRounds; round++)
        {
            var model = fitSubset(active);
            if (model is null) break;

            bestModel = model;
            bestActive = active;

            double sumSq = 0;
            for (int i = 0; i < active.Length; i++)
            {
                double r = absResidual(model, active[i]);
                sumSq += r * r;
            }
            double sigma = Math.Sqrt(sumSq / active.Length);
            if (sigma < 1e-9) break;

            double cutoff = sigmaMultiplier * sigma;
            var next = new List<int>(pointCount);
            for (int i = 0; i < pointCount; i++)
            {
                if (absResidual(model, i) <= cutoff)
                    next.Add(i);
            }

            if (next.Count < minKeep) break;

            bool same = next.Count == active.Length;
            if (same)
            {
                for (int i = 0; i < active.Length; i++)
                {
                    if (next[i] != active[i]) { same = false; break; }
                }
            }
            if (same) break;

            active = next.ToArray();
        }

        if (bestModel is null) return null;

        double inlierSumSq = 0, inlierMax = 0;
        for (int i = 0; i < bestActive.Length; i++)
        {
            double r = absResidual(bestModel, bestActive[i]);
            inlierSumSq += r * r;
            if (r > inlierMax) inlierMax = r;
        }
        double inlierRms = Math.Sqrt(inlierSumSq / bestActive.Length);

        double allMax = 0, allSum = 0;
        for (int i = 0; i < pointCount; i++)
        {
            double r = absResidual(bestModel, i);
            if (r > allMax) allMax = r;
            allSum += r;
        }

        return new ClippedFitResult<T>(
            bestModel,
            bestActive.Length,
            pointCount,
            inlierRms,
            inlierMax,
            allMax,
            allSum / pointCount);
    }

    // =========================================================================
    // 2. 5-DOF Tangent-Plane Damped Gauss-Newton Cylinder
    // =========================================================================

    public static CylinderPrimitive? FitCylinder5Dof(
        IReadOnlyList<Vec3> pts,
        IReadOnlyList<Vec3>? normals,
        double tol,
        double diag,
        CylinderPrimitive? initial = null,
        bool enforceTolerance = true)
    {
        if (pts.Count < 6) return null;

        var centroid = Vec3.Mean(pts);
        var seeds = new List<(Vec3 Anchor, Vec3 Axis, double Radius, double Rms)>(4);

        void TryAddAxisSeed(Vec3 rawAxis)
        {
            var a = rawAxis.Normalized();
            if (a.Length < 0.5) return;
            // Avoid duplicate near-parallel axes in the seed list.
            for (int i = 0; i < seeds.Count; i++)
                if (Math.Abs(Vec3.Dot(seeds[i].Axis, a)) > 0.999) return;

            if (TryCircleOnAxis(pts, centroid, a, diag, out var anchor, out double r, out double rms))
                seeds.Add((anchor, a, r, rms));
        }

        if (initial is not null)
        {
            var a = initial.Axis.Normalized();
            var anchor = ProjectAnchorToCentroidPlane(initial.PointOnAxis, a, centroid);
            double rms = CylinderRms(pts, anchor, a, initial.Radius);
            seeds.Add((anchor, a, initial.Radius, rms));
        }

        if (normals is not null && normals.Count == pts.Count)
        {
            // Seed A: smallest eigenvector of sum(n n^T) — works even when boundary normals skew.
            if (TryNormalNullEigenAxis(normals, out var eigenAxis))
                TryAddAxisSeed(eigenAxis);

            // Seed B: consensus cross-product of well-separated normals (robust on narrow arcs).
            if (TryNormalCrossAxis(normals, out var crossAxis))
                TryAddAxisSeed(crossAxis);
        }

        // Seed C: principal point-cloud axis (purely geometric, works even without normals).
        if (TryPrincipalPointAxes(pts, centroid, out _, out _, out var majorAxis))
            TryAddAxisSeed(majorAxis);

        if (seeds.Count == 0) return null;
        seeds.Sort((a, b) => a.Rms.CompareTo(b.Rms));

        CylinderPrimitive? best = null;
        double bestRms = double.MaxValue;
        int tryCount = Math.Min(seeds.Count, 2);
        for (int s = 0; s < tryCount; s++)
        {
            var (anchor, axis, radius, _) = seeds[s];
            var refined = RefineCylinder5Dof(pts, centroid, anchor, axis, radius, diag);
            if (refined is null) continue;
            double rms = CylinderRms(pts, refined.PointOnAxis, refined.Axis, refined.Radius);
            if (rms < bestRms)
            {
                bestRms = rms;
                best = refined;
            }
        }

        if (best is null) return null;
        if (enforceTolerance && best.FitMax > tol) return null;
        return best;
    }

    public static ClippedFitResult<CylinderPrimitive>? FitCylinderClipped(
        IReadOnlyList<Vec3> pts,
        IReadOnlyList<Vec3>? normals,
        double tol,
        double diag,
        double sigmaMultiplier = 3.0)
    {
        var result = FitWithSigmaClipping(
            pts.Count,
            minPoints: 6,
            indices =>
            {
                var subPts = new Vec3[indices.Count];
                Vec3[]? subNorms = normals is not null && normals.Count == pts.Count ? new Vec3[indices.Count] : null;
                for (int i = 0; i < indices.Count; i++)
                {
                    subPts[i] = pts[indices[i]];
                    if (subNorms is not null) subNorms[i] = normals![indices[i]];
                }
                return FitCylinder5Dof(subPts, subNorms, tol, diag, enforceTolerance: false);
            },
            (cyl, i) => Math.Abs(cyl.DistanceTo(pts[i])),
            sigmaMultiplier);

        if (result is null || result.InlierMax > tol) return null;
        return result;
    }

    internal static CylinderPrimitive? RefineCylinder5Dof(
        IReadOnlyList<Vec3> pts,
        Vec3 centroid,
        Vec3 anchor,
        Vec3 axis,
        double radius,
        double diag,
        int maxIter = 60)
    {
        axis = axis.Normalized();
        if (axis.Length < 0.5 || radius < 1e-6 || radius > 10.0 * diag) return null;
        anchor = ProjectAnchorToCentroidPlane(anchor, axis, centroid);

        double sse = CylinderSse(pts, anchor, axis, radius);
        if (!double.IsFinite(sse)) return null;

        double lambda = 1e-6;
        var h = new double[5, 5];
        var g = new double[5];
        var jRow = new double[5];

        for (int iter = 0; iter < maxIter; iter++)
        {
            var (e1, e2) = Fitters.Basis(axis);
            Array.Clear(h);
            Array.Clear(g);

            int valid = 0;
            for (int i = 0; i < pts.Count; i++)
            {
                var d = pts[i] - anchor;
                double t = Vec3.Dot(d, axis);
                var q = d - axis * t;
                double rho = q.Length;
                if (rho < 1e-12) continue;

                var radial = q / rho;
                double r1 = Vec3.Dot(radial, e1);
                double r2 = Vec3.Dot(radial, e2);
                double res = rho - radius;

                // Exact 5-DOF tangent-plane Jacobian: [du, dv, dtx, dty, dr]
                jRow[0] = -r1;
                jRow[1] = -r2;
                jRow[2] = -t * r1;
                jRow[3] = -t * r2;
                jRow[4] = -1.0;

                for (int r = 0; r < 5; r++)
                {
                    double jr = jRow[r];
                    g[r] += jr * res;
                    for (int c = r; c < 5; c++)
                        h[r, c] += jr * jRow[c];
                }
                valid++;
            }

            if (valid < 5) break;
            Symmetrize(h, 5);

            bool accepted = false;
            for (int attempt = 0; attempt < 12; attempt++)
            {
                if (!SolveDampedNormalEquations(h, g, 5, lambda, out var delta))
                {
                    lambda *= 10.0;
                    if (lambda > 1e12) break;
                    continue;
                }

                double stepNorm = Math.Sqrt(
                    delta[0] * delta[0] + delta[1] * delta[1] +
                    delta[2] * delta[2] + delta[3] * delta[3] + delta[4] * delta[4]);
                if (stepNorm < 1e-12)
                {
                    accepted = true;
                    iter = maxIter; // converged
                    break;
                }

                double rNew = radius + delta[4];
                if (!double.IsFinite(rNew) || rNew < 1e-6 || rNew > 10.0 * diag)
                {
                    lambda *= 10.0;
                    continue;
                }

                var aNew = (axis + e1 * delta[2] + e2 * delta[3]).Normalized();
                var cNew = ProjectAnchorToCentroidPlane(anchor + e1 * delta[0] + e2 * delta[1], aNew, centroid);
                double sseNew = CylinderSse(pts, cNew, aNew, rNew);

                if (double.IsFinite(sseNew) && sseNew < sse)
                {
                    double improvement = sse - sseNew;
                    anchor = cNew;
                    axis = aNew;
                    radius = rNew;
                    sse = sseNew;
                    lambda = Math.Max(lambda * 0.3, 1e-12);
                    accepted = true;
                    if (improvement <= 1e-12 * Math.Max(sse, 1e-12))
                        iter = maxIter;
                    break;
                }

                lambda *= 10.0;
                if (lambda > 1e12) break;
            }

            if (!accepted) break;
        }

        EvaluateCylinderStats(pts, anchor, axis, radius, out double maxErr, out double meanErr);
        return new CylinderPrimitive
        {
            PointOnAxis = anchor,
            Axis = axis,
            Radius = radius,
            FitMax = maxErr,
            FitMean = meanErr
        };
    }

    // =========================================================================
    // 3. Apex-Free 6-DOF Damped Gauss-Newton Cone (anchor, axis, localRadius, phi)
    // =========================================================================

    public static ApexFreeCone? FitConeApexFree(
        IReadOnlyList<Vec3> pts,
        IReadOnlyList<Vec3>? normals,
        double tol,
        double diag,
        bool enforceTolerance = true,
        bool useOrthogonalForTolerance = true,
        double minHalfAngleRad = 1e-3)
    {
        if (pts.Count < 6) return null;

        var centroid = Vec3.Mean(pts);
        var candidates = new List<(Vec3 Anchor, Vec3 Axis, double R, double Phi, double Rms)>(6);

        void TryAxis(Vec3 rawAxis)
        {
            var a = rawAxis.Normalized();
            if (a.Length < 0.5) return;
            for (int i = 0; i < candidates.Count; i++)
                if (Math.Abs(Vec3.Dot(candidates[i].Axis, a)) > 0.999) return;

            if (TryInitConeOnAxis(pts, normals, centroid, a, diag, out var anchor, out double r, out double phi, out double rms))
                candidates.Add((anchor, a, r, phi, rms));
        }

        if (normals is not null && normals.Count == pts.Count)
        {
            // Centered normal-tip plane: for any cone (including 1-strip chamfers & shallow cones),
            // unit normal tips satisfy n_i . a = const, so (n_i - mean(n)) lies strictly orthogonal to a.
            if (TryConeAxisFromCenteredNormals(normals, out var nAxis))
                TryAxis(nAxis);
        }

        // Geometric principal axes fallback (handles noisy/missing normals or 1-strip rings).
        if (TryPrincipalPointAxes(pts, centroid, out var v0, out _, out var v2))
        {
            TryAxis(v2);
            TryAxis(v0);
        }

        if (candidates.Count == 0) return null;
        candidates.Sort((a, b) => a.Rms.CompareTo(b.Rms));

        ApexFreeCone? best = null;
        double bestRms = double.MaxValue;
        int tryCount = Math.Min(candidates.Count, 2);
        for (int i = 0; i < tryCount; i++)
        {
            var (anchor, axis, r, phi, _) = candidates[i];
            var refined = RefineCone6Dof(pts, centroid, anchor, axis, r, phi, diag);
            if (refined is null) continue;
            if (Math.Abs(refined.HalfAngleRad) < minHalfAngleRad ||
                Math.Abs(refined.HalfAngleRad) > MaxConeHalfAngleRad)
                continue;

            double rms = ConeOrthogonalRms(pts, refined.Anchor, refined.Axis, refined.LocalRadius, refined.HalfAngleRad);
            if (rms < bestRms)
            {
                bestRms = rms;
                best = refined;
            }
        }

        if (best is null) return null;
        if (enforceTolerance)
        {
            double gateErr = useOrthogonalForTolerance ? best.OrthogonalMax : best.RadialMax;
            if (gateErr > tol) return null;
        }
        return best;
    }

    public static ClippedFitResult<ApexFreeCone>? FitConeClipped(
        IReadOnlyList<Vec3> pts,
        IReadOnlyList<Vec3>? normals,
        double tol,
        double diag,
        double sigmaMultiplier = 3.0,
        double minHalfAngleRad = 1e-3)
    {
        var result = FitWithSigmaClipping(
            pts.Count,
            minPoints: 6,
            indices =>
            {
                var subPts = new Vec3[indices.Count];
                Vec3[]? subNorms = normals is not null && normals.Count == pts.Count ? new Vec3[indices.Count] : null;
                for (int i = 0; i < indices.Count; i++)
                {
                    subPts[i] = pts[indices[i]];
                    if (subNorms is not null) subNorms[i] = normals![indices[i]];
                }
                return FitConeApexFree(subPts, subNorms, tol, diag,
                    enforceTolerance: false, minHalfAngleRad: minHalfAngleRad);
            },
            (cone, i) => Math.Abs(cone.SignedOrthogonalDistance(pts[i])),
            sigmaMultiplier);

        if (result is null || result.InlierMax > tol) return null;
        return result;
    }

    /// <summary>
    /// Refines a cone's scalar/positional parameters <c>(cu, cv, r, phi)</c> with a FIXED axis
    /// (4-DOF constrained solve, used by <see cref="GlobalConstraintAligner"/>).
    /// </summary>
    internal static ApexFreeCone? RefineConeFixedAxis4Dof(
        IReadOnlyList<Vec3> pts,
        Vec3 fixedAxis,
        double diag)
    {
        if (pts.Count < 6) return null;
        var a = fixedAxis.Normalized();
        if (a.Length < 0.5) return null;
        var centroid = Vec3.Mean(pts);
        if (!TryInitConeOnAxis(pts, null, centroid, a, diag, out var anchor, out double r, out double phi, out _))
            return null;

        var (e1, e2) = Fitters.Basis(a);
        double sse = ConeOrthogonalSse(pts, anchor, a, r, phi);
        double lambda = 1e-6;
        var h = new double[4, 4];
        var g = new double[4];
        var jRow = new double[4];

        for (int iter = 0; iter < 50; iter++)
        {
            double cPhi = Math.Cos(phi), sPhi = Math.Sin(phi);
            Array.Clear(h);
            Array.Clear(g);
            int valid = 0;

            for (int i = 0; i < pts.Count; i++)
            {
                var d = pts[i] - anchor;
                double t = Vec3.Dot(d, a);
                var q = d - a * t;
                double rho = q.Length;
                if (rho < 1e-12) continue;

                var radial = q / rho;
                double r1 = Vec3.Dot(radial, e1);
                double r2 = Vec3.Dot(radial, e2);
                double res = cPhi * (rho - r) - sPhi * t;

                jRow[0] = -cPhi * r1;
                jRow[1] = -cPhi * r2;
                jRow[2] = -cPhi;
                jRow[3] = -sPhi * (rho - r) - cPhi * t;

                for (int row = 0; row < 4; row++)
                {
                    double jr = jRow[row];
                    g[row] += jr * res;
                    for (int col = row; col < 4; col++)
                        h[row, col] += jr * jRow[col];
                }
                valid++;
            }

            if (valid < 4) break;
            Symmetrize(h, 4);

            bool accepted = false;
            for (int attempt = 0; attempt < 12; attempt++)
            {
                if (!SolveDampedNormalEquations(h, g, 4, lambda, out var delta))
                {
                    lambda *= 10.0;
                    if (lambda > 1e12) break;
                    continue;
                }

                double stepNorm = Math.Sqrt(
                    delta[0] * delta[0] + delta[1] * delta[1] +
                    delta[2] * delta[2] + delta[3] * delta[3]);
                if (stepNorm < 1e-12)
                {
                    accepted = true;
                    iter = 50;
                    break;
                }

                double rNew = r + delta[2];
                double phiNew = phi + delta[3];
                if (!double.IsFinite(rNew) || !double.IsFinite(phiNew) ||
                    rNew < 1e-6 || rNew > 10.0 * diag || Math.Abs(phiNew) > MaxConeHalfAngleRad)
                {
                    lambda *= 10.0;
                    continue;
                }

                var cNew = anchor + e1 * delta[0] + e2 * delta[1];
                double sseNew = ConeOrthogonalSse(pts, cNew, a, rNew, phiNew);
                if (double.IsFinite(sseNew) && sseNew < sse)
                {
                    double imp = sse - sseNew;
                    anchor = cNew;
                    r = rNew;
                    phi = phiNew;
                    sse = sseNew;
                    lambda = Math.Max(lambda * 0.3, 1e-12);
                    accepted = true;
                    if (imp <= 1e-12 * Math.Max(sse, 1e-12)) iter = 50;
                    break;
                }

                lambda *= 10.0;
                if (lambda > 1e12) break;
            }
            if (!accepted) break;
        }

        return BuildApexFreeCone(pts, anchor, a, r, phi);
    }

    internal static ApexFreeCone? RefineCone6Dof(
        IReadOnlyList<Vec3> pts,
        Vec3 centroid,
        Vec3 anchor,
        Vec3 axis,
        double radius,
        double phi,
        double diag,
        int maxIter = 60)
    {
        axis = axis.Normalized();
        if (axis.Length < 0.5 || radius < 1e-6 || radius > 10.0 * diag || Math.Abs(phi) > MaxConeHalfAngleRad)
            return null;

        RecenterConeAnchor(centroid, axis, ref anchor, ref radius, phi);
        if (radius < 1e-6 || radius > 10.0 * diag) return null;

        double sse = ConeOrthogonalSse(pts, anchor, axis, radius, phi);
        if (!double.IsFinite(sse)) return null;

        double lambda = 1e-6;
        var h = new double[6, 6];
        var g = new double[6];
        var jRow = new double[6];

        for (int iter = 0; iter < maxIter; iter++)
        {
            var (e1, e2) = Fitters.Basis(axis);
            double cPhi = Math.Cos(phi);
            double sPhi = Math.Sin(phi);

            Array.Clear(h);
            Array.Clear(g);
            int valid = 0;

            for (int i = 0; i < pts.Count; i++)
            {
                var d = pts[i] - anchor;
                double t = Vec3.Dot(d, axis);
                var q = d - axis * t;
                double rho = q.Length;
                if (rho < 1e-12) continue;

                var radial = q / rho;
                double r1 = Vec3.Dot(radial, e1);
                double r2 = Vec3.Dot(radial, e2);
                double res = cPhi * (rho - radius) - sPhi * t;
                double tiltCoeff = -(cPhi * t + sPhi * rho);

                // Exact 6-DOF apex-free Jacobian: [du, dv, dtx, dty, dr, dphi]
                jRow[0] = -cPhi * r1;
                jRow[1] = -cPhi * r2;
                jRow[2] = tiltCoeff * r1;
                jRow[3] = tiltCoeff * r2;
                jRow[4] = -cPhi;
                jRow[5] = -sPhi * (rho - radius) - cPhi * t;

                for (int row = 0; row < 6; row++)
                {
                    double jr = jRow[row];
                    g[row] += jr * res;
                    for (int col = row; col < 6; col++)
                        h[row, col] += jr * jRow[col];
                }
                valid++;
            }

            if (valid < 6) break;
            Symmetrize(h, 6);

            bool accepted = false;
            for (int attempt = 0; attempt < 12; attempt++)
            {
                if (!SolveDampedNormalEquations(h, g, 6, lambda, out var delta))
                {
                    lambda *= 10.0;
                    if (lambda > 1e12) break;
                    continue;
                }

                double stepNorm = 0;
                for (int k = 0; k < 6; k++) stepNorm += delta[k] * delta[k];
                stepNorm = Math.Sqrt(stepNorm);
                if (stepNorm < 1e-12)
                {
                    accepted = true;
                    iter = maxIter;
                    break;
                }

                double rNew = radius + delta[4];
                double phiNew = phi + delta[5];
                if (!double.IsFinite(rNew) || !double.IsFinite(phiNew) ||
                    Math.Abs(phiNew) > MaxConeHalfAngleRad)
                {
                    lambda *= 10.0;
                    continue;
                }

                var aNew = (axis + e1 * delta[2] + e2 * delta[3]).Normalized();
                var cNew = anchor + e1 * delta[0] + e2 * delta[1];
                RecenterConeAnchor(centroid, aNew, ref cNew, ref rNew, phiNew);
                if (!double.IsFinite(rNew) || rNew < 1e-6 || rNew > 10.0 * diag)
                {
                    lambda *= 10.0;
                    continue;
                }

                double sseNew = ConeOrthogonalSse(pts, cNew, aNew, rNew, phiNew);
                if (double.IsFinite(sseNew) && sseNew < sse)
                {
                    double imp = sse - sseNew;
                    anchor = cNew;
                    axis = aNew;
                    radius = rNew;
                    phi = phiNew;
                    sse = sseNew;
                    lambda = Math.Max(lambda * 0.3, 1e-12);
                    accepted = true;
                    if (imp <= 1e-12 * Math.Max(sse, 1e-12))
                        iter = maxIter;
                    break;
                }

                lambda *= 10.0;
                if (lambda > 1e12) break;
            }

            if (!accepted) break;
        }

        return BuildApexFreeCone(pts, anchor, axis, radius, phi);
    }

    private static bool TryInitConeOnAxis(
        IReadOnlyList<Vec3> pts,
        IReadOnlyList<Vec3>? normals,
        Vec3 centroid,
        Vec3 axis,
        double diag,
        out Vec3 anchor,
        out double localRadius,
        out double phi,
        out double rms)
    {
        anchor = centroid;
        localRadius = 0;
        phi = 0;
        rms = double.MaxValue;

        var (e1, e2) = Fitters.Basis(axis);
        int n = pts.Count;
        var u = new double[n];
        var v = new double[n];
        var t = new double[n];
        double tMin = double.MaxValue, tMax = double.MinValue;
        double sumT = 0, sumT2 = 0;

        for (int i = 0; i < n; i++)
        {
            var q = pts[i] - centroid;
            u[i] = Vec3.Dot(q, e1);
            v[i] = Vec3.Dot(q, e2);
            double ti = Vec3.Dot(q, axis);
            t[i] = ti;
            sumT += ti;
            sumT2 += ti * ti;
            if (ti < tMin) tMin = ti;
            if (ti > tMax) tMax = ti;
        }

        double tSpan = tMax - tMin;
        double bestRms = double.MaxValue;
        Vec3 bestAnchor = centroid;
        double bestR = 0, bestPhi = 0;

        void EvaluateCandidate(double cu, double cv)
        {
            // Fit linear radius profile rho(t) = r0 + k * t
            double stt = 0, st = 0, sr = 0, str = 0;
            for (int i = 0; i < n; i++)
            {
                double du = u[i] - cu, dv = v[i] - cv;
                double rho = Math.Sqrt(du * du + dv * dv);
                double ti = t[i];
                stt += ti * ti;
                st += ti;
                sr += rho;
                str += ti * rho;
            }

            double denom = n * stt - st * st;
            double r0, k;
            if (Math.Abs(denom) > 1e-14)
            {
                k = (n * str - st * sr) / denom;
                r0 = (sr - k * st) / n;
            }
            else
            {
                r0 = sr / n;
                k = 0.0;
                if (normals is not null && normals.Count == n)
                {
                    double avgDot = 0;
                    for (int i = 0; i < n; i++) avgDot += Vec3.Dot(normals[i], axis);
                    avgDot = Math.Clamp(avgDot / n, -0.99, 0.99);
                    k = -avgDot / Math.Sqrt(Math.Max(1e-12, 1.0 - avgDot * avgDot));
                }
            }

            double candPhi = Math.Atan(k);
            if (!double.IsFinite(r0) || !double.IsFinite(candPhi) ||
                r0 < 1e-6 || r0 > 10.0 * diag || Math.Abs(candPhi) > MaxConeHalfAngleRad)
                return;

            var candAnchor = centroid + e1 * cu + e2 * cv;
            double candRms = ConeOrthogonalRms(pts, candAnchor, axis, r0, candPhi);
            if (candRms < bestRms)
            {
                bestRms = candRms;
                bestAnchor = candAnchor;
                bestR = r0;
                bestPhi = candPhi;
            }
        }

        // Measure whether t^2 is linearly independent of [1, t] (>= 3 axial levels vs 2-level chamfer).
        double t2ResidSq = 0;
        if (tSpan > 1e-9)
        {
            double meanT = sumT / n;
            double varT = Math.Max(0, sumT2 / n - meanT * meanT);
            double covT_T2 = 0, meanT2 = sumT2 / n;
            for (int i = 0; i < n; i++)
                covT_T2 += (t[i] - meanT) * (t[i] * t[i] - meanT2);
            double slope = varT > 1e-16 ? (covT_T2 / n) / varT : 0;
            double intercept = meanT2 - slope * meanT;
            for (int i = 0; i < n; i++)
            {
                double diff = t[i] * t[i] - (intercept + slope * t[i]);
                t2ResidSq += diff * diff;
            }
            t2ResidSq /= n;
        }

        // Adaptive column selection: 5-col (>=3 heights) -> 4-col (1-strip chamfer/barb) -> 3-col (circle).
        if (tSpan > 1e-7 && t2ResidSq > 1e-8 * tSpan * tSpan * tSpan * tSpan)
        {
            if (TrySolveConeLinearColumns(u, v, t, cols: 5, out double cu5, out double cv5))
                EvaluateCandidate(cu5, cv5);
        }

        if (tSpan > 1e-7)
        {
            if (TrySolveConeLinearColumns(u, v, t, cols: 4, out double cu4, out double cv4))
                EvaluateCandidate(cu4, cv4);
        }

        var uv = new (double X, double Y)[n];
        for (int i = 0; i < n; i++) uv[i] = (u[i], v[i]);
        if (TryFitCircle2d(uv, out double cu3, out double cv3, out _))
            EvaluateCandidate(cu3, cv3);

        if (bestRms >= double.MaxValue) return false;
        anchor = bestAnchor;
        localRadius = bestR;
        phi = bestPhi;
        rms = bestRms;
        return true;
    }

    private static bool TrySolveConeLinearColumns(
        double[] u, double[] v, double[] t, int cols, out double cu, out double cv)
    {
        cu = cv = 0;
        var a = new double[cols, cols];
        var b = new double[cols];
        var row = new double[cols];

        for (int i = 0; i < u.Length; i++)
        {
            double ui = u[i], vi = v[i], ti = t[i];
            double rhs = ui * ui + vi * vi;
            row[0] = 2.0 * ui;
            row[1] = 2.0 * vi;
            row[2] = 1.0;
            if (cols >= 4) row[3] = ti;
            if (cols >= 5) row[4] = ti * ti;

            for (int r = 0; r < cols; r++)
            {
                b[r] += row[r] * rhs;
                for (int c = r; c < cols; c++)
                    a[r, c] += row[r] * row[c];
            }
        }
        Symmetrize(a, cols);
        if (!Fitters.Solve(a, b, out var x)) return false;
        if (!double.IsFinite(x[0]) || !double.IsFinite(x[1])) return false;
        cu = x[0];
        cv = x[1];
        return true;
    }

    private static void RecenterConeAnchor(Vec3 centroid, Vec3 axis, ref Vec3 anchor, ref double localRadius, double phi)
    {
        double dt = Vec3.Dot(centroid - anchor, axis);
        if (Math.Abs(dt) < 1e-12) return;
        anchor += axis * dt;
        localRadius += dt * Math.Tan(phi);
    }

    private static ApexFreeCone BuildApexFreeCone(
        IReadOnlyList<Vec3> pts, Vec3 anchor, Vec3 axis, double localRadius, double phi)
    {
        double cPhi = Math.Cos(phi), sPhi = Math.Sin(phi);
        double orthMax = 0, orthSum = 0;
        double radMax = 0, radSum = 0;
        double invCos = Math.Abs(cPhi) > 1e-9 ? 1.0 / Math.Abs(cPhi) : 1e9;

        for (int i = 0; i < pts.Count; i++)
        {
            var d = pts[i] - anchor;
            double t = Vec3.Dot(d, axis);
            double rho = (d - axis * t).Length;
            double orth = Math.Abs(cPhi * (rho - localRadius) - sPhi * t);
            double rad = orth * invCos;
            if (orth > orthMax) orthMax = orth;
            orthSum += orth;
            if (rad > radMax) radMax = rad;
            radSum += rad;
        }

        return new ApexFreeCone(
            anchor,
            axis,
            localRadius,
            phi,
            orthMax,
            orthSum / pts.Count,
            radMax,
            radSum / pts.Count);
    }

    // =========================================================================
    // 4. Centroid-Shifted Coope + Levenberg-Marquardt Sphere
    // =========================================================================

    public static SpherePrimitive? FitSphereLm(
        IReadOnlyList<Vec3> pts,
        double tol,
        double diag,
        bool enforceTolerance = true)
    {
        if (pts.Count < 6) return null;

        var centroid = Vec3.Mean(pts);
        int n = pts.Count;
        var q = new Vec3[n];
        for (int i = 0; i < n; i++) q[i] = pts[i] - centroid;

        // Centroid-shifted Coope 4x4 algebraic start: 2 c . q + k = |q|^2
        double a00 = 0, a01 = 0, a02 = 0, a03 = 0;
        double a11 = 0, a12 = 0, a13 = 0;
        double a22 = 0, a23 = 0, a33 = n;
        double b0 = 0, b1 = 0, b2 = 0, b3 = 0;
        for (int i = 0; i < n; i++)
        {
            double x = 2.0 * q[i].X, y = 2.0 * q[i].Y, z = 2.0 * q[i].Z;
            double rhs = q[i].X * q[i].X + q[i].Y * q[i].Y + q[i].Z * q[i].Z;
            a00 += x * x; a01 += x * y; a02 += x * z; a03 += x;
            a11 += y * y; a12 += y * z; a13 += y;
            a22 += z * z; a23 += z;
            b0 += x * rhs; b1 += y * rhs; b2 += z * rhs; b3 += rhs;
        }

        double[,] m =
        {
            { a00, a01, a02, a03 },
            { a01, a11, a12, a13 },
            { a02, a12, a22, a23 },
            { a03, a13, a23, a33 }
        };
        if (!Fitters.Solve(m, new[] { b0, b1, b2, b3 }, out var sol)) return null;

        var c = new Vec3(sol[0], sol[1], sol[2]);
        double rSq = sol[3] + Vec3.Dot(c, c);
        if (!double.IsFinite(rSq) || rSq <= 0) return null;
        double r = Math.Sqrt(rSq);
        if (!double.IsFinite(r) || r < 1e-6 || r > 10.0 * diag) return null;

        // Centroid-shifted Levenberg-Marquardt refinement minimizing sum((|q_i - c| - r)^2).
        double sse = SphereSse(q, c, r);
        double lambda = 1e-6;
        var h = new double[4, 4];
        var g = new double[4];
        var jRow = new double[4];

        for (int iter = 0; iter < 200; iter++)
        {
            Array.Clear(h);
            Array.Clear(g);
            int valid = 0;

            for (int i = 0; i < n; i++)
            {
                var d = q[i] - c;
                double dist = d.Length;
                if (dist < 1e-12) continue;

                double invD = 1.0 / dist;
                double res = dist - r;
                jRow[0] = -d.X * invD;
                jRow[1] = -d.Y * invD;
                jRow[2] = -d.Z * invD;
                jRow[3] = -1.0;

                for (int row = 0; row < 4; row++)
                {
                    double jr = jRow[row];
                    g[row] += jr * res;
                    for (int col = row; col < 4; col++)
                        h[row, col] += jr * jRow[col];
                }
                valid++;
            }

            if (valid < 4) break;
            Symmetrize(h, 4);

            bool accepted = false;
            for (int attempt = 0; attempt < 12; attempt++)
            {
                if (!SolveDampedNormalEquations(h, g, 4, lambda, out var delta))
                {
                    lambda *= 10.0;
                    if (lambda > 1e12) break;
                    continue;
                }

                double stepNorm = Math.Sqrt(
                    delta[0] * delta[0] + delta[1] * delta[1] +
                    delta[2] * delta[2] + delta[3] * delta[3]);
                if (stepNorm < 1e-12)
                {
                    accepted = true;
                    iter = 200;
                    break;
                }

                var cNew = new Vec3(c.X + delta[0], c.Y + delta[1], c.Z + delta[2]);
                double rNew = r + delta[3];
                if (!cNew.IsFinite || !double.IsFinite(rNew) || rNew < 1e-6 || rNew > 10.0 * diag)
                {
                    lambda *= 10.0;
                    continue;
                }

                double sseNew = SphereSse(q, cNew, rNew);
                if (double.IsFinite(sseNew) && sseNew < sse)
                {
                    double imp = sse - sseNew;
                    c = cNew;
                    r = rNew;
                    sse = sseNew;
                    lambda = Math.Max(lambda * 0.3, 1e-12);
                    accepted = true;
                    if (imp <= 1e-12 * Math.Max(sse, 1e-12))
                        iter = 200;
                    break;
                }

                lambda *= 10.0;
                if (lambda > 1e12) break;
            }

            if (!accepted) break;
        }

        var worldCenter = centroid + c;
        double maxErr = 0, sumErr = 0;
        for (int i = 0; i < n; i++)
        {
            double err = Math.Abs((pts[i] - worldCenter).Length - r);
            if (err > maxErr) maxErr = err;
            sumErr += err;
        }

        if (enforceTolerance && maxErr > tol) return null;
        return new SpherePrimitive
        {
            Center = worldCenter,
            Radius = r,
            FitMax = maxErr,
            FitMean = sumErr / n
        };
    }

    public static ClippedFitResult<SpherePrimitive>? FitSphereClipped(
        IReadOnlyList<Vec3> pts,
        double tol,
        double diag,
        double sigmaMultiplier = 3.0)
    {
        var result = FitWithSigmaClipping(
            pts.Count,
            minPoints: 6,
            indices =>
            {
                var subPts = new Vec3[indices.Count];
                for (int i = 0; i < indices.Count; i++) subPts[i] = pts[indices[i]];
                return FitSphereLm(subPts, tol, diag, enforceTolerance: false);
            },
            (sph, i) => Math.Abs(sph.DistanceTo(pts[i])),
            sigmaMultiplier);

        if (result is null || result.InlierMax > tol) return null;
        return result;
    }

    // =========================================================================
    // 5. Alternating-Sign Normal-Offset Spine-Circle + 7-DOF Damped GN Torus
    // =========================================================================

    public static TorusPrimitive? FitTorusNonlinear(
        IReadOnlyList<Vec3> pts,
        IReadOnlyList<Vec3> normals,
        double tol,
        double diag,
        bool allowPartial = true,
        TorusPrimitive? initial = null,
        bool enforceTolerance = true)
    {
        int minPts = allowPartial ? 24 : 32;
        if (pts.Count < minPts || normals.Count != pts.Count) return null;

        // Fast Gauss-image pre-filter: a torus curves in 2 independent normal directions,
        // so the centered normal covariance must have a non-trivial second eigenvalue (rejects
        // planes and near-planar facets in O(N) before running the offset grid search).
        {
            var meanN = Vec3.Mean(normals);
            double nxx = 0, nxy = 0, nxz = 0, nyy = 0, nyz = 0, nzz = 0;
            for (int i = 0; i < normals.Count; i++)
            {
                var d = normals[i] - meanN;
                nxx += d.X * d.X; nxy += d.X * d.Y; nxz += d.X * d.Z;
                nyy += d.Y * d.Y; nyz += d.Y * d.Z; nzz += d.Z * d.Z;
            }
            double invN = 1.0 / normals.Count;
            var (_, l1, _, _, _, _) = EigenSymmetric3x3(
                nxx * invN, nxy * invN, nxz * invN, nyy * invN, nyz * invN, nzz * invN);
            if (l1 < 5e-4) return null;
        }

        // Subsample deterministically to <= 256 points during the coarse offset grid search
        // so large regions stay fast, then refine 7-DOF GN and verify against ALL points.
        int nAll = pts.Count;
        int nSub = Math.Min(nAll, 256);
        var subPts = new Vec3[nSub];
        var subNorms = new Vec3[nSub];
        for (int i = 0; i < nSub; i++)
        {
            int idx = (int)((long)i * nAll / nSub);
            subPts[i] = pts[idx];
            subNorms[i] = normals[idx];
        }

        // Track best positive-shift (concave fillet) and best negative-shift (convex tube) seeds.
        (Vec3 C, Vec3 A, double R, double r, double Rms)? bestPos = null;
        (Vec3 C, Vec3 A, double R, double r, double Rms)? bestNeg = null;

        var shifted = new Vec3[nSub];
        var uv = new (double X, double Y)[nSub];

        // 24 log-spaced offset magnitudes in [0.015*diag, 1.2*diag], alternating +s and -s signs.
        const int Steps = 24;
        double sMin = Math.Max(1e-5, 0.015 * diag);
        double sMax = Math.Max(sMin * 2.0, 1.2 * diag);
        double logRatio = Math.Log(sMax / sMin) / (Steps - 1);

        for (int step = 0; step < Steps; step++)
        {
            double mag = sMin * Math.Exp(step * logRatio);
            for (int signIdx = 0; signIdx < 2; signIdx++)
            {
                double s = signIdx == 0 ? -mag : mag;
                for (int i = 0; i < nSub; i++)
                    shifted[i] = subPts[i] + subNorms[i] * s;

                // Fit exact 3D plane to shifted spine points via origin-shifted covariance eigensolve.
                if (!TryPlaneFrameFromPoints(shifted, out var cPlane, out var axis, out var e1, out var e2))
                    continue;

                for (int i = 0; i < nSub; i++)
                {
                    var rel = shifted[i] - cPlane;
                    uv[i] = (Vec3.Dot(rel, e1), Vec3.Dot(rel, e2));
                }

                if (!TryFitCircle2d(uv, out double cu, out double cv, out double majorR))
                    continue;
                if (majorR < 1e-6 || majorR > 10.0 * diag || mag >= 0.88 * majorR)
                    continue;

                var center = cPlane + e1 * cu + e2 * cv;
                double rms = TorusRms(subPts, center, axis, majorR, mag);
                if (!double.IsFinite(rms)) continue;

                if (s < 0)
                {
                    if (bestNeg is null || rms < bestNeg.Value.Rms)
                        bestNeg = (center, axis, majorR, mag, rms);
                }
                else
                {
                    if (bestPos is null || rms < bestPos.Value.Rms)
                        bestPos = (center, axis, majorR, mag, rms);
                }
            }
        }

        // Refinement sample (up to 1,024 strided points), then exact FitMax check on all points.
        IReadOnlyList<Vec3> refinePts = pts;
        if (nAll > 1024)
        {
            var rp = new Vec3[1024];
            for (int i = 0; i < 1024; i++) rp[i] = pts[(int)((long)i * nAll / 1024)];
            refinePts = rp;
        }

        var seeds = new List<(Vec3 C, Vec3 A, double R, double r)>(3);
        if (initial is not null)
            seeds.Add((initial.PointOnAxis, initial.Axis.Normalized(), initial.MajorRadius, initial.MinorRadius));
        if (bestNeg is { } bn)
            seeds.Add((bn.C, bn.A, bn.R, bn.r));
        if (bestPos is { } bp)
            seeds.Add((bp.C, bp.A, bp.R, bp.r));

        TorusPrimitive? best = null;
        double bestMax = double.MaxValue;
        double bestRms = double.MaxValue;

        foreach (var (c0, a0, rMaj0, rMin0) in seeds)
        {
            var refined = RefineTorus7Dof(refinePts, c0, a0, rMaj0, rMin0, diag);
            if (refined is null) continue;

            // Evaluate exact residuals on ALL vertices when refinement used a strided subset.
            if (!ReferenceEquals(refinePts, pts))
            {
                double maxAll = 0, sumAll = 0;
                for (int i = 0; i < nAll; i++)
                {
                    double err = Math.Abs(refined.DistanceTo(pts[i]));
                    if (err > maxAll) maxAll = err;
                    sumAll += err;
                }
                refined = refined with { FitMax = maxAll, FitMean = sumAll / nAll };
            }

            if (enforceTolerance && refined.FitMax > tol) continue;
            if (!IsValidTorusCandidate(pts, normals, refined, diag, allowPartial)) continue;

            double rms = TorusRms(subPts, refined.PointOnAxis, refined.Axis, refined.MajorRadius, refined.MinorRadius);
            if (refined.FitMax < bestMax - 1e-12 ||
                (Math.Abs(refined.FitMax - bestMax) <= 1e-12 && rms < bestRms))
            {
                bestMax = refined.FitMax;
                bestRms = rms;
                best = refined;
            }
        }

        return best;
    }

    public static ClippedFitResult<TorusPrimitive>? FitTorusClipped(
        IReadOnlyList<Vec3> pts,
        IReadOnlyList<Vec3> normals,
        double tol,
        double diag,
        bool allowPartial = true,
        double sigmaMultiplier = 3.0)
    {
        int minPts = allowPartial ? 20 : 32;
        var result = FitWithSigmaClipping(
            pts.Count,
            minPoints: minPts,
            indices =>
            {
                var subPts = new Vec3[indices.Count];
                var subNorms = new Vec3[indices.Count];
                for (int i = 0; i < indices.Count; i++)
                {
                    subPts[i] = pts[indices[i]];
                    subNorms[i] = normals[indices[i]];
                }
                return FitTorusNonlinear(subPts, subNorms, tol, diag, allowPartial, enforceTolerance: false);
            },
            (tor, i) => Math.Abs(tor.DistanceTo(pts[i])),
            sigmaMultiplier);

        if (result is null || result.InlierMax > tol) return null;
        return result;
    }

    internal static TorusPrimitive? RefineTorus7Dof(
        IReadOnlyList<Vec3> pts,
        Vec3 center,
        Vec3 axis,
        double majorR,
        double minorR,
        double diag,
        int maxIter = 60)
    {
        axis = axis.Normalized();
        if (axis.Length < 0.5 || majorR < 1e-6 || minorR < 1e-6 || minorR >= 0.88 * majorR)
            return null;

        double sse = TorusSse(pts, center, axis, majorR, minorR);
        if (!double.IsFinite(sse)) return null;

        double lambda = 1e-5;
        var h = new double[7, 7];
        var g = new double[7];
        var jRow = new double[7];

        for (int iter = 0; iter < maxIter; iter++)
        {
            var (e1, e2) = Fitters.Basis(axis);
            Array.Clear(h);
            Array.Clear(g);
            int valid = 0;

            for (int i = 0; i < pts.Count; i++)
            {
                var d = pts[i] - center;
                double z = Vec3.Dot(d, axis);
                var q = d - axis * z;
                double rho = q.Length;
                if (rho < 1e-12) continue;

                double w = rho - majorR;
                double s = Math.Sqrt(w * w + z * z);
                if (s < 1e-12) continue;

                var radial = q / rho;
                double alpha = w / s;
                double beta = z / s;
                double r1 = Vec3.Dot(radial, e1);
                double r2 = Vec3.Dot(radial, e2);
                double res = s - minorR;

                // Exact 7-DOF Jacobian: [dcx, dcy, dcz, dtx, dty, dR, dr]
                var dfdc = -(radial * alpha + axis * beta);
                double tiltScale = (majorR * z) / s;

                jRow[0] = dfdc.X;
                jRow[1] = dfdc.Y;
                jRow[2] = dfdc.Z;
                jRow[3] = tiltScale * r1;
                jRow[4] = tiltScale * r2;
                jRow[5] = -alpha;
                jRow[6] = -1.0;

                for (int row = 0; row < 7; row++)
                {
                    double jr = jRow[row];
                    g[row] += jr * res;
                    for (int col = row; col < 7; col++)
                        h[row, col] += jr * jRow[col];
                }
                valid++;
            }

            if (valid < 7) break;
            Symmetrize(h, 7);

            bool accepted = false;
            for (int attempt = 0; attempt < 12; attempt++)
            {
                if (!SolveDampedNormalEquations(h, g, 7, lambda, out var delta))
                {
                    lambda *= 10.0;
                    if (lambda > 1e12) break;
                    continue;
                }

                double stepNorm = 0;
                for (int k = 0; k < 7; k++) stepNorm += delta[k] * delta[k];
                stepNorm = Math.Sqrt(stepNorm);
                if (stepNorm < 1e-12)
                {
                    accepted = true;
                    iter = maxIter;
                    break;
                }

                var cNew = new Vec3(center.X + delta[0], center.Y + delta[1], center.Z + delta[2]);
                var aNew = (axis + e1 * delta[3] + e2 * delta[4]).Normalized();
                double rMajNew = majorR + delta[5];
                double rMinNew = minorR + delta[6];

                if (!cNew.IsFinite || aNew.Length < 0.5 ||
                    !double.IsFinite(rMajNew) || !double.IsFinite(rMinNew) ||
                    rMajNew < 1e-6 || rMajNew > 10.0 * diag ||
                    rMinNew < 1e-6 || rMinNew > diag ||
                    rMinNew >= 0.88 * rMajNew)
                {
                    lambda *= 10.0;
                    continue;
                }

                double sseNew = TorusSse(pts, cNew, aNew, rMajNew, rMinNew);
                if (double.IsFinite(sseNew) && sseNew < sse)
                {
                    double imp = sse - sseNew;
                    center = cNew;
                    axis = aNew;
                    majorR = rMajNew;
                    minorR = rMinNew;
                    sse = sseNew;
                    lambda = Math.Max(lambda * 0.3, 1e-12);
                    accepted = true;
                    if (imp <= 1e-12 * Math.Max(sse, 1e-12))
                        iter = maxIter;
                    break;
                }

                lambda *= 10.0;
                if (lambda > 1e12) break;
            }

            if (!accepted) break;
        }

        double maxErr = 0, sumErr = 0;
        for (int i = 0; i < pts.Count; i++)
        {
            var d = pts[i] - center;
            double z = Vec3.Dot(d, axis);
            double rho = (d - axis * z).Length;
            double err = Math.Abs(Math.Sqrt((rho - majorR) * (rho - majorR) + z * z) - minorR);
            if (err > maxErr) maxErr = err;
            sumErr += err;
        }

        return new TorusPrimitive
        {
            PointOnAxis = center,
            Axis = axis,
            MajorRadius = majorR,
            MinorRadius = minorR,
            FitMax = maxErr,
            FitMean = sumErr / pts.Count
        };
    }

    internal static TorusPrimitive? RefineTorusFixedAxis5Dof(
        IReadOnlyList<Vec3> pts,
        Vec3 center,
        Vec3 fixedAxis,
        double majorR,
        double minorR,
        double diag)
    {
        var a = fixedAxis.Normalized();
        if (a.Length < 0.5 || majorR < 1e-6 || minorR < 1e-6 || minorR >= 0.88 * majorR)
            return null;

        double sse = TorusSse(pts, center, a, majorR, minorR);
        double lambda = 1e-5;
        var h = new double[5, 5];
        var g = new double[5];
        var jRow = new double[5];

        for (int iter = 0; iter < 50; iter++)
        {
            Array.Clear(h);
            Array.Clear(g);
            int valid = 0;

            for (int i = 0; i < pts.Count; i++)
            {
                var d = pts[i] - center;
                double z = Vec3.Dot(d, a);
                var q = d - a * z;
                double rho = q.Length;
                if (rho < 1e-12) continue;

                double w = rho - majorR;
                double s = Math.Sqrt(w * w + z * z);
                if (s < 1e-12) continue;

                var radial = q / rho;
                double alpha = w / s;
                double beta = z / s;
                double res = s - minorR;
                var dfdc = -(radial * alpha + a * beta);

                jRow[0] = dfdc.X;
                jRow[1] = dfdc.Y;
                jRow[2] = dfdc.Z;
                jRow[3] = -alpha;
                jRow[4] = -1.0;

                for (int row = 0; row < 5; row++)
                {
                    double jr = jRow[row];
                    g[row] += jr * res;
                    for (int col = row; col < 5; col++)
                        h[row, col] += jr * jRow[col];
                }
                valid++;
            }

            if (valid < 5) break;
            Symmetrize(h, 5);

            bool accepted = false;
            for (int attempt = 0; attempt < 12; attempt++)
            {
                if (!SolveDampedNormalEquations(h, g, 5, lambda, out var delta))
                {
                    lambda *= 10.0;
                    if (lambda > 1e12) break;
                    continue;
                }

                var cNew = new Vec3(center.X + delta[0], center.Y + delta[1], center.Z + delta[2]);
                double rMajNew = majorR + delta[3];
                double rMinNew = minorR + delta[4];
                if (!cNew.IsFinite || rMajNew < 1e-6 || rMajNew > 10.0 * diag ||
                    rMinNew < 1e-6 || rMinNew > diag || rMinNew >= 0.88 * rMajNew)
                {
                    lambda *= 10.0;
                    continue;
                }

                double sseNew = TorusSse(pts, cNew, a, rMajNew, rMinNew);
                if (double.IsFinite(sseNew) && sseNew < sse)
                {
                    double imp = sse - sseNew;
                    center = cNew;
                    majorR = rMajNew;
                    minorR = rMinNew;
                    sse = sseNew;
                    lambda = Math.Max(lambda * 0.3, 1e-12);
                    accepted = true;
                    if (imp <= 1e-12 * Math.Max(sse, 1e-12)) iter = 50;
                    break;
                }

                lambda *= 10.0;
                if (lambda > 1e12) break;
            }
            if (!accepted) break;
        }

        double maxErr = 0, sumErr = 0;
        for (int i = 0; i < pts.Count; i++)
        {
            double err = Math.Abs(new TorusPrimitive
            {
                PointOnAxis = center, Axis = a, MajorRadius = majorR, MinorRadius = minorR
            }.DistanceTo(pts[i]));
            if (err > maxErr) maxErr = err;
            sumErr += err;
        }

        return new TorusPrimitive
        {
            PointOnAxis = center,
            Axis = a,
            MajorRadius = majorR,
            MinorRadius = minorR,
            FitMax = maxErr,
            FitMean = sumErr / pts.Count
        };
    }

    private static bool IsValidTorusCandidate(
        IReadOnlyList<Vec3> pts,
        IReadOnlyList<Vec3> normals,
        TorusPrimitive torus,
        double diag,
        bool allowPartial)
    {
        if (torus.MinorRadius < 1e-6 || torus.MinorRadius > diag) return false;
        if (torus.MajorRadius < 1e-6 || torus.MajorRadius > 10.0 * diag) return false;
        if (torus.MinorRadius >= 0.88 * torus.MajorRadius) return false;

        // Check consistent normal alignment (convex: dot > 0, concave fillet: dot < 0).
        int posCount = 0, negCount = 0;
        double sumAbsDot = 0;
        for (int i = 0; i < pts.Count; i++)
        {
            double dot = Vec3.Dot(normals[i], torus.NormalAt(pts[i]));
            sumAbsDot += Math.Abs(dot);
            if (dot >= 0) posCount++;
            else negCount++;
        }
        double meanAbsDot = sumAbsDot / pts.Count;
        double signMajority = (double)Math.Max(posCount, negCount) / pts.Count;
        if (meanAbsDot < 0.90 || signMajority < 0.85) return false;

        // Measure angular spans around the major circle (u) and minor tube cross-section (v).
        var (e1, e2) = Fitters.Basis(torus.Axis);
        var uAngles = new double[pts.Count];
        var vAngles = new double[pts.Count];
        for (int i = 0; i < pts.Count; i++)
        {
            var d = pts[i] - torus.PointOnAxis;
            double z = Vec3.Dot(d, torus.Axis);
            double x = Vec3.Dot(d, e1);
            double y = Vec3.Dot(d, e2);
            double rho = Math.Sqrt(x * x + y * y);
            uAngles[i] = Math.Atan2(y, x);
            vAngles[i] = Math.Atan2(z, rho - torus.MajorRadius);
        }

        double uSpan = AngularSpan(uAngles);
        double vSpan = AngularSpan(vAngles);

        if (!allowPartial)
            return uSpan >= 1.5 * Math.PI && vSpan >= 1.5 * Math.PI;

        // Partial toroidal fillet must curve meaningfully in BOTH major and minor directions
        // with at least 3 distinct v-rings (rejects 1-strip conical bands).
        if (uSpan < 0.45 || vSpan < 0.45) return false;
        Array.Sort(vAngles);
        int distinctV = 0;
        for (int i = 0; i < vAngles.Length; i++)
            if (i == 0 || vAngles[i] - vAngles[i - 1] > 1e-2) distinctV++;
        return distinctV >= 3;
    }

    private static double AngularSpan(double[] angles)
    {
        if (angles.Length < 2) return 0;
        var sorted = (double[])angles.Clone();
        Array.Sort(sorted);
        double maxGap = (sorted[0] + 2.0 * Math.PI) - sorted[^1];
        for (int i = 1; i < sorted.Length; i++)
        {
            double gap = sorted[i] - sorted[i - 1];
            if (gap > maxGap) maxGap = gap;
        }
        return Math.Clamp(2.0 * Math.PI - maxGap, 0.0, 2.0 * Math.PI);
    }

    // =========================================================================
    // 6. Centroid-Shifted 2D Circle Fitter (Kasa + LM Geometric Refinement)
    // =========================================================================

    public static bool TryFitCircle2d(
        IReadOnlyList<(double X, double Y)> pts,
        out double cx,
        out double cy,
        out double radius)
    {
        cx = cy = radius = 0;
        int n = pts.Count;
        if (n < 3) return false;

        double mx = 0, my = 0;
        for (int i = 0; i < n; i++) { mx += pts[i].X; my += pts[i].Y; }
        mx /= n; my /= n;

        double suu = 0, suv = 0, svv = 0, su = 0, sv = 0, suw = 0, svw = 0, sw = 0;
        for (int i = 0; i < n; i++)
        {
            double u = pts[i].X - mx;
            double v = pts[i].Y - my;
            double w = u * u + v * v;
            suu += u * u; suv += u * v; svv += v * v;
            su += u; sv += v;
            suw += u * w; svw += v * w; sw += w;
        }

        double[,] m = { { suu, suv, su }, { suv, svv, sv }, { su, sv, n } };
        if (!Fitters.Solve(m, new[] { -suw, -svw, -sw }, out var x)) return false;

        double lx = -0.5 * x[0];
        double ly = -0.5 * x[1];
        double r2 = lx * lx + ly * ly - x[2];
        if (!double.IsFinite(r2) || r2 <= 0) return false;
        double r = Math.Sqrt(r2);
        if (!double.IsFinite(r) || r < 1e-9) return false;

        // Geometric LM refinement (eliminates Kasa shrinkage bias on partial arcs).
        double sse = 0;
        for (int i = 0; i < n; i++)
        {
            double du = (pts[i].X - mx) - lx;
            double dv = (pts[i].Y - my) - ly;
            double res = Math.Sqrt(du * du + dv * dv) - r;
            sse += res * res;
        }

        double lambda = 1e-6;
        var h = new double[3, 3];
        var g = new double[3];

        for (int iter = 0; iter < 30; iter++)
        {
            Array.Clear(h);
            Array.Clear(g);
            int valid = 0;
            for (int i = 0; i < n; i++)
            {
                double du = (pts[i].X - mx) - lx;
                double dv = (pts[i].Y - my) - ly;
                double d = Math.Sqrt(du * du + dv * dv);
                if (d < 1e-12) continue;
                double j0 = -du / d, j1 = -dv / d, j2 = -1.0;
                double res = d - r;
                g[0] += j0 * res; g[1] += j1 * res; g[2] += j2 * res;
                h[0, 0] += j0 * j0; h[0, 1] += j0 * j1; h[0, 2] += j0 * j2;
                h[1, 1] += j1 * j1; h[1, 2] += j1 * j2;
                h[2, 2] += 1.0;
                valid++;
            }
            if (valid < 3) break;
            Symmetrize(h, 3);

            bool accepted = false;
            for (int attempt = 0; attempt < 10; attempt++)
            {
                if (!SolveDampedNormalEquations(h, g, 3, lambda, out var delta))
                {
                    lambda *= 10.0;
                    continue;
                }
                double stepNorm = Math.Sqrt(delta[0] * delta[0] + delta[1] * delta[1] + delta[2] * delta[2]);
                if (stepNorm < 1e-12) { accepted = true; iter = 30; break; }

                double nx = lx + delta[0], ny = ly + delta[1], nr = r + delta[2];
                if (!double.IsFinite(nr) || nr < 1e-9) { lambda *= 10.0; continue; }

                double sseNew = 0;
                for (int i = 0; i < n; i++)
                {
                    double du = (pts[i].X - mx) - nx;
                    double dv = (pts[i].Y - my) - ny;
                    double res = Math.Sqrt(du * du + dv * dv) - nr;
                    sseNew += res * res;
                }

                if (double.IsFinite(sseNew) && sseNew < sse)
                {
                    double imp = sse - sseNew;
                    lx = nx; ly = ny; r = nr; sse = sseNew;
                    lambda = Math.Max(lambda * 0.3, 1e-12);
                    accepted = true;
                    if (imp <= 1e-12 * Math.Max(sse, 1e-12)) iter = 30;
                    break;
                }
                lambda *= 10.0;
                if (lambda > 1e12) break;
            }
            if (!accepted) break;
        }

        cx = mx + lx;
        cy = my + ly;
        radius = r;
        return double.IsFinite(cx) && double.IsFinite(cy) && double.IsFinite(radius) && radius > 1e-9;
    }

    // =========================================================================
    // 7. Linear Algebra & Geometric Helpers (Clean-Room)
    // =========================================================================

    /// <summary>
    /// Exact 3x3 real symmetric eigensolver using cyclic Jacobi rotations.
    /// Returns eigenvalues sorted ascending (<c>L0 &lt;= L1 &lt;= L2</c>) and corresponding
    /// orthonormal eigenvectors (<c>V0, V1, V2</c>).
    /// </summary>
    public static (double L0, double L1, double L2, Vec3 V0, Vec3 V1, Vec3 V2) EigenSymmetric3x3(
        double a00, double a01, double a02, double a11, double a12, double a22)
    {
        double[,] a =
        {
            { a00, a01, a02 },
            { a01, a11, a12 },
            { a02, a12, a22 }
        };
        double[,] v =
        {
            { 1, 0, 0 },
            { 0, 1, 0 },
            { 0, 0, 1 }
        };

        double scale = Math.Max(
            Math.Max(Math.Abs(a00), Math.Max(Math.Abs(a11), Math.Abs(a22))),
            Math.Max(Math.Abs(a01), Math.Max(Math.Abs(a02), Math.Abs(a12))));
        double eps = 1e-15 * Math.Max(scale, 1.0);

        for (int sweep = 0; sweep < 50; sweep++)
        {
            double offMax = Math.Max(Math.Abs(a[0, 1]), Math.Max(Math.Abs(a[0, 2]), Math.Abs(a[1, 2])));
            if (offMax <= eps) break;

            for (int p = 0; p < 2; p++)
            {
                for (int q = p + 1; q < 3; q++)
                {
                    double apq = a[p, q];
                    if (Math.Abs(apq) <= eps) continue;

                    double tau = (a[q, q] - a[p, p]) / (2.0 * apq);
                    double t = tau >= 0
                        ? 1.0 / (tau + Math.Sqrt(1.0 + tau * tau))
                        : -1.0 / (-tau + Math.Sqrt(1.0 + tau * tau));
                    double c = 1.0 / Math.Sqrt(1.0 + t * t);
                    double s = t * c;

                    double app = a[p, p], aqq = a[q, q];
                    a[p, p] = app - t * apq;
                    a[q, q] = aqq + t * apq;
                    a[p, q] = a[q, p] = 0.0;

                    int r = 3 - p - q;
                    double arp = a[r, p], arq = a[r, q];
                    a[r, p] = a[p, r] = c * arp - s * arq;
                    a[r, q] = a[q, r] = s * arp + c * arq;

                    for (int row = 0; row < 3; row++)
                    {
                        double vrp = v[row, p], vrq = v[row, q];
                        v[row, p] = c * vrp - s * vrq;
                        v[row, q] = s * vrp + c * vrq;
                    }
                }
            }
        }

        var evals = new[] { a[0, 0], a[1, 1], a[2, 2] };
        var evecs = new[]
        {
            new Vec3(v[0, 0], v[1, 0], v[2, 0]).Normalized(),
            new Vec3(v[0, 1], v[1, 1], v[2, 1]).Normalized(),
            new Vec3(v[0, 2], v[1, 2], v[2, 2]).Normalized()
        };

        // Sort ascending by eigenvalue (deterministic 3-element network).
        if (evals[0] > evals[1]) { (evals[0], evals[1]) = (evals[1], evals[0]); (evecs[0], evecs[1]) = (evecs[1], evecs[0]); }
        if (evals[1] > evals[2]) { (evals[1], evals[2]) = (evals[2], evals[1]); (evecs[1], evecs[2]) = (evecs[2], evecs[1]); }
        if (evals[0] > evals[1]) { (evals[0], evals[1]) = (evals[1], evals[0]); (evecs[0], evecs[1]) = (evecs[1], evecs[0]); }

        return (evals[0], evals[1], evals[2], evecs[0], evecs[1], evecs[2]);
    }

    internal static bool SolveDampedNormalEquations(
        double[,] h, double[] g, int n, double lambda, out double[] delta)
    {
        var a = new double[n, n];
        var rhs = new double[n];
        for (int i = 0; i < n; i++)
        {
            rhs[i] = -g[i];
            for (int j = 0; j < n; j++)
                a[i, j] = h[i, j];
            double diag = Math.Max(Math.Abs(h[i, i]), 1e-8);
            a[i, i] += lambda * diag;
        }

        if (TrySolveCholesky(a, rhs, n, out delta))
            return true;

        return Fitters.Solve(a, rhs, out delta);
    }

    private static bool TrySolveCholesky(double[,] a, double[] b, int n, out double[] x)
    {
        x = new double[n];
        var l = new double[n, n];

        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j <= i; j++)
            {
                double sum = a[i, j];
                for (int k = 0; k < j; k++) sum -= l[i, k] * l[j, k];

                if (i == j)
                {
                    if (sum <= 1e-18 || !double.IsFinite(sum)) return false;
                    l[i, j] = Math.Sqrt(sum);
                }
                else
                {
                    l[i, j] = sum / l[j, j];
                }
            }
        }

        var y = new double[n];
        for (int i = 0; i < n; i++)
        {
            double sum = b[i];
            for (int k = 0; k < i; k++) sum -= l[i, k] * y[k];
            y[i] = sum / l[i, i];
        }

        for (int i = n - 1; i >= 0; i--)
        {
            double sum = y[i];
            for (int k = i + 1; k < n; k++) sum -= l[k, i] * x[k];
            x[i] = sum / l[i, i];
            if (!double.IsFinite(x[i])) return false;
        }
        return true;
    }

    private static void Symmetrize(double[,] m, int n)
    {
        for (int r = 0; r < n; r++)
            for (int c = r + 1; c < n; c++)
                m[c, r] = m[r, c];
    }

    private static Vec3 ProjectAnchorToCentroidPlane(Vec3 anchor, Vec3 axis, Vec3 centroid) =>
        anchor + axis * Vec3.Dot(centroid - anchor, axis);

    internal static bool TryCircleOnAxis(
        IReadOnlyList<Vec3> pts, Vec3 centroid, Vec3 axis, double diag,
        out Vec3 anchor, out double radius, out double rms)
    {
        anchor = centroid;
        radius = 0;
        rms = double.MaxValue;

        var (e1, e2) = Fitters.Basis(axis);
        var uv = new (double X, double Y)[pts.Count];
        for (int i = 0; i < pts.Count; i++)
        {
            var q = pts[i] - centroid;
            uv[i] = (Vec3.Dot(q, e1), Vec3.Dot(q, e2));
        }

        if (!TryFitCircle2d(uv, out double cu, out double cv, out double r)) return false;
        if (r < 1e-6 || r > 10.0 * diag) return false;

        anchor = centroid + e1 * cu + e2 * cv;
        radius = r;
        rms = CylinderRms(pts, anchor, axis, r);
        return double.IsFinite(rms);
    }

    private static bool TryNormalNullEigenAxis(IReadOnlyList<Vec3> normals, out Vec3 axis)
    {
        axis = Vec3.Zero;
        if (normals.Count < 3) return false;
        double sxx = 0, sxy = 0, sxz = 0, syy = 0, syz = 0, szz = 0;
        for (int i = 0; i < normals.Count; i++)
        {
            var n = normals[i];
            sxx += n.X * n.X; sxy += n.X * n.Y; sxz += n.X * n.Z;
            syy += n.Y * n.Y; syz += n.Y * n.Z; szz += n.Z * n.Z;
        }
        var (_, _, _, v0, _, _) = EigenSymmetric3x3(sxx, sxy, sxz, syy, syz, szz);
        axis = v0;
        return axis.Length > 0.5;
    }

    private static bool TryNormalCrossAxis(IReadOnlyList<Vec3> normals, out Vec3 axis)
    {
        axis = Vec3.Zero;
        int n = normals.Count;
        if (n < 3) return false;

        int stride = Math.Max(1, n / 48);
        var refAxis = Vec3.Zero;
        var sum = Vec3.Zero;
        int count = 0;

        for (int i = 0; i < n; i += stride)
        {
            for (int j = i + stride; j < n; j += stride)
            {
                var c = Vec3.Cross(normals[i], normals[j]);
                double len = c.Length;
                if (len < 0.1) continue;
                var u = c / len;
                if (count == 0) refAxis = u;
                else if (Vec3.Dot(u, refAxis) < 0) u = -u;
                sum += u * len;
                count++;
            }
        }
        if (count == 0 || sum.Length < 1e-9) return false;
        axis = sum.Normalized();
        return true;
    }

    private static bool TryConeAxisFromCenteredNormals(IReadOnlyList<Vec3> normals, out Vec3 axis)
    {
        axis = Vec3.Zero;
        if (normals.Count < 3) return false;
        var mean = Vec3.Mean(normals);
        double sxx = 0, sxy = 0, sxz = 0, syy = 0, syz = 0, szz = 0;
        for (int i = 0; i < normals.Count; i++)
        {
            var d = normals[i] - mean;
            sxx += d.X * d.X; sxy += d.X * d.Y; sxz += d.X * d.Z;
            syy += d.Y * d.Y; syz += d.Y * d.Z; szz += d.Z * d.Z;
        }
        var (_, _, _, v0, _, _) = EigenSymmetric3x3(sxx, sxy, sxz, syy, syz, szz);
        axis = v0;
        return axis.Length > 0.5;
    }

    private static bool TryPrincipalPointAxes(
        IReadOnlyList<Vec3> pts, Vec3 centroid, out Vec3 v0, out Vec3 v1, out Vec3 v2)
    {
        v0 = v1 = v2 = Vec3.Zero;
        if (pts.Count < 3) return false;
        double sxx = 0, sxy = 0, sxz = 0, syy = 0, syz = 0, szz = 0;
        for (int i = 0; i < pts.Count; i++)
        {
            var d = pts[i] - centroid;
            sxx += d.X * d.X; sxy += d.X * d.Y; sxz += d.X * d.Z;
            syy += d.Y * d.Y; syz += d.Y * d.Z; szz += d.Z * d.Z;
        }
        (_, _, _, v0, v1, v2) = EigenSymmetric3x3(sxx, sxy, sxz, syy, syz, szz);
        return v0.Length > 0.5 && v2.Length > 0.5;
    }

    private static bool TryPlaneFrameFromPoints(
        IReadOnlyList<Vec3> pts, out Vec3 centroid, out Vec3 normal, out Vec3 e1, out Vec3 e2)
    {
        centroid = Vec3.Mean(pts);
        if (!TryPrincipalPointAxes(pts, centroid, out normal, out e1, out e2))
            return false;
        return true;
    }

    private static double CylinderSse(IReadOnlyList<Vec3> pts, Vec3 anchor, Vec3 axis, double radius)
    {
        double sse = 0;
        for (int i = 0; i < pts.Count; i++)
        {
            var d = pts[i] - anchor;
            double t = Vec3.Dot(d, axis);
            double rho = (d - axis * t).Length;
            double e = rho - radius;
            sse += e * e;
        }
        return sse;
    }

    private static double CylinderRms(IReadOnlyList<Vec3> pts, Vec3 anchor, Vec3 axis, double radius) =>
        Math.Sqrt(CylinderSse(pts, anchor, axis, radius) / pts.Count);

    private static void EvaluateCylinderStats(
        IReadOnlyList<Vec3> pts, Vec3 anchor, Vec3 axis, double radius,
        out double maxErr, out double meanErr)
    {
        maxErr = 0;
        double sum = 0;
        for (int i = 0; i < pts.Count; i++)
        {
            var d = pts[i] - anchor;
            double t = Vec3.Dot(d, axis);
            double rho = (d - axis * t).Length;
            double err = Math.Abs(rho - radius);
            if (err > maxErr) maxErr = err;
            sum += err;
        }
        meanErr = sum / pts.Count;
    }

    private static double ConeOrthogonalSse(
        IReadOnlyList<Vec3> pts, Vec3 anchor, Vec3 axis, double localRadius, double phi)
    {
        double cPhi = Math.Cos(phi), sPhi = Math.Sin(phi);
        double sse = 0;
        for (int i = 0; i < pts.Count; i++)
        {
            var d = pts[i] - anchor;
            double t = Vec3.Dot(d, axis);
            double rho = (d - axis * t).Length;
            double e = cPhi * (rho - localRadius) - sPhi * t;
            sse += e * e;
        }
        return sse;
    }

    private static double ConeOrthogonalRms(
        IReadOnlyList<Vec3> pts, Vec3 anchor, Vec3 axis, double localRadius, double phi) =>
        Math.Sqrt(ConeOrthogonalSse(pts, anchor, axis, localRadius, phi) / pts.Count);

    private static double SphereSse(Vec3[] shiftedPts, Vec3 c, double r)
    {
        double sse = 0;
        for (int i = 0; i < shiftedPts.Length; i++)
        {
            double e = (shiftedPts[i] - c).Length - r;
            sse += e * e;
        }
        return sse;
    }

    private static double TorusSse(
        IReadOnlyList<Vec3> pts, Vec3 center, Vec3 axis, double majorR, double minorR)
    {
        double sse = 0;
        for (int i = 0; i < pts.Count; i++)
        {
            var d = pts[i] - center;
            double z = Vec3.Dot(d, axis);
            double rho = (d - axis * z).Length;
            double w = rho - majorR;
            double e = Math.Sqrt(w * w + z * z) - minorR;
            sse += e * e;
        }
        return sse;
    }

    private static double TorusRms(
        IReadOnlyList<Vec3> pts, Vec3 center, Vec3 axis, double majorR, double minorR) =>
        Math.Sqrt(TorusSse(pts, center, axis, majorR, minorR) / pts.Count);
}
