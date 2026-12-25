using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Seg;

/// <summary>
/// O(1) incremental plane moments shifted to an arbitrary seed origin, avoiding catastrophic
/// cancellation when coordinates lie far from the world origin.
/// </summary>
public struct OriginShiftedPlaneMoments
{
    public Vec3 Origin { get; private set; }
    public int Count { get; private set; }

    private double _sx, _sy, _sz;
    private double _sxx, _sxy, _sxz, _syy, _syz, _szz;

    public OriginShiftedPlaneMoments(Vec3 origin)
    {
        Origin = origin;
        Count = 0;
        _sx = _sy = _sz = 0;
        _sxx = _sxy = _sxz = _syy = _syz = _szz = 0;
    }

    public void Add(Vec3 p)
    {
        if (Count == 0 && Origin == Vec3.Zero) Origin = p;
        double dx = p.X - Origin.X;
        double dy = p.Y - Origin.Y;
        double dz = p.Z - Origin.Z;
        _sx += dx; _sy += dy; _sz += dz;
        _sxx += dx * dx; _sxy += dx * dy; _sxz += dx * dz;
        _syy += dy * dy; _syz += dy * dz; _szz += dz * dz;
        Count++;
    }

    public void Remove(Vec3 p)
    {
        if (Count <= 0) return;
        double dx = p.X - Origin.X;
        double dy = p.Y - Origin.Y;
        double dz = p.Z - Origin.Z;
        _sx -= dx; _sy -= dy; _sz -= dz;
        _sxx -= dx * dx; _sxy -= dx * dy; _sxz -= dx * dz;
        _syy -= dy * dy; _syz -= dy * dz; _szz -= dz * dz;
        Count--;
    }

    public readonly bool TryFitPlane(
        out Vec3 centroid,
        out Vec3 normal,
        out Vec3 uAxis,
        out Vec3 vAxis,
        out double rms)
    {
        centroid = Origin;
        normal = uAxis = vAxis = Vec3.Zero;
        rms = double.MaxValue;
        if (Count < 3) return false;

        double inv = 1.0 / Count;
        double mx = _sx * inv, my = _sy * inv, mz = _sz * inv;
        double cxx = Math.Max(0.0, _sxx * inv - mx * mx);
        double cxy = _sxy * inv - mx * my;
        double cxz = _sxz * inv - mx * mz;
        double cyy = Math.Max(0.0, _syy * inv - my * my);
        double cyz = _syz * inv - my * mz;
        double czz = Math.Max(0.0, _szz * inv - mz * mz);

        var (l0, _, _, v0, v1, v2) = NonlinearFitters.EigenSymmetric3x3(cxx, cxy, cxz, cyy, cyz, czz);
        if (v0.Length < 0.5) return false;

        centroid = new Vec3(Origin.X + mx, Origin.Y + my, Origin.Z + mz);
        normal = v0;
        uAxis = v2;
        vAxis = v1;
        rms = Math.Sqrt(Math.Max(0.0, l0));
        return true;
    }
}

/// <summary>
/// Local quadratic height-surface fit <c>h(u, v) = c0 + c1*u + c2*v + c3*u^2 + c4*u*v + c5*v^2</c>
/// in a patch's intrinsic TLS plane frame. Separates noisy flat surfaces from genuinely curved
/// strips (<see cref="IsCurved"/>).
/// </summary>
public sealed record HeightQuadricFit(
    Vec3 Centroid,
    Vec3 Normal,
    Vec3 UAxis,
    Vec3 VAxis,
    double PlaneRms,
    double QuadricRms,
    double Sagitta,
    bool IsCurved);

/// <summary>Result of a validated 2-plane EM split over a triangle patch.</summary>
public sealed record TwoPlaneSplitResult(
    int[] TrianglesA,
    PlanePrimitive PlaneA,
    int[] TrianglesB,
    PlanePrimitive PlaneB,
    double SinglePlaneRms,
    double SingleQuadricRms,
    double TwoPlaneRms);

/// <summary>
/// Local quadratic height-surface curvature discrimination and post-grow 2-plane EM splitting.
/// </summary>
public static class HeightSurfaceFitter
{
    public static HeightQuadricFit? FitHeightQuadric(IReadOnlyList<Vec3> pts)
    {
        if (pts.Count < 6) return null;

        var moments = new OriginShiftedPlaneMoments(pts[0]);
        for (int i = 0; i < pts.Count; i++) moments.Add(pts[i]);
        if (!moments.TryFitPlane(out var centroid, out var normal, out var uAxis, out var vAxis, out double planeRms))
            return null;

        int n = pts.Count;
        var us = new double[n];
        var vs = new double[n];
        var hs = new double[n];
        double scaleU = 0, scaleV = 0;

        for (int i = 0; i < n; i++)
        {
            var rel = pts[i] - centroid;
            double u = Vec3.Dot(rel, uAxis);
            double v = Vec3.Dot(rel, vAxis);
            double h = Vec3.Dot(rel, normal);
            us[i] = u;
            vs[i] = v;
            hs[i] = h;
            double au = Math.Abs(u), av = Math.Abs(v);
            if (au > scaleU) scaleU = au;
            if (av > scaleV) scaleV = av;
        }

        if (scaleU < 1e-12 && scaleV < 1e-12)
        {
            return new HeightQuadricFit(centroid, normal, uAxis, vAxis, planeRms, planeRms, 0.0, IsCurved: false);
        }

        // Anisotropic normalization preserves full condition number even on 2000:1 aspect-ratio
        // extrusion fillet strips (e.g. 1000 mm long x 0.5 mm wide).
        double invU = scaleU > 1e-12 ? 1.0 / scaleU : 0.0;
        double invV = scaleV > 1e-12 ? 1.0 / scaleV : 0.0;
        var aMat = new double[6, 6];
        var rhs = new double[6];
        var row = new double[6];

        for (int i = 0; i < n; i++)
        {
            double u = us[i] * invU;
            double v = vs[i] * invV;
            double h = hs[i];

            row[0] = 1.0;
            row[1] = u;
            row[2] = v;
            row[3] = u * u;
            row[4] = u * v;
            row[5] = v * v;

            for (int r = 0; r < 6; r++)
            {
                rhs[r] += row[r] * h;
                for (int c = r; c < 6; c++)
                    aMat[r, c] += row[r] * row[c];
            }
        }
        for (int r = 0; r < 6; r++)
            for (int c = r + 1; c < 6; c++)
                aMat[c, r] = aMat[r, c];

        // Light diagonal ridge only if the 6x6 system is rank-deficient (e.g., 1D strip where v = const).
        if (!Fitters.Solve(aMat, rhs, out var coeff))
        {
            for (int i = 0; i < 6; i++) aMat[i, i] += 1e-12 * n;
            if (!Fitters.Solve(aMat, rhs, out coeff))
            {
                return new HeightQuadricFit(centroid, normal, uAxis, vAxis, planeRms, planeRms, 0.0, IsCurved: false);
            }
        }

        double quadSse = 0;
        double minQuad = double.MaxValue, maxQuad = double.MinValue;
        for (int i = 0; i < n; i++)
        {
            double u = us[i] * invU;
            double v = vs[i] * invV;
            double qPart = coeff[3] * u * u + coeff[4] * u * v + coeff[5] * v * v;
            double pred = coeff[0] + coeff[1] * u + coeff[2] * v + qPart;
            double err = hs[i] - pred;
            quadSse += err * err;

            if (qPart < minQuad) minQuad = qPart;
            if (qPart > maxQuad) maxQuad = qPart;
        }

        double quadRms = Math.Sqrt(quadSse / n);
        double sagitta = Math.Max(0.0, maxQuad - minQuad);

        // Curvature discrimination: a genuinely curved strip has plane RMS >= 2x quadric RMS
        // and quadratic sagitta >= 4x quadric RMS (separates noisy flats from true curved strips).
        double effectiveQuadRms = Math.Max(quadRms, 1e-12);
        bool isCurved = sagitta > 1e-7 &&
                        planeRms >= 2.0 * effectiveQuadRms &&
                        sagitta >= 4.0 * effectiveQuadRms;

        return new HeightQuadricFit(centroid, normal, uAxis, vAxis, planeRms, quadRms, sagitta, isCurved);
    }

    /// <summary>
    /// Post-grow 2-plane Expectation-Maximization split over a triangle region.
    /// Strictly accepted ONLY when 2 planes clearly beat BOTH a single plane AND a single
    /// smooth quadratic height surface (preventing smooth curved strips from being cleaved into
    /// two flat facets), both halves meet <paramref name="tol"/>, and the two planes are genuinely
    /// distinct.
    /// </summary>
    public static TwoPlaneSplitResult? TrySplitTwoPlanes(
        MeshData mesh,
        int[] triangles,
        double tol,
        int minHalfTriangles = 2)
    {
        if (triangles.Length < Math.Max(6, minHalfTriangles * 2)) return null;

        // Collect unique vertices for single-plane & single-quadric baseline.
        var uniquePts = UniqueVertices(mesh, triangles);
        if (uniquePts.Count < 6) return null;

        var quadric = FitHeightQuadric(uniquePts);
        if (quadric is null) return null;

        double rmsOne = quadric.PlaneRms;
        double quadRms = quadric.QuadricRms;
        if (rmsOne <= tol * 0.25) return null; // already flat enough as 1 plane

        int m = triangles.Length;
        var centroids = new Vec3[m];
        var triNormals = new Vec3[m];
        for (int i = 0; i < m; i++)
        {
            centroids[i] = mesh.Centroid(triangles[i]);
            triNormals[i] = mesh.Normal(triangles[i]);
        }

        // Build 3 deterministic initializations: residual-sign, normal-lean, and in-plane spatial split.
        var initSplits = new List<bool[]>(3);

        // 1) Residual-sign split against the single plane
        var initResid = new bool[m];
        for (int i = 0; i < m; i++)
            initResid[i] = Vec3.Dot(centroids[i] - quadric.Centroid, quadric.Normal) >= 0;
        initSplits.Add(initResid);

        // 2) Normal-lean split along dominant normal covariance direction
        var meanN = Vec3.Mean(triNormals);
        double nxx = 0, nxy = 0, nxz = 0, nyy = 0, nyz = 0, nzz = 0;
        for (int i = 0; i < m; i++)
        {
            var d = triNormals[i] - meanN;
            nxx += d.X * d.X; nxy += d.X * d.Y; nxz += d.X * d.Z;
            nyy += d.Y * d.Y; nyz += d.Y * d.Z; nzz += d.Z * d.Z;
        }
        var (_, _, _, _, _, nMajor) = NonlinearFitters.EigenSymmetric3x3(nxx, nxy, nxz, nyy, nyz, nzz);
        if (nMajor.Length > 0.5)
        {
            var proj = new double[m];
            for (int i = 0; i < m; i++) proj[i] = Vec3.Dot(triNormals[i] - meanN, nMajor);
            double med = Median(proj);
            var initNorm = new bool[m];
            for (int i = 0; i < m; i++) initNorm[i] = proj[i] >= med;
            initSplits.Add(initNorm);
        }

        // 3) Spatial split along the largest in-plane principal axis
        {
            var uProj = new double[m];
            for (int i = 0; i < m; i++) uProj[i] = Vec3.Dot(centroids[i] - quadric.Centroid, quadric.UAxis);
            double med = Median(uProj);
            var initSpatial = new bool[m];
            for (int i = 0; i < m; i++) initSpatial[i] = uProj[i] >= med;
            initSplits.Add(initSpatial);
        }

        bool[]? bestLabels = null;
        double bestRmsTwo = double.MaxValue;
        PlanePrimitive? bestPA = null, bestPB = null;
        int[]? bestTrisA = null, bestTrisB = null;

        foreach (var seedLabels in initSplits)
        {
            var labels = (bool[])seedLabels.Clone();
            PlanePrimitive? pA = null, pB = null;

            for (int iter = 0; iter < 20; iter++)
            {
                var momA = new OriginShiftedPlaneMoments();
                var momB = new OriginShiftedPlaneMoments();
                int cntA = 0, cntB = 0;
                for (int i = 0; i < m; i++)
                {
                    int t = triangles[i];
                    if (!labels[i])
                    {
                        momA.Add(mesh.V0(t)); momA.Add(mesh.V1(t)); momA.Add(mesh.V2(t));
                        cntA++;
                    }
                    else
                    {
                        momB.Add(mesh.V0(t)); momB.Add(mesh.V1(t)); momB.Add(mesh.V2(t));
                        cntB++;
                    }
                }
                if (cntA < minHalfTriangles || cntB < minHalfTriangles) { pA = pB = null; break; }

                if (!momA.TryFitPlane(out var cA, out var nA, out _, out _, out _) ||
                    !momB.TryFitPlane(out var cB, out var nB, out _, out _, out _))
                {
                    pA = pB = null;
                    break;
                }

                // Orient normals consistently with average triangle normal of each half.
                var avgA = Vec3.Zero; var avgB = Vec3.Zero;
                for (int i = 0; i < m; i++)
                {
                    if (!labels[i]) avgA += triNormals[i];
                    else avgB += triNormals[i];
                }
                if (Vec3.Dot(nA, avgA) < 0) nA = -nA;
                if (Vec3.Dot(nB, avgB) < 0) nB = -nB;

                pA = new PlanePrimitive { Point = cA, Normal = nA };
                pB = new PlanePrimitive { Point = cB, Normal = nB };

                // E-step: assign each triangle to the closer plane (using max vertex distance + centroid
                // distance so crease-adjacent triangles snap cleanly to their true side).
                bool changed = false;
                for (int i = 0; i < m; i++)
                {
                    int t = triangles[i];
                    double dA = TriPlaneScore(mesh, t, pA, triNormals[i], tol);
                    double dB = TriPlaneScore(mesh, t, pB, triNormals[i], tol);
                    bool assignB = dB < dA;
                    if (assignB != labels[i]) { labels[i] = assignB; changed = true; }
                }
                if (!changed) break;
            }

            if (pA is null || pB is null) continue;

            var listA = new List<int>(m);
            var listB = new List<int>(m);
            for (int i = 0; i < m; i++)
            {
                if (!labels[i]) listA.Add(triangles[i]);
                else listB.Add(triangles[i]);
            }

            if (listA.Count < minHalfTriangles || listB.Count < minHalfTriangles) continue;
            double minorShare = (double)Math.Min(listA.Count, listB.Count) / m;
            if (minorShare < 0.08) continue;

            var trisA = listA.ToArray();
            var trisB = listB.ToArray();
            var ptsA = UniqueVertices(mesh, trisA);
            var ptsB = UniqueVertices(mesh, trisB);

            var fitA = Fitters.FitPlane(ptsA, tol);
            var fitB = Fitters.FitPlane(ptsB, tol);
            if (fitA is null || fitB is null) continue;

            double sseTwo = 0;
            for (int i = 0; i < ptsA.Count; i++) { double d = fitA.DistanceTo(ptsA[i]); sseTwo += d * d; }
            for (int i = 0; i < ptsB.Count; i++) { double d = fitB.DistanceTo(ptsB[i]); sseTwo += d * d; }
            double rmsTwo = Math.Sqrt(sseTwo / (ptsA.Count + ptsB.Count));

            if (rmsTwo < bestRmsTwo)
            {
                bestRmsTwo = rmsTwo;
                bestLabels = labels;
                bestPA = fitA;
                bestPB = fitB;
                bestTrisA = trisA;
                bestTrisB = trisB;
            }
        }

        if (bestLabels is null || bestPA is null || bestPB is null || bestTrisA is null || bestTrisB is null)
            return null;

        // Strict acceptance gates:
        // 1) Two planes must clearly beat one plane (rmsTwo < 0.72 * rmsOne).
        if (bestRmsTwo >= 0.72 * rmsOne) return null;

        // 2) Two planes must clearly beat a single smooth quadratic height surface!
        //    On a smooth curved arc, quadRms << bestRmsTwo (rejects splitting cylinders/fillets);
        //    on a sharp 2-plane roof/crease, bestRmsTwo << quadRms (accepts cleanly).
        if (bestRmsTwo >= 0.75 * quadRms) return null;

        // 3) Planes must be genuinely distinct: either angular tilt >= 0.5 deg or offset step,
        //    and 90th-percentile cross-plane separation >= max(6 * rmsTwo, tol).
        double angleDeg = MeshTopology.UnsignedDihedralRad(bestPA.Normal, bestPB.Normal) * 180.0 / Math.PI;
        var vA = UniqueVertices(mesh, bestTrisA);
        var vB = UniqueVertices(mesh, bestTrisB);
        var crossDists = new double[vA.Count + vB.Count];
        for (int i = 0; i < vA.Count; i++) crossDists[i] = Math.Abs(bestPB.DistanceTo(vA[i]));
        for (int i = 0; i < vB.Count; i++) crossDists[vA.Count + i] = Math.Abs(bestPA.DistanceTo(vB[i]));
        Array.Sort(crossDists);
        double p90Apart = crossDists[(int)(0.90 * (crossDists.Length - 1))];

        if (p90Apart < Math.Max(6.0 * bestRmsTwo, tol)) return null;
        if (angleDeg < 0.5 && p90Apart < 2.0 * tol) return null;

        // 4) Neither resulting half may itself be a genuinely curved strip (prevents cleaving a
        //    rounded corner or fillet into two flat planes under a coarse mesh-wide tolerance).
        var quadA = FitHeightQuadric(vA);
        var quadB = FitHeightQuadric(vB);
        if ((quadA is not null && quadA.IsCurved) || (quadB is not null && quadB.IsCurved))
            return null;

        return new TwoPlaneSplitResult(
            bestTrisA,
            bestPA with { SourceTriangles = bestTrisA.Length },
            bestTrisB,
            bestPB with { SourceTriangles = bestTrisB.Length },
            rmsOne,
            quadRms,
            bestRmsTwo);
    }

    private static double TriPlaneScore(MeshData mesh, int t, PlanePrimitive plane, Vec3 triNormal, double tol)
    {
        double d0 = Math.Abs(plane.DistanceTo(mesh.V0(t)));
        double d1 = Math.Abs(plane.DistanceTo(mesh.V1(t)));
        double d2 = Math.Abs(plane.DistanceTo(mesh.V2(t)));
        double posErr = (d0 + d1 + d2) / 3.0;
        double normalMismatch = 1.0 - Math.Abs(Vec3.Dot(triNormal, plane.Normal));
        return posErr + 0.5 * tol * normalMismatch;
    }

    internal static List<Vec3> UniqueVertices(MeshData mesh, int[] triangles)
    {
        var seen = new HashSet<int>(triangles.Length);
        var pts = new List<Vec3>(triangles.Length);
        for (int i = 0; i < triangles.Length; i++)
        {
            int b = triangles[i] * 3;
            for (int k = 0; k < 3; k++)
            {
                int vi = mesh.Indices[b + k];
                if (seen.Add(vi)) pts.Add(mesh.Vertices[vi]);
            }
        }
        return pts;
    }

    private static double Median(double[] values)
    {
        var copy = (double[])values.Clone();
        Array.Sort(copy);
        return copy[copy.Length / 2];
    }
}
