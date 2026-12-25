using Meshsmith.Core.Geometry;
using OCC.Core.BRepBuilderAPI;
using OCC.Core.BRepCheck;
using OCC.Core.BRepLib;
using OCC.Core.Geom;
using OCC.Core.Geom2d;
using OCC.Core.TColStd;
using OCC.Core.TColgp;
using OCC.Core.TopoDS;
using OCC.Core.gp;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Builds packed non-rational bicubic OCCT <see cref="Geom_BSplineSurface"/> faces (degree 3x3)
/// from a <see cref="QuadMesh"/> and its <see cref="PackedPatch"/> list:
/// 1) Assembles piecewise Bezier poles per M x N packed grid,
/// 2) Collapses internal knots to C2 (mult 1) or C1 (mult 2) via RemoveUKnot/RemoveVKnot, and
///    splits along any unremovable C0 (mult 3) knot so every emitted B-spline face is strictly >= C1,
/// 3) Optionally refits strictly interior control poles against the original scan while keeping
///    boundary C0 curves (and multi-span C1 cross-tangents) bit-identical and verifying zero folds,
/// 4) Trims each face with an exact neighbor-split rectangular UV wire (zero T-junctions).
/// </summary>
public static class SubdToNurbsBuilder
{
    public sealed record BuildResult(
        List<TopoDS_Face> Faces,
        int FailedFaces,
        int InternalKnotsRemoved,
        int PatchesRefitted);

    public static BuildResult BuildPackedFaces(
        QuadMesh qm,
        CatmullClarkBezierEvaluator eval,
        IReadOnlyList<PackedPatch> patches,
        Func<PackedPatch, SpatialSurfaceIndex?>? refitTargetSelector = null,
        CancellationToken cancellationToken = default,
        double? maxRefitShiftMm = null)
    {
        // 1. Pre-build surfaces with C2 -> C1 knot reduction, splitting along any unremovable C0 knot
        //    so every resulting NURBS face has strictly C1/C2 internal continuity (required by Parasolid
        //    and OCCT BOPAlgo ContinuityMode).
        var cleanEntries = new List<(PackedPatch Patch, Geom_BSplineSurface Surface)>(patches.Count);
        int failedFaces = 0;
        int knotsRemoved = 0;

        foreach (var patch in patches)
        {
            cancellationToken.ThrowIfCancellationRequested();
            try
            {
                SplitAndBuildC1Surfaces(eval, patch, cleanEntries, ref knotsRemoved, ref failedFaces);
            }
            catch
            {
                failedFaces++;
            }
        }

        // Re-assign contiguous patch IDs and map every quad to its final C1/C2 patch
        var quadToPatch = new int[qm.Quads.Length];
        Array.Fill(quadToPatch, -1);
        for (int idx = 0; idx < cleanEntries.Count; idx++)
        {
            var p = cleanEntries[idx].Patch;
            var indexed = new PackedPatch { Id = idx, M = p.M, N = p.N, Cells = p.Cells };
            cleanEntries[idx] = (indexed, cleanEntries[idx].Surface);
            for (int iu = 0; iu < indexed.M; iu++)
            for (int iv = 0; iv < indexed.N; iv++)
                quadToPatch[indexed.Cells[iu, iv].Quad] = idx;
        }

        // 2. Optionally refit strictly interior poles (with anti-fold + wall-clearance guards) and trim
        var faces = new List<TopoDS_Face>(cleanEntries.Count);
        int patchesRefitted = 0;

        foreach (var (patch, surf) in cleanEntries)
        {
            cancellationToken.ThrowIfCancellationRequested();
            try
            {
                int m = patch.M, n = patch.N;

                var refitTarget = refitTargetSelector?.Invoke(patch);
                if (refitTarget is not null && RefitInteriorPoles(surf, m, n, refitTarget, maxRefitShiftMm))
                    patchesRefitted++;

                var wire = BuildSplitRectangularWire(qm, quadToPatch, patch, surf);
                var maker = new BRepBuilderAPI_MakeFace(surf, wire);
                if (!maker.IsDone() || !new BRepCheck_Analyzer(maker.Face()).IsValid())
                {
                    var fallback = new BRepBuilderAPI_MakeFace();
                    fallback.Init(surf, 0.0, m, 0.0, n, 1e-6);
                    if (fallback.IsDone() && new BRepCheck_Analyzer(fallback.Face()).IsValid())
                    {
                        faces.Add(fallback.Face());
                        continue;
                    }
                    failedFaces++;
                    continue;
                }

                faces.Add(maker.Face());
            }
            catch
            {
                failedFaces++;
            }
        }

        return new BuildResult(faces, failedFaces, knotsRemoved, patchesRefitted);
    }

    private static void SplitAndBuildC1Surfaces(
        CatmullClarkBezierEvaluator eval,
        PackedPatch patch,
        List<(PackedPatch Patch, Geom_BSplineSurface Surface)> output,
        ref int knotsRemoved,
        ref int failedFaces)
    {
        var surf = TryBuildReducedSurface(eval, patch, out int removedHere, out bool hasC0Knot);
        if (surf is null)
        {
            failedFaces++;
            return;
        }

        if (!hasC0Knot || (patch.M == 1 && patch.N == 1))
        {
            knotsRemoved += removedHere;
            output.Add((patch, surf));
            return;
        }

        // Split right along the first remaining C0 (multiplicity >= 3) internal knot
        for (int i = 2; i < surf.NbUKnots(); i++)
        {
            if (surf.UMultiplicity(i) >= 3)
            {
                int cutU = (int)Math.Round(surf.UKnot(i));
                if (cutU > 0 && cutU < patch.M)
                {
                    SplitAndBuildC1Surfaces(eval, SubPatch(patch, 0, cutU, 0, patch.N), output, ref knotsRemoved, ref failedFaces);
                    SplitAndBuildC1Surfaces(eval, SubPatch(patch, cutU, patch.M - cutU, 0, patch.N), output, ref knotsRemoved, ref failedFaces);
                    return;
                }
            }
        }

        for (int j = 2; j < surf.NbVKnots(); j++)
        {
            if (surf.VMultiplicity(j) >= 3)
            {
                int cutV = (int)Math.Round(surf.VKnot(j));
                if (cutV > 0 && cutV < patch.N)
                {
                    SplitAndBuildC1Surfaces(eval, SubPatch(patch, 0, patch.M, 0, cutV), output, ref knotsRemoved, ref failedFaces);
                    SplitAndBuildC1Surfaces(eval, SubPatch(patch, 0, patch.M, cutV, patch.N - cutV), output, ref knotsRemoved, ref failedFaces);
                    return;
                }
            }
        }

        knotsRemoved += removedHere;
        output.Add((patch, surf));
    }

    private static PackedPatch SubPatch(PackedPatch p, int u0, int m, int v0, int n)
    {
        var cells = new (int, int)[m, n];
        for (int iu = 0; iu < m; iu++)
        for (int iv = 0; iv < n; iv++)
            cells[iu, iv] = p.Cells[u0 + iu, v0 + iv];
        return new PackedPatch { Id = 0, M = m, N = n, Cells = cells };
    }

    private static Geom_BSplineSurface? TryBuildReducedSurface(
        CatmullClarkBezierEvaluator eval,
        PackedPatch patch,
        out int knotsRemoved,
        out bool hasC0Knot)
    {
        knotsRemoved = 0;
        hasC0Knot = false;
        int m = patch.M, n = patch.N;
        int nu = 3 * m + 1, nv = 3 * n + 1;
        var poles = new TColgp_Array2OfPnt(1, nu, 1, nv);

        for (int iu = 0; iu < m; iu++)
        for (int iv = 0; iv < n; iv++)
        {
            var (qi, rot) = patch.Cells[iu, iv];
            var bez = eval.ComputeBezierPatch(qi, rot);
            for (int a = 0; a < 4; a++)
            for (int b = 0; b < 4; b++)
            {
                var pt = bez[a, b];
                if (!pt.IsFinite) return null;
                poles.SetValue(3 * iu + a + 1, 3 * iv + b + 1, new gp_Pnt(pt.X, pt.Y, pt.Z));
            }
        }

        var uKnots = new TColStd_Array1OfReal(1, m + 1);
        var uMults = new TColStd_Array1OfInteger(1, m + 1);
        for (int i = 0; i <= m; i++)
        {
            uKnots.SetValue(i + 1, i);
            uMults.SetValue(i + 1, (i == 0 || i == m) ? 4 : 3);
        }

        var vKnots = new TColStd_Array1OfReal(1, n + 1);
        var vMults = new TColStd_Array1OfInteger(1, n + 1);
        for (int j = 0; j <= n; j++)
        {
            vKnots.SetValue(j + 1, j);
            vMults.SetValue(j + 1, (j == 0 || j == n) ? 4 : 3);
        }

        var surf = new Geom_BSplineSurface(poles, uKnots, vKnots, uMults, vMults, 3, 3);

        // Collapse internal knots: prefer C2 (mult 1), fall back to C1 (mult 2); flag any remaining C0 (mult 3).
        for (int i = m; i >= 2; i--)
        {
            if (surf.RemoveUKnot(i, 1, 1e-4)) knotsRemoved++;
            else if (surf.RemoveUKnot(i, 2, 1e-4)) knotsRemoved++;
            else hasC0Knot = true;
        }
        for (int j = n; j >= 2; j--)
        {
            if (surf.RemoveVKnot(j, 1, 1e-4)) knotsRemoved++;
            else if (surf.RemoveVKnot(j, 2, 1e-4)) knotsRemoved++;
            else hasC0Knot = true;
        }

        return surf;
    }

    /// <summary>
    /// Refines strictly interior B-spline control poles toward <paramref name="targetIndex"/> using
    /// damped basis-weighted updates while keeping ALL outer boundary poles and outer C1/G1 cross-tangent
    /// rings 100% locked. Verifies zero normal folds before committing.
    /// </summary>
    private static bool RefitInteriorPoles(
        Geom_BSplineSurface surf,
        int m,
        int n,
        SpatialSurfaceIndex targetIndex,
        double? maxShiftCapMm)
    {
        int nu = surf.NbUPoles();
        int nv = surf.NbVPoles();
        if (nu < 5 || nv < 5) return false;

        // Unconditionally lock outer C0 boundary (1, nu / 1, nv) AND outer G1/C1 cross-tangent ring
        // (2, nu-1 / 2, nv-1) so interior refitting never breaks cross-boundary tangency.
        int uLo = 3;
        int uHi = nu - 2;
        int vLo = 3;
        int vHi = nv - 2;
        if (uLo > uHi || vLo > vHi) return false;

        const double lambda = 0.15;
        const double alpha = 0.75;
        const int iterations = 3;

        var flatU = BuildFlatKnots(surf, isU: true);
        var flatV = BuildFlatKnots(surf, isU: false);

        double spanLenSum = 0;
        int spanCnt = 0;
        for (int r = 1; r < nu; r++)
        {
            spanLenSum += (Vec3.From(surf.Pole(r + 1, 1)) - Vec3.From(surf.Pole(r, 1))).Length;
            spanCnt++;
        }
        for (int c = 1; c < nv; c++)
        {
            spanLenSum += (Vec3.From(surf.Pole(1, c + 1)) - Vec3.From(surf.Pole(1, c))).Length;
            spanCnt++;
        }
        double avgPoleSpacing = spanCnt > 0 ? spanLenSum / spanCnt : 10.0;
        double maxTotalShift = Math.Max(avgPoleSpacing * 0.45, 0.1);
        if (maxShiftCapMm.HasValue)
            maxTotalShift = Math.Min(maxTotalShift, maxShiftCapMm.Value);
        double maxSampleResidual = Math.Max(avgPoleSpacing * 1.5, 5.0);

        var origPoles = new Vec3[nu + 1, nv + 1];
        var curPoles = new Vec3[nu + 1, nv + 1];
        for (int r = 1; r <= nu; r++)
        for (int c = 1; c <= nv; c++)
            origPoles[r, c] = curPoles[r, c] = Vec3.From(surf.Pole(r, c));

        int suCount = 2 * m;
        int svCount = 2 * n;
        var uSamples = new double[suCount];
        var vSamples = new double[svCount];
        var uSpans = new int[suCount];
        var vSpans = new int[svCount];
        var uBasis = new double[suCount][];
        var vBasis = new double[svCount][];

        for (int i = 0; i < m; i++)
        {
            uSamples[2 * i] = i + (1.0 / 3.0);
            uSamples[2 * i + 1] = i + (2.0 / 3.0);
        }
        for (int j = 0; j < n; j++)
        {
            vSamples[2 * j] = j + (1.0 / 3.0);
            vSamples[2 * j + 1] = j + (2.0 / 3.0);
        }
        for (int i = 0; i < suCount; i++)
        {
            uSpans[i] = FindSpan(nu, 3, uSamples[i], flatU);
            uBasis[i] = BasisFuns(uSpans[i], uSamples[i], 3, flatU);
        }
        for (int j = 0; j < svCount; j++)
        {
            vSpans[j] = FindSpan(nv, 3, vSamples[j], flatV);
            vBasis[j] = BasisFuns(vSpans[j], vSamples[j], 3, flatV);
        }

        var num = new Vec3[nu + 1, nv + 1];
        var den = new double[nu + 1, nv + 1];

        for (int iter = 0; iter < iterations; iter++)
        {
            Array.Clear(num);
            Array.Clear(den);

            for (int iu = 0; iu < suCount; iu++)
            {
                int spU = uSpans[iu];
                var bU = uBasis[iu];
                for (int iv = 0; iv < svCount; iv++)
                {
                    int spV = vSpans[iv];
                    var bV = vBasis[iv];

                    var sPt = Vec3.Zero;
                    for (int a = 0; a <= 3; a++)
                    {
                        int r = spU - 3 + a + 1;
                        double wa = bU[a];
                        for (int b = 0; b <= 3; b++)
                        {
                            int c = spV - 3 + b + 1;
                            sPt += curPoles[r, c] * (wa * bV[b]);
                        }
                    }

                    var (cp, dist) = targetIndex.ClosestPoint(sPt);
                    if (dist > maxSampleResidual) continue;
                    var residual = cp - sPt;

                    for (int a = 0; a <= 3; a++)
                    {
                        int r = spU - 3 + a + 1;
                        if (r < uLo || r > uHi) continue;
                        double wa = bU[a];
                        for (int b = 0; b <= 3; b++)
                        {
                            int c = spV - 3 + b + 1;
                            if (c < vLo || c > vHi) continue;
                            double w = wa * bV[b];
                            num[r, c] += residual * w;
                            den[r, c] += w;
                        }
                    }
                }
            }

            for (int r = uLo; r <= uHi; r++)
            for (int c = vLo; c <= vHi; c++)
            {
                if (den[r, c] <= 1e-9) continue;
                var step = num[r, c] * (alpha / (den[r, c] + lambda));
                var candidate = curPoles[r, c] + step;
                var totalDiff = candidate - origPoles[r, c];
                double tdLen = totalDiff.Length;
                if (tdLen > maxTotalShift)
                    candidate = origPoles[r, c] + totalDiff * (maxTotalShift / tdLen);
                curPoles[r, c] = candidate;
            }
        }

        // Write refined interior poles back to OCCT surface, then verify zero normal folds
        for (int r = uLo; r <= uHi; r++)
        for (int c = vLo; c <= vHi; c++)
            surf.SetPole(r, c, curPoles[r, c].ToPnt());

        if (SurfaceHasNormalFold(surf, m, n))
        {
            // Roll back if pole movement introduced any local normal flip
            for (int r = uLo; r <= uHi; r++)
            for (int c = vLo; c <= vHi; c++)
                surf.SetPole(r, c, origPoles[r, c].ToPnt());
            return false;
        }

        return true;
    }

    internal static bool SurfaceHasNormalFold(Geom_BSplineSurface surf, int m, int n)
    {
        int su = Math.Min(m * 2, 64);
        int sv = Math.Min(n * 2, 64);
        var nrms = new Vec3[su + 1, sv + 1];
        for (int iu = 0; iu <= su; iu++)
        {
            double u = (double)m * iu / su;
            for (int iv = 0; iv <= sv; iv++)
            {
                double v = (double)n * iv / sv;
                var p = new gp_Pnt();
                var du = new gp_Vec();
                var dv = new gp_Vec();
                surf.D1(u, v, ref p, ref du, ref dv);
                var cr = du.Crossed(dv);
                double mag = cr.Magnitude();
                nrms[iu, iv] = mag > 1e-12 ? new Vec3(cr.X() / mag, cr.Y() / mag, cr.Z() / mag) : Vec3.Zero;
            }
        }
        for (int iu = 0; iu <= su; iu++)
        for (int iv = 0; iv <= sv; iv++)
        {
            if (iu < su && Vec3.Dot(nrms[iu, iv], nrms[iu + 1, iv]) < 0.0) return true;
            if (iv < sv && Vec3.Dot(nrms[iu, iv], nrms[iu, iv + 1]) < 0.0) return true;
        }
        return false;
    }

    internal static double[] BuildFlatKnots(Geom_BSplineSurface surf, bool isU)
    {
        int nK = isU ? surf.NbUKnots() : surf.NbVKnots();
        var list = new List<double>(nK + 8);
        for (int i = 1; i <= nK; i++)
        {
            double k = isU ? surf.UKnot(i) : surf.VKnot(i);
            int mult = isU ? surf.UMultiplicity(i) : surf.VMultiplicity(i);
            for (int m = 0; m < mult; m++) list.Add(k);
        }
        return list.ToArray();
    }

    internal static int FindSpan(int nPoles, int p, double u, double[] flatKnots)
    {
        int n = nPoles - 1;
        if (u >= flatKnots[n + 1]) return n;
        if (u <= flatKnots[p]) return p;
        int lo = p, hi = n + 1, mid = (lo + hi) / 2;
        while (u < flatKnots[mid] || u >= flatKnots[mid + 1])
        {
            if (u < flatKnots[mid]) hi = mid;
            else lo = mid;
            mid = (lo + hi) / 2;
        }
        return mid;
    }

    internal static double[] BasisFuns(int span, double u, int p, double[] U)
    {
        var N = new double[p + 1];
        var left = new double[p + 1];
        var right = new double[p + 1];
        N[0] = 1.0;
        for (int j = 1; j <= p; j++)
        {
            left[j] = u - U[span + 1 - j];
            right[j] = U[span + j] - u;
            double saved = 0.0;
            for (int r = 0; r < j; r++)
            {
                double denom = right[r + 1] + left[j - r];
                double temp = denom > 1e-15 ? N[r] / denom : 0.0;
                N[r] = saved + right[r + 1] * temp;
                saved = left[j - r] * temp;
            }
            N[j] = saved;
        }
        return N;
    }

    internal static TopoDS_Wire BuildSplitRectangularWire(
        QuadMesh qm, int[] quadToPatch, PackedPatch patch, Geom_BSplineSurface surf)
    {
        int m = patch.M, n = patch.N;
        var segs = new List<((double U, double V) Start, (double U, double V) End)>();

        int NeighborPatch(int qi, int localEdge) =>
            qm.TryGetTwin(qi, localEdge, out int tq, out _) ? quadToPatch[tq] : -1;

        // Bottom: v=0, u=0..m
        {
            int start = 0;
            int prevNb = NeighborPatch(patch.Cells[0, 0].Quad, patch.Cells[0, 0].Rot & 3);
            for (int iu = 1; iu <= m; iu++)
            {
                int nb = iu < m ? NeighborPatch(patch.Cells[iu, 0].Quad, patch.Cells[iu, 0].Rot & 3) : int.MinValue;
                if (nb != prevNb) { segs.Add(((start, 0.0), (iu, 0.0))); start = iu; prevNb = nb; }
            }
        }
        // Right: u=m, v=0..n
        {
            int start = 0;
            int prevNb = NeighborPatch(patch.Cells[m - 1, 0].Quad, (patch.Cells[m - 1, 0].Rot + 1) & 3);
            for (int iv = 1; iv <= n; iv++)
            {
                int nb = iv < n ? NeighborPatch(patch.Cells[m - 1, iv].Quad, (patch.Cells[m - 1, iv].Rot + 1) & 3) : int.MinValue;
                if (nb != prevNb) { segs.Add(((m, start), (m, iv))); start = iv; prevNb = nb; }
            }
        }
        // Top: v=n, u=m..0
        {
            int start = m;
            int prevNb = NeighborPatch(patch.Cells[m - 1, n - 1].Quad, (patch.Cells[m - 1, n - 1].Rot + 2) & 3);
            for (int iu = m - 1; iu >= 0; iu--)
            {
                int nb = iu > 0 ? NeighborPatch(patch.Cells[iu - 1, n - 1].Quad, (patch.Cells[iu - 1, n - 1].Rot + 2) & 3) : int.MinValue;
                if (nb != prevNb) { segs.Add(((start, n), (iu, n))); start = iu; prevNb = nb; }
            }
        }
        // Left: u=0, v=n..0
        {
            int start = n;
            int prevNb = NeighborPatch(patch.Cells[0, n - 1].Quad, (patch.Cells[0, n - 1].Rot + 3) & 3);
            for (int iv = n - 1; iv >= 0; iv--)
            {
                int nb = iv > 0 ? NeighborPatch(patch.Cells[0, iv - 1].Quad, (patch.Cells[0, iv - 1].Rot + 3) & 3) : int.MinValue;
                if (nb != prevNb) { segs.Add(((0.0, start), (0.0, iv))); start = iv; prevNb = nb; }
            }
        }

        var verts = new TopoDS_Vertex[segs.Count];
        for (int i = 0; i < segs.Count; i++)
            verts[i] = new BRepBuilderAPI_MakeVertex(surf.Value(segs[i].Start.U, segs[i].Start.V)).Vertex();

        var wireMaker = new BRepBuilderAPI_MakeWire();
        for (int i = 0; i < segs.Count; i++)
        {
            var (s, e) = segs[i];
            double du = e.U - s.U, dv = e.V - s.V;
            double len = Math.Sqrt(du * du + dv * dv);
            var line2d = new Geom2d_Line(new gp_Pnt2d(s.U, s.V), new gp_Dir2d(du / len, dv / len));
            var trimmed = new Geom2d_TrimmedCurve(line2d, 0.0, len);
            var v1 = verts[i];
            var v2 = verts[(i + 1) % segs.Count];
            var em = new BRepBuilderAPI_MakeEdge(trimmed, surf, v1, v2, 0.0, len);
            if (!em.IsDone()) throw new InvalidOperationException($"Edge build failed: {em.Error()}");
            wireMaker.Add(em.Edge());
        }

        if (!wireMaker.IsDone()) throw new InvalidOperationException($"Wire build failed: {wireMaker.Error()}");
        var wire = wireMaker.Wire();
        BRepLib.BuildCurves3d(wire, 1e-8);
        return wire;
    }
}
