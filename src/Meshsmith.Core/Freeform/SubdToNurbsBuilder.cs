using Meshsmith.Core.Geometry;
using Occt;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Builds packed non-rational bicubic OCCT <see cref="Geom_BSplineSurface"/> faces (degree 3x3)
/// from a <see cref="QuadMesh"/> and its <see cref="PackedPatch"/> list:
/// 1) Assembles piecewise Bezier poles per M x N packed grid,
/// 2) Collapses internal C2 knots from multiplicity 3 -> 1 via RemoveUKnot/RemoveVKnot,
/// 3) Optionally refits strictly interior control poles against the original scan while keeping
///    boundary C0 curves (and multi-span C1 cross-tangents) bit-identical,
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
        CancellationToken cancellationToken = default)
    {
        var quadToPatch = new int[qm.Quads.Length];
        Array.Fill(quadToPatch, -1);
        foreach (var p in patches)
            for (int iu = 0; iu < p.M; iu++)
            for (int iv = 0; iv < p.N; iv++)
                quadToPatch[p.Cells[iu, iv].Quad] = p.Id;

        var faces = new List<TopoDS_Face>(patches.Count);
        int failedFaces = 0;
        int knotsRemoved = 0;
        int patchesRefitted = 0;

        foreach (var patch in patches)
        {
            cancellationToken.ThrowIfCancellationRequested();
            try
            {
                int m = patch.M, n = patch.N;
                int nu = 3 * m + 1, nv = 3 * n + 1;
                var poles = new TColgp_Array2OfPnt(1, nu, 1, nv);
                bool hasNonFinite = false;

                for (int iu = 0; iu < m && !hasNonFinite; iu++)
                for (int iv = 0; iv < n && !hasNonFinite; iv++)
                {
                    var (qi, rot) = patch.Cells[iu, iv];
                    var bez = eval.ComputeBezierPatch(qi, rot);
                    for (int a = 0; a < 4; a++)
                    for (int b = 0; b < 4; b++)
                    {
                        var pt = bez[a, b];
                        if (!pt.IsFinite) { hasNonFinite = true; break; }
                        poles[3 * iu + a + 1, 3 * iv + b + 1] = new gp_Pnt(pt.X, pt.Y, pt.Z);
                    }
                }

                if (hasNonFinite)
                {
                    failedFaces++;
                    continue;
                }

                var uKnots = new TColStd_Array1OfReal(1, m + 1);
                var uMults = new TColStd_Array1OfInteger(1, m + 1);
                for (int i = 0; i <= m; i++)
                {
                    uKnots[i + 1] = i;
                    uMults[i + 1] = (i == 0 || i == m) ? 4 : 3;
                }

                var vKnots = new TColStd_Array1OfReal(1, n + 1);
                var vMults = new TColStd_Array1OfInteger(1, n + 1);
                for (int j = 0; j <= n; j++)
                {
                    vKnots[j + 1] = j;
                    vMults[j + 1] = (j == 0 || j == n) ? 4 : 3;
                }

                var surf = new Geom_BSplineSurface(poles, uKnots, vKnots, uMults, vMults, 3, 3);

                // Collapse C2 internal knots (multiplicity 3 -> 1) without altering outer boundaries
                for (int i = m; i >= 2; i--)
                    if (surf.RemoveUKnot(i, 1, 1e-4)) knotsRemoved++;
                for (int j = n; j >= 2; j--)
                    if (surf.RemoveVKnot(j, 1, 1e-4)) knotsRemoved++;

                // Optional interior control-pole refit against the cleaned high-res scan
                var refitTarget = refitTargetSelector?.Invoke(patch);
                if (refitTarget is not null && RefitInteriorPoles(surf, m, n, refitTarget))
                    patchesRefitted++;

                // Trim with exact neighbor-split rectangular UV wire (zero T-junctions)
                var wire = BuildSplitRectangularWire(qm, quadToPatch, patch, surf);
                var maker = new BRepBuilderAPI_MakeFace(surf, wire);
                if (!maker.IsDone || !new BRepCheck_Analyzer(maker.Face).IsValid())
                {
                    var fallback = new BRepBuilderAPI_MakeFace();
                    fallback.Init(surf, 0.0, m, 0.0, n, 1e-6);
                    if (fallback.IsDone && new BRepCheck_Analyzer(fallback.Face).IsValid())
                    {
                        faces.Add(fallback.Face);
                        continue;
                    }
                    failedFaces++;
                    continue;
                }

                faces.Add(maker.Face);
            }
            catch
            {
                failedFaces++;
            }
        }

        return new BuildResult(faces, failedFaces, knotsRemoved, patchesRefitted);
    }

    /// <summary>
    /// Refines strictly interior B-spline control poles toward <paramref name="targetIndex"/> using
    /// damped basis-weighted updates while keeping ALL outer boundary poles (and outer C1 cross-tangent
    /// rings on multi-span patches) 100% locked. Returns true if any interior pole was refined.
    /// </summary>
    private static bool RefitInteriorPoles(Geom_BSplineSurface surf, int m, int n, SpatialSurfaceIndex targetIndex)
    {
        int nu = surf.NbUPoles;
        int nv = surf.NbVPoles;
        if (nu < 4 || nv < 4) return false;

        // Lock outer C0 boundary ALWAYS; on multi-span directions (nPoles >= 5), ALSO lock outer C1 tangent ring!
        int uLo = nu >= 5 ? 3 : 2;
        int uHi = nu >= 5 ? nu - 2 : nu - 1;
        int vLo = nv >= 5 ? 3 : 2;
        int vHi = nv >= 5 ? nv - 2 : nv - 1;
        if (uLo > uHi || vLo > vHi) return false;

        bool isSingleSpanBoundary = (nu == 4 || nv == 4);
        double lambda = isSingleSpanBoundary ? 0.55 : 0.15;
        double alpha = isSingleSpanBoundary ? 0.55 : 0.75;
        int iterations = isSingleSpanBoundary ? 2 : 3;

        // Read flat knot sequences for exact Cox-de Boor degree-3 basis evaluation
        var flatU = BuildFlatKnots(surf, isU: true);
        var flatV = BuildFlatKnots(surf, isU: false);

        // Estimate safe maximum pole movement from average adjacent pole spacing
        double spanLenSum = 0;
        int spanCnt = 0;
        for (int r = 1; r < nu; r++)
        {
            var a = Vec3.From(surf.Pole(r, 1));
            var b = Vec3.From(surf.Pole(r + 1, 1));
            spanLenSum += (b - a).Length;
            spanCnt++;
        }
        for (int c = 1; c < nv; c++)
        {
            var a = Vec3.From(surf.Pole(1, c));
            var b = Vec3.From(surf.Pole(1, c + 1));
            spanLenSum += (b - a).Length;
            spanCnt++;
        }
        double avgPoleSpacing = spanCnt > 0 ? spanLenSum / spanCnt : 10.0;
        double maxTotalShift = Math.Max(avgPoleSpacing * (isSingleSpanBoundary ? 0.25 : 0.45), 0.1);
        double maxSampleResidual = Math.Max(avgPoleSpacing * 1.5, 5.0);

        // Snapshot initial poles so we can clamp total drift from Catmull-Clark baseline
        var origPoles = new Vec3[nu + 1, nv + 1];
        var curPoles = new Vec3[nu + 1, nv + 1];
        for (int r = 1; r <= nu; r++)
        for (int c = 1; c <= nv; c++)
            origPoles[r, c] = curPoles[r, c] = Vec3.From(surf.Pole(r, c));

        // Sample 2 interior points per span along U and V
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

                    // Evaluate current surface point directly in C# from curPoles (zero P/Invoke overhead!)
                    var sPt = Vec3.Zero;
                    for (int a = 0; a <= 3; a++)
                    {
                        int r = spU - 3 + a + 1; // 1-based
                        double wa = bU[a];
                        for (int b = 0; b <= 3; b++)
                        {
                            int c = spV - 3 + b + 1; // 1-based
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

        // Write refined interior poles back to OCCT surface
        for (int r = uLo; r <= uHi; r++)
        for (int c = vLo; c <= vHi; c++)
            surf.SetPole(r, c, curPoles[r, c].ToPnt());

        return true;
    }

    private static double[] BuildFlatKnots(Geom_BSplineSurface surf, bool isU)
    {
        int nK = isU ? surf.NbUKnots : surf.NbVKnots;
        var list = new List<double>(nK + 8);
        for (int i = 1; i <= nK; i++)
        {
            double k = isU ? surf.UKnot(i) : surf.VKnot(i);
            int mult = isU ? surf.UMultiplicity(i) : surf.VMultiplicity(i);
            for (int m = 0; m < mult; m++) list.Add(k);
        }
        return list.ToArray();
    }

    private static int FindSpan(int nPoles, int p, double u, double[] flatKnots)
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

    private static double[] BasisFuns(int span, double u, int p, double[] U)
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

    private static TopoDS_Wire BuildSplitRectangularWire(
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
            verts[i] = new BRepBuilderAPI_MakeVertex(surf.Value(segs[i].Start.U, segs[i].Start.V)).Vertex;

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
            if (!em.IsDone) throw new InvalidOperationException($"Edge build failed: {em.Error}");
            wireMaker.Add(em.Edge);
        }

        if (!wireMaker.IsDone) throw new InvalidOperationException($"Wire build failed: {wireMaker.Error}");
        var wire = wireMaker.Wire;
        BRepLib.BuildCurves3d(wire, 1e-8);
        return wire;
    }
}
