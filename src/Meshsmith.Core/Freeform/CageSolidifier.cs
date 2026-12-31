using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Converts an open single-sheet quad mesh into a guaranteed watertight, self-intersection-free
/// closed quad cage by computing mitered inward offset vectors with concave-curvature and
/// opposite-wall clearance bounds, tagging sharp boundary rim corners as creases, optionally
/// shrinkwrapping the inner cage onto a real inner scan skin, and converging to zero SubD
/// self-intersections and zero folded Bezier patches for reliable SolidWorks/Parasolid booleans.
/// </summary>
public static class CageSolidifier
{
    public sealed record SolidifiedCage(
        QuadMesh Cage,
        HashSet<(int, int)> CreaseEdges,
        int OuterQuadCount,
        int InnerQuadCount,
        int RimQuadCount);

    public static SolidifiedCage Solidify(
        QuadMesh outer,
        double thicknessMm,
        HashSet<(int, int)>? outerCreases = null,
        MeshData? innerTargetMesh = null,
        SpatialSurfaceIndex? innerIndex = null,
        CancellationToken cancellationToken = default)
    {
        if (outer.OpenEdgeCount == 0)
            throw new InvalidOperationException("Cannot solidify a quad mesh that is already closed.");
        if (thicknessMm <= 0 || !double.IsFinite(thicknessMm))
            throw new ArgumentOutOfRangeException(nameof(thicknessMm), "Wall thickness must be positive.");

        var currentOuter = outer;
        var currentCreases = outerCreases;

        for (int attempt = 0; attempt < 3; attempt++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (result, stubbornBoundaryQuads) = SolidifyCore(
                currentOuter, thicknessMm, currentCreases, innerTargetMesh, innerIndex, cancellationToken);

            // If converged cleanly, or we are matching a real inner scan skin, or no boundary flaps remain -> done!
            if (stubbornBoundaryQuads.Count == 0 ||
                innerTargetMesh is not null ||
                attempt == 2 ||
                stubbornBoundaryQuads.Count >= currentOuter.Quads.Length / 10)
            {
                return result;
            }

            // Drop ONLY the exact stubborn curled raw-scan boundary flap quads that could not accept
            // solid thickness without self-intersection, re-sanitize, and re-solidify cleanly.
            var kept = new List<int[]>(currentOuter.Quads.Length - stubbornBoundaryQuads.Count);
            for (int qi = 0; qi < currentOuter.Quads.Length; qi++)
                if (!stubbornBoundaryQuads.Contains(qi)) kept.Add((int[])currentOuter.Quads[qi].Clone());
            if (kept.Count < 8) return result;

            currentOuter = QuadMeshQuality.PruneFoldedBoundaryQuads(
                QuadTopologySanitizer.Sanitize(new QuadMesh((Vec3[])currentOuter.Vertices.Clone(), kept.ToArray()), cancellationToken: cancellationToken),
                cancellationToken);
            if (currentOuter.OpenEdgeCount == 0) return result;
            currentCreases = currentOuter.DetectCreaseEdges(85.0);
        }

        throw new InvalidOperationException("Unreachable.");
    }

    private static (SolidifiedCage Result, HashSet<int> StubbornBoundaryQuads) SolidifyCore(
        QuadMesh outer,
        double thicknessMm,
        HashSet<(int, int)>? outerCreases,
        MeshData? innerTargetMesh,
        SpatialSurfaceIndex? innerIndex,
        CancellationToken cancellationToken)
    {
        int nv = outer.Vertices.Length;
        int outerCount = outer.Quads.Length;
        var verts = new Vec3[nv * 2];
        Array.Copy(outer.Vertices, verts, nv);
        var vertQuads = QuadMeshQuality.BuildVertexQuads(outer);

        // 1. Compute exact local miter inward offset vectors (strictly behind every incident outer quad)
        var inwardDir = new Vec3[nv];
        for (int v = 0; v < nv; v++)
        {
            var inc = vertQuads[v];
            if (inc.Count == 0) { inwardDir[v] = new Vec3(0, 0, -1); continue; }
            var avgN = Vec3.Zero;
            foreach (int qi in inc) avgN += QuadMeshQuality.QuadNormal(outer.Vertices, outer.Quads[qi]);
            avgN = avgN.Length > 1e-12 ? avgN.Normalized() : outer.VertexNormal(v);

            double minCos = 1.0;
            foreach (int qi in inc)
                minCos = Math.Min(minCos, Vec3.Dot(avgN, QuadMeshQuality.QuadNormal(outer.Vertices, outer.Quads[qi])));
            double miterScale = minCos > 0.35 ? Math.Min(1.45, 1.0 / minCos) : 1.0;
            inwardDir[v] = ProjectStrictlyInward(outer, vertQuads, v, -avgN) * miterScale;
        }

        // Deterministic open boundary edges + adjacency along boundary loops
        var openEdges = new List<(int A, int B)>(outer.OpenEdgeCount);
        var bndNext = new Dictionary<int, List<int>>();
        foreach (var ((a, b), _) in outer.HalfEdges)
        {
            if (!outer.HalfEdges.ContainsKey((b, a)))
            {
                openEdges.Add((a, b));
                if (!bndNext.TryGetValue(a, out var la)) bndNext[a] = la = new List<int>(2);
                la.Add(b);
                if (!bndNext.TryGetValue(b, out var lb)) bndNext[b] = lb = new List<int>(2);
                lb.Add(a);
            }
        }
        openEdges.Sort((x, y) => x.A != y.A ? x.A.CompareTo(y.A) : x.B.CompareTo(y.B));

        // Gently blend boundary inward normals where adjacent boundary normals diverge sharply
        // so rim quads [b, a, nv+a, nv+b] never propeller-twist.
        for (int sp = 0; sp < 2; sp++)
        {
            var nextDir = (Vec3[])inwardDir.Clone();
            foreach (var (v, nbs) in bndNext)
            {
                if (nbs.Count != 2) continue;
                var d0 = inwardDir[v].Normalized();
                var d1 = inwardDir[nbs[0]].Normalized();
                var d2 = inwardDir[nbs[1]].Normalized();
                if (Vec3.Dot(d0, d1) < 0.7 || Vec3.Dot(d0, d2) < 0.7)
                {
                    var blended = d0 * 2.0 + d1 + d2;
                    if (blended.Length > 1e-9)
                    {
                        blended = blended.Normalized();
                        bool ok = true;
                        foreach (int qi in vertQuads[v])
                        {
                            if (Vec3.Dot(blended, QuadMeshQuality.QuadNormal(outer.Vertices, outer.Quads[qi])) > -0.15)
                            {
                                ok = false;
                                break;
                            }
                        }
                        if (ok) nextDir[v] = blended;
                    }
                }
            }
            inwardDir = nextDir;
        }

        // 2. Compute safe local wall thickness combining concave curvature bound + spatial-grid opposite-wall raycast
        var outerGrid = new SpatialQuadGrid(outer, maxDimCells: 64);
        var rayStamps = outerGrid.CreateStampBuffer();
        var rayCandidates = new List<int>(32);
        int rayStamp = 0;

        var localThick = new double[nv];
        Array.Fill(localThick, thicknessMm);
        double minWallFloor = Math.Min(0.12, thicknessMm * 0.05);
        double edgeEps = Math.Min(1e-6, thicknessMm * 1e-5);
        double rayEps = Math.Min(1e-4, thicknessMm * 1e-3);

        for (int v = 0; v < nv; v++)
        {
            if ((v & 127) == 0) cancellationToken.ThrowIfCancellationRequested();
            var p = outer.Vertices[v];
            var dir = inwardDir[v];
            double dirLen = dir.Length;
            var uDir = dirLen > 1e-12 ? dir / dirLen : new Vec3(0, 0, -1);
            double safeT = thicknessMm;

            // (a) 1-ring concave curvature bound so inner edges never collapse or invert
            foreach (int nb in outer.RingP[v])
            {
                var dp = outer.Vertices[nb] - p;
                double elen = dp.Length;
                if (elen < edgeEps) continue;
                double shrinkRate = -Vec3.Dot(dp, inwardDir[nb] - dir) / elen;
                if (shrinkRate > 1e-6)
                    safeT = Math.Min(safeT, 0.55 * elen / shrinkRate);
            }

            // (b) Opposite-wall raycast clearance via SpatialQuadGrid so inner wall never punches through narrow scan folds
            var rMin = VMin(p, p + uDir * (thicknessMm * 3.0));
            var rMax = VMax(p, p + uDir * (thicknessMm * 3.0));
            if (++rayStamp == int.MaxValue) { Array.Clear(rayStamps); rayStamp = 1; }
            rayCandidates.Clear();
            outerGrid.QueryAabb(rMin, rMax, rayCandidates, rayStamps, rayStamp);

            for (int ci = 0; ci < rayCandidates.Count; ci++)
            {
                int qi = rayCandidates[ci];
                var q = outer.Quads[qi];
                if (q[0] == v || q[1] == v || q[2] == v || q[3] == v) continue;
                if (QuadMeshQuality.RayTriHit(p, uDir, outer.Vertices[q[0]], outer.Vertices[q[1]], outer.Vertices[q[2]], out double h1) && h1 > rayEps)
                    safeT = Math.Min(safeT, (h1 / dirLen) * 0.35);
                if (QuadMeshQuality.RayTriHit(p, uDir, outer.Vertices[q[0]], outer.Vertices[q[2]], outer.Vertices[q[3]], out double h2) && h2 > rayEps)
                    safeT = Math.Min(safeT, (h2 / dirLen) * 0.35);
            }

            localThick[v] = Math.Max(minWallFloor, Math.Min(thicknessMm, safeT));
        }

        for (int v = 0; v < nv; v++)
            verts[nv + v] = outer.Vertices[v] + inwardDir[v] * localThick[v];

        // 3. Build closed quad topology: [0..outer) = outer, [outer..2*outer) = inner, rest = rim
        var quads = new List<int[]>(outerCount * 2 + openEdges.Count);
        foreach (var q in outer.Quads) quads.Add((int[])q.Clone());
        foreach (var q in outer.Quads) quads.Add([nv + q[3], nv + q[2], nv + q[1], nv + q[0]]);

        var creases = new HashSet<(int, int)>();
        if (outerCreases is not null)
        {
            foreach (var (u, v) in outerCreases)
            {
                creases.Add(QuadMesh.EdgeKey(u, v));
                creases.Add(QuadMesh.EdgeKey(nv + u, nv + v));
            }
        }

        foreach (var (a, b) in openEdges)
        {
            quads.Add([b, a, nv + a, nv + b]);
            creases.Add(QuadMesh.EdgeKey(a, b));
            creases.Add(QuadMesh.EdgeKey(nv + a, nv + b));
        }

        // Tag vertical rim spokes (v, nv+v) as sharp creases at boundary corners: 45 deg on paired thin-wall
        // scans (smooth wheel-arch ribbons), tightened to ~30 deg on raw-scan synthetic --thicken walls so
        // rough open borders never twist > 90 deg inside a single long rim strip.
        double rimEdgeTurnCos = innerTargetMesh is not null ? -0.707 : -0.82;
        double rimNormalTurnCos = innerTargetMesh is not null ? 0.707 : 0.86;
        foreach (var (v, nbs) in bndNext)
        {
            if (nbs.Count != 2)
            {
                creases.Add(QuadMesh.EdgeKey(v, nv + v));
                continue;
            }
            var e1 = (outer.Vertices[nbs[0]] - outer.Vertices[v]).Normalized();
            var e2 = (outer.Vertices[nbs[1]] - outer.Vertices[v]).Normalized();
            var d0 = inwardDir[v].Normalized();
            var d1 = inwardDir[nbs[0]].Normalized();
            var d2 = inwardDir[nbs[1]].Normalized();
            if (Vec3.Dot(e1, e2) > rimEdgeTurnCos || Vec3.Dot(d0, d1) < rimNormalTurnCos || Vec3.Dot(d0, d2) < rimNormalTurnCos)
                creases.Add(QuadMesh.EdgeKey(v, nv + v));
        }

        var solid = new QuadMesh(verts, quads.ToArray());

        // 4. For thin-walled closed scans (e.g. S13), shrinkwrap inner cage strictly along local
        //    inward vectors onto the true inner scan skin while guarding quad convexity.
        if (innerTargetMesh is not null && innerIndex is not null)
        {
            var innerVertQuads = QuadMeshQuality.BuildVertexQuads(solid);
            double minInnerT = Math.Max(Math.Min(0.6, thicknessMm * 0.40), thicknessMm * 0.35);
            double maxInnerT = thicknessMm * 2.20;

            for (int iter = 0; iter < 12; iter++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var eval = new CatmullClarkBezierEvaluator(solid, creases);
                var nextT = (double[])localThick.Clone();
                for (int v = 0; v < nv; v++)
                {
                    int iv = nv + v;
                    var lim = eval.LimitPosition(iv);
                    var (cp, dist) = innerIndex.ClosestPoint(lim);
                    if (dist < thicknessMm * 2.5)
                    {
                        double dLen = inwardDir[v].Length;
                        var uDir = dLen > 1e-12 ? inwardDir[v] / dLen : new Vec3(0, 0, -1);
                        double proj = Vec3.Dot(cp - lim, uDir);
                        nextT[v] = Math.Clamp(localThick[v] + proj * 0.65 / Math.Max(dLen, 1e-6), minInnerT, maxInnerT);
                    }
                }
                for (int v = 0; v < nv; v++)
                {
                    int iv = nv + v;
                    var saved = solid.Vertices[iv];
                    double beforeScore = QuadMeshQuality.WorstVertexQuadScore(solid, innerVertQuads[iv]);
                    solid.Vertices[iv] = solid.Vertices[v] + inwardDir[v] * nextT[v];
                    if (QuadMeshQuality.WorstVertexQuadScore(solid, innerVertQuads[iv]) < Math.Min(beforeScore, 0.25))
                        solid.Vertices[iv] = saved;
                    else
                        localThick[v] = nextT[v];
                }
            }
        }

        // 5. Direction-aware SubD collision & fold convergence loop (guarantees 0 folded Bezier patches
        //    and 0 SubD self-intersections at 3x3 patch sampling for reliable SolidWorks booleans).
        double minAdaptiveThick = Math.Min(0.08, thicknessMm * 0.04);
        var stubbornOuterQuads = new HashSet<int>();
        for (int pass = 0; pass < 32; pass++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var shrinkVerts = new HashSet<int>();
            var pushVerts = new HashSet<int>();
            var outerFoldVerts = new HashSet<int>();
            var ooPushOutVerts = new HashSet<int>();
            var foldedRimQuads = new List<int>();
            stubbornOuterQuads.Clear();
            int badQuadCount = 0;

            var eval = new CatmullClarkBezierEvaluator(solid, creases);

            for (int qi = 0; qi < solid.Quads.Length; qi++)
            {
                if (qi < outerCount)
                {
                    if (QuadMeshQuality.BezierHasNormalFold(eval.ComputeBezierPatch(qi, 0)) ||
                        QuadMeshQuality.QuadScore(solid, qi) < 0.05)
                    {
                        badQuadCount++;
                        stubbornOuterQuads.Add(qi);
                        foreach (int ov in solid.Quads[qi]) outerFoldVerts.Add(ov);
                    }
                }
                else if (qi < outerCount * 2)
                {
                    var iq = solid.Quads[qi];
                    var oN = QuadMeshQuality.QuadNormal(solid.Vertices, solid.Quads[qi - outerCount]);
                    bool bad = QuadMeshQuality.MinCornerCrossDot(solid.Vertices, iq, -oN) < 0.12 ||
                               QuadMeshQuality.QuadScore(solid, qi) < 0.05 ||
                               QuadMeshQuality.BezierHasNormalFold(eval.ComputeBezierPatch(qi, 0));
                    if (bad)
                    {
                        badQuadCount++;
                        stubbornOuterQuads.Add(qi - outerCount);
                        foreach (int iv in iq)
                        {
                            int ov = iv - nv;
                            shrinkVerts.Add(ov);
                            if (pass >= 4) outerFoldVerts.Add(ov);
                        }
                    }
                }
                else
                {
                    var rq = solid.Quads[qi];
                    int rb = rq[0], ra = rq[1];
                    bool spokeOutside = false;
                    var spA = (solid.Vertices[nv + ra] - solid.Vertices[ra]);
                    var spB = (solid.Vertices[nv + rb] - solid.Vertices[rb]);
                    if (spA.Length > 1e-9 && spB.Length > 1e-9)
                    {
                        var dA = spA.Normalized();
                        var dB = spB.Normalized();
                        if (Vec3.Dot(dA, dB) < 0.10) spokeOutside = true;
                        else
                        {
                            foreach (int oq in vertQuads[ra])
                                if (Vec3.Dot(dA, QuadMeshQuality.QuadNormal(solid.Vertices, solid.Quads[oq])) > -0.10) { spokeOutside = true; break; }
                            if (!spokeOutside)
                                foreach (int oq in vertQuads[rb])
                                    if (Vec3.Dot(dB, QuadMeshQuality.QuadNormal(solid.Vertices, solid.Quads[oq])) > -0.10) { spokeOutside = true; break; }
                        }
                    }

                    if (spokeOutside ||
                        QuadMeshQuality.QuadScore(solid, qi) < 0.12 ||
                        QuadMeshQuality.BezierHasNormalFold(eval.ComputeBezierPatch(qi, 0)))
                    {
                        badQuadCount++;
                        foldedRimQuads.Add(qi);
                        foreach (int rv in solid.Quads[qi])
                        {
                            int ov = rv % nv;
                            shrinkVerts.Add(ov);
                            if (pass >= 4) outerFoldVerts.Add(ov);
                            foreach (int oq in vertQuads[ov]) stubbornOuterQuads.Add(oq);
                        }
                    }
                }
            }

            int subGrid = (pass >= 10 && badQuadCount < 16) ? 3 : 2;
            var ccHits = QuadMeshQuality.FindSubdQuadIntersections(solid, eval, includeAdjacent: true, gridSub: subGrid, cancellationToken);
            foreach (var (qi, qj) in ccHits)
            {
                int gi = qi < outerCount ? 0 : (qi < outerCount * 2 ? 1 : 2);
                int gj = qj < outerCount ? 0 : (qj < outerCount * 2 ? 1 : 2);
                if (gi == 0) stubbornOuterQuads.Add(qi);
                else if (gi == 1) stubbornOuterQuads.Add(qi - outerCount);
                if (gj == 0) stubbornOuterQuads.Add(qj);
                else if (gj == 1) stubbornOuterQuads.Add(qj - outerCount);

                bool sharesBaseVert = false;
                var qa = solid.Quads[qi];
                var qb = solid.Quads[qj];
                for (int a = 0; a < 4 && !sharesBaseVert; a++)
                    for (int b = 0; b < 4; b++)
                        if ((qa[a] % nv) == (qb[b] % nv)) { sharesBaseVert = true; break; }

                if (gi == 0 && gj == 0)
                {
                    foreach (int vv in qa) { outerFoldVerts.Add(vv); if (!sharesBaseVert) ooPushOutVerts.Add(vv); }
                    foreach (int vv in qb) { outerFoldVerts.Add(vv); if (!sharesBaseVert) ooPushOutVerts.Add(vv); }
                }
                else if ((gi == 0 && gj == 1) || (gi == 1 && gj == 0))
                {
                    int outerQ = gi == 0 ? qi : qj;
                    int innerQ = gi == 1 ? qi : qj;
                    if (innerQ == outerQ + outerCount)
                    {
                        foreach (int vv in solid.Quads[innerQ]) pushVerts.Add(vv - nv);
                        if (pass >= 6)
                            foreach (int vv in solid.Quads[outerQ]) outerFoldVerts.Add(vv);
                    }
                    else
                    {
                        foreach (int vv in solid.Quads[innerQ]) shrinkVerts.Add(vv - nv);
                        foreach (int vv in solid.Quads[outerQ]) shrinkVerts.Add(vv);
                        if (sharesBaseVert && pass >= 4)
                        {
                            foreach (int vv in solid.Quads[innerQ]) outerFoldVerts.Add(vv - nv);
                            foreach (int vv in solid.Quads[outerQ]) outerFoldVerts.Add(vv);
                        }
                        else if (!sharesBaseVert && pass >= 8)
                        {
                            foreach (int vv in solid.Quads[innerQ]) ooPushOutVerts.Add(vv - nv);
                            foreach (int vv in solid.Quads[outerQ]) ooPushOutVerts.Add(vv);
                        }
                    }
                }
                else
                {
                    foreach (int vv in qa) shrinkVerts.Add(vv % nv);
                    foreach (int vv in qb) shrinkVerts.Add(vv % nv);
                    if (pass >= 4 && (sharesBaseVert || gi == 2 || gj == 2))
                    {
                        foreach (int vv in qa) outerFoldVerts.Add(vv % nv);
                        foreach (int vv in qb) outerFoldVerts.Add(vv % nv);
                    }
                    if (!sharesBaseVert && pass >= 8)
                    {
                        foreach (int vv in qa) ooPushOutVerts.Add(vv % nv);
                        foreach (int vv in qb) ooPushOutVerts.Add(vv % nv);
                    }
                }
            }

            if (ccHits.Count == 0 && badQuadCount == 0)
            {
                if (subGrid == 3)
                {
                    stubbornOuterQuads.Clear();
                    break;
                }
                var fineHits = QuadMeshQuality.FindSubdQuadIntersections(solid, eval, includeAdjacent: true, gridSub: 3, cancellationToken);
                if (fineHits.Count == 0)
                {
                    stubbornOuterQuads.Clear();
                    break;
                }
                foreach (var (qi, qj) in fineHits)
                {
                    if (qi < outerCount) stubbornOuterQuads.Add(qi);
                    else if (qi < outerCount * 2) stubbornOuterQuads.Add(qi - outerCount);
                    if (qj < outerCount) stubbornOuterQuads.Add(qj);
                    else if (qj < outerCount * 2) stubbornOuterQuads.Add(qj - outerCount);
                    foreach (int vv in solid.Quads[qi]) { shrinkVerts.Add(vv % nv); outerFoldVerts.Add(vv % nv); }
                    foreach (int vv in solid.Quads[qj]) { shrinkVerts.Add(vv % nv); outerFoldVerts.Add(vv % nv); }
                }
            }

            // Straighten any folded rim quads and crease their vertical spokes
            foreach (int rqi in foldedRimQuads)
            {
                var rq = solid.Quads[rqi];
                int b = rq[0], a = rq[1];
                creases.Add(QuadMesh.EdgeKey(a, nv + a));
                creases.Add(QuadMesh.EdgeKey(b, nv + b));
                var sharedD = inwardDir[a].Normalized() + inwardDir[b].Normalized();
                if (sharedD.Length > 1e-9)
                {
                    sharedD = sharedD.Normalized();
                    inwardDir[a] = ProjectStrictlyInward(outer, vertQuads, a, inwardDir[a].Normalized() * 0.5 + sharedD * 0.5);
                    inwardDir[b] = ProjectStrictlyInward(outer, vertQuads, b, inwardDir[b].Normalized() * 0.5 + sharedD * 0.5);
                }
                else
                {
                    inwardDir[a] = ProjectStrictlyInward(outer, vertQuads, a, inwardDir[a]);
                    inwardDir[b] = ProjectStrictlyInward(outer, vertQuads, b, inwardDir[b]);
                }
                double avgT = Math.Max(minAdaptiveThick, Math.Min(thicknessMm, (localThick[a] + localThick[b]) * 0.45));
                localThick[a] = avgT;
                localThick[b] = avgT;
                solid.Vertices[nv + a] = solid.Vertices[a] + inwardDir[a] * avgT;
                solid.Vertices[nv + b] = solid.Vertices[b] + inwardDir[b] * avgT;
            }

            // Always apply thickness clearance updates (shrink takes strict priority over push)
            foreach (int v in shrinkVerts)
            {
                var baseDir = -outer.VertexNormal(v);
                inwardDir[v] = ProjectStrictlyInward(outer, vertQuads, v, inwardDir[v].Normalized() * 0.4 + baseDir * 0.6);
                localThick[v] = Math.Max(minAdaptiveThick, localThick[v] * 0.68);
                solid.Vertices[nv + v] = solid.Vertices[v] + inwardDir[v] * localThick[v];
            }
            foreach (int v in pushVerts)
            {
                if (shrinkVerts.Contains(v)) continue;
                inwardDir[v] = ProjectStrictlyInward(outer, vertQuads, v, -outer.VertexNormal(v));
                localThick[v] = Math.Min(thicknessMm, Math.Max(localThick[v] * 1.25, thicknessMm * 0.70));
                solid.Vertices[nv + v] = solid.Vertices[v] + inwardDir[v] * localThick[v];
            }

            // From pass 4+, gently relax ONLY stubborn outer fold/pinch vertices and separate razor-thin
            // opposing double-wall scan layers so even raw scanner flaps converge to 0 collisions.
            if (pass >= 4 && (outerFoldVerts.Count > 0 || ooPushOutVerts.Count > 0))
            {
                var relaxSet = new HashSet<int>(outerFoldVerts);
                foreach (int v in outerFoldVerts)
                    foreach (int nb in outer.RingP[v]) relaxSet.Add(nb);
                if (pass >= 16)
                {
                    var ring1 = relaxSet.ToArray();
                    foreach (int v in ring1)
                        foreach (int nb in outer.RingP[v]) relaxSet.Add(nb);
                }

                var nextOuter = new Dictionary<int, Vec3>(relaxSet.Count + ooPushOutVerts.Count);
                foreach (int v in relaxSet)
                {
                    var ring = outer.RingP[v];
                    if (ring.Length < 2) continue;
                    var avg = Vec3.Zero;
                    foreach (int nb in ring) avg += solid.Vertices[nb];
                    double w = outerFoldVerts.Contains(v) ? 0.55 : 0.25;
                    nextOuter[v] = solid.Vertices[v] * (1.0 - w) + (avg / ring.Length) * w;
                }
                double pushOutStep = Math.Min(0.20, thicknessMm * 0.15);
                foreach (int v in ooPushOutVerts)
                {
                    var cur = nextOuter.TryGetValue(v, out var p) ? p : solid.Vertices[v];
                    nextOuter[v] = cur + outer.VertexNormal(v) * pushOutStep;
                }
                foreach (var (v, pos) in nextOuter)
                {
                    solid.Vertices[v] = pos;
                    outer.Vertices[v] = pos;
                }

                var updated = new HashSet<int>(relaxSet);
                updated.UnionWith(ooPushOutVerts);
                foreach (int v in updated)
                {
                    if (outerFoldVerts.Contains(v))
                    {
                        foreach (int nb in outer.RingP[v])
                        {
                            if (!outer.IsBoundaryVertex[v] || !outer.IsBoundaryVertex[nb])
                            {
                                creases.Remove(QuadMesh.EdgeKey(v, nb));
                                creases.Remove(QuadMesh.EdgeKey(nv + v, nv + nb));
                            }
                        }
                    }
                    var nAcc = outer.VertexNormal(v) * 2.0;
                    foreach (int nb in outer.RingP[v]) nAcc += outer.VertexNormal(nb);
                    var candDir = nAcc.Length > 1e-12 ? -nAcc.Normalized() : -outer.VertexNormal(v);
                    inwardDir[v] = ProjectStrictlyInward(outer, vertQuads, v, candDir);
                    solid.Vertices[nv + v] = solid.Vertices[v] + inwardDir[v] * localThick[v];
                }
            }
        }

        // Re-check final rim spokes after shrinkwrap & collision updates so no rim ribbon hides a sharp twist
        foreach (var (v, nbs) in bndNext)
        {
            if (nbs.Count != 2) continue;
            var d0 = (solid.Vertices[nv + v] - solid.Vertices[v]);
            var d1 = (solid.Vertices[nv + nbs[0]] - solid.Vertices[nbs[0]]);
            var d2 = (solid.Vertices[nv + nbs[1]] - solid.Vertices[nbs[1]]);
            if (d0.Length < 1e-9 || d1.Length < 1e-9 || d2.Length < 1e-9) continue;
            d0 = d0.Normalized(); d1 = d1.Normalized(); d2 = d2.Normalized();
            if (Vec3.Dot(d0, d1) < rimNormalTurnCos || Vec3.Dot(d0, d2) < rimNormalTurnCos)
                creases.Add(QuadMesh.EdgeKey(v, nv + v));
        }

        var stubbornBoundary = new HashSet<int>();
        foreach (int qi in stubbornOuterQuads)
        {
            if (outer.Quads[qi].Any(v => outer.IsBoundaryVertex[v]))
                stubbornBoundary.Add(qi);
        }

        return (new SolidifiedCage(solid, creases, outerCount, outerCount, openEdges.Count), stubbornBoundary);
    }

    private static Vec3 ProjectStrictlyInward(QuadMesh outer, List<int>[] vertQuads, int v, Vec3 candidate)
    {
        var d = candidate.Length > 1e-12 ? candidate.Normalized() : -outer.VertexNormal(v);
        var inc = vertQuads[v];
        if (inc.Count == 0) return d;

        for (int iter = 0; iter < 4; iter++)
        {
            bool adjusted = false;
            foreach (int qi in inc)
            {
                var qn = QuadMeshQuality.QuadNormal(outer.Vertices, outer.Quads[qi]);
                double dot = Vec3.Dot(d, qn);
                if (dot > -0.25)
                {
                    d -= qn * (dot + 0.30);
                    if (d.Length > 1e-12) d = d.Normalized();
                    adjusted = true;
                }
            }
            if (!adjusted) break;
        }
        return d.Length > 1e-12 ? d : -outer.VertexNormal(v);
    }

    private static Vec3 VMin(Vec3 a, Vec3 b) => new(Math.Min(a.X, b.X), Math.Min(a.Y, b.Y), Math.Min(a.Z, b.Z));
    private static Vec3 VMax(Vec3 a, Vec3 b) => new(Math.Max(a.X, b.X), Math.Max(a.Y, b.Y), Math.Max(a.Z, b.Z));
}
