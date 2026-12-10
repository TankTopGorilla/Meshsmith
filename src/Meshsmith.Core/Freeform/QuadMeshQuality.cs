using System.Numerics;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Geometry-processing quality guards for quad control cages and Catmull-Clark Bezier patches:
/// detects and untangles concave/dart/sliver quads, prunes folded scanner border flaps and
/// outer self-intersections, and evaluates fast analytical Bezier normal-fold and SubD
/// triangle-triangle intersection checks so exported B-Rep solids remain strictly manifold
/// and boolean-editable in CAD kernels (SolidWorks/Parasolid, OCCT).
/// </summary>
internal static class QuadMeshQuality
{
    public static List<int>[] BuildVertexQuads(QuadMesh qm)
    {
        var vq = new List<int>[qm.Vertices.Length];
        for (int i = 0; i < vq.Length; i++) vq[i] = new List<int>(4);
        for (int qi = 0; qi < qm.Quads.Length; qi++)
            foreach (int v in qm.Quads[qi]) vq[v].Add(qi);
        return vq;
    }

    public static Vec3 QuadNormal(Vec3[] verts, int[] q)
    {
        var cr = Vec3.Cross(verts[q[2]] - verts[q[0]], verts[q[3]] - verts[q[1]]);
        double len = cr.Length;
        return len > 1e-12 ? cr / len : new Vec3(0, 0, 1);
    }

    /// <summary>
    /// Minimum normalized corner Jacobian sin(angle) signed against <paramref name="refNormal"/>
    /// across all 4 quad corners. Negative values indicate a concave (dart) or inverted quad.
    /// </summary>
    public static double MinCornerCrossDot(Vec3[] verts, int[] q, Vec3 refNormal)
    {
        double minVal = 1.0;
        for (int i = 0; i < 4; i++)
        {
            var e1 = verts[q[(i + 1) & 3]] - verts[q[i]];
            var e2 = verts[q[(i + 3) & 3]] - verts[q[i]];
            double l1 = e1.Length, l2 = e2.Length;
            if (l1 < 1e-9 || l2 < 1e-9) return -1.0;
            double s = Vec3.Dot(Vec3.Cross(e1 / l1, e2 / l2), refNormal);
            if (s < minVal) minVal = s;
        }
        return minVal;
    }

    /// <summary>
    /// Combined convexity and planarity quality score in [-1, 1] for quad <paramref name="qi"/>:
    /// minimum of 4-corner Jacobian sine and diagonal triangle normal dot product.
    /// </summary>
    public static double QuadScore(QuadMesh qm, int qi)
    {
        var q = qm.Quads[qi];
        var v = qm.Vertices;
        var n = QuadNormal(v, q);
        double corner = MinCornerCrossDot(v, q, n);
        var n1 = Vec3.Cross(v[q[1]] - v[q[0]], v[q[2]] - v[q[0]]);
        var n2 = Vec3.Cross(v[q[2]] - v[q[0]], v[q[3]] - v[q[0]]);
        if (n1.Length < 1e-9 || n2.Length < 1e-9) return -1.0;
        double twist = Vec3.Dot(n1.Normalized(), n2.Normalized());
        return Math.Min(corner, twist);
    }

    public static double WorstVertexQuadScore(QuadMesh qm, List<int> incidentQuads)
    {
        double worst = 1.0;
        foreach (int qi in incidentQuads)
        {
            double sc = QuadScore(qm, qi);
            if (sc < worst) worst = sc;
        }
        return worst;
    }

    public static double WorstVertexDihedralCos(QuadMesh qm, List<int> incidentQuads)
    {
        double worst = 1.0;
        foreach (int qi in incidentQuads)
        {
            var n1 = QuadNormal(qm.Vertices, qm.Quads[qi]);
            for (int e = 0; e < 4; e++)
            {
                if (!qm.TryGetTwin(qi, e, out int tq, out _)) continue;
                double c = Vec3.Dot(n1, QuadNormal(qm.Vertices, qm.Quads[tq]));
                if (c < worst) worst = c;
            }
        }
        return worst;
    }

    public static bool CreatesFoldbackDihedral(QuadMesh qm, List<int> incidentQuads, double maxAngleDeg) =>
        WorstVertexDihedralCos(qm, incidentQuads) < Math.Cos(maxAngleDeg * Math.PI / 180.0);

    /// <summary>
    /// Iteratively prunes folded boundary ear flaps and dart boundary quads produced by raw-scan
    /// border noise, then re-sanitizes to guarantee clean 2-manifold pure-quad topology.
    /// </summary>
    public static QuadMesh PruneFoldedBoundaryQuads(QuadMesh qm)
    {
        if (qm.OpenEdgeCount == 0 || qm.Quads.Length <= 4)
            return qm;

        var alive = new bool[qm.Quads.Length];
        Array.Fill(alive, true);
        int removedTotal = 0;

        for (int pass = 0; pass < 4; pass++)
        {
            var edgeCount = new Dictionary<(int, int), int>(qm.Quads.Length * 2);
            var edgeQuads = new Dictionary<(int, int), List<int>>(qm.Quads.Length * 2);
            for (int qi = 0; qi < qm.Quads.Length; qi++)
            {
                if (!alive[qi]) continue;
                var q = qm.Quads[qi];
                for (int e = 0; e < 4; e++)
                {
                    var k = QuadMesh.EdgeKey(q[e], q[(e + 1) & 3]);
                    edgeCount[k] = edgeCount.TryGetValue(k, out int c) ? c + 1 : 1;
                    if (!edgeQuads.TryGetValue(k, out var lst)) edgeQuads[k] = lst = new List<int>(2);
                    lst.Add(qi);
                }
            }

            int removed = 0;
            for (int qi = 0; qi < qm.Quads.Length; qi++)
            {
                if (!alive[qi]) continue;
                var q = qm.Quads[qi];
                int openEdges = 0;
                double maxDih = 0;
                var nq = QuadNormal(qm.Vertices, q);
                for (int e = 0; e < 4; e++)
                {
                    var k = QuadMesh.EdgeKey(q[e], q[(e + 1) & 3]);
                    if (edgeCount[k] == 1)
                    {
                        openEdges++;
                    }
                    else
                    {
                        foreach (int nb in edgeQuads[k])
                        {
                            if (nb == qi) continue;
                            double ang = Math.Acos(Math.Clamp(Vec3.Dot(nq, QuadNormal(qm.Vertices, qm.Quads[nb])), -1.0, 1.0)) * 180.0 / Math.PI;
                            if (ang > maxDih) maxDih = ang;
                        }
                    }
                }

                bool isDart = QuadScore(qm, qi) < 0.0;
                if (openEdges >= 3 ||
                    (openEdges >= 2 && (maxDih > 118.0 || isDart)) ||
                    (openEdges >= 1 && (maxDih > 132.0 || isDart)))
                {
                    alive[qi] = false;
                    removed++;
                }
            }

            removedTotal += removed;
            if (removed == 0) break;
        }

        if (removedTotal == 0) return qm;

        var kept = new List<int[]>(qm.Quads.Length - removedTotal);
        for (int qi = 0; qi < qm.Quads.Length; qi++)
            if (alive[qi]) kept.Add(qm.Quads[qi]);
        if (kept.Count == 0) return qm;

        return QuadTopologySanitizer.Sanitize(new QuadMesh(qm.Vertices, kept.ToArray()));
    }

    /// <summary>
    /// Drops boundary-touching quads involved in non-adjacent outer-vs-outer self-intersections
    /// (typically curled double-wall scanner scraps on open scan borders).
    /// </summary>
    public static QuadMesh PruneOuterSelfIntersections(QuadMesh qm)
    {
        if (qm.OpenEdgeCount == 0 || qm.Quads.Length <= 8)
            return qm;

        for (int round = 0; round < 4; round++)
        {
            var hits = FindNonAdjQuadIntersections(qm);
            if (hits.Count == 0) break;
            var toDrop = new HashSet<int>();
            foreach (var (qi, qj) in hits)
            {
                if (qm.Quads[qi].Any(v => qm.IsBoundaryVertex[v])) toDrop.Add(qi);
                if (qm.Quads[qj].Any(v => qm.IsBoundaryVertex[v])) toDrop.Add(qj);
            }
            if (toDrop.Count == 0 || toDrop.Count >= qm.Quads.Length - 4) break;
            var kept = new List<int[]>(qm.Quads.Length - toDrop.Count);
            for (int qi = 0; qi < qm.Quads.Length; qi++)
                if (!toDrop.Contains(qi)) kept.Add(qm.Quads[qi]);
            qm = PruneFoldedBoundaryQuads(QuadTopologySanitizer.Sanitize(new QuadMesh(qm.Vertices, kept.ToArray())));
        }
        return qm;
    }

    /// <summary>
    /// Drops any remaining boundary-touching dart quad that could not be untangled in place.
    /// </summary>
    public static QuadMesh PruneRemainingBoundaryDarts(QuadMesh qm)
    {
        if (qm.OpenEdgeCount == 0 || qm.Quads.Length <= 8)
            return qm;

        var toDrop = new HashSet<int>();
        for (int qi = 0; qi < qm.Quads.Length; qi++)
        {
            if (QuadScore(qm, qi) < 0.02 && qm.Quads[qi].Any(v => qm.IsBoundaryVertex[v]))
                toDrop.Add(qi);
        }
        if (toDrop.Count == 0 || toDrop.Count >= qm.Quads.Length - 4) return qm;
        var kept = new List<int[]>(qm.Quads.Length - toDrop.Count);
        for (int qi = 0; qi < qm.Quads.Length; qi++)
            if (!toDrop.Contains(qi)) kept.Add(qm.Quads[qi]);
        return PruneFoldedBoundaryQuads(QuadTopologySanitizer.Sanitize(new QuadMesh(qm.Vertices, kept.ToArray())));
    }

    /// <summary>
    /// Post-fit outer hygiene: drops any boundary quad that still produces a Catmull-Clark
    /// Bezier normal fold or adjacent SubD self-intersection after shrinkwrap.
    /// </summary>
    public static QuadMesh PrunePostFitOuterDefects(QuadMesh qm, HashSet<(int, int)> initialCreases, double hardCreaseAngleDeg)
    {
        if (qm.OpenEdgeCount == 0 || qm.Quads.Length <= 8)
            return qm;

        var creases = initialCreases;
        for (int round = 0; round < 3; round++)
        {
            var eval = new CatmullClarkBezierEvaluator(qm, creases);
            var hits = FindSubdQuadIntersections(qm, eval, includeAdjacent: true, gridSub: 2);
            var toDrop = new HashSet<int>();
            foreach (var (qi, qj) in hits)
            {
                if (qm.Quads[qi].Any(v => qm.IsBoundaryVertex[v])) toDrop.Add(qi);
                if (qm.Quads[qj].Any(v => qm.IsBoundaryVertex[v])) toDrop.Add(qj);
            }
            for (int qi = 0; qi < qm.Quads.Length; qi++)
            {
                if (qm.Quads[qi].Any(v => qm.IsBoundaryVertex[v]) && BezierHasNormalFold(eval.ComputeBezierPatch(qi, 0)))
                    toDrop.Add(qi);
            }
            if (toDrop.Count == 0 || toDrop.Count >= qm.Quads.Length - 4) break;
            var kept = new List<int[]>(qm.Quads.Length - toDrop.Count);
            for (int qi = 0; qi < qm.Quads.Length; qi++)
                if (!toDrop.Contains(qi)) kept.Add(qm.Quads[qi]);
            qm = PruneFoldedBoundaryQuads(QuadTopologySanitizer.Sanitize(new QuadMesh(qm.Vertices, kept.ToArray())));
            creases = qm.DetectCreaseEdges(hardCreaseAngleDeg);
        }
        return qm;
    }

    /// <summary>
    /// Locally untangles non-convex/dart/sliver quads and blunts razor-sharp (&gt;118°) raw-scan
    /// crease spikes via surface-projected damped Laplacian relaxation. Clean regions are untouched.
    /// </summary>
    public static void UntangleQuadMesh(
        QuadMesh qm,
        SpatialSurfaceIndex targetIndex,
        int passes = 10,
        CancellationToken cancellationToken = default,
        double badScoreThreshold = 0.25,
        double maxDihedralDeg = 128.0)
    {
        if (qm.Quads.Length == 0) return;
        var vertQuads = BuildVertexQuads(qm);
        double maxDihCos = Math.Cos(maxDihedralDeg * Math.PI / 180.0);

        for (int pass = 0; pass < passes; pass++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var badVerts = new HashSet<int>();
            var spikeVerts = new HashSet<int>();

            for (int qi = 0; qi < qm.Quads.Length; qi++)
            {
                if (QuadScore(qm, qi) < badScoreThreshold)
                {
                    foreach (int v in qm.Quads[qi]) badVerts.Add(v);
                }

                var nq = QuadNormal(qm.Vertices, qm.Quads[qi]);
                for (int e = 0; e < 4; e++)
                {
                    if (!qm.TryGetTwin(qi, e, out int tq, out _)) continue;
                    if (Vec3.Dot(nq, QuadNormal(qm.Vertices, qm.Quads[tq])) < maxDihCos)
                    {
                        spikeVerts.Add(qm.Quads[qi][e]);
                        spikeVerts.Add(qm.Quads[qi][(e + 1) & 3]);
                    }
                }
            }

            if (badVerts.Count == 0 && spikeVerts.Count == 0) break;

            if (spikeVerts.Count > 0)
            {
                var nextPos = new Dictionary<int, Vec3>(spikeVerts.Count);
                foreach (int v in spikeVerts)
                {
                    if (!qm.VertexUsed[v] || qm.RingP[v].Length < 2) continue;
                    var sum = Vec3.Zero;
                    foreach (int nb in qm.RingP[v]) sum += qm.Vertices[nb];
                    nextPos[v] = qm.Vertices[v] * 0.45 + (sum / qm.RingP[v].Length) * 0.55;
                }
                foreach (var (v, pos) in nextPos) qm.Vertices[v] = pos;
            }

            foreach (int v in badVerts)
            {
                if (!qm.VertexUsed[v] || qm.RingP[v].Length < 2) continue;
                Vec3 target;
                if (qm.IsBoundaryVertex[v])
                {
                    var bSum = Vec3.Zero;
                    int bCnt = 0;
                    foreach (int nb in qm.RingP[v])
                    {
                        if (qm.IsBoundaryVertex[nb]) { bSum += qm.Vertices[nb]; bCnt++; }
                    }
                    if (bCnt >= 2) target = bSum * (1.0 / bCnt);
                    else continue;
                }
                else
                {
                    var sum = Vec3.Zero;
                    foreach (int nb in qm.RingP[v]) sum += qm.Vertices[nb];
                    target = sum * (1.0 / qm.RingP[v].Length);
                }

                var moved = qm.Vertices[v] + (target - qm.Vertices[v]) * 0.65;
                var (proj, _) = targetIndex.ClosestPoint(moved);
                var cand = moved * 0.55 + proj * 0.45;
                double curScore = WorstVertexQuadScore(qm, vertQuads[v]);
                var saved = qm.Vertices[v];
                qm.Vertices[v] = cand;
                if (WorstVertexQuadScore(qm, vertQuads[v]) <= curScore)
                {
                    qm.Vertices[v] = moved;
                    if (curScore >= 0.05 && WorstVertexQuadScore(qm, vertQuads[v]) <= curScore)
                        qm.Vertices[v] = saved;
                }
            }
        }
    }

    public static void RelaxOuterSelfIntersections(QuadMesh qm, int passes = 6)
    {
        for (int p = 0; p < passes; p++)
        {
            var hits = FindNonAdjQuadIntersections(qm);
            if (hits.Count == 0) break;
            var verts = new HashSet<int>();
            foreach (var (qi, qj) in hits)
            {
                foreach (int v in qm.Quads[qi]) verts.Add(v);
                foreach (int v in qm.Quads[qj]) verts.Add(v);
            }
            var next = new Dictionary<int, Vec3>(verts.Count);
            foreach (int v in verts)
            {
                var ring = qm.RingP[v];
                if (ring.Length < 2) continue;
                var avg = Vec3.Zero;
                foreach (int nb in ring) avg += qm.Vertices[nb];
                next[v] = qm.Vertices[v] * 0.40 + (avg / ring.Length) * 0.60;
            }
            foreach (var (v, pos) in next) qm.Vertices[v] = pos;
        }
    }

    public static void RelaxFoldedBezierQuads(QuadMesh qm, HashSet<(int, int)> creases, int passes = 6)
    {
        for (int pass = 0; pass < passes; pass++)
        {
            var eval = new CatmullClarkBezierEvaluator(qm, creases);
            var badVerts = new HashSet<int>();
            for (int qi = 0; qi < qm.Quads.Length; qi++)
            {
                if (BezierHasNormalFold(eval.ComputeBezierPatch(qi, 0)))
                {
                    foreach (int v in qm.Quads[qi]) badVerts.Add(v);
                }
            }
            if (badVerts.Count == 0) break;
            var next = new Dictionary<int, Vec3>(badVerts.Count);
            foreach (int v in badVerts)
            {
                var ring = qm.RingP[v];
                if (ring.Length < 2) continue;
                var avg = Vec3.Zero;
                foreach (int nb in ring) avg += qm.Vertices[nb];
                next[v] = qm.Vertices[v] * 0.40 + (avg / ring.Length) * 0.60;
            }
            foreach (var (v, pos) in next) qm.Vertices[v] = pos;
        }
    }

    /// <summary>
    /// Analytically samples the 5x5 partial-derivative normal field of a 4x4 bicubic Bezier patch
    /// and returns true if any adjacent sample normals flip sign (indicating a local foldback).
    /// </summary>
    public static bool BezierHasNormalFold(Vec3[,] bez)
    {
        var nrms = new Vec3[5, 5];
        for (int iu = 0; iu <= 4; iu++)
        for (int iv = 0; iv <= 4; iv++)
        {
            EvalBezierD1(bez, iu * 0.25, iv * 0.25, out var du, out var dv);
            var cr = Vec3.Cross(du, dv);
            double l = cr.Length;
            nrms[iu, iv] = l > 1e-12 ? cr / l : Vec3.Zero;
        }
        for (int iu = 0; iu <= 4; iu++)
        for (int iv = 0; iv <= 4; iv++)
        {
            if (iu < 4 && Vec3.Dot(nrms[iu, iv], nrms[iu + 1, iv]) < 0.0) return true;
            if (iv < 4 && Vec3.Dot(nrms[iu, iv], nrms[iu, iv + 1]) < 0.0) return true;
        }
        return false;
    }

    public static Vec3 EvalBezier(Vec3[,] b, double u, double v)
    {
        double mu = 1.0 - u, mv = 1.0 - v;
        double bu0 = mu * mu * mu, bu1 = 3 * u * mu * mu, bu2 = 3 * u * u * mu, bu3 = u * u * u;
        double bv0 = mv * mv * mv, bv1 = 3 * v * mv * mv, bv2 = 3 * v * v * mv, bv3 = v * v * v;
        return
            b[0, 0] * (bu0 * bv0) + b[0, 1] * (bu0 * bv1) + b[0, 2] * (bu0 * bv2) + b[0, 3] * (bu0 * bv3) +
            b[1, 0] * (bu1 * bv0) + b[1, 1] * (bu1 * bv1) + b[1, 2] * (bu1 * bv2) + b[1, 3] * (bu1 * bv3) +
            b[2, 0] * (bu2 * bv0) + b[2, 1] * (bu2 * bv1) + b[2, 2] * (bu2 * bv2) + b[2, 3] * (bu2 * bv3) +
            b[3, 0] * (bu3 * bv0) + b[3, 1] * (bu3 * bv1) + b[3, 2] * (bu3 * bv2) + b[3, 3] * (bu3 * bv3);
    }

    public static void EvalBezierD1(Vec3[,] b, double u, double v, out Vec3 du, out Vec3 dv)
    {
        double mu = 1.0 - u, mv = 1.0 - v;
        double[] bu = [mu * mu * mu, 3 * u * mu * mu, 3 * u * u * mu, u * u * u];
        double[] bv = [mv * mv * mv, 3 * v * mv * mv, 3 * v * v * mv, v * v * v];
        double[] dbu = [-3 * mu * mu, 3 * mu * mu - 6 * u * mu, 6 * u * mu - 3 * u * u, 3 * u * u];
        double[] dbv = [-3 * mv * mv, 3 * mv * mv - 6 * v * mv, 6 * v * mv - 3 * v * v, 3 * v * v];
        du = Vec3.Zero;
        dv = Vec3.Zero;
        for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
        {
            du += b[i, j] * (dbu[i] * bv[j]);
            dv += b[i, j] * (bu[i] * dbv[j]);
        }
    }

    public static List<(int QuadA, int QuadB)> FindNonAdjQuadIntersections(QuadMesh qm)
    {
        int nq = qm.Quads.Length;
        var boxes = new (Vector3 Min, Vector3 Max)[nq];
        var tris = new (Vector3 A, Vector3 B, Vector3 C)[nq * 2];
        var vsets = new HashSet<int>[nq];

        for (int qi = 0; qi < nq; qi++)
        {
            var q = qm.Quads[qi];
            vsets[qi] = [q[0], q[1], q[2], q[3]];
            var p0 = ToV3(qm.Vertices[q[0]]);
            var p1 = ToV3(qm.Vertices[q[1]]);
            var p2 = ToV3(qm.Vertices[q[2]]);
            var p3 = ToV3(qm.Vertices[q[3]]);
            tris[2 * qi] = (p0, p1, p2);
            tris[2 * qi + 1] = (p0, p2, p3);
            boxes[qi] = (
                Vector3.Min(Vector3.Min(p0, p1), Vector3.Min(p2, p3)),
                Vector3.Max(Vector3.Max(p0, p1), Vector3.Max(p2, p3)));
        }

        var hits = new List<(int, int)>();
        for (int i = 0; i < nq; i++)
        {
            var bi = boxes[i];
            for (int j = i + 1; j < nq; j++)
            {
                var bj = boxes[j];
                if (bi.Max.X < bj.Min.X || bj.Max.X < bi.Min.X ||
                    bi.Max.Y < bj.Min.Y || bj.Max.Y < bi.Min.Y ||
                    bi.Max.Z < bj.Min.Z || bj.Max.Z < bi.Min.Z)
                    continue;
                if (vsets[i].Overlaps(vsets[j])) continue;
                bool hit = false;
                for (int a = 0; a < 2 && !hit; a++)
                for (int b = 0; b < 2 && !hit; b++)
                {
                    var ta = ShrinkTri(tris[2 * i + a], 0.99f);
                    var tb = ShrinkTri(tris[2 * j + b], 0.99f);
                    if (TriTriIntersect(ta.A, ta.B, ta.C, tb.A, tb.B, tb.C))
                        hit = true;
                }
                if (hit) hits.Add((i, j));
            }
        }
        return hits;
    }

    public static List<(int QuadA, int QuadB)> FindSubdQuadIntersections(
        QuadMesh qm,
        CatmullClarkBezierEvaluator eval,
        bool includeAdjacent,
        int gridSub = 2)
    {
        int nq = qm.Quads.Length;
        var boxes = new (Vector3 Min, Vector3 Max)[nq];
        var tris = new (Vector3 A, Vector3 B, Vector3 C)[nq][];
        var vsets = new HashSet<int>[nq];

        for (int qi = 0; qi < nq; qi++)
        {
            var q = qm.Quads[qi];
            vsets[qi] = [q[0], q[1], q[2], q[3]];
            var bez = eval.ComputeBezierPatch(qi, 0);
            var pts = new Vector3[gridSub + 1, gridSub + 1];
            Vector3 minB = new(float.MaxValue), maxB = new(float.MinValue);
            for (int iu = 0; iu <= gridSub; iu++)
            for (int iv = 0; iv <= gridSub; iv++)
            {
                var pv = ToV3(EvalBezier(bez, (double)iu / gridSub, (double)iv / gridSub));
                pts[iu, iv] = pv;
                minB = Vector3.Min(minB, pv);
                maxB = Vector3.Max(maxB, pv);
            }
            boxes[qi] = (minB, maxB);
            var tl = new (Vector3, Vector3, Vector3)[gridSub * gridSub * 2];
            int idx = 0;
            for (int iu = 0; iu < gridSub; iu++)
            for (int iv = 0; iv < gridSub; iv++)
            {
                tl[idx++] = (pts[iu, iv], pts[iu + 1, iv], pts[iu + 1, iv + 1]);
                tl[idx++] = (pts[iu, iv], pts[iu + 1, iv + 1], pts[iu, iv + 1]);
            }
            tris[qi] = tl;
        }

        // Spatial grid acceleration so 8,000+ quads execute in ~30 ms instead of O(N^2)
        Vector3 gMin = new(float.MaxValue), gMax = new(float.MinValue);
        float avgDiag = 0f;
        for (int i = 0; i < nq; i++)
        {
            gMin = Vector3.Min(gMin, boxes[i].Min);
            gMax = Vector3.Max(gMax, boxes[i].Max);
            avgDiag += (boxes[i].Max - boxes[i].Min).Length();
        }
        float cellSize = nq > 0 ? Math.Max(avgDiag / nq * 1.5f, 1e-2f) : 10f;
        float invCell = 1f / cellSize;

        var grid = new Dictionary<(int, int, int), List<int>>(nq * 2);
        for (int i = 0; i < nq; i++)
        {
            var b = boxes[i];
            int x0 = (int)MathF.Floor((b.Min.X - gMin.X) * invCell);
            int y0 = (int)MathF.Floor((b.Min.Y - gMin.Y) * invCell);
            int z0 = (int)MathF.Floor((b.Min.Z - gMin.Z) * invCell);
            int x1 = Math.Min(x0 + 24, (int)MathF.Floor((b.Max.X - gMin.X) * invCell));
            int y1 = Math.Min(y0 + 24, (int)MathF.Floor((b.Max.Y - gMin.Y) * invCell));
            int z1 = Math.Min(z0 + 24, (int)MathF.Floor((b.Max.Z - gMin.Z) * invCell));
            for (int x = x0; x <= x1; x++)
            for (int y = y0; y <= y1; y++)
            for (int z = z0; z <= z1; z++)
            {
                var key = (x, y, z);
                if (!grid.TryGetValue(key, out var list))
                    grid[key] = list = new List<int>(8);
                list.Add(i);
            }
        }

        var checkedPairs = new HashSet<long>(nq * 8);
        var hits = new List<(int, int)>();

        foreach (var bucket in grid.Values)
        {
            int cnt = bucket.Count;
            if (cnt < 2) continue;
            for (int ai = 0; ai < cnt; ai++)
            {
                int i = bucket[ai];
                var bi = boxes[i];
                for (int biIdx = ai + 1; biIdx < cnt; biIdx++)
                {
                    int j = bucket[biIdx];
                    int lo = i < j ? i : j, hi = i < j ? j : i;
                    long pairKey = ((long)lo << 32) | (uint)hi;
                    if (!checkedPairs.Add(pairKey)) continue;

                    var bj = boxes[j];
                    if (bi.Max.X < bj.Min.X || bj.Max.X < bi.Min.X ||
                        bi.Max.Y < bj.Min.Y || bj.Max.Y < bi.Min.Y ||
                        bi.Max.Z < bj.Min.Z || bj.Max.Z < bi.Min.Z)
                        continue;

                    bool adj = vsets[lo].Overlaps(vsets[hi]);
                    if (adj && !includeAdjacent) continue;
                    float shrink = adj ? 0.90f : 0.98f;

                    if (TriListsIntersect(tris[lo], tris[hi], shrink))
                        hits.Add((lo, hi));
                }
            }
        }

        // Deterministic ordering
        hits.Sort((a, b) => a.Item1 != b.Item1 ? a.Item1.CompareTo(b.Item1) : a.Item2.CompareTo(b.Item2));
        return hits;
    }

    public static bool RayTriHit(Vec3 orig, Vec3 dir, Vec3 v0, Vec3 v1, Vec3 v2, out double t)
    {
        t = 0;
        var e1 = v1 - v0;
        var e2 = v2 - v0;
        var h = Vec3.Cross(dir, e2);
        double a = Vec3.Dot(e1, h);
        if (Math.Abs(a) < 1e-10) return false;
        double f = 1.0 / a;
        var s = orig - v0;
        double u = f * Vec3.Dot(s, h);
        if (u < 0.0 || u > 1.0) return false;
        var q = Vec3.Cross(s, e1);
        double v = f * Vec3.Dot(dir, q);
        if (v < 0.0 || u + v > 1.0) return false;
        t = f * Vec3.Dot(e2, q);
        return t > 0.0;
    }

    private static bool TriListsIntersect(
        (Vector3 A, Vector3 B, Vector3 C)[] t1,
        (Vector3 A, Vector3 B, Vector3 C)[] t2,
        float shrink)
    {
        for (int a = 0; a < t1.Length; a++)
        {
            var (a0, a1, a2) = ShrinkTri(t1[a], shrink);
            var amin = Vector3.Min(a0, Vector3.Min(a1, a2));
            var amax = Vector3.Max(a0, Vector3.Max(a1, a2));
            for (int b = 0; b < t2.Length; b++)
            {
                var (b0, b1, b2) = ShrinkTri(t2[b], shrink);
                var bmin = Vector3.Min(b0, Vector3.Min(b1, b2));
                var bmax = Vector3.Max(b0, Vector3.Max(b1, b2));
                if (amax.X < bmin.X || bmax.X < amin.X ||
                    amax.Y < bmin.Y || bmax.Y < amin.Y ||
                    amax.Z < bmin.Z || bmax.Z < amin.Z)
                    continue;
                if (TriTriIntersect(a0, a1, a2, b0, b1, b2))
                    return true;
            }
        }
        return false;
    }

    private static Vector3 ToV3(Vec3 v) => new((float)v.X, (float)v.Y, (float)v.Z);

    private static (Vector3 A, Vector3 B, Vector3 C) ShrinkTri((Vector3 A, Vector3 B, Vector3 C) t, float s)
    {
        var c = (t.A + t.B + t.C) * (1f / 3f);
        return (c + (t.A - c) * s, c + (t.B - c) * s, c + (t.C - c) * s);
    }

    private static bool SegTriIntersect(Vector3 p0, Vector3 p1, Vector3 v0, Vector3 v1, Vector3 v2)
    {
        var d = p1 - p0;
        var e1 = v1 - v0;
        var e2 = v2 - v0;
        var h = Vector3.Cross(d, e2);
        float a = Vector3.Dot(e1, h);
        if (MathF.Abs(a) < 1e-7f) return false;
        float f = 1f / a;
        var s = p0 - v0;
        float u = f * Vector3.Dot(s, h);
        if (u < 0f || u > 1f) return false;
        var q = Vector3.Cross(s, e1);
        float v = f * Vector3.Dot(d, q);
        if (v < 0f || u + v > 1f) return false;
        float t = f * Vector3.Dot(e2, q);
        return t > 1e-4f && t < 1f - 1e-4f;
    }

    private static bool TriTriIntersect(Vector3 a0, Vector3 a1, Vector3 a2, Vector3 b0, Vector3 b1, Vector3 b2) =>
        SegTriIntersect(a0, a1, b0, b1, b2) || SegTriIntersect(a1, a2, b0, b1, b2) || SegTriIntersect(a2, a0, b0, b1, b2) ||
        SegTriIntersect(b0, b1, a0, a1, a2) || SegTriIntersect(b1, b2, a0, a1, a2) || SegTriIntersect(b2, b0, a0, a1, a2);
}
