using Meshsmith.Core.Geometry;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Topology-preserving quad singularity pair simplifier.
/// Cancels interior <c>(valence 3, valence 5)</c> extraordinary-vertex pairs via strictly
/// irregularity-reducing quad diagonal collapses and 2-quad interior edge rotations, while
/// honoring boundary vertices, locked crease edges, <see cref="QuadMeshQuality.QuadScore"/> &gt;= 0.28,
/// exact link conditions (guaranteeing 2-manifoldness), and optional bilateral mirror symmetry.
/// </summary>
public static class QuadSingularitySimplifier
{
    private const double MinQuadScore = 0.28;
    private const double MinNormalAgreement = 0.35;
    private const int MaxPasses = 8;

    private readonly record struct CollapseOp(int QuadIdx, int KeepVert, int DropVert, int OtherA, int OtherB);
    private readonly record struct EdgeRotateOp(int Quad1, int Quad2, int[] NewQ1, int[] NewQ2);

    /// <summary>
    /// Iteratively simplifies interior <c>(3, 5)</c> singularity pairs on <paramref name="qm"/> without
    /// introducing non-manifold edges, doublets, inverted quads, locked-edge violations, or symmetry breaks.
    /// </summary>
    public static QuadMesh Simplify(
        QuadMesh qm,
        HashSet<(int, int)>? lockedEdges = null,
        int[]? mirrorVertexOf = null) =>
        Simplify(qm, lockedEdges, mirrorVertexOf, out _);

    /// <summary>
    /// Iteratively simplifies interior <c>(3, 5)</c> singularity pairs on <paramref name="qm"/> and
    /// returns the updated <paramref name="updatedMirrorVertexOf"/> map remapped to the compacted output cage.
    /// </summary>
    public static QuadMesh Simplify(
        QuadMesh qm,
        HashSet<(int, int)>? lockedEdges,
        int[]? mirrorVertexOf,
        out int[]? updatedMirrorVertexOf)
    {
        if (qm.Quads.Length < 4 || qm.NonManifoldEdgeCount > 0)
        {
            updatedMirrorVertexOf = mirrorVertexOf;
            return qm;
        }

        if (mirrorVertexOf is not null && mirrorVertexOf.Length != qm.Vertices.Length)
            throw new ArgumentException("mirrorVertexOf length must match vertex count.", nameof(mirrorVertexOf));

        var cur = qm;
        var curLocked = lockedEdges is not null && lockedEdges.Count > 0
            ? NormalizeEdgeSet(lockedEdges)
            : null;
        int[]? curMirror = mirrorVertexOf is not null ? (int[])mirrorVertexOf.Clone() : null;

        for (int pass = 0; pass < MaxPasses; pass++)
        {
            bool changed = false;

            // Phase 1: Quad diagonal collapse (merges opposite corners (v0, v2) to midpoint, removes quad Q).
            // Valence algebra: val'(vM) = val(v0) + val(v2) - 2, val'(v1) = val(v1) - 1, val'(v3) = val(v3) - 1.
            // Cancels (3,5,3,5) -> (4,4,4), (3,5,3,4) -> (4,4,3), (3,5,4,5) -> (5,4,4), etc.
            if (TryApplyDiagonalCollapses(cur, curLocked, curMirror, out var afterCollapse, out var nextLocked, out var nextMirror))
            {
                cur = afterCollapse;
                curLocked = nextLocked;
                curMirror = nextMirror;
                changed = true;
            }

            // Phase 2: 2-quad interior edge rotation (rotates shared interior edge (a,b) to (c,f) or (d,e)).
            // Valence algebra: val'(a)=val(a)-1, val'(b)=val(b)-1, val'(c)=val(c)+1, val'(f)=val(f)+1.
            // Cancels (5,5,3,3) -> (4,4,4,4), (5,5,3,4) -> (4,4,4,5), (5,4,3,3) -> (4,3,4,4), etc.
            if (TryApplyEdgeRotations(cur, curLocked, curMirror, out var afterRotate))
            {
                cur = afterRotate;
                changed = true;
            }

            if (!changed)
                break;
        }

        updatedMirrorVertexOf = curMirror;
        return cur;
    }

    private static bool TryApplyDiagonalCollapses(
        QuadMesh qm,
        HashSet<(int, int)>? lockedEdges,
        int[]? mirrorVertexOf,
        out QuadMesh result,
        out HashSet<(int, int)>? nextLocked,
        out int[]? nextMirror)
    {
        result = qm;
        nextLocked = lockedEdges;
        nextMirror = mirrorVertexOf;

        int nv = qm.Vertices.Length;
        int nq = qm.Quads.Length;
        var vertOnLocked = BuildLockedVertexMask(nv, lockedEdges);
        var touchedVerts = new bool[nv];
        var ops = new List<CollapseOp>();

        for (int qi = 0; qi < nq; qi++)
        {
            var q = qm.Quads[qi];
            if (qm.IsBoundaryVertex[q[0]] || qm.IsBoundaryVertex[q[1]] ||
                qm.IsBoundaryVertex[q[2]] || qm.IsBoundaryVertex[q[3]])
                continue;

            // Try both diagonals: d=0 merges (q[0], q[2]), d=1 merges (q[1], q[3])
            for (int d = 0; d < 2; d++)
            {
                int v0 = q[d];
                int v1 = q[(d + 1) & 3];
                int v2 = q[(d + 2) & 3];
                int v3 = q[(d + 3) & 3];

                if (!CanCollapseDiagonal(qm, qi, v0, v1, v2, v3, lockedEdges, vertOnLocked, touchedVerts))
                    continue;

                if (mirrorVertexOf is null)
                {
                    var op = new CollapseOp(qi, v0, v2, v1, v3);
                    ops.Add(op);
                    MarkCollapseFootprint(qm, v0, v2, touchedVerts);
                    break;
                }

                // Symmetry-preserving paired collapse
                int mv0 = mirrorVertexOf[v0];
                int mv1 = mirrorVertexOf[v1];
                int mv2 = mirrorVertexOf[v2];
                int mv3 = mirrorVertexOf[v3];

                int mQi = FindMirroredQuad(qm, mv0, mv1, mv2, mv3);
                if (mQi < 0) continue;

                if (mQi == qi)
                {
                    // Self-symmetric quad straddling the centerline:
                    // valid iff (mv0==v0 && mv2==v2) or (mv0==v2 && mv2==v0), so midpoint stays on symmetry plane.
                    if ((mv0 == v0 && mv2 == v2) || (mv0 == v2 && mv2 == v0))
                    {
                        ops.Add(new CollapseOp(qi, v0, v2, v1, v3));
                        MarkCollapseFootprint(qm, v0, v2, touchedVerts);
                        break;
                    }
                    continue;
                }

                // Distinct mirror quad: require disjoint 1-ring vertex footprints so both collapses are independent
                if (!AreCollapseFootprintsDisjoint(qm, v0, v2, mv0, mv2))
                    continue;

                if (!CanCollapseDiagonal(qm, mQi, mv0, mv1, mv2, mv3, lockedEdges, vertOnLocked, touchedVerts))
                    continue;

                ops.Add(new CollapseOp(qi, v0, v2, v1, v3));
                ops.Add(new CollapseOp(mQi, mv0, mv2, mv1, mv3));
                MarkCollapseFootprint(qm, v0, v2, touchedVerts);
                MarkCollapseFootprint(qm, mv0, mv2, touchedVerts);
                break;
            }
        }

        if (ops.Count == 0)
            return false;

        // Apply all disjoint collapses simultaneously
        var verts = (Vec3[])qm.Vertices.Clone();
        var vertReplace = new int[nv];
        for (int i = 0; i < nv; i++) vertReplace[i] = i;
        var dropQuad = new bool[nq];
        int[]? updatedMirror = mirrorVertexOf is not null ? new int[nv] : null;

        for (int i = 0; i < ops.Count; i++)
        {
            var op = ops[i];
            dropQuad[op.QuadIdx] = true;
            verts[op.KeepVert] = (qm.Vertices[op.KeepVert] + qm.Vertices[op.DropVert]) * 0.5;
            vertReplace[op.DropVert] = op.KeepVert;
        }

        if (updatedMirror is not null && mirrorVertexOf is not null)
        {
            Array.Fill(updatedMirror, -1);
            for (int v = 0; v < nv; v++)
            {
                int rv = vertReplace[v];
                int rm = vertReplace[mirrorVertexOf[v]];
                updatedMirror[rv] = rm;
            }
        }

        var rawQuads = new List<int[]>(nq - ops.Count);
        for (int qi = 0; qi < nq; qi++)
        {
            if (dropQuad[qi]) continue;
            var q = qm.Quads[qi];
            rawQuads.Add([vertReplace[q[0]], vertReplace[q[1]], vertReplace[q[2]], vertReplace[q[3]]]);
        }

        // Compact unused vertices and remap locked edges + mirror table
        var remap = new int[nv];
        Array.Fill(remap, -1);
        var finalVerts = new List<Vec3>(nv - ops.Count);
        var finalQuads = new int[rawQuads.Count][];

        for (int qi = 0; qi < rawQuads.Count; qi++)
        {
            var q = rawQuads[qi];
            var nqArr = new int[4];
            for (int c = 0; c < 4; c++)
            {
                int oldV = q[c];
                int newV = remap[oldV];
                if (newV < 0)
                {
                    newV = finalVerts.Count;
                    remap[oldV] = newV;
                    finalVerts.Add(verts[oldV]);
                }
                nqArr[c] = newV;
            }
            finalQuads[qi] = nqArr;
        }

        var candidateMesh = new QuadMesh(finalVerts.ToArray(), finalQuads);
        if (candidateMesh.NonManifoldEdgeCount > 0)
            return false;

        HashSet<(int, int)>? remappedLocked = null;
        if (lockedEdges is not null)
        {
            remappedLocked = new HashSet<(int, int)>(lockedEdges.Count);
            foreach (var (u, v) in lockedEdges)
            {
                int nu = remap[vertReplace[u]];
                int nv2 = remap[vertReplace[v]];
                if (nu >= 0 && nv2 >= 0 && nu != nv2)
                    remappedLocked.Add(QuadMesh.EdgeKey(nu, nv2));
            }
        }

        int[]? remappedMirror = null;
        if (updatedMirror is not null)
        {
            remappedMirror = new int[finalVerts.Count];
            for (int oldV = 0; oldV < nv; oldV++)
            {
                int newV = remap[oldV];
                if (newV < 0) continue;
                int newM = remap[updatedMirror[oldV]];
                if (newM < 0) return false;
                remappedMirror[newV] = newM;
            }
        }

        result = candidateMesh;
        nextLocked = remappedLocked;
        nextMirror = remappedMirror;
        return true;
    }

    private static bool CanCollapseDiagonal(
        QuadMesh qm,
        int qi,
        int v0, int v1, int v2, int v3,
        HashSet<(int, int)>? lockedEdges,
        bool[] vertOnLocked,
        bool[] touchedVerts)
    {
        if (qm.IsBoundaryVertex[v0] || qm.IsBoundaryVertex[v1] ||
            qm.IsBoundaryVertex[v2] || qm.IsBoundaryVertex[v3])
            return false;

        int val0 = qm.VertexValence[v0];
        int val1 = qm.VertexValence[v1];
        int val2 = qm.VertexValence[v2];
        int val3 = qm.VertexValence[v3];

        // Prevent interior valence-2 doublets
        int valM = val0 + val2 - 2;
        if (val1 < 4 || val3 < 4 || valM < 3)
            return false;

        // Require strict reduction in BOTH extraordinary vertex count and total irregularity,
        // without worsening the maximum valence deviation.
        int beforeExtra = Extra(val0) + Extra(val1) + Extra(val2) + Extra(val3);
        int afterExtra = Extra(valM) + Extra(val1 - 1) + Extra(val3 - 1);
        if (afterExtra >= beforeExtra)
            return false;

        int beforeIrreg = Math.Abs(val0 - 4) + Math.Abs(val1 - 4) + Math.Abs(val2 - 4) + Math.Abs(val3 - 4);
        int afterIrreg = Math.Abs(valM - 4) + Math.Abs(val1 - 5) + Math.Abs(val3 - 5);
        if (afterIrreg >= beforeIrreg)
            return false;

        int beforeMaxDev = Math.Max(Math.Max(Math.Abs(val0 - 4), Math.Abs(val1 - 4)),
                                    Math.Max(Math.Abs(val2 - 4), Math.Abs(val3 - 4)));
        int afterMaxDev = Math.Max(Math.Abs(valM - 4), Math.Max(Math.Abs(val1 - 5), Math.Abs(val3 - 5)));
        if (afterMaxDev > beforeMaxDev)
            return false;

        // Respect locked crease edges (neither merged corner may move off a locked crease)
        if (vertOnLocked[v0] || vertOnLocked[v2])
            return false;
        if (lockedEdges is not null)
        {
            if (lockedEdges.Contains(QuadMesh.EdgeKey(v0, v1)) ||
                lockedEdges.Contains(QuadMesh.EdgeKey(v1, v2)) ||
                lockedEdges.Contains(QuadMesh.EdgeKey(v2, v3)) ||
                lockedEdges.Contains(QuadMesh.EdgeKey(v3, v0)))
                return false;
        }

        // Check untouched 1-ring footprint in this pass
        if (IsCollapseFootprintTouched(qm, v0, v2, touchedVerts))
            return false;

        // Exact link condition:
        // 1) RingP[v0] intersect RingP[v2] == {v1, v3} (prevents 4-way non-manifold edges)
        // 2) RingQuads[v0] intersect RingQuads[v2] == {qi} (prevents degenerate quads containing both v0 and v2)
        var ring0 = qm.RingP[v0];
        var ring2 = qm.RingP[v2];
        int sharedVerts = 0;
        for (int i = 0; i < ring0.Length; i++)
        {
            int u = ring0[i];
            if (u == v2) return false; // direct edge (v0, v2) outside Q
            for (int j = 0; j < ring2.Length; j++)
            {
                if (ring2[j] == u)
                {
                    if (u != v1 && u != v3) return false;
                    sharedVerts++;
                }
            }
        }
        if (sharedVerts != 2)
            return false;

        var rq0 = qm.RingQuads[v0];
        var rq2 = qm.RingQuads[v2];
        int sharedQuads = 0;
        for (int i = 0; i < rq0.Length; i++)
            for (int j = 0; j < rq2.Length; j++)
                if (rq0[i] == rq2[j]) sharedQuads++;
        if (sharedQuads != 1)
            return false;

        // Geometric quality check: every affected quad must maintain QuadScore >= 0.28 and unflipped normal
        var mid = (qm.Vertices[v0] + qm.Vertices[v2]) * 0.5;
        if (!CheckCollapseQuadScores(qm, qi, v0, v2, mid))
            return false;

        return true;
    }

    private static bool CheckCollapseQuadScores(QuadMesh qm, int dropQi, int v0, int v2, Vec3 mid)
    {
        bool CheckList(int[] ringQuads)
        {
            Span<Vec3> pts = stackalloc Vec3[4];
            for (int i = 0; i < ringQuads.Length; i++)
            {
                int aq = ringQuads[i];
                if (aq == dropQi) continue;
                var q = qm.Quads[aq];
                var oldN = QuadMeshQuality.QuadNormal(qm.Vertices, q);
                for (int c = 0; c < 4; c++)
                {
                    int cv = q[c];
                    pts[c] = (cv == v0 || cv == v2) ? mid : qm.Vertices[cv];
                }
                if (EvalQuadScore(pts, out var newN) < MinQuadScore)
                    return false;
                if (Vec3.Dot(oldN, newN) < MinNormalAgreement)
                    return false;
            }
            return true;
        }

        return CheckList(qm.RingQuads[v0]) && CheckList(qm.RingQuads[v2]);
    }

    private static bool TryApplyEdgeRotations(
        QuadMesh qm,
        HashSet<(int, int)>? lockedEdges,
        int[]? mirrorVertexOf,
        out QuadMesh result)
    {
        result = qm;
        int nv = qm.Vertices.Length;
        int nq = qm.Quads.Length;
        var touchedVerts = new bool[nv];
        var ops = new List<EdgeRotateOp>();

        for (int qi = 0; qi < nq; qi++)
        {
            var q1 = qm.Quads[qi];
            for (int e1 = 0; e1 < 4; e1++)
            {
                if (!qm.TryGetTwin(qi, e1, out int twin, out int e2)) continue;
                if (twin <= qi) continue;

                // Q1 = [a, b, c, d], Q2 = [b, a, e, f] sharing directed edge a->b in Q1, b->a in Q2
                int a = q1[e1];
                int b = q1[(e1 + 1) & 3];
                int c = q1[(e1 + 2) & 3];
                int d = q1[(e1 + 3) & 3];

                var q2 = qm.Quads[twin];
                int e = q2[(e2 + 2) & 3];
                int f = q2[(e2 + 3) & 3];

                if (!AreAllSixDistinct(a, b, c, d, e, f)) continue;
                if (qm.IsBoundaryVertex[a] || qm.IsBoundaryVertex[b] ||
                    qm.IsBoundaryVertex[c] || qm.IsBoundaryVertex[d] ||
                    qm.IsBoundaryVertex[e] || qm.IsBoundaryVertex[f])
                    continue;

                if (lockedEdges is not null && lockedEdges.Contains(QuadMesh.EdgeKey(a, b)))
                    continue;

                if (touchedVerts[a] || touchedVerts[b] || touchedVerts[c] ||
                    touchedVerts[d] || touchedVerts[e] || touchedVerts[f])
                    continue;

                // Q1 = [a, b, c, d] (directed edge a->b), Q2 = [b, a, e, f] (directed edge b->a).
                // Combined hexagon perimeter in CCW order is: a -> e -> f -> b -> c -> d -> a.
                // Splitting along (e, c) yields [e, f, b, c] and [c, d, a, e] (val: a--, b--, e++, c++).
                // Splitting along (f, d) yields [f, b, c, d] and [d, a, e, f] (val: a--, b--, f++, d++).
                bool rotEcOk = CanRotateEdge(qm, qi, twin, a, b, e, c, [e, f, b, c], [c, d, a, e], out double ecScore);
                bool rotFdOk = CanRotateEdge(qm, qi, twin, a, b, f, d, [f, b, c, d], [d, a, e, f], out double fdScore);

                if (!rotEcOk && !rotFdOk) continue;

                bool useEc = rotEcOk && (!rotFdOk || ecScore >= fdScore);
                int[] newQ1 = useEc ? [e, f, b, c] : [f, b, c, d];
                int[] newQ2 = useEc ? [c, d, a, e] : [d, a, e, f];

                if (mirrorVertexOf is null)
                {
                    ops.Add(new EdgeRotateOp(qi, twin, newQ1, newQ2));
                    touchedVerts[a] = touchedVerts[b] = touchedVerts[c] =
                        touchedVerts[d] = touchedVerts[e] = touchedVerts[f] = true;
                    break;
                }

                // Symmetry-preserving paired edge rotation
                int ma = mirrorVertexOf[a], mb = mirrorVertexOf[b];
                int mc = mirrorVertexOf[c], md = mirrorVertexOf[d];
                int me = mirrorVertexOf[e], mf = mirrorVertexOf[f];

                // Never rotate an edge whose mirror is itself (edge rotation is chiral)
                if (QuadMesh.EdgeKey(a, b) == QuadMesh.EdgeKey(ma, mb))
                    continue;

                // Require disjoint 6-vertex footprints
                if (ma == a || ma == b || ma == c || ma == d || ma == e || ma == f ||
                    mb == a || mb == b || mb == c || mb == d || mb == e || mb == f ||
                    mc == a || mc == b || mc == c || mc == d || mc == e || mc == f ||
                    md == a || md == b || md == c || md == d || md == e || md == f ||
                    me == a || me == b || me == c || me == d || me == e || me == f ||
                    mf == a || mf == b || mf == c || mf == d || mf == e || mf == f)
                    continue;

                if (touchedVerts[ma] || touchedVerts[mb] || touchedVerts[mc] ||
                    touchedVerts[md] || touchedVerts[me] || touchedVerts[mf])
                    continue;

                if (lockedEdges is not null && lockedEdges.Contains(QuadMesh.EdgeKey(ma, mb)))
                    continue;

                // In mirrored mesh, Q1 mirror is [md, mc, mb, ma] (has edge mb->ma), Q2 mirror is [mf, me, ma, mb] (has edge ma->mb)
                if (!qm.HalfEdges.TryGetValue((mb, ma), out var mHe1) ||
                    !qm.HalfEdges.TryGetValue((ma, mb), out var mHe2))
                    continue;

                int mQ1 = mHe1.Quad, mQ2 = mHe2.Quad;
                if (mQ1 == qi || mQ1 == twin || mQ2 == qi || mQ2 == twin)
                    continue;

                // Exact chiral mirror of newQ1 and newQ2 (reverse winding + mirror vertex indices)
                int[] mNewQ1 = [mirrorVertexOf[newQ1[3]], mirrorVertexOf[newQ1[2]], mirrorVertexOf[newQ1[1]], mirrorVertexOf[newQ1[0]]];
                int[] mNewQ2 = [mirrorVertexOf[newQ2[3]], mirrorVertexOf[newQ2[2]], mirrorVertexOf[newQ2[1]], mirrorVertexOf[newQ2[0]]];
                int mIncA = useEc ? me : mf;
                int mIncB = useEc ? mc : md;

                if (!CanRotateEdge(qm, mQ1, mQ2, mb, ma, mIncA, mIncB, mNewQ1, mNewQ2, out _))
                    continue;

                ops.Add(new EdgeRotateOp(qi, twin, newQ1, newQ2));
                ops.Add(new EdgeRotateOp(mQ1, mQ2, mNewQ1, mNewQ2));
                touchedVerts[a] = touchedVerts[b] = touchedVerts[c] =
                    touchedVerts[d] = touchedVerts[e] = touchedVerts[f] = true;
                touchedVerts[ma] = touchedVerts[mb] = touchedVerts[mc] =
                    touchedVerts[md] = touchedVerts[me] = touchedVerts[mf] = true;
                break;
            }
        }

        if (ops.Count == 0)
            return false;

        var nextQuads = new int[nq][];
        for (int i = 0; i < nq; i++)
            nextQuads[i] = (int[])qm.Quads[i].Clone();

        foreach (var op in ops)
        {
            nextQuads[op.Quad1] = op.NewQ1;
            nextQuads[op.Quad2] = op.NewQ2;
        }

        var candidate = new QuadMesh((Vec3[])qm.Vertices.Clone(), nextQuads);
        if (candidate.NonManifoldEdgeCount > 0)
            return false;

        result = candidate;
        return true;
    }

    private static bool CanRotateEdge(
        QuadMesh qm,
        int q1Idx, int q2Idx,
        int decA, int decB, int incA, int incB,
        int[] newQ1, int[] newQ2,
        out double minScore)
    {
        minScore = -1.0;

        int va = qm.VertexValence[decA];
        int vb = qm.VertexValence[decB];
        int vc = qm.VertexValence[incA];
        int vd = qm.VertexValence[incB];

        if (va < 4 || vb < 4)
            return false;

        // Link condition: the new interior edge (incA, incB) must not already exist
        if (qm.HalfEdges.ContainsKey((incA, incB)) || qm.HalfEdges.ContainsKey((incB, incA)))
            return false;

        int beforeExtra = Extra(va) + Extra(vb) + Extra(vc) + Extra(vd);
        int afterExtra = Extra(va - 1) + Extra(vb - 1) + Extra(vc + 1) + Extra(vd + 1);
        if (afterExtra >= beforeExtra)
            return false;

        int beforeIrreg = Math.Abs(va - 4) + Math.Abs(vb - 4) + Math.Abs(vc - 4) + Math.Abs(vd - 4);
        int afterIrreg = Math.Abs(va - 5) + Math.Abs(vb - 5) + Math.Abs(vc - 3) + Math.Abs(vd - 3);
        if (afterIrreg >= beforeIrreg)
            return false;

        int beforeMaxDev = Math.Max(Math.Max(Math.Abs(va - 4), Math.Abs(vb - 4)),
                                    Math.Max(Math.Abs(vc - 4), Math.Abs(vd - 4)));
        int afterMaxDev = Math.Max(Math.Max(Math.Abs(va - 5), Math.Abs(vb - 5)),
                                   Math.Max(Math.Abs(vc - 3), Math.Abs(vd - 3)));
        if (afterMaxDev > beforeMaxDev)
            return false;

        var refN = (qm.QuadNormal(q1Idx) + qm.QuadNormal(q2Idx)).Normalized();
        if (refN.Length < 0.5)
            return false;

        Span<Vec3> pts1 = stackalloc Vec3[4];
        Span<Vec3> pts2 = stackalloc Vec3[4];
        for (int i = 0; i < 4; i++)
        {
            pts1[i] = qm.Vertices[newQ1[i]];
            pts2[i] = qm.Vertices[newQ2[i]];
        }

        double sc1 = EvalQuadScore(pts1, out var n1);
        double sc2 = EvalQuadScore(pts2, out var n2);
        minScore = Math.Min(sc1, sc2);
        if (minScore < MinQuadScore)
            return false;

        return Vec3.Dot(n1, refN) >= MinNormalAgreement && Vec3.Dot(n2, refN) >= MinNormalAgreement;
    }

    private static double EvalQuadScore(ReadOnlySpan<Vec3> p, out Vec3 normal)
    {
        var cr = Vec3.Cross(p[2] - p[0], p[3] - p[1]);
        double clen = cr.Length;
        normal = clen > 1e-12 ? cr / clen : new Vec3(0, 0, 1);
        if (clen <= 1e-12) return -1.0;

        double minCorner = 1.0;
        for (int i = 0; i < 4; i++)
        {
            var e1 = p[(i + 1) & 3] - p[i];
            var e2 = p[(i + 3) & 3] - p[i];
            double l1 = e1.Length, l2 = e2.Length;
            if (l1 < 1e-9 || l2 < 1e-9) return -1.0;
            double s = Vec3.Dot(Vec3.Cross(e1 / l1, e2 / l2), normal);
            if (s < minCorner) minCorner = s;
        }

        var n1 = Vec3.Cross(p[1] - p[0], p[2] - p[0]);
        var n2 = Vec3.Cross(p[2] - p[0], p[3] - p[0]);
        if (n1.Length < 1e-9 || n2.Length < 1e-9) return -1.0;
        double twist = Vec3.Dot(n1.Normalized(), n2.Normalized());
        return Math.Min(minCorner, twist);
    }

    private static int FindMirroredQuad(QuadMesh qm, int mv0, int mv1, int mv2, int mv3)
    {
        // Reversed mirror winding of [v0, v1, v2, v3] is [mv3, mv2, mv1, mv0]
        if (!qm.HalfEdges.TryGetValue((mv3, mv2), out var he))
            return -1;
        var mq = qm.Quads[he.Quad];
        int e = he.Edge;
        if (mq[(e + 2) & 3] == mv1 && mq[(e + 3) & 3] == mv0)
            return he.Quad;
        return -1;
    }

    private static bool IsCollapseFootprintTouched(QuadMesh qm, int v0, int v2, bool[] touched)
    {
        if (touched[v0] || touched[v2]) return true;
        foreach (int nb in qm.RingP[v0]) if (touched[nb]) return true;
        foreach (int nb in qm.RingP[v2]) if (touched[nb]) return true;
        foreach (int nb in qm.RingQ[v0]) if (touched[nb]) return true;
        foreach (int nb in qm.RingQ[v2]) if (touched[nb]) return true;
        return false;
    }

    private static void MarkCollapseFootprint(QuadMesh qm, int v0, int v2, bool[] touched)
    {
        touched[v0] = true;
        touched[v2] = true;
        foreach (int nb in qm.RingP[v0]) touched[nb] = true;
        foreach (int nb in qm.RingP[v2]) touched[nb] = true;
        foreach (int nb in qm.RingQ[v0]) touched[nb] = true;
        foreach (int nb in qm.RingQ[v2]) touched[nb] = true;
    }

    private static bool AreCollapseFootprintsDisjoint(QuadMesh qm, int v0, int v2, int mv0, int mv2)
    {
        var set = new HashSet<int> { v0, v2 };
        foreach (int nb in qm.RingP[v0]) set.Add(nb);
        foreach (int nb in qm.RingP[v2]) set.Add(nb);
        foreach (int nb in qm.RingQ[v0]) set.Add(nb);
        foreach (int nb in qm.RingQ[v2]) set.Add(nb);

        if (set.Contains(mv0) || set.Contains(mv2)) return false;
        foreach (int nb in qm.RingP[mv0]) if (set.Contains(nb)) return false;
        foreach (int nb in qm.RingP[mv2]) if (set.Contains(nb)) return false;
        foreach (int nb in qm.RingQ[mv0]) if (set.Contains(nb)) return false;
        foreach (int nb in qm.RingQ[mv2]) if (set.Contains(nb)) return false;
        return true;
    }

    private static bool AreAllSixDistinct(int a, int b, int c, int d, int e, int f) =>
        a != b && a != c && a != d && a != e && a != f &&
        b != c && b != d && b != e && b != f &&
        c != d && c != e && c != f &&
        d != e && d != f &&
        e != f;

    private static int Extra(int valence) => valence == 4 ? 0 : 1;

    private static HashSet<(int, int)> NormalizeEdgeSet(HashSet<(int, int)> edges)
    {
        var set = new HashSet<(int, int)>(edges.Count);
        foreach (var (a, b) in edges)
            set.Add(QuadMesh.EdgeKey(a, b));
        return set;
    }

    private static bool[] BuildLockedVertexMask(int nv, HashSet<(int, int)>? lockedEdges)
    {
        var mask = new bool[nv];
        if (lockedEdges is null) return mask;
        foreach (var (u, v) in lockedEdges)
        {
            if (u >= 0 && u < nv) mask[u] = true;
            if (v >= 0 && v < nv) mask[v] = true;
        }
        return mask;
    }
}
