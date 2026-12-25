namespace Meshsmith.Core.Freeform;

/// <summary>
/// Motorcycle-graph conformal macro-patch layout for pure-quad control cages:
/// launches lockstep traces from every extraordinary vertex, sharp corner, and wall T-junction,
/// splits any residual concave corner cleanly along its ray (zero stair-stepped tabs),
/// extracts zero-singularity rectangular (or cleanly cut cylindrical) macro-patches,
/// coalesces full-side smooth neighbors up to <c>maxSpan</c>, and evenly splits overly long strips.
/// </summary>
public static class MotorcyclePatchPacker
{
    public static List<PackedPatch> Pack(
        QuadMesh qm,
        CatmullClarkBezierEvaluator eval,
        HashSet<(int, int)>? creaseEdges = null,
        int[]? quadGroupIds = null,
        int maxSpan = 10,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(qm);
        ArgumentNullException.ThrowIfNull(eval);
        cancellationToken.ThrowIfCancellationRequested();

        int nq = qm.Quads.Length;
        if (nq == 0) return [];
        maxSpan = Math.Max(1, maxSpan);

        var creases = creaseEdges ?? [];
        int nv = qm.Vertices.Length;

        // 1. Collect all hard-wall edges: creases, open boundaries, non-manifold edges, and group transitions.
        var hardWalls = new HashSet<(int, int)>(nq);
        for (int qi = 0; qi < nq; qi++)
        {
            var q = qm.Quads[qi];
            for (int e = 0; e < 4; e++)
            {
                var key = QuadMesh.EdgeKey(q[e], q[(e + 1) & 3]);
                if (!qm.TryGetTwin(qi, e, out int tq, out _))
                {
                    hardWalls.Add(key);
                }
                else if (creases.Contains(key) || (quadGroupIds is not null && quadGroupIds[qi] != quadGroupIds[tq]))
                {
                    hardWalls.Add(key);
                }
            }
        }

        // Classify vertices: smooth-packable vs trace-launching singularities/corners,
        // free regular smooth interior vertices (valence 4 with zero incident hard walls),
        // and smooth-crease single-spoke sectors (e.g. a 1-quad-wide rim sector adjacent to an
        // outer-skin boundary EV whose crease wall turns smoothly < 60 deg: C2 regular on its own side).
        var isSmoothPackable = new bool[nv];
        var isFreeRegularInterior = new bool[nv];
        var smoothSectorSpokes = new HashSet<(int Vert, int Neighbor)>();
        for (int v = 0; v < nv; v++)
        {
            if (!qm.VertexUsed[v]) continue;
            var ring = qm.RingP[v];
            int val = ring.Length;
            int wallCount = 0;
            int w0 = -1, w1 = -1;
            for (int k = 0; k < val; k++)
            {
                if (hardWalls.Contains(QuadMesh.EdgeKey(v, ring[k])))
                {
                    if (wallCount == 0) w0 = k;
                    else if (wallCount == 1) w1 = k;
                    wallCount++;
                }
            }

            if (eval.IsRegularSmoothInterior(v))
            {
                if (wallCount == 0)
                {
                    isSmoothPackable[v] = true;
                    isFreeRegularInterior[v] = true;
                }
                else if (wallCount == 2 && val == 4 && ((w0 + 2) & 3) == w1)
                {
                    // Clean pass-through wall from quadGroupIds
                    isSmoothPackable[v] = true;
                }
            }
            else if (eval.IsRegularSmoothCrease(v))
            {
                if (val == 4 && wallCount == 2 && ((w0 + 2) & 3) == w1)
                    isSmoothPackable[v] = true;
            }
            else if (qm.IsBoundaryVertex[v] && !eval.IsSharpCorner(v) && val == 3)
            {
                if (wallCount == 2 && !hardWalls.Contains(QuadMesh.EdgeKey(v, ring[1])))
                    isSmoothPackable[v] = true;
            }

            // At any closed vertex touching >= 2 hard walls (e.g. a solidified rim boundary vertex where
            // the outer skin has an EV, corner, or incoming crease), check each sector between consecutive
            // hard-wall spokes: if a sector contains exactly 1 non-wall spoke separating 2 same-group quads
            // and the 2 bounding walls turn smoothly (< 45 deg), that spoke is C2-regular within its sector.
            if (!isSmoothPackable[v] && !qm.IsBoundaryVertex[v] && wallCount >= 2 && val >= 3)
            {
                var wallIndices = new List<int>(wallCount);
                for (int k = 0; k < val; k++)
                    if (hardWalls.Contains(QuadMesh.EdgeKey(v, ring[k])))
                        wallIndices.Add(k);

                for (int wi = 0; wi < wallIndices.Count; wi++)
                {
                    int aIdx = wallIndices[wi];
                    int bIdx = wallIndices[(wi + 1) % wallIndices.Count];
                    int nonWallCount = (bIdx - aIdx + val) % val - 1;
                    if (nonWallCount != 1) continue;

                    var dA = (qm.Vertices[ring[aIdx]] - qm.Vertices[v]).Normalized();
                    var dB = (qm.Vertices[ring[bIdx]] - qm.Vertices[v]).Normalized();
                    if (Geometry.Vec3.Dot(dA, dB) < -0.7071)
                        smoothSectorSpokes.Add((v, ring[(aIdx + 1) % val]));
                }
            }
        }

        // 2. Lockstep motorcycle trace propagation (1 quad-edge hop per round, deterministic order).
        var motorcycleEdges = new HashSet<(int, int)>(nq);
        var hitVertex = new bool[nv];
        var active = new List<(int From, int To)>();

        for (int v = 0; v < nv; v++)
        {
            if (!qm.VertexUsed[v] || isSmoothPackable[v]) continue;
            hitVertex[v] = true;
            var ring = qm.RingP[v];
            for (int k = 0; k < ring.Length; k++)
            {
                int w = ring[k];
                var ek = QuadMesh.EdgeKey(v, w);
                if (!hardWalls.Contains(ek) && !smoothSectorSpokes.Contains((v, w)))
                    active.Add((v, w));
            }
        }

        while (active.Count > 0)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var nextActive = new List<(int From, int To)>(active.Count);
            foreach (var (from, to) in active)
            {
                var ek = QuadMesh.EdgeKey(from, to);
                if (hardWalls.Contains(ek)) continue;
                if (!motorcycleEdges.Add(ek)) continue;

                // Stop upon hitting a hard wall, non-regular vertex, or an already-visited motorcycle track.
                if (!isFreeRegularInterior[to] || hitVertex[to]) continue;

                hitVertex[to] = true;
                var ring = qm.RingP[to];
                int k = Array.IndexOf(ring, from);
                if (k < 0) continue;
                int opp = ring[(k + 2) & 3];
                var nextEk = QuadMesh.EdgeKey(to, opp);
                if (!hardWalls.Contains(nextEk) && !motorcycleEdges.Contains(nextEk))
                    nextActive.Add((to, opp));
            }
            active = nextActive;
        }

        // Combine hard walls and motorcycle traces into the full partition cut graph.
        var allCutEdges = new HashSet<(int, int)>(hardWalls.Count + motorcycleEdges.Count);
        allCutEdges.UnionWith(hardWalls);
        allCutEdges.UnionWith(motorcycleEdges);

        // 3. Eliminate any residual concave (270°) or slit-tip corners at regular valence-4 interior vertices
        //    by shooting a straight continuation ray until it meets the cut graph (prevents L-shaped tabs).
        SplitConcaveCornerRays(qm, isFreeRegularInterior, allCutEdges, cancellationToken);

        // 4. Extract conformal rectangular (and cleanly split cylindrical/toroidal) macro-patches.
        var patches = ExtractRegions(qm, allCutEdges, cancellationToken);

        // 5. Coalesce adjacent patches sharing a full non-wall smooth side while merged span <= maxSpan.
        patches = CoalescePatches(qm, hardWalls, isSmoothPackable, isFreeRegularInterior, smoothSectorSpokes, patches, maxSpan, cancellationToken);

        // 6. Evenly split any strip whose U or V span exceeds maxSpan.
        return SplitOversizedPatches(patches, maxSpan, cancellationToken);
    }

    private static void SplitConcaveCornerRays(
        QuadMesh qm,
        bool[] isFreeRegularInterior,
        HashSet<(int, int)> allCutEdges,
        CancellationToken cancellationToken)
    {
        int nv = qm.Vertices.Length;
        for (int pass = 0; pass < 64; pass++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            bool changed = false;
            for (int v = 0; v < nv; v++)
            {
                if (!isFreeRegularInterior[v]) continue;
                var ring = qm.RingP[v];
                if (ring.Length != 4) continue;

                int mask = 0;
                int count = 0;
                for (int k = 0; k < 4; k++)
                {
                    if (allCutEdges.Contains(QuadMesh.EdgeKey(v, ring[k])))
                    {
                        mask |= 1 << k;
                        count++;
                    }
                }

                int raySpoke = -1;
                if (count == 1)
                {
                    // Slit tip: extend straight through opposite spoke
                    for (int k = 0; k < 4; k++)
                        if ((mask & (1 << k)) != 0) { raySpoke = (k + 2) & 3; break; }
                }
                else if (count == 2)
                {
                    // Adjacent cut edges form a 270° concave corner; opposite cut edges (0b0101 / 0b1010) are straight.
                    if (mask != 0b0101 && mask != 0b1010)
                    {
                        for (int k = 0; k < 4; k++)
                        {
                            if ((mask & (1 << k)) != 0 && (mask & (1 << ((k + 2) & 3))) == 0)
                            {
                                raySpoke = (k + 2) & 3;
                                break;
                            }
                        }
                    }
                }

                if (raySpoke < 0) continue;

                // Shoot ray straight from v along raySpoke until hitting a vertex already on the cut graph.
                int prev = v;
                int cur = ring[raySpoke];
                while (true)
                {
                    var ek = QuadMesh.EdgeKey(prev, cur);
                    if (!allCutEdges.Add(ek)) break;
                    changed = true;

                    if (!isFreeRegularInterior[cur]) break;
                    var curRing = qm.RingP[cur];
                    if (curRing.Length != 4) break;

                    // Stop if cur already touches any OTHER cut edge besides (prev, cur).
                    bool touchesOtherCut = false;
                    for (int s = 0; s < 4; s++)
                    {
                        if (curRing[s] == prev) continue;
                        if (allCutEdges.Contains(QuadMesh.EdgeKey(cur, curRing[s])))
                        {
                            touchesOtherCut = true;
                            break;
                        }
                    }
                    if (touchesOtherCut) break;

                    int inIdx = Array.IndexOf(curRing, prev);
                    if (inIdx < 0) break;
                    prev = cur;
                    cur = curRing[(inIdx + 2) & 3];
                }
            }
            if (!changed) break;
        }
    }

    private static List<PackedPatch> ExtractRegions(QuadMesh qm, HashSet<(int, int)> allCutEdges, CancellationToken cancellationToken)
    {
        int nq = qm.Quads.Length;
        var used = new bool[nq];
        var patches = new List<PackedPatch>();
        var queue = new Queue<int>();

        bool IsBlocked(int qi, int localEdge)
        {
            var q = qm.Quads[qi];
            if (allCutEdges.Contains(QuadMesh.EdgeKey(q[localEdge], q[(localEdge + 1) & 3])))
                return true;
            if (!qm.TryGetTwin(qi, localEdge, out int tq, out _))
                return true;
            return used[tq];
        }

        for (int seed = 0; seed < nq; seed++)
        {
            if ((seed & 255) == 0) cancellationToken.ThrowIfCancellationRequested();
            if (used[seed]) continue;

            // Flood-fill the unused component bounded by allCutEdges.
            var comp = new HashSet<int> { seed };
            var compList = new List<int> { seed };
            queue.Clear();
            queue.Enqueue(seed);
            while (queue.Count > 0)
            {
                int cur = queue.Dequeue();
                for (int e = 0; e < 4; e++)
                {
                    if (IsBlocked(cur, e)) continue;
                    if (qm.TryGetTwin(cur, e, out int tq, out _) && !used[tq] && comp.Add(tq))
                    {
                        compList.Add(tq);
                        queue.Enqueue(tq);
                    }
                }
            }
            compList.Sort();

            // Extract rectangular patches until every quad in this component is covered.
            while (comp.Count > 0)
            {
                // Pick canonical starting quad & orientation:
                // 1) Convex corner (Left and Bottom blocked),
                // 2) Cylinder boundary quad (Bottom blocked),
                // 3) Closed torus quad (smallest index, rot=0).
                int startQ = -1, startRot = 0;
                foreach (int qi in compList)
                {
                    if (used[qi]) continue;
                    for (int rot = 0; rot < 4; rot++)
                    {
                        if (IsBlocked(qi, rot) && IsBlocked(qi, (rot + 3) & 3))
                        {
                            startQ = qi;
                            startRot = rot;
                            break;
                        }
                    }
                    if (startQ >= 0) break;
                }

                if (startQ < 0)
                {
                    foreach (int qi in compList)
                    {
                        if (used[qi]) continue;
                        for (int rot = 0; rot < 4; rot++)
                        {
                            if (IsBlocked(qi, rot))
                            {
                                startQ = qi;
                                startRot = rot;
                                break;
                            }
                        }
                        if (startQ >= 0) break;
                    }
                }

                if (startQ < 0)
                {
                    foreach (int qi in compList)
                    {
                        if (!used[qi]) { startQ = qi; startRot = 0; break; }
                    }
                }

                if (startQ < 0) break;

                // March +U along row 0.
                var row0 = new List<(int Quad, int Rot)> { (startQ, startRot) };
                var inPatch = new HashSet<int> { startQ };
                while (true)
                {
                    var (cq, crot) = row0[^1];
                    int rightEdge = (crot + 1) & 3;
                    if (IsBlocked(cq, rightEdge)) break;
                    if (!qm.TryGetTwin(cq, rightEdge, out int tq, out int te)) break;
                    if (!comp.Contains(tq) || used[tq] || !inPatch.Add(tq)) break;
                    int trot = (te + 1) & 3;
                    row0.Add((tq, trot));
                }

                int m = row0.Count;
                var rows = new List<List<(int Quad, int Rot)>> { row0 };

                // March +V row by row, validating full-row grid consistency.
                while (true)
                {
                    var prevRow = rows[^1];
                    var nextRow = new List<(int Quad, int Rot)>(m);
                    var seenInRow = new HashSet<int>();
                    bool ok = true;

                    for (int iu = 0; iu < m; iu++)
                    {
                        var (cq, crot) = prevRow[iu];
                        int topEdge = (crot + 2) & 3;
                        if (IsBlocked(cq, topEdge)) { ok = false; break; }
                        if (!qm.TryGetTwin(cq, topEdge, out int tq, out int te)) { ok = false; break; }
                        if (!comp.Contains(tq) || used[tq] || inPatch.Contains(tq) || !seenInRow.Add(tq)) { ok = false; break; }

                        int trot = te & 3;
                        if (iu > 0)
                        {
                            var (leftQ, leftR) = nextRow[iu - 1];
                            int leftRightEdge = (leftR + 1) & 3;
                            if (IsBlocked(leftQ, leftRightEdge)) { ok = false; break; }
                            if (!qm.TryGetTwin(leftQ, leftRightEdge, out int checkQ, out int checkE) ||
                                checkQ != tq || checkE != ((trot + 3) & 3))
                            {
                                ok = false;
                                break;
                            }
                        }

                        nextRow.Add((tq, trot));
                    }

                    if (!ok) break;
                    rows.Add(nextRow);
                    foreach (var cell in nextRow) inPatch.Add(cell.Quad);
                }

                int n = rows.Count;
                var cells = new (int Quad, int Rot)[m, n];
                for (int iu = 0; iu < m; iu++)
                for (int iv = 0; iv < n; iv++)
                {
                    var cell = rows[iv][iu];
                    cells[iu, iv] = cell;
                    used[cell.Quad] = true;
                    comp.Remove(cell.Quad);
                }

                patches.Add(new PackedPatch { Id = patches.Count, M = m, N = n, Cells = cells });
            }
        }

        return patches;
    }

    private static List<PackedPatch> CoalescePatches(
        QuadMesh qm,
        HashSet<(int, int)> hardWalls,
        bool[] isSmoothPackable,
        bool[] isFreeRegularInterior,
        HashSet<(int Vert, int Neighbor)> smoothSectorSpokes,
        List<PackedPatch> initialPatches,
        int maxSpan,
        CancellationToken cancellationToken)
    {
        if (initialPatches.Count <= 1) return initialPatches;

        var patches = new PackedPatch?[initialPatches.Count];
        var quadToPatch = new int[qm.Quads.Length];
        Array.Fill(quadToPatch, -1);

        for (int i = 0; i < initialPatches.Count; i++)
        {
            patches[i] = initialPatches[i];
            var p = initialPatches[i];
            for (int iu = 0; iu < p.M; iu++)
            for (int iv = 0; iv < p.N; iv++)
                quadToPatch[p.Cells[iu, iv].Quad] = i;
        }

        bool mergedAny = true;
        while (mergedAny)
        {
            cancellationToken.ThrowIfCancellationRequested();
            mergedAny = false;

            // Process smaller patches first in deterministic order so small scraps coalesce cleanly.
            var order = new List<int>(patches.Length);
            for (int i = 0; i < patches.Length; i++)
                if (patches[i] is not null) order.Add(i);

            order.Sort((a, b) =>
            {
                int areaA = patches[a]!.M * patches[a]!.N;
                int areaB = patches[b]!.M * patches[b]!.N;
                int cmp = areaA.CompareTo(areaB);
                return cmp != 0 ? cmp : a.CompareTo(b);
            });

            foreach (int aIdx in order)
            {
                var pA = patches[aIdx];
                if (pA is null) continue;

                // Try all 4 sides of patch A by rotating A so the candidate side sits on its Right (+U).
                for (int rotA = 0; rotA < 4; rotA++)
                {
                    var aRot = RotatePatchCcw(pA, rotA);
                    var (firstQ, firstR) = aRot.Cells[aRot.M - 1, 0];
                    int rightEdge = (firstR + 1) & 3;
                    if (!qm.TryGetTwin(firstQ, rightEdge, out int twinQ, out int twinE)) continue;

                    int bIdx = quadToPatch[twinQ];
                    if (bIdx < 0 || bIdx == aIdx || patches[bIdx] is null) continue;
                    var pB = patches[bIdx]!;

                    // Find the rotation of B that places (twinQ, twinE) on B's Left (-U) side at iv = 0.
                    PackedPatch? merged = null;
                    for (int rotB = 0; rotB < 4; rotB++)
                    {
                        var bRot = RotatePatchCcw(pB, rotB);
                        if (bRot.N != aRot.N || aRot.M + bRot.M > maxSpan) continue;
                        if (bRot.Cells[0, 0].Quad != twinQ) continue;
                        if (((bRot.Cells[0, 0].Rot + 3) & 3) != twinE) continue;

                        if (CanMergeRight(qm, hardWalls, isSmoothPackable, isFreeRegularInterior, smoothSectorSpokes, aRot, bRot))
                        {
                            merged = MergeRight(aRot, bRot);
                            break;
                        }
                    }

                    if (merged is not null)
                    {
                        // Rotate back to A's original frame for stability.
                        var restored = RotatePatchCcw(merged, (4 - rotA) & 3);
                        patches[aIdx] = restored;
                        patches[bIdx] = null;
                        for (int iu = 0; iu < restored.M; iu++)
                        for (int iv = 0; iv < restored.N; iv++)
                            quadToPatch[restored.Cells[iu, iv].Quad] = aIdx;
                        mergedAny = true;
                        break;
                    }
                }
            }
        }

        var result = new List<PackedPatch>();
        for (int i = 0; i < patches.Length; i++)
        {
            if (patches[i] is { } p)
                result.Add(new PackedPatch { Id = result.Count, M = p.M, N = p.N, Cells = p.Cells });
        }
        return result;
    }

    private static bool CanMergeRight(
        QuadMesh qm,
        HashSet<(int, int)> hardWalls,
        bool[] isSmoothPackable,
        bool[] isFreeRegularInterior,
        HashSet<(int Vert, int Neighbor)> smoothSectorSpokes,
        PackedPatch a,
        PackedPatch b)
    {
        int n = a.N;
        if (b.N != n) return false;

        for (int iv = 0; iv < n; iv++)
        {
            var (qa, ra) = a.Cells[a.M - 1, iv];
            var (qb, rb) = b.Cells[0, iv];
            int rightEdgeA = (ra + 1) & 3;
            int leftEdgeB = (rb + 3) & 3;

            var quadA = qm.Quads[qa];
            int vBot = quadA[rightEdgeA];
            int vTop = quadA[(rightEdgeA + 1) & 3];
            var ek = QuadMesh.EdgeKey(vBot, vTop);
            if (hardWalls.Contains(ek)) return false;

            if (!qm.TryGetTwin(qa, rightEdgeA, out int tq, out int te)) return false;
            if (tq != qb || te != leftEdgeB) return false;

            // Every vertex on the shared seam must be smooth-packable (or a C2-regular single-spoke
            // sector on a smooth crease wall, e.g. a 1-quad-wide rim ribbon) so extraordinary vertices
            // stay strictly at patch corners.
            bool okBot = isSmoothPackable[vBot] || smoothSectorSpokes.Contains((vBot, vTop));
            bool okTop = isSmoothPackable[vTop] || smoothSectorSpokes.Contains((vTop, vBot));
            if (!okBot || !okTop) return false;

            // Strictly interior vertices along the merged seam become interior to the merged patch
            // and must therefore be regular smooth interior vertices.
            if (iv > 0 && !isFreeRegularInterior[vBot]) return false;
            if (iv < n - 1 && !isFreeRegularInterior[vTop]) return false;
        }

        return true;
    }

    private static PackedPatch MergeRight(PackedPatch a, PackedPatch b)
    {
        int m = a.M + b.M;
        int n = a.N;
        var cells = new (int Quad, int Rot)[m, n];
        for (int iu = 0; iu < a.M; iu++)
        for (int iv = 0; iv < n; iv++)
            cells[iu, iv] = a.Cells[iu, iv];

        for (int iu = 0; iu < b.M; iu++)
        for (int iv = 0; iv < n; iv++)
            cells[a.M + iu, iv] = b.Cells[iu, iv];

        return new PackedPatch { Id = a.Id, M = m, N = n, Cells = cells };
    }

    private static PackedPatch RotatePatchCcw(PackedPatch p, int steps)
    {
        steps &= 3;
        var cur = p;
        for (int s = 0; s < steps; s++)
        {
            int newM = cur.N;
            int newN = cur.M;
            var cells = new (int Quad, int Rot)[newM, newN];
            for (int iu = 0; iu < cur.M; iu++)
            for (int iv = 0; iv < cur.N; iv++)
            {
                var (q, r) = cur.Cells[iu, iv];
                cells[cur.N - 1 - iv, iu] = (q, (r + 3) & 3);
            }
            cur = new PackedPatch { Id = cur.Id, M = newM, N = newN, Cells = cells };
        }
        return cur;
    }

    private static List<PackedPatch> SplitOversizedPatches(List<PackedPatch> patches, int maxSpan, CancellationToken cancellationToken)
    {
        var result = new List<PackedPatch>(patches.Count);
        foreach (var p in patches)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (p.M <= maxSpan && p.N <= maxSpan)
            {
                result.Add(new PackedPatch { Id = result.Count, M = p.M, N = p.N, Cells = p.Cells });
                continue;
            }

            int uParts = (p.M + maxSpan - 1) / maxSpan;
            int vParts = (p.N + maxSpan - 1) / maxSpan;

            int uStart = 0;
            for (int pu = 0; pu < uParts; pu++)
            {
                int uLen = p.M / uParts + (pu < p.M % uParts ? 1 : 0);
                int vStart = 0;
                for (int pv = 0; pv < vParts; pv++)
                {
                    int vLen = p.N / vParts + (pv < p.N % vParts ? 1 : 0);
                    var cells = new (int Quad, int Rot)[uLen, vLen];
                    for (int iu = 0; iu < uLen; iu++)
                    for (int iv = 0; iv < vLen; iv++)
                        cells[iu, iv] = p.Cells[uStart + iu, vStart + iv];

                    result.Add(new PackedPatch { Id = result.Count, M = uLen, N = vLen, Cells = cells });
                    vStart += vLen;
                }
                uStart += uLen;
            }
        }
        return result;
    }
}
