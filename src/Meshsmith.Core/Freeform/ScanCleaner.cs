using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Prepares raw 3D-scanned meshes (noisy islands, non-manifold fins, bowtie vertices, small pinholes,
/// scanner surface jitter, arbitrary scan orientation) for deterministic quad remeshing and NURBS surfacing.
/// Unlike <see cref="MeshRepair"/>, which leaves non-manifold surfaces untouched for prismatic safety,
/// <see cref="ScanCleaner"/> actively resolves scan defects while preserving real large openings.
/// </summary>
public static class ScanCleaner
{
    private struct Tri
    {
        public int A, B, C;
        public Tri(int a, int b, int c) { A = a; B = b; C = c; }
    }

    /// <summary>
    /// Undirected edge key with well-mixed hash code.
    /// Packing (u, v) into a <see cref="long"/> would trigger catastrophic collisions because
    /// <see cref="long.GetHashCode"/> computes <c>u ^ v</c>, which maps adjacent scan vertex IDs to tiny constants.
    /// </summary>
    private readonly struct EdgeId : IEquatable<EdgeId>
    {
        public readonly int U, V;
        public EdgeId(int a, int b)
        {
            if (a < b) { U = a; V = b; }
            else { U = b; V = a; }
        }
        public bool Equals(EdgeId other) => U == other.U && V == other.V;
        public override bool Equals(object? obj) => obj is EdgeId o && Equals(o);
        public override int GetHashCode() => unchecked((U * 73856093) ^ (V * 19349663));
    }

    private readonly struct DirEdgeId : IEquatable<DirEdgeId>
    {
        public readonly int U, V;
        public DirEdgeId(int u, int v) { U = u; V = v; }
        public bool Equals(DirEdgeId other) => U == other.U && V == other.V;
        public override bool Equals(object? obj) => obj is DirEdgeId o && Equals(o);
        public override int GetHashCode() => unchecked((U * 73856093) ^ (V * 19349663));
    }

    public static (MeshData Mesh, ScanCleanReport Report) Clean(
        MeshData input,
        ScanCleanOptions? options = null,
        CancellationToken cancellationToken = default)
    {
        options ??= new ScanCleanOptions();
        int origTris = input.TriangleCount;
        if (origTris == 0 || input.Vertices.Length == 0)
        {
            return (input, new ScanCleanReport(
                0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, false, null));
        }

        double diag = input.Diagonal;
        double areaEps = double.IsFinite(diag) && diag > 0.0
            ? Math.Max(1e-12 * diag * diag, 1e-18)
            : 1e-18;
        if (!double.IsFinite(areaEps)) areaEps = 1e-18;

        var verts = new List<Vec3>(input.Vertices.Length);
        verts.AddRange(input.Vertices);

        // 1. Drop degenerate, non-finite, and exact-duplicate triangles
        var tris = new List<Tri>(origTris);
        var seenTris = new HashSet<(int, int, int)>(origTris);
        int degenerateDropped = 0;
        int duplicatesDropped = 0;

        for (int t = 0; t < origTris; t++)
        {
            int a = input.Indices[t * 3];
            int b = input.Indices[t * 3 + 1];
            int c = input.Indices[t * 3 + 2];
            if (a < 0 || b < 0 || c < 0 || a >= verts.Count || b >= verts.Count || c >= verts.Count ||
                a == b || b == c || a == c)
            {
                degenerateDropped++;
                continue;
            }
            var va = verts[a]; var vb = verts[b]; var vc = verts[c];
            if (!va.IsFinite || !vb.IsFinite || !vc.IsFinite)
            {
                degenerateDropped++;
                continue;
            }
            double area = Vec3.Cross(vb - va, vc - va).Length * 0.5;
            if (!double.IsFinite(area) || area <= areaEps)
            {
                degenerateDropped++;
                continue;
            }
            var canon = CanonicalCyclic(a, b, c);
            if (!seenTris.Add(canon))
            {
                duplicatesDropped++;
                continue;
            }
            tris.Add(new Tri(a, b, c));
        }

        cancellationToken.ThrowIfCancellationRequested();

        // 2. Resolve non-manifold edges (> 2 incident tris) by dropping excess fin triangles
        int nonManifoldFixed = ResolveNonManifoldEdges(tris, verts, cancellationToken);

        cancellationToken.ThrowIfCancellationRequested();

        // 3. Connected-component noise island culling by surface area ratio
        CullNoiseComponents(tris, verts, options.MinComponentAreaRatio,
            out int componentsTotal, out int componentsKept, out int noiseTrisDropped);

        cancellationToken.ThrowIfCancellationRequested();

        // 4. Split bowtie (non-manifold pinch) vertices so every vertex has a single manifold fan
        int bowtiesSplit = SplitBowtieVertices(tris, verts, cancellationToken);

        cancellationToken.ThrowIfCancellationRequested();

        // 5. Consistent BFS winding per component (outward for closed, majority-preserving for open)
        int flipped = NormalizeWinding(tris, verts);

        cancellationToken.ThrowIfCancellationRequested();

        // 6. Selective scale-relative perimeter-length-based pinhole filling with HoleClassifier guard
        int holesFilled = 0;
        int openLoopsPreserved = 0;
        int mountingHolesPreserved = 0;
        if (options.MaxHolePerimeterMm > 0 && options.MaxHoleEdges >= 3)
        {
            // Clamp hole perimeter relative to mesh diagonal so small / wrong-unit meshes (e.g. inch-scale
            // diag ~6 mm) never get major cavities blindly filled. Keep explicit > 18 mm caller overrides on
            // normal mm-scale meshes (>= 100 mm diagonal) bounded at 0.20 * diag for backwards compatibility.
            double diagCap = (options.MaxHolePerimeterMm > 18.0 && diag >= 100.0)
                ? 0.20 * diag
                : 0.08 * diag;
            double effectiveMaxHolePerimeterMm = diag > 0.0
                ? Math.Min(options.MaxHolePerimeterMm, diagCap)
                : options.MaxHolePerimeterMm;

            FillSmallHoles(tris, verts, effectiveMaxHolePerimeterMm, options.MaxHoleEdges,
                options.PreserveMountingHoles, options.LockedHoleCenters, diag,
                out holesFilled, out openLoopsPreserved, out mountingHolesPreserved, cancellationToken);
        }
        else
        {
            openLoopsPreserved = CountBoundaryLoops(tris);
        }

        int openEdgesRemaining = CountOpenEdges(tris);

        cancellationToken.ThrowIfCancellationRequested();

        // 7. Feature-preserving bilateral normal denoising (locks boundaries & creases > CreaseAngleDeg)
        int denoiseApplied = 0;
        if (options.DenoiseIterations > 0 && tris.Count > 0)
        {
            BilateralDenoise(tris, verts, options.DenoiseIterations, options.CreaseAngleDeg, cancellationToken);
            denoiseApplied = options.DenoiseIterations;
        }

        // 8. Compact unused vertices before optional alignment
        var cleaned = Compact(tris, verts);

        // 9. Optional canonical PCA or engineering 3-2-1 datum alignment
        double[]? alignMat = null;
        bool aligned = false;
        string? alignDesc = null;
        if (cleaned.TriangleCount > 0)
        {
            if (options.ResolvedAlignment == AlignmentMode.Pca)
            {
                (cleaned, alignMat) = CanonicalAlign(cleaned);
                aligned = true;
            }
            else if (options.ResolvedAlignment == AlignmentMode.Datum321)
            {
                var (datumAligned, datumRes) = DatumAligner.Align(
                    cleaned, AlignmentMode.Datum321, cancellationToken,
                    datumNormalOverride: options.DatumNormalOverride);
                cleaned = datumAligned;
                aligned = datumRes.AppliedMode != AlignmentMode.None;
                alignMat = aligned ? datumRes.Matrix4x4 : null;
                alignDesc = aligned ? datumRes.Description : null;
            }
        }

        var report = new ScanCleanReport(
            OriginalTriangles: origTris,
            CleanedTriangles: cleaned.TriangleCount,
            DegenerateDropped: degenerateDropped,
            DuplicatesDropped: duplicatesDropped,
            ComponentsTotal: componentsTotal,
            ComponentsKept: componentsKept,
            NoiseTrianglesDropped: noiseTrisDropped,
            NonManifoldEdgesFixed: nonManifoldFixed,
            BowtieVerticesSplit: bowtiesSplit,
            FlippedTriangles: flipped,
            HolesFilled: holesFilled,
            OpenLoopsPreserved: openLoopsPreserved,
            OpenEdgesRemaining: openEdgesRemaining,
            DenoiseIterationsApplied: denoiseApplied,
            Aligned: aligned,
            AlignmentMatrix4x4: alignMat,
            MountingHolesPreserved: mountingHolesPreserved,
            AlignmentDescription: alignDesc);

        return (cleaned, report);
    }

    private static (int, int, int) CanonicalCyclic(int a, int b, int c)
    {
        if (a < b && a < c) return (a, b, c);
        if (b < c) return (b, c, a);
        return (c, a, b);
    }

    private static Vec3 TriNormal(in Tri t, List<Vec3> verts) =>
        Vec3.Cross(verts[t.B] - verts[t.A], verts[t.C] - verts[t.A]).Normalized();

    private static double TriArea(in Tri t, List<Vec3> verts) =>
        Vec3.Cross(verts[t.B] - verts[t.A], verts[t.C] - verts[t.A]).Length * 0.5;

    private static bool EdgeIsForward(in Tri tr, int u, int v) =>
        (tr.A == u && tr.B == v) || (tr.B == u && tr.C == v) || (tr.C == u && tr.A == v);

    private static int ResolveNonManifoldEdges(List<Tri> tris, List<Vec3> verts, CancellationToken ct)
    {
        int totalFixed = 0;

        for (int pass = 0; pass < 4; pass++)
        {
            ct.ThrowIfCancellationRequested();
            // Common case: 1 or 2 incident triangles per edge stored inline with zero heap List allocation.
            // Overflow list is created ONLY for edges that actually have >= 3 incident triangles.
            var pairMap = new Dictionary<EdgeId, (int T0, int T1)>(tris.Count * 2);
            var overflow = new Dictionary<EdgeId, List<int>>();

            for (int t = 0; t < tris.Count; t++)
            {
                var tr = tris[t];
                Add(tr.A, tr.B, t);
                Add(tr.B, tr.C, t);
                Add(tr.C, tr.A, t);
            }

            void Add(int u, int v, int t)
            {
                var k = new EdgeId(u, v);
                if (!pairMap.TryGetValue(k, out var pair))
                {
                    pairMap[k] = (t, -1);
                }
                else if (pair.T1 == -1)
                {
                    pairMap[k] = (pair.T0, t);
                }
                else
                {
                    if (!overflow.TryGetValue(k, out var list))
                        overflow[k] = list = new List<int>(4) { pair.T0, pair.T1 };
                    list.Add(t);
                }
            }

            if (overflow.Count == 0) break;
            totalFixed += overflow.Count;

            var toDrop = new HashSet<int>();
            foreach (var kv in overflow)
            {
                var edge = kv.Key;
                var list = kv.Value;

                int bestI = 0, bestJ = 1;
                double bestScore = double.NegativeInfinity;
                for (int i = 0; i < list.Count; i++)
                {
                    var ti = tris[list[i]];
                    var ni = TriNormal(ti, verts);
                    double ai = TriArea(ti, verts);
                    bool fwdI = EdgeIsForward(ti, edge.U, edge.V);
                    for (int j = i + 1; j < list.Count; j++)
                    {
                        var tj = tris[list[j]];
                        var nj = TriNormal(tj, verts);
                        double aj = TriArea(tj, verts);
                        bool fwdJ = EdgeIsForward(tj, edge.U, edge.V);
                        double smoothDot = (fwdI != fwdJ) ? Vec3.Dot(ni, nj) : -Vec3.Dot(ni, nj);
                        double score = smoothDot * 2.0 + Math.Log(1.0 + Math.Min(ai, aj));
                        if (score > bestScore)
                        {
                            bestScore = score;
                            bestI = i;
                            bestJ = j;
                        }
                    }
                }

                for (int k = 0; k < list.Count; k++)
                {
                    if (k != bestI && k != bestJ)
                        toDrop.Add(list[k]);
                }
            }

            if (toDrop.Count > 0)
            {
                int write = 0;
                for (int t = 0; t < tris.Count; t++)
                {
                    if (!toDrop.Contains(t))
                        tris[write++] = tris[t];
                }
                tris.RemoveRange(write, tris.Count - write);
            }
            else
            {
                break;
            }
        }

        return totalFixed;
    }

    private static void CullNoiseComponents(
        List<Tri> tris, List<Vec3> verts, double minAreaRatio,
        out int totalComponents, out int keptComponents, out int droppedTris)
    {
        int n = tris.Count;
        if (n == 0)
        {
            totalComponents = keptComponents = droppedTris = 0;
            return;
        }

        var edgeFirst = new Dictionary<EdgeId, int>(n * 2);
        var nbr = new int[n * 3];
        Array.Fill(nbr, -1);

        for (int t = 0; t < n; t++)
        {
            var tr = tris[t];
            Link(t, 0, tr.A, tr.B);
            Link(t, 1, tr.B, tr.C);
            Link(t, 2, tr.C, tr.A);
        }

        void Link(int t, int e, int u, int v)
        {
            var k = new EdgeId(u, v);
            if (!edgeFirst.TryGetValue(k, out int firstEnc))
            {
                edgeFirst[k] = (t << 2) | e;
            }
            else if (firstEnc >= 0)
            {
                int ft = firstEnc >> 2;
                int fe = firstEnc & 3;
                nbr[ft * 3 + fe] = t;
                nbr[t * 3 + e] = ft;
                edgeFirst[k] = -1;
            }
        }

        var compId = new int[n];
        Array.Fill(compId, -1);
        var compAreas = new List<double>();
        var queue = new Queue<int>();

        for (int seed = 0; seed < n; seed++)
        {
            if (compId[seed] >= 0) continue;
            int cid = compAreas.Count;
            compId[seed] = cid;
            queue.Enqueue(seed);
            double area = 0;
            while (queue.Count > 0)
            {
                int u = queue.Dequeue();
                area += TriArea(tris[u], verts);
                for (int e = 0; e < 3; e++)
                {
                    int v = nbr[u * 3 + e];
                    if (v >= 0 && compId[v] < 0)
                    {
                        compId[v] = cid;
                        queue.Enqueue(v);
                    }
                }
            }
            compAreas.Add(area);
        }

        totalComponents = compAreas.Count;
        if (totalComponents <= 1 || minAreaRatio <= 0)
        {
            keptComponents = totalComponents;
            droppedTris = 0;
            return;
        }

        double maxArea = 0;
        for (int i = 0; i < totalComponents; i++)
            if (compAreas[i] > maxArea) maxArea = compAreas[i];

        double thresh = maxArea * minAreaRatio;
        var keepComp = new bool[totalComponents];
        keptComponents = 0;
        for (int i = 0; i < totalComponents; i++)
        {
            if (compAreas[i] >= thresh || compAreas[i] == maxArea)
            {
                keepComp[i] = true;
                keptComponents++;
            }
        }

        if (keptComponents == totalComponents)
        {
            droppedTris = 0;
            return;
        }

        int write = 0;
        for (int t = 0; t < n; t++)
        {
            if (keepComp[compId[t]])
                tris[write++] = tris[t];
        }
        droppedTris = n - write;
        tris.RemoveRange(write, droppedTris);
    }

    private static int SplitBowtieVertices(List<Tri> tris, List<Vec3> verts, CancellationToken ct)
    {
        int nVerts = verts.Count;
        // CSR vertex -> incident triangles (avoids 670k heap List<int> allocations)
        var counts = new int[nVerts];
        for (int t = 0; t < tris.Count; t++)
        {
            var tr = tris[t];
            counts[tr.A]++; counts[tr.B]++; counts[tr.C]++;
        }
        var starts = new int[nVerts + 1];
        for (int v = 0; v < nVerts; v++) starts[v + 1] = starts[v] + counts[v];
        var vTris = new int[starts[nVerts]];
        var write = (int[])starts.Clone();
        for (int t = 0; t < tris.Count; t++)
        {
            var tr = tris[t];
            vTris[write[tr.A]++] = t;
            vTris[write[tr.B]++] = t;
            vTris[write[tr.C]++] = t;
        }

        int splitCount = 0;
        var fanSeen = new List<bool>(16);
        var queue = new Queue<int>(16);

        for (int v = 0; v < nVerts; v++)
        {
            int s = starts[v], e = starts[v + 1];
            int deg = e - s;
            if (deg <= 1) continue;
            if ((v & 16383) == 0) ct.ThrowIfCancellationRequested();

            fanSeen.Clear();
            for (int i = 0; i < deg; i++) fanSeen.Add(false);

            int fanIndex = 0;
            for (int seedIdx = 0; seedIdx < deg; seedIdx++)
            {
                if (fanSeen[seedIdx]) continue;
                fanSeen[seedIdx] = true;
                queue.Enqueue(seedIdx);

                int targetVertex = v;
                if (fanIndex > 0)
                {
                    if (fanIndex == 1) splitCount++;
                    targetVertex = verts.Count;
                    verts.Add(verts[v]);
                }

                while (queue.Count > 0)
                {
                    int curIdx = queue.Dequeue();
                    int curTri = vTris[s + curIdx];
                    OtherTwo(tris[curTri], v, out int p1, out int p2);

                    if (targetVertex != v)
                    {
                        var tr = tris[curTri];
                        if (tr.A == v) tr.A = targetVertex;
                        if (tr.B == v) tr.B = targetVertex;
                        if (tr.C == v) tr.C = targetVertex;
                        tris[curTri] = tr;
                    }

                    for (int candIdx = 0; candIdx < deg; candIdx++)
                    {
                        if (fanSeen[candIdx]) continue;
                        OtherTwo(tris[vTris[s + candIdx]], v, out int q1, out int q2);
                        if (p1 == q1 || p1 == q2 || p2 == q1 || p2 == q2)
                        {
                            fanSeen[candIdx] = true;
                            queue.Enqueue(candIdx);
                        }
                    }
                }
                fanIndex++;
            }
        }

        return splitCount;
    }

    private static void OtherTwo(in Tri tr, int v, out int o1, out int o2)
    {
        if (tr.A == v) { o1 = tr.B; o2 = tr.C; }
        else if (tr.B == v) { o1 = tr.C; o2 = tr.A; }
        else { o1 = tr.A; o2 = tr.B; }
    }

    private static int NormalizeWinding(List<Tri> tris, List<Vec3> verts)
    {
        int n = tris.Count;
        if (n == 0) return 0;

        var edges = new Dictionary<EdgeId, (int T0, bool F0, int T1, bool F1)>(n * 2);
        for (int t = 0; t < n; t++)
        {
            var tr = tris[t];
            Record(tr.A, tr.B, t);
            Record(tr.B, tr.C, t);
            Record(tr.C, tr.A, t);
        }

        void Record(int u, int v, int t)
        {
            var k = new EdgeId(u, v);
            bool fwd = u < v;
            if (!edges.TryGetValue(k, out var rec))
                edges[k] = (t, fwd, -1, false);
            else if (rec.T1 == -1)
                edges[k] = (rec.T0, rec.F0, t, fwd);
        }

        var parity = new sbyte[n];
        Array.Fill(parity, (sbyte)-1);
        var queue = new Queue<int>();
        var compTris = new List<int>();

        for (int seed = 0; seed < n; seed++)
        {
            if (parity[seed] >= 0) continue;
            compTris.Clear();
            parity[seed] = 0;
            queue.Enqueue(seed);
            bool hasOpenEdge = false;

            while (queue.Count > 0)
            {
                int t = queue.Dequeue();
                compTris.Add(t);
                var tr = tris[t];
                CheckEdge(tr.A, tr.B, t);
                CheckEdge(tr.B, tr.C, t);
                CheckEdge(tr.C, tr.A, t);
            }

            void CheckEdge(int u, int v, int t)
            {
                var rec = edges[new EdgeId(u, v)];
                if (rec.T1 == -1) { hasOpenEdge = true; return; }
                int other = rec.T0 == t ? rec.T1 : rec.T0;
                if (parity[other] >= 0) return;
                bool sameDir = rec.F0 == rec.F1;
                parity[other] = sameDir ? (sbyte)(parity[t] ^ 1) : parity[t];
                queue.Enqueue(other);
            }

            bool flipWholeComp = false;
            if (!hasOpenEdge)
            {
                double vol = 0;
                foreach (int t in compTris)
                {
                    var tr = tris[t];
                    var a = verts[tr.A];
                    var b = parity[t] == 0 ? verts[tr.B] : verts[tr.C];
                    var c = parity[t] == 0 ? verts[tr.C] : verts[tr.B];
                    vol += Vec3.Dot(a, Vec3.Cross(b, c));
                }
                if (vol < 0) flipWholeComp = true;
            }
            else
            {
                int ones = 0;
                foreach (int t in compTris) if (parity[t] == 1) ones++;
                if (ones * 2 > compTris.Count) flipWholeComp = true;
            }

            if (flipWholeComp)
            {
                foreach (int t in compTris) parity[t] ^= 1;
            }
        }

        int flipped = 0;
        for (int t = 0; t < n; t++)
        {
            if (parity[t] != 1) continue;
            var tr = tris[t];
            tris[t] = new Tri(tr.A, tr.C, tr.B);
            flipped++;
        }
        return flipped;
    }

    private static void FillSmallHoles(
        List<Tri> tris, List<Vec3> verts, double maxHolePerimeterMm, int maxHoleEdges,
        bool preserveMountingHoles, IReadOnlyList<double[]>? lockedHoleCenters, double meshDiag,
        out int holesFilled, out int openLoopsPreserved, out int mountingHolesPreserved, CancellationToken ct)
    {
        holesFilled = 0;
        openLoopsPreserved = 0;
        mountingHolesPreserved = 0;

        List<Vec3>? lockedCenters = null;
        if (lockedHoleCenters is { Count: > 0 })
        {
            for (int i = 0; i < lockedHoleCenters.Count; i++)
            {
                var c = lockedHoleCenters[i];
                if (c is { Length: 3 } && double.IsFinite(c[0]) && double.IsFinite(c[1]) && double.IsFinite(c[2]))
                {
                    lockedCenters ??= new List<Vec3>(lockedHoleCenters.Count);
                    lockedCenters.Add(new Vec3(c[0], c[1], c[2]));
                }
            }
        }

        var edgeUse = new Dictionary<EdgeId, int>(tris.Count * 2);
        var existingFaces = new HashSet<(int, int, int)>(tris.Count);
        for (int t = 0; t < tris.Count; t++)
        {
            var tr = tris[t];
            Inc(tr.A, tr.B);
            Inc(tr.B, tr.C);
            Inc(tr.C, tr.A);
            existingFaces.Add(Sorted3(tr.A, tr.B, tr.C));
        }

        void Inc(int u, int v)
        {
            var k = new EdgeId(u, v);
            edgeUse[k] = edgeUse.TryGetValue(k, out int c) ? c + 1 : 1;
        }

        var nextMap = new Dictionary<int, List<int>>();
        for (int t = 0; t < tris.Count; t++)
        {
            var tr = tris[t];
            AddIfBoundary(tr.A, tr.B);
            AddIfBoundary(tr.B, tr.C);
            AddIfBoundary(tr.C, tr.A);
        }

        void AddIfBoundary(int u, int v)
        {
            if (edgeUse[new EdgeId(u, v)] != 1) return;
            if (!nextMap.TryGetValue(u, out var list))
                nextMap[u] = list = new List<int>(1);
            list.Add(v);
        }

        var consumed = new HashSet<DirEdgeId>();
        var starts = new List<int>(nextMap.Keys);

        foreach (int start in starts)
        {
            foreach (int first in nextMap[start])
            {
                ct.ThrowIfCancellationRequested();
                var firstDir = new DirEdgeId(start, first);
                if (consumed.Contains(firstDir)) continue;

                var loop = new List<int> { start };
                var loopDirs = new List<DirEdgeId> { firstDir };
                var inLoop = new HashSet<int> { start };
                double perimeter = (verts[first] - verts[start]).Length;

                int cur = first;
                bool closed = false;
                bool simple = true;

                while (true)
                {
                    if (cur == start) { closed = true; break; }
                    if (!inLoop.Add(cur)) { simple = false; break; }
                    loop.Add(cur);

                    if (!nextMap.TryGetValue(cur, out var outs)) break;
                    int next = -1;
                    foreach (int cand in outs)
                    {
                        var d = new DirEdgeId(cur, cand);
                        if (!consumed.Contains(d)) { next = cand; break; }
                    }
                    if (next < 0) break;

                    var dirKey = new DirEdgeId(cur, next);
                    loopDirs.Add(dirKey);
                    perimeter += (verts[next] - verts[cur]).Length;
                    cur = next;

                    if (loop.Count > maxHoleEdges + 2 && perimeter > maxHolePerimeterMm)
                    {
                        foreach (var dk in loopDirs) consumed.Add(dk);
                        while (cur != start)
                        {
                            if (!nextMap.TryGetValue(cur, out var outs2)) break;
                            int nxt2 = -1;
                            foreach (int c2 in outs2)
                            {
                                var d2 = new DirEdgeId(cur, c2);
                                if (!consumed.Contains(d2)) { nxt2 = c2; break; }
                            }
                            if (nxt2 < 0) break;
                            var dk2 = new DirEdgeId(cur, nxt2);
                            if (!consumed.Add(dk2)) break;
                            cur = nxt2;
                        }
                        closed = (cur == start);
                        simple = false;
                        break;
                    }
                }

                foreach (var dk in loopDirs) consumed.Add(dk);

                if (closed && simple && loop.Count >= 3 && loop.Count <= maxHoleEdges && perimeter <= maxHolePerimeterMm)
                {
                    var loopPts = new Vec3[loop.Count];
                    for (int i = 0; i < loop.Count; i++)
                        loopPts[i] = verts[loop[i]];

                    if (IsLoopLockedByUser(loopPts, lockedCenters, meshDiag))
                    {
                        mountingHolesPreserved++;
                        openLoopsPreserved++;
                    }
                    else
                    {
                        var classification = HoleClassifier.Classify(loopPts);
                        if (!HoleClassifier.ShouldFill(classification, preserveMountingHoles))
                        {
                            if (classification.Kind == HoleKind.MountingHole)
                                mountingHolesPreserved++;
                            openLoopsPreserved++;
                        }
                        else if (loop.Count == 3)
                        {
                            var s3 = Sorted3(loop[0], loop[1], loop[2]);
                            if (!existingFaces.Contains(s3))
                            {
                                tris.Add(new Tri(loop[0], loop[2], loop[1]));
                                existingFaces.Add(s3);
                                holesFilled++;
                            }
                            else
                            {
                                openLoopsPreserved++;
                            }
                        }
                        else
                        {
                            var centroid = Vec3.Zero;
                            foreach (int v in loop) centroid += verts[v];
                            centroid /= loop.Count;

                            int centreIdx = verts.Count;
                            verts.Add(centroid);
                            for (int i = 0; i < loop.Count; i++)
                            {
                                int u = loop[i];
                                int v = loop[(i + 1) % loop.Count];
                                tris.Add(new Tri(v, u, centreIdx));
                            }
                            holesFilled++;
                        }
                    }
                }
                else
                {
                    openLoopsPreserved++;
                }
            }
        }
    }

    private static bool IsLoopLockedByUser(Vec3[] loopPts, List<Vec3>? lockedCenters, double meshDiag)
    {
        if (lockedCenters is null || lockedCenters.Count == 0 || loopPts.Length == 0)
            return false;

        var centroid = Vec3.Zero;
        var mn = new Vec3(double.MaxValue, double.MaxValue, double.MaxValue);
        var mx = new Vec3(double.MinValue, double.MinValue, double.MinValue);
        for (int i = 0; i < loopPts.Length; i++)
        {
            var p = loopPts[i];
            centroid += p;
            mn = new Vec3(Math.Min(mn.X, p.X), Math.Min(mn.Y, p.Y), Math.Min(mn.Z, p.Z));
            mx = new Vec3(Math.Max(mx.X, p.X), Math.Max(mx.Y, p.Y), Math.Max(mx.Z, p.Z));
        }
        centroid /= loopPts.Length;

        double maxRad = 0.0;
        for (int i = 0; i < loopPts.Length; i++)
        {
            double r = (loopPts[i] - centroid).Length;
            if (r > maxRad) maxRad = r;
        }
        double loopDiameter = Math.Max((mx - mn).Length, maxRad * 2.0);
        double safeDiag = double.IsFinite(meshDiag) && meshDiag > 0.0 ? meshDiag : 0.0;
        double lockRadius = Math.Max(loopDiameter, 0.03 * safeDiag);
        double lockRadius2 = lockRadius * lockRadius;

        for (int li = 0; li < lockedCenters.Count; li++)
        {
            var lc = lockedCenters[li];
            var dc = centroid - lc;
            if (Vec3.Dot(dc, dc) <= lockRadius2)
                return true;
            for (int i = 0; i < loopPts.Length; i++)
            {
                var dp = loopPts[i] - lc;
                if (Vec3.Dot(dp, dp) <= lockRadius2)
                    return true;
            }
        }
        return false;
    }

    /// <summary>
    /// Detects whether an ordered closed boundary loop represents a planar circular or slotted
    /// functional mounting hole (e.g. M6–M24 bolt hole) rather than a small jagged scan dropout.
    /// Fits a least-squares plane, verifies planarity within <c>0.15 * effRadius</c>, and checks
    /// the 2D circularity/slot isoperimetric ratio <c>4*pi*|area|/P^2 &gt;= 0.58</c>.
    /// </summary>
    public static bool IsFunctionalMountingHole(IReadOnlyList<int> loop, IReadOnlyList<Vec3> verts)
    {
        int n = loop.Count;
        if (n < 6 || verts.Count == 0)
            return false;

        double perimeter = 0.0;
        var mean = Vec3.Zero;
        for (int i = 0; i < n; i++)
        {
            int idx = loop[i];
            int nextIdx = loop[(i + 1) % n];
            if (idx < 0 || idx >= verts.Count || nextIdx < 0 || nextIdx >= verts.Count)
                return false;
            var p = verts[idx];
            var q = verts[nextIdx];
            if (!p.IsFinite || !q.IsFinite)
                return false;
            mean += p;
            perimeter += (q - p).Length;
        }

        if (!double.IsFinite(perimeter) || perimeter < 10.0)
            return false;

        mean /= n;

        double c00 = 0, c01 = 0, c02 = 0, c11 = 0, c12 = 0, c22 = 0;
        for (int i = 0; i < n; i++)
        {
            var d = verts[loop[i]] - mean;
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

        var normal = evecs[minIdx].Normalized();
        if (normal.Length < 0.5)
            return false;

        double effRadius = perimeter / (2.0 * Math.PI);
        double maxPlaneDist = 0.0;
        for (int i = 0; i < n; i++)
        {
            double dist = Math.Abs(Vec3.Dot(verts[loop[i]] - mean, normal));
            if (dist > maxPlaneDist) maxPlaneDist = dist;
        }
        if (maxPlaneDist > 0.15 * effRadius)
            return false;

        var uAxis = evecs[maxIdx] - normal * Vec3.Dot(evecs[maxIdx], normal);
        uAxis = uAxis.Normalized();
        if (uAxis.Length < 0.5)
        {
            var refAxis = Math.Abs(normal.X) < 0.9 ? new Vec3(1, 0, 0) : new Vec3(0, 1, 0);
            uAxis = Vec3.Cross(normal, refAxis).Normalized();
        }
        var vAxis = Vec3.Cross(normal, uAxis).Normalized();

        double signedArea2D = 0.0;
        var d0 = verts[loop[0]] - mean;
        double xPrev = Vec3.Dot(d0, uAxis);
        double yPrev = Vec3.Dot(d0, vAxis);
        double xFirst = xPrev, yFirst = yPrev;
        for (int i = 1; i < n; i++)
        {
            var di = verts[loop[i]] - mean;
            double xi = Vec3.Dot(di, uAxis);
            double yi = Vec3.Dot(di, vAxis);
            signedArea2D += xPrev * yi - xi * yPrev;
            xPrev = xi;
            yPrev = yi;
        }
        signedArea2D += xPrev * yFirst - xFirst * yPrev;
        signedArea2D *= 0.5;

        double circularity = 4.0 * Math.PI * Math.Abs(signedArea2D) / (perimeter * perimeter);
        return double.IsFinite(circularity) && circularity >= 0.58;
    }

    private static (int, int, int) Sorted3(int a, int b, int c)
    {
        if (a > b) (a, b) = (b, a);
        if (b > c) (b, c) = (c, b);
        if (a > b) (a, b) = (b, a);
        return (a, b, c);
    }

    private static int CountBoundaryLoops(List<Tri> tris)
    {
        var edgeUse = new Dictionary<EdgeId, int>(tris.Count * 2);
        for (int t = 0; t < tris.Count; t++)
        {
            var tr = tris[t];
            var k0 = new EdgeId(tr.A, tr.B); edgeUse[k0] = edgeUse.TryGetValue(k0, out int c0) ? c0 + 1 : 1;
            var k1 = new EdgeId(tr.B, tr.C); edgeUse[k1] = edgeUse.TryGetValue(k1, out int c1) ? c1 + 1 : 1;
            var k2 = new EdgeId(tr.C, tr.A); edgeUse[k2] = edgeUse.TryGetValue(k2, out int c2) ? c2 + 1 : 1;
        }
        var adj = new Dictionary<int, List<int>>();
        foreach (var kv in edgeUse)
        {
            if (kv.Value != 1) continue;
            int u = kv.Key.U, v = kv.Key.V;
            (adj.TryGetValue(u, out var lu) ? lu : adj[u] = new List<int>(2)).Add(v);
            (adj.TryGetValue(v, out var lv) ? lv : adj[v] = new List<int>(2)).Add(u);
        }
        var seen = new HashSet<int>();
        int loops = 0;
        var q = new Queue<int>();
        foreach (int start in adj.Keys)
        {
            if (!seen.Add(start)) continue;
            loops++;
            q.Enqueue(start);
            while (q.Count > 0)
            {
                int u = q.Dequeue();
                foreach (int nb in adj[u])
                    if (seen.Add(nb)) q.Enqueue(nb);
            }
        }
        return loops;
    }

    private static int CountOpenEdges(List<Tri> tris)
    {
        var edgeUse = new Dictionary<EdgeId, int>(tris.Count * 2);
        for (int t = 0; t < tris.Count; t++)
        {
            var tr = tris[t];
            var k0 = new EdgeId(tr.A, tr.B); edgeUse[k0] = edgeUse.TryGetValue(k0, out int c0) ? c0 + 1 : 1;
            var k1 = new EdgeId(tr.B, tr.C); edgeUse[k1] = edgeUse.TryGetValue(k1, out int c1) ? c1 + 1 : 1;
            var k2 = new EdgeId(tr.C, tr.A); edgeUse[k2] = edgeUse.TryGetValue(k2, out int c2) ? c2 + 1 : 1;
        }
        int open = 0;
        foreach (int c in edgeUse.Values) if (c == 1) open++;
        return open;
    }

    /// <summary>
    /// Feature-preserving bilateral normal filter: filters face normals across smooth edges
    /// (&lt; creaseAngleDeg) while locking sharp creases and open boundary vertices, then updates
    /// interior vertices along filtered face planes.
    /// </summary>
    private static void BilateralDenoise(
        List<Tri> tris, List<Vec3> verts, int iterations, double creaseAngleDeg, CancellationToken ct)
    {
        int nT = tris.Count;
        int nV = verts.Count;
        double cosCrease = Math.Cos(creaseAngleDeg * Math.PI / 180.0);

        var edgeFirst = new Dictionary<EdgeId, int>(nT * 2);
        var nbr = new int[nT * 3];
        Array.Fill(nbr, -1);
        var edgeCount = new Dictionary<EdgeId, int>(nT * 2);

        for (int t = 0; t < nT; t++)
        {
            var tr = tris[t];
            Link(t, 0, tr.A, tr.B);
            Link(t, 1, tr.B, tr.C);
            Link(t, 2, tr.C, tr.A);
        }

        void Link(int t, int e, int u, int v)
        {
            var k = new EdgeId(u, v);
            edgeCount[k] = edgeCount.TryGetValue(k, out int c) ? c + 1 : 1;
            if (!edgeFirst.TryGetValue(k, out int firstEnc))
            {
                edgeFirst[k] = (t << 2) | e;
            }
            else if (firstEnc >= 0)
            {
                int ft = firstEnc >> 2;
                int fe = firstEnc & 3;
                nbr[ft * 3 + fe] = t;
                nbr[t * 3 + e] = ft;
                edgeFirst[k] = -1;
            }
        }

        var isBoundary = new bool[nV];
        double edgeLenSum = 0;
        int edgeLenCnt = 0;
        int edgeSampled = 0;
        foreach (var kv in edgeCount)
        {
            int u = kv.Key.U, v = kv.Key.V;
            if (kv.Value == 1)
            {
                isBoundary[u] = true;
                isBoundary[v] = true;
            }
            if ((edgeLenCnt & 7) == 0 || edgeLenCnt < 1000)
            {
                edgeLenSum += (verts[v] - verts[u]).Length;
                edgeSampled++;
            }
            edgeLenCnt++;
        }
        double avgEdge = edgeSampled > 0 ? edgeLenSum / edgeSampled : 1.0;
        double sigmaS = Math.Max(avgEdge * 1.5, 1e-6);
        double inv2SigmaS2 = 0.5 / (sigmaS * sigmaS);
        double sigmaR = Math.Max(0.35, 1.0 - cosCrease);
        double inv2SigmaR2 = 0.5 / (sigmaR * sigmaR);
        double maxStep = Math.Max(avgEdge * 0.35, 1e-6);

        var vCounts = new int[nV];
        for (int t = 0; t < nT; t++)
        {
            var tr = tris[t];
            vCounts[tr.A]++; vCounts[tr.B]++; vCounts[tr.C]++;
        }
        var vStarts = new int[nV + 1];
        for (int v = 0; v < nV; v++) vStarts[v + 1] = vStarts[v] + vCounts[v];
        var vTris = new int[vStarts[nV]];
        var vWrite = (int[])vStarts.Clone();
        for (int t = 0; t < nT; t++)
        {
            var tr = tris[t];
            vTris[vWrite[tr.A]++] = t;
            vTris[vWrite[tr.B]++] = t;
            vTris[vWrite[tr.C]++] = t;
        }

        var normals = new Vec3[nT];
        var filtered = new Vec3[nT];
        var centroids = new Vec3[nT];
        var areas = new double[nT];
        var newPos = new Vec3[nV];

        for (int iter = 0; iter < iterations; iter++)
        {
            ct.ThrowIfCancellationRequested();

            for (int t = 0; t < nT; t++)
            {
                var tr = tris[t];
                var a = verts[tr.A]; var b = verts[tr.B]; var c = verts[tr.C];
                var cross = Vec3.Cross(b - a, c - a);
                double len = cross.Length;
                areas[t] = len * 0.5;
                normals[t] = len > 1e-15 ? cross / len : Vec3.Zero;
                centroids[t] = (a + b + c) / 3.0;
            }

            for (int t = 0; t < nT; t++)
            {
                var nt = normals[t];
                if (nt.Length < 0.5) { filtered[t] = nt; continue; }
                var ctPos = centroids[t];
                var sum = nt * areas[t];
                for (int e = 0; e < 3; e++)
                {
                    int nb = nbr[t * 3 + e];
                    if (nb < 0) continue;
                    var nnb = normals[nb];
                    double dot = Vec3.Dot(nt, nnb);
                    if (dot < cosCrease) continue;
                    double dn = 1.0 - dot;
                    var dc = centroids[nb] - ctPos;
                    double ws = Math.Exp(-Vec3.Dot(dc, dc) * inv2SigmaS2);
                    double wr = Math.Exp(-(dn * dn) * inv2SigmaR2);
                    sum += nnb * (areas[nb] * ws * wr);
                }
                var fn = sum.Normalized();
                filtered[t] = fn.Length > 0.5 ? fn : nt;
            }

            for (int sub = 0; sub < 2; sub++)
            {
                for (int v = 0; v < nV; v++)
                {
                    if (isBoundary[v]) { newPos[v] = verts[v]; continue; }
                    int s = vStarts[v], e = vStarts[v + 1];
                    if (e == s) { newPos[v] = verts[v]; continue; }

                    var pv = verts[v];
                    var disp = Vec3.Zero;
                    double wSum = 0;
                    for (int i = s; i < e; i++)
                    {
                        int t = vTris[i];
                        var fn = filtered[t];
                        double a = areas[t];
                        if (a <= 0) continue;
                        var c = centroids[t];
                        double proj = Vec3.Dot(fn, c - pv);
                        disp += fn * (proj * a);
                        wSum += a;
                    }
                    if (wSum > 0)
                    {
                        var step = disp / wSum;
                        double sl = step.Length;
                        if (sl > maxStep) step = step * (maxStep / sl);
                        newPos[v] = pv + step;
                    }
                    else
                    {
                        newPos[v] = pv;
                    }
                }
                for (int v = 0; v < nV; v++) verts[v] = newPos[v];

                if (sub == 0)
                {
                    for (int t = 0; t < nT; t++)
                    {
                        var tr = tris[t];
                        centroids[t] = (verts[tr.A] + verts[tr.B] + verts[tr.C]) / 3.0;
                    }
                }
            }
        }
    }

    private static MeshData Compact(List<Tri> tris, List<Vec3> verts)
    {
        var remap = new int[verts.Count];
        Array.Fill(remap, -1);
        var outVerts = new List<Vec3>(verts.Count);
        var outIdx = new int[tris.Count * 3];

        for (int t = 0; t < tris.Count; t++)
        {
            var tr = tris[t];
            outIdx[t * 3] = Map(tr.A);
            outIdx[t * 3 + 1] = Map(tr.B);
            outIdx[t * 3 + 2] = Map(tr.C);
        }

        int Map(int old)
        {
            int nv = remap[old];
            if (nv < 0)
            {
                nv = outVerts.Count;
                remap[old] = nv;
                outVerts.Add(verts[old]);
            }
            return nv;
        }

        return new MeshData { Vertices = outVerts.ToArray(), Indices = outIdx };
    }

    /// <summary>
    /// Area-weighted PCA alignment: centers the mesh at the origin and aligns its longest principal axis
    /// with +X, middle axis with +Y, and shortest axis with +Z (right-handed, deterministic sign).
    /// </summary>
    private static (MeshData Aligned, double[] Matrix4x4) CanonicalAlign(MeshData mesh)
    {
        var mean = Vec3.Zero;
        double totalArea = 0;
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            double a = mesh.Area(t);
            mean += mesh.Centroid(t) * a;
            totalArea += a;
        }
        if (totalArea <= 0)
            return (mesh, [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);
        mean /= totalArea;

        double c00 = 0, c01 = 0, c02 = 0, c11 = 0, c12 = 0, c22 = 0;
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            double a = mesh.Area(t);
            var d = mesh.Centroid(t) - mean;
            c00 += a * d.X * d.X; c01 += a * d.X * d.Y; c02 += a * d.X * d.Z;
            c11 += a * d.Y * d.Y; c12 += a * d.Y * d.Z; c22 += a * d.Z * d.Z;
        }
        c00 /= totalArea; c01 /= totalArea; c02 /= totalArea;
        c11 /= totalArea; c12 /= totalArea; c22 /= totalArea;

        JacobiEigen3x3(c00, c01, c02, c11, c12, c22, out var evals, out var evecs);

        int[] order = [0, 1, 2];
        Array.Sort(order, (i, j) => evals[j].CompareTo(evals[i]));
        var ax = evecs[order[0]].Normalized();
        var ay = evecs[order[1]].Normalized();

        ax = CanonicalSign(ax, mesh, mean);
        ay = CanonicalSign(ay, mesh, mean);
        var az = Vec3.Cross(ax, ay).Normalized();
        ay = Vec3.Cross(az, ax).Normalized();

        var newVerts = new Vec3[mesh.Vertices.Length];
        for (int i = 0; i < mesh.Vertices.Length; i++)
        {
            var d = mesh.Vertices[i] - mean;
            newVerts[i] = new Vec3(Vec3.Dot(d, ax), Vec3.Dot(d, ay), Vec3.Dot(d, az));
        }

        double tx = -Vec3.Dot(mean, ax);
        double ty = -Vec3.Dot(mean, ay);
        double tz = -Vec3.Dot(mean, az);
        double[] mat =
        [
            ax.X, ax.Y, ax.Z, tx,
            ay.X, ay.Y, ay.Z, ty,
            az.X, az.Y, az.Z, tz,
            0.0,  0.0,  0.0,  1.0
        ];

        return (new MeshData { Vertices = newVerts, Indices = (int[])mesh.Indices.Clone() }, mat);
    }

    private static Vec3 CanonicalSign(Vec3 axis, MeshData mesh, Vec3 mean)
    {
        double skew = 0;
        int step = Math.Max(1, mesh.Vertices.Length / 4096);
        for (int i = 0; i < mesh.Vertices.Length; i += step)
        {
            double p = Vec3.Dot(mesh.Vertices[i] - mean, axis);
            skew += p * p * p;
        }
        if (Math.Abs(skew) > 1e-6)
            return skew >= 0 ? axis : -axis;

        double ax = Math.Abs(axis.X), ay = Math.Abs(axis.Y), az = Math.Abs(axis.Z);
        if (ax >= ay && ax >= az) return axis.X >= 0 ? axis : -axis;
        if (ay >= az) return axis.Y >= 0 ? axis : -axis;
        return axis.Z >= 0 ? axis : -axis;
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
