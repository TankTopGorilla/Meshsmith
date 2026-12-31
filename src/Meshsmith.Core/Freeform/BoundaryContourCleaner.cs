using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// A single closed boundary loop extracted from a triangle skin mesh, with detected sharp geometric
/// corners and tangential Taubin-faired smooth arcs between corners.
/// </summary>
public sealed record FairedBoundaryLoop(Vec3[] Points, bool[] IsCorner, double PerimeterMm);

/// <summary>
/// Collection of faired open boundary loops with a spatial segment index for fast boundary
/// projection and sharp-corner snapping during quad shrinkwrap and NURBS boundary fitting.
/// </summary>
public sealed class BoundaryLoopSet
{
    private readonly struct Segment
    {
        public readonly Vec3 A;
        public readonly Vec3 B;
        public readonly Vec3 Tangent;
        public readonly double Length;
        public readonly bool CornerA;
        public readonly bool CornerB;

        public Segment(Vec3 a, Vec3 b, bool cornerA, bool cornerB)
        {
            A = a;
            B = b;
            var d = b - a;
            Length = d.Length;
            Tangent = Length > 1e-15 ? d / Length : Vec3.Zero;
            CornerA = cornerA;
            CornerB = cornerB;
        }
    }

    private readonly struct CellKey : IEquatable<CellKey>
    {
        public readonly int X, Y, Z;
        public CellKey(int x, int y, int z) { X = x; Y = y; Z = z; }
        public bool Equals(CellKey other) => X == other.X && Y == other.Y && Z == other.Z;
        public override bool Equals(object? obj) => obj is CellKey o && Equals(o);
        public override int GetHashCode() => unchecked((X * 73856093) ^ (Y * 19349663) ^ (Z * 83492791));
    }

    private readonly Segment[] _segments;
    private readonly int[] _overflowSegments;
    private readonly Vec3[] _corners;
    private readonly Vec3 _min;
    private readonly double _cell;
    private readonly double _scaleFactor;
    private readonly Dictionary<CellKey, List<int>> _segGrid;
    private readonly Dictionary<CellKey, List<int>> _cornerGrid;

    public IReadOnlyList<FairedBoundaryLoop> Loops { get; }

    public BoundaryLoopSet(IReadOnlyList<FairedBoundaryLoop> loops)
    {
        Loops = loops;

        int totalSegs = 0;
        int totalCorners = 0;
        double lenSum = 0.0;
        var mn = new Vec3(double.MaxValue, double.MaxValue, double.MaxValue);
        var mx = new Vec3(double.MinValue, double.MinValue, double.MinValue);

        for (int li = 0; li < loops.Count; li++)
        {
            var loop = loops[li];
            int n = loop.Points.Length;
            if (n < 2) continue;
            totalSegs += n;
            for (int i = 0; i < n; i++)
            {
                var p = loop.Points[i];
                mn = new Vec3(Math.Min(mn.X, p.X), Math.Min(mn.Y, p.Y), Math.Min(mn.Z, p.Z));
                mx = new Vec3(Math.Max(mx.X, p.X), Math.Max(mx.Y, p.Y), Math.Max(mx.Z, p.Z));
                if (i < loop.IsCorner.Length && loop.IsCorner[i]) totalCorners++;
            }
        }

        if (totalSegs == 0)
        {
            _segments = [];
            _overflowSegments = [];
            _corners = [];
            _min = Vec3.Zero;
            _cell = 1.0;
            _scaleFactor = 1.0;
            _segGrid = new Dictionary<CellKey, List<int>>();
            _cornerGrid = new Dictionary<CellKey, List<int>>();
            return;
        }

        _segments = new Segment[totalSegs];
        _corners = new Vec3[totalCorners];
        int sIdx = 0;
        int cIdx = 0;

        for (int li = 0; li < loops.Count; li++)
        {
            var loop = loops[li];
            var pts = loop.Points;
            var corners = loop.IsCorner;
            int n = pts.Length;
            if (n < 2) continue;

            for (int i = 0; i < n; i++)
            {
                int next = (i + 1) % n;
                bool ca = i < corners.Length && corners[i];
                bool cb = next < corners.Length && corners[next];
                var seg = new Segment(pts[i], pts[next], ca, cb);
                _segments[sIdx++] = seg;
                lenSum += seg.Length;
                if (ca) _corners[cIdx++] = pts[i];
            }
        }

        _min = mn;
        double avgEdge = lenSum / Math.Max(1, _segments.Length);
        double diag = (mx - mn).Length;
        _scaleFactor = diag > 1e-6 ? Math.Min(1.0, diag / 50.0) : 1.0;
        double minCell = Math.Max(1e-9, 1e-3 * _scaleFactor);
        _cell = Math.Max(Math.Max(avgEdge * 2.0, diag / 64.0), minCell);

        _segGrid = new Dictionary<CellKey, List<int>>(_segments.Length * 2);
        var overflow = new List<int>();
        for (int i = 0; i < _segments.Length; i++)
        {
            ref readonly var s = ref _segments[i];
            int x0 = CellCoord(Math.Min(s.A.X, s.B.X), _min.X);
            int y0 = CellCoord(Math.Min(s.A.Y, s.B.Y), _min.Y);
            int z0 = CellCoord(Math.Min(s.A.Z, s.B.Z), _min.Z);
            int x1 = CellCoord(Math.Max(s.A.X, s.B.X), _min.X);
            int y1 = CellCoord(Math.Max(s.A.Y, s.B.Y), _min.Y);
            int z1 = CellCoord(Math.Max(s.A.Z, s.B.Z), _min.Z);

            // Track pathological huge-span segments separately so every query remains 100% exact
            long span = (long)(x1 - x0 + 1) * (y1 - y0 + 1) * (z1 - z0 + 1);
            if (span > 512)
            {
                overflow.Add(i);
                continue;
            }

            for (int z = z0; z <= z1; z++)
            for (int y = y0; y <= y1; y++)
            for (int x = x0; x <= x1; x++)
                AddToGrid(_segGrid, new CellKey(x, y, z), i);
        }
        _overflowSegments = overflow.ToArray();

        _cornerGrid = new Dictionary<CellKey, List<int>>(_corners.Length * 2);
        for (int i = 0; i < _corners.Length; i++)
        {
            var c = _corners[i];
            AddToGrid(_cornerGrid, new CellKey(CellCoord(c.X, _min.X), CellCoord(c.Y, _min.Y), CellCoord(c.Z, _min.Z)), i);
        }
    }

    private int CellCoord(double val, double origin) => (int)Math.Floor((val - origin) / _cell);

    private static void AddToGrid(Dictionary<CellKey, List<int>> grid, CellKey key, int idx)
    {
        if (!grid.TryGetValue(key, out var list))
            grid[key] = list = new List<int>(4);
        list.Add(idx);
    }

    /// <summary>
    /// Projects <paramref name="query"/> onto the nearest faired boundary segment within
    /// <paramref name="maxDist"/>, returning the closest point, unit boundary tangent, and whether
    /// the projection lands on a detected sharp corner.
    /// </summary>
    public bool TryProject(Vec3 query, double maxDist, out Vec3 point, out Vec3 tangent, out bool isSharpCorner)
    {
        if (_segments.Length == 0 || maxDist < 0.0 || !query.IsFinite)
        {
            point = query;
            tangent = Vec3.Zero;
            isSharpCorner = false;
            return false;
        }

        double maxDist2 = maxDist * maxDist;
        double bestDist2 = double.PositiveInfinity;
        Vec3 bestPt = query;
        int bestSeg = -1;
        double bestT = 0.0;

        int r = (int)Math.Ceiling(maxDist / _cell) + 1;
        long gridVolume = (long)(2 * r + 1) * (2 * r + 1) * (2 * r + 1);

        if (r > 12 || gridVolume > _segments.Length * 2L || _segments.Length <= 64)
        {
            for (int i = 0; i < _segments.Length; i++)
                TestSegment(i, query, ref bestDist2, ref bestPt, ref bestSeg, ref bestT);
        }
        else
        {
            int cx = CellCoord(query.X, _min.X);
            int cy = CellCoord(query.Y, _min.Y);
            int cz = CellCoord(query.Z, _min.Z);

            for (int ring = 0; ring <= r; ring++)
            {
                for (int dz = -ring; dz <= ring; dz++)
                for (int dy = -ring; dy <= ring; dy++)
                for (int dx = -ring; dx <= ring; dx++)
                {
                    if (ring > 0 && Math.Abs(dx) < ring && Math.Abs(dy) < ring && Math.Abs(dz) < ring)
                        continue;

                    if (!_segGrid.TryGetValue(new CellKey(cx + dx, cy + dy, cz + dz), out var bucket))
                        continue;

                    for (int k = 0; k < bucket.Count; k++)
                        TestSegment(bucket[k], query, ref bestDist2, ref bestPt, ref bestSeg, ref bestT);
                }

                if (bestSeg >= 0 && ring >= 1)
                {
                    double minNextDist = (ring - 1) * _cell;
                    if (bestDist2 <= minNextDist * minNextDist)
                        break;
                }
            }

            for (int i = 0; i < _overflowSegments.Length; i++)
                TestSegment(_overflowSegments[i], query, ref bestDist2, ref bestPt, ref bestSeg, ref bestT);
        }

        if (bestSeg < 0 || bestDist2 > maxDist2)
        {
            point = query;
            tangent = Vec3.Zero;
            isSharpCorner = false;
            return false;
        }

        ref readonly var win = ref _segments[bestSeg];
        point = bestPt;
        tangent = win.Tangent;

        double cornerEps = _scaleFactor < 1.0
            ? Math.Min(1e-3 * _scaleFactor, win.Length * 0.05)
            : 1e-3;
        isSharpCorner = (win.CornerA && bestT * win.Length <= cornerEps) ||
                        (win.CornerB && (1.0 - bestT) * win.Length <= cornerEps);
        return true;
    }

    private void TestSegment(int segIdx, Vec3 query, ref double bestDist2, ref Vec3 bestPt, ref int bestSeg, ref double bestT)
    {
        ref readonly var s = ref _segments[segIdx];
        var ab = s.B - s.A;
        double len2 = Vec3.Dot(ab, ab);
        double t = len2 > 1e-18 ? Math.Clamp(Vec3.Dot(query - s.A, ab) / len2, 0.0, 1.0) : 0.0;
        var cp = s.A + ab * t;
        var diff = query - cp;
        double d2 = Vec3.Dot(diff, diff);
        if (d2 < bestDist2)
        {
            bestDist2 = d2;
            bestPt = cp;
            bestSeg = segIdx;
            bestT = t;
        }
    }

    /// <summary>
    /// If a sharp boundary corner lies within <paramref name="cornerSnapRadius"/> of
    /// <paramref name="query"/>, returns the nearest corner position with <paramref name="snapped"/>
    /// set to true; otherwise returns <paramref name="query"/> unchanged.
    /// </summary>
    public Vec3 SnapCornerIfNear(Vec3 query, double cornerSnapRadius, out bool snapped)
    {
        if (_corners.Length == 0 || cornerSnapRadius < 0.0 || !query.IsFinite)
        {
            snapped = false;
            return query;
        }

        double bestDist2 = cornerSnapRadius * cornerSnapRadius;
        int bestIdx = -1;

        int r = (int)Math.Ceiling(cornerSnapRadius / _cell) + 1;
        long gridVolume = (long)(2 * r + 1) * (2 * r + 1) * (2 * r + 1);

        if (r > 8 || gridVolume > _corners.Length * 2L || _corners.Length <= 64)
        {
            for (int i = 0; i < _corners.Length; i++)
            {
                var d = query - _corners[i];
                double d2 = Vec3.Dot(d, d);
                if (d2 <= bestDist2)
                {
                    bestDist2 = d2;
                    bestIdx = i;
                }
            }
        }
        else
        {
            int cx = CellCoord(query.X, _min.X);
            int cy = CellCoord(query.Y, _min.Y);
            int cz = CellCoord(query.Z, _min.Z);

            for (int dz = -r; dz <= r; dz++)
            for (int dy = -r; dy <= r; dy++)
            for (int dx = -r; dx <= r; dx++)
            {
                if (!_cornerGrid.TryGetValue(new CellKey(cx + dx, cy + dy, cz + dz), out var bucket))
                    continue;
                for (int k = 0; k < bucket.Count; k++)
                {
                    int ci = bucket[k];
                    var d = query - _corners[ci];
                    double d2 = Vec3.Dot(d, d);
                    if (d2 <= bestDist2)
                    {
                        bestDist2 = d2;
                        bestIdx = ci;
                    }
                }
            }
        }

        if (bestIdx >= 0)
        {
            snapped = true;
            return _corners[bestIdx];
        }

        snapped = false;
        return query;
    }
}

/// <summary>
/// Extracts ordered closed boundary loops from an open triangle skin mesh, detects true geometric
/// corners via a multi-edge chord window, and applies clamped tangential Taubin smoothing between
/// corners to remove rim sawteeth without shrinking arcs or radii.
/// </summary>
public static class BoundaryContourCleaner
{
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

    public static BoundaryLoopSet ExtractAndFair(MeshData skinMesh, double cornerAngleDeg = 32.0)
    {
        if (skinMesh.TriangleCount == 0 || skinMesh.Vertices.Length == 0)
            return new BoundaryLoopSet([]);

        int nTris = skinMesh.TriangleCount;
        int nVerts = skinMesh.Vertices.Length;

        // 1. Count undirected edges and accumulate area-weighted vertex surface normals
        var edgeUse = new Dictionary<EdgeId, int>(nTris * 2);
        var vertNormals = new Vec3[nVerts];

        for (int t = 0; t < nTris; t++)
        {
            int a = skinMesh.Indices[t * 3];
            int b = skinMesh.Indices[t * 3 + 1];
            int c = skinMesh.Indices[t * 3 + 2];

            Inc(a, b);
            Inc(b, c);
            Inc(c, a);

            var va = skinMesh.Vertices[a];
            var vb = skinMesh.Vertices[b];
            var vc = skinMesh.Vertices[c];
            var areaN = Vec3.Cross(vb - va, vc - va); // length == 2 * area
            vertNormals[a] += areaN;
            vertNormals[b] += areaN;
            vertNormals[c] += areaN;
        }

        void Inc(int u, int v)
        {
            var k = new EdgeId(u, v);
            edgeUse[k] = edgeUse.TryGetValue(k, out int c) ? c + 1 : 1;
        }

        // 2. Collect open directed boundary half-edges (undirected edge count == 1)
        var nextMap = new Dictionary<int, List<int>>();
        for (int t = 0; t < nTris; t++)
        {
            int a = skinMesh.Indices[t * 3];
            int b = skinMesh.Indices[t * 3 + 1];
            int c = skinMesh.Indices[t * 3 + 2];
            AddIfOpen(a, b);
            AddIfOpen(b, c);
            AddIfOpen(c, a);
        }

        void AddIfOpen(int u, int v)
        {
            if (edgeUse[new EdgeId(u, v)] != 1) return;
            if (!nextMap.TryGetValue(u, out var list))
                nextMap[u] = list = new List<int>(1);
            list.Add(v);
        }

        if (nextMap.Count == 0)
            return new BoundaryLoopSet([]);

        // Sort keys and outgoing lists for strict determinism
        var startVerts = new List<int>(nextMap.Keys);
        startVerts.Sort();
        foreach (var list in nextMap.Values)
            if (list.Count > 1) list.Sort();

        // 3. Walk directed open boundary half-edges into ordered simple closed loops
        var consumed = new HashSet<DirEdgeId>();
        var rawLoops = new List<List<int>>();

        foreach (int start in startVerts)
        {
            var startOuts = nextMap[start];
            for (int oi = 0; oi < startOuts.Count; oi++)
            {
                int first = startOuts[oi];
                var firstDir = new DirEdgeId(start, first);
                if (consumed.Contains(firstDir)) continue;

                var chain = new List<int> { start };
                var posInChain = new Dictionary<int, int> { [start] = 0 };
                consumed.Add(firstDir);

                int prev = start;
                int cur = first;

                while (true)
                {
                    if (posInChain.TryGetValue(cur, out int hitIdx))
                    {
                        // Closed simple loop from hitIdx..end
                        int count = chain.Count - hitIdx;
                        if (count >= 3)
                        {
                            var loop = new List<int>(count);
                            for (int k = hitIdx; k < chain.Count; k++)
                                loop.Add(chain[k]);
                            rawLoops.Add(loop);
                        }
                        break;
                    }

                    posInChain[cur] = chain.Count;
                    chain.Add(cur);

                    if (!nextMap.TryGetValue(cur, out var outs))
                        break;

                    int chosen = ChooseNext(prev, cur, outs, consumed, skinMesh.Vertices);
                    if (chosen < 0)
                        break;

                    consumed.Add(new DirEdgeId(cur, chosen));
                    prev = cur;
                    cur = chosen;
                }
            }
        }

        // 4. Detect corners and apply 6 passes of clamped tangential Taubin smoothing per loop
        double meshDiag = skinMesh.Diagonal;
        double scaleFactor = meshDiag > 1e-6 ? Math.Min(1.0, meshDiag / 50.0) : 1.0;
        var fairedLoops = new List<FairedBoundaryLoop>(rawLoops.Count);
        foreach (var vIds in rawLoops)
        {
            int n = vIds.Count;
            if (n < 3) continue;

            var orig = new Vec3[n];
            var surfN = new Vec3[n];
            for (int i = 0; i < n; i++)
            {
                int v = vIds[i];
                orig[i] = skinMesh.Vertices[v];
                surfN[i] = vertNormals[v].Normalized();
            }

            var edgeLen = new double[n];
            double rawPerimeter = 0.0;
            for (int i = 0; i < n; i++)
            {
                edgeLen[i] = (orig[(i + 1) % n] - orig[i]).Length;
                rawPerimeter += edgeLen[i];
            }
            if (rawPerimeter <= 1e-12) continue;

            double avgEdge = rawPerimeter / n;
            var isCorner = DetectCorners(orig, edgeLen, rawPerimeter, avgEdge, cornerAngleDeg, scaleFactor);
            var smoothed = ApplyTangentialTaubinSmoothing(orig, surfN, isCorner, avgEdge);

            double fairedPerimeter = 0.0;
            for (int i = 0; i < n; i++)
                fairedPerimeter += (smoothed[(i + 1) % n] - smoothed[i]).Length;

            fairedLoops.Add(new FairedBoundaryLoop(smoothed, isCorner, fairedPerimeter));
        }

        // Sort deterministically by descending perimeter
        fairedLoops.Sort((a, b) =>
        {
            int cmp = b.PerimeterMm.CompareTo(a.PerimeterMm);
            if (cmp != 0) return cmp;
            var pa = a.Points[0];
            var pb = b.Points[0];
            cmp = pa.X.CompareTo(pb.X);
            if (cmp != 0) return cmp;
            cmp = pa.Y.CompareTo(pb.Y);
            if (cmp != 0) return cmp;
            return pa.Z.CompareTo(pb.Z);
        });

        return new BoundaryLoopSet(fairedLoops);
    }

    private static int ChooseNext(int prev, int cur, List<int> outs, HashSet<DirEdgeId> consumed, Vec3[] verts)
    {
        int best = -1;
        double bestDot = double.NegativeInfinity;
        var inDir = (verts[cur] - verts[prev]).Normalized();

        for (int i = 0; i < outs.Count; i++)
        {
            int cand = outs[i];
            if (consumed.Contains(new DirEdgeId(cur, cand))) continue;
            if (outs.Count == 1) return cand;

            var outDir = (verts[cand] - verts[cur]).Normalized();
            double dot = Vec3.Dot(inDir, outDir);
            if (best < 0 || dot > bestDot + 1e-12)
            {
                bestDot = dot;
                best = cand;
            }
        }
        return best;
    }

    private static bool[] DetectCorners(
        Vec3[] pts,
        double[] edgeLen,
        double perimeter,
        double avgEdge,
        double cornerAngleDeg,
        double scaleFactor = 1.0)
    {
        int n = pts.Length;
        var isCorner = new bool[n];
        if (cornerAngleDeg >= 180.0 || n < 3)
            return isCorner;

        // Scale-relative minimum chord span keyed off overall mesh diagonal:
        // stays exactly 6.0 mm on normal scans (meshDiag >= 50 mm, keeping S13/MR2 100% bit-identical)
        // while scaling proportionally on small-scale meshes (< 50 mm diagonal).
        double minChordMm = 6.0 * scaleFactor;
        double spanMm = Math.Max(avgEdge * 2.5, minChordMm);
        double effSpan = Math.Min(spanMm, perimeter * 0.20);
        if (effSpan <= 1e-9)
            return isCorner;

        var turnDeg = new double[n];
        for (int i = 0; i < n; i++)
        {
            var pPrev = WalkBackward(pts, edgeLen, i, effSpan);
            var pNext = WalkForward(pts, edgeLen, i, effSpan);
            var vIn = (pts[i] - pPrev).Normalized();
            var vOut = (pNext - pts[i]).Normalized();
            if (vIn.Length < 0.5 || vOut.Length < 0.5)
            {
                turnDeg[i] = 0.0;
                continue;
            }
            double dot = Math.Clamp(Vec3.Dot(vIn, vOut), -1.0, 1.0);
            turnDeg[i] = Math.Acos(dot) * (180.0 / Math.PI);
        }

        // Collect local peaks within the chord window +/-effSpan
        var candidates = new List<int>();
        double minProminence = Math.Max(5.0, 0.25 * cornerAngleDeg);

        for (int i = 0; i < n; i++)
        {
            double ang = turnDeg[i];
            if (ang < cornerAngleDeg) continue;

            double maxInWin = ang;
            double minInWin = ang;
            int winNeighbors = 0;

            // Walk forward within effSpan
            double dist = 0.0;
            int idx = i;
            for (int step = 0; step < n - 1; step++)
            {
                dist += edgeLen[idx];
                if (dist > effSpan) break;
                idx = (idx + 1) % n;
                winNeighbors++;
                if (turnDeg[idx] > maxInWin) maxInWin = turnDeg[idx];
                if (turnDeg[idx] < minInWin) minInWin = turnDeg[idx];
            }

            // Walk backward within effSpan
            dist = 0.0;
            idx = i;
            for (int step = 0; step < n - 1; step++)
            {
                int prevIdx = (idx - 1 + n) % n;
                dist += edgeLen[prevIdx];
                if (dist > effSpan) break;
                idx = prevIdx;
                winNeighbors++;
                if (turnDeg[idx] > maxInWin) maxInWin = turnDeg[idx];
                if (turnDeg[idx] < minInWin) minInWin = turnDeg[idx];
            }

            if (ang + 1e-6 < maxInWin) continue;

            // Reject uniform-curvature smooth circles where every vertex in the window has the same turn angle
            if (n > 6 && winNeighbors > 0 && (ang - minInWin) < minProminence)
                continue;

            candidates.Add(i);
        }

        // Deterministic greedy non-maximum suppression within arc distance effSpan
        candidates.Sort((a, b) =>
        {
            int cmp = turnDeg[b].CompareTo(turnDeg[a]);
            return cmp != 0 ? cmp : a.CompareTo(b);
        });

        foreach (int cand in candidates)
        {
            if (HasAcceptedCornerWithin(isCorner, edgeLen, cand, effSpan))
                continue;
            isCorner[cand] = true;
        }

        return isCorner;
    }

    private static bool HasAcceptedCornerWithin(bool[] isCorner, double[] edgeLen, int start, double radius)
    {
        int n = isCorner.Length;

        double dist = 0.0;
        int idx = start;
        for (int step = 0; step < n - 1; step++)
        {
            dist += edgeLen[idx];
            if (dist >= radius) break;
            idx = (idx + 1) % n;
            if (isCorner[idx]) return true;
        }

        dist = 0.0;
        idx = start;
        for (int step = 0; step < n - 1; step++)
        {
            int prevIdx = (idx - 1 + n) % n;
            dist += edgeLen[prevIdx];
            if (dist >= radius) break;
            idx = prevIdx;
            if (isCorner[idx]) return true;
        }

        return false;
    }

    private static Vec3 WalkForward(Vec3[] pts, double[] edgeLen, int start, double targetDist)
    {
        int n = pts.Length;
        double acc = 0.0;
        int cur = start;
        for (int step = 0; step < n; step++)
        {
            int next = (cur + 1) % n;
            double len = edgeLen[cur];
            if (acc + len >= targetDist && len > 1e-12)
            {
                double t = (targetDist - acc) / len;
                return pts[cur] + (pts[next] - pts[cur]) * t;
            }
            acc += len;
            cur = next;
        }
        return pts[(start + 1) % n];
    }

    private static Vec3 WalkBackward(Vec3[] pts, double[] edgeLen, int start, double targetDist)
    {
        int n = pts.Length;
        double acc = 0.0;
        int cur = start;
        for (int step = 0; step < n; step++)
        {
            int prev = (cur - 1 + n) % n;
            double len = edgeLen[prev];
            if (acc + len >= targetDist && len > 1e-12)
            {
                double t = (targetDist - acc) / len;
                return pts[cur] + (pts[prev] - pts[cur]) * t;
            }
            acc += len;
            cur = prev;
        }
        return pts[(start - 1 + n) % n];
    }

    private static Vec3[] ApplyTangentialTaubinSmoothing(
        Vec3[] orig,
        Vec3[] surfNormals,
        bool[] isCorner,
        double avgEdge)
    {
        int n = orig.Length;
        var pts = (Vec3[])orig.Clone();
        var tmp = new Vec3[n];

        const int passes = 6;
        const double lambda = 0.45;
        const double mu = -0.47;
        double maxDisp = 0.35 * avgEdge;

        for (int pass = 0; pass < passes; pass++)
        {
            // Shrink step (lambda)
            for (int i = 0; i < n; i++)
            {
                if (isCorner[i])
                {
                    tmp[i] = orig[i];
                    continue;
                }
                var lap = (pts[(i - 1 + n) % n] + pts[(i + 1) % n]) * 0.5 - pts[i];
                var sn = surfNormals[i];
                if (sn.Length >= 0.5)
                    lap -= sn * Vec3.Dot(lap, sn);
                tmp[i] = pts[i] + lap * lambda;
            }

            // Inflate step (mu) + displacement clamp within 0.35 * avgEdge of original polyline vertex
            for (int i = 0; i < n; i++)
            {
                if (isCorner[i])
                {
                    pts[i] = orig[i];
                    continue;
                }
                var lap = (tmp[(i - 1 + n) % n] + tmp[(i + 1) % n]) * 0.5 - tmp[i];
                var sn = surfNormals[i];
                if (sn.Length >= 0.5)
                    lap -= sn * Vec3.Dot(lap, sn);
                var cand = tmp[i] + lap * mu;

                var diff = cand - orig[i];
                double dLen = diff.Length;
                if (dLen > maxDisp && dLen > 1e-15)
                    cand = orig[i] + diff * (maxDisp / dLen);

                pts[i] = cand;
            }
        }

        return pts;
    }
}
