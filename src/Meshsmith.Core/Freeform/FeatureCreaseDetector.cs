using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Spatial segment graph of hysteresis-extracted triangle-mesh feature ridges.
/// Provides fast point-to-ridge projection queries for seeding quad-cage styling creases.
/// </summary>
public sealed class FeatureRidgeGraph
{
    private readonly struct CellKey : IEquatable<CellKey>
    {
        public readonly int X, Y, Z;
        public CellKey(int x, int y, int z) { X = x; Y = y; Z = z; }
        public bool Equals(CellKey other) => X == other.X && Y == other.Y && Z == other.Z;
        public override bool Equals(object? obj) => obj is CellKey o && Equals(o);
        public override int GetHashCode() => unchecked((X * 73856093) ^ (Y * 19349663) ^ (Z * 83492791));
    }

    internal static readonly FeatureRidgeGraph Empty = new([], [], []);

    private readonly Vec3[] _a;
    private readonly Vec3[] _b;
    private readonly Vec3[] _dir;
    private readonly Vec3 _min;
    private readonly Vec3 _max;
    private readonly double _cell;
    private readonly Dictionary<CellKey, List<int>> _cells;
    private readonly List<int> _overflowSegs;

    /// <summary>Number of ridge segments retained after hysteresis growth and minimum chain-length filtering.</summary>
    public int SegmentCount => _a.Length;

    internal FeatureRidgeGraph(Vec3[] a, Vec3[] b, Vec3[] dir)
    {
        _a = a;
        _b = b;
        _dir = dir;
        _cells = new Dictionary<CellKey, List<int>>();
        _overflowSegs = new List<int>();

        if (a.Length == 0)
        {
            _min = Vec3.Zero;
            _max = Vec3.Zero;
            _cell = 1.0;
            return;
        }

        var mn = new Vec3(double.MaxValue, double.MaxValue, double.MaxValue);
        var mx = new Vec3(double.MinValue, double.MinValue, double.MinValue);
        double lenSum = 0.0;
        for (int i = 0; i < a.Length; i++)
        {
            var pa = a[i];
            var pb = b[i];
            mn = new Vec3(Math.Min(mn.X, Math.Min(pa.X, pb.X)),
                          Math.Min(mn.Y, Math.Min(pa.Y, pb.Y)),
                          Math.Min(mn.Z, Math.Min(pa.Z, pb.Z)));
            mx = new Vec3(Math.Max(mx.X, Math.Max(pa.X, pb.X)),
                          Math.Max(mx.Y, Math.Max(pa.Y, pb.Y)),
                          Math.Max(mx.Z, Math.Max(pa.Z, pb.Z)));
            lenSum += (pb - pa).Length;
        }

        _min = mn;
        _max = mx;
        var span = mx - mn;
        double maxDim = Math.Max(span.X, Math.Max(span.Y, span.Z));
        double avgLen = lenSum / a.Length;
        _cell = Math.Max(Math.Max(avgLen * 2.0, maxDim / 128.0), 1e-4);

        for (int i = 0; i < a.Length; i++)
        {
            var pa = a[i];
            var pb = b[i];
            int x0 = CellCoord(Math.Min(pa.X, pb.X), _min.X, _cell);
            int y0 = CellCoord(Math.Min(pa.Y, pb.Y), _min.Y, _cell);
            int z0 = CellCoord(Math.Min(pa.Z, pb.Z), _min.Z, _cell);
            int x1 = CellCoord(Math.Max(pa.X, pb.X), _min.X, _cell);
            int y1 = CellCoord(Math.Max(pa.Y, pb.Y), _min.Y, _cell);
            int z1 = CellCoord(Math.Max(pa.Z, pb.Z), _min.Z, _cell);

            long spanCells = (long)(x1 - x0 + 1) * (y1 - y0 + 1) * (z1 - z0 + 1);
            if (spanCells > 64)
            {
                _overflowSegs.Add(i);
                continue;
            }

            for (int z = z0; z <= z1; z++)
            for (int y = y0; y <= y1; y++)
            for (int x = x0; x <= x1; x++)
            {
                var key = new CellKey(x, y, z);
                if (!_cells.TryGetValue(key, out var list))
                    _cells[key] = list = new List<int>(4);
                list.Add(i);
            }
        }
    }

    /// <summary>
    /// Projects <paramref name="p"/> onto the nearest ridge segment within <paramref name="maxRadius"/>.
    /// Returns false when no ridge segment lies within <paramref name="maxRadius"/>.
    /// </summary>
    public bool TryProjectToRidge(Vec3 p, double maxRadius, out Vec3 ridgePoint, out Vec3 ridgeDir)
    {
        ridgePoint = Vec3.Zero;
        ridgeDir = Vec3.Zero;

        if (_a.Length == 0 || maxRadius < 0.0 || !p.IsFinite)
            return false;

        if (p.X < _min.X - maxRadius || p.X > _max.X + maxRadius ||
            p.Y < _min.Y - maxRadius || p.Y > _max.Y + maxRadius ||
            p.Z < _min.Z - maxRadius || p.Z > _max.Z + maxRadius)
            return false;

        double maxR2 = maxRadius * maxRadius;
        double bestD2 = double.PositiveInfinity;
        int bestIdx = -1;
        Vec3 bestPt = Vec3.Zero;

        int x0 = CellCoord(p.X - maxRadius, _min.X, _cell);
        int y0 = CellCoord(p.Y - maxRadius, _min.Y, _cell);
        int z0 = CellCoord(p.Z - maxRadius, _min.Z, _cell);
        int x1 = CellCoord(p.X + maxRadius, _min.X, _cell);
        int y1 = CellCoord(p.Y + maxRadius, _min.Y, _cell);
        int z1 = CellCoord(p.Z + maxRadius, _min.Z, _cell);

        long cellVolume = (long)(x1 - x0 + 1) * (y1 - y0 + 1) * (z1 - z0 + 1);
        if (cellVolume > _a.Length)
        {
            for (int i = 0; i < _a.Length; i++)
                TestSegment(i, p, maxR2, ref bestD2, ref bestIdx, ref bestPt);
        }
        else
        {
            for (int z = z0; z <= z1; z++)
            for (int y = y0; y <= y1; y++)
            for (int x = x0; x <= x1; x++)
            {
                if (!_cells.TryGetValue(new CellKey(x, y, z), out var bucket)) continue;
                for (int bi = 0; bi < bucket.Count; bi++)
                    TestSegment(bucket[bi], p, maxR2, ref bestD2, ref bestIdx, ref bestPt);
            }

            for (int oi = 0; oi < _overflowSegs.Count; oi++)
                TestSegment(_overflowSegs[oi], p, maxR2, ref bestD2, ref bestIdx, ref bestPt);
        }

        if (bestIdx < 0)
            return false;

        ridgePoint = bestPt;
        ridgeDir = _dir[bestIdx];
        return true;
    }

    private void TestSegment(int idx, Vec3 p, double maxR2, ref double bestD2, ref int bestIdx, ref Vec3 bestPt)
    {
        var a = _a[idx];
        var ab = _b[idx] - a;
        double ab2 = Vec3.Dot(ab, ab);
        double t = ab2 > 1e-18 ? Math.Clamp(Vec3.Dot(p - a, ab) / ab2, 0.0, 1.0) : 0.0;
        var proj = a + ab * t;
        var diff = p - proj;
        double d2 = Vec3.Dot(diff, diff);
        if (d2 <= maxR2 && (d2 < bestD2 || (d2 == bestD2 && (bestIdx < 0 || idx < bestIdx))))
        {
            bestD2 = d2;
            bestIdx = idx;
            bestPt = proj;
        }
    }

    private static int CellCoord(double v, double origin, double cell) =>
        (int)Math.Floor((v - origin) / cell);
}

/// <summary>
/// Hysteresis feature-ridge chain extractor for triangle scans and quad control cages.
/// Captures continuous automotive/industrial character lines without fragmenting into isolated crease darts.
/// </summary>
public static class FeatureCreaseDetector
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

    private readonly struct CandidateEdge
    {
        public readonly int U, V;
        public readonly double NormalDot;
        public readonly double Length;
        public readonly Vec3 Dir; // Unit vector U -> V
        public readonly bool IsHighSeed;
        public readonly bool EligibleForLowGrowth;

        public CandidateEdge(int u, int v, double normalDot, double length, Vec3 dir, bool isHighSeed, bool eligibleForLowGrowth)
        {
            U = u;
            V = v;
            NormalDot = normalDot;
            Length = length;
            Dir = dir;
            IsHighSeed = isHighSeed;
            EligibleForLowGrowth = eligibleForLowGrowth;
        }
    }

    /// <summary>
    /// Extracts continuous feature-ridge chains from a triangle mesh using dual-threshold hysteresis:
    /// seeds manifold interior edges with dihedral &gt;= <paramref name="highAngleDeg"/>, extends chains along
    /// best-aligned adjacent edges &gt;= <paramref name="lowAngleDeg"/> (turn angle &lt;= 50°), and retains
    /// connected components with total arc length &gt;= <paramref name="minChainLengthMm"/>.
    /// </summary>
    public static FeatureRidgeGraph ExtractFromTriangleMesh(
        MeshData mesh,
        double highAngleDeg = 36.0,
        double lowAngleDeg = 22.0,
        double minChainLengthMm = 15.0)
    {
        if (mesh.TriangleCount == 0 || mesh.Vertices.Length == 0)
            return FeatureRidgeGraph.Empty;
        if (highAngleDeg <= 0.0 || highAngleDeg >= 180.0)
            return FeatureRidgeGraph.Empty;

        lowAngleDeg = Math.Clamp(lowAngleDeg, 0.0, highAngleDeg);
        double cosHigh = Math.Cos(highAngleDeg * Math.PI / 180.0);
        double cosLow = Math.Cos(lowAngleDeg * Math.PI / 180.0);
        double cosTurnMax = Math.Cos(50.0 * Math.PI / 180.0);

        int nTris = mesh.TriangleCount;
        var normals = new Vec3[nTris];
        var edgeTris = new Dictionary<EdgeId, (int T0, int T1)>(Math.Min(nTris * 2, 4_000_000));

        for (int t = 0; t < nTris; t++)
        {
            int a = mesh.Indices[t * 3];
            int b = mesh.Indices[t * 3 + 1];
            int c = mesh.Indices[t * 3 + 2];
            var cross = Vec3.Cross(mesh.Vertices[b] - mesh.Vertices[a], mesh.Vertices[c] - mesh.Vertices[a]);
            double len = cross.Length;
            normals[t] = len > 1e-12 ? cross / len : Vec3.Zero;

            RegisterEdge(a, b, t);
            RegisterEdge(b, c, t);
            RegisterEdge(c, a, t);
        }

        void RegisterEdge(int u, int v, int t)
        {
            if (u == v) return;
            var key = new EdgeId(u, v);
            if (!edgeTris.TryGetValue(key, out var pair))
                edgeTris[key] = (t, -1);
            else if (pair.T1 == -1)
                edgeTris[key] = (pair.T0, t);
            else if (pair.T1 >= 0)
                edgeTris[key] = (pair.T0, -2); // non-manifold (> 2 incident tris)
        }

        var cands = new List<CandidateEdge>();
        foreach (var (edge, pair) in edgeTris)
        {
            if (pair.T1 < 0) continue; // boundary (-1) or non-manifold (-2)
            var n0 = normals[pair.T0];
            var n1 = normals[pair.T1];
            if (n0.Length < 0.5 || n1.Length < 0.5) continue;

            double dot = Math.Clamp(Vec3.Dot(n0, n1), -1.0, 1.0);
            if (dot > cosLow) continue;

            var delta = mesh.Vertices[edge.V] - mesh.Vertices[edge.U];
            double len = delta.Length;
            if (len <= 1e-9) continue;

            cands.Add(new CandidateEdge(
                edge.U, edge.V, dot, len, delta / len,
                isHighSeed: dot <= cosHigh,
                eligibleForLowGrowth: true));
        }

        if (cands.Count == 0)
            return FeatureRidgeGraph.Empty;

        // Deterministic ordering by canonical vertex pair
        cands.Sort((a, b) => a.U != b.U ? a.U.CompareTo(b.U) : a.V.CompareTo(b.V));

        var vertToEdges = new Dictionary<int, List<int>>(cands.Count);
        for (int i = 0; i < cands.Count; i++)
        {
            AddVertEdge(vertToEdges, cands[i].U, i);
            AddVertEdge(vertToEdges, cands[i].V, i);
        }

        var active = GrowHysteresisChains(cands, vertToEdges, cosTurnMax);

        // Keep connected active ridge components whose total arc length >= minChainLengthMm
        var activeVertEdges = new Dictionary<int, List<int>>();
        int activeCount = 0;
        for (int i = 0; i < cands.Count; i++)
        {
            if (!active[i]) continue;
            activeCount++;
            AddVertEdge(activeVertEdges, cands[i].U, i);
            AddVertEdge(activeVertEdges, cands[i].V, i);
        }

        if (activeCount == 0)
            return FeatureRidgeGraph.Empty;

        var visited = new bool[cands.Count];
        var keptIndices = new List<int>(activeCount);
        var queue = new Queue<int>();
        var comp = new List<int>();

        for (int i = 0; i < cands.Count; i++)
        {
            if (!active[i] || visited[i]) continue;
            comp.Clear();
            visited[i] = true;
            queue.Enqueue(i);
            double arcLen = 0.0;

            while (queue.Count > 0)
            {
                int ei = queue.Dequeue();
                comp.Add(ei);
                arcLen += cands[ei].Length;

                int u = cands[ei].U, v = cands[ei].V;
                if (activeVertEdges.TryGetValue(u, out var lu))
                {
                    foreach (int nb in lu)
                        if (!visited[nb]) { visited[nb] = true; queue.Enqueue(nb); }
                }
                if (activeVertEdges.TryGetValue(v, out var lv))
                {
                    foreach (int nb in lv)
                        if (!visited[nb]) { visited[nb] = true; queue.Enqueue(nb); }
                }
            }

            if (arcLen >= minChainLengthMm)
                keptIndices.AddRange(comp);
        }

        if (keptIndices.Count == 0)
            return FeatureRidgeGraph.Empty;

        keptIndices.Sort();
        var segA = new Vec3[keptIndices.Count];
        var segB = new Vec3[keptIndices.Count];
        var segDir = new Vec3[keptIndices.Count];
        for (int i = 0; i < keptIndices.Count; i++)
        {
            var e = cands[keptIndices[i]];
            segA[i] = mesh.Vertices[e.U];
            segB[i] = mesh.Vertices[e.V];
            segDir[i] = e.Dir;
        }

        return new FeatureRidgeGraph(segA, segB, segDir);
    }

    /// <summary>
    /// Detects styling crease edges on a quad mesh via hysteresis combining quad dihedral angles
    /// and optional triangle-mesh feature-ridge projection, then iteratively prunes isolated
    /// 1-edge dangling interior darts.
    /// </summary>
    public static HashSet<(int, int)> DetectQuadCreases(
        QuadMesh qm,
        FeatureRidgeGraph? triRidges,
        double quadHighDeg = 38.0,
        double quadLowDeg = 25.0,
        int minInteriorChainEdges = 2)
    {
        var result = new HashSet<(int, int)>();
        if (qm.Quads.Length == 0 || quadHighDeg <= 0.0 || quadHighDeg >= 180.0)
            return result;

        quadLowDeg = Math.Clamp(quadLowDeg, 0.0, quadHighDeg);
        double cosHigh = Math.Cos(quadHighDeg * Math.PI / 180.0);
        double cosLow = Math.Cos(quadLowDeg * Math.PI / 180.0);
        double cosRidgeMin = Math.Cos(Math.Clamp(quadLowDeg, 20.0, 52.0) * Math.PI / 180.0);
        double cosTurnMax = Math.Cos(32.0 * Math.PI / 180.0);
        bool hasRidges = triRidges is not null && triRidges.SegmentCount > 0;

        var quadNormals = new Vec3[qm.Quads.Length];
        for (int qi = 0; qi < qm.Quads.Length; qi++)
            quadNormals[qi] = qm.QuadNormal(qi);

        var cands = new List<CandidateEdge>();
        for (int qi = 0; qi < qm.Quads.Length; qi++)
        {
            var n0 = quadNormals[qi];
            if (n0.Length < 0.5) continue;
            var q = qm.Quads[qi];

            for (int e = 0; e < 4; e++)
            {
                if (!qm.TryGetTwin(qi, e, out int twin, out _)) continue;
                if (twin <= qi) continue;

                var n1 = quadNormals[twin];
                if (n1.Length < 0.5) continue;

                double dot = Math.Clamp(Vec3.Dot(n0, n1), -1.0, 1.0);
                int a = q[e], b = q[(e + 1) & 3];
                var (u, v) = QuadMesh.EdgeKey(a, b);
                var pu = qm.Vertices[u];
                var pv = qm.Vertices[v];
                var delta = pv - pu;
                double edgeLen = delta.Length;
                if (edgeLen <= 1e-9) continue;
                var edgeDir = delta / edgeLen;

                bool isHighSeed = dot <= cosHigh;
                if (!isHighSeed && hasRidges && dot <= cosRidgeMin)
                {
                    double radius = 0.38 * edgeLen;
                    if (triRidges!.TryProjectToRidge(pu, radius, out _, out var dirU) &&
                        triRidges.TryProjectToRidge(pv, radius, out _, out var dirV))
                    {
                        double alignU = Math.Abs(Vec3.Dot(edgeDir, dirU));
                        double alignV = Math.Abs(Vec3.Dot(edgeDir, dirV));
                        bool aligned = alignU >= 0.80 && alignV >= 0.80;
                        if (!aligned && Math.Max(alignU, alignV) >= 0.80)
                        {
                            var mid = (pu + pv) * 0.5;
                            if (triRidges.TryProjectToRidge(mid, radius, out _, out var dirMid) &&
                                Math.Abs(Vec3.Dot(edgeDir, dirMid)) >= 0.80)
                            {
                                aligned = true;
                            }
                        }

                        if (aligned)
                            isHighSeed = true;
                    }
                }

                bool eligibleLow = dot <= cosLow;
                if (!isHighSeed && !eligibleLow) continue;

                cands.Add(new CandidateEdge(u, v, dot, edgeLen, edgeDir, isHighSeed, eligibleLow));
            }
        }

        if (cands.Count == 0)
            return result;

        cands.Sort((a, b) => a.U != b.U ? a.U.CompareTo(b.U) : a.V.CompareTo(b.V));

        var vertToEdges = new Dictionary<int, List<int>>(cands.Count);
        for (int i = 0; i < cands.Count; i++)
        {
            AddVertEdge(vertToEdges, cands[i].U, i);
            AddVertEdge(vertToEdges, cands[i].V, i);
        }

        var active = GrowHysteresisChains(cands, vertToEdges, cosTurnMax);

        // Prune any interior-only connected crease component with < 2 edges (isolated 1-edge darts)
        // so diagonal stair-stepped zig-zags on rounded lips never form.
        var activeVertEdges = new Dictionary<int, List<int>>(cands.Count);
        for (int i = 0; i < cands.Count; i++)
        {
            if (!active[i]) continue;
            AddVertEdge(activeVertEdges, cands[i].U, i);
            AddVertEdge(activeVertEdges, cands[i].V, i);
        }

        var visited = new bool[cands.Count];
        var queue = new Queue<int>();
        var comp = new List<int>();
        for (int i = 0; i < cands.Count; i++)
        {
            if (!active[i] || visited[i]) continue;
            comp.Clear();
            bool touchesBoundary = false;
            visited[i] = true;
            queue.Enqueue(i);

            while (queue.Count > 0)
            {
                int ei = queue.Dequeue();
                comp.Add(ei);
                int u = cands[ei].U, v = cands[ei].V;
                if (qm.IsBoundaryVertex[u] || qm.IsBoundaryVertex[v])
                    touchesBoundary = true;

                if (activeVertEdges.TryGetValue(u, out var lu))
                {
                    foreach (int nb in lu)
                        if (!visited[nb]) { visited[nb] = true; queue.Enqueue(nb); }
                }
                if (activeVertEdges.TryGetValue(v, out var lv))
                {
                    foreach (int nb in lv)
                        if (!visited[nb]) { visited[nb] = true; queue.Enqueue(nb); }
                }
            }

            if (!touchesBoundary && comp.Count < minInteriorChainEdges)
            {
                foreach (int ei in comp) active[ei] = false;
            }
        }

        for (int i = 0; i < cands.Count; i++)
        {
            if (active[i])
                result.Add((cands[i].U, cands[i].V));
        }

        return result;
    }

    private static bool[] GrowHysteresisChains(
        List<CandidateEdge> cands,
        Dictionary<int, List<int>> vertToEdges,
        double cosTurnMax)
    {
        var active = new bool[cands.Count];
        var queue = new Queue<(int EdgeIdx, int From, int To)>();

        for (int i = 0; i < cands.Count; i++)
        {
            if (!cands[i].IsHighSeed) continue;
            active[i] = true;
            queue.Enqueue((i, cands[i].U, cands[i].V));
            queue.Enqueue((i, cands[i].V, cands[i].U));
        }

        while (queue.Count > 0)
        {
            var (ei, from, to) = queue.Dequeue();
            var ce = cands[ei];
            var dirIn = from == ce.U ? ce.Dir : -ce.Dir;

            if (!vertToEdges.TryGetValue(to, out var incident)) continue;

            int bestNb = -1;
            double bestAlign = cosTurnMax;
            double bestNormalDot = double.PositiveInfinity;

            for (int k = 0; k < incident.Count; k++)
            {
                int nb = incident[k];
                if (nb == ei) continue;
                var nce = cands[nb];
                if (!nce.EligibleForLowGrowth && !active[nb]) continue;

                var dirOut = nce.U == to ? nce.Dir : -nce.Dir;
                double align = Vec3.Dot(dirIn, dirOut);
                if (align < cosTurnMax) continue;

                if (bestNb < 0 ||
                    align > bestAlign + 1e-12 ||
                    (Math.Abs(align - bestAlign) <= 1e-12 &&
                     (nce.NormalDot < bestNormalDot - 1e-12 ||
                      (Math.Abs(nce.NormalDot - bestNormalDot) <= 1e-12 && nb < bestNb))))
                {
                    bestNb = nb;
                    bestAlign = align;
                    bestNormalDot = nce.NormalDot;
                }
            }

            if (bestNb >= 0 && !active[bestNb])
            {
                active[bestNb] = true;
                var nextEdge = cands[bestNb];
                int nextTo = nextEdge.U == to ? nextEdge.V : nextEdge.U;
                queue.Enqueue((bestNb, to, nextTo));
            }
        }

        return active;
    }

    private static void AddVertEdge(Dictionary<int, List<int>> map, int v, int edgeIdx)
    {
        if (!map.TryGetValue(v, out var list))
            map[v] = list = new List<int>(2);
        list.Add(edgeIdx);
    }
}
