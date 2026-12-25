using System.Numerics;
using Meshsmith.Core.Geometry;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Lightweight uniform 3D AABB cell grid over quad meshes (or arbitrary item AABBs) backed by
/// compact CSR cell arrays and an exact overflow list for oversized quads. Provides O(N) pairwise
/// AABB overlap enumeration, O(1)-amortized AABB queries, and 3D Amanatides-Woo DDA raycasting
/// with exact parity against brute-force traversal.
/// </summary>
public sealed class SpatialQuadGrid
{
    private const int MaxCellsPerItem = 256;
    private const int MaxTotalCells = 262_144;

    private readonly (Vec3 Min, Vec3 Max)[] _boxes;
    private readonly Vec3 _min;
    private readonly Vec3 _globalMin;
    private readonly Vec3 _globalMax;
    private readonly double _cell;
    private readonly double _invCell;
    private readonly double _pad;
    private readonly int _nx, _ny, _nz;
    private readonly int[] _cellStarts;
    private readonly int[] _cellItems;
    private readonly int[] _overflowItems;
    private readonly bool[] _isOverflow;

    public int Count => _boxes.Length;

    public SpatialQuadGrid(QuadMesh mesh, int maxDimCells = 64)
        : this(ComputeQuadBoxes(mesh), maxDimCells)
    {
    }

    public SpatialQuadGrid(ReadOnlySpan<(Vec3 Min, Vec3 Max)> boxes, int maxDimCells = 64)
    {
        int n = boxes.Length;
        _boxes = new (Vec3 Min, Vec3 Max)[n];
        _isOverflow = new bool[n];

        if (n == 0)
        {
            _min = _globalMin = _globalMax = Vec3.Zero;
            _cell = _invCell = 1.0;
            _pad = 1e-6;
            _nx = _ny = _nz = 1;
            _cellStarts = [0, 0];
            _cellItems = [];
            _overflowItems = [];
            return;
        }

        double gMinX = double.PositiveInfinity, gMinY = double.PositiveInfinity, gMinZ = double.PositiveInfinity;
        double gMaxX = double.NegativeInfinity, gMaxY = double.NegativeInfinity, gMaxZ = double.NegativeInfinity;
        double diagSum = 0.0;

        for (int i = 0; i < n; i++)
        {
            var b = boxes[i];
            _boxes[i] = b;
            if (b.Min.X < gMinX) gMinX = b.Min.X;
            if (b.Min.Y < gMinY) gMinY = b.Min.Y;
            if (b.Min.Z < gMinZ) gMinZ = b.Min.Z;
            if (b.Max.X > gMaxX) gMaxX = b.Max.X;
            if (b.Max.Y > gMaxY) gMaxY = b.Max.Y;
            if (b.Max.Z > gMaxZ) gMaxZ = b.Max.Z;
            diagSum += (b.Max - b.Min).Length;
        }

        _globalMin = new Vec3(gMinX, gMinY, gMinZ);
        _globalMax = new Vec3(gMaxX, gMaxY, gMaxZ);
        _min = _globalMin;

        var size = _globalMax - _globalMin;
        double maxExtent = Math.Max(size.X, Math.Max(size.Y, size.Z));
        double minCellFromMaxDim = Math.Max(maxExtent / Math.Max(4, maxDimCells), 1e-6);
        double avgDiag = diagSum / n;
        _cell = Math.Max(avgDiag * 1.5, minCellFromMaxDim);
        if (_cell <= 1e-9 || !double.IsFinite(_cell)) _cell = 1.0;

        _nx = Math.Max(1, (int)Math.Ceiling(size.X / _cell) + 1);
        _ny = Math.Max(1, (int)Math.Ceiling(size.Y / _cell) + 1);
        _nz = Math.Max(1, (int)Math.Ceiling(size.Z / _cell) + 1);

        long totalCellsLong = (long)_nx * _ny * _nz;
        if (totalCellsLong > MaxTotalCells)
        {
            double scale = Math.Cbrt((double)totalCellsLong / (MaxTotalCells * 0.5));
            _cell *= scale;
            _nx = Math.Max(1, (int)Math.Ceiling(size.X / _cell) + 1);
            _ny = Math.Max(1, (int)Math.Ceiling(size.Y / _cell) + 1);
            _nz = Math.Max(1, (int)Math.Ceiling(size.Z / _cell) + 1);
        }

        _invCell = 1.0 / _cell;
        _pad = Math.Max(_cell * 1e-6, 1e-9);

        int totalCells = _nx * _ny * _nz;
        var counts = new int[totalCells];
        var overflow = new List<int>();

        for (int i = 0; i < n; i++)
        {
            var b = _boxes[i];
            GetCellRange(b.Min, b.Max, out int x0, out int y0, out int z0, out int x1, out int y1, out int z1);
            long spanCells = (long)(x1 - x0 + 1) * (y1 - y0 + 1) * (z1 - z0 + 1);
            if (spanCells > MaxCellsPerItem)
            {
                _isOverflow[i] = true;
                overflow.Add(i);
                continue;
            }

            for (int z = z0; z <= z1; z++)
            for (int y = y0; y <= y1; y++)
            {
                int row = (z * _ny + y) * _nx;
                for (int x = x0; x <= x1; x++)
                    counts[row + x]++;
            }
        }

        _overflowItems = overflow.ToArray();
        _cellStarts = new int[totalCells + 1];
        for (int c = 0; c < totalCells; c++)
            _cellStarts[c + 1] = _cellStarts[c] + counts[c];

        _cellItems = new int[_cellStarts[totalCells]];
        var write = (int[])_cellStarts.Clone();

        for (int i = 0; i < n; i++)
        {
            if (_isOverflow[i]) continue;
            var b = _boxes[i];
            GetCellRange(b.Min, b.Max, out int x0, out int y0, out int z0, out int x1, out int y1, out int z1);
            for (int z = z0; z <= z1; z++)
            for (int y = y0; y <= y1; y++)
            {
                int row = (z * _ny + y) * _nx;
                for (int x = x0; x <= x1; x++)
                    _cellItems[write[row + x]++] = i;
            }
        }
    }

    private static (Vec3 Min, Vec3 Max)[] ComputeQuadBoxes(QuadMesh mesh)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        int nq = mesh.Quads.Length;
        var boxes = new (Vec3 Min, Vec3 Max)[nq];
        var verts = mesh.Vertices;

        for (int qi = 0; qi < nq; qi++)
        {
            var q = mesh.Quads[qi];
            var p0 = verts[q[0]];
            var p1 = verts[q[1]];
            var p2 = verts[q[2]];
            var p3 = verts[q[3]];
            boxes[qi] = (
                new Vec3(
                    Math.Min(Math.Min(p0.X, p1.X), Math.Min(p2.X, p3.X)),
                    Math.Min(Math.Min(p0.Y, p1.Y), Math.Min(p2.Y, p3.Y)),
                    Math.Min(Math.Min(p0.Z, p1.Z), Math.Min(p2.Z, p3.Z))),
                new Vec3(
                    Math.Max(Math.Max(p0.X, p1.X), Math.Max(p2.X, p3.X)),
                    Math.Max(Math.Max(p0.Y, p1.Y), Math.Max(p2.Y, p3.Y)),
                    Math.Max(Math.Max(p0.Z, p1.Z), Math.Max(p2.Z, p3.Z))));
        }

        return boxes;
    }

    public (Vec3 Min, Vec3 Max) GetBox(int index) => _boxes[index];

    public int[] CreateStampBuffer() => new int[_boxes.Length];

    private void GetCellRange(Vec3 min, Vec3 max, out int x0, out int y0, out int z0, out int x1, out int y1, out int z1)
    {
        x0 = Math.Clamp((int)Math.Floor((min.X - _pad - _min.X) * _invCell), 0, _nx - 1);
        y0 = Math.Clamp((int)Math.Floor((min.Y - _pad - _min.Y) * _invCell), 0, _ny - 1);
        z0 = Math.Clamp((int)Math.Floor((min.Z - _pad - _min.Z) * _invCell), 0, _nz - 1);
        x1 = Math.Clamp((int)Math.Floor((max.X + _pad - _min.X) * _invCell), 0, _nx - 1);
        y1 = Math.Clamp((int)Math.Floor((max.Y + _pad - _min.Y) * _invCell), 0, _ny - 1);
        z1 = Math.Clamp((int)Math.Floor((max.Z + _pad - _min.Z) * _invCell), 0, _nz - 1);
    }

    private static bool BoxesOverlap(in Vec3 aMin, in Vec3 aMax, in Vec3 bMin, in Vec3 bMax) =>
        aMax.X >= bMin.X && bMax.X >= aMin.X &&
        aMax.Y >= bMin.Y && bMax.Y >= aMin.Y &&
        aMax.Z >= bMin.Z && bMax.Z >= aMin.Z;

    /// <summary>
    /// Appends every distinct item index whose AABB overlaps <c>[min, max]</c> to <paramref name="results"/>.
    /// Pass a reusable <paramref name="visitStamp"/> buffer and monotonically increasing <paramref name="stamp"/>
    /// to avoid per-query heap allocations.
    /// </summary>
    public void QueryAabb(Vec3 min, Vec3 max, List<int> results, int[]? visitStamp = null, int stamp = 1)
    {
        if (_boxes.Length == 0) return;
        if (!BoxesOverlap(min, max, _globalMin, _globalMax)) return;

        var stamps = visitStamp ?? new int[_boxes.Length];
        if (visitStamp is null) stamp = 1;

        GetCellRange(min, max, out int x0, out int y0, out int z0, out int x1, out int y1, out int z1);

        for (int z = z0; z <= z1; z++)
        for (int y = y0; y <= y1; y++)
        {
            int row = (z * _ny + y) * _nx;
            for (int x = x0; x <= x1; x++)
            {
                int cell = row + x;
                int start = _cellStarts[cell];
                int end = _cellStarts[cell + 1];
                for (int k = start; k < end; k++)
                {
                    int idx = _cellItems[k];
                    if (stamps[idx] == stamp) continue;
                    stamps[idx] = stamp;
                    var b = _boxes[idx];
                    if (BoxesOverlap(min, max, b.Min, b.Max))
                        results.Add(idx);
                }
            }
        }

        for (int k = 0; k < _overflowItems.Length; k++)
        {
            int idx = _overflowItems[k];
            if (stamps[idx] == stamp) continue;
            stamps[idx] = stamp;
            var b = _boxes[idx];
            if (BoxesOverlap(min, max, b.Min, b.Max))
                results.Add(idx);
        }
    }

    /// <summary>
    /// Invokes <paramref name="onPair"/> once for every unique pair <c>(i, j)</c> with <c>i &lt; j</c>
    /// whose AABBs overlap. Uses stamp-array deduplication (zero <see cref="HashSet{T}"/> overhead)
    /// and honors <paramref name="cancellationToken"/>.
    /// </summary>
    public void ForEachOverlappingPair(Action<int, int> onPair, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(onPair);
        int n = _boxes.Length;
        if (n < 2) return;

        var stamps = new int[n];
        for (int i = 0; i < n; i++)
        {
            if ((i & 63) == 0) cancellationToken.ThrowIfCancellationRequested();
            var bi = _boxes[i];

            if (_isOverflow[i])
            {
                for (int j = i + 1; j < n; j++)
                {
                    var bj = _boxes[j];
                    if (BoxesOverlap(bi.Min, bi.Max, bj.Min, bj.Max))
                        onPair(i, j);
                }
                continue;
            }

            int stamp = i + 1;
            GetCellRange(bi.Min, bi.Max, out int x0, out int y0, out int z0, out int x1, out int y1, out int z1);

            for (int z = z0; z <= z1; z++)
            for (int y = y0; y <= y1; y++)
            {
                int row = (z * _ny + y) * _nx;
                for (int x = x0; x <= x1; x++)
                {
                    int cell = row + x;
                    int start = _cellStarts[cell];
                    int end = _cellStarts[cell + 1];
                    for (int k = start; k < end; k++)
                    {
                        int j = _cellItems[k];
                        if (j <= i || stamps[j] == stamp) continue;
                        stamps[j] = stamp;
                        var bj = _boxes[j];
                        if (BoxesOverlap(bi.Min, bi.Max, bj.Min, bj.Max))
                            onPair(i, j);
                    }
                }
            }

            for (int k = 0; k < _overflowItems.Length; k++)
            {
                int j = _overflowItems[k];
                if (j <= i || stamps[j] == stamp) continue;
                stamps[j] = stamp;
                var bj = _boxes[j];
                if (BoxesOverlap(bi.Min, bi.Max, bj.Min, bj.Max))
                    onPair(i, j);
            }
        }
    }

    /// <summary>
    /// Finds every intersecting pair of non-adjacent quads in <paramref name="mesh"/> (sharing no
    /// vertices), using this spatial grid for O(N) broad-phase culling and returning deterministic
    /// ascending <c>(QuadA, QuadB)</c> pairs identical to brute-force pairwise checks.
    /// </summary>
    public List<(int QuadA, int QuadB)> FindNonAdjacentQuadIntersections(
        QuadMesh mesh,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        int nq = mesh.Quads.Length;
        if (nq < 2) return [];
        if (nq != _boxes.Length)
            throw new ArgumentException("Grid item count must match quad mesh count.", nameof(mesh));

        var fBoxes = new FloatAabb[nq];
        var shrunkTris = new Tri3f[nq * 2];

        for (int qi = 0; qi < nq; qi++)
        {
            var q = mesh.Quads[qi];
            var p0 = ToV3(mesh.Vertices[q[0]]);
            var p1 = ToV3(mesh.Vertices[q[1]]);
            var p2 = ToV3(mesh.Vertices[q[2]]);
            var p3 = ToV3(mesh.Vertices[q[3]]);
            shrunkTris[2 * qi] = ShrinkTri(p0, p1, p2, 0.99f);
            shrunkTris[2 * qi + 1] = ShrinkTri(p0, p2, p3, 0.99f);
            fBoxes[qi] = FloatAabb.FromPoints(p0, p1, p2, p3);
        }

        var hits = new List<(int QuadA, int QuadB)>();
        var quads = mesh.Quads;

        ForEachOverlappingPair((i, j) =>
        {
            if (!FloatAabb.Overlap(in fBoxes[i], in fBoxes[j]))
                return;

            if (QuadsShareVertex(quads[i], quads[j]))
                return;

            int ti = 2 * i;
            int tj = 2 * j;
            for (int a = 0; a < 2; a++)
            {
                var ta = shrunkTris[ti + a];
                for (int b = 0; b < 2; b++)
                {
                    var tb = shrunkTris[tj + b];
                    if (QuadMeshQuality.TriTriIntersect(ta.A, ta.B, ta.C, tb.A, tb.B, tb.C))
                    {
                        hits.Add((i, j));
                        return;
                    }
                }
            }
        }, cancellationToken);

        hits.Sort((a, b) => a.QuadA != b.QuadA ? a.QuadA.CompareTo(b.QuadA) : a.QuadB.CompareTo(b.QuadB));
        return hits;
    }

    /// <summary>
    /// Casts a ray <c>origin + t * unitDir</c> for <c>t in (minDist, maxDist]</c> through the
    /// uniform 3D grid via Amanatides-Woo DDA traversal and returns the closest hit quad and distance.
    /// </summary>
    public bool RaycastNearest(
        QuadMesh mesh,
        Vec3 origin,
        Vec3 unitDir,
        double maxDist,
        out int hitQuad,
        out double hitT,
        int excludeVertex = -1,
        double minDist = 1e-4,
        int[]? visitStamp = null,
        int stamp = 1)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        hitQuad = -1;
        hitT = double.PositiveInfinity;
        if (_boxes.Length == 0 || maxDist <= minDist) return false;

        if (!RayIntersectsAabb(origin, unitDir,
                new Vec3(_globalMin.X - _pad, _globalMin.Y - _pad, _globalMin.Z - _pad),
                new Vec3(_globalMax.X + _pad, _globalMax.Y + _pad, _globalMax.Z + _pad),
                out double tEnter, out double tExit))
            return false;

        if (tExit < minDist || tEnter > maxDist) return false;

        var stamps = visitStamp ?? new int[_boxes.Length];
        if (visitStamp is null) stamp = 1;

        var verts = mesh.Vertices;
        var quads = mesh.Quads;
        double bestT = maxDist;
        int bestQuad = -1;

        void TestQuad(int qi)
        {
            if (stamps[qi] == stamp) return;
            stamps[qi] = stamp;
            var q = quads[qi];
            if (excludeVertex >= 0 && (q[0] == excludeVertex || q[1] == excludeVertex || q[2] == excludeVertex || q[3] == excludeVertex))
                return;

            var b = _boxes[qi];
            if (!RayIntersectsAabb(origin, unitDir,
                    new Vec3(b.Min.X - _pad, b.Min.Y - _pad, b.Min.Z - _pad),
                    new Vec3(b.Max.X + _pad, b.Max.Y + _pad, b.Max.Z + _pad),
                    out double qEnter, out double qExit) || qExit < minDist || qEnter > bestT)
                return;

            if (QuadMeshQuality.RayTriHit(origin, unitDir, verts[q[0]], verts[q[1]], verts[q[2]], out double h1)
                && h1 > minDist && h1 <= bestT)
            {
                bestT = h1;
                bestQuad = qi;
            }
            if (QuadMeshQuality.RayTriHit(origin, unitDir, verts[q[0]], verts[q[2]], verts[q[3]], out double h2)
                && h2 > minDist && h2 <= bestT)
            {
                bestT = h2;
                bestQuad = qi;
            }
        }

        for (int k = 0; k < _overflowItems.Length; k++)
            TestQuad(_overflowItems[k]);

        double tStart = Math.Max(0.0, tEnter);
        var pStart = origin + unitDir * tStart;

        int cx = Math.Clamp((int)Math.Floor((pStart.X - _min.X) * _invCell), 0, _nx - 1);
        int cy = Math.Clamp((int)Math.Floor((pStart.Y - _min.Y) * _invCell), 0, _ny - 1);
        int cz = Math.Clamp((int)Math.Floor((pStart.Z - _min.Z) * _invCell), 0, _nz - 1);

        int stepX = unitDir.X > 0.0 ? 1 : (unitDir.X < 0.0 ? -1 : 0);
        int stepY = unitDir.Y > 0.0 ? 1 : (unitDir.Y < 0.0 ? -1 : 0);
        int stepZ = unitDir.Z > 0.0 ? 1 : (unitDir.Z < 0.0 ? -1 : 0);

        double tDeltaX = stepX != 0 ? Math.Abs(_cell / unitDir.X) : double.PositiveInfinity;
        double tDeltaY = stepY != 0 ? Math.Abs(_cell / unitDir.Y) : double.PositiveInfinity;
        double tDeltaZ = stepZ != 0 ? Math.Abs(_cell / unitDir.Z) : double.PositiveInfinity;

        double nextBoundaryX = _min.X + (stepX > 0 ? cx + 1 : cx) * _cell;
        double nextBoundaryY = _min.Y + (stepY > 0 ? cy + 1 : cy) * _cell;
        double nextBoundaryZ = _min.Z + (stepZ > 0 ? cz + 1 : cz) * _cell;

        double tMaxX = stepX != 0 ? (nextBoundaryX - origin.X) / unitDir.X : double.PositiveInfinity;
        double tMaxY = stepY != 0 ? (nextBoundaryY - origin.Y) / unitDir.Y : double.PositiveInfinity;
        double tMaxZ = stepZ != 0 ? (nextBoundaryZ - origin.Z) / unitDir.Z : double.PositiveInfinity;

        double tCurrent = tStart;
        int maxSteps = _nx + _ny + _nz + 8;

        for (int step = 0; step < maxSteps; step++)
        {
            if (tCurrent > bestT + _pad) break;

            int cell = (cz * _ny + cy) * _nx + cx;
            int start = _cellStarts[cell];
            int end = _cellStarts[cell + 1];
            for (int k = start; k < end; k++)
                TestQuad(_cellItems[k]);

            if (tMaxX <= tMaxY && tMaxX <= tMaxZ)
            {
                tCurrent = tMaxX;
                tMaxX += tDeltaX;
                cx += stepX;
                if ((uint)cx >= (uint)_nx) break;
            }
            else if (tMaxY <= tMaxZ)
            {
                tCurrent = tMaxY;
                tMaxY += tDeltaY;
                cy += stepY;
                if ((uint)cy >= (uint)_ny) break;
            }
            else
            {
                tCurrent = tMaxZ;
                tMaxZ += tDeltaZ;
                cz += stepZ;
                if ((uint)cz >= (uint)_nz) break;
            }
        }

        if (bestQuad >= 0)
        {
            hitQuad = bestQuad;
            hitT = bestT;
            return true;
        }

        return false;
    }

    private static bool RayIntersectsAabb(
        in Vec3 origin,
        in Vec3 dir,
        in Vec3 min,
        in Vec3 max,
        out double tEnter,
        out double tExit)
    {
        tEnter = double.NegativeInfinity;
        tExit = double.PositiveInfinity;

        if (!SlabAxis(origin.X, dir.X, min.X, max.X, ref tEnter, ref tExit)) return false;
        if (!SlabAxis(origin.Y, dir.Y, min.Y, max.Y, ref tEnter, ref tExit)) return false;
        if (!SlabAxis(origin.Z, dir.Z, min.Z, max.Z, ref tEnter, ref tExit)) return false;
        return tExit >= tEnter;
    }

    private static bool SlabAxis(double orig, double dir, double min, double max, ref double tEnter, ref double tExit)
    {
        if (Math.Abs(dir) < 1e-15)
            return orig >= min && orig <= max;

        double inv = 1.0 / dir;
        double t0 = (min - orig) * inv;
        double t1 = (max - orig) * inv;
        if (t0 > t1) (t0, t1) = (t1, t0);
        if (t0 > tEnter) tEnter = t0;
        if (t1 < tExit) tExit = t1;
        return tExit >= tEnter;
    }

    internal static bool QuadsShareVertex(int[] a, int[] b)
    {
        int a0 = a[0], a1 = a[1], a2 = a[2], a3 = a[3];
        int b0 = b[0], b1 = b[1], b2 = b[2], b3 = b[3];
        return a0 == b0 || a0 == b1 || a0 == b2 || a0 == b3
            || a1 == b0 || a1 == b1 || a1 == b2 || a1 == b3
            || a2 == b0 || a2 == b1 || a2 == b2 || a2 == b3
            || a3 == b0 || a3 == b1 || a3 == b2 || a3 == b3;
    }

    private static Vector3 ToV3(Vec3 v) => new((float)v.X, (float)v.Y, (float)v.Z);

    private static Tri3f ShrinkTri(Vector3 a, Vector3 b, Vector3 c, float s)
    {
        var center = (a + b + c) * (1f / 3f);
        return new Tri3f(center + (a - center) * s, center + (b - center) * s, center + (c - center) * s);
    }

    // Plain scalar AABB struct avoids ValueTuple<Vector3, Vector3> locals live across loops,
    // which triggers a .NET 8 Linux x64 RyuJIT On-Stack Replacement (OSR) stack-copy bug.
    internal readonly struct FloatAabb(float minX, float minY, float minZ, float maxX, float maxY, float maxZ)
    {
        public readonly float MinX = minX;
        public readonly float MinY = minY;
        public readonly float MinZ = minZ;
        public readonly float MaxX = maxX;
        public readonly float MaxY = maxY;
        public readonly float MaxZ = maxZ;

        public static FloatAabb FromMinMax(Vector3 min, Vector3 max) =>
            new(min.X, min.Y, min.Z, max.X, max.Y, max.Z);

        public static FloatAabb FromPoints(Vector3 p0, Vector3 p1, Vector3 p2, Vector3 p3)
        {
            var min = Vector3.Min(Vector3.Min(p0, p1), Vector3.Min(p2, p3));
            var max = Vector3.Max(Vector3.Max(p0, p1), Vector3.Max(p2, p3));
            return new(min.X, min.Y, min.Z, max.X, max.Y, max.Z);
        }

        public static bool Overlap(in FloatAabb a, in FloatAabb b) =>
            a.MaxX >= b.MinX && b.MaxX >= a.MinX &&
            a.MaxY >= b.MinY && b.MaxY >= a.MinY &&
            a.MaxZ >= b.MinZ && b.MaxZ >= a.MinZ;
    }

    internal readonly struct Tri3f(Vector3 a, Vector3 b, Vector3 c)
    {
        public readonly Vector3 A = a;
        public readonly Vector3 B = b;
        public readonly Vector3 C = c;
    }
}
