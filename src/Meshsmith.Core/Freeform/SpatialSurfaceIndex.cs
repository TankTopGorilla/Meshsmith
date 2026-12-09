using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Fast uniform-grid closest-point index over a triangle mesh.
/// Supports exact closest point on triangle, triangle normal, and triangle index queries.
/// </summary>
public sealed class SpatialSurfaceIndex
{
    private readonly MeshData _mesh;
    private readonly Vec3 _min;
    private readonly double _cell;
    private readonly int _nx, _ny, _nz;
    private readonly int[] _cellStarts;
    private readonly int[] _cellTris;

    public SpatialSurfaceIndex(MeshData mesh, int maxDimCells = 96)
    {
        _mesh = mesh;
        if (mesh.TriangleCount == 0)
        {
            _min = Vec3.Zero;
            _cell = 1.0;
            _nx = _ny = _nz = 1;
            _cellStarts = [0, 0];
            _cellTris = [];
            return;
        }

        var (mn, mx) = mesh.Bounds();
        _min = mn;
        var size = mx - mn;
        double maxDim = Math.Max(size.X, Math.Max(size.Y, size.Z));
        _cell = Math.Max(maxDim / Math.Max(4, maxDimCells), 1e-6);
        _nx = Math.Max(1, (int)Math.Ceiling(size.X / _cell));
        _ny = Math.Max(1, (int)Math.Ceiling(size.Y / _cell));
        _nz = Math.Max(1, (int)Math.Ceiling(size.Z / _cell));

        // Guard against extreme aspect ratios causing huge empty grids
        long totalCellsLong = (long)_nx * _ny * _nz;
        if (totalCellsLong > 2_000_000)
        {
            double scale = Math.Cbrt(totalCellsLong / 1_000_000.0);
            _cell *= scale;
            _nx = Math.Max(1, (int)Math.Ceiling(size.X / _cell));
            _ny = Math.Max(1, (int)Math.Ceiling(size.Y / _cell));
            _nz = Math.Max(1, (int)Math.Ceiling(size.Z / _cell));
        }

        int totalCells = _nx * _ny * _nz;
        var counts = new int[totalCells];

        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            var (a, b, c) = mesh.Tri(t);
            GetRange(a, b, c, out int x0, out int y0, out int z0, out int x1, out int y1, out int z1);
            for (int z = z0; z <= z1; z++)
            for (int y = y0; y <= y1; y++)
            {
                int row = (z * _ny + y) * _nx;
                for (int x = x0; x <= x1; x++)
                    counts[row + x]++;
            }
        }

        _cellStarts = new int[totalCells + 1];
        for (int i = 0; i < totalCells; i++)
            _cellStarts[i + 1] = _cellStarts[i] + counts[i];

        _cellTris = new int[_cellStarts[totalCells]];
        var write = (int[])_cellStarts.Clone();

        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            var (a, b, c) = mesh.Tri(t);
            GetRange(a, b, c, out int x0, out int y0, out int z0, out int x1, out int y1, out int z1);
            for (int z = z0; z <= z1; z++)
            for (int y = y0; y <= y1; y++)
            {
                int row = (z * _ny + y) * _nx;
                for (int x = x0; x <= x1; x++)
                    _cellTris[write[row + x]++] = t;
            }
        }
    }

    private void GetRange(Vec3 a, Vec3 b, Vec3 c, out int x0, out int y0, out int z0, out int x1, out int y1, out int z1)
    {
        double loX = Math.Min(a.X, Math.Min(b.X, c.X)), hiX = Math.Max(a.X, Math.Max(b.X, c.X));
        double loY = Math.Min(a.Y, Math.Min(b.Y, c.Y)), hiY = Math.Max(a.Y, Math.Max(b.Y, c.Y));
        double loZ = Math.Min(a.Z, Math.Min(b.Z, c.Z)), hiZ = Math.Max(a.Z, Math.Max(b.Z, c.Z));
        x0 = Math.Clamp((int)((loX - _min.X) / _cell), 0, _nx - 1);
        y0 = Math.Clamp((int)((loY - _min.Y) / _cell), 0, _ny - 1);
        z0 = Math.Clamp((int)((loZ - _min.Z) / _cell), 0, _nz - 1);
        x1 = Math.Clamp((int)((hiX - _min.X) / _cell), 0, _nx - 1);
        y1 = Math.Clamp((int)((hiY - _min.Y) / _cell), 0, _ny - 1);
        z1 = Math.Clamp((int)((hiZ - _min.Z) / _cell), 0, _nz - 1);
    }

    public (Vec3 Point, double Dist) ClosestPoint(Vec3 p)
    {
        var hit = ClosestPointDetailed(p);
        return (hit.Point, hit.Dist);
    }

    public (Vec3 Point, Vec3 Normal, double Dist, int TriangleIndex) ClosestPointDetailed(Vec3 p)
    {
        if (_mesh.TriangleCount == 0)
            return (p, Vec3.Zero, 0.0, -1);

        int cx = Math.Clamp((int)((p.X - _min.X) / _cell), 0, _nx - 1);
        int cy = Math.Clamp((int)((p.Y - _min.Y) / _cell), 0, _ny - 1);
        int cz = Math.Clamp((int)((p.Z - _min.Z) / _cell), 0, _nz - 1);

        double bestDist2 = double.MaxValue;
        Vec3 bestPt = p;
        int bestTri = -1;
        int maxRing = Math.Max(_nx, Math.Max(_ny, _nz));

        for (int ring = 0; ring <= maxRing; ring++)
        {
            int x0 = Math.Max(0, cx - ring), x1 = Math.Min(_nx - 1, cx + ring);
            int y0 = Math.Max(0, cy - ring), y1 = Math.Min(_ny - 1, cy + ring);
            int z0 = Math.Max(0, cz - ring), z1 = Math.Min(_nz - 1, cz + ring);

            for (int z = z0; z <= z1; z++)
            for (int y = y0; y <= y1; y++)
            for (int x = x0; x <= x1; x++)
            {
                if (ring > 0 && x > cx - ring && x < cx + ring && y > cy - ring && y < cy + ring && z > cz - ring && z < cz + ring)
                    continue;

                int k = (z * _ny + y) * _nx + x;
                int start = _cellStarts[k], end = _cellStarts[k + 1];
                for (int i = start; i < end; i++)
                {
                    int t = _cellTris[i];
                    var (a, b, c) = _mesh.Tri(t);
                    var cp = ClosestPointOnTriangle(p, a, b, c);
                    var d = p - cp;
                    double d2 = Vec3.Dot(d, d);
                    if (d2 < bestDist2)
                    {
                        bestDist2 = d2;
                        bestPt = cp;
                        bestTri = t;
                    }
                }
            }

            if (bestTri >= 0)
            {
                double minNextDist = ring * _cell;
                if (bestDist2 <= minNextDist * minNextDist)
                    return (bestPt, _mesh.Normal(bestTri), Math.Sqrt(bestDist2), bestTri);
            }
        }

        return bestTri >= 0
            ? (bestPt, _mesh.Normal(bestTri), Math.Sqrt(bestDist2), bestTri)
            : (p, Vec3.Zero, 0.0, -1);
    }

    /// <summary>Ericson's exact Voronoi-region closest point on triangle (a, b, c).</summary>
    public static Vec3 ClosestPointOnTriangle(Vec3 p, Vec3 a, Vec3 b, Vec3 c)
    {
        var ab = b - a;
        var ac = c - a;
        var ap = p - a;
        double d1 = Vec3.Dot(ab, ap), d2 = Vec3.Dot(ac, ap);
        if (d1 <= 0 && d2 <= 0) return a;

        var bp = p - b;
        double d3 = Vec3.Dot(ab, bp), d4 = Vec3.Dot(ac, bp);
        if (d3 >= 0 && d4 <= d3) return b;

        double vc = d1 * d4 - d3 * d2;
        if (vc <= 0 && d1 >= 0 && d3 <= 0)
            return a + ab * (d1 / (d1 - d3));

        var cp = p - c;
        double d5 = Vec3.Dot(ab, cp), d6 = Vec3.Dot(ac, cp);
        if (d6 >= 0 && d5 <= d6) return c;

        double vb = d5 * d2 - d1 * d6;
        if (vb <= 0 && d2 >= 0 && d6 <= 0)
            return a + ac * (d2 / (d2 - d6));

        double va = d3 * d6 - d5 * d4;
        if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0)
            return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));

        double denom = 1.0 / (va + vb + vc);
        double v = vb * denom;
        double w = vc * denom;
        return a + ab * v + ac * w;
    }
}

/// <summary>Spatial hash grid for nearest-point queries within a search radius (e.g., boundary snapping).</summary>
public sealed class SpatialPointIndex
{
    private readonly Vec3[] _pts;
    private readonly Vec3 _min;
    private readonly double _cell;
    private readonly int _nx, _ny, _nz;
    private readonly Dictionary<long, List<int>> _cells = new();

    private SpatialPointIndex(Vec3[] pts, double cellSize)
    {
        _pts = pts;
        _cell = Math.Max(cellSize, 1e-6);
        if (pts.Length == 0)
        {
            _min = Vec3.Zero;
            _nx = _ny = _nz = 1;
            return;
        }

        var mn = new Vec3(double.MaxValue, double.MaxValue, double.MaxValue);
        var mx = new Vec3(double.MinValue, double.MinValue, double.MinValue);
        foreach (var p in pts)
        {
            mn = new Vec3(Math.Min(mn.X, p.X), Math.Min(mn.Y, p.Y), Math.Min(mn.Z, p.Z));
            mx = new Vec3(Math.Max(mx.X, p.X), Math.Max(mx.Y, p.Y), Math.Max(mx.Z, p.Z));
        }
        _min = mn;
        _nx = Math.Max(1, (int)Math.Ceiling((mx.X - mn.X) / _cell) + 1);
        _ny = Math.Max(1, (int)Math.Ceiling((mx.Y - mn.Y) / _cell) + 1);
        _nz = Math.Max(1, (int)Math.Ceiling((mx.Z - mn.Z) / _cell) + 1);

        for (int i = 0; i < pts.Length; i++)
        {
            long k = Key(pts[i]);
            if (!_cells.TryGetValue(k, out var list))
                _cells[k] = list = new List<int>();
            list.Add(i);
        }
    }

    public static SpatialPointIndex Build(IReadOnlyList<Vec3> pts, double cellSize)
    {
        var arr = new Vec3[pts.Count];
        for (int i = 0; i < pts.Count; i++) arr[i] = pts[i];
        return new SpatialPointIndex(arr, cellSize);
    }

    private long Key(Vec3 p)
    {
        int x = Math.Clamp((int)((p.X - _min.X) / _cell), 0, _nx - 1);
        int y = Math.Clamp((int)((p.Y - _min.Y) / _cell), 0, _ny - 1);
        int z = Math.Clamp((int)((p.Z - _min.Z) / _cell), 0, _nz - 1);
        return ((long)z * _ny + y) * _nx + x;
    }

    public Vec3? Nearest(Vec3 p, double maxRadius)
    {
        if (_pts.Length == 0) return null;

        int cx = Math.Clamp((int)((p.X - _min.X) / _cell), 0, _nx - 1);
        int cy = Math.Clamp((int)((p.Y - _min.Y) / _cell), 0, _ny - 1);
        int cz = Math.Clamp((int)((p.Z - _min.Z) / _cell), 0, _nz - 1);
        int maxRing = Math.Max(1, (int)Math.Ceiling(maxRadius / _cell));
        double best2 = maxRadius * maxRadius;
        Vec3? best = null;

        for (int ring = 0; ring <= maxRing; ring++)
        {
            int x0 = Math.Max(0, cx - ring), x1 = Math.Min(_nx - 1, cx + ring);
            int y0 = Math.Max(0, cy - ring), y1 = Math.Min(_ny - 1, cy + ring);
            int z0 = Math.Max(0, cz - ring), z1 = Math.Min(_nz - 1, cz + ring);

            for (int z = z0; z <= z1; z++)
            for (int y = y0; y <= y1; y++)
            for (int x = x0; x <= x1; x++)
            {
                if (ring > 0 && x > cx - ring && x < cx + ring && y > cy - ring && y < cy + ring && z > cz - ring && z < cz + ring)
                    continue;
                long k = ((long)z * _ny + y) * _nx + x;
                if (!_cells.TryGetValue(k, out var list)) continue;
                foreach (int idx in list)
                {
                    var d = p - _pts[idx];
                    double d2 = Vec3.Dot(d, d);
                    if (d2 < best2)
                    {
                        best2 = d2;
                        best = _pts[idx];
                    }
                }
            }

            if (best is not null && best2 <= (ring * _cell) * (ring * _cell))
                return best;
        }
        return best;
    }
}
