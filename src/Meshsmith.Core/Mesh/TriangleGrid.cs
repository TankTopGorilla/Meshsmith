using Meshsmith.Core.Geometry;

namespace Meshsmith.Core.Mesh;

public sealed class TriangleGrid
{
    private readonly MeshData _mesh;
    private readonly (Vec3 Min, Vec3 Max) _bounds;
    private readonly double _cell;
    private readonly int _nx, _ny, _nz;
    private readonly List<int>?[] _cells;

    public TriangleGrid(MeshData mesh)
        : this(mesh, BuildState(mesh))
    {
    }

    /// <summary>The same acceleration structure restricted to one region's triangles, so
    /// "distance to this region" is a real question instead of a probe of the whole part.
    /// Bounds are computed strictly from the subset triangles, not the full mesh.</summary>
    public TriangleGrid(MeshData mesh, IReadOnlyList<int> triangles)
        : this(BuildSubsetMesh(mesh, triangles))
    {
    }

    private TriangleGrid(MeshData mesh, GridState state)
    {
        _mesh = mesh;
        _bounds = state.Bounds;
        _cell = state.Cell;
        _nx = state.Nx;
        _ny = state.Ny;
        _nz = state.Nz;
        _cells = state.Cells;
    }

    /// <summary>Tight bounding box of the indexed triangles stored in this grid.</summary>
    public (Vec3 Min, Vec3 Max) Bounds => _bounds;

    /// <summary>Cell edge size used by this grid.</summary>
    public double CellSize => _cell;

    private readonly record struct GridState(
        (Vec3 Min, Vec3 Max) Bounds,
        double Cell,
        int Nx,
        int Ny,
        int Nz,
        List<int>?[] Cells);

    private static MeshData BuildSubsetMesh(MeshData mesh, IReadOnlyList<int> triangles)
    {
        var indices = new int[triangles.Count * 3];
        for (int i = 0; i < triangles.Count; i++)
        {
            int src = triangles[i] * 3;
            int dst = i * 3;
            indices[dst] = mesh.Indices[src];
            indices[dst + 1] = mesh.Indices[src + 1];
            indices[dst + 2] = mesh.Indices[src + 2];
        }
        return new MeshData { Vertices = mesh.Vertices, Indices = indices };
    }

    private static (Vec3 Min, Vec3 Max) ComputeIndexedTriangleBounds(MeshData mesh)
    {
        if (mesh.Indices.Length == 0) return (Vec3.Zero, Vec3.Zero);

        double minX = double.MaxValue, minY = double.MaxValue, minZ = double.MaxValue;
        double maxX = double.MinValue, maxY = double.MinValue, maxZ = double.MinValue;
        var verts = mesh.Vertices;
        var indices = mesh.Indices;
        for (int i = 0; i < indices.Length; i++)
        {
            var v = verts[indices[i]];
            if (v.X < minX) minX = v.X;
            if (v.Y < minY) minY = v.Y;
            if (v.Z < minZ) minZ = v.Z;
            if (v.X > maxX) maxX = v.X;
            if (v.Y > maxY) maxY = v.Y;
            if (v.Z > maxZ) maxZ = v.Z;
        }
        return (new Vec3(minX, minY, minZ), new Vec3(maxX, maxY, maxZ));
    }

    private static GridState BuildState(MeshData mesh)
    {
        var bounds = ComputeIndexedTriangleBounds(mesh);
        var size = bounds.Max - bounds.Min;
        double maxDim = Math.Max(size.X, Math.Max(size.Y, size.Z));
        double divisions = mesh.TriangleCount > 10_000
            ? Math.Clamp(Math.Ceiling(Math.Pow(mesh.TriangleCount, 1.0 / 3.0) * 1.1), 32.0, 96.0)
            : 32.0;
        double cell = Math.Max(maxDim / divisions, 1e-9);
        int nx = Math.Max(1, (int)Math.Ceiling(size.X / cell));
        int ny = Math.Max(1, (int)Math.Ceiling(size.Y / cell));
        int nz = Math.Max(1, (int)Math.Ceiling(size.Z / cell));
        var cells = new List<int>?[nx * ny * nz];

        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            var (a, b, c) = mesh.Tri(t);
            var lo = Min(Min(a, b), c);
            var hi = Max(Max(a, b), c);
            var i0 = IndexOf(lo, bounds.Min, cell, nx, ny, nz);
            var i1 = IndexOf(hi, bounds.Min, cell, nx, ny, nz);
            for (int z = i0.z; z <= i1.z; z++)
            for (int y = i0.y; y <= i1.y; y++)
            for (int x = i0.x; x <= i1.x; x++)
            {
                int k = (z * ny + y) * nx + x;
                (cells[k] ??= new List<int>()).Add(t);
            }
        }

        return new GridState(bounds, cell, nx, ny, nz, cells);
    }

    public double DistanceToSurface(Vec3 p) =>
        TryClosestPoint(p, out _, out double distance, out _) ? distance : double.MaxValue;

    /// <summary>
    /// Finds the closest point on the indexed mesh surface to <paramref name="p"/>, returning its
    /// Euclidean distance and owning triangle index. Returns <c>false</c> when the grid is empty or
    /// <paramref name="p"/> contains non-finite coordinates.
    /// </summary>
    public bool TryClosestPoint(Vec3 p, out Vec3 closestPoint, out double distance, out int triangleIndex)
    {
        closestPoint = Vec3.Zero;
        distance = double.MaxValue;
        triangleIndex = -1;

        if (_mesh.TriangleCount == 0 || !p.IsFinite)
            return false;

        double bestSq = double.PositiveInfinity;
        var bestPoint = Vec3.Zero;
        int bestTri = -1;

        var start = Index(p);
        int maxRing = Math.Max(
            Math.Max(start.x, _nx - 1 - start.x),
            Math.Max(Math.Max(start.y, _ny - 1 - start.y),
                     Math.Max(start.z, _nz - 1 - start.z)));

        void ScanCell(int x, int y, int z)
        {
            var cell = _cells[(z * _ny + y) * _nx + x];
            if (cell is null) return;
            for (int i = 0; i < cell.Count; i++)
            {
                int t = cell[i];
                var (a, b, c) = _mesh.Tri(t);
                var cp = ClosestPointOnTriangle(p, a, b, c);
                var diff = p - cp;
                double dSq = Vec3.Dot(diff, diff);
                if (dSq < bestSq)
                {
                    bestSq = dSq;
                    bestPoint = cp;
                    bestTri = t;
                }
            }
        }

        // Ring 0: the starting cell itself.
        ScanCell(start.x, start.y, start.z);
        if (bestSq == 0.0 && bestTri >= 0)
        {
            closestPoint = bestPoint;
            distance = 0.0;
            triangleIndex = bestTri;
            return true;
        }

        // Expanding hollow Chebyshev shells: visit only cells with
        // |dx| == ring || |dy| == ring || |dz| == ring (O(ring^2) per ring, O(ring^3) total).
        for (int ring = 1; ring <= maxRing; ring++)
        {
            int x0 = Math.Max(0, start.x - ring);
            int x1 = Math.Min(_nx - 1, start.x + ring);
            int y0 = Math.Max(0, start.y - ring);
            int y1 = Math.Min(_ny - 1, start.y + ring);
            int z0 = Math.Max(0, start.z - ring);
            int z1 = Math.Min(_nz - 1, start.z + ring);

            bool hasZLo = start.z - ring >= 0;
            bool hasZHi = start.z + ring < _nz;
            bool hasYLo = start.y - ring >= 0;
            bool hasYHi = start.y + ring < _ny;
            bool hasXLo = start.x - ring >= 0;
            bool hasXHi = start.x + ring < _nx;

            if (!hasZLo && !hasZHi && !hasYLo && !hasYHi && !hasXLo && !hasXHi)
                break;

            // Z-faces (full x, y slab on z = z0 and z = z1)
            if (hasZLo)
                for (int y = y0; y <= y1; y++)
                    for (int x = x0; x <= x1; x++)
                        ScanCell(x, y, z0);

            if (hasZHi && z1 != z0)
                for (int y = y0; y <= y1; y++)
                    for (int x = x0; x <= x1; x++)
                        ScanCell(x, y, z1);

            int zInner0 = hasZLo ? z0 + 1 : z0;
            int zInner1 = hasZHi ? z1 - 1 : z1;

            // Y-faces (excluding already-scanned Z-faces)
            if (zInner0 <= zInner1)
            {
                if (hasYLo)
                    for (int z = zInner0; z <= zInner1; z++)
                        for (int x = x0; x <= x1; x++)
                            ScanCell(x, y0, z);

                if (hasYHi && y1 != y0)
                    for (int z = zInner0; z <= zInner1; z++)
                        for (int x = x0; x <= x1; x++)
                            ScanCell(x, y1, z);

                int yInner0 = hasYLo ? y0 + 1 : y0;
                int yInner1 = hasYHi ? y1 - 1 : y1;

                // X-faces (excluding already-scanned Z-faces and Y-faces)
                if (yInner0 <= yInner1)
                {
                    if (hasXLo)
                        for (int z = zInner0; z <= zInner1; z++)
                            for (int y = yInner0; y <= yInner1; y++)
                                ScanCell(x0, y, z);

                    if (hasXHi && x1 != x0)
                        for (int z = zInner0; z <= zInner1; z++)
                            for (int y = yInner0; y <= yInner1; y++)
                                ScanCell(x1, y, z);
                }
            }

            // No unvisited cell in ring + 1 or beyond can be closer than ring * _cell.
            if (bestTri >= 0 && Math.Sqrt(bestSq) <= ring * _cell)
            {
                closestPoint = bestPoint;
                distance = Math.Sqrt(bestSq);
                triangleIndex = bestTri;
                return true;
            }
        }

        if (bestTri < 0 || !double.IsFinite(bestSq))
            return false;

        closestPoint = bestPoint;
        distance = Math.Sqrt(bestSq);
        triangleIndex = bestTri;
        return true;
    }

    /// <summary>
    /// Signed Euclidean distance from <paramref name="p"/> to the mesh surface: positive along
    /// <paramref name="surfaceNormal"/> (or the closest mesh triangle's outward normal when
    /// <paramref name="surfaceNormal"/> is invalid or near-zero), negative opposite to it, and
    /// <c>0.0</c> on empty grids or non-finite inputs.
    /// </summary>
    public double SignedDistanceToSurface(Vec3 p, Vec3 surfaceNormal)
    {
        if (!p.IsFinite || !TryClosestPoint(p, out var closestPoint, out double distance, out int triangleIndex))
            return 0.0;

        if (!double.IsFinite(distance) || distance == 0.0)
            return 0.0;

        Vec3 n;
        if (surfaceNormal.IsFinite && surfaceNormal.Length > 1e-9)
        {
            n = surfaceNormal;
        }
        else
        {
            var (a, b, c) = _mesh.Tri(triangleIndex);
            n = Vec3.Cross(b - a, c - a);
            if (!n.IsFinite)
                return distance;
        }

        var delta = p - closestPoint;
        double dot = Vec3.Dot(delta, n);
        if (!double.IsFinite(dot))
            return distance;

        return dot < 0.0 ? -distance : distance;
    }

    private (int x, int y, int z) Index(Vec3 p) => IndexOf(p, _bounds.Min, _cell, _nx, _ny, _nz);

    private static (int x, int y, int z) IndexOf(Vec3 p, Vec3 min, double cell, int nx, int ny, int nz)
    {
        var d = p - min;
        return (ClampIndex(d.X / cell, nx), ClampIndex(d.Y / cell, ny), ClampIndex(d.Z / cell, nz));
    }

    private static int ClampIndex(double v, int n)
    {
        if (v <= 0.0 || double.IsNaN(v)) return 0;
        if (v >= n - 1) return n - 1;
        return (int)v;
    }
    private static Vec3 Min(Vec3 a, Vec3 b) => new(Math.Min(a.X, b.X), Math.Min(a.Y, b.Y), Math.Min(a.Z, b.Z));
    private static Vec3 Max(Vec3 a, Vec3 b) => new(Math.Max(a.X, b.X), Math.Max(a.Y, b.Y), Math.Max(a.Z, b.Z));

    public static Vec3 ClosestPointOnTriangle(Vec3 p, Vec3 a, Vec3 b, Vec3 c)
    {
        // Christer Ericson, Real-Time Collision Detection, sect. 5.1.5
        var ab = b - a; var ac = c - a; var ap = p - a;
        double d1 = Vec3.Dot(ab, ap), d2 = Vec3.Dot(ac, ap);
        if (d1 <= 0 && d2 <= 0) return a;

        var bp = p - b;
        double d3 = Vec3.Dot(ab, bp), d4 = Vec3.Dot(ac, bp);
        if (d3 >= 0 && d4 <= d3) return b;

        double vc = d1 * d4 - d3 * d2;
        if (vc <= 0 && d1 >= 0 && d3 <= 0)
        {
            double denomAb = d1 - d3;
            double v = denomAb > 0 ? d1 / denomAb : 0.0;
            return a + ab * v;
        }

        var cp = p - c;
        double d5 = Vec3.Dot(ab, cp), d6 = Vec3.Dot(ac, cp);
        if (d6 >= 0 && d5 <= d6) return c;

        double vb = d5 * d2 - d1 * d6;
        if (vb <= 0 && d2 >= 0 && d6 <= 0)
        {
            double denomAc = d2 - d6;
            double w = denomAc > 0 ? d2 / denomAc : 0.0;
            return a + ac * w;
        }

        double va = d3 * d6 - d5 * d4;
        if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0)
        {
            double denomBc = (d4 - d3) + (d5 - d6);
            double w = denomBc > 0 ? (d4 - d3) / denomBc : 0.0;
            return b + (c - b) * w;
        }

        double denomSum = va + vb + vc;
        if (denomSum <= 0 || !double.IsFinite(denomSum))
        {
            double da = (p - a).Length;
            double db = (p - b).Length;
            double dc = (p - c).Length;
            if (da <= db && da <= dc) return a;
            return db <= dc ? b : c;
        }

        double denom = 1.0 / denomSum;
        double vv = vb * denom, ww = vc * denom;
        return a + ab * vv + ac * ww;
    }

    public static double PointTriangleDistance(Vec3 p, Vec3 a, Vec3 b, Vec3 c) =>
        (p - ClosestPointOnTriangle(p, a, b, c)).Length;
}
