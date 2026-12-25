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
        double cell = Math.Max(maxDim / 32.0, 1e-9);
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

    public double DistanceToSurface(Vec3 p)
    {
        if (_mesh.TriangleCount == 0) return double.MaxValue;

        double best = double.MaxValue;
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
                var (a, b, c) = _mesh.Tri(cell[i]);
                double d = PointTriangleDistance(p, a, b, c);
                if (d < best) best = d;
            }
        }

        // Ring 0: the starting cell itself.
        ScanCell(start.x, start.y, start.z);
        if (best == 0.0) return 0.0;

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
            if (best <= ring * _cell) return best;
        }
        return best;
    }

    private (int x, int y, int z) Index(Vec3 p) => IndexOf(p, _bounds.Min, _cell, _nx, _ny, _nz);

    private static (int x, int y, int z) IndexOf(Vec3 p, Vec3 min, double cell, int nx, int ny, int nz)
    {
        var d = p - min;
        return (Clamp((int)(d.X / cell), nx), Clamp((int)(d.Y / cell), ny), Clamp((int)(d.Z / cell), nz));
    }

    private static int Clamp(int v, int n) => Math.Clamp(v, 0, n - 1);
    private static Vec3 Min(Vec3 a, Vec3 b) => new(Math.Min(a.X, b.X), Math.Min(a.Y, b.Y), Math.Min(a.Z, b.Z));
    private static Vec3 Max(Vec3 a, Vec3 b) => new(Math.Max(a.X, b.X), Math.Max(a.Y, b.Y), Math.Max(a.Z, b.Z));

    public static double PointTriangleDistance(Vec3 p, Vec3 a, Vec3 b, Vec3 c)
    {
        // Christer Ericson, Real-Time Collision Detection, sect. 5.1.5
        var ab = b - a; var ac = c - a; var ap = p - a;
        double d1 = Vec3.Dot(ab, ap), d2 = Vec3.Dot(ac, ap);
        if (d1 <= 0 && d2 <= 0) return (p - a).Length;

        var bp = p - b;
        double d3 = Vec3.Dot(ab, bp), d4 = Vec3.Dot(ac, bp);
        if (d3 >= 0 && d4 <= d3) return (p - b).Length;

        double vc = d1 * d4 - d3 * d2;
        if (vc <= 0 && d1 >= 0 && d3 <= 0)
        {
            double v = d1 / (d1 - d3);
            return (p - (a + ab * v)).Length;
        }

        var cp = p - c;
        double d5 = Vec3.Dot(ab, cp), d6 = Vec3.Dot(ac, cp);
        if (d6 >= 0 && d5 <= d6) return (p - c).Length;

        double vb = d5 * d2 - d1 * d6;
        if (vb <= 0 && d2 >= 0 && d6 <= 0)
        {
            double w = d2 / (d2 - d6);
            return (p - (a + ac * w)).Length;
        }

        double va = d3 * d6 - d5 * d4;
        if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0)
        {
            double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
            return (p - (b + (c - b) * w)).Length;
        }

        double denom = 1.0 / (va + vb + vc);
        double vv = vb * denom, ww = vc * denom;
        return (p - (a + ab * vv + ac * ww)).Length;
    }
}
