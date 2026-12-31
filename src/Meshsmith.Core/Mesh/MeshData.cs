using Meshsmith.Core.Geometry;

namespace Meshsmith.Core.Mesh;

/// <summary>Raw STL output: 3 unindexed vertices per triangle, in file order.</summary>
public sealed class TriangleSoup
{
    public required Vec3[] Points { get; init; }     // length == 3 * TriangleCount
    public int TriangleCount => Points.Length / 3;
}

public sealed class MeshData
{
    public required Vec3[] Vertices { get; init; }
    public required int[] Indices { get; init; }      // 3 per triangle
    public int TriangleCount => Indices.Length / 3;

    public Vec3 V(int tri, int corner) => Vertices[Indices[tri * 3 + corner]];
    public Vec3 V0(int t) => Vertices[Indices[t * 3]];
    public Vec3 V1(int t) => Vertices[Indices[t * 3 + 1]];
    public Vec3 V2(int t) => Vertices[Indices[t * 3 + 2]];
    public (Vec3 A, Vec3 B, Vec3 C) Tri(int t) => (V0(t), V1(t), V2(t));

    public Vec3 Normal(int t)
    {
        var (a, b, c) = Tri(t);
        return Vec3.Cross(b - a, c - a).Normalized();
    }

    public Vec3 Centroid(int t) { var (a, b, c) = Tri(t); return (a + b + c) / 3.0; }

    public double Area(int t) { var (a, b, c) = Tri(t); return Vec3.Cross(b - a, c - a).Length * 0.5; }

    private (Vec3 Min, Vec3 Max)? _cachedBounds;
    private double? _cachedDiagonal;

    public (Vec3 Min, Vec3 Max) Bounds()
    {
        if (_cachedBounds is { } cached) return cached;

        double minX = double.MaxValue, minY = double.MaxValue, minZ = double.MaxValue;
        double maxX = double.MinValue, maxY = double.MinValue, maxZ = double.MinValue;
        bool anyFinite = false;
        var verts = Vertices;
        for (int i = 0; i < verts.Length; i++)
        {
            var v = verts[i];
            if (!v.IsFinite) continue;
            anyFinite = true;
            if (v.X < minX) minX = v.X;
            if (v.Y < minY) minY = v.Y;
            if (v.Z < minZ) minZ = v.Z;
            if (v.X > maxX) maxX = v.X;
            if (v.Y > maxY) maxY = v.Y;
            if (v.Z > maxZ) maxZ = v.Z;
        }
        var bounds = anyFinite
            ? (new Vec3(minX, minY, minZ), new Vec3(maxX, maxY, maxZ))
            : (Vec3.Zero, Vec3.Zero);
        _cachedBounds = bounds;
        return bounds;
    }

    public double Diagonal => _cachedDiagonal ??= ComputeDiagonal();

    private double ComputeDiagonal()
    {
        var (mn, mx) = Bounds();
        double d = (mx - mn).Length;
        return double.IsFinite(d) ? d : 0.0;
    }

    public double SignedVolume()
    {
        double v = 0;
        for (int t = 0; t < TriangleCount; t++)
        {
            var (a, b, c) = Tri(t);
            v += Vec3.Dot(a, Vec3.Cross(b, c));
        }
        return v / 6.0;
    }
}
