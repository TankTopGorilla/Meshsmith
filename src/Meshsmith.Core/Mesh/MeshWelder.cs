using Meshsmith.Core.Geometry;

namespace Meshsmith.Core.Mesh;

public static class MeshWelder
{
    /// <summary>
    /// Canonicalizes IEEE-754 negative zero (<c>-0.0</c>, bit pattern <c>0x8000000000000000</c>)
    /// to positive zero (<c>+0.0</c>, <c>0x0000000000000000</c>) so symmetry planes
    /// (<c>X=0 / Y=0 / Z=0</c>) never split across signed-zero hash buckets or leak <c>-0.0</c>
    /// into downstream geometry.
    /// </summary>
    public static double CanonicalizeZero(double value) => value == 0.0 ? 0.0 : value;

    public static Vec3 Canonicalize(Vec3 p) =>
        new(CanonicalizeZero(p.X), CanonicalizeZero(p.Y), CanonicalizeZero(p.Z));

    public static MeshData Weld(TriangleSoup soup, double tolerance)
    {
        if (!double.IsFinite(tolerance) || tolerance <= 0)
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        double inv = 1.0 / tolerance;
        if (!double.IsFinite(inv))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        int triPoints = (soup.Points.Length / 3) * 3;
        var map = new Dictionary<(long, long, long), int>(triPoints);
        var verts = new List<Vec3>(triPoints);
        var keep = new List<int>(triPoints);

        for (int t = 0; t < triPoints; t += 3)
        {
            var p0 = soup.Points[t];
            var p1 = soup.Points[t + 1];
            var p2 = soup.Points[t + 2];
            if (!p0.IsFinite || !p1.IsFinite || !p2.IsFinite) continue;

            p0 = Canonicalize(p0);
            p1 = Canonicalize(p1);
            p2 = Canonicalize(p2);

            if (!TryQuantize(p0, inv, out var k0) ||
                !TryQuantize(p1, inv, out var k1) ||
                !TryQuantize(p2, inv, out var k2))
                continue;

            if (k0 == k1 || k1 == k2 || k0 == k2) continue;

            int a = GetOrAddVertex(map, verts, k0, p0);
            int b = GetOrAddVertex(map, verts, k1, p1);
            int c = GetOrAddVertex(map, verts, k2, p2);
            keep.Add(a);
            keep.Add(b);
            keep.Add(c);
        }

        return new MeshData { Vertices = verts.ToArray(), Indices = keep.ToArray() };
    }

    /// <summary>
    /// Exact bit-pattern vertex welding with IEEE-754 <c>-0.0</c> canonicalized to <c>+0.0</c>
    /// prior to hashing, dropping triangles with non-finite coordinates or degenerate indices.
    /// </summary>
    public static MeshData WeldExact(TriangleSoup soup)
    {
        int triPoints = (soup.Points.Length / 3) * 3;
        var map = new Dictionary<(long, long, long), int>(triPoints);
        var verts = new List<Vec3>(triPoints);
        var keep = new List<int>(triPoints);

        for (int t = 0; t < triPoints; t += 3)
        {
            var p0 = soup.Points[t];
            var p1 = soup.Points[t + 1];
            var p2 = soup.Points[t + 2];
            if (!p0.IsFinite || !p1.IsFinite || !p2.IsFinite) continue;

            p0 = Canonicalize(p0);
            p1 = Canonicalize(p1);
            p2 = Canonicalize(p2);

            var k0 = ExactKey(p0);
            var k1 = ExactKey(p1);
            var k2 = ExactKey(p2);
            if (k0 == k1 || k1 == k2 || k0 == k2) continue;

            int a = GetOrAddVertex(map, verts, k0, p0);
            int b = GetOrAddVertex(map, verts, k1, p1);
            int c = GetOrAddVertex(map, verts, k2, p2);
            keep.Add(a);
            keep.Add(b);
            keep.Add(c);
        }

        return new MeshData { Vertices = verts.ToArray(), Indices = keep.ToArray() };
    }

    private static int GetOrAddVertex(
        Dictionary<(long, long, long), int> map, List<Vec3> verts, (long, long, long) key, Vec3 p)
    {
        if (!map.TryGetValue(key, out int vi))
        {
            vi = verts.Count;
            verts.Add(p);
            map[key] = vi;
        }
        return vi;
    }

    private static (long, long, long) ExactKey(Vec3 p) => (
        BitConverter.DoubleToInt64Bits(p.X),
        BitConverter.DoubleToInt64Bits(p.Y),
        BitConverter.DoubleToInt64Bits(p.Z));

    private static bool TryQuantize(Vec3 p, double invTolerance, out (long, long, long) key)
    {
        if (TryQuantizeScalar(p.X, invTolerance, out long qx) &&
            TryQuantizeScalar(p.Y, invTolerance, out long qy) &&
            TryQuantizeScalar(p.Z, invTolerance, out long qz))
        {
            key = (qx, qy, qz);
            return true;
        }
        key = default;
        return false;
    }

    private static bool TryQuantizeScalar(double value, double invTolerance, out long quantized)
    {
        double scaled = CanonicalizeZero(value * invTolerance);
        if (!double.IsFinite(scaled) || scaled < -4.5e18 || scaled > 4.5e18)
        {
            quantized = 0;
            return false;
        }
        double rounded = CanonicalizeZero(Math.Round(scaled));
        quantized = (long)rounded;
        return true;
    }
}
