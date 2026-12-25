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
        if (tolerance <= 0) throw new ArgumentOutOfRangeException(nameof(tolerance));
        double inv = 1.0 / tolerance;
        var map = new Dictionary<(long, long, long), int>(soup.Points.Length);
        var verts = new List<Vec3>(soup.Points.Length);
        var idx = new int[soup.Points.Length];

        for (int i = 0; i < soup.Points.Length; i++)
        {
            var p = Canonicalize(soup.Points[i]);
            var key = (Quantize(p.X, inv), Quantize(p.Y, inv), Quantize(p.Z, inv));
            if (!map.TryGetValue(key, out int vi))
            {
                vi = verts.Count;
                verts.Add(p);
                map[key] = vi;
            }
            idx[i] = vi;
        }

        return BuildWeldedMesh(verts, idx);
    }

    /// <summary>
    /// Exact bit-pattern vertex welding with IEEE-754 <c>-0.0</c> canonicalized to <c>+0.0</c>
    /// prior to hashing, dropping triangles that collapse to degenerate indices.
    /// </summary>
    public static MeshData WeldExact(TriangleSoup soup)
    {
        var map = new Dictionary<(long, long, long), int>(soup.Points.Length);
        var verts = new List<Vec3>(soup.Points.Length);
        var idx = new int[soup.Points.Length];

        for (int i = 0; i < soup.Points.Length; i++)
        {
            var p = Canonicalize(soup.Points[i]);
            var key = (BitConverter.DoubleToInt64Bits(p.X),
                       BitConverter.DoubleToInt64Bits(p.Y),
                       BitConverter.DoubleToInt64Bits(p.Z));
            if (!map.TryGetValue(key, out int vi))
            {
                vi = verts.Count;
                verts.Add(p);
                map[key] = vi;
            }
            idx[i] = vi;
        }

        return BuildWeldedMesh(verts, idx);
    }

    private static long Quantize(double value, double invTolerance)
    {
        double scaled = CanonicalizeZero(value * invTolerance);
        double rounded = CanonicalizeZero(Math.Round(scaled));
        return (long)rounded;
    }

    private static MeshData BuildWeldedMesh(List<Vec3> verts, int[] idx)
    {
        // Drop triangles that collapsed to a line/point during welding.
        var keep = new List<int>(idx.Length);
        for (int t = 0; t < idx.Length; t += 3)
        {
            int a = idx[t], b = idx[t + 1], c = idx[t + 2];
            if (a == b || b == c || a == c) continue;
            keep.Add(a); keep.Add(b); keep.Add(c);
        }
        return new MeshData { Vertices = verts.ToArray(), Indices = keep.ToArray() };
    }
}
