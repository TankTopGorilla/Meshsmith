using Meshsmith.Core.Geometry;

namespace Meshsmith.Core.Mesh;

public sealed class MeshTopology
{
    private const double SameAngleEpsilonRad = 1e-3;

    /// <summary>[tri*3 + edge] -> neighbour triangle index, or -1.</summary>
    public required int[] Neighbor { get; init; }
    public required bool[] NonManifold { get; init; }
    public int EdgeCount { get; init; }
    public int NonManifoldEdgeCount { get; init; }

    /// <summary>
    /// Unsigned dihedral angle in radians in <c>[0, pi]</c>, computed via
    /// <c>Math.Atan2(|n1 x n2|, n1 · n2)</c> to preserve full floating-point precision near
    /// <c>0°</c> and <c>180°</c> where <c>Math.Acos</c> loses half its digits.
    /// </summary>
    public static double UnsignedDihedralRad(Vec3 n1, Vec3 n2)
    {
        double l1 = n1.Length, l2 = n2.Length;
        if (l1 < 1e-15 || l2 < 1e-15) return 0.0;
        var u1 = n1 / l1;
        var u2 = n2 / l2;
        double sinMag = Vec3.Cross(u1, u2).Length;
        double cosVal = Vec3.Dot(u1, u2);
        return Math.Atan2(sinMag, cosVal);
    }

    /// <summary>
    /// Signed dihedral angle in radians in <c>(-pi, pi]</c> around the directed shared edge
    /// <paramref name="edgeDir"/> (pointing from the shared edge's start vertex to its end vertex
    /// in the orientation of triangle 1), computed via <c>Math.Atan2((n1 x n2) · edgeDir, n1 · n2)</c>.
    /// </summary>
    public static double SignedDihedralRad(Vec3 n1, Vec3 n2, Vec3 edgeDir)
    {
        double l1 = n1.Length, l2 = n2.Length, le = edgeDir.Length;
        if (l1 < 1e-15 || l2 < 1e-15 || le < 1e-15) return 0.0;
        var u1 = n1 / l1;
        var u2 = n2 / l2;
        var ue = edgeDir / le;
        double sinVal = Vec3.Dot(Vec3.Cross(u1, u2), ue);
        double cosVal = Vec3.Dot(u1, u2);
        return Math.Atan2(sinVal, cosVal);
    }

    /// <summary>Unsigned dihedral angle in radians between <paramref name="tri"/> and its neighbour across <paramref name="edge"/>.</summary>
    public double UnsignedDihedralRad(MeshData mesh, int tri, int edge)
    {
        int nb = Neighbor[tri * 3 + edge];
        if (nb < 0) return 0.0;
        return UnsignedDihedralRad(mesh.Normal(tri), mesh.Normal(nb));
    }

    /// <summary>Signed dihedral angle in radians across <paramref name="edge"/> of <paramref name="tri"/>.</summary>
    public double SignedDihedralRad(MeshData mesh, int tri, int edge)
    {
        int nb = Neighbor[tri * 3 + edge];
        if (nb < 0) return 0.0;
        int a = mesh.Indices[tri * 3 + edge];
        int b = mesh.Indices[tri * 3 + (edge + 1) % 3];
        var edgeDir = mesh.Vertices[b] - mesh.Vertices[a];
        return SignedDihedralRad(mesh.Normal(tri), mesh.Normal(nb), edgeDir);
    }

    public static MeshTopology Build(MeshData m)
    {
        int triCount = m.TriangleCount;
        var neighbor = new int[triCount * 3];
        Array.Fill(neighbor, -1);
        var nonManifold = new bool[triCount];

        // Track up to two half-edges inline; promote only edges with >2 incident triangles
        // into the radial fan list so manifold meshes stay allocation-lean.
        var firstUse = new Dictionary<(int Lo, int Hi), (int Tri, int Edge, bool Forward)>(triCount * 3 / 2);
        Dictionary<(int Lo, int Hi), List<(int Tri, int Edge, bool Forward)>>? nonManifoldFans = null;

        for (int t = 0; t < triCount; t++)
        {
            for (int e = 0; e < 3; e++)
            {
                int a = m.Indices[t * 3 + e];
                int b = m.Indices[t * 3 + (e + 1) % 3];
                if (a == b) continue;
                bool forward = a < b;
                var key = forward ? (a, b) : (b, a);

                if (nonManifoldFans is not null && nonManifoldFans.TryGetValue(key, out var fan))
                {
                    fan.Add((t, e, forward));
                    nonManifold[t] = true;
                    continue;
                }

                if (!firstUse.TryGetValue(key, out var first))
                {
                    firstUse[key] = (t, e, forward);
                }
                else if (neighbor[first.Tri * 3 + first.Edge] == -1)
                {
                    neighbor[first.Tri * 3 + first.Edge] = t;
                    neighbor[t * 3 + e] = first.Tri;
                }
                else
                {
                    // Third triangle on this edge: promote to radial fan pairing.
                    int secondTri = neighbor[first.Tri * 3 + first.Edge];
                    int secondEdge = FindEdgeSlot(m, secondTri, key.Item1, key.Item2, out bool secondForward);

                    // Clear naive first-two pairing before radial fan sorting resolves pairs cleanly.
                    neighbor[first.Tri * 3 + first.Edge] = -1;
                    if (secondEdge >= 0) neighbor[secondTri * 3 + secondEdge] = -1;

                    nonManifold[first.Tri] = true;
                    nonManifold[secondTri] = true;
                    nonManifold[t] = true;

                    nonManifoldFans ??= new Dictionary<(int, int), List<(int, int, bool)>>();
                    var list = new List<(int, int, bool)>(4) { first };
                    if (secondEdge >= 0) list.Add((secondTri, secondEdge, secondForward));
                    list.Add((t, e, forward));
                    nonManifoldFans[key] = list;
                }
            }
        }

        int nonManifoldEdgeCount = 0;
        if (nonManifoldFans is not null)
        {
            nonManifoldEdgeCount = nonManifoldFans.Count;
            foreach (var (edgeKey, incident) in nonManifoldFans)
                PairRadialFan(m, edgeKey.Lo, edgeKey.Hi, incident, neighbor);
        }

        return new MeshTopology
        {
            Neighbor = neighbor,
            NonManifold = nonManifold,
            EdgeCount = firstUse.Count,
            NonManifoldEdgeCount = nonManifoldEdgeCount
        };
    }

    private static int FindEdgeSlot(MeshData m, int tri, int lo, int hi, out bool forward)
    {
        for (int e = 0; e < 3; e++)
        {
            int a = m.Indices[tri * 3 + e];
            int b = m.Indices[tri * 3 + (e + 1) % 3];
            if (a == lo && b == hi) { forward = true; return e; }
            if (a == hi && b == lo) { forward = false; return e; }
        }
        forward = false;
        return -1;
    }

    /// <summary>
    /// Cyclically orders triangles sharing a non-manifold edge around the edge vector
    /// <c>lo -> hi</c>. For closed outward-oriented bodies touching along a knife edge, each body's
    /// angular wedge is bounded clockwise by a backward (<c>hi -> lo</c>) triangle and
    /// counterclockwise by the next forward (<c>lo -> hi</c>) triangle. Pairing each backward
    /// half-edge with its immediate counterclockwise forward half-edge keeps distinct touching
    /// bodies separated cleanly.
    /// </summary>
    private static void PairRadialFan(
        MeshData m, int lo, int hi,
        List<(int Tri, int Edge, bool Forward)> incident,
        int[] neighbor)
    {
        if (incident.Count < 2) return;

        var pLo = m.Vertices[lo];
        var pHi = m.Vertices[hi];
        var edgeVec = pHi - pLo;
        double edgeLen = edgeVec.Length;
        if (edgeLen < 1e-15) return;
        var edgeDir = edgeVec / edgeLen;

        var helper = Math.Abs(edgeDir.Z) < 0.9 ? new Vec3(0, 0, 1) : new Vec3(1, 0, 0);
        var uAxis = Vec3.Cross(helper, edgeDir).Normalized();
        var vAxis = Vec3.Cross(edgeDir, uAxis).Normalized();

        var entries = new (int Tri, int Edge, bool Forward, double Angle, bool Valid)[incident.Count];
        for (int i = 0; i < incident.Count; i++)
        {
            var (t, e, fwd) = incident[i];
            int opp = m.Indices[t * 3 + (e + 2) % 3];
            var rel = m.Vertices[opp] - pLo;
            var radial = rel - edgeDir * Vec3.Dot(rel, edgeDir);
            double rLen = radial.Length;
            double angle = rLen > 1e-15
                ? Math.Atan2(Vec3.Dot(radial, vAxis), Vec3.Dot(radial, uAxis))
                : 0.0;
            entries[i] = (t, e, fwd, angle, rLen > 1e-15);
        }

        // Order cyclically around edgeDir; when two fins share virtually the same radial plane
        // (e.g. two bodies sharing a coplanar wall along a knife edge), place Forward (closing the
        // preceding wedge) before Backward (opening the next wedge).
        Array.Sort(entries, static (a, b) =>
        {
            double diff = a.Angle - b.Angle;
            if (Math.Abs(diff) > SameAngleEpsilonRad) return diff < 0 ? -1 : 1;
            if (a.Forward != b.Forward) return a.Forward ? -1 : 1;
            return a.Tri.CompareTo(b.Tri);
        });

        int count = entries.Length;
        var paired = new bool[count];

        // Primary pass: pair adjacent cyclic (Backward -> next Forward) entries enclosing each solid wedge.
        for (int i = 0; i < count; i++)
        {
            if (paired[i] || entries[i].Forward) continue;
            int next = (i + 1) % count;
            if (paired[next] || !entries[next].Forward) continue;

            paired[i] = true;
            paired[next] = true;
            var a = entries[i];
            var b = entries[next];
            neighbor[a.Tri * 3 + a.Edge] = b.Tri;
            neighbor[b.Tri * 3 + b.Edge] = a.Tri;
        }

        // Secondary pass for odd/T-junction fans (e.g. 2 opposing faces + 1 stray fin):
        // pair any remaining Backward half-edge with the nearest unpaired Forward half-edge
        // advancing counterclockwise around the edge.
        for (int i = 0; i < count; i++)
        {
            if (paired[i] || entries[i].Forward) continue;
            for (int step = 1; step < count; step++)
            {
                int j = (i + step) % count;
                if (paired[j] || !entries[j].Forward) continue;
                paired[i] = true;
                paired[j] = true;
                var a = entries[i];
                var b = entries[j];
                neighbor[a.Tri * 3 + a.Edge] = b.Tri;
                neighbor[b.Tri * 3 + b.Edge] = a.Tri;
                break;
            }
        }
    }
}
