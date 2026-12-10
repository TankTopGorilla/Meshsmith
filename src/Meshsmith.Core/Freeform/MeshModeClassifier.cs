using System.Globalization;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Fast deterministic classifier backing <see cref="ConversionMode.Auto"/>.
/// Distinguishes prismatic/developable mechanical parts (planes, cylinders, cones — zero Gaussian
/// curvature on smooth interiors) from doubly-curved 3D scans and organic freeform shells.
/// </summary>
public static class MeshModeClassifier
{
    public sealed record Classification(
        ConversionMode Mode,
        double FlatEdgeShare,
        double DoublyCurvedSmoothVertexShare,
        double OpenEdgeRatio,
        string Reason);

    public static Classification Classify(MeshData mesh)
    {
        if (mesh.TriangleCount < 200 || mesh.Vertices.Length < 100)
        {
            return new Classification(
                ConversionMode.Prismatic, 1.0, 0.0, 0.0,
                $"Auto selected Prismatic ({mesh.TriangleCount} triangles is a low-poly CAD mesh)");
        }

        // 1. Edge dihedral & openness stats
        var edgeTris = new Dictionary<(int, int), (int T0, int T1)>(mesh.TriangleCount * 2);
        var triNormals = new Vec3[mesh.TriangleCount];
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            triNormals[t] = mesh.Normal(t);
            int a = mesh.Indices[t * 3], b = mesh.Indices[t * 3 + 1], c = mesh.Indices[t * 3 + 2];
            Add(a, b, t); Add(b, c, t); Add(c, a, t);
        }

        void Add(int u, int v, int t)
        {
            var k = u < v ? (u, v) : (v, u);
            if (!edgeTris.TryGetValue(k, out var pair)) edgeTris[k] = (t, -1);
            else if (pair.T1 == -1) edgeTris[k] = (pair.T0, t);
        }

        var isSharpOrBoundary = new bool[mesh.Vertices.Length];
        double cosFlat = Math.Cos(0.5 * Math.PI / 180.0);
        double cosSharp = Math.Cos(25.0 * Math.PI / 180.0);
        int openEdges = 0, interiorEdges = 0, flatEdges = 0;

        foreach (var ((u, v), (t0, t1)) in edgeTris)
        {
            if (t1 < 0)
            {
                openEdges++;
                isSharpOrBoundary[u] = true;
                isSharpOrBoundary[v] = true;
                continue;
            }
            interiorEdges++;
            double dot = Vec3.Dot(triNormals[t0], triNormals[t1]);
            if (dot >= cosFlat) flatEdges++;
            if (dot < cosSharp)
            {
                isSharpOrBoundary[u] = true;
                isSharpOrBoundary[v] = true;
            }
        }

        double openRatio = (double)openEdges / Math.Max(1, edgeTris.Count);
        double flatShare = (double)flatEdges / Math.Max(1, interiorEdges);

        // 2. Discrete Gaussian curvature |2*pi - sum(theta)| on smooth interior vertices.
        // Planes, cylinders, and cones are developable (K == 0 everywhere on smooth interiors),
        // whereas doubly-curved bumpers, spheres, toruses, and raw 3D scans have non-zero |K|.
        var angleSum = new double[mesh.Vertices.Length];
        var vUsed = new bool[mesh.Vertices.Length];
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            int ia = mesh.Indices[t * 3], ib = mesh.Indices[t * 3 + 1], ic = mesh.Indices[t * 3 + 2];
            vUsed[ia] = vUsed[ib] = vUsed[ic] = true;
            var a = mesh.Vertices[ia]; var b = mesh.Vertices[ib]; var c = mesh.Vertices[ic];
            angleSum[ia] += CornerAngle(b - a, c - a);
            angleSum[ib] += CornerAngle(c - b, a - b);
            angleSum[ic] += CornerAngle(a - c, b - c);
        }

        int smoothInterior = 0, doublyCurved = 0;
        const double TwoPi = 2.0 * Math.PI;
        for (int v = 0; v < mesh.Vertices.Length; v++)
        {
            if (!vUsed[v] || isSharpOrBoundary[v]) continue;
            smoothInterior++;
            if (Math.Abs(TwoPi - angleSum[v]) > 0.002)
                doublyCurved++;
        }

        double doublyCurvedShare = (double)doublyCurved / Math.Max(1, smoothInterior);

        // Decision: Freeform when doubly-curved smooth surface is significant (developable prismatic
        // primitives — planes, cylinders, cones, washers — measure ~0.000) OR it is a large open organic scan.
        bool looksFreeform =
            (smoothInterior >= 100 && doublyCurvedShare >= 0.10 && flatShare < 0.48) ||
            (mesh.TriangleCount >= 5_000 && openRatio > 0.003 && flatShare < 0.45);

        if (looksFreeform)
        {
            return new Classification(
                ConversionMode.Freeform, flatShare, doublyCurvedShare, openRatio,
                string.Create(CultureInfo.InvariantCulture,
                    $"Auto selected Freeform NURBS (doubly-curved={doublyCurvedShare * 100:0.0}%, flat={flatShare * 100:0.0}%, open={openRatio * 100:0.0}%)"));
        }

        return new Classification(
            ConversionMode.Prismatic, flatShare, doublyCurvedShare, openRatio,
            string.Create(CultureInfo.InvariantCulture,
                $"Auto selected Prismatic (flat={flatShare * 100:0.0}%, doubly-curved={doublyCurvedShare * 100:0.0}%)"));
    }

    private static double CornerAngle(Vec3 e1, Vec3 e2)
    {
        double l1 = e1.Length, l2 = e2.Length;
        if (l1 < 1e-15 || l2 < 1e-15) return 0.0;
        double cos = Math.Clamp(Vec3.Dot(e1, e2) / (l1 * l2), -1.0, 1.0);
        return Math.Acos(cos);
    }
}
