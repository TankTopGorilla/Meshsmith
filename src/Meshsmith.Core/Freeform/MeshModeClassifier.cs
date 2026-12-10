using System.Globalization;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Report;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Fast deterministic classifier backing <see cref="ConversionMode.Auto"/>.
/// Distinguishes prismatic/analytic mechanical parts (planes, cylinders, cones, clean spheres and
/// tori) from doubly-curved 3D scans and organic freeform shells.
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

        // Closed, moderate-sized meshes with doubly-curved vertices may still be pure analytic
        // mechanical CAD shapes (spheres, tori, or parts with spherical/toroidal bosses/fillets).
        // Keep large automotive/organic scans (>25k tris) and open shells directly on Freeform.
        if (looksFreeform && openRatio < 0.005 && mesh.TriangleCount <= 25_000)
        {
            if (TryDetectAnalyticMechanicalMesh(mesh, out string analyticReason))
            {
                return new Classification(
                    ConversionMode.Prismatic, flatShare, doublyCurvedShare, openRatio,
                    $"Auto selected Prismatic ({analyticReason})");
            }
        }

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

    /// <summary>Fast analytic pre-check: detects exact spheres, tori, and composite analytic
    /// mechanical CAD models before handing a closed doubly-curved mesh off to Freeform NURBS.</summary>
    private static bool TryDetectAnalyticMechanicalMesh(MeshData mesh, out string reason)
    {
        reason = "";
        double diag = mesh.Diagonal;
        if (diag <= 1e-9) return false;
        double tol = Math.Clamp(2e-4 * diag, 1e-7, 0.5);

        // 1. Single exact analytic sphere
        var sphere = Fitters.FitSphere(mesh.Vertices, tol, diag);
        if (sphere is not null && sphere.Radius >= 0.05 * diag && sphere.FitMax <= tol)
        {
            reason = string.Create(CultureInfo.InvariantCulture,
                $"analytic sphere R={sphere.Radius:0.##} mm");
            return true;
        }

        // 2. Single exact analytic torus (area-weighted vertex normals have slight discrete sagitta
        // tilt on coarse minor rings, so allow up to 0.1% of diagonal while still rejecting organic scans)
        var vNormals = ComputeVertexNormals(mesh);
        double torusTol = Math.Max(tol * 3.0, 0.001 * diag);
        var torus = Fitters.FitTorus(mesh.Vertices, vNormals, torusTol, diag);
        if (torus is not null && torus.FitMax <= torusTol)
        {
            reason = string.Create(CultureInfo.InvariantCulture,
                $"analytic torus R={torus.MajorRadius:0.##}/r={torus.MinorRadius:0.##} mm");
            return true;
        }

        // 3. Composite analytic mechanical part (e.g., planes/cylinders + spherical or toroidal fillets)
        if (mesh.TriangleCount <= 12_000)
        {
            var regions = PrimitiveClassifier.Classify(mesh, new PrimitiveClassifier.Options(tol, 12, 3));
            int usableAnalyticTris = 0;
            foreach (var r in regions)
            {
                if (r.Primitive is not FacetedPrimitive && r.Triangles.Length >= 16)
                    usableAnalyticTris += r.Triangles.Length;
            }
            double usableShare = (double)usableAnalyticTris / Math.Max(1, mesh.TriangleCount);
            if (usableShare >= 0.90)
            {
                reason = string.Create(CultureInfo.InvariantCulture,
                    $"{usableShare * 100:0.0}% analytic mechanical surfaces");
                return true;
            }
        }

        return false;
    }

    private static Vec3[] ComputeVertexNormals(MeshData mesh)
    {
        var normals = new Vec3[mesh.Vertices.Length];
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            int ia = mesh.Indices[t * 3];
            int ib = mesh.Indices[t * 3 + 1];
            int ic = mesh.Indices[t * 3 + 2];
            var cross = Vec3.Cross(mesh.Vertices[ib] - mesh.Vertices[ia], mesh.Vertices[ic] - mesh.Vertices[ia]);
            normals[ia] += cross;
            normals[ib] += cross;
            normals[ic] += cross;
        }
        for (int i = 0; i < normals.Length; i++)
        {
            double len = normals[i].Length;
            normals[i] = len > 1e-12 ? normals[i] / len : new Vec3(0, 0, 1);
        }
        return normals;
    }

    private static double CornerAngle(Vec3 e1, Vec3 e2)
    {
        double l1 = e1.Length, l2 = e2.Length;
        if (l1 < 1e-15 || l2 < 1e-15) return 0.0;
        double cos = Math.Clamp(Vec3.Dot(e1, e2) / (l1 * l2), -1.0, 1.0);
        return Math.Acos(cos);
    }
}
