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
        string Reason,
        double CoplanarEdgeShare = 0.0,
        bool LooksCadTessellated = false,
        List<ClassifiedRegion>? PreclassifiedRegions = null,
        double PreclassifiedTolerance = 0.0);

    public static Classification Classify(
        MeshData mesh,
        CancellationToken cancellationToken = default,
        double? toleranceOverride = null)
    {
        cancellationToken.ThrowIfCancellationRequested();

        if (mesh.TriangleCount < 200 || mesh.Vertices.Length < 100)
        {
            return new Classification(
                ConversionMode.Prismatic, 1.0, 0.0, 0.0,
                $"Auto selected Prismatic ({mesh.TriangleCount} triangles is a low-poly CAD mesh)");
        }

        // 1. Edge dihedral, openness, and clean-room CAD-tessellation coplanarity stats.
        var (bMin, bMax) = mesh.Bounds();
        double diag = mesh.Diagonal;
        double maxCoord = Math.Max(
            Math.Max(Math.Abs(bMin.X), Math.Abs(bMax.X)),
            Math.Max(
                Math.Max(Math.Abs(bMin.Y), Math.Abs(bMax.Y)),
                Math.Max(Math.Abs(bMin.Z), Math.Abs(bMax.Z))));
        // Float32 rounding band (~2e-7 * (maxCoord + diag)): exact CAD exports share planar
        // faces and triangulated quad diagonals within this tolerance, while noisy 3D scans do not.
        double coplanarTol = 2e-7 * (maxCoord + diag);

        var edgeTris = new Dictionary<(int, int), (int T0, int T1)>(mesh.TriangleCount * 2);
        var triNormals = new Vec3[mesh.TriangleCount];
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            if ((t & 1023) == 0) cancellationToken.ThrowIfCancellationRequested();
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
        int nonSliverPairs = 0, coplanarPairs = 0;

        int edgeIter = 0;
        foreach (var ((u, v), (t0, t1)) in edgeTris)
        {
            if ((edgeIter++ & 1023) == 0) cancellationToken.ThrowIfCancellationRequested();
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

            // Coplanar adjacent triangle test (rejecting slivers where |e1 x e2| <= 1e-3 * |e1| * |e2|).
            int a0 = mesh.Indices[t0 * 3], b0 = mesh.Indices[t0 * 3 + 1], c0 = mesh.Indices[t0 * 3 + 2];
            var e1 = mesh.Vertices[b0] - mesh.Vertices[a0];
            var e2 = mesh.Vertices[c0] - mesh.Vertices[a0];
            var cr = Vec3.Cross(e1, e2);
            double lc = cr.Length;
            if (lc > 1e-3 * e1.Length * e2.Length)
            {
                int a1 = mesh.Indices[t1 * 3], b1 = mesh.Indices[t1 * 3 + 1], c1 = mesh.Indices[t1 * 3 + 2];
                int opp = (a1 != u && a1 != v) ? a1 : (b1 != u && b1 != v) ? b1 : c1;
                if (opp != u && opp != v)
                {
                    nonSliverPairs++;
                    double dist = Math.Abs(Vec3.Dot(mesh.Vertices[opp] - mesh.Vertices[u], cr / lc));
                    if (dist <= coplanarTol) coplanarPairs++;
                }
            }
        }

        double openRatio = (double)openEdges / Math.Max(1, edgeTris.Count);
        double flatShare = (double)flatEdges / Math.Max(1, interiorEdges);
        double coplanarEdgeShare = (double)coplanarPairs / Math.Max(1, nonSliverPairs);
        bool looksCadTessellated = nonSliverPairs >= 24 && coplanarEdgeShare >= 0.15;

        // 2. Discrete Gaussian curvature |2*pi - sum(theta)| on smooth interior vertices.
        // Planes, cylinders, and cones are developable (K == 0 everywhere on smooth interiors),
        // whereas doubly-curved bumpers, spheres, toruses, and raw 3D scans have non-zero |K|.
        var angleSum = new double[mesh.Vertices.Length];
        var vUsed = new bool[mesh.Vertices.Length];
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            if ((t & 1023) == 0) cancellationToken.ThrowIfCancellationRequested();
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

        // Closed, moderate-sized meshes with doubly-curved vertices may still be analytic mechanical
        // CAD parts (spheres, tori, barbed/filleted fittings, or chamfered brackets).
        // Keep large automotive/organic scans (>25k tris) and open shells directly on Freeform.
        if (looksFreeform && openRatio < 0.005 && mesh.TriangleCount <= 25_000)
        {
            if (TryDetectAnalyticMechanicalMesh(
                    mesh, coplanarEdgeShare, looksCadTessellated, toleranceOverride, cancellationToken,
                    out string analyticReason, out var preclassified, out double preclassifiedTol))
            {
                return new Classification(
                    ConversionMode.Prismatic, flatShare, doublyCurvedShare, openRatio,
                    $"Auto selected Prismatic ({analyticReason})",
                    coplanarEdgeShare, looksCadTessellated, preclassified, preclassifiedTol);
            }
        }

        if (looksFreeform)
        {
            return new Classification(
                ConversionMode.Freeform, flatShare, doublyCurvedShare, openRatio,
                string.Create(CultureInfo.InvariantCulture,
                    $"Auto selected Freeform NURBS (doubly-curved={doublyCurvedShare * 100:0.0}%, flat={flatShare * 100:0.0}%, coplanar={coplanarEdgeShare * 100:0.0}%, open={openRatio * 100:0.0}%)"),
                coplanarEdgeShare, looksCadTessellated);
        }

        return new Classification(
            ConversionMode.Prismatic, flatShare, doublyCurvedShare, openRatio,
            string.Create(CultureInfo.InvariantCulture,
                $"Auto selected Prismatic (flat={flatShare * 100:0.0}%, coplanar={coplanarEdgeShare * 100:0.0}%, doubly-curved={doublyCurvedShare * 100:0.0}%)"),
            coplanarEdgeShare, looksCadTessellated);
    }

    /// <summary>Fast analytic pre-check: detects exact spheres, tori, and composite analytic
    /// mechanical CAD models (including parts with small conical/filleted rings) before handing
    /// a closed doubly-curved mesh off to Freeform NURBS.</summary>
    private static bool TryDetectAnalyticMechanicalMesh(
        MeshData mesh,
        double coplanarEdgeShare,
        bool looksCadTessellated,
        double? toleranceOverride,
        CancellationToken cancellationToken,
        out string reason,
        out List<ClassifiedRegion>? preclassifiedRegions,
        out double preclassifiedTolerance)
    {
        reason = "";
        preclassifiedRegions = null;
        preclassifiedTolerance = 0.0;

        cancellationToken.ThrowIfCancellationRequested();
        double diag = mesh.Diagonal;
        if (diag <= 1e-9) return false;
        double tol = toleranceOverride ?? Math.Clamp(2e-4 * diag, 1e-7, 0.5);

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

        // 3. Composite analytic mechanical part (e.g., planes/cylinders/cones + small conical or
        //    toroidal fillet rings). Reuse the resulting regions in ConversionPipeline when accepted.
        int maxCompositeTris = looksCadTessellated ? 25_000 : 15_000;
        if (mesh.TriangleCount <= maxCompositeTris)
        {
            var regions = PrimitiveClassifier.Classify(mesh, new PrimitiveClassifier.Options(tol, 12, 3), cancellationToken);
            int usableAnalyticTris = 0;
            double usableAnalyticArea = 0.0;
            int analyticTris = 0;
            double totalArea = 0.0;
            double analyticArea = 0.0;

            foreach (var r in regions)
            {
                totalArea += r.Area;
                if (r.Primitive is not FacetedPrimitive)
                {
                    analyticTris += r.Triangles.Length;
                    analyticArea += r.Area;
                    if (r.Triangles.Length >= 16 || (r.Primitive is PlanePrimitive && r.Triangles.Length >= 2))
                    {
                        usableAnalyticTris += r.Triangles.Length;
                        usableAnalyticArea += r.Area;
                    }
                }
            }

            double usableShare = (double)usableAnalyticTris / Math.Max(1, mesh.TriangleCount);
            double usableAreaShare = totalArea > 1e-12 ? usableAnalyticArea / totalArea : 0.0;
            double analyticTriShare = (double)analyticTris / Math.Max(1, mesh.TriangleCount);
            double analyticAreaShare = totalArea > 1e-12 ? analyticArea / totalArea : 0.0;

            bool highAnalytic = usableShare >= 0.85 || usableAreaShare >= 0.85;
            bool cadMechanical = looksCadTessellated && (analyticAreaShare >= 0.50 || analyticTriShare >= 0.50);

            if (highAnalytic || cadMechanical)
            {
                preclassifiedRegions = regions;
                preclassifiedTolerance = tol;
                double reportedPct = Math.Max(analyticAreaShare, analyticTriShare) * 100.0;
                reason = string.Create(CultureInfo.InvariantCulture,
                    $"{reportedPct:0.0}% analytic mechanical surfaces (coplanar={coplanarEdgeShare * 100:0.0}%)");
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
