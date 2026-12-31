using System.Globalization;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Fit;

public sealed record ScanAwarePreprocessResult(
    MeshData Mesh,
    Vec3[] SmoothedNormals,
    double EffectiveToleranceMm,
    bool Applied,
    int BilateralPasses,
    int DecimatedFromTriangles,
    string Summary);

/// <summary>
/// Feature-preserving scan preprocessor for the Prismatic pipeline:
/// clean CAD meshes bypass with zero overhead; noisy 3D scans optionally run feature-preserving
/// decimation, crease-locked bilateral normal smoothing, gentle Sun/Zheng normal-guided vertex
/// integration (with open boundaries locked and displacement capped), and adaptive noise-scaled
/// tolerance selection.
/// </summary>
public static class ScanAwarePrismaticPreprocessor
{
    private const int DefaultBilateralPasses = 3;
    private const int DefaultVertexIntegrationPasses = 2;

    public static ScanAwarePreprocessResult Prepare(
        MeshData mesh,
        MeshDnaProfile profile,
        double? toleranceOverride = null,
        bool? forceScanAware = null,
        int maxScanTriangles = 60_000,
        double creaseAngleDeg = 35.0,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        ArgumentNullException.ThrowIfNull(profile);
        cancellationToken.ThrowIfCancellationRequested();

        double diag = mesh.Diagonal;
        if (!double.IsFinite(diag) || diag < 0.0) diag = 0.0;
        double cadTol = diag > 0.0 ? Math.Clamp(2e-4 * diag, 1e-7, 0.5) : 1e-7;

        double? validOverride = toleranceOverride is { } ov && double.IsFinite(ov) && ov > 0.0 ? ov : null;

        // Zero-overhead clean-CAD bypass.
        if (forceScanAware == false || (forceScanAware != true && !profile.IsNoisyScan) || mesh.TriangleCount == 0)
        {
            double bypassTol = validOverride ?? cadTol;
            var rawNormals = ComputeTriangleNormals(mesh);
            string bypassSummary = string.Format(
                CultureInfo.InvariantCulture,
                "Clean-CAD bypass: {0} tris untouched, tol={1:G4} mm",
                mesh.TriangleCount,
                bypassTol);
            return new ScanAwarePreprocessResult(
                Mesh: mesh,
                SmoothedNormals: rawNormals,
                EffectiveToleranceMm: bypassTol,
                Applied: false,
                BilateralPasses: 0,
                DecimatedFromTriangles: 0,
                Summary: bypassSummary);
        }

        double safeCreaseDeg = double.IsFinite(creaseAngleDeg)
            ? Math.Clamp(creaseAngleDeg, 5.0, 175.0)
            : 35.0;
        double creaseRad = safeCreaseDeg * Math.PI / 180.0;

        MeshData working = mesh;
        int decimatedFrom = 0;
        if (maxScanTriangles > 0 && working.TriangleCount > maxScanTriangles)
        {
            cancellationToken.ThrowIfCancellationRequested();
            decimatedFrom = working.TriangleCount;
            working = Decimator.Decimate(
                working,
                maxScanTriangles,
                repair: null,
                preserveFeatureEdges: true,
                featureCreaseAngleDeg: safeCreaseDeg);
        }

        diag = working.Diagonal;
        if (!double.IsFinite(diag) || diag < 0.0) diag = 0.0;
        cadTol = diag > 0.0 ? Math.Clamp(2e-4 * diag, 1e-7, 0.5) : 1e-7;

        double estNoiseMm = double.IsFinite(profile.EstimatedNoiseMm) && profile.EstimatedNoiseMm > 0.0
            ? profile.EstimatedNoiseMm
            : 0.0;
        double maxScanTol = Math.Max(cadTol, 0.004 * diag);
        double effectiveTol = validOverride ?? Math.Max(cadTol, Math.Clamp(2.5 * estNoiseMm, cadTol, maxScanTol));

        int triCount = working.TriangleCount;
        int vertCount = working.Vertices.Length;
        if (triCount == 0 || vertCount == 0)
        {
            return new ScanAwarePreprocessResult(
                Mesh: working,
                SmoothedNormals: Array.Empty<Vec3>(),
                EffectiveToleranceMm: effectiveTol,
                Applied: true,
                BilateralPasses: 0,
                DecimatedFromTriangles: decimatedFrom,
                Summary: "Scan-aware preprocess: empty mesh");
        }

        var topo = MeshTopology.Build(working);
        var vertFaces = BuildVertexFaces(working);
        var boundaryVerts = FindOpenBoundaryVertices(working, topo);

        // Precompute initial per-triangle geometry and lock sharp creases / open boundaries.
        var centroids = new Vec3[triCount];
        var areas = new double[triCount];
        var normals = new Vec3[triCount];
        ComputeFaceGeometry(working, centroids, areas, normals);

        double sigmaS = EstimateSpatialScale(centroids, topo);
        // Characteristic range kernel width: half the crease chord length (~0.5 * 2 * sin(crease/2)).
        double sigmaR = Math.Max(0.05, Math.Sin(0.5 * creaseRad));

        var creaseEdges = FindCreaseAndBoundaryEdges(normals, topo, creaseRad);

        // 1) Feature-preserving bilateral normal smoothing (3 passes).
        int bilateralPasses = DefaultBilateralPasses;
        var smoothedNormals = RunBilateralNormalSmoothing(
            working, topo, vertFaces, centroids, areas, normals, creaseEdges,
            creaseRad, sigmaS, sigmaR, bilateralPasses, cancellationToken);

        // 2) Gentle Sun/Zheng normal-guided vertex position integration (2 passes),
        // locking open boundary vertices and capping displacement to <= 2 * max(noise, 0.002 * diag).
        double maxDisp = 2.0 * Math.Max(estNoiseMm, 0.002 * diag);
        if (!double.IsFinite(maxDisp) || maxDisp < 0.0) maxDisp = 0.0;

        var updatedVerts = IntegrateVertices(
            working, vertFaces, boundaryVerts, smoothedNormals,
            maxDisp, DefaultVertexIntegrationPasses, cancellationToken);

        var processedMesh = new MeshData
        {
            Vertices = updatedVerts,
            Indices = working.Indices
        };

        // Recompute clean unit normals aligned with the updated vertex positions (1 final light
        // crease-locked bilateral pass eliminates any residual per-triangle jitter).
        ComputeFaceGeometry(processedMesh, centroids, areas, normals);
        var finalNormals = RunBilateralNormalSmoothing(
            processedMesh, topo, vertFaces, centroids, areas, normals, creaseEdges,
            creaseRad, sigmaS, sigmaR, passes: 1, cancellationToken);

        string summary = string.Format(
            CultureInfo.InvariantCulture,
            "Scan-aware preprocess: {0} tris{1}, {2} bilateral passes, crease={3:F1} deg, tol={4:G4} mm (estNoise={5:G4} mm)",
            processedMesh.TriangleCount,
            decimatedFrom > 0 ? string.Format(CultureInfo.InvariantCulture, " (decimated from {0})", decimatedFrom) : string.Empty,
            bilateralPasses,
            safeCreaseDeg,
            effectiveTol,
            estNoiseMm);

        return new ScanAwarePreprocessResult(
            Mesh: processedMesh,
            SmoothedNormals: finalNormals,
            EffectiveToleranceMm: effectiveTol,
            Applied: true,
            BilateralPasses: bilateralPasses,
            DecimatedFromTriangles: decimatedFrom,
            Summary: summary);
    }

    private static Vec3[] ComputeTriangleNormals(MeshData mesh)
    {
        int n = mesh.TriangleCount;
        var normals = new Vec3[n];
        for (int t = 0; t < n; t++)
        {
            var nrm = mesh.Normal(t);
            normals[t] = nrm.IsFinite ? nrm : Vec3.Zero;
        }
        return normals;
    }

    private static void ComputeFaceGeometry(MeshData mesh, Vec3[] centroids, double[] areas, Vec3[] normals)
    {
        int n = mesh.TriangleCount;
        var verts = mesh.Vertices;
        var idx = mesh.Indices;
        for (int t = 0; t < n; t++)
        {
            int b = t * 3;
            var a = verts[idx[b]];
            var p = verts[idx[b + 1]];
            var c = verts[idx[b + 2]];
            centroids[t] = (a + p + c) / 3.0;
            var cross = Vec3.Cross(p - a, c - a);
            double len = cross.Length;
            if (double.IsFinite(len) && len > 1e-15)
            {
                areas[t] = 0.5 * len;
                normals[t] = cross / len;
            }
            else
            {
                areas[t] = 0.0;
                normals[t] = Vec3.Zero;
            }
        }
    }

    private static List<int>[] BuildVertexFaces(MeshData mesh)
    {
        int vertCount = mesh.Vertices.Length;
        var vf = new List<int>[vertCount];
        for (int i = 0; i < vertCount; i++) vf[i] = new List<int>(6);
        int triCount = mesh.TriangleCount;
        var idx = mesh.Indices;
        for (int t = 0; t < triCount; t++)
        {
            int b = t * 3;
            vf[idx[b]].Add(t);
            vf[idx[b + 1]].Add(t);
            vf[idx[b + 2]].Add(t);
        }
        return vf;
    }

    private static bool[] FindOpenBoundaryVertices(MeshData mesh, MeshTopology topo)
    {
        var isBoundary = new bool[mesh.Vertices.Length];
        int triCount = mesh.TriangleCount;
        var idx = mesh.Indices;
        for (int t = 0; t < triCount; t++)
        {
            for (int e = 0; e < 3; e++)
            {
                if (topo.Neighbor[t * 3 + e] >= 0) continue;
                isBoundary[idx[t * 3 + e]] = true;
                isBoundary[idx[t * 3 + (e + 1) % 3]] = true;
            }
        }
        return isBoundary;
    }

    private static bool[] FindCreaseAndBoundaryEdges(Vec3[] normals, MeshTopology topo, double creaseRad)
    {
        int n = normals.Length;
        var locked = new bool[n * 3];
        for (int t = 0; t < n; t++)
        {
            var nt = normals[t];
            for (int e = 0; e < 3; e++)
            {
                int slot = t * 3 + e;
                int nb = topo.Neighbor[slot];
                if (nb < 0)
                {
                    locked[slot] = true;
                    continue;
                }
                if (MeshTopology.UnsignedDihedralRad(nt, normals[nb]) >= creaseRad)
                    locked[slot] = true;
            }
        }
        return locked;
    }

    private static double EstimateSpatialScale(Vec3[] centroids, MeshTopology topo)
    {
        int n = centroids.Length;
        double sum = 0.0;
        int count = 0;
        for (int t = 0; t < n; t++)
        {
            var ct = centroids[t];
            for (int e = 0; e < 3; e++)
            {
                int nb = topo.Neighbor[t * 3 + e];
                if (nb <= t) continue;
                double d = (centroids[nb] - ct).Length;
                if (double.IsFinite(d) && d > 1e-12)
                {
                    sum += d;
                    count++;
                }
            }
        }
        return count > 0 ? Math.Max(sum / count, 1e-6) : 1.0;
    }

    private static Vec3[] RunBilateralNormalSmoothing(
        MeshData mesh,
        MeshTopology topo,
        List<int>[] vertFaces,
        Vec3[] centroids,
        double[] areas,
        Vec3[] initialNormals,
        bool[] creaseEdges,
        double creaseRad,
        double sigmaS,
        double sigmaR,
        int passes,
        CancellationToken cancellationToken)
    {
        int triCount = mesh.TriangleCount;
        var cur = (Vec3[])initialNormals.Clone();
        var next = new Vec3[triCount];
        var stamp = new int[triCount];
        int currentStamp = 0;

        double invTwoSigmaS2 = 1.0 / (2.0 * sigmaS * sigmaS);
        double invTwoSigmaR2 = 1.0 / (2.0 * sigmaR * sigmaR);
        double cosCrease = Math.Cos(creaseRad);
        var idx = mesh.Indices;

        for (int pass = 0; pass < passes; pass++)
        {
            cancellationToken.ThrowIfCancellationRequested();

            for (int t = 0; t < triCount; t++)
            {
                var nt = cur[t];
                if (nt.Length < 0.5)
                {
                    next[t] = nt;
                    continue;
                }

                // Stamp self and direct crease-locked edge neighbors so we never blend across creases.
                currentStamp++;
                if (currentStamp == int.MaxValue)
                {
                    Array.Clear(stamp);
                    currentStamp = 1;
                }
                stamp[t] = currentStamp;

                for (int e = 0; e < 3; e++)
                {
                    if (!creaseEdges[t * 3 + e]) continue;
                    int nb = topo.Neighbor[t * 3 + e];
                    if (nb >= 0) stamp[nb] = currentStamp;
                }

                double selfWeight = Math.Max(areas[t], 1e-12);
                var accum = nt * selfWeight;
                var ct = centroids[t];
                int triBase = t * 3;

                for (int corner = 0; corner < 3; corner++)
                {
                    var ring = vertFaces[idx[triBase + corner]];
                    for (int k = 0; k < ring.Count; k++)
                    {
                        int nb = ring[k];
                        if (stamp[nb] == currentStamp) continue;
                        stamp[nb] = currentStamp;

                        var nNb = cur[nb];
                        if (nNb.Length < 0.5) continue;

                        // Strictly refuse blending across creases >= creaseAngleDeg.
                        double dot = Vec3.Dot(nt, nNb);
                        if (dot < cosCrease) continue;

                        var dc = centroids[nb] - ct;
                        double dist2 = Vec3.Dot(dc, dc);
                        var dn = nNb - nt;
                        double dn2 = Vec3.Dot(dn, dn);

                        double ws = Math.Exp(-dist2 * invTwoSigmaS2);
                        double wr = Math.Exp(-dn2 * invTwoSigmaR2);
                        double w = Math.Max(areas[nb], 1e-12) * ws * wr;
                        if (double.IsFinite(w) && w > 0.0)
                            accum += nNb * w;
                    }
                }

                var unit = accum.Normalized();
                next[t] = unit.IsFinite && unit.Length > 0.5 ? unit : nt;
            }

            (cur, next) = (next, cur);
        }

        return cur;
    }

    private static Vec3[] IntegrateVertices(
        MeshData mesh,
        List<int>[] vertFaces,
        bool[] boundaryVerts,
        Vec3[] targetNormals,
        double maxDisp,
        int passes,
        CancellationToken cancellationToken)
    {
        int vertCount = mesh.Vertices.Length;
        var orig = mesh.Vertices;
        var cur = (Vec3[])orig.Clone();
        var next = new Vec3[vertCount];
        var idx = mesh.Indices;
        double maxDisp2 = maxDisp * maxDisp;

        for (int pass = 0; pass < passes; pass++)
        {
            cancellationToken.ThrowIfCancellationRequested();

            for (int vi = 0; vi < vertCount; vi++)
            {
                var p = cur[vi];
                if (boundaryVerts[vi] || !p.IsFinite || maxDisp <= 0.0)
                {
                    next[vi] = p;
                    continue;
                }

                var faces = vertFaces[vi];
                if (faces.Count == 0)
                {
                    next[vi] = p;
                    continue;
                }

                // Sun et al. (2007) / Zheng et al. (2011) normal-guided vertex update:
                // projects centroid offsets onto each incident face's smoothed normal so flat
                // regions denoise along their normal and 90-deg creases converge to the exact
                // intersection line without rounding.
                var stepSum = Vec3.Zero;
                double weightSum = 0.0;
                for (int k = 0; k < faces.Count; k++)
                {
                    int t = faces[k];
                    var nt = targetNormals[t];
                    if (nt.Length < 0.5) continue;

                    int b = t * 3;
                    var a = cur[idx[b]];
                    var q = cur[idx[b + 1]];
                    var c = cur[idx[b + 2]];
                    double area = Vec3.Cross(q - a, c - a).Length * 0.5;
                    if (!double.IsFinite(area) || area <= 1e-15) continue;

                    var cent = (a + q + c) / 3.0;
                    double proj = Vec3.Dot(cent - p, nt);
                    stepSum += nt * (area * proj);
                    weightSum += area;
                }

                if (weightSum <= 1e-15)
                {
                    next[vi] = p;
                    continue;
                }

                // Damped step (0.75) keeps sharp corners stable without overshoot.
                var cand = p + (stepSum / weightSum) * 0.75;
                if (!cand.IsFinite)
                {
                    next[vi] = p;
                    continue;
                }

                // Cap total cumulative displacement from the original vertex position.
                var totalDisp = cand - orig[vi];
                double disp2 = Vec3.Dot(totalDisp, totalDisp);
                if (disp2 > maxDisp2 && disp2 > 1e-24)
                    cand = orig[vi] + totalDisp * (maxDisp / Math.Sqrt(disp2));

                // Guard against folding/inverting any incident triangle.
                if (WouldInvertIncidentTriangle(vi, cand, cur, idx, faces, targetNormals))
                {
                    var half = p + (cand - p) * 0.5;
                    next[vi] = WouldInvertIncidentTriangle(vi, half, cur, idx, faces, targetNormals) ? p : half;
                }
                else
                {
                    next[vi] = cand;
                }
            }

            (cur, next) = (next, cur);
        }

        return cur;
    }

    private static bool WouldInvertIncidentTriangle(
        int vi, Vec3 candPos, Vec3[] verts, int[] idx, List<int> faces, Vec3[] targetNormals)
    {
        for (int k = 0; k < faces.Count; k++)
        {
            int t = faces[k];
            var refN = targetNormals[t];
            if (refN.Length < 0.5) continue;

            int b = t * 3;
            int i0 = idx[b], i1 = idx[b + 1], i2 = idx[b + 2];
            var p0 = i0 == vi ? candPos : verts[i0];
            var p1 = i1 == vi ? candPos : verts[i1];
            var p2 = i2 == vi ? candPos : verts[i2];
            var cross = Vec3.Cross(p1 - p0, p2 - p0);
            double len = cross.Length;
            if (!double.IsFinite(len) || len <= 1e-15) return true;
            if (Vec3.Dot(cross / len, refN) < 0.15) return true;
        }
        return false;
    }
}
