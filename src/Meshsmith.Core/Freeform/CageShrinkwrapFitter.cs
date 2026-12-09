using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Iteratively optimizes quad control-cage vertex positions so the exact Catmull-Clark limit surface
/// sits directly on the cleaned high-resolution target scan, while locking open boundary vertices to
/// the scan's true boundary contours.
/// </summary>
public static class CageShrinkwrapFitter
{
    public static void Fit(
        QuadMesh qm,
        MeshData targetMesh,
        SpatialSurfaceIndex targetIndex,
        HashSet<(int, int)>? creaseEdges = null,
        int iterations = 9,
        double initialOmega = 0.78,
        bool lockBoundaryToTarget = true,
        CancellationToken cancellationToken = default)
    {
        if (qm.Vertices.Length == 0 || targetMesh.TriangleCount == 0) return;

        // Precompute local average edge length per quad vertex for safe step clamping
        var maxStep = new double[qm.Vertices.Length];
        for (int v = 0; v < qm.Vertices.Length; v++)
        {
            var ring = qm.RingP[v];
            if (ring.Length == 0) { maxStep[v] = 1.0; continue; }
            double sum = 0;
            foreach (int nb in ring) sum += (qm.Vertices[nb] - qm.Vertices[v]).Length;
            maxStep[v] = Math.Max(0.45 * (sum / ring.Length), 1e-4);
        }

        // Build spatial point index of target mesh boundary vertices for crisp perimeter snapping
        SpatialPointIndex? boundaryGrid = null;
        double boundarySnapRadius = 0.0;
        if (lockBoundaryToTarget && qm.OpenEdgeCount > 0)
        {
            var bPts = ExtractBoundaryPoints(targetMesh);
            if (bPts.Count > 0)
            {
                double avgQuadEdge = AverageQuadEdgeLength(qm);
                double cell = Math.Clamp(avgQuadEdge * 0.5, 2.0, 25.0);
                boundaryGrid = SpatialPointIndex.Build(bPts, cell);
                boundarySnapRadius = Math.Clamp(avgQuadEdge * 1.5, 5.0, 60.0);
            }
        }

        var delta = new Vec3[qm.Vertices.Length];
        for (int iter = 0; iter < iterations; iter++)
        {
            cancellationToken.ThrowIfCancellationRequested();

            // Gentle schedule: strong pull early, damped stabilization on final passes
            double t = iterations > 1 ? (double)iter / (iterations - 1) : 1.0;
            double omega = initialOmega * (1.0 - 0.30 * t);

            var eval = new CatmullClarkBezierEvaluator(qm, creaseEdges);
            for (int v = 0; v < qm.Vertices.Length; v++)
            {
                if (!qm.VertexUsed[v]) continue;
                var lim = eval.LimitPosition(v);
                Vec3 closest;
                if (qm.IsBoundaryVertex[v] && boundaryGrid is not null)
                    closest = boundaryGrid.Nearest(lim, boundarySnapRadius) ?? targetIndex.ClosestPoint(lim).Point;
                else
                    closest = targetIndex.ClosestPoint(lim).Point;

                var step = (closest - lim) * omega;
                double sl = step.Length;
                if (sl > maxStep[v]) step = step * (maxStep[v] / sl);
                delta[v] = step;
            }

            for (int v = 0; v < qm.Vertices.Length; v++)
                if (qm.VertexUsed[v]) qm.Vertices[v] += delta[v];
        }
    }

    private static List<Vec3> ExtractBoundaryPoints(MeshData mesh)
    {
        var edgeUse = new Dictionary<(int, int), int>(mesh.TriangleCount);
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            int a = mesh.Indices[t * 3], b = mesh.Indices[t * 3 + 1], c = mesh.Indices[t * 3 + 2];
            Inc(a, b); Inc(b, c); Inc(c, a);
        }

        var bVerts = new HashSet<int>();
        var pts = new List<Vec3>();
        foreach (var ((u, v), count) in edgeUse)
        {
            if (count != 1) continue;
            if (bVerts.Add(u)) pts.Add(mesh.Vertices[u]);
            if (bVerts.Add(v)) pts.Add(mesh.Vertices[v]);
            // Also include edge midpoint so coarse boundary edges snap cleanly
            pts.Add((mesh.Vertices[u] + mesh.Vertices[v]) * 0.5);
        }
        return pts;

        void Inc(int u, int v)
        {
            var k = u < v ? (u, v) : (v, u);
            edgeUse[k] = edgeUse.TryGetValue(k, out int n) ? n + 1 : 1;
        }
    }

    private static double AverageQuadEdgeLength(QuadMesh qm)
    {
        if (qm.Quads.Length == 0) return 10.0;
        double sum = 0;
        int cnt = 0;
        foreach (var q in qm.Quads)
        {
            for (int e = 0; e < 4; e++)
            {
                sum += (qm.Vertices[q[(e + 1) & 3]] - qm.Vertices[q[e]]).Length;
                cnt++;
            }
        }
        return cnt > 0 ? sum / cnt : 10.0;
    }
}
