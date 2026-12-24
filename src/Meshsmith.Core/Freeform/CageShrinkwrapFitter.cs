using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Iteratively optimizes quad control-cage vertex positions so the exact Catmull-Clark limit surface
/// sits directly on the cleaned high-resolution target scan, while locking open boundary vertices to
/// the scan's true boundary contours and enforcing strict per-vertex anti-fold, anti-sliver, and
/// anti-foldback invariants so exported NURBS B-Reps stay cleanly editable in CAD kernels.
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
        CancellationToken cancellationToken = default,
        BoundaryLoopSet? fairedBoundaries = null,
        FeatureRidgeGraph? featureRidges = null,
        int[]? strictMirrorVertexOf = null,
        DetectedSymmetryPlane? symmetryPlane = null)
    {
        if (qm.Vertices.Length == 0 || targetMesh.TriangleCount == 0) return;

        int nv = qm.Vertices.Length;

        // Precompute crease degree per vertex so interior styling creases snap sharply to extracted ridges
        var creaseDegree = new int[nv];
        if (creaseEdges is { Count: > 0 })
        {
            foreach (var (u, v) in creaseEdges)
            {
                if (u >= 0 && u < nv) creaseDegree[u]++;
                if (v >= 0 && v < nv) creaseDegree[v]++;
            }
        }

        bool useFairedBoundaries = fairedBoundaries is { Loops.Count: > 0 };
        bool useFeatureRidges = featureRidges is { SegmentCount: > 0 } && creaseEdges is { Count: > 0 };

        bool useStrictSym = strictMirrorVertexOf is not null
                            && symmetryPlane is not null
                            && strictMirrorVertexOf.Length == nv;
        Vec3 symN = Vec3.Zero;
        double symOff = 0.0;
        if (useStrictSym)
        {
            double nLen = symmetryPlane!.Normal.Length;
            if (nLen > 1e-9 && symmetryPlane.Normal.IsFinite && double.IsFinite(symmetryPlane.Offset))
            {
                symN = symmetryPlane.Normal / nLen;
                symOff = symmetryPlane.Offset / nLen;
            }
            else
            {
                useStrictSym = false;
            }
        }

        // Precompute local average edge length per quad vertex for safe step clamping
        var localEdge = new double[nv];
        double edgeSum = 0;
        int edgeCount = 0;
        for (int v = 0; v < nv; v++)
        {
            var ring = qm.RingP[v];
            if (ring.Length == 0) { localEdge[v] = 1.0; continue; }
            double sum = 0;
            foreach (int nb in ring) sum += (qm.Vertices[nb] - qm.Vertices[v]).Length;
            double avg = Math.Max(sum / ring.Length, 0.05);
            localEdge[v] = avg;
            edgeSum += avg;
            edgeCount++;
        }

        double avgQuadEdge = edgeCount > 0 ? edgeSum / edgeCount : 10.0;
        double minSafeEdge = Math.Min(1.5, Math.Max(0.10, avgQuadEdge * 0.15));

        // Build spatial point index of raw target mesh boundary vertices only as fallback when faired loops are unavailable
        SpatialPointIndex? boundaryGrid = null;
        if (lockBoundaryToTarget && qm.OpenEdgeCount > 0 && !useFairedBoundaries)
        {
            var bPts = ExtractBoundaryPoints(targetMesh);
            if (bPts.Count > 0)
            {
                double cell = Math.Clamp(avgQuadEdge * 0.5, 2.0, 25.0);
                boundaryGrid = SpatialPointIndex.Build(bPts, cell);
            }
        }

        var desired = new Vec3[nv];
        for (int iter = 0; iter < iterations; iter++)
        {
            cancellationToken.ThrowIfCancellationRequested();

            // Gentle schedule: strong pull early, damped stabilization on final passes
            double t = iterations > 1 ? (double)iter / (iterations - 1) : 1.0;
            double omega = initialOmega * (1.0 - 0.30 * t);

            var eval = new CatmullClarkBezierEvaluator(qm, creaseEdges);
            for (int v = 0; v < nv; v++)
            {
                if (!qm.VertexUsed[v]) { desired[v] = Vec3.Zero; continue; }
                var lim = eval.LimitPosition(v);
                Vec3 closest;
                bool snappedCorner = false;
                if (qm.IsBoundaryVertex[v] && lockBoundaryToTarget)
                {
                    double snapRadius = Math.Min(localEdge[v] * 1.50, 24.0);
                    if (useFairedBoundaries)
                    {
                        double cornerRadius = Math.Min(localEdge[v] * (qm.VertexValence[v] <= 2 ? 0.45 : 0.25), 8.0);
                        var cornerPt = fairedBoundaries!.SnapCornerIfNear(lim, cornerRadius, out snappedCorner);
                        if (snappedCorner)
                        {
                            closest = cornerPt;
                        }
                        else if (fairedBoundaries.TryProject(lim, snapRadius, out var fairedPt, out _, out _))
                        {
                            closest = fairedPt;
                        }
                        else
                        {
                            closest = targetIndex.ClosestPoint(lim).Point;
                        }
                    }
                    else if (boundaryGrid is not null)
                    {
                        closest = boundaryGrid.Nearest(lim, snapRadius) ?? targetIndex.ClosestPoint(lim).Point;
                    }
                    else
                    {
                        closest = targetIndex.ClosestPoint(lim).Point;
                    }
                }
                else if (!qm.IsBoundaryVertex[v] && creaseDegree[v] >= 2 && useFeatureRidges)
                {
                    var surfPt = targetIndex.ClosestPoint(lim).Point;
                    double ridgeRadius = Math.Min(localEdge[v] * 0.65, 12.0);
                    if (featureRidges!.TryProjectToRidge(lim, ridgeRadius, out var ridgePt, out _))
                        closest = ridgePt * 0.65 + surfPt * 0.35;
                    else
                        closest = surfPt;
                }
                else
                {
                    closest = targetIndex.ClosestPoint(lim).Point;
                }

                var step = (closest - lim) * omega;

                // Gentle tangential Laplacian regularization on early passes prevents vertex bunching
                // while letting final passes converge tightly onto the scan surface.
                if (iter < iterations - 5 && !snappedCorner && creaseDegree[v] <= 2)
                {
                    var ring = qm.RingP[v];
                    if (ring.Length >= 2)
                    {
                        bool onInteriorCrease = !qm.IsBoundaryVertex[v] && creaseDegree[v] == 2 && creaseEdges is not null;
                        var avg = Vec3.Zero;
                        int cnt = 0;
                        foreach (int nb in ring)
                        {
                            if (qm.IsBoundaryVertex[v] && !qm.IsBoundaryVertex[nb]) continue;
                            if (onInteriorCrease && !creaseEdges!.Contains(QuadMesh.EdgeKey(v, nb))) continue;
                            avg += qm.Vertices[nb];
                            cnt++;
                        }
                        if (cnt >= 2)
                        {
                            var lap = avg * (1.0 / cnt) - qm.Vertices[v];
                            var vn = qm.VertexNormal(v);
                            var tangLap = lap - vn * Vec3.Dot(lap, vn);
                            step += tangLap * (qm.IsBoundaryVertex[v] ? 0.06 : 0.05);
                        }
                    }
                }

                double maxS = Math.Max(localEdge[v] * 0.42, 1e-4);
                double sl = step.Length;
                if (sl > maxS) step *= maxS / sl;
                desired[v] = step;
            }

            // Under StrictSymmetric mode, symmetrize desired displacements across the symmetry plane
            // so left and right halves move in exact reflection lockstep and centerline vertices stay on plane.
            if (useStrictSym)
            {
                for (int v = 0; v < nv; v++)
                {
                    if (!qm.VertexUsed[v]) continue;
                    int mv = strictMirrorVertexOf![v];
                    if (mv < 0 || mv >= nv || !qm.VertexUsed[mv]) continue;
                    if (mv == v)
                    {
                        var pTarget = qm.Vertices[v] + desired[v];
                        double sd = Vec3.Dot(symN, pTarget) - symOff;
                        desired[v] = (pTarget - symN * sd) - qm.Vertices[v];
                    }
                    else if (v < mv)
                    {
                        var pV = qm.Vertices[v] + desired[v];
                        var pM = qm.Vertices[mv] + desired[mv];
                        var rM = pM - symN * (2.0 * (Vec3.Dot(symN, pM) - symOff));
                        var pVSym = (pV + rM) * 0.5;
                        var pMSym = pVSym - symN * (2.0 * (Vec3.Dot(symN, pVSym) - symOff));
                        desired[v] = pVSym - qm.Vertices[v];
                        desired[mv] = pMSym - qm.Vertices[mv];
                    }
                }
            }

            // 1. Snapshot baseline per-quad health and apply simultaneous (Jacobi) step so entire smooth
            //    panels translate together without creating artificial single-vertex tent spikes.
            var origVerts = (Vec3[])qm.Vertices.Clone();
            int nq = qm.Quads.Length;
            var beforeScore = new double[nq];
            var beforeMinEdge = new double[nq];
            for (int qi = 0; qi < nq; qi++)
            {
                beforeScore[qi] = QuadMeshQuality.QuadScore(qm, qi);
                var q = qm.Quads[qi];
                double me = double.MaxValue;
                for (int e = 0; e < 4; e++)
                {
                    double l = (origVerts[q[(e + 1) & 3]] - origVerts[q[e]]).Length;
                    if (l < me) me = l;
                }
                beforeMinEdge[qi] = me;
            }

            var vertScale = new double[nv];
            Array.Fill(vertScale, 1.0);
            for (int v = 0; v < nv; v++)
            {
                if (qm.VertexUsed[v]) qm.Vertices[v] = origVerts[v] + desired[v];
            }

            // 2. Selectively backtrack ONLY vertices whose incident quad folded/collapsed under the Jacobi step
            double foldCosLimit = Math.Cos(135.0 * Math.PI / 180.0);
            for (int bt = 0; bt < 5; bt++)
            {
                var badVerts = new HashSet<int>();
                for (int qi = 0; qi < nq; qi++)
                {
                    var q = qm.Quads[qi];
                    double minAccept = Math.Min(beforeScore[qi] - 0.01, 0.05);
                    bool bad = QuadMeshQuality.QuadScore(qm, qi) < minAccept;
                    if (!bad)
                    {
                        double edgeFloor = Math.Min(minSafeEdge, beforeMinEdge[qi] * 0.85);
                        for (int e = 0; e < 4; e++)
                        {
                            if ((qm.Vertices[q[(e + 1) & 3]] - qm.Vertices[q[e]]).Length < edgeFloor)
                            {
                                bad = true;
                                break;
                            }
                        }
                    }
                    if (!bad)
                    {
                        var nqNow = QuadMeshQuality.QuadNormal(qm.Vertices, q);
                        var nqOrig = QuadMeshQuality.QuadNormal(origVerts, q);
                        for (int e = 0; e < 4; e++)
                        {
                            if (!qm.TryGetTwin(qi, e, out int tq, out _)) continue;
                            double cosNow = Vec3.Dot(nqNow, QuadMeshQuality.QuadNormal(qm.Vertices, qm.Quads[tq]));
                            if (cosNow < foldCosLimit)
                            {
                                double cosOrig = Vec3.Dot(nqOrig, QuadMeshQuality.QuadNormal(origVerts, qm.Quads[tq]));
                                if (cosNow < cosOrig - 0.05) { bad = true; break; }
                            }
                        }
                    }

                    if (bad)
                    {
                        for (int c = 0; c < 4; c++) badVerts.Add(q[c]);
                    }
                }

                if (badVerts.Count == 0) break;

                if (useStrictSym)
                {
                    var mirrorBad = new List<int>(badVerts.Count);
                    foreach (int v in badVerts)
                    {
                        int mv = strictMirrorVertexOf![v];
                        if (mv >= 0 && mv < nv && !badVerts.Contains(mv))
                            mirrorBad.Add(mv);
                    }
                    foreach (int mv in mirrorBad) badVerts.Add(mv);
                }

                foreach (int v in badVerts)
                {
                    vertScale[v] = bt == 4 ? 0.0 : vertScale[v] * 0.5;
                    qm.Vertices[v] = origVerts[v] + desired[v] * vertScale[v];
                }
            }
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
            pts.Add((mesh.Vertices[u] + mesh.Vertices[v]) * 0.5);
        }
        return pts;

        void Inc(int u, int v)
        {
            var k = u < v ? (u, v) : (v, u);
            edgeUse[k] = edgeUse.TryGetValue(k, out int n) ? n + 1 : 1;
        }
    }
}
