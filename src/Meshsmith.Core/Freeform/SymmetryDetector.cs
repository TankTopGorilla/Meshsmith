using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Freeform;

/// <summary>Detected bilateral reflection symmetry plane <c>Dot(Normal, P) = Offset</c> and reflection error summary.</summary>
public sealed record DetectedSymmetryPlane(
    Vec3 Normal,
    double Offset,
    double MedianErrorMm,
    double P95ErrorMm);

/// <summary>Result of half-space clipping, single-half quad remeshing, centerline snapping, and exact mirroring.</summary>
public sealed record SymmetryRemeshResult(
    QuadMesh Cage,
    DetectedSymmetryPlane Plane,
    int[] MirrorVertexOf,
    int[] MirrorQuadOf);

/// <summary>
/// Detects bilateral symmetry planes on 3D scans via candidate axes + trimmed symmetric ICP +
/// open-loop topological compatibility gating, and produces strictly mirrored 2-manifold pure-quad
/// control cages by remeshing one clipped half-space and welding along the symmetry centerline.
/// </summary>
public static class SymmetryDetector
{
    private const double CenterlineLoopBandMm = 15.0;

    private readonly struct EdgeId : IEquatable<EdgeId>
    {
        public readonly int U, V;
        public EdgeId(int a, int b)
        {
            if (a < b) { U = a; V = b; }
            else { U = b; V = a; }
        }
        public bool Equals(EdgeId other) => U == other.U && V == other.V;
        public override bool Equals(object? obj) => obj is EdgeId o && Equals(o);
        public override int GetHashCode() => unchecked((U * 73856093) ^ (V * 19349663));
    }

    private readonly struct DirEdgeId : IEquatable<DirEdgeId>
    {
        public readonly int U, V;
        public DirEdgeId(int u, int v) { U = u; V = v; }
        public bool Equals(DirEdgeId other) => U == other.U && V == other.V;
        public override bool Equals(object? obj) => obj is DirEdgeId o && Equals(o);
        public override int GetHashCode() => unchecked((U * 73856093) ^ (V * 19349663));
    }

    private readonly record struct OpenLoopInfo(Vec3 Centroid, double Perimeter, int EdgeCount);

    /// <summary>
    /// Attempts to detect the best bilateral reflection symmetry plane of <paramref name="mesh"/>.
    /// Tests canonical axes and PCA eigenvectors through both bounding-box center and vertex centroid,
    /// refines via 4 iterations of trimmed symmetric ICP, and enforces both geometric P95 error and
    /// open-boundary-loop topological symmetry gates.
    /// </summary>
    public static DetectedSymmetryPlane? TryDetectPlane(MeshData mesh, SpatialSurfaceIndex index)
    {
        if (mesh.TriangleCount < 4 || mesh.Vertices.Length < 4)
            return null;

        var (mn, mx) = mesh.Bounds();
        double diag = (mx - mn).Length;
        if (diag <= 1e-6 || !double.IsFinite(diag))
            return null;

        var bboxCenter = (mn + mx) * 0.5;
        var centroid = ComputeVertexCentroid(mesh.Vertices);

        // Candidate axes: (1,0,0), (0,1,0), (0,0,1) + 3 PCA eigenvectors of vertex coordinates
        var axes = new List<Vec3>(6);
        AddUniqueAxis(axes, new Vec3(1, 0, 0));
        AddUniqueAxis(axes, new Vec3(0, 1, 0));
        AddUniqueAxis(axes, new Vec3(0, 0, 1));
        foreach (var ev in ComputeVertexPcaAxes(mesh.Vertices, centroid))
            AddUniqueAxis(axes, ev);

        var candidates = new List<(Vec3 Normal, double Offset)>(axes.Count * 2);
        foreach (var axis in axes)
        {
            double offBox = Vec3.Dot(axis, bboxCenter);
            double offCen = Vec3.Dot(axis, centroid);
            candidates.Add((axis, offBox));
            if (Math.Abs(offCen - offBox) > 1e-4 * diag)
                candidates.Add((axis, offCen));
        }

        var screenSamples = SampleVertices(mesh.Vertices, 512);
        var icpSamples = SampleVertices(mesh.Vertices, 1024);
        var evalSamples = SampleVertices(mesh.Vertices, 2048);
        var triSamples = SampleTriangles(mesh, 256);

        // Screen all candidates; keep best candidate per distinct axis direction
        var scored = new List<(Vec3 Normal, double Offset, double TrimmedErr)>(candidates.Count);
        foreach (var (n, off) in candidates)
        {
            if (!HasBilateralSpan(screenSamples, n, off, diag))
                continue;
            if (!HasConsistentReflectedNormals(triSamples, index, n, off))
                continue;

            double trimErr = EvaluateTrimmedError(screenSamples, index, n, off, trimFraction: 0.80);
            scored.Add((n, off, trimErr));
        }

        if (scored.Count == 0)
            return null;

        scored.Sort((a, b) => a.TrimmedErr.CompareTo(b.TrimmedErr));

        // Refine up to top 2 distinct-axis candidates via 4 iterations of trimmed symmetric ICP
        var refined = new List<(DetectedSymmetryPlane Plane, double AxisExtent)>();
        var triedAxes = new List<Vec3>(2);
        foreach (var cand in scored)
        {
            bool dupAxis = false;
            foreach (var ta in triedAxes)
            {
                if (Math.Abs(Vec3.Dot(ta, cand.Normal)) > 0.98) { dupAxis = true; break; }
            }
            if (dupAxis) continue;
            triedAxes.Add(cand.Normal);

            var (rn, roff) = RefineWithTrimmedSymmetricIcp(icpSamples, index, cand.Normal, cand.Offset, iterations: 4);
            (rn, roff) = CanonicalizePlane(rn, roff);

            if (!HasBilateralSpan(evalSamples, rn, roff, diag))
                continue;
            if (!HasConsistentReflectedNormals(triSamples, index, rn, roff))
                continue;

            ComputeReflectionErrors(evalSamples, index, rn, roff, out double medErr, out double p95Err);
            double axisExtent = ComputeSignedSpan(evalSamples, rn, roff);
            refined.Add((new DetectedSymmetryPlane(rn, roff, medErr, p95Err), axisExtent));

            if (triedAxes.Count >= 2) break;
        }

        if (refined.Count == 0)
            return null;

        // Order refined planes deterministically: lowest P95 error, tie-break by median error, then longest axis extent
        refined.Sort((a, b) =>
        {
            double diffP95 = a.Plane.P95ErrorMm - b.Plane.P95ErrorMm;
            if (Math.Abs(diffP95) > 1e-3 * diag) return diffP95 < 0 ? -1 : 1;
            double diffMed = a.Plane.MedianErrorMm - b.Plane.MedianErrorMm;
            if (Math.Abs(diffMed) > 1e-4 * diag) return diffMed < 0 ? -1 : 1;
            return b.AxisExtent.CompareTo(a.AxisExtent);
        });

        List<OpenLoopInfo>? openLoops = null;
        double maxP95 = 0.016 * diag;

        foreach (var (plane, _) in refined)
        {
            // Topological Compatibility Gate (a): geometric P95 error bound
            if (plane.P95ErrorMm > maxP95)
                continue;

            // Topological Compatibility Gate (b): matched open boundary loops across plane
            openLoops ??= ExtractOpenBoundaryLoops(mesh);
            if (!PassesOpenLoopSymmetryGate(openLoops, plane, diag))
                continue;

            return plane;
        }

        return null;
    }

    /// <summary>
    /// Clips <paramref name="skin"/> cleanly to the positive half-space <c>Dot(plane.Normal, P) - plane.Offset &gt;= 0</c>,
    /// remeshes that half-skin with <paramref name="remesher"/>, snaps centerline boundary vertices onto <c>s = 0</c>,
    /// and mirrors non-centerline vertices and quads (reversing winding) to produce a welded 2-manifold
    /// pure-quad mesh with exact <c>MirrorVertexOf</c> and <c>MirrorQuadOf</c> maps.
    /// Returns null if clipping, half-remesh, or centerline welding fails quality/manifoldness gates.
    /// </summary>
    public static SymmetryRemeshResult? TryRemeshSymmetrically(
        MeshData skin,
        DetectedSymmetryPlane plane,
        IQuadRemesher remesher,
        QuadRemeshOptions options,
        CancellationToken ct = default)
    {
        ct.ThrowIfCancellationRequested();
        if (skin.TriangleCount == 0 || skin.Vertices.Length == 0)
            return null;

        double rawLen = plane.Normal.Length;
        if (rawLen < 1e-9 || !plane.Normal.IsFinite || !double.IsFinite(plane.Offset))
            return null;
        var n = plane.Normal / rawLen;
        double offset = plane.Offset / rawLen;

        double diag = skin.Diagonal;
        if (diag <= 1e-6)
            return null;

        // 1. Clean exact half-space clip to s(P) = Dot(n, P) - offset >= 0
        var (halfSkin, halfSkinArea) = ClipToPositiveHalfSpace(skin, n, offset, diag);
        if (halfSkin.TriangleCount < 8 || halfSkinArea <= 1e-6 * diag * diag)
            return null;

        ct.ThrowIfCancellationRequested();

        // 2. Remesh half-skin with half the target quad budget and boundary alignment enabled
        var halfOpts = options with
        {
            TargetQuadCount = Math.Max(32, options.TargetQuadCount / 2),
            AlignToBoundaries = true
        };

        var rawHalfCage = remesher.Remesh(halfSkin, halfOpts, ct);
        ct.ThrowIfCancellationRequested();

        if (rawHalfCage.Quads.Length == 0 || rawHalfCage.NonManifoldEdgeCount > 0)
            return null;

        var halfCage = CompactUsedVertices(rawHalfCage);
        if (halfCage.Quads.Length == 0 || halfCage.NonManifoldEdgeCount > 0)
            return null;

        // Reject if half-remesh lost > 12% of the half-skin area
        double halfCageArea = 0.0;
        for (int qi = 0; qi < halfCage.Quads.Length; qi++)
            halfCageArea += halfCage.QuadArea(qi);
        if (halfCageArea < 0.88 * halfSkinArea)
            return null;

        // 3. Identify centerline boundary vertices and resolve potential manifold/doublet hazards
        double avgQuadEdge = ComputeAverageQuadEdgeLength(halfCage);
        if (avgQuadEdge <= 1e-9)
            return null;

        double snapBand = 0.45 * avgQuadEdge;
        int nHalfV = halfCage.Vertices.Length;
        int nHalfQ = halfCage.Quads.Length;

        var signedDist = new double[nHalfV];
        for (int v = 0; v < nHalfV; v++)
            signedDist[v] = Vec3.Dot(n, halfCage.Vertices[v]) - offset;

        var centerEdges = new HashSet<(int, int)>();
        var interiorEdges = new List<(int U, int V)>();

        for (int qi = 0; qi < nHalfQ; qi++)
        {
            var q = halfCage.Quads[qi];
            for (int e = 0; e < 4; e++)
            {
                int a = q[e], b = q[(e + 1) & 3];
                bool hasTwin = halfCage.TryGetTwin(qi, e, out int twin, out _);
                if (!hasTwin)
                {
                    if (Math.Abs(signedDist[a]) <= snapBand && Math.Abs(signedDist[b]) <= snapBand)
                        centerEdges.Add(QuadMesh.EdgeKey(a, b));
                }
                else if (twin > qi)
                {
                    interiorEdges.Add(QuadMesh.EdgeKey(a, b));
                }
            }
        }

        if (centerEdges.Count == 0)
            return null;

        // Clean centerline edge set so mirroring cannot produce 4-way interior edges or valence-2 corner doublets
        var isCenterline = ResolveCenterlineConflicts(halfCage, centerEdges, interiorEdges, signedDist);
        if (centerEdges.Count == 0)
            return null;

        // 4. Snap centerline vertices onto s = 0, mirror non-centerline vertices and quads
        double minPosOffset = Math.Min(0.02 * avgQuadEdge, 0.25);
        var fullVerts = new List<Vec3>(nHalfV * 2);
        var mirrorV = new List<int>(nHalfV * 2);

        for (int v = 0; v < nHalfV; v++)
        {
            var p = halfCage.Vertices[v];
            double sd = signedDist[v];
            if (isCenterline[v])
            {
                p -= n * sd;
                fullVerts.Add(p);
                mirrorV.Add(v);
            }
            else
            {
                if (sd < minPosOffset)
                    p += n * (minPosOffset - sd);
                fullVerts.Add(p);
                mirrorV.Add(-1);
            }
        }

        for (int v = 0; v < nHalfV; v++)
        {
            if (isCenterline[v]) continue;
            int mv = fullVerts.Count;
            fullVerts.Add(ReflectPoint(fullVerts[v], n, offset));
            mirrorV[v] = mv;
            mirrorV.Add(v);
        }

        var fullQuads = new int[nHalfQ * 2][];
        var mirrorQ = new int[nHalfQ * 2];

        for (int qi = 0; qi < nHalfQ; qi++)
        {
            var q = halfCage.Quads[qi];
            fullQuads[qi] = [q[0], q[1], q[2], q[3]];
            int mqi = nHalfQ + qi;
            fullQuads[mqi] = [mirrorV[q[3]], mirrorV[q[2]], mirrorV[q[1]], mirrorV[q[0]]];
            mirrorQ[qi] = mqi;
            mirrorQ[mqi] = qi;
        }

        var fullCage = new QuadMesh(fullVerts.ToArray(), fullQuads);

        // 5. Strict 2-manifold verification: zero non-manifold edges, zero bowties, zero interior doublets
        if (fullCage.NonManifoldEdgeCount > 0)
            return null;

        var incidentCount = new int[fullCage.Vertices.Length];
        for (int qi = 0; qi < fullCage.Quads.Length; qi++)
        {
            var q = fullCage.Quads[qi];
            if (q[0] == q[1] || q[1] == q[2] || q[2] == q[3] || q[3] == q[0] || q[0] == q[2] || q[1] == q[3])
                return null;
            for (int c = 0; c < 4; c++)
                incidentCount[q[c]]++;
        }

        for (int v = 0; v < fullCage.Vertices.Length; v++)
        {
            if (!fullCage.VertexUsed[v]) continue;
            if (fullCage.RingQuads[v].Length != incidentCount[v])
                return null; // bowtie vertex
            if (!fullCage.IsBoundaryVertex[v] && fullCage.VertexValence[v] < 3)
                return null; // interior doublet
        }

        var canonicalPlane = plane with { Normal = n, Offset = offset };
        return new SymmetryRemeshResult(fullCage, canonicalPlane, mirrorV.ToArray(), mirrorQ);
    }

    private static bool[] ResolveCenterlineConflicts(
        QuadMesh halfCage,
        HashSet<(int, int)> centerEdges,
        List<(int U, int V)> interiorEdges,
        double[] signedDist)
    {
        int nv = halfCage.Vertices.Length;
        var isCenterline = new bool[nv];

        bool changed;
        do
        {
            changed = false;
            Array.Clear(isCenterline);
            var centerAdj = new List<int>[nv];
            foreach (var (u, v) in centerEdges)
            {
                isCenterline[u] = true;
                isCenterline[v] = true;
                (centerAdj[u] ??= new List<int>(2)).Add(v);
                (centerAdj[v] ??= new List<int>(2)).Add(u);
            }

            // (a) A single-quad corner vertex cannot have 2 centerline edges (would become an interior valence-2 doublet)
            for (int v = 0; v < nv; v++)
            {
                var adj = centerAdj[v];
                if (adj is null || adj.Count < 2 || halfCage.RingQuads[v].Length != 1) continue;
                int worstNb = adj[0];
                double worstDist = Math.Abs(signedDist[worstNb]);
                for (int i = 1; i < adj.Count; i++)
                {
                    double d = Math.Abs(signedDist[adj[i]]);
                    if (d > worstDist || (d == worstDist && adj[i] > worstNb))
                    {
                        worstDist = d;
                        worstNb = adj[i];
                    }
                }
                if (centerEdges.Remove(QuadMesh.EdgeKey(v, worstNb)))
                {
                    changed = true;
                    break;
                }
            }
            if (changed) continue;

            // (b) An interior edge of halfCage connecting two centerline vertices would become a 4-quad non-manifold edge
            foreach (var (u, v) in interiorEdges)
            {
                if (!isCenterline[u] || !isCenterline[v]) continue;
                int dropVert = Math.Abs(signedDist[u]) > Math.Abs(signedDist[v]) ? u
                             : Math.Abs(signedDist[v]) > Math.Abs(signedDist[u]) ? v
                             : ((centerAdj[u]?.Count ?? 0) <= (centerAdj[v]?.Count ?? 0) ? u : v);

                var adj = centerAdj[dropVert];
                if (adj is not null)
                {
                    foreach (int nb in adj)
                        centerEdges.Remove(QuadMesh.EdgeKey(dropVert, nb));
                    changed = true;
                    break;
                }
            }
        }
        while (changed && centerEdges.Count > 0);

        Array.Clear(isCenterline);
        foreach (var (u, v) in centerEdges)
        {
            isCenterline[u] = true;
            isCenterline[v] = true;
        }
        return isCenterline;
    }

    private static (MeshData HalfMesh, double HalfArea) ClipToPositiveHalfSpace(
        MeshData skin, Vec3 planeNormal, double planeOffset, double diag)
    {
        int nV = skin.Vertices.Length;
        double planeEps = Math.Max(1e-7 * diag, 1e-9);
        double minTriArea = 1e-8 * diag * diag;

        var s = new double[nV];
        var snappedVerts = new Vec3[nV];
        for (int i = 0; i < nV; i++)
        {
            double sd = Vec3.Dot(planeNormal, skin.Vertices[i]) - planeOffset;
            if (Math.Abs(sd) <= planeEps)
            {
                s[i] = 0.0;
                snappedVerts[i] = skin.Vertices[i] - planeNormal * sd;
            }
            else
            {
                s[i] = sd;
                snappedVerts[i] = skin.Vertices[i];
            }
        }

        var outVerts = new List<Vec3>(nV / 2 + 64);
        var origRemap = new int[nV];
        Array.Fill(origRemap, -1);
        var edgeCutVert = new Dictionary<EdgeId, int>();
        var outIndices = new List<int>(skin.Indices.Length / 2 + 64);
        double totalArea = 0.0;

        int MapOrig(int origIdx)
        {
            int mapped = origRemap[origIdx];
            if (mapped < 0)
            {
                mapped = outVerts.Count;
                origRemap[origIdx] = mapped;
                outVerts.Add(snappedVerts[origIdx]);
            }
            return mapped;
        }

        int GetEdgeCut(int u, int v)
        {
            var key = new EdgeId(u, v);
            if (edgeCutVert.TryGetValue(key, out int existing))
                return existing;

            int lo = key.U, hi = key.V;
            double sLo = s[lo], sHi = s[hi];
            double denom = sLo - sHi;
            double t = Math.Abs(denom) > 1e-18 ? Math.Clamp(sLo / denom, 0.0, 1.0) : 0.5;
            var p = snappedVerts[lo] + (snappedVerts[hi] - snappedVerts[lo]) * t;
            p -= planeNormal * (Vec3.Dot(planeNormal, p) - planeOffset);

            int idx = outVerts.Count;
            outVerts.Add(p);
            edgeCutVert[key] = idx;
            return idx;
        }

        void EmitTriangle(int a, int b, int c)
        {
            if (a == b || b == c || c == a) return;
            var va = outVerts[a];
            var vb = outVerts[b];
            var vc = outVerts[c];
            double area = Vec3.Cross(vb - va, vc - va).Length * 0.5;
            if (area < minTriArea) return;
            outIndices.Add(a);
            outIndices.Add(b);
            outIndices.Add(c);
            totalArea += area;
        }

        Span<int> poly = stackalloc int[4];
        Span<int> tri = stackalloc int[3];

        for (int t = 0; t < skin.TriangleCount; t++)
        {
            int i0 = skin.Indices[t * 3];
            int i1 = skin.Indices[t * 3 + 1];
            int i2 = skin.Indices[t * 3 + 2];

            // Must have at least one strictly positive vertex so coplanar/negative triangles are excluded
            if (s[i0] <= 0.0 && s[i1] <= 0.0 && s[i2] <= 0.0)
                continue;

            tri[0] = i0; tri[1] = i1; tri[2] = i2;
            int polyLen = 0;

            for (int e = 0; e < 3; e++)
            {
                int u = tri[e];
                int v = tri[(e + 1) % 3];
                double su = s[u], sv = s[v];

                if (su >= 0.0)
                {
                    int mu = MapOrig(u);
                    if (polyLen == 0 || poly[polyLen - 1] != mu)
                        poly[polyLen++] = mu;
                }

                if ((su > 0.0 && sv < 0.0) || (su < 0.0 && sv > 0.0))
                {
                    int mc = GetEdgeCut(u, v);
                    if (polyLen == 0 || poly[polyLen - 1] != mc)
                        poly[polyLen++] = mc;
                }
            }

            if (polyLen > 1 && poly[polyLen - 1] == poly[0])
                polyLen--;

            if (polyLen == 3)
            {
                EmitTriangle(poly[0], poly[1], poly[2]);
            }
            else if (polyLen == 4)
            {
                // Split along the shorter diagonal to avoid sliver cut triangles
                var d02 = outVerts[poly[2]] - outVerts[poly[0]];
                var d13 = outVerts[poly[3]] - outVerts[poly[1]];
                if (Vec3.Dot(d02, d02) <= Vec3.Dot(d13, d13))
                {
                    EmitTriangle(poly[0], poly[1], poly[2]);
                    EmitTriangle(poly[0], poly[2], poly[3]);
                }
                else
                {
                    EmitTriangle(poly[0], poly[1], poly[3]);
                    EmitTriangle(poly[1], poly[2], poly[3]);
                }
            }
        }

        // Compact unused vertices (from any micro-sliver triangles that were dropped)
        if (outIndices.Count == 0)
            return (new MeshData { Vertices = [], Indices = [] }, 0.0);

        var finalMap = new int[outVerts.Count];
        Array.Fill(finalMap, -1);
        var finalVerts = new List<Vec3>(outVerts.Count);
        var finalIndices = new int[outIndices.Count];
        for (int i = 0; i < outIndices.Count; i++)
        {
            int oldV = outIndices[i];
            int newV = finalMap[oldV];
            if (newV < 0)
            {
                newV = finalVerts.Count;
                finalMap[oldV] = newV;
                finalVerts.Add(outVerts[oldV]);
            }
            finalIndices[i] = newV;
        }

        return (new MeshData { Vertices = finalVerts.ToArray(), Indices = finalIndices }, totalArea);
    }

    private static (Vec3 Normal, double Offset) RefineWithTrimmedSymmetricIcp(
        Vec3[] samples,
        SpatialSurfaceIndex index,
        Vec3 normal,
        double offset,
        int iterations)
    {
        var n = normal.Normalized();
        double off = offset;
        int count = samples.Length;
        if (count < 8) return (n, off);

        var counterparts = new Vec3[count];
        var errors = new double[count];
        var sortedErrors = new double[count];

        for (int iter = 0; iter < iterations; iter++)
        {
            for (int i = 0; i < count; i++)
            {
                var pRefl = ReflectPoint(samples[i], n, off);
                var (q, dist) = index.ClosestPoint(pRefl);
                counterparts[i] = q;
                errors[i] = dist;
                sortedErrors[i] = dist;
            }

            Array.Sort(sortedErrors);
            double trimThresh = Math.Max(sortedErrors[(int)(0.80 * (count - 1))], 1e-6);

            // Exact closed-form reflection plane fit minimizing sum ||Reflect(p_i; n, d) - q_i||^2:
            //   m_i = (p_i + q_i)/2, h_i = (p_i - q_i)/2
            //   d = Dot(n, mean(m_i))
            //   n = min-eigenvalue eigenvector of M = sum (m_i - mBar)(m_i - mBar)^T - sum h_i h_i^T
            var mBar = Vec3.Zero;
            int inliers = 0;
            for (int i = 0; i < count; i++)
            {
                if (errors[i] > trimThresh) continue;
                mBar += (samples[i] + counterparts[i]) * 0.5;
                inliers++;
            }
            if (inliers < 8) break;
            mBar /= inliers;

            double m00 = 0, m01 = 0, m02 = 0, m11 = 0, m12 = 0, m22 = 0;
            for (int i = 0; i < count; i++)
            {
                if (errors[i] > trimThresh) continue;
                var dm = (samples[i] + counterparts[i]) * 0.5 - mBar;
                var h = (samples[i] - counterparts[i]) * 0.5;

                m00 += dm.X * dm.X - h.X * h.X;
                m01 += dm.X * dm.Y - h.X * h.Y;
                m02 += dm.X * dm.Z - h.X * h.Z;
                m11 += dm.Y * dm.Y - h.Y * h.Y;
                m12 += dm.Y * dm.Z - h.Y * h.Z;
                m22 += dm.Z * dm.Z - h.Z * h.Z;
            }

            JacobiEigen3x3(m00, m01, m02, m11, m12, m22, out var evals, out var evecs);
            int minIdx = 0;
            if (evals[1] < evals[minIdx]) minIdx = 1;
            if (evals[2] < evals[minIdx]) minIdx = 2;

            var newN = evecs[minIdx].Normalized();
            if (newN.Length < 0.5) break;
            if (Vec3.Dot(newN, n) < 0.0) newN = -newN;
            if (Vec3.Dot(newN, n) < 0.70) break;

            n = newN;
            off = Vec3.Dot(n, mBar);
        }

        return (n, off);
    }

    private static bool PassesOpenLoopSymmetryGate(
        List<OpenLoopInfo> loops,
        DetectedSymmetryPlane plane,
        double diag)
    {
        if (loops.Count == 0)
            return true;

        var posLoops = new List<OpenLoopInfo>();
        var negLoops = new List<OpenLoopInfo>();

        foreach (var loop in loops)
        {
            // Ignore tiny single-triangle extraction pinholes (e.g. 1 dropped sharp-angle triangle on a skin)
            // while keeping all real cutouts/openings (>= 4 edges or macroscopic triangular openings).
            if (loop.EdgeCount == 3 && loop.Perimeter < 0.04 * diag)
                continue;

            double sd = Vec3.Dot(plane.Normal, loop.Centroid) - plane.Offset;
            if (sd > CenterlineLoopBandMm)
                posLoops.Add(loop);
            else if (sd < -CenterlineLoopBandMm)
                negLoops.Add(loop);
            // |sd| <= 15mm: centerline-straddling loop
        }

        if (posLoops.Count != negLoops.Count)
            return false;

        int k = posLoops.Count;
        if (k == 0)
            return true;

        double centroidTol = 0.03 * diag;
        double centroidTol2 = centroidTol * centroidTol;

        // Build bipartite compatibility graph and find exact 1-to-1 matching via Kuhn's algorithm
        var adj = new List<int>[k];
        for (int i = 0; i < k; i++)
        {
            adj[i] = new List<int>();
            var reflC = ReflectPoint(posLoops[i].Centroid, plane.Normal, plane.Offset);
            double pPerim = posLoops[i].Perimeter;
            for (int j = 0; j < k; j++)
            {
                var d = reflC - negLoops[j].Centroid;
                if (Vec3.Dot(d, d) > centroidTol2) continue;
                double nPerim = negLoops[j].Perimeter;
                if (nPerim <= 1e-9) continue;
                double ratio = pPerim / nPerim;
                if (ratio >= 0.75 && ratio <= 1.33)
                    adj[i].Add(j);
            }
            if (adj[i].Count == 0)
                return false;
        }

        var matchRight = new int[k];
        Array.Fill(matchRight, -1);
        var seen = new bool[k];

        for (int u = 0; u < k; u++)
        {
            Array.Clear(seen);
            if (!TryAugment(u, adj, matchRight, seen))
                return false;
        }

        return true;

        static bool TryAugment(int u, List<int>[] graph, int[] matchR, bool[] vis)
        {
            foreach (int v in graph[u])
            {
                if (vis[v]) continue;
                vis[v] = true;
                if (matchR[v] < 0 || TryAugment(matchR[v], graph, matchR, vis))
                {
                    matchR[v] = u;
                    return true;
                }
            }
            return false;
        }
    }

    private static List<OpenLoopInfo> ExtractOpenBoundaryLoops(MeshData mesh)
    {
        var edgeUse = new Dictionary<EdgeId, int>(Math.Min(mesh.TriangleCount * 2, 4_000_000));
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            int a = mesh.Indices[t * 3];
            int b = mesh.Indices[t * 3 + 1];
            int c = mesh.Indices[t * 3 + 2];
            Inc(a, b); Inc(b, c); Inc(c, a);
        }

        void Inc(int u, int v)
        {
            var k = new EdgeId(u, v);
            edgeUse[k] = edgeUse.TryGetValue(k, out int c) ? c + 1 : 1;
        }

        var nextMap = new Dictionary<int, List<int>>();
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            int a = mesh.Indices[t * 3];
            int b = mesh.Indices[t * 3 + 1];
            int c = mesh.Indices[t * 3 + 2];
            AddBoundary(a, b);
            AddBoundary(b, c);
            AddBoundary(c, a);
        }

        void AddBoundary(int u, int v)
        {
            if (edgeUse[new EdgeId(u, v)] != 1) return;
            if (!nextMap.TryGetValue(u, out var list))
                nextMap[u] = list = new List<int>(1);
            list.Add(v);
        }

        if (nextMap.Count == 0)
            return new List<OpenLoopInfo>();

        foreach (var list in nextMap.Values)
            if (list.Count > 1) list.Sort();

        var starts = new List<int>(nextMap.Keys);
        starts.Sort();

        var consumed = new HashSet<DirEdgeId>();
        var loops = new List<OpenLoopInfo>();

        foreach (int start in starts)
        {
            foreach (int first in nextMap[start])
            {
                var firstDir = new DirEdgeId(start, first);
                if (!consumed.Add(firstDir)) continue;

                var weightedCentroid = Vec3.Zero;
                double perimeter = 0.0;
                int edgeCount = 0;

                void AccumulateEdge(int u, int v)
                {
                    var pu = mesh.Vertices[u];
                    var pv = mesh.Vertices[v];
                    double len = (pv - pu).Length;
                    weightedCentroid += (pu + pv) * (0.5 * len);
                    perimeter += len;
                    edgeCount++;
                }

                AccumulateEdge(start, first);
                int cur = first;
                while (cur != start)
                {
                    if (!nextMap.TryGetValue(cur, out var outs)) break;
                    int next = -1;
                    for (int i = 0; i < outs.Count; i++)
                    {
                        var dk = new DirEdgeId(cur, outs[i]);
                        if (!consumed.Contains(dk))
                        {
                            next = outs[i];
                            break;
                        }
                    }
                    if (next < 0) break;
                    consumed.Add(new DirEdgeId(cur, next));
                    AccumulateEdge(cur, next);
                    cur = next;
                }

                if (edgeCount >= 3 && perimeter > 1e-6)
                    loops.Add(new OpenLoopInfo(weightedCentroid / perimeter, perimeter, edgeCount));
            }
        }

        return loops;
    }

    private static bool HasBilateralSpan(Vec3[] samples, Vec3 normal, double offset, double diag)
    {
        double sMin = double.MaxValue, sMax = double.MinValue;
        int pos = 0, neg = 0;
        double band = 0.01 * diag;

        for (int i = 0; i < samples.Length; i++)
        {
            double sd = Vec3.Dot(normal, samples[i]) - offset;
            if (sd < sMin) sMin = sd;
            if (sd > sMax) sMax = sd;
            if (sd > band) pos++;
            else if (sd < -band) neg++;
        }

        return (sMax - sMin) >= 0.05 * diag &&
               pos >= Math.Max(2, samples.Length / 10) &&
               neg >= Math.Max(2, samples.Length / 10);
    }

    private static double ComputeSignedSpan(Vec3[] samples, Vec3 normal, double offset)
    {
        double sMin = double.MaxValue, sMax = double.MinValue;
        for (int i = 0; i < samples.Length; i++)
        {
            double sd = Vec3.Dot(normal, samples[i]) - offset;
            if (sd < sMin) sMin = sd;
            if (sd > sMax) sMax = sd;
        }
        return sMax - sMin;
    }

    private static bool HasConsistentReflectedNormals(
        (Vec3 Centroid, Vec3 Normal)[] triSamples,
        SpatialSurfaceIndex index,
        Vec3 planeNormal,
        double planeOffset)
    {
        if (triSamples.Length == 0) return true;
        var dots = new List<double>(triSamples.Length);
        for (int i = 0; i < triSamples.Length; i++)
        {
            var (c, nt) = triSamples[i];
            if (nt.Length < 0.5) continue;
            var cRefl = ReflectPoint(c, planeNormal, planeOffset);
            var nRefl = ReflectVector(nt, planeNormal);
            var hit = index.ClosestPointDetailed(cRefl);
            if (hit.TriangleIndex < 0 || hit.Normal.Length < 0.5) continue;
            dots.Add(Vec3.Dot(nRefl, hit.Normal));
        }

        if (dots.Count < 4) return true;
        dots.Sort();
        return dots[dots.Count / 2] > 0.25;
    }

    private static double EvaluateTrimmedError(
        Vec3[] samples, SpatialSurfaceIndex index, Vec3 normal, double offset, double trimFraction)
    {
        var errs = new double[samples.Length];
        for (int i = 0; i < samples.Length; i++)
        {
            var pRefl = ReflectPoint(samples[i], normal, offset);
            errs[i] = index.ClosestPoint(pRefl).Dist;
        }
        Array.Sort(errs);
        int keep = Math.Max(1, (int)Math.Ceiling(samples.Length * trimFraction));
        double sum = 0.0;
        for (int i = 0; i < keep; i++) sum += errs[i];
        return sum / keep;
    }

    private static void ComputeReflectionErrors(
        Vec3[] samples, SpatialSurfaceIndex index, Vec3 normal, double offset,
        out double medianError, out double p95Error)
    {
        var errs = new double[samples.Length];
        for (int i = 0; i < samples.Length; i++)
        {
            var pRefl = ReflectPoint(samples[i], normal, offset);
            errs[i] = index.ClosestPoint(pRefl).Dist;
        }
        Array.Sort(errs);
        medianError = errs[errs.Length / 2];
        int p95Idx = Math.Min(errs.Length - 1, (int)Math.Floor(0.95 * (errs.Length - 1)));
        p95Error = errs[p95Idx];
    }

    private static Vec3 ReflectPoint(Vec3 p, Vec3 normal, double offset)
    {
        double sd = Vec3.Dot(normal, p) - offset;
        return p - normal * (2.0 * sd);
    }

    private static Vec3 ReflectVector(Vec3 v, Vec3 normal) =>
        v - normal * (2.0 * Vec3.Dot(normal, v));

    private static (Vec3 Normal, double Offset) CanonicalizePlane(Vec3 n, double offset)
    {
        n = n.Normalized();
        double ax = Math.Abs(n.X), ay = Math.Abs(n.Y), az = Math.Abs(n.Z);
        bool flip = ax >= ay && ax >= az ? n.X < 0
                  : ay >= az ? n.Y < 0
                  : n.Z < 0;
        return flip ? (-n, -offset) : (n, offset);
    }

    private static void AddUniqueAxis(List<Vec3> axes, Vec3 raw)
    {
        var n = raw.Normalized();
        if (n.Length < 0.5) return;
        (n, _) = CanonicalizePlane(n, 0.0);
        for (int i = 0; i < axes.Count; i++)
        {
            if (Math.Abs(Vec3.Dot(axes[i], n)) > 0.9999)
                return;
        }
        axes.Add(n);
    }

    private static Vec3 ComputeVertexCentroid(Vec3[] verts)
    {
        double sx = 0, sy = 0, sz = 0;
        for (int i = 0; i < verts.Length; i++)
        {
            sx += verts[i].X;
            sy += verts[i].Y;
            sz += verts[i].Z;
        }
        double inv = 1.0 / Math.Max(1, verts.Length);
        return new Vec3(sx * inv, sy * inv, sz * inv);
    }

    private static Vec3[] ComputeVertexPcaAxes(Vec3[] verts, Vec3 centroid)
    {
        double c00 = 0, c01 = 0, c02 = 0, c11 = 0, c12 = 0, c22 = 0;
        for (int i = 0; i < verts.Length; i++)
        {
            var d = verts[i] - centroid;
            c00 += d.X * d.X; c01 += d.X * d.Y; c02 += d.X * d.Z;
            c11 += d.Y * d.Y; c12 += d.Y * d.Z; c22 += d.Z * d.Z;
        }
        double inv = 1.0 / Math.Max(1, verts.Length);
        JacobiEigen3x3(c00 * inv, c01 * inv, c02 * inv, c11 * inv, c12 * inv, c22 * inv, out _, out var evecs);
        return evecs;
    }

    private static Vec3[] SampleVertices(Vec3[] verts, int maxCount)
    {
        if (verts.Length <= maxCount)
            return (Vec3[])verts.Clone();
        var res = new Vec3[maxCount];
        double step = (double)verts.Length / maxCount;
        for (int i = 0; i < maxCount; i++)
            res[i] = verts[Math.Min(verts.Length - 1, (int)(i * step))];
        return res;
    }

    private static (Vec3 Centroid, Vec3 Normal)[] SampleTriangles(MeshData mesh, int maxCount)
    {
        int n = Math.Min(mesh.TriangleCount, maxCount);
        var res = new (Vec3, Vec3)[n];
        double step = (double)mesh.TriangleCount / Math.Max(1, n);
        for (int i = 0; i < n; i++)
        {
            int t = Math.Min(mesh.TriangleCount - 1, (int)(i * step));
            res[i] = (mesh.Centroid(t), mesh.Normal(t));
        }
        return res;
    }

    private static QuadMesh CompactUsedVertices(QuadMesh qm)
    {
        bool allUsed = true;
        for (int v = 0; v < qm.Vertices.Length; v++)
        {
            if (!qm.VertexUsed[v]) { allUsed = false; break; }
        }
        if (allUsed) return qm;

        var remap = new int[qm.Vertices.Length];
        Array.Fill(remap, -1);
        var verts = new List<Vec3>(qm.Vertices.Length);
        var quads = new int[qm.Quads.Length][];

        for (int qi = 0; qi < qm.Quads.Length; qi++)
        {
            var q = qm.Quads[qi];
            var nq = new int[4];
            for (int c = 0; c < 4; c++)
            {
                int oldV = q[c];
                int newV = remap[oldV];
                if (newV < 0)
                {
                    newV = verts.Count;
                    remap[oldV] = newV;
                    verts.Add(qm.Vertices[oldV]);
                }
                nq[c] = newV;
            }
            quads[qi] = nq;
        }
        return new QuadMesh(verts.ToArray(), quads);
    }

    private static double ComputeAverageQuadEdgeLength(QuadMesh qm)
    {
        double sum = 0.0;
        int count = 0;
        for (int qi = 0; qi < qm.Quads.Length; qi++)
        {
            var q = qm.Quads[qi];
            for (int e = 0; e < 4; e++)
            {
                sum += (qm.Vertices[q[(e + 1) & 3]] - qm.Vertices[q[e]]).Length;
                count++;
            }
        }
        return count > 0 ? sum / count : 0.0;
    }

    private static void JacobiEigen3x3(
        double a00, double a01, double a02, double a11, double a12, double a22,
        out double[] evals, out Vec3[] evecs)
    {
        double[,] a = { { a00, a01, a02 }, { a01, a11, a12 }, { a02, a12, a22 } };
        double[,] v = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };

        for (int sweep = 0; sweep < 30; sweep++)
        {
            int p = 0, q = 1;
            double maxOff = Math.Abs(a[0, 1]);
            if (Math.Abs(a[0, 2]) > maxOff) { maxOff = Math.Abs(a[0, 2]); p = 0; q = 2; }
            if (Math.Abs(a[1, 2]) > maxOff) { maxOff = Math.Abs(a[1, 2]); p = 1; q = 2; }
            if (maxOff < 1e-15) break;

            double app = a[p, p], aqq = a[q, q], apq = a[p, q];
            double tau = (aqq - app) / (2.0 * apq);
            double t = tau >= 0 ? 1.0 / (tau + Math.Sqrt(1.0 + tau * tau))
                                : -1.0 / (-tau + Math.Sqrt(1.0 + tau * tau));
            double c = 1.0 / Math.Sqrt(1.0 + t * t);
            double s = t * c;

            a[p, p] = app - t * apq;
            a[q, q] = aqq + t * apq;
            a[p, q] = a[q, p] = 0.0;

            int r = 3 - p - q;
            double arp = a[r, p], arq = a[r, q];
            a[r, p] = a[p, r] = c * arp - s * arq;
            a[r, q] = a[q, r] = s * arp + c * arq;

            for (int k = 0; k < 3; k++)
            {
                double vkp = v[k, p], vkq = v[k, q];
                v[k, p] = c * vkp - s * vkq;
                v[k, q] = s * vkp + c * vkq;
            }
        }

        evals = [a[0, 0], a[1, 1], a[2, 2]];
        evecs =
        [
            new Vec3(v[0, 0], v[1, 0], v[2, 0]),
            new Vec3(v[0, 1], v[1, 1], v[2, 1]),
            new Vec3(v[0, 2], v[1, 2], v[2, 2])
        ];
    }
}
