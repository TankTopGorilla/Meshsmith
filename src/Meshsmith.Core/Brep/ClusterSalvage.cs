using System.Globalization;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using OCC.Core.BRep;
using OCC.Core.TopAbs;
using OCC.Core.TopExp;
using OCC.Core.TopTools;
using OCC.Core.TopoDS;

namespace Meshsmith.Core.Brep;

/// <summary>Result of per-cluster seam salvage over an invalid or open analytic B-Rep.</summary>
public sealed record ClusterSalvageResult(
    SolidResult Sewed,
    HashSet<int> BlamedRegions,
    int ClustersFound,
    int CandidateAttempts,
    bool AdmittedOpenShell);

/// <summary>
/// Per-cluster free-edge seam salvage. Groups free edges on a failed/open sewn B-Rep into connected
/// seam clusters, attributes each free edge strictly to analytic regions whose mesh boundary edges
/// coincide with the free edge (endpoints AND midpoint — never interior vertices or corner-only
/// innocent neighbors), and searches minimal blame subsets under a strictly monotone acceptance gate.
/// </summary>
public static class ClusterSalvage
{
    private readonly record struct FreeEdgeInfo(int Index, Vec3 P0, Vec3 PMid, Vec3 P1);

    private readonly record struct BoundarySegment(Vec3 A, Vec3 B, Vec3 Min, Vec3 Max);

    private sealed class RegionBoundaryIndex
    {
        public required int RegionId { get; init; }
        public required Vec3 Min { get; init; }
        public required Vec3 Max { get; init; }
        public required BoundarySegment[] Segments { get; init; }

        public bool ContainsExpanded(Vec3 p, double tol) =>
            p.X >= Min.X - tol && p.X <= Max.X + tol &&
            p.Y >= Min.Y - tol && p.Y <= Max.Y + tol &&
            p.Z >= Min.Z - tol && p.Z <= Max.Z + tol;

        public double DistanceToBoundary(Vec3 p, double cutoff)
        {
            if (!ContainsExpanded(p, cutoff)) return double.PositiveInfinity;
            double bestSq = cutoff * cutoff;
            bool found = false;
            var segs = Segments;
            for (int i = 0; i < segs.Length; i++)
            {
                var s = segs[i];
                if (p.X < s.Min.X - cutoff || p.X > s.Max.X + cutoff ||
                    p.Y < s.Min.Y - cutoff || p.Y > s.Max.Y + cutoff ||
                    p.Z < s.Min.Z - cutoff || p.Z > s.Max.Z + cutoff)
                    continue;

                double dSq = PointSegmentDistanceSq(p, s.A, s.B);
                if (dSq <= bestSq)
                {
                    bestSq = dSq;
                    found = true;
                }
            }
            return found ? Math.Sqrt(bestSq) : double.PositiveInfinity;
        }
    }

    internal static (double ClusterTol, double StrictTol, double RelaxedTol) ComputeTolerances(double sewTol, double diagonal)
    {
        double diag = double.IsFinite(diagonal) && diagonal > 0.0 ? diagonal : 1.0;
        double safeSew = double.IsFinite(sewTol) && sewTol > 0.0 ? sewTol : 0.0;
        double strictFloor = Math.Clamp(1e-6 * diag, 1e-7, 1e-4);
        double relaxedFloor = Math.Clamp(1e-5 * diag, 1e-6, 1e-3);
        double clusterTol = Math.Max(2.0 * safeSew, strictFloor);
        double strictTol = Math.Max(2.0 * safeSew, strictFloor);
        double relaxedTol = Math.Max(8.0 * safeSew, relaxedFloor);
        return (clusterTol, strictTol, relaxedTol);
    }

    public static ClusterSalvageResult? TrySalvage(
        SolidResult initialSewed,
        MeshData mesh,
        IReadOnlyList<ClassifiedRegion> regions,
        IReadOnlyList<TopoDS_Face>?[] regionFaces,
        double sewTol,
        bool closedFaces,
        bool requireClosedSolid,
        Func<SolidResult, IReadOnlyList<ClassifiedRegion>, MeshData, double, CancellationToken, HashSet<int>> fallbackBlamer,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(initialSewed);
        ArgumentNullException.ThrowIfNull(mesh);
        ArgumentNullException.ThrowIfNull(regions);
        ArgumentNullException.ThrowIfNull(regionFaces);
        ArgumentNullException.ThrowIfNull(fallbackBlamer);
        cancellationToken.ThrowIfCancellationRequested();

        if (regions.Count == 0) return null;
        if (initialSewed.IsValid && initialSewed.FreeEdges == 0) return null;

        int totalAnalyticCount = 0;
        for (int r = 0; r < regions.Count; r++)
            if (regionFaces[r] is not null) totalAnalyticCount++;
        if (totalAnalyticCount <= 1) return null;

        double meshAreaTruth = 0.0;
        for (int t = 0; t < mesh.TriangleCount; t++) meshAreaTruth += mesh.Area(t);

        lock (NativeLoader.OcctGate)
        {
            var freeEdges = ExtractFreeEdges(initialSewed.Shape, cancellationToken);
            if (freeEdges.Count == 0)
                return null;

            var (clusterTol, strictTol, relaxedTol) = ComputeTolerances(sewTol, mesh.Diagonal);
            var clusters = GroupFreeEdgeClusters(freeEdges, clusterTol, cancellationToken);
            int clustersFound = clusters.Count;

            // Build strict boundary-edge indices ONLY for analytic regions (never interior edges/vertices!).
            var boundaryIndices = BuildRegionBoundaryIndices(mesh, regions, regionFaces, cancellationToken);

            // Attribute each free edge to analytic regions whose mesh boundary edges lie along P0, PMid, AND P1.
            var edgeMatchedRegions = new HashSet<int>[freeEdges.Count];
            var globalHits = new Dictionary<int, int>();

            for (int i = 0; i < freeEdges.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var matched = AttributeFreeEdge(freeEdges[i], boundaryIndices, strictTol, relaxedTol);
                edgeMatchedRegions[i] = matched;
                foreach (int r in matched)
                    globalHits[r] = globalHits.GetValueOrDefault(r) + 1;
            }

            // Build ranked candidate blame subsets (Tier 1: minimal seam offenders; Tier 2: all strict seam matches).
            var tier1Candidates = BuildTier1Candidates(clusters, edgeMatchedRegions, globalHits, regions);
            var tier2Candidate = new HashSet<int>();
            foreach (var m in edgeMatchedRegions)
                foreach (int r in m) tier2Candidate.Add(r);

            var triedKeys = new HashSet<string>(StringComparer.Ordinal);
            int candidateAttempts = 0;

            SolidResult? bestSewed = null;
            HashSet<int>? bestBlamed = null;
            bool bestUsable = false;
            double bestAnalyticArea = -1.0;

            bool IsBetter(bool candUsable, SolidResult candSewed, HashSet<int> candBlamed, double candAnalyticArea)
            {
                if (bestSewed is null || bestBlamed is null) return true;
                if (candUsable != bestUsable) return candUsable;

                if (candUsable)
                {
                    if (candBlamed.Count != bestBlamed.Count)
                        return candBlamed.Count < bestBlamed.Count;
                    return candAnalyticArea > bestAnalyticArea + 1e-9;
                }

                // Both are admitted open shells: prefer fewest free edges, tie-break fewest blamed regions, then preserved area.
                if (candSewed.FreeEdges != bestSewed.FreeEdges)
                    return candSewed.FreeEdges < bestSewed.FreeEdges;
                if (candBlamed.Count != bestBlamed.Count)
                    return candBlamed.Count < bestBlamed.Count;
                return candAnalyticArea > bestAnalyticArea + 1e-9;
            }

            void EvaluateCandidate(HashSet<int> rawBlamed)
            {
                cancellationToken.ThrowIfCancellationRequested();

                // Restrict blame strictly to analytic regions that have built faces.
                var blamed = new HashSet<int>();
                foreach (int r in rawBlamed)
                {
                    if (r >= 0 && r < regions.Count && regionFaces[r] is not null)
                        blamed.Add(r);
                }

                if (blamed.Count == 0 || blamed.Count >= totalAnalyticCount) return;

                string key = CanonicalSetKey(blamed);
                if (!triedKeys.Add(key)) return;

                candidateAttempts++;
                var salvaged = new List<TopoDS_Shape>();
                var salvagedTris = new List<int>();
                double preservedAnalyticArea = 0.0;

                for (int r = 0; r < regions.Count; r++)
                {
                    if (!blamed.Contains(r) && regionFaces[r] is { } keptFaces)
                    {
                        salvaged.AddRange(keptFaces);
                        preservedAnalyticArea += Math.Max(regions[r].Area, 0.0);
                    }
                    else
                    {
                        salvagedTris.AddRange(regions[r].Triangles);
                    }
                }

                if (salvagedTris.Count > 0)
                    salvaged.AddRange(FacetedBuilder.BuildShells(mesh, salvagedTris, cancellationToken));

                var attempt = SolidBuilder.SewRobust(salvaged, sewTol, unify: !closedFaces, cancellationToken: cancellationToken);
                GC.KeepAlive(salvaged);

                double attemptArea = attempt.Shape.Area();
                bool areaSane = ConversionPipeline.AreaIsSane(attemptArea, meshAreaTruth);
                bool usable = attempt.IsValid && attempt.FreeEdges == 0 && areaSane;
                bool admitOpen = !requireClosedSolid
                    && attempt.FreeEdges > 0
                    && attempt.FreeEdges < initialSewed.FreeEdges
                    && areaSane;

                if (!usable && !admitOpen) return;

                if (IsBetter(usable, attempt, blamed, preservedAnalyticArea))
                {
                    bestSewed = attempt;
                    bestBlamed = blamed;
                    bestUsable = usable;
                    bestAnalyticArea = preservedAnalyticArea;
                }
            }

            // Tier 1: minimal offending region subsets per cluster.
            foreach (var cand in tier1Candidates)
                EvaluateCandidate(cand);

            // Tier 2: all strict seam-matched regions (only if Tier 1 did not yield a valid closed solid).
            if (!bestUsable && tier2Candidate.Count > 0)
                EvaluateCandidate(tier2Candidate);

            // Tier 3: compare against legacy fallbackBlamer ONLY if minimal cluster sets did not yield a valid closed solid.
            if (!bestUsable)
            {
                var fallback = fallbackBlamer(initialSewed, regions, mesh, sewTol, cancellationToken);
                if (fallback.Count > 0)
                    EvaluateCandidate(fallback);
            }

            if (bestSewed is null || bestBlamed is null)
                return null;

            return new ClusterSalvageResult(
                bestSewed,
                bestBlamed,
                clustersFound,
                candidateAttempts,
                AdmittedOpenShell: !bestUsable);
        }
    }

    private static List<FreeEdgeInfo> ExtractFreeEdges(TopoDS_Shape shape, CancellationToken cancellationToken)
    {
        var edgeMap = new TopTools_IndexedMapOfShape();
        var edges = new List<TopoDS_Edge>();
        var ownerFace = new List<TopoDS_Face>();
        var useCount = new List<int>();

        var fx = new TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_FACE);
        while (fx.More())
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = TopoDS.Face(fx.Current());
            var ea = new TopExp_Explorer(face, TopAbs_ShapeEnum.TopAbs_EDGE);
            while (ea.More())
            {
                var e = TopoDS.Edge(ea.Current());
                int at = edgeMap.Add(e) - 1;
                if (at == edges.Count)
                {
                    edges.Add(e);
                    ownerFace.Add(face);
                    useCount.Add(1);
                }
                else
                {
                    useCount[at]++;
                }
                ea.Next();
            }
            ea.Dispose();
            fx.Next();
        }
        fx.Dispose();

        var freeEdges = new List<FreeEdgeInfo>();
        for (int i = 0; i < edges.Count; i++)
        {
            if (useCount[i] != 1) continue;
            var edge = edges[i];
            if (BRep_Tool.Degenerated(edge)) continue;
            if (BRep_Tool.IsClosed(edge, ownerFace[i])) continue;

            if (TrySampleEdgePoints(edge, out var p0, out var pMid, out var p1))
                freeEdges.Add(new FreeEdgeInfo(freeEdges.Count, p0, pMid, p1));
        }

        GC.KeepAlive(edgeMap);
        return freeEdges;
    }

    private static bool TrySampleEdgePoints(TopoDS_Edge edge, out Vec3 p0, out Vec3 pMid, out Vec3 p1)
    {
        p0 = pMid = p1 = Vec3.Zero;
        double t0 = 0.0, t1 = 0.0;
        var curve = BRep_Tool.Curve(edge, ref t0, ref t1);
        if (curve is not null && double.IsFinite(t0) && double.IsFinite(t1))
        {
            p0 = Vec3.From(curve.Value(t0));
            pMid = Vec3.From(curve.Value(0.5 * (t0 + t1)));
            p1 = Vec3.From(curve.Value(t1));
            GC.KeepAlive(curve);
            return p0.IsFinite && pMid.IsFinite && p1.IsFinite;
        }

        // Fallback when 3D curve handle is null: sample vertices directly.
        var verts = new List<Vec3>(2);
        var vx = new TopExp_Explorer(edge, TopAbs_ShapeEnum.TopAbs_VERTEX);
        while (vx.More())
        {
            verts.Add(Vec3.From(BRep_Tool.Pnt(TopoDS.Vertex(vx.Current()))));
            vx.Next();
        }
        vx.Dispose();
        if (verts.Count < 2) return false;

        p0 = verts[0];
        p1 = verts[^1];
        pMid = (p0 + p1) * 0.5;
        return p0.IsFinite && p1.IsFinite;
    }

    private static List<List<int>> GroupFreeEdgeClusters(
        List<FreeEdgeInfo> freeEdges, double tol, CancellationToken cancellationToken)
    {
        int n = freeEdges.Count;
        var parent = new int[n];
        var rank = new int[n];
        for (int i = 0; i < n; i++) parent[i] = i;

        static int Find(int[] p, int x)
        {
            while (p[x] != x) { p[x] = p[p[x]]; x = p[x]; }
            return x;
        }

        static void Union(int[] p, int[] r, int a, int b)
        {
            int ra = Find(p, a), rb = Find(p, b);
            if (ra == rb) return;
            if (r[ra] < r[rb]) p[ra] = rb;
            else if (r[ra] > r[rb]) p[rb] = ra;
            else { p[rb] = ra; r[ra]++; }
        }

        double cellSize = Math.Max(tol, 1e-9);
        var grid = new Dictionary<(long, long, long), List<(int EdgeIdx, Vec3 Pt)>>(n * 2);

        void InsertAndLink(int edgeIdx, Vec3 pt)
        {
            var (cx, cy, cz) = Cell(pt, cellSize);
            for (long dx = -1; dx <= 1; dx++)
            for (long dy = -1; dy <= 1; dy++)
            for (long dz = -1; dz <= 1; dz++)
            {
                if (!grid.TryGetValue((cx + dx, cy + dy, cz + dz), out var bucket)) continue;
                for (int k = 0; k < bucket.Count; k++)
                {
                    if ((bucket[k].Pt - pt).Length <= tol)
                        Union(parent, rank, edgeIdx, bucket[k].EdgeIdx);
                }
            }

            if (!grid.TryGetValue((cx, cy, cz), out var selfBucket))
                grid[(cx, cy, cz)] = selfBucket = new List<(int, Vec3)>(2);
            selfBucket.Add((edgeIdx, pt));
        }

        for (int i = 0; i < n; i++)
        {
            if ((i & 255) == 0) cancellationToken.ThrowIfCancellationRequested();
            InsertAndLink(i, freeEdges[i].P0);
            InsertAndLink(i, freeEdges[i].P1);
        }

        var groups = new Dictionary<int, List<int>>();
        for (int i = 0; i < n; i++)
        {
            int root = Find(parent, i);
            if (!groups.TryGetValue(root, out var list))
                groups[root] = list = new List<int>();
            list.Add(i);
        }

        return groups.Values
            .OrderByDescending(g => g.Count)
            .ThenBy(g => g[0])
            .ToList();
    }

    private static List<RegionBoundaryIndex> BuildRegionBoundaryIndices(
        MeshData mesh,
        IReadOnlyList<ClassifiedRegion> regions,
        IReadOnlyList<TopoDS_Face>?[] regionFaces,
        CancellationToken cancellationToken)
    {
        // Count global undirected mesh edge uses so genuine input-mesh open borders (globalUse == 1)
        // are never attributed as failed inter-region analytic seams — faceting a wall cannot close
        // a hole that already existed in the input mesh.
        var globalEdgeUse = new Dictionary<(int Lo, int Hi), int>(mesh.TriangleCount * 2);
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            if ((t & 2047) == 0) cancellationToken.ThrowIfCancellationRequested();
            int b = t * 3;
            int v0 = mesh.Indices[b];
            int v1 = mesh.Indices[b + 1];
            int v2 = mesh.Indices[b + 2];
            CountEdge(globalEdgeUse, v0, v1);
            CountEdge(globalEdgeUse, v1, v2);
            CountEdge(globalEdgeUse, v2, v0);
        }

        var result = new List<RegionBoundaryIndex>(regions.Count);

        for (int r = 0; r < regions.Count; r++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (regionFaces[r] is null) continue;

            var tris = regions[r].Triangles;
            if (tris.Length == 0) continue;

            // Undirected edges used exactly ONCE inside region r AND >= 2 times globally are true inter-region seams.
            var edgeUse = new Dictionary<(int Lo, int Hi), int>(tris.Length * 2);
            for (int i = 0; i < tris.Length; i++)
            {
                int b = tris[i] * 3;
                int v0 = mesh.Indices[b];
                int v1 = mesh.Indices[b + 1];
                int v2 = mesh.Indices[b + 2];
                CountEdge(edgeUse, v0, v1);
                CountEdge(edgeUse, v1, v2);
                CountEdge(edgeUse, v2, v0);
            }

            var segs = new List<BoundarySegment>();
            double minX = double.MaxValue, minY = double.MaxValue, minZ = double.MaxValue;
            double maxX = double.MinValue, maxY = double.MinValue, maxZ = double.MinValue;

            foreach (var kv in edgeUse)
            {
                if (kv.Value != 1) continue;
                if (globalEdgeUse.GetValueOrDefault(kv.Key) < 2) continue;

                var a = mesh.Vertices[kv.Key.Lo];
                var b = mesh.Vertices[kv.Key.Hi];
                var sMin = new Vec3(Math.Min(a.X, b.X), Math.Min(a.Y, b.Y), Math.Min(a.Z, b.Z));
                var sMax = new Vec3(Math.Max(a.X, b.X), Math.Max(a.Y, b.Y), Math.Max(a.Z, b.Z));
                segs.Add(new BoundarySegment(a, b, sMin, sMax));

                if (sMin.X < minX) minX = sMin.X;
                if (sMin.Y < minY) minY = sMin.Y;
                if (sMin.Z < minZ) minZ = sMin.Z;
                if (sMax.X > maxX) maxX = sMax.X;
                if (sMax.Y > maxY) maxY = sMax.Y;
                if (sMax.Z > maxZ) maxZ = sMax.Z;
            }

            if (segs.Count == 0) continue;
            result.Add(new RegionBoundaryIndex
            {
                RegionId = r,
                Min = new Vec3(minX, minY, minZ),
                Max = new Vec3(maxX, maxY, maxZ),
                Segments = segs.ToArray()
            });
        }

        return result;
    }

    private static HashSet<int> AttributeFreeEdge(
        FreeEdgeInfo edge,
        List<RegionBoundaryIndex> boundaryIndices,
        double strictTol,
        double relaxedTol)
    {
        var matched = new HashSet<int>();

        // Strict pass: BOTH endpoints AND edge midpoint must lie within strictTol of the region's mesh boundary.
        for (int i = 0; i < boundaryIndices.Count; i++)
        {
            var idx = boundaryIndices[i];
            if (!idx.ContainsExpanded(edge.P0, strictTol)
                || !idx.ContainsExpanded(edge.PMid, strictTol)
                || !idx.ContainsExpanded(edge.P1, strictTol))
                continue;

            if (idx.DistanceToBoundary(edge.P0, strictTol) <= strictTol
                && idx.DistanceToBoundary(edge.PMid, strictTol) <= strictTol
                && idx.DistanceToBoundary(edge.P1, strictTol) <= strictTol)
            {
                matched.Add(idx.RegionId);
            }
        }

        if (matched.Count > 0) return matched;

        // Relaxed pass (e.g., an analytic face boundary drifted by several sewTol away from its mesh seam):
        // still require ALL THREE (P0, PMid, P1) within relaxedTol, selecting the closest boundary match(es).
        var scored = new List<(int RegionId, double MaxDist)>();
        for (int i = 0; i < boundaryIndices.Count; i++)
        {
            var idx = boundaryIndices[i];
            if (!idx.ContainsExpanded(edge.P0, relaxedTol)
                || !idx.ContainsExpanded(edge.PMid, relaxedTol)
                || !idx.ContainsExpanded(edge.P1, relaxedTol))
                continue;

            double d0 = idx.DistanceToBoundary(edge.P0, relaxedTol);
            if (d0 > relaxedTol) continue;
            double dm = idx.DistanceToBoundary(edge.PMid, relaxedTol);
            if (dm > relaxedTol) continue;
            double d1 = idx.DistanceToBoundary(edge.P1, relaxedTol);
            if (d1 > relaxedTol) continue;

            scored.Add((idx.RegionId, Math.Max(d0, Math.Max(dm, d1))));
        }

        if (scored.Count > 0)
        {
            double bestDist = scored.Min(s => s.MaxDist);
            double keepCut = Math.Max(bestDist * 1.5, strictTol);
            foreach (var (rId, d) in scored)
                if (d <= keepCut) matched.Add(rId);
        }

        return matched;
    }

    private static List<HashSet<int>> BuildTier1Candidates(
        List<List<int>> clusters,
        HashSet<int>[] edgeMatchedRegions,
        Dictionary<int, int> globalHits,
        IReadOnlyList<ClassifiedRegion> regions)
    {
        var candidates = new List<HashSet<int>>(4);

        // Candidate 1a: Greedy minimum hitting set per cluster (covers every attributed free edge
        // with the fewest regions, preferring highest hit count and smallest area on ties).
        var hittingSet = new HashSet<int>();
        var tieAlts = new List<(int Primary, int Alt)>();

        foreach (var cluster in clusters)
        {
            var uncovered = new List<int>(cluster.Count);
            foreach (int edgeIdx in cluster)
                if (edgeMatchedRegions[edgeIdx].Count > 0) uncovered.Add(edgeIdx);

            while (uncovered.Count > 0)
            {
                var coverCounts = new Dictionary<int, int>();
                foreach (int edgeIdx in uncovered)
                {
                    foreach (int r in edgeMatchedRegions[edgeIdx])
                        coverCounts[r] = coverCounts.GetValueOrDefault(r) + 1;
                }
                if (coverCounts.Count == 0) break;

                var ranked = coverCounts.Keys
                    .OrderByDescending(r => coverCounts[r])
                    .ThenByDescending(r => globalHits.GetValueOrDefault(r))
                    .ThenBy(r => regions[r].Area)
                    .ThenBy(r => r)
                    .ToList();

                int pick = ranked[0];
                hittingSet.Add(pick);

                // Record a single-region swap alternative if the runner-up covers the EXACT same number of edges.
                if (ranked.Count >= 2 && coverCounts[ranked[1]] == coverCounts[pick] && tieAlts.Count < 2)
                    tieAlts.Add((pick, ranked[1]));

                uncovered.RemoveAll(edgeIdx => edgeMatchedRegions[edgeIdx].Contains(pick));
            }
        }

        if (hittingSet.Count > 0)
            candidates.Add(hittingSet);

        // Candidate 1b: Regions with >= 2 free-edge hits (dominant multi-edge seam offenders).
        var multiHit = new HashSet<int>();
        foreach (var kv in globalHits)
            if (kv.Value >= 2) multiHit.Add(kv.Key);
        if (multiHit.Count > 0)
            candidates.Add(multiHit);

        // Candidate 1c: Tied runner-up single swap (handles a 1-seam failure where the larger of two
        // adjacent regions was the actual defective face).
        foreach (var (primary, alt) in tieAlts)
        {
            var swapped = new HashSet<int>(hittingSet);
            swapped.Remove(primary);
            swapped.Add(alt);
            if (swapped.Count > 0)
                candidates.Add(swapped);
        }

        // Candidate 1d: Single highest-hit offending region (isolates one dominant defective face even
        // when secondary clusters touch unrelated seams).
        if (globalHits.Count > 0)
        {
            int topOffender = globalHits.Keys
                .OrderByDescending(r => globalHits[r])
                .ThenBy(r => regions[r].Area)
                .ThenBy(r => r)
                .First();
            candidates.Add(new HashSet<int> { topOffender });
        }

        return candidates;
    }

    private static void CountEdge(Dictionary<(int Lo, int Hi), int> map, int a, int b)
    {
        if (a == b) return;
        var key = a < b ? (a, b) : (b, a);
        map[key] = map.GetValueOrDefault(key) + 1;
    }

    private static double PointSegmentDistanceSq(Vec3 p, Vec3 a, Vec3 b)
    {
        var ab = b - a;
        var ap = p - a;
        double lenSq = Vec3.Dot(ab, ab);
        if (lenSq <= 1e-24) return Vec3.Dot(ap, ap);
        double t = Math.Clamp(Vec3.Dot(ap, ab) / lenSq, 0.0, 1.0);
        var proj = a + ab * t;
        var diff = p - proj;
        return Vec3.Dot(diff, diff);
    }

    private static (long, long, long) Cell(Vec3 p, double size) =>
        ((long)Math.Floor(p.X / size), (long)Math.Floor(p.Y / size), (long)Math.Floor(p.Z / size));

    private static string CanonicalSetKey(HashSet<int> set)
    {
        var arr = set.ToArray();
        Array.Sort(arr);
        var parts = new string[arr.Length];
        for (int i = 0; i < arr.Length; i++)
            parts[i] = arr[i].ToString(CultureInfo.InvariantCulture);
        return string.Join(',', parts);
    }
}
