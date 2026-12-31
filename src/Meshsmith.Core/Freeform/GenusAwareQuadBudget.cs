using System.Globalization;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Topology- and feature-complexity analysis used to scale the automatic quad-remesh budget on
/// high-genus, multi-hole, or ridge-dense mechanical meshes while keeping smooth automotive
/// bumper presets fast and lean.
/// </summary>
public sealed record QuadBudgetAnalysis(
    int EstimatedGenus,
    int BoundaryLoopCount,
    double FeatureRidgeLengthRatio,
    double CurvatureComplexity,
    int BaseTargetQuads,
    int RecommendedTargetQuads,
    string Summary);

/// <summary>
/// Computes Euler characteristic (<c>chi = V - E + F</c>), topological genus
/// (<c>g = max(0, (2*C - chi - b) / 2)</c>), feature-ridge length ratio, and integrated dihedral
/// curvature complexity to recommend an adaptive quad budget when no explicit <c>TargetQuads</c>
/// override was provided.
/// </summary>
public static class GenusAwareQuadBudget
{
    private const double MaxScaleMultiplier = 1.65;
    private const int AbsoluteQuadCeiling = 6500;

    private readonly struct EdgeKey : IEquatable<EdgeKey>
    {
        public readonly int U, V;
        public EdgeKey(int a, int b)
        {
            if (a < b) { U = a; V = b; }
            else { U = b; V = a; }
        }
        public bool Equals(EdgeKey other) => U == other.U && V == other.V;
        public override bool Equals(object? obj) => obj is EdgeKey o && Equals(o);
        public override int GetHashCode() => unchecked((U * 73856093) ^ (V * 19349663));
    }

    public static QuadBudgetAnalysis Compute(
        MeshData componentMesh,
        int boundaryLoopCount,
        double featureRidgeLengthMm,
        int baseTargetQuads)
    {
        ArgumentNullException.ThrowIfNull(componentMesh);

        int safeBase = Math.Max(1, baseTargetQuads);
        int safeLoopsInput = Math.Max(0, boundaryLoopCount);
        int nTris = componentMesh.TriangleCount;
        int nVerts = componentMesh.Vertices.Length;

        if (nTris == 0 || nVerts == 0)
        {
            return new QuadBudgetAnalysis(
                EstimatedGenus: 0,
                BoundaryLoopCount: safeLoopsInput,
                FeatureRidgeLengthRatio: 0.0,
                CurvatureComplexity: 0.0,
                BaseTargetQuads: safeBase,
                RecommendedTargetQuads: safeBase,
                Summary: string.Format(
                    CultureInfo.InvariantCulture,
                    "empty mesh: kept base target {0} quads",
                    safeBase));
        }

        double diag = componentMesh.Diagonal;
        if (!double.IsFinite(diag) || diag <= 1e-6) diag = 1.0;

        // 1. Single pass over triangles: used vertices, edge-to-triangle incidence, triangle normals,
        //    and union-find connected components for exact Euler characteristic chi = V - E + F.
        var vertUsed = new bool[nVerts];
        var parent = new int[nVerts];
        for (int i = 0; i < nVerts; i++) parent[i] = i;

        int Find(int x)
        {
            while (parent[x] != x)
            {
                parent[x] = parent[parent[x]];
                x = parent[x];
            }
            return x;
        }

        void Union(int a, int b)
        {
            int ra = Find(a), rb = Find(b);
            if (ra != rb) parent[ra] = rb;
        }

        var normals = new Vec3[nTris];
        var edgeMap = new Dictionary<EdgeKey, (int T0, int T1, int Count)>(Math.Min(nTris * 2, 4_000_000));

        void RegisterEdge(int u, int v, int t)
        {
            if (u == v) return;
            var k = new EdgeKey(u, v);
            if (!edgeMap.TryGetValue(k, out var info))
                edgeMap[k] = (t, -1, 1);
            else if (info.Count == 1)
                edgeMap[k] = (info.T0, t, 2);
            else
                edgeMap[k] = (info.T0, info.T1, info.Count + 1);
        }

        int validFaces = 0;
        for (int t = 0; t < nTris; t++)
        {
            int a = componentMesh.Indices[t * 3];
            int b = componentMesh.Indices[t * 3 + 1];
            int c = componentMesh.Indices[t * 3 + 2];
            if ((uint)a >= (uint)nVerts || (uint)b >= (uint)nVerts || (uint)c >= (uint)nVerts)
                continue;
            if (a == b || b == c || a == c) continue;

            var va = componentMesh.Vertices[a];
            var vb = componentMesh.Vertices[b];
            var vc = componentMesh.Vertices[c];
            if (!va.IsFinite || !vb.IsFinite || !vc.IsFinite) continue;

            validFaces++;
            vertUsed[a] = true;
            vertUsed[b] = true;
            vertUsed[c] = true;
            Union(a, b);
            Union(b, c);

            var cr = Vec3.Cross(vb - va, vc - va);
            double len = cr.Length;
            normals[t] = len > 1e-12 ? cr / len : Vec3.Zero;

            RegisterEdge(a, b, t);
            RegisterEdge(b, c, t);
            RegisterEdge(c, a, t);
        }

        if (validFaces == 0)
        {
            return new QuadBudgetAnalysis(
                EstimatedGenus: 0,
                BoundaryLoopCount: safeLoopsInput,
                FeatureRidgeLengthRatio: 0.0,
                CurvatureComplexity: 0.0,
                BaseTargetQuads: safeBase,
                RecommendedTargetQuads: safeBase,
                Summary: string.Format(
                    CultureInfo.InvariantCulture,
                    "no valid triangles: kept base target {0} quads",
                    safeBase));
        }

        int usedVertCount = 0;
        var roots = new HashSet<int>();
        for (int v = 0; v < nVerts; v++)
        {
            if (!vertUsed[v]) continue;
            usedVertCount++;
            roots.Add(Find(v));
        }
        int componentCount = Math.Max(1, roots.Count);

        int uniqueEdges = edgeMap.Count;
        int openEdges = 0;
        int nonManifoldEdges = 0;
        double dihedralLengthIntegral = 0.0;

        foreach (var (edge, info) in edgeMap)
        {
            if (info.Count == 1)
            {
                openEdges++;
            }
            else if (info.Count == 2)
            {
                var n0 = normals[info.T0];
                var n1 = normals[info.T1];
                if (n0.Length > 0.5 && n1.Length > 0.5)
                {
                    double dot = Math.Clamp(Vec3.Dot(n0, n1), -1.0, 1.0);
                    double angle = Math.Acos(dot);
                    double edgeLen = (componentMesh.Vertices[edge.V] - componentMesh.Vertices[edge.U]).Length;
                    if (double.IsFinite(angle) && double.IsFinite(edgeLen))
                        dihedralLengthIntegral += edgeLen * angle;
                }
            }
            else
            {
                nonManifoldEdges++;
            }
        }

        int measuredBoundaryLoops = safeLoopsInput;
        if (openEdges > 0 && measuredBoundaryLoops == 0)
            measuredBoundaryLoops = CountOpenBoundaryLoops(edgeMap);

        int bForEuler = openEdges == 0 ? 0 : measuredBoundaryLoops;

        // 2. Euler characteristic chi = V - E + F and genus g = max(0, (2*C - chi - b) / 2),
        //    clamped safely whenever non-manifold scan defects exist.
        long chi = (long)usedVertCount - uniqueEdges + validFaces;
        long numerator = 2L * componentCount - chi - bForEuler;
        int estimatedGenus = 0;
        bool topologyReliable = nonManifoldEdges == 0 || nonManifoldEdges <= Math.Max(2, validFaces / 200);
        if (topologyReliable && numerator > 0)
        {
            estimatedGenus = (int)Math.Clamp(numerator / 2L, 0L, 32L);
        }

        double safeRidgeMm = double.IsFinite(featureRidgeLengthMm) && featureRidgeLengthMm > 0.0
            ? featureRidgeLengthMm
            : 0.0;
        double ridgeLengthRatio = safeRidgeMm / diag;
        double curvatureComplexity = dihedralLengthIntegral / (diag * 4.0 * Math.PI);
        if (!double.IsFinite(curvatureComplexity) || curvatureComplexity < 0.0)
            curvatureComplexity = 0.0;

        // 3. Conservative scaling law: scale upward ONLY for genuine high-genus (g >= 2),
        //    dense-ridge multi-hole mechanical scans, or very dense sharp-ridge mechanical parts,
        //    capped strictly at <= 1.65 * base and <= 6500 so automotive bumper presets stay lean.
        double genusBoost = estimatedGenus >= 2
            ? Math.Min(0.45, 0.16 * (estimatedGenus - 1))
            : 0.0;

        double holeBoost = (measuredBoundaryLoops >= 4 && ridgeLengthRatio >= 4.0 && curvatureComplexity >= 2.5)
            ? Math.Min(0.20, 0.03 * (measuredBoundaryLoops - 3))
            : 0.0;

        double ridgeBoost = ridgeLengthRatio >= 6.0
            ? Math.Min(0.20, 0.04 * (ridgeLengthRatio - 5.5))
            : 0.0;

        double scale = Math.Clamp(1.0 + genusBoost + holeBoost + ridgeBoost, 1.0, MaxScaleMultiplier);
        int maxAllowed = Math.Max(safeBase, Math.Min(AbsoluteQuadCeiling, (int)Math.Floor(safeBase * MaxScaleMultiplier)));
        int recommended = Math.Clamp((int)Math.Round(safeBase * scale), safeBase, maxAllowed);

        string summary = string.Format(
            CultureInfo.InvariantCulture,
            "genus={0}, loops={1}, ridgeRatio={2:F2}, curv={3:F2}, quads={4}->{5} ({6:F2}x)",
            estimatedGenus,
            measuredBoundaryLoops,
            ridgeLengthRatio,
            curvatureComplexity,
            safeBase,
            recommended,
            (double)recommended / safeBase);

        return new QuadBudgetAnalysis(
            EstimatedGenus: estimatedGenus,
            BoundaryLoopCount: measuredBoundaryLoops,
            FeatureRidgeLengthRatio: ridgeLengthRatio,
            CurvatureComplexity: curvatureComplexity,
            BaseTargetQuads: safeBase,
            RecommendedTargetQuads: recommended,
            Summary: summary);
    }

    /// <summary>
    /// Computes total arc length (in mm) of sharp interior manifold edges exceeding
    /// <paramref name="creaseAngleDeg"/>, used to feed <see cref="Compute"/> cleanly.
    /// </summary>
    public static double EstimateFeatureRidgeLengthMm(MeshData mesh, double creaseAngleDeg = 35.0)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        int nTris = mesh.TriangleCount;
        int nVerts = mesh.Vertices.Length;
        if (nTris == 0 || nVerts == 0 || creaseAngleDeg <= 0.0 || creaseAngleDeg >= 180.0)
            return 0.0;

        double cosThresh = Math.Cos(creaseAngleDeg * Math.PI / 180.0);
        var normals = new Vec3[nTris];
        var edgeTris = new Dictionary<EdgeKey, (int T0, int T1)>(Math.Min(nTris * 2, 4_000_000));

        void AddEdge(int u, int v, int t)
        {
            if (u == v) return;
            var k = new EdgeKey(u, v);
            if (!edgeTris.TryGetValue(k, out var pair))
                edgeTris[k] = (t, -1);
            else if (pair.T1 == -1)
                edgeTris[k] = (pair.T0, t);
            else if (pair.T1 >= 0)
                edgeTris[k] = (pair.T0, -2);
        }

        for (int t = 0; t < nTris; t++)
        {
            int a = mesh.Indices[t * 3];
            int b = mesh.Indices[t * 3 + 1];
            int c = mesh.Indices[t * 3 + 2];
            if ((uint)a >= (uint)nVerts || (uint)b >= (uint)nVerts || (uint)c >= (uint)nVerts)
                continue;
            var cr = Vec3.Cross(mesh.Vertices[b] - mesh.Vertices[a], mesh.Vertices[c] - mesh.Vertices[a]);
            double len = cr.Length;
            normals[t] = len > 1e-12 ? cr / len : Vec3.Zero;
            AddEdge(a, b, t);
            AddEdge(b, c, t);
            AddEdge(c, a, t);
        }

        double totalLen = 0.0;
        foreach (var (edge, pair) in edgeTris)
        {
            if (pair.T1 < 0) continue;
            var n0 = normals[pair.T0];
            var n1 = normals[pair.T1];
            if (n0.Length < 0.5 || n1.Length < 0.5) continue;
            if (Vec3.Dot(n0, n1) <= cosThresh)
            {
                double len = (mesh.Vertices[edge.V] - mesh.Vertices[edge.U]).Length;
                if (double.IsFinite(len)) totalLen += len;
            }
        }
        return totalLen;
    }

    private static int CountOpenBoundaryLoops(Dictionary<EdgeKey, (int T0, int T1, int Count)> edgeMap)
    {
        var adj = new Dictionary<int, List<int>>();
        foreach (var (edge, info) in edgeMap)
        {
            if (info.Count != 1) continue;
            if (!adj.TryGetValue(edge.U, out var lu)) adj[edge.U] = lu = new List<int>(2);
            lu.Add(edge.V);
            if (!adj.TryGetValue(edge.V, out var lv)) adj[edge.V] = lv = new List<int>(2);
            lv.Add(edge.U);
        }

        var visited = new HashSet<int>(adj.Count);
        var queue = new Queue<int>();
        int loops = 0;
        foreach (int start in adj.Keys)
        {
            if (!visited.Add(start)) continue;
            loops++;
            queue.Enqueue(start);
            while (queue.Count > 0)
            {
                int u = queue.Dequeue();
                foreach (int nb in adj[u])
                    if (visited.Add(nb)) queue.Enqueue(nb);
            }
        }
        return loops;
    }
}
