using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Result of thin-walled closed-shell detection (e.g., a 3 mm thick closed automotive bumper shell).
/// Remeshing the outer skin alone and then solidifying the quad cage onto the real inner skin avoids
/// cross-wall collapse when quad edge length exceeds the wall thickness.
/// </summary>
public sealed record ThinWallDecomposition(
    MeshData OuterSkin,
    MeshData InnerSkin,
    double EstimatedThicknessMm,
    double CombinedSkinAreaRatio);

public static class ThinWallDetector
{
    /// <summary>
    /// Detects whether <paramref name="mesh"/> is a closed thin-walled shell made of two opposing
    /// skins separated by a sharp rim (&gt;= <paramref name="rimAngleDeg"/>). Returns null for open
    /// meshes or thick/bulky solids.
    /// </summary>
    public static ThinWallDecomposition? TryDecompose(
        MeshData mesh,
        double rimAngleDeg = 60.0,
        double maxThicknessToDiagonalRatio = 0.025)
    {
        if (mesh.TriangleCount < 64) return null;

        var topo = MeshTopology.Build(mesh);
        int openEdges = 0;
        for (int i = 0; i < topo.Neighbor.Length; i++)
            if (topo.Neighbor[i] < 0) openEdges++;

        double openRatio = (double)openEdges / Math.Max(1, topo.EdgeCount);
        if (openRatio > 0.01) return null; // Must be closed (or nearly closed)

        double totalArea = 0;
        for (int t = 0; t < mesh.TriangleCount; t++) totalArea += mesh.Area(t);
        if (totalArea <= 0) return null;

        double absVol = Math.Abs(mesh.SignedVolume());
        double diag = mesh.Diagonal;
        if (diag <= 1e-6 || absVol <= 0) return null;

        // For a thin plate of area A_one_side and thickness h, total surface area ~ 2*A_one_side and
        // volume ~ A_one_side * h, so h ~ 2 * Vol / TotalArea.
        double effThick = 2.0 * absVol / totalArea;
        if (effThick <= 0 || effThick / diag > maxThicknessToDiagonalRatio)
            return null;

        // Partition into smooth dihedral regions across edges < rimAngleDeg
        double cosThresh = Math.Cos(rimAngleDeg * Math.PI / 180.0);
        var seen = new bool[mesh.TriangleCount];
        var regions = new List<(double Area, List<int> Tris)>();
        var queue = new Queue<int>();

        for (int s = 0; s < mesh.TriangleCount; s++)
        {
            if (seen[s]) continue;
            seen[s] = true;
            queue.Enqueue(s);
            var list = new List<int>();
            double area = 0;
            while (queue.Count > 0)
            {
                int u = queue.Dequeue();
                list.Add(u);
                area += mesh.Area(u);
                var nu = mesh.Normal(u);
                for (int e = 0; e < 3; e++)
                {
                    int nb = topo.Neighbor[u * 3 + e];
                    if (nb < 0 || seen[nb]) continue;
                    if (Vec3.Dot(nu, mesh.Normal(nb)) >= cosThresh)
                    {
                        seen[nb] = true;
                        queue.Enqueue(nb);
                    }
                }
            }
            regions.Add((area, list));
        }

        if (regions.Count < 2) return null;
        regions.Sort((a, b) => b.Area.CompareTo(a.Area));

        double r0 = regions[0].Area;
        double r1 = regions[1].Area;
        double combinedRatio = (r0 + r1) / totalArea;
        if (combinedRatio < 0.72 || r1 < 0.55 * r0)
            return null;

        var skinA = ExtractSubMesh(mesh, regions[0].Tris);
        var skinB = ExtractSubMesh(mesh, regions[1].Tris);

        // Verify skins are actually opposing thin walls (back-to-back normals & distance ~ effThick)
        var indexB = new SpatialSurfaceIndex(skinB, maxDimCells: 48);
        int samples = Math.Min(256, skinA.TriangleCount);
        int step = Math.Max(1, skinA.TriangleCount / samples);
        var dists = new List<double>(samples);
        var normalDots = new List<double>(samples);
        var outwardDots = new List<double>(samples);

        for (int t = 0; t < skinA.TriangleCount; t += step)
        {
            var cA = skinA.Centroid(t);
            var nA = skinA.Normal(t);
            var hit = indexB.ClosestPointDetailed(cA);
            if (hit.TriangleIndex < 0) continue;
            dists.Add(hit.Dist);
            normalDots.Add(Vec3.Dot(nA, hit.Normal));
            var sep = cA - hit.Point;
            double sepLen = sep.Length;
            if (sepLen > 1e-9)
                outwardDots.Add(Vec3.Dot(sep / sepLen, nA));
        }

        if (dists.Count < 16) return null;
        dists.Sort();
        normalDots.Sort();
        outwardDots.Sort();

        double medDist = dists[dists.Count / 2];
        double medNormalDot = normalDots[normalDots.Count / 2];
        double medOutwardDot = outwardDots.Count > 0 ? outwardDots[outwardDots.Count / 2] : 1.0;

        // Skins must face away from each other and sit within plausible thickness range
        if (medNormalDot > -0.35) return null;
        if (medDist < 0.15 * effThick || medDist > 4.0 * effThick) return null;

        // If skinA's outward normal points away from skinB (medOutwardDot > 0), skinA is the outer skin
        // (for open-backed bumpers like S13, both skins point outward from the solid wall, so both have
        // medOutwardDot > 0; break ties by larger area, which is the convex outer surface!)
        bool aIsOuter = medOutwardDot >= 0 && r0 >= r1;
        // Double check: on a curved bumper shell, the outer skin is slightly larger in area than the inner skin.
        var outer = aIsOuter ? skinA : skinB;
        var inner = aIsOuter ? skinB : skinA;

        return new ThinWallDecomposition(outer, inner, medDist, combinedRatio);
    }

    private static MeshData ExtractSubMesh(MeshData mesh, List<int> triIds)
    {
        var remap = new Dictionary<int, int>(triIds.Count);
        var verts = new List<Vec3>(triIds.Count);
        var idx = new int[triIds.Count * 3];

        for (int i = 0; i < triIds.Count; i++)
        {
            int t = triIds[i];
            idx[i * 3] = Map(mesh.Indices[t * 3]);
            idx[i * 3 + 1] = Map(mesh.Indices[t * 3 + 1]);
            idx[i * 3 + 2] = Map(mesh.Indices[t * 3 + 2]);
        }

        int Map(int old)
        {
            if (!remap.TryGetValue(old, out int nv))
            {
                nv = verts.Count;
                remap[old] = nv;
                verts.Add(mesh.Vertices[old]);
            }
            return nv;
        }

        return new MeshData { Vertices = verts.ToArray(), Indices = idx };
    }
}
