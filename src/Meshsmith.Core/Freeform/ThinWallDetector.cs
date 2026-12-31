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
        if (diag <= 1e-9 || absVol <= 0) return null;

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

        // Morphological rim-boundary regularization: fill 1-triangle boundary notches and
        // trim 1-triangle beveled sawtooth ears symmetrically on both skins before extraction.
        var (outerTris, innerTris) = RegularizeSkinBoundaries(mesh, topo, regions[0].Tris, regions[1].Tris);
        r0 = 0;
        foreach (int t in outerTris) r0 += mesh.Area(t);
        r1 = 0;
        foreach (int t in innerTris) r1 += mesh.Area(t);
        combinedRatio = (r0 + r1) / totalArea;

        var skinA = ExtractSubMesh(mesh, outerTris);
        var skinB = ExtractSubMesh(mesh, innerTris);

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
            double sepEps = Math.Min(1e-9, Math.Max(1e-15, diag * 1e-9));
            if (sepLen > sepEps)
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

    /// <summary>
    /// Runs up to 4 passes of symmetric morphological rim-boundary regularization on the two
    /// opposing skin regions: fills 1-triangle boundary notches (unassigned triangles sharing
    /// &gt;= 2 edges with a skin and normal within 75 deg of its neighbors, closer to that skin than
    /// the opposing skin) and trims 1-triangle sawtooth ears (&gt;= 2 boundary edges against non-skin
    /// triangles with dihedral &gt; 45 deg from its single interior neighbor, without isolating it).
    /// </summary>
    private static (List<int> OuterTris, List<int> InnerTris) RegularizeSkinBoundaries(
        MeshData mesh,
        MeshTopology topo,
        List<int> region0Tris,
        List<int> region1Tris)
    {
        int nTris = mesh.TriangleCount;
        var label = new sbyte[nTris]; // 0 = unassigned/rim, 1 = outerSet (region0), 2 = innerSet (region1)
        foreach (int t in region0Tris) label[t] = 1;
        foreach (int t in region1Tris) label[t] = 2;

        var normals = new Vec3[nTris];
        for (int t = 0; t < nTris; t++)
            normals[t] = mesh.Normal(t);

        double cosNotch = Math.Cos(75.0 * Math.PI / 180.0);
        double cosEar = Math.Cos(45.0 * Math.PI / 180.0);
        var toAbsorb = new List<(int Tri, sbyte Target)>();

        for (int pass = 0; pass < 4; pass++)
        {
            bool changed = false;

            // (a) Fill 1-triangle boundary notches symmetrically for both skins.
            toAbsorb.Clear();
            for (int t = 0; t < nTris; t++)
            {
                if (label[t] != 0) continue;
                var nt = normals[t];
                if (nt.Length < 0.5) continue;

                int c1 = 0, c2 = 0;
                var n1Sum = Vec3.Zero;
                var n2Sum = Vec3.Zero;

                for (int e = 0; e < 3; e++)
                {
                    int nb = topo.Neighbor[t * 3 + e];
                    if (nb < 0) continue;
                    sbyte nl = label[nb];
                    if (nl == 1) { c1++; n1Sum += normals[nb]; }
                    else if (nl == 2) { c2++; n2Sum += normals[nb]; }
                }

                if (c1 >= 2)
                {
                    var avg1 = n1Sum.Normalized();
                    if (avg1.Length >= 0.5)
                    {
                        double dot1 = Vec3.Dot(nt, avg1);
                        bool closerTo1 = c2 == 0;
                        if (c2 > 0)
                        {
                            var avg2 = n2Sum.Normalized();
                            closerTo1 = avg2.Length < 0.5 || dot1 > Vec3.Dot(nt, avg2);
                        }
                        if (dot1 >= cosNotch && closerTo1)
                            toAbsorb.Add((t, 1));
                    }
                }
                else if (c2 >= 2)
                {
                    var avg2 = n2Sum.Normalized();
                    if (avg2.Length >= 0.5)
                    {
                        double dot2 = Vec3.Dot(nt, avg2);
                        bool closerTo2 = c1 == 0;
                        if (c1 > 0)
                        {
                            var avg1 = n1Sum.Normalized();
                            closerTo2 = avg1.Length < 0.5 || dot2 > Vec3.Dot(nt, avg1);
                        }
                        if (dot2 >= cosNotch && closerTo2)
                            toAbsorb.Add((t, 2));
                    }
                }
            }

            if (toAbsorb.Count > 0)
            {
                foreach (var (t, target) in toAbsorb)
                    label[t] = target;
                changed = true;
            }

            // (b) Trim 1-triangle sawtooth ears symmetrically from both skins.
            // Update sequentially so removing one ear never isolates a neighbor shared by two ears.
            for (sbyte target = 1; target <= 2; target++)
            {
                for (int t = 0; t < nTris; t++)
                {
                    if (label[t] != target) continue;
                    var nt = normals[t];
                    if (nt.Length < 0.5) continue;

                    int sameCount = 0;
                    int singleNb = -1;
                    for (int e = 0; e < 3; e++)
                    {
                        int nb = topo.Neighbor[t * 3 + e];
                        if (nb >= 0 && label[nb] == target)
                        {
                            sameCount++;
                            singleNb = nb;
                        }
                    }

                    // >= 2 boundary edges against non-target triangles => single interior neighbor
                    if (sameCount != 1) continue;

                    var nnb = normals[singleNb];
                    if (nnb.Length < 0.5) continue;

                    // Dihedral angle > 45 deg from its single interior neighbor
                    if (Vec3.Dot(nt, nnb) >= cosEar) continue;

                    // Safety guard: never leave singleNb isolated or disconnect the skin region
                    int nbSameCount = 0;
                    for (int e = 0; e < 3; e++)
                    {
                        int nb2 = topo.Neighbor[singleNb * 3 + e];
                        if (nb2 >= 0 && label[nb2] == target)
                            nbSameCount++;
                    }
                    if (nbSameCount < 2) continue;

                    label[t] = 0;
                    changed = true;
                }
            }

            if (!changed) break;
        }

        var out0 = new List<int>(region0Tris.Count);
        var out1 = new List<int>(region1Tris.Count);
        for (int t = 0; t < nTris; t++)
        {
            if (label[t] == 1) out0.Add(t);
            else if (label[t] == 2) out1.Add(t);
        }

        if (out0.Count == 0 || out1.Count == 0)
            return (region0Tris, region1Tris);

        return (out0, out1);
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
