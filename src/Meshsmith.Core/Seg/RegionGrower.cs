using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Seg;

public static class RegionGrower
{
    private const int FlatnessBuckets = 4096;

    public static List<int[]> Grow(MeshData mesh, MeshTopology topology, double dihedralDeg) =>
        Grow(mesh, topology, dihedralDeg, null);

    /// <summary>
    /// Dihedral-gated flood fill restricted to <paramref name="allowed"/> (null means every triangle),
    /// using <see cref="MeshTopology.UnsignedDihedralRad(Vec3, Vec3)"/> (<c>Atan2(|n1 x n2|, n1 · n2)</c>)
    /// for full numerical precision near <c>0°</c> and <c>180°</c>.
    /// </summary>
    public static List<int[]> Grow(MeshData mesh, MeshTopology topology, double dihedralDeg,
                                   bool[]? allowed)
    {
        double maxRad = dihedralDeg * Math.PI / 180.0;
        int n = mesh.TriangleCount;
        var normals = new Vec3[n];
        for (int t = 0; t < n; t++) normals[t] = mesh.Normal(t);

        var region = new int[n];
        Array.Fill(region, -1);
        var regions = new List<int[]>();
        var stack = new Stack<int>();

        for (int seed = 0; seed < n; seed++)
        {
            if (region[seed] >= 0) continue;
            if (allowed is not null && !allowed[seed]) continue;
            int id = regions.Count;
            var members = new List<int>();
            region[seed] = id;
            stack.Push(seed);

            while (stack.Count > 0)
            {
                int t = stack.Pop();
                members.Add(t);
                var nt = normals[t];
                for (int e = 0; e < 3; e++)
                {
                    int nb = topology.Neighbor[t * 3 + e];
                    if (nb < 0 || region[nb] >= 0) continue;
                    if (allowed is not null && !allowed[nb]) continue;
                    if (MeshTopology.UnsignedDihedralRad(nt, normals[nb]) > maxRad) continue;
                    region[nb] = id;
                    stack.Push(nb);
                }
            }
            regions.Add(members.ToArray());
        }
        return regions;
    }

    /// <summary>
    /// Orders eligible triangles from flattest interiors to curviest/crease boundaries using
    /// 1-ring smoothed normal-turn roughness and O(N) counting sort into 4,096 flatness buckets.
    /// Deterministic tie-breaking preserves ascending triangle index within each bucket.
    /// </summary>
    public static int[] ComputeFlatnessSeedOrder(
        MeshData mesh, MeshTopology topology, bool[]? allowed = null)
    {
        int n = mesh.TriangleCount;
        var normals = new Vec3[n];
        for (int t = 0; t < n; t++) normals[t] = mesh.Normal(t);

        // Per-triangle roughness = mean(1 - n_t . n_nb) across incident neighbors; boundary edges
        // add a small penalty so true interiors seed strictly before boundary strips.
        var rough = new double[n];
        for (int t = 0; t < n; t++)
        {
            if (allowed is not null && !allowed[t]) continue;
            double sum = 0;
            int count = 0;
            var nt = normals[t];
            for (int e = 0; e < 3; e++)
            {
                int nb = topology.Neighbor[t * 3 + e];
                if (nb < 0 || (allowed is not null && !allowed[nb]))
                {
                    sum += 0.05; // slight edge bias so interior triangles precede boundary rims
                    count++;
                    continue;
                }
                double turn = 1.0 - Math.Clamp(Vec3.Dot(nt, normals[nb]), -1.0, 1.0);
                sum += turn;
                count++;
            }
            rough[t] = count > 0 ? sum / count : 0.0;
        }

        // Smooth roughness over 1-ring so triangles 1 hop from a fillet/crease sort behind flat interiors.
        var smooth = new double[n];
        double maxRough = 1e-12;
        int eligibleCount = 0;
        for (int t = 0; t < n; t++)
        {
            if (allowed is not null && !allowed[t]) continue;
            double sum = rough[t];
            int count = 1;
            for (int e = 0; e < 3; e++)
            {
                int nb = topology.Neighbor[t * 3 + e];
                if (nb < 0 || (allowed is not null && !allowed[nb])) continue;
                sum += rough[nb];
                count++;
            }
            double r = sum / count;
            smooth[t] = r;
            if (r > maxRough) maxRough = r;
            eligibleCount++;
        }

        // Counting sort into 4,096 sqrt-spaced buckets (high resolution near roughness == 0).
        var counts = new int[FlatnessBuckets];
        var bucketOf = new int[n];
        for (int t = 0; t < n; t++)
        {
            if (allowed is not null && !allowed[t]) continue;
            int b = (int)(Math.Sqrt(Math.Clamp(smooth[t] / maxRough, 0.0, 1.0)) * (FlatnessBuckets - 1));
            b = Math.Clamp(b, 0, FlatnessBuckets - 1);
            bucketOf[t] = b;
            counts[b]++;
        }

        var offsets = new int[FlatnessBuckets];
        int running = 0;
        for (int b = 0; b < FlatnessBuckets; b++)
        {
            offsets[b] = running;
            running += counts[b];
        }

        var order = new int[eligibleCount];
        for (int t = 0; t < n; t++)
        {
            if (allowed is not null && !allowed[t]) continue;
            order[offsets[bucketOf[t]]++] = t;
        }
        return order;
    }

    /// <summary>
    /// Flatness-first planar region extraction using <see cref="OriginShiftedPlaneMoments"/>,
    /// incremental refitting, settled-pass eviction, anti-thrashing <c>noSeed</c> marking, and
    /// <see cref="HeightSurfaceFitter.FitHeightQuadric"/> curvature rejection so smooth curved
    /// cylinders/fillets are never carved into planar ribbons while flat walls cleanly detach from
    /// tangent fillets.
    /// </summary>
    public static List<(int[] Triangles, PlanePrimitive Plane)> GrowPlanarSeedsFlatnessFirst(
        MeshData mesh,
        MeshTopology topology,
        double dihedralDeg,
        double tol,
        bool[]? allowed = null,
        int minTriangles = 2,
        CancellationToken cancellationToken = default)
    {
        int n = mesh.TriangleCount;
        var normals = new Vec3[n];
        for (int t = 0; t < n; t++) normals[t] = mesh.Normal(t);

        // Cap planar normal turn tightly so smooth curved cylinders/ribs cannot masquerade as
        // planar ribbons while genuinely flat walls detach cleanly at fillet tangency boundaries.
        double maxRad = Math.Min(dihedralDeg, 1.0) * Math.PI / 180.0;
        var seedOrder = ComputeFlatnessSeedOrder(mesh, topology, allowed);
        var claimed = new bool[n];
        var noSeed = new bool[n];
        var results = new List<(int[] Triangles, PlanePrimitive Plane)>();
        var queue = new Queue<int>();
        var inCurrent = new bool[n];

        for (int si = 0; si < seedOrder.Length; si++)
        {
            if ((si & 255) == 0) cancellationToken.ThrowIfCancellationRequested();

            int seed = seedOrder[si];
            if (claimed[seed] || noSeed[seed]) continue;
            if (allowed is not null && !allowed[seed]) continue;

            var planeOrigin = mesh.Centroid(seed);
            var planeNormal = normals[seed];
            if (planeNormal.Length < 0.5) { noSeed[seed] = true; continue; }

            var moments = new OriginShiftedPlaneMoments(planeOrigin);
            var members = new List<int>(32);

            void AddTri(int t)
            {
                inCurrent[t] = true;
                members.Add(t);
                moments.Add(mesh.V0(t));
                moments.Add(mesh.V1(t));
                moments.Add(mesh.V2(t));
            }

            AddTri(seed);
            queue.Clear();
            queue.Enqueue(seed);
            int nextRefit = 8;

            while (queue.Count > 0)
            {
                int t = queue.Dequeue();
                for (int e = 0; e < 3; e++)
                {
                    int nb = topology.Neighbor[t * 3 + e];
                    if (nb < 0 || claimed[nb] || inCurrent[nb]) continue;
                    if (allowed is not null && !allowed[nb]) continue;
                    if (MeshTopology.UnsignedDihedralRad(normals[t], normals[nb]) > maxRad) continue;
                    if (MeshTopology.UnsignedDihedralRad(planeNormal, normals[nb]) > maxRad) continue;

                    // Gate by all 3 vertices against current incremental plane.
                    if (Math.Abs(Vec3.Dot(mesh.V0(nb) - planeOrigin, planeNormal)) > tol ||
                        Math.Abs(Vec3.Dot(mesh.V1(nb) - planeOrigin, planeNormal)) > tol ||
                        Math.Abs(Vec3.Dot(mesh.V2(nb) - planeOrigin, planeNormal)) > tol)
                        continue;

                    AddTri(nb);
                    queue.Enqueue(nb);

                    if (members.Count >= nextRefit)
                    {
                        if (moments.TryFitPlane(out var c, out var nrm, out _, out _, out _))
                        {
                            if (Vec3.Dot(nrm, planeNormal) < 0) nrm = -nrm;
                            planeOrigin = c;
                            planeNormal = nrm;
                        }
                        nextRefit = (int)(members.Count * 1.25) + 8;
                    }
                }
            }

            // Final plane refit + settled pass to evict early-drift triangles.
            bool accepted = false;
            if (members.Count >= minTriangles &&
                moments.TryFitPlane(out var finalC, out var finalN, out _, out _, out _))
            {
                if (Vec3.Dot(finalN, planeNormal) < 0) finalN = -finalN;
                var settled = new List<int>(members.Count);
                foreach (int t in members)
                {
                    if (Math.Abs(Vec3.Dot(mesh.V0(t) - finalC, finalN)) <= tol &&
                        Math.Abs(Vec3.Dot(mesh.V1(t) - finalC, finalN)) <= tol &&
                        Math.Abs(Vec3.Dot(mesh.V2(t) - finalC, finalN)) <= tol)
                    {
                        settled.Add(t);
                    }
                }

                if (settled.Count >= minTriangles)
                {
                    // Keep only connected component containing the seed (eviction may clip boundary tips).
                    var arr = settled.ToArray();
                    var pts = HeightSurfaceFitter.UniqueVertices(mesh, arr);
                    var quad = HeightSurfaceFitter.FitHeightQuadric(pts);
                    bool curved = quad is not null && quad.IsCurved;

                    if (!curved)
                    {
                        var plane = Fitters.FitPlane(pts, tol);
                        if (plane is not null)
                        {
                            // Keep only the seed-connected piece so regions remain single connected patches.
                            var pieces = PrimitiveClassifier.ConnectedPieces(topology, arr);
                            var mainPiece = pieces.OrderByDescending(p => p.Length).First();
                            if (mainPiece.Length >= minTriangles &&
                                (minTriangles < 16 || HasInteriorTriangle(topology, mainPiece)))
                            {
                                var mainPts = HeightSurfaceFitter.UniqueVertices(mesh, mainPiece);
                                var mainPlane = Fitters.FitPlane(mainPts, tol);
                                if (mainPlane is not null)
                                {
                                    foreach (int t in mainPiece) claimed[t] = true;
                                    results.Add((mainPiece, mainPlane with { SourceTriangles = mainPiece.Length }));
                                    accepted = true;
                                }
                            }
                        }
                    }
                }
            }

            // Clear temporary membership flags; if rejected, mark noSeed to prevent O(N^2) re-seeding
            // while still allowing a valid neighboring region to claim these triangles.
            for (int i = 0; i < members.Count; i++)
            {
                int t = members[i];
                inCurrent[t] = false;
                if (!accepted) noSeed[t] = true;
            }
        }

        return results;
    }

    private static bool HasInteriorTriangle(MeshTopology topology, int[] triangles)
    {
        var set = new HashSet<int>(triangles);
        for (int i = 0; i < triangles.Length; i++)
        {
            int t = triangles[i];
            int n0 = topology.Neighbor[t * 3];
            int n1 = topology.Neighbor[t * 3 + 1];
            int n2 = topology.Neighbor[t * 3 + 2];
            if (n0 >= 0 && n1 >= 0 && n2 >= 0 &&
                set.Contains(n0) && set.Contains(n1) && set.Contains(n2))
                return true;
        }
        return false;
    }
}
