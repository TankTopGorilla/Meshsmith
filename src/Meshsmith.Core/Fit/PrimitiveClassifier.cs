using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Seg;

namespace Meshsmith.Core.Fit;

public sealed record ClassifiedRegion(
    int[] Triangles, Primitive Primitive, Vec3 AverageNormal, double Area);

public static class PrimitiveClassifier
{
    private const int MaxRimPeelRings = 6;
    private const double RimPeelMinTiltRad = 0.5 * Math.PI / 180.0;

    public sealed record Options(double Tolerance, double DihedralDeg, int RefitIterations)
    {
        public static Options Default(double tolerance) => new(tolerance, 12, 3);

        /// <summary>
        /// The second pass over the residual: re-grow it with a relaxed threshold, fit, and split what
        /// still does not fit. On by default; the rollback lever and the monotonicity test switch it.
        /// </summary>
        public bool SecondChance { get; init; } = true;

        /// <summary>
        /// How far the residual may re-grow before it is re-fitted. 20 deg is the measured value: a
        /// 48x24 torus steps 15 deg in v and a 12 deg grower fragments it, while 20 hands the body over
        /// (measured: 32 seeds of 96 triangles at 12 deg, 2 of 1536 at 20 deg).
        /// </summary>
        public double SecondChanceDihedralDeg { get; init; } = 20;

        /// <summary>
        /// The split ladder for a piece that still does not fit. The first level IS the primary
        /// threshold, so the first split reproduces today's segmentation exactly - measured: a 1-level
        /// ladder changes no part at all, and the 12/6/3 ladder is where every gain comes from.
        /// </summary>
        public IReadOnlyList<double> SecondChanceLevels { get; init; } = new[] { 12.0, 6.0, 3.0 };

        /// <summary>
        /// Pieces below this are never accepted. Measured on clamp's jaw: without a floor, a 3 degree
        /// split "covers" 78.7 % of it with 963 one-triangle planes, and the coverage metric cannot tell
        /// that from recognition. 16 removes the 1..15-triangle crumbs and keeps the 33-triangle
        /// curvature patches (32 costs another 6.2 points on clamp).
        /// </summary>
        public int MinPieceTriangles { get; init; } = 16;
    }

    public static List<ClassifiedRegion> Classify(MeshData mesh, Options options,
                                                  CancellationToken cancellationToken = default)
    {
        var topo = MeshTopology.Build(mesh);
        var seeded = RegionGrower.Grow(mesh, topo, options.DihedralDeg);
        var result = new List<ClassifiedRegion>();
        var assigned = new bool[mesh.TriangleCount];

        foreach (var seed in seeded.OrderByDescending(r => r.Length))
        {
            // Region growing is where most of the wall time goes on a dense mesh, so the token is
            // observed per seed rather than only between pipeline stages.
            cancellationToken.ThrowIfCancellationRequested();

            var region = seed.Where(t => !assigned[t]).ToArray();
            if (region.Length == 0) continue;

            var prim = FitWithRefit(mesh, region, options, out region);
            if (prim is not null)
            {
                // If boundary rings show significant fillet-tangency normal tilt relative to interior,
                // peel <= 6 transition rings (preserving >= 50% of vertices) and refit cleanly.
                if (prim is PlanePrimitive or CylinderPrimitive or ConePrimitive && region.Length >= 8)
                {
                    var (peeledTris, peeledPrim) = PeelTransitionRims(mesh, topo, region, prim, options.Tolerance);
                    if (peeledTris.Length < region.Length && peeledPrim is not null)
                    {
                        region = peeledTris;
                        prim = peeledPrim;
                    }
                }

                foreach (var t in region) assigned[t] = true;
                result.Add(new ClassifiedRegion(region, prim with { SourceTriangles = region.Length },
                    AverageNormal(mesh, region), Area(mesh, region)));
                continue;
            }

            // Failed single-primitive fit: attempt transition rim peeling to strip fillet bleed
            // from an otherwise clean plane/cylinder/cone core before giving up on the seed.
            var origRegion = seed.Where(t => !assigned[t]).ToArray();
            if (origRegion.Length >= 12)
            {
                var (peeledTris, peeledPrim) = TryPeelUnfittedRegion(mesh, topo, origRegion, options);
                if (peeledPrim is not null && peeledTris.Length >= 4)
                {
                    foreach (var t in peeledTris) assigned[t] = true;
                    result.Add(new ClassifiedRegion(peeledTris, peeledPrim with { SourceTriangles = peeledTris.Length },
                        AverageNormal(mesh, peeledTris), Area(mesh, peeledTris)));
                    continue;
                }
            }

            // Post-grow 2-plane EM split: recover shallowly-creased adjacent planes (< dihedralDeg)
            // ONLY when 2 planes strictly beat BOTH 1 plane AND 1 smooth quadratic height surface.
            if (origRegion.Length >= 6)
            {
                var split = HeightSurfaceFitter.TrySplitTwoPlanes(mesh, origRegion, options.Tolerance, minHalfTriangles: 2);
                if (split is not null)
                {
                    foreach (var t in split.TrianglesA) assigned[t] = true;
                    foreach (var t in split.TrianglesB) assigned[t] = true;
                    result.Add(new ClassifiedRegion(split.TrianglesA, split.PlaneA,
                        AverageNormal(mesh, split.TrianglesA), Area(mesh, split.TrianglesA)));
                    result.Add(new ClassifiedRegion(split.TrianglesB, split.PlaneB,
                        AverageNormal(mesh, split.TrianglesB), Area(mesh, split.TrianglesB)));
                }
            }
        }

        var leftovers = Enumerable.Range(0, mesh.TriangleCount).Where(t => !assigned[t]).ToArray();
        if (leftovers.Length > 0)
            result.Add(new ClassifiedRegion(leftovers,
                new FacetedPrimitive { Triangles = leftovers.Length, SourceTriangles = leftovers.Length },
                AverageNormal(mesh, leftovers), Area(mesh, leftovers)));

        // The residual gets a second chance BEFORE the merge and the connectivity split: the pass can
        // hand back a region that spans two patches (measured on ATLAS: 19 triangles in 2 pieces), and
        // it creates coplanar/coaxial pieces that MergeSameSurface has to fold together. Running it last
        // would recreate the R1.2 defect and leave duplicate same-surface faces in the export.
        if (options.SecondChance)
            result = SecondChance(mesh, topo, result, options, cancellationToken);

        return SplitByConnectivity(mesh, topo, MergeSameSurface(mesh, result, options.Tolerance), options.Tolerance);
    }

    public static Primitive? FitRegion(MeshData mesh, int[] triangles, double tol, double diag)
    {
        // The fits below walk a point list and a normal list together, so the two must be built as
        // a pair: one point per unique vertex, each carrying the area-weighted normal of the
        // region's triangles that touch it. One normal per *triangle* is simply a different length
        // (a four-triangle strip of a cylinder has six vertices), which made FitCylinder read past
        // the end of its list and fail the conversion on real meshes.
        var (points, normals) = UniquePointsAndNormals(mesh, triangles);

        var plane = Fitters.FitPlane(points, tol);
        if (plane is not null)
        {
            // On long extruded parts (`tol = 2e-4 * diag`), a narrow curved fillet strip can fall
            // below the mesh-wide plane tolerance even though a cylinder fits much more tightly.
            // Use both the residual threshold and the height-quadric curvature gate to prefer a
            // genuinely curved cylinder over a flattened plane approximation.
            if (plane.FitMax > tol * 0.1)
            {
                var cyl = Fitters.FitCylinder(points, normals, tol, diag);
                if (cyl is not null)
                {
                    if (cyl.FitMax < plane.FitMax * 0.25) return cyl;
                    var quad = HeightSurfaceFitter.FitHeightQuadric(points);
                    if (quad is not null && quad.IsCurved && cyl.FitMax < plane.FitMax * 0.5)
                        return cyl;
                }
            }
            return plane;
        }

        var cylinder = Fitters.FitCylinder(points, normals, tol, diag);
        if (cylinder is not null) return cylinder;

        var cone = Fitters.FitCone(points, normals, tol, diag);
        if (cone is not null) return cone;

        // AFTER cylinder and cone, and measured to matter: a sphere fit accepts a cylinder and a cone
        // EXACTLY (two circles lie on a sphere), so trying it earlier drops pin from 100 % to 32.5 %
        // and IKI from 99.2 % to 75.9 %. A torus is the more specific surface, so it goes first.
        var torus = Fitters.FitTorus(points, normals, tol, diag, allowPartial: true);
        if (torus is not null) return torus;

        var sphere = Fitters.FitSphere(points, tol, diag);
        if (sphere is not null && PlausibleSphere(points, sphere, diag)) return sphere;

        return null;
    }

    /// <summary>
    /// Strips up to 6 outer boundary rings from a region whenever a ring's median normal tilt
    /// against the fitted surface significantly exceeds the region interior's median tilt
    /// (<c>ringMedian &gt; max(2 * interiorMedian, interiorMedian + 0.5°)</c>), while strictly
    /// preserving at least 50% of the initial vertices. Prevents fillet-tangency bleed into
    /// planes, cylinders, and cones.
    /// </summary>
    public static (int[] Triangles, Primitive? Primitive) PeelTransitionRims(
        MeshData mesh,
        MeshTopology topo,
        int[] triangles,
        Primitive fitted,
        double tol)
    {
        if (triangles.Length < 4 || fitted is not (PlanePrimitive or CylinderPrimitive or ConePrimitive))
            return (triangles, fitted);

        int initialVerts = CountUniqueVertices(mesh, triangles);
        int minVerts = Math.Max(6, (initialVerts + 1) / 2);

        var active = new HashSet<int>(triangles);
        Primitive currentPrim = fitted;
        int peeledRings = 0;

        for (int ring = 0; ring < MaxRimPeelRings; ring++)
        {
            var boundary = new List<int>();
            var interior = new List<int>();

            foreach (int t in active)
            {
                bool isBoundary = false;
                for (int e = 0; e < 3; e++)
                {
                    int nb = topo.Neighbor[t * 3 + e];
                    if (nb < 0 || !active.Contains(nb)) { isBoundary = true; break; }
                }
                if (isBoundary) boundary.Add(t);
                else interior.Add(t);
            }

            if (boundary.Count == 0 || interior.Count < 2) break;

            var interiorArr = interior.ToArray();
            if (CountUniqueVertices(mesh, interiorArr) < minVerts) break;

            double interiorMed = MedianNormalTiltRad(mesh, interior, currentPrim);
            double ringMed = MedianNormalTiltRad(mesh, boundary, currentPrim);
            double threshold = Math.Max(2.0 * interiorMed, interiorMed + RimPeelMinTiltRad);
            if (ringMed <= threshold) break;

            var refit = FitRegion(mesh, interiorArr, tol, mesh.Diagonal);
            if (refit is null || refit.Kind != currentPrim.Kind) break;

            active.ExceptWith(boundary);
            currentPrim = refit;
            peeledRings++;
        }

        if (peeledRings == 0) return (triangles, fitted);

        var finalTris = active.OrderBy(t => t).ToArray();
        return (finalTris, currentPrim with { SourceTriangles = finalTris.Length });
    }

    private static (int[] Triangles, Primitive? Primitive) TryPeelUnfittedRegion(
        MeshData mesh,
        MeshTopology topo,
        int[] triangles,
        Options options)
    {
        int initialVerts = CountUniqueVertices(mesh, triangles);
        int minVerts = Math.Max(6, (initialVerts + 1) / 2);
        var active = new HashSet<int>(triangles);

        for (int ring = 0; ring < MaxRimPeelRings; ring++)
        {
            var boundary = new List<int>();
            var interior = new List<int>();
            foreach (int t in active)
            {
                bool isBoundary = false;
                for (int e = 0; e < 3; e++)
                {
                    int nb = topo.Neighbor[t * 3 + e];
                    if (nb < 0 || !active.Contains(nb)) { isBoundary = true; break; }
                }
                if (isBoundary) boundary.Add(t);
                else interior.Add(t);
            }

            if (boundary.Count == 0 || interior.Count < 4) break;
            var interiorArr = interior.ToArray();
            if (CountUniqueVertices(mesh, interiorArr) < minVerts) break;

            // Only peel when the boundary ring tilts notably more than the interior core.
            var interiorAvgN = AverageNormal(mesh, interiorArr);
            double interiorMed = MedianAngleToDirection(mesh, interior, interiorAvgN);
            double ringMed = MedianAngleToDirection(mesh, boundary, interiorAvgN);
            if (ringMed <= Math.Max(2.0 * interiorMed, interiorMed + RimPeelMinTiltRad))
                break;

            active.ExceptWith(boundary);

            var fit = FitWithRefit(mesh, interiorArr, options, out var kept);
            if (fit is PlanePrimitive or CylinderPrimitive or ConePrimitive &&
                CountUniqueVertices(mesh, kept) >= minVerts)
            {
                return (kept, fit);
            }
        }

        return (triangles, null);
    }

    private static double MedianNormalTiltRad(MeshData mesh, List<int> tris, Primitive prim)
    {
        var tilts = new double[tris.Count];
        for (int i = 0; i < tris.Count; i++)
        {
            int t = tris[i];
            var nt = mesh.Normal(t);
            var ns = prim.NormalAt(mesh.Centroid(t));
            if (Vec3.Dot(nt, ns) < 0) ns = -ns;
            tilts[i] = MeshTopology.UnsignedDihedralRad(nt, ns);
        }
        Array.Sort(tilts);
        return tilts[tilts.Length / 2];
    }

    private static double MedianAngleToDirection(MeshData mesh, List<int> tris, Vec3 dir)
    {
        var tilts = new double[tris.Count];
        for (int i = 0; i < tris.Count; i++)
        {
            var nt = mesh.Normal(tris[i]);
            var refDir = Vec3.Dot(nt, dir) < 0 ? -dir : dir;
            tilts[i] = MeshTopology.UnsignedDihedralRad(nt, refDir);
        }
        Array.Sort(tilts);
        return tilts[tilts.Length / 2];
    }

    private static int CountUniqueVertices(MeshData mesh, int[] triangles)
    {
        var seen = new HashSet<int>(triangles.Length);
        for (int i = 0; i < triangles.Length; i++)
        {
            int b = triangles[i] * 3;
            seen.Add(mesh.Indices[b]);
            seen.Add(mesh.Indices[b + 1]);
            seen.Add(mesh.Indices[b + 2]);
        }
        return seen.Count;
    }

    /// <summary>
    /// Fit a region and drop the triangles the fit does not explain, up to RefitIterations times.
    /// Extracted from the region loop because the second-chance pass must apply exactly the same rule:
    /// a piece refitted differently from a primary seed would move a region for a reason nobody can
    /// see in the report.
    /// </summary>
    private static Primitive? FitWithRefit(MeshData mesh, int[] region, Options options, out int[] kept)
    {
        Primitive? prim = null;
        int initialCount = region.Length;
        double diag = mesh.Diagonal;
        for (int it = 0; it < options.RefitIterations; it++)
        {
            var fit = FitRegion(mesh, region, options.Tolerance, diag);
            if (fit is null) { prim = null; break; }
            prim = fit;

            // A torus's DistanceTo is one sagitta in from every direction at a facet CENTROID, so
            // the fit's own residual test passes at the vertices while the centroid test needs
            // twice the tolerance - measured: at 64x32 the exact fit keeps 0 of 4096 triangles at
            // 1x and all of them at 2x. Similarly, a tessellated cylinder whose vertices lie tightly
            // on the surface (FitMax <= 0.25*tol) can have chordal centroid sagitta up to ~1.5x tol
            // (e.g. a 70-segment r=12 flange), so allow up to 1.5x tol at centroid when all 3
            // triangle vertices lie strictly within tol.
            double refitTol = fit is TorusPrimitive ? 2 * options.Tolerance : options.Tolerance;
            bool cylExactVerts = fit is CylinderPrimitive && fit.FitMax <= 0.25 * options.Tolerance;
            double cylCentroidTol = 1.5 * options.Tolerance;

            var keepList = new List<int>(region.Length);
            for (int i = 0; i < region.Length; i++)
            {
                int t = region[i];
                double cd = Math.Abs(fit.DistanceTo(mesh.Centroid(t)));
                if (cd <= refitTol)
                {
                    keepList.Add(t);
                }
                else if (cylExactVerts && cd <= cylCentroidTol &&
                         Math.Abs(fit.DistanceTo(mesh.V0(t))) <= options.Tolerance &&
                         Math.Abs(fit.DistanceTo(mesh.V1(t))) <= options.Tolerance &&
                         Math.Abs(fit.DistanceTo(mesh.V2(t))) <= options.Tolerance)
                {
                    keepList.Add(t);
                }
            }
            var keep = keepList.ToArray();

            if (keep.Length == 0) { prim = null; break; }
            // Do not keep a degraded partial torus after refit discarded >15% of an under-tessellated
            // whole torus (e.g. coarse 48x24 torus whose outer rings failed centroid sagitta).
            // Genuine partial concave toroidal fillets keep ~100% of their triangles and pass cleanly.
            if (fit is TorusPrimitive && keep.Length < (int)(0.85 * initialCount)) { prim = null; break; }
            if (keep.Length == region.Length) { region = keep; break; }
            region = keep;
        }
        kept = region;
        return prim;
    }

    /// <summary>
    /// The residual's second chance. Every seed that failed left its triangles in one faceted region;
    /// this pass re-grows them with a relaxed threshold, refits, and splits what still does not fit at
    /// progressively finer thresholds. It is MONOTONE by construction: a piece is accepted only when
    /// the fit keeps at least as many triangles as the piece would take away from analytic regions,
    /// so coverage (RecognitionStats counts triangles in non-faceted regions) can only rise.
    ///
    /// Measured on the corpus (floor 16, levels 12/6/3, grower 20): ATLAS 64.746 -> 79.036 %,
    /// clamp 34.302 -> 55.429 %, clamp_body0 33.865 -> 57.939 %, and pin / P1 / IKI / washer / the
    /// four torus fixtures are byte-identical - their residual is empty or recovers nothing.
    /// </summary>
    private static List<ClassifiedRegion> SecondChance(MeshData mesh, MeshTopology topo,
                                                       List<ClassifiedRegion> regions, Options options,
                                                       CancellationToken cancellationToken)
    {
        var residual = regions.Where(r => r.Primitive is FacetedPrimitive)
                              .SelectMany(r => r.Triangles).ToArray();
        if (residual.Length == 0) return regions;

        int n = mesh.TriangleCount;
        var owner = Enumerable.Repeat(-1, n).ToArray();       // region index per triangle
        for (int i = 0; i < regions.Count; i++)
            foreach (var t in regions[i].Triangles) owner[t] = i;

        var taken = new bool[n];                              // won by a second-chance region
        var accepted = new List<ClassifiedRegion>();
        int floor = Math.Max(1, options.MinPieceTriangles);

        const int DefaultMinPieceTriangles = 16;
        if (options.MinPieceTriangles <= DefaultMinPieceTriangles)
        {
            double totalMeshArea = 0;
            for (int t = 0; t < n; t++) totalMeshArea += mesh.Area(t);
            double meanTriArea = totalMeshArea / Math.Max(1, n);

            // Step A: Recover un-subdivided flat CAD walls in residual at 1.0 deg dihedral.
            // Tangent fillet transitions (6-10 deg) bridge big walls with curved fillets at 12 deg;
            // at 1.0 deg the walls isolate cleanly into 2..15 triangle patches whose mean triangle
            // area is >= 3x the mesh average (distinguishing CAD walls from small crumbs).
            var residualAllowed = new bool[n];
            foreach (var t in residual) residualAllowed[t] = true;
            var flatPieces = RegionGrower.Grow(mesh, topo, 1.0, residualAllowed);
            int cadFlatsAccepted = 0;

            foreach (var piece in flatPieces.OrderByDescending(p => p.Length))
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (piece.Length < 2 || piece.Length >= floor) continue;

                double patchArea = Area(mesh, piece);
                if (patchArea / piece.Length < 3.0 * meanTriArea) continue;

                var (pts, _) = UniquePointsAndNormals(mesh, piece);
                var plane = Fitters.FitPlane(pts, options.Tolerance * 0.1);
                if (plane is not null)
                {
                    foreach (var t in piece) taken[t] = true;
                    accepted.Add(new ClassifiedRegion(piece, plane with { SourceTriangles = piece.Length },
                                                      AverageNormal(mesh, piece), patchArea));
                    cadFlatsAccepted++;
                }
            }

            // Step A2: Flatness-first planar extraction over remaining residual (respecting floor)
            // using origin-shifted plane moments + height-quadric !IsCurved gate so uniformly-meshed
            // flat walls detach cleanly from tangent fillets even when triangle areas are uniform.
            var flatFirstAllowed = new bool[n];
            int flatEligible = 0;
            foreach (var t in residual)
            {
                if (!taken[t]) { flatFirstAllowed[t] = true; flatEligible++; }
            }
            if (flatEligible >= floor)
            {
                var flatSeeds = RegionGrower.GrowPlanarSeedsFlatnessFirst(
                    mesh, topo, options.DihedralDeg, options.Tolerance * 0.25,
                    flatFirstAllowed, minTriangles: floor, cancellationToken);
                foreach (var (piece, plane) in flatSeeds)
                {
                    foreach (var t in piece) taken[t] = true;
                    accepted.Add(new ClassifiedRegion(piece, plane with { SourceTriangles = piece.Length },
                                                      AverageNormal(mesh, piece), Area(mesh, piece)));
                    cadFlatsAccepted++;
                }
            }

            // Step B: Once the flat CAD walls are removed, tangent bridges are severed and the
            // remaining fillet strips can be regrown cleanly at 25 deg and fitted.
            if (cadFlatsAccepted > 0)
            {
                var remainingAllowed = new bool[n];
                foreach (var t in residual)
                    if (!taken[t]) remainingAllowed[t] = true;

                var filletPieces = RegionGrower.Grow(mesh, topo, 25.0, remainingAllowed);
                foreach (var piece in filletPieces.OrderByDescending(p => p.Length))
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (piece.Length < 6) continue;

                    var prim = FitWithRefit(mesh, piece, options, out var kept);
                    if (prim is CylinderPrimitive or ConePrimitive or PlanePrimitive or TorusPrimitive && kept.Length >= 6)
                    {
                        if (prim is CylinderPrimitive cyl)
                        {
                            var (keptPts, _) = UniquePointsAndNormals(mesh, kept);
                            prim = Fitters.RefineCylinderCrossSection(cyl, keptPts, options.Tolerance, mesh.Diagonal);
                        }
                        foreach (var t in kept) taken[t] = true;
                        accepted.Add(new ClassifiedRegion(kept, prim with { SourceTriangles = kept.Length },
                                                          AverageNormal(mesh, kept), Area(mesh, kept)));
                    }
                }
            }

            residual = residual.Where(t => !taken[t]).ToArray();
        }

        void Refine(int[] candidate, int level)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (candidate.Length < floor) return;

            var allowed = new bool[n];
            foreach (var t in candidate)
                if (!taken[t]) allowed[t] = true;

            double dihedral = level == 0
                ? options.SecondChanceDihedralDeg
                : options.SecondChanceLevels[level - 1];
            var pieces = RegionGrower.Grow(mesh, topo, dihedral, allowed);

            foreach (var piece in pieces.OrderByDescending(p => p.Length))
            {
                if (piece.Length < floor) continue;

                var prim = FitWithRefit(mesh, piece, options, out var kept);
                if (prim is not null)
                {
                    int owned = piece.Count(t => owner[t] >= 0 && !(regions[owner[t]].Primitive is FacetedPrimitive));
                    if (kept.Length >= owned)
                    {
                        foreach (var t in kept) taken[t] = true;
                        accepted.Add(new ClassifiedRegion(kept, prim with { SourceTriangles = kept.Length },
                                                          AverageNormal(mesh, kept), Area(mesh, kept)));
                        continue;
                    }
                }

                // Try 2-plane EM split on failed residual pieces (respecting floor on both halves).
                if (piece.Length >= floor * 2)
                {
                    var split = HeightSurfaceFitter.TrySplitTwoPlanes(mesh, piece, options.Tolerance, floor);
                    if (split is not null)
                    {
                        int owned = piece.Count(t => owner[t] >= 0 && !(regions[owner[t]].Primitive is FacetedPrimitive));
                        if (split.TrianglesA.Length + split.TrianglesB.Length >= owned)
                        {
                            foreach (var t in split.TrianglesA) taken[t] = true;
                            foreach (var t in split.TrianglesB) taken[t] = true;
                            accepted.Add(new ClassifiedRegion(split.TrianglesA, split.PlaneA,
                                AverageNormal(mesh, split.TrianglesA), Area(mesh, split.TrianglesA)));
                            accepted.Add(new ClassifiedRegion(split.TrianglesB, split.PlaneB,
                                AverageNormal(mesh, split.TrianglesB), Area(mesh, split.TrianglesB)));
                            continue;
                        }
                    }
                }

                if (level + 1 <= options.SecondChanceLevels.Count) Refine(piece, level + 1);
            }
        }

        if (residual.Length > 0)
            Refine(Dilate(mesh, topo, regions, owner, residual), 0);

        if (accepted.Count == 0) return regions;

        // Rebuild: a region keeps only what no accepted piece took over. Dropping empty regions keeps
        // the report honest - a face with no triangles is not a face.
        var rebuilt = new List<ClassifiedRegion>(regions.Count + accepted.Count);
        foreach (var region in regions)
        {
            var rest = region.Triangles.Where(t => !taken[t]).ToArray();
            if (rest.Length == 0) continue;
            if (rest.Length == region.Triangles.Length) { rebuilt.Add(region); continue; }
            rebuilt.Add(new ClassifiedRegion(rest, Reprime(region.Primitive, rest.Length),
                                             AverageNormal(mesh, rest), Area(mesh, rest)));
        }
        rebuilt.AddRange(accepted);
        return rebuilt;
    }

    /// <summary>
    /// The residual plus every region that touches it - ONE round, by whole regions. Ring-by-ring mesh
    /// dilation was measured to be strictly worse: a region can be hundreds of triangles deep (the
    /// 48x24 torus's cone band is 96 triangles wide), so a 2..4-ring reach never crosses it, while a
    /// whole-region round does. One round measured equal to two on clamp and ATLAS.
    /// </summary>
    private static int[] Dilate(MeshData mesh, MeshTopology topo, List<ClassifiedRegion> regions,
                                int[] owner, int[] residual)
    {
        var inSet = new bool[mesh.TriangleCount];
        foreach (var t in residual) inSet[t] = true;

        foreach (var t in residual)
        {
            for (int e = 0; e < 3; e++)
            {
                int nb = topo.Neighbor[t * 3 + e];
                if (nb < 0 || inSet[nb]) continue;
                int reg = owner[nb];
                if (reg < 0 || regions[reg].Primitive is FacetedPrimitive) continue;
                foreach (var u in regions[reg].Triangles) inSet[u] = true;
            }
        }

        var result = new List<int>(residual.Length * 2);
        for (int t = 0; t < inSet.Length; t++) if (inSet[t]) result.Add(t);
        return result.ToArray();
    }

    /// <summary>
    /// Orientation-independent sphere plausibility guard. A sphere fit is exact on anything co-radial
    /// (two concentric circles on a cylinder/cone/torus band), so the residual alone cannot reject
    /// them. Evaluates distinct latitude ring counts along the point set's own intrinsic axes (the
    /// three principal covariance eigenvectors of unit radial vectors, plus the cap mean axis when
    /// asymmetric): any 2-ring band in ANY 3D orientation collapses to 2 rings along its true axis
    /// and is rejected, while full spheres and tilted spherical caps (e.g. 35 deg) retain >= 3 rings.
    /// </summary>
    public static bool PlausibleSphere(IReadOnlyList<Vec3> points, SpherePrimitive sphere, double diag)
    {
        if (points.Count < 8) return false;
        if (sphere.Radius < 1e-4 * diag || sphere.Radius > 3 * diag) return false;

        int n = points.Count;
        var dirs = new Vec3[n];
        var meanDir = Vec3.Zero;
        for (int i = 0; i < n; i++)
        {
            var u = (points[i] - sphere.Center).Normalized();
            dirs[i] = u;
            meanDir += u;
        }
        meanDir /= n;

        double cxx = 0, cxy = 0, cxz = 0, cyy = 0, cyz = 0, czz = 0;
        for (int i = 0; i < n; i++)
        {
            var d = dirs[i] - meanDir;
            cxx += d.X * d.X; cxy += d.X * d.Y; cxz += d.X * d.Z;
            cyy += d.Y * d.Y; cyz += d.Y * d.Z; czz += d.Z * d.Z;
        }
        var (_, _, _, v0, v1, v2) = NonlinearFitters.EigenSymmetric3x3(cxx, cxy, cxz, cyy, cyz, czz);

        var candidateAxes = new List<Vec3>(4);
        if (v0.Length > 0.5) candidateAxes.Add(v0);
        if (v1.Length > 0.5) candidateAxes.Add(v1);
        if (v2.Length > 0.5) candidateAxes.Add(v2);
        if (meanDir.Length > 0.05) candidateAxes.Add(meanDir.Normalized());

        var latitudes = new double[n];
        foreach (var axis in candidateAxes)
        {
            for (int i = 0; i < n; i++)
                latitudes[i] = Math.Asin(Math.Clamp(Vec3.Dot(dirs[i], axis), -1.0, 1.0));
            Array.Sort(latitudes);

            int rings = 0;
            for (int i = 0; i < n; i++)
                if (i == 0 || latitudes[i] - latitudes[i - 1] > 1e-3) rings++;

            // Along the true axis of a 2-ring cylinder/cone/torus band (in any orientation),
            // all points project onto <= 2 latitude rings -> reject immediately.
            if (rings < 3) return false;
        }

        return candidateAxes.Count > 0;
    }

    /// <summary>One point per unique vertex in the region, paired with that vertex's normal —
    /// the area-weighted sum of the normals of the region's own triangles around it, so a vertex
    /// shared with a neighbouring surface does not drag in a normal from outside the region.</summary>
    internal static (List<Vec3> Points, List<Vec3> Normals) UniquePointsAndNormals(MeshData mesh, int[] triangles)
    {
        var slots = new Dictionary<int, int>();
        var points = new List<Vec3>();
        var sums = new List<Vec3>();

        foreach (var t in triangles)
        {
            var weighted = mesh.Normal(t) * mesh.Area(t);
            for (int k = 0; k < 3; k++)
            {
                int vi = mesh.Indices[t * 3 + k];
                if (!slots.TryGetValue(vi, out int slot))
                {
                    slot = points.Count;
                    slots[vi] = slot;
                    points.Add(mesh.Vertices[vi]);
                    sums.Add(Vec3.Zero);
                }
                sums[slot] += weighted;
            }
        }

        var normals = new List<Vec3>(sums.Count);
        foreach (var sum in sums) normals.Add(sum.Normalized());

        return (points, normals);
    }

    internal static Vec3 AverageNormal(MeshData mesh, int[] triangles)
    {
        var sum = Vec3.Zero;
        foreach (var t in triangles) sum += mesh.Normal(t) * mesh.Area(t);
        return sum.Normalized();
    }

    internal static double Area(MeshData mesh, int[] triangles) => triangles.Sum(mesh.Area);

    /// <summary>
    /// Merges regions sharing the exact same infinite analytic surface within tight tolerance:
    /// coplanar planes, coaxial equal-radius cylinders, coaxial equal-half-angle cones, concentric
    /// equal-radius spheres, and coaxial equal-(R,r) tori. Monotone: every non-plane merge verifies
    /// that all vertices of both regions remain within <paramref name="tol"/> of the merged surface.
    /// </summary>
    public static List<ClassifiedRegion> MergeSameSurface(MeshData mesh, List<ClassifiedRegion> regions, double tol)
    {
        var merged = new List<ClassifiedRegion>(regions.Count);
        foreach (var r in regions)
        {
            int targetIdx = -1;
            for (int i = 0; i < merged.Count; i++)
            {
                if (SameSurface(mesh, merged[i], r, tol))
                {
                    targetIdx = i;
                    break;
                }
            }

            if (targetIdx < 0)
            {
                merged.Add(r);
                continue;
            }

            var target = merged[targetIdx];
            var combined = new int[target.Triangles.Length + r.Triangles.Length];
            Array.Copy(target.Triangles, 0, combined, 0, target.Triangles.Length);
            Array.Copy(r.Triangles, 0, combined, target.Triangles.Length, r.Triangles.Length);

            var dominantPrim = target.Area >= r.Area ? target.Primitive : r.Primitive;
            merged[targetIdx] = target with
            {
                Triangles = combined,
                Primitive = dominantPrim with { SourceTriangles = combined.Length },
                AverageNormal = AverageNormal(mesh, combined),
                Area = target.Area + r.Area
            };
        }
        return merged;
    }

    private static bool SameSurface(MeshData mesh, ClassifiedRegion a, ClassifiedRegion b, double tol)
    {
        if (SamePlane(a, b, tol)) return true;
        if (SameCylinder(mesh, a, b, tol)) return true;
        if (SameCone(mesh, a, b, tol)) return true;
        if (SameSphere(mesh, a, b, tol)) return true;
        if (SameTorus(mesh, a, b, tol)) return true;
        return false;
    }

    private static bool SamePlane(ClassifiedRegion a, ClassifiedRegion b, double tol) =>
        a.Primitive is PlanePrimitive pa && b.Primitive is PlanePrimitive pb &&
        Math.Abs(Vec3.Dot(pa.Normal, pb.Normal)) > 0.9999 &&
        Math.Abs(Vec3.Dot(pb.Point - pa.Point, pa.Normal)) <= tol;

    private static bool SameCylinder(MeshData mesh, ClassifiedRegion a, ClassifiedRegion b, double tol)
    {
        if (a.Primitive is not CylinderPrimitive ca || b.Primitive is not CylinderPrimitive cb)
            return false;
        if (Math.Abs(Vec3.Dot(ca.Axis, cb.Axis)) <= 0.9999) return false;
        if (Math.Abs(ca.Radius - cb.Radius) > tol) return false;

        // Check axis coaxiality at both regions' reference points (guards against distant divergence).
        var dAxis = cb.PointOnAxis - ca.PointOnAxis;
        double perp = (dAxis - ca.Axis * Vec3.Dot(dAxis, ca.Axis)).Length;
        if (perp > tol) return false;

        var dominant = a.Area >= b.Area ? ca : cb;
        var other = a.Area >= b.Area ? b : a;
        return AllVerticesWithin(mesh, other.Triangles, dominant, tol);
    }

    private static bool SameCone(MeshData mesh, ClassifiedRegion a, ClassifiedRegion b, double tol)
    {
        if (a.Primitive is not ConePrimitive ka || b.Primitive is not ConePrimitive kb)
            return false;

        // Compare into-cone nappe directions (robust even if axis signs differed).
        var centA = RegionCentroid(mesh, a.Triangles);
        var centB = RegionCentroid(mesh, b.Triangles);
        var dirA = Vec3.Dot(centA - ka.Apex, ka.Axis) >= 0 ? ka.Axis : -ka.Axis;
        var dirB = Vec3.Dot(centB - kb.Apex, kb.Axis) >= 0 ? kb.Axis : -kb.Axis;
        if (Vec3.Dot(dirA, dirB) <= 0.9999) return false;

        // Half-angles within ~0.5 deg (0.0087 rad).
        if (Math.Abs(ka.HalfAngle - kb.HalfAngle) > 0.0087) return false;

        // Axis coaxiality evaluated near the actual geometry (not at a potentially distant apex).
        var axisPtB = kb.Apex + dirB * Vec3.Dot(centB - kb.Apex, dirB);
        var dAxis = axisPtB - ka.Apex;
        double perp = (dAxis - dirA * Vec3.Dot(dAxis, dirA)).Length;
        if (perp > tol) return false;

        var dominant = a.Area >= b.Area ? ka : kb;
        var other = a.Area >= b.Area ? b : a;
        return AllVerticesWithin(mesh, other.Triangles, dominant, tol);
    }

    private static bool SameSphere(MeshData mesh, ClassifiedRegion a, ClassifiedRegion b, double tol)
    {
        if (a.Primitive is not SpherePrimitive sa || b.Primitive is not SpherePrimitive sb)
            return false;
        if ((sa.Center - sb.Center).Length > tol) return false;
        if (Math.Abs(sa.Radius - sb.Radius) > tol) return false;

        var dominant = a.Area >= b.Area ? sa : sb;
        var other = a.Area >= b.Area ? b : a;
        return AllVerticesWithin(mesh, other.Triangles, dominant, tol);
    }

    private static bool SameTorus(MeshData mesh, ClassifiedRegion a, ClassifiedRegion b, double tol)
    {
        if (a.Primitive is not TorusPrimitive ta || b.Primitive is not TorusPrimitive tb)
            return false;
        if (Math.Abs(Vec3.Dot(ta.Axis, tb.Axis)) <= 0.9999) return false;
        if ((ta.PointOnAxis - tb.PointOnAxis).Length > tol) return false;
        if (Math.Abs(ta.MajorRadius - tb.MajorRadius) > tol) return false;
        if (Math.Abs(ta.MinorRadius - tb.MinorRadius) > tol) return false;

        var dominant = a.Area >= b.Area ? ta : tb;
        var other = a.Area >= b.Area ? b : a;
        return AllVerticesWithin(mesh, other.Triangles, dominant, tol);
    }

    private static bool AllVerticesWithin(MeshData mesh, int[] triangles, Primitive prim, double tol)
    {
        for (int i = 0; i < triangles.Length; i++)
        {
            int b = triangles[i] * 3;
            if (Math.Abs(prim.DistanceTo(mesh.Vertices[mesh.Indices[b]])) > tol ||
                Math.Abs(prim.DistanceTo(mesh.Vertices[mesh.Indices[b + 1]])) > tol ||
                Math.Abs(prim.DistanceTo(mesh.Vertices[mesh.Indices[b + 2]])) > tol)
                return false;
        }
        return true;
    }

    private static Vec3 RegionCentroid(MeshData mesh, int[] triangles)
    {
        var sum = Vec3.Zero;
        for (int i = 0; i < triangles.Length; i++) sum += mesh.Centroid(triangles[i]);
        return triangles.Length > 0 ? sum / triangles.Length : Vec3.Zero;
    }

    /// <summary>
    /// The connected components of a triangle set, by shared mesh edge. Two triangles that only touch
    /// at a vertex are NOT connected: a vertex is how two bodies meet in a welded mesh, not how a shell
    /// is sewn. Ordered by smallest triangle index, so region ids stay deterministic from run to run.
    /// </summary>
    internal static List<int[]> ConnectedPieces(MeshTopology topo, int[] triangles)
    {
        if (triangles.Length == 0) return new List<int[]>();
        if (triangles.Length == 1) return new List<int[]> { triangles };

        var parent = new Dictionary<int, int>(triangles.Length);
        foreach (var t in triangles) parent[t] = t;

        int Find(int t)
        {
            while (parent[t] != t) { parent[t] = parent[parent[t]]; t = parent[t]; }
            return t;
        }

        var inSet = new HashSet<int>(triangles);
        foreach (var t in triangles)
            for (int e = 0; e < 3; e++)
            {
                int n = topo.Neighbor[t * 3 + e];
                if (n < 0 || !inSet.Contains(n)) continue;
                int a = Find(t), b = Find(n);
                if (a != b) parent[a] = b;
            }

        return triangles.GroupBy(Find)
                        .Select(g => g.OrderBy(t => t).ToArray())
                        .OrderBy(p => p[0])
                        .ToList();
    }

    /// <summary>The same surface, re-stated for a smaller triangle set.</summary>
    private static Primitive Reprime(Primitive primitive, int triangles) =>
        primitive is FacetedPrimitive
            ? new FacetedPrimitive { Triangles = triangles, SourceTriangles = triangles }
            : primitive with { SourceTriangles = triangles };

    /// <summary>
    /// Splits every region into the connected patches it really is. A region is built from grown seeds
    /// and from coplanar/coaxial merges, and neither looks at the mesh: MergeSameSurface joins two faces
    /// that lie on the same infinite surface even when they belong to different bodies, and the leftover
    /// region holds every unrecognised triangle of the part. One region becomes one face, and a face has
    /// to be a single connected patch - so both cases are split before the pipeline sees them. Without
    /// this, RegionComponents.Group reports one component for a whole multi-body part (measured on clamp,
    /// IKI P1, IKI Part 1 and ATLAS) and the per-body degradation never engages.
    /// </summary>
    internal static List<ClassifiedRegion> SplitByConnectivity(MeshData mesh, MeshTopology topo,
                                                               List<ClassifiedRegion> regions,
                                                               double tol = 0)
    {
        var split = new List<ClassifiedRegion>(regions.Count);
        foreach (var region in regions)
        {
            var pieces = ConnectedPieces(topo, region.Triangles);
            foreach (var piece in pieces)
            {
                if (piece.Length == region.Triangles.Length) { split.Add(region); continue; }
                var prim = Reprime(region.Primitive, piece.Length);
                if (tol > 0 && prim is PlanePrimitive)
                {
                    var (pts, _) = UniquePointsAndNormals(mesh, piece);
                    var refit = Fitters.FitPlane(pts, tol);
                    if (refit is not null) prim = refit with { SourceTriangles = piece.Length };
                }
                split.Add(new ClassifiedRegion(piece, prim, AverageNormal(mesh, piece), Area(mesh, piece)));
            }
        }
        return split;
    }
}
