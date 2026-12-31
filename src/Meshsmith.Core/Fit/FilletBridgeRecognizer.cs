using Meshsmith.Core.Brep;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using OCC.Core.Approx;
using OCC.Core.BRepBuilderAPI;
using OCC.Core.BRepCheck;
using OCC.Core.BRepLib;
using OCC.Core.Geom;
using OCC.Core.GeomAPI;
using OCC.Core.GeomAbs;
using OCC.Core.TColgp;
using OCC.Core.TopoDS;
using OCC.Core.gp;

namespace Meshsmith.Core.Fit;

/// <summary>Summary of fillet and swept-blend bridges recognized by <see cref="FilletBridgeRecognizer"/>.</summary>
public sealed record FilletBridgeReport(
    int CylindricalFilletsRecognized,
    int ToroidalFilletsRecognized,
    int NurbsBlendStripsRecognized,
    int TrianglesRecovered);

/// <summary>
/// Recognizes faceted transition strips bridging two distinct adjacent analytic surfaces
/// (plane-plane, plane-cylinder, cylinder-cylinder, plane-cone) as exact cylindrical fillets,
/// exact toroidal fillets, or smooth variable-radius NURBS blend strips (<see cref="BlendStripPrimitive"/>),
/// and constructs valid C² OCCT B-spline faces for recognized blend strips.
/// </summary>
public static class FilletBridgeRecognizer
{
    private const int MinStripTriangles = 6;
    private const double MinRailBoundaryShare = 0.50;

    public static (List<ClassifiedRegion> Regions, FilletBridgeReport Report) Recognize(
        MeshData mesh,
        MeshTopology topo,
        IReadOnlyList<ClassifiedRegion> regions,
        double fitTolerance,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        ArgumentNullException.ThrowIfNull(topo);
        ArgumentNullException.ThrowIfNull(regions);
        cancellationToken.ThrowIfCancellationRequested();

        var output = new List<ClassifiedRegion>(regions);
        if (output.Count == 0 || fitTolerance <= 0.0 || !double.IsFinite(fitTolerance))
            return (output, new FilletBridgeReport(0, 0, 0, 0));

        // Build triangle -> region index lookup (original analytic indices stay stable in output).
        var triRegion = new int[mesh.TriangleCount];
        Array.Fill(triRegion, -1);
        for (int r = 0; r < regions.Count; r++)
        {
            foreach (int t in regions[r].Triangles)
            {
                if (t >= 0 && t < triRegion.Length) triRegion[t] = r;
            }
        }

        double diag = Math.Max(mesh.Diagonal, 1e-9);
        double filletTol = Math.Max(fitTolerance, fitTolerance * 1.5);

        int cylRecognized = 0;
        int torRecognized = 0;
        int nurbsRecognized = 0;
        int trianglesRecovered = 0;

        var appended = new List<ClassifiedRegion>();

        for (int rIdx = 0; rIdx < regions.Count; rIdx++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var region = regions[rIdx];
            if (region.Primitive is not FacetedPrimitive || region.Triangles.Length < MinStripTriangles)
                continue;

            var components = SplitConnectedComponents(topo, region.Triangles);
            var replacements = new List<ClassifiedRegion>(components.Count);
            bool anyChanged = false;

            foreach (var compTris in components)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (compTris.Length < MinStripTriangles)
                {
                    replacements.Add(MakeFacetedRegion(mesh, compTris));
                    continue;
                }

                if (!TryFindBridgedAnalyticNeighbors(mesh, topo, compTris, triRegion, regions, out int leftId, out int rightId))
                {
                    replacements.Add(MakeFacetedRegion(mesh, compTris));
                    continue;
                }

                // True fillets/blends meet BOTH bridged analytic surfaces tangentially (median dihedral <= 35 deg).
                // Sharp-creased bridged cylinders (e.g. noisy scanned through-bores) may still try Step 1,
                // but must pass the strict triangle-centroid sagitta gate (matching PrimitiveClassifier.FitWithRefit)
                // so under-tessellated CAD polygons (like 64-gon washer walls) are never back-doored;
                // sharp-creased walls are never promoted to toroidal fillets or NURBS blend strips.
                bool hasSmoothTangentRails = HasSmoothTangentRails(mesh, topo, compTris, triRegion, leftId, rightId);

                var (points, normals) = PrimitiveClassifier.UniquePointsAndNormals(mesh, compTris);
                if (points.Count < 6)
                {
                    replacements.Add(MakeFacetedRegion(mesh, compTris));
                    continue;
                }

                // Step 1: Exact cylindrical fillet (or strict-sagitta bridged cylinder).
                var cyl = TryFitCylindricalFillet(
                    mesh, compTris, points, normals, regions[leftId].Primitive, regions[rightId].Primitive,
                    filletTol, fitTolerance, diag, enforceCentroidSagitta: !hasSmoothTangentRails);
                if (cyl is not null)
                {
                    replacements.Add(new ClassifiedRegion(
                        compTris,
                        cyl with { SourceTriangles = compTris.Length },
                        PrimitiveClassifier.AverageNormal(mesh, compTris),
                        PrimitiveClassifier.Area(mesh, compTris)));
                    cylRecognized++;
                    trianglesRecovered += compTris.Length;
                    anyChanged = true;
                    continue;
                }

                if (!hasSmoothTangentRails)
                {
                    replacements.Add(MakeFacetedRegion(mesh, compTris));
                    continue;
                }

                // Step 2: Exact toroidal fillet (including plane-cylinder / plane-cone circular collars).
                var torus = TryFitToroidalFillet(
                    points, normals, regions[leftId].Primitive, regions[rightId].Primitive, filletTol, diag);
                if (torus is not null)
                {
                    replacements.Add(new ClassifiedRegion(
                        compTris,
                        torus with { SourceTriangles = compTris.Length },
                        PrimitiveClassifier.AverageNormal(mesh, compTris),
                        PrimitiveClassifier.Area(mesh, compTris)));
                    torRecognized++;
                    trianglesRecovered += compTris.Length;
                    anyChanged = true;
                    continue;
                }

                // Step 3: Variable-radius / swept NURBS blend strip between two smooth rail chains.
                if (TryValidateBlendStrip(
                        mesh, topo, compTris, triRegion, leftId, rightId, points, diag,
                        out var avgCenter, out var avgAxis))
                {
                    var blendPrim = new BlendStripPrimitive
                    {
                        LeftRegionId = leftId,
                        RightRegionId = rightId,
                        BlendKind = "nurbs_blend",
                        AverageCenter = avgCenter,
                        AverageAxis = avgAxis,
                        FitMax = 0.0,
                        FitMean = 0.0,
                        SourceTriangles = compTris.Length
                    };
                    replacements.Add(new ClassifiedRegion(
                        compTris,
                        blendPrim,
                        PrimitiveClassifier.AverageNormal(mesh, compTris),
                        PrimitiveClassifier.Area(mesh, compTris)));
                    nurbsRecognized++;
                    trianglesRecovered += compTris.Length;
                    anyChanged = true;
                    continue;
                }

                replacements.Add(MakeFacetedRegion(mesh, compTris));
            }

            if (!anyChanged) continue;

            // Keep analytic indices 0..regions.Count-1 completely stable:
            // slot the first replacement into rIdx and append any extra split pieces.
            output[rIdx] = replacements[0];
            for (int k = 1; k < replacements.Count; k++)
                appended.Add(replacements[k]);
        }

        if (appended.Count > 0)
            output.AddRange(appended);

        return (output, new FilletBridgeReport(cylRecognized, torRecognized, nurbsRecognized, trianglesRecovered));
    }

    public static List<TopoDS_Face> BuildBlendFaces(
        MeshData mesh,
        MeshTopology topo,
        ClassifiedRegion blendRegion,
        IReadOnlyList<ClassifiedRegion> allRegions,
        double fitTolerance,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        ArgumentNullException.ThrowIfNull(topo);
        ArgumentNullException.ThrowIfNull(blendRegion);
        ArgumentNullException.ThrowIfNull(allRegions);
        cancellationToken.ThrowIfCancellationRequested();

        if (blendRegion.Primitive is not BlendStripPrimitive blend || blendRegion.Triangles.Length < MinStripTriangles)
            return new List<TopoDS_Face>();

        var triRegion = new int[mesh.TriangleCount];
        Array.Fill(triRegion, -1);
        for (int r = 0; r < allRegions.Count; r++)
        {
            foreach (int t in allRegions[r].Triangles)
            {
                if (t >= 0 && t < triRegion.Length) triRegion[t] = r;
            }
        }

        if (!TryExtractRailChains(
                mesh, topo, blendRegion.Triangles, triRegion, blend.LeftRegionId, blend.RightRegionId,
                out var leftRail, out var rightRail, out bool isClosedLoop))
        {
            return new List<TopoDS_Face>();
        }

        // Build per-strip spatial acceleration for accurate cross-section surface projection.
        var stripGrid = new TriangleGrid(mesh, blendRegion.Triangles);
        var stripTriList = blendRegion.Triangles;

        // For closed-loop strips (360-deg collars), split into two open half-strips so OCCT sewing
        // receives clean non-periodic patches with shared end boundaries.
        var halfStrips = new List<(Vec3[] LeftPts, Vec3[] RightPts, bool UseEndCaps)>(2);
        var leftPtsAll = leftRail.Select(vi => mesh.Vertices[vi]).ToArray();
        var rightPtsAll = rightRail.Select(vi => mesh.Vertices[vi]).ToArray();

        if (isClosedLoop)
        {
            var leftClosed = leftPtsAll.Append(leftPtsAll[0]).ToArray();
            var rightClosed = rightPtsAll.Append(rightPtsAll[0]).ToArray();
            int halfU = Math.Clamp(Math.Max(leftRail.Count, rightRail.Count) / 2 + 1, 6, 20);
            var lFirst = ResamplePolyline(leftClosed, halfU, 0.0, 0.5);
            var rFirst = ResamplePolyline(rightClosed, halfU, 0.0, 0.5);
            var lSecond = ResamplePolyline(leftClosed, halfU, 0.5, 1.0);
            var rSecond = ResamplePolyline(rightClosed, halfU, 0.5, 1.0);
            halfStrips.Add((lFirst, rFirst, false));
            halfStrips.Add((lSecond, rSecond, false));
        }
        else
        {
            int nu = Math.Clamp(Math.Max(leftRail.Count, rightRail.Count), 8, 32);
            var lSampled = ResamplePolyline(leftPtsAll, nu, 0.0, 1.0);
            var rSampled = ResamplePolyline(rightPtsAll, nu, 0.0, 1.0);
            halfStrips.Add((lSampled, rSampled, true));
        }

        // Extract explicit start/end cap boundary polylines on open strips when available.
        Vec3[]? startCapPoly = null;
        Vec3[]? endCapPoly = null;
        if (!isClosedLoop)
        {
            TryExtractEndCapPolylines(
                mesh, topo, stripTriList, triRegion, blend.LeftRegionId, blend.RightRegionId,
                leftRail[0], leftRail[^1], rightRail[0], rightRail[^1],
                out startCapPoly, out endCapPoly);
        }

        int nv = EstimateCrossSectionSamples(mesh, stripTriList, leftRail.Count, rightRail.Count);

        var builtFaces = new List<TopoDS_Face>(halfStrips.Count);
        double totalArea = 0.0;

        lock (NativeLoader.OcctGate)
        {
            for (int h = 0; h < halfStrips.Count; h++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var (lPts, rPts, useCaps) = halfStrips[h];
                var grid = BuildStripPointGrid(
                    mesh, stripTriList, stripGrid, lPts, rPts, nv,
                    useCaps ? startCapPoly : null,
                    useCaps ? endCapPoly : null,
                    cancellationToken);

                if (grid is null) return new List<TopoDS_Face>();

                var face = BuildBSplineFaceFromGrid(mesh, stripTriList, stripGrid, grid, fitTolerance);
                if (face is null) return new List<TopoDS_Face>();

                double fArea = face.Area();
                if (!double.IsFinite(fArea) || fArea <= 1e-9) return new List<TopoDS_Face>();

                totalArea += fArea;
                builtFaces.Add(face);
            }
        }

        if (builtFaces.Count == 0
            || !ConversionPipeline.RegionAreaIsSane(totalArea, blendRegion.Area)
            || (blendRegion.Area > 1e-9 && totalArea < 0.25 * blendRegion.Area))
        {
            return new List<TopoDS_Face>();
        }

        return builtFaces;
    }

    // =========================================================================
    // Step 1 & 2: Analytic Fillet Fitters (Cylinder & Torus)
    // =========================================================================

    private static CylinderPrimitive? TryFitCylindricalFillet(
        MeshData mesh,
        int[] compTris,
        List<Vec3> points,
        List<Vec3> normals,
        Primitive leftPrim,
        Primitive rightPrim,
        double filletTol,
        double fitTolerance,
        double diag,
        bool enforceCentroidSagitta)
    {
        if (points.Count < 6) return null;

        CylinderPrimitive? best = Fitters.FitCylinder(points, normals, filletTol, diag);

        // Also try 5-DOF geometric cylinder fit (handles narrow/coarse strips with skewed boundary normals)
        // and plane-plane intersection axis seed when bridging two non-parallel planes.
        var candidateList = new List<CylinderPrimitive>(3);
        if (best is not null) candidateList.Add(best);

        var geomFit = NonlinearFitters.FitCylinder5Dof(points, normals, filletTol, diag, best, enforceTolerance: true);
        if (geomFit is not null) candidateList.Add(geomFit);

        if (leftPrim is PlanePrimitive pL && rightPrim is PlanePrimitive pR)
        {
            var crossAxis = Vec3.Cross(pL.Normal, pR.Normal).Normalized();
            if (crossAxis.Length > 0.5)
            {
                var centroid = Vec3.Mean(points);
                if (NonlinearFitters.TryCircleOnAxis(points, centroid, crossAxis, diag, out var anchor, out double r0, out _))
                {
                    var seeded = NonlinearFitters.RefineCylinder5Dof(points, centroid, anchor, crossAxis, r0, diag);
                    if (seeded is not null && seeded.FitMax <= filletTol)
                        candidateList.Add(seeded);
                }
            }
        }

        double minRadius = Math.Max(1e-4, 0.5 * fitTolerance);
        double maxRadius = 2.0 * diag;
        CylinderPrimitive? winner = null;

        foreach (var raw in candidateList)
        {
            var cand = Fitters.RefineCylinderCrossSection(raw, points, filletTol, diag);
            if (cand.Radius < minRadius || cand.Radius > maxRadius) continue;

            // Verify strict vertex residual <= filletTol across all vertices.
            double maxErr = 0.0, sumErr = 0.0;
            for (int i = 0; i < points.Count; i++)
            {
                double e = Math.Abs(cand.DistanceTo(points[i]));
                if (e > maxErr) maxErr = e;
                sumErr += e;
            }
            if (maxErr > filletTol) continue;

            if (enforceCentroidSagitta)
            {
                bool centroidExceeded = false;
                for (int i = 0; i < compTris.Length; i++)
                {
                    if (Math.Abs(cand.DistanceTo(mesh.Centroid(compTris[i]))) > filletTol)
                    {
                        centroidExceeded = true;
                        break;
                    }
                }
                if (centroidExceeded) continue;
            }

            // Verify normals are perpendicular to axis and radially aligned (rejects doubly-curved / toroidal strips).
            if (!FilletNormalsConsistentWithCylinder(points, normals, cand)) continue;

            // Require meaningful arc sweep (>= 10 deg) so nearly-flat strips are not mistaken for giant cylinders.
            if (CylinderArcSweepRad(points, cand) < 10.0 * Math.PI / 180.0) continue;

            var stamped = cand with { FitMax = maxErr, FitMean = sumErr / points.Count };
            if (winner is null || stamped.FitMax < winner.FitMax)
                winner = stamped;
        }

        return winner;
    }

    private static bool FilletNormalsConsistentWithCylinder(
        List<Vec3> pts, List<Vec3> normals, CylinderPrimitive cyl)
    {
        if (normals.Count != pts.Count || pts.Count == 0) return true;
        double sumAxisSq = 0.0;
        double sumRadial = 0.0;
        for (int i = 0; i < pts.Count; i++)
        {
            double da = Vec3.Dot(normals[i], cyl.Axis);
            sumAxisSq += da * da;
            sumRadial += Math.Abs(Vec3.Dot(normals[i], cyl.NormalAt(pts[i])));
        }
        double axisRms = Math.Sqrt(sumAxisSq / pts.Count);
        double meanRadial = sumRadial / pts.Count;
        return axisRms <= 0.06 && meanRadial >= 0.96;
    }

    private static double CylinderArcSweepRad(List<Vec3> pts, CylinderPrimitive cyl)
    {
        var (e1, e2) = Fitters.Basis(cyl.Axis);
        var angles = new double[pts.Count];
        for (int i = 0; i < pts.Count; i++)
        {
            var d = pts[i] - cyl.PointOnAxis;
            var q = d - cyl.Axis * Vec3.Dot(d, cyl.Axis);
            angles[i] = Math.Atan2(Vec3.Dot(q, e2), Vec3.Dot(q, e1));
        }
        Array.Sort(angles);
        double maxGap = (angles[0] + 2.0 * Math.PI) - angles[^1];
        for (int i = 1; i < angles.Length; i++)
        {
            double gap = angles[i] - angles[i - 1];
            if (gap > maxGap) maxGap = gap;
        }
        return Math.Max(0.0, 2.0 * Math.PI - maxGap);
    }

    private static TorusPrimitive? TryFitToroidalFillet(
        List<Vec3> points,
        List<Vec3> normals,
        Primitive leftPrim,
        Primitive rightPrim,
        double filletTol,
        double diag)
    {
        var candidates = new List<TorusPrimitive>(3);

        var generalFit = Fitters.FitTorus(points, normals, filletTol, diag, allowPartial: true);
        if (generalFit is not null) candidates.Add(generalFit);

        // Coaxial plane-cylinder / plane-cone collar seed:
        // In cylindrical coordinates (rho, z) around the cylinder/cone axis, a coaxial torus
        // projects directly onto a 2D circle (rho - R)^2 + (z - z0)^2 = r^2!
        if (TryExtractCollarAxis(leftPrim, rightPrim, out var axisAnchor, out var axisDir))
        {
            var rz = new (double X, double Y)[points.Count];
            for (int i = 0; i < points.Count; i++)
            {
                var d = points[i] - axisAnchor;
                double z = Vec3.Dot(d, axisDir);
                double rho = (d - axisDir * z).Length;
                rz[i] = (rho, z);
            }

            if (NonlinearFitters.TryFitCircle2d(rz, out double rMajor, out double z0, out double rMinor)
                && rMajor > 1e-4 && rMajor <= 10.0 * diag
                && rMinor > 1e-4 && rMinor <= diag
                && rMinor < 0.88 * rMajor)
            {
                var seedCenter = axisAnchor + axisDir * z0;
                var refined7 = NonlinearFitters.RefineTorus7Dof(points, seedCenter, axisDir, rMajor, rMinor, diag);
                if (refined7 is not null) candidates.Add(refined7);

                var refined5 = NonlinearFitters.RefineTorusFixedAxis5Dof(points, seedCenter, axisDir, rMajor, rMinor, diag);
                if (refined5 is not null) candidates.Add(refined5);
            }
        }

        TorusPrimitive? winner = null;
        foreach (var cand in candidates)
        {
            if (cand.MinorRadius < 1e-4 || cand.MinorRadius > diag
                || cand.MajorRadius < 1e-4 || cand.MajorRadius > 10.0 * diag
                || cand.MinorRadius >= 0.88 * cand.MajorRadius)
                continue;

            double maxErr = 0.0, sumErr = 0.0;
            double normalAlignSum = 0.0;
            for (int i = 0; i < points.Count; i++)
            {
                double e = Math.Abs(cand.DistanceTo(points[i]));
                if (e > maxErr) maxErr = e;
                sumErr += e;
                normalAlignSum += Math.Abs(Vec3.Dot(normals[i], cand.NormalAt(points[i])));
            }

            if (maxErr > filletTol) continue;
            if (normalAlignSum / points.Count < 0.92) continue;

            var stamped = cand with { FitMax = maxErr, FitMean = sumErr / points.Count };
            if (winner is null || stamped.FitMax < winner.FitMax)
                winner = stamped;
        }

        return winner;
    }

    private static bool TryExtractCollarAxis(Primitive a, Primitive b, out Vec3 anchor, out Vec3 axis)
    {
        anchor = Vec3.Zero;
        axis = Vec3.Zero;

        static bool TryAxial(Primitive p, out Vec3 pAnchor, out Vec3 pAxis)
        {
            switch (p)
            {
                case CylinderPrimitive c:
                    pAnchor = c.PointOnAxis; pAxis = c.Axis.Normalized(); return pAxis.Length > 0.5;
                case ConePrimitive k:
                    pAnchor = k.Apex; pAxis = k.Axis.Normalized(); return pAxis.Length > 0.5;
                default:
                    pAnchor = Vec3.Zero; pAxis = Vec3.Zero; return false;
            }
        }

        if (TryAxial(a, out var aa, out var ad) && b is PlanePrimitive pb && Math.Abs(Vec3.Dot(ad, pb.Normal)) >= 0.90)
        {
            anchor = aa; axis = ad; return true;
        }
        if (TryAxial(b, out var ba, out var bd) && a is PlanePrimitive pa && Math.Abs(Vec3.Dot(bd, pa.Normal)) >= 0.90)
        {
            anchor = ba; axis = bd; return true;
        }
        if (TryAxial(a, out aa, out ad) && TryAxial(b, out _, out bd) && Math.Abs(Vec3.Dot(ad, bd)) >= 0.95)
        {
            anchor = aa; axis = ad; return true;
        }
        return false;
    }

    // =========================================================================
    // Topology: Connected Components, Bridged Neighbors, and Rail Extraction
    // =========================================================================

    private static List<int[]> SplitConnectedComponents(MeshTopology topo, int[] triangles)
    {
        var inRegion = new HashSet<int>(triangles);
        var visited = new HashSet<int>(triangles.Length);
        var comps = new List<int[]>();
        var queue = new Queue<int>();

        foreach (int start in triangles)
        {
            if (!visited.Add(start)) continue;
            var comp = new List<int>();
            queue.Enqueue(start);
            while (queue.Count > 0)
            {
                int t = queue.Dequeue();
                comp.Add(t);
                for (int e = 0; e < 3; e++)
                {
                    int nb = topo.Neighbor[t * 3 + e];
                    if (nb >= 0 && inRegion.Contains(nb) && visited.Add(nb))
                        queue.Enqueue(nb);
                }
            }
            comp.Sort();
            comps.Add(comp.ToArray());
        }
        return comps;
    }

    private static bool TryFindBridgedAnalyticNeighbors(
        MeshData mesh,
        MeshTopology topo,
        int[] compTris,
        int[] triRegion,
        IReadOnlyList<ClassifiedRegion> regions,
        out int leftId,
        out int rightId)
    {
        leftId = -1;
        rightId = -1;

        var inside = new HashSet<int>(compTris);
        var edgeCounts = new Dictionary<int, int>();
        var edgeLengths = new Dictionary<int, double>();
        int totalBoundaryEdges = 0;
        double totalBoundaryLen = 0.0;

        foreach (int t in compTris)
        {
            for (int e = 0; e < 3; e++)
            {
                int nb = topo.Neighbor[t * 3 + e];
                if (nb >= 0 && inside.Contains(nb)) continue;

                int a = mesh.Indices[t * 3 + e];
                int b = mesh.Indices[t * 3 + (e + 1) % 3];
                double len = (mesh.Vertices[b] - mesh.Vertices[a]).Length;
                totalBoundaryEdges++;
                totalBoundaryLen += len;

                if (nb < 0) continue;
                int nbReg = triRegion[nb];
                if (nbReg < 0 || nbReg >= regions.Count) continue;
                if (!IsAnalyticRegion(regions[nbReg].Primitive)) continue;

                edgeCounts[nbReg] = edgeCounts.GetValueOrDefault(nbReg) + 1;
                edgeLengths[nbReg] = edgeLengths.GetValueOrDefault(nbReg) + len;
            }
        }

        if (edgeCounts.Count < 2 || totalBoundaryEdges < 4 || totalBoundaryLen <= 1e-12)
            return false;

        var ranked = edgeCounts.Keys
            .OrderByDescending(id => edgeLengths[id])
            .ThenByDescending(id => edgeCounts[id])
            .ThenBy(id => id)
            .ToList();

        int r0 = ranked[0];
        int r1 = ranked[1];
        if (edgeCounts[r0] < 2 || edgeCounts[r1] < 2) return false;

        double shareCount = (double)(edgeCounts[r0] + edgeCounts[r1]) / totalBoundaryEdges;
        double shareLen = (edgeLengths[r0] + edgeLengths[r1]) / totalBoundaryLen;
        if (shareCount <= MinRailBoundaryShare && shareLen <= MinRailBoundaryShare)
            return false;

        // Deterministic canonical order.
        if (r0 < r1) { leftId = r0; rightId = r1; }
        else { leftId = r1; rightId = r0; }
        return true;
    }

    private static bool IsAnalyticRegion(Primitive prim) =>
        prim is PlanePrimitive or CylinderPrimitive or ConePrimitive or TorusPrimitive or SpherePrimitive;

    /// <summary>
    /// Verifies that the faceted strip meets BOTH bridged analytic regions along tangent rails
    /// (median boundary dihedral &lt;= 35 deg on each side), excluding sharp ~90 deg extrusion
    /// side walls and bore walls between parallel opposing end caps.
    /// </summary>
    private static bool HasSmoothTangentRails(
        MeshData mesh,
        MeshTopology topo,
        int[] compTris,
        int[] triRegion,
        int leftId,
        int rightId)
    {
        const double maxRailTangentDihedralRad = 35.0 * Math.PI / 180.0;
        var inside = new HashSet<int>(compTris);
        var leftDihedrals = new List<double>();
        var rightDihedrals = new List<double>();

        foreach (int t in compTris)
        {
            var nt = mesh.Normal(t);
            for (int e = 0; e < 3; e++)
            {
                int nb = topo.Neighbor[t * 3 + e];
                if (nb < 0 || inside.Contains(nb)) continue;
                int nbReg = triRegion[nb];
                if (nbReg == leftId)
                    leftDihedrals.Add(MeshTopology.UnsignedDihedralRad(nt, mesh.Normal(nb)));
                else if (nbReg == rightId)
                    rightDihedrals.Add(MeshTopology.UnsignedDihedralRad(nt, mesh.Normal(nb)));
            }
        }

        if (leftDihedrals.Count < 2 || rightDihedrals.Count < 2)
            return false;

        leftDihedrals.Sort();
        rightDihedrals.Sort();
        return leftDihedrals[leftDihedrals.Count / 2] <= maxRailTangentDihedralRad
            && rightDihedrals[rightDihedrals.Count / 2] <= maxRailTangentDihedralRad;
    }

    private static bool TryExtractRailChains(
        MeshData mesh,
        MeshTopology topo,
        int[] stripTris,
        int[] triRegion,
        int leftRegionId,
        int rightRegionId,
        out List<int> leftRail,
        out List<int> rightRail,
        out bool isClosedLoop)
    {
        leftRail = new List<int>();
        rightRail = new List<int>();
        isClosedLoop = false;

        var inside = new HashSet<int>(stripTris);
        var leftEdges = new List<(int A, int B)>();
        var rightEdges = new List<(int A, int B)>();

        foreach (int t in stripTris)
        {
            for (int e = 0; e < 3; e++)
            {
                int nb = topo.Neighbor[t * 3 + e];
                if (nb >= 0 && inside.Contains(nb)) continue;
                if (nb < 0) continue;
                int nbReg = triRegion[nb];
                int a = mesh.Indices[t * 3 + e];
                int b = mesh.Indices[t * 3 + (e + 1) % 3];
                if (a == b) continue;

                if (nbReg == leftRegionId) leftEdges.Add((a, b));
                else if (nbReg == rightRegionId) rightEdges.Add((a, b));
            }
        }

        if (leftEdges.Count < 2 || rightEdges.Count < 2) return false;

        var leftChain = ExtractLongestDirectedChain(leftEdges, out bool leftClosed);
        var rightChain = ExtractLongestDirectedChain(rightEdges, out bool rightClosed);
        if (leftChain.Count < 3 || rightChain.Count < 3) return false;
        if (leftClosed != rightClosed) return false;

        // Ensure the two rails are distinct chains (not overlapping on the same vertices).
        var leftSet = new HashSet<int>(leftChain);
        int sharedVerts = 0;
        foreach (int vi in rightChain)
            if (leftSet.Contains(vi)) sharedVerts++;
        if (sharedVerts > Math.Max(2, Math.Min(leftChain.Count, rightChain.Count) / 4))
            return false;

        isClosedLoop = leftClosed;

        if (isClosedLoop)
        {
            // Align cyclic start and winding direction of rightChain with leftChain.
            int bestStart = 0;
            double bestDist = double.MaxValue;
            var pL0 = mesh.Vertices[leftChain[0]];
            for (int i = 0; i < rightChain.Count; i++)
            {
                double d = (mesh.Vertices[rightChain[i]] - pL0).Length;
                if (d < bestDist) { bestDist = d; bestStart = i; }
            }

            // Rotate rightChain so index 0 aligns with leftChain[0].
            var rotated = new List<int>(rightChain.Count);
            for (int i = 0; i < rightChain.Count; i++)
                rotated.Add(rightChain[(bestStart + i) % rightChain.Count]);

            // Check orientation: forward vs reversed progression around the loop.
            var dirL = mesh.Vertices[leftChain[1]] - pL0;
            var dirFwd = mesh.Vertices[rotated[1]] - mesh.Vertices[rotated[0]];
            var dirRev = mesh.Vertices[rotated[^1]] - mesh.Vertices[rotated[0]];
            if (Vec3.Dot(dirL, dirRev) > Vec3.Dot(dirL, dirFwd))
            {
                rotated.Reverse();
                // Keep rotated[0] aligned with leftChain[0].
                int last = rotated[^1];
                rotated.RemoveAt(rotated.Count - 1);
                rotated.Insert(0, last);
            }

            leftRail = leftChain;
            rightRail = rotated;
            return true;
        }
        else
        {
            // Open chains: align rightRail orientation so L[0] pairs with R[0] and L[^1] pairs with R[^1].
            double dKeep = (mesh.Vertices[leftChain[0]] - mesh.Vertices[rightChain[0]]).Length
                         + (mesh.Vertices[leftChain[^1]] - mesh.Vertices[rightChain[^1]]).Length;
            double dFlip = (mesh.Vertices[leftChain[0]] - mesh.Vertices[rightChain[^1]]).Length
                         + (mesh.Vertices[leftChain[^1]] - mesh.Vertices[rightChain[0]]).Length;
            if (dFlip < dKeep)
                rightChain.Reverse();

            leftRail = leftChain;
            rightRail = rightChain;
            return true;
        }
    }

    private static List<int> ExtractLongestDirectedChain(List<(int A, int B)> edges, out bool isClosed)
    {
        isClosed = false;
        var outMap = new Dictionary<int, List<int>>(edges.Count);
        var inDeg = new Dictionary<int, int>(edges.Count);

        foreach (var (a, b) in edges)
        {
            if (!outMap.TryGetValue(a, out var list))
                outMap[a] = list = new List<int>(1);
            list.Add(b);
            inDeg[b] = inDeg.GetValueOrDefault(b) + 1;
            if (!inDeg.ContainsKey(a)) inDeg[a] = 0;
        }

        var usedEdges = new HashSet<(int A, int B)>();
        var bestChain = new List<int>();
        bool bestClosed = false;

        // First walk all open chains starting from vertices with in-degree == 0.
        foreach (var kv in inDeg.OrderBy(k => k.Key))
        {
            if (kv.Value != 0 || !outMap.ContainsKey(kv.Key)) continue;
            var chain = WalkChain(kv.Key, outMap, usedEdges, out bool closed);
            if (chain.Count > bestChain.Count)
            {
                bestChain = chain;
                bestClosed = closed;
            }
        }

        // Next walk any remaining closed cycles.
        foreach (var (a, b) in edges)
        {
            if (usedEdges.Contains((a, b))) continue;
            var chain = WalkChain(a, outMap, usedEdges, out bool closed);
            if (chain.Count > bestChain.Count)
            {
                bestChain = chain;
                bestClosed = closed;
            }
        }

        isClosed = bestClosed;
        return bestChain;
    }

    private static List<int> WalkChain(
        int start,
        Dictionary<int, List<int>> outMap,
        HashSet<(int A, int B)> usedEdges,
        out bool closed)
    {
        closed = false;
        var chain = new List<int> { start };
        int cur = start;

        while (outMap.TryGetValue(cur, out var outs))
        {
            int next = -1;
            for (int i = 0; i < outs.Count; i++)
            {
                int cand = outs[i];
                if (!usedEdges.Contains((cur, cand)))
                {
                    next = cand;
                    break;
                }
            }
            if (next < 0) break;

            usedEdges.Add((cur, next));
            if (next == start)
            {
                closed = true;
                break;
            }
            chain.Add(next);
            cur = next;
        }
        return chain;
    }

    private static bool TryValidateBlendStrip(
        MeshData mesh,
        MeshTopology topo,
        int[] compTris,
        int[] triRegion,
        int leftId,
        int rightId,
        List<Vec3> uniquePoints,
        double diag,
        out Vec3 avgCenter,
        out Vec3 avgAxis)
    {
        avgCenter = Vec3.Mean(uniquePoints);
        avgAxis = Vec3.Zero;

        if (!TryExtractRailChains(mesh, topo, compTris, triRegion, leftId, rightId,
                out var leftRail, out var rightRail, out bool isClosedLoop))
        {
            return false;
        }

        // Require at least one interior vertex between the two rails so a 1-quad-tall ruled
        // extrusion side wall (whose vertices lie solely on the two caps) is never misclassified
        // as a smoothly curving blend strip.
        var railVerts = new HashSet<int>(leftRail);
        railVerts.UnionWith(rightRail);
        if (uniquePoints.Count <= railVerts.Count)
            return false;

        // Check interior smoothness (reject sharp interior creases > 65 deg) AND smooth tangent
        // rail continuity against BOTH bridged analytic neighbors (reject sharp ~90 deg extrusion
        // wall-to-cap seams while accepting genuine tangent fillets & variable-radius blends).
        var inside = new HashSet<int>(compTris);
        double maxInteriorDihedralRad = 65.0 * Math.PI / 180.0;
        double maxRailTangentDihedralRad = 35.0 * Math.PI / 180.0;
        var leftRailDihedrals = new List<double>();
        var rightRailDihedrals = new List<double>();

        foreach (int t in compTris)
        {
            var nt = mesh.Normal(t);
            for (int e = 0; e < 3; e++)
            {
                int nb = topo.Neighbor[t * 3 + e];
                if (nb < 0) continue;
                if (inside.Contains(nb))
                {
                    if (nb <= t) continue;
                    double dih = MeshTopology.UnsignedDihedralRad(nt, mesh.Normal(nb));
                    if (dih > maxInteriorDihedralRad) return false;
                }
                else
                {
                    int nbReg = triRegion[nb];
                    if (nbReg == leftId)
                        leftRailDihedrals.Add(MeshTopology.UnsignedDihedralRad(nt, mesh.Normal(nb)));
                    else if (nbReg == rightId)
                        rightRailDihedrals.Add(MeshTopology.UnsignedDihedralRad(nt, mesh.Normal(nb)));
                }
            }
        }

        if (leftRailDihedrals.Count < 2 || rightRailDihedrals.Count < 2)
            return false;

        leftRailDihedrals.Sort();
        rightRailDihedrals.Sort();
        double medianLeftRail = leftRailDihedrals[leftRailDihedrals.Count / 2];
        double medianRightRail = rightRailDihedrals[rightRailDihedrals.Count / 2];
        if (medianLeftRail > maxRailTangentDihedralRad || medianRightRail > maxRailTangentDihedralRad)
            return false;

        // Check smooth cross-section progression along the two rails.
        var lRaw = leftRail.Select(vi => mesh.Vertices[vi]).ToArray();
        var rRaw = rightRail.Select(vi => mesh.Vertices[vi]).ToArray();
        if (isClosedLoop)
        {
            lRaw = lRaw.Append(lRaw[0]).ToArray();
            rRaw = rRaw.Append(rRaw[0]).ToArray();
        }

        int stations = Math.Clamp(Math.Max(leftRail.Count, rightRail.Count), 5, 16);
        var lSample = ResamplePolyline(lRaw, stations, 0.0, 1.0);
        var rSample = ResamplePolyline(rRaw, stations, 0.0, 1.0);

        double minWidth = 1e-5 * diag;
        var prevChord = Vec3.Zero;
        var spineMidpoints = new Vec3[stations];
        for (int i = 0; i < stations; i++)
        {
            var chord = rSample[i] - lSample[i];
            double w = chord.Length;
            if (!double.IsFinite(w) || w < minWidth) return false;

            var chordDir = chord / w;
            if (i > 0 && Vec3.Dot(prevChord, chordDir) < 0.25)
                return false;
            prevChord = chordDir;
            spineMidpoints[i] = (lSample[i] + rSample[i]) * 0.5;
        }

        // Compute AverageAxis: longitudinal tangent for open strips, or ring plane normal for closed collars.
        if (isClosedLoop)
        {
            var cMid = Vec3.Mean(spineMidpoints);
            double cxx = 0, cxy = 0, cxz = 0, cyy = 0, cyz = 0, czz = 0;
            for (int i = 0; i < spineMidpoints.Length; i++)
            {
                var d = spineMidpoints[i] - cMid;
                cxx += d.X * d.X; cxy += d.X * d.Y; cxz += d.X * d.Z;
                cyy += d.Y * d.Y; cyz += d.Y * d.Z; czz += d.Z * d.Z;
            }
            var (_, _, _, v0, _, _) = NonlinearFitters.EigenSymmetric3x3(cxx, cxy, cxz, cyy, cyz, czz);
            avgAxis = v0.Length > 0.5 ? v0 : new Vec3(0, 0, 1);
        }
        else
        {
            var spanVec = spineMidpoints[^1] - spineMidpoints[0];
            if (spanVec.Length > 1e-9)
            {
                avgAxis = spanVec.Normalized();
            }
            else
            {
                var sumT = Vec3.Zero;
                for (int i = 1; i < spineMidpoints.Length; i++)
                    sumT += spineMidpoints[i] - spineMidpoints[i - 1];
                avgAxis = sumT.Length > 1e-9 ? sumT.Normalized() : new Vec3(0, 0, 1);
            }
        }

        return true;
    }

    // =========================================================================
    // Blend Strip Grid Construction & OCCT C² B-Spline Face Builder
    // =========================================================================

    private static void TryExtractEndCapPolylines(
        MeshData mesh,
        MeshTopology topo,
        int[] stripTris,
        int[] triRegion,
        int leftRegionId,
        int rightRegionId,
        int leftStart,
        int leftEnd,
        int rightStart,
        int rightEnd,
        out Vec3[]? startCap,
        out Vec3[]? endCap)
    {
        startCap = null;
        endCap = null;

        // Build undirected non-rail boundary adjacency graph of the strip so BFS walks strictly
        // along the start/end cap boundaries without shortcutting across the rails.
        var inside = new HashSet<int>(stripTris);
        var boundaryAdj = new Dictionary<int, List<int>>();
        foreach (int t in stripTris)
        {
            for (int e = 0; e < 3; e++)
            {
                int nb = topo.Neighbor[t * 3 + e];
                if (nb >= 0 && inside.Contains(nb)) continue;
                if (nb >= 0)
                {
                    int nbReg = triRegion[nb];
                    if (nbReg == leftRegionId || nbReg == rightRegionId) continue;
                }
                int a = mesh.Indices[t * 3 + e];
                int b = mesh.Indices[t * 3 + (e + 1) % 3];
                if (a == b) continue;
                if (!boundaryAdj.TryGetValue(a, out var la)) boundaryAdj[a] = la = new List<int>(2);
                if (!la.Contains(b)) la.Add(b);
                if (!boundaryAdj.TryGetValue(b, out var lb)) boundaryAdj[b] = lb = new List<int>(2);
                if (!lb.Contains(a)) lb.Add(a);
            }
        }

        static Vec3[]? ShortestBoundaryPath(MeshData m, Dictionary<int, List<int>> adj, int src, int dst)
        {
            if (src == dst || !adj.ContainsKey(src) || !adj.ContainsKey(dst)) return null;
            var prev = new Dictionary<int, int> { [src] = -1 };
            var queue = new Queue<int>();
            queue.Enqueue(src);
            while (queue.Count > 0)
            {
                int u = queue.Dequeue();
                if (u == dst) break;
                if (!adj.TryGetValue(u, out var nbs)) continue;
                foreach (int v in nbs)
                {
                    if (prev.ContainsKey(v)) continue;
                    prev[v] = u;
                    queue.Enqueue(v);
                }
            }
            if (!prev.ContainsKey(dst)) return null;
            var path = new List<Vec3>();
            int cur = dst;
            while (cur >= 0)
            {
                path.Add(m.Vertices[cur]);
                cur = prev[cur];
            }
            path.Reverse();
            return path.Count >= 2 ? path.ToArray() : null;
        }

        startCap = ShortestBoundaryPath(mesh, boundaryAdj, leftStart, rightStart);
        endCap = ShortestBoundaryPath(mesh, boundaryAdj, leftEnd, rightEnd);
    }

    private static int EstimateCrossSectionSamples(MeshData mesh, int[] stripTris, int leftCount, int rightCount)
    {
        int railVerts = Math.Max(2, Math.Max(leftCount, rightCount));
        var unique = new HashSet<int>(stripTris.Length);
        for (int i = 0; i < stripTris.Length; i++)
        {
            int b = stripTris[i] * 3;
            unique.Add(mesh.Indices[b]);
            unique.Add(mesh.Indices[b + 1]);
            unique.Add(mesh.Indices[b + 2]);
        }
        int estCross = (int)Math.Round((double)unique.Count / railVerts);
        return Math.Clamp(Math.Max(estCross + 2, 7), 5, 13);
    }

    private static Vec3[,]? BuildStripPointGrid(
        MeshData mesh,
        int[] stripTris,
        TriangleGrid stripGrid,
        Vec3[] leftPts,
        Vec3[] rightPts,
        int nv,
        Vec3[]? startCapPoly,
        Vec3[]? endCapPoly,
        CancellationToken cancellationToken)
    {
        int nu = leftPts.Length;
        if (nu < 4 || rightPts.Length != nu || nv < 4) return null;

        var grid = new Vec3[nu, nv];

        for (int i = 0; i < nu; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var pL = leftPts[i];
            var pR = rightPts[i];

            // Endpoints use exact end-cap boundary polylines if available.
            if (i == 0 && startCapPoly is { Length: >= 2 } sc)
            {
                var sampled = ResamplePolyline(sc, nv, 0.0, 1.0);
                for (int j = 0; j < nv; j++) grid[0, j] = sampled[j];
                grid[0, 0] = pL;
                grid[0, nv - 1] = pR;
                continue;
            }
            if (i == nu - 1 && endCapPoly is { Length: >= 2 } ec)
            {
                var sampled = ResamplePolyline(ec, nv, 0.0, 1.0);
                for (int j = 0; j < nv; j++) grid[nu - 1, j] = sampled[j];
                grid[nu - 1, 0] = pL;
                grid[nu - 1, nv - 1] = pR;
                continue;
            }

            // Build cross-section slicing plane passing exactly through both pL and pR.
            var tL = i == 0 ? leftPts[1] - leftPts[0]
                   : i == nu - 1 ? leftPts[^1] - leftPts[^2]
                   : leftPts[i + 1] - leftPts[i - 1];
            var tR = i == 0 ? rightPts[1] - rightPts[0]
                   : i == nu - 1 ? rightPts[^1] - rightPts[^2]
                   : rightPts[i + 1] - rightPts[i - 1];
            var tU = (tL.Normalized() + tR.Normalized()).Normalized();
            var chord = pR - pL;
            double chordLen = chord.Length;
            if (chordLen < 1e-12) return null;
            var chordDir = chord / chordLen;

            var planeNormal = (tU - chordDir * Vec3.Dot(tU, chordDir)).Normalized();
            var sliced = planeNormal.Length > 0.5
                ? TrySliceCrossSection(mesh, stripTris, pL, pR, planeNormal, chordLen)
                : null;

            if (sliced is { Length: >= 2 })
            {
                var sampled = ResamplePolyline(sliced, nv, 0.0, 1.0);
                for (int j = 0; j < nv; j++) grid[i, j] = sampled[j];
                grid[i, 0] = pL;
                grid[i, nv - 1] = pR;
            }
            else
            {
                // Fallback: project linear chord samples onto the strip mesh surface via TriangleGrid.
                grid[i, 0] = pL;
                grid[i, nv - 1] = pR;
                for (int j = 1; j < nv - 1; j++)
                {
                    double frac = (double)j / (nv - 1);
                    var seed = pL + chord * frac;
                    grid[i, j] = stripGrid.TryClosestPoint(seed, out var cp, out _, out _) ? cp : seed;
                }
            }
        }

        return grid;
    }

    private static Vec3[]? TrySliceCrossSection(
        MeshData mesh,
        int[] stripTris,
        Vec3 pL,
        Vec3 pR,
        Vec3 planeNormal,
        double chordLen)
    {
        var mid = (pL + pR) * 0.5;
        double maxRadius = chordLen * 1.5;
        var chordDir = (pR - pL) / chordLen;

        // Collect all intersection points of strip triangles with the plane through pL, pR.
        var slicePts = new List<Vec3> { pL, pR };
        const double PlaneEps = 1e-9;

        for (int i = 0; i < stripTris.Length; i++)
        {
            var (v0, v1, v2) = mesh.Tri(stripTris[i]);
            double d0 = Vec3.Dot(v0 - pL, planeNormal);
            double d1 = Vec3.Dot(v1 - pL, planeNormal);
            double d2 = Vec3.Dot(v2 - pL, planeNormal);

            if ((d0 > PlaneEps && d1 > PlaneEps && d2 > PlaneEps)
                || (d0 < -PlaneEps && d1 < -PlaneEps && d2 < -PlaneEps))
                continue;

            static void AddEdgeCrossing(Vec3 a, Vec3 b, double da, double db, Vec3 center, double maxR, List<Vec3> dst)
            {
                if (Math.Abs(da) <= PlaneEps && Math.Abs(db) <= PlaneEps)
                {
                    if ((a - center).Length <= maxR) dst.Add(a);
                    if ((b - center).Length <= maxR) dst.Add(b);
                    return;
                }
                if ((da > 0 && db > 0) || (da < 0 && db < 0)) return;
                double denom = da - db;
                if (Math.Abs(denom) < 1e-15) return;
                double t = Math.Clamp(da / denom, 0.0, 1.0);
                var pt = a + (b - a) * t;
                if ((pt - center).Length <= maxR) dst.Add(pt);
            }

            AddEdgeCrossing(v0, v1, d0, d1, mid, maxRadius, slicePts);
            AddEdgeCrossing(v1, v2, d1, d2, mid, maxRadius, slicePts);
            AddEdgeCrossing(v2, v0, d2, d0, mid, maxRadius, slicePts);
        }

        if (slicePts.Count < 3) return null;

        // Order unique intersection points monotonically along chord projection s = (p - pL)·chordDir.
        slicePts.Sort((a, b) => Vec3.Dot(a - pL, chordDir).CompareTo(Vec3.Dot(b - pL, chordDir)));

        var dedup = new List<Vec3>(slicePts.Count) { pL };
        double mergeEps = Math.Max(chordLen * 1e-4, 1e-7);
        for (int i = 0; i < slicePts.Count; i++)
        {
            var p = slicePts[i];
            double proj = Vec3.Dot(p - pL, chordDir);
            if (proj < -0.15 * chordLen || proj > 1.15 * chordLen) continue;
            if ((p - dedup[^1]).Length > mergeEps && (p - pR).Length > mergeEps)
                dedup.Add(p);
        }
        dedup.Add(pR);

        return dedup.Count >= 3 ? dedup.ToArray() : null;
    }

    private static TopoDS_Face? BuildBSplineFaceFromGrid(
        MeshData mesh,
        int[] stripTris,
        TriangleGrid stripGrid,
        Vec3[,] grid,
        double fitTolerance)
    {
        int nu = grid.GetLength(0);
        int nv = grid.GetLength(1);
        var arr = new TColgp_Array2OfPnt(1, nu, 1, nv);
        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                var p = grid[i, j];
                if (!p.IsFinite) return null;
                arr.SetValue(i + 1, j + 1, new gp_Pnt(p.X, p.Y, p.Z));
            }
        }

        Geom_BSplineSurface? surf = null;

        // 1) Try smooth C2 bicubic approximation (clamped degree 3).
        double approxTol = Math.Max(fitTolerance * 0.5, 1e-5);
        try
        {
            var fitter = new GeomAPI_PointsToBSplineSurface(
                arr, Approx_ParametrizationType.Approx_ChordLength, 3, 3, GeomAbs_Shape.GeomAbs_C2, approxTol);
            if (fitter.IsDone())
                surf = fitter.Surface();
            GC.KeepAlive(fitter);
        }
        catch
        {
            surf = null;
        }

        // 2) Fallback: exact C2 bicubic interpolation through the (nu x nv) grid points.
        if (surf is null)
        {
            try
            {
                var interp = new GeomAPI_PointsToBSplineSurface();
                interp.Interpolate(arr, Approx_ParametrizationType.Approx_ChordLength, false);
                if (interp.IsDone())
                    surf = interp.Surface();
                GC.KeepAlive(interp);
            }
            catch
            {
                surf = null;
            }
        }

        GC.KeepAlive(arr);
        if (surf is null) return null;

        double u1 = 0, u2 = 0, v1 = 0, v2 = 0;
        surf.Bounds(ref u1, ref u2, ref v1, ref v2);
        if (!double.IsFinite(u1) || !double.IsFinite(u2) || !double.IsFinite(v1) || !double.IsFinite(v2)
            || u2 <= u1 || v2 <= v1)
            return null;

        // Verify the fitted BSpline surface stays tightly glued to the actual strip mesh.
        double maxSurfErr = 0.0;
        double maxAllowedErr = Math.Max(10.0 * fitTolerance, 0.05 * Math.Max(mesh.Diagonal, 1e-6));
        const int CheckU = 7, CheckV = 5;
        for (int iu = 0; iu < CheckU; iu++)
        {
            double u = u1 + (u2 - u1) * iu / (CheckU - 1);
            for (int iv = 0; iv < CheckV; iv++)
            {
                double v = v1 + (v2 - v1) * iv / (CheckV - 1);
                var pt = Vec3.From(surf.Value(u, v));
                if (!pt.IsFinite) return null;
                double d = stripGrid.DistanceToSurface(pt);
                if (d > maxSurfErr) maxSurfErr = d;
            }
        }
        if (maxSurfErr > maxAllowedErr) return null;

        double faceTol = Math.Clamp(fitTolerance * 0.25, 1e-6, 1e-3);
        var maker = new BRepBuilderAPI_MakeFace(surf, u1, u2, v1, v2, faceTol);
        if (!maker.IsDone())
        {
            GC.KeepAlive(maker);
            GC.KeepAlive(surf);
            return null;
        }

        var face = maker.Face();
        BRepLib.BuildCurves3d(face);

        // Orient face normal to match the strip mesh triangles.
        double uMid = 0.5 * (u1 + u2);
        double vMid = 0.5 * (v1 + v2);
        var d1p = new gp_Pnt();
        var d1u = new gp_Vec();
        var d1v = new gp_Vec();
        surf.D1(uMid, vMid, ref d1p, ref d1u, ref d1v);
        var surfNorm = Vec3.Cross(
            new Vec3(d1u.X(), d1u.Y(), d1u.Z()),
            new Vec3(d1v.X(), d1v.Y(), d1v.Z())).Normalized();
        if (surfNorm.Length > 0.5)
        {
            var midPt = Vec3.From(d1p);
            if (stripGrid.TryClosestPoint(midPt, out _, out _, out int localTri)
                && localTri >= 0 && localTri < stripTris.Length)
            {
                var meshNorm = mesh.Normal(stripTris[localTri]);
                if (Vec3.Dot(surfNorm, meshNorm) < 0.0)
                    face.Reverse();
            }
        }

        bool valid = new BRepCheck_Analyzer(face).IsValid();
        GC.KeepAlive(maker);
        GC.KeepAlive(surf);
        return valid ? face : null;
    }

    private static Vec3[] ResamplePolyline(Vec3[] poly, int count, double sStart, double sEnd)
    {
        if (poly.Length == 0 || count <= 0) return Array.Empty<Vec3>();
        if (poly.Length == 1)
        {
            var single = new Vec3[count];
            Array.Fill(single, poly[0]);
            return single;
        }

        var cum = new double[poly.Length];
        for (int i = 1; i < poly.Length; i++)
            cum[i] = cum[i - 1] + (poly[i] - poly[i - 1]).Length;
        double total = cum[^1];

        var result = new Vec3[count];
        if (total < 1e-12)
        {
            Array.Fill(result, poly[0]);
            return result;
        }

        int seg = 0;
        for (int k = 0; k < count; k++)
        {
            double frac = count == 1 ? sStart : sStart + (sEnd - sStart) * k / (count - 1);
            double target = Math.Clamp(frac, 0.0, 1.0) * total;
            while (seg < poly.Length - 2 && cum[seg + 1] < target)
                seg++;
            double segLen = cum[seg + 1] - cum[seg];
            double localT = segLen > 1e-15 ? Math.Clamp((target - cum[seg]) / segLen, 0.0, 1.0) : 0.0;
            result[k] = poly[seg] + (poly[seg + 1] - poly[seg]) * localT;
        }
        return result;
    }

    private static ClassifiedRegion MakeFacetedRegion(MeshData mesh, int[] tris) =>
        new(tris,
            new FacetedPrimitive { Triangles = tris.Length, SourceTriangles = tris.Length },
            PrimitiveClassifier.AverageNormal(mesh, tris),
            PrimitiveClassifier.Area(mesh, tris));
}
