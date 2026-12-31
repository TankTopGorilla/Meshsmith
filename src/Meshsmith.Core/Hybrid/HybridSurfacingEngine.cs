using System.Globalization;
using Meshsmith.Core.Brep;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Report;
using Meshsmith.Core.Seg;
using OCC.Core.BRep;
using OCC.Core.BRepAdaptor;
using OCC.Core.BRepBuilderAPI;
using OCC.Core.BRepCheck;
using OCC.Core.BRepGProp;
using OCC.Core.BRepLib;
using OCC.Core.BRepTools;
using OCC.Core.GProp;
using OCC.Core.Geom;
using OCC.Core.Geom2d;
using OCC.Core.Geom2dAPI;
using OCC.Core.GeomAPI;
using OCC.Core.GeomAbs;
using OCC.Core.ShapeFix;
using OCC.Core.ShapeUpgrade;
using OCC.Core.TColStd;
using OCC.Core.TColgp;
using OCC.Core.TopAbs;
using OCC.Core.TopExp;
using OCC.Core.TopLoc;
using OCC.Core.TopTools;
using OCC.Core.TopoDS;
using OCC.Core.gp;

namespace Meshsmith.Core.Hybrid;

/// <summary>Signals when <see cref="HybridSurfacingEngine"/> cleanly delegates a pure-analytic
/// or pure-organic input instead of forcing unnecessary hybrid decomposition.</summary>
public enum HybridDelegation
{
    /// <summary>True mixed hybrid B-Rep produced (analytic primitives + C² NURBS).</summary>
    None = 0,

    /// <summary>Input is &gt;= 98% locked analytic (or zero organic remainder); delegate to pure Prismatic output.</summary>
    Prismatic = 1,

    /// <summary>Input has 0 locked analytic faces (or &lt; 3% locked analytic area); delegate to Freeform Class-A NURBS.</summary>
    Freeform = 2
}

/// <summary>Structured output returned by <see cref="HybridSurfacingEngine.Run"/>.</summary>
public sealed record HybridSurfacingOutput(
    HybridDelegation Delegation,
    string? DelegationReason,
    TopoDS_Shape? Shape,
    MeshData WorkingMesh,
    MeshDnaProfile Profile,
    ScanAwarePreprocessResult Preprocess,
    List<ClassifiedRegion> Regions,
    double EffectiveToleranceMm,
    bool IsClosedSolid,
    bool IsValid,
    int SolidCount,
    int FaceCount,
    int EdgeCount,
    int FreeEdgeCount,
    double VolumeMm3,
    double SurfaceAreaMm2,
    int AnalyticFaceCount,
    int NurbsFaceCount,
    int FacetedTriangles,
    int BlendStripsBridged,
    double ReconCoverage,
    double UsableFaceShare,
    List<FaceRecord> FaceRecords,
    Summary Summary,
    List<string> Warnings);

/// <summary>
/// 3-Stage True Hybrid CAD Surfacing Engine:
/// <list type="number">
///   <item><b>Stage 1 — Locked Analytic Core:</b> Profiles mesh DNA, applies scan-aware preprocessing on
///     noisy 3D scans (zero-overhead bypass on clean CAD), extracts planes/cylinders/cones/spheres/tori
///     via PrimitiveClassifier + FastRansacSegmenter + AxialConstraintRecognizer + GlobalConstraintAligner
///     + optional FilletBridgeRecognizer, locks high-confidence regions, and constructs exact OCCT
///     analytic faces (demoting any untrimmable region gracefully to the organic remainder).</item>
///   <item><b>Stage 2 — Boundary-Constrained C² NURBS Remainder:</b> Partitions remaining organic/transition
///     triangles into connected sub-meshes, snaps seam boundary vertices onto the locked analytic surfaces,
///     quad-remeshes with boundary alignment, shrinkwraps onto exact locked seam loops, packs conformal
///     patches, and fits Class-A C² NURBS surfaces with boundary curves projected onto the locked analytic
///     surfaces (+ smooth G¹ tangent-plane alignment where dihedral &lt; 30°).</item>
///   <item><b>Stage 3 — Surgical Seam Re-Trimming &amp; Unified Watertight Assembly:</b> Extracts the exact
///     3D C² boundary curves of the sewn organic NURBS shells, re-trims adjacent analytic faces directly
///     onto those exact NURBS seam curves (exact affine 2D B-spline pole projection on planes; dense exact
///     UV boundary trim on curved analytics) for 0.000000 mm seam closure, sews under an adaptive tolerance
///     ladder with ShapeFix_Shell healing and positive-volume solid orientation.</item>
/// </list>
/// All OCCT native calls execute strictly under <c>lock (NativeLoader.OcctGate)</c>.
/// </summary>
public sealed class HybridSurfacingEngine
{
    private const double PureAnalyticAreaThreshold = 0.98;
    private const double MinAnalyticAreaThreshold = 0.03;
    private const int MinOrganicRemeshTriangles = 24;
    private const double SmoothTransitionDihedralDeg = 30.0;

    private readonly IQuadRemesher _remesher;

    public HybridSurfacingEngine(IQuadRemesher? remesher = null)
    {
        _remesher = remesher ?? new InstantMeshesRemesher();
    }

    public HybridSurfacingOutput Run(
        MeshData mesh,
        ConversionOptions options,
        MeshDnaProfile? precomputedProfile = null,
        Action<string, double>? stageProgress = null,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        ArgumentNullException.ThrowIfNull(options);
        cancellationToken.ThrowIfCancellationRequested();

        var warnings = new List<string>();
        var profile = precomputedProfile ?? MeshDnaProfiler.Profile(mesh, cancellationToken);

        stageProgress?.Invoke("recognising", 0.12);

        // =====================================================================
        // Stage 1: Scan-Aware Preprocess + Locked Analytic Core
        // =====================================================================
        var prep = ScanAwarePrismaticPreprocessor.Prepare(
            mesh,
            profile,
            toleranceOverride: options.ToleranceOverride,
            forceScanAware: options.ScanAwarePrismatic,
            cancellationToken: cancellationToken);

        var workMesh = prep.Mesh;
        double tol = prep.EffectiveToleranceMm;
        double diag = Math.Max(workMesh.Diagonal, 1e-9);
        var topo = MeshTopology.Build(workMesh);
        var health = MeshHealth.Measure(workMesh, topo);

        double totalMeshArea = 0.0;
        for (int t = 0; t < workMesh.TriangleCount; t++)
            totalMeshArea += workMesh.Area(t);

        if (workMesh.TriangleCount == 0 || totalMeshArea <= 1e-12)
        {
            return MakeDelegation(
                HybridDelegation.Freeform,
                "Hybrid delegated to Freeform (empty or zero-area mesh)",
                workMesh, profile, prep, new List<ClassifiedRegion>(), tol, warnings);
        }

        // Extract analytic primitives:
        // - Clean CAD: PrimitiveClassifier + FastRansac residual recovery on any leftover triangles.
        // - Noisy 3D scan: FastRansacSegmenter with bilateral smoothed normals so noisy bores & flanges
        //   extract cleanly without dihedral fragmentation, followed by residual recovery.
        List<ClassifiedRegion> regions = ExtractAnalyticRegions(workMesh, prep, tol, totalMeshArea, cancellationToken);
        cancellationToken.ThrowIfCancellationRequested();

        (regions, _) = AxialConstraintRecognizer.RecognizeAndAlign(workMesh, regions, tol, cancellationToken: cancellationToken);
        (regions, _) = GlobalConstraintAligner.Align(workMesh, regions, tol);

        int filletsBridged = 0;
        if (options.EnableFilletBridging && CountAnalyticRegions(regions) >= 2 && workMesh.TriangleCount <= 100_000)
        {
            var preBridgeKinds = regions.Select(r => r.Primitive.Kind).ToArray();
            var (bridged, filletRep) = FilletBridgeRecognizer.Recognize(workMesh, topo, regions, tol, cancellationToken);
            regions = RejectHighCentroidErrorFillets(workMesh, bridged, preBridgeKinds, tol, out int rejectedFillets);
            filletsBridged += Math.Max(0,
                filletRep.CylindricalFilletsRecognized + filletRep.ToroidalFilletsRecognized - rejectedFillets);
        }

        var recon = RecognitionStats.Compute(workMesh, regions);
        stageProgress?.Invoke("recognising", 0.30);

        // Filter high-confidence analytic regions to lock in Stage 1.
        var candidateLockMask = SelectLockedAnalyticMask(workMesh, topo, regions, prep.Applied, tol, totalMeshArea);

        // Absorb tiny isolated 1..4 triangle noise crumbs surrounded by locked analytic faces
        // back into the best-fitting adjacent locked analytic region so noise specks never punch
        // micro-pinholes into locked planes/cylinders.
        AbsorbIsolatedAnalyticNoiseCrumbs(workMesh, topo, regions, candidateLockMask, tol);

        double lockedArea = 0.0;
        int lockedCount = 0;
        int organicTriCount = 0;
        for (int r = 0; r < regions.Count; r++)
        {
            if (candidateLockMask[r])
            {
                lockedArea += regions[r].Area;
                lockedCount++;
            }
            else
            {
                organicTriCount += regions[r].Triangles.Length;
            }
        }

        double lockedAreaShare = totalMeshArea > 0.0 ? lockedArea / totalMeshArea : 0.0;

        if (lockedCount == 0 || lockedAreaShare < MinAnalyticAreaThreshold)
        {
            string reason = string.Create(CultureInfo.InvariantCulture,
                $"Hybrid delegated to Freeform Class-A NURBS ({lockedCount} locked analytic region(s), {lockedAreaShare * 100.0:F1}% area < 3%)");
            return MakeDelegation(HybridDelegation.Freeform, reason, workMesh, profile, prep, regions, tol, warnings);
        }

        if (lockedAreaShare >= PureAnalyticAreaThreshold || organicTriCount == 0)
        {
            string reason = string.Create(CultureInfo.InvariantCulture,
                $"Hybrid delegated to pure analytic output ({lockedAreaShare * 100.0:F1}% locked analytic area, {organicTriCount} remainder tris)");
            return MakeDelegation(HybridDelegation.Prismatic, reason, workMesh, profile, prep, regions, tol, warnings);
        }

        // Build locked analytic OCCT faces inside Unified OCCT Gate. Any untrimmable or invalid
        // region demotes gracefully to the organic remainder!
        var lockedList = new List<LockedAnalyticRegion>();
        var lockedBlendFaces = new List<TopoDS_Face>();

        var triRegionIdx = new int[workMesh.TriangleCount];
        Array.Fill(triRegionIdx, -1);
        for (int r = 0; r < regions.Count; r++)
            foreach (int t in regions[r].Triangles)
                triRegionIdx[t] = r;

        var regionIsNonAnalytic = new bool[regions.Count];
        for (int r = 0; r < regions.Count; r++)
            regionIsNonAnalytic[r] = !candidateLockMask[r];

        // Snap vertices shared by 2+ locked analytic regions onto the exact intersection of their
        // analytical surfaces (e.g., bore rim -> exact circle on z=0/z=12 plane, flange edge ->
        // exact plane-plane line) so analytic↔analytic seams meet at 0.000000 mm even on noisy scans!
        var analyticSnappedVerts = ComputeAnalyticJunctionSnappedVertices(
            workMesh, regions, candidateLockMask, tol, diag);

        stageProgress?.Invoke("building", 0.35);

        lock (NativeLoader.OcctGate)
        {
            for (int r = 0; r < regions.Count; r++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!candidateLockMask[r]) continue;

                var region = regions[r];
                if (TryBuildAnalyticFaces(workMesh, analyticSnappedVerts, topo, region, triRegionIdx, regionIsNonAnalytic, tol, cancellationToken,
                        out var surface, out var faces, out var samplePoint, out var sampleNormal))
                {
                    lockedList.Add(new LockedAnalyticRegion
                    {
                        OriginalRegionId = r,
                        Region = region,
                        Surface = surface,
                        Faces = faces,
                        SamplePoint = samplePoint,
                        SampleNormal = sampleNormal
                    });
                }
                else
                {
                    candidateLockMask[r] = false;
                    regionIsNonAnalytic[r] = true;
                    warnings.Add($"hybrid stage 1: analytic region {r} ({region.Primitive.Kind}) demoted to NURBS remainder");
                }
            }

            // Build any recognized BlendStripPrimitive strictly bridging two locked analytic regions.
            if (options.EnableFilletBridging)
            {
                for (int r = 0; r < regions.Count; r++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (regions[r].Primitive is not BlendStripPrimitive blend) continue;
                    if (blend.LeftRegionId < 0 || blend.LeftRegionId >= regions.Count ||
                        blend.RightRegionId < 0 || blend.RightRegionId >= regions.Count)
                        continue;
                    if (!candidateLockMask[blend.LeftRegionId] || !candidateLockMask[blend.RightRegionId])
                        continue;

                    try
                    {
                        var bFaces = FilletBridgeRecognizer.BuildBlendFaces(workMesh, topo, regions[r], regions, tol, cancellationToken);
                        if (bFaces.Count > 0)
                        {
                            lockedBlendFaces.AddRange(bFaces);
                            candidateLockMask[r] = true; // exclude from organic remainder
                            filletsBridged++;
                        }
                    }
                    catch (Exception ex) when (ex is not OperationCanceledException)
                    {
                        // Demote seamlessly to Stage 2 organic NURBS surfacing.
                    }
                }
            }
        }

        // Re-check delegation after any demotions.
        lockedArea = lockedList.Sum(l => l.Region.Area);
        lockedAreaShare = totalMeshArea > 0.0 ? lockedArea / totalMeshArea : 0.0;

        var organicTrisList = new List<int>(workMesh.TriangleCount);
        var triToLockedIdx = new int[workMesh.TriangleCount];
        Array.Fill(triToLockedIdx, -1);

        for (int li = 0; li < lockedList.Count; li++)
        {
            foreach (int t in lockedList[li].Region.Triangles)
                triToLockedIdx[t] = li;
        }
        // Mark locked blend strip triangles with -2 so they aren't re-surfaced as organic.
        for (int r = 0; r < regions.Count; r++)
        {
            if (candidateLockMask[r] && regions[r].Primitive is BlendStripPrimitive)
            {
                foreach (int t in regions[r].Triangles)
                    triToLockedIdx[t] = -2;
            }
        }
        for (int t = 0; t < workMesh.TriangleCount; t++)
        {
            if (triToLockedIdx[t] == -1)
                organicTrisList.Add(t);
        }

        if (lockedList.Count == 0 || lockedAreaShare < MinAnalyticAreaThreshold)
        {
            string reason = string.Create(CultureInfo.InvariantCulture,
                $"Hybrid delegated to Freeform Class-A NURBS after Stage 1 validation ({lockedList.Count} surviving analytic region(s), {lockedAreaShare * 100.0:F1}% area)");
            return MakeDelegation(HybridDelegation.Freeform, reason, workMesh, profile, prep, regions, tol, warnings);
        }

        if (organicTrisList.Count == 0 && lockedBlendFaces.Count == 0)
        {
            string reason = string.Create(CultureInfo.InvariantCulture,
                $"Hybrid delegated to pure analytic output ({lockedAreaShare * 100.0:F1}% locked analytic area, empty organic remainder)");
            return MakeDelegation(HybridDelegation.Prismatic, reason, workMesh, profile, prep, regions, tol, warnings);
        }

        // =====================================================================
        // Stage 2: Boundary-Constrained C² NURBS Remainder
        // =====================================================================
        stageProgress?.Invoke("building", 0.45);
        var organicZones = SplitConnectedTriangleZones(topo, organicTrisList);
        double totalOrganicArea = organicZones.Sum(z => PrimitiveClassifier.Area(workMesh, z));

        int userQuadBudget = options.Freeform?.TargetQuads ?? 0;
        var allOrganicNurbsFaces = new List<TopoDS_Face>(lockedBlendFaces);

        for (int zi = 0; zi < organicZones.Count; zi++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var zoneTris = organicZones[zi];
            double zoneArea = PrimitiveClassifier.Area(workMesh, zoneTris);

            double progStart = 0.45 + 0.30 * zi / Math.Max(1, organicZones.Count);
            stageProgress?.Invoke("building", progStart);

            var zoneFaces = SurfaceOrganicZone(
                workMesh, topo, zoneTris, zoneArea, totalOrganicArea,
                lockedList, triToLockedIdx, tol, diag,
                options, userQuadBudget, warnings, cancellationToken);

            allOrganicNurbsFaces.AddRange(zoneFaces);
        }

        if (allOrganicNurbsFaces.Count == 0)
        {
            warnings.Add("hybrid stage 2 produced zero NURBS faces; delegating to Freeform Class-A");
            return MakeDelegation(
                HybridDelegation.Freeform,
                "Hybrid delegated to Freeform (organic remainder yielded zero NURBS faces)",
                workMesh, profile, prep, regions, tol, warnings);
        }

        stageProgress?.Invoke("sewing", 0.78);

        // =====================================================================
        // Stage 3: Surgical Seam Re-Trimming & Unified Watertight B-Rep Assembly
        // =====================================================================
        lock (NativeLoader.OcctGate)
        {
            var assembly = AssembleHybridBrep(
                workMesh, analyticSnappedVerts, topo, health, lockedList, triToLockedIdx,
                allOrganicNurbsFaces, tol, diag, totalMeshArea,
                options, warnings, cancellationToken);

            stageProgress?.Invoke("sewing", 0.88);

            var (faceRecords, summary, analyticFaceCount, nurbsFaceCount, facetedFaceCount) =
                InspectFinalFaces(assembly.Shape, workMesh.TriangleCount, recon.Coverage, tol);

            double usableShare = totalMeshArea > 0.0
                ? Math.Clamp(1.0 - (double)facetedFaceCount / Math.Max(1, workMesh.TriangleCount), 0.0, 1.0)
                : 1.0;
            summary.UsableFaceShare = usableShare;

            return new HybridSurfacingOutput(
                Delegation: HybridDelegation.None,
                DelegationReason: null,
                Shape: assembly.Shape,
                WorkingMesh: workMesh,
                Profile: profile,
                Preprocess: prep,
                Regions: regions,
                EffectiveToleranceMm: tol,
                IsClosedSolid: assembly.IsClosedSolid,
                IsValid: assembly.IsValid,
                SolidCount: assembly.SolidCount,
                FaceCount: assembly.FaceCount,
                EdgeCount: assembly.EdgeCount,
                FreeEdgeCount: assembly.FreeEdgeCount,
                VolumeMm3: assembly.VolumeMm3,
                SurfaceAreaMm2: assembly.SurfaceAreaMm2,
                AnalyticFaceCount: analyticFaceCount,
                NurbsFaceCount: nurbsFaceCount,
                FacetedTriangles: facetedFaceCount,
                BlendStripsBridged: filletsBridged,
                ReconCoverage: recon.Coverage,
                UsableFaceShare: usableShare,
                FaceRecords: faceRecords,
                Summary: summary,
                Warnings: warnings);
        }
    }

    // =========================================================================
    // Stage 1 Helpers: Primitive Extraction, Quality Gates, Initial Analytic Faces
    // =========================================================================

    private static List<ClassifiedRegion> ExtractAnalyticRegions(
        MeshData mesh,
        ScanAwarePreprocessResult prep,
        double tol,
        double totalMeshArea,
        CancellationToken cancellationToken)
    {
        if (prep.Applied)
        {
            // Noisy 3D scan: run FastRansac directly with bilateral-smoothed normals so noisy
            // cylinders & planes recover cleanly without dihedral flood fragmentation.
            var noisyOpts = new FastRansacOptions(
                Tolerance: tol,
                NormalAngleToleranceDeg: 22.0,
                MinRegionTriangles: 16,
                MinAreaShare: 0.002,
                MaxRounds: 64,
                SeedsPerRound: 160);
            var ransacRegions = FastRansacSegmenter.Classify(
                mesh, noisyOpts, prep.SmoothedNormals, seedAnalyticRegions: null, cancellationToken);
            if (ransacRegions.Count > 0)
                return ransacRegions;
        }

        // Clean CAD: fast exact dihedral flood first. If substantial non-analytic triangles remain
        // (e.g., coarse-faceted cylinders whose dihedral exceeds flood's 12 deg gate, or mixed
        // hybrid parts), run FastRansac over the non-plane / non-complete-cylinder residual while
        // keeping clean planes & complete >=270 deg cylinders locked as seeds.
        var floodRegions = PrimitiveClassifier.Classify(
            mesh, new PrimitiveClassifier.Options(tol, 12, 3), cancellationToken);

        int residualTris = 0;
        bool hasPartialCurved = false;
        foreach (var r in floodRegions)
        {
            if (r.Primitive is FacetedPrimitive) residualTris += r.Triangles.Length;
            else if (r.Primitive is CylinderPrimitive cyl &&
                     ComputeAxialSweepRad(mesh, r.Triangles, cyl.PointOnAxis, cyl.Axis) < 270.0 * Math.PI / 180.0)
                hasPartialCurved = true;
        }

        if (residualTris >= 32 || hasPartialCurved)
        {
            var seeds = new List<ClassifiedRegion>();
            foreach (var r in floodRegions)
            {
                if (r.Primitive is FacetedPrimitive) continue;
                if (r.Primitive is PlanePrimitive &&
                    (r.Triangles.Length >= 16 || r.Area >= 0.01 * totalMeshArea))
                {
                    seeds.Add(r);
                }
                else if (r.Primitive is CylinderPrimitive cyl &&
                         r.Triangles.Length >= 16 &&
                         ComputeAxialSweepRad(mesh, r.Triangles, cyl.PointOnAxis, cyl.Axis) >= 270.0 * Math.PI / 180.0)
                {
                    seeds.Add(r);
                }
            }

            var cleanRansacOpts = new FastRansacOptions(
                Tolerance: tol,
                NormalAngleToleranceDeg: 20.0,
                MinRegionTriangles: 16,
                MinAreaShare: 0.002,
                MaxRounds: 48,
                SeedsPerRound: 160);
            var augmented = FastRansacSegmenter.Classify(
                mesh, cleanRansacOpts, prep.SmoothedNormals,
                seedAnalyticRegions: seeds.Count > 0 ? seeds : null,
                cancellationToken);
            if (augmented.Count > 0)
                return augmented;
        }

        return floodRegions;
    }

    private static List<ClassifiedRegion> RejectHighCentroidErrorFillets(
        MeshData mesh,
        List<ClassifiedRegion> bridgedRegions,
        string[] preBridgeKinds,
        double tol,
        out int rejectedCount)
    {
        rejectedCount = 0;
        double centroidGate = Math.Max(5.0 * tol, 1e-4);

        for (int i = 0; i < bridgedRegions.Count; i++)
        {
            var r = bridgedRegions[i];
            if (r.Primitive is not (TorusPrimitive or CylinderPrimitive)) continue;
            bool wasAlreadyAnalytic = i < preBridgeKinds.Length && preBridgeKinds[i] != "faceted";
            if (wasAlreadyAnalytic) continue;

            double maxCentroidErr = 0.0;
            for (int k = 0; k < r.Triangles.Length; k++)
            {
                double d = Math.Abs(r.Primitive.DistanceTo(mesh.Centroid(r.Triangles[k])));
                if (d > maxCentroidErr) maxCentroidErr = d;
            }

            if (maxCentroidErr > centroidGate)
            {
                bridgedRegions[i] = r with
                {
                    Primitive = new FacetedPrimitive
                    {
                        Triangles = r.Triangles.Length,
                        SourceTriangles = r.Triangles.Length
                    }
                };
                rejectedCount++;
            }
        }

        return bridgedRegions;
    }

    private static int CountAnalyticRegions(IReadOnlyList<ClassifiedRegion> regions)
    {
        int n = 0;
        for (int i = 0; i < regions.Count; i++)
            if (IsExactAnalytic(regions[i].Primitive)) n++;
        return n;
    }

    private static bool IsExactAnalytic(Primitive prim) =>
        prim is PlanePrimitive or CylinderPrimitive or ConePrimitive or SpherePrimitive or TorusPrimitive;

    private static bool[] SelectLockedAnalyticMask(
        MeshData mesh,
        MeshTopology topo,
        IReadOnlyList<ClassifiedRegion> regions,
        bool isNoisyScan,
        double tol,
        double totalMeshArea)
    {
        var mask = new bool[regions.Count];
        double maxErrGate = Math.Max(tol * 3.0, 1e-4);
        double p95ErrGate = Math.Max(tol * 1.6, 1e-4);

        // First pass: check individual primitive quality & triangle count floor.
        for (int r = 0; r < regions.Count; r++)
        {
            var reg = regions[r];
            var prim = reg.Primitive;
            if (!IsExactAnalytic(prim)) continue;

            if (prim is PlanePrimitive)
            {
                int minPlaneTris = isNoisyScan ? 16 : 2;
                if (reg.Triangles.Length < minPlaneTris) continue;
                if (reg.Triangles.Length < 16 && reg.Area < 0.001 * totalMeshArea) continue;
            }
            else
            {
                if (reg.Triangles.Length < 16) continue;
            }

            if (!PassesResidualQualityGate(mesh, reg, maxErrGate, p95ErrGate))
                continue;

            mask[r] = true;
        }

        // Second pass: when substantial organic/non-analytic geometry exists (>= 5% area),
        // reject spurious osculating curved patches & isolated flat dimples carved out of smooth
        // organic webs so organic zones stay intact while all real mechanical bores/flanges/fillets lock.
        double nonAnalyticArea = 0.0;
        for (int r = 0; r < regions.Count; r++)
            if (!mask[r]) nonAnalyticArea += regions[r].Area;

        if (nonAnalyticArea >= 0.05 * totalMeshArea)
        {
            var triReg = new int[mesh.TriangleCount];
            Array.Fill(triReg, -1);
            for (int r = 0; r < regions.Count; r++)
                foreach (int t in regions[r].Triangles) triReg[t] = r;

            bool changed = true;
            while (changed)
            {
                changed = false;
                for (int r = 0; r < regions.Count; r++)
                {
                    if (!mask[r]) continue;
                    var reg = regions[r];

                    var adjAnalytic = new HashSet<int>();
                    foreach (int t in reg.Triangles)
                    {
                        for (int e = 0; e < 3; e++)
                        {
                            int nb = topo.Neighbor[t * 3 + e];
                            if (nb < 0) continue;
                            int nbReg = triReg[nb];
                            if (nbReg >= 0 && nbReg != r && mask[nbReg])
                                adjAnalytic.Add(nbReg);
                        }
                    }

                    bool drop = false;
                    switch (reg.Primitive)
                    {
                        case PlanePrimitive:
                            if (adjAnalytic.Count == 0 && reg.Area < 0.03 * totalMeshArea && reg.Triangles.Length < 48)
                                drop = true;
                            else if (reg.Triangles.Length < 16 && reg.Area < 0.015 * totalMeshArea)
                                drop = true;
                            break;

                        case CylinderPrimitive cyl:
                        {
                            double sweep = ComputeAxialSweepRad(mesh, reg.Triangles, cyl.PointOnAxis, cyl.Axis);
                            // Keep full/major bores & bosses (>= 150 deg) OR real fillets bridging >= 2 analytic regions.
                            if (sweep < 150.0 * Math.PI / 180.0 && adjAnalytic.Count < 2)
                                drop = true;
                            break;
                        }

                        case ConePrimitive cone:
                        {
                            double sweep = ComputeAxialSweepRad(mesh, reg.Triangles, cone.Apex, cone.Axis);
                            if (sweep < 150.0 * Math.PI / 180.0 && adjAnalytic.Count < 2)
                                drop = true;
                            break;
                        }

                        case TorusPrimitive tor:
                        {
                            double sweep = ComputeAxialSweepRad(mesh, reg.Triangles, tor.PointOnAxis, tor.Axis);
                            if (sweep < 150.0 * Math.PI / 180.0 && adjAnalytic.Count < 2)
                                drop = true;
                            break;
                        }

                        case SpherePrimitive:
                        {
                            if (adjAnalytic.Count < 2 && reg.Area < 0.08 * totalMeshArea)
                                drop = true;
                            break;
                        }
                    }

                    if (drop)
                    {
                        mask[r] = false;
                        changed = true;
                    }
                }
            }
        }

        return mask;
    }

    private static void AbsorbIsolatedAnalyticNoiseCrumbs(
        MeshData mesh,
        MeshTopology topo,
        List<ClassifiedRegion> regions,
        bool[] lockedMask,
        double tol)
    {
        var triReg = new int[mesh.TriangleCount];
        Array.Fill(triReg, -1);
        for (int r = 0; r < regions.Count; r++)
            foreach (int t in regions[r].Triangles) triReg[t] = r;

        var unlockedTris = new List<int>();
        for (int r = 0; r < regions.Count; r++)
            if (!lockedMask[r]) unlockedTris.AddRange(regions[r].Triangles);

        if (unlockedTris.Count == 0) return;

        var zones = SplitConnectedTriangleZones(topo, unlockedTris);
        var absorbedByRegion = new Dictionary<int, List<int>>();
        var absorbedTris = new HashSet<int>();
        double crumbDistGate = Math.Max(3.0 * tol, 1e-3);

        foreach (var zone in zones)
        {
            if (zone.Length > 4) continue;

            // Find adjacent locked analytic regions around this tiny crumb.
            var adjLocked = new Dictionary<int, int>();
            var inZone = new HashSet<int>(zone);
            foreach (int t in zone)
            {
                for (int e = 0; e < 3; e++)
                {
                    int nb = topo.Neighbor[t * 3 + e];
                    if (nb < 0 || inZone.Contains(nb)) continue;
                    int nbReg = triReg[nb];
                    if (nbReg >= 0 && lockedMask[nbReg])
                        adjLocked[nbReg] = adjLocked.GetValueOrDefault(nbReg) + 1;
                }
            }

            if (adjLocked.Count == 0) continue;

            int bestReg = -1;
            double bestErr = crumbDistGate;
            foreach (int rCand in adjLocked.Keys)
            {
                var prim = regions[rCand].Primitive;
                double maxErr = 0.0;
                foreach (int t in zone)
                {
                    double e0 = Math.Abs(prim.DistanceTo(mesh.V0(t)));
                    double e1 = Math.Abs(prim.DistanceTo(mesh.V1(t)));
                    double e2 = Math.Abs(prim.DistanceTo(mesh.V2(t)));
                    double em = Math.Max(e0, Math.Max(e1, e2));
                    if (em > maxErr) maxErr = em;
                }
                if (maxErr <= bestErr)
                {
                    bestErr = maxErr;
                    bestReg = rCand;
                }
            }

            if (bestReg < 0) continue;
            if (!absorbedByRegion.TryGetValue(bestReg, out var list))
                absorbedByRegion[bestReg] = list = new List<int>();
            list.AddRange(zone);
            foreach (int t in zone) absorbedTris.Add(t);
        }

        if (absorbedTris.Count == 0) return;

        for (int r = 0; r < regions.Count; r++)
        {
            if (lockedMask[r] && absorbedByRegion.TryGetValue(r, out var added))
            {
                var merged = new int[regions[r].Triangles.Length + added.Count];
                Array.Copy(regions[r].Triangles, merged, regions[r].Triangles.Length);
                added.CopyTo(merged, regions[r].Triangles.Length);
                regions[r] = regions[r] with
                {
                    Triangles = merged,
                    Primitive = regions[r].Primitive with { SourceTriangles = merged.Length },
                    Area = PrimitiveClassifier.Area(mesh, merged)
                };
            }
            else if (!lockedMask[r])
            {
                var kept = regions[r].Triangles.Where(t => !absorbedTris.Contains(t)).ToArray();
                if (kept.Length != regions[r].Triangles.Length)
                {
                    regions[r] = regions[r] with
                    {
                        Triangles = kept,
                        Primitive = regions[r].Primitive with { SourceTriangles = kept.Length },
                        Area = kept.Length > 0 ? PrimitiveClassifier.Area(mesh, kept) : 0.0
                    };
                }
            }
        }
    }

    private static double ComputeAxialSweepRad(MeshData mesh, int[] triangles, Vec3 axisPoint, Vec3 axis)
    {
        var (e1, e2) = Fitters.Basis(axis);
        var seen = new HashSet<int>(triangles.Length);
        var angles = new List<double>(triangles.Length);
        foreach (int t in triangles)
        {
            int b = t * 3;
            for (int k = 0; k < 3; k++)
            {
                int vi = mesh.Indices[b + k];
                if (!seen.Add(vi)) continue;
                var d = mesh.Vertices[vi] - axisPoint;
                var q = d - axis * Vec3.Dot(d, axis);
                if (q.Length <= 1e-12) continue;
                angles.Add(Math.Atan2(Vec3.Dot(q, e2), Vec3.Dot(q, e1)));
            }
        }
        if (angles.Count < 3) return 0.0;
        angles.Sort();
        double maxGap = (angles[0] + 2.0 * Math.PI) - angles[^1];
        for (int i = 1; i < angles.Count; i++)
        {
            double gap = angles[i] - angles[i - 1];
            if (gap > maxGap) maxGap = gap;
        }
        return Math.Max(0.0, 2.0 * Math.PI - maxGap);
    }

    private static Vec3[] ComputeAnalyticJunctionSnappedVertices(
        MeshData mesh,
        IReadOnlyList<ClassifiedRegion> regions,
        bool[] lockedMask,
        double tol,
        double diag)
    {
        int nv = mesh.Vertices.Length;
        var snapped = (Vec3[])mesh.Vertices.Clone();
        var vertRegions = new List<int>?[nv];

        for (int r = 0; r < regions.Count; r++)
        {
            if (!lockedMask[r]) continue;
            var seen = new HashSet<int>(regions[r].Triangles.Length);
            foreach (int t in regions[r].Triangles)
            {
                int b = t * 3;
                for (int k = 0; k < 3; k++)
                {
                    int vi = mesh.Indices[b + k];
                    if (!seen.Add(vi)) continue;
                    var list = vertRegions[vi];
                    if (list is null) vertRegions[vi] = list = new List<int>(2);
                    list.Add(r);
                }
            }
        }

        double maxJump = Math.Max(6.0 * tol, 0.015 * diag);
        for (int vi = 0; vi < nv; vi++)
        {
            var list = vertRegions[vi];
            if (list is null || list.Count < 2) continue;

            var orig = mesh.Vertices[vi];
            var prims = new Primitive[Math.Min(list.Count, 3)];
            for (int k = 0; k < prims.Length; k++)
                prims[k] = regions[list[k]].Primitive;

            var cand = ProjectPointOntoIntersection(prims, orig);
            if (cand.IsFinite && (cand - orig).Length <= maxJump)
                snapped[vi] = cand;
        }

        return snapped;
    }

    private static bool PassesResidualQualityGate(MeshData mesh, ClassifiedRegion reg, double maxErrGate, double p95ErrGate)
    {
        var prim = reg.Primitive;
        var seen = new HashSet<int>(reg.Triangles.Length);
        var errs = new List<double>(reg.Triangles.Length);

        foreach (int t in reg.Triangles)
        {
            int b = t * 3;
            for (int k = 0; k < 3; k++)
            {
                int vi = mesh.Indices[b + k];
                if (!seen.Add(vi)) continue;
                double d = Math.Abs(prim.DistanceTo(mesh.Vertices[vi]));
                if (!double.IsFinite(d)) return false;
                errs.Add(d);
            }
        }

        if (errs.Count < 3) return false;
        errs.Sort();
        double p95 = errs[Math.Min(errs.Count - 1, (int)(errs.Count * 0.95))];
        double maxE = errs[^1];
        return p95 <= p95ErrGate && maxE <= maxErrGate * 2.0;
    }

    private static bool TryBuildAnalyticFaces(
        MeshData mesh,
        Vec3[] snappedVerts,
        MeshTopology topo,
        ClassifiedRegion region,
        int[] triRegion,
        bool[] regionIsNonAnalytic,
        double tol,
        CancellationToken cancellationToken,
        out Geom_Surface surface,
        out List<TopoDS_Face> faces,
        out Vec3 samplePoint,
        out Vec3 sampleNormal)
    {
        surface = null!;
        faces = new List<TopoDS_Face>();
        samplePoint = Vec3.Zero;
        sampleNormal = new Vec3(0, 0, 1);

        try
        {
            var loops = BoundaryLoops.ExtractWithCorners(
                mesh, topo, region.Triangles, triRegion,
                region.Primitive is PlanePrimitive ? regionIsNonAnalytic : null);

            int sampleTri = region.Triangles[0];
            double bestTriArea = -1.0;
            for (int i = 0; i < region.Triangles.Length; i++)
            {
                double a = mesh.Area(region.Triangles[i]);
                if (a > bestTriArea) { bestTriArea = a; sampleTri = region.Triangles[i]; }
            }

            samplePoint = mesh.Centroid(sampleTri);
            sampleNormal = mesh.Normal(sampleTri);
            surface = loops.Count == 0
                ? SurfaceFactory.Create(region.Primitive)
                : SurfaceFactory.Create(region.Primitive, sampleNormal);

            List<TopoDS_Face> built;
            if (loops.Count == 0)
            {
                built = ClosedFaceBuilder.Build(region.Primitive, surface, mesh, region.Triangles,
                    tol, samplePoint, sampleNormal);
            }
            else
            {
                var uv = new List<(double U, double V)[]>(loops.Count);
                var forcedCorners = new List<bool[]>(loops.Count);
                foreach (var loop in loops)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var pts = new Vec3[loop.Vertices.Length];
                    for (int k = 0; k < pts.Length; k++)
                        pts[k] = snappedVerts[loop.Vertices[k]];
                    var projected = UvProjector.Project(surface, pts, cancellationToken);
                    uv.Add(projected);

                    var fc = new bool[projected.Length];
                    Array.Copy(loop.Corners, fc, Math.Min(loop.Corners.Length, fc.Length));
                    if (fc.Length > 0 && loop.Corners.Length > 0) fc[^1] = loop.Corners[0];
                    forcedCorners.Add(fc);
                }

                double uvTol = UvProjector.UvTolerance(region.Primitive, tol, ConversionPipeline.MeanRadius(mesh, region));
                if (region.Primitive is PlanePrimitive && uv.Count > 0)
                {
                    double u0 = double.MaxValue, u1 = double.MinValue;
                    double v0 = double.MaxValue, v1 = double.MinValue;
                    foreach (var l in uv)
                        foreach (var p in l)
                        {
                            if (p.U < u0) u0 = p.U; if (p.U > u1) u1 = p.U;
                            if (p.V < v0) v0 = p.V; if (p.V > v1) v1 = p.V;
                        }
                    double uvDiag = Math.Sqrt((u1 - u0) * (u1 - u0) + (v1 - v0) * (v1 - v0));
                    uvTol = Math.Min(uvTol, Math.Max(2e-4 * uvDiag, 1e-7));
                }

                built = FaceBuilder.Build(surface, region.Primitive, uv, uvTol, samplePoint, sampleNormal, forcedCorners);
            }

            if (built.Count == 0) return false;
            double builtArea = 0.0;
            foreach (var f in built)
            {
                double fa = f.Area();
                if (!double.IsFinite(fa) || fa <= 1e-12) return false;
                if (!new BRepCheck_Analyzer(f).IsValid()) return false;
                builtArea += fa;
            }
            if (!ConversionPipeline.RegionAreaIsSane(builtArea, region.Area))
                return false;

            faces = built;
            return true;
        }
        catch (Exception ex) when (ex is not OperationCanceledException)
        {
            return false;
        }
    }

    // =========================================================================
    // Stage 2: Connected Organic Zones + Boundary-Constrained C² NURBS Surfacing
    // =========================================================================

    private sealed class LockedAnalyticRegion
    {
        public required int OriginalRegionId { get; init; }
        public required ClassifiedRegion Region { get; init; }
        public required Geom_Surface Surface { get; init; }
        public required List<TopoDS_Face> Faces { get; set; }
        public required Vec3 SamplePoint { get; init; }
        public required Vec3 SampleNormal { get; init; }
    }

    private sealed record SeamSegment(
        Vec3 A,
        Vec3 B,
        int LockedRegionIndex,
        bool CornerA,
        bool CornerB,
        double DihedralRad);

    private sealed class ZoneSeamConstraint
    {
        private readonly List<SeamSegment> _segments;
        private readonly List<Vec3> _corners;
        private readonly IReadOnlyList<LockedAnalyticRegion> _locked;
        private readonly double _cornerSnapRadius;
        private readonly double _maxSnapRadius;

        public BoundaryLoopSet FairedBoundaries { get; }
        public bool HasSeamBoundaries => _segments.Count > 0;

        public ZoneSeamConstraint(
            List<SeamSegment> segments,
            List<Vec3> corners,
            BoundaryLoopSet fairedBoundaries,
            IReadOnlyList<LockedAnalyticRegion> locked,
            double avgEdgeLen,
            double diag)
        {
            _segments = segments;
            _corners = corners;
            FairedBoundaries = fairedBoundaries;
            _locked = locked;
            (_cornerSnapRadius, _maxSnapRadius) = ComputeSeamSnapRadii(avgEdgeLen, diag);
        }

        public Vec3 ProjectBoundaryPoint(Vec3 query)
        {
            if (!query.IsFinite || _segments.Count == 0) return query;

            // 1. Exact snap to sharp multi-region seam corners.
            double bestCornerD2 = _cornerSnapRadius * _cornerSnapRadius;
            int bestCorner = -1;
            for (int i = 0; i < _corners.Count; i++)
            {
                var d = query - _corners[i];
                double d2 = Vec3.Dot(d, d);
                if (d2 <= bestCornerD2)
                {
                    bestCornerD2 = d2;
                    bestCorner = i;
                }
            }
            if (bestCorner >= 0)
                return _corners[bestCorner];

            // 2. Project onto nearest locked seam polyline segment, then snap strictly onto the
            //    owning analytic surface so boundary poles sit at 0.000000 mm off the analytic face.
            double bestD2 = _maxSnapRadius * _maxSnapRadius;
            int bestSeg = -1;
            Vec3 bestPt = query;
            for (int i = 0; i < _segments.Count; i++)
            {
                var seg = _segments[i];
                var ab = seg.B - seg.A;
                double len2 = Vec3.Dot(ab, ab);
                double t = len2 > 1e-18 ? Math.Clamp(Vec3.Dot(query - seg.A, ab) / len2, 0.0, 1.0) : 0.0;
                var cp = seg.A + ab * t;
                var diff = query - cp;
                double d2 = Vec3.Dot(diff, diff);
                if (d2 < bestD2)
                {
                    bestD2 = d2;
                    bestSeg = i;
                    bestPt = cp;
                }
            }

            if (bestSeg < 0) return query;
            int li = _segments[bestSeg].LockedRegionIndex;
            if (li >= 0 && li < _locked.Count)
                return ProjectPointOntoPrimitive(_locked[li].Region.Primitive, bestPt);

            return bestPt;
        }

        public bool TryFindSmoothAnalyticNormalAt(Vec3 point, double maxDist, out Vec3 analyticNormal)
        {
            analyticNormal = Vec3.Zero;
            if (_segments.Count == 0 || !point.IsFinite) return false;

            double bestD2 = maxDist * maxDist;
            int bestSeg = -1;
            for (int i = 0; i < _segments.Count; i++)
            {
                var seg = _segments[i];
                if (seg.LockedRegionIndex < 0) continue;
                var ab = seg.B - seg.A;
                double len2 = Vec3.Dot(ab, ab);
                double t = len2 > 1e-18 ? Math.Clamp(Vec3.Dot(point - seg.A, ab) / len2, 0.0, 1.0) : 0.0;
                var cp = seg.A + ab * t;
                double d2 = Vec3.Dot(point - cp, point - cp);
                if (d2 < bestD2)
                {
                    bestD2 = d2;
                    bestSeg = i;
                }
            }

            if (bestSeg < 0) return false;
            var win = _segments[bestSeg];
            if (win.DihedralRad >= SmoothTransitionDihedralDeg * Math.PI / 180.0)
                return false;

            var n = _locked[win.LockedRegionIndex].Region.Primitive.NormalAt(point).Normalized();
            if (!n.IsFinite || n.Length < 0.5) return false;
            analyticNormal = n;
            return true;
        }
    }

    private List<TopoDS_Face> SurfaceOrganicZone(
        MeshData fullMesh,
        MeshTopology fullTopo,
        int[] zoneTris,
        double zoneArea,
        double totalOrganicArea,
        IReadOnlyList<LockedAnalyticRegion> locked,
        int[] triToLockedIdx,
        double tol,
        double diag,
        ConversionOptions options,
        int userQuadBudget,
        List<string> warnings,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();

        // Compact sub-mesh + vertex mapping back to fullMesh.
        var (zoneMesh, localToGlobal) = ExtractSubMesh(fullMesh, zoneTris);
        var zoneTopo = MeshTopology.Build(zoneMesh);

        // Pre-snap every analytic-seam vertex of zoneMesh strictly onto the locked analytic surface(s)
        // and extract seam loops + BoundaryLoopSet + exact analytic boundary projector.
        var seamConstraint = PrepareZoneSeamConstraints(
            fullMesh, fullTopo, zoneMesh, zoneTopo, zoneTris, localToGlobal,
            locked, triToLockedIdx, tol, diag);

        // Attempt quad-remesh + shrinkwrap + MotorcyclePatchPacker + FairNurbsSurfaceFitter.
        if (zoneMesh.TriangleCount >= MinOrganicRemeshTriangles)
        {
            var fitted = TrySurfaceZoneWithQuadNurbs(
                zoneMesh, zoneArea, totalOrganicArea, seamConstraint,
                options, userQuadBudget, diag, cancellationToken);
            if (fitted.Count > 0)
                return fitted;
        }

        // Tiny / thin strip fallback: try FilletBridgeRecognizer if bridging 2 locked analytic regions,
        // then direct smooth NURBS patch construction.
        var fallback = BuildFallbackNurbsForZone(
            fullMesh, fullTopo, zoneMesh, zoneTris, locked, triToLockedIdx, tol, warnings, cancellationToken);
        return fallback;
    }

    private List<TopoDS_Face> TrySurfaceZoneWithQuadNurbs(
        MeshData zoneMesh,
        double zoneArea,
        double totalOrganicArea,
        ZoneSeamConstraint seamConstraint,
        ConversionOptions options,
        int userQuadBudget,
        double diag,
        CancellationToken cancellationToken)
    {
        try
        {
            var zoneIndex = new SpatialSurfaceIndex(zoneMesh, maxDimCells: 64);
            var ffOpts = options.Freeform ?? new FreeformOptions();

            bool hasOpenBoundary = seamConstraint.FairedBoundaries.Loops.Count > 0;
            int expectedLoops = seamConstraint.FairedBoundaries.Loops.Count;

            // Adaptive quad budget: compact & fast on mechanical hybrid zones (~80-360 coarse quads)
            // while respecting explicit user TargetQuads when set.
            int baseBudget = userQuadBudget > 0
                ? Math.Max(64, (int)Math.Round(userQuadBudget * (zoneArea / Math.Max(totalOrganicArea, 1e-9))))
                : Math.Clamp((int)Math.Round(zoneMesh.TriangleCount / 3.5), 96, 640);
            int coarseTarget = Math.Clamp((int)Math.Round(baseBudget * 0.45), 48, 320);

            var triRidges = FeatureCreaseDetector.ExtractFromTriangleMesh(
                zoneMesh,
                highAngleDeg: ffOpts.HardCreaseAngleDeg,
                lowAngleDeg: Math.Max(20.0, ffOpts.HardCreaseAngleDeg - 14.0));

            QuadMesh? baseCage = null;
            for (int attempt = 0; attempt < 2; attempt++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                int target = attempt == 0 ? coarseTarget : Math.Min(640, coarseTarget * 2);
                var qrOpts = new QuadRemeshOptions(
                    TargetQuadCount: target,
                    CreaseAngleDeg: ffOpts.CreaseAngleDeg,
                    AlignToBoundaries: true,
                    Intrinsic: ffOpts.IntrinsicRemesh,
                    Deterministic: true);

                var cand = _remesher.Remesh(zoneMesh, qrOpts, cancellationToken);
                if (cand.Quads.Length == 0) continue;
                if (hasOpenBoundary && cand.OpenEdgeCount == 0) continue;

                baseCage = cand;
                if (!hasOpenBoundary || CountQuadBoundaryLoops(cand) >= expectedLoops)
                    break;
            }

            if (baseCage is null || baseCage.Quads.Length == 0)
                return new List<TopoDS_Face>();

            // Coarse cage hygiene.
            QuadMeshQuality.UntangleQuadMesh(baseCage, zoneIndex, passes: 8, cancellationToken,
                badScoreThreshold: 0.20, maxDihedralDeg: 130.0);
            baseCage = QuadMeshQuality.PruneFoldedBoundaryQuads(baseCage, cancellationToken);
            baseCage = QuadMeshQuality.PruneOuterSelfIntersections(baseCage, cancellationToken);
            if (baseCage.Quads.Length == 0) return new List<TopoDS_Face>();

            double creaseLowDeg = Math.Max(22.0, ffOpts.HardCreaseAngleDeg - 16.0);
            var coarseCreases = FeatureCreaseDetector.DetectQuadCreases(
                baseCage, triRidges, quadHighDeg: ffOpts.HardCreaseAngleDeg, quadLowDeg: creaseLowDeg);

            var fairedBounds = hasOpenBoundary ? seamConstraint.FairedBoundaries : null;

            // Stage-1 coarse shrinkwrap locking boundary vertices onto exact seam polylines.
            CageShrinkwrapFitter.Fit(
                baseCage,
                zoneMesh,
                zoneIndex,
                creaseEdges: coarseCreases,
                iterations: 10,
                initialOmega: 0.82,
                lockBoundaryToTarget: baseCage.OpenEdgeCount > 0,
                cancellationToken: cancellationToken,
                fairedBoundaries: fairedBounds,
                featureRidges: triRidges);

            // 1-level Catmull-Clark pure-quad split on moderate cages so curved analytic seams
            // resolve cleanly with 0 new EVs and tight P95 accuracy.
            if (baseCage.Quads.Length <= 320)
            {
                baseCage = SubdivideCatmullClark(baseCage, coarseCreases);
            }

            var hardCreases = FeatureCreaseDetector.DetectQuadCreases(
                baseCage, triRidges, quadHighDeg: ffOpts.HardCreaseAngleDeg, quadLowDeg: creaseLowDeg,
                minInteriorChainEdges: 4);

            // Stage-2 fine shrinkwrap.
            CageShrinkwrapFitter.Fit(
                baseCage,
                zoneMesh,
                zoneIndex,
                creaseEdges: hardCreases,
                iterations: 12,
                initialOmega: 0.80,
                lockBoundaryToTarget: baseCage.OpenEdgeCount > 0,
                cancellationToken: cancellationToken,
                fairedBoundaries: fairedBounds,
                featureRidges: triRidges);

            QuadMeshQuality.RelaxOuterSelfIntersections(baseCage, passes: 4, cancellationToken);
            QuadMeshQuality.RelaxFoldedBezierQuads(baseCage, hardCreases, passes: 6, cancellationToken);

            // Snap open boundary cage vertices strictly onto locked analytic surfaces / seam polylines.
            if (seamConstraint.HasSeamBoundaries)
            {
                for (int v = 0; v < baseCage.Vertices.Length; v++)
                {
                    if (!baseCage.VertexUsed[v] || !baseCage.IsBoundaryVertex[v]) continue;
                    var snapped = seamConstraint.ProjectBoundaryPoint(baseCage.Vertices[v]);
                    if (snapped.IsFinite)
                        baseCage.Vertices[v] = snapped;
                }
            }

            // Pack conformal macro-patches and fit C² Class-A NURBS surfaces under OCCT gate.
            var evaluator = new CatmullClarkBezierEvaluator(baseCage, hardCreases);
            var patches = MotorcyclePatchPacker.Pack(
                baseCage, evaluator, hardCreases, quadGroupIds: null, maxSpan: 24, cancellationToken: cancellationToken);
            if (patches.Count == 0) return new List<TopoDS_Face>();

            Func<Vec3, Vec3>? bndProjector = seamConstraint.HasSeamBoundaries
                ? seamConstraint.ProjectBoundaryPoint
                : null;

            lock (NativeLoader.OcctGate)
            {
                var nurbsBuild = FairNurbsSurfaceFitter.BuildFairFaces(
                    baseCage,
                    evaluator,
                    patches,
                    hardCreases,
                    refitTargetSelector: ffOpts.RefitInteriorPoles ? _ => zoneIndex : null,
                    maxRefitShiftMm: null,
                    fairnessWeight: 0.008,
                    cancellationToken: cancellationToken,
                    boundaryPointProjector: bndProjector);

                if (nurbsBuild.Faces.Count == 0) return new List<TopoDS_Face>();

                // Optional smooth G¹ boundary tangent alignment where dihedral < 30 deg against locked analytic face.
                if (seamConstraint.HasSeamBoundaries)
                    ApplySmoothBoundaryG1Alignment(nurbsBuild.Faces, seamConstraint, diag, cancellationToken);

                return nurbsBuild.Faces;
            }
        }
        catch (Exception ex) when (ex is not OperationCanceledException)
        {
            return new List<TopoDS_Face>();
        }
    }

    private static void ApplySmoothBoundaryG1Alignment(
        List<TopoDS_Face> nurbsFaces,
        ZoneSeamConstraint seamConstraint,
        double diag,
        CancellationToken cancellationToken)
    {
        double maxQueryDist = ComputeSmoothQueryDistance(diag);
        double sinMaxDihedral = Math.Sin(SmoothTransitionDihedralDeg * Math.PI / 180.0);

        for (int fi = 0; fi < nurbsFaces.Count; fi++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = nurbsFaces[fi];
            try
            {
                var surf = BRep_Tool.Surface(face);
                if (surf is not Geom_BSplineSurface bs) continue;
                int nu = bs.NbUPoles(), nv = bs.NbVPoles();
                if (nu < 4 || nv < 4) continue;

                // Evaluate whether any of the 4 outer boundaries lies smoothly (< 30 deg) on a locked analytic face.
                bool modified = false;
                var copyObj = bs.Copy();
                if (copyObj is not Geom_BSplineSurface cand) continue;

                void AlignRow(int bndIdx, int innerIdx, bool alongU)
                {
                    int len = alongU ? nu : nv;
                    if (len < 4) return;
                    // Strictly adjust interior poles (2..len-1) so boundary & adjacent patch corners stay bit-identical.
                    for (int k = 2; k <= len - 1; k++)
                    {
                        var pBnd = alongU ? Vec3.From(cand.Pole(k, bndIdx)) : Vec3.From(cand.Pole(bndIdx, k));
                        var pIn = alongU ? Vec3.From(cand.Pole(k, innerIdx)) : Vec3.From(cand.Pole(innerIdx, k));
                        if (!seamConstraint.TryFindSmoothAnalyticNormalAt(pBnd, maxQueryDist, out var nAna))
                            continue;

                        var tang = pIn - pBnd;
                        double tLen = tang.Length;
                        if (tLen < 1e-6) continue;

                        double proj = Vec3.Dot(tang, nAna);
                        if (Math.Abs(proj) / tLen >= sinMaxDihedral) continue;

                        var pNew = pIn - nAna * (proj * 0.85);
                        if (!pNew.IsFinite) continue;
                        if (alongU) cand.SetPole(k, innerIdx, pNew.ToPnt());
                        else cand.SetPole(innerIdx, k, pNew.ToPnt());
                        modified = true;
                    }
                }

                AlignRow(1, 2, alongU: true);
                AlignRow(nv, nv - 1, alongU: true);
                AlignRow(1, 2, alongU: false);
                AlignRow(nu, nu - 1, alongU: false);

                if (!modified) continue;

                double u1 = 0, u2 = 0, v1 = 0, v2 = 0;
                cand.Bounds(ref u1, ref u2, ref v1, ref v2);
                var maker = new BRepBuilderAPI_MakeFace(cand, u1, u2, v1, v2, 1e-6);
                if (!maker.IsDone()) continue;
                var newFace = maker.Face();
                if (face.Orientation() == TopAbs_Orientation.TopAbs_REVERSED)
                    newFace.Reverse();
                BRepLib.BuildCurves3d(newFace, 1e-7);
                if (new BRepCheck_Analyzer(newFace).IsValid())
                    nurbsFaces[fi] = newFace;
            }
            catch
            {
                // Keep original valid C² face if G¹ tangent nudge fails on any patch.
            }
        }
    }

    private static List<TopoDS_Face> BuildFallbackNurbsForZone(
        MeshData fullMesh,
        MeshTopology fullTopo,
        MeshData zoneMesh,
        int[] zoneTris,
        IReadOnlyList<LockedAnalyticRegion> locked,
        int[] triToLockedIdx,
        double tol,
        List<string> warnings,
        CancellationToken cancellationToken)
    {
        var result = new List<TopoDS_Face>();

        // 1. Check if this small zone bridges exactly two locked analytic regions -> smooth C² blend strip!
        var adjLocked = new Dictionary<int, int>();
        var inZone = new HashSet<int>(zoneTris);
        foreach (int t in zoneTris)
        {
            for (int e = 0; e < 3; e++)
            {
                int nb = fullTopo.Neighbor[t * 3 + e];
                if (nb < 0 || inZone.Contains(nb)) continue;
                int li = triToLockedIdx[nb];
                if (li >= 0)
                    adjLocked[li] = adjLocked.GetValueOrDefault(li) + 1;
            }
        }

        if (adjLocked.Count >= 2 && zoneTris.Length >= 6)
        {
            var topTwo = adjLocked.OrderByDescending(kv => kv.Value).Take(2).Select(kv => kv.Key).ToArray();
            var syntheticRegions = new List<ClassifiedRegion>(locked.Count + 1);
            for (int i = 0; i < locked.Count; i++) syntheticRegions.Add(locked[i].Region);
            var blendPrim = new BlendStripPrimitive
            {
                LeftRegionId = topTwo[0],
                RightRegionId = topTwo[1],
                BlendKind = "nurbs_blend",
                AverageCenter = PrimitiveClassifier.AverageNormal(fullMesh, zoneTris),
                AverageAxis = new Vec3(0, 0, 1),
                SourceTriangles = zoneTris.Length
            };
            var blendRegion = new ClassifiedRegion(
                zoneTris, blendPrim,
                PrimitiveClassifier.AverageNormal(fullMesh, zoneTris),
                PrimitiveClassifier.Area(fullMesh, zoneTris));
            syntheticRegions.Add(blendRegion);

            try
            {
                var blendFaces = FilletBridgeRecognizer.BuildBlendFaces(
                    fullMesh, fullTopo, blendRegion, syntheticRegions, tol, cancellationToken);
                if (blendFaces.Count > 0)
                    return blendFaces;
            }
            catch (Exception ex) when (ex is not OperationCanceledException)
            {
                // Fall through to exact boundary-conforming degree-1 NURBS patches below.
            }
        }

        // 2. Boundary-conforming smooth NURBS patch fallback (each triangle -> valid bilinear/planar
        //    B-spline NURBS face snapped strictly to the pre-snapped zone vertices so zero gaps remain).
        lock (NativeLoader.OcctGate)
        {
            for (int t = 0; t < zoneMesh.TriangleCount; t++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var (a, b, c) = zoneMesh.Tri(t);
                if (!a.IsFinite || !b.IsFinite || !c.IsFinite) continue;
                if (Vec3.Cross(b - a, c - a).Length <= 1e-12) continue;

                var triNurbs = BuildBilinearTriangleNurbsFace(a, b, c);
                if (triNurbs is not null)
                    result.Add(triNurbs);
            }
        }

        if (result.Count > 0)
            warnings.Add($"hybrid stage 2: small organic zone ({zoneTris.Length} tris) converted via direct boundary-conforming NURBS fallback");

        return result;
    }

    private static TopoDS_Face? BuildBilinearTriangleNurbsFace(Vec3 a, Vec3 b, Vec3 c)
    {
        try
        {
            // Construct a clean non-degenerate bilinear BSpline surface covering the triangle's plane,
            // trimmed strictly by the 3 exact triangle edges so it sews watertight against analytic & NURBS neighbors.
            var uAxis = (b - a);
            double uLen = uAxis.Length;
            if (uLen <= 1e-12) return null;
            uAxis /= uLen;
            var n = Vec3.Cross(uAxis, c - a);
            double nLen = n.Length;
            if (nLen <= 1e-12) return null;
            n /= nLen;
            var vAxis = Vec3.Cross(n, uAxis).Normalized();

            double cu = Vec3.Dot(c - a, uAxis);
            double cv = Vec3.Dot(c - a, vAxis);
            if (Math.Abs(cv) <= 1e-12) return null;

            double uMin = Math.Min(0.0, cu) - 0.1 * uLen;
            double uMax = Math.Max(uLen, cu) + 0.1 * uLen;
            double vMin = Math.Min(0.0, cv) - 0.1 * Math.Abs(cv);
            double vMax = Math.Max(0.0, cv) + 0.1 * Math.Abs(cv);

            Vec3 Eval(double u, double v) => a + uAxis * u + vAxis * v;

            var poles = new TColgp_Array2OfPnt(1, 2, 1, 2);
            poles.SetValue(1, 1, Eval(uMin, vMin).ToPnt());
            poles.SetValue(2, 1, Eval(uMax, vMin).ToPnt());
            poles.SetValue(1, 2, Eval(uMin, vMax).ToPnt());
            poles.SetValue(2, 2, Eval(uMax, vMax).ToPnt());

            var uKnots = new TColStd_Array1OfReal(1, 2);
            uKnots.SetValue(1, uMin); uKnots.SetValue(2, uMax);
            var vKnots = new TColStd_Array1OfReal(1, 2);
            vKnots.SetValue(1, vMin); vKnots.SetValue(2, vMax);
            var mults = new TColStd_Array1OfInteger(1, 2);
            mults.SetValue(1, 2); mults.SetValue(2, 2);

            var surf = new Geom_BSplineSurface(poles, uKnots, vKnots, mults, mults, 1, 1);

            var va = new BRepBuilderAPI_MakeVertex(a.ToPnt()).Vertex();
            var vb = new BRepBuilderAPI_MakeVertex(b.ToPnt()).Vertex();
            var vc = new BRepBuilderAPI_MakeVertex(c.ToPnt()).Vertex();

            var pA = new gp_Pnt2d(0.0, 0.0);
            var pB = new gp_Pnt2d(uLen, 0.0);
            var pC = new gp_Pnt2d(cu, cv);

            TopoDS_Edge MakeUvEdge(gp_Pnt2d p0, gp_Pnt2d p1, TopoDS_Vertex v0, TopoDS_Vertex v1)
            {
                double dx = p1.X() - p0.X(), dy = p1.Y() - p0.Y();
                double len = Math.Sqrt(dx * dx + dy * dy);
                var line = new Geom2d_Line(p0, new gp_Dir2d(dx / len, dy / len));
                var trim = new Geom2d_TrimmedCurve(line, 0.0, len);
                return new BRepBuilderAPI_MakeEdge(trim, surf, v0, v1, 0.0, len).Edge();
            }

            var wm = new BRepBuilderAPI_MakeWire();
            wm.Add(MakeUvEdge(pA, pB, va, vb));
            wm.Add(MakeUvEdge(pB, pC, vb, vc));
            wm.Add(MakeUvEdge(pC, pA, vc, va));
            if (!wm.IsDone()) return null;

            var wire = wm.Wire();
            BRepLib.BuildCurves3d(wire, 1e-7);
            var fm = new BRepBuilderAPI_MakeFace(surf, wire);
            if (!fm.IsDone()) return null;
            var face = fm.Face();
            if (cv < 0.0) face.Reverse();
            return new BRepCheck_Analyzer(face).IsValid() ? face : null;
        }
        catch
        {
            return null;
        }
    }

    private static ZoneSeamConstraint PrepareZoneSeamConstraints(
        MeshData fullMesh,
        MeshTopology fullTopo,
        MeshData zoneMesh,
        MeshTopology zoneTopo,
        int[] zoneTris,
        int[] localToGlobal,
        IReadOnlyList<LockedAnalyticRegion> locked,
        int[] triToLockedIdx,
        double tol,
        double diag)
    {
        int nLocalVerts = zoneMesh.Vertices.Length;

        // Build global vertex -> incident locked analytic region indices.
        var globalVertLocked = new Dictionary<int, HashSet<int>>();
        var edgeLockedNeighbor = new Dictionary<(int A, int B), (int LockedIdx, double DihedralRad)>();

        for (int lt = 0; lt < zoneTris.Length; lt++)
        {
            int gt = zoneTris[lt];
            var zNorm = fullMesh.Normal(gt);

            for (int e = 0; e < 3; e++)
            {
                if (zoneTopo.Neighbor[lt * 3 + e] >= 0) continue; // interior edge of zone

                int la = zoneMesh.Indices[lt * 3 + e];
                int lb = zoneMesh.Indices[lt * 3 + (e + 1) % 3];
                int ga = localToGlobal[la];
                int gb = localToGlobal[lb];

                int fullNb = fullTopo.Neighbor[gt * 3 + e];
                int li = fullNb >= 0 ? triToLockedIdx[fullNb] : -1;
                double dih = Math.PI * 0.5;
                if (li >= 0)
                {
                    var mid = (fullMesh.Vertices[ga] + fullMesh.Vertices[gb]) * 0.5;
                    var aNorm = locked[li].Region.Primitive.NormalAt(mid).Normalized();
                    if (zNorm.Length > 0.5 && aNorm.Length > 0.5)
                        dih = MeshTopology.UnsignedDihedralRad(zNorm, aNorm);

                    AddVertLocked(globalVertLocked, ga, li);
                    AddVertLocked(globalVertLocked, gb, li);
                }

                edgeLockedNeighbor[(la, lb)] = (li, dih);
            }
        }

        // Also check 1-ring of seam vertices in fullMesh so vertices touching 2+ locked faces get all of them.
        if (globalVertLocked.Count > 0)
        {
            for (int t = 0; t < fullMesh.TriangleCount; t++)
            {
                int li = triToLockedIdx[t];
                if (li < 0) continue;
                int b = t * 3;
                for (int k = 0; k < 3; k++)
                {
                    int gv = fullMesh.Indices[b + k];
                    if (globalVertLocked.TryGetValue(gv, out var set))
                        set.Add(li);
                }
            }
        }

        // Pre-snap every seam vertex of zoneMesh strictly onto its owning locked analytic surface(s)!
        double maxSnapJump = Math.Max(8.0 * tol, 0.03 * diag);
        var isMultiRegionCorner = new bool[nLocalVerts];

        for (int lv = 0; lv < nLocalVerts; lv++)
        {
            int gv = localToGlobal[lv];
            if (!globalVertLocked.TryGetValue(gv, out var lockedSet) || lockedSet.Count == 0)
                continue;

            var orig = zoneMesh.Vertices[lv];
            Vec3 snapped;
            if (lockedSet.Count == 1)
            {
                int li = lockedSet.First();
                snapped = ProjectPointOntoPrimitive(locked[li].Region.Primitive, orig);
            }
            else
            {
                isMultiRegionCorner[lv] = true;
                var prims = lockedSet.OrderBy(i => i).Take(3).Select(i => locked[i].Region.Primitive).ToArray();
                snapped = ProjectPointOntoIntersection(prims, orig);
            }

            if (snapped.IsFinite && (snapped - orig).Length <= maxSnapJump)
                zoneMesh.Vertices[lv] = snapped;
        }

        // Walk ordered open boundary loops of zoneMesh.
        var nextMap = new Dictionary<int, List<int>>();
        foreach (var (a, b) in edgeLockedNeighbor.Keys)
        {
            if (!nextMap.TryGetValue(a, out var list))
                nextMap[a] = list = new List<int>(1);
            list.Add(b);
        }

        var used = new HashSet<(int, int)>();
        var fairedLoops = new List<FairedBoundaryLoop>();
        var seamSegments = new List<SeamSegment>();
        var seamCorners = new List<Vec3>();
        double edgeLenSum = 0.0;
        int edgeCount = 0;

        foreach (int start in nextMap.Keys.OrderBy(k => k))
        {
            foreach (int first in nextMap[start])
            {
                if (used.Contains((start, first))) continue;

                var chain = new List<int> { start };
                var pos = new Dictionary<int, int> { [start] = 0 };
                used.Add((start, first));

                int cur = first;
                while (true)
                {
                    if (pos.TryGetValue(cur, out int hit))
                    {
                        int len = chain.Count - hit;
                        if (len >= 3)
                        {
                            var loopVerts = new int[len];
                            for (int k = 0; k < len; k++) loopVerts[k] = chain[hit + k];
                            ProcessZoneBoundaryLoop(
                                zoneMesh, loopVerts, edgeLockedNeighbor, isMultiRegionCorner, locked,
                                fairedLoops, seamSegments, seamCorners, ref edgeLenSum, ref edgeCount);
                        }
                        break;
                    }

                    pos[cur] = chain.Count;
                    chain.Add(cur);
                    if (!nextMap.TryGetValue(cur, out var outs)) break;

                    int next = -1;
                    foreach (int cand in outs)
                    {
                        if (!used.Contains((cur, cand))) { next = cand; break; }
                    }
                    if (next < 0) break;
                    used.Add((cur, next));
                    cur = next;
                }
            }
        }

        double avgEdge = edgeCount > 0 ? edgeLenSum / edgeCount : Math.Max(0.01 * diag, 1.0);
        var loopSet = new BoundaryLoopSet(fairedLoops);
        return new ZoneSeamConstraint(seamSegments, seamCorners, loopSet, locked, avgEdge, diag);
    }

    private static void ProcessZoneBoundaryLoop(
        MeshData zoneMesh,
        int[] loopVerts,
        Dictionary<(int A, int B), (int LockedIdx, double DihedralRad)> edgeLockedNeighbor,
        bool[] isMultiRegionCorner,
        IReadOnlyList<LockedAnalyticRegion> locked,
        List<FairedBoundaryLoop> fairedLoops,
        List<SeamSegment> seamSegments,
        List<Vec3> seamCorners,
        ref double edgeLenSum,
        ref int edgeCount)
    {
        int n = loopVerts.Length;
        var pts = new Vec3[n];
        var edgeReg = new int[n];
        var edgeDih = new double[n];

        for (int i = 0; i < n; i++)
        {
            pts[i] = zoneMesh.Vertices[loopVerts[i]];
            int next = loopVerts[(i + 1) % n];
            if (edgeLockedNeighbor.TryGetValue((loopVerts[i], next), out var info))
            {
                edgeReg[i] = info.LockedIdx;
                edgeDih[i] = info.DihedralRad;
            }
            else
            {
                edgeReg[i] = -1;
                edgeDih[i] = Math.PI * 0.5;
            }
        }

        // Detect corners: multi-region junctions, region switches, OR sharp geometric turns > 32 deg.
        var isCorner = new bool[n];
        double cosSharp = Math.Cos(32.0 * Math.PI / 180.0);
        for (int i = 0; i < n; i++)
        {
            int prevReg = edgeReg[(i - 1 + n) % n];
            int nextReg = edgeReg[i];
            if (prevReg != nextReg || isMultiRegionCorner[loopVerts[i]])
            {
                isCorner[i] = true;
                continue;
            }

            var vIn = (pts[i] - pts[(i - 1 + n) % n]).Normalized();
            var vOut = (pts[(i + 1) % n] - pts[i]).Normalized();
            if (vIn.Length > 0.5 && vOut.Length > 0.5 && Vec3.Dot(vIn, vOut) < cosSharp)
                isCorner[i] = true;
        }

        // Apply light clamped Taubin smoothing along single-region smooth seam runs (removes 1-tri
        // scanner sawteeth while re-projecting strictly onto the exact locked analytic surface!).
        double rawPerim = 0.0;
        for (int i = 0; i < n; i++)
            rawPerim += (pts[(i + 1) % n] - pts[i]).Length;
        double avgEdge = rawPerim / Math.Max(1, n);
        double maxDisp = 0.40 * avgEdge;

        var orig = (Vec3[])pts.Clone();
        var tmp = new Vec3[n];
        for (int pass = 0; pass < 4; pass++)
        {
            for (int i = 0; i < n; i++)
            {
                if (isCorner[i]) { tmp[i] = orig[i]; continue; }
                var lap = (pts[(i - 1 + n) % n] + pts[(i + 1) % n]) * 0.5 - pts[i];
                var cand = pts[i] + lap * 0.45;
                if (edgeReg[i] >= 0)
                    cand = ProjectPointOntoPrimitive(locked[edgeReg[i]].Region.Primitive, cand);
                tmp[i] = cand;
            }
            for (int i = 0; i < n; i++)
            {
                if (isCorner[i]) { pts[i] = orig[i]; continue; }
                var lap = (tmp[(i - 1 + n) % n] + tmp[(i + 1) % n]) * 0.5 - tmp[i];
                var cand = tmp[i] + lap * (-0.47);
                var diff = cand - orig[i];
                double dLen = diff.Length;
                if (dLen > maxDisp && dLen > 1e-15)
                    cand = orig[i] + diff * (maxDisp / dLen);
                if (edgeReg[i] >= 0)
                    cand = ProjectPointOntoPrimitive(locked[edgeReg[i]].Region.Primitive, cand);
                pts[i] = cand;
            }
        }

        // Update zoneMesh seam vertices to the exact faired-and-projected positions so remeshing aligns identically.
        for (int i = 0; i < n; i++)
            zoneMesh.Vertices[loopVerts[i]] = pts[i];

        double perim = 0.0;
        for (int i = 0; i < n; i++)
        {
            int next = (i + 1) % n;
            double len = (pts[next] - pts[i]).Length;
            perim += len;
            edgeLenSum += len;
            edgeCount++;

            if (isCorner[i] && (edgeReg[i] >= 0 || edgeReg[(i - 1 + n) % n] >= 0))
                seamCorners.Add(pts[i]);

            seamSegments.Add(new SeamSegment(pts[i], pts[next], edgeReg[i], isCorner[i], isCorner[next], edgeDih[i]));
        }

        if (perim > 1e-12)
            fairedLoops.Add(new FairedBoundaryLoop(pts, isCorner, perim));
    }

    private static void AddVertLocked(Dictionary<int, HashSet<int>> map, int gv, int li)
    {
        if (!map.TryGetValue(gv, out var set))
            map[gv] = set = new HashSet<int>();
        set.Add(li);
    }

    // =========================================================================
    // Stage 3: Surgical Analytic Seam Re-Trimming & Unified Assembly
    // =========================================================================

    internal sealed record HybridAssemblyResult(
        TopoDS_Shape Shape,
        bool IsClosedSolid,
        bool IsValid,
        int SolidCount,
        int FaceCount,
        int EdgeCount,
        int FreeEdgeCount,
        double VolumeMm3,
        double SurfaceAreaMm2);

    private sealed record DirectedNurbsEdge(
        TopoDS_Edge Edge,
        Vec3 StartPt,
        Vec3 EndPt,
        bool Reversed);

    private sealed record NurbsSeamLoop(
        List<DirectedNurbsEdge> Edges,
        Vec3[] Vertices,
        Vec3 Centroid,
        double Perimeter);

    private static HybridAssemblyResult AssembleHybridBrep(
        MeshData workMesh,
        Vec3[] snappedVerts,
        MeshTopology topo,
        MeshHealth health,
        List<LockedAnalyticRegion> locked,
        int[] triToLockedIdx,
        List<TopoDS_Face> organicNurbsFaces,
        double tol,
        double diag,
        double totalMeshArea,
        ConversionOptions options,
        List<string> warnings,
        CancellationToken cancellationToken)
    {
        // 1. Pre-sew organic NURBS faces to obtain clean topological seam boundary loops.
        var (nurbsSewed, nurbsFreeCount) = PreSewNurbs(organicNurbsFaces, diag, cancellationToken);
        var nurbsSeamLoops = ExtractNurbsSeamLoops(nurbsSewed, diag, cancellationToken);

        // 2. Proactively re-trim every locked analytic face that borders an organic zone directly
        //    onto the exact sewn NURBS seam boundary curves (0.000000 mm seam gap on planes; exact
        //    dense UV-trimmed curves on curved analytic surfaces!).
        var retrimmedCount = ReTrimAnalyticFacesOntoNurbsSeams(
            workMesh, snappedVerts, topo, locked, triToLockedIdx, nurbsSeamLoops, tol, diag, cancellationToken);
        GC.KeepAlive(nurbsSewed);

        // 3. Unified B-Rep sewing ladder combining locked analytic faces + C² NURBS faces.
        var allFaces = new List<TopoDS_Face>(organicNurbsFaces.Count + locked.Sum(l => l.Faces.Count));
        for (int li = 0; li < locked.Count; li++)
            allFaces.AddRange(locked[li].Faces);
        allFaces.AddRange(organicNurbsFaces);

        var assembly = TryUnifiedSewLadder(allFaces, health.IsWatertight, tol, diag, totalMeshArea, cancellationToken);

        // 4. If closed input still has free edges and we haven't tried without re-trim (or if a
        //    single analytic face failed re-trimming), keep whichever closed best.
        if (health.IsWatertight && (!assembly.IsClosedSolid || !assembly.IsValid || assembly.FreeEdgeCount > 0))
        {
            double extraTol = ComputeExtraSewTolerance(diag, tol);
            var extra = SewAndFinalizeOnce(allFaces, extraTol, expectSolid: true, cancellationToken);
            if (extra.IsClosedSolid && extra.IsValid && extra.FreeEdgeCount == 0 &&
                ConversionPipeline.AreaIsSane(extra.SurfaceAreaMm2, totalMeshArea))
            {
                assembly = extra;
            }
            else if (extra.FreeEdgeCount < assembly.FreeEdgeCount &&
                     ConversionPipeline.AreaIsSane(extra.SurfaceAreaMm2, totalMeshArea))
            {
                assembly = extra;
            }
        }

        // 5. Safe same-domain unification on valid closed hybrid solids (merges half-cylinder patches
        //    into single exact cylinders while keeping every NURBS patch and solid validity intact).
        if (assembly.IsClosedSolid && assembly.IsValid && assembly.FreeEdgeCount == 0 &&
            SolidBuilder.IsClosedManifoldSolid(assembly.Shape))
        {
            var unified = TrySafeUnifyHybridSolid(assembly, cancellationToken);
            if (unified is not null)
                assembly = unified;
        }

        if (!ConversionPipeline.AreaIsSane(assembly.SurfaceAreaMm2, totalMeshArea))
        {
            warnings.Add(string.Create(CultureInfo.InvariantCulture,
                $"hybrid assembly surface area {assembly.SurfaceAreaMm2:F2} mm^2 exceeds sanity bound for mesh area {totalMeshArea:F2} mm^2; marking body invalid"));
            assembly = assembly with { IsValid = false };
        }

        if (retrimmedCount > 0 && assembly.IsClosedSolid && assembly.FreeEdgeCount == 0)
        {
            // Clean watertight closure achieved via exact seam re-trimming.
        }
        else if (!assembly.IsClosedSolid && health.IsWatertight)
        {
            warnings.Add(string.Create(CultureInfo.InvariantCulture,
                $"hybrid sewing left {assembly.FreeEdgeCount} free edge(s); exported open hybrid surface model"));
        }

        return assembly;
    }

    private static (TopoDS_Shape Sewed, int FreeEdges) PreSewNurbs(
        List<TopoDS_Face> nurbsFaces, double diag, CancellationToken cancellationToken)
    {
        double t1 = diag < 50.0
            ? Math.Clamp(diag * 2e-5, 1e-6, 1e-3)
            : (diag <= 500.0 ? 1e-3 : Math.Max(1e-3, diag * 2e-6));
        double t2 = diag < 50.0
            ? Math.Clamp(diag * 2e-4, 1e-5, 5e-3)
            : (diag <= 500.0 ? 5e-3 : Math.Max(5e-3, diag * 1e-5));

        var s1 = RunSewing(nurbsFaces, t1, cancellationToken);
        if (s1.FreeEdges == 0) return (s1.Shape, 0);

        // Try t2 only if it reduces internal NURBS free edges.
        var s2 = RunSewing(nurbsFaces, t2, cancellationToken);
        return s2.FreeEdges < s1.FreeEdges ? (s2.Shape, s2.FreeEdges) : (s1.Shape, s1.FreeEdges);
    }

    private static List<NurbsSeamLoop> ExtractNurbsSeamLoops(TopoDS_Shape shape, double diag, CancellationToken cancellationToken)
    {
        var edgeFaces = new TopTools_IndexedDataMapOfShapeListOfShape();
        TopExp.MapShapesAndAncestors(shape, TopAbs_ShapeEnum.TopAbs_EDGE, TopAbs_ShapeEnum.TopAbs_FACE, edgeFaces);

        var freeEdges = new List<(TopoDS_Edge Edge, Vec3 P0, Vec3 P1)>();
        for (int i = 1; i <= edgeFaces.Extent(); i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (edgeFaces.FindFromIndex(i).Extent() != 1) continue;
            var edge = TopoDS.Edge(edgeFaces.FindKey(i));
            if (BRep_Tool.Degenerated(edge)) continue;
            var face = TopoDS.Face(edgeFaces.FindFromIndex(i).First());
            if (BRep_Tool.IsClosed(edge, face)) continue;

            try
            {
                var c = new BRepAdaptor_Curve(edge);
                double t0 = c.FirstParameter(), t1 = c.LastParameter();
                if (!double.IsFinite(t0) || !double.IsFinite(t1) || Math.Abs(t1 - t0) < 1e-12) continue;
                var p0 = Vec3.From(c.Value(t0));
                var p1 = Vec3.From(c.Value(t1));
                if (!p0.IsFinite || !p1.IsFinite) continue;
                freeEdges.Add((edge, p0, p1));
            }
            catch
            {
                // Skip invalid edge
            }
        }

        if (freeEdges.Count == 0) return new List<NurbsSeamLoop>();

        // Chain free NURBS edges into ordered closed loops by 3D endpoint proximity.
        var used = new bool[freeEdges.Count];
        var loops = new List<NurbsSeamLoop>();
        double connectTol = ComputeConnectTolerance(diag);

        for (int seed = 0; seed < freeEdges.Count; seed++)
        {
            if (used[seed]) continue;
            used[seed] = true;

            var chain = new List<DirectedNurbsEdge>
            {
                new(freeEdges[seed].Edge, freeEdges[seed].P0, freeEdges[seed].P1, Reversed: false)
            };

            var startPt = freeEdges[seed].P0;
            var curPt = freeEdges[seed].P1;

            // Extend forward until closing back to startPt or no neighbor found.
            while ((curPt - startPt).Length > connectTol || chain.Count == 1)
            {
                int bestIdx = -1;
                bool bestRev = false;
                double bestDist = connectTol;

                for (int j = 0; j < freeEdges.Count; j++)
                {
                    if (used[j]) continue;
                    double d0 = (freeEdges[j].P0 - curPt).Length;
                    if (d0 < bestDist) { bestDist = d0; bestIdx = j; bestRev = false; }
                    double d1 = (freeEdges[j].P1 - curPt).Length;
                    if (d1 < bestDist) { bestDist = d1; bestIdx = j; bestRev = true; }
                }

                if (bestIdx < 0) break;
                used[bestIdx] = true;
                var nextStart = bestRev ? freeEdges[bestIdx].P1 : freeEdges[bestIdx].P0;
                var nextEnd = bestRev ? freeEdges[bestIdx].P0 : freeEdges[bestIdx].P1;
                chain.Add(new DirectedNurbsEdge(freeEdges[bestIdx].Edge, nextStart, nextEnd, bestRev));
                curPt = nextEnd;

                if (chain.Count > 1 && (curPt - startPt).Length <= connectTol)
                    break;
            }

            // Compute loop summary metrics.
            var verts = new Vec3[chain.Count];
            var centroid = Vec3.Zero;
            double perim = 0.0;
            for (int k = 0; k < chain.Count; k++)
            {
                verts[k] = chain[k].StartPt;
                centroid += verts[k];
                perim += (chain[k].EndPt - chain[k].StartPt).Length;
            }
            centroid /= Math.Max(1, chain.Count);

            if (chain.Count >= 2 && (curPt - startPt).Length <= connectTol)
                loops.Add(new NurbsSeamLoop(chain, verts, centroid, perim));
        }

        return loops;
    }

    private static int ReTrimAnalyticFacesOntoNurbsSeams(
        MeshData workMesh,
        Vec3[] snappedVerts,
        MeshTopology topo,
        List<LockedAnalyticRegion> locked,
        int[] triToLockedIdx,
        List<NurbsSeamLoop> nurbsLoops,
        double tol,
        double diag,
        CancellationToken cancellationToken)
    {
        if (nurbsLoops.Count == 0) return 0;

        int retrimmed = 0;
        double surfaceMatchTol = Math.Max(6.0 * tol, Math.Min(0.5, 0.01 * diag));

        for (int li = 0; li < locked.Count; li++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var item = locked[li];

            // Extract mesh boundary loops of this locked analytic region with exact neighbor tags:
            // >= 0: other locked analytic region, -1: organic zone, -3: open input mesh border.
            var rawLoops = ExtractRegionLoopsWithOrganicTags(workMesh, topo, item.Region.Triangles, triToLockedIdx);
            if (rawLoops.Count == 0) continue;

            bool touchesOrganic = rawLoops.Any(l => l.HasOrganicEdges);
            if (!touchesOrganic) continue;

            bool rebuilt = item.Region.Primitive is PlanePrimitive
                ? TryReTrimPlanarFace(snappedVerts, item, rawLoops, nurbsLoops, tol, surfaceMatchTol, cancellationToken)
                : TryReTrimCurvedAnalyticFace(workMesh, snappedVerts, item, rawLoops, nurbsLoops, tol, surfaceMatchTol, cancellationToken);

            if (rebuilt)
                retrimmed++;
        }

        return retrimmed;
    }

    private sealed record TaggedAnalyticLoop(
        int[] Vertices,
        int[] EdgeNeighbor, // >=0 locked analytic, -1 organic zone, -3 open border
        bool HasOrganicEdges,
        bool AllOrganicEdges);

    private static List<TaggedAnalyticLoop> ExtractRegionLoopsWithOrganicTags(
        MeshData mesh, MeshTopology topo, int[] triangles, int[] triToLockedIdx)
    {
        var inside = new HashSet<int>(triangles);
        var next = new Dictionary<int, List<(int To, int Tag)>>();

        foreach (int t in triangles)
        {
            for (int e = 0; e < 3; e++)
            {
                int nb = topo.Neighbor[t * 3 + e];
                if (nb >= 0 && inside.Contains(nb)) continue;
                int a = mesh.Indices[t * 3 + e];
                int b = mesh.Indices[t * 3 + (e + 1) % 3];
                if (a == b) continue;

                int tag = nb < 0 ? -3 : (triToLockedIdx[nb] >= 0 ? triToLockedIdx[nb] : -1);
                if (!next.TryGetValue(a, out var list))
                    next[a] = list = new List<(int, int)>(1);
                list.Add((b, tag));
            }
        }

        var loops = new List<TaggedAnalyticLoop>();
        while (next.Count > 0)
        {
            int start = next.Keys.First();
            int cur = start;
            var verts = new List<int> { start };
            var tags = new List<int>();
            bool closed = false;

            while (true)
            {
                if (!next.TryGetValue(cur, out var outs) || outs.Count == 0) break;
                var (nxt, tag) = outs[^1];
                outs.RemoveAt(outs.Count - 1);
                if (outs.Count == 0) next.Remove(cur);

                tags.Add(tag);
                if (nxt == start) { closed = true; break; }
                verts.Add(nxt);
                cur = nxt;
                if (verts.Count > 5_000_000) break;
            }

            if (closed && verts.Count >= 3 && tags.Count == verts.Count)
            {
                int n = verts.Count;
                int firstCorner = -1;
                for (int i = 0; i < n; i++)
                {
                    if (tags[(i - 1 + n) % n] != tags[i])
                    {
                        firstCorner = i;
                        break;
                    }
                }

                int[] rv = verts.ToArray();
                int[] rt = tags.ToArray();
                if (firstCorner > 0)
                {
                    rv = new int[n];
                    rt = new int[n];
                    for (int i = 0; i < n; i++)
                    {
                        rv[i] = verts[(firstCorner + i) % n];
                        rt[i] = tags[(firstCorner + i) % n];
                    }
                }

                bool anyOrg = rt.Any(t => t == -1);
                bool allOrg = rt.All(t => t == -1);
                loops.Add(new TaggedAnalyticLoop(rv, rt, anyOrg, allOrg));
            }
        }

        return loops;
    }

    private static bool TryReTrimPlanarFace(
        Vec3[] snappedVerts,
        LockedAnalyticRegion item,
        List<TaggedAnalyticLoop> rawLoops,
        List<NurbsSeamLoop> nurbsLoops,
        double tol,
        double surfaceMatchTol,
        CancellationToken cancellationToken)
    {
        if (item.Surface is not Geom_Plane plane) return false;

        var ax3 = plane.Position();
        var origin = Vec3.From(ax3.Location());
        var xDir = ax3.XDirection();
        var yDir = ax3.YDirection();
        var uAxis = new Vec3(xDir.X(), xDir.Y(), xDir.Z());
        var vAxis = new Vec3(yDir.X(), yDir.Y(), yDir.Z());

        // Compute tight planar uvTol matching FaceBuilder.
        double uMinAll = double.MaxValue, uMaxAll = double.MinValue;
        double vMinAll = double.MaxValue, vMaxAll = double.MinValue;
        foreach (var l in rawLoops)
            foreach (int vi in l.Vertices)
            {
                var d = snappedVerts[vi] - origin;
                double u = Vec3.Dot(d, uAxis), v = Vec3.Dot(d, vAxis);
                if (u < uMinAll) uMinAll = u; if (u > uMaxAll) uMaxAll = u;
                if (v < vMinAll) vMinAll = v; if (v > vMaxAll) vMaxAll = v;
            }
        double uvDiag = Math.Sqrt((uMaxAll - uMinAll) * (uMaxAll - uMinAll) + (vMaxAll - vMinAll) * (vMaxAll - vMinAll));
        double uvTol = Math.Min(tol, Math.Max(2e-4 * uvDiag, 1e-7));

        var wires = new List<TopoDS_Wire>(rawLoops.Count);
        var wireAreas = new List<double>(rawLoops.Count);
        var usedNurbsLoops = new HashSet<int>();
        bool anyMatched = false;

        foreach (var loop in rawLoops)
        {
            cancellationToken.ThrowIfCancellationRequested();

            if (loop.AllOrganicEdges)
            {
                int matchIdx = FindBestMatchingNurbsLoop(snappedVerts, loop, item.Region.Primitive, nurbsLoops, usedNurbsLoops, surfaceMatchTol);
                if (matchIdx >= 0)
                {
                    if (TryBuildExactPlaneWireFromNurbsLoop(
                            plane, origin, uAxis, vAxis, nurbsLoops[matchIdx], out var exactWire, out double exactArea))
                    {
                        usedNurbsLoops.Add(matchIdx);
                        wires.Add(exactWire);
                        wireAreas.Add(exactArea);
                        anyMatched = true;
                        continue;
                    }

                    // Fallback if exact BSpline pole copy declined: dense sampled 2D NURBS trim on plane.
                    var (nPts, nCorners) = SampleNurbsLoopPoints(nurbsLoops[matchIdx], samplesPerEdge: 10);
                    var nUv = UvProjector.Project(plane, nPts, cancellationToken);
                    var nFc = new bool[nUv.Length];
                    Array.Copy(nCorners, nFc, Math.Min(nCorners.Length, nFc.Length));
                    if (nFc.Length > 0 && nCorners.Length > 0) nFc[^1] = nCorners[0];
                    if (TryBuildUvWire(plane, nUv, Math.Min(uvTol, 1e-4), nFc, out var sampledWire, out double sampledArea))
                    {
                        usedNurbsLoops.Add(matchIdx);
                        wires.Add(sampledWire);
                        wireAreas.Add(sampledArea);
                        anyMatched = true;
                        continue;
                    }
                }
            }

            // Pure analytic loop OR mixed loop (splice matching NURBS seam curves into organic sub-chains).
            Vec3[] pts;
            bool[] forcedCorners;
            bool spliced = false;
            if (loop.HasOrganicEdges)
            {
                (pts, forcedCorners, spliced) = BuildSplicedBoundaryPoints(snappedVerts, loop, item.Region.Primitive, nurbsLoops, surfaceMatchTol);
            }
            else
            {
                (pts, forcedCorners) = BuildPlainAnalyticBoundaryPoints(snappedVerts, loop);
            }
            anyMatched |= spliced;

            var uv = UvProjector.Project(plane, pts, cancellationToken);
            var fc = new bool[uv.Length];
            Array.Copy(forcedCorners, fc, Math.Min(forcedCorners.Length, fc.Length));
            if (fc.Length > 0 && forcedCorners.Length > 0) fc[^1] = forcedCorners[0];

            if (!TryBuildUvWire(plane, uv, uvTol, fc, out var w, out double wArea))
                return false;

            wires.Add(w);
            wireAreas.Add(wArea);
        }

        if (!anyMatched || wires.Count == 0) return false;

        var face = BuildPlanarFaceFromWires(plane, item.Region.Primitive, wires, wireAreas, item.SamplePoint, item.SampleNormal);
        if (face is null) return false;

        double fArea = face.Area();
        if (!double.IsFinite(fArea) || fArea <= 1e-9 || !ConversionPipeline.RegionAreaIsSane(fArea, item.Region.Area))
            return false;
        if (!new BRepCheck_Analyzer(face).IsValid())
            return false;

        item.Faces = new List<TopoDS_Face> { face };
        return true;
    }

    private static bool TryReTrimCurvedAnalyticFace(
        MeshData mesh,
        Vec3[] snappedVerts,
        LockedAnalyticRegion item,
        List<TaggedAnalyticLoop> rawLoops,
        List<NurbsSeamLoop> nurbsLoops,
        double tol,
        double surfaceMatchTol,
        CancellationToken cancellationToken)
    {
        var uvLoops = new List<(double U, double V)[]>(rawLoops.Count);
        var forcedList = new List<bool[]>(rawLoops.Count);
        var usedNurbsLoops = new HashSet<int>();
        bool anyMatched = false;

        foreach (var loop in rawLoops)
        {
            cancellationToken.ThrowIfCancellationRequested();

            Vec3[] pts;
            bool[] corners;

            if (loop.AllOrganicEdges)
            {
                int matchIdx = FindBestMatchingNurbsLoop(snappedVerts, loop, item.Region.Primitive, nurbsLoops, usedNurbsLoops, surfaceMatchTol);
                if (matchIdx >= 0)
                {
                    usedNurbsLoops.Add(matchIdx);
                    (pts, corners) = SampleNurbsLoopPoints(nurbsLoops[matchIdx], samplesPerEdge: 10);
                    anyMatched = true;
                }
                else
                {
                    (pts, corners) = BuildPlainAnalyticBoundaryPoints(snappedVerts, loop);
                }
            }
            else if (loop.HasOrganicEdges)
            {
                bool spliced;
                (pts, corners, spliced) = BuildSplicedBoundaryPoints(snappedVerts, loop, item.Region.Primitive, nurbsLoops, surfaceMatchTol);
                anyMatched |= spliced;
            }
            else
            {
                (pts, corners) = BuildPlainAnalyticBoundaryPoints(snappedVerts, loop);
            }

            var uv = UvProjector.Project(item.Surface, pts, cancellationToken);
            var fc = new bool[uv.Length];
            Array.Copy(corners, fc, Math.Min(corners.Length, fc.Length));
            if (fc.Length > 0 && corners.Length > 0) fc[^1] = corners[0];
            uvLoops.Add(uv);
            forcedList.Add(fc);
        }

        if (!anyMatched) return false;

        try
        {
            double meanR = ConversionPipeline.MeanRadius(mesh, item.Region);
            double uvTol = Math.Min(UvProjector.UvTolerance(item.Region.Primitive, tol, meanR), 1e-3 / Math.Max(meanR, 1.0));
            var built = FaceBuilder.Build(item.Surface, item.Region.Primitive, uvLoops, uvTol, item.SamplePoint, item.SampleNormal, forcedList);
            if (built.Count == 0) return false;

            double builtArea = 0.0;
            foreach (var f in built)
            {
                double fa = f.Area();
                if (!double.IsFinite(fa) || fa <= 1e-9 || !new BRepCheck_Analyzer(f).IsValid())
                    return false;
                builtArea += fa;
            }
            if (!ConversionPipeline.RegionAreaIsSane(builtArea, item.Region.Area))
                return false;

            item.Faces = built;
            return true;
        }
        catch
        {
            return false;
        }
    }

    private static int FindBestMatchingNurbsLoop(
        Vec3[] snappedVerts,
        TaggedAnalyticLoop meshLoop,
        Primitive analyticPrim,
        List<NurbsSeamLoop> nurbsLoops,
        HashSet<int> usedIndices,
        double surfaceMatchTol)
    {
        var loopCenter = Vec3.Zero;
        double loopPerim = 0.0;
        int n = meshLoop.Vertices.Length;
        for (int i = 0; i < n; i++)
        {
            var a = snappedVerts[meshLoop.Vertices[i]];
            var b = snappedVerts[meshLoop.Vertices[(i + 1) % n]];
            loopCenter += a;
            loopPerim += (b - a).Length;
        }
        loopCenter /= Math.Max(1, n);

        int bestIdx = -1;
        double bestScore = double.MaxValue;

        for (int i = 0; i < nurbsLoops.Count; i++)
        {
            if (usedIndices.Contains(i)) continue;
            var nl = nurbsLoops[i];

            // Verify every vertex of the NURBS seam loop lies closely on this analytic surface.
            double maxSurfDist = 0.0;
            for (int k = 0; k < nl.Vertices.Length; k++)
            {
                double d = Math.Abs(analyticPrim.DistanceTo(nl.Vertices[k]));
                if (d > maxSurfDist) maxSurfDist = d;
            }
            if (maxSurfDist > surfaceMatchTol) continue;

            // Perimeter similarity and centroid distance.
            double perimRatio = nl.Perimeter / Math.Max(loopPerim, 1e-9);
            if (perimRatio < 0.45 || perimRatio > 2.2) continue;

            double cDist = (nl.Centroid - loopCenter).Length;
            double maxCenterDrift = Math.Max(loopPerim * 0.25, surfaceMatchTol * 4.0);
            if (cDist > maxCenterDrift) continue;

            double score = cDist + maxSurfDist * 10.0;
            if (score < bestScore)
            {
                bestScore = score;
                bestIdx = i;
            }
        }

        return bestIdx;
    }

    private static bool TryBuildExactPlaneWireFromNurbsLoop(
        Geom_Plane plane,
        Vec3 origin,
        Vec3 uAxis,
        Vec3 vAxis,
        NurbsSeamLoop nLoop,
        out TopoDS_Wire wire,
        out double signedArea)
    {
        wire = null!;
        signedArea = 0.0;

        try
        {
            int n = nLoop.Edges.Count;
            if (n < 2) return false;

            (double U, double V) Proj(Vec3 p)
            {
                var d = p - origin;
                return (Vec3.Dot(d, uAxis), Vec3.Dot(d, vAxis));
            }

            // Shared corner vertices lying strictly on the analytic plane.
            var verts = new TopoDS_Vertex[n];
            var uvs = new (double U, double V)[n];
            for (int i = 0; i < n; i++)
            {
                var prevEnd = nLoop.Edges[(i - 1 + n) % n].EndPt;
                var curStart = nLoop.Edges[i].StartPt;
                var pAvg = (prevEnd + curStart) * 0.5;
                uvs[i] = Proj(pAvg);
                verts[i] = new BRepBuilderAPI_MakeVertex(plane.Value(uvs[i].U, uvs[i].V)).Vertex();
            }

            var wm = new BRepBuilderAPI_MakeWire();
            for (int i = 0; i < n; i++)
            {
                var de = nLoop.Edges[i];
                var vStart = verts[i];
                var vEnd = verts[(i + 1) % n];

                var c3d = new BRepAdaptor_Curve(de.Edge);
                double t0 = c3d.FirstParameter(), t1 = c3d.LastParameter();
                if (!double.IsFinite(t0) || !double.IsFinite(t1) || Math.Abs(t1 - t0) < 1e-12)
                    return false;

                if (!TryBuildProjectedPlaneEdge(c3d, t0, t1, de.Reversed, plane, origin, uAxis, vAxis, vStart, vEnd, out var newEdge))
                    return false;
                wm.Add(newEdge);
            }

            if (!wm.IsDone()) return false;
            wire = wm.Wire();
            BRepLib.BuildCurves3d(wire, 1e-9);
            signedArea = ComputeWire2dArea(wire, plane);
            return Math.Abs(signedArea) > 1e-12;
        }
        catch
        {
            return false;
        }
    }

    private static bool TryBuildProjectedPlaneEdge(
        BRepAdaptor_Curve c3d,
        double t0,
        double t1,
        bool reversed,
        Geom_Plane plane,
        Vec3 origin,
        Vec3 uAxis,
        Vec3 vAxis,
        TopoDS_Vertex vStart,
        TopoDS_Vertex vEnd,
        out TopoDS_Edge edge)
    {
        edge = null!;
        (double U, double V) Proj(Vec3 p) { var d = p - origin; return (Vec3.Dot(d, uAxis), Vec3.Dot(d, vAxis)); }

        // 1. Exact affine pole projection for 3D B-spline curves (0.000000 mm gap!).
        var uvStart = Proj(Vec3.From(BRep_Tool.Pnt(vStart)));
        var uvEnd = Proj(Vec3.From(BRep_Tool.Pnt(vEnd)));
        if (c3d.GetType() == GeomAbs_CurveType.GeomAbs_BSplineCurve)
        {
            var bs3 = c3d.BSpline();
            var trsf = c3d.Trsf();
            int np = bs3.NbPoles();
            var poles2d = new TColgp_Array1OfPnt2d(1, np);
            for (int k = 1; k <= np; k++)
            {
                var pt = Vec3.From(bs3.Pole(k).Transformed(trsf));
                var uv = Proj(pt);
                poles2d.SetValue(k, new gp_Pnt2d(uv.U, uv.V));
            }

            // Clamp endpoint poles to exact shared corner vertices so MakeEdge never throws
            // PointProjectionFailed on sub-micron sew drift between neighboring NURBS edges.
            var uvFirst = reversed ? uvEnd : uvStart;
            var uvLast = reversed ? uvStart : uvEnd;
            if (!bs3.IsPeriodic()
                && Math.Abs(t0 - bs3.FirstParameter()) < 1e-9
                && Math.Abs(t1 - bs3.LastParameter()) < 1e-9)
            {
                poles2d.SetValue(1, new gp_Pnt2d(uvFirst.U, uvFirst.V));
                poles2d.SetValue(np, new gp_Pnt2d(uvLast.U, uvLast.V));
            }

            int nk = bs3.NbKnots();
            var knots = new TColStd_Array1OfReal(1, nk);
            var mults = new TColStd_Array1OfInteger(1, nk);
            for (int k = 1; k <= nk; k++)
            {
                knots.SetValue(k, bs3.Knot(k));
                mults.SetValue(k, bs3.Multiplicity(k));
            }

            Geom2d_BSplineCurve bs2;
            if (bs3.IsRational())
            {
                var weights = new TColStd_Array1OfReal(1, np);
                for (int k = 1; k <= np; k++) weights.SetValue(k, bs3.Weight(k));
                bs2 = new Geom2d_BSplineCurve(poles2d, weights, knots, mults, bs3.Degree(), bs3.IsPeriodic());
            }
            else
            {
                bs2 = new Geom2d_BSplineCurve(poles2d, knots, mults, bs3.Degree(), bs3.IsPeriodic());
            }

            var trimmed = new Geom2d_TrimmedCurve(bs2, t0, t1);
            var vFirst = reversed ? vEnd : vStart;
            var vLast = reversed ? vStart : vEnd;
            var em = new BRepBuilderAPI_MakeEdge(trimmed, plane, vFirst, vLast, t0, t1);
            if (!em.IsDone()) return false;
            edge = reversed ? TopoDS.Edge(em.Edge().Reversed()) : em.Edge();
            return true;
        }

        // 2. General curve fallback: dense 2D projection + C² B-spline interpolation.
        const int Samples = 15;
        var arr = new TColgp_Array1OfPnt2d(1, Samples);
        arr.SetValue(1, new gp_Pnt2d(uvStart.U, uvStart.V));
        arr.SetValue(Samples, new gp_Pnt2d(uvEnd.U, uvEnd.V));
        for (int s = 1; s < Samples - 1; s++)
        {
            double frac = (double)s / (Samples - 1);
            double t = reversed ? t1 - frac * (t1 - t0) : t0 + frac * (t1 - t0);
            var uv = Proj(Vec3.From(c3d.Value(t)));
            arr.SetValue(s + 1, new gp_Pnt2d(uv.U, uv.V));
        }
        var fitter = new Geom2dAPI_PointsToBSpline(arr, 3, 8, GeomAbs_Shape.GeomAbs_C2, 1e-6);
        if (!fitter.IsDone()) return false;
        var curve2d = fitter.Curve();
        double f0 = curve2d.FirstParameter(), f1 = curve2d.LastParameter();
        var emGen = new BRepBuilderAPI_MakeEdge(new Geom2d_TrimmedCurve(curve2d, f0, f1), plane, vStart, vEnd, f0, f1);
        if (!emGen.IsDone()) return false;
        edge = emGen.Edge();
        return true;
    }

    private static (Vec3[] Points, bool[] Corners) SampleNurbsLoopPoints(NurbsSeamLoop nLoop, int samplesPerEdge)
    {
        var pts = new List<Vec3>(nLoop.Edges.Count * samplesPerEdge);
        var corners = new List<bool>(nLoop.Edges.Count * samplesPerEdge);

        foreach (var de in nLoop.Edges)
        {
            var c3d = new BRepAdaptor_Curve(de.Edge);
            double t0 = c3d.FirstParameter(), t1 = c3d.LastParameter();
            for (int s = 0; s < samplesPerEdge; s++)
            {
                double frac = (double)s / samplesPerEdge;
                double t = de.Reversed ? t1 - frac * (t1 - t0) : t0 + frac * (t1 - t0);
                var p = Vec3.From(c3d.Value(t));
                if (pts.Count == 0 || (p - pts[^1]).Length > 1e-6)
                {
                    pts.Add(p);
                    corners.Add(s == 0);
                }
                else if (s == 0 && corners.Count > 0)
                {
                    corners[^1] = true;
                }
            }
        }

        return (pts.ToArray(), corners.ToArray());
    }

    private static (Vec3[] Points, bool[] Corners) BuildPlainAnalyticBoundaryPoints(Vec3[] snappedVerts, TaggedAnalyticLoop loop)
    {
        int n = loop.Vertices.Length;
        var pts = new Vec3[n];
        var corners = new bool[n];
        for (int i = 0; i < n; i++)
        {
            pts[i] = snappedVerts[loop.Vertices[i]];
            int prevTag = loop.EdgeNeighbor[(i - 1 + n) % n];
            int nextTag = loop.EdgeNeighbor[i];
            corners[i] = prevTag != nextTag;
        }
        return (pts, corners);
    }

    private static (Vec3[] Points, bool[] Corners, bool Spliced) BuildSplicedBoundaryPoints(
        Vec3[] snappedVerts,
        TaggedAnalyticLoop loop,
        Primitive analyticPrim,
        List<NurbsSeamLoop> nurbsLoops,
        double surfaceMatchTol)
    {
        // Collect all candidate NURBS seam edges lying on this analytic surface.
        var candidateEdges = new List<DirectedNurbsEdge>();
        foreach (var nl in nurbsLoops)
        {
            foreach (var de in nl.Edges)
            {
                if (Math.Abs(analyticPrim.DistanceTo(de.StartPt)) <= surfaceMatchTol &&
                    Math.Abs(analyticPrim.DistanceTo(de.EndPt)) <= surfaceMatchTol)
                {
                    candidateEdges.Add(de);
                }
            }
        }

        if (candidateEdges.Count == 0)
        {
            var plain = BuildPlainAnalyticBoundaryPoints(snappedVerts, loop);
            return (plain.Points, plain.Corners, false);
        }

        int n = loop.Vertices.Length;
        // Rotate loop to start on a non-organic edge so contiguous organic runs don't wrap around index 0.
        int startOff = 0;
        for (int i = 0; i < n; i++)
        {
            if (loop.EdgeNeighbor[i] != -1) { startOff = i; break; }
        }

        var outPts = new List<Vec3>(n * 2);
        var outCorners = new List<bool>(n * 2);
        bool anySpliced = false;

        int idx = 0;
        while (idx < n)
        {
            int cur = (startOff + idx) % n;
            int tag = loop.EdgeNeighbor[cur];
            if (tag != -1)
            {
                int prevTag = loop.EdgeNeighbor[(cur - 1 + n) % n];
                outPts.Add(snappedVerts[loop.Vertices[cur]]);
                outCorners.Add(prevTag != tag);
                idx++;
                continue;
            }

            // Contiguous organic run [runStart .. runEnd).
            int runStart = idx;
            while (idx < n && loop.EdgeNeighbor[(startOff + idx) % n] == -1)
                idx++;
            int runEnd = idx;

            var pStart = snappedVerts[loop.Vertices[(startOff + runStart) % n]];
            var pEnd = snappedVerts[loop.Vertices[(startOff + runEnd) % n]];

            if (TryFindNurbsEdgeChainBetween(candidateEdges, pStart, pEnd, surfaceMatchTol * 2.0, out var chain))
            {
                anySpliced = true;
                for (int ci = 0; ci < chain.Count; ci++)
                {
                    var de = chain[ci];
                    var c3d = new BRepAdaptor_Curve(de.Edge);
                    double t0 = c3d.FirstParameter(), t1 = c3d.LastParameter();
                    const int Samples = 8;
                    for (int s = 0; s < Samples; s++)
                    {
                        double frac = (double)s / Samples;
                        double t = de.Reversed ? t1 - frac * (t1 - t0) : t0 + frac * (t1 - t0);
                        var pt = Vec3.From(c3d.Value(t));
                        if (outPts.Count == 0 || (pt - outPts[^1]).Length > 1e-6)
                        {
                            outPts.Add(pt);
                            outCorners.Add(s == 0);
                        }
                    }
                }
            }
            else
            {
                for (int k = runStart; k < runEnd; k++)
                {
                    int ci = (startOff + k) % n;
                    outPts.Add(snappedVerts[loop.Vertices[ci]]);
                    outCorners.Add(true);
                }
            }
        }

        if (outPts.Count < 3)
        {
            var plain = BuildPlainAnalyticBoundaryPoints(snappedVerts, loop);
            return (plain.Points, plain.Corners, false);
        }

        return (outPts.ToArray(), outCorners.ToArray(), anySpliced);
    }

    private static bool TryFindNurbsEdgeChainBetween(
        List<DirectedNurbsEdge> pool,
        Vec3 pStart,
        Vec3 pEnd,
        double snapTol,
        out List<DirectedNurbsEdge> chain)
    {
        chain = new List<DirectedNurbsEdge>();
        if (pool.Count == 0) return false;

        // Greedy shortest-step edge walk from pStart to pEnd across pool edges (both directions allowed).
        var used = new bool[pool.Count];
        var cur = pStart;
        const int MaxSteps = 128;

        for (int step = 0; step < MaxSteps; step++)
        {
            if (step > 0 && (cur - pEnd).Length <= snapTol)
                return true;

            int bestIdx = -1;
            bool bestRev = false;
            double bestDist = step == 0 ? snapTol : Math.Max(1e-2, snapTol * 0.25);

            for (int i = 0; i < pool.Count; i++)
            {
                if (used[i]) continue;
                double d0 = (pool[i].StartPt - cur).Length;
                if (d0 < bestDist) { bestDist = d0; bestIdx = i; bestRev = false; }
                double d1 = (pool[i].EndPt - cur).Length;
                if (d1 < bestDist) { bestDist = d1; bestIdx = i; bestRev = true; }
            }

            if (bestIdx < 0) return false;
            used[bestIdx] = true;
            var e = pool[bestIdx];
            var oriented = bestRev
                ? new DirectedNurbsEdge(e.Edge, e.EndPt, e.StartPt, !e.Reversed)
                : e;
            chain.Add(oriented);
            cur = oriented.EndPt;
        }

        return (cur - pEnd).Length <= snapTol;
    }

    private static bool TryBuildUvWire(
        Geom_Surface surface,
        (double U, double V)[] uvLoop,
        double uvTol,
        bool[] forcedCorners,
        out TopoDS_Wire wire,
        out double area)
    {
        wire = null!;
        area = 0.0;
        try
        {
            var segments = CurveFitter2d.FitLoop(uvLoop, uvTol, cornerDeg: 20, forcedCorners);
            if (segments.Count == 0) return false;

            var verts = new TopoDS_Vertex[segments.Count];
            for (int i = 0; i < segments.Count; i++)
                verts[i] = new BRepBuilderAPI_MakeVertex(surface.Value(segments[i].Start.U, segments[i].Start.V)).Vertex();

            var wm = new BRepBuilderAPI_MakeWire();
            for (int i = 0; i < segments.Count; i++)
            {
                var s = segments[i];
                var bounded = new Geom2d_TrimmedCurve(s.Curve, s.First, s.Last);
                var v1 = verts[i];
                var v2 = verts[(i + 1) % segments.Count];
                var atFirst = s.Curve.Value(s.First);
                double d1 = (atFirst.X() - s.Start.U) * (atFirst.X() - s.Start.U) + (atFirst.Y() - s.Start.V) * (atFirst.Y() - s.Start.V);
                double d2 = (atFirst.X() - s.End.U) * (atFirst.X() - s.End.U) + (atFirst.Y() - s.End.V) * (atFirst.Y() - s.End.V);
                var em = d1 <= d2
                    ? new BRepBuilderAPI_MakeEdge(bounded, surface, v1, v2, s.First, s.Last)
                    : new BRepBuilderAPI_MakeEdge(bounded, surface, v2, v1, s.First, s.Last);
                if (!em.IsDone()) return false;
                wm.Add(em.Edge());
            }

            if (!wm.IsDone()) return false;
            wire = wm.Wire();
            BRepLib.BuildCurves3d(wire, 1e-7);
            area = ComputeWire2dArea(wire, surface);
            return true;
        }
        catch
        {
            return false;
        }
    }

    private static TopoDS_Face? BuildPlanarFaceFromWires(
        Geom_Plane plane,
        Primitive prim,
        List<TopoDS_Wire> wires,
        List<double> wireAreas,
        Vec3 samplePoint,
        Vec3 sampleNormal)
    {
        var order = Enumerable.Range(0, wires.Count).OrderByDescending(i => Math.Abs(wireAreas[i])).ToArray();
        var outer = wireAreas[order[0]] >= 0 ? wires[order[0]] : TopoDS.Wire(wires[order[0]].Reversed());
        var holes = new List<TopoDS_Wire>(order.Length - 1);
        for (int k = 1; k < order.Length; k++)
        {
            int wi = order[k];
            holes.Add(wireAreas[wi] <= 0 ? wires[wi] : TopoDS.Wire(wires[wi].Reversed()));
        }

        TopoDS_Face? face = null;
        if (holes.Count == 0)
        {
            var fm = new BRepBuilderAPI_MakeFace(plane, outer);
            if (!fm.IsDone()) return null;
            face = fm.Face();
        }
        else
        {
            bool bestValid = false;
            foreach (bool flip in new[] { false, true })
            {
                var fm = new BRepBuilderAPI_MakeFace(plane, outer);
                foreach (var h in holes)
                    fm.Add(flip ? TopoDS.Wire(h.Reversed()) : h);
                if (!fm.IsDone()) continue;
                var cand = fm.Face();
                bool valid = new BRepCheck_Analyzer(cand).IsValid();
                if (face is null || (valid && !bestValid) || (valid == bestValid && cand.Area() < face.Area()))
                {
                    face = cand;
                    bestValid = valid;
                }
            }
        }

        if (face is null) return null;
        var ax3 = plane.Position();
        var pn = ax3.Direction();
        var surfNorm = new Vec3(pn.X(), pn.Y(), pn.Z());
        if (Vec3.Dot(surfNorm, sampleNormal) < 0)
            face.Reverse();
        return face;
    }

    private static double ComputeWire2dArea(TopoDS_Wire wire, Geom_Surface surface)
    {
        var pts = new List<gp_Pnt2d>();
        var loc = new TopLoc_Location();
        var wex = new BRepTools_WireExplorer(wire);
        while (wex.More())
        {
            var edge = wex.Current();
            double first = 0, last = 0;
            var pc = BRep_Tool.CurveOnSurface(edge, surface, loc, ref first, ref last);
            if (pc is not null)
            {
                bool rev = edge.Orientation() == TopAbs_Orientation.TopAbs_REVERSED;
                const int Samples = 8;
                for (int k = 0; k < Samples; k++)
                {
                    double frac = (double)k / Samples;
                    double t = rev ? last - frac * (last - first) : first + frac * (last - first);
                    pts.Add(pc.Value(t));
                }
            }
            wex.Next();
        }
        if (pts.Count < 3) return 0.0;
        double area = 0.0;
        for (int i = 0; i < pts.Count; i++)
        {
            var p = pts[i];
            var q = pts[(i + 1) % pts.Count];
            area += p.X() * q.Y() - q.X() * p.Y();
        }
        return area * 0.5;
    }

    internal static (double CornerSnapRadius, double MaxSnapRadius) ComputeSeamSnapRadii(double avgEdgeLen, double diag)
    {
        double d = double.IsFinite(diag) && diag > 0.0 ? diag : 1.0;
        double e = double.IsFinite(avgEdgeLen) && avgEdgeLen > 0.0 ? avgEdgeLen : d * 0.01;
        double minCorner = d < 50.0 ? Math.Clamp(d * 2e-6, 1e-7, 1e-4) : 1e-4;
        double maxCorner = d < 50.0 ? Math.Max(0.015 * d, minCorner * 10.0) : Math.Max(0.015 * d, 2.5);
        double cornerSnap = Math.Clamp(e * 0.40, minCorner, maxCorner);

        double minMax = d < 50.0 ? Math.Clamp(d * 0.005, 1e-6, 0.5) : (d <= 500.0 ? 0.5 : Math.Max(0.5, d * 0.001));
        double maxMax = d < 50.0 ? Math.Max(0.08 * d, minMax * 4.0) : Math.Max(0.08 * d, 12.0);
        double maxSnap = Math.Clamp(e * 3.0, minMax, maxMax);
        return (cornerSnap, maxSnap);
    }

    internal static double ComputeSmoothQueryDistance(double diag)
    {
        double d = double.IsFinite(diag) && diag > 0.0 ? diag : 1.0;
        return Math.Max(0.01 * d, 1e-6);
    }

    internal static double ComputeConnectTolerance(double diag)
    {
        double d = double.IsFinite(diag) && diag > 0.0 ? diag : 1.0;
        if (d < 50.0) return Math.Clamp(d * 2e-4, 1e-5, 1e-2);
        if (d <= 500.0) return 1e-2;
        return Math.Max(1e-2, d * 2e-5);
    }

    internal static double ComputeExtraSewTolerance(double diag, double tol)
    {
        double d = double.IsFinite(diag) && diag > 0.0 ? diag : 1.0;
        double extraFloor = d < 50.0
            ? Math.Clamp(d * 1.2e-3, 5e-5, 0.12)
            : (d <= 500.0 ? 0.12 : Math.Max(0.12, d * 2.4e-4));
        return Math.Max(tol * 4.0, extraFloor);
    }

    internal static List<double> ComputeSewLadderRungs(double diag, double tol)
    {
        double d = double.IsFinite(diag) && diag > 0.0 ? diag : 1.0;
        double baseTight = d < 50.0
            ? Math.Clamp(d * 2e-5, 1e-6, 1e-3)
            : (d <= 500.0 ? 1e-3 : Math.Max(1e-3, d * 2e-6));
        double midCap = d < 50.0
            ? Math.Clamp(d * 1e-4, 5e-6, 5e-3)
            : (d <= 500.0 ? 5e-3 : Math.Max(5e-3, d * 1e-5));
        double rung3Floor = d < 50.0
            ? Math.Clamp(d * 1.5e-4, 1e-5, 0.015)
            : (d <= 500.0 ? 0.015 : Math.Max(0.015, d * 3e-5));
        double maxRungFloor = d < 50.0
            ? Math.Clamp(d * 5e-4, 2e-5, 0.05)
            : (d <= 500.0 ? 0.05 : Math.Max(0.05, d * 1e-4));
        double maxRung = Math.Max(5.0 * tol, maxRungFloor);
        var rungs = new List<double>
        {
            baseTight,
            Math.Max(baseTight * 5.0, Math.Min(2.0 * tol, midCap)),
            Math.Max(2.0 * tol, rung3Floor),
            maxRung
        };
        rungs.Sort();
        return rungs;
    }

    private static HybridAssemblyResult TryUnifiedSewLadder(
        List<TopoDS_Face> allFaces,
        bool expectSolid,
        double tol,
        double diag,
        double totalMeshArea,
        CancellationToken cancellationToken)
    {
        var rungs = ComputeSewLadderRungs(diag, tol);

        HybridAssemblyResult? best = null;
        double prevTol = -1.0;

        foreach (double sewTol in rungs)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (sewTol <= prevTol * 1.15) continue;
            prevTol = sewTol;

            var cand = SewAndFinalizeOnce(allFaces, sewTol, expectSolid, cancellationToken);
            if (cand.IsClosedSolid && cand.IsValid && cand.FreeEdgeCount == 0 &&
                ConversionPipeline.AreaIsSane(cand.SurfaceAreaMm2, totalMeshArea))
            {
                return cand;
            }

            if (best is null || IsBetterAssembly(cand, best, totalMeshArea))
                best = cand;
        }

        return best!;
    }

    private static bool IsBetterAssembly(HybridAssemblyResult cand, HybridAssemblyResult best, double meshArea)
    {
        bool candSane = ConversionPipeline.AreaIsSane(cand.SurfaceAreaMm2, meshArea);
        bool bestSane = ConversionPipeline.AreaIsSane(best.SurfaceAreaMm2, meshArea);
        if (candSane != bestSane) return candSane;

        bool candSolidOk = cand.IsClosedSolid && cand.IsValid && cand.FreeEdgeCount == 0;
        bool bestSolidOk = best.IsClosedSolid && best.IsValid && best.FreeEdgeCount == 0;
        if (candSolidOk != bestSolidOk) return candSolidOk;

        if (cand.FreeEdgeCount != best.FreeEdgeCount)
            return cand.FreeEdgeCount < best.FreeEdgeCount;
        if (cand.IsValid != best.IsValid)
            return cand.IsValid;
        return cand.IsClosedSolid && !best.IsClosedSolid;
    }

    private static (TopoDS_Shape Shape, int FreeEdges) RunSewing(
        List<TopoDS_Face> faces, double sewTol, CancellationToken cancellationToken)
    {
        using var sewer = new BRepBuilderAPI_Sewing(sewTol);
        sewer.SetNonManifoldMode(false);
        foreach (var f in faces) sewer.Add(f);
        if (cancellationToken.CanBeCanceled)
        {
            using var prog = new OcctProgressBridge(cancellationToken);
            using var range = prog.Start();
            sewer.Perform(range);
            cancellationToken.ThrowIfCancellationRequested();
        }
        else
        {
            sewer.Perform();
        }

        var sewed = sewer.SewedShape();
        BRepLib.BuildCurves3d(sewed, 1e-7);
        int free = CountRealFreeEdges(sewed);
        GC.KeepAlive(sewer);
        return (sewed, free);
    }

    internal static HybridAssemblyResult SewAndFinalizeOnce(
        List<TopoDS_Face> faces,
        double sewTol,
        bool expectSolid,
        CancellationToken cancellationToken)
    {
        var (sewed, freeEdges) = RunSewing(faces, sewTol, cancellationToken);

        TopoDS_Shape finalShape;
        int solidCount = 0;
        bool isClosedSolid = false;
        double volume = 0.0;

        if (expectSolid && freeEdges == 0)
        {
            int sewedFaceCount = FreeformBrepAssembler.CountShapes(sewed, TopAbs_ShapeEnum.TopAbs_FACE);
            int solidFaceCount = 0;
            bool allShellsConverted = true;
            var solids = new List<TopoDS_Solid>();
            using (var shEx = new TopExp_Explorer(sewed, TopAbs_ShapeEnum.TopAbs_SHELL))
            {
                while (shEx.More())
                {
                    var sh = TopoDS.Shell(shEx.Current());
                    sh.Closed(true);
                    var ms = new BRepBuilderAPI_MakeSolid(sh);
                    if (ms.IsDone())
                    {
                        var sol = ms.Solid();
                        var vp = new GProp_GProps();
                        BRepGProp.VolumeProperties(sol, vp, true);
                        if (vp.Mass() < 0) sol = TopoDS.Solid(sol.Reversed());
                        solidFaceCount += FreeformBrepAssembler.CountShapes(sol, TopAbs_ShapeEnum.TopAbs_FACE);
                        solids.Add(sol);
                    }
                    else
                    {
                        allShellsConverted = false;
                    }
                    shEx.Next();
                }
            }

            TopoDS_Shape? candidate = null;
            if (allShellsConverted && solids.Count > 0 && solidFaceCount == sewedFaceCount)
            {
                if (solids.Count == 1)
                {
                    candidate = solids[0];
                }
                else
                {
                    var bld = new BRep_Builder();
                    var comp = new TopoDS_Compound();
                    bld.MakeCompound(comp);
                    foreach (var s in solids) bld.Add(comp, s);
                    candidate = comp;
                }
            }

            if (candidate is not null && SolidBuilder.IsClosedManifoldSolid(candidate))
            {
                finalShape = candidate;
                solidCount = solids.Count;
                isClosedSolid = true;
            }
            else
            {
                finalShape = WrapInCompound(sewed);
            }
        }
        else
        {
            finalShape = WrapInCompound(sewed);
        }

        bool isValid = new BRepCheck_Analyzer(finalShape).IsValid();
        if (isClosedSolid && !isValid)
        {
            var healed = TryHealSolidShape(finalShape);
            if (healed is not null &&
                new BRepCheck_Analyzer(healed).IsValid() &&
                SolidBuilder.IsClosedManifoldSolid(healed))
            {
                finalShape = healed;
                isValid = true;
                freeEdges = CountRealFreeEdges(finalShape);
                solidCount = FreeformBrepAssembler.CountShapes(finalShape, TopAbs_ShapeEnum.TopAbs_SOLID);
                isClosedSolid = solidCount > 0 && freeEdges == 0 && SolidBuilder.IsClosedManifoldSolid(finalShape);
            }
        }

        if (isClosedSolid)
        {
            var vp = new GProp_GProps();
            BRepGProp.VolumeProperties(finalShape, vp);
            volume = Math.Abs(vp.Mass());
        }

        var sp = new GProp_GProps();
        BRepGProp.SurfaceProperties(finalShape, sp, 1e-6);
        double area = sp.Mass();
        int faceCount = FreeformBrepAssembler.CountShapes(finalShape, TopAbs_ShapeEnum.TopAbs_FACE);
        int edgeCount = FreeformBrepAssembler.CountUniqueEdges(finalShape);

        return new HybridAssemblyResult(
            finalShape, isClosedSolid, isValid, solidCount, faceCount, edgeCount, freeEdges, volume, area);
    }

    private static HybridAssemblyResult? TrySafeUnifyHybridSolid(
        HybridAssemblyResult current, CancellationToken cancellationToken)
    {
        try
        {
            cancellationToken.ThrowIfCancellationRequested();
            BRepLib.BuildCurves3d(current.Shape);
            var unifier = new ShapeUpgrade_UnifySameDomain(current.Shape, true, true, false);
            unifier.Build();
            var cand = unifier.Shape();
            if (cand is null || cand.IsNull()) return null;
            if (!new BRepCheck_Analyzer(cand).IsValid() || !SolidBuilder.IsClosedManifoldSolid(cand))
                return null;

            var vp = new GProp_GProps();
            BRepGProp.VolumeProperties(cand, vp);
            double vol = Math.Abs(vp.Mass());
            if (current.VolumeMm3 > 1e-6 && Math.Abs(vol - current.VolumeMm3) > 0.02 * current.VolumeMm3)
                return null;

            var sp = new GProp_GProps();
            BRepGProp.SurfaceProperties(cand, sp, 1e-6);
            int faces = FreeformBrepAssembler.CountShapes(cand, TopAbs_ShapeEnum.TopAbs_FACE);
            int edges = FreeformBrepAssembler.CountUniqueEdges(cand);

            return current with
            {
                Shape = cand,
                VolumeMm3 = vol,
                SurfaceAreaMm2 = sp.Mass(),
                FaceCount = faces,
                EdgeCount = edges
            };
        }
        catch
        {
            return null;
        }
    }

    private static TopoDS_Shape? TryHealSolidShape(TopoDS_Shape shape)
    {
        try
        {
            var repaired = new List<TopoDS_Shape>();
            using (var shEx = new TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_SHELL))
            {
                while (shEx.More())
                {
                    var fixer = new ShapeFix_Shell(TopoDS.Shell(shEx.Current()));
                    fixer.FixFaceMode() = 1;
                    fixer.FixOrientationMode() = 1;
                    fixer.Perform();

                    var fixedShape = fixer.Shape();
                    int fixedTotalFaces = FreeformBrepAssembler.CountShapes(fixedShape, TopAbs_ShapeEnum.TopAbs_FACE);
                    int fixedShellFaces = 0;

                    using (var inner = new TopExp_Explorer(fixedShape, TopAbs_ShapeEnum.TopAbs_SHELL))
                    {
                        while (inner.More())
                        {
                            var sh = TopoDS.Shell(inner.Current());
                            sh.Closed(true);
                            var ms = new BRepBuilderAPI_MakeSolid(sh);
                            if (!ms.IsDone()) return null;
                            var sol = ms.Solid();
                            var vp = new GProp_GProps();
                            BRepGProp.VolumeProperties(sol, vp, true);
                            if (vp.Mass() < 0) sol = TopoDS.Solid(sol.Reversed());
                            fixedShellFaces += FreeformBrepAssembler.CountShapes(sol, TopAbs_ShapeEnum.TopAbs_FACE);
                            repaired.Add(sol);
                            inner.Next();
                        }
                    }

                    if (fixedShellFaces != fixedTotalFaces) return null;
                    shEx.Next();
                }
            }

            if (repaired.Count == 0) return null;

            TopoDS_Shape candidate;
            if (repaired.Count == 1)
            {
                candidate = repaired[0];
            }
            else
            {
                var bld = new BRep_Builder();
                var comp = new TopoDS_Compound();
                bld.MakeCompound(comp);
                foreach (var r in repaired) bld.Add(comp, r);
                candidate = comp;
            }

            if (CountRealFreeEdges(candidate) != 0 || !SolidBuilder.IsClosedManifoldSolid(candidate))
                return null;

            return candidate;
        }
        catch
        {
            return null;
        }
    }

    private static int CountRealFreeEdges(TopoDS_Shape shape)
    {
        var map = new TopTools_IndexedDataMapOfShapeListOfShape();
        TopExp.MapShapesAndAncestors(shape, TopAbs_ShapeEnum.TopAbs_EDGE, TopAbs_ShapeEnum.TopAbs_FACE, map);
        int free = 0;
        for (int i = 1; i <= map.Extent(); i++)
        {
            var ancestors = map.FindFromIndex(i);
            if (ancestors.Extent() != 1) continue;
            var edge = TopoDS.Edge(map.FindKey(i));
            if (BRep_Tool.Degenerated(edge)) continue;
            var face = TopoDS.Face(ancestors.First());
            if (BRep_Tool.IsClosed(edge, face)) continue;
            free++;
        }
        return free;
    }

    private static TopoDS_Compound WrapInCompound(TopoDS_Shape shape)
    {
        var bld = new BRep_Builder();
        var comp = new TopoDS_Compound();
        bld.MakeCompound(comp);
        bld.Add(comp, shape);
        return comp;
    }

    // =========================================================================
    // Final Surface Classification & Inspection
    // =========================================================================

    internal static (List<FaceRecord> Records, Summary Summary, int AnalyticCount, int NurbsCount, int FacetedCount)
        InspectFinalFaces(TopoDS_Shape shape, int inputTriangleCount, double reconCoverage, double tol)
    {
        var records = new List<FaceRecord>();
        int planes = 0, cylinders = 0, cones = 0, toruses = 0, spheres = 0, nurbs = 0, faceted = 0;

        using var fex = new TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_FACE);
        int id = 0;
        while (fex.More())
        {
            var face = TopoDS.Face(fex.Current());
            double area = 0.0;
            double[] center = [0, 0, 0];
            double[] normal = [0, 0, 1];
            string category = "nurbs";
            var surfaceDict = new Dictionary<string, object?>();

            try
            {
                var sp = new GProp_GProps();
                BRepGProp.SurfaceProperties(face, sp, 1e-4);
                area = Math.Max(0.0, sp.Mass());

                var adapt = new BRepAdaptor_Surface(face, true);
                var st = adapt.GetType();
                switch (st)
                {
                    case GeomAbs_SurfaceType.GeomAbs_Plane:
                        category = "plane";
                        var pl = adapt.Plane();
                        var pLoc = pl.Location();
                        var pDir = pl.Axis().Direction();
                        surfaceDict["kind"] = "plane";
                        surfaceDict["point"] = new[] { pLoc.X(), pLoc.Y(), pLoc.Z() };
                        surfaceDict["normal"] = new[] { pDir.X(), pDir.Y(), pDir.Z() };
                        break;

                    case GeomAbs_SurfaceType.GeomAbs_Cylinder:
                        category = "cylinder";
                        var cyl = adapt.Cylinder();
                        var cLoc = cyl.Location();
                        var cDir = cyl.Axis().Direction();
                        surfaceDict["kind"] = "cylinder";
                        surfaceDict["point"] = new[] { cLoc.X(), cLoc.Y(), cLoc.Z() };
                        surfaceDict["axis"] = new[] { cDir.X(), cDir.Y(), cDir.Z() };
                        surfaceDict["radius"] = cyl.Radius();
                        break;

                    case GeomAbs_SurfaceType.GeomAbs_Cone:
                        category = "cone";
                        var cone = adapt.Cone();
                        var kApex = cone.Apex();
                        var kDir = cone.Axis().Direction();
                        surfaceDict["kind"] = "cone";
                        surfaceDict["apex"] = new[] { kApex.X(), kApex.Y(), kApex.Z() };
                        surfaceDict["axis"] = new[] { kDir.X(), kDir.Y(), kDir.Z() };
                        surfaceDict["half_angle_degrees"] = cone.SemiAngle() * 180.0 / Math.PI;
                        break;

                    case GeomAbs_SurfaceType.GeomAbs_Torus:
                        category = "torus";
                        var tor = adapt.Torus();
                        var tLoc = tor.Location();
                        var tDir = tor.Axis().Direction();
                        surfaceDict["kind"] = "torus";
                        surfaceDict["point"] = new[] { tLoc.X(), tLoc.Y(), tLoc.Z() };
                        surfaceDict["axis"] = new[] { tDir.X(), tDir.Y(), tDir.Z() };
                        surfaceDict["major_radius"] = tor.MajorRadius();
                        surfaceDict["minor_radius"] = tor.MinorRadius();
                        break;

                    case GeomAbs_SurfaceType.GeomAbs_Sphere:
                        category = "sphere";
                        var sph = adapt.Sphere();
                        var sLoc = sph.Location();
                        surfaceDict["kind"] = "sphere";
                        surfaceDict["center"] = new[] { sLoc.X(), sLoc.Y(), sLoc.Z() };
                        surfaceDict["radius"] = sph.Radius();
                        break;

                    case GeomAbs_SurfaceType.GeomAbs_BSplineSurface:
                    case GeomAbs_SurfaceType.GeomAbs_BezierSurface:
                        category = "nurbs";
                        surfaceDict["kind"] = "nurbs";
                        break;

                    default:
                        category = "faceted";
                        surfaceDict["kind"] = "faceted";
                        break;
                }

                double uMid = 0.5 * (adapt.FirstUParameter() + adapt.LastUParameter());
                double vMid = 0.5 * (adapt.FirstVParameter() + adapt.LastVParameter());
                var p = adapt.Value(uMid, vMid);
                center = [p.X(), p.Y(), p.Z()];
                var d1p = new gp_Pnt();
                var du = new gp_Vec();
                var dv = new gp_Vec();
                adapt.D1(uMid, vMid, ref d1p, ref du, ref dv);
                var n = Vec3.Cross(new Vec3(du.X(), du.Y(), du.Z()), new Vec3(dv.X(), dv.Y(), dv.Z()));
                if (n.Length > 1e-12)
                {
                    n = n.Normalized();
                    if (face.Orientation() == TopAbs_Orientation.TopAbs_REVERSED) n = -n;
                    normal = [n.X, n.Y, n.Z];
                }
            }
            catch
            {
                surfaceDict["kind"] = category;
            }

            switch (category)
            {
                case "plane": planes++; break;
                case "cylinder": cylinders++; break;
                case "cone": cones++; break;
                case "torus": toruses++; break;
                case "sphere": spheres++; break;
                case "nurbs": nurbs++; break;
                default: faceted++; break;
            }

            records.Add(new FaceRecord
            {
                Id = id++,
                Category = category,
                Area = area,
                Center = center,
                Normal = normal,
                SourceTriangles = 0,
                Surface = surfaceDict
            });
            fex.Next();
        }

        int edgeCount = FreeformBrepAssembler.CountUniqueEdges(shape);
        int analyticTotal = planes + cylinders + cones + toruses + spheres;
        var summary = new Summary
        {
            Faces = records.Count,
            Triangles = inputTriangleCount,
            Planes = planes,
            Cylinders = cylinders,
            Cones = cones,
            Toruses = toruses,
            Spheres = spheres,
            Nurbs = nurbs,
            FacetedTriangles = faceted,
            ReconCoverage = reconCoverage,
            RegionFallbacks = 0,
            Edges = edgeCount,
            UsableFaceShare = 1.0
        };

        return (records, summary, analyticTotal, nurbs, faceted);
    }

    // =========================================================================
    // Pure Geometry & Mesh Utility Helpers
    // =========================================================================

    private static HybridSurfacingOutput MakeDelegation(
        HybridDelegation delegation,
        string reason,
        MeshData workMesh,
        MeshDnaProfile profile,
        ScanAwarePreprocessResult prep,
        List<ClassifiedRegion> regions,
        double tol,
        List<string> warnings)
    {
        return new HybridSurfacingOutput(
            Delegation: delegation,
            DelegationReason: reason,
            Shape: null,
            WorkingMesh: workMesh,
            Profile: profile,
            Preprocess: prep,
            Regions: regions,
            EffectiveToleranceMm: tol,
            IsClosedSolid: false,
            IsValid: false,
            SolidCount: 0,
            FaceCount: 0,
            EdgeCount: 0,
            FreeEdgeCount: 0,
            VolumeMm3: 0.0,
            SurfaceAreaMm2: 0.0,
            AnalyticFaceCount: 0,
            NurbsFaceCount: 0,
            FacetedTriangles: 0,
            BlendStripsBridged: 0,
            ReconCoverage: 0.0,
            UsableFaceShare: 0.0,
            FaceRecords: new List<FaceRecord>(),
            Summary: new Summary(),
            Warnings: warnings);
    }

    private static Vec3 ProjectPointOntoPrimitive(Primitive prim, Vec3 pt)
    {
        switch (prim)
        {
            case PlanePrimitive p:
                return pt - p.Normal * Vec3.Dot(pt - p.Point, p.Normal);

            case CylinderPrimitive c:
            {
                var d = pt - c.PointOnAxis;
                double z = Vec3.Dot(d, c.Axis);
                var radial = d - c.Axis * z;
                double rLen = radial.Length;
                return rLen > 1e-12 ? c.PointOnAxis + c.Axis * z + radial * (c.Radius / rLen) : pt;
            }

            case SpherePrimitive s:
            {
                var d = pt - s.Center;
                double len = d.Length;
                return len > 1e-12 ? s.Center + d * (s.Radius / len) : pt;
            }

            case ConePrimitive k:
            {
                var d = pt - k.Apex;
                double z = Vec3.Dot(d, k.Axis);
                var radial = d - k.Axis * z;
                double rho = radial.Length;
                if (rho <= 1e-12) return k.Apex;
                var er = radial / rho;
                double signZ = z >= 0.0 ? 1.0 : -1.0;
                var eg = k.Axis * (signZ * Math.Cos(k.HalfAngle)) + er * Math.Sin(k.HalfAngle);
                double s = Math.Max(0.0, Vec3.Dot(d, eg));
                return k.Apex + eg * s;
            }

            case TorusPrimitive t:
            {
                var d = pt - t.PointOnAxis;
                double z = Vec3.Dot(d, t.Axis);
                var radial = d - t.Axis * z;
                double rho = radial.Length;
                var er = rho > 1e-12 ? radial / rho : Fitters.Basis(t.Axis).E1;
                var centerCircle = t.PointOnAxis + er * t.MajorRadius;
                var tubeVec = pt - centerCircle;
                double tLen = tubeVec.Length;
                return tLen > 1e-12 ? centerCircle + tubeVec * (t.MinorRadius / tLen) : pt;
            }

            default:
                return pt;
        }
    }

    private static Vec3 ProjectPointOntoIntersection(Primitive[] prims, Vec3 pt)
    {
        var cur = pt;
        for (int iter = 0; iter < 12; iter++)
        {
            for (int i = 0; i < prims.Length; i++)
                cur = ProjectPointOntoPrimitive(prims[i], cur);
        }
        return cur.IsFinite ? cur : pt;
    }

    private static List<int[]> SplitConnectedTriangleZones(MeshTopology topo, List<int> triangles)
    {
        var inSet = new HashSet<int>(triangles);
        var visited = new HashSet<int>(triangles.Count);
        var zones = new List<int[]>();
        var q = new Queue<int>();

        foreach (int seed in triangles)
        {
            if (!visited.Add(seed)) continue;
            var comp = new List<int>();
            q.Enqueue(seed);
            while (q.Count > 0)
            {
                int t = q.Dequeue();
                comp.Add(t);
                for (int e = 0; e < 3; e++)
                {
                    int nb = topo.Neighbor[t * 3 + e];
                    if (nb >= 0 && inSet.Contains(nb) && visited.Add(nb))
                        q.Enqueue(nb);
                }
            }
            comp.Sort();
            zones.Add(comp.ToArray());
        }

        zones.Sort((a, b) => b.Length.CompareTo(a.Length));
        return zones;
    }

    private static (MeshData SubMesh, int[] LocalToGlobal) ExtractSubMesh(MeshData mesh, int[] tris)
    {
        var globalToLocal = new Dictionary<int, int>(tris.Length);
        var verts = new List<Vec3>(tris.Length);
        var localToGlobal = new List<int>(tris.Length);
        var idx = new int[tris.Length * 3];

        int Map(int gv)
        {
            if (!globalToLocal.TryGetValue(gv, out int lv))
            {
                lv = verts.Count;
                globalToLocal[gv] = lv;
                verts.Add(mesh.Vertices[gv]);
                localToGlobal.Add(gv);
            }
            return lv;
        }

        for (int i = 0; i < tris.Length; i++)
        {
            int b = tris[i] * 3;
            idx[i * 3] = Map(mesh.Indices[b]);
            idx[i * 3 + 1] = Map(mesh.Indices[b + 1]);
            idx[i * 3 + 2] = Map(mesh.Indices[b + 2]);
        }

        return (new MeshData { Vertices = verts.ToArray(), Indices = idx }, localToGlobal.ToArray());
    }

    private static int CountQuadBoundaryLoops(QuadMesh qm)
    {
        var next = new Dictionary<int, List<int>>();
        for (int qi = 0; qi < qm.Quads.Length; qi++)
        {
            var q = qm.Quads[qi];
            for (int e = 0; e < 4; e++)
            {
                if (qm.TryGetTwin(qi, e, out _, out _)) continue;
                int a = q[e], b = q[(e + 1) & 3];
                if (!next.TryGetValue(a, out var list))
                    next[a] = list = new List<int>(1);
                list.Add(b);
            }
        }

        var used = new HashSet<(int, int)>();
        int count = 0;
        foreach (int start in next.Keys)
        {
            foreach (int first in next[start])
            {
                if (used.Contains((start, first))) continue;
                used.Add((start, first));
                int cur = first;
                int guard = 0;
                while (cur != start && guard++ < next.Count + 4)
                {
                    if (!next.TryGetValue(cur, out var outs)) break;
                    int nxt = -1;
                    foreach (int c in outs)
                        if (!used.Contains((cur, c))) { nxt = c; break; }
                    if (nxt < 0) break;
                    used.Add((cur, nxt));
                    cur = nxt;
                }
                count++;
            }
        }
        return count;
    }

    private static QuadMesh SubdivideCatmullClark(QuadMesh input, HashSet<(int, int)>? creases)
    {
        int nvOld = input.Vertices.Length;
        int nqOld = input.Quads.Length;
        var outVerts = new List<Vec3>(nvOld + nqOld * 3);

        var faceCenters = new Vec3[nqOld];
        for (int qi = 0; qi < nqOld; qi++)
        {
            var q = input.Quads[qi];
            faceCenters[qi] = (input.Vertices[q[0]] + input.Vertices[q[1]] + input.Vertices[q[2]] + input.Vertices[q[3]]) * 0.25;
        }

        var edgeQuads = new Dictionary<(int, int), (int Q0, int Q1)>(nqOld * 2);
        for (int qi = 0; qi < nqOld; qi++)
        {
            var q = input.Quads[qi];
            for (int e = 0; e < 4; e++)
            {
                var k = QuadMesh.EdgeKey(q[e], q[(e + 1) & 3]);
                if (!edgeQuads.TryGetValue(k, out var pair))
                    edgeQuads[k] = (qi, -1);
                else if (pair.Q1 < 0)
                    edgeQuads[k] = (pair.Q0, qi);
            }
        }

        var creaseSet = creases ?? [];
        for (int v = 0; v < nvOld; v++)
        {
            var p = input.Vertices[v];
            if (!input.VertexUsed[v] || input.IsBoundaryVertex[v])
            {
                outVerts.Add(p);
                continue;
            }

            var ringP = input.RingP[v];
            var ringQ = input.RingQuads[v];
            int kVal = ringP.Length;
            if (kVal < 3 || ringQ.Length != kVal)
            {
                outVerts.Add(p);
                continue;
            }

            int creaseCnt = 0;
            int c0 = -1, c1 = -1;
            for (int i = 0; i < kVal; i++)
            {
                if (creaseSet.Contains(QuadMesh.EdgeKey(v, ringP[i])))
                {
                    if (creaseCnt == 0) c0 = ringP[i];
                    else if (creaseCnt == 1) c1 = ringP[i];
                    creaseCnt++;
                }
            }

            if (creaseCnt >= 3)
            {
                outVerts.Add(p);
            }
            else if (creaseCnt == 2)
            {
                var d1 = (input.Vertices[c0] - p).Normalized();
                var d2 = (input.Vertices[c1] - p).Normalized();
                outVerts.Add(Vec3.Dot(d1, d2) < -0.707
                    ? (input.Vertices[c0] + p * 6.0 + input.Vertices[c1]) * 0.125
                    : p);
            }
            else
            {
                var fAvg = Vec3.Zero;
                for (int i = 0; i < kVal; i++) fAvg += faceCenters[ringQ[i]];
                fAvg /= kVal;

                var rAvg = Vec3.Zero;
                for (int i = 0; i < kVal; i++) rAvg += (p + input.Vertices[ringP[i]]) * 0.5;
                rAvg /= kVal;

                outVerts.Add((fAvg + rAvg * 2.0 + p * (kVal - 3)) / kVal);
            }
        }

        var edgeMid = new Dictionary<(int, int), int>(nqOld * 2);
        var outQuads = new List<int[]>(nqOld * 4);

        for (int qi = 0; qi < nqOld; qi++)
        {
            var q = input.Quads[qi];
            int fIdx = outVerts.Count;
            outVerts.Add(faceCenters[qi]);

            var eIdx = new int[4];
            for (int i = 0; i < 4; i++)
            {
                int a = q[i], b = q[(i + 1) & 3];
                var key = QuadMesh.EdgeKey(a, b);
                if (!edgeMid.TryGetValue(key, out int m))
                {
                    m = outVerts.Count;
                    var mid = (input.Vertices[a] + input.Vertices[b]) * 0.5;
                    if (!creaseSet.Contains(key) && edgeQuads.TryGetValue(key, out var eq) && eq.Q1 >= 0)
                        outVerts.Add((mid * 2.0 + faceCenters[eq.Q0] + faceCenters[eq.Q1]) * 0.25);
                    else
                        outVerts.Add(mid);
                    edgeMid[key] = m;
                }
                eIdx[i] = m;
            }

            for (int i = 0; i < 4; i++)
            {
                int prevMid = eIdx[(i + 3) & 3];
                outQuads.Add([q[i], eIdx[i], fIdx, prevMid]);
            }
        }

        return new QuadMesh(outVerts.ToArray(), outQuads.ToArray());
    }
}
