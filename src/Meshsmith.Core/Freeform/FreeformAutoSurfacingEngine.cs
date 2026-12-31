using Meshsmith.Core.Brep;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using OCC.Core.BOPAlgo;
using OCC.Core.BRepBuilderAPI;
using OCC.Core.TopoDS;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// End-to-end offline Freeform / 3D-Scan Auto-Surfacing engine:
/// ScanCleaner -> Connected-Component Split -> ThinWallDetector -> Deterministic Quad Remesh ->
/// Catmull-Clark Shrinkwrap -> Optional CageSolidifier -> PatchPacker -> Packed Bicubic NURBS
/// (+ Interior Pole Refit) -> B-Rep Sewing -> STEP/IGES Export + Round-Trip Verification + Two-Way Deviation.
/// </summary>
public sealed class FreeformAutoSurfacingEngine
{
    private readonly IQuadRemesher _remesher;

    public FreeformAutoSurfacingEngine(IQuadRemesher? remesher = null)
    {
        _remesher = remesher ?? new InstantMeshesRemesher();
    }

    private sealed record ComponentSurfacingOutput(
        List<TopoDS_Face> Faces,
        int QuadCount,
        int FailedFaces,
        int InternalKnotsRemoved,
        int PatchesRefitted,
        bool ThinWallDetected,
        double? AppliedThicknessMm,
        bool SyntheticInnerWall,
        bool ExpectSolid);

    public FreeformResult Convert(
        MeshData weldedMesh,
        string outputPath,
        FreeformOptions? options = null,
        IProgress<(string Stage, double Fraction)>? progress = null,
        CancellationToken cancellationToken = default,
        string? secondaryIgesPath = null,
        bool repairMesh = true,
        bool verifyArtifacts = true,
        int verifyFaceLimit = 4000,
        string? previewPath = null,
        Action<TopoDS_Shape, ScanCleanReport>? onShapeReady = null)
    {
        options ??= new FreeformOptions();
        cancellationToken.ThrowIfCancellationRequested();

        // 1. Clean raw scan (drop floating islands, resolve non-manifold, fill small pinholes, bilateral denoise)
        progress?.Report(("cleaning", 0.0));
        MeshData cleaned;
        ScanCleanReport cleanReport;
        if (repairMesh)
        {
            var cleanOpts = new ScanCleanOptions(
                MinComponentAreaRatio: options.MinComponentAreaRatio,
                MaxHolePerimeterMm: options.MaxHolePerimeterMm,
                DenoiseIterations: options.DenoiseIterations,
                CreaseAngleDeg: options.CreaseAngleDeg,
                AutoAlign: options.AutoAlign,
                PreserveMountingHoles: options.PreserveMountingHoles,
                Alignment: options.ResolvedAlignment,
                DatumNormalOverride: options.DatumNormalOverride,
                LockedHoleCenters: options.LockedHoleCenters);

            (cleaned, cleanReport) = ScanCleaner.Clean(weldedMesh, cleanOpts, cancellationToken);
        }
        else if (options.ResolvedAlignment != AlignmentMode.None && weldedMesh.TriangleCount > 0)
        {
            var (alignedMesh, alignRes) = DatumAligner.Align(
                weldedMesh, options.ResolvedAlignment, cancellationToken,
                datumNormalOverride: options.DatumNormalOverride);
            cleaned = alignedMesh;
            bool isAligned = alignRes.AppliedMode != AlignmentMode.None;
            cleanReport = new ScanCleanReport(
                weldedMesh.TriangleCount, cleaned.TriangleCount,
                0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0,
                isAligned,
                isAligned ? alignRes.Matrix4x4 : null,
                MountingHolesPreserved: 0,
                AlignmentDescription: isAligned ? alignRes.Description : null);
        }
        else
        {
            cleaned = weldedMesh;
            cleanReport = new ScanCleanReport(
                weldedMesh.TriangleCount, weldedMesh.TriangleCount,
                0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, false, null);
        }
        if (cleaned.TriangleCount == 0)
            throw new InvalidOperationException("Scan cleanup left zero triangles.");

        double origArea = TotalArea(cleaned);
        progress?.Report(("cleaning", 1.0));
        cancellationToken.ThrowIfCancellationRequested();

        var fullIndex = new SpatialSurfaceIndex(cleaned, maxDimCells: 96);
        var components = ExtractConnectedComponents(cleaned);

        List<TopoDS_Face> allFaces;
        int totalQuads;
        int totalFailedFaces;
        int totalKnotsRemoved;
        int totalPatchesRefitted;
        bool thinWallDetected;
        double? appliedThickness;
        bool syntheticInnerWall;
        bool expectSolid;

        if (components.Count <= 1)
        {
            // Single-body fast path: identical calls and indexes as the proven S13/MR2 pipeline.
            var single = SurfaceComponent(
                cleaned,
                fullIndex,
                options,
                options.ResolvedTargetQuads,
                progress,
                cancellationToken);

            allFaces = single.Faces;
            totalQuads = single.QuadCount;
            totalFailedFaces = single.FailedFaces;
            totalKnotsRemoved = single.InternalKnotsRemoved;
            totalPatchesRefitted = single.PatchesRefitted;
            thinWallDetected = single.ThinWallDetected;
            appliedThickness = single.AppliedThicknessMm;
            syntheticInnerWall = single.SyntheticInnerWall;
            expectSolid = single.ExpectSolid;
        }
        else
        {
            // Multi-body path: surface each disconnected body with area-proportional quad budget
            // so separate components are never discarded by single-component remesh sanitizing.
            allFaces = new List<TopoDS_Face>();
            totalQuads = 0;
            totalFailedFaces = 0;
            totalKnotsRemoved = 0;
            totalPatchesRefitted = 0;
            thinWallDetected = false;
            appliedThickness = null;
            syntheticInnerWall = false;
            expectSolid = true;

            int totalBudget = options.ResolvedTargetQuads;
            for (int ci = 0; ci < components.Count; ci++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var (compMesh, compArea) = components[ci];
                int compTargetQuads = Math.Max(64, (int)Math.Round(totalBudget * (compArea / Math.Max(origArea, 1e-9))));
                var compIndex = new SpatialSurfaceIndex(compMesh, maxDimCells: 64);

                int idx = ci;
                int count = components.Count;
                IProgress<(string Stage, double Fraction)>? compProgress = progress is null
                    ? null
                    : new ComponentProgressForwarder(progress, idx, count);

                var compOut = SurfaceComponent(
                    compMesh,
                    compIndex,
                    options,
                    compTargetQuads,
                    compProgress,
                    cancellationToken);

                allFaces.AddRange(compOut.Faces);
                totalQuads += compOut.QuadCount;
                totalFailedFaces += compOut.FailedFaces;
                totalKnotsRemoved += compOut.InternalKnotsRemoved;
                totalPatchesRefitted += compOut.PatchesRefitted;
                thinWallDetected |= compOut.ThinWallDetected;
                appliedThickness ??= compOut.AppliedThicknessMm;
                syntheticInnerWall |= compOut.SyntheticInnerWall;
                expectSolid &= compOut.ExpectSolid;
            }
        }

        // 8. Sew into valid B-Rep (single or compound multi-solid / surface model), export STEP/IGES,
        // round-trip verify, measure two-way deviation, and write worker preview inside NativeLoader.OcctGate.
        progress?.Report(("exporting", 0.0));
        FreeformBrepAssembler.AssemblyOutput assembled;
        lock (NativeLoader.OcctGate)
        {
            assembled = FreeformBrepAssembler.AssembleExportAndVerify(
                allFaces,
                expectSolid: expectSolid,
                outputPath: outputPath,
                referenceMesh: cleaned,
                referenceIndex: fullIndex,
                measureOnlyAgainstReferenceMesh: !syntheticInnerWall,
                secondaryIgesPath: secondaryIgesPath,
                cancellationToken: cancellationToken,
                verifyArtifacts: verifyArtifacts,
                verifyFaceLimit: verifyFaceLimit,
                stepSchema: options.StepSchema);
        }

        try
        {
            if (!string.IsNullOrWhiteSpace(previewPath))
            {
                try
                {
                    lock (NativeLoader.OcctGate)
                    {
                        Meshsmith.Core.Export.PreviewMeshWriter.WriteFromShape(assembled.Shape, previewPath, cleaned.Diagonal, cancellationToken);
                    }
                }
                catch (Exception ex) when (ex is not OperationCanceledException)
                {
                    // Preview generation is best-effort and must never fail a completed conversion.
                }
            }

            progress?.Report(("exporting", 1.0));

            if (onShapeReady is not null)
            {
                cancellationToken.ThrowIfCancellationRequested();
                lock (NativeLoader.OcctGate)
                {
                    onShapeReady(assembled.Shape, cleanReport);
                }
            }
        }
        finally
        {
            GC.KeepAlive(assembled.Shape);
        }

        return new FreeformResult(
            QuadCount: totalQuads,
            NurbsFaceCount: assembled.FaceCount,
            FailedFaces: totalFailedFaces,
            InternalKnotsRemoved: totalKnotsRemoved,
            PatchesRefitted: totalPatchesRefitted,
            FreeEdgeCount: assembled.FreeEdgeCount,
            SolidCount: assembled.SolidCount,
            IsSolid: assembled.IsSolid,
            IsValid: assembled.IsValid,
            ThinWallDetected: thinWallDetected,
            AppliedThicknessMm: appliedThickness,
            SurfaceAreaMm2: assembled.SurfaceAreaMm2,
            VolumeMm3: assembled.VolumeMm3,
            OriginalAreaMm2: origArea,
            CleanReport: cleanReport,
            Deviation: assembled.Deviation,
            Artifact: assembled.Artifact,
            EdgeCount: assembled.EdgeCount,
            ExpectedSolid: expectSolid,
            FaceSummaries: assembled.FaceSummaries,
            Quality: assembled.Quality);
    }

    private ComponentSurfacingOutput SurfaceComponent(
        MeshData componentMesh,
        SpatialSurfaceIndex componentIndex,
        FreeformOptions options,
        int targetQuads,
        IProgress<(string Stage, double Fraction)>? progress,
        CancellationToken cancellationToken)
    {
        // 2. Detect thin-walled closed shells (e.g., 3 mm thick closed bumper like S13)
        var thinWall = ThinWallDetector.TryDecompose(componentMesh);
        bool isThinWall = thinWall is not null;

        MeshData remeshTarget = isThinWall ? thinWall!.OuterSkin : componentMesh;
        var remeshIndex = isThinWall ? new SpatialSurfaceIndex(remeshTarget, maxDimCells: 64) : componentIndex;

        // 2b. Fair open boundary contours & extract hysteresis feature-ridge chains from the scan
        var extractedBoundaries = BoundaryContourCleaner.ExtractAndFair(remeshTarget);
        bool remeshHasOpenEdges = extractedBoundaries.Loops.Count > 0;
        BoundaryLoopSet? fairedBoundaries = remeshHasOpenEdges ? extractedBoundaries : null;

        var triRidges = FeatureCreaseDetector.ExtractFromTriangleMesh(
            remeshTarget,
            highAngleDeg: options.HardCreaseAngleDeg,
            lowAngleDeg: Math.Max(20.0, options.HardCreaseAngleDeg - 14.0));

        // 2c. Genus- & feature-aware automatic quad budget scaling (ONLY when caller did not pin TargetQuads,
        //     strictly for closed high-genus mechanical solids g >= 2 so calibrated thin-wall and open
        //     automotive bumper presets keep exact face count, zero BOP self-intersections, and fast runtime).
        int effectiveTargetQuads = targetQuads;
        if (options.TargetQuads is null && !isThinWall && !remeshHasOpenEdges)
        {
            double ridgeLenMm = GenusAwareQuadBudget.EstimateFeatureRidgeLengthMm(remeshTarget, options.HardCreaseAngleDeg);
            var budget = GenusAwareQuadBudget.Compute(
                remeshTarget,
                boundaryLoopCount: extractedBoundaries.Loops.Count,
                featureRidgeLengthMm: ridgeLenMm,
                baseTargetQuads: targetQuads);
            if (budget.EstimatedGenus >= 2)
                effectiveTargetQuads = budget.RecommendedTargetQuads;
        }

        // 3. Coarse-to-fine 0-EV deterministic field-aligned quad remeshing (symmetry-aware when enabled):
        //    remesh at ~effectiveTargetQuads * 0.40 for low EV count while preserving thin flanges
        //    and open scan borders, shrinkwrap coarse cage, then apply 1-level Catmull-Clark pure-quad split
        //    (0 new EVs, 4x resolution, eliminates 1x1 scraps) before fine shrinkwrap.
        progress?.Report(("remeshing", 0.0));
        int coarseTarget = Math.Max(80, (int)Math.Round(effectiveTargetQuads * 0.40));
        var qrOpts = new QuadRemeshOptions(
            TargetQuadCount: coarseTarget,
            CreaseAngleDeg: options.CreaseAngleDeg,
            AlignToBoundaries: options.AlignToBoundaries,
            Intrinsic: options.IntrinsicRemesh,
            Deterministic: true);

        QuadMesh baseCage;
        DetectedSymmetryPlane? symmetryPlane = null;
        int[]? mirrorVertexOf = null;

        if (options.Symmetry != SymmetryMode.None)
        {
            symmetryPlane = SymmetryDetector.TryDetectPlane(remeshTarget, remeshIndex);
            if (symmetryPlane is not null)
            {
                SymmetryRemeshResult? symRemesh = null;
                try
                {
                    symRemesh = SymmetryDetector.TryRemeshSymmetrically(
                        remeshTarget, symmetryPlane, _remesher, qrOpts, cancellationToken);
                }
                catch (Exception ex) when (ex is not OperationCanceledException)
                {
                    symRemesh = null;
                }
                if (symRemesh is not null && (remeshHasOpenEdges || symRemesh.Cage.OpenEdgeCount == 0))
                {
                    baseCage = symRemesh.Cage;
                    symmetryPlane = symRemesh.Plane;
                    mirrorVertexOf = symRemesh.MirrorVertexOf;
                }
                else
                {
                    baseCage = _remesher.Remesh(remeshTarget, qrOpts, cancellationToken);
                }
            }
            else
            {
                baseCage = _remesher.Remesh(remeshTarget, qrOpts, cancellationToken);
            }
        }
        else
        {
            baseCage = _remesher.Remesh(remeshTarget, qrOpts, cancellationToken);
        }
        progress?.Report(("remeshing", 1.0));
        cancellationToken.ThrowIfCancellationRequested();

        // 4. Outer coarse cage hygiene: untangle salvageable darts first, prune ONLY genuine non-adjacent
        //    self-intersections / severe foldbacks (preserving symmetry when active), simplify interior
        //    (3, 5) singularity pairs while locking detected feature creases, then Stage-1 coarse shrinkwrap.
        QuadMeshQuality.UntangleQuadMesh(baseCage, remeshIndex, passes: 10, cancellationToken, badScoreThreshold: 0.20, maxDihedralDeg: 130.0);

        if (mirrorVertexOf is null)
        {
            baseCage = QuadMeshQuality.PruneFoldedBoundaryQuads(baseCage, cancellationToken);
            baseCage = QuadMeshQuality.PruneOuterSelfIntersections(baseCage, cancellationToken);
        }
        else if (QuadMeshQuality.FindNonAdjQuadIntersections(baseCage, cancellationToken).Count > 0 || HasSevereFoldedBoundaryQuad(baseCage))
        {
            int beforePrune = baseCage.Quads.Length;
            baseCage = QuadMeshQuality.PruneFoldedBoundaryQuads(baseCage, cancellationToken);
            baseCage = QuadMeshQuality.PruneOuterSelfIntersections(baseCage, cancellationToken);
            if (baseCage.Quads.Length != beforePrune)
                mirrorVertexOf = null;
        }

        double creaseLowDeg = Math.Max(22.0, options.HardCreaseAngleDeg - 16.0);
        var preCreases = FeatureCreaseDetector.DetectQuadCreases(
            baseCage,
            triRidges,
            quadHighDeg: options.HardCreaseAngleDeg,
            quadLowDeg: creaseLowDeg);
        if (mirrorVertexOf is not null)
            SymmetrizeCreases(baseCage, preCreases, mirrorVertexOf);

        baseCage = QuadSingularitySimplifier.Simplify(
            baseCage,
            lockedEdges: preCreases,
            mirrorVertexOf: mirrorVertexOf,
            out mirrorVertexOf);

        QuadMeshQuality.UntangleQuadMesh(baseCage, remeshIndex, passes: 6, cancellationToken, badScoreThreshold: 0.15, maxDihedralDeg: 130.0);

        bool strictSym = options.Symmetry == SymmetryMode.StrictSymmetric
                         && mirrorVertexOf is not null
                         && symmetryPlane is not null;
        if (strictSym)
            EnforceVertexSymmetry(baseCage, mirrorVertexOf!, symmetryPlane!);

        // Stage-1 coarse shrinkwrap against cleaned scan, faired boundaries & feature ridges
        progress?.Report(("fitting", 0.0));
        var coarseCreases = FeatureCreaseDetector.DetectQuadCreases(
            baseCage,
            triRidges,
            quadHighDeg: options.HardCreaseAngleDeg,
            quadLowDeg: creaseLowDeg);
        if (mirrorVertexOf is not null)
            SymmetrizeCreases(baseCage, coarseCreases, mirrorVertexOf);

        CageShrinkwrapFitter.Fit(
            baseCage,
            remeshTarget,
            remeshIndex,
            creaseEdges: coarseCreases,
            iterations: 12,
            initialOmega: 0.82,
            lockBoundaryToTarget: baseCage.OpenEdgeCount > 0,
            cancellationToken: cancellationToken,
            fairedBoundaries: fairedBoundaries,
            featureRidges: triRidges,
            strictMirrorVertexOf: strictSym ? mirrorVertexOf : null,
            symmetryPlane: strictSym ? symmetryPlane : null);
        progress?.Report(("fitting", 0.25));
        cancellationToken.ThrowIfCancellationRequested();

        // 4b. 1-level Catmull-Clark smooth pure-quad split (0 new EVs, 4x resolution, preserves sharp creases
        //     while smoothly bisecting curved fillets so false staircase creases never appear).
        baseCage = SubdivideCatmullClarkWithMirror(baseCage, coarseCreases, mirrorVertexOf, out mirrorVertexOf);
        strictSym = options.Symmetry == SymmetryMode.StrictSymmetric
                    && mirrorVertexOf is not null
                    && symmetryPlane is not null;
        if (strictSym)
            EnforceVertexSymmetry(baseCage, mirrorVertexOf!, symmetryPlane!);

        // Detect clean styling creases on the subdivided fine quad cage (prune isolated < 4-edge interior darts)
        var hardCreases = FeatureCreaseDetector.DetectQuadCreases(
            baseCage,
            triRidges,
            quadHighDeg: options.HardCreaseAngleDeg,
            quadLowDeg: creaseLowDeg,
            minInteriorChainEdges: 4);
        if (mirrorVertexOf is not null)
            SymmetrizeCreases(baseCage, hardCreases, mirrorVertexOf);

        // 5. Stage-2 fine anti-fold Catmull-Clark limit-surface shrinkwrap against cleaned scan, faired boundaries & ridges
        CageShrinkwrapFitter.Fit(
            baseCage,
            remeshTarget,
            remeshIndex,
            creaseEdges: hardCreases,
            iterations: 16,
            initialOmega: 0.82,
            lockBoundaryToTarget: baseCage.OpenEdgeCount > 0,
            cancellationToken: cancellationToken,
            fairedBoundaries: fairedBoundaries,
            featureRidges: triRidges,
            strictMirrorVertexOf: strictSym ? mirrorVertexOf : null,
            symmetryPlane: strictSym ? symmetryPlane : null);

        // 5b. Gently tighten circular mounting-hole boundary loops (and sharp creases on closed
        //     mechanical bodies) onto extracted FeatureCreaseDetector / BoundaryContourCleaner curves
        //     with strict symmetry and foldback guards (skipped when thickening open bumper shells
        //     or on thin-walled automotive shells to preserve zero-BOP-self-intersection rims).
        if (!isThinWall && !(remeshHasOpenEdges && options.ThickenMm is > 0))
        {
            TightenCreaseAndMountingHoleProjection(
                baseCage,
                hardCreases,
                remeshHasOpenEdges ? null : triRidges,
                fairedBoundaries,
                remeshIndex,
                strictSym ? mirrorVertexOf : null,
                strictSym ? symmetryPlane : null,
                cancellationToken);
        }

        // Post-fit outer hygiene: relax outer overlaps & folded Bezier quads non-destructively FIRST
        // so salvageable quads stay intact (preserving exact bilateral symmetry), and prune ONLY truly
        // irrecoverable residual defects.
        QuadMeshQuality.RelaxOuterSelfIntersections(baseCage, passes: 4, cancellationToken);
        QuadMeshQuality.RelaxFoldedBezierQuads(baseCage, hardCreases, passes: 8, cancellationToken);
        int quadsBeforePostPrune = baseCage.Quads.Length;
        baseCage = QuadMeshQuality.PrunePostFitOuterDefects(baseCage, hardCreases, options.HardCreaseAngleDeg, cancellationToken);
        if (baseCage.Quads.Length != quadsBeforePostPrune)
        {
            mirrorVertexOf = null;
            strictSym = false;
            hardCreases = FeatureCreaseDetector.DetectQuadCreases(
                baseCage,
                triRidges,
                quadHighDeg: options.HardCreaseAngleDeg,
                quadLowDeg: creaseLowDeg);
            CageShrinkwrapFitter.Fit(
                baseCage,
                remeshTarget,
                remeshIndex,
                creaseEdges: hardCreases,
                iterations: 3,
                initialOmega: 0.55,
                lockBoundaryToTarget: baseCage.OpenEdgeCount > 0,
                cancellationToken: cancellationToken,
                fairedBoundaries: fairedBoundaries,
                featureRidges: triRidges);
            QuadMeshQuality.RelaxFoldedBezierQuads(baseCage, hardCreases, passes: 6, cancellationToken);
        }
        if (strictSym && mirrorVertexOf is not null && symmetryPlane is not null)
            EnforceVertexSymmetry(baseCage, mirrorVertexOf, symmetryPlane);
        progress?.Report(("fitting", 0.7));
        cancellationToken.ThrowIfCancellationRequested();

        // 6. Solidification (either automatic for thin-walled closed scans OR explicit --thicken on open scans)
        QuadMesh finalCage = baseCage;
        HashSet<(int, int)> finalCreases = hardCreases;
        bool expectSolid;
        double? appliedThickness = null;
        int[]? quadGroupIds = null;
        SpatialSurfaceIndex? innerIndex = null;
        bool syntheticInnerWall = false;

        if (isThinWall)
        {
            double thick = options.ThickenMm ?? thinWall!.EstimatedThicknessMm;
            appliedThickness = thick;
            innerIndex = new SpatialSurfaceIndex(thinWall!.InnerSkin, maxDimCells: 64);

            var solid = CageSolidifier.Solidify(
                baseCage, thick, hardCreases,
                innerTargetMesh: thinWall.InnerSkin,
                innerIndex: innerIndex,
                cancellationToken: cancellationToken);

            finalCage = solid.Cage;
            finalCreases = solid.CreaseEdges;
            quadGroupIds = BuildWallGroups(solid);
            expectSolid = true;
        }
        else if (baseCage.OpenEdgeCount > 0 && options.ThickenMm is > 0)
        {
            double thick = options.ThickenMm.Value;
            appliedThickness = thick;

            var solid = CageSolidifier.Solidify(
                baseCage, thick, hardCreases,
                innerTargetMesh: null,
                innerIndex: null,
                cancellationToken: cancellationToken);

            finalCage = solid.Cage;
            finalCreases = solid.CreaseEdges;
            quadGroupIds = BuildWallGroups(solid);
            syntheticInnerWall = true;
            expectSolid = true;
        }
        else
        {
            expectSolid = finalCage.OpenEdgeCount == 0;
        }
        progress?.Report(("fitting", 1.0));
        cancellationToken.ThrowIfCancellationRequested();

        // 7. Pack conformal macro-patches via MotorcyclePatchPacker and fit direct 100% C2 Class-A fair NURBS
        progress?.Report(("surfacing", 0.0));
        var evaluator = new CatmullClarkBezierEvaluator(finalCage, finalCreases);
        var patches = MotorcyclePatchPacker.Pack(
            finalCage, evaluator, finalCreases, quadGroupIds, maxSpan: 36, cancellationToken: cancellationToken);
        progress?.Report(("surfacing", 0.08));
        cancellationToken.ThrowIfCancellationRequested();

        // Select exact scan target for interior control-pole refit per patch (never refit synthetic offset/rim walls!)
        Func<PackedPatch, SpatialSurfaceIndex?>? refitSelector = null;
        Func<PackedPatch, SpatialSurfaceIndex?>? oppositeWallSelector = null;
        double minOppositeWallClearance = 0.0;

        if (options.RefitInteriorPoles && !syntheticInnerWall)
        {
            refitSelector = patch =>
            {
                int firstQuad = patch.Cells[0, 0].Quad;
                if (quadGroupIds is null) return remeshIndex;
                int grp = quadGroupIds[firstQuad];
                if (grp == 0) return remeshIndex; // outer skin -> refit to outer scan!
                if (grp == 1 && innerIndex is not null) return innerIndex; // real inner skin -> refit to inner scan!
                return null; // synthetic offset wall or rim strip -> keep exact smooth offset!
            };

            if (isThinWall && innerIndex is not null && quadGroupIds is not null && appliedThickness.HasValue)
            {
                oppositeWallSelector = patch =>
                {
                    int grp = quadGroupIds[patch.Cells[0, 0].Quad];
                    if (grp == 0) return innerIndex;
                    if (grp == 1) return remeshIndex;
                    return null;
                };
            }
        }

        if (quadGroupIds is not null && appliedThickness.HasValue)
            minOppositeWallClearance = Math.Min(0.45, appliedThickness.Value * 0.16);

        // On solidified thin walls, allow interior pole refit up to 90% of thickness (max 3.0 mm)
        // guarded by localized signed opposite-wall + actual refitted outer NURBS clearance checks.
        double? maxRefitShift = appliedThickness.HasValue
            ? Math.Min(appliedThickness.Value * 0.90, 3.0)
            : null;

        var fairGrids = FairNurbsSurfaceFitter.BuildFairPatchGrids(
            finalCage,
            evaluator,
            patches,
            finalCreases,
            refitSelector,
            maxRefitShift,
            fairnessWeight: 0.005,
            cancellationToken: cancellationToken,
            oppositeWallSelector: oppositeWallSelector,
            minOppositeWallClearanceMm: minOppositeWallClearance,
            quadGroupIds: quadGroupIds,
            onProgress: progress is null ? null : frac => progress.Report(("surfacing", 0.08 + 0.56 * frac)));
        progress?.Report(("surfacing", 0.64));
        cancellationToken.ThrowIfCancellationRequested();

        // 7b. Deviation-driven adaptive local patch refinement on outlier macro-patches (BEFORE final OCCT assembly)
        if (options.AdaptiveRefinement && options.AdaptiveRefineMaxPasses > 0 && refitSelector is not null)
        {
            AdaptivePatchRefiner.RefineOutlierPatches(
                fairGrids,
                refitSelector,
                targetToleranceMm: AdaptivePatchRefiner.DefaultTargetToleranceMm(componentMesh.Diagonal),
                maxPasses: options.AdaptiveRefineMaxPasses,
                maxRefitShiftMm: maxRefitShift,
                fairnessWeight: 0.005,
                oppositeWallSelector: oppositeWallSelector,
                minOppositeWallClearanceMm: minOppositeWallClearance,
                cancellationToken: cancellationToken);
        }
        progress?.Report(("surfacing", 0.72));
        cancellationToken.ThrowIfCancellationRequested();

        var nurbsBuild = FairNurbsSurfaceFitter.MaterializeFaces(
            fairGrids,
            cancellationToken: cancellationToken,
            onProgress: progress is null ? null : frac => progress.Report(("surfacing", 0.72 + 0.16 * frac)));
        progress?.Report(("surfacing", 0.88));
        cancellationToken.ThrowIfCancellationRequested();

        var componentFaces = nurbsBuild.Faces;
        if (options.PromotePlanarFaces && componentFaces.Count > 0)
        {
            lock (NativeLoader.OcctGate)
            {
                var (promotedFaces, promotedCount, origFreeFromPreSew) = PlanarPatchPromoter.TryPromotePlanarFacesWithSewInfo(
                    componentFaces,
                    cancellationToken: cancellationToken,
                    onProgress: progress is null ? null : frac => progress.Report(("surfacing", 0.88 + 0.08 * frac)));
                if (promotedCount > 0)
                {
                    progress?.Report(("surfacing", 0.96));
                    int origFree = origFreeFromPreSew
                        ?? FreeformBrepAssembler.CountFreeEdgesAfterSew(componentFaces, 1e-3, cancellationToken);
                    if (CanKeepPromotedPlanes(promotedFaces, expectSolid, origFree, cancellationToken))
                        componentFaces = promotedFaces;
                }
            }
        }
        progress?.Report(("surfacing", 1.0));
        cancellationToken.ThrowIfCancellationRequested();

        return new ComponentSurfacingOutput(
            Faces: componentFaces,
            QuadCount: finalCage.Quads.Length,
            FailedFaces: nurbsBuild.FailedFaces,
            InternalKnotsRemoved: nurbsBuild.InternalKnotsRemoved,
            PatchesRefitted: nurbsBuild.PatchesRefitted,
            ThinWallDetected: isThinWall,
            AppliedThicknessMm: appliedThickness,
            SyntheticInnerWall: syntheticInnerWall,
            ExpectSolid: expectSolid);
    }

    private static QuadMesh SubdivideCatmullClarkWithMirror(
        QuadMesh input,
        HashSet<(int, int)>? coarseCreases,
        int[]? oldMirrorVertexOf,
        out int[]? newMirrorVertexOf)
    {
        int nvOld = input.Vertices.Length;
        int nqOld = input.Quads.Length;
        var outVerts = new List<Geometry.Vec3>(nvOld + nqOld * 3);

        // Precompute face centroids
        var faceCenters = new Geometry.Vec3[nqOld];
        for (int qi = 0; qi < nqOld; qi++)
        {
            var q = input.Quads[qi];
            faceCenters[qi] = (input.Vertices[q[0]] + input.Vertices[q[1]] + input.Vertices[q[2]] + input.Vertices[q[3]]) * 0.25;
        }

        // Precompute incident quad pairs per undirected edge for smooth Catmull-Clark edge points
        var edgeQuads = new Dictionary<(int, int), (int Q0, int Q1)>(nqOld * 2);
        for (int qi = 0; qi < nqOld; qi++)
        {
            var q = input.Quads[qi];
            for (int i = 0; i < 4; i++)
            {
                var k = QuadMesh.EdgeKey(q[i], q[(i + 1) & 3]);
                if (!edgeQuads.TryGetValue(k, out var pair))
                    edgeQuads[k] = (qi, -1);
                else if (pair.Q1 < 0)
                    edgeQuads[k] = (pair.Q0, qi);
            }
        }

        // 1. Original vertices updated with Catmull-Clark smoothing (preserving sharp creases & corners)
        var creases = coarseCreases ?? [];
        for (int v = 0; v < nvOld; v++)
        {
            var p = input.Vertices[v];
            if (!input.VertexUsed[v])
            {
                outVerts.Add(p);
                continue;
            }

            if (input.IsBoundaryVertex[v])
            {
                // Keep fitted open boundary vertices pinned on the faired scan perimeter (zero inward shrinkage)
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
                if (creases.Contains(QuadMesh.EdgeKey(v, ringP[i])))
                {
                    if (creaseCnt == 0) c0 = ringP[i];
                    else if (creaseCnt == 1) c1 = ringP[i];
                    creaseCnt++;
                }
            }

            if (creaseCnt >= 3)
            {
                outVerts.Add(p); // crease corner stays pinned
            }
            else if (creaseCnt == 2)
            {
                var d1 = (input.Vertices[c0] - p).Normalized();
                var d2 = (input.Vertices[c1] - p).Normalized();
                outVerts.Add(Geometry.Vec3.Dot(d1, d2) < -0.707
                    ? (input.Vertices[c0] + p * 6.0 + input.Vertices[c1]) * 0.125
                    : p);
            }
            else
            {
                var fAvg = Geometry.Vec3.Zero;
                for (int i = 0; i < kVal; i++) fAvg += faceCenters[ringQ[i]];
                fAvg /= kVal;

                var rAvg = Geometry.Vec3.Zero;
                for (int i = 0; i < kVal; i++) rAvg += (p + input.Vertices[ringP[i]]) * 0.5;
                rAvg /= kVal;

                outVerts.Add((fAvg + rAvg * 2.0 + p * (kVal - 3)) / kVal);
            }
        }

        // 2. Face points & edge points + 4 child quads per coarse quad
        var faceVert = new int[nqOld];
        var edgeMid = new Dictionary<(int, int), int>(nqOld * 2);
        var outQuads = new List<int[]>(nqOld * 4);

        for (int qi = 0; qi < nqOld; qi++)
        {
            var q = input.Quads[qi];
            int fIdx = outVerts.Count;
            outVerts.Add(faceCenters[qi]);
            faceVert[qi] = fIdx;

            var eIdx = new int[4];
            for (int i = 0; i < 4; i++)
            {
                int a = q[i], b = q[(i + 1) & 3];
                var key = QuadMesh.EdgeKey(a, b);
                if (!edgeMid.TryGetValue(key, out int m))
                {
                    m = outVerts.Count;
                    var mid = (input.Vertices[a] + input.Vertices[b]) * 0.5;
                    if (!creases.Contains(key) && edgeQuads.TryGetValue(key, out var eq) && eq.Q1 >= 0)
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

        var subdivided = new QuadMesh(outVerts.ToArray(), outQuads.ToArray());
        if (oldMirrorVertexOf is null || oldMirrorVertexOf.Length != nvOld)
        {
            newMirrorVertexOf = null;
            return subdivided;
        }

        var mir = new int[outVerts.Count];
        Array.Fill(mir, -1);
        for (int v = 0; v < nvOld; v++)
            mir[v] = oldMirrorVertexOf[v];

        bool ok = true;
        foreach (var ((a, b), mIdx) in edgeMid)
        {
            int ma = oldMirrorVertexOf[a];
            int mb = oldMirrorVertexOf[b];
            if (ma < 0 || mb < 0 || !edgeMid.TryGetValue(QuadMesh.EdgeKey(ma, mb), out int mmIdx))
            {
                ok = false;
                break;
            }
            mir[mIdx] = mmIdx;
        }

        if (ok)
        {
            var quadLookup = new Dictionary<(int, int, int, int), int>(nqOld);
            for (int qi = 0; qi < nqOld; qi++)
                quadLookup[SortedQuadKey(input.Quads[qi])] = qi;

            for (int qi = 0; qi < nqOld; qi++)
            {
                var q = input.Quads[qi];
                int m0 = oldMirrorVertexOf[q[0]], m1 = oldMirrorVertexOf[q[1]],
                    m2 = oldMirrorVertexOf[q[2]], m3 = oldMirrorVertexOf[q[3]];
                if (m0 < 0 || m1 < 0 || m2 < 0 || m3 < 0 ||
                    !quadLookup.TryGetValue(SortedQuadKey([m0, m1, m2, m3]), out int mQi))
                {
                    ok = false;
                    break;
                }
                mir[faceVert[qi]] = faceVert[mQi];
            }
        }

        newMirrorVertexOf = ok ? mir : null;
        return subdivided;
    }

    private static (int, int, int, int) SortedQuadKey(int[] q)
    {
        int a = q[0], b = q[1], c = q[2], d = q[3];
        if (a > b) (a, b) = (b, a);
        if (c > d) (c, d) = (d, c);
        if (a > c) (a, c) = (c, a);
        if (b > d) (b, d) = (d, b);
        if (b > c) (b, c) = (c, b);
        return (a, b, c, d);
    }

    private static bool HasSevereFoldedBoundaryQuad(QuadMesh qm)
    {
        if (qm.OpenEdgeCount == 0) return false;
        double foldCos = Math.Cos(132.0 * Math.PI / 180.0);
        for (int qi = 0; qi < qm.Quads.Length; qi++)
        {
            var q = qm.Quads[qi];
            int openEdges = 0;
            bool fold = false;
            var nq = QuadMeshQuality.QuadNormal(qm.Vertices, q);
            for (int e = 0; e < 4; e++)
            {
                if (!qm.TryGetTwin(qi, e, out int tq, out _))
                    openEdges++;
                else if (Geometry.Vec3.Dot(nq, QuadMeshQuality.QuadNormal(qm.Vertices, qm.Quads[tq])) < foldCos)
                    fold = true;
            }
            if (openEdges >= 3 || (openEdges >= 1 && (fold || QuadMeshQuality.QuadScore(qm, qi) < 0.0)))
                return true;
        }
        return false;
    }

    private static void SymmetrizeCreases(QuadMesh qm, HashSet<(int, int)> creases, int[] mirrorVertexOf)
    {
        if (creases.Count == 0 || mirrorVertexOf.Length != qm.Vertices.Length) return;
        var toAdd = new List<(int, int)>();
        foreach (var (u, v) in creases)
        {
            if (u < 0 || u >= mirrorVertexOf.Length || v < 0 || v >= mirrorVertexOf.Length) continue;
            int mu = mirrorVertexOf[u];
            int mv = mirrorVertexOf[v];
            if (mu < 0 || mv < 0 || mu == mv) continue;
            if (!qm.HalfEdges.ContainsKey((mu, mv)) && !qm.HalfEdges.ContainsKey((mv, mu))) continue;
            var mk = QuadMesh.EdgeKey(mu, mv);
            if (!creases.Contains(mk)) toAdd.Add(mk);
        }
        foreach (var k in toAdd) creases.Add(k);
    }

    private static void EnforceVertexSymmetry(QuadMesh qm, int[] mirrorVertexOf, DetectedSymmetryPlane plane)
    {
        int nv = qm.Vertices.Length;
        if (mirrorVertexOf.Length != nv) return;
        double nLen = plane.Normal.Length;
        if (nLen < 1e-9) return;
        var n = plane.Normal / nLen;
        double off = plane.Offset / nLen;

        for (int v = 0; v < nv; v++)
        {
            if (!qm.VertexUsed[v]) continue;
            int mv = mirrorVertexOf[v];
            if (mv < 0 || mv >= nv || !qm.VertexUsed[mv]) continue;
            if (mv == v)
            {
                double sd = Geometry.Vec3.Dot(n, qm.Vertices[v]) - off;
                qm.Vertices[v] -= n * sd;
            }
            else if (v < mv)
            {
                var pV = qm.Vertices[v];
                var pM = qm.Vertices[mv];
                var rM = pM - n * (2.0 * (Geometry.Vec3.Dot(n, pM) - off));
                var pSym = (pV + rM) * 0.5;
                qm.Vertices[v] = pSym;
                qm.Vertices[mv] = pSym - n * (2.0 * (Geometry.Vec3.Dot(n, pSym) - off));
            }
        }
    }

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

    /// <summary>Splits a triangle mesh into edge-connected sub-meshes sorted by descending surface area.
    /// Returns a 1-element list holding the original reference without copying when already connected.</summary>
    internal static List<(MeshData Mesh, double Area)> ExtractConnectedComponents(MeshData mesh)
    {
        int n = mesh.TriangleCount;
        if (n == 0) return new List<(MeshData, double)>();

        var edgeFirst = new Dictionary<EdgeKey, int>(n * 2);
        var nbr = new int[n * 3];
        Array.Fill(nbr, -1);

        void Link(int t, int e, int u, int v)
        {
            var k = new EdgeKey(u, v);
            if (!edgeFirst.TryGetValue(k, out int firstEnc))
            {
                edgeFirst[k] = (t << 2) | e;
            }
            else if (firstEnc >= 0)
            {
                int ft = firstEnc >> 2;
                int fe = firstEnc & 3;
                nbr[ft * 3 + fe] = t;
                nbr[t * 3 + e] = ft;
                edgeFirst[k] = -1;
            }
        }

        for (int t = 0; t < n; t++)
        {
            int a = mesh.Indices[t * 3];
            int b = mesh.Indices[t * 3 + 1];
            int c = mesh.Indices[t * 3 + 2];
            Link(t, 0, a, b);
            Link(t, 1, b, c);
            Link(t, 2, c, a);
        }

        var visited = new bool[n];
        var queue = new Queue<int>();
        var rawComps = new List<(List<int> Tris, double Area)>();

        for (int seed = 0; seed < n; seed++)
        {
            if (visited[seed]) continue;
            visited[seed] = true;
            queue.Enqueue(seed);
            var tris = new List<int>();
            double area = 0;
            while (queue.Count > 0)
            {
                int u = queue.Dequeue();
                tris.Add(u);
                area += mesh.Area(u);
                for (int e = 0; e < 3; e++)
                {
                    int v = nbr[u * 3 + e];
                    if (v >= 0 && !visited[v])
                    {
                        visited[v] = true;
                        queue.Enqueue(v);
                    }
                }
            }
            rawComps.Add((tris, area));
        }

        if (rawComps.Count <= 1)
            return new List<(MeshData, double)> { (mesh, rawComps.Count == 1 ? rawComps[0].Area : 0.0) };

        rawComps.Sort((a, b) => b.Area.CompareTo(a.Area));
        var result = new List<(MeshData, double)>(rawComps.Count);
        foreach (var (tris, area) in rawComps)
        {
            var remap = new Dictionary<int, int>(tris.Count);
            var verts = new List<Geometry.Vec3>(tris.Count);
            var indices = new int[tris.Count * 3];
            for (int i = 0; i < tris.Count; i++)
            {
                int t = tris[i];
                for (int k = 0; k < 3; k++)
                {
                    int oldV = mesh.Indices[t * 3 + k];
                    if (!remap.TryGetValue(oldV, out int newV))
                    {
                        newV = verts.Count;
                        remap[oldV] = newV;
                        verts.Add(mesh.Vertices[oldV]);
                    }
                    indices[i * 3 + k] = newV;
                }
            }
            result.Add((new MeshData { Vertices = verts.ToArray(), Indices = indices }, area));
        }
        return result;
    }

    private sealed class ComponentProgressForwarder(
        IProgress<(string Stage, double Fraction)> inner, int index, int count)
        : IProgress<(string Stage, double Fraction)>
    {
        public void Report((string Stage, double Fraction) value)
        {
            // Keep monotonic stage progress across components.
            double scaled = (index + Math.Clamp(value.Fraction, 0.0, 1.0)) / Math.Max(1, count);
            inner.Report((value.Stage, scaled));
        }
    }

    private static int[] BuildWallGroups(CageSolidifier.SolidifiedCage solid)
    {
        var groups = new int[solid.Cage.Quads.Length];
        for (int i = 0; i < solid.OuterQuadCount; i++) groups[i] = 0;
        for (int i = 0; i < solid.InnerQuadCount; i++) groups[solid.OuterQuadCount + i] = 1;
        for (int i = solid.OuterQuadCount + solid.InnerQuadCount; i < groups.Length; i++) groups[i] = 2;
        return groups;
    }

    private static void TightenCreaseAndMountingHoleProjection(
        QuadMesh qm,
        HashSet<(int, int)> hardCreases,
        FeatureRidgeGraph? triRidges,
        BoundaryLoopSet? fairedBoundaries,
        SpatialSurfaceIndex targetIndex,
        int[]? strictMirrorVertexOf,
        DetectedSymmetryPlane? symmetryPlane,
        CancellationToken cancellationToken)
    {
        int nv = qm.Vertices.Length;
        int nq = qm.Quads.Length;
        if (nv == 0 || nq == 0) return;

        bool hasRidges = triRidges is { SegmentCount: > 0 } && hardCreases.Count > 0;
        BoundaryLoopSet? mountingHoleSet = null;
        if (fairedBoundaries is { Loops.Count: > 0 } && qm.OpenEdgeCount > 0)
        {
            var mhLoops = new List<FairedBoundaryLoop>();
            for (int i = 0; i < fairedBoundaries.Loops.Count; i++)
            {
                var loop = fairedBoundaries.Loops[i];
                if (loop.Points.Length >= 8 && loop.PerimeterMm <= 120.0)
                {
                    var cls = HoleClassifier.Classify(loop.Points);
                    if (cls.Kind == HoleKind.MountingHole && cls.Circularity >= 0.85)
                        mhLoops.Add(loop);
                }
            }
            if (mhLoops.Count > 0)
                mountingHoleSet = new BoundaryLoopSet(mhLoops);
        }

        if (!hasRidges && mountingHoleSet is null) return;

        var creaseDegree = new int[nv];
        if (hasRidges)
        {
            foreach (var (u, v) in hardCreases)
            {
                if ((uint)u < (uint)nv) creaseDegree[u]++;
                if ((uint)v < (uint)nv) creaseDegree[v]++;
            }
        }

        var localEdge = new double[nv];
        for (int v = 0; v < nv; v++)
        {
            var ring = qm.RingP[v];
            if (ring.Length == 0) { localEdge[v] = 1.0; continue; }
            double sum = 0.0;
            for (int k = 0; k < ring.Length; k++)
                sum += (qm.Vertices[ring[k]] - qm.Vertices[v]).Length;
            localEdge[v] = Math.Max(sum / ring.Length, 0.05);
        }

        bool useStrictSym = strictMirrorVertexOf is not null
                            && symmetryPlane is not null
                            && strictMirrorVertexOf.Length == nv
                            && symmetryPlane.Normal.Length > 1e-9
                            && symmetryPlane.Normal.IsFinite
                            && double.IsFinite(symmetryPlane.Offset);
        var symN = useStrictSym ? symmetryPlane!.Normal.Normalized() : Geometry.Vec3.Zero;
        double symOff = useStrictSym ? symmetryPlane!.Offset / symmetryPlane.Normal.Length : 0.0;

        double foldCosLimit = Math.Cos(135.0 * Math.PI / 180.0);
        var desired = new Geometry.Vec3[nv];

        for (int pass = 0; pass < 2; pass++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            Array.Clear(desired);
            var eval = new CatmullClarkBezierEvaluator(qm, hardCreases);
            bool anyMove = false;

            for (int v = 0; v < nv; v++)
            {
                if (!qm.VertexUsed[v]) continue;
                var lim = eval.LimitPosition(v);
                Geometry.Vec3 targetPt;
                bool matched = false;

                if (qm.IsBoundaryVertex[v] && mountingHoleSet is not null)
                {
                    double snapR = Math.Min(localEdge[v] * 0.90, 8.0);
                    if (mountingHoleSet.TryProject(lim, snapR, out var mhPt, out _, out _))
                    {
                        targetPt = mhPt;
                        matched = true;
                    }
                    else continue;
                }
                else if (!qm.IsBoundaryVertex[v] && hasRidges && creaseDegree[v] == 2)
                {
                    double ridgeR = Math.Min(localEdge[v] * 0.55, 8.0);
                    if (triRidges!.TryProjectToRidge(lim, ridgeR, out var ridgePt, out _))
                    {
                        var surfPt = targetIndex.ClosestPoint(lim).Point;
                        targetPt = ridgePt * 0.85 + surfPt * 0.15;
                        matched = true;
                    }
                    else continue;
                }
                else
                {
                    continue;
                }

                if (!matched) continue;
                var step = (targetPt - lim) * 0.55;
                double maxS = Math.Max(localEdge[v] * 0.25, 1e-4);
                double sl = step.Length;
                if (sl > maxS) step *= maxS / sl;
                if (sl > 1e-6)
                {
                    desired[v] = step;
                    anyMove = true;
                }
            }

            if (!anyMove) break;

            if (useStrictSym)
            {
                for (int v = 0; v < nv; v++)
                {
                    if (!qm.VertexUsed[v]) continue;
                    int mv = strictMirrorVertexOf![v];
                    if (mv < 0 || mv >= nv || !qm.VertexUsed[mv]) continue;
                    if (mv == v)
                    {
                        var pt = qm.Vertices[v] + desired[v];
                        double sd = Geometry.Vec3.Dot(symN, pt) - symOff;
                        desired[v] = (pt - symN * sd) - qm.Vertices[v];
                    }
                    else if (v < mv)
                    {
                        var pV = qm.Vertices[v] + desired[v];
                        var pM = qm.Vertices[mv] + desired[mv];
                        var rM = pM - symN * (2.0 * (Geometry.Vec3.Dot(symN, pM) - symOff));
                        var pVSym = (pV + rM) * 0.5;
                        var pMSym = pVSym - symN * (2.0 * (Geometry.Vec3.Dot(symN, pVSym) - symOff));
                        desired[v] = pVSym - qm.Vertices[v];
                        desired[mv] = pMSym - qm.Vertices[mv];
                    }
                }
            }

            var origVerts = (Geometry.Vec3[])qm.Vertices.Clone();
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
                if (qm.VertexUsed[v]) qm.Vertices[v] = origVerts[v] + desired[v];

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
                        double edgeFloor = Math.Max(1e-4, beforeMinEdge[qi] * 0.85);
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
                            double cosNow = Geometry.Vec3.Dot(nqNow, QuadMeshQuality.QuadNormal(qm.Vertices, qm.Quads[tq]));
                            if (cosNow < foldCosLimit)
                            {
                                double cosOrig = Geometry.Vec3.Dot(nqOrig, QuadMeshQuality.QuadNormal(origVerts, qm.Quads[tq]));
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

    private static bool CanKeepPromotedPlanes(
        IReadOnlyList<TopoDS_Face> promotedFaces,
        bool expectSolid,
        int expectedFreeEdges,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        lock (NativeLoader.OcctGate)
        {
            return CanKeepPromotedPlanesCore(promotedFaces, expectSolid, expectedFreeEdges, cancellationToken);
        }
    }

    private static bool CanKeepPromotedPlanesCore(
        IReadOnlyList<TopoDS_Face> promotedFaces,
        bool expectSolid,
        int expectedFreeEdges,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            using var sewer = new BRepBuilderAPI_Sewing(1e-3);
            foreach (var f in promotedFaces) sewer.Add(f);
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
            if (sewed.IsNull()) return false;
            if (FreeformBrepAssembler.CountFreeEdges(sewed) != expectedFreeEdges) return false;

            if (expectSolid && expectedFreeEdges > 0)
            {
                using var loose = new BRepBuilderAPI_Sewing(1e-2);
                foreach (var f in promotedFaces) loose.Add(f);
                if (cancellationToken.CanBeCanceled)
                {
                    using var prog2 = new OcctProgressBridge(cancellationToken);
                    using var range2 = prog2.Start();
                    loose.Perform(range2);
                    cancellationToken.ThrowIfCancellationRequested();
                }
                else
                {
                    loose.Perform();
                }
                if (FreeformBrepAssembler.CountFreeEdges(loose.SewedShape()) > expectedFreeEdges) return false;
            }

            using var aa = new BOPAlgo_ArgumentAnalyzer();
            aa.SetShape1(sewed);
            aa.ArgumentTypeMode() = false;
            aa.SelfInterMode() = false;
            aa.SmallEdgeMode() = true;
            aa.RebuildFaceMode() = false;
            aa.TangentMode() = false;
            aa.MergeVertexMode() = false;
            aa.MergeEdgeMode() = false;
            aa.ContinuityMode() = true;
            aa.CurveOnSurfaceMode() = true;
            if (cancellationToken.CanBeCanceled)
            {
                using var progAa = new OcctProgressBridge(cancellationToken);
                using var rangeAa = progAa.Start();
                aa.Perform(rangeAa);
                cancellationToken.ThrowIfCancellationRequested();
            }
            else
            {
                aa.Perform();
            }
            GC.KeepAlive(sewer);
            return !aa.HasFaulty();
        }
        catch (OperationCanceledException)
        {
            throw;
        }
        catch
        {
            return false;
        }
    }

    private static double TotalArea(MeshData mesh)
    {
        double a = 0;
        for (int t = 0; t < mesh.TriangleCount; t++) a += mesh.Area(t);
        return a;
    }
}
