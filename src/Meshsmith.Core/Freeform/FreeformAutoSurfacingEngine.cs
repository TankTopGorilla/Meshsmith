using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// End-to-end offline Freeform / 3D-Scan Auto-Surfacing engine:
/// ScanCleaner -> ThinWallDetector -> Deterministic Quad Remesh -> Catmull-Clark Shrinkwrap ->
/// Optional CageSolidifier -> PatchPacker -> Packed Bicubic NURBS (+ Interior Pole Refit) ->
/// B-Rep Sewing -> STEP/IGES Export + Round-Trip Artifact Verification + Two-Way Deviation.
/// </summary>
public sealed class FreeformAutoSurfacingEngine
{
    private readonly IQuadRemesher _remesher;

    public FreeformAutoSurfacingEngine(IQuadRemesher? remesher = null)
    {
        _remesher = remesher ?? new InstantMeshesRemesher();
    }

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
        string? previewPath = null)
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
                AutoAlign: options.AutoAlign);

            (cleaned, cleanReport) = ScanCleaner.Clean(weldedMesh, cleanOpts, cancellationToken);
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

        // 2. Detect thin-walled closed shells (e.g., 3 mm thick closed bumper like S13)
        var thinWall = ThinWallDetector.TryDecompose(cleaned);
        bool isThinWall = thinWall is not null;

        MeshData remeshTarget = isThinWall ? thinWall!.OuterSkin : cleaned;
        var fullIndex = new SpatialSurfaceIndex(cleaned, maxDimCells: 96);
        var remeshIndex = isThinWall ? new SpatialSurfaceIndex(remeshTarget, maxDimCells: 64) : fullIndex;

        // 3. Deterministic field-aligned quad remeshing
        progress?.Report(("remeshing", 0.0));
        var qrOpts = new QuadRemeshOptions(
            TargetQuadCount: options.ResolvedTargetQuads,
            CreaseAngleDeg: options.CreaseAngleDeg,
            AlignToBoundaries: options.AlignToBoundaries,
            Intrinsic: options.IntrinsicRemesh,
            Deterministic: true);

        var baseCage = _remesher.Remesh(remeshTarget, qrOpts, cancellationToken);
        progress?.Report(("remeshing", 1.0));
        cancellationToken.ThrowIfCancellationRequested();

        // 4. Outer cage hygiene: untangle salvageable darts first, then prune truly folded border flaps/overlaps
        QuadMeshQuality.UntangleQuadMesh(baseCage, remeshIndex, passes: 10, cancellationToken, badScoreThreshold: 0.20, maxDihedralDeg: 130.0);
        baseCage = QuadMeshQuality.PruneFoldedBoundaryQuads(baseCage);
        baseCage = QuadMeshQuality.PruneOuterSelfIntersections(baseCage);
        baseCage = QuadMeshQuality.PruneRemainingBoundaryDarts(baseCage);
        QuadMeshQuality.UntangleQuadMesh(baseCage, remeshIndex, passes: 6, cancellationToken, badScoreThreshold: 0.15, maxDihedralDeg: 130.0);

        // Detect sharp styling creases on the clean quad cage (above HardCreaseAngleDeg)
        var hardCreases = baseCage.DetectCreaseEdges(options.HardCreaseAngleDeg);

        // 5. Anti-fold Catmull-Clark limit-surface shrinkwrap against cleaned scan
        progress?.Report(("fitting", 0.0));
        CageShrinkwrapFitter.Fit(
            baseCage,
            remeshTarget,
            remeshIndex,
            creaseEdges: hardCreases,
            iterations: 9,
            initialOmega: 0.78,
            lockBoundaryToTarget: baseCage.OpenEdgeCount > 0,
            cancellationToken: cancellationToken);

        // Post-fit outer hygiene: touch ONLY actual residual O-O overlaps or folded Bezier quads
        // (zero blast radius on already-fitted bumper panels). Keep the exact hardCreases set used
        // during shrinkwrap so Catmull-Clark limit positions stay locked on the scan; only re-detect
        // and do a short re-fit if topology actually changed.
        QuadMeshQuality.RelaxOuterSelfIntersections(baseCage, passes: 4);
        int quadsBeforePostPrune = baseCage.Quads.Length;
        baseCage = QuadMeshQuality.PrunePostFitOuterDefects(baseCage, hardCreases, options.HardCreaseAngleDeg);
        if (baseCage.Quads.Length != quadsBeforePostPrune)
        {
            hardCreases = baseCage.DetectCreaseEdges(options.HardCreaseAngleDeg);
            CageShrinkwrapFitter.Fit(
                baseCage,
                remeshTarget,
                remeshIndex,
                creaseEdges: hardCreases,
                iterations: 3,
                initialOmega: 0.55,
                lockBoundaryToTarget: baseCage.OpenEdgeCount > 0,
                cancellationToken: cancellationToken);
        }
        QuadMeshQuality.RelaxFoldedBezierQuads(baseCage, hardCreases, passes: 6);
        progress?.Report(("fitting", 0.7));
        cancellationToken.ThrowIfCancellationRequested();

        // 6. Solidification (either automatic for thin-walled closed scans OR explicit --thicken on open scans)
        QuadMesh finalCage = baseCage;
        HashSet<(int, int)> finalCreases = hardCreases;
        bool expectSolid;
        double? appliedThickness = null;
        int[]? quadGroupIds = null;
        SpatialSurfaceIndex? innerIndex = null;
        int outerQuadCount = baseCage.Quads.Length;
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
            outerQuadCount = solid.OuterQuadCount;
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
            outerQuadCount = solid.OuterQuadCount;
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

        // 7. Pack maximal M x N regular quad grids into smooth multi-span bicubic NURBS patches
        progress?.Report(("surfacing", 0.0));
        var evaluator = new CatmullClarkBezierEvaluator(finalCage, finalCreases);
        var patches = PatchPacker.Pack(finalCage, evaluator, finalCreases, quadGroupIds);

        // Select exact scan target for interior control-pole refit per patch (never refit synthetic offset/rim walls!)
        // On thickened open scans (syntheticInnerWall), skip interior pole refit after solidification because
        // CageSolidifier adaptively thins narrow concave gaps down to ~0.1 mm and post-hoc outer pole shifts
        // could graze the opposing offset wall in Parasolid booleans.
        Func<PackedPatch, SpatialSurfaceIndex?>? refitSelector = null;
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
        }

        // On solidified thin walls, cap interior pole shift cleanly below wall thickness so refit never
        // introduces outer/inner wall grazing while preserving tight scan fidelity on smooth panels.
        double? maxRefitShift = appliedThickness.HasValue
            ? Math.Min(appliedThickness.Value * 0.22, 0.65)
            : null;

        var nurbsBuild = SubdToNurbsBuilder.BuildPackedFaces(
            finalCage, evaluator, patches, refitSelector, cancellationToken, maxRefitShift);
        progress?.Report(("surfacing", 1.0));
        cancellationToken.ThrowIfCancellationRequested();

        // 8. Sew into valid B-Rep, export STEP/IGES, round-trip verify, measure two-way deviation
        progress?.Report(("exporting", 0.0));
        var assembled = FreeformBrepAssembler.AssembleExportAndVerify(
            nurbsBuild.Faces,
            expectSolid: expectSolid,
            outputPath: outputPath,
            referenceMesh: cleaned,
            referenceIndex: fullIndex,
            measureOnlyAgainstReferenceMesh: !syntheticInnerWall,
            secondaryIgesPath: secondaryIgesPath,
            cancellationToken: cancellationToken,
            verifyArtifacts: verifyArtifacts,
            verifyFaceLimit: verifyFaceLimit);

        if (!string.IsNullOrWhiteSpace(previewPath))
        {
            try
            {
                Meshsmith.Core.Export.PreviewMeshWriter.WriteFromShape(assembled.Shape, previewPath, cleaned.Diagonal);
            }
            catch
            {
                // Preview generation is best-effort and must never fail a completed conversion.
            }
        }
        GC.KeepAlive(assembled.Shape);
        progress?.Report(("exporting", 1.0));

        return new FreeformResult(
            QuadCount: finalCage.Quads.Length,
            NurbsFaceCount: assembled.FaceCount,
            FailedFaces: nurbsBuild.FailedFaces,
            InternalKnotsRemoved: nurbsBuild.InternalKnotsRemoved,
            PatchesRefitted: nurbsBuild.PatchesRefitted,
            FreeEdgeCount: assembled.FreeEdgeCount,
            SolidCount: assembled.SolidCount,
            IsSolid: assembled.IsSolid,
            IsValid: assembled.IsValid,
            ThinWallDetected: isThinWall,
            AppliedThicknessMm: appliedThickness,
            SurfaceAreaMm2: assembled.SurfaceAreaMm2,
            VolumeMm3: assembled.VolumeMm3,
            OriginalAreaMm2: origArea,
            CleanReport: cleanReport,
            Deviation: assembled.Deviation,
            Artifact: assembled.Artifact,
            EdgeCount: assembled.EdgeCount,
            ExpectedSolid: expectSolid,
            FaceSummaries: assembled.FaceSummaries);
    }

    private static int[] BuildWallGroups(CageSolidifier.SolidifiedCage solid)
    {
        var groups = new int[solid.Cage.Quads.Length];
        for (int i = 0; i < solid.OuterQuadCount; i++) groups[i] = 0;
        for (int i = 0; i < solid.InnerQuadCount; i++) groups[solid.OuterQuadCount + i] = 1;
        for (int i = solid.OuterQuadCount + solid.InnerQuadCount; i < groups.Length; i++) groups[i] = 2;
        return groups;
    }

    private static double TotalArea(MeshData mesh)
    {
        double a = 0;
        for (int t = 0; t < mesh.TriangleCount; t++) a += mesh.Area(t);
        return a;
    }
}
