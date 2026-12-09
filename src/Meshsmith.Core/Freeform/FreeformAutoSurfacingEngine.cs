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
        string? secondaryIgesPath = null)
    {
        options ??= new FreeformOptions();
        cancellationToken.ThrowIfCancellationRequested();

        // 1. Clean raw scan (drop floating islands, resolve non-manifold, fill small pinholes, bilateral denoise)
        progress?.Report(("cleaning", 0.0));
        var cleanOpts = new ScanCleanOptions(
            MinComponentAreaRatio: options.MinComponentAreaRatio,
            MaxHolePerimeterMm: options.MaxHolePerimeterMm,
            DenoiseIterations: options.DenoiseIterations,
            CreaseAngleDeg: options.CreaseAngleDeg,
            AutoAlign: options.AutoAlign);

        var (cleaned, cleanReport) = ScanCleaner.Clean(weldedMesh, cleanOpts, cancellationToken);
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

        // 4. Detect sharp styling creases on the quad cage (above HardCreaseAngleDeg)
        var hardCreases = baseCage.DetectCreaseEdges(options.HardCreaseAngleDeg);

        // 5. Catmull-Clark limit-surface shrinkwrap against cleaned scan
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
        Func<PackedPatch, SpatialSurfaceIndex?>? refitSelector = null;
        if (options.RefitInteriorPoles)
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

        var nurbsBuild = SubdToNurbsBuilder.BuildPackedFaces(
            finalCage, evaluator, patches, refitSelector, cancellationToken);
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
            cancellationToken: cancellationToken);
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
            Artifact: assembled.Artifact);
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
