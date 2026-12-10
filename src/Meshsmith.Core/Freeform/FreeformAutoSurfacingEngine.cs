using Meshsmith.Core.Mesh;
using Occt;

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
        // round-trip verify, measure two-way deviation, and write worker preview.
        progress?.Report(("exporting", 0.0));
        var assembled = FreeformBrepAssembler.AssembleExportAndVerify(
            allFaces,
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
            FaceSummaries: assembled.FaceSummaries);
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

        // 3. Deterministic field-aligned quad remeshing
        progress?.Report(("remeshing", 0.0));
        var qrOpts = new QuadRemeshOptions(
            TargetQuadCount: targetQuads,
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

        // 7. Pack maximal M x N regular quad grids into smooth multi-span bicubic NURBS patches
        progress?.Report(("surfacing", 0.0));
        var evaluator = new CatmullClarkBezierEvaluator(finalCage, finalCreases);
        var patches = PatchPacker.Pack(finalCage, evaluator, finalCreases, quadGroupIds);

        // Select exact scan target for interior control-pole refit per patch (never refit synthetic offset/rim walls!)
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

        return new ComponentSurfacingOutput(
            Faces: nurbsBuild.Faces,
            QuadCount: finalCage.Quads.Length,
            FailedFaces: nurbsBuild.FailedFaces,
            InternalKnotsRemoved: nurbsBuild.InternalKnotsRemoved,
            PatchesRefitted: nurbsBuild.PatchesRefitted,
            ThinWallDetected: isThinWall,
            AppliedThicknessMm: appliedThickness,
            SyntheticInnerWall: syntheticInnerWall,
            ExpectSolid: expectSolid);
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

    private static double TotalArea(MeshData mesh)
    {
        double a = 0;
        for (int t = 0; t < mesh.TriangleCount; t++) a += mesh.Area(t);
        return a;
    }
}
