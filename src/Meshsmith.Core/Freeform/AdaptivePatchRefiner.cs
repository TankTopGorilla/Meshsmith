using Meshsmith.Core.Geometry;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Summary of a deviation-driven adaptive local NURBS patch refinement pass performed prior
/// to OCCT B-Rep materialization and sewing.
/// </summary>
public sealed record AdaptiveRefinementResult(
    int PatchesEvaluated,
    int OutlierPatchesDetected,
    int PatchesRefined,
    int PatchesReverted,
    int MatchedNeighborSeamInsertions,
    int PassesExecuted,
    double TargetToleranceMm,
    double BeforeMaxPatchP95Mm,
    double AfterMaxPatchP95Mm);

/// <summary>
/// Deviation-driven adaptive local NURBS patch refiner operating purely on in-memory bicubic
/// B-spline control grids (<see cref="FairPatchGridSet"/>) before final OCCT B-Rep assembly:
/// 1) Evaluates per-patch P95 scan deviation in parallel (pure C#, zero OCCT calls),
/// 2) Identifies ONLY outlier macro-patches exceeding the calibrated scale-safe tolerance
///    (conservatively capped so flat/accurate patches stay untouched and face count stays lean),
/// 3) Enriches outlier patches via simple (<c>mult == 1</c>) degree-3 uniform span-midpoint knot
///    insertion and Jacobi-PCG interior pole refitting with foldback, opposite-wall clearance, and
///    real P95 improvement guards (reverting any patch that fails),
/// 4) Propagates exact matched boundary knot insertions (<c>mult == 1</c>) across shared seams so
///    neighboring patches share bit-identical boundary knots and control points (preserving exact
///    G⁰ watertightness and strictly <c>C1Mult2InternalKnots == 0</c>).
/// </summary>
public static class AdaptivePatchRefiner
{
    private const int MaxInteriorFreePoles = 1225; // 35 x 35, matching JacobiPcgFairSolver verified max
    private const int MaxKnotSpansPerAxis = 64;
    private const double MinP95ImprovementRatio = 0.95; // Require >= 5% P95 drop to keep enrichment

    /// <summary>
    /// Computes the calibrated scale-safe target P95 deviation tolerance in millimetres
    /// (<c>Math.Max(0.0008 * diag, 0.08)</c> mm for scans with diagonal &gt;= 50 mm, proportionally
    /// scaled for smaller models).
    /// </summary>
    public static double DefaultTargetToleranceMm(double meshDiagonal)
    {
        if (!double.IsFinite(meshDiagonal) || meshDiagonal <= 1e-6)
            return 0.08;
        double scaleFactor = Math.Min(1.0, meshDiagonal / 50.0);
        return Math.Max(0.0008 * meshDiagonal, 0.08 * scaleFactor);
    }

    /// <summary>
    /// Evaluates pure-C# surface-to-scan deviation percentiles (Median, P95, Max in mm) on a single
    /// <see cref="FairPatchGrid"/> without touching OCCT.
    /// </summary>
    public static (double MedianMm, double P95Mm, double MaxMm) EvaluatePatchDeviation(
        FairPatchGrid grid,
        SpatialSurfaceIndex targetIndex)
    {
        ArgumentNullException.ThrowIfNull(grid);
        ArgumentNullException.ThrowIfNull(targetIndex);
        return FairNurbsSurfaceFitter.ComputePatchDeviationStats(grid, targetIndex);
    }

    /// <summary>
    /// Evaluates per-patch P95 deviation across <paramref name="gridSet"/>, adaptively enriches
    /// outlier patches via degree-3 <c>mult == 1</c> knot insertion + Jacobi-PCG interior refit,
    /// and propagates exact matched boundary knot insertions across shared seams.
    /// </summary>
    public static AdaptiveRefinementResult RefineOutlierPatches(
        FairPatchGridSet gridSet,
        Func<PackedPatch, SpatialSurfaceIndex?> targetSelector,
        double? targetToleranceMm = null,
        int maxPasses = 1,
        double? maxRefitShiftMm = null,
        double fairnessWeight = 0.005,
        Func<PackedPatch, SpatialSurfaceIndex?>? oppositeWallSelector = null,
        double minOppositeWallClearanceMm = 0.0,
        double maxOutlierFraction = 0.20,
        int maxOutliersPerPass = 40,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(gridSet);
        ArgumentNullException.ThrowIfNull(targetSelector);
        cancellationToken.ThrowIfCancellationRequested();

        int nPatches = gridSet.Grids.Length;
        double diag = ComputeQuadMeshDiagonal(gridSet.QuadMesh);
        double tolMm = targetToleranceMm is > 0.0 && double.IsFinite(targetToleranceMm.Value)
            ? targetToleranceMm.Value
            : DefaultTargetToleranceMm(diag);

        if (nPatches == 0 || maxPasses <= 0)
        {
            return new AdaptiveRefinementResult(
                PatchesEvaluated: 0,
                OutlierPatchesDetected: 0,
                PatchesRefined: 0,
                PatchesReverted: 0,
                MatchedNeighborSeamInsertions: 0,
                PassesExecuted: 0,
                TargetToleranceMm: tolMm,
                BeforeMaxPatchP95Mm: 0.0,
                AfterMaxPatchP95Mm: 0.0);
        }

        var (fullSeams, partialSeams, staggeredSeams) =
            FairNurbsSurfaceFitter.DiscoverAllMacroSeams(gridSet.QuadMesh, gridSet.Patches);

        int PatchGroup(PackedPatch p) =>
            gridSet.QuadGroupIds is not null ? gridSet.QuadGroupIds[p.Cells[0, 0].Quad] : -1;

        var targets = new SpatialSurfaceIndex?[nPatches];
        int evaluatedCount = 0;
        for (int i = 0; i < nPatches; i++)
        {
            var patch = gridSet.Patches[i];
            if (gridSet.TwoPhaseWalls && PatchGroup(patch) == 2) continue; // never refine unrefitted rim strips
            targets[i] = targetSelector(patch);
            if (targets[i] is not null) evaluatedCount++;
        }

        if (evaluatedCount == 0)
        {
            return new AdaptiveRefinementResult(
                PatchesEvaluated: 0,
                OutlierPatchesDetected: 0,
                PatchesRefined: 0,
                PatchesReverted: 0,
                MatchedNeighborSeamInsertions: 0,
                PassesExecuted: 0,
                TargetToleranceMm: tolMm,
                BeforeMaxPatchP95Mm: 0.0,
                AfterMaxPatchP95Mm: 0.0);
        }

        int totalOutliersDetected = 0;
        int totalRefined = 0;
        int totalReverted = 0;
        int totalNeighborSeamInserts = 0;
        int passesExecuted = 0;
        double initialMaxP95 = 0.0;
        double finalMaxP95 = 0.0;

        int maxCap = Math.Min(
            Math.Max(1, maxOutliersPerPass),
            Math.Max(1, (int)Math.Ceiling(evaluatedCount * Math.Clamp(maxOutlierFraction, 0.01, 1.0))));

        double scaleFactor = gridSet.ScaleFactor;
        double outerClearMm = scaleFactor < 1.0
            ? Math.Min(0.35 * scaleFactor, minOppositeWallClearanceMm * 0.78)
            : 0.35;
        double innerClearMm = scaleFactor < 1.0
            ? Math.Min(0.45 * scaleFactor, minOppositeWallClearanceMm)
            : 0.45;

        for (int pass = 0; pass < maxPasses; pass++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            passesExecuted++;

            // 1. Evaluate per-patch deviation in parallel (pure C# only)
            var beforeMed = new double[nPatches];
            var beforeP95 = new double[nPatches];
            JacobiPcgFairSolver.ExecuteParallelDeterministic(nPatches, i =>
            {
                var tgt = targets[i];
                if (tgt is null) return;
                var stats = FairNurbsSurfaceFitter.ComputePatchDeviationStats(gridSet.Grids[i], tgt);
                beforeMed[i] = stats.MedianMm;
                beforeP95[i] = stats.P95Mm;
            }, cancellationToken);

            double passMaxP95 = 0.0;
            var outlierCandidates = new List<(int PatchIdx, double P95)>();
            for (int i = 0; i < nPatches; i++)
            {
                if (targets[i] is null) continue;
                if (beforeP95[i] > passMaxP95) passMaxP95 = beforeP95[i];
                if (beforeP95[i] > tolMm && CanEnrichGrid(gridSet.Grids[i], out _, out _))
                    outlierCandidates.Add((i, beforeP95[i]));
            }

            if (pass == 0) initialMaxP95 = passMaxP95;
            finalMaxP95 = passMaxP95;

            if (outlierCandidates.Count == 0)
                break;

            // Deterministic worst-first selection capped at conservative budget
            outlierCandidates.Sort((a, b) =>
            {
                int cmp = b.P95.CompareTo(a.P95);
                return cmp != 0 ? cmp : a.PatchIdx.CompareTo(b.PatchIdx);
            });
            int selectedCount = Math.Min(outlierCandidates.Count, maxCap);
            totalOutliersDetected += selectedCount;

            // 2 & 3. Refine selected outlier patches and commit accepted refinements.
            // When TwoPhaseWalls is active, run outer (grp == 0) against innerIdx and commit first,
            // rebuild outerIdx from the updated grids, then refine+commit inner (grp == 1) against
            // the refreshed outerIdx before propagating matched boundary knots.
            var acceptedInserts = new Dictionary<int, (double[] InsU, double[] InsV)>();
            int passAccepted = 0;

            void RunSubPhase(
                IReadOnlyList<int> candidateIndices,
                SpatialSurfaceIndex? oppIdxForPhase,
                double oppClearForPhase,
                SpatialSurfaceIndex? rimIdxForPhase)
            {
                if (candidateIndices.Count == 0) return;

                var results = new OutlierCandidateResult[candidateIndices.Count];
                JacobiPcgFairSolver.ExecuteParallelDeterministic(candidateIndices.Count, subIdx =>
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    int pi = outlierCandidates[candidateIndices[subIdx]].PatchIdx;
                    var grid = gridSet.Grids[pi];
                    var patch = grid.Patch;
                    var tgt = targets[pi]!;

                    if (!CanEnrichGrid(grid, out bool refineU, out bool refineV))
                        return;

                    var (enrichedPoles, enrichedU, enrichedV, insU, insV) =
                        JacobiPcgFairSolver.InsertSpanMidpoints(grid.Poles, grid.FlatU, grid.FlatV, refineU, refineV);
                    if (insU.Length == 0 && insV.Length == 0)
                        return;

                    SpatialSurfaceIndex? actualOppIdx = oppIdxForPhase;
                    double actualOppClear = actualOppIdx is not null ? oppClearForPhase : 0.0;

                    var oppWall = actualOppIdx is not null ? null : oppositeWallSelector?.Invoke(patch);
                    var (refitted, solvedPoles) = FairNurbsSurfaceFitter.RefitInteriorPolesPure(
                        enrichedPoles, enrichedU, enrichedV,
                        patch.M, patch.N, tgt,
                        maxRefitShiftMm, fairnessWeight,
                        oppWall, minOppositeWallClearanceMm,
                        actualOppIdx, actualOppClear,
                        rimIdxForPhase, scaleFactor, cancellationToken);

                    if (!refitted)
                        return;

                    if (FairNurbsSurfaceFitter.PoleGridHasNormalFoldGeneral(solvedPoles, patch.M, patch.N, enrichedU, enrichedV))
                        return;

                    if (actualOppIdx is not null && actualOppClear > 0.0 &&
                        FairNurbsSurfaceFitter.PoleGridViolatesOppositeWallGeneral(
                            enrichedPoles, solvedPoles, patch.M, patch.N, enrichedU, enrichedV,
                            actualOppIdx, actualOppClear, scaleFactor))
                    {
                        return;
                    }

                    var afterStats = FairNurbsSurfaceFitter.ComputePatchDeviationStats(
                        solvedPoles, patch.M, patch.N, enrichedU, enrichedV, tgt);

                    bool improved = afterStats.P95Mm < beforeP95[pi] * MinP95ImprovementRatio
                                 && afterStats.MedianMm <= beforeMed[pi] * 1.05 + 0.01 * scaleFactor;
                    if (!improved)
                        return;

                    results[subIdx] = new OutlierCandidateResult(
                        Accepted: true,
                        PatchIdx: pi,
                        Poles: solvedPoles,
                        FlatU: enrichedU,
                        FlatV: enrichedV,
                        InsertedU: insU,
                        InsertedV: insV,
                        AfterP95Mm: afterStats.P95Mm);
                }, cancellationToken);

                for (int subIdx = 0; subIdx < candidateIndices.Count; subIdx++)
                {
                    var r = results[subIdx];
                    if (!r.Accepted)
                    {
                        totalReverted++;
                        continue;
                    }

                    var grid = gridSet.Grids[r.PatchIdx];
                    grid.Poles = r.Poles!;
                    grid.FlatU = r.FlatU!;
                    grid.FlatV = r.FlatV!;
                    grid.Refitted = true;
                    grid.AdaptivelyRefined = true;
                    beforeP95[r.PatchIdx] = r.AfterP95Mm;
                    acceptedInserts[r.PatchIdx] = (r.InsertedU!, r.InsertedV!);
                    passAccepted++;
                    totalRefined++;
                }
            }

            if (gridSet.TwoPhaseWalls)
            {
                var outerCandidates = new List<int>(selectedCount);
                var innerCandidates = new List<int>(selectedCount);
                var otherCandidates = new List<int>();
                for (int idx = 0; idx < selectedCount; idx++)
                {
                    int grp = PatchGroup(gridSet.Patches[outlierCandidates[idx].PatchIdx]);
                    if (grp == 0) outerCandidates.Add(idx);
                    else if (grp == 1) innerCandidates.Add(idx);
                    else otherCandidates.Add(idx);
                }

                var rimIdx = FairNurbsSurfaceFitter.BuildSampledPoleGridIndexGeneral(gridSet.Grids, p => PatchGroup(p) == 2);
                if (outerCandidates.Count > 0)
                {
                    var innerIdx = FairNurbsSurfaceFitter.BuildSampledPoleGridIndexGeneral(gridSet.Grids, p => PatchGroup(p) == 1);
                    RunSubPhase(outerCandidates, innerIdx, outerClearMm, rimIdx);
                }

                if (innerCandidates.Count > 0)
                {
                    var outerIdx = FairNurbsSurfaceFitter.BuildSampledPoleGridIndexGeneral(gridSet.Grids, p => PatchGroup(p) == 0);
                    RunSubPhase(innerCandidates, outerIdx, innerClearMm, rimIdx);
                }

                if (otherCandidates.Count > 0)
                {
                    RunSubPhase(otherCandidates, null, 0.0, rimIdx);
                }
            }
            else
            {
                var allCandidates = new int[selectedCount];
                for (int idx = 0; idx < selectedCount; idx++) allCandidates[idx] = idx;
                RunSubPhase(allCandidates, null, 0.0, null);
            }

            if (passAccepted == 0)
                break;

            totalNeighborSeamInserts += PropagateMatchedBoundaryKnots(
                gridSet, fullSeams, partialSeams, staggeredSeams, acceptedInserts);

            double afterMax = 0.0;
            for (int i = 0; i < nPatches; i++)
            {
                if (targets[i] is not null && beforeP95[i] > afterMax)
                    afterMax = beforeP95[i];
            }
            finalMaxP95 = afterMax;
        }

        return new AdaptiveRefinementResult(
            PatchesEvaluated: evaluatedCount,
            OutlierPatchesDetected: totalOutliersDetected,
            PatchesRefined: totalRefined,
            PatchesReverted: totalReverted,
            MatchedNeighborSeamInsertions: totalNeighborSeamInserts,
            PassesExecuted: passesExecuted,
            TargetToleranceMm: tolMm,
            BeforeMaxPatchP95Mm: initialMaxP95,
            AfterMaxPatchP95Mm: finalMaxP95);
    }

    private readonly record struct OutlierCandidateResult(
        bool Accepted,
        int PatchIdx,
        Vec3[,]? Poles,
        double[]? FlatU,
        double[]? FlatV,
        double[]? InsertedU,
        double[]? InsertedV,
        double AfterP95Mm);

    private static bool CanEnrichGrid(FairPatchGrid grid, out bool refineU, out bool refineV)
    {
        int curSpansU = Math.Max(1, grid.Poles.GetLength(0) - 3);
        int curSpansV = Math.Max(1, grid.Poles.GetLength(1) - 3);

        bool canU = curSpansU * 2 <= MaxKnotSpansPerAxis;
        bool canV = curSpansV * 2 <= MaxKnotSpansPerAxis;

        int bothFree = Math.Max(1, curSpansU * 2 - 1) * Math.Max(1, curSpansV * 2 - 1);
        if (canU && canV && bothFree <= MaxInteriorFreePoles)
        {
            refineU = true;
            refineV = true;
            return true;
        }

        int onlyUFree = Math.Max(1, curSpansU * 2 - 1) * Math.Max(1, curSpansV - 1);
        int onlyVFree = Math.Max(1, curSpansU - 1) * Math.Max(1, curSpansV * 2 - 1);
        bool okU = canU && onlyUFree <= MaxInteriorFreePoles;
        bool okV = canV && onlyVFree <= MaxInteriorFreePoles;

        if (okU && okV)
        {
            refineU = curSpansU <= curSpansV;
            refineV = !refineU;
            return true;
        }
        if (okU) { refineU = true; refineV = false; return true; }
        if (okV) { refineU = false; refineV = true; return true; }

        refineU = false;
        refineV = false;
        return false;
    }

    /// <summary>
    /// Propagates exact matched degree-3 simple (<c>mult == 1</c>) knot insertions from accepted
    /// outlier patches across all shared macro-seams to adjacent neighbor patches via Boehm knot
    /// insertion (leaving neighbor geometry bit-for-bit identical while ensuring identical boundary
    /// knot vectors and control poles across every seam).
    /// </summary>
    private static int PropagateMatchedBoundaryKnots(
        FairPatchGridSet gridSet,
        List<FairNurbsSurfaceFitter.FullSeam> fullSeams,
        List<FairNurbsSurfaceFitter.PartialSeam> partialSeams,
        List<FairNurbsSurfaceFitter.StaggeredSeam> staggeredSeams,
        Dictionary<int, (double[] InsU, double[] InsV)> acceptedInserts)
    {
        int insertedCount = 0;

        static double[] KnotsForSide(int side, (double[] InsU, double[] InsV) ins) =>
            (side == 0 || side == 2) ? ins.InsU : ins.InsV;

        void TryInsertOnNeighborSide(int targetPatch, int targetSide, double knotVal)
        {
            var g = gridSet.Grids[targetPatch];
            bool alongU = (targetSide == 0 || targetSide == 2);
            int curSpans = alongU ? (g.Poles.GetLength(0) - 3) : (g.Poles.GetLength(1) - 3);
            if (curSpans >= MaxKnotSpansPerAxis) return;

            if (alongU)
            {
                if (JacobiPcgFairSolver.TryInsertUniqueUKnot(g.Poles, g.FlatU, knotVal, out var np, out var nf))
                {
                    g.Poles = np;
                    g.FlatU = nf;
                    insertedCount++;
                }
            }
            else
            {
                if (JacobiPcgFairSolver.TryInsertUniqueVKnot(g.Poles, g.FlatV, knotVal, out var np, out var nf))
                {
                    g.Poles = np;
                    g.FlatV = nf;
                    insertedCount++;
                }
            }
        }

        // 1. 1-to-1 full seams
        foreach (var seam in fullSeams)
        {
            if (acceptedInserts.TryGetValue(seam.PatchA, out var insA))
            {
                foreach (double tA in KnotsForSide(seam.SideA, insA))
                {
                    double tAligned = seam.RevA ? (seam.Span - tA) : tA;
                    double tB = seam.RevB ? (seam.Span - tAligned) : tAligned;
                    TryInsertOnNeighborSide(seam.PatchB, seam.SideB, tB);
                }
            }

            if (acceptedInserts.TryGetValue(seam.PatchB, out var insB))
            {
                foreach (double tB in KnotsForSide(seam.SideB, insB))
                {
                    double tAligned = seam.RevB ? (seam.Span - tB) : tB;
                    double tA = seam.RevA ? (seam.Span - tAligned) : tAligned;
                    TryInsertOnNeighborSide(seam.PatchA, seam.SideA, tA);
                }
            }
        }

        // 2. Partial T-junction seams
        foreach (var pSeam in partialSeams)
        {
            var pLong = gridSet.Patches[pSeam.LongPatch];
            int spanLong = (pSeam.LongSide == 0 || pSeam.LongSide == 2) ? pLong.M : pLong.N;

            if (acceptedInserts.TryGetValue(pSeam.ShortPatch, out var insShort))
            {
                foreach (double tShort in KnotsForSide(pSeam.ShortSide, insShort))
                {
                    double tAligned = pSeam.RevShort ? (pSeam.Span - tShort) : tShort;
                    double tLongRaw = pSeam.OffsetOnLong + tAligned;
                    double tLong = pSeam.RevLong ? (spanLong - tLongRaw) : tLongRaw;
                    TryInsertOnNeighborSide(pSeam.LongPatch, pSeam.LongSide, tLong);
                }
            }

            if (acceptedInserts.TryGetValue(pSeam.LongPatch, out var insLong))
            {
                foreach (double tLong in KnotsForSide(pSeam.LongSide, insLong))
                {
                    double tLongAligned = pSeam.RevLong ? (spanLong - tLong) : tLong;
                    if (tLongAligned <= pSeam.OffsetOnLong + 1e-6 || tLongAligned >= pSeam.OffsetOnLong + pSeam.Span - 1e-6)
                        continue;
                    double tShortAligned = tLongAligned - pSeam.OffsetOnLong;
                    double tShort = pSeam.RevShort ? (pSeam.Span - tShortAligned) : tShortAligned;
                    TryInsertOnNeighborSide(pSeam.ShortPatch, pSeam.ShortSide, tShort);
                }
            }
        }

        // 3. Staggered partial overlaps
        foreach (var st in staggeredSeams)
        {
            if (acceptedInserts.TryGetValue(st.PatchA, out var insA))
            {
                foreach (double tA in KnotsForSide(st.SideA, insA))
                {
                    if (tA <= st.OffsetA + 1e-6 || tA >= st.OffsetA + st.Span - 1e-6) continue;
                    double tLoc = tA - st.OffsetA;
                    double tB = st.RevB ? (st.OffsetBMin + st.Span - tLoc) : (st.OffsetBMin + tLoc);
                    TryInsertOnNeighborSide(st.PatchB, st.SideB, tB);
                }
            }

            if (acceptedInserts.TryGetValue(st.PatchB, out var insB))
            {
                foreach (double tB in KnotsForSide(st.SideB, insB))
                {
                    if (tB <= st.OffsetBMin + 1e-6 || tB >= st.OffsetBMin + st.Span - 1e-6) continue;
                    double tLoc = st.RevB ? (st.OffsetBMin + st.Span - tB) : (tB - st.OffsetBMin);
                    double tA = st.OffsetA + tLoc;
                    TryInsertOnNeighborSide(st.PatchA, st.SideA, tA);
                }
            }
        }

        return insertedCount;
    }

    private static double ComputeQuadMeshDiagonal(QuadMesh qm)
    {
        if (qm.Vertices.Length == 0) return 100.0;
        double minX = double.MaxValue, minY = double.MaxValue, minZ = double.MaxValue;
        double maxX = double.MinValue, maxY = double.MinValue, maxZ = double.MinValue;
        bool any = false;
        for (int i = 0; i < qm.Vertices.Length; i++)
        {
            if (!qm.VertexUsed[i]) continue;
            var v = qm.Vertices[i];
            if (!v.IsFinite) continue;
            any = true;
            if (v.X < minX) minX = v.X;
            if (v.Y < minY) minY = v.Y;
            if (v.Z < minZ) minZ = v.Z;
            if (v.X > maxX) maxX = v.X;
            if (v.Y > maxY) maxY = v.Y;
            if (v.Z > maxZ) maxZ = v.Z;
        }
        if (!any) return 100.0;
        double dx = maxX - minX, dy = maxY - minY, dz = maxZ - minZ;
        double diag = Math.Sqrt(dx * dx + dy * dy + dz * dz);
        return double.IsFinite(diag) && diag > 1e-6 ? diag : 100.0;
    }
}
