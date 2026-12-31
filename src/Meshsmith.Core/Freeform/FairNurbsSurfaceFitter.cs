using Meshsmith.Core.Geometry;
using OCC.Core.BRepBuilderAPI;
using OCC.Core.BRepCheck;
using OCC.Core.Geom;
using OCC.Core.TColStd;
using OCC.Core.TColgp;
using OCC.Core.TopoDS;
using OCC.Core.gp;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Pure-C# bicubic B-spline patch representation (control poles + clamped flat knot vectors)
/// shared between <see cref="FairNurbsSurfaceFitter"/> and <see cref="AdaptivePatchRefiner"/>
/// before final OCCT B-Rep materialization.
/// </summary>
public sealed class FairPatchGrid
{
    public required PackedPatch Patch { get; init; }
    public required Vec3[,] Poles { get; set; }
    public required double[] FlatU { get; set; }
    public required double[] FlatV { get; set; }
    public required Vec3[,] PreRefitPoles { get; init; }
    public Vec3[,]? PreG1Poles { get; init; }
    public bool Refitted { get; set; }
    public bool AdaptivelyRefined { get; set; }
}

/// <summary>
/// Complete pure-C# fair NURBS patch-grid collection constructed by
/// <see cref="FairNurbsSurfaceFitter.BuildFairPatchGrids"/> prior to optional adaptive local
/// refinement (<see cref="AdaptivePatchRefiner"/>) and OCCT B-Rep materialization.
/// </summary>
public sealed class FairPatchGridSet
{
    public required QuadMesh QuadMesh { get; init; }
    public required List<PackedPatch> Patches { get; init; }
    public required int[] QuadToPatch { get; init; }
    public required FairPatchGrid[] Grids { get; init; }
    public required HashSet<(int, int)> CreaseEdges { get; init; }
    public int[]? QuadGroupIds { get; init; }
    public required double ScaleFactor { get; init; }
    public required bool TwoPhaseWalls { get; init; }
    public required double MinOppositeWallClearanceMm { get; init; }
    public int TornCornersReleased { get; init; }
}

/// <summary>
/// Direct 100% C² Class-A fair bicubic B-spline surface fitter with coupled cross-seam G¹/G²
/// continuity (including torn-corner auto-release) and third divided-difference Coons-departure
/// regularized interior refitting solved in parallel via matrix-free pure-C# Jacobi-PCG:
/// 1) Computes shared smooth vertex normals and projects incident Catmull-Clark boundary end-handles
///    into each smooth vertex's common tangent plane,
/// 2) Verifies T-junction boundary curve conformity (&lt;= 2.5e-4 mm) and splits any non-conforming
///    T-junction patch into strictly 100% C² sub-patches (zero mult=2 knots),
/// 3) Fits every M x N patch directly as a single-piece C² degree 3x3 B-spline (nu=M+3, nv=N+3,
///    all internal knot multiplicities strictly 1) using separable 1D-U/1D-V fitting and bit-identical
///    canonical shared macro-boundary curves,
/// 4) Enforces cross-seam G¹ tangent-plane continuity across every smooth macro-seam (including
///    extraordinary valence != 4 stars and 1xN strips) by solving Greville normal-alignment systems
///    on the first interior pole rows, automatically releasing G¹ lock at any corner twisted &gt;= 30°,
/// 5) Refits strictly interior poles (nu &gt;= 5 &amp;&amp; nv &gt;= 5, boundary + G¹ rings 100% locked) via
///    4 Gauss-Newton passes minimizing data distance + third divided-difference Coons-departure
///    fairing with quartic-backoff empty-cell stabilization via matrix-free Jacobi-PCG.
/// </summary>
public static class FairNurbsSurfaceFitter
{
    private const double TJunctionTolMm = 2.5e-4;
    private const double SmoothSeamCosThreshold = 0.882947592858927; // cos(28 deg)
    private const double CornerTwistReleaseDeg = 30.0;
    private static readonly double CornerTwistReleaseCos = Math.Cos(CornerTwistReleaseDeg * Math.PI / 180.0);
    private const double MinRefitNormalDot = 0.25;

    private readonly struct VertexChainKey : IEquatable<VertexChainKey>
    {
        public readonly int[] Vertices;
        private readonly int _hash;

        public VertexChainKey(int[] vertices)
        {
            Vertices = vertices;
            var hc = new HashCode();
            for (int i = 0; i < vertices.Length; i++) hc.Add(vertices[i]);
            _hash = hc.ToHashCode();
        }

        public bool Equals(VertexChainKey other)
        {
            if (Vertices.Length != other.Vertices.Length) return false;
            for (int i = 0; i < Vertices.Length; i++)
                if (Vertices[i] != other.Vertices[i]) return false;
            return true;
        }

        public override bool Equals(object? obj) => obj is VertexChainKey other && Equals(other);
        public override int GetHashCode() => _hash;
    }

    internal sealed record FullSeam(
        int PatchA, int SideA, bool RevA,
        int PatchB, int SideB, bool RevB,
        int Span, int StartVertex, int EndVertex);

    internal sealed record PartialSeam(
        int LongPatch, int LongSide, bool RevLong, int OffsetOnLong,
        int ShortPatch, int ShortSide, bool RevShort,
        int Span);

    internal sealed record StaggeredSeam(
        int PatchA, int SideA, int OffsetA,
        int PatchB, int SideB, int OffsetBMin, bool RevB,
        int Span);

    public static SubdToNurbsBuilder.BuildResult BuildFairFaces(
        QuadMesh qm,
        CatmullClarkBezierEvaluator eval,
        IReadOnlyList<PackedPatch> patches,
        HashSet<(int, int)>? creaseEdges = null,
        Func<PackedPatch, SpatialSurfaceIndex?>? refitTargetSelector = null,
        double? maxRefitShiftMm = null,
        double fairnessWeight = 0.08,
        CancellationToken cancellationToken = default,
        Func<Vec3, Vec3>? boundaryPointProjector = null,
        Func<PackedPatch, SpatialSurfaceIndex?>? oppositeWallSelector = null,
        double minOppositeWallClearanceMm = 0.0,
        int[]? quadGroupIds = null,
        Action<double>? onProgress = null,
        Action<int>? onTornCornersReleased = null)
    {
        var gridSet = BuildFairPatchGrids(
            qm, eval, patches, creaseEdges, refitTargetSelector, maxRefitShiftMm,
            fairnessWeight, cancellationToken, boundaryPointProjector,
            oppositeWallSelector, minOppositeWallClearanceMm, quadGroupIds,
            onProgress is null ? null : frac => onProgress(frac * 0.80),
            onTornCornersReleased);

        return MaterializeFaces(
            gridSet,
            cancellationToken,
            onProgress is null ? null : frac => onProgress(0.80 + 0.20 * frac));
    }

    /// <summary>
    /// Pure-C# Class-A fair NURBS patch-grid builder (ZERO OCCT calls; safe to run parallel
    /// pure-C# Jacobi-PCG interior solves): builds master seams, resolves T-junctions, fits initial
    /// C² poles, runs coupled cross-seam G¹/G² fairing, and performs parallel Jacobi-PCG interior refit.
    /// </summary>
    public static FairPatchGridSet BuildFairPatchGrids(
        QuadMesh qm,
        CatmullClarkBezierEvaluator eval,
        IReadOnlyList<PackedPatch> patches,
        HashSet<(int, int)>? creaseEdges = null,
        Func<PackedPatch, SpatialSurfaceIndex?>? refitTargetSelector = null,
        double? maxRefitShiftMm = null,
        double fairnessWeight = 0.08,
        CancellationToken cancellationToken = default,
        Func<Vec3, Vec3>? boundaryPointProjector = null,
        Func<PackedPatch, SpatialSurfaceIndex?>? oppositeWallSelector = null,
        double minOppositeWallClearanceMm = 0.0,
        int[]? quadGroupIds = null,
        Action<double>? onProgress = null,
        Action<int>? onTornCornersReleased = null,
        bool enableG2Fairing = true)
    {
        ArgumentNullException.ThrowIfNull(qm);
        ArgumentNullException.ThrowIfNull(eval);
        ArgumentNullException.ThrowIfNull(patches);
        cancellationToken.ThrowIfCancellationRequested();

        var creases = creaseEdges ?? [];
        double scaleFactor = ComputeScaleFactor(qm);
        bool twoPhaseWalls = quadGroupIds is not null && minOppositeWallClearanceMm > 0.0;

        if (patches.Count == 0)
        {
            return new FairPatchGridSet
            {
                QuadMesh = qm,
                Patches = [],
                QuadToPatch = [],
                Grids = [],
                CreaseEdges = creases,
                QuadGroupIds = quadGroupIds,
                ScaleFactor = scaleFactor,
                TwoPhaseWalls = twoPhaseWalls,
                MinOppositeWallClearanceMm = minOppositeWallClearanceMm,
                TornCornersReleased = 0
            };
        }

        double lastProgress = 0.0;
        void EmitProgress(double frac, bool force = false)
        {
            if (onProgress is null) return;
            double clamped = Math.Clamp(frac, 0.0, 1.0);
            if (clamped > lastProgress && (force || clamped - lastProgress >= 0.02))
            {
                lastProgress = clamped;
                onProgress(clamped);
            }
        }

        var smoothVerts = PrecomputeSmoothVertexData(qm, eval, creases, boundaryPointProjector);
        cancellationToken.ThrowIfCancellationRequested();
        var projMatrixCache = new Dictionary<int, double[,]>();
        var flatKnotCache = new Dictionary<int, double[]>();

        // 0. Build Maximal Master Seam Chains & fit ONE canonical 100% C2 interpolating cubic B-spline
        //    per chain so every T-junction sub-curve matches the master curve to ~1e-14 mm (zero splits!).
        var masterSeams = MasterSeamTable.Build(qm, patches, smoothVerts, flatKnotCache, projMatrixCache, boundaryPointProjector);

        // 1. Safety-net T-junction check against restricted master-seam curves (0 splits on normal T-junctions;
        //    only splits rare staggered closed loops if a gap > TJunctionTolMm * scaleFactor ever occurs).
        double tJunctionTolMm = Math.Max(1e-6, TJunctionTolMm * scaleFactor);
        var finalPatches = ResolveTJunctions(qm, eval, patches, smoothVerts, masterSeams, flatKnotCache, boundaryPointProjector, tJunctionTolMm, cancellationToken);
        if (finalPatches.Count != patches.Count)
            masterSeams = MasterSeamTable.Build(qm, finalPatches, smoothVerts, flatKnotCache, projMatrixCache, boundaryPointProjector);
        EmitProgress(0.10, force: true);

        var quadToPatch = new int[qm.Quads.Length];
        Array.Fill(quadToPatch, -1);
        for (int i = 0; i < finalPatches.Count; i++)
        {
            var p = finalPatches[i];
            var indexed = new PackedPatch { Id = i, M = p.M, N = p.N, Cells = p.Cells };
            finalPatches[i] = indexed;
            for (int iu = 0; iu < indexed.M; iu++)
            for (int iv = 0; iv < indexed.N; iv++)
                quadToPatch[indexed.Cells[iu, iv].Quad] = i;
        }

        // 2. Fit initial 100% C2 poles per patch (separable 1D-U then 1D-V) and overwrite every
        //    boundary side with bit-identical canonical 1D C2 master-seam sub-curves.
        var sharedBoundaryCache = new Dictionary<VertexChainKey, Vec3[]>();
        int PatchGroup(PackedPatch p) =>
            quadGroupIds is not null ? quadGroupIds[p.Cells[0, 0].Quad] : -1;

        var poleGrids = new Vec3[finalPatches.Count][,];
        for (int i = 0; i < finalPatches.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var patch = finalPatches[i];
            var poles = FitInitialC2Poles(eval, patch, projMatrixCache, flatKnotCache);
            AssignCanonicalBoundaryCurves(qm, eval, patch, poles, smoothVerts, masterSeams, sharedBoundaryCache, flatKnotCache, boundaryPointProjector);

            // Heal any rare initial post-boundary-assignment fold cleanly via boundary-preserving Coons.
            if (PoleGridHasNormalFold(poles, patch.M, patch.N, flatKnotCache))
                poles = BuildBilinearCoonsPoleGrid(poles, patch.M, patch.N, flatKnotCache);
            poleGrids[i] = poles;
            EmitProgress(0.10 + 0.15 * (i + 1) / Math.Max(1, finalPatches.Count));
        }
        EmitProgress(0.25, force: true);

        // 3. Cross-seam G1 tangent-plane coupling across all smooth seams (including valence != 4 & 1xN strips),
        //    guarded against opposite-wall crossing on thin-walled solids.
        var preG1Poles = twoPhaseWalls ? new Vec3[finalPatches.Count][,] : null;
        SpatialSurfaceIndex? preG1OuterIdx = null;
        SpatialSurfaceIndex? preG1InnerIdx = null;
        if (twoPhaseWalls)
        {
            UnpinchSkinRimSeams(qm, finalPatches, quadToPatch, poleGrids, null, quadGroupIds!, flatKnotCache, maxCosPinch: 0.80, minTargetCos: 0.45);
            for (int i = 0; i < finalPatches.Count; i++)
                preG1Poles![i] = (Vec3[,])poleGrids[i].Clone();
            preG1OuterIdx = BuildSampledPoleGridIndex(finalPatches, poleGrids, flatKnotCache, p => PatchGroup(p) == 0);
            preG1InnerIdx = BuildSampledPoleGridIndex(finalPatches, poleGrids, flatKnotCache, p => PatchGroup(p) == 1);
        }

        int tornCornersReleased = CoupleCrossSeamG1(
            qm, finalPatches, poleGrids, creases, smoothVerts, flatKnotCache, cancellationToken,
            preG1Poles,
            twoPhaseWalls
                ? i => PatchGroup(finalPatches[i]) switch { 0 => preG1InnerIdx, 1 => preG1OuterIdx, _ => null }
                : null,
            twoPhaseWalls ? Math.Min(0.30 * scaleFactor, minOppositeWallClearanceMm * 0.65) : 0.0,
            scaleFactor);
        onTornCornersReleased?.Invoke(tornCornersReleased);

        // Post-G1 actual wall clearance check: verify BOTH outer and inner patches against the actual
        // post-G1 opposing pole surfaces, damping ONLY the few patches whose G1 shift grazed the opposite wall.
        if (twoPhaseWalls && preG1Poles is not null)
        {
            double g1Clear = Math.Min(0.28 * scaleFactor, minOppositeWallClearanceMm * 0.60);
            void DampGroupAgainst(int targetGroup, int oppGroup)
            {
                var oppIdx = BuildSampledPoleGridIndex(finalPatches, poleGrids, flatKnotCache, p => PatchGroup(p) == oppGroup);
                if (oppIdx is null) return;
                for (int i = 0; i < finalPatches.Count; i++)
                {
                    if (PatchGroup(finalPatches[i]) != targetGroup) continue;
                    var p = finalPatches[i];
                    if (!PoleGridViolatesOppositeWall(preG1Poles[i], poleGrids[i], p.M, p.N, flatKnotCache, oppIdx, g1Clear, scaleFactor))
                        continue;

                    int nu = p.M + 3, nv = p.N + 3;
                    var g1Target = (Vec3[,])poleGrids[i].Clone();
                    double scale = 0.5;
                    bool ok = false;
                    for (int retry = 0; retry < 5; retry++)
                    {
                        double s = retry == 4 ? 0.0 : scale;
                        for (int r = 1; r < nu - 1; r++)
                        for (int c = 1; c < nv - 1; c++)
                            poleGrids[i][r, c] = preG1Poles[i][r, c] + (g1Target[r, c] - preG1Poles[i][r, c]) * s;
                        if (!PoleGridViolatesOppositeWall(preG1Poles[i], poleGrids[i], p.M, p.N, flatKnotCache, oppIdx, g1Clear, scaleFactor))
                        {
                            ok = true;
                            break;
                        }
                        scale *= 0.5;
                    }
                    if (!ok)
                        poleGrids[i] = (Vec3[,])preG1Poles[i].Clone();
                }
            }
            DampGroupAgainst(1, 0);
            DampGroupAgainst(0, 1);
            UnpinchSkinRimSeams(qm, finalPatches, quadToPatch, poleGrids, preG1Poles, quadGroupIds!, flatKnotCache, maxCosPinch: 0.85, minTargetCos: 0.50);
        }

        // Snapshot pre-refit grids (cloning uniform flat knots so every grid owns independent arrays)
        var grids = new FairPatchGrid[finalPatches.Count];
        for (int i = 0; i < finalPatches.Count; i++)
        {
            var patch = finalPatches[i];
            var flatU = (double[])GetUniformFlatKnots(patch.M, flatKnotCache).Clone();
            var flatV = (double[])GetUniformFlatKnots(patch.N, flatKnotCache).Clone();
            var basePoles = (Vec3[,])poleGrids[i].Clone();
            grids[i] = new FairPatchGrid
            {
                Patch = patch,
                Poles = basePoles,
                FlatU = flatU,
                FlatV = flatV,
                PreRefitPoles = (Vec3[,])poleGrids[i].Clone(),
                PreG1Poles = preG1Poles is not null ? preG1Poles[i] : null,
                Refitted = false,
                AdaptivelyRefined = false
            };
        }

        // 3b. Coupled cross-seam G2 curvature harmonization on smooth seams when no interior scan
        //     refit follows (adjusts ONLY strictly interior second-row poles r in [2..nu-3],
        //     c in [2..nv-3], preserving 100% of G0 watertightness and G1 tangency).
        //     On two-phase thin-walled solids (e.g. --thicken synthetic inner wall), strictly guard
        //     against opposite-wall and rim clearance violations!
        if (refitTargetSelector is null && enableG2Fairing)
        {
            if (twoPhaseWalls)
            {
                var preOuterIdx = BuildSampledPoleGridIndexGeneral(grids, p => PatchGroup(p) == 0);
                var preInnerIdx = BuildSampledPoleGridIndexGeneral(grids, p => PatchGroup(p) == 1);
                var preRimIdx = BuildSampledPoleGridIndexGeneral(grids, p => PatchGroup(p) == 2);
                double g2Clear = Math.Min(0.35 * scaleFactor, minOppositeWallClearanceMm * 0.75);
                CoupleCrossSeamG2(
                    qm, finalPatches, grids, creases, quadGroupIds,
                    refitTargetSelector: null,
                    oppositeIndexForPatch: i => PatchGroup(finalPatches[i]) switch
                    {
                        0 => preInnerIdx,
                        1 => preOuterIdx,
                        _ => null
                    },
                    g2OppositeMinClearMm: g2Clear,
                    scaleFactor: scaleFactor,
                    passes: 2,
                    relax: 0.45,
                    maxShiftMm: Math.Min(0.20 * scaleFactor, minOppositeWallClearanceMm * 0.45),
                    cancellationToken: cancellationToken,
                    rimIndex: preRimIdx);
            }
            else
            {
                CoupleCrossSeamG2(
                    qm, finalPatches, grids, creases, quadGroupIds,
                    refitTargetSelector: null,
                    oppositeIndexForPatch: null,
                    g2OppositeMinClearMm: 0.0,
                    scaleFactor: scaleFactor,
                    passes: 4,
                    relax: 0.72,
                    maxShiftMm: 1.5 * scaleFactor,
                    cancellationToken: cancellationToken);
            }
        }
        EmitProgress(0.42, force: true);

        // 4. Parallel pure-C# midpoint C2 knot insertion + third divided-difference Coons-departure
        //    interior pole refitting via matrix-free Jacobi-PCG (ZERO OCCT calls inside Parallel.For;
        //    strictly deterministic per-index results!).
        void SolvePatchRefitPure(
            int i,
            SpatialSurfaceIndex? actualOppositeIndex,
            double actualMinClearMm,
            SpatialSurfaceIndex? rimIndex)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var grid = grids[i];
            var patch = grid.Patch;
            int m = patch.M, n = patch.N;

            var refitTarget = refitTargetSelector?.Invoke(patch);
            if (refitTarget is null) return;

            var workPoles = (Vec3[,])grid.Poles.Clone();
            var workFlatU = (double[])grid.FlatU.Clone();
            var workFlatV = (double[])grid.FlatV.Clone();

            bool refineU = m <= 3 || (m <= 16 && (2 * m - 1) * Math.Max(1, n - 1) <= 420);
            bool refineV = n <= 3 || (n <= 16 && Math.Max(1, (refineU ? 2 * m : m) - 1) * (2 * n - 1) <= 420);
            if (refineU || refineV)
            {
                (workPoles, workFlatU, workFlatV, _, _) = JacobiPcgFairSolver.InsertSpanMidpoints(
                    workPoles, workFlatU, workFlatV, refineU, refineV);
            }

            var oppWall = actualOppositeIndex is not null ? null : oppositeWallSelector?.Invoke(patch);
            var (refitted, solvedPoles) = RefitInteriorPolesPure(
                workPoles, workFlatU, workFlatV, m, n, refitTarget, maxRefitShiftMm, fairnessWeight,
                oppWall, minOppositeWallClearanceMm,
                actualOppositeIndex, actualMinClearMm,
                rimIndex, scaleFactor, cancellationToken);

            if (refitted)
            {
                grid.Poles = solvedPoles;
                grid.FlatU = workFlatU;
                grid.FlatV = workFlatV;
                grid.Refitted = true;
            }
            else if (refineU || refineV)
            {
                grid.Poles = (Vec3[,])grid.PreRefitPoles.Clone();
            }
        }

        if (refitTargetSelector is not null)
        {
            if (twoPhaseWalls)
            {
                double outerClearMm = scaleFactor < 1.0
                    ? Math.Min(0.35 * scaleFactor, minOppositeWallClearanceMm * 0.78)
                    : 0.35;
                double innerClearMm = scaleFactor < 1.0
                    ? Math.Min(0.45 * scaleFactor, minOppositeWallClearanceMm)
                    : 0.45;

                var rimIndex = BuildSampledPoleGridIndexGeneral(grids, p => PatchGroup(p) == 2);
                var postG1InnerIndex = BuildSampledPoleGridIndexGeneral(grids, p => PatchGroup(p) == 1);

                var outerIndices = new List<int>(finalPatches.Count);
                for (int i = 0; i < finalPatches.Count; i++)
                    if (PatchGroup(finalPatches[i]) == 0) outerIndices.Add(i);

                JacobiPcgFairSolver.ExecuteParallelDeterministic(
                    outerIndices.Count,
                    idx => SolvePatchRefitPure(outerIndices[idx], postG1InnerIndex, outerClearMm, rimIndex),
                    cancellationToken);
                EmitProgress(0.68, force: true);

                var outerRefitIndex = BuildSampledPoleGridIndexGeneral(grids, p => PatchGroup(p) == 0);

                var innerIndices = new List<int>(finalPatches.Count);
                for (int i = 0; i < finalPatches.Count; i++)
                    if (PatchGroup(finalPatches[i]) == 1) innerIndices.Add(i);

                JacobiPcgFairSolver.ExecuteParallelDeterministic(
                    innerIndices.Count,
                    idx => SolvePatchRefitPure(innerIndices[idx], outerRefitIndex, innerClearMm, rimIndex),
                    cancellationToken);
                EmitProgress(0.88, force: true);

                // Conservative post-refit G2 curvature harmonization guarded against opposite-wall & scan drift
                if (enableG2Fairing)
                {
                    var postInnerIndex = BuildSampledPoleGridIndexGeneral(grids, p => PatchGroup(p) == 1);
                    double g2Clear = Math.Min(0.30 * scaleFactor, minOppositeWallClearanceMm * 0.65);
                    CoupleCrossSeamG2(
                        qm, finalPatches, grids, creases, quadGroupIds,
                        refitTargetSelector: refitTargetSelector,
                        oppositeIndexForPatch: i => PatchGroup(finalPatches[i]) switch
                        {
                            0 => postInnerIndex,
                            1 => outerRefitIndex,
                            _ => null
                        },
                        g2OppositeMinClearMm: g2Clear,
                        scaleFactor: scaleFactor,
                        passes: 2,
                        relax: 0.45,
                        maxShiftMm: 0.25 * scaleFactor,
                        cancellationToken: cancellationToken,
                        rimIndex: rimIndex);
                }
            }
            else
            {
                JacobiPcgFairSolver.ExecuteParallelDeterministic(
                    finalPatches.Count,
                    i => SolvePatchRefitPure(i, null, 0.0, null),
                    cancellationToken);
                EmitProgress(0.88, force: true);

                if (enableG2Fairing)
                {
                    CoupleCrossSeamG2(
                        qm, finalPatches, grids, creases, quadGroupIds,
                        refitTargetSelector: refitTargetSelector,
                        oppositeIndexForPatch: null,
                        g2OppositeMinClearMm: 0.0,
                        scaleFactor: scaleFactor,
                        passes: 3,
                        relax: 0.55,
                        maxShiftMm: 0.35 * scaleFactor,
                        cancellationToken: cancellationToken);
                }
            }
        }

        EmitProgress(1.0, force: true);

        return new FairPatchGridSet
        {
            QuadMesh = qm,
            Patches = finalPatches,
            QuadToPatch = quadToPatch,
            Grids = grids,
            CreaseEdges = creases,
            QuadGroupIds = quadGroupIds,
            ScaleFactor = scaleFactor,
            TwoPhaseWalls = twoPhaseWalls,
            MinOppositeWallClearanceMm = minOppositeWallClearanceMm,
            TornCornersReleased = tornCornersReleased
        };
    }

    /// <summary>
    /// Materializes a pure-C# <see cref="FairPatchGridSet"/> into valid OCCT B-Rep
    /// <see cref="TopoDS_Face"/> instances inside <c>lock (NativeLoader.OcctGate)</c>, running
    /// thin-wall grazing-patch verification when <see cref="FairPatchGridSet.TwoPhaseWalls"/> is set.
    /// </summary>
    public static SubdToNurbsBuilder.BuildResult MaterializeFaces(
        FairPatchGridSet gridSet,
        CancellationToken cancellationToken = default,
        Action<double>? onProgress = null)
    {
        ArgumentNullException.ThrowIfNull(gridSet);
        cancellationToken.ThrowIfCancellationRequested();

        if (gridSet.Patches.Count == 0)
            return new SubdToNurbsBuilder.BuildResult([], 0, 0, 0);

        lock (NativeLoader.OcctGate)
        {
            return MaterializeFacesCore(gridSet, cancellationToken, onProgress);
        }
    }

    private static SubdToNurbsBuilder.BuildResult MaterializeFacesCore(
        FairPatchGridSet gridSet,
        CancellationToken cancellationToken,
        Action<double>? onProgress)
    {
        var qm = gridSet.QuadMesh;
        var finalPatches = gridSet.Patches;
        var quadToPatch = gridSet.QuadToPatch;
        var grids = gridSet.Grids;
        var quadGroupIds = gridSet.QuadGroupIds;
        double scaleFactor = gridSet.ScaleFactor;
        bool twoPhaseWalls = gridSet.TwoPhaseWalls;
        var flatKnotCache = new Dictionary<int, double[]>();

        int PatchGroup(PackedPatch p) =>
            quadGroupIds is not null ? quadGroupIds[p.Cells[0, 0].Quad] : -1;

        var builtSurfs = new Geom_BSplineSurface?[finalPatches.Count];
        var faces = new List<TopoDS_Face>(finalPatches.Count);
        int failedFaces = 0;
        int internalC2Knots = 0;
        int patchesRefitted = 0;

        for (int i = 0; i < finalPatches.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var grid = grids[i];
            var patch = grid.Patch;
            if (grid.Refitted) patchesRefitted++;

            try
            {
                var surf = CreateBSplineSurfaceFromFlatKnots(grid.Poles, grid.FlatU, grid.FlatV);
                if (surf is null)
                {
                    failedFaces++;
                    continue;
                }

                builtSurfs[i] = surf;
                var wire = SubdToNurbsBuilder.BuildSplitRectangularWire(qm, quadToPatch, patch, surf);
                var maker = new BRepBuilderAPI_MakeFace(surf, wire);
                if (!maker.IsDone() || !new BRepCheck_Analyzer(maker.Face()).IsValid())
                {
                    var fallback = new BRepBuilderAPI_MakeFace();
                    fallback.Init(surf, 0.0, patch.M, 0.0, patch.N, 1e-6);
                    if (fallback.IsDone() && new BRepCheck_Analyzer(fallback.Face()).IsValid())
                    {
                        faces.Add(fallback.Face());
                        internalC2Knots += (surf.NbUKnots() - 2) + (surf.NbVKnots() - 2);
                        continue;
                    }
                    failedFaces++;
                    continue;
                }

                faces.Add(maker.Face());
                internalC2Knots += (surf.NbUKnots() - 2) + (surf.NbVKnots() - 2);
            }
            catch (Exception ex) when (ex is not OperationCanceledException)
            {
                failedFaces++;
            }
        }

        onProgress?.Invoke(0.70);

        if (twoPhaseWalls)
        {
            double minOppGrazingClear = 0.02 * scaleFactor;
            double minRimGrazingClear = 0.05 * scaleFactor;
            double defaultRimGrazingClear = 0.18 * scaleFactor;

            var rimNurbsIndex = BuildSampledSurfaceIndex(finalPatches, builtSurfs, p => PatchGroup(p) == 2);
            var outerNurbsIndex = BuildSampledSurfaceIndex(finalPatches, builtSurfs, p => PatchGroup(p) == 0);

            bool TryCleanGrazingPatch(int i, SpatialSurfaceIndex? oppIdx, double oppClearMm, SpatialSurfaceIndex? adjacentWallIdx)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var surf = builtSurfs[i];
                if (surf is null) return false;
                var grid = grids[i];
                var patch = grid.Patch;
                int m = patch.M, n = patch.N;
                if (!SurfaceGrazesWall(surf, m, n, oppIdx, oppClearMm, adjacentWallIdx, rimClearMm: defaultRimGrazingClear, scaleFactor: scaleFactor))
                    return false;

                int nu = m + 3, nv = n + 3;
                var grazingMask = new bool[nu, nv];
                var baseGridPoles = grid.PreRefitPoles;
                var cleanSurf = CreateC2BSplineSurface(baseGridPoles, m, n);
                if (cleanSurf is not null && !SurfaceGrazesWall(cleanSurf, m, n, oppIdx, minOppGrazingClear, adjacentWallIdx, rimClearMm: minRimGrazingClear, grazingMask: grazingMask, flatKnotCache: flatKnotCache, scaleFactor: scaleFactor))
                {
                    builtSurfs[i] = cleanSurf;
                    return true;
                }

                if (grid.PreG1Poles is not null)
                {
                    var preG1 = grid.PreG1Poles;
                    ReadOnlySpan<double> g1Scales = [0.5, 0.25, 0.0];
                    foreach (double s in g1Scales)
                    {
                        var cand = (Vec3[,])baseGridPoles.Clone();
                        for (int r = 1; r < nu - 1; r++)
                        for (int c = 1; c < nv - 1; c++)
                        {
                            if (grazingMask[r, c])
                                cand[r, c] = preG1[r, c] + (baseGridPoles[r, c] - preG1[r, c]) * s;
                        }
                        var candSurf = CreateC2BSplineSurface(cand, m, n);
                        if (candSurf is not null
                            && !SubdToNurbsBuilder.SurfaceHasNormalFold(candSurf, m, n)
                            && !SurfaceGrazesWall(candSurf, m, n, oppIdx, minOppGrazingClear, adjacentWallIdx, rimClearMm: minRimGrazingClear, scaleFactor: scaleFactor))
                        {
                            builtSurfs[i] = candSurf;
                            return true;
                        }
                    }

                    var coons = BuildBilinearCoonsPoleGrid(preG1, m, n, flatKnotCache);
                    ReadOnlySpan<double> coonsBlends = [0.25, 0.5, 0.75, 1.0];
                    foreach (double t in coonsBlends)
                    {
                        var cand = (Vec3[,])baseGridPoles.Clone();
                        for (int r = 1; r < nu - 1; r++)
                        for (int c = 1; c < nv - 1; c++)
                        {
                            if (grazingMask[r, c])
                                cand[r, c] = preG1[r, c] + (coons[r, c] - preG1[r, c]) * t;
                        }
                        var candSurf = CreateC2BSplineSurface(cand, m, n);
                        if (candSurf is not null
                            && !SubdToNurbsBuilder.SurfaceHasNormalFold(candSurf, m, n)
                            && !SurfaceGrazesWall(candSurf, m, n, oppIdx, minOppGrazingClear, adjacentWallIdx, rimClearMm: minRimGrazingClear, scaleFactor: scaleFactor))
                        {
                            builtSurfs[i] = candSurf;
                            return true;
                        }
                    }

                    var liftDirs = new Vec3[nu, nv];
                    var flatU = GetUniformFlatKnots(m, flatKnotCache);
                    var flatV = GetUniformFlatKnots(n, flatKnotCache);
                    var gu = GrevilleAbscissae(m, flatU);
                    var gv = GrevilleAbscissae(n, flatV);
                    if (cleanSurf is not null)
                    {
                        for (int r = 1; r < nu - 1; r++)
                        for (int c = 1; c < nv - 1; c++)
                        {
                            if (!grazingMask[r, c]) continue;
                            var d1p = new gp_Pnt();
                            var d1u = new gp_Vec();
                            var d1v = new gp_Vec();
                            cleanSurf.D1(gu[r], gv[c], ref d1p, ref d1u, ref d1v);
                            var nrm = Vec3.Cross(new Vec3(d1u.X(), d1u.Y(), d1u.Z()), new Vec3(d1v.X(), d1v.Y(), d1v.Z()));
                            if (nrm.Length > 1e-12) liftDirs[r, c] = nrm.Normalized();
                        }
                        ReadOnlySpan<double> liftSteps =
                        [
                            0.35 * scaleFactor, -0.35 * scaleFactor,
                            0.75 * scaleFactor, -0.75 * scaleFactor,
                            1.25 * scaleFactor, -1.25 * scaleFactor
                        ];
                        foreach (double step in liftSteps)
                        {
                            var cand = (Vec3[,])baseGridPoles.Clone();
                            for (int r = 1; r < nu - 1; r++)
                            for (int c = 1; c < nv - 1; c++)
                            {
                                if (grazingMask[r, c])
                                    cand[r, c] += liftDirs[r, c] * step;
                            }
                            var candSurf = CreateC2BSplineSurface(cand, m, n);
                            if (candSurf is not null
                                && !SubdToNurbsBuilder.SurfaceHasNormalFold(candSurf, m, n)
                                && !SurfaceGrazesWall(candSurf, m, n, oppIdx, minOppGrazingClear, adjacentWallIdx, rimClearMm: minRimGrazingClear, scaleFactor: scaleFactor))
                            {
                                builtSurfs[i] = candSurf;
                                return true;
                            }
                        }
                    }
                }

                if (cleanSurf is not null && (surf.NbUKnots() != cleanSurf.NbUKnots() || surf.NbVKnots() != cleanSurf.NbVKnots()))
                {
                    builtSurfs[i] = cleanSurf;
                    return true;
                }
                return false;
            }

            bool anyCleaned = false;
            double finalOppClear = 0.14 * scaleFactor;
            var curRimIdx = rimNurbsIndex;
            var curInnerIdx = BuildSampledSurfaceIndex(finalPatches, builtSurfs, p => PatchGroup(p) == 1);
            if (curInnerIdx is not null || curRimIdx is not null)
            {
                for (int i = 0; i < finalPatches.Count; i++)
                {
                    if (PatchGroup(finalPatches[i]) != 0) continue;
                    if (TryCleanGrazingPatch(i, curInnerIdx, finalOppClear, curRimIdx))
                        anyCleaned = true;
                }
            }

            var curOuterIdx = anyCleaned
                ? BuildSampledSurfaceIndex(finalPatches, builtSurfs, p => PatchGroup(p) == 0)
                : outerNurbsIndex;
            if (curOuterIdx is not null || curRimIdx is not null)
            {
                for (int i = 0; i < finalPatches.Count; i++)
                {
                    if (PatchGroup(finalPatches[i]) != 1) continue;
                    if (TryCleanGrazingPatch(i, curOuterIdx, finalOppClear, curRimIdx))
                        anyCleaned = true;
                }
            }

            if (anyCleaned)
            {
                faces.Clear();
                failedFaces = 0;
                internalC2Knots = 0;
                for (int i = 0; i < finalPatches.Count; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var surf = builtSurfs[i];
                    if (surf is null) { failedFaces++; continue; }
                    var patch = finalPatches[i];
                    var wire = SubdToNurbsBuilder.BuildSplitRectangularWire(qm, quadToPatch, patch, surf);
                    var maker = new BRepBuilderAPI_MakeFace(surf, wire);
                    if (!maker.IsDone() || !new BRepCheck_Analyzer(maker.Face()).IsValid())
                    {
                        var fallback = new BRepBuilderAPI_MakeFace();
                        fallback.Init(surf, 0.0, patch.M, 0.0, patch.N, 1e-6);
                        if (fallback.IsDone() && new BRepCheck_Analyzer(fallback.Face()).IsValid())
                        {
                            faces.Add(fallback.Face());
                            internalC2Knots += (surf.NbUKnots() - 2) + (surf.NbVKnots() - 2);
                            continue;
                        }
                        failedFaces++;
                        continue;
                    }
                    faces.Add(maker.Face());
                    internalC2Knots += (surf.NbUKnots() - 2) + (surf.NbVKnots() - 2);
                }
            }
        }

        onProgress?.Invoke(1.0);
        return new SubdToNurbsBuilder.BuildResult(faces, failedFaces, internalC2Knots, patchesRefitted);
    }

    private static SpatialSurfaceIndex? BuildSampledSurfaceIndex(
        IReadOnlyList<PackedPatch> patches,
        Geom_BSplineSurface?[] surfs,
        Func<PackedPatch, bool> include)
    {
        var verts = new List<Vec3>();
        var indices = new List<int>();
        for (int i = 0; i < patches.Count; i++)
        {
            var surf = surfs[i];
            if (surf is null || !include(patches[i])) continue;
            int m = patches[i].M, n = patches[i].N;
            int su = Math.Clamp(m * 3, 4, n == 1 ? 96 : 36);
            int sv = Math.Clamp(n * 3, 4, m == 1 ? 96 : 36);
            int baseV = verts.Count;
            for (int iu = 0; iu <= su; iu++)
            {
                double u = (double)m * iu / su;
                for (int iv = 0; iv <= sv; iv++)
                {
                    double v = (double)n * iv / sv;
                    verts.Add(Vec3.From(surf.Value(u, v)));
                }
            }
            int stride = sv + 1;
            for (int iu = 0; iu < su; iu++)
            for (int iv = 0; iv < sv; iv++)
            {
                int v00 = baseV + iu * stride + iv;
                int v10 = v00 + stride;
                int v11 = v10 + 1;
                int v01 = v00 + 1;
                indices.Add(v00); indices.Add(v10); indices.Add(v11);
                indices.Add(v00); indices.Add(v11); indices.Add(v01);
            }
        }
        if (indices.Count < 3) return null;
        return new SpatialSurfaceIndex(new Mesh.MeshData { Vertices = verts.ToArray(), Indices = indices.ToArray() }, maxDimCells: 64);
    }

    private static Vec3[,] BuildBilinearCoonsPoleGrid(Vec3[,] poles, int m, int n, Dictionary<int, double[]> flatKnotCache)
    {
        int nu = m + 3, nv = n + 3;
        var flatU = GetUniformFlatKnots(m, flatKnotCache);
        var flatV = GetUniformFlatKnots(n, flatKnotCache);
        var gu = GrevilleAbscissae(m, flatU);
        var gv = GrevilleAbscissae(n, flatV);

        var coons = (Vec3[,])poles.Clone();
        var c00 = poles[0, 0];
        var c10 = poles[nu - 1, 0];
        var c01 = poles[0, nv - 1];
        var c11 = poles[nu - 1, nv - 1];
        for (int r = 1; r < nu - 1; r++)
        {
            double s = gu[r] / m;
            double ms = 1.0 - s;
            for (int c = 1; c < nv - 1; c++)
            {
                double t = gv[c] / n;
                double mt = 1.0 - t;
                coons[r, c] =
                    poles[r, 0] * mt + poles[r, nv - 1] * t
                    + poles[0, c] * ms + poles[nu - 1, c] * s
                    - c00 * (ms * mt) - c10 * (s * mt) - c01 * (ms * t) - c11 * (s * t);
            }
        }
        return coons;
    }

    private static double ComputeScaleFactor(QuadMesh qm)
    {
        if (qm.Vertices.Length == 0) return 1.0;
        double minX = double.MaxValue, minY = double.MaxValue, minZ = double.MaxValue;
        double maxX = double.MinValue, maxY = double.MinValue, maxZ = double.MinValue;
        for (int i = 0; i < qm.Vertices.Length; i++)
        {
            var v = qm.Vertices[i];
            if (!v.IsFinite) continue;
            if (v.X < minX) minX = v.X;
            if (v.Y < minY) minY = v.Y;
            if (v.Z < minZ) minZ = v.Z;
            if (v.X > maxX) maxX = v.X;
            if (v.Y > maxY) maxY = v.Y;
            if (v.Z > maxZ) maxZ = v.Z;
        }
        if (minX > maxX) return 1.0;
        double dx = maxX - minX, dy = maxY - minY, dz = maxZ - minZ;
        double diag = Math.Sqrt(dx * dx + dy * dy + dz * dz);
        return diag > 1e-6 ? Math.Min(1.0, diag / 50.0) : 1.0;
    }

    private static bool SurfaceGrazesWall(
        Geom_BSplineSurface surf,
        int m,
        int n,
        SpatialSurfaceIndex? oppWallIdx,
        double oppMinClearMm,
        SpatialSurfaceIndex? rimIdx,
        double rimClearMm = 0.18,
        bool[,]? grazingMask = null,
        Dictionary<int, double[]>? flatKnotCache = null,
        double scaleFactor = 1.0)
    {
        int su = Math.Clamp(m * 3, 6, 36);
        int sv = Math.Clamp(n * 3, 6, 36);
        int nu = m + 3, nv = n + 3;
        double[]? flatU = grazingMask is not null && flatKnotCache is not null ? GetUniformFlatKnots(m, flatKnotCache) : null;
        double[]? flatV = grazingMask is not null && flatKnotCache is not null ? GetUniformFlatKnots(n, flatKnotCache) : null;

        // Pre-sample the 4 boundary curves so edge-relative rim grazing tests remain O(1) per sample.
        Vec3[]? bU0 = null, bUm = null, bV0 = null, bVn = null;
        if (rimIdx is not null)
        {
            bU0 = new Vec3[sv + 1];
            bUm = new Vec3[sv + 1];
            for (int iv = 0; iv <= sv; iv++)
            {
                double v = (double)n * iv / sv;
                bU0[iv] = Vec3.From(surf.Value(0.0, v));
                bUm[iv] = Vec3.From(surf.Value(m, v));
            }
            bV0 = new Vec3[su + 1];
            bVn = new Vec3[su + 1];
            for (int iu = 0; iu <= su; iu++)
            {
                double u = (double)m * iu / su;
                bV0[iu] = Vec3.From(surf.Value(u, 0.0));
                bVn[iu] = Vec3.From(surf.Value(u, n));
            }
        }

        bool anyGrazing = false;
        double oppMaxSearchDist = 1.5 * scaleFactor;
        double minRimEdgeDist = (rimClearMm <= 0.08 * scaleFactor ? 0.15 : 0.25) * scaleFactor;
        for (int iu = 1; iu < su; iu++)
        {
            double u = (double)m * iu / su;
            for (int iv = 1; iv < sv; iv++)
            {
                double v = (double)n * iv / sv;
                var pt = Vec3.From(surf.Value(u, v));
                bool bad = false;
                if (oppWallIdx is not null)
                {
                    var h = oppWallIdx.ClosestPointDetailed(pt);
                    if (h.TriangleIndex >= 0)
                    {
                        double signed = -Vec3.Dot(pt - h.Point, h.Normal);
                        if (signed < oppMinClearMm && h.Dist < oppMaxSearchDist)
                            bad = true;
                    }
                }
                if (!bad && rimIdx is not null)
                {
                    double dEdge = Math.Min(
                        Math.Min((pt - bU0![iv]).Length, (pt - bUm![iv]).Length),
                        Math.Min((pt - bV0![iu]).Length, (pt - bVn![iu]).Length));
                    if (dEdge > minRimEdgeDist)
                    {
                        var hr = rimIdx.ClosestPointDetailed(pt);
                        if (hr.TriangleIndex >= 0 && hr.Dist < Math.Min(rimClearMm, 0.22 * dEdge))
                            bad = true;
                    }
                }
                if (bad)
                {
                    if (grazingMask is null || flatU is null || flatV is null)
                        return true;
                    anyGrazing = true;
                    int spU = SubdToNurbsBuilder.FindSpan(nu, 3, u, flatU);
                    int spV = SubdToNurbsBuilder.FindSpan(nv, 3, v, flatV);
                    for (int a = 0; a <= 3; a++)
                    {
                        int r = spU - 3 + a;
                        if (r < 1 || r > nu - 2) continue;
                        for (int b = 0; b <= 3; b++)
                        {
                            int c = spV - 3 + b;
                            if (c < 1 || c > nv - 2) continue;
                            grazingMask[r, c] = true;
                        }
                    }
                }
            }
        }
        return anyGrazing;
    }

    /// <summary>
    /// Detects sheared or acutely pinched skin-to-rim shared boundary seams (where the skin and rim
    /// surfaces leave their shared edge within &lt; 49 deg of the same direction, causing tangent-zone
    /// self-intersection in OCCT BOPAlgo) and gently deflects ONLY the skin patch's first-interior
    /// pole row outward along the quad normal while keeping all boundary curves 100% bit-identical.
    /// </summary>
    private static HashSet<int> UnpinchSkinRimSeams(
        QuadMesh qm,
        IReadOnlyList<PackedPatch> patches,
        int[] quadToPatch,
        Vec3[][,] poleGrids,
        Vec3[][,]? preG1Poles,
        int[] quadGroupIds,
        Dictionary<int, double[]> flatKnotCache,
        double maxCosPinch = 0.72,
        double minTargetCos = 0.25)
    {
        var modifiedPatches = new HashSet<int>();
        // Map undirected rim edges (vMin, vMax) -> (rimPatchIdx, rimSide, rimK)
        var rimEdgeMap = new Dictionary<(int, int), (int PatchIdx, int Side, int K)>();
        for (int i = 0; i < patches.Count; i++)
        {
            var p = patches[i];
            if (quadGroupIds[p.Cells[0, 0].Quad] != 2) continue;
            for (int side = 0; side < 4; side++)
            {
                int span = (side == 0 || side == 2) ? p.M : p.N;
                for (int k = 0; k < span; k++)
                {
                    var (va, vb) = GetSideSegmentVertices(qm, p, side, k);
                    var key = va < vb ? (va, vb) : (vb, va);
                    rimEdgeMap.TryAdd(key, (i, side, k));
                }
            }
        }
        if (rimEdgeMap.Count == 0) return modifiedPatches;

        ReadOnlySpan<double> sampleFracs = [0.15, 0.50, 0.85];
        ReadOnlySpan<double> foldScales = [1.0, 0.5, 0.25];
        var trackedSpans = new HashSet<(int PatchIdx, int Side, int K)>();

        for (int iter = 0; iter < 5; iter++)
        {
            bool anyMoved = false;

            for (int pIdx = 0; pIdx < patches.Count; pIdx++)
            {
                var patch = patches[pIdx];
                int grp = quadGroupIds[patch.Cells[0, 0].Quad];
                if (grp is not (0 or 1)) continue;

                int nu = patch.M + 3, nv = patch.N + 3;
                var poles = poleGrids[pIdx];
                var deltaSum = new Vec3[nu, nv];
                var deltaWeight = new double[nu, nv];
                bool anyPinched = false;

                for (int side = 0; side < 4; side++)
                {
                    int span = (side == 0 || side == 2) ? patch.M : patch.N;
                    int np = span + 3;
                    var flatS = GetUniformFlatKnots(span, flatKnotCache);
                    var bSkin = ReadSidePoles(poles, nu, nv, side, reversed: false);
                    var rSkin = ReadFirstInteriorRow(poles, nu, nv, side, reversed: false);

                    for (int k = 0; k < span; k++)
                    {
                        var (va, vb) = GetSideSegmentVertices(qm, patch, side, k);
                        var key = va < vb ? (va, vb) : (vb, va);
                        if (!rimEdgeMap.TryGetValue(key, out var rimInfo)) continue;

                        var rimPatch = patches[rimInfo.PatchIdx];
                        int rSpan = (rimInfo.Side == 0 || rimInfo.Side == 2) ? rimPatch.M : rimPatch.N;
                        int rNu = rimPatch.M + 3, rNv = rimPatch.N + 3;
                        var flatR = GetUniformFlatKnots(rSpan, flatKnotCache);
                        var rimPoles = poleGrids[rimInfo.PatchIdx];
                        var bRim = ReadSidePoles(rimPoles, rNu, rNv, rimInfo.Side, reversed: false);
                        var rRim = ReadFirstInteriorRow(rimPoles, rNu, rNv, rimInfo.Side, reversed: false);

                        var (qi, _) = GetSideEdge(patch, side, k);
                        var q = qm.Quads[qi];
                        var qn = Vec3.Cross(qm.Vertices[q[1]] - qm.Vertices[q[0]], qm.Vertices[q[3]] - qm.Vertices[q[0]])
                               + Vec3.Cross(qm.Vertices[q[2]] - qm.Vertices[q[1]], qm.Vertices[q[0]] - qm.Vertices[q[1]]);
                        if (qn.Length < 1e-12) continue;
                        qn = qn.Normalized();

                        var (rva, _) = GetSideSegmentVertices(qm, rimPatch, rimInfo.Side, rimInfo.K);
                        bool rimSameDir = (rva == va);
                        var spanKey = (pIdx, side, k);
                        double triggerCos = trackedSpans.Contains(spanKey) ? (minTargetCos + 0.05) : maxCosPinch;

                        for (int sub = 0; sub < sampleFracs.Length; sub++)
                        {
                            double frac = sampleFracs[sub];
                            double uS = k + frac;
                            double uR = rimInfo.K + (rimSameDir ? frac : (1.0 - frac));

                            var tVec = Eval1DDeriv(bSkin, np, uS, flatS);
                            if (tVec.Length < 1e-12) continue;
                            var T = tVec.Normalized();

                            var vSkin = EvalCrossDeriv(bSkin, rSkin, np, uS, flatS);
                            var vRim = EvalCrossDeriv(bRim, rRim, rSpan + 3, uR, flatR);

                            var vsPerp = vSkin - T * Vec3.Dot(vSkin, T);
                            var vrPerp = vRim - T * Vec3.Dot(vRim, T);
                            double vsLen = vsPerp.Length;
                            double vrLen = vrPerp.Length;
                            if (vsLen < 1e-6 || vrLen < 1e-6) continue;

                            var vsDir = vsPerp / vsLen;
                            var vrDir = vrPerp / vrLen;
                            double cosAng = Vec3.Dot(vsDir, vrDir);
                            if (cosAng <= triggerCos) continue;

                            trackedSpans.Add(spanKey);

                            var perp = Vec3.Cross(T, vrDir);
                            if (perp.Length < 1e-6) continue;
                            perp = perp.Normalized();
                            if (Vec3.Dot(perp, qn) < 0.0) perp = -perp;

                            double stepCos = Math.Max(minTargetCos, cosAng - 0.20);
                            double stepSin = Math.Sqrt(Math.Max(0.0, 1.0 - stepCos * stepCos));
                            var targetSkinDir = (vrDir * stepCos + perp * stepSin).Normalized();
                            var vSkinNew = T * Vec3.Dot(vSkin, T) + targetSkinDir * vsLen;
                            var shift = (vSkinNew - vSkin) * (1.0 / 3.0);

                            int sp = SubdToNurbsBuilder.FindSpan(np, 3, uS, flatS);
                            var basis = SubdToNurbsBuilder.BasisFuns(sp, uS, 3, flatS);
                            anyPinched = true;
                            for (int a = 0; a <= 3; a++)
                            {
                                int c = sp - 3 + a;
                                if (c < 1 || c > span + 1 || basis[a] < 0.08) continue;
                                var (pr, pc) = MapFirstInteriorIndex(nu, nv, side, reversed: false, c);
                                deltaSum[pr, pc] += shift * basis[a];
                                deltaWeight[pr, pc] += basis[a];

                                // Gently co-lift strictly interior 2nd row to avoid creating an S-fold against row 1
                                int pr2 = side switch { 1 => nu - 3, 3 => 2, _ => pr };
                                int pc2 = side switch { 0 => 2, 2 => nv - 3, _ => pc };
                                if (pr2 >= 2 && pr2 <= nu - 3 && pc2 >= 2 && pc2 <= nv - 3 && (pr2 != pr || pc2 != pc))
                                {
                                    deltaSum[pr2, pc2] += shift * (0.35 * basis[a]);
                                    deltaWeight[pr2, pc2] += basis[a];
                                }
                            }
                        }
                    }
                }

                if (!anyPinched) continue;

                foreach (double scale in foldScales)
                {
                    var cand = (Vec3[,])poles.Clone();
                    bool skinHadDelta = false;
                    for (int r = 1; r < nu - 1; r++)
                    for (int c = 1; c < nv - 1; c++)
                    {
                        if (deltaWeight[r, c] > 0.0)
                        {
                            cand[r, c] += (deltaSum[r, c] / deltaWeight[r, c]) * scale;
                            skinHadDelta = true;
                        }
                    }

                    if (skinHadDelta && !PoleGridHasNormalFold(cand, patch.M, patch.N, flatKnotCache))
                    {
                        poleGrids[pIdx] = cand;
                        modifiedPatches.Add(pIdx);
                        anyMoved = true;
                        if (preG1Poles is not null)
                        {
                            for (int r = 1; r < nu - 1; r++)
                            for (int c = 1; c < nv - 1; c++)
                            {
                                if (deltaWeight[r, c] > 0.0)
                                    preG1Poles[pIdx][r, c] += (deltaSum[r, c] / deltaWeight[r, c]) * scale;
                            }
                        }
                        break;
                    }
                }
            }

            if (!anyMoved) break;
        }
        return modifiedPatches;
    }

    private sealed class SmoothVertexData
    {
        public required Vec3[] LimitPos { get; init; }
        public required bool[] HasSmoothNormal { get; init; }
        public required Vec3[] SmoothNormal { get; init; }
        public required Dictionary<(int From, int To), Vec3> ProjectedHandles { get; init; }
    }

    private static SmoothVertexData PrecomputeSmoothVertexData(
        QuadMesh qm,
        CatmullClarkBezierEvaluator eval,
        HashSet<(int, int)> creases,
        Func<Vec3, Vec3>? boundaryPointProjector)
    {
        int nv = qm.Vertices.Length;
        var limitPos = new Vec3[nv];
        var origHandles = new Dictionary<(int, int), Vec3>(qm.Quads.Length * 8);

        for (int v = 0; v < nv; v++)
        {
            if (!qm.VertexUsed[v]) continue;
            var lp = eval.LimitPosition(v);
            if (boundaryPointProjector is not null && qm.IsBoundaryVertex[v])
            {
                var proj = boundaryPointProjector(lp);
                if (proj.IsFinite) lp = proj;
            }
            limitPos[v] = lp;
        }

        for (int qi = 0; qi < qm.Quads.Length; qi++)
        {
            var q = qm.Quads[qi];
            var bez = eval.ComputeBezierPatch(qi, 0);
            origHandles[(q[0], q[1])] = bez[1, 0];
            origHandles[(q[1], q[0])] = bez[2, 0];
            origHandles[(q[1], q[2])] = bez[3, 1];
            origHandles[(q[2], q[1])] = bez[3, 2];
            origHandles[(q[2], q[3])] = bez[2, 3];
            origHandles[(q[3], q[2])] = bez[1, 3];
            origHandles[(q[3], q[0])] = bez[0, 2];
            origHandles[(q[0], q[3])] = bez[0, 1];
        }

        var hasSmoothNormal = new bool[nv];
        var smoothNormal = new Vec3[nv];
        var projectedHandles = new Dictionary<(int, int), Vec3>(origHandles.Count);

        // Shift handles rigidly if a boundary vertex was projected by boundaryPointProjector.
        foreach (var (edge, hPt) in origHandles)
        {
            var delta = limitPos[edge.Item1] - eval.LimitPosition(edge.Item1);
            projectedHandles[edge] = hPt + delta;
        }

        for (int v = 0; v < nv; v++)
        {
            if (!qm.VertexUsed[v]) continue;
            if (eval.IsSharpCorner(v)) continue;

            var ringP = qm.RingP[v];
            var ringQ = qm.RingQuads[v];
            if (ringQ.Length == 0) continue;

            // Smooth crease vertices (e.g. outer/inner skin rims on solidified shells) split into
            // two independent sectors across the crease: project each sector's interior spoke handles
            // into a shared tangent plane perpendicular to the crease tangent so smooth seams ending
            // on the rim or a styling crease meet with exact 0 deg G1 continuity at the boundary!
            if (eval.IsSmoothCrease(v))
            {
                int n = ringP.Length;
                int k0 = -1, k1 = -1, cCnt = 0;
                for (int k = 0; k < n; k++)
                {
                    if (creases.Contains(QuadMesh.EdgeKey(v, ringP[k])))
                    {
                        if (cCnt == 0) k0 = k;
                        else if (cCnt == 1) k1 = k;
                        cCnt++;
                    }
                }
                if (cCnt == 2 && k0 >= 0 && k1 >= 0)
                {
                    var lpC = limitPos[v];
                    var h0 = projectedHandles.TryGetValue((v, ringP[k0]), out var ph0) ? ph0 : limitPos[ringP[k0]];
                    var h1 = projectedHandles.TryGetValue((v, ringP[k1]), out var ph1) ? ph1 : limitPos[ringP[k1]];
                    var tCrease = h1 - h0;
                    if (tCrease.Length > 1e-12)
                    {
                        tCrease = tCrease.Normalized();
                        for (int sec = 0; sec < 2; sec++)
                        {
                            int sStart = sec == 0 ? k0 : k1;
                            int sEnd = sec == 0 ? k1 : k0;
                            int innerCnt = (sEnd - sStart + n) % n - 1;
                            if (innerCnt < 1) continue;

                            var sectorVerts = new HashSet<int> { ringP[sStart], ringP[sEnd] };
                            var sectorSpokes = new List<int>(innerCnt);
                            for (int step = 1; step <= innerCnt; step++)
                            {
                                int w = ringP[(sStart + step) % n];
                                sectorVerts.Add(w);
                                sectorSpokes.Add(w);
                            }

                            var secNormals = new List<Vec3>(innerCnt + 1);
                            var sumSecN = Vec3.Zero;
                            for (int k = 0; k < ringQ.Length; k++)
                            {
                                int qi = ringQ[k];
                                var q = qm.Quads[qi];
                                int ci = Array.IndexOf(q, v);
                                if (ci < 0) continue;
                                int nbA = q[(ci + 1) & 3];
                                int nbB = q[(ci + 3) & 3];
                                if (!sectorVerts.Contains(nbA) || !sectorVerts.Contains(nbB)) continue;

                                var bez = eval.ComputeBezierPatch(qi, ci);
                                var cr = Vec3.Cross(bez[1, 0] - bez[0, 0], bez[0, 1] - bez[0, 0]);
                                if (cr.Length > 1e-12)
                                {
                                    var nrm = cr.Normalized();
                                    secNormals.Add(nrm);
                                    sumSecN += nrm;
                                }
                            }

                            if (secNormals.Count < 2 || sumSecN.Length < 1e-12) continue;
                            var avgSecN = sumSecN.Normalized();
                            var perpSecN = avgSecN - tCrease * Vec3.Dot(avgSecN, tCrease);
                            if (perpSecN.Length < 1e-12) continue;
                            avgSecN = perpSecN.Normalized();

                            bool secConsistent = true;
                            for (int k = 0; k < secNormals.Count; k++)
                            {
                                if (Vec3.Dot(secNormals[k], avgSecN) < SmoothSeamCosThreshold)
                                {
                                    secConsistent = false;
                                    break;
                                }
                            }
                            if (!secConsistent) continue;

                            for (int k = 0; k < sectorSpokes.Count; k++)
                            {
                                int w = sectorSpokes[k];
                                if (!projectedHandles.TryGetValue((v, w), out var hPt)) continue;
                                var off = hPt - lpC;
                                var offProj = off - avgSecN * Vec3.Dot(off, avgSecN);
                                if (offProj.Length > 1e-12)
                                    projectedHandles[(v, w)] = lpC + offProj;
                            }
                        }
                    }
                }
                continue;
            }

            bool touchesCrease = false;
            for (int k = 0; k < ringP.Length; k++)
            {
                if (creases.Contains(QuadMesh.EdgeKey(v, ringP[k])))
                {
                    touchesCrease = true;
                    break;
                }
            }
            if (touchesCrease) continue;

            var cornerNormals = new List<Vec3>(ringQ.Length);
            var sumN = Vec3.Zero;
            for (int k = 0; k < ringQ.Length; k++)
            {
                int qi = ringQ[k];
                int ci = Array.IndexOf(qm.Quads[qi], v);
                if (ci < 0) continue;
                var bez = eval.ComputeBezierPatch(qi, ci);
                var t1 = bez[1, 0] - bez[0, 0];
                var t2 = bez[0, 1] - bez[0, 0];
                var cr = Vec3.Cross(t1, t2);
                if (cr.Length > 1e-12)
                {
                    var nrm = cr.Normalized();
                    cornerNormals.Add(nrm);
                    sumN += nrm;
                }
            }

            if (cornerNormals.Count == 0 || sumN.Length < 1e-12) continue;
            var avgN = sumN.Normalized();

            bool consistent = true;
            for (int k = 0; k < cornerNormals.Count; k++)
            {
                if (Vec3.Dot(cornerNormals[k], avgN) < SmoothSeamCosThreshold)
                {
                    consistent = false;
                    break;
                }
            }
            if (!consistent) continue;

            hasSmoothNormal[v] = true;
            smoothNormal[v] = avgN;

            // Project all incident boundary end-tangents strictly into the common tangent plane perp to avgN.
            var lp = limitPos[v];
            for (int k = 0; k < ringP.Length; k++)
            {
                int w = ringP[k];
                if (!projectedHandles.TryGetValue((v, w), out var hPt)) continue;
                var off = hPt - lp;
                var offProj = off - avgN * Vec3.Dot(off, avgN);
                if (offProj.Length > 1e-12)
                    projectedHandles[(v, w)] = lp + offProj;
            }
        }

        return new SmoothVertexData
        {
            LimitPos = limitPos,
            HasSmoothNormal = hasSmoothNormal,
            SmoothNormal = smoothNormal,
            ProjectedHandles = projectedHandles
        };
    }

    private sealed class MasterSeamChain
    {
        public required int[] Verts { get; init; } // length L + 1
        public required Vec3[] Poles { get; init; } // length L + 3
        public int Span => Verts.Length - 1;
    }

    /// <summary>
    /// Maximal master-seam chain network built from the union of all patch boundary sides:
    /// fits ONE canonical 100% C2 interpolating cubic B-spline per chain so every patch side
    /// spanning sub-chain [a .. b] extracts an exact (~1e-14 mm) clamped C2 restriction without
    /// T-junction splits.
    /// </summary>
    private sealed class MasterSeamTable
    {
        private readonly List<MasterSeamChain> _chains;
        private readonly Dictionary<(int U, int V), (int ChainIdx, int EdgePos)> _edgeLoc;
        private readonly Dictionary<(int ChainIdx, int A, int B), Vec3[]> _subCache;
        private readonly Dictionary<int, double[]> _flatKnotCache;
        private readonly Dictionary<int, double[,]> _projMatrixCache;

        private MasterSeamTable(
            List<MasterSeamChain> chains,
            Dictionary<(int U, int V), (int ChainIdx, int EdgePos)> edgeLoc,
            Dictionary<int, double[]> flatKnotCache,
            Dictionary<int, double[,]> projMatrixCache)
        {
            _chains = chains;
            _edgeLoc = edgeLoc;
            _subCache = new Dictionary<(int, int, int), Vec3[]>(chains.Count * 2);
            _flatKnotCache = flatKnotCache;
            _projMatrixCache = projMatrixCache;
        }

        public static MasterSeamTable Build(
            QuadMesh qm,
            IReadOnlyList<PackedPatch> patches,
            SmoothVertexData smoothVerts,
            Dictionary<int, double[]> flatKnotCache,
            Dictionary<int, double[,]> projMatrixCache,
            Func<Vec3, Vec3>? boundaryPointProjector)
        {
            var seamEdges = new HashSet<(int U, int V)>(patches.Count * 8);
            var cont = new Dictionary<((int U, int V) Edge, int Vert), (int U, int V)>();
            var conflict = new HashSet<((int U, int V) Edge, int Vert)>();

            void PairStub((int U, int V) e1, (int U, int V) e2, int v)
            {
                if (e1 == e2) return;
                var s1 = (e1, v);
                var s2 = (e2, v);
                if (conflict.Contains(s1) || conflict.Contains(s2)) return;

                if (cont.TryGetValue(s1, out var p1) && p1 != e2)
                {
                    cont.Remove(s1);
                    cont.Remove((p1, v));
                    conflict.Add(s1);
                    conflict.Add((p1, v));
                    return;
                }
                if (cont.TryGetValue(s2, out var p2) && p2 != e1)
                {
                    cont.Remove(s2);
                    cont.Remove((p2, v));
                    conflict.Add(s2);
                    conflict.Add((p2, v));
                    return;
                }

                cont[s1] = e2;
                cont[s2] = e1;
            }

            var quadToPatchInit = new int[qm.Quads.Length];
            Array.Fill(quadToPatchInit, -1);
            for (int pi = 0; pi < patches.Count; pi++)
            {
                var p = patches[pi];
                for (int iu = 0; iu < p.M; iu++)
                for (int iv = 0; iv < p.N; iv++)
                    quadToPatchInit[p.Cells[iu, iv].Quad] = pi;
            }

            bool SideHasTJunction(int patchIdx, int twinQ)
            {
                if (patchIdx < 0) return false;
                var tp = patches[patchIdx];
                for (int ts = 0; ts < 4; ts++)
                {
                    int tSpan = (ts == 0 || ts == 2) ? tp.M : tp.N;
                    if (tSpan <= 1) continue;
                    bool containsQ = false;
                    int firstNb = -2;
                    bool multiNb = false;
                    for (int tk = 0; tk < tSpan; tk++)
                    {
                        var (tqi, tle) = GetSideEdge(tp, ts, tk);
                        if (tqi == twinQ) containsQ = true;
                        int nb = qm.TryGetTwin(tqi, tle, out int ntq, out _) ? quadToPatchInit[ntq] : -1;
                        if (firstNb == -2) firstNb = nb;
                        else if (nb != firstNb) multiNb = true;
                    }
                    if (containsQ && multiNb) return true;
                }
                return false;
            }

            for (int pi = 0; pi < patches.Count; pi++)
            {
                var patch = patches[pi];
                for (int side = 0; side < 4; side++)
                {
                    int span = (side == 0 || side == 2) ? patch.M : patch.N;
                    if (span <= 0) continue;

                    var prevEdge = default((int U, int V));
                    int prevStart = -1;
                    int prevTwinQ = -1;
                    for (int k = 0; k < span; k++)
                    {
                        var (va, vb) = GetSideSegmentVertices(qm, patch, side, k);
                        var (qi, lEdge) = GetSideEdge(patch, side, k);
                        int twinQ = qm.TryGetTwin(qi, lEdge, out int tq, out _) ? tq : -1;
                        var ek = QuadMesh.EdgeKey(va, vb);
                        seamEdges.Add(ek);
                        bool wrapsCornerTJunction = twinQ >= 0 && twinQ == prevTwinQ
                            && SideHasTJunction(quadToPatchInit[twinQ], twinQ);
                        if (k > 0 && !wrapsCornerTJunction && !IsRungeHazardVertex(smoothVerts.LimitPos, prevStart, va, vb))
                            PairStub(prevEdge, ek, va);
                        prevEdge = ek;
                        prevStart = va;
                        prevTwinQ = twinQ;
                    }
                }
            }

            var edgeList = new List<(int U, int V)>(seamEdges);
            edgeList.Sort((x, y) => x.U != y.U ? x.U.CompareTo(y.U) : x.V.CompareTo(y.V));

            var visited = new HashSet<(int U, int V)>(edgeList.Count);
            var chains = new List<MasterSeamChain>();
            var edgeLoc = new Dictionary<(int U, int V), (int ChainIdx, int EdgePos)>(edgeList.Count);

            void RegisterChain(int[] chainVerts)
            {
                var poles = FitMasterChainC2(qm, chainVerts, smoothVerts, flatKnotCache, boundaryPointProjector);
                int cIdx = chains.Count;
                chains.Add(new MasterSeamChain { Verts = chainVerts, Poles = poles });
                for (int k = 0; k < chainVerts.Length - 1; k++)
                    edgeLoc[QuadMesh.EdgeKey(chainVerts[k], chainVerts[k + 1])] = (cIdx, k);
            }

            // 1. Extract all maximal open chains (starting from stubs with no continuation)
            foreach (var e in edgeList)
            {
                if (visited.Contains(e)) continue;
                bool openU = !cont.ContainsKey((e, e.U));
                bool openV = !cont.ContainsKey((e, e.V));
                if (!openU && !openV) continue;

                int startV = openU ? e.U : e.V;
                var verts = new List<int> { startV };
                var curEdge = e;
                int curV = startV;

                while (visited.Add(curEdge))
                {
                    int nextV = curEdge.U == curV ? curEdge.V : curEdge.U;
                    verts.Add(nextV);
                    if (!cont.TryGetValue((curEdge, nextV), out var nextEdge) || visited.Contains(nextEdge))
                        break;
                    curEdge = nextEdge;
                    curV = nextV;
                }

                var arr = verts.ToArray();
                if (!IsCanonicalDirection(arr)) arr = ReverseArray(arr);
                RegisterChain(arr);
            }

            // 2. Extract any remaining pure closed loops, breaking canonically at minimum vertex ID
            foreach (var e in edgeList)
            {
                if (visited.Contains(e)) continue;

                var ring = new List<int> { e.U };
                var curEdge = e;
                int curV = e.U;
                while (visited.Add(curEdge))
                {
                    int nextV = curEdge.U == curV ? curEdge.V : curEdge.U;
                    if (nextV == ring[0]) break;
                    ring.Add(nextV);
                    if (!cont.TryGetValue((curEdge, nextV), out var nextEdge) || visited.Contains(nextEdge))
                        break;
                    curEdge = nextEdge;
                    curV = nextV;
                }

                int L = ring.Count;
                if (L < 2) continue;

                int minIdx = 0;
                for (int i = 1; i < L; i++)
                    if (ring[i] < ring[minIdx]) minIdx = i;

                int nextCand = ring[(minIdx + 1) % L];
                int prevCand = ring[(minIdx - 1 + L) % L];
                int step = nextCand <= prevCand ? 1 : -1;

                var arr = new int[L + 1];
                for (int i = 0; i < L; i++)
                    arr[i] = ring[(minIdx + step * i + L) % L];
                arr[L] = arr[0];

                RegisterChain(arr);
            }

            return new MasterSeamTable(chains, edgeLoc, flatKnotCache, projMatrixCache);
        }

        public bool TryGetSidePoles(int[] verts, out Vec3[] sidePoles)
        {
            sidePoles = [];
            int m = verts.Length - 1;
            if (m <= 0) return false;

            var e0 = QuadMesh.EdgeKey(verts[0], verts[1]);
            if (!_edgeLoc.TryGetValue(e0, out var loc)) return false;

            var chain = _chains[loc.ChainIdx];
            int dir, startPos;
            if (chain.Verts[loc.EdgePos] == verts[0] && chain.Verts[loc.EdgePos + 1] == verts[1])
            {
                dir = 1;
                startPos = loc.EdgePos;
            }
            else if (chain.Verts[loc.EdgePos + 1] == verts[0] && chain.Verts[loc.EdgePos] == verts[1])
            {
                dir = -1;
                startPos = loc.EdgePos + 1;
            }
            else
            {
                return false;
            }

            int endPos = startPos + dir * m;
            if (endPos < 0 || endPos > chain.Span) return false;

            for (int k = 0; k <= m; k++)
            {
                if (chain.Verts[startPos + dir * k] != verts[k])
                    return false;
            }

            int a = Math.Min(startPos, endPos);
            int b = Math.Max(startPos, endPos);
            var key = (loc.ChainIdx, a, b);

            if (!_subCache.TryGetValue(key, out var canonSubPoles))
            {
                if (a == 0 && b == chain.Span)
                {
                    canonSubPoles = chain.Poles;
                }
                else
                {
                    var flatMaster = GetUniformFlatKnots(chain.Span, _flatKnotCache);
                    int nSamp = m * 4 + 1;
                    var samples = new Vec3[nSamp];
                    for (int s = 0; s < nSamp; s++)
                    {
                        double u = a + (double)m * s / (nSamp - 1);
                        samples[s] = Eval1D(chain.Poles, chain.Span + 3, u, flatMaster);
                    }

                    var W = Get1DProjectionMatrix(m, 4, _projMatrixCache, _flatKnotCache);
                    int nu = m + 3;
                    canonSubPoles = new Vec3[nu];
                    for (int r = 0; r < nu; r++)
                    {
                        double x = 0, y = 0, z = 0;
                        for (int s = 0; s < nSamp; s++)
                        {
                            double w = W[r, s];
                            if (w == 0) continue;
                            var pt = samples[s];
                            x += w * pt.X;
                            y += w * pt.Y;
                            z += w * pt.Z;
                        }
                        canonSubPoles[r] = new Vec3(x, y, z);
                    }
                }
                _subCache[key] = canonSubPoles;
            }

            sidePoles = dir > 0 ? canonSubPoles : ReverseArray(canonSubPoles);
            return true;
        }
    }

    private static Vec3 GetProjectedHandle(
        QuadMesh qm,
        SmoothVertexData smoothVerts,
        int fromV,
        int toV,
        Func<Vec3, Vec3>? boundaryPointProjector)
    {
        var p0 = smoothVerts.LimitPos[fromV];
        var p3 = smoothVerts.LimitPos[toV];
        var h = smoothVerts.ProjectedHandles.TryGetValue((fromV, toV), out var ph)
            ? ph
            : (p0 * 2.0 + p3) / 3.0;

        if (boundaryPointProjector is not null &&
            (!qm.HalfEdges.ContainsKey((fromV, toV)) || !qm.HalfEdges.ContainsKey((toV, fromV))))
        {
            var proj = boundaryPointProjector(h);
            if (proj.IsFinite) h = proj;
        }
        return h;
    }

    /// <summary>
    /// Fits ONE canonical 100% C2 (mult=1 internal knots) interpolating cubic B-spline C(u) on u in [0, L]
    /// locking endpoint positions P_0, P_{L+2} and Catmull-Clark endpoint handles P_1, P_{L+1}, and solving
    /// the strictly diagonally dominant (L - 1) x (L - 1) system C(k) == LimitPos[v_k] for k = 1 .. L - 1.
    /// </summary>
    private static Vec3[] FitMasterChainC2(
        QuadMesh qm,
        int[] verts,
        SmoothVertexData smoothVerts,
        Dictionary<int, double[]> flatKnotCache,
        Func<Vec3, Vec3>? boundaryPointProjector)
    {
        int L = verts.Length - 1;
        int np = L + 3;
        var poles = new Vec3[np];

        poles[0] = smoothVerts.LimitPos[verts[0]];
        poles[1] = GetProjectedHandle(qm, smoothVerts, verts[0], verts[1], boundaryPointProjector);
        poles[np - 2] = GetProjectedHandle(qm, smoothVerts, verts[L], verts[L - 1], boundaryPointProjector);
        poles[np - 1] = smoothVerts.LimitPos[verts[L]];

        if (L <= 1) return poles;

        int kFree = L - 1;
        var flat = GetUniformFlatKnots(L, flatKnotCache);
        var A = new double[kFree, kFree];
        var bx = new double[kFree];
        var by = new double[kFree];
        var bz = new double[kFree];

        for (int k = 1; k < L; k++)
        {
            int row = k - 1;
            int sp = SubdToNurbsBuilder.FindSpan(np, 3, k, flat);
            var N = SubdToNurbsBuilder.BasisFuns(sp, k, 3, flat);

            var fixedSum = Vec3.Zero;
            for (int a = 0; a <= 3; a++)
            {
                int r = sp - 3 + a;
                if (r < 2 || r > L)
                    fixedSum += poles[r] * N[a];
                else
                    A[row, r - 2] += N[a];
            }

            var rhs = smoothVerts.LimitPos[verts[k]] - fixedSum;
            bx[row] = rhs.X;
            by[row] = rhs.Y;
            bz[row] = rhs.Z;
        }

        if (SolveLinearSystemMultiRhs(A, bx, by, bz, out var sx, out var sy, out var sz))
        {
            for (int i = 0; i < kFree; i++)
                poles[i + 2] = new Vec3(sx[i], sy[i], sz[i]);
        }
        else
        {
            for (int i = 0; i < kFree; i++)
                poles[i + 2] = smoothVerts.LimitPos[verts[i + 1]];
        }

        return poles;
    }

    private static List<PackedPatch> ResolveTJunctions(
        QuadMesh qm,
        CatmullClarkBezierEvaluator eval,
        IReadOnlyList<PackedPatch> initialPatches,
        SmoothVertexData smoothVerts,
        MasterSeamTable masterSeams,
        Dictionary<int, double[]> flatKnotCache,
        Func<Vec3, Vec3>? boundaryPointProjector,
        double tJunctionTolMm,
        CancellationToken cancellationToken)
    {
        var current = new List<PackedPatch>(initialPatches.Count);
        foreach (var p in initialPatches) current.Add(p);

        for (int pass = 0; pass < 16; pass++)
        {
            cancellationToken.ThrowIfCancellationRequested();

            var quadToPatch = new int[qm.Quads.Length];
            Array.Fill(quadToPatch, -1);
            for (int i = 0; i < current.Count; i++)
            {
                var p = current[i];
                for (int iu = 0; iu < p.M; iu++)
                for (int iv = 0; iv < p.N; iv++)
                    quadToPatch[p.Cells[iu, iv].Quad] = i;
            }

            var next = new List<PackedPatch>(current.Count);
            bool splitAny = false;

            for (int pi = 0; pi < current.Count; pi++)
            {
                var patch = current[pi];
                int splitSide = -1;
                int splitAt = -1;

                for (int side = 0; side < 4 && splitSide < 0; side++)
                {
                    int span = (side == 0 || side == 2) ? patch.M : patch.N;
                    if (span <= 1) continue;

                    // Break any uniform-knot C2 macro-patch side at sharp corners (> 70 deg), extreme
                    // short-next-to-long edge jumps (> 4.5:1), or corner-wrapping rim strips that touch
                    // the exact same adjacent quad on a T-junctioned neighbor side (sharedE >= 2 conflict).
                    int prevV = -1;
                    int prevTwinQ = -1;
                    for (int k = 0; k < span; k++)
                    {
                        var (va, vb) = GetSideSegmentVertices(qm, patch, side, k);
                        var (qi, lEdge) = GetSideEdge(patch, side, k);
                        int twinQ = qm.TryGetTwin(qi, lEdge, out int tq, out _) ? tq : -1;
                        bool wrapsCornerTJunction = false;
                        if (k > 0 && twinQ >= 0 && twinQ == prevTwinQ)
                        {
                            int tpi = quadToPatch[twinQ];
                            if (tpi >= 0)
                            {
                                var tp = current[tpi];
                                for (int ts = 0; ts < 4 && !wrapsCornerTJunction; ts++)
                                {
                                    int tSpan = (ts == 0 || ts == 2) ? tp.M : tp.N;
                                    if (tSpan <= 1) continue;
                                    bool hasQ = false;
                                    int firstNb = -2;
                                    bool multiNb = false;
                                    for (int tk = 0; tk < tSpan; tk++)
                                    {
                                        var (tqi, tle) = GetSideEdge(tp, ts, tk);
                                        if (tqi == twinQ) hasQ = true;
                                        int nb = qm.TryGetTwin(tqi, tle, out int ntq, out _) ? quadToPatch[ntq] : -1;
                                        if (firstNb == -2) firstNb = nb;
                                        else if (nb != firstNb) multiNb = true;
                                    }
                                    if (hasQ && multiNb) wrapsCornerTJunction = true;
                                }
                            }
                        }
                        if (k > 0 && (wrapsCornerTJunction || IsRungeHazardVertex(smoothVerts.LimitPos, prevV, va, vb)))
                        {
                            splitSide = side;
                            splitAt = k;
                            break;
                        }
                        prevV = va;
                        prevTwinQ = twinQ;
                    }
                    if (splitSide >= 0) break;

                    // Collect neighbor patch IDs along this side
                    var nbs = new int[span];
                    for (int k = 0; k < span; k++)
                    {
                        var (qi, edge) = GetSideEdge(patch, side, k);
                        nbs[k] = qm.TryGetTwin(qi, edge, out int tq, out _) ? quadToPatch[tq] : -1;
                    }

                    // Identify runs of identical neighbor patches
                    var runs = new List<(int Start, int Len, int Nb)>();
                    int rStart = 0;
                    for (int k = 1; k <= span; k++)
                    {
                        if (k == span || nbs[k] != nbs[rStart])
                        {
                            runs.Add((rStart, k - rStart, nbs[rStart]));
                            rStart = k;
                        }
                    }

                    if (runs.Count <= 1) continue;

                    // Compare restricted master-seam C2 curve of full side vs each sub-run
                    var (vertsFull, segsFull) = ExtractSideCurveData(qm, eval, patch, side, smoothVerts, boundaryPointProjector);
                    if (!masterSeams.TryGetSidePoles(vertsFull, out var polesFull))
                        polesFull = FitCanonical1DC2(vertsFull, segsFull, flatKnotCache);
                    var flatFull = GetUniformFlatKnots(span, flatKnotCache);

                    foreach (var (subStart, subLen, _) in runs)
                    {
                        var subVerts = new int[subLen + 1];
                        Array.Copy(vertsFull, subStart, subVerts, 0, subLen + 1);

                        if (!masterSeams.TryGetSidePoles(subVerts, out var polesSub))
                        {
                            var subSegs = new Vec3[subLen][];
                            Array.Copy(segsFull, subStart, subSegs, 0, subLen);
                            polesSub = FitCanonical1DC2(subVerts, subSegs, flatKnotCache);
                        }
                        var flatSub = GetUniformFlatKnots(subLen, flatKnotCache);

                        double maxGap = MaxCurveGap(polesFull, span, flatFull, subStart, polesSub, subLen, flatSub);
                        if (maxGap > tJunctionTolMm)
                        {
                            splitSide = side;
                            splitAt = subStart > 0 ? subStart : subStart + subLen;
                            break;
                        }
                    }
                }

                if (splitSide >= 0 && splitAt > 0)
                {
                    if (splitSide == 0 || splitSide == 2)
                    {
                        next.Add(SubPatch(patch, 0, splitAt, 0, patch.N));
                        next.Add(SubPatch(patch, splitAt, patch.M - splitAt, 0, patch.N));
                    }
                    else
                    {
                        next.Add(SubPatch(patch, 0, patch.M, 0, splitAt));
                        next.Add(SubPatch(patch, 0, patch.M, splitAt, patch.N - splitAt));
                    }
                    splitAny = true;
                }
                else
                {
                    next.Add(patch);
                }
            }

            current = next;
            if (!splitAny) break;
        }

        return current;
    }

    /// <summary>
    /// Detects interior side vertices where uniform-knot C2 cubic interpolation would suffer Runge
    /// overshoot/looping: either a sharp bend (&gt; 70 deg) or an extreme short-next-to-long edge-length
    /// jump (&gt; 4:1 with short edge &lt; 6 mm).
    /// </summary>
    private static bool IsRungeHazardVertex(Vec3[] limitPos, int vPrev, int vCur, int vNext)
    {
        var e1 = limitPos[vCur] - limitPos[vPrev];
        var e2 = limitPos[vNext] - limitPos[vCur];
        double l1 = e1.Length;
        double l2 = e2.Length;
        if (l1 < 1e-9 || l2 < 1e-9) return true;
        double cosTurn = Vec3.Dot(e1, e2) / (l1 * l2);
        if (cosTurn < 0.342) return true; // > 70 deg sharp corner
        double minL = Math.Min(l1, l2);
        double maxL = Math.Max(l1, l2);
        return minL < 4.5 && maxL > 4.5 * minL;
    }

    private static double MaxCurveGap(
        Vec3[] polesFull, int spanFull, double[] flatFull, int offset,
        Vec3[] polesSub, int spanSub, double[] flatSub)
    {
        int nuFull = spanFull + 3;
        int nuSub = spanSub + 3;
        int samples = spanSub * 8;
        double maxDist = 0.0;

        for (int s = 0; s <= samples; s++)
        {
            double uSub = (double)spanSub * s / samples;
            double uFull = offset + uSub;
            var pFull = Eval1D(polesFull, nuFull, uFull, flatFull);
            var pSub = Eval1D(polesSub, nuSub, uSub, flatSub);
            double d = (pFull - pSub).Length;
            if (d > maxDist) maxDist = d;
        }
        return maxDist;
    }

    private static Vec3[,] FitInitialC2Poles(
        CatmullClarkBezierEvaluator eval,
        PackedPatch patch,
        Dictionary<int, double[,]> projCache,
        Dictionary<int, double[]> flatKnotCache)
    {
        int m = patch.M, n = patch.N;
        int nu = m + 3, nv = n + 3;

        // Precompute Bezier patches for every quad cell
        var bezGrid = new Vec3[m, n][,];
        for (int iu = 0; iu < m; iu++)
        for (int iv = 0; iv < n; iv++)
        {
            var (qi, rot) = patch.Cells[iu, iv];
            bezGrid[iu, iv] = eval.ComputeBezierPatch(qi, rot);
        }

        // Dense 4-per-span limit-surface sample grid
        const int SamplesPerSpan = 4;
        int suCount = m * SamplesPerSpan + 1;
        int svCount = n * SamplesPerSpan + 1;
        var samples = new Vec3[suCount, svCount];

        for (int iu = 0; iu < suCount; iu++)
        {
            int cellU = Math.Min(m - 1, iu / SamplesPerSpan);
            double locU = (double)(iu - cellU * SamplesPerSpan) / SamplesPerSpan;
            for (int iv = 0; iv < svCount; iv++)
            {
                int cellV = Math.Min(n - 1, iv / SamplesPerSpan);
                double locV = (double)(iv - cellV * SamplesPerSpan) / SamplesPerSpan;
                samples[iu, iv] = QuadMeshQuality.EvalBezier(bezGrid[cellU, cellV], locU, locV);
            }
        }

        // Separable 1D-U then 1D-V cubic B-spline least-squares projection (exact on regular grids!)
        var wU = Get1DProjectionMatrix(m, SamplesPerSpan, projCache, flatKnotCache);
        var wV = Get1DProjectionMatrix(n, SamplesPerSpan, projCache, flatKnotCache);

        var temp = new Vec3[nu, svCount];
        for (int iv = 0; iv < svCount; iv++)
        {
            for (int r = 0; r < nu; r++)
            {
                double x = 0, y = 0, z = 0;
                for (int iu = 0; iu < suCount; iu++)
                {
                    double w = wU[r, iu];
                    if (w == 0) continue;
                    var pt = samples[iu, iv];
                    x += w * pt.X;
                    y += w * pt.Y;
                    z += w * pt.Z;
                }
                temp[r, iv] = new Vec3(x, y, z);
            }
        }

        var poles = new Vec3[nu, nv];
        for (int r = 0; r < nu; r++)
        {
            for (int c = 0; c < nv; c++)
            {
                double x = 0, y = 0, z = 0;
                for (int iv = 0; iv < svCount; iv++)
                {
                    double w = wV[c, iv];
                    if (w == 0) continue;
                    var pt = temp[r, iv];
                    x += w * pt.X;
                    y += w * pt.Y;
                    z += w * pt.Z;
                }
                poles[r, c] = new Vec3(x, y, z);
            }
        }

        return poles;
    }

    /// <summary>
    /// Builds the (span+3) x (span*samplesPerSpan+1) 1D linear projection matrix mapping dense
    /// uniform curve samples to clamped uniform C2 cubic B-spline poles with exact endpoint interpolation.
    /// Reproduces every clamped uniform C2 cubic B-spline to machine precision (~1e-15).
    /// </summary>
    private static double[,] Get1DProjectionMatrix(
        int span,
        int samplesPerSpan,
        Dictionary<int, double[,]> cache,
        Dictionary<int, double[]> flatKnotCache)
    {
        if (cache.TryGetValue(span, out var existing)) return existing;

        int nu = span + 3;
        int nSamp = span * samplesPerSpan + 1;
        var flatU = GetUniformFlatKnots(span, flatKnotCache);

        // Full basis matrix B[s, r] = N_r(u_s)
        var B = new double[nSamp, nu];
        for (int s = 0; s < nSamp; s++)
        {
            double u = (double)span * s / (nSamp - 1);
            int sp = SubdToNurbsBuilder.FindSpan(nu, 3, u, flatU);
            var N = SubdToNurbsBuilder.BasisFuns(sp, u, 3, flatU);
            for (int a = 0; a <= 3; a++)
                B[s, sp - 3 + a] = N[a];
        }

        // Lock P_0 = sample[0] and P_{nu-1} = sample[nSamp-1]; solve least-squares for P_1..P_{nu-2}.
        int kFree = nu - 2;
        var ata = new double[kFree, kFree];
        for (int i = 0; i < kFree; i++)
        for (int j = 0; j < kFree; j++)
        {
            double sum = 0;
            for (int s = 0; s < nSamp; s++) sum += B[s, i + 1] * B[s, j + 1];
            ata[i, j] = sum;
        }

        // Compute inverse of ata via Cholesky / Gaussian elimination column by column.
        var ataInv = InvertMatrix(ata);

        // For each sample s, residual contribution to interior poles is:
        // y_adj(s) = y(s) - B[s, 0] * y(0) - B[s, nu-1] * y(nSamp-1).
        // Let M_adj[s, t] = delta(s,t) - B[s,0]*delta(t,0) - B[s,nu-1]*delta(t,nSamp-1).
        // Then P_int = ataInv * B_int^T * M_adj * y.
        var W = new double[nu, nSamp];
        W[0, 0] = 1.0;
        W[nu - 1, nSamp - 1] = 1.0;

        // First compute C[i, s] = sum_j ataInv[i, j] * B[s, j + 1]
        var C = new double[kFree, nSamp];
        for (int i = 0; i < kFree; i++)
        for (int s = 0; s < nSamp; s++)
        {
            double sum = 0;
            for (int j = 0; j < kFree; j++) sum += ataInv[i, j] * B[s, j + 1];
            C[i, s] = sum;
        }

        // Fold endpoint subtraction into column 0 and column nSamp-1
        for (int i = 0; i < kFree; i++)
        {
            double subFirst = 0, subLast = 0;
            for (int s = 0; s < nSamp; s++)
            {
                subFirst += C[i, s] * B[s, 0];
                subLast += C[i, s] * B[s, nu - 1];
                W[i + 1, s] = C[i, s];
            }
            W[i + 1, 0] -= subFirst;
            W[i + 1, nSamp - 1] -= subLast;
        }

        cache[span] = W;
        return W;
    }

    private static void AssignCanonicalBoundaryCurves(
        QuadMesh qm,
        CatmullClarkBezierEvaluator eval,
        PackedPatch patch,
        Vec3[,] poles,
        SmoothVertexData smoothVerts,
        MasterSeamTable masterSeams,
        Dictionary<VertexChainKey, Vec3[]> sharedCache,
        Dictionary<int, double[]> flatKnotCache,
        Func<Vec3, Vec3>? boundaryPointProjector)
    {
        int nu = patch.M + 3, nv = patch.N + 3;
        var oldPoles = (Vec3[,])poles.Clone();

        for (int side = 0; side < 4; side++)
        {
            var (verts, segs) = ExtractSideCurveData(qm, eval, patch, side, smoothVerts, boundaryPointProjector);
            if (masterSeams.TryGetSidePoles(verts, out var masterSidePoles))
            {
                WriteSidePoles(poles, nu, nv, side, masterSidePoles);
                continue;
            }

            bool canonicalForward = IsCanonicalDirection(verts);

            var canonVerts = canonicalForward ? verts : ReverseArray(verts);
            var key = new VertexChainKey(canonVerts);

            if (!sharedCache.TryGetValue(key, out var canonPoles))
            {
                var canonSegs = canonicalForward ? segs : ReverseBezierChain(segs);
                canonPoles = Fit1DC2FromBezierChain(canonSegs, flatKnotCache);
                sharedCache[key] = canonPoles;
            }

            var curvePoles = canonicalForward ? canonPoles : ReverseArray(canonPoles);
            WriteSidePoles(poles, nu, nv, side, curvePoles);
        }

        // Transfinite Coons boundary-delta propagation: smoothly carry interior poles along with any
        // canonical master-seam boundary shift so thin 1-span rim strips & tight fillets never invert
        // their cross-boundary tangent when boundary poles shift relative to FitInitialC2Poles.
        var deltaGrid = new Vec3[nu, nv];
        bool anyDelta = false;
        for (int r = 0; r < nu; r++)
        {
            var d0 = poles[r, 0] - oldPoles[r, 0];
            var d1 = poles[r, nv - 1] - oldPoles[r, nv - 1];
            deltaGrid[r, 0] = d0;
            deltaGrid[r, nv - 1] = d1;
            if (d0.Length > 1e-6 || d1.Length > 1e-6) anyDelta = true;
        }
        for (int c = 0; c < nv; c++)
        {
            var d0 = poles[0, c] - oldPoles[0, c];
            var d1 = poles[nu - 1, c] - oldPoles[nu - 1, c];
            deltaGrid[0, c] = d0;
            deltaGrid[nu - 1, c] = d1;
            if (d0.Length > 1e-6 || d1.Length > 1e-6) anyDelta = true;
        }
        if (anyDelta)
        {
            var coonsDelta = BuildBilinearCoonsPoleGrid(deltaGrid, patch.M, patch.N, flatKnotCache);
            for (int r = 1; r < nu - 1; r++)
            for (int c = 1; c < nv - 1; c++)
                poles[r, c] += coonsDelta[r, c];
        }
    }

    private static Vec3[] FitCanonical1DC2(
        int[] verts,
        Vec3[][] segs,
        Dictionary<int, double[]> flatKnotCache)
    {
        bool canonicalForward = IsCanonicalDirection(verts);
        var canonSegs = canonicalForward ? segs : ReverseBezierChain(segs);
        var canonPoles = Fit1DC2FromBezierChain(canonSegs, flatKnotCache);
        return canonicalForward ? canonPoles : ReverseArray(canonPoles);
    }

    /// <summary>
    /// Fits a clamped uniform C2 cubic B-spline (L+3 poles, internal knot mult=1) to L cubic Bezier
    /// segments, preserving exact endpoint positions (Q[0], Q[L+2]) and endpoint tangents (Q[1], Q[L+1]).
    /// </summary>
    private static Vec3[] Fit1DC2FromBezierChain(Vec3[][] segs, Dictionary<int, double[]> flatKnotCache)
    {
        int span = segs.Length;
        int nu = span + 3;
        var poles = new Vec3[nu];

        poles[0] = segs[0][0];
        poles[1] = segs[0][1];
        poles[nu - 2] = segs[span - 1][2];
        poles[nu - 1] = segs[span - 1][3];

        if (span == 1) return poles;

        // Solve least-squares for strictly interior poles Q[2..nu-3] (K = span - 1 unknowns).
        // Symmetric sampling guarantees direction-invariant results and exact C2 uniform B-spline reproduction.
        int kFree = span - 1;
        var flatU = GetUniformFlatKnots(span, flatKnotCache);
        var H = new double[kFree, kFree];
        var rhsX = new double[kFree];
        var rhsY = new double[kFree];
        var rhsZ = new double[kFree];

        void AddSample(double u, Vec3 target, double weight)
        {
            int sp = SubdToNurbsBuilder.FindSpan(nu, 3, u, flatU);
            var N = SubdToNurbsBuilder.BasisFuns(sp, u, 3, flatU);

            var fixedSum = Vec3.Zero;
            for (int a = 0; a <= 3; a++)
            {
                int r = sp - 3 + a;
                if (r < 2 || r > nu - 3)
                    fixedSum += poles[r] * N[a];
            }
            var adj = target - fixedSum;

            for (int a = 0; a <= 3; a++)
            {
                int ra = sp - 3 + a;
                if (ra < 2 || ra > nu - 3) continue;
                int ia = ra - 2;
                double wa = weight * N[a];
                rhsX[ia] += wa * adj.X;
                rhsY[ia] += wa * adj.Y;
                rhsZ[ia] += wa * adj.Z;
                for (int b = 0; b <= 3; b++)
                {
                    int rb = sp - 3 + b;
                    if (rb < 2 || rb > nu - 3) continue;
                    H[ia, rb - 2] += wa * N[b];
                }
            }
        }

        double[] interiorTs = [0.2, 0.4, 0.6, 0.8];
        for (int i = 0; i < span; i++)
        {
            var seg = segs[i];
            for (int tIdx = 0; tIdx < interiorTs.Length; tIdx++)
            {
                double t = interiorTs[tIdx];
                AddSample(i + t, EvalBezier1D(seg, t), 1.0);
            }
            if (i > 0)
            {
                // Exact knot joint interpolation weight
                AddSample(i, seg[0], 2.0);
            }
        }

        if (SolveLinearSystemMultiRhs(H, rhsX, rhsY, rhsZ, out var sx, out var sy, out var sz))
        {
            for (int i = 0; i < kFree; i++)
                poles[i + 2] = new Vec3(sx[i], sy[i], sz[i]);
        }
        else
        {
            // Safe linear fallback (should never occur for full-rank B-spline Gram matrix)
            for (int i = 0; i < kFree; i++)
                poles[i + 2] = segs[i + 1][0];
        }

        return poles;
    }

    private static (int[] Vertices, Vec3[][] Segs) ExtractSideCurveData(
        QuadMesh qm,
        CatmullClarkBezierEvaluator eval,
        PackedPatch patch,
        int side,
        SmoothVertexData smoothVerts,
        Func<Vec3, Vec3>? boundaryPointProjector)
    {
        int span = (side == 0 || side == 2) ? patch.M : patch.N;
        var verts = new int[span + 1];
        var segs = new Vec3[span][];

        for (int k = 0; k < span; k++)
        {
            var (qi, localEdge) = GetSideEdge(patch, side, k);
            var q = qm.Quads[qi];
            int va, vb;
            if (side == 0 || side == 1)
            {
                va = q[localEdge];
                vb = q[(localEdge + 1) & 3];
            }
            else
            {
                // Side 2 (Top, u=0..M) and Side 3 (Left, v=0..N) traverse opposite to quad CCW half-edge.
                va = q[(localEdge + 1) & 3];
                vb = q[localEdge];
            }

            if (k == 0) verts[0] = va;
            verts[k + 1] = vb;

            var p0 = smoothVerts.LimitPos[va];
            var p3 = smoothVerts.LimitPos[vb];
            var p1 = smoothVerts.ProjectedHandles.TryGetValue((va, vb), out var h1) ? h1 : (p0 * 2.0 + p3) / 3.0;
            var p2 = smoothVerts.ProjectedHandles.TryGetValue((vb, va), out var h2) ? h2 : (p3 * 2.0 + p0) / 3.0;

            // Optional open-boundary curve fairing projection (provided by caller/Wave-2).
            if (boundaryPointProjector is not null && !qm.TryGetTwin(qi, localEdge, out _, out _))
            {
                var q1 = boundaryPointProjector(p1);
                var q2 = boundaryPointProjector(p2);
                if (q1.IsFinite) p1 = q1;
                if (q2.IsFinite) p2 = q2;
            }

            segs[k] = [p0, p1, p2, p3];
        }

        return (verts, segs);
    }

    private static int CoupleCrossSeamG1(
        QuadMesh qm,
        List<PackedPatch> patches,
        Vec3[][,] poleGrids,
        HashSet<(int, int)> creases,
        SmoothVertexData smoothVerts,
        Dictionary<int, double[]> flatKnotCache,
        CancellationToken cancellationToken,
        Vec3[][,]? initialPoleGrids = null,
        Func<int, SpatialSurfaceIndex?>? oppositeIndexForPatch = null,
        double g1OppositeMinClearMm = 0.0,
        double scaleFactor = 1.0)
    {
        int nPatches = patches.Count;
        if (nPatches == 0) return 0;

        // Map every boundary quad half-edge (qi, edge) -> (patchIdx, side, offsetAlongSide)
        var halfEdgeToSide = new Dictionary<(int Quad, int Edge), (int Patch, int Side, int Offset)>(nPatches * 16);
        for (int pi = 0; pi < nPatches; pi++)
        {
            var patch = patches[pi];
            for (int side = 0; side < 4; side++)
            {
                int span = (side == 0 || side == 2) ? patch.M : patch.N;
                for (int k = 0; k < span; k++)
                {
                    var (qi, edge) = GetSideEdge(patch, side, k);
                    halfEdgeToSide[(qi, edge)] = (pi, side, k);
                }
            }
        }

        // Discover all smooth shared macro-seams (1-to-1 full seams, partial T-junction seams, and staggered overlaps)
        var fullSeams = new List<FullSeam>();
        var partialSeams = new List<PartialSeam>();
        var staggeredSeams = new List<StaggeredSeam>();
        var seenFullPairs = new HashSet<(int, int, int, int)>();
        var seenStaggered = new HashSet<(int, int, int, int, int, int)>();

        for (int pi = 0; pi < nPatches; pi++)
        {
            var pA = patches[pi];
            for (int sA = 0; sA < 4; sA++)
            {
                int spanA = (sA == 0 || sA == 2) ? pA.M : pA.N;
                int k = 0;
                while (k < spanA)
                {
                    var (qi, edge) = GetSideEdge(pA, sA, k);
                    if (!qm.TryGetTwin(qi, edge, out int tq, out int te) ||
                        !halfEdgeToSide.TryGetValue((tq, te), out var nb))
                    {
                        k++;
                        continue;
                    }

                    int pBIdx = nb.Patch;
                    int sB = nb.Side;
                    int firstOffB = nb.Offset;
                    int runStart = k;
                    int runLen = 1;
                    int dirB = 0;

                    while (k + runLen < spanA)
                    {
                        var (qi2, edge2) = GetSideEdge(pA, sA, k + runLen);
                        if (!qm.TryGetTwin(qi2, edge2, out int tq2, out int te2) ||
                            !halfEdgeToSide.TryGetValue((tq2, te2), out var nb2))
                            break;
                        if (nb2.Patch != pBIdx || nb2.Side != sB) break;
                        int step = nb2.Offset - (firstOffB + dirB * (runLen - 1));
                        if (runLen == 1)
                        {
                            if (step != 1 && step != -1) break;
                            dirB = step;
                        }
                        else if (step != dirB) break;
                        runLen++;
                    }

                    k += runLen;

                    // Determine parameter direction alignment between sA (increasing k) and sB.
                    // Check endpoints of the first matched edge (runStart):
                    bool revB;
                    if (runLen > 1)
                    {
                        revB = dirB < 0;
                    }
                    else
                    {
                        var (vStartA, vEndA) = GetSideSegmentVertices(qm, pA, sA, runStart);
                        var (vStartB, vEndB) = GetSideSegmentVertices(qm, patches[pBIdx], sB, firstOffB);
                        revB = (vStartA == vEndB && vEndA == vStartB);
                    }

                    int offBMin = revB ? firstOffB - (runLen - 1) : firstOffB;
                    var pB = patches[pBIdx];
                    int spanB = (sB == 0 || sB == 2) ? pB.M : pB.N;

                    // Verify none of the shared quad edges are creases AND initial dihedral < 28 deg
                    if (!IsSmoothRun(qm, pA, sA, runStart, poleGrids[pi], pB, sB, offBMin, revB, runLen, poleGrids[pBIdx], creases, flatKnotCache))
                        continue;

                    if (runLen == spanA && runLen == spanB)
                    {
                        // 1-to-1 full macro-seam
                        var pairKey = (pi < pBIdx || (pi == pBIdx && sA < sB))
                            ? (pi, sA, pBIdx, sB)
                            : (pBIdx, sB, pi, sA);
                        if (!seenFullPairs.Add(pairKey)) continue;

                        var (vStart, _) = GetSideSegmentVertices(qm, pA, sA, 0);
                        var (_, vEnd) = GetSideSegmentVertices(qm, pA, sA, spanA - 1);
                        fullSeams.Add(new FullSeam(pi, sA, false, pBIdx, sB, revB, runLen, vStart, vEnd));
                    }
                    else if (runLen == spanB && runLen < spanA)
                    {
                        // Short patch B sits along [runStart .. runStart + runLen] of long patch A
                        partialSeams.Add(new PartialSeam(pi, sA, false, runStart, pBIdx, sB, revB, runLen));
                    }
                    else if (runLen < spanA && runLen < spanB)
                    {
                        var stKey = (pi < pBIdx || (pi == pBIdx && sA < sB))
                            ? (pi, sA, runStart, pBIdx, sB, offBMin)
                            : (pBIdx, sB, offBMin, pi, sA, runStart);
                        if (seenStaggered.Add(stKey))
                            staggeredSeams.Add(new StaggeredSeam(pi, sA, runStart, pBIdx, sB, offBMin, revB, runLen));
                    }
                }
            }
        }

        if (fullSeams.Count == 0 && partialSeams.Count == 0 && staggeredSeams.Count == 0) return 0;

        // Snapshot unconstrained pre-G1 pole grids, corner-interior normals, and fixed boundary corner normals
        // plus vertex-to-patch-corner incidence so any torn corner (>= 30 deg normal twist) releases G1 lock
        // symmetrically across all patches sharing that corner vertex (preventing seam crossovers and folds).
        var unconstrainedPoles = new Vec3[nPatches][,];
        var unconstrainedCornerNormals = new Vec3[nPatches][,]; // [4 corners, 2: interior corner normal, fixed boundary corner normal]
        var patchCornerVertices = new int[nPatches, 4];
        var vertexToPatchCorners = new Dictionary<int, List<(int PatchIdx, int Corner)>>(nPatches * 2);
        var cornerReleased = new bool[nPatches, 4];
        var releasedPoleMask = new bool[nPatches][,];
        int tornCornersReleased = 0;

        for (int i = 0; i < nPatches; i++)
        {
            var p = patches[i];
            int nu = p.M + 3, nv = p.N + 3;
            unconstrainedPoles[i] = (Vec3[,])poleGrids[i].Clone();
            releasedPoleMask[i] = new bool[nu, nv];
            var flatU = GetUniformFlatKnots(p.M, flatKnotCache);
            var flatV = GetUniformFlatKnots(p.N, flatKnotCache);
            var cNormals = new Vec3[4, 2];
            for (int corner = 0; corner < 4; corner++)
            {
                cNormals[corner, 0] = EvalCornerInteriorNormal(unconstrainedPoles[i], p.M, p.N, corner, flatU, flatV);
                cNormals[corner, 1] = EvalFixedCornerBoundaryNormal(unconstrainedPoles[i], p.M, p.N, corner, flatU, flatV);

                int cv = GetPatchCornerVertex(qm, p, corner);
                patchCornerVertices[i, corner] = cv;
                if (!vertexToPatchCorners.TryGetValue(cv, out var inc))
                    vertexToPatchCorners[cv] = inc = new List<(int, int)>(4);
                inc.Add((i, corner));
            }
            unconstrainedCornerNormals[i] = cNormals;
        }

        var deltaSum = new Vec3[nPatches][,];
        var deltaCount = new int[nPatches][,];
        for (int i = 0; i < nPatches; i++)
        {
            int nu = patches[i].M + 3, nv = patches[i].N + 3;
            deltaSum[i] = new Vec3[nu, nv];
            deltaCount[i] = new int[nu, nv];
        }

        // 6 coupled full+partial+staggered passes followed by 8 pure normal-alignment polish passes across
        // ALL smooth seams (eliminating corner-pole drift between full, partial, and staggered overlaps).
        const int CoupledPasses = 6;
        const int PolishPasses = 16;
        int totalPasses = CoupledPasses + PolishPasses;
        for (int pass = 0; pass < totalPasses; pass++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (int i = 0; i < nPatches; i++)
            {
                Array.Clear(deltaSum[i]);
                Array.Clear(deltaCount[i]);
            }

            // 1-to-1 full macro-seams: coupled Liu-Hoschek/Peters alignment on early passes,
            // pure normal-direction polish on final passes so varying quad aspect ratios never stall convergence.
            foreach (var seam in fullSeams)
            {
                int L = seam.Span;
                int np = L + 3;
                var flat = GetUniformFlatKnots(L, flatKnotCache);
                var g = GrevilleAbscissae(L, flat);

                var bA = ReadSidePoles(poleGrids[seam.PatchA], patches[seam.PatchA].M + 3, patches[seam.PatchA].N + 3, seam.SideA, seam.RevA);
                var rA = ReadFirstInteriorRow(poleGrids[seam.PatchA], patches[seam.PatchA].M + 3, patches[seam.PatchA].N + 3, seam.SideA, seam.RevA);
                var rB = ReadFirstInteriorRow(poleGrids[seam.PatchB], patches[seam.PatchB].M + 3, patches[seam.PatchB].N + 3, seam.SideB, seam.RevB);

                double signA = OutwardSideNormalSign(seam.SideA, seam.RevA);
                double signB = OutwardSideNormalSign(seam.SideB, seam.RevB);

                if (pass < CoupledPasses)
                {
                    ComputeEndpointG1Coeff(
                        bA, rA, rB, np, 0.0, flat, signA, signB,
                        smoothVerts.HasSmoothNormal[seam.StartVertex] ? smoothVerts.SmoothNormal[seam.StartVertex] : (Vec3?)null,
                        out double lambda0, out double mu0);

                    ComputeEndpointG1Coeff(
                        bA, rA, rB, np, L, flat, signA, signB,
                        smoothVerts.HasSmoothNormal[seam.EndVertex] ? smoothVerts.SmoothNormal[seam.EndVertex] : (Vec3?)null,
                        out double lambda1, out double mu1);

                    AccumulateCoupledFullSeamG1(
                        bA, rA, rB, g, flat, L, lambda0, mu0, lambda1, mu1,
                        deltaSum[seam.PatchA], deltaCount[seam.PatchA],
                        patches[seam.PatchA].M + 3, patches[seam.PatchA].N + 3, seam.SideA, seam.RevA,
                        deltaSum[seam.PatchB], deltaCount[seam.PatchB],
                        patches[seam.PatchB].M + 3, patches[seam.PatchB].N + 3, seam.SideB, seam.RevB);
                }
                else
                {
                    Vec3 EvalAvgNormal(double u)
                    {
                        var tan = Eval1DDeriv(bA, np, u, flat);
                        if (tan.Length < 1e-12) return Vec3.Zero;
                        var tUnit = tan.Normalized();
                        var nA = Vec3.Cross(tUnit, EvalCrossDeriv(bA, rA, np, u, flat)) * signA;
                        var nB = Vec3.Cross(tUnit, EvalCrossDeriv(bA, rB, np, u, flat)) * signB;
                        if (nA.Length < 1e-12 || nB.Length < 1e-12) return Vec3.Zero;
                        var nAvg = nA.Normalized() + nB.Normalized();
                        if (nAvg.Length < 1e-12) return Vec3.Zero;
                        nAvg = nAvg.Normalized();
                        var nPerp = nAvg - tUnit * Vec3.Dot(nAvg, tUnit);
                        return nPerp.Length > 1e-12 ? nPerp.Normalized() : nAvg;
                    }

                    var moveDirs = new Vec3[np];
                    for (int c = 1; c <= L + 1; c++)
                        moveDirs[c] = EvalAvgNormal(g[c]);

                    int nSamples = L * 4;
                    var sampleU = new double[nSamples];
                    var sampleN = new Vec3[nSamples];
                    for (int k = 0; k < nSamples; k++)
                    {
                        double u = (k + 0.5) / 4.0;
                        sampleU[k] = u;
                        sampleN[k] = EvalAvgNormal(u);
                    }

                    AccumulateSeamNormalAlignment(
                        bA, rA, moveDirs, sampleU, sampleN, flat, L,
                        deltaSum[seam.PatchA], deltaCount[seam.PatchA],
                        patches[seam.PatchA].M + 3, patches[seam.PatchA].N + 3, seam.SideA, seam.RevA);

                    AccumulateSeamNormalAlignment(
                        bA, rB, moveDirs, sampleU, sampleN, flat, L,
                        deltaSum[seam.PatchB], deltaCount[seam.PatchB],
                        patches[seam.PatchB].M + 3, patches[seam.PatchB].N + 3, seam.SideB, seam.RevB);
                }
            }

            // Staggered partial overlaps: strictly localize normal alignment to the overlapping pole subset
            // so poles outside [off .. off + span] are untouched (zero ripple onto adjacent neighbors).
            foreach (var st in staggeredSeams)
            {
                var pA = patches[st.PatchA];
                var pB = patches[st.PatchB];
                int spanA = (st.SideA == 0 || st.SideA == 2) ? pA.M : pA.N;
                int spanB = (st.SideB == 0 || st.SideB == 2) ? pB.M : pB.N;
                var flatA = GetUniformFlatKnots(spanA, flatKnotCache);
                var flatB = GetUniformFlatKnots(spanB, flatKnotCache);
                var gA = GrevilleAbscissae(spanA, flatA);
                var gB = GrevilleAbscissae(spanB, flatB);

                var bA = ReadSidePoles(poleGrids[st.PatchA], pA.M + 3, pA.N + 3, st.SideA, false);
                var rA = ReadFirstInteriorRow(poleGrids[st.PatchA], pA.M + 3, pA.N + 3, st.SideA, false);
                var bB = ReadSidePoles(poleGrids[st.PatchB], pB.M + 3, pB.N + 3, st.SideB, false);
                var rB = ReadFirstInteriorRow(poleGrids[st.PatchB], pB.M + 3, pB.N + 3, st.SideB, false);
                double signA = OutwardSideNormalSign(st.SideA, false);
                double signB = OutwardSideNormalSign(st.SideB, false);

                int nSamp = st.Span * 4;
                var sUA = new double[nSamp];
                var sUB = new double[nSamp];
                var sNA = new Vec3[nSamp];
                var sNB = new Vec3[nSamp];

                for (int k = 0; k < nSamp; k++)
                {
                    double uLoc = (k + 0.5) / 4.0;
                    double uA = st.OffsetA + uLoc;
                    double uB = st.RevB ? (st.OffsetBMin + st.Span - uLoc) : (st.OffsetBMin + uLoc);
                    sUA[k] = uA;
                    sUB[k] = uB;

                    var tA = Eval1DDeriv(bA, spanA + 3, uA, flatA);
                    var tB = Eval1DDeriv(bB, spanB + 3, uB, flatB);
                    var nA = Vec3.Cross(tA, EvalCrossDeriv(bA, rA, spanA + 3, uA, flatA)) * signA;
                    var nB = Vec3.Cross(tB, EvalCrossDeriv(bB, rB, spanB + 3, uB, flatB)) * signB;
                    if (nA.Length < 1e-12 || nB.Length < 1e-12) continue;
                    var nAvg = nA.Normalized() + nB.Normalized();
                    if (nAvg.Length < 1e-12) continue;
                    nAvg = nAvg.Normalized();

                    if (tA.Length > 1e-12)
                    {
                        var tu = tA.Normalized();
                        var npA = nAvg - tu * Vec3.Dot(nAvg, tu);
                        sNA[k] = npA.Length > 1e-12 ? npA.Normalized() : nAvg;
                    }
                    else sNA[k] = nAvg;

                    if (tB.Length > 1e-12)
                    {
                        var tu = tB.Normalized();
                        var npB = nAvg - tu * Vec3.Dot(nAvg, tu);
                        sNB[k] = npB.Length > 1e-12 ? npB.Normalized() : nAvg;
                    }
                    else sNB[k] = nAvg;
                }

                AccumulateLocalizedSeamNormalAlignment(
                    bA, rA, gA, sUA, sNA, flatA, spanA, st.OffsetA, st.Span,
                    deltaSum[st.PatchA], deltaCount[st.PatchA],
                    pA.M + 3, pA.N + 3, st.SideA, false);

                AccumulateLocalizedSeamNormalAlignment(
                    bB, rB, gB, sUB, sNB, flatB, spanB, st.OffsetBMin, st.Span,
                    deltaSum[st.PatchB], deltaCount[st.PatchB],
                    pB.M + 3, pB.N + 3, st.SideB, false);
            }

            // Partial T-junction seams: on coupled passes, align BOTH pShort and the localized overlapping
            // poles of pLong toward their shared average normal so pLong meets pShort's locked T-junction
            // endpoint handles; on polish passes, lock pShort cleanly onto pLong's converged normal field.
            foreach (var pSeam in partialSeams)
            {
                int Ls = pSeam.Span;
                int npS = Ls + 3;
                var flatS = GetUniformFlatKnots(Ls, flatKnotCache);
                var gS = GrevilleAbscissae(Ls, flatS);

                var pLong = patches[pSeam.LongPatch];
                int spanL = (pSeam.LongSide == 0 || pSeam.LongSide == 2) ? pLong.M : pLong.N;
                int npL = spanL + 3;
                var flatL = GetUniformFlatKnots(spanL, flatKnotCache);
                var gL = GrevilleAbscissae(spanL, flatL);
                var bL = ReadSidePoles(poleGrids[pSeam.LongPatch], pLong.M + 3, pLong.N + 3, pSeam.LongSide, pSeam.RevLong);
                var rL = ReadFirstInteriorRow(poleGrids[pSeam.LongPatch], pLong.M + 3, pLong.N + 3, pSeam.LongSide, pSeam.RevLong);
                double signL = OutwardSideNormalSign(pSeam.LongSide, pSeam.RevLong);

                var pShort = patches[pSeam.ShortPatch];
                var bS = ReadSidePoles(poleGrids[pSeam.ShortPatch], pShort.M + 3, pShort.N + 3, pSeam.ShortSide, pSeam.RevShort);
                var rS = ReadFirstInteriorRow(poleGrids[pSeam.ShortPatch], pShort.M + 3, pShort.N + 3, pSeam.ShortSide, pSeam.RevShort);
                double signS = OutwardSideNormalSign(pSeam.ShortSide, pSeam.RevShort);

                Vec3 EvalTargetNormal(double sShort, bool useAverage)
                {
                    double sLong = pSeam.OffsetOnLong + sShort;
                    var tanL = Eval1DDeriv(bL, npL, sLong, flatL);
                    var vL = EvalCrossDeriv(bL, rL, npL, sLong, flatL);
                    var nL = Vec3.Cross(tanL, vL) * signL;
                    if (nL.Length < 1e-12) return Vec3.Zero;
                    nL = nL.Normalized();

                    var tanS = Eval1DDeriv(bS, npS, sShort, flatS);
                    Vec3 nRef = nL;
                    if (useAverage)
                    {
                        var vS = EvalCrossDeriv(bS, rS, npS, sShort, flatS);
                        var nS = Vec3.Cross(tanS, vS) * signS;
                        if (nS.Length > 1e-12)
                        {
                            // Weight pLong slightly higher (0.55 / 0.45) to keep long master panels fair
                            var blend = nL * 0.55 + nS.Normalized() * 0.45;
                            if (blend.Length > 1e-12) nRef = blend.Normalized();
                        }
                    }

                    if (tanS.Length > 1e-12)
                    {
                        var tS = tanS.Normalized();
                        var nPerp = nRef - tS * Vec3.Dot(nRef, tS);
                        return nPerp.Length > 1e-12 ? nPerp.Normalized() : nRef;
                    }
                    return nRef;
                }

                bool twoSided = pass < totalPasses - 8;
                var moveDirs = new Vec3[npS];
                for (int c = 1; c <= Ls + 1; c++)
                    moveDirs[c] = EvalTargetNormal(gS[c], twoSided);

                int nSamples = Ls * 4;
                var sampleU = new double[nSamples];
                var sampleN = new Vec3[nSamples];
                for (int k = 0; k < nSamples; k++)
                {
                    double u = (k + 0.5) / 4.0;
                    sampleU[k] = u;
                    sampleN[k] = EvalTargetNormal(u, twoSided);
                }

                AccumulateSeamNormalAlignment(
                    bS, rS, moveDirs, sampleU, sampleN, flatS, Ls,
                    deltaSum[pSeam.ShortPatch], deltaCount[pSeam.ShortPatch],
                    pShort.M + 3, pShort.N + 3, pSeam.ShortSide, pSeam.RevShort);

                if (twoSided)
                {
                    var sampleULong = new double[nSamples];
                    for (int k = 0; k < nSamples; k++)
                        sampleULong[k] = pSeam.OffsetOnLong + sampleU[k];

                    AccumulateLocalizedSeamNormalAlignment(
                        bL, rL, gL, sampleULong, sampleN, flatL, spanL, pSeam.OffsetOnLong, Ls,
                        deltaSum[pSeam.LongPatch], deltaCount[pSeam.LongPatch],
                        pLong.M + 3, pLong.N + 3, pSeam.LongSide, pSeam.RevLong);
                }
            }

            // Apply damped updates per patch with anti-fold guard
            double baseRelax = pass < totalPasses - 1 ? 0.85 : 1.0;
            var newlyTornVertices = new HashSet<int>();
            for (int pi = 0; pi < nPatches; pi++)
            {
                var p = patches[pi];
                int nu = p.M + 3, nv = p.N + 3;
                var poles = poleGrids[pi];
                var dSum = deltaSum[pi];
                var dCnt = deltaCount[pi];

                bool anyUpdate = false;
                for (int r = 1; r < nu - 1 && !anyUpdate; r++)
                for (int c = 1; c < nv - 1; c++)
                    if (dCnt[r, c] > 0) { anyUpdate = true; break; }
                if (!anyUpdate) continue;

                var backup = (Vec3[,])poles.Clone();
                var oppIdx = oppositeIndexForPatch?.Invoke(pi);
                var origRef = initialPoleGrids is not null ? initialPoleGrids[pi] : unconstrainedPoles[pi];
                var relMask = releasedPoleMask[pi];
                var origCornerN = unconstrainedCornerNormals[pi];
                var flatU = GetUniformFlatKnots(p.M, flatKnotCache);
                var flatV = GetUniformFlatKnots(p.N, flatKnotCache);

                bool accepted = false;
                double dampScale = 1.0;
                int acceptedCornerMask = 0;
                for (int retry = 0; retry < 5; retry++)
                {
                    if (retry > 0)
                    {
                        for (int r = 1; r < nu - 1; r++)
                        for (int c = 1; c < nv - 1; c++)
                            poles[r, c] = backup[r, c];
                    }
                    for (int r = 1; r < nu - 1; r++)
                    for (int c = 1; c < nv - 1; c++)
                    {
                        if (relMask[r, c])
                        {
                            poles[r, c] = unconstrainedPoles[pi][r, c];
                            continue;
                        }
                        int cnt = dCnt[r, c];
                        if (cnt == 0) continue;
                        double relax = (cnt > 1 ? Math.Min(baseRelax, 0.80) : baseRelax) * dampScale;
                        poles[r, c] += (dSum[r, c] / cnt) * relax;
                    }

                    // Torn-corner auto-release: if G1 enforcement twists a corner interior normal >= 30 deg
                    // away from both the unconstrained fit and the fixed corner tangent plane, release G1 lock
                    // at that corner before fold rejection (deferring permanent state commit until accepted).
                    int retryCornerMask = 0;
                    for (int corner = 0; corner < 4; corner++)
                    {
                        if (cornerReleased[pi, corner]) continue;
                        var curN = EvalCornerInteriorNormal(poles, p.M, p.N, corner, flatU, flatV);
                        if (IsCornerInteriorTorn(origCornerN, corner, curN, CornerTwistReleaseCos))
                        {
                            retryCornerMask |= 1 << corner;
                            RestoreCornerPoles(poles, unconstrainedPoles[pi], nu, nv, corner, includeNeighbors: false);
                        }
                    }

                    bool ok = !PoleGridHasNormalFold(poles, p.M, p.N, flatKnotCache);
                    if (ok && oppIdx is not null && g1OppositeMinClearMm > 0.0)
                        ok = !PoleGridViolatesOppositeWall(origRef, poles, p.M, p.N, flatKnotCache, oppIdx, g1OppositeMinClearMm, scaleFactor);
                    if (ok)
                    {
                        accepted = true;
                        acceptedCornerMask = retryCornerMask;
                        break;
                    }
                    dampScale *= 0.5;
                }

                if (!accepted)
                {
                    poleGrids[pi] = backup;
                }
                else if (acceptedCornerMask != 0)
                {
                    for (int corner = 0; corner < 4; corner++)
                    {
                        if ((acceptedCornerMask & (1 << corner)) == 0) continue;
                        cornerReleased[pi, corner] = true;
                        tornCornersReleased++;
                        MarkCornerPolesReleased(relMask, nu, nv, corner, includeNeighbors: false);
                        newlyTornVertices.Add(patchCornerVertices[pi, corner]);
                    }
                }
            }

            // Symmetrically release G1 lock on all peer patches sharing any newly torn corner vertex
            // so adjacent patches at that vertex never cross each other across their shared seam.
            foreach (int tornV in newlyTornVertices)
            {
                if (!vertexToPatchCorners.TryGetValue(tornV, out var peers)) continue;
                foreach (var (peerPi, peerCorner) in peers)
                {
                    if (cornerReleased[peerPi, peerCorner]) continue;
                    var peerP = patches[peerPi];
                    int pNu = peerP.M + 3, pNv = peerP.N + 3;
                    var peerPoles = poleGrids[peerPi];
                    int cr = (peerCorner == 0 || peerCorner == 3) ? 1 : pNu - 2;
                    int cc = (peerCorner == 0 || peerCorner == 1) ? 1 : pNv - 2;
                    var savedPole = peerPoles[cr, cc];
                    peerPoles[cr, cc] = unconstrainedPoles[peerPi][cr, cc];

                    var peerOppIdx = oppositeIndexForPatch?.Invoke(peerPi);
                    var peerOrigRef = initialPoleGrids is not null ? initialPoleGrids[peerPi] : unconstrainedPoles[peerPi];
                    bool peerOk = !PoleGridHasNormalFold(peerPoles, peerP.M, peerP.N, flatKnotCache);
                    if (peerOk && peerOppIdx is not null && g1OppositeMinClearMm > 0.0)
                        peerOk = !PoleGridViolatesOppositeWall(peerOrigRef, peerPoles, peerP.M, peerP.N, flatKnotCache, peerOppIdx, g1OppositeMinClearMm, scaleFactor);

                    if (peerOk)
                    {
                        cornerReleased[peerPi, peerCorner] = true;
                        releasedPoleMask[peerPi][cr, cc] = true;
                        tornCornersReleased++;
                    }
                    else
                    {
                        peerPoles[cr, cc] = savedPole;
                    }
                }
            }
        }

        return tornCornersReleased;
    }

    private static int GetPatchCornerVertex(QuadMesh qm, PackedPatch p, int corner)
    {
        var (qi, rot, localCorner) = corner switch
        {
            0 => (p.Cells[0, 0].Quad, p.Cells[0, 0].Rot, 0),
            1 => (p.Cells[p.M - 1, 0].Quad, p.Cells[p.M - 1, 0].Rot, 1),
            2 => (p.Cells[p.M - 1, p.N - 1].Quad, p.Cells[p.M - 1, p.N - 1].Rot, 2),
            _ => (p.Cells[0, p.N - 1].Quad, p.Cells[0, p.N - 1].Rot, 3),
        };
        return qm.Quads[qi][(rot + localCorner) & 3];
    }

    /// <summary>
    /// Evaluates the unit surface normal at the interior corner sample <c>(u0 +/- 0.20, v0 +/- 0.20)</c>,
    /// near the peak sensitivity of <c>B1'(t) * B1(t)</c> directly governed by the corner interior twist pole.
    /// </summary>
    public static Vec3 EvalCornerInteriorNormal(
        Vec3[,] poles,
        int m,
        int n,
        int corner,
        double[] flatU,
        double[] flatV)
    {
        double uBase = (corner == 0 || corner == 3) ? 0.0 : m;
        double uSign = (corner == 0 || corner == 3) ? 1.0 : -1.0;
        double vBase = (corner == 0 || corner == 1) ? 0.0 : n;
        double vSign = (corner == 0 || corner == 1) ? 1.0 : -1.0;
        return EvalPoleGridNormal(poles, m, n, uBase + 0.20 * uSign, vBase + 0.20 * vSign, flatU, flatV);
    }

    /// <summary>
    /// Evaluates unit surface normals at three corner-vicinity samples (along both incident boundary
    /// curves and diagonally into the corner) to detect G1 corner twist caused by interior corner poles.
    /// </summary>
    public static void EvalCornerVicinityNormals(
        Vec3[,] poles,
        int m,
        int n,
        int corner,
        double[] flatU,
        double[] flatV,
        Span<Vec3> normals)
    {
        double uBase = (corner == 0 || corner == 3) ? 0.0 : m;
        double uSign = (corner == 0 || corner == 3) ? 1.0 : -1.0;
        double vBase = (corner == 0 || corner == 1) ? 0.0 : n;
        double vSign = (corner == 0 || corner == 1) ? 1.0 : -1.0;

        double du = 0.25 * uSign;
        double dv = 0.25 * vSign;
        normals[0] = EvalPoleGridNormal(poles, m, n, uBase + du, vBase, flatU, flatV);
        normals[1] = EvalPoleGridNormal(poles, m, n, uBase, vBase + dv, flatU, flatV);
        normals[2] = EvalPoleGridNormal(poles, m, n, uBase + du, vBase + dv, flatU, flatV);
    }

    private static Vec3 EvalPoleGridNormal(
        Vec3[,] poles,
        int m,
        int n,
        double u,
        double v,
        double[] flatU,
        double[] flatV)
    {
        int nu = m + 3, nv = n + 3;
        int spU = SubdToNurbsBuilder.FindSpan(nu, 3, u, flatU);
        int spV = SubdToNurbsBuilder.FindSpan(nv, 3, v, flatV);
        BasisFunsAndDeriv1(spU, u, flatU, out var bU, out var dU);
        BasisFunsAndDeriv1(spV, v, flatV, out var bV, out var dV);

        var duVec = Vec3.Zero;
        var dvVec = Vec3.Zero;
        for (int a = 0; a <= 3; a++)
        {
            int r = spU - 3 + a;
            for (int b = 0; b <= 3; b++)
            {
                int c = spV - 3 + b;
                var pt = poles[r, c];
                duVec += pt * (dU[a] * bV[b]);
                dvVec += pt * (bU[a] * dV[b]);
            }
        }

        var cr = Vec3.Cross(duVec, dvVec);
        double mag = cr.Length;
        return mag > 1e-12 ? cr / mag : Vec3.Zero;
    }

    private static Vec3 EvalFixedCornerBoundaryNormal(
        Vec3[,] poles,
        int m,
        int n,
        int corner,
        double[] flatU,
        double[] flatV)
    {
        double uBase = (corner == 0 || corner == 3) ? 0.0 : m;
        double vBase = (corner == 0 || corner == 1) ? 0.0 : n;
        return EvalPoleGridNormal(poles, m, n, uBase, vBase, flatU, flatV);
    }

    private static bool IsCornerInteriorTorn(
        Vec3[,] unconstrainedCornerNormals,
        int corner,
        Vec3 currentNormal,
        double minCos)
    {
        var origN = unconstrainedCornerNormals[corner, 0];
        if (origN.Length < 0.5) return false;
        if (currentNormal.Length < 0.5) return true;
        if (Vec3.Dot(origN, currentNormal) > minCos) return false;

        var bndN = unconstrainedCornerNormals[corner, 1];
        if (bndN.Length < 0.5) return true;
        double curBndDot = Vec3.Dot(currentNormal, bndN);
        double origBndDot = Vec3.Dot(origN, bndN);
        return curBndDot <= minCos && curBndDot < origBndDot;
    }

    private static void RestoreCornerPoles(
        Vec3[,] poles,
        Vec3[,] unconstrained,
        int nu,
        int nv,
        int corner,
        bool includeNeighbors)
    {
        int cr = (corner == 0 || corner == 3) ? 1 : nu - 2;
        int cc = (corner == 0 || corner == 1) ? 1 : nv - 2;
        poles[cr, cc] = unconstrained[cr, cc];

        if (!includeNeighbors) return;

        // Only restore non-corner interior neighbors (never touch the opposite corner on 1-span strips).
        if (nu >= 5)
        {
            int nr = (corner == 0 || corner == 3) ? 2 : nu - 3;
            poles[nr, cc] = unconstrained[nr, cc];
        }
        if (nv >= 5)
        {
            int nc = (corner == 0 || corner == 1) ? 2 : nv - 3;
            poles[cr, nc] = unconstrained[cr, nc];
        }
    }

    private static void MarkCornerPolesReleased(
        bool[,] releasedMask,
        int nu,
        int nv,
        int corner,
        bool includeNeighbors)
    {
        int cr = (corner == 0 || corner == 3) ? 1 : nu - 2;
        int cc = (corner == 0 || corner == 1) ? 1 : nv - 2;
        releasedMask[cr, cc] = true;

        if (!includeNeighbors) return;

        if (nu >= 5)
        {
            int nr = (corner == 0 || corner == 3) ? 2 : nu - 3;
            releasedMask[nr, cc] = true;
        }
        if (nv >= 5)
        {
            int nc = (corner == 0 || corner == 1) ? 2 : nv - 3;
            releasedMask[cr, nc] = true;
        }
    }

    /// <summary>
    /// Evaluates whether applying a candidate G1 pole displacement to a patch twists any corner normal
    /// by at least <paramref name="maxCornerTwistDeg"/> relative to <paramref name="unconstrainedPoles"/>,
    /// releasing any torn corner poles back to their unconstrained positions and returning the count released.
    /// </summary>
    public static int EnforceCornerTwistAutoRelease(
        Vec3[,] unconstrainedPoles,
        Vec3[,] g1Poles,
        int m,
        int n,
        double maxCornerTwistDeg = CornerTwistReleaseDeg)
    {
        int nu = m + 3, nv = n + 3;
        var flatCache = new Dictionary<int, double[]>(2);
        var flatU = GetUniformFlatKnots(m, flatCache);
        var flatV = GetUniformFlatKnots(n, flatCache);
        double minCos = Math.Cos(maxCornerTwistDeg * Math.PI / 180.0);

        var origCornerN = new Vec3[4, 2];
        for (int corner = 0; corner < 4; corner++)
        {
            origCornerN[corner, 0] = EvalCornerInteriorNormal(unconstrainedPoles, m, n, corner, flatU, flatV);
            origCornerN[corner, 1] = EvalFixedCornerBoundaryNormal(unconstrainedPoles, m, n, corner, flatU, flatV);
        }

        int released = 0;
        for (int corner = 0; corner < 4; corner++)
        {
            var curN = EvalCornerInteriorNormal(g1Poles, m, n, corner, flatU, flatV);
            if (!IsCornerInteriorTorn(origCornerN, corner, curN, minCos))
                continue;

            released++;
            RestoreCornerPoles(g1Poles, unconstrainedPoles, nu, nv, corner, includeNeighbors: false);
            curN = EvalCornerInteriorNormal(g1Poles, m, n, corner, flatU, flatV);
            if (IsCornerInteriorTorn(origCornerN, corner, curN, minCos))
                RestoreCornerPoles(g1Poles, unconstrainedPoles, nu, nv, corner, includeNeighbors: true);
        }

        return released;
    }

    private static void ComputeEndpointG1Coeff(
        Vec3[] bPoles,
        Vec3[] rA,
        Vec3[] rB,
        int np,
        double uEnd,
        double[] flatKnots,
        double signA,
        double signB,
        Vec3? smoothVertexNormal,
        out double lambda,
        out double mu)
    {
        lambda = 1.0;
        mu = 0.0;

        var tan = Eval1DDeriv(bPoles, np, uEnd, flatKnots);
        double tLen = tan.Length;
        if (tLen < 1e-12) return;
        var tUnit = tan / tLen;

        var vA = EvalCrossDeriv(bPoles, rA, np, uEnd, flatKnots);
        var vB = EvalCrossDeriv(bPoles, rB, np, uEnd, flatKnots);

        Vec3 nRef;
        if (smoothVertexNormal.HasValue && smoothVertexNormal.Value.Length > 0.5)
        {
            var nv = smoothVertexNormal.Value;
            var nPerp = nv - tUnit * Vec3.Dot(nv, tUnit);
            nRef = nPerp.Length > 1e-12 ? nPerp.Normalized() : nv;
        }
        else
        {
            var nA = Vec3.Cross(tUnit, vA) * signA;
            var nB = Vec3.Cross(tUnit, vB) * signB;
            if (nA.Length < 1e-12 || nB.Length < 1e-12) return;
            var sumN = nA.Normalized() + nB.Normalized();
            if (sumN.Length < 1e-12) return;
            var nRaw = sumN.Normalized();
            var nPerp = nRaw - tUnit * Vec3.Dot(nRaw, tUnit);
            nRef = nPerp.Length > 1e-12 ? nPerp.Normalized() : nRaw;
        }

        var binormal = Vec3.Cross(nRef, tUnit);
        if (binormal.Length < 1e-12) return;
        binormal = binormal.Normalized();

        double aBin = Vec3.Dot(vA, binormal);
        double bBin = Vec3.Dot(vB, binormal);
        // Patch A and Patch B lie on opposite sides of the shared seam, so aBin and bBin have opposite signs.
        if (aBin * bBin >= -1e-12 || Math.Abs(bBin) < 1e-12) return;

        lambda = Math.Clamp(-aBin / bBin, 0.25, 4.0);
        mu = Vec3.Dot(vA + vB * lambda, tUnit) / tLen;
    }

    private static void AccumulateCoupledFullSeamG1(
        Vec3[] bPoles,
        Vec3[] rA,
        Vec3[] rB,
        double[] greville,
        double[] flatKnots,
        int span,
        double lambda0,
        double mu0,
        double lambda1,
        double mu1,
        Vec3[,] deltaSumA,
        int[,] deltaCountA,
        int nuA,
        int nvA,
        int sideA,
        bool revA,
        Vec3[,] deltaSumB,
        int[,] deltaCountB,
        int nuB,
        int nvB,
        int sideB,
        bool revB)
    {
        int np = span + 3;
        int kFree = span + 1; // interior indices c = 1 .. span + 1

        var lamPole = new double[np];
        for (int c = 0; c < np; c++)
        {
            double frac = greville[c] / span;
            lamPole[c] = (1.0 - frac) * lambda0 + frac * lambda1;
        }

        // Solve coupled 3D minimum-norm least squares for w[1..kFree] where
        //   rA_new[c] = rA[c] + w[c],   rB_new[c] = rB[c] + lamPole[c] * w[c]
        // driving V_A(u) + lambda(u) * V_B(u) == mu(u) * T(u) across dense samples of [0, L].
        var ata = new double[kFree, kFree];
        var rhsX = new double[kFree];
        var rhsY = new double[kFree];
        var rhsZ = new double[kFree];
        Span<double> row = stackalloc double[kFree];

        int nSamples = span * 6;
        for (int k = 0; k < nSamples; k++)
        {
            double u = (k + 0.5) / 6.0;
            double frac = u / span;
            double lam = (1.0 - frac) * lambda0 + frac * lambda1;
            double mu = (1.0 - frac) * mu0 + frac * mu1;

            var tan = Eval1DDeriv(bPoles, np, u, flatKnots);
            var vA = EvalCrossDeriv(bPoles, rA, np, u, flatKnots);
            var vB = EvalCrossDeriv(bPoles, rB, np, u, flatKnots);
            // Residual we want to cancel: (vA + lam*vB) - mu*tan = 0
            var targetDelta = (tan * mu - (vA + vB * lam)) * (1.0 / 3.0);

            row.Clear();
            int sp = SubdToNurbsBuilder.FindSpan(np, 3, u, flatKnots);
            var N = SubdToNurbsBuilder.BasisFuns(sp, u, 3, flatKnots);
            for (int a = 0; a <= 3; a++)
            {
                int c = sp - 3 + a;
                if (c < 1 || c > kFree) continue;
                row[c - 1] = N[a] * (1.0 + lam * lamPole[c]);
            }

            for (int i = 0; i < kFree; i++)
            {
                double ri = row[i];
                if (ri == 0.0) continue;
                rhsX[i] += ri * targetDelta.X;
                rhsY[i] += ri * targetDelta.Y;
                rhsZ[i] += ri * targetDelta.Z;
                for (int j = 0; j < kFree; j++)
                {
                    double rj = row[j];
                    if (rj != 0.0) ata[i, j] += ri * rj;
                }
            }
        }

        for (int i = 0; i < kFree; i++) ata[i, i] += 1e-6;

        if (!SolveSpdOrLinearMultiRhs(ata, rhsX, rhsY, rhsZ, out var wx, out var wy, out var wz))
            return;

        for (int c = 1; c <= kFree; c++)
        {
            var w = new Vec3(wx[c - 1], wy[c - 1], wz[c - 1]);
            if (!w.IsFinite) continue;

            var shiftA = w;
            var shiftB = w * lamPole[c];

            double armA = (rA[c] - bPoles[c]).Length;
            double armB = (rB[c] - bPoles[c]).Length;
            double maxA = Math.Max(armA * 0.35, 1e-4);
            double maxB = Math.Max(armB * 0.35, 1e-4);
            double scale = 1.0;
            if (shiftA.Length > maxA) scale = Math.Min(scale, maxA / shiftA.Length);
            if (shiftB.Length > maxB) scale = Math.Min(scale, maxB / shiftB.Length);
            shiftA *= scale;
            shiftB *= scale;

            var (prA, pcA) = MapFirstInteriorIndex(nuA, nvA, sideA, revA, c);
            deltaSumA[prA, pcA] += shiftA;
            deltaCountA[prA, pcA]++;

            var (prB, pcB) = MapFirstInteriorIndex(nuB, nvB, sideB, revB, c);
            deltaSumB[prB, pcB] += shiftB;
            deltaCountB[prB, pcB]++;
        }
    }

    private static void AccumulateSeamNormalAlignment(
        Vec3[] bPoles,
        Vec3[] rPoles,
        Vec3[] moveDirs,
        double[] sampleU,
        Vec3[] sampleN,
        double[] flatKnots,
        int span,
        Vec3[,] deltaSum,
        int[,] deltaCount,
        int nu,
        int nv,
        int side,
        bool reversed)
    {
        int np = span + 3;
        int kFree = span + 1; // interior indices c = 1 .. span + 1

        for (int c = 1; c <= kFree; c++)
            if (moveDirs[c].Length < 0.5) return;

        var ata = new double[kFree, kFree];
        var atb = new double[kFree];
        Span<double> row = stackalloc double[kFree];

        for (int sIdx = 0; sIdx < sampleU.Length; sIdx++)
        {
            var ns = sampleN[sIdx];
            if (ns.Length < 0.5) continue;

            double u = sampleU[sIdx];
            var vCur = EvalCrossDeriv(bPoles, rPoles, np, u, flatKnots);
            double rhs = -(1.0 / 3.0) * Vec3.Dot(vCur, ns);

            row.Clear();
            int sp = SubdToNurbsBuilder.FindSpan(np, 3, u, flatKnots);
            var N = SubdToNurbsBuilder.BasisFuns(sp, u, 3, flatKnots);
            for (int a = 0; a <= 3; a++)
            {
                int c = sp - 3 + a;
                if (c < 1 || c > kFree) continue;
                row[c - 1] = N[a] * Vec3.Dot(moveDirs[c], ns);
            }

            for (int i = 0; i < kFree; i++)
            {
                double ri = row[i];
                if (ri == 0.0) continue;
                atb[i] += ri * rhs;
                for (int j = 0; j < kFree; j++)
                {
                    double rj = row[j];
                    if (rj != 0.0) ata[i, j] += ri * rj;
                }
            }
        }

        for (int i = 0; i < kFree; i++) ata[i, i] += 1e-6;

        if (!SolveLinearSystem(ata, atb, out var deltas)) return;

        for (int c = 1; c <= kFree; c++)
        {
            double d = deltas[c - 1];
            if (!double.IsFinite(d) || Math.Abs(d) < 1e-12) continue;

            double armLen = (rPoles[c] - bPoles[c]).Length;
            double maxMove = Math.Max(armLen * 0.55, 1e-4);
            d = Math.Clamp(d, -maxMove, maxMove);

            var shift = moveDirs[c] * d;
            var (pr, pc) = MapFirstInteriorIndex(nu, nv, side, reversed, c);
            deltaSum[pr, pc] += shift;
            deltaCount[pr, pc]++;
        }
    }

    private static void AccumulateLocalizedSeamNormalAlignment(
        Vec3[] bPoles,
        Vec3[] rPoles,
        double[] greville,
        double[] sampleU,
        Vec3[] sampleN,
        double[] flatKnots,
        int span,
        int offMin,
        int overlapLen,
        Vec3[,] deltaSum,
        int[,] deltaCount,
        int nu,
        int nv,
        int side,
        bool reversed)
    {
        int np = span + 3;
        // Restrict free poles to those whose Greville abscissa falls inside the overlap
        // [offMin, offMin + overlapLen] (including end interior poles when the overlap reaches
        // the start/end of the side so there is no adjacent run to disturb).
        int cMin = offMin == 0 ? 1 : Math.Max(1, offMin + 1);
        int cMax = (offMin + overlapLen == span) ? (span + 1) : Math.Min(span + 1, offMin + overlapLen + 1);
        int kSub = cMax - cMin + 1;
        if (kSub <= 0) return;

        var moveDirs = new Vec3[kSub];
        for (int idx = 0; idx < kSub; idx++)
        {
            double gc = greville[cMin + idx];
            int bestS = 0;
            double bestDist = double.MaxValue;
            for (int s = 0; s < sampleU.Length; s++)
            {
                if (sampleN[s].Length < 0.5) continue;
                double dist = Math.Abs(sampleU[s] - gc);
                if (dist < bestDist) { bestDist = dist; bestS = s; }
            }
            moveDirs[idx] = sampleN[bestS];
            if (moveDirs[idx].Length < 0.5) return;
        }

        var ata = new double[kSub, kSub];
        var atb = new double[kSub];
        Span<double> row = stackalloc double[kSub];

        for (int sIdx = 0; sIdx < sampleU.Length; sIdx++)
        {
            var ns = sampleN[sIdx];
            if (ns.Length < 0.5) continue;

            double u = sampleU[sIdx];
            var vCur = EvalCrossDeriv(bPoles, rPoles, np, u, flatKnots);
            double rhs = -(1.0 / 3.0) * Vec3.Dot(vCur, ns);

            row.Clear();
            int sp = SubdToNurbsBuilder.FindSpan(np, 3, u, flatKnots);
            var N = SubdToNurbsBuilder.BasisFuns(sp, u, 3, flatKnots);
            for (int a = 0; a <= 3; a++)
            {
                int c = sp - 3 + a;
                if (c < cMin || c > cMax) continue;
                int idx = c - cMin;
                row[idx] = N[a] * Vec3.Dot(moveDirs[idx], ns);
            }

            for (int i = 0; i < kSub; i++)
            {
                double ri = row[i];
                if (ri == 0.0) continue;
                atb[i] += ri * rhs;
                for (int j = 0; j < kSub; j++)
                {
                    double rj = row[j];
                    if (rj != 0.0) ata[i, j] += ri * rj;
                }
            }
        }

        for (int i = 0; i < kSub; i++) ata[i, i] += 1e-4;

        if (!SolveLinearSystem(ata, atb, out var deltas)) return;

        for (int idx = 0; idx < kSub; idx++)
        {
            double d = deltas[idx];
            if (!double.IsFinite(d) || Math.Abs(d) < 1e-12) continue;

            int c = cMin + idx;
            double armLen = (rPoles[c] - bPoles[c]).Length;
            double maxMove = Math.Max(armLen * 0.55, 1e-4);
            d = Math.Clamp(d, -maxMove, maxMove);

            var shift = moveDirs[idx] * d;
            var (pr, pc) = MapFirstInteriorIndex(nu, nv, side, reversed, c);
            deltaSum[pr, pc] += shift;
            deltaCount[pr, pc]++;
        }
    }

    private static bool IsSmoothRun(
        QuadMesh qm,
        PackedPatch pA, int sA, int offA, Vec3[,] polesA,
        PackedPatch pB, int sB, int offBMin, bool revB, int runLen, Vec3[,] polesB,
        HashSet<(int, int)> creases,
        Dictionary<int, double[]> flatKnotCache)
    {
        int spanA = (sA == 0 || sA == 2) ? pA.M : pA.N;
        int spanB = (sB == 0 || sB == 2) ? pB.M : pB.N;
        var flatA = GetUniformFlatKnots(spanA, flatKnotCache);
        var flatB = GetUniformFlatKnots(spanB, flatKnotCache);

        var bA = ReadSidePoles(polesA, pA.M + 3, pA.N + 3, sA, false);
        var rA = ReadFirstInteriorRow(polesA, pA.M + 3, pA.N + 3, sA, false);
        var bB = ReadSidePoles(polesB, pB.M + 3, pB.N + 3, sB, false);
        var rB = ReadFirstInteriorRow(polesB, pB.M + 3, pB.N + 3, sB, false);

        double signA = OutwardSideNormalSign(sA, false);
        double signB = OutwardSideNormalSign(sB, false);

        for (int i = 0; i < runLen; i++)
        {
            var (qi, edge) = GetSideEdge(pA, sA, offA + i);
            var q = qm.Quads[qi];
            if (creases.Contains(QuadMesh.EdgeKey(q[edge], q[(edge + 1) & 3])))
                return false;

            double uA = offA + i + 0.5;
            double uB = revB ? (offBMin + runLen - 0.5 - i) : (offBMin + i + 0.5);

            var tA = Eval1DDeriv(bA, spanA + 3, uA, flatA);
            var vA = EvalCrossDeriv(bA, rA, spanA + 3, uA, flatA);
            var nA = Vec3.Cross(tA, vA) * signA;

            var tB = Eval1DDeriv(bB, spanB + 3, uB, flatB);
            var vB = EvalCrossDeriv(bB, rB, spanB + 3, uB, flatB);
            var nB = Vec3.Cross(tB, vB) * signB;

            if (nA.Length < 1e-12 || nB.Length < 1e-12) return false;
            if (Vec3.Dot(nA.Normalized(), nB.Normalized()) < SmoothSeamCosThreshold)
                return false;
        }

        return true;
    }

    /// <summary>
    /// Discovers all shared macro-seams (full 1-to-1, partial T-junction, and staggered overlaps)
    /// across <paramref name="patches"/> purely from quad-mesh adjacency (including both smooth and
    /// crease seams). Shared by cross-seam G² fairing and <see cref="AdaptivePatchRefiner"/>.
    /// </summary>
    internal static (List<FullSeam> Full, List<PartialSeam> Partial, List<StaggeredSeam> Staggered)
        DiscoverAllMacroSeams(QuadMesh qm, IReadOnlyList<PackedPatch> patches)
    {
        int nPatches = patches.Count;
        var fullSeams = new List<FullSeam>();
        var partialSeams = new List<PartialSeam>();
        var staggeredSeams = new List<StaggeredSeam>();
        if (nPatches == 0) return (fullSeams, partialSeams, staggeredSeams);

        var halfEdgeToSide = new Dictionary<(int Quad, int Edge), (int Patch, int Side, int Offset)>(nPatches * 16);
        for (int pi = 0; pi < nPatches; pi++)
        {
            var patch = patches[pi];
            for (int side = 0; side < 4; side++)
            {
                int span = (side == 0 || side == 2) ? patch.M : patch.N;
                for (int k = 0; k < span; k++)
                {
                    var (qi, edge) = GetSideEdge(patch, side, k);
                    halfEdgeToSide[(qi, edge)] = (pi, side, k);
                }
            }
        }

        var seenFullPairs = new HashSet<(int, int, int, int)>();
        var seenStaggered = new HashSet<(int, int, int, int, int, int)>();

        for (int pi = 0; pi < nPatches; pi++)
        {
            var pA = patches[pi];
            for (int sA = 0; sA < 4; sA++)
            {
                int spanA = (sA == 0 || sA == 2) ? pA.M : pA.N;
                int k = 0;
                while (k < spanA)
                {
                    var (qi, edge) = GetSideEdge(pA, sA, k);
                    if (!qm.TryGetTwin(qi, edge, out int tq, out int te) ||
                        !halfEdgeToSide.TryGetValue((tq, te), out var nb))
                    {
                        k++;
                        continue;
                    }

                    int pBIdx = nb.Patch;
                    int sB = nb.Side;
                    int firstOffB = nb.Offset;
                    int runStart = k;
                    int runLen = 1;
                    int dirB = 0;

                    while (k + runLen < spanA)
                    {
                        var (qi2, edge2) = GetSideEdge(pA, sA, k + runLen);
                        if (!qm.TryGetTwin(qi2, edge2, out int tq2, out int te2) ||
                            !halfEdgeToSide.TryGetValue((tq2, te2), out var nb2))
                            break;
                        if (nb2.Patch != pBIdx || nb2.Side != sB) break;
                        int step = nb2.Offset - (firstOffB + dirB * (runLen - 1));
                        if (runLen == 1)
                        {
                            if (step != 1 && step != -1) break;
                            dirB = step;
                        }
                        else if (step != dirB) break;
                        runLen++;
                    }

                    k += runLen;

                    bool revB;
                    if (runLen > 1)
                    {
                        revB = dirB < 0;
                    }
                    else
                    {
                        var (vStartA, vEndA) = GetSideSegmentVertices(qm, pA, sA, runStart);
                        var (vStartB, vEndB) = GetSideSegmentVertices(qm, patches[pBIdx], sB, firstOffB);
                        revB = (vStartA == vEndB && vEndA == vStartB);
                    }

                    int offBMin = revB ? firstOffB - (runLen - 1) : firstOffB;
                    var pB = patches[pBIdx];
                    int spanB = (sB == 0 || sB == 2) ? pB.M : pB.N;

                    if (runLen == spanA && runLen == spanB)
                    {
                        var pairKey = (pi < pBIdx || (pi == pBIdx && sA < sB))
                            ? (pi, sA, pBIdx, sB)
                            : (pBIdx, sB, pi, sA);
                        if (!seenFullPairs.Add(pairKey)) continue;

                        var (vStart, _) = GetSideSegmentVertices(qm, pA, sA, 0);
                        var (_, vEnd) = GetSideSegmentVertices(qm, pA, sA, spanA - 1);
                        fullSeams.Add(new FullSeam(pi, sA, false, pBIdx, sB, revB, runLen, vStart, vEnd));
                    }
                    else if (runLen == spanB && runLen < spanA)
                    {
                        partialSeams.Add(new PartialSeam(pi, sA, false, runStart, pBIdx, sB, revB, runLen));
                    }
                    else if (runLen < spanA && runLen < spanB)
                    {
                        var stKey = (pi < pBIdx || (pi == pBIdx && sA < sB))
                            ? (pi, sA, runStart, pBIdx, sB, offBMin)
                            : (pBIdx, sB, offBMin, pi, sA, runStart);
                        if (seenStaggered.Add(stKey))
                            staggeredSeams.Add(new StaggeredSeam(pi, sA, runStart, pBIdx, sB, offBMin, revB, runLen));
                    }
                }
            }
        }

        return (fullSeams, partialSeams, staggeredSeams);
    }

    /// <summary>
    /// Coupled cross-seam G² curvature-continuity fairing stage across regular smooth shared
    /// macro-patch edges: harmonizes strictly interior second-row control poles (<c>P_left[2]</c>,
    /// <c>P_right[2]</c>, indices <c>r in [2..nu-3], c in [2..nv-3]</c>) toward matching cross-seam
    /// normal curvature (<c>k_perp,A == k_perp,B</c>, which makes the mean-curvature jump
    /// <c>|H_A - H_B|</c> vanish) while keeping all boundary curves (G⁰) and first-interior rings (G¹)
    /// 100% locked and enforcing foldback, opposite-wall clearance, and scan-deviation guards.
    /// </summary>
    internal static void CoupleCrossSeamG2(
        QuadMesh qm,
        IReadOnlyList<PackedPatch> patches,
        FairPatchGrid[] grids,
        HashSet<(int, int)> creases,
        int[]? quadGroupIds,
        Func<PackedPatch, SpatialSurfaceIndex?>? refitTargetSelector,
        Func<int, SpatialSurfaceIndex?>? oppositeIndexForPatch,
        double g2OppositeMinClearMm,
        double scaleFactor,
        int passes,
        double relax,
        double maxShiftMm,
        CancellationToken cancellationToken,
        SpatialSurfaceIndex? rimIndex = null)
    {
        int nPatches = patches.Count;
        if (nPatches < 2 || passes <= 0) return;

        var (allFull, _, _) = DiscoverAllMacroSeams(qm, patches);
        if (allFull.Count == 0) return;

        // Keep ONLY smooth, non-crease, same-wall-group full seams with both sides having
        // strictly interior second-row poles (crossPoles >= 5 && seamPoles >= 5).
        const double G2SmoothCosThreshold = 0.9781476007338057; // cos(12 deg)
        var smoothSeams = new List<FullSeam>(allFull.Count);
        foreach (var seam in allFull)
        {
            if (seam.PatchA == seam.PatchB) continue;
            if (quadGroupIds is not null)
            {
                int grpA = quadGroupIds[patches[seam.PatchA].Cells[0, 0].Quad];
                int grpB = quadGroupIds[patches[seam.PatchB].Cells[0, 0].Quad];
                if (grpA != grpB || grpA == 2) continue;
            }

            var gA = grids[seam.PatchA];
            var gB = grids[seam.PatchB];
            int nuA = gA.Poles.GetLength(0), nvA = gA.Poles.GetLength(1);
            int nuB = gB.Poles.GetLength(0), nvB = gB.Poles.GetLength(1);
            int crossA = (seam.SideA == 0 || seam.SideA == 2) ? nvA : nuA;
            int crossB = (seam.SideB == 0 || seam.SideB == 2) ? nvB : nuB;
            int seamPolesA = (seam.SideA == 0 || seam.SideA == 2) ? nuA : nvA;
            int seamPolesB = (seam.SideB == 0 || seam.SideB == 2) ? nuB : nvB;
            if (crossA < 5 || crossB < 5 || seamPolesA < 5 || seamPolesB < 5) continue;

            // Check no crease edges along this seam
            bool hasCrease = false;
            for (int k = 0; k < seam.Span; k++)
            {
                var (qi, edge) = GetSideEdge(patches[seam.PatchA], seam.SideA, k);
                var q = qm.Quads[qi];
                if (creases.Contains(QuadMesh.EdgeKey(q[edge], q[(edge + 1) & 3])))
                {
                    hasCrease = true;
                    break;
                }
            }
            if (hasCrease) continue;

            // Verify smooth G1 continuity along interior seam samples before attempting G2 fairing
            var flatSeamA = GetSideFlatKnots(gA.FlatU, gA.FlatV, seam.SideA, seam.RevA, seam.Span);
            var flatSeamB = GetSideFlatKnots(gB.FlatU, gB.FlatV, seam.SideB, seam.RevB, seam.Span);
            var bA = ReadSidePoles(gA.Poles, nuA, nvA, seam.SideA, seam.RevA);
            var r1A = ReadFirstInteriorRow(gA.Poles, nuA, nvA, seam.SideA, seam.RevA);
            var bB = ReadSidePoles(gB.Poles, nuB, nvB, seam.SideB, seam.RevB);
            var r1B = ReadFirstInteriorRow(gB.Poles, nuB, nvB, seam.SideB, seam.RevB);
            GetCrossBoundaryKnotSpacings(gA.FlatU, gA.FlatV, seam.SideA, out double h1A, out _);
            GetCrossBoundaryKnotSpacings(gB.FlatU, gB.FlatV, seam.SideB, out double h1B, out _);
            if (h1A <= 1e-9 || h1B <= 1e-9) continue;

            double signA = OutwardSideNormalSign(seam.SideA, seam.RevA);
            double signB = OutwardSideNormalSign(seam.SideB, seam.RevB);
            bool smoothEnough = true;
            for (int k = 0; k < seam.Span; k++)
            {
                double u = k + 0.5;
                var tA = Eval1DDeriv(bA, seamPolesA, u, flatSeamA);
                var vA = EvalCrossDerivScaled(bA, r1A, seamPolesA, u, flatSeamA, 3.0 / h1A);
                var nA = Vec3.Cross(tA, vA) * signA;

                var tB = Eval1DDeriv(bB, seamPolesB, u, flatSeamB);
                var vB = EvalCrossDerivScaled(bB, r1B, seamPolesB, u, flatSeamB, 3.0 / h1B);
                var nB = Vec3.Cross(tB, vB) * signB;

                if (nA.Length < 1e-12 || nB.Length < 1e-12 ||
                    Vec3.Dot(nA.Normalized(), nB.Normalized()) < G2SmoothCosThreshold)
                {
                    smoothEnough = false;
                    break;
                }
            }
            if (smoothEnough)
                smoothSeams.Add(seam);
        }

        if (smoothSeams.Count == 0) return;

        // Baseline scan deviation per patch (only when refitted against a scan) so G2 fairing
        // never degrades scan accuracy beyond a strict micro-budget.
        double[]? baselineP95 = null;
        if (refitTargetSelector is not null)
        {
            baselineP95 = new double[nPatches];
            for (int i = 0; i < nPatches; i++)
            {
                var tgt = refitTargetSelector(patches[i]);
                if (tgt is not null)
                    baselineP95[i] = ComputePatchDeviationStats(grids[i], tgt).P95Mm;
            }
        }

        // Snapshot pre-G2 baseline poles ONCE before the pass loop so multi-pass opposite-wall
        // clearance checks never ratchet drift relative to an already-shifted previous pass.
        bool trackPreG2Baseline = (oppositeIndexForPatch is not null || rimIndex is not null) && g2OppositeMinClearMm > 0.0;
        Vec3[][,]? preG2Poles = null;
        if (trackPreG2Baseline)
        {
            preG2Poles = new Vec3[nPatches][,];
            for (int i = 0; i < nPatches; i++)
                preG2Poles[i] = (Vec3[,])grids[i].Poles.Clone();
        }

        // On two-phase thin-walled solids, commit group 0 (outer) first, rebuild outerIdx from
        // updated grids, then commit group 1 (inner), and refresh innerIdx between passes.
        bool twoPhaseG2 = quadGroupIds is not null && oppositeIndexForPatch is not null && g2OppositeMinClearMm > 0.0;
        SpatialSurfaceIndex? refreshedOuterIdx = null;
        SpatialSurfaceIndex? refreshedInnerIdx = null;

        var deltaSum = new Vec3[nPatches][,];
        var deltaCount = new int[nPatches][,];
        for (int i = 0; i < nPatches; i++)
        {
            int nu = grids[i].Poles.GetLength(0), nv = grids[i].Poles.GetLength(1);
            deltaSum[i] = new Vec3[nu, nv];
            deltaCount[i] = new int[nu, nv];
        }

        for (int pass = 0; pass < passes; pass++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (int i = 0; i < nPatches; i++)
            {
                Array.Clear(deltaSum[i]);
                Array.Clear(deltaCount[i]);
            }

            foreach (var seam in smoothSeams)
            {
                var gA = grids[seam.PatchA];
                var gB = grids[seam.PatchB];
                int nuA = gA.Poles.GetLength(0), nvA = gA.Poles.GetLength(1);
                int nuB = gB.Poles.GetLength(0), nvB = gB.Poles.GetLength(1);
                int npA = (seam.SideA == 0 || seam.SideA == 2) ? nuA : nvA;
                int npB = (seam.SideB == 0 || seam.SideB == 2) ? nuB : nvB;
                int kFreeA = npA - 4;
                int kFreeB = npB - 4;
                if (kFreeA <= 0 && kFreeB <= 0) continue;

                var flatA = GetSideFlatKnots(gA.FlatU, gA.FlatV, seam.SideA, seam.RevA, seam.Span);
                var flatB = GetSideFlatKnots(gB.FlatU, gB.FlatV, seam.SideB, seam.RevB, seam.Span);
                GetCrossBoundaryKnotSpacings(gA.FlatU, gA.FlatV, seam.SideA, out double h1A, out double h2A);
                GetCrossBoundaryKnotSpacings(gB.FlatU, gB.FlatV, seam.SideB, out double h1B, out double h2B);
                if (h1A <= 1e-9 || h2A <= 1e-9 || h1B <= 1e-9 || h2B <= 1e-9) continue;

                var bA = ReadSidePoles(gA.Poles, nuA, nvA, seam.SideA, seam.RevA);
                var r1A = ReadFirstInteriorRow(gA.Poles, nuA, nvA, seam.SideA, seam.RevA);
                var r2A = ReadSecondInteriorRow(gA.Poles, nuA, nvA, seam.SideA, seam.RevA);

                var bB = ReadSidePoles(gB.Poles, nuB, nvB, seam.SideB, seam.RevB);
                var r1B = ReadFirstInteriorRow(gB.Poles, nuB, nvB, seam.SideB, seam.RevB);
                var r2B = ReadSecondInteriorRow(gB.Poles, nuB, nvB, seam.SideB, seam.RevB);

                double signA = OutwardSideNormalSign(seam.SideA, seam.RevA);
                double signB = OutwardSideNormalSign(seam.SideB, seam.RevB);
                double c1A = 3.0 / h1A, c2A = 6.0 / (h1A * h2A), c12A = 6.0 / (h1A * h1A);
                double c1B = 3.0 / h1B, c2B = 6.0 / (h1B * h2B), c12B = 6.0 / (h1B * h1B);

                int nSamp = Math.Max(seam.Span, Math.Max(npA, npB) - 3) * 4;
                var sampleU = new double[nSamp];
                var sampleN = new Vec3[nSamp];
                var rhsNA = new double[nSamp];
                var rhsNB = new double[nSamp];
                var sampleValid = new bool[nSamp];

                for (int s = 0; s < nSamp; s++)
                {
                    double u = (double)seam.Span * (s + 0.5) / nSamp;
                    sampleU[s] = u;

                    Eval1DAllDerivs(bA, npA, u, flatA, out _, out var suA, out var suuA);
                    Eval1DAllDerivs(r1A, npA, u, flatA, out _, out var dr1A, out _);
                    var svA = EvalCrossDerivScaled(bA, r1A, npA, u, flatA, c1A);
                    var suvA = (dr1A - suA) * c1A;
                    var svvA = EvalSecondCrossDeriv(bA, r1A, r2A, npA, u, flatA, c2A, c12A);

                    Eval1DAllDerivs(bB, npB, u, flatB, out _, out var suB, out var suuB);
                    Eval1DAllDerivs(r1B, npB, u, flatB, out _, out var dr1B, out _);
                    var svB = EvalCrossDerivScaled(bB, r1B, npB, u, flatB, c1B);
                    var suvB = (dr1B - suB) * c1B;
                    var svvB = EvalSecondCrossDeriv(bB, r1B, r2B, npB, u, flatB, c2B, c12B);

                    double tLenA = suA.Length, tLenB = suB.Length;
                    if (tLenA < 1e-9 || tLenB < 1e-9) continue;

                    var tA = suA / tLenA;
                    var tB = suB / tLenB;
                    var nA = Vec3.Cross(tA, svA) * signA;
                    var nB = Vec3.Cross(tB, svB) * signB;
                    if (nA.Length < 1e-12 || nB.Length < 1e-12) continue;

                    var nAvg = nA.Normalized() + nB.Normalized();
                    if (nAvg.Length < 1e-12) continue;
                    nAvg = nAvg.Normalized();

                    var nPerpA = nAvg - tA * Vec3.Dot(nAvg, tA);
                    var nPerpB = nAvg - tB * Vec3.Dot(nAvg, tB);
                    var nUseA = nPerpA.Length > 1e-12 ? nPerpA.Normalized() : nAvg;
                    var nUseB = nPerpB.Length > 1e-12 ? nPerpB.Normalized() : nAvg;

                    var wA = svA - tA * Vec3.Dot(svA, tA);
                    var wB = svB - tB * Vec3.Dot(svB, tB);
                    double wA2 = Vec3.Dot(wA, wA);
                    double wB2 = Vec3.Dot(wB, wB);
                    if (wA2 < 1e-10 || wB2 < 1e-10) continue;

                    double alphaA = -Vec3.Dot(svA, tA) / tLenA;
                    double alphaB = -Vec3.Dot(svB, tB) / tLenB;

                    double kPerpA = (alphaA * alphaA * Vec3.Dot(suuA, nUseA)
                                    + 2.0 * alphaA * Vec3.Dot(suvA, nUseA)
                                    + Vec3.Dot(svvA, nUseA)) / wA2;
                    double kPerpB = (alphaB * alphaB * Vec3.Dot(suuB, nUseB)
                                    + 2.0 * alphaB * Vec3.Dot(suvB, nUseB)
                                    + Vec3.Dot(svvB, nUseB)) / wB2;
                    if (!double.IsFinite(kPerpA) || !double.IsFinite(kPerpB)) continue;

                    double kTarget = 0.5 * (kPerpA + kPerpB);
                    sampleN[s] = nAvg;
                    rhsNA[s] = (kTarget - kPerpA) * wA2 / c2A;
                    rhsNB[s] = (kTarget - kPerpB) * wB2 / c2B;
                    sampleValid[s] = true;
                }

                if (kFreeA > 0)
                {
                    AccumulateG2SecondRowAlignment(
                        r1A, r2A, flatA, npA, sampleU, sampleN, rhsNA, sampleValid,
                        deltaSum[seam.PatchA], deltaCount[seam.PatchA],
                        nuA, nvA, seam.SideA, seam.RevA, maxShiftMm);
                }

                if (kFreeB > 0)
                {
                    AccumulateG2SecondRowAlignment(
                        r1B, r2B, flatB, npB, sampleU, sampleN, rhsNB, sampleValid,
                        deltaSum[seam.PatchB], deltaCount[seam.PatchB],
                        nuB, nvB, seam.SideB, seam.RevB, maxShiftMm);
                }
            }

            // Apply damped G2 updates per patch with foldback, opposite-wall, and scan-deviation guards
            bool ApplyPatchG2Update(int pi, SpatialSurfaceIndex? oppIdx)
            {
                var grid = grids[pi];
                int nu = grid.Poles.GetLength(0), nv = grid.Poles.GetLength(1);
                if (nu < 5 || nv < 5) return false;

                var dSum = deltaSum[pi];
                var dCnt = deltaCount[pi];
                bool anyUpdate = false;
                for (int r = 2; r <= nu - 3 && !anyUpdate; r++)
                for (int c = 2; c <= nv - 3; c++)
                    if (dCnt[r, c] > 0) { anyUpdate = true; break; }
                if (!anyUpdate) return false;

                var backup = (Vec3[,])grid.Poles.Clone();
                var baselinePoles = preG2Poles is not null ? preG2Poles[pi] : backup;
                var refTarget = refitTargetSelector?.Invoke(patches[pi]);
                double maxAllowedP95 = baselineP95 is not null
                    ? baselineP95[pi] + Math.Max(0.015 * scaleFactor, baselineP95[pi] * 0.03)
                    : double.PositiveInfinity;

                double dampScale = 1.0;
                bool accepted = false;
                for (int retry = 0; retry < 4; retry++)
                {
                    var cand = (Vec3[,])backup.Clone();
                    for (int r = 2; r <= nu - 3; r++)
                    for (int c = 2; c <= nv - 3; c++)
                    {
                        int cnt = dCnt[r, c];
                        if (cnt == 0) continue;
                        double effRelax = (cnt > 1 ? Math.Min(relax, 0.55) : relax) * dampScale;
                        cand[r, c] += (dSum[r, c] / cnt) * effRelax;
                    }

                    bool ok = !PoleGridHasNormalFoldGeneral(cand, grid.Patch.M, grid.Patch.N, grid.FlatU, grid.FlatV);
                    if (ok && oppIdx is not null && g2OppositeMinClearMm > 0.0)
                    {
                        ok = !PoleGridViolatesOppositeWallGeneral(
                            baselinePoles, cand, grid.Patch.M, grid.Patch.N, grid.FlatU, grid.FlatV,
                            oppIdx, g2OppositeMinClearMm, scaleFactor);
                    }
                    if (ok && rimIndex is not null && g2OppositeMinClearMm > 0.0)
                    {
                        ok = !PoleGridViolatesOppositeWallGeneral(
                            baselinePoles, cand, grid.Patch.M, grid.Patch.N, grid.FlatU, grid.FlatV,
                            rimIndex, Math.Min(0.22 * scaleFactor, g2OppositeMinClearMm), scaleFactor);
                    }
                    if (ok && refTarget is not null)
                    {
                        double candP95 = ComputePatchDeviationStats(cand, grid.Patch.M, grid.Patch.N, grid.FlatU, grid.FlatV, refTarget).P95Mm;
                        if (candP95 > maxAllowedP95)
                            ok = false;
                    }

                    if (ok)
                    {
                        grid.Poles = cand;
                        accepted = true;
                        break;
                    }
                    dampScale *= 0.5;
                }

                if (!accepted)
                    grid.Poles = backup;
                return accepted;
            }

            if (twoPhaseG2)
            {
                bool outerChanged = false;
                for (int pi = 0; pi < nPatches; pi++)
                {
                    if (quadGroupIds![patches[pi].Cells[0, 0].Quad] != 0) continue;
                    var baseOpp = oppositeIndexForPatch!(pi);
                    var oppIdx = baseOpp is not null ? (refreshedInnerIdx ?? baseOpp) : null;
                    if (ApplyPatchG2Update(pi, oppIdx))
                        outerChanged = true;
                }

                if (outerChanged)
                    refreshedOuterIdx = BuildSampledPoleGridIndexGeneral(grids, p => quadGroupIds![p.Cells[0, 0].Quad] == 0);

                bool innerChanged = false;
                for (int pi = 0; pi < nPatches; pi++)
                {
                    if (quadGroupIds![patches[pi].Cells[0, 0].Quad] != 1) continue;
                    var baseOpp = oppositeIndexForPatch!(pi);
                    var oppIdx = baseOpp is not null ? (refreshedOuterIdx ?? baseOpp) : null;
                    if (ApplyPatchG2Update(pi, oppIdx))
                        innerChanged = true;
                }

                for (int pi = 0; pi < nPatches; pi++)
                {
                    int grp = quadGroupIds![patches[pi].Cells[0, 0].Quad];
                    if (grp == 0 || grp == 1) continue;
                    ApplyPatchG2Update(pi, oppositeIndexForPatch!(pi));
                }

                if (innerChanged && pass + 1 < passes)
                    refreshedInnerIdx = BuildSampledPoleGridIndexGeneral(grids, p => quadGroupIds![p.Cells[0, 0].Quad] == 1);
            }
            else
            {
                for (int pi = 0; pi < nPatches; pi++)
                    ApplyPatchG2Update(pi, oppositeIndexForPatch?.Invoke(pi));
            }
        }
    }

    private static void AccumulateG2SecondRowAlignment(
        Vec3[] r1Poles,
        Vec3[] r2Poles,
        double[] flatSeam,
        int np,
        double[] sampleU,
        Vec3[] sampleN,
        double[] rhsN,
        bool[] sampleValid,
        Vec3[,] deltaSum,
        int[,] deltaCount,
        int nu,
        int nv,
        int side,
        bool reversed,
        double maxShiftMm)
    {
        int kFree = np - 4; // strictly interior poles along seam: c in [2 .. np - 3]
        if (kFree <= 0) return;

        var greville = new double[np];
        for (int i = 0; i < np; i++)
            greville[i] = (flatSeam[i + 1] + flatSeam[i + 2] + flatSeam[i + 3]) / 3.0;

        var moveDirs = new Vec3[kFree];
        for (int idx = 0; idx < kFree; idx++)
        {
            double gc = greville[idx + 2];
            int bestS = -1;
            double bestDist = double.MaxValue;
            for (int s = 0; s < sampleU.Length; s++)
            {
                if (!sampleValid[s]) continue;
                double d = Math.Abs(sampleU[s] - gc);
                if (d < bestDist) { bestDist = d; bestS = s; }
            }
            if (bestS < 0 || sampleN[bestS].Length < 0.5) return;
            moveDirs[idx] = sampleN[bestS];
        }

        var ata = new double[kFree, kFree];
        var atb = new double[kFree];
        Span<double> row = stackalloc double[kFree];

        for (int s = 0; s < sampleU.Length; s++)
        {
            if (!sampleValid[s]) continue;
            var ns = sampleN[s];
            double u = sampleU[s];
            int sp = SubdToNurbsBuilder.FindSpan(np, 3, u, flatSeam);
            var N = SubdToNurbsBuilder.BasisFuns(sp, u, 3, flatSeam);

            row.Clear();
            bool any = false;
            for (int a = 0; a <= 3; a++)
            {
                int c = sp - 3 + a;
                if (c < 2 || c > np - 3) continue;
                int idx = c - 2;
                double val = N[a] * Vec3.Dot(moveDirs[idx], ns);
                row[idx] = val;
                if (val != 0.0) any = true;
            }
            if (!any) continue;

            double rhs = rhsN[s];
            for (int i = 0; i < kFree; i++)
            {
                double ri = row[i];
                if (ri == 0.0) continue;
                atb[i] += ri * rhs;
                for (int j = 0; j < kFree; j++)
                {
                    double rj = row[j];
                    if (rj != 0.0) ata[i, j] += ri * rj;
                }
            }
        }

        for (int i = 0; i < kFree; i++) ata[i, i] += 1e-3;
        if (!SolveLinearSystem(ata, atb, out var deltas)) return;

        for (int idx = 0; idx < kFree; idx++)
        {
            double d = deltas[idx];
            if (!double.IsFinite(d) || Math.Abs(d) < 1e-12) continue;

            int c = idx + 2;
            double armLen = (r2Poles[c] - r1Poles[c]).Length;
            double limit = Math.Min(Math.Max(armLen * 0.28, 1e-4), Math.Max(maxShiftMm, 1e-4));
            d = Math.Clamp(d, -limit, limit);

            var shift = moveDirs[idx] * d;
            var (pr, pc) = MapSecondInteriorIndex(nu, nv, side, reversed, c);
            if (pr >= 2 && pr <= nu - 3 && pc >= 2 && pc <= nv - 3)
            {
                deltaSum[pr, pc] += shift;
                deltaCount[pr, pc]++;
            }
        }
    }

    /// <summary>
    /// Pure-C# third divided-difference Coons-departure regularized least-squares fit of strictly
    /// interior poles (<c>r in [2..nu-3], c in [2..nv-3]</c>) over 4 Gauss-Newton outer passes
    /// solved via matrix-free Jacobi-PCG over sparse 7x7 banded normal equations, with quartic-backoff
    /// empty-cell stabilization, opposite-wall clearance damping, and pure-C# normal-fold guards.
    /// Safe to call concurrently inside <see cref="Parallel.For"/> (ZERO OCCT native calls).
    /// </summary>
    internal static (bool Refitted, Vec3[,] Poles) RefitInteriorPolesPure(
        Vec3[,] initialPoles,
        double[] flatU,
        double[] flatV,
        int m,
        int n,
        SpatialSurfaceIndex targetIndex,
        double? maxShiftCapMm,
        double fairnessWeight,
        SpatialSurfaceIndex? oppositeWallIndex = null,
        double minOppositeWallClearanceMm = 0.0,
        SpatialSurfaceIndex? actualOppositeNurbsIndex = null,
        double actualNurbsMinClearMm = 0.0,
        SpatialSurfaceIndex? rimNurbsIndex = null,
        double scaleFactor = 1.0,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        int nu = initialPoles.GetLength(0);
        int nv = initialPoles.GetLength(1);
        if (nu < 5 || nv < 5) return (false, initialPoles);

        int intU = nu - 4;
        int intV = nv - 4;
        int kFree = intU * intV;
        if (kFree <= 0) return (false, initialPoles);

        double fairW = Math.Max(0.0, fairnessWeight);

        var grevilleU = new double[nu];
        for (int r = 0; r < nu; r++)
            grevilleU[r] = (flatU[r + 1] + flatU[r + 2] + flatU[r + 3]) / 3.0;
        var grevilleV = new double[nv];
        for (int c = 0; c < nv; c++)
            grevilleV[c] = (flatV[c + 1] + flatV[c + 2] + flatV[c + 3]) / 3.0;

        double uEdgeLen = 0, vEdgeLen = 0;
        for (int r = 0; r < nu - 1; r++) uEdgeLen += (initialPoles[r + 1, 0] - initialPoles[r, 0]).Length;
        for (int c = 0; c < nv - 1; c++) vEdgeLen += (initialPoles[0, c + 1] - initialPoles[0, c]).Length;
        double avgSpanLen = 0.5 * (uEdgeLen / Math.Max(1, m) + vEdgeLen / Math.Max(1, n));
        if (avgSpanLen <= 1e-6 * scaleFactor) avgSpanLen = 10.0 * scaleFactor;
        double maxTotalShift = Math.Max(avgSpanLen * 0.45, 0.25 * scaleFactor);
        if (maxShiftCapMm.HasValue)
            maxTotalShift = Math.Min(maxTotalShift, maxShiftCapMm.Value);
        double maxSampleResidual = Math.Max(avgSpanLen * 1.5, 5.0 * scaleFactor);

        var origPoles = (Vec3[,])initialPoles.Clone();
        var curPoles = (Vec3[,])initialPoles.Clone();
        var coonsPoles = JacobiPcgFairSolver.BuildCoonsPoleGrid(origPoles, grevilleU, grevilleV);

        // Precompute sample grid basis & derivative basis scaled to actual knot span count
        int uKnotSpans = Math.Max(1, nu - 3);
        int vKnotSpans = Math.Max(1, nv - 3);
        int perSpan = uKnotSpans * vKnotSpans > 64 ? 2 : 3;
        int suCount = uKnotSpans * perSpan;
        int svCount = vKnotSpans * perSpan;
        var uSpans = new int[suCount];
        var vSpans = new int[svCount];
        var uBasis = new double[suCount][];
        var uDeriv = new double[suCount][];
        var vBasis = new double[svCount][];
        var vDeriv = new double[svCount][];

        for (int idx = 0; idx < suCount; idx++)
        {
            double u = (double)m * (idx + 0.5) / suCount;
            uSpans[idx] = SubdToNurbsBuilder.FindSpan(nu, 3, u, flatU);
            BasisFunsAndDeriv1(uSpans[idx], u, flatU, out uBasis[idx], out uDeriv[idx]);
        }
        for (int idx = 0; idx < svCount; idx++)
        {
            double v = (double)n * (idx + 0.5) / svCount;
            vSpans[idx] = SubdToNurbsBuilder.FindSpan(nv, 3, v, flatV);
            BasisFunsAndDeriv1(vSpans[idx], v, flatV, out vBasis[idx], out vDeriv[idx]);
        }

        // Normalize data sample weight so data/fairness balance is invariant to sampling density
        double sampleWeight = (double)(uKnotSpans * vKnotSpans) / (suCount * svCount) * 4.0;

        var fairOp = new BandedPatchNormalOperator(intU, intV);
        var fairRhsX = new double[kFree];
        var fairRhsY = new double[kFree];
        var fairRhsZ = new double[kFree];

        JacobiPcgFairSolver.AssembleThirdDiffCoonsFairing(
            fairOp, fairRhsX, fairRhsY, fairRhsZ,
            origPoles, coonsPoles, grevilleU, grevilleV, fairW);

        var iterOp = new BandedPatchNormalOperator(intU, intV);
        var rhsX = new double[kFree];
        var rhsY = new double[kFree];
        var rhsZ = new double[kFree];
        var sx = new double[kFree];
        var sy = new double[kFree];
        var sz = new double[kFree];
        var poleSupport = new double[kFree];
        var acceptedSamples = new List<(int Iu, int Iv, Vec3 Target)>(suCount * svCount);
        Span<(int Ur, int Uc, int Idx, double Basis)> freeSupport = stackalloc (int, int, int, double)[16];

        BandedPatchNormalOperator? emptyBaseOp = null;
        double[]? emptyBaseRhsX = null, emptyBaseRhsY = null, emptyBaseRhsZ = null;
        double[]? refX = null, refY = null, refZ = null;

        // 4 Gauss-Newton outer passes
        for (int iter = 0; iter < 4; iter++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            iterOp.CopyFrom(fairOp);
            Array.Copy(fairRhsX, rhsX, kFree);
            Array.Copy(fairRhsY, rhsY, kFree);
            Array.Copy(fairRhsZ, rhsZ, kFree);
            Array.Clear(poleSupport);
            acceptedSamples.Clear();

            int acceptedHits = 0;
            for (int iu = 0; iu < suCount; iu++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                int spU = uSpans[iu];
                var bU = uBasis[iu];
                var dU = uDeriv[iu];
                for (int iv = 0; iv < svCount; iv++)
                {
                    int spV = vSpans[iv];
                    var bV = vBasis[iv];
                    var dV = vDeriv[iv];

                    var sPt = Vec3.Zero;
                    var su = Vec3.Zero;
                    var sv = Vec3.Zero;
                    var fixedPart = Vec3.Zero;
                    int nSup = 0;

                    for (int a = 0; a <= 3; a++)
                    {
                        int r = spU - 3 + a;
                        double wa = bU[a], da = dU[a];
                        for (int b = 0; b <= 3; b++)
                        {
                            int c = spV - 3 + b;
                            double w = wa * bV[b];
                            var p = curPoles[r, c];
                            sPt += p * w;
                            su += p * (da * bV[b]);
                            sv += p * (wa * dV[b]);

                            if (r >= 2 && r <= nu - 3 && c >= 2 && c <= nv - 3)
                            {
                                int ur = r - 2;
                                int uc = c - 2;
                                freeSupport[nSup++] = (ur, uc, ur * intV + uc, w);
                            }
                            else
                            {
                                fixedPart += origPoles[r, c] * w;
                            }
                        }
                    }

                    if (nSup == 0) continue;

                    var surfNormal = Vec3.Cross(su, sv);
                    if (surfNormal.Length < 1e-12) continue;
                    surfNormal = surfNormal.Normalized();

                    var hit = targetIndex.ClosestPointDetailed(sPt);
                    if (hit.TriangleIndex < 0 || hit.Dist > maxSampleResidual) continue;
                    if (Vec3.Dot(surfNormal, hit.Normal) < MinRefitNormalDot) continue;

                    acceptedHits++;
                    acceptedSamples.Add((iu, iv, hit.Point));
                    var targetFree = hit.Point - fixedPart;

                    for (int a = 0; a < nSup; a++)
                    {
                        int ia = freeSupport[a].Idx;
                        int urA = freeSupport[a].Ur;
                        int ucA = freeSupport[a].Uc;
                        double wa = sampleWeight * freeSupport[a].Basis;
                        poleSupport[ia] += wa;
                        rhsX[ia] += wa * targetFree.X;
                        rhsY[ia] += wa * targetFree.Y;
                        rhsZ[ia] += wa * targetFree.Z;
                        for (int b = 0; b < nSup; b++)
                            iterOp.AddEntry(urA, ucA, freeSupport[b].Ur, freeSupport[b].Uc, wa * freeSupport[b].Basis);
                    }
                }
            }

            if (acceptedHits == 0) return (false, origPoles);

            // Gentle Levenberg-Marquardt damping toward curPoles guarantees SPD even with sparse hits
            const double damp = 1e-4;
            double minSupport = sampleWeight * 0.25;
            bool anyEmptyCell = false;

            for (int r = 2; r <= nu - 3; r++)
            for (int c = 2; c <= nv - 3; c++)
            {
                int idx = (r - 2) * intV + (c - 2);
                var cp = curPoles[r, c];
                iterOp.AddDiagonal(idx, damp);
                rhsX[idx] += damp * cp.X;
                rhsY[idx] += damp * cp.Y;
                rhsZ[idx] += damp * cp.Z;
                sx[idx] = cp.X;
                sy[idx] = cp.Y;
                sz[idx] = cp.Z;
                if (poleSupport[idx] < minSupport)
                    anyEmptyCell = true;
            }

            if (!anyEmptyCell)
            {
                var solve = JacobiPcgFairSolver.Solve3D(
                    iterOp, rhsX, rhsY, rhsZ, sx, sy, sz,
                    relativeTolerance: 1e-9, cancellationToken: cancellationToken);
                if (!solve.Converged)
                    break;
            }
            else
            {
                // Quartic-backoff empty-cell stabilization: anchor unsupported interior poles gently
                // toward the smooth initial surface while guaranteeing supported data samples do not drift.
                emptyBaseOp ??= new BandedPatchNormalOperator(intU, intV);
                emptyBaseRhsX ??= new double[kFree];
                emptyBaseRhsY ??= new double[kFree];
                emptyBaseRhsZ ??= new double[kFree];
                refX ??= new double[kFree];
                refY ??= new double[kFree];
                refZ ??= new double[kFree];

                emptyBaseOp.CopyFrom(iterOp);
                Array.Copy(rhsX, emptyBaseRhsX, kFree);
                Array.Copy(rhsY, emptyBaseRhsY, kFree);
                Array.Copy(rhsZ, emptyBaseRhsZ, kFree);

                // Reference solve without empty-cell pull to establish true data-sample positions and RMS
                var refSolve = JacobiPcgFairSolver.Solve3D(
                    iterOp, rhsX, rhsY, rhsZ, sx, sy, sz,
                    relativeTolerance: 1e-9, cancellationToken: cancellationToken);
                if (!refSolve.Converged)
                    break;

                Array.Copy(sx, refX, kFree);
                Array.Copy(sy, refY, kFree);
                Array.Copy(sz, refZ, kFree);

                double refErrSqSum = 0.0;
                for (int sIdx = 0; sIdx < acceptedSamples.Count; sIdx++)
                {
                    var (siu, siv, sTarget) = acceptedSamples[sIdx];
                    var sRefPt = EvalSampleFromFreePoles(siu, siv, uSpans, vSpans, uBasis, vBasis, origPoles, refX, refY, refZ, nu, nv, intV);
                    var d = sRefPt - sTarget;
                    refErrSqSum += Vec3.Dot(d, d);
                }
                double refRms = Math.Sqrt(refErrSqSum / Math.Max(1, acceptedSamples.Count));
                double allowedMove = Math.Max(0.5 * refRms, 0.01);

                double basePull = Math.Max(fairW * 0.5, 0.02);
                double pullScale = 1.0;
                bool pullOk = false;

                for (int backoff = 0; backoff < 4; backoff++)
                {
                    iterOp.CopyFrom(emptyBaseOp);
                    Array.Copy(emptyBaseRhsX, rhsX, kFree);
                    Array.Copy(emptyBaseRhsY, rhsY, kFree);
                    Array.Copy(emptyBaseRhsZ, rhsZ, kFree);

                    for (int r = 2; r <= nu - 3; r++)
                    for (int c = 2; c <= nv - 3; c++)
                    {
                        int idx = (r - 2) * intV + (c - 2);
                        double deficit = 1.0 - poleSupport[idx] / minSupport;
                        if (deficit <= 0.0) continue;
                        double wPull = basePull * pullScale * deficit;
                        var anchor = origPoles[r, c];
                        iterOp.AddDiagonal(idx, wPull);
                        rhsX[idx] += wPull * anchor.X;
                        rhsY[idx] += wPull * anchor.Y;
                        rhsZ[idx] += wPull * anchor.Z;
                    }

                    // Warm-start from reference solution for fast convergence
                    Array.Copy(refX, sx, kFree);
                    Array.Copy(refY, sy, kFree);
                    Array.Copy(refZ, sz, kFree);

                    var pullSolve = JacobiPcgFairSolver.Solve3D(
                        iterOp, rhsX, rhsY, rhsZ, sx, sy, sz,
                        relativeTolerance: 1e-9, cancellationToken: cancellationToken);
                    if (!pullSolve.Converged)
                    {
                        Array.Copy(refX, sx, kFree);
                        Array.Copy(refY, sy, kFree);
                        Array.Copy(refZ, sz, kFree);
                        pullOk = true;
                        break;
                    }

                    double maxMoved = 0.0;
                    for (int sIdx = 0; sIdx < acceptedSamples.Count; sIdx++)
                    {
                        var (siu, siv, _) = acceptedSamples[sIdx];
                        var pRef = EvalSampleFromFreePoles(siu, siv, uSpans, vSpans, uBasis, vBasis, origPoles, refX, refY, refZ, nu, nv, intV);
                        var pNew = EvalSampleFromFreePoles(siu, siv, uSpans, vSpans, uBasis, vBasis, origPoles, sx, sy, sz, nu, nv, intV);
                        double moved = (pNew - pRef).Length;
                        if (moved > maxMoved) maxMoved = moved;
                    }

                    if (maxMoved <= allowedMove || backoff == 3)
                    {
                        pullOk = true;
                        break;
                    }

                    double ratio = (0.8 * allowedMove) / maxMoved;
                    double quartic = ratio * ratio * ratio * ratio;
                    pullScale = Math.Max(1e-6, pullScale * Math.Min(0.5, quartic));
                }

                if (!pullOk)
                {
                    Array.Copy(refX, sx, kFree);
                    Array.Copy(refY, sy, kFree);
                    Array.Copy(refZ, sz, kFree);
                }
            }

            for (int r = 2; r <= nu - 3; r++)
            for (int c = 2; c <= nv - 3; c++)
            {
                int idx = (r - 2) * intV + (c - 2);
                var cand = new Vec3(sx[idx], sy[idx], sz[idx]);
                if (!cand.IsFinite) continue;
                var diff = cand - origPoles[r, c];
                double dLen = diff.Length;
                if (dLen > maxTotalShift)
                    cand = origPoles[r, c] + diff * (maxTotalShift / dLen);
                curPoles[r, c] = cand;
            }
        }

        // Localized signed opposite-wall clearance guard for thin-walled solids: checks BOTH the
        // candidate point AND midpoint (orig+cand)/2 for unsigned clearance AND signed side-crossing
        // against the static opposite scan AND (for inner patches) the actual refitted outer+rim NURBS.
        bool hasStaticOpp = oppositeWallIndex is not null && minOppositeWallClearanceMm > 0.0;
        bool hasActualOpp = actualOppositeNurbsIndex is not null && actualNurbsMinClearMm > 0.0;
        bool hasRim = rimNurbsIndex is not null;
        if (hasStaticOpp || hasActualOpp || hasRim)
        {
            double moveEps = 1e-4 * scaleFactor;
            double distEps = 1e-3 * scaleFactor;

            bool ViolatesRim(Vec3 origPt, Vec3 candPt, SpatialSurfaceIndex rimIdx)
            {
                var origHit = rimIdx.ClosestPointDetailed(origPt);
                if (origHit.TriangleIndex < 0) return false;
                double origSigned = -Vec3.Dot(origPt - origHit.Point, origHit.Normal);
                for (int step = 1; step <= 3; step++)
                {
                    double frac = step / 3.0;
                    var testPt = origPt + (candPt - origPt) * frac;
                    var hit = rimIdx.ClosestPointDetailed(testPt);
                    if (hit.TriangleIndex < 0) continue;
                    double testSigned = -Vec3.Dot(testPt - hit.Point, hit.Normal);
                    if (origHit.Dist >= 0.35 * scaleFactor && hit.Dist < 0.30 * scaleFactor && hit.Dist < origHit.Dist - distEps)
                        return true;
                    if (origSigned >= 0.0 && testSigned < Math.Min(0.15 * scaleFactor, origSigned - 0.02 * scaleFactor))
                        return true;
                }
                return false;
            }

            bool ViolatesWall(Vec3 origPt, Vec3 candPt, SpatialSurfaceIndex oppIdx, double minClear)
            {
                var origHit = oppIdx.ClosestPointDetailed(origPt);
                if (origHit.TriangleIndex < 0) return false;
                double origSigned = -Vec3.Dot(origPt - origHit.Point, origHit.Normal);

                for (int step = 1; step <= 3; step++)
                {
                    double frac = step / 3.0;
                    var testPt = origPt + (candPt - origPt) * frac;
                    var hit = oppIdx.ClosestPointDetailed(testPt);
                    if (hit.TriangleIndex < 0) continue;

                    if (hit.Dist < minClear && hit.Dist < origHit.Dist - distEps)
                        return true;

                    // Opposite wall's outward normal points away from our wall, so valid points stay on
                    // the positive origSigned side; reject ANY crossing onto or past the opposite wall!
                    double testSigned = -Vec3.Dot(testPt - hit.Point, hit.Normal);
                    double origPlaneSigned = -Vec3.Dot(testPt - origHit.Point, origHit.Normal);
                    if (origSigned >= 0.0)
                    {
                        double floor = Math.Min(minClear, Math.Max(0.08 * scaleFactor, origSigned * 0.85));
                        if (testSigned < floor || origPlaneSigned < Math.Min(minClear * 0.5, Math.Max(0.05 * scaleFactor, origSigned * 0.75)))
                            return true;
                    }
                    else if (testSigned < origSigned - distEps)
                    {
                        return true;
                    }
                }
                return false;
            }

            var dampMask = new bool[nu, nv];
            bool clearanceOk = false;

            for (int dampPass = 0; dampPass < 7; dampPass++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                Array.Clear(dampMask);
                bool violated = false;
                for (int iu = 0; iu < suCount; iu++)
                {
                    int spU = uSpans[iu];
                    var bU = uBasis[iu];
                    for (int iv = 0; iv < svCount; iv++)
                    {
                        int spV = vSpans[iv];
                        var bV = vBasis[iv];
                        var candPt = Vec3.Zero;
                        var origPt = Vec3.Zero;
                        for (int a = 0; a <= 3; a++)
                        {
                            int r = spU - 3 + a;
                            double wa = bU[a];
                            for (int b = 0; b <= 3; b++)
                            {
                                double w = wa * bV[b];
                                int c = spV - 3 + b;
                                candPt += curPoles[r, c] * w;
                                origPt += origPoles[r, c] * w;
                            }
                        }

                        if ((candPt - origPt).Length < moveEps) continue;

                        bool bad = (hasStaticOpp && ViolatesWall(origPt, candPt, oppositeWallIndex!, minOppositeWallClearanceMm))
                                || (hasActualOpp && ViolatesWall(origPt, candPt, actualOppositeNurbsIndex!, actualNurbsMinClearMm))
                                || (hasRim && ViolatesRim(origPt, candPt, rimNurbsIndex!));
                        if (bad)
                        {
                            violated = true;
                            for (int a = 0; a <= 3; a++)
                            {
                                int r = spU - 3 + a;
                                if (r < 2 || r > nu - 3) continue;
                                for (int b = 0; b <= 3; b++)
                                {
                                    int c = spV - 3 + b;
                                    if (c < 2 || c > nv - 3) continue;
                                    dampMask[r, c] = true;
                                }
                            }
                        }
                    }
                }

                if (!violated)
                {
                    clearanceOk = true;
                    break;
                }

                double factor = dampPass == 6 ? 0.0 : 0.5;
                for (int r = 2; r <= nu - 3; r++)
                for (int c = 2; c <= nv - 3; c++)
                {
                    if (dampMask[r, c])
                        curPoles[r, c] = origPoles[r, c] + (curPoles[r, c] - origPoles[r, c]) * factor;
                }
            }

            if (!clearanceOk)
            {
                bool stillBad = false;
                for (int iu = 0; iu < suCount && !stillBad; iu++)
                {
                    int spU = uSpans[iu];
                    var bU = uBasis[iu];
                    for (int iv = 0; iv < svCount; iv++)
                    {
                        int spV = vSpans[iv];
                        var bV = vBasis[iv];
                        var candPt = Vec3.Zero;
                        var origPt = Vec3.Zero;
                        for (int a = 0; a <= 3; a++)
                        {
                            int r = spU - 3 + a;
                            double wa = bU[a];
                            for (int b = 0; b <= 3; b++)
                            {
                                double w = wa * bV[b];
                                int c = spV - 3 + b;
                                candPt += curPoles[r, c] * w;
                                origPt += origPoles[r, c] * w;
                            }
                        }
                        if ((candPt - origPt).Length < moveEps) continue;
                        if ((hasStaticOpp && ViolatesWall(origPt, candPt, oppositeWallIndex!, minOppositeWallClearanceMm)) ||
                            (hasActualOpp && ViolatesWall(origPt, candPt, actualOppositeNurbsIndex!, actualNurbsMinClearMm)) ||
                            (hasRim && ViolatesRim(origPt, candPt, rimNurbsIndex!)))
                        {
                            stillBad = true;
                            break;
                        }
                    }
                }
                if (stillBad) return (false, origPoles);
            }
        }

        // Commit ONLY strictly interior poles (r in 2..nu-3, c in 2..nv-3), damping by 0.5x on
        // pure-C# normal-fold detection rather than discarding the entire panel refit.
        double foldScale = 1.0;
        var candPoles = (Vec3[,])origPoles.Clone();
        for (int retry = 0; retry < 4; retry++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (int r = 2; r <= nu - 3; r++)
            for (int c = 2; c <= nv - 3; c++)
            {
                candPoles[r, c] = foldScale == 1.0
                    ? curPoles[r, c]
                    : origPoles[r, c] + (curPoles[r, c] - origPoles[r, c]) * foldScale;
            }

            if (!PoleGridHasNormalFoldGeneral(candPoles, m, n, flatU, flatV))
                return (true, candPoles);

            foldScale *= 0.5;
        }

        return (false, origPoles);
    }

    private static Vec3 EvalSampleFromFreePoles(
        int iu,
        int iv,
        int[] uSpans,
        int[] vSpans,
        double[][] uBasis,
        double[][] vBasis,
        Vec3[,] fixedPoles,
        double[] freeX,
        double[] freeY,
        double[] freeZ,
        int nu,
        int nv,
        int intV)
    {
        int spU = uSpans[iu];
        int spV = vSpans[iv];
        var bU = uBasis[iu];
        var bV = vBasis[iv];
        double px = 0.0, py = 0.0, pz = 0.0;

        for (int a = 0; a <= 3; a++)
        {
            int r = spU - 3 + a;
            double wa = bU[a];
            bool rFree = r >= 2 && r <= nu - 3;
            for (int b = 0; b <= 3; b++)
            {
                int c = spV - 3 + b;
                double w = wa * bV[b];
                if (rFree && c >= 2 && c <= nv - 3)
                {
                    int idx = (r - 2) * intV + (c - 2);
                    px += w * freeX[idx];
                    py += w * freeY[idx];
                    pz += w * freeZ[idx];
                }
                else
                {
                    var fp = fixedPoles[r, c];
                    px += w * fp.X;
                    py += w * fp.Y;
                    pz += w * fp.Z;
                }
            }
        }
        return new Vec3(px, py, pz);
    }

    private static Geom_BSplineSurface? CreateC2BSplineSurface(Vec3[,] poles, int m, int n)
    {
        int nu = m + 3, nv = n + 3;
        var occtPoles = new TColgp_Array2OfPnt(1, nu, 1, nv);
        for (int r = 0; r < nu; r++)
        for (int c = 0; c < nv; c++)
        {
            var pt = poles[r, c];
            if (!pt.IsFinite) return null;
            occtPoles.SetValue(r + 1, c + 1, new gp_Pnt(pt.X, pt.Y, pt.Z));
        }

        var uKnots = new TColStd_Array1OfReal(1, m + 1);
        var uMults = new TColStd_Array1OfInteger(1, m + 1);
        for (int i = 0; i <= m; i++)
        {
            uKnots.SetValue(i + 1, i);
            uMults.SetValue(i + 1, (i == 0 || i == m) ? 4 : 1);
        }

        var vKnots = new TColStd_Array1OfReal(1, n + 1);
        var vMults = new TColStd_Array1OfInteger(1, n + 1);
        for (int j = 0; j <= n; j++)
        {
            vKnots.SetValue(j + 1, j);
            vMults.SetValue(j + 1, (j == 0 || j == n) ? 4 : 1);
        }

        return new Geom_BSplineSurface(occtPoles, uKnots, vKnots, uMults, vMults, 3, 3);
    }

    /// <summary>
    /// Constructs an OCCT degree-3x3 <see cref="Geom_BSplineSurface"/> from a general pure-C#
    /// pole grid and clamped flat knot vectors (MUST be called inside <c>NativeLoader.OcctGate</c>).
    /// </summary>
    internal static Geom_BSplineSurface? CreateBSplineSurfaceFromFlatKnots(
        Vec3[,] poles,
        double[] flatU,
        double[] flatV)
    {
        int nu = poles.GetLength(0);
        int nv = poles.GetLength(1);
        if (nu < 4 || nv < 4 || flatU.Length != nu + 4 || flatV.Length != nv + 4)
            return null;

        var occtPoles = new TColgp_Array2OfPnt(1, nu, 1, nv);
        for (int r = 0; r < nu; r++)
        for (int c = 0; c < nv; c++)
        {
            var pt = poles[r, c];
            if (!pt.IsFinite) return null;
            occtPoles.SetValue(r + 1, c + 1, new gp_Pnt(pt.X, pt.Y, pt.Z));
        }

        ExtractKnotsAndMults(flatU, out var uVals, out var uMultVals);
        ExtractKnotsAndMults(flatV, out var vVals, out var vMultVals);

        var uKnots = new TColStd_Array1OfReal(1, uVals.Count);
        var uMults = new TColStd_Array1OfInteger(1, uVals.Count);
        for (int i = 0; i < uVals.Count; i++)
        {
            uKnots.SetValue(i + 1, uVals[i]);
            uMults.SetValue(i + 1, uMultVals[i]);
        }

        var vKnots = new TColStd_Array1OfReal(1, vVals.Count);
        var vMults = new TColStd_Array1OfInteger(1, vVals.Count);
        for (int j = 0; j < vVals.Count; j++)
        {
            vKnots.SetValue(j + 1, vVals[j]);
            vMults.SetValue(j + 1, vMultVals[j]);
        }

        return new Geom_BSplineSurface(occtPoles, uKnots, vKnots, uMults, vMults, 3, 3);
    }

    private static void ExtractKnotsAndMults(double[] flatKnots, out List<double> knots, out List<int> mults)
    {
        knots = new List<double>(flatKnots.Length);
        mults = new List<int>(flatKnots.Length);
        for (int i = 0; i < flatKnots.Length; i++)
        {
            double k = flatKnots[i];
            if (knots.Count > 0 && Math.Abs(k - knots[^1]) <= 1e-12)
                mults[^1]++;
            else
            {
                knots.Add(k);
                mults.Add(1);
            }
        }
    }

    internal static Vec3 Eval2DPoleGridGeneral(Vec3[,] poles, double u, double v, double[] flatU, double[] flatV)
    {
        int nu = poles.GetLength(0);
        int nv = poles.GetLength(1);
        int spU = SubdToNurbsBuilder.FindSpan(nu, 3, u, flatU);
        int spV = SubdToNurbsBuilder.FindSpan(nv, 3, v, flatV);
        var bU = SubdToNurbsBuilder.BasisFuns(spU, u, 3, flatU);
        var bV = SubdToNurbsBuilder.BasisFuns(spV, v, 3, flatV);
        var pt = Vec3.Zero;
        for (int a = 0; a <= 3; a++)
        {
            int r = spU - 3 + a;
            double wa = bU[a];
            for (int b = 0; b <= 3; b++)
                pt += poles[r, spV - 3 + b] * (wa * bV[b]);
        }
        return pt;
    }

    internal static SpatialSurfaceIndex? BuildSampledPoleGridIndexGeneral(
        FairPatchGrid[] grids,
        Func<PackedPatch, bool> include)
    {
        var verts = new List<Vec3>();
        var indices = new List<int>();
        for (int i = 0; i < grids.Length; i++)
        {
            var g = grids[i];
            if (!include(g.Patch)) continue;
            int m = g.Patch.M, n = g.Patch.N;
            int su = Math.Clamp(m * 3, 4, n == 1 ? 96 : 36);
            int sv = Math.Clamp(n * 3, 4, m == 1 ? 96 : 36);
            int baseV = verts.Count;
            for (int iu = 0; iu <= su; iu++)
            {
                double u = (double)m * iu / su;
                for (int iv = 0; iv <= sv; iv++)
                {
                    double v = (double)n * iv / sv;
                    verts.Add(Eval2DPoleGridGeneral(g.Poles, u, v, g.FlatU, g.FlatV));
                }
            }
            int stride = sv + 1;
            for (int iu = 0; iu < su; iu++)
            for (int iv = 0; iv < sv; iv++)
            {
                int v00 = baseV + iu * stride + iv;
                int v10 = v00 + stride;
                int v11 = v10 + 1;
                int v01 = v00 + 1;
                indices.Add(v00); indices.Add(v10); indices.Add(v11);
                indices.Add(v00); indices.Add(v11); indices.Add(v01);
            }
        }
        if (indices.Count < 3) return null;
        return new SpatialSurfaceIndex(new Mesh.MeshData { Vertices = verts.ToArray(), Indices = indices.ToArray() }, maxDimCells: 64);
    }

    internal static (double MedianMm, double P95Mm, double MaxMm) ComputePatchDeviationStats(
        FairPatchGrid grid,
        SpatialSurfaceIndex targetIndex) =>
        ComputePatchDeviationStats(grid.Poles, grid.Patch.M, grid.Patch.N, grid.FlatU, grid.FlatV, targetIndex);

    internal static (double MedianMm, double P95Mm, double MaxMm) ComputePatchDeviationStats(
        Vec3[,] poles,
        int m,
        int n,
        double[] flatU,
        double[] flatV,
        SpatialSurfaceIndex targetIndex)
    {
        int uSpans = Math.Max(1, poles.GetLength(0) - 3);
        int vSpans = Math.Max(1, poles.GetLength(1) - 3);
        int su = Math.Clamp(Math.Max(m * 3, uSpans * 2), 6, 36);
        int sv = Math.Clamp(Math.Max(n * 3, vSpans * 2), 6, 36);
        var dists = new double[su * sv];
        int k = 0;
        for (int iu = 0; iu < su; iu++)
        {
            double u = (double)m * (iu + 0.5) / su;
            for (int iv = 0; iv < sv; iv++)
            {
                double v = (double)n * (iv + 0.5) / sv;
                var pt = Eval2DPoleGridGeneral(poles, u, v, flatU, flatV);
                dists[k++] = targetIndex.ClosestPoint(pt).Dist;
            }
        }
        Array.Sort(dists);
        if (dists.Length == 0) return (0.0, 0.0, 0.0);
        int medIdx = (dists.Length - 1) / 2;
        int p95Idx = Math.Min(dists.Length - 1, (int)Math.Floor(0.95 * (dists.Length - 1)));
        return (dists[medIdx], dists[p95Idx], dists[^1]);
    }

    internal static bool PoleGridHasNormalFoldGeneral(Vec3[,] poles, int m, int n, double[] flatU, double[] flatV)
    {
        int nu = poles.GetLength(0);
        int nv = poles.GetLength(1);
        int su = Math.Min(Math.Max(m * 2, nu - 3), 64);
        int sv = Math.Min(Math.Max(n * 2, nv - 3), 64);
        var nrms = new Vec3[su + 1, sv + 1];

        for (int iu = 0; iu <= su; iu++)
        {
            double u = (double)m * iu / su;
            int spU = SubdToNurbsBuilder.FindSpan(nu, 3, u, flatU);
            BasisFunsAndDeriv1(spU, u, flatU, out var bU, out var dU);
            for (int iv = 0; iv <= sv; iv++)
            {
                double v = (double)n * iv / sv;
                int spV = SubdToNurbsBuilder.FindSpan(nv, 3, v, flatV);
                BasisFunsAndDeriv1(spV, v, flatV, out var bV, out var dV);

                var duVec = Vec3.Zero;
                var dvVec = Vec3.Zero;
                for (int a = 0; a <= 3; a++)
                {
                    int r = spU - 3 + a;
                    for (int b = 0; b <= 3; b++)
                    {
                        int c = spV - 3 + b;
                        var p = poles[r, c];
                        duVec += p * (dU[a] * bV[b]);
                        dvVec += p * (bU[a] * dV[b]);
                    }
                }
                var cr = Vec3.Cross(duVec, dvVec);
                double mag = cr.Length;
                nrms[iu, iv] = mag > 1e-12 ? cr / mag : Vec3.Zero;
            }
        }

        for (int iu = 0; iu <= su; iu++)
        for (int iv = 0; iv <= sv; iv++)
        {
            if (iu < su && Vec3.Dot(nrms[iu, iv], nrms[iu + 1, iv]) < 0.0) return true;
            if (iv < sv && Vec3.Dot(nrms[iu, iv], nrms[iu, iv + 1]) < 0.0) return true;
        }
        return false;
    }

    internal static bool PoleGridViolatesOppositeWallGeneral(
        Vec3[,] origPoles,
        Vec3[,] candPoles,
        int m,
        int n,
        double[] flatU,
        double[] flatV,
        SpatialSurfaceIndex oppIdx,
        double minClear,
        double scaleFactor = 1.0)
    {
        int su = Math.Clamp(m * 2, 4, 24);
        int sv = Math.Clamp(n * 2, 4, 24);
        double moveEps = 1e-4 * scaleFactor;
        double distEps = 1e-3 * scaleFactor;

        for (int iu = 1; iu < su; iu++)
        {
            double u = (double)m * iu / su;
            for (int iv = 1; iv < sv; iv++)
            {
                double v = (double)n * iv / sv;
                var origPt = Eval2DPoleGridGeneral(origPoles, u, v, flatU, flatV);
                var candPt = Eval2DPoleGridGeneral(candPoles, u, v, flatU, flatV);
                if ((candPt - origPt).Length < moveEps) continue;

                var origHit = oppIdx.ClosestPointDetailed(origPt);
                if (origHit.TriangleIndex < 0) continue;
                double origSigned = -Vec3.Dot(origPt - origHit.Point, origHit.Normal);

                for (int step = 1; step <= 2; step++)
                {
                    var testPt = step == 1 ? (origPt + candPt) * 0.5 : candPt;
                    var hit = oppIdx.ClosestPointDetailed(testPt);
                    if (hit.TriangleIndex < 0) continue;

                    if (hit.Dist < minClear && hit.Dist < origHit.Dist - distEps)
                        return true;

                    if (origSigned > 0.05 * scaleFactor)
                    {
                        double testSigned = -Vec3.Dot(testPt - hit.Point, hit.Normal);
                        double origPlaneSigned = -Vec3.Dot(testPt - origHit.Point, origHit.Normal);
                        double floor = Math.Min(minClear, Math.Max(0.12 * scaleFactor, origSigned * 0.80));
                        if (testSigned < floor || origPlaneSigned < Math.Min(minClear * 0.5, Math.Max(0.10 * scaleFactor, origSigned * 0.70)))
                            return true;
                    }
                }
            }
        }
        return false;
    }

    private static Vec3 Eval2DPoleGrid(Vec3[,] poles, int m, int n, double u, double v, double[] flatU, double[] flatV)
    {
        int nu = m + 3, nv = n + 3;
        int spU = SubdToNurbsBuilder.FindSpan(nu, 3, u, flatU);
        int spV = SubdToNurbsBuilder.FindSpan(nv, 3, v, flatV);
        var bU = SubdToNurbsBuilder.BasisFuns(spU, u, 3, flatU);
        var bV = SubdToNurbsBuilder.BasisFuns(spV, v, 3, flatV);
        var pt = Vec3.Zero;
        for (int a = 0; a <= 3; a++)
        {
            int r = spU - 3 + a;
            double wa = bU[a];
            for (int b = 0; b <= 3; b++)
                pt += poles[r, spV - 3 + b] * (wa * bV[b]);
        }
        return pt;
    }

    private static SpatialSurfaceIndex? BuildSampledPoleGridIndex(
        IReadOnlyList<PackedPatch> patches,
        Vec3[][,] poleGrids,
        Dictionary<int, double[]> flatKnotCache,
        Func<PackedPatch, bool> include)
    {
        var verts = new List<Vec3>();
        var indices = new List<int>();
        for (int i = 0; i < patches.Count; i++)
        {
            var patch = patches[i];
            if (!include(patch)) continue;
            var poles = poleGrids[i];
            int m = patch.M, n = patch.N;
            var flatU = GetUniformFlatKnots(m, flatKnotCache);
            var flatV = GetUniformFlatKnots(n, flatKnotCache);
            int su = Math.Clamp(m * 2, 2, 24);
            int sv = Math.Clamp(n * 2, 2, 24);
            int baseV = verts.Count;
            for (int iu = 0; iu <= su; iu++)
            {
                double u = (double)m * iu / su;
                for (int iv = 0; iv <= sv; iv++)
                {
                    double v = (double)n * iv / sv;
                    verts.Add(Eval2DPoleGrid(poles, m, n, u, v, flatU, flatV));
                }
            }
            int stride = sv + 1;
            for (int iu = 0; iu < su; iu++)
            for (int iv = 0; iv < sv; iv++)
            {
                int v00 = baseV + iu * stride + iv;
                int v10 = v00 + stride;
                int v11 = v10 + 1;
                int v01 = v00 + 1;
                indices.Add(v00); indices.Add(v10); indices.Add(v11);
                indices.Add(v00); indices.Add(v11); indices.Add(v01);
            }
        }
        if (indices.Count < 3) return null;
        return new SpatialSurfaceIndex(new Mesh.MeshData { Vertices = verts.ToArray(), Indices = indices.ToArray() }, maxDimCells: 64);
    }

    private static bool PoleGridViolatesOppositeWall(
        Vec3[,] origPoles,
        Vec3[,] candPoles,
        int m,
        int n,
        Dictionary<int, double[]> flatKnotCache,
        SpatialSurfaceIndex oppIdx,
        double minClear,
        double scaleFactor = 1.0)
    {
        var flatU = GetUniformFlatKnots(m, flatKnotCache);
        var flatV = GetUniformFlatKnots(n, flatKnotCache);
        int su = Math.Clamp(m * 2, 4, 24);
        int sv = Math.Clamp(n * 2, 4, 24);
        double moveEps = 1e-4 * scaleFactor;
        double distEps = 1e-3 * scaleFactor;

        for (int iu = 0; iu <= su; iu++)
        {
            double u = (double)m * iu / su;
            for (int iv = 0; iv <= sv; iv++)
            {
                // Skip strictly corner/boundary samples (u=0/m or v=0/n) since CoupleCrossSeamG1 never moves them
                if ((iu == 0 || iu == su) && (iv == 0 || iv == sv)) continue;
                // Only interior or 1st-ring strip samples depend on moved poles
                if (iu == 0 || iu == su || iv == 0 || iv == sv) continue;

                double v = (double)n * iv / sv;
                var origPt = Eval2DPoleGrid(origPoles, m, n, u, v, flatU, flatV);
                var candPt = Eval2DPoleGrid(candPoles, m, n, u, v, flatU, flatV);
                if ((candPt - origPt).Length < moveEps) continue;

                var origHit = oppIdx.ClosestPointDetailed(origPt);
                if (origHit.TriangleIndex < 0) continue;
                double origSigned = -Vec3.Dot(origPt - origHit.Point, origHit.Normal);

                for (int step = 1; step <= 2; step++)
                {
                    var testPt = step == 1 ? (origPt + candPt) * 0.5 : candPt;
                    var hit = oppIdx.ClosestPointDetailed(testPt);
                    if (hit.TriangleIndex < 0) continue;

                    if (hit.Dist < minClear && hit.Dist < origHit.Dist - distEps)
                        return true;

                    if (origSigned > 0.05 * scaleFactor)
                    {
                        double testSigned = -Vec3.Dot(testPt - hit.Point, hit.Normal);
                        double origPlaneSigned = -Vec3.Dot(testPt - origHit.Point, origHit.Normal);
                        double floor = Math.Min(minClear, Math.Max(0.12 * scaleFactor, origSigned * 0.80));
                        if (testSigned < floor || origPlaneSigned < Math.Min(minClear * 0.5, Math.Max(0.10 * scaleFactor, origSigned * 0.70)))
                            return true;
                    }
                }
            }
        }
        return false;
    }

    private static bool PoleGridHasNormalFold(Vec3[,] poles, int m, int n, Dictionary<int, double[]> flatKnotCache)
    {
        int nu = m + 3, nv = n + 3;
        var flatU = GetUniformFlatKnots(m, flatKnotCache);
        var flatV = GetUniformFlatKnots(n, flatKnotCache);
        int su = Math.Min(m * 2, 32);
        int sv = Math.Min(n * 2, 32);
        var nrms = new Vec3[su + 1, sv + 1];

        for (int iu = 0; iu <= su; iu++)
        {
            double u = (double)m * iu / su;
            int spU = SubdToNurbsBuilder.FindSpan(nu, 3, u, flatU);
            BasisFunsAndDeriv1(spU, u, flatU, out var bU, out var dU);
            for (int iv = 0; iv <= sv; iv++)
            {
                double v = (double)n * iv / sv;
                int spV = SubdToNurbsBuilder.FindSpan(nv, 3, v, flatV);
                BasisFunsAndDeriv1(spV, v, flatV, out var bV, out var dV);

                var duVec = Vec3.Zero;
                var dvVec = Vec3.Zero;
                for (int a = 0; a <= 3; a++)
                {
                    int r = spU - 3 + a;
                    for (int b = 0; b <= 3; b++)
                    {
                        int c = spV - 3 + b;
                        var p = poles[r, c];
                        duVec += p * (dU[a] * bV[b]);
                        dvVec += p * (bU[a] * dV[b]);
                    }
                }
                var cr = Vec3.Cross(duVec, dvVec);
                double mag = cr.Length;
                nrms[iu, iv] = mag > 1e-12 ? cr / mag : Vec3.Zero;
            }
        }

        for (int iu = 0; iu <= su; iu++)
        for (int iv = 0; iv <= sv; iv++)
        {
            if (iu < su && Vec3.Dot(nrms[iu, iv], nrms[iu + 1, iv]) < 0.0) return true;
            if (iv < sv && Vec3.Dot(nrms[iu, iv], nrms[iu, iv + 1]) < 0.0) return true;
        }
        return false;
    }

    // --- Patch side geometry & indexing helpers ---

    private static PackedPatch SubPatch(PackedPatch p, int u0, int m, int v0, int n)
    {
        var cells = new (int, int)[m, n];
        for (int iu = 0; iu < m; iu++)
        for (int iv = 0; iv < n; iv++)
            cells[iu, iv] = p.Cells[u0 + iu, v0 + iv];
        return new PackedPatch { Id = 0, M = m, N = n, Cells = cells };
    }

    private static (int Quad, int LocalEdge) GetSideEdge(PackedPatch patch, int side, int k) => side switch
    {
        0 => (patch.Cells[k, 0].Quad, patch.Cells[k, 0].Rot & 3),
        1 => (patch.Cells[patch.M - 1, k].Quad, (patch.Cells[patch.M - 1, k].Rot + 1) & 3),
        2 => (patch.Cells[k, patch.N - 1].Quad, (patch.Cells[k, patch.N - 1].Rot + 2) & 3),
        _ => (patch.Cells[0, k].Quad, (patch.Cells[0, k].Rot + 3) & 3),
    };

    private static (int StartVertex, int EndVertex) GetSideSegmentVertices(QuadMesh qm, PackedPatch patch, int side, int k)
    {
        var (qi, edge) = GetSideEdge(patch, side, k);
        var q = qm.Quads[qi];
        return (side == 0 || side == 1)
            ? (q[edge], q[(edge + 1) & 3])
            : (q[(edge + 1) & 3], q[edge]);
    }

    private static double OutwardSideNormalSign(int side, bool reversed)
    {
        // With T along increasing side parameter and V pointing into patch:
        // Side 0 (Bottom, v=0, T=+dS/du, V=+dS/dv): T x V = +N (+1)
        // Side 1 (Right,  u=M, T=+dS/dv, V=-dS/du): T x V = (-V) x T -> dS/du x dS/dv = +T x V (+1)
        // Side 2 (Top,    v=N, T=+dS/du, V=-dS/dv): T x V = -N (-1)
        // Side 3 (Left,   u=0, T=+dS/dv, V=+dS/du): T x V = -N (-1)
        double baseSign = (side == 0 || side == 1) ? 1.0 : -1.0;
        return reversed ? -baseSign : baseSign;
    }

    private static Vec3[] ReadSidePoles(Vec3[,] poles, int nu, int nv, int side, bool reversed)
    {
        int len = (side == 0 || side == 2) ? nu : nv;
        var res = new Vec3[len];
        for (int i = 0; i < len; i++)
        {
            int idx = reversed ? len - 1 - i : i;
            res[i] = side switch
            {
                0 => poles[idx, 0],
                1 => poles[nu - 1, idx],
                2 => poles[idx, nv - 1],
                _ => poles[0, idx],
            };
        }
        return res;
    }

    private static void WriteSidePoles(Vec3[,] poles, int nu, int nv, int side, Vec3[] values)
    {
        for (int i = 0; i < values.Length; i++)
        {
            switch (side)
            {
                case 0: poles[i, 0] = values[i]; break;
                case 1: poles[nu - 1, i] = values[i]; break;
                case 2: poles[i, nv - 1] = values[i]; break;
                default: poles[0, i] = values[i]; break;
            }
        }
    }

    private static Vec3[] ReadFirstInteriorRow(Vec3[,] poles, int nu, int nv, int side, bool reversed)
    {
        int len = (side == 0 || side == 2) ? nu : nv;
        var res = new Vec3[len];
        for (int i = 0; i < len; i++)
        {
            var (r, c) = MapFirstInteriorIndex(nu, nv, side, reversed, i);
            res[i] = poles[r, c];
        }
        return res;
    }

    private static (int R, int C) MapFirstInteriorIndex(int nu, int nv, int side, bool reversed, int i)
    {
        int len = (side == 0 || side == 2) ? nu : nv;
        int idx = reversed ? len - 1 - i : i;
        return side switch
        {
            0 => (idx, 1),
            1 => (nu - 2, idx),
            2 => (idx, nv - 2),
            _ => (1, idx),
        };
    }

    private static Vec3[] ReadSecondInteriorRow(Vec3[,] poles, int nu, int nv, int side, bool reversed)
    {
        int len = (side == 0 || side == 2) ? nu : nv;
        var res = new Vec3[len];
        for (int i = 0; i < len; i++)
        {
            var (r, c) = MapSecondInteriorIndex(nu, nv, side, reversed, i);
            res[i] = poles[r, c];
        }
        return res;
    }

    private static (int R, int C) MapSecondInteriorIndex(int nu, int nv, int side, bool reversed, int i)
    {
        int len = (side == 0 || side == 2) ? nu : nv;
        int idx = reversed ? len - 1 - i : i;
        return side switch
        {
            0 => (idx, 2),
            1 => (nu - 3, idx),
            2 => (idx, nv - 3),
            _ => (2, idx),
        };
    }

    private static double[] GetSideFlatKnots(double[] flatU, double[] flatV, int side, bool reversed, int span)
    {
        var src = (side == 0 || side == 2) ? flatU : flatV;
        if (!reversed) return src;
        int len = src.Length;
        var rev = new double[len];
        for (int i = 0; i < len; i++)
            rev[i] = span - src[len - 1 - i];
        return rev;
    }

    private static void GetCrossBoundaryKnotSpacings(double[] flatU, double[] flatV, int side, out double h1, out double h2)
    {
        var cross = (side == 0 || side == 2) ? flatV : flatU;
        int np = cross.Length - 4;
        if (side == 0 || side == 3)
        {
            h1 = cross[4] - cross[3];
            h2 = cross[5] - cross[3];
        }
        else
        {
            h1 = cross[np] - cross[np - 1];
            h2 = cross[np] - cross[np - 2];
        }
    }

    private static Vec3 EvalCrossDerivScaled(Vec3[] bPoles, Vec3[] rPoles, int np, double u, double[] flatKnots, double scale)
    {
        int sp = SubdToNurbsBuilder.FindSpan(np, 3, u, flatKnots);
        var N = SubdToNurbsBuilder.BasisFuns(sp, u, 3, flatKnots);
        var v = Vec3.Zero;
        for (int a = 0; a <= 3; a++)
        {
            int c = sp - 3 + a;
            v += (rPoles[c] - bPoles[c]) * (scale * N[a]);
        }
        return v;
    }

    private static Vec3 EvalSecondCrossDeriv(
        Vec3[] bPoles, Vec3[] r1Poles, Vec3[] r2Poles, int np, double u, double[] flatKnots,
        double c2, double c12)
    {
        int sp = SubdToNurbsBuilder.FindSpan(np, 3, u, flatKnots);
        var N = SubdToNurbsBuilder.BasisFuns(sp, u, 3, flatKnots);
        var v = Vec3.Zero;
        for (int a = 0; a <= 3; a++)
        {
            int c = sp - 3 + a;
            var d2 = (r2Poles[c] - r1Poles[c]) * c2 - (r1Poles[c] - bPoles[c]) * c12;
            v += d2 * N[a];
        }
        return v;
    }

    private static void Eval1DAllDerivs(
        Vec3[] poles, int np, double u, double[] flatKnots,
        out Vec3 val, out Vec3 d1, out Vec3 d2)
    {
        int sp = SubdToNurbsBuilder.FindSpan(np, 3, u, flatKnots);
        BasisFunsAndDeriv2(sp, u, flatKnots, out var n3, out var dN3, out var d2N3);
        val = Vec3.Zero;
        d1 = Vec3.Zero;
        d2 = Vec3.Zero;
        for (int a = 0; a <= 3; a++)
        {
            var pt = poles[sp - 3 + a];
            val += pt * n3[a];
            d1 += pt * dN3[a];
            d2 += pt * d2N3[a];
        }
    }

    private static void BasisFunsAndDeriv2(
        int span, double u, double[] U,
        out double[] n3, out double[] dN3, out double[] d2N3)
    {
        n3 = SubdToNurbsBuilder.BasisFuns(span, u, 3, U);
        var n2 = SubdToNurbsBuilder.BasisFuns(span, u, 2, U);
        var n1 = SubdToNurbsBuilder.BasisFuns(span, u, 1, U);

        dN3 = new double[4];
        for (int a = 0; a <= 3; a++)
        {
            int i = span - 3 + a;
            double val = 0.0;
            if (a > 0)
            {
                double denom = U[i + 3] - U[i];
                if (denom > 1e-15) val += (3.0 / denom) * n2[a - 1];
            }
            if (a < 3)
            {
                double denom = U[i + 4] - U[i + 1];
                if (denom > 1e-15) val -= (3.0 / denom) * n2[a];
            }
            dN3[a] = val;
        }

        Span<double> dN2 = stackalloc double[3];
        for (int b = 0; b <= 2; b++)
        {
            int j = span - 2 + b;
            double val = 0.0;
            if (b > 0)
            {
                double denom = U[j + 2] - U[j];
                if (denom > 1e-15) val += (2.0 / denom) * n1[b - 1];
            }
            if (b < 2)
            {
                double denom = U[j + 3] - U[j + 1];
                if (denom > 1e-15) val -= (2.0 / denom) * n1[b];
            }
            dN2[b] = val;
        }

        d2N3 = new double[4];
        for (int a = 0; a <= 3; a++)
        {
            int i = span - 3 + a;
            double val = 0.0;
            if (a > 0)
            {
                double denom = U[i + 3] - U[i];
                if (denom > 1e-15) val += (3.0 / denom) * dN2[a - 1];
            }
            if (a < 3)
            {
                double denom = U[i + 4] - U[i + 1];
                if (denom > 1e-15) val -= (3.0 / denom) * dN2[a];
            }
            d2N3[a] = val;
        }
    }

    private static bool IsCanonicalDirection(int[] verts)
    {
        int n = verts.Length;
        for (int i = 0; i < n / 2; i++)
        {
            int a = verts[i], b = verts[n - 1 - i];
            if (a != b) return a < b;
        }
        return true;
    }

    private static T[] ReverseArray<T>(T[] arr)
    {
        var copy = new T[arr.Length];
        for (int i = 0; i < arr.Length; i++) copy[i] = arr[arr.Length - 1 - i];
        return copy;
    }

    private static Vec3[][] ReverseBezierChain(Vec3[][] segs)
    {
        var rev = new Vec3[segs.Length][];
        for (int i = 0; i < segs.Length; i++)
        {
            var s = segs[segs.Length - 1 - i];
            rev[i] = [s[3], s[2], s[1], s[0]];
        }
        return rev;
    }

    // --- B-spline & linear algebra helpers ---

    private static double[] GetUniformFlatKnots(int span, Dictionary<int, double[]> cache)
    {
        if (cache.TryGetValue(span, out var existing)) return existing;
        var flat = new double[span + 7];
        for (int i = 0; i < 4; i++) flat[i] = 0.0;
        for (int i = 1; i < span; i++) flat[3 + i] = i;
        for (int i = 0; i < 4; i++) flat[span + 3 + i] = span;
        cache[span] = flat;
        return flat;
    }

    private static double[] GrevilleAbscissae(int span, double[] flatKnots)
    {
        int np = span + 3;
        var g = new double[np];
        for (int i = 0; i < np; i++)
            g[i] = (flatKnots[i + 1] + flatKnots[i + 2] + flatKnots[i + 3]) / 3.0;
        return g;
    }

    private static Vec3 EvalBezier1D(Vec3[] b, double t)
    {
        double mt = 1.0 - t;
        return b[0] * (mt * mt * mt)
             + b[1] * (3.0 * t * mt * mt)
             + b[2] * (3.0 * t * t * mt)
             + b[3] * (t * t * t);
    }

    private static Vec3 Eval1D(Vec3[] poles, int np, double u, double[] flatKnots)
    {
        int sp = SubdToNurbsBuilder.FindSpan(np, 3, u, flatKnots);
        var N = SubdToNurbsBuilder.BasisFuns(sp, u, 3, flatKnots);
        var p = Vec3.Zero;
        for (int a = 0; a <= 3; a++) p += poles[sp - 3 + a] * N[a];
        return p;
    }

    private static Vec3 Eval1DDeriv(Vec3[] poles, int np, double u, double[] flatKnots)
    {
        int sp = SubdToNurbsBuilder.FindSpan(np, 3, u, flatKnots);
        BasisFunsAndDeriv1(sp, u, flatKnots, out _, out var dN);
        var d = Vec3.Zero;
        for (int a = 0; a <= 3; a++) d += poles[sp - 3 + a] * dN[a];
        return d;
    }

    private static Vec3 EvalCrossDeriv(Vec3[] bPoles, Vec3[] rPoles, int np, double u, double[] flatKnots)
    {
        int sp = SubdToNurbsBuilder.FindSpan(np, 3, u, flatKnots);
        var N = SubdToNurbsBuilder.BasisFuns(sp, u, 3, flatKnots);
        var v = Vec3.Zero;
        for (int a = 0; a <= 3; a++)
        {
            int c = sp - 3 + a;
            v += (rPoles[c] - bPoles[c]) * (3.0 * N[a]);
        }
        return v;
    }

    private static void BasisFunsAndDeriv1(int span, double u, double[] U, out double[] n3, out double[] dN3)
    {
        n3 = SubdToNurbsBuilder.BasisFuns(span, u, 3, U);
        var n2 = SubdToNurbsBuilder.BasisFuns(span, u, 2, U);
        dN3 = new double[4];
        for (int a = 0; a <= 3; a++)
        {
            int i = span - 3 + a;
            double val = 0.0;
            if (a > 0)
            {
                double denom = U[i + 3] - U[i];
                if (denom > 1e-15) val += (3.0 / denom) * n2[a - 1];
            }
            if (a < 3)
            {
                double denom = U[i + 4] - U[i + 1];
                if (denom > 1e-15) val -= (3.0 / denom) * n2[a];
            }
            dN3[a] = val;
        }
    }

    private static double[,] InvertMatrix(double[,] m)
    {
        int n = m.GetLength(0);
        var aug = new double[n, 2 * n];
        for (int r = 0; r < n; r++)
        {
            for (int c = 0; c < n; c++) aug[r, c] = m[r, c];
            aug[r, n + r] = 1.0;
        }

        for (int col = 0; col < n; col++)
        {
            int pivot = col;
            double maxAbs = Math.Abs(aug[col, col]);
            for (int r = col + 1; r < n; r++)
            {
                double v = Math.Abs(aug[r, col]);
                if (v > maxAbs) { maxAbs = v; pivot = r; }
            }
            if (maxAbs < 1e-15)
                throw new InvalidOperationException("Singular B-spline Gram matrix.");

            if (pivot != col)
            {
                for (int c = 0; c < 2 * n; c++)
                    (aug[col, c], aug[pivot, c]) = (aug[pivot, c], aug[col, c]);
            }

            double invDiag = 1.0 / aug[col, col];
            for (int c = col; c < 2 * n; c++) aug[col, c] *= invDiag;

            for (int r = 0; r < n; r++)
            {
                if (r == col) continue;
                double f = aug[r, col];
                if (f == 0) continue;
                for (int c = col; c < 2 * n; c++) aug[r, c] -= f * aug[col, c];
            }
        }

        var inv = new double[n, n];
        for (int r = 0; r < n; r++)
        for (int c = 0; c < n; c++)
            inv[r, c] = aug[r, n + c];
        return inv;
    }

    private static bool SolveLinearSystem(double[,] m, double[] b, out double[] x)
    {
        int n = b.Length;
        var a = (double[,])m.Clone();
        x = (double[])b.Clone();

        for (int col = 0; col < n; col++)
        {
            int pivot = col;
            double maxAbs = Math.Abs(a[col, col]);
            for (int r = col + 1; r < n; r++)
            {
                double v = Math.Abs(a[r, col]);
                if (v > maxAbs) { maxAbs = v; pivot = r; }
            }
            if (maxAbs < 1e-14) return false;

            if (pivot != col)
            {
                for (int c = col; c < n; c++) (a[col, c], a[pivot, c]) = (a[pivot, c], a[col, c]);
                (x[col], x[pivot]) = (x[pivot], x[col]);
            }

            double diag = a[col, col];
            for (int r = col + 1; r < n; r++)
            {
                double f = a[r, col] / diag;
                if (f == 0) continue;
                for (int c = col; c < n; c++) a[r, c] -= f * a[col, c];
                x[r] -= f * x[col];
            }
        }

        for (int r = n - 1; r >= 0; r--)
        {
            double s = x[r];
            for (int c = r + 1; c < n; c++) s -= a[r, c] * x[c];
            x[r] = s / a[r, r];
        }
        return true;
    }

    private static bool SolveLinearSystemMultiRhs(
        double[,] m, double[] bx, double[] by, double[] bz,
        out double[] xx, out double[] xy, out double[] xz,
        CancellationToken cancellationToken = default)
    {
        int n = bx.Length;
        var a = (double[,])m.Clone();
        xx = (double[])bx.Clone();
        xy = (double[])by.Clone();
        xz = (double[])bz.Clone();

        for (int col = 0; col < n; col++)
        {
            if ((col & 15) == 0) cancellationToken.ThrowIfCancellationRequested();
            int pivot = col;
            double maxAbs = Math.Abs(a[col, col]);
            for (int r = col + 1; r < n; r++)
            {
                double v = Math.Abs(a[r, col]);
                if (v > maxAbs) { maxAbs = v; pivot = r; }
            }
            if (maxAbs < 1e-14) return false;

            if (pivot != col)
            {
                for (int c = col; c < n; c++) (a[col, c], a[pivot, c]) = (a[pivot, c], a[col, c]);
                (xx[col], xx[pivot]) = (xx[pivot], xx[col]);
                (xy[col], xy[pivot]) = (xy[pivot], xy[col]);
                (xz[col], xz[pivot]) = (xz[pivot], xz[col]);
            }

            double diag = a[col, col];
            for (int r = col + 1; r < n; r++)
            {
                double f = a[r, col] / diag;
                if (f == 0) continue;
                for (int c = col; c < n; c++) a[r, c] -= f * a[col, c];
                xx[r] -= f * xx[col];
                xy[r] -= f * xy[col];
                xz[r] -= f * xz[col];
            }
        }

        for (int r = n - 1; r >= 0; r--)
        {
            double sx = xx[r], sy = xy[r], sz = xz[r];
            for (int c = r + 1; c < n; c++)
            {
                double v = a[r, c];
                sx -= v * xx[c];
                sy -= v * xy[c];
                sz -= v * xz[c];
            }
            double inv = 1.0 / a[r, r];
            xx[r] = sx * inv;
            xy[r] = sy * inv;
            xz[r] = sz * inv;
        }
        return true;
    }

    private static bool SolveSpdOrLinearMultiRhs(
        double[,] m, double[] bx, double[] by, double[] bz,
        out double[] xx, out double[] xy, out double[] xz,
        CancellationToken cancellationToken = default)
    {
        int n = bx.Length;
        // Fast Cholesky factorization for symmetric positive-definite thin-plate normal equations
        var L = new double[n, n];
        bool spdOk = true;
        for (int i = 0; i < n && spdOk; i++)
        {
            if ((i & 15) == 0) cancellationToken.ThrowIfCancellationRequested();
            for (int j = 0; j <= i; j++)
            {
                double sum = m[i, j];
                for (int k = 0; k < j; k++) sum -= L[i, k] * L[j, k];
                if (i == j)
                {
                    if (sum <= 1e-14) { spdOk = false; break; }
                    L[i, j] = Math.Sqrt(sum);
                }
                else
                {
                    L[i, j] = sum / L[j, j];
                }
            }
        }

        if (!spdOk)
            return SolveLinearSystemMultiRhs(m, bx, by, bz, out xx, out xy, out xz, cancellationToken);

        xx = new double[n];
        xy = new double[n];
        xz = new double[n];

        // Forward substitution L * y = b
        for (int i = 0; i < n; i++)
        {
            double sx = bx[i], sy = by[i], sz = bz[i];
            for (int k = 0; k < i; k++)
            {
                double lik = L[i, k];
                sx -= lik * xx[k];
                sy -= lik * xy[k];
                sz -= lik * xz[k];
            }
            double inv = 1.0 / L[i, i];
            xx[i] = sx * inv;
            xy[i] = sy * inv;
            xz[i] = sz * inv;
        }

        // Back substitution L^T * x = y
        for (int i = n - 1; i >= 0; i--)
        {
            double sx = xx[i], sy = xy[i], sz = xz[i];
            for (int k = i + 1; k < n; k++)
            {
                double lki = L[k, i];
                sx -= lki * xx[k];
                sy -= lki * xy[k];
                sz -= lki * xz[k];
            }
            double inv = 1.0 / L[i, i];
            xx[i] = sx * inv;
            xy[i] = sy * inv;
            xz[i] = sz * inv;
        }

        return true;
    }
}
