using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Seg;

public sealed record FastRansacOptions(
    double Tolerance,
    double NormalAngleToleranceDeg = 20.0,
    int MinRegionTriangles = 16,
    double MinAreaShare = 0.004,
    int MaxRounds = 64,
    int SeedsPerRound = 160,
    double OutlierSigmaMultiplier = 2.5,
    bool EnableCone = true,
    bool EnableSphere = true,
    bool EnableTorus = true,
    ulong Seed = 0x4641535452414E53UL);

/// <summary>
/// Schnabel-style localized spatial-grid-accelerated normal-guided RANSAC primitive segmenter.
/// Designed for noisy/fragmented 3D scans where dihedral region growing fragments or fails:
/// combines normal-guided minimal/local hypotheses (planes, external cylindrical bosses and
/// internal cylindrical bores, cones, spheres, tori), dual distance + sign-consistent normal
/// scoring over <see cref="CentroidGrid"/>, iterative <c>k·sigma</c> outlier clipping with
/// connectivity verification, and final surface merging + global constraint alignment.
/// Completely deterministic via fixed-seed xorshift64*.
/// </summary>
public static class FastRansacSegmenter
{
    public static List<ClassifiedRegion> Classify(
        MeshData mesh,
        FastRansacOptions options,
        Vec3[]? smoothedNormals = null,
        IReadOnlyList<ClassifiedRegion>? seedAnalyticRegions = null,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        ArgumentNullException.ThrowIfNull(options);
        cancellationToken.ThrowIfCancellationRequested();

        if (mesh.TriangleCount == 0) return new List<ClassifiedRegion>();

        var runner = new Runner(mesh, options, smoothedNormals, seedAnalyticRegions, cancellationToken);
        return runner.Execute();
    }

    private sealed class Runner
    {
        private const int GridDivisions = 48;
        private const int LocalMinTriangles = 48;
        private const int LocalMaxRing = 4;
        private const int LocalBlockCap = 240;
        private const int CoherentPatchCap = 96;
        private const int MaxCylinderPartners = 16;
        private const int MaxSpherePartners = 12;

        private readonly MeshData _mesh;
        private readonly FastRansacOptions _o;
        private readonly CancellationToken _ct;
        private readonly MeshTopology _topo;
        private readonly CentroidGrid _grid;

        private readonly Vec3[] _centroids;
        private readonly Vec3[] _normals;
        private readonly double[] _areas;
        private readonly double _diag;
        private readonly double _tol;
        private readonly double _normalTolRad;
        private readonly double _cosNormalTol;
        private readonly double _sinNormalTol;
        private readonly double _minArea;
        private readonly int _minTris;
        private readonly double _sigmaMult;

        private readonly bool[] _assigned;
        private readonly bool[] _suppressedSeed;
        private readonly int[] _cellOfTri;
        private readonly int[] _cellUnassigned;
        private readonly List<ClassifiedRegion> _regions = new();

        // Reusable scratch buffers for zero-allocation BFS and stamps.
        private readonly bool[] _inSet;
        private readonly bool[] _seen;
        private readonly int[] _stack;
        private readonly int[] _stamp;
        private int _stampEpoch;
        private ulong _rngState;

        public Runner(
            MeshData mesh,
            FastRansacOptions options,
            Vec3[]? smoothedNormals,
            IReadOnlyList<ClassifiedRegion>? seedAnalyticRegions,
            CancellationToken ct)
        {
            _mesh = mesh;
            _o = options;
            _ct = ct;

            int n = mesh.TriangleCount;
            _diag = double.IsFinite(mesh.Diagonal) && mesh.Diagonal > 0.0 ? mesh.Diagonal : 1.0;
            _tol = double.IsFinite(options.Tolerance) && options.Tolerance > 0.0
                ? options.Tolerance
                : Math.Clamp(2e-4 * _diag, 1e-7, 0.5);

            double normalDeg = double.IsFinite(options.NormalAngleToleranceDeg)
                ? Math.Clamp(options.NormalAngleToleranceDeg, 2.0, 65.0)
                : 20.0;
            _normalTolRad = normalDeg * Math.PI / 180.0;
            _cosNormalTol = Math.Cos(_normalTolRad);
            _sinNormalTol = Math.Sin(_normalTolRad);

            _minTris = Math.Max(4, options.MinRegionTriangles);
            _sigmaMult = double.IsFinite(options.OutlierSigmaMultiplier) && options.OutlierSigmaMultiplier > 0.0
                ? options.OutlierSigmaMultiplier
                : 2.5;

            _centroids = new Vec3[n];
            _normals = new Vec3[n];
            _areas = new double[n];

            bool useSmoothed = smoothedNormals is not null && smoothedNormals.Length == n;
            double totalArea = 0.0;
            for (int t = 0; t < n; t++)
            {
                _centroids[t] = mesh.Centroid(t);
                double a = mesh.Area(t);
                _areas[t] = double.IsFinite(a) && a > 0.0 ? a : 0.0;
                totalArea += _areas[t];

                Vec3 nrm = useSmoothed ? smoothedNormals![t] : mesh.Normal(t);
                if (!nrm.IsFinite || nrm.Length < 0.5) nrm = mesh.Normal(t);
                nrm = nrm.Normalized();
                _normals[t] = nrm.IsFinite ? nrm : Vec3.Zero;
            }

            double share = double.IsFinite(options.MinAreaShare) && options.MinAreaShare > 0.0
                ? options.MinAreaShare
                : 0.0;
            _minArea = share * totalArea;

            _topo = MeshTopology.Build(mesh);
            _grid = new CentroidGrid(mesh, GridDivisions);
            _assigned = new bool[n];
            _suppressedSeed = new bool[n];
            _cellOfTri = new int[n];
            _cellUnassigned = new int[_grid.CellCount];

            for (int t = 0; t < n; t++)
            {
                if (!_centroids[t].IsFinite)
                {
                    _cellOfTri[t] = -1;
                    continue;
                }
                int cid = _grid.CellOf(_centroids[t]);
                _cellOfTri[t] = cid;
                _cellUnassigned[cid]++;
            }

            _inSet = new bool[n];
            _seen = new bool[n];
            _stack = new int[n];
            _stamp = new int[n];
            _rngState = options.Seed == 0 ? 0x4641535452414E53UL : options.Seed;

            LockSeedAnalyticRegions(seedAnalyticRegions);
        }

        public List<ClassifiedRegion> Execute()
        {
            int maxRounds = Math.Max(0, _o.MaxRounds);
            int seedsPerRound = Math.Max(1, _o.SeedsPerRound);
            int consecutiveStalls = 0;
            const int maxStalls = 3;

            var unassigned = new List<int>(_mesh.TriangleCount);
            var roundSeeds = new List<int>(seedsPerRound);

            for (int round = 0; round < maxRounds; round++)
            {
                _ct.ThrowIfCancellationRequested();

                unassigned.Clear();
                double remainingArea = 0.0;
                for (int t = 0; t < _assigned.Length; t++)
                {
                    if (_assigned[t] || !_centroids[t].IsFinite) continue;
                    remainingArea += _areas[t];
                    if (!_suppressedSeed[t]) unassigned.Add(t);
                }

                if (unassigned.Count < _minTris || remainingArea < _minArea)
                    break;

                SelectRoundSeeds(unassigned, seedsPerRound, roundSeeds);

                Candidate? best = null;
                for (int i = 0; i < roundSeeds.Count; i++)
                {
                    if ((i & 0x1F) == 0) _ct.ThrowIfCancellationRequested();
                    int seed = roundSeeds[i];
                    if (_assigned[seed] || _suppressedSeed[seed]) continue;

                    var cand = EvaluateSeed(seed, i);
                    if (cand is not null && (best is null || BetterCandidate(cand, best)))
                        best = cand;
                }

                if (best is null)
                {
                    consecutiveStalls++;
                    if (consecutiveStalls >= maxStalls) break;
                    continue;
                }

                int acceptedTris = AcceptCandidate(best);
                if (acceptedTris > 0)
                {
                    consecutiveStalls = 0;
                }
                else
                {
                    // Suppress the failing seed (and any tiny isolated crumb it belongs to) so the
                    // next round explores other unassigned geometry instead of repeating.
                    _suppressedSeed[best.Seed] = true;
                    consecutiveStalls++;
                    if (consecutiveStalls >= maxStalls) break;
                }
            }

            // Remaining unassigned triangles stay as one faceted region before final split.
            var leftover = new List<int>();
            for (int t = 0; t < _assigned.Length; t++)
                if (!_assigned[t]) leftover.Add(t);

            if (leftover.Count > 0)
            {
                var arr = leftover.ToArray();
                _regions.Add(new ClassifiedRegion(
                    arr,
                    new FacetedPrimitive { Triangles = arr.Length, SourceTriangles = arr.Length },
                    PrimitiveClassifier.AverageNormal(_mesh, arr),
                    ComputeArea(arr)));
            }

            var merged = PrimitiveClassifier.MergeSameSurface(_mesh, _regions, _tol);
            var split = PrimitiveClassifier.SplitByConnectivity(_mesh, _topo, merged, _tol);
            var (aligned, _) = GlobalConstraintAligner.Align(_mesh, split, _tol);
            return aligned;
        }

        private void LockSeedAnalyticRegions(IReadOnlyList<ClassifiedRegion>? seeds)
        {
            if (seeds is null || seeds.Count == 0) return;

            int n = _mesh.TriangleCount;
            foreach (var region in seeds)
            {
                if (region is null || region.Primitive is FacetedPrimitive || region.Triangles.Length == 0)
                    continue;

                var kept = new List<int>(region.Triangles.Length);
                for (int i = 0; i < region.Triangles.Length; i++)
                {
                    int t = region.Triangles[i];
                    if ((uint)t >= (uint)n || _assigned[t]) continue;
                    _assigned[t] = true;
                    if (_cellOfTri[t] >= 0) _cellUnassigned[_cellOfTri[t]]--;
                    kept.Add(t);
                }

                if (kept.Count == 0) continue;
                var arr = kept.Count == region.Triangles.Length ? region.Triangles : kept.ToArray();
                _regions.Add(region with
                {
                    Triangles = arr,
                    Primitive = region.Primitive with { SourceTriangles = arr.Length },
                    AverageNormal = PrimitiveClassifier.AverageNormal(_mesh, arr),
                    Area = ComputeArea(arr)
                });
            }
        }

        // =====================================================================
        // Deterministic Seed Sampling (xorshift64*)
        // =====================================================================

        private ulong NextU64()
        {
            ulong s = _rngState;
            s ^= s >> 12;
            s ^= s << 25;
            s ^= s >> 27;
            _rngState = s;
            return s * 2685821657736338717UL;
        }

        private void SelectRoundSeeds(List<int> pool, int count, List<int> into)
        {
            into.Clear();
            if (pool.Count <= count)
            {
                into.AddRange(pool);
                return;
            }

            // Deterministic partial Fisher-Yates on a local copy of indices.
            var copy = pool.ToArray();
            for (int i = 0; i < count; i++)
            {
                int j = i + (int)(NextU64() % (ulong)(copy.Length - i));
                (copy[i], copy[j]) = (copy[j], copy[i]);
                into.Add(copy[i]);
            }
        }

        // =====================================================================
        // Local Hypothesis Generation + Two-Stage Scoring
        // =====================================================================

        private sealed class Candidate
        {
            public required Primitive Model { get; init; }
            public required int Sign { get; init; }
            public required int Seed { get; init; }
            public double ScoreArea { get; set; }
            public double ScoreRms { get; set; }
            public int ScoreCount { get; set; }
            public int[] Inliers { get; set; } = Array.Empty<int>();
        }

        private Candidate? EvaluateSeed(int seed, int seedSlot)
        {
            var n0 = _normals[seed];
            if (n0.Length < 0.5) return null;

            var patch = CollectCoherentPatch(seed, CoherentPatchCap, Math.Max(_normalTolRad * 1.25, 25.0 * Math.PI / 180.0));
            var block = CollectLocalUnassignedBlock(seed);
            var local = MergeUniqueSorted(patch, block, LocalBlockCap + CoherentPatchCap);
            if (local.Count < 6) return null;

            int minLocalHits = Math.Max(6, Math.Min(_minTris / 2, 10));

            Candidate? best = null;

            void ScoreAndTake(Primitive? model, int sign)
            {
                if (model is null) return;
                var scored = ScoreGlobally(model, sign, seed);
                if (scored is null) return;
                if (best is null || BetterCandidate(scored, best))
                    best = scored;
            }

            // 1) PLANE hypothesis (1-seed normal-guided local PCA).
            var plane = BuildPlaneHypothesis(seed, local, minLocalHits);
            if (plane is not null)
                ScoreAndTake(plane, sign: 1);

            // 2) CYLINDER hypothesis (coherent-patch null eigen + Schnabel 2-point+normal pairs).
            var (bestCyl, cylSign) = BuildCylinderHypothesis(seed, patch, local, minLocalHits);
            if (bestCyl is not null)
                ScoreAndTake(bestCyl, cylSign);

            // 3) SPHERE hypothesis (2-point+normal closest-point axis intersection + PlausibleSphere).
            if (_o.EnableSphere)
            {
                var (bestSphere, sphSign) = BuildSphereHypothesis(seed, patch, local, minLocalHits);
                if (bestSphere is not null)
                    ScoreAndTake(bestSphere, sphSign);
            }

            // 4) CONE hypothesis (only when coherent patch centered normals are cone-like).
            if (_o.EnableCone && patch.Count >= 10 && HasConeLikeNormals(patch))
            {
                var (bestCone, coneSign) = BuildConeHypothesis(patch, minLocalHits);
                if (bestCone is not null)
                    ScoreAndTake(bestCone, coneSign);
            }

            // 5) TORUS hypothesis (1-in-4 strided seeds with 3D normal spread — still ~40 seeds/round
            //    for any real torus while avoiding redundant 7-DOF nonlinear solves on organic webs).
            if (_o.EnableTorus && (seedSlot & 3) == 0 && patch.Count >= 24 && Has3DNormalSpread(patch))
            {
                var (bestTorus, torSign) = BuildTorusHypothesis(seed, minLocalHits);
                if (bestTorus is not null)
                    ScoreAndTake(bestTorus, torSign);
            }

            return best;
        }

        // ---- Plane hypothesis ---------------------------------------------------------------

        private PlanePrimitive? BuildPlaneHypothesis(int seed, List<int> local, int minLocalHits)
        {
            var p0 = _centroids[seed];
            var n0 = _normals[seed];
            double localDistTol = 2.5 * _tol;

            var pts = new List<Vec3>(local.Count);
            var wts = new List<double>(local.Count);
            for (int i = 0; i < local.Count; i++)
            {
                int t = local[i];
                if (Vec3.Dot(_normals[t], n0) < _cosNormalTol) continue;
                if (Math.Abs(Vec3.Dot(_centroids[t] - p0, n0)) > localDistTol) continue;
                pts.Add(_centroids[t]);
                wts.Add(Math.Max(_areas[t], 1e-12));
            }

            if (pts.Count < minLocalHits) return null;
            if (!TryFitWeightedPlanePca(pts, wts, n0, out var point, out var normal)) return null;
            if (Vec3.Dot(normal, n0) < _cosNormalTol) return null;

            var plane = new PlanePrimitive { Point = point, Normal = normal };
            int hits = 0;
            for (int i = 0; i < local.Count; i++)
            {
                int t = local[i];
                if (Math.Abs(plane.DistanceTo(_centroids[t])) <= _tol &&
                    Vec3.Dot(_normals[t], normal) >= _cosNormalTol)
                    hits++;
            }

            return hits >= minLocalHits ? plane : null;
        }

        // ---- Cylinder hypothesis (Bosses & Bores) -------------------------------------------

        private (CylinderPrimitive? Model, int Sign) BuildCylinderHypothesis(
            int seed, List<int> patch, List<int> local, int minLocalHits)
        {
            var p1 = _centroids[seed];
            var n1 = _normals[seed];

            CylinderPrimitive? bestModel = null;
            int bestSign = 1;
            double bestLocalArea = 0.0;

            var triedAxes = new List<Vec3>(MaxCylinderPartners + 2);

            void TryEvaluateCylinder(CylinderPrimitive cand, int sign)
            {
                if (!double.IsFinite(cand.Radius) || cand.Radius < 2.0 * _tol || cand.Radius > 2.0 * _diag)
                    return;

                // Gather local inliers matching distance & sign-consistent radial normal.
                double collectTol = 2.5 * _tol;
                var inlierPts = new List<Vec3>(local.Count);
                var inlierNorms = new List<Vec3>(local.Count);
                for (int i = 0; i < local.Count; i++)
                {
                    int t = local[i];
                    var c = _centroids[t];
                    if (Math.Abs(cand.DistanceTo(c)) > collectTol) continue;
                    var rad = cand.NormalAt(c);
                    if (rad.Length < 0.5) continue;
                    if (Vec3.Dot(_normals[t], rad) * sign < _cosNormalTol) continue;
                    inlierPts.Add(c);
                    inlierNorms.Add(_normals[t]);
                }

                if (inlierPts.Count < minLocalHits) return;

                // Refine circle center & radius on this axis using centroid-shifted 2D LM circle fit.
                var meanPt = Vec3.Mean(inlierPts);
                if (!NonlinearFitters.TryCircleOnAxis(inlierPts, meanPt, cand.Axis, _diag,
                    out var anchor, out double r, out double rms))
                    return;
                if (!double.IsFinite(r) || r < 2.0 * _tol || r > 2.0 * _diag) return;

                var refined = new CylinderPrimitive
                {
                    PointOnAxis = anchor,
                    Axis = cand.Axis,
                    Radius = r
                };

                // Reject flat walls masquerading as huge-radius grazing cylinders.
                double arcSpan = CylinderAngularSpan(inlierPts, anchor, cand.Axis);
                if (arcSpan < 0.35 && IsEffectivelyFlat(inlierPts, rms)) return;

                // Score tightly on local set.
                double localArea = 0.0;
                int localHits = 0;
                for (int i = 0; i < local.Count; i++)
                {
                    int t = local[i];
                    var c = _centroids[t];
                    if (Math.Abs(refined.DistanceTo(c)) > _tol) continue;
                    var rad = refined.NormalAt(c);
                    if (rad.Length < 0.5) continue;
                    if (Vec3.Dot(_normals[t], rad) * sign < _cosNormalTol) continue;
                    localHits++;
                    localArea += _areas[t];
                }

                if (localHits < minLocalHits) return;
                if (localArea > bestLocalArea)
                {
                    bestLocalArea = localArea;
                    bestModel = refined;
                    bestSign = sign;
                }
            }

            // Source A: Coherent-patch normal null-space axis (averages out scan noise across the whole bore/boss!).
            if (patch.Count >= 8 && TryNormalNullAxis(patch, out var patchAxis))
            {
                triedAxes.Add(patchAxis);
                if (TryBuildCylinderFromAxis(patch, patchAxis, out var axisCyl, out int axisSign))
                    TryEvaluateCylinder(axisCyl, axisSign);
            }

            // Source B: Schnabel minimal 2-point+normal pairs from coherent patch + spatial block.
            var partners = CollectNonParallelPartners(seed, patch, local, minSinAngle: 0.15, MaxCylinderPartners);
            for (int k = 0; k < partners.Count; k++)
            {
                int t2 = partners[k];
                var p2 = _centroids[t2];
                var n2 = _normals[t2];

                var rawAxis = Vec3.Cross(n1, n2);
                double crossLen = rawAxis.Length;
                if (crossLen < 0.15) continue;
                var axis = rawAxis / crossLen;

                bool duplicateAxis = false;
                for (int a = 0; a < triedAxes.Count; a++)
                    if (Math.Abs(Vec3.Dot(triedAxes[a], axis)) > 0.996) { duplicateAxis = true; break; }
                if (duplicateAxis) continue;
                triedAxes.Add(axis);

                if (TryMinimalTwoPointCylinder(p1, n1, p2, n2, axis, out var minCyl, out int minSign))
                    TryEvaluateCylinder(minCyl, minSign);
                else if (TryBuildCylinderFromAxis(local, axis, out var projCyl, out int projSign))
                    TryEvaluateCylinder(projCyl, projSign);
            }

            return (bestModel, bestSign);
        }

        private bool TryMinimalTwoPointCylinder(
            Vec3 p1, Vec3 n1, Vec3 p2, Vec3 n2, Vec3 axis,
            out CylinderPrimitive cyl, out int sign)
        {
            cyl = null!;
            sign = 1;

            var (e1, e2) = Fitters.Basis(axis);
            var mid = (p1 + p2) * 0.5;

            var r1 = p1 - mid;
            var r2 = p2 - mid;
            double q1x = Vec3.Dot(r1, e1), q1y = Vec3.Dot(r1, e2);
            double q2x = Vec3.Dot(r2, e1), q2y = Vec3.Dot(r2, e2);

            double d1x = Vec3.Dot(n1, e1), d1y = Vec3.Dot(n1, e2);
            double d2x = Vec3.Dot(n2, e1), d2y = Vec3.Dot(n2, e2);
            double l1 = Math.Sqrt(d1x * d1x + d1y * d1y);
            double l2 = Math.Sqrt(d2x * d2x + d2y * d2y);
            if (l1 < 0.5 || l2 < 0.5) return false;
            d1x /= l1; d1y /= l1;
            d2x /= l2; d2y /= l2;

            // Solve q1 + t1 * d1 = q2 + t2 * d2 in 2D.
            double det = d1y * d2x - d1x * d2y;
            if (Math.Abs(det) < 0.12) return false;

            double dx = q2x - q1x, dy = q2y - q1y;
            double t1 = (dy * d2x - dx * d2y) / det;
            double t2 = (dy * d1x - dx * d1y) / det;
            if (!double.IsFinite(t1) || !double.IsFinite(t2)) return false;

            // Both normals must point consistently outward (t1, t2 < 0) or inward (t1, t2 > 0).
            if (t1 * t2 <= 0.0) return false;

            double rad1 = Math.Abs(t1);
            double rad2 = Math.Abs(t2);
            double radius = 0.5 * (rad1 + rad2);
            if (radius < 2.0 * _tol || radius > 2.0 * _diag) return false;
            if (Math.Abs(rad1 - rad2) > Math.Max(4.0 * _tol, 0.25 * radius)) return false;

            double cx = q1x + t1 * d1x;
            double cy = q1y + t1 * d1y;
            var pointOnAxis = mid + e1 * cx + e2 * cy;

            // If t1 < 0, moving from p1 opposite n1 reaches the center -> n1 points OUTWARD (+1).
            // If t1 > 0, moving from p1 along n1 reaches the center -> n1 points INWARD (-1, internal bore).
            sign = t1 < 0.0 ? 1 : -1;
            cyl = new CylinderPrimitive
            {
                PointOnAxis = pointOnAxis,
                Axis = axis,
                Radius = radius
            };
            return true;
        }

        private bool TryBuildCylinderFromAxis(
            List<int> source, Vec3 axis, out CylinderPrimitive cyl, out int sign)
        {
            cyl = null!;
            sign = 1;

            var compatPts = new List<Vec3>(source.Count);
            var compatNorms = new List<Vec3>(source.Count);
            for (int i = 0; i < source.Count; i++)
            {
                int t = source[i];
                if (Math.Abs(Vec3.Dot(_normals[t], axis)) > _sinNormalTol) continue;
                compatPts.Add(_centroids[t]);
                compatNorms.Add(_normals[t]);
            }

            if (compatPts.Count < 6) return false;

            var centroid = Vec3.Mean(compatPts);
            if (!NonlinearFitters.TryCircleOnAxis(compatPts, centroid, axis, _diag,
                out var anchor, out double r, out _))
                return false;
            if (!double.IsFinite(r) || r < 2.0 * _tol || r > 2.0 * _diag) return false;

            // Determine outward (+1) vs inward (-1, internal bore) normal orientation consensus.
            int pos = 0, neg = 0;
            for (int i = 0; i < compatPts.Count; i++)
            {
                var d = compatPts[i] - anchor;
                var rad = (d - axis * Vec3.Dot(d, axis)).Normalized();
                if (rad.Length < 0.5) continue;
                double dot = Vec3.Dot(compatNorms[i], rad);
                if (dot >= _cosNormalTol) pos++;
                else if (dot <= -_cosNormalTol) neg++;
            }

            int agreed = Math.Max(pos, neg);
            if (agreed < 6 || agreed < compatPts.Count * 0.5) return false;

            sign = pos >= neg ? 1 : -1;
            cyl = new CylinderPrimitive
            {
                PointOnAxis = anchor,
                Axis = axis,
                Radius = r
            };
            return true;
        }

        // ---- Sphere hypothesis --------------------------------------------------------------

        private (SpherePrimitive? Model, int Sign) BuildSphereHypothesis(
            int seed, List<int> patch, List<int> local, int minLocalHits)
        {
            var p1 = _centroids[seed];
            var n1 = _normals[seed];

            SpherePrimitive? bestModel = null;
            int bestSign = 1;
            double bestLocalArea = 0.0;

            var partners = CollectNonParallelPartners(seed, patch, local, minSinAngle: 0.20, MaxSpherePartners);
            for (int k = 0; k < partners.Count; k++)
            {
                int t2 = partners[k];
                var p2 = _centroids[t2];
                var n2 = _normals[t2];

                double b = Vec3.Dot(n1, n2);
                double denom = 1.0 - b * b;
                if (denom < 0.04) continue;

                var w = p1 - p2;
                double d = Vec3.Dot(n1, w);
                double e = Vec3.Dot(n2, w);
                double t1Param = (b * e - d) / denom;
                double t2Param = (e - b * d) / denom;
                if (!double.IsFinite(t1Param) || !double.IsFinite(t2Param)) continue;
                if (t1Param * t2Param <= 0.0) continue;

                double r1 = Math.Abs(t1Param);
                double r2 = Math.Abs(t2Param);
                double radius = 0.5 * (r1 + r2);
                if (radius < 2.0 * _tol || radius > 2.0 * _diag) continue;
                if (Math.Abs(r1 - r2) > Math.Max(4.0 * _tol, 0.20 * radius)) continue;

                var c1 = p1 + n1 * t1Param;
                var c2 = p2 + n2 * t2Param;
                if ((c1 - c2).Length > Math.Max(4.0 * _tol, 0.20 * radius)) continue;

                var center = (c1 + c2) * 0.5;
                int sign = t1Param < 0.0 ? 1 : -1;

                var initial = new SpherePrimitive { Center = center, Radius = radius };
                var inlierPts = new List<Vec3>(local.Count);
                for (int i = 0; i < local.Count; i++)
                {
                    int t = local[i];
                    var pt = _centroids[t];
                    if (Math.Abs(initial.DistanceTo(pt)) > 2.5 * _tol) continue;
                    var rad = initial.NormalAt(pt);
                    if (rad.Length < 0.5) continue;
                    if (Vec3.Dot(_normals[t], rad) * sign < _cosNormalTol) continue;
                    inlierPts.Add(pt);
                }

                if (inlierPts.Count < Math.Max(10, minLocalHits)) continue;

                var refined = NonlinearFitters.FitSphereLm(inlierPts, 2.5 * _tol, _diag, enforceTolerance: false);
                if (refined is null || refined.Radius < 2.0 * _tol || refined.Radius > 2.0 * _diag) continue;
                if (!PrimitiveClassifier.PlausibleSphere(inlierPts, refined, _diag)) continue;

                double localArea = 0.0;
                int localHits = 0;
                for (int i = 0; i < local.Count; i++)
                {
                    int t = local[i];
                    var pt = _centroids[t];
                    if (Math.Abs(refined.DistanceTo(pt)) > _tol) continue;
                    var rad = refined.NormalAt(pt);
                    if (rad.Length < 0.5) continue;
                    if (Vec3.Dot(_normals[t], rad) * sign < _cosNormalTol) continue;
                    localHits++;
                    localArea += _areas[t];
                }

                if (localHits < minLocalHits) continue;
                if (localArea > bestLocalArea)
                {
                    bestLocalArea = localArea;
                    bestModel = refined;
                    bestSign = sign;
                }
            }

            return (bestModel, bestSign);
        }

        // ---- Cone hypothesis ----------------------------------------------------------------

        private (ConePrimitive? Model, int Sign) BuildConeHypothesis(List<int> patch, int minLocalHits)
        {
            var pts = new Vec3[patch.Count];
            var norms = new Vec3[patch.Count];
            for (int i = 0; i < patch.Count; i++)
            {
                int t = patch[i];
                pts[i] = _centroids[t];
                norms[i] = _normals[t];
            }

            double genTol = 2.5 * _tol;
            var cone = Fitters.FitCone(pts, norms, genTol, _diag);
            if (cone is null)
            {
                var af = NonlinearFitters.FitConeApexFree(
                    pts, norms, genTol, _diag,
                    enforceTolerance: false,
                    minHalfAngleRad: 0.05);
                cone = af?.ToConePrimitive(minHalfAngleRad: 0.05, maxHalfAngleRad: 1.40);
            }

            if (cone is null || cone.HalfAngle < 0.05 || cone.HalfAngle > 1.40) return (null, 1);

            int pos = 0, neg = 0;
            for (int i = 0; i < patch.Count; i++)
            {
                if (Math.Abs(cone.DistanceTo(pts[i])) > _tol) continue;
                var sn = cone.NormalAt(pts[i]);
                if (sn.Length < 0.5) continue;
                double dot = Vec3.Dot(norms[i], sn);
                if (dot >= _cosNormalTol) pos++;
                else if (dot <= -_cosNormalTol) neg++;
            }

            int bestHits = Math.Max(pos, neg);
            if (bestHits < Math.Max(minLocalHits, (int)(0.6 * patch.Count))) return (null, 1);

            return (cone, pos >= neg ? 1 : -1);
        }

        // ---- Torus hypothesis ---------------------------------------------------------------

        private (TorusPrimitive? Model, int Sign) BuildTorusHypothesis(int seed, int minLocalHits)
        {
            var widePatch = CollectCoherentPatch(seed, cap: 320, Math.Max(_normalTolRad * 1.4, 28.0 * Math.PI / 180.0));
            if (widePatch.Count < 32) return (null, 1);

            var pts = new Vec3[widePatch.Count];
            var norms = new Vec3[widePatch.Count];
            for (int i = 0; i < widePatch.Count; i++)
            {
                int t = widePatch[i];
                pts[i] = _centroids[t];
                norms[i] = _normals[t];
            }

            var tor = Fitters.FitTorus(pts, norms, 2.5 * _tol, _diag, allowPartial: true);
            if (tor is null) return (null, 1);

            double torTol = 2.0 * _tol;
            int pos = 0, neg = 0;
            for (int i = 0; i < widePatch.Count; i++)
            {
                if (Math.Abs(tor.DistanceTo(pts[i])) > torTol) continue;
                var sn = tor.NormalAt(pts[i]);
                if (sn.Length < 0.5) continue;
                double dot = Vec3.Dot(norms[i], sn);
                if (dot >= _cosNormalTol) pos++;
                else if (dot <= -_cosNormalTol) neg++;
            }

            int bestHits = Math.Max(pos, neg);
            if (bestHits < Math.Max(minLocalHits, 24)) return (null, 1);

            return (tor, pos >= neg ? 1 : -1);
        }

        // =====================================================================
        // Global Spatial-Grid Dual Distance + Normal-Consistency Scoring
        // =====================================================================

        private Candidate? ScoreGlobally(Primitive model, int sign, int seed)
        {
            double tol = model is TorusPrimitive ? 2.0 * _tol : _tol;
            double slack = tol + _grid.CellRadius;

            var hits = new List<int>();
            double areaSum = 0.0;
            double distSqSum = 0.0;

            var occupied = _grid.OccupiedCells;
            for (int i = 0; i < occupied.Count; i++)
            {
                int cid = occupied[i];
                if (_cellUnassigned[cid] <= 0) continue;
                double cellDist = Math.Abs(model.DistanceTo(_grid.CellCentre(cid)));
                if (!double.IsFinite(cellDist) || cellDist > slack) continue;

                var cell = _grid.Cell(cid);
                if (cell is null) continue;

                for (int k = 0; k < cell.Count; k++)
                {
                    int t = cell[k];
                    if (_assigned[t]) continue;

                    var c = _centroids[t];
                    if (!c.IsFinite) continue;
                    double dist = Math.Abs(model.DistanceTo(c));
                    if (!double.IsFinite(dist) || dist > tol) continue;

                    var sn = model.NormalAt(c);
                    if (!sn.IsFinite || sn.Length < 0.5) continue;

                    // Dual distance + sign-consistent normal screening prevents opposite sides of
                    // a thin wall from ever collapsing into one candidate or one face.
                    if (Vec3.Dot(_normals[t], sn) * sign < _cosNormalTol) continue;

                    hits.Add(t);
                    areaSum += _areas[t];
                    distSqSum += dist * dist;
                }
            }

            if (hits.Count < _minTris || areaSum < _minArea) return null;

            hits.Sort();
            return new Candidate
            {
                Model = model,
                Sign = sign,
                Seed = seed,
                ScoreArea = areaSum,
                ScoreRms = Math.Sqrt(distSqSum / hits.Count),
                ScoreCount = hits.Count,
                Inliers = hits.ToArray()
            };
        }

        private static bool BetterCandidate(Candidate a, Candidate b)
        {
            // When two hypotheses explain essentially the same area (within 2%), prefer simpler
            // lower-DOF exact CAD primitives (plane < sphere < cylinder < cone < torus) unless
            // the higher-DOF surface achieves a meaningfully tighter geometric RMS.
            double maxA = Math.Max(a.ScoreArea, b.ScoreArea);
            if (maxA > 0.0 && Math.Abs(a.ScoreArea - b.ScoreArea) <= 0.02 * maxA)
            {
                int dofA = ModelDofRank(a.Model);
                int dofB = ModelDofRank(b.Model);
                if (dofA != dofB)
                {
                    // Prefer the simpler primitive unless the more complex one cuts RMS by >25%.
                    if (dofA < dofB) return a.ScoreRms <= b.ScoreRms * 1.25 + 1e-9;
                    return a.ScoreRms * 1.25 + 1e-9 < b.ScoreRms;
                }
                if (Math.Abs(a.ScoreRms - b.ScoreRms) > 1e-9)
                    return a.ScoreRms < b.ScoreRms;
            }

            if (a.ScoreArea != b.ScoreArea) return a.ScoreArea > b.ScoreArea;
            if (a.ScoreCount != b.ScoreCount) return a.ScoreCount > b.ScoreCount;
            int rankA = ModelDofRank(a.Model);
            int rankB = ModelDofRank(b.Model);
            if (rankA != rankB) return rankA < rankB;
            return a.Seed < b.Seed;
        }

        private static int ModelDofRank(Primitive model) => model.Kind switch
        {
            "plane" => 0,
            "sphere" => 1,
            "cylinder" => 2,
            "cone" => 3,
            "torus" => 4,
            _ => 5
        };

        // =====================================================================
        // Component Extraction, Nonlinear Refit, k*sigma Clipping & Acceptance
        // =====================================================================

        private int AcceptCandidate(Candidate best)
        {
            // Re-filter against _assigned and split into sign-consistent connected components.
            var active = new List<int>(best.Inliers.Length);
            for (int i = 0; i < best.Inliers.Length; i++)
            {
                int t = best.Inliers[i];
                if (!_assigned[t]) active.Add(t);
            }
            if (active.Count < _minTris) return 0;

            var components = ConnectedComponents(active.ToArray());
            // Deterministic descending area order, tie-break by smallest triangle index.
            components.Sort((x, y) =>
            {
                int cmp = ComputeArea(y).CompareTo(ComputeArea(x));
                return cmp != 0 ? cmp : x[0].CompareTo(y[0]);
            });

            int totalAccepted = 0;
            for (int ci = 0; ci < components.Count; ci++)
            {
                // Re-filter against _assigned because an earlier component's ExpandComponent
                // may have already claimed triangles belonging to this component.
                var rawComp = components[ci];
                var activeComp = new List<int>(rawComp.Length);
                for (int i = 0; i < rawComp.Length; i++)
                {
                    int t = rawComp[i];
                    if (!_assigned[t] && _centroids[t].IsFinite) activeComp.Add(t);
                }
                if (activeComp.Count < _minTris) continue;
                var comp = activeComp.ToArray();
                if (ComputeArea(comp) < _minArea) continue;

                var refined = RefitComponent(best.Model, comp, best.Sign);
                if (refined is null) continue;

                // Expand the refined model across contiguous unassigned neighbors so a slightly
                // tilted initial minimal hypothesis recovers the entire bore/wall in one face
                // before k*sigma outlier clipping.
                double baseTol = refined is TorusPrimitive ? 2.0 * _tol : _tol;
                var expanded = ExpandComponent(comp, refined, best.Sign, baseTol);
                if (expanded.Length > comp.Length)
                {
                    comp = expanded;
                    refined = RefitComponent(refined, comp, best.Sign) ?? refined;
                }

                // Compute centroid residual RMS sigma and apply k*sigma outlier clipping.
                double sumSq = 0.0;
                int validCount = 0;
                for (int i = 0; i < comp.Length; i++)
                {
                    int t = comp[i];
                    if (_assigned[t]) continue;
                    var c = _centroids[t];
                    if (!c.IsFinite) continue;
                    double r = Math.Abs(refined.DistanceTo(c));
                    if (!double.IsFinite(r)) continue;
                    sumSq += r * r;
                    validCount++;
                }
                if (validCount < _minTris) continue;
                double sigma = Math.Sqrt(sumSq / validCount);
                double clipTol = Math.Min(baseTol, Math.Max(0.5 * baseTol, _sigmaMult * sigma));

                var clippedList = new List<int>(comp.Length);
                for (int i = 0; i < comp.Length; i++)
                {
                    int t = comp[i];
                    if (_assigned[t]) continue;
                    var c = _centroids[t];
                    if (!c.IsFinite) continue;
                    double d = Math.Abs(refined.DistanceTo(c));
                    if (!double.IsFinite(d) || d > clipTol) continue;
                    var sn = refined.NormalAt(c);
                    if (!sn.IsFinite || (sn.Length > 0.5 && Vec3.Dot(_normals[t], sn) * best.Sign < _cosNormalTol)) continue;
                    clippedList.Add(t);
                }

                // Fallback to baseTol if aggressive sigma clip dropped below minimum count.
                if (clippedList.Count < _minTris)
                {
                    clippedList.Clear();
                    for (int i = 0; i < comp.Length; i++)
                    {
                        int t = comp[i];
                        if (_assigned[t]) continue;
                        var c = _centroids[t];
                        if (!c.IsFinite) continue;
                        double d = Math.Abs(refined.DistanceTo(c));
                        if (!double.IsFinite(d) || d > baseTol) continue;
                        var sn = refined.NormalAt(c);
                        if (!sn.IsFinite || (sn.Length > 0.5 && Vec3.Dot(_normals[t], sn) * best.Sign < _cosNormalTol)) continue;
                        clippedList.Add(t);
                    }
                }

                if (clippedList.Count < _minTris) continue;

                // Re-verify component connectivity after outlier clipping.
                var verifiedPieces = ConnectedComponents(clippedList.ToArray());
                for (int pi = 0; pi < verifiedPieces.Count; pi++)
                {
                    var rawPiece = verifiedPieces[pi];
                    var pieceList = new List<int>(rawPiece.Length);
                    for (int k = 0; k < rawPiece.Length; k++)
                    {
                        int t = rawPiece[k];
                        if (!_assigned[t]) pieceList.Add(t);
                    }
                    if (pieceList.Count < _minTris) continue;
                    var piece = pieceList.Count == rawPiece.Length ? rawPiece : pieceList.ToArray();
                    double pieceArea = ComputeArea(piece);
                    if (pieceArea < _minArea) continue;

                    // Final polish refit on the clean clipped component.
                    var polished = RefitComponent(refined, piece, best.Sign) ?? refined;
                    EvaluateVertexResiduals(polished, piece, out double fitMax, out double fitMean);
                    var finalPrim = polished with
                    {
                        FitMax = fitMax,
                        FitMean = fitMean,
                        SourceTriangles = piece.Length
                    };

                    for (int k = 0; k < piece.Length; k++)
                    {
                        int t = piece[k];
                        if (_assigned[t]) continue;
                        _assigned[t] = true;
                        if (_cellOfTri[t] >= 0) _cellUnassigned[_cellOfTri[t]]--;
                    }

                    _regions.Add(new ClassifiedRegion(
                        piece,
                        finalPrim,
                        PrimitiveClassifier.AverageNormal(_mesh, piece),
                        pieceArea));
                    totalAccepted += piece.Length;
                }
            }

            return totalAccepted;
        }

        private int[] ExpandComponent(int[] seedComp, Primitive model, int sign, double tol)
        {
            int epoch = NextStamp();
            int top = 0;
            var grown = new List<int>(seedComp.Length * 2);

            for (int i = 0; i < seedComp.Length; i++)
            {
                int t = seedComp[i];
                if (_assigned[t] || _stamp[t] == epoch || !_centroids[t].IsFinite) continue;
                _stamp[t] = epoch;
                _stack[top++] = t;
                grown.Add(t);
            }

            while (top > 0)
            {
                int t = _stack[--top];
                for (int e = 0; e < 3; e++)
                {
                    int nb = _topo.Neighbor[t * 3 + e];
                    if (nb < 0 || _assigned[nb] || _stamp[nb] == epoch) continue;

                    var c = _centroids[nb];
                    if (!c.IsFinite) continue;
                    double d = Math.Abs(model.DistanceTo(c));
                    if (!double.IsFinite(d) || d > tol) continue;
                    var sn = model.NormalAt(c);
                    if (!sn.IsFinite || (sn.Length > 0.5 && Vec3.Dot(_normals[nb], sn) * sign < _cosNormalTol)) continue;

                    _stamp[nb] = epoch;
                    _stack[top++] = nb;
                    grown.Add(nb);
                }
            }

            grown.Sort();
            return grown.ToArray();
        }

        private Primitive? RefitComponent(Primitive initial, int[] tris, int sign)
        {
            var (verts, vertNorms) = UniqueVerticesAndSmoothedNormals(tris);
            if (verts.Count < 3) return initial;

            switch (initial)
            {
                case PlanePrimitive pl:
                {
                    var weights = new double[verts.Count];
                    Array.Fill(weights, 1.0);
                    if (!TryFitWeightedPlanePca(verts, weights, pl.Normal, out var pt, out var nrm))
                        return pl;
                    if (Vec3.Dot(nrm, pl.Normal) < _cosNormalTol) return pl;
                    return pl with { Point = pt, Normal = nrm };
                }

                case CylinderPrimitive cyl:
                {
                    if (verts.Count < 6) return cyl;
                    var fit = NonlinearFitters.FitCylinder5Dof(
                        verts, vertNorms, _tol * 2.0, _diag, initial: cyl, enforceTolerance: false);
                    if (fit is null || !double.IsFinite(fit.Radius) ||
                        fit.Radius < 1.5 * _tol || fit.Radius > 2.5 * _diag)
                        return cyl;
                    // Reject refit if it rotated away from the component's radial normals.
                    if (!NormalsAgreeWithModel(fit, tris, sign, _cosNormalTol * 0.85))
                        return cyl;
                    return fit;
                }

                case ConePrimitive cone:
                {
                    if (verts.Count < 8) return cone;
                    var af = NonlinearFitters.FitConeApexFree(
                        verts, vertNorms, _tol * 2.0, _diag,
                        enforceTolerance: false, minHalfAngleRad: 0.03);
                    var fit = af?.ToConePrimitive(minHalfAngleRad: 0.03, maxHalfAngleRad: 1.45);
                    if (fit is null) return cone;
                    if (!NormalsAgreeWithModel(fit, tris, sign, _cosNormalTol * 0.85))
                        return cone;
                    return fit;
                }

                case SpherePrimitive sph:
                {
                    if (verts.Count < 8) return sph;
                    var fit = NonlinearFitters.FitSphereLm(verts, _tol * 2.0, _diag, enforceTolerance: false);
                    if (fit is null || !PrimitiveClassifier.PlausibleSphere(verts, fit, _diag))
                        return sph;
                    if (!NormalsAgreeWithModel(fit, tris, sign, _cosNormalTol * 0.85))
                        return sph;
                    return fit;
                }

                case TorusPrimitive tor:
                {
                    if (verts.Count < 16) return tor;
                    var fit = NonlinearFitters.FitTorusNonlinear(
                        verts, vertNorms, _tol * 2.5, _diag, allowPartial: true, initial: tor, enforceTolerance: false);
                    if (fit is null) return tor;
                    if (!NormalsAgreeWithModel(fit, tris, sign, _cosNormalTol * 0.85))
                        return tor;
                    return fit;
                }

                default:
                    return initial;
            }
        }

        private bool NormalsAgreeWithModel(Primitive model, int[] tris, int sign, double minMeanDot)
        {
            double sum = 0.0;
            int valid = 0;
            for (int i = 0; i < tris.Length; i++)
            {
                int t = tris[i];
                var sn = model.NormalAt(_centroids[t]);
                if (sn.Length < 0.5) continue;
                sum += Vec3.Dot(_normals[t], sn) * sign;
                valid++;
            }
            return valid > 0 && (sum / valid) >= minMeanDot;
        }

        private void EvaluateVertexResiduals(Primitive model, int[] tris, out double maxErr, out double meanErr)
        {
            var seenVerts = new HashSet<int>(tris.Length);
            maxErr = 0.0;
            double sum = 0.0;
            var idx = _mesh.Indices;
            var verts = _mesh.Vertices;

            for (int i = 0; i < tris.Length; i++)
            {
                int b = tris[i] * 3;
                for (int k = 0; k < 3; k++)
                {
                    int vi = idx[b + k];
                    if (!seenVerts.Add(vi)) continue;
                    double d = Math.Abs(model.DistanceTo(verts[vi]));
                    if (double.IsFinite(d))
                    {
                        if (d > maxErr) maxErr = d;
                        sum += d;
                    }
                }
            }
            meanErr = seenVerts.Count > 0 ? sum / seenVerts.Count : 0.0;
        }

        private (List<Vec3> Points, List<Vec3> Normals) UniqueVerticesAndSmoothedNormals(int[] tris)
        {
            var slots = new Dictionary<int, int>(tris.Length);
            var points = new List<Vec3>(tris.Length);
            var sums = new List<Vec3>(tris.Length);
            var idx = _mesh.Indices;
            var verts = _mesh.Vertices;

            for (int i = 0; i < tris.Length; i++)
            {
                int t = tris[i];
                var wn = _normals[t] * Math.Max(_areas[t], 1e-12);
                int b = t * 3;
                for (int k = 0; k < 3; k++)
                {
                    int vi = idx[b + k];
                    if (!slots.TryGetValue(vi, out int slot))
                    {
                        slot = points.Count;
                        slots[vi] = slot;
                        points.Add(verts[vi]);
                        sums.Add(Vec3.Zero);
                    }
                    sums[slot] += wn;
                }
            }

            var normals = new List<Vec3>(sums.Count);
            for (int i = 0; i < sums.Count; i++)
                normals.Add(sums[i].Normalized());
            return (points, normals);
        }

        // =====================================================================
        // Local Neighborhood & Geometric Utilities
        // =====================================================================

        private List<int> CollectLocalUnassignedBlock(int seed)
        {
            var raw = new List<int>(LocalBlockCap);
            var unassigned = new List<int>(LocalBlockCap);
            int cell = _cellOfTri[seed];

            for (int ring = 1; ring <= LocalMaxRing; ring++)
            {
                raw.Clear();
                unassigned.Clear();
                _grid.Collect(cell, ring, raw);
                for (int i = 0; i < raw.Count; i++)
                {
                    int t = raw[i];
                    if (!_assigned[t]) unassigned.Add(t);
                }
                if (unassigned.Count >= LocalMinTriangles) break;
            }

            if (unassigned.Count > LocalBlockCap)
                return Strided(unassigned, LocalBlockCap);
            return unassigned;
        }

        private List<int> CollectCoherentPatch(int seed, int cap, double maxDihedralRad)
        {
            double cosLimit = Math.Cos(maxDihedralRad);
            int epoch = NextStamp();

            var patch = new List<int>(cap) { seed };
            _stamp[seed] = epoch;

            var queue = new Queue<int>(cap);
            queue.Enqueue(seed);

            while (queue.Count > 0 && patch.Count < cap)
            {
                int t = queue.Dequeue();
                var nt = _normals[t];
                for (int e = 0; e < 3; e++)
                {
                    int nb = _topo.Neighbor[t * 3 + e];
                    if (nb < 0 || _assigned[nb] || _stamp[nb] == epoch) continue;
                    if (Vec3.Dot(nt, _normals[nb]) < cosLimit) continue;

                    _stamp[nb] = epoch;
                    patch.Add(nb);
                    queue.Enqueue(nb);
                    if (patch.Count >= cap) break;
                }
            }

            patch.Sort();
            return patch;
        }

        private List<int> MergeUniqueSorted(List<int> a, List<int> b, int cap)
        {
            int epoch = NextStamp();
            var merged = new List<int>(Math.Min(cap, a.Count + b.Count));

            for (int i = 0; i < a.Count; i++)
            {
                int t = a[i];
                if (_stamp[t] == epoch) continue;
                _stamp[t] = epoch;
                merged.Add(t);
            }
            for (int i = 0; i < b.Count; i++)
            {
                int t = b[i];
                if (_stamp[t] == epoch) continue;
                _stamp[t] = epoch;
                merged.Add(t);
            }

            merged.Sort();
            return merged.Count > cap ? Strided(merged, cap) : merged;
        }

        private List<int> CollectNonParallelPartners(
            int seed, List<int> patch, List<int> local, double minSinAngle, int maxPartners)
        {
            var n1 = _normals[seed];
            var patchPartners = new List<int>(patch.Count);
            for (int i = 0; i < patch.Count; i++)
            {
                int t = patch[i];
                if (t == seed) continue;
                if (Vec3.Cross(n1, _normals[t]).Length >= minSinAngle)
                    patchPartners.Add(t);
            }

            var chosen = new List<int>(maxPartners);
            int halfQuota = Math.Max(1, maxPartners / 2);
            if (patchPartners.Count <= halfQuota)
                chosen.AddRange(patchPartners);
            else
                chosen.AddRange(Strided(patchPartners, halfQuota));

            int epoch = NextStamp();
            _stamp[seed] = epoch;
            for (int i = 0; i < chosen.Count; i++) _stamp[chosen[i]] = epoch;

            var blockPartners = new List<int>(local.Count);
            for (int i = 0; i < local.Count; i++)
            {
                int t = local[i];
                if (_stamp[t] == epoch) continue;
                if (Vec3.Cross(n1, _normals[t]).Length >= minSinAngle)
                    blockPartners.Add(t);
            }

            int remaining = maxPartners - chosen.Count;
            if (remaining > 0 && blockPartners.Count > 0)
            {
                if (blockPartners.Count <= remaining)
                    chosen.AddRange(blockPartners);
                else
                    chosen.AddRange(Strided(blockPartners, remaining));
            }

            return chosen;
        }

        private List<int[]> ConnectedComponents(int[] triangles)
        {
            if (triangles.Length == 0) return new List<int[]>();
            if (triangles.Length == 1) return new List<int[]> { triangles };

            Array.Clear(_seen);
            for (int i = 0; i < triangles.Length; i++) _inSet[triangles[i]] = true;

            var pieces = new List<int[]>();
            for (int i = 0; i < triangles.Length; i++)
            {
                int start = triangles[i];
                if (_seen[start]) continue;

                int top = 0;
                _stack[top++] = start;
                _seen[start] = true;
                var piece = new List<int>();

                while (top > 0)
                {
                    int t = _stack[--top];
                    piece.Add(t);
                    for (int e = 0; e < 3; e++)
                    {
                        int nb = _topo.Neighbor[t * 3 + e];
                        if (nb < 0 || _seen[nb] || !_inSet[nb]) continue;
                        _seen[nb] = true;
                        _stack[top++] = nb;
                    }
                }

                piece.Sort();
                pieces.Add(piece.ToArray());
            }

            for (int i = 0; i < triangles.Length; i++) _inSet[triangles[i]] = false;
            return pieces;
        }

        private bool TryNormalNullAxis(List<int> tris, out Vec3 axis)
        {
            axis = Vec3.Zero;
            if (tris.Count < 6) return false;

            double sxx = 0, sxy = 0, sxz = 0, syy = 0, syz = 0, szz = 0;
            for (int i = 0; i < tris.Count; i++)
            {
                int t = tris[i];
                double w = Math.Max(_areas[t], 1e-12);
                var n = _normals[t];
                sxx += w * n.X * n.X; sxy += w * n.X * n.Y; sxz += w * n.X * n.Z;
                syy += w * n.Y * n.Y; syz += w * n.Y * n.Z; szz += w * n.Z * n.Z;
            }

            var (l0, l1, l2, v0, _, _) = NonlinearFitters.EigenSymmetric3x3(sxx, sxy, sxz, syy, syz, szz);
            if (l2 <= 1e-12 || v0.Length < 0.5) return false;
            // Require meaningful normal variation around the axis (not a flat plane where l1 ~ 0).
            if (l1 < 0.015 * l2) return false;
            if (l0 > 0.25 * l1) return false;

            axis = v0;
            return true;
        }

        private bool HasConeLikeNormals(List<int> tris)
        {
            if (tris.Count < 8) return false;
            double mx = 0, my = 0, mz = 0;
            for (int i = 0; i < tris.Count; i++)
            {
                var n = _normals[tris[i]];
                mx += n.X; my += n.Y; mz += n.Z;
            }
            double inv = 1.0 / tris.Count;
            var mean = new Vec3(mx * inv, my * inv, mz * inv);

            double sxx = 0, sxy = 0, sxz = 0, syy = 0, syz = 0, szz = 0;
            for (int i = 0; i < tris.Count; i++)
            {
                var d = _normals[tris[i]] - mean;
                sxx += d.X * d.X; sxy += d.X * d.Y; sxz += d.X * d.Z;
                syy += d.Y * d.Y; syz += d.Y * d.Z; szz += d.Z * d.Z;
            }
            var (l0, l1, l2, _, _, _) = NonlinearFitters.EigenSymmetric3x3(sxx, sxy, sxz, syy, syz, szz);
            // Centered cone normals lie in a plane orthogonal to the cone axis: l0 << l2, while
            // l1 is non-trivial (not flat) and mean normal is non-zero (distinguishing cones from cylinders).
            return l2 > 1e-6 && l1 >= 0.01 * l2 && l0 <= 0.15 * l2 && mean.Length >= 0.04;
        }

        private bool Has3DNormalSpread(List<int> tris)
        {
            double sxx = 0, sxy = 0, sxz = 0, syy = 0, syz = 0, szz = 0;
            for (int i = 0; i < tris.Count; i++)
            {
                var n = _normals[tris[i]];
                sxx += n.X * n.X; sxy += n.X * n.Y; sxz += n.X * n.Z;
                syy += n.Y * n.Y; syz += n.Y * n.Z; szz += n.Z * n.Z;
            }
            var (l0, _, l2, _, _, _) = NonlinearFitters.EigenSymmetric3x3(sxx, sxy, sxz, syy, syz, szz);
            return l2 > 1e-12 && l0 > 0.01 * l2;
        }

        private static bool TryFitWeightedPlanePca(
            IReadOnlyList<Vec3> pts, IReadOnlyList<double> weights, Vec3 refNormal,
            out Vec3 point, out Vec3 normal)
        {
            point = Vec3.Zero;
            normal = Vec3.Zero;
            if (pts.Count < 3) return false;

            double wSum = 0.0;
            double cx = 0, cy = 0, cz = 0;
            for (int i = 0; i < pts.Count; i++)
            {
                double w = weights[i];
                wSum += w;
                cx += w * pts[i].X;
                cy += w * pts[i].Y;
                cz += w * pts[i].Z;
            }
            if (wSum <= 1e-15) return false;

            point = new Vec3(cx / wSum, cy / wSum, cz / wSum);

            double cxx = 0, cxy = 0, cxz = 0, cyy = 0, cyz = 0, czz = 0;
            for (int i = 0; i < pts.Count; i++)
            {
                double w = weights[i];
                var d = pts[i] - point;
                cxx += w * d.X * d.X; cxy += w * d.X * d.Y; cxz += w * d.X * d.Z;
                cyy += w * d.Y * d.Y; cyz += w * d.Y * d.Z; czz += w * d.Z * d.Z;
            }

            var (_, l1, l2, v0, _, _) = NonlinearFitters.EigenSymmetric3x3(cxx, cxy, cxz, cyy, cyz, czz);
            if (l2 <= 1e-15 || l1 <= 1e-15 || v0.Length < 0.5) return false;

            normal = Vec3.Dot(v0, refNormal) < 0.0 ? -v0 : v0;
            return normal.IsFinite;
        }

        private bool IsEffectivelyFlat(List<Vec3> pts, double curvedRms)
        {
            if (pts.Count < 3) return true;
            var weights = new double[pts.Count];
            Array.Fill(weights, 1.0);
            if (!TryFitWeightedPlanePca(pts, weights, new Vec3(0, 0, 1), out var p0, out var n))
                return false;

            double sumSq = 0.0;
            double maxErr = 0.0;
            for (int i = 0; i < pts.Count; i++)
            {
                double d = Math.Abs(Vec3.Dot(pts[i] - p0, n));
                sumSq += d * d;
                if (d > maxErr) maxErr = d;
            }
            double planeRms = Math.Sqrt(sumSq / pts.Count);
            return maxErr <= 1.2 * _tol || planeRms <= Math.Max(0.5 * _tol, 1.2 * curvedRms);
        }

        private static double CylinderAngularSpan(List<Vec3> pts, Vec3 anchor, Vec3 axis)
        {
            if (pts.Count < 2) return 0.0;
            var (e1, e2) = Fitters.Basis(axis);
            var angles = new double[pts.Count];
            for (int i = 0; i < pts.Count; i++)
            {
                var d = pts[i] - anchor;
                angles[i] = Math.Atan2(Vec3.Dot(d, e2), Vec3.Dot(d, e1));
            }
            Array.Sort(angles);
            double maxGap = (angles[0] + 2.0 * Math.PI) - angles[^1];
            for (int i = 1; i < angles.Length; i++)
            {
                double gap = angles[i] - angles[i - 1];
                if (gap > maxGap) maxGap = gap;
            }
            return Math.Clamp(2.0 * Math.PI - maxGap, 0.0, 2.0 * Math.PI);
        }

        private double ComputeArea(int[] tris)
        {
            double sum = 0.0;
            for (int i = 0; i < tris.Length; i++) sum += _areas[tris[i]];
            return sum;
        }

        private int NextStamp()
        {
            _stampEpoch++;
            if (_stampEpoch == int.MaxValue)
            {
                Array.Clear(_stamp);
                _stampEpoch = 1;
            }
            return _stampEpoch;
        }

        private static List<int> Strided(List<int> source, int cap)
        {
            var thinned = new List<int>(cap);
            for (int i = 0; i < cap; i++)
                thinned.Add(source[(int)((long)i * source.Count / cap)]);
            return thinned;
        }
    }
}
