using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Seg;

namespace Meshsmith.Core.Fit;

/// <summary>Summary of snaps attempted and accepted by <see cref="GlobalConstraintAligner"/>.</summary>
public sealed record ConstraintAlignmentReport(
    int DirectionsAligned,
    int OrthogonalSnaps,
    int CoplanarSnaps,
    int CoaxialSnaps,
    int RejectedSnaps);

/// <summary>
/// Global primitive constraint alignment executed prior to B-Rep face construction.
/// Clusters near-parallel normals/axes within <c>angleTolDeg</c> (default <c>0.5°</c>),
/// snaps cardinal/orthogonal directions, and snaps near-coplanar planes and near-coaxial
/// cylinders/cones/tori onto shared datums.
///
/// <para><b>Strictly monotone:</b> every directional, coplanar, and coaxial snap is accepted
/// ONLY if every affected region's maximum vertex-to-surface residual stays strictly
/// <c>&lt;= fitTolerance</c> (and never worsens a region already above tolerance).</para>
/// </summary>
public static class GlobalConstraintAligner
{
    private static readonly Vec3[] CardinalAxes =
    {
        new(1, 0, 0),
        new(0, 1, 0),
        new(0, 0, 1)
    };

    public static (List<ClassifiedRegion> Regions, ConstraintAlignmentReport Report) Align(
        MeshData mesh,
        IReadOnlyList<ClassifiedRegion> regions,
        double fitTolerance,
        double angleTolDeg = 0.5,
        double? positionTolerance = null)
    {
        var output = new List<ClassifiedRegion>(regions);
        if (output.Count == 0 || fitTolerance <= 0)
            return (output, new ConstraintAlignmentReport(0, 0, 0, 0, 0));

        double angleTolRad = angleTolDeg * Math.PI / 180.0;
        double posTol = positionTolerance ?? Math.Min(Math.Max(2.0 * fitTolerance, 1e-4), 1.0);
        double diag = mesh.Diagonal;

        // Cache unique vertices per analytic region once (skip 1-triangle crumbs which become faceted).
        var regionVerts = new Vec3[]?[output.Count];
        for (int i = 0; i < output.Count; i++)
        {
            if (output[i].Primitive is FacetedPrimitive || output[i].Triangles.Length < 2) continue;
            regionVerts[i] = HeightSurfaceFitter.UniqueVertices(mesh, output[i].Triangles).ToArray();
        }

        int directionsAligned = 0;
        int orthogonalSnaps = 0;
        int coplanarSnaps = 0;
        int coaxialSnaps = 0;
        int rejectedSnaps = 0;

        // =====================================================================
        // Pass 1 & 2: Cluster near-parallel normals/axes + Cardinal/Orthogonal Snap
        // =====================================================================
        var dirEntries = new List<(int RegionIdx, Vec3 Dir, double Weight)>(output.Count);
        for (int i = 0; i < output.Count; i++)
        {
            if (regionVerts[i] is null) continue;
            if (TryGetDirection(output[i].Primitive, out var d))
                dirEntries.Add((i, d, Math.Max(output[i].Area, 1e-12)));
        }

        // Deterministic descending area order, tie-break by region index.
        dirEntries.Sort((a, b) =>
        {
            int cmp = b.Weight.CompareTo(a.Weight);
            return cmp != 0 ? cmp : a.RegionIdx.CompareTo(b.RegionIdx);
        });

        var clusters = new List<DirectionCluster>();
        foreach (var entry in dirEntries)
        {
            int bestCluster = -1;
            double bestAngle = angleTolRad;
            for (int c = 0; c < clusters.Count; c++)
            {
                double ang = UnsignedAxisAngleRad(entry.Dir, clusters[c].Representative);
                if (ang <= bestAngle)
                {
                    bestAngle = ang;
                    bestCluster = c;
                }
            }

            if (bestCluster < 0)
            {
                clusters.Add(new DirectionCluster(entry.Dir, entry.Weight, entry.RegionIdx));
            }
            else
            {
                clusters[bestCluster].Add(entry.Dir, entry.Weight, entry.RegionIdx);
            }
        }

        // Compute area-weighted principal direction for every cluster (sign-invariant eigensolve).
        for (int c = 0; c < clusters.Count; c++)
            clusters[c].ComputePrincipalDirection();

        // Sort clusters by descending total weight so dominant datums anchor orthogonal snaps.
        clusters.Sort((a, b) =>
        {
            int cmp = b.TotalWeight.CompareTo(a.TotalWeight);
            return cmp != 0 ? cmp : a.MinRegionIdx.CompareTo(b.MinRegionIdx);
        });

        var settledDirs = new List<Vec3>(clusters.Count);
        for (int c = 0; c < clusters.Count; c++)
        {
            var cluster = clusters[c];
            var rawDir = cluster.PrincipalDir;
            var targetDir = rawDir;
            bool orthoOrCardinal = false;

            // 2a) Cardinal axis snap within angleTolRad.
            Vec3? bestCard = null;
            double bestCardAng = angleTolRad;
            foreach (var card in CardinalAxes)
            {
                double ang = UnsignedAxisAngleRad(rawDir, card);
                if (ang <= bestCardAng)
                {
                    bestCardAng = ang;
                    bestCard = card;
                }
            }

            if (bestCard is { } cardinal)
            {
                targetDir = AlignSign(cardinal, rawDir);
                orthoOrCardinal = true;
            }
            else
            {
                // 2b) Pairwise orthogonality snap against already-settled dominant clusters.
                var orthoRefs = new List<Vec3>(2);
                foreach (var settled in settledDirs)
                {
                    double ang = UnsignedAxisAngleRad(rawDir, settled);
                    if (Math.Abs(Math.PI * 0.5 - ang) <= angleTolRad)
                    {
                        bool independent = true;
                        for (int k = 0; k < orthoRefs.Count; k++)
                            if (Math.Abs(Vec3.Dot(settled, orthoRefs[k])) > 0.9) { independent = false; break; }
                        if (independent)
                        {
                            orthoRefs.Add(settled);
                            if (orthoRefs.Count == 2) break;
                        }
                    }
                }

                if (orthoRefs.Count >= 2)
                {
                    var snapped = Vec3.Cross(orthoRefs[0], orthoRefs[1]).Normalized();
                    if (snapped.Length > 0.5 && UnsignedAxisAngleRad(snapped, rawDir) <= angleTolRad)
                    {
                        targetDir = AlignSign(snapped, rawDir);
                        orthoOrCardinal = true;
                    }
                }
                else if (orthoRefs.Count == 1)
                {
                    var s0 = orthoRefs[0];
                    var proj = (rawDir - s0 * Vec3.Dot(rawDir, s0)).Normalized();
                    if (proj.Length > 0.5 && UnsignedAxisAngleRad(proj, rawDir) <= angleTolRad)
                    {
                        targetDir = AlignSign(proj, rawDir);
                        orthoOrCardinal = true;
                    }
                }
            }

            settledDirs.Add(targetDir);

            // Apply snapped direction to each member region ONLY if strictly monotone <= fitTolerance.
            foreach (int rIdx in cluster.RegionIndices)
            {
                var verts = regionVerts[rIdx];
                if (verts is null || verts.Length < 3) continue;

                var region = output[rIdx];
                if (!TryGetDirection(region.Primitive, out var origDir)) continue;
                var alignedDir = AlignSign(targetDir, origDir);
                if (UnsignedAxisAngleRad(alignedDir, origDir) < 1e-12) continue;

                double origMax = MaxVertexResidual(region.Primitive, verts);
                var candidate = RefitWithFixedDirection(region.Primitive, alignedDir, verts, diag, fitTolerance, angleTolRad);
                if (candidate is null) { rejectedSnaps++; continue; }

                EvaluateResiduals(candidate, verts, out double newMax, out double newMean);
                if (newMax <= fitTolerance && (origMax > fitTolerance ? newMax <= origMax : true))
                {
                    output[rIdx] = region with
                    {
                        Primitive = candidate with
                        {
                            FitMax = newMax,
                            FitMean = newMean,
                            SourceTriangles = region.Triangles.Length
                        }
                    };
                    directionsAligned++;
                    if (orthoOrCardinal) orthogonalSnaps++;
                }
                else
                {
                    rejectedSnaps++;
                }
            }
        }

        // =====================================================================
        // Pass 3: Global Coplanar Plane Snapping (strictly monotone per cluster)
        // =====================================================================
        var planeGroups = GroupByCanonicalDirection(output, regionVerts, p => p is PlanePrimitive pl ? pl.Normal : null);
        foreach (var (canonN, indices) in planeGroups)
        {
            if (indices.Count < 2) continue;

            // Sort by descending area so dominant walls seed offset clusters deterministically.
            indices.Sort((i, j) =>
            {
                int cmp = output[j].Area.CompareTo(output[i].Area);
                return cmp != 0 ? cmp : i.CompareTo(j);
            });

            var used = new bool[indices.Count];
            for (int i = 0; i < indices.Count; i++)
            {
                if (used[i]) continue;
                int seedRegion = indices[i];
                var seedPlane = (PlanePrimitive)output[seedRegion].Primitive;
                double seedD = Vec3.Dot(seedPlane.Point, canonN);

                var cluster = new List<int> { seedRegion };
                used[i] = true;

                for (int j = i + 1; j < indices.Count; j++)
                {
                    if (used[j]) continue;
                    int candRegion = indices[j];
                    var candPlane = (PlanePrimitive)output[candRegion].Primitive;
                    double candD = Vec3.Dot(candPlane.Point, canonN);
                    if (Math.Abs(candD - seedD) <= posTol)
                    {
                        cluster.Add(candRegion);
                        used[j] = true;
                    }
                }

                if (cluster.Count < 2) continue;

                double weightedD = 0, totalW = 0;
                foreach (int rIdx in cluster)
                {
                    double w = Math.Max(output[rIdx].Area, 1e-12);
                    double d = Vec3.Dot(((PlanePrimitive)output[rIdx].Primitive).Point, canonN);
                    weightedD += w * d;
                    totalW += w;
                }
                double meanD = weightedD / totalW;

                bool anyMoved = false;
                bool allPass = true;
                var snapped = new (int Idx, PlanePrimitive Prim)[cluster.Count];

                for (int k = 0; k < cluster.Count; k++)
                {
                    int rIdx = cluster[k];
                    var verts = regionVerts[rIdx]!;
                    var pl = (PlanePrimitive)output[rIdx].Primitive;
                    double curD = Vec3.Dot(pl.Point, canonN);
                    double shift = meanD - curD;
                    if (Math.Abs(shift) > 1e-12) anyMoved = true;

                    var cand = pl with { Point = pl.Point + canonN * shift };
                    EvaluateResiduals(cand, verts, out double maxErr, out double meanErr);
                    if (maxErr > fitTolerance) { allPass = false; break; }
                    snapped[k] = (rIdx, cand with { FitMax = maxErr, FitMean = meanErr });
                }

                if (!anyMoved) continue;
                if (allPass)
                {
                    foreach (var (rIdx, prim) in snapped)
                        output[rIdx] = output[rIdx] with { Primitive = prim };
                    coplanarSnaps += cluster.Count;
                }
                else
                {
                    rejectedSnaps += cluster.Count;
                }
            }
        }

        // =====================================================================
        // Pass 4: Global Coaxial Axis Snapping (Cylinders, Cones, Tori)
        // =====================================================================
        var axialGroups = GroupByCanonicalDirection(output, regionVerts, p => p switch
        {
            CylinderPrimitive c => c.Axis,
            ConePrimitive k => k.Axis,
            TorusPrimitive t => t.Axis,
            _ => null
        });

        foreach (var (canonA, indices) in axialGroups)
        {
            if (indices.Count < 2) continue;
            var (e1, e2) = Fitters.Basis(canonA);

            indices.Sort((i, j) =>
            {
                int cmp = output[j].Area.CompareTo(output[i].Area);
                return cmp != 0 ? cmp : i.CompareTo(j);
            });

            var uv = new (double U, double V)[indices.Count];
            for (int i = 0; i < indices.Count; i++)
            {
                var anchor = GetAxisAnchor(output[indices[i]].Primitive);
                uv[i] = (Vec3.Dot(anchor, e1), Vec3.Dot(anchor, e2));
            }

            var used = new bool[indices.Count];
            for (int i = 0; i < indices.Count; i++)
            {
                if (used[i]) continue;
                var cluster = new List<int> { i };
                used[i] = true;

                for (int j = i + 1; j < indices.Count; j++)
                {
                    if (used[j]) continue;
                    double du = uv[j].U - uv[i].U;
                    double dv = uv[j].V - uv[i].V;
                    if (Math.Sqrt(du * du + dv * dv) <= posTol)
                    {
                        cluster.Add(j);
                        used[j] = true;
                    }
                }

                if (cluster.Count < 2) continue;

                double uSum = 0, vSum = 0, wSum = 0;
                foreach (int ci in cluster)
                {
                    int rIdx = indices[ci];
                    double w = Math.Max(output[rIdx].Area, 1e-12);
                    uSum += w * uv[ci].U;
                    vSum += w * uv[ci].V;
                    wSum += w;
                }
                double uMean = uSum / wSum;
                double vMean = vSum / wSum;
                var sharedTransverse = e1 * uMean + e2 * vMean;

                bool anyMoved = false;
                bool allPass = true;
                var snapped = new (int Idx, Primitive Prim)[cluster.Count];

                for (int k = 0; k < cluster.Count; k++)
                {
                    int ci = cluster[k];
                    int rIdx = indices[ci];
                    var verts = regionVerts[rIdx]!;
                    double offsetDist = Math.Sqrt(
                        (uv[ci].U - uMean) * (uv[ci].U - uMean) +
                        (uv[ci].V - vMean) * (uv[ci].V - vMean));
                    if (offsetDist > 1e-12) anyMoved = true;

                    var cand = SnapToSharedAxis(output[rIdx].Primitive, sharedTransverse, canonA, verts);
                    if (cand is null) { allPass = false; break; }

                    EvaluateResiduals(cand, verts, out double maxErr, out double meanErr);
                    if (maxErr > fitTolerance) { allPass = false; break; }

                    snapped[k] = (rIdx, cand with
                    {
                        FitMax = maxErr,
                        FitMean = meanErr,
                        SourceTriangles = output[rIdx].Triangles.Length
                    });
                }

                if (!anyMoved) continue;
                if (allPass)
                {
                    foreach (var (rIdx, prim) in snapped)
                        output[rIdx] = output[rIdx] with { Primitive = prim };
                    coaxialSnaps += cluster.Count;
                }
                else
                {
                    rejectedSnaps += cluster.Count;
                }
            }
        }

        return (output, new ConstraintAlignmentReport(
            directionsAligned, orthogonalSnaps, coplanarSnaps, coaxialSnaps, rejectedSnaps));
    }

    private static Primitive? RefitWithFixedDirection(
        Primitive prim, Vec3 fixedDir, Vec3[] verts, double diag, double fitTolerance, double angleTolRad)
    {
        switch (prim)
        {
            case PlanePrimitive p:
                return p with { Point = Vec3.Mean(verts), Normal = fixedDir };

            case CylinderPrimitive c:
                if (verts.Length < 6) return null;
                if (!NonlinearFitters.TryCircleOnAxis(verts, Vec3.Mean(verts), fixedDir, diag, out var anchor, out double r, out _))
                    return null;
                // A tiny <=0.5 deg direction snap cannot legitimately change radius dramatically.
                if (Math.Abs(r - c.Radius) > Math.Max(0.05 * c.Radius, 4.0 * fitTolerance))
                    return null;
                return c with { PointOnAxis = anchor, Axis = fixedDir, Radius = r };

            case ConePrimitive k:
                if (verts.Length < 6) return null;
                var cone = NonlinearFitters.RefineConeFixedAxis4Dof(verts, fixedDir, diag)?.ToConePrimitive();
                if (cone is null) return null;
                if (Math.Abs(cone.HalfAngle - k.HalfAngle) > Math.Max(2.0 * angleTolRad, 0.02))
                    return null;
                // Keep Axis aligned consistently into the cone.
                var meanPt = Vec3.Mean(verts);
                var axis = Vec3.Dot(meanPt - cone.Apex, cone.Axis) >= 0 ? cone.Axis : -cone.Axis;
                return cone with { Axis = axis };

            case TorusPrimitive t:
                if (verts.Length < 12) return null;
                return NonlinearFitters.RefineTorusFixedAxis5Dof(
                    verts, t.PointOnAxis, fixedDir, t.MajorRadius, t.MinorRadius, diag);

            default:
                return null;
        }
    }

    private static Primitive? SnapToSharedAxis(
        Primitive prim, Vec3 sharedTransverse, Vec3 canonA, Vec3[] verts)
    {
        var centroid = Vec3.Mean(verts);
        switch (prim)
        {
            case CylinderPrimitive c:
            {
                var axis = AlignSign(canonA, c.Axis);
                var ptOnAxis = sharedTransverse + canonA * Vec3.Dot(centroid, canonA);
                double sumR = 0;
                for (int i = 0; i < verts.Length; i++)
                {
                    var d = verts[i] - ptOnAxis;
                    sumR += (d - axis * Vec3.Dot(d, axis)).Length;
                }
                double r = sumR / verts.Length;
                if (r < 1e-6) return null;
                return c with { PointOnAxis = ptOnAxis, Axis = axis, Radius = r };
            }

            case ConePrimitive k:
            {
                // Exact closed-form optimal (r0, halfAngle) on the fixed shared axis line.
                var axis = AlignSign(canonA, k.Axis);
                var origin = sharedTransverse + canonA * Vec3.Dot(centroid, canonA);
                double stt = 0, st = 0, sr = 0, str = 0;
                int n = verts.Length;
                for (int i = 0; i < n; i++)
                {
                    var d = verts[i] - origin;
                    double t = Vec3.Dot(d, axis);
                    double rho = (d - axis * t).Length;
                    stt += t * t;
                    st += t;
                    sr += rho;
                    str += t * rho;
                }
                double denom = n * stt - st * st;
                if (Math.Abs(denom) < 1e-14) return null;
                double slope = (n * str - st * sr) / denom;
                double r0 = (sr - slope * st) / n;
                if (r0 <= 1e-6 || Math.Abs(slope) < 1e-4) return null;

                double halfAngle = Math.Atan(Math.Abs(slope));
                if (halfAngle < 1e-3 || halfAngle > 1.4835) return null;
                var intoConeAxis = slope >= 0 ? axis : -axis;
                var apex = origin - intoConeAxis * (r0 / Math.Abs(slope));
                return k with { Apex = apex, Axis = intoConeAxis, HalfAngle = halfAngle };
            }

            case TorusPrimitive t:
            {
                var axis = AlignSign(canonA, t.Axis);
                var center = sharedTransverse + canonA * Vec3.Dot(t.PointOnAxis, canonA);
                return t with { PointOnAxis = center, Axis = axis };
            }

            default:
                return null;
        }
    }

    private static List<(Vec3 CanonicalDir, List<int> RegionIndices)> GroupByCanonicalDirection(
        IReadOnlyList<ClassifiedRegion> regions, Vec3[]?[] regionVerts, Func<Primitive, Vec3?> dirSelector)
    {
        var groups = new List<(Vec3 Dir, List<int> Indices)>();
        for (int i = 0; i < regions.Count; i++)
        {
            if (regionVerts[i] is null) continue;
            var maybeDir = dirSelector(regions[i].Primitive);
            if (maybeDir is not { } raw) continue;
            var canon = CanonicalizeDirection(raw.Normalized());
            if (canon.Length < 0.5) continue;

            int match = -1;
            for (int g = 0; g < groups.Count; g++)
            {
                if (UnsignedAxisAngleRad(canon, groups[g].Dir) <= 1e-6)
                {
                    match = g;
                    break;
                }
            }
            if (match < 0) groups.Add((canon, new List<int> { i }));
            else groups[match].Indices.Add(i);
        }
        return groups;
    }

    private static Vec3 CanonicalizeDirection(Vec3 d)
    {
        if (Math.Abs(d.X) > 1e-9) return d.X < 0 ? -d : d;
        if (Math.Abs(d.Y) > 1e-9) return d.Y < 0 ? -d : d;
        return d.Z < 0 ? -d : d;
    }

    private static bool TryGetDirection(Primitive prim, out Vec3 dir)
    {
        switch (prim)
        {
            case PlanePrimitive p: dir = p.Normal.Normalized(); return dir.Length > 0.5;
            case CylinderPrimitive c: dir = c.Axis.Normalized(); return dir.Length > 0.5;
            case ConePrimitive k: dir = k.Axis.Normalized(); return dir.Length > 0.5;
            case TorusPrimitive t: dir = t.Axis.Normalized(); return dir.Length > 0.5;
            default: dir = Vec3.Zero; return false;
        }
    }

    private static Vec3 GetAxisAnchor(Primitive prim) => prim switch
    {
        CylinderPrimitive c => c.PointOnAxis,
        ConePrimitive k => k.Apex,
        TorusPrimitive t => t.PointOnAxis,
        _ => Vec3.Zero
    };

    private static double UnsignedAxisAngleRad(Vec3 a, Vec3 b)
    {
        double dot = Math.Abs(Math.Clamp(Vec3.Dot(a, b), -1.0, 1.0));
        double cross = Vec3.Cross(a, b).Length;
        return Math.Atan2(cross, dot);
    }

    private static Vec3 AlignSign(Vec3 dir, Vec3 reference) =>
        Vec3.Dot(dir, reference) < 0 ? -dir : dir;

    private static double MaxVertexResidual(Primitive prim, Vec3[] verts)
    {
        double max = 0;
        for (int i = 0; i < verts.Length; i++)
        {
            double d = Math.Abs(prim.DistanceTo(verts[i]));
            if (d > max) max = d;
        }
        return max;
    }

    private static void EvaluateResiduals(Primitive prim, Vec3[] verts, out double maxErr, out double meanErr)
    {
        maxErr = 0;
        double sum = 0;
        for (int i = 0; i < verts.Length; i++)
        {
            double d = Math.Abs(prim.DistanceTo(verts[i]));
            if (d > maxErr) maxErr = d;
            sum += d;
        }
        meanErr = verts.Length > 0 ? sum / verts.Length : 0.0;
    }

    private sealed class DirectionCluster
    {
        private double _sxx, _sxy, _sxz, _syy, _syz, _szz;

        public Vec3 Representative { get; }
        public Vec3 PrincipalDir { get; private set; }
        public double TotalWeight { get; private set; }
        public int MinRegionIdx { get; private set; }
        public List<int> RegionIndices { get; } = new();

        public DirectionCluster(Vec3 seedDir, double weight, int regionIdx)
        {
            Representative = seedDir;
            PrincipalDir = seedDir;
            MinRegionIdx = regionIdx;
            Add(seedDir, weight, regionIdx);
        }

        public void Add(Vec3 dir, double weight, int regionIdx)
        {
            _sxx += weight * dir.X * dir.X;
            _sxy += weight * dir.X * dir.Y;
            _sxz += weight * dir.X * dir.Z;
            _syy += weight * dir.Y * dir.Y;
            _syz += weight * dir.Y * dir.Z;
            _szz += weight * dir.Z * dir.Z;
            TotalWeight += weight;
            if (regionIdx < MinRegionIdx) MinRegionIdx = regionIdx;
            RegionIndices.Add(regionIdx);
        }

        public void ComputePrincipalDirection()
        {
            var (_, _, _, _, _, v2) = NonlinearFitters.EigenSymmetric3x3(_sxx, _sxy, _sxz, _syy, _syz, _szz);
            PrincipalDir = v2.Length > 0.5 ? AlignSign(v2, Representative) : Representative;
        }
    }
}
