using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Seg;

namespace Meshsmith.Core.Fit;

/// <summary>Summary of revolution/extrusion axes and monotone alignments performed by <see cref="AxialConstraintRecognizer"/>.</summary>
public sealed record AxialConstraintReport(
    int RevolutionAxesDetected,
    int ExtrusionAxesDetected,
    int RegionsAligned,
    int CoaxialSnaps,
    Vec3? DominantAxis);

/// <summary>
/// Recognizes global geometric symmetry axes — shared revolution axes on turned/barbed/flanged parts
/// and dominant extrusion axes on prismatic/extruded profiles — and snaps member primitives strictly
/// monotonically so every affected region's maximum vertex-to-surface residual stays <c>&lt;= fitTolerance</c>.
/// </summary>
public static class AxialConstraintRecognizer
{
    private static readonly Vec3[] CardinalAxes =
    {
        new(1, 0, 0),
        new(0, 1, 0),
        new(0, 0, 1)
    };

    public static (List<ClassifiedRegion> Regions, AxialConstraintReport Report) RecognizeAndAlign(
        MeshData mesh,
        IReadOnlyList<ClassifiedRegion> regions,
        double fitTolerance,
        double angleTolDeg = 1.5,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        ArgumentNullException.ThrowIfNull(regions);
        cancellationToken.ThrowIfCancellationRequested();

        var output = new List<ClassifiedRegion>(regions);
        if (output.Count == 0 || fitTolerance <= 0.0 || !double.IsFinite(fitTolerance))
            return (output, new AxialConstraintReport(0, 0, 0, 0, null));

        double angleTolRad = Math.Clamp(angleTolDeg, 0.0, 45.0) * Math.PI / 180.0;
        double sinTol = Math.Sin(angleTolRad);
        double cosTol = Math.Cos(angleTolRad);
        double diag = Math.Max(mesh.Diagonal, 1e-9);

        var regionVerts = new Vec3[]?[output.Count];
        var regionCentroids = new Vec3[output.Count];
        double totalAnalyticArea = 0.0;

        for (int i = 0; i < output.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var r = output[i];
            if (r.Primitive is FacetedPrimitive or BlendStripPrimitive || r.Triangles.Length < 2)
                continue;

            var verts = HeightSurfaceFitter.UniqueVertices(mesh, r.Triangles).ToArray();
            if (verts.Length < 3) continue;
            regionVerts[i] = verts;
            regionCentroids[i] = Vec3.Mean(verts);
            totalAnalyticArea += Math.Max(r.Area, 0.0);
        }

        int revolutionAxesDetected = 0;
        int extrusionAxesDetected = 0;
        int regionsAligned = 0;
        int coaxialSnaps = 0;

        Vec3? dominantAxis = null;
        double dominantAxisArea = -1.0;

        var alignedByRevolution = new bool[output.Count];
        var detectedRevAxes = new List<Vec3>();

        // =====================================================================
        // Pass 1: Shared Revolution Axes (Turned / Barbed / Flanged Parts)
        // =====================================================================
        var axialEntries = new List<AxialEntry>();
        for (int i = 0; i < output.Count; i++)
        {
            if (regionVerts[i] is null) continue;
            if (!TryGetAxialFeature(output[i].Primitive, regionCentroids[i], out var axis, out var localCenter, out double approxRadius, out double apexLeverArm))
                continue;

            axialEntries.Add(new AxialEntry(
                i,
                axis,
                localCenter,
                Math.Max(output[i].Area, 1e-12),
                approxRadius,
                apexLeverArm));
        }

        // Deterministic descending area order, tie-break by region index.
        axialEntries.Sort((a, b) =>
        {
            int cmp = b.Area.CompareTo(a.Area);
            return cmp != 0 ? cmp : a.RegionIdx.CompareTo(b.RegionIdx);
        });

        double baseCollinearTol = Math.Max(4.0 * fitTolerance, 1e-3 * diag);
        var usedAxial = new bool[axialEntries.Count];

        for (int seedIdx = 0; seedIdx < axialEntries.Count; seedIdx++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (usedAxial[seedIdx]) continue;

            var seed = axialEntries[seedIdx];
            var clusterIndices = new List<int> { seedIdx };
            usedAxial[seedIdx] = true;

            // Gather all axial features sharing near-parallel direction and near-collinear center line.
            for (int j = seedIdx + 1; j < axialEntries.Count; j++)
            {
                if (usedAxial[j]) continue;
                var cand = axialEntries[j];
                if (UnsignedAxisAngleRad(seed.Axis, cand.Axis) > angleTolRad) continue;

                var diff = cand.LocalCenter - seed.LocalCenter;
                double axialSep = Math.Abs(Vec3.Dot(diff, seed.Axis));
                double perpDist = (diff - seed.Axis * Vec3.Dot(diff, seed.Axis)).Length;
                double allowedPerp = baseCollinearTol + (axialSep + seed.ApexLeverArm + cand.ApexLeverArm) * sinTol * 1.35;
                if (perpDist <= allowedPerp)
                {
                    clusterIndices.Add(j);
                    usedAxial[j] = true;
                }
            }

            if (clusterIndices.Count < 2) continue;

            // Compute candidate canonical revolution axes:
            // (a) area-weighted principal eigenvector of member axes,
            // (b) total least-squares line through member centers (when axially separated),
            // (c) cardinal snap if within angleTolRad.
            var clusterMembers = clusterIndices.Select(idx => axialEntries[idx]).ToList();
            var candidateAxes = BuildRevolutionAxisCandidates(clusterMembers, angleTolRad, diag);

            RevolutionFitChoice? bestChoice = null;
            foreach (var candAxis in candidateAxes)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var choice = EvaluateRevolutionAxisCandidate(
                    output, regionVerts, regionCentroids, clusterMembers, candAxis, fitTolerance, diag, angleTolRad);
                if (choice is null) continue;

                if (bestChoice is null
                    || choice.CoaxialAccepted > bestChoice.CoaxialAccepted
                    || (choice.CoaxialAccepted == bestChoice.CoaxialAccepted
                        && choice.TotalAccepted > bestChoice.TotalAccepted)
                    || (choice.CoaxialAccepted == bestChoice.CoaxialAccepted
                        && choice.TotalAccepted == bestChoice.TotalAccepted
                        && choice.MaxResidual < bestChoice.MaxResidual - 1e-12))
                {
                    bestChoice = choice;
                }
            }

            if (bestChoice is null || bestChoice.CoaxialAccepted < 2) continue;

            revolutionAxesDetected++;
            var revAxis = CanonicalizeDirection(bestChoice.Axis);
            var revTransverse = bestChoice.SharedTransverse;
            detectedRevAxes.Add(revAxis);

            double clusterArea = 0.0;
            bool anyAxialMoved = false;
            int snappedMembers = 0;

            foreach (var snap in bestChoice.MemberSnaps)
            {
                int rIdx = snap.RegionIdx;
                clusterArea += Math.Max(output[rIdx].Area, 0.0);
                if (!snap.Accepted) continue;

                alignedByRevolution[rIdx] = true;
                if (snap.Moved)
                {
                    output[rIdx] = output[rIdx] with { Primitive = snap.Primitive };
                    regionsAligned++;
                    anyAxialMoved = true;
                }
                if (snap.IsCoaxialSnap) snappedMembers++;
            }

            if (anyAxialMoved)
                coaxialSnaps += snappedMembers;

            // Align annular / end-cap planes whose normals are parallel to revAxis.
            double maxClusterRadius = clusterMembers.Max(m => m.ApproxRadius);
            for (int rIdx = 0; rIdx < output.Count; rIdx++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (regionVerts[rIdx] is not { } verts || verts.Length < 3) continue;
                if (output[rIdx].Primitive is not PlanePrimitive pl) continue;

                var origN = pl.Normal.Normalized();
                if (Math.Abs(Vec3.Dot(origN, revAxis)) < cosTol) continue;

                // Prefer annular/cap planes sitting on or around the revolution axis envelope.
                double radialFromAxis = TransverseDistance(regionCentroids[rIdx], revTransverse, revAxis);
                if (radialFromAxis > Math.Max(maxClusterRadius * 3.0, 0.5 * diag)) continue;

                var alignedN = AlignSign(revAxis, origN);
                if (UnsignedAxisAngleRad(alignedN, origN) <= 1e-12)
                {
                    alignedByRevolution[rIdx] = true;
                    clusterArea += Math.Max(output[rIdx].Area, 0.0);
                    continue;
                }

                double origMax = MaxVertexResidual(pl, verts);
                var candPlane = pl with { Point = regionCentroids[rIdx], Normal = alignedN };
                EvaluateResiduals(candPlane, verts, out double newMax, out double newMean);
                if (IsMonotoneAccepted(origMax, newMax, fitTolerance))
                {
                    output[rIdx] = output[rIdx] with
                    {
                        Primitive = candPlane with
                        {
                            FitMax = newMax,
                            FitMean = newMean,
                            SourceTriangles = output[rIdx].Triangles.Length
                        }
                    };
                    alignedByRevolution[rIdx] = true;
                    regionsAligned++;
                    clusterArea += Math.Max(output[rIdx].Area, 0.0);
                }
            }

            if (clusterArea > dominantAxisArea)
            {
                dominantAxisArea = clusterArea;
                dominantAxis = revAxis;
            }
        }

        // =====================================================================
        // Pass 2: Dominant Extrusion Axes (Extruded Profiles)
        // =====================================================================
        var planeIndices = new List<int>();
        var cylIndices = new List<int>();
        for (int i = 0; i < output.Count; i++)
        {
            if (regionVerts[i] is null) continue;
            if (output[i].Primitive is PlanePrimitive) planeIndices.Add(i);
            else if (output[i].Primitive is CylinderPrimitive) cylIndices.Add(i);
        }

        if (planeIndices.Count >= 2)
        {
            // Sort planes by descending area so top walls deterministically seed cross-products.
            planeIndices.Sort((a, b) =>
            {
                int cmp = output[b].Area.CompareTo(output[a].Area);
                return cmp != 0 ? cmp : a.CompareTo(b);
            });

            var rawSeeds = new List<Vec3>();
            void AddSeedDir(Vec3 raw)
            {
                var u = raw.Normalized();
                if (u.Length < 0.5) return;
                var canon = CanonicalizeDirection(u);
                for (int k = 0; k < rawSeeds.Count; k++)
                    if (UnsignedAxisAngleRad(rawSeeds[k], canon) <= angleTolRad * 0.5) return;
                rawSeeds.Add(canon);
            }

            // Pairwise cross-products of top non-parallel planar walls.
            int topWallCount = Math.Min(planeIndices.Count, 32);
            for (int i = 0; i < topWallCount; i++)
            {
                var ni = ((PlanePrimitive)output[planeIndices[i]].Primitive).Normal.Normalized();
                for (int j = i + 1; j < topWallCount; j++)
                {
                    var nj = ((PlanePrimitive)output[planeIndices[j]].Primitive).Normal.Normalized();
                    if (Math.Abs(Vec3.Dot(ni, nj)) > 0.985) continue; // ~10 deg separation
                    AddSeedDir(Vec3.Cross(ni, nj));
                }
            }

            foreach (int ci in cylIndices)
                AddSeedDir(((CylinderPrimitive)output[ci].Primitive).Axis);

            foreach (var rev in detectedRevAxes)
                AddSeedDir(rev);

            // Evaluate candidate extrusion axes by supported wall + profile cylinder + cap area.
            var extCandidates = new List<(Vec3 Axis, double Score, List<int> Walls, List<int> Caps, List<int> Cyls)>();
            double minExtrusionArea = Math.Max(totalAnalyticArea * 0.10, 1e-9);

            foreach (var seed in rawSeeds)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var walls = new List<int>();
                var caps = new List<int>();
                var parallelCyls = new List<int>();

                double wallArea = 0.0, capArea = 0.0, cylArea = 0.0;
                foreach (int pi in planeIndices)
                {
                    var n = ((PlanePrimitive)output[pi].Primitive).Normal.Normalized();
                    double absDot = Math.Abs(Vec3.Dot(n, seed));
                    if (absDot <= sinTol)
                    {
                        walls.Add(pi);
                        wallArea += Math.Max(output[pi].Area, 0.0);
                    }
                    else if (absDot >= cosTol)
                    {
                        caps.Add(pi);
                        capArea += Math.Max(output[pi].Area, 0.0);
                    }
                }

                foreach (int ci in cylIndices)
                {
                    var a = ((CylinderPrimitive)output[ci].Primitive).Axis.Normalized();
                    if (Math.Abs(Vec3.Dot(a, seed)) >= cosTol)
                    {
                        parallelCyls.Add(ci);
                        cylArea += Math.Max(output[ci].Area, 0.0);
                    }
                }

                if (walls.Count < 2) continue;

                // Require either >= 2 non-parallel wall normal directions OR >= 1 parallel cylinder
                // so the extrusion direction is geometrically well-determined.
                bool hasIndependentWalls = false;
                for (int a = 0; a < walls.Count && !hasIndependentWalls; a++)
                {
                    var na = ((PlanePrimitive)output[walls[a]].Primitive).Normal.Normalized();
                    for (int b = a + 1; b < walls.Count; b++)
                    {
                        var nb = ((PlanePrimitive)output[walls[b]].Primitive).Normal.Normalized();
                        if (Math.Abs(Vec3.Dot(na, nb)) < 0.985)
                        {
                            hasIndependentWalls = true;
                            break;
                        }
                    }
                }
                if (!hasIndependentWalls && parallelCyls.Count == 0) continue;

                double supportArea = wallArea + cylArea + capArea;
                if (supportArea < minExtrusionArea) continue;

                // Solve simultaneous weighted least-squares extrusion direction:
                // minimize sum_walls w*(n·e)^2 + sum_caps,cyls w*(1 - (n·e)^2).
                var refinedAxis = SolveCanonicalExtrusionAxis(output, walls, caps, parallelCyls, seed, angleTolRad);
                extCandidates.Add((CanonicalizeDirection(refinedAxis), supportArea, walls, caps, parallelCyls));
            }

            // Pick the dominant extrusion axis (and any distinct secondary orthogonal extrusion axis if applicable).
            extCandidates.Sort((a, b) =>
            {
                int cmp = b.Score.CompareTo(a.Score);
                if (cmp != 0) return cmp;
                cmp = a.Axis.X.CompareTo(b.Axis.X);
                if (cmp != 0) return cmp;
                cmp = a.Axis.Y.CompareTo(b.Axis.Y);
                if (cmp != 0) return cmp;
                return a.Axis.Z.CompareTo(b.Axis.Z);
            });

            if (extCandidates.Count > 0)
            {
                var best = extCandidates[0];
                var extAxis = best.Axis;

                // If a revolution axis already shares this exact direction within angleTolRad, reuse its canonical axis.
                foreach (var rev in detectedRevAxes)
                {
                    if (UnsignedAxisAngleRad(rev, extAxis) <= angleTolRad)
                    {
                        extAxis = rev;
                        break;
                    }
                }

                // Try cardinal snap if within angleTolRad and at least as many members pass monotone check.
                var cardinalTarget = TryPickCardinalSnap(extAxis, angleTolRad);
                if (cardinalTarget is { } cardAxis)
                {
                    int passRaw = CountExtrusionPassingMembers(output, regionVerts, regionCentroids, best.Walls, best.Caps, best.Cyls, extAxis, fitTolerance, diag);
                    int passCard = CountExtrusionPassingMembers(output, regionVerts, regionCentroids, best.Walls, best.Caps, best.Cyls, cardAxis, fitTolerance, diag);
                    if (passCard >= passRaw)
                        extAxis = CanonicalizeDirection(cardAxis);
                }

                extrusionAxesDetected++;
                if (best.Score > dominantAxisArea)
                {
                    dominantAxisArea = best.Score;
                    dominantAxis = extAxis;
                }

                // Snap wall planes strictly orthogonal to extAxis.
                foreach (int rIdx in best.Walls)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (alignedByRevolution[rIdx] || regionVerts[rIdx] is not { } verts) continue;
                    var pl = (PlanePrimitive)output[rIdx].Primitive;
                    var origN = pl.Normal.Normalized();
                    var orthoN = (origN - extAxis * Vec3.Dot(origN, extAxis)).Normalized();
                    if (orthoN.Length < 0.5 || UnsignedAxisAngleRad(orthoN, origN) <= 1e-12) continue;

                    double origMax = MaxVertexResidual(pl, verts);
                    var cand = pl with { Point = regionCentroids[rIdx], Normal = orthoN };
                    EvaluateResiduals(cand, verts, out double newMax, out double newMean);
                    if (IsMonotoneAccepted(origMax, newMax, fitTolerance))
                    {
                        output[rIdx] = output[rIdx] with
                        {
                            Primitive = cand with
                            {
                                FitMax = newMax,
                                FitMean = newMean,
                                SourceTriangles = output[rIdx].Triangles.Length
                            }
                        };
                        regionsAligned++;
                    }
                }

                // Snap cap planes strictly parallel to extAxis.
                foreach (int rIdx in best.Caps)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (alignedByRevolution[rIdx] || regionVerts[rIdx] is not { } verts) continue;
                    var pl = (PlanePrimitive)output[rIdx].Primitive;
                    var origN = pl.Normal.Normalized();
                    var parN = AlignSign(extAxis, origN);
                    if (UnsignedAxisAngleRad(parN, origN) <= 1e-12) continue;

                    double origMax = MaxVertexResidual(pl, verts);
                    var cand = pl with { Point = regionCentroids[rIdx], Normal = parN };
                    EvaluateResiduals(cand, verts, out double newMax, out double newMean);
                    if (IsMonotoneAccepted(origMax, newMax, fitTolerance))
                    {
                        output[rIdx] = output[rIdx] with
                        {
                            Primitive = cand with
                            {
                                FitMax = newMax,
                                FitMean = newMean,
                                SourceTriangles = output[rIdx].Triangles.Length
                            }
                        };
                        regionsAligned++;
                    }
                }

                // Snap profile cylinders strictly parallel to extAxis (when not already aligned by revolution pass).
                foreach (int rIdx in best.Cyls)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (alignedByRevolution[rIdx] || regionVerts[rIdx] is not { } verts || verts.Length < 6) continue;
                    var cyl = (CylinderPrimitive)output[rIdx].Primitive;
                    var origA = cyl.Axis.Normalized();
                    var parA = AlignSign(extAxis, origA);
                    if (UnsignedAxisAngleRad(parA, origA) <= 1e-12) continue;

                    double origMax = MaxVertexResidual(cyl, verts);
                    if (!NonlinearFitters.TryCircleOnAxis(verts, regionCentroids[rIdx], parA, diag, out var anchor, out double r, out _))
                        continue;
                    if (Math.Abs(r - cyl.Radius) > Math.Max(0.05 * cyl.Radius, 4.0 * fitTolerance))
                        continue;

                    var cand = cyl with { PointOnAxis = anchor, Axis = parA, Radius = r };
                    EvaluateResiduals(cand, verts, out double newMax, out double newMean);
                    if (IsMonotoneAccepted(origMax, newMax, fitTolerance))
                    {
                        output[rIdx] = output[rIdx] with
                        {
                            Primitive = cand with
                            {
                                FitMax = newMax,
                                FitMean = newMean,
                                SourceTriangles = output[rIdx].Triangles.Length
                            }
                        };
                        regionsAligned++;
                    }
                }
            }
        }

        return (output, new AxialConstraintReport(
            revolutionAxesDetected,
            extrusionAxesDetected,
            regionsAligned,
            coaxialSnaps,
            dominantAxis));
    }

    private readonly record struct AxialEntry(
        int RegionIdx,
        Vec3 Axis,
        Vec3 LocalCenter,
        double Area,
        double ApproxRadius,
        double ApexLeverArm);

    private readonly record struct MemberSnapOutcome(
        int RegionIdx,
        bool Accepted,
        bool Moved,
        bool IsCoaxialSnap,
        Primitive Primitive,
        double MaxErr);

    private sealed record RevolutionFitChoice(
        Vec3 Axis,
        Vec3 SharedTransverse,
        List<MemberSnapOutcome> MemberSnaps,
        int CoaxialAccepted,
        int TotalAccepted,
        double MaxResidual);

    private static List<Vec3> BuildRevolutionAxisCandidates(
        List<AxialEntry> members, double angleTolRad, double diag)
    {
        var candidates = new List<Vec3>(4);
        void AddCand(Vec3 dir)
        {
            var u = dir.Normalized();
            if (u.Length < 0.5) return;
            var canon = CanonicalizeDirection(u);
            for (int i = 0; i < candidates.Count; i++)
                if (UnsignedAxisAngleRad(candidates[i], canon) < 1e-6) return;
            candidates.Add(canon);
        }

        // 1) Area-weighted principal axis of member axes.
        double sxx = 0, sxy = 0, sxz = 0, syy = 0, syz = 0, szz = 0;
        foreach (var m in members)
        {
            double w = m.Area;
            var a = m.Axis;
            sxx += w * a.X * a.X;
            sxy += w * a.X * a.Y;
            sxz += w * a.X * a.Z;
            syy += w * a.Y * a.Y;
            syz += w * a.Y * a.Z;
            szz += w * a.Z * a.Z;
        }
        var (_, _, _, _, _, principalAxis) = NonlinearFitters.EigenSymmetric3x3(sxx, sxy, sxz, syy, syz, szz);
        if (principalAxis.Length < 0.5) principalAxis = members[0].Axis;
        AddCand(principalAxis);

        // 2) Area-weighted total least-squares line through member local centers (when axially spread).
        double totalW = 0;
        var meanC = Vec3.Zero;
        foreach (var m in members)
        {
            meanC += m.LocalCenter * m.Area;
            totalW += m.Area;
        }
        meanC /= Math.Max(totalW, 1e-12);

        double cxx = 0, cxy = 0, cxz = 0, cyy = 0, cyz = 0, czz = 0;
        double minT = double.MaxValue, maxT = double.MinValue;
        foreach (var m in members)
        {
            var d = m.LocalCenter - meanC;
            double t = Vec3.Dot(d, principalAxis);
            if (t < minT) minT = t;
            if (t > maxT) maxT = t;
            double w = m.Area;
            cxx += w * d.X * d.X;
            cxy += w * d.X * d.Y;
            cxz += w * d.X * d.Z;
            cyy += w * d.Y * d.Y;
            cyz += w * d.Y * d.Z;
            czz += w * d.Z * d.Z;
        }
        if (maxT - minT > 0.02 * diag)
        {
            var (_, _, _, _, _, lineAxis) = NonlinearFitters.EigenSymmetric3x3(cxx, cxy, cxz, cyy, cyz, czz);
            if (lineAxis.Length > 0.5 && UnsignedAxisAngleRad(lineAxis, principalAxis) <= angleTolRad)
                AddCand(lineAxis);
        }

        // 3) Cardinal axis snap if within angleTolRad.
        if (TryPickCardinalSnap(principalAxis, angleTolRad) is { } card)
            AddCand(card);

        return candidates;
    }

    private static RevolutionFitChoice? EvaluateRevolutionAxisCandidate(
        List<ClassifiedRegion> output,
        Vec3[]?[] regionVerts,
        Vec3[] regionCentroids,
        List<AxialEntry> members,
        Vec3 axis,
        double fitTolerance,
        double diag,
        double angleTolRad)
    {
        var (e1, e2) = Fitters.Basis(axis);

        // Compute area-weighted transverse center in the plane perpendicular to axis,
        // re-centering every cylinder, cone, and torus directly from its mesh vertices onto `axis`
        // so perturbed initial axes (and distant cone apices) never bias the shared center.
        double uSum = 0, vSum = 0, wSum = 0;
        foreach (var m in members)
        {
            var c = m.LocalCenter;
            var verts = regionVerts[m.RegionIdx];
            if (verts is not null && verts.Length >= 6)
            {
                switch (output[m.RegionIdx].Primitive)
                {
                    case CylinderPrimitive:
                        if (NonlinearFitters.TryCircleOnAxis(verts, regionCentroids[m.RegionIdx], axis, diag, out var cylC, out _, out _))
                            c = cylC;
                        break;

                    case ConePrimitive:
                        var coneOnAxis = NonlinearFitters.RefineConeFixedAxis4Dof(verts, axis, diag);
                        if (coneOnAxis is not null)
                            c = coneOnAxis.Anchor;
                        break;

                    case TorusPrimitive t when verts.Length >= 12:
                        var torOnAxis = NonlinearFitters.RefineTorusFixedAxis5Dof(
                            verts, t.PointOnAxis, AlignSign(axis, t.Axis), t.MajorRadius, t.MinorRadius, diag);
                        if (torOnAxis is not null)
                            c = torOnAxis.PointOnAxis;
                        break;
                }
            }
            uSum += m.Area * Vec3.Dot(c, e1);
            vSum += m.Area * Vec3.Dot(c, e2);
            wSum += m.Area;
        }

        if (wSum <= 0.0) return null;
        var sharedTransverse = e1 * (uSum / wSum) + e2 * (vSum / wSum);

        var outcomes = new List<MemberSnapOutcome>(members.Count);
        int coaxialAccepted = 0;
        int totalAccepted = 0;
        double worstErr = 0.0;

        foreach (var m in members)
        {
            int rIdx = m.RegionIdx;
            var verts = regionVerts[rIdx];
            if (verts is null || verts.Length < 3) continue;

            var origPrim = output[rIdx].Primitive;
            double origMax = MaxVertexResidual(origPrim, verts);

            // Preserve already-coaxial members untouched (byte-identical PointOnAxis / Radius)
            // so clean CAD parts never drift from purely axial re-anchoring along an invariant axis.
            if (IsAlreadyCoaxial(origPrim, sharedTransverse, axis))
            {
                outcomes.Add(new MemberSnapOutcome(rIdx, Accepted: true, Moved: false, IsCoaxialSnap: true, origPrim, origMax));
                coaxialAccepted++;
                totalAccepted++;
                if (origMax > worstErr) worstErr = origMax;
                continue;
            }

            // First attempt full coaxial snap onto the exact line (sharedTransverse, axis).
            var coaxialCand = RefitOnFixedAxisLine(origPrim, sharedTransverse, axis, verts, regionCentroids[rIdx], diag);
            if (coaxialCand is not null)
            {
                EvaluateResiduals(coaxialCand, verts, out double newMax, out double newMean);
                if (IsMonotoneAccepted(origMax, newMax, fitTolerance))
                {
                    bool moved = HasAxialMoved(origPrim, coaxialCand, sharedTransverse, axis);
                    var stamped = coaxialCand with
                    {
                        FitMax = newMax,
                        FitMean = newMean,
                        SourceTriangles = output[rIdx].Triangles.Length
                    };
                    outcomes.Add(new MemberSnapOutcome(rIdx, Accepted: true, moved, IsCoaxialSnap: true, stamped, newMax));
                    coaxialAccepted++;
                    totalAccepted++;
                    if (newMax > worstErr) worstErr = newMax;
                    continue;
                }
            }

            // Fallback: direction-only alignment keeping transverse center free (strictly monotone).
            var dirCand = RefitFixedDirectionOnly(origPrim, axis, verts, regionCentroids[rIdx], diag, fitTolerance, angleTolRad);
            if (dirCand is not null)
            {
                EvaluateResiduals(dirCand, verts, out double newMax, out double newMean);
                if (IsMonotoneAccepted(origMax, newMax, fitTolerance))
                {
                    bool moved = HasAxialMoved(origPrim, dirCand, sharedTransverse, axis);
                    var stamped = dirCand with
                    {
                        FitMax = newMax,
                        FitMean = newMean,
                        SourceTriangles = output[rIdx].Triangles.Length
                    };
                    outcomes.Add(new MemberSnapOutcome(rIdx, Accepted: true, moved, IsCoaxialSnap: false, stamped, newMax));
                    totalAccepted++;
                    if (newMax > worstErr) worstErr = newMax;
                    continue;
                }
            }

            outcomes.Add(new MemberSnapOutcome(rIdx, Accepted: false, Moved: false, IsCoaxialSnap: false, origPrim, origMax));
        }

        if (coaxialAccepted < 2) return null;
        return new RevolutionFitChoice(axis, sharedTransverse, outcomes, coaxialAccepted, totalAccepted, worstErr);
    }

    private static Primitive? RefitOnFixedAxisLine(
        Primitive prim, Vec3 sharedTransverse, Vec3 canonAxis, Vec3[] verts, Vec3 centroid, double diag)
    {
        switch (prim)
        {
            case CylinderPrimitive c:
            {
                var axis = AlignSign(canonAxis, c.Axis);
                var ptOnAxis = sharedTransverse + canonAxis * Vec3.Dot(centroid, canonAxis);
                double sumR = 0.0;
                for (int i = 0; i < verts.Length; i++)
                {
                    var d = verts[i] - ptOnAxis;
                    sumR += (d - axis * Vec3.Dot(d, axis)).Length;
                }
                double r = sumR / verts.Length;
                if (!double.IsFinite(r) || r < 1e-6 || r > 10.0 * diag) return null;
                return c with { PointOnAxis = ptOnAxis, Axis = axis, Radius = r };
            }

            case ConePrimitive k:
            {
                var axis = AlignSign(canonAxis, k.Axis);
                var origin = sharedTransverse + canonAxis * Vec3.Dot(centroid, canonAxis);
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
                if (!double.IsFinite(r0) || !double.IsFinite(slope) || r0 <= 1e-6 || Math.Abs(slope) < 1e-4)
                    return null;

                double halfAngle = Math.Atan(Math.Abs(slope));
                if (halfAngle < 1e-3 || halfAngle > 1.4835) return null;
                var intoConeAxis = slope >= 0.0 ? axis : -axis;
                var apex = origin - intoConeAxis * (r0 / Math.Abs(slope));
                if (!apex.IsFinite) return null;
                return k with { Apex = apex, Axis = intoConeAxis, HalfAngle = halfAngle };
            }

            case TorusPrimitive t:
            {
                return RefineTorusOnFixedLine3Dof(t, sharedTransverse, canonAxis, verts, diag);
            }

            default:
                return null;
        }
    }

    /// <summary>
    /// 3-DOF damped Gauss-Newton refinement of <c>(z0, MajorRadius, MinorRadius)</c> for a torus
    /// constrained to a fixed revolution axis line <c>sharedTransverse + s * canonAxis</c>.
    /// </summary>
    private static TorusPrimitive? RefineTorusOnFixedLine3Dof(
        TorusPrimitive torus, Vec3 sharedTransverse, Vec3 canonAxis, Vec3[] verts, double diag)
    {
        var axis = AlignSign(canonAxis, torus.Axis);
        double z0 = Vec3.Dot(torus.PointOnAxis, canonAxis);
        double majorR = torus.MajorRadius;
        double minorR = torus.MinorRadius;

        double ComputeSse(double zVal, double rMaj, double rMin)
        {
            var c = sharedTransverse + canonAxis * zVal;
            double sse = 0.0;
            for (int i = 0; i < verts.Length; i++)
            {
                var d = verts[i] - c;
                double z = Vec3.Dot(d, canonAxis);
                double rho = (d - canonAxis * z).Length;
                double err = Math.Sqrt((rho - rMaj) * (rho - rMaj) + z * z) - rMin;
                sse += err * err;
            }
            return sse;
        }

        double curSse = ComputeSse(z0, majorR, minorR);
        if (!double.IsFinite(curSse)) return null;

        double lambda = 1e-5;
        var h = new double[3, 3];
        var g = new double[3];

        for (int iter = 0; iter < 30; iter++)
        {
            Array.Clear(h);
            Array.Clear(g);
            var c = sharedTransverse + canonAxis * z0;
            int valid = 0;

            for (int i = 0; i < verts.Length; i++)
            {
                var d = verts[i] - c;
                double z = Vec3.Dot(d, canonAxis);
                double rho = (d - canonAxis * z).Length;
                double w = rho - majorR;
                double s = Math.Sqrt(w * w + z * z);
                if (s < 1e-12) continue;

                double res = s - minorR;
                double j0 = -z / s;     // d/dz0
                double j1 = -w / s;     // d/dR
                double j2 = -1.0;       // d/dr

                g[0] += j0 * res; g[1] += j1 * res; g[2] += j2 * res;
                h[0, 0] += j0 * j0; h[0, 1] += j0 * j1; h[0, 2] += j0 * j2;
                h[1, 1] += j1 * j1; h[1, 2] += j1 * j2;
                h[2, 2] += j2 * j2;
                valid++;
            }
            if (valid < 3) break;
            h[1, 0] = h[0, 1]; h[2, 0] = h[0, 2]; h[2, 1] = h[1, 2];

            bool accepted = false;
            for (int attempt = 0; attempt < 10; attempt++)
            {
                var a = (double[,])h.Clone();
                for (int k = 0; k < 3; k++) a[k, k] += lambda * Math.Max(a[k, k], 1.0);
                if (!Fitters.Solve(a, new[] { -g[0], -g[1], -g[2] }, out var delta))
                {
                    lambda *= 10.0;
                    continue;
                }

                double step = Math.Sqrt(delta[0] * delta[0] + delta[1] * delta[1] + delta[2] * delta[2]);
                if (step < 1e-12) { accepted = true; iter = 30; break; }

                double zNew = z0 + delta[0];
                double rMajNew = majorR + delta[1];
                double rMinNew = minorR + delta[2];
                if (!double.IsFinite(zNew) || !double.IsFinite(rMajNew) || !double.IsFinite(rMinNew)
                    || rMajNew < 1e-6 || rMajNew > 10.0 * diag
                    || rMinNew < 1e-6 || rMinNew > diag
                    || rMinNew >= 0.88 * rMajNew)
                {
                    lambda *= 10.0;
                    continue;
                }

                double sseNew = ComputeSse(zNew, rMajNew, rMinNew);
                if (double.IsFinite(sseNew) && sseNew < curSse)
                {
                    double imp = curSse - sseNew;
                    z0 = zNew; majorR = rMajNew; minorR = rMinNew; curSse = sseNew;
                    lambda = Math.Max(lambda * 0.3, 1e-12);
                    accepted = true;
                    if (imp <= 1e-12 * Math.Max(curSse, 1e-12)) iter = 30;
                    break;
                }
                lambda *= 10.0;
            }
            if (!accepted) break;
        }

        return torus with
        {
            PointOnAxis = sharedTransverse + canonAxis * z0,
            Axis = axis,
            MajorRadius = majorR,
            MinorRadius = minorR
        };
    }

    private static Primitive? RefitFixedDirectionOnly(
        Primitive prim, Vec3 fixedDir, Vec3[] verts, Vec3 centroid, double diag, double fitTolerance, double angleTolRad)
    {
        switch (prim)
        {
            case CylinderPrimitive c:
                if (verts.Length < 6) return null;
                var alignedA = AlignSign(fixedDir, c.Axis);
                if (!NonlinearFitters.TryCircleOnAxis(verts, centroid, alignedA, diag, out var anchor, out double r, out _))
                    return null;
                if (Math.Abs(r - c.Radius) > Math.Max(0.05 * c.Radius, 4.0 * fitTolerance))
                    return null;
                return c with { PointOnAxis = anchor, Axis = alignedA, Radius = r };

            case ConePrimitive k:
                if (verts.Length < 6) return null;
                var cone = NonlinearFitters.RefineConeFixedAxis4Dof(verts, AlignSign(fixedDir, k.Axis), diag)?.ToConePrimitive();
                if (cone is null) return null;
                if (Math.Abs(cone.HalfAngle - k.HalfAngle) > Math.Max(2.0 * angleTolRad, 0.03))
                    return null;
                var axis = Vec3.Dot(centroid - cone.Apex, cone.Axis) >= 0.0 ? cone.Axis : -cone.Axis;
                return cone with { Axis = axis };

            case TorusPrimitive t:
                if (verts.Length < 12) return null;
                return NonlinearFitters.RefineTorusFixedAxis5Dof(
                    verts, t.PointOnAxis, AlignSign(fixedDir, t.Axis), t.MajorRadius, t.MinorRadius, diag);

            default:
                return null;
        }
    }

    private static Vec3 SolveCanonicalExtrusionAxis(
        List<ClassifiedRegion> output,
        List<int> walls,
        List<int> caps,
        List<int> parallelCyls,
        Vec3 fallbackSeed,
        double angleTolRad)
    {
        // M = sum_walls w*(n*n^T) + sum_caps,cyls w*(I - n*n^T); smallest eigenvector is optimal e.
        double mxx = 0, mxy = 0, mxz = 0, myy = 0, myz = 0, mzz = 0;

        foreach (int wi in walls)
        {
            double w = Math.Max(output[wi].Area, 1e-12);
            var n = ((PlanePrimitive)output[wi].Primitive).Normal.Normalized();
            mxx += w * n.X * n.X;
            mxy += w * n.X * n.Y;
            mxz += w * n.X * n.Z;
            myy += w * n.Y * n.Y;
            myz += w * n.Y * n.Z;
            mzz += w * n.Z * n.Z;
        }

        void AddParallel(Vec3 d, double w)
        {
            mxx += w * (1.0 - d.X * d.X);
            mxy -= w * d.X * d.Y;
            mxz -= w * d.X * d.Z;
            myy += w * (1.0 - d.Y * d.Y);
            myz -= w * d.Y * d.Z;
            mzz += w * (1.0 - d.Z * d.Z);
        }

        foreach (int ci in caps)
            AddParallel(((PlanePrimitive)output[ci].Primitive).Normal.Normalized(), Math.Max(output[ci].Area, 1e-12));

        foreach (int ci in parallelCyls)
            AddParallel(((CylinderPrimitive)output[ci].Primitive).Axis.Normalized(), Math.Max(output[ci].Area, 1e-12));

        var (_, _, _, v0, _, _) = NonlinearFitters.EigenSymmetric3x3(mxx, mxy, mxz, myy, myz, mzz);
        if (v0.Length > 0.5 && UnsignedAxisAngleRad(v0, fallbackSeed) <= angleTolRad * 1.5)
            return AlignSign(v0, fallbackSeed);

        return fallbackSeed;
    }

    private static int CountExtrusionPassingMembers(
        List<ClassifiedRegion> output,
        Vec3[]?[] regionVerts,
        Vec3[] regionCentroids,
        List<int> walls,
        List<int> caps,
        List<int> cyls,
        Vec3 extAxis,
        double fitTolerance,
        double diag)
    {
        int passed = 0;
        foreach (int rIdx in walls)
        {
            var verts = regionVerts[rIdx];
            if (verts is null) continue;
            var pl = (PlanePrimitive)output[rIdx].Primitive;
            var orthoN = (pl.Normal - extAxis * Vec3.Dot(pl.Normal, extAxis)).Normalized();
            if (orthoN.Length < 0.5) continue;
            var cand = pl with { Point = regionCentroids[rIdx], Normal = orthoN };
            if (MaxVertexResidual(cand, verts) <= fitTolerance) passed++;
        }

        foreach (int rIdx in caps)
        {
            var verts = regionVerts[rIdx];
            if (verts is null) continue;
            var pl = (PlanePrimitive)output[rIdx].Primitive;
            var cand = pl with { Point = regionCentroids[rIdx], Normal = AlignSign(extAxis, pl.Normal) };
            if (MaxVertexResidual(cand, verts) <= fitTolerance) passed++;
        }

        foreach (int rIdx in cyls)
        {
            var verts = regionVerts[rIdx];
            if (verts is null || verts.Length < 6) continue;
            var cyl = (CylinderPrimitive)output[rIdx].Primitive;
            var parA = AlignSign(extAxis, cyl.Axis);
            if (!NonlinearFitters.TryCircleOnAxis(verts, regionCentroids[rIdx], parA, diag, out var anchor, out double r, out _))
                continue;
            var cand = cyl with { PointOnAxis = anchor, Axis = parA, Radius = r };
            if (MaxVertexResidual(cand, verts) <= fitTolerance) passed++;
        }
        return passed;
    }

    private static bool TryGetAxialFeature(
        Primitive prim, Vec3 centroid, out Vec3 axis, out Vec3 localCenter, out double approxRadius, out double apexLeverArm)
    {
        switch (prim)
        {
            case CylinderPrimitive c:
                axis = c.Axis.Normalized();
                if (axis.Length < 0.5) { localCenter = Vec3.Zero; approxRadius = 0; apexLeverArm = 0; return false; }
                localCenter = c.PointOnAxis + axis * Vec3.Dot(centroid - c.PointOnAxis, axis);
                approxRadius = c.Radius;
                apexLeverArm = 0.0;
                return true;

            case ConePrimitive k:
                axis = k.Axis.Normalized();
                if (axis.Length < 0.5) { localCenter = Vec3.Zero; approxRadius = 0; apexLeverArm = 0; return false; }
                double z = Vec3.Dot(centroid - k.Apex, axis);
                localCenter = k.Apex + axis * z;
                approxRadius = Math.Abs(z) * Math.Tan(k.HalfAngle);
                apexLeverArm = Math.Abs(z);
                return true;

            case TorusPrimitive t:
                axis = t.Axis.Normalized();
                if (axis.Length < 0.5) { localCenter = Vec3.Zero; approxRadius = 0; apexLeverArm = 0; return false; }
                localCenter = t.PointOnAxis;
                approxRadius = t.MajorRadius + t.MinorRadius;
                apexLeverArm = 0.0;
                return true;

            default:
                axis = Vec3.Zero;
                localCenter = Vec3.Zero;
                approxRadius = 0.0;
                apexLeverArm = 0.0;
                return false;
        }
    }

    private static bool IsAlreadyCoaxial(Primitive prim, Vec3 sharedTransverse, Vec3 axis)
    {
        switch (prim)
        {
            case CylinderPrimitive c:
                return UnsignedAxisAngleRad(c.Axis.Normalized(), axis) <= 1e-12
                    && TransverseDistance(c.PointOnAxis, sharedTransverse, axis) <= 1e-12;

            case ConePrimitive k:
                return UnsignedAxisAngleRad(k.Axis.Normalized(), axis) <= 1e-12
                    && TransverseDistance(k.Apex, sharedTransverse, axis) <= 1e-12;

            case TorusPrimitive t:
                return UnsignedAxisAngleRad(t.Axis.Normalized(), axis) <= 1e-12
                    && TransverseDistance(t.PointOnAxis, sharedTransverse, axis) <= 1e-12;

            default:
                return false;
        }
    }

    private static bool HasAxialMoved(Primitive orig, Primitive cand, Vec3 sharedTransverse, Vec3 axis)
    {
        switch (orig)
        {
            case CylinderPrimitive c0 when cand is CylinderPrimitive c1:
                if (UnsignedAxisAngleRad(c0.Axis.Normalized(), c1.Axis.Normalized()) > 1e-12) return true;
                // Cylinder PointOnAxis is invariant along Axis: compare only transverse displacement.
                if (TransverseDistance(c0.PointOnAxis - c1.PointOnAxis, Vec3.Zero, axis) > 1e-12) return true;
                return Math.Abs(c0.Radius - c1.Radius) > 1e-12;

            case ConePrimitive k0 when cand is ConePrimitive k1:
                if (UnsignedAxisAngleRad(k0.Axis.Normalized(), k1.Axis.Normalized()) > 1e-12) return true;
                if ((k0.Apex - k1.Apex).Length > 1e-12) return true;
                return Math.Abs(k0.HalfAngle - k1.HalfAngle) > 1e-12;

            case TorusPrimitive t0 when cand is TorusPrimitive t1:
                if (UnsignedAxisAngleRad(t0.Axis.Normalized(), t1.Axis.Normalized()) > 1e-12) return true;
                if ((t0.PointOnAxis - t1.PointOnAxis).Length > 1e-12) return true;
                return Math.Abs(t0.MajorRadius - t1.MajorRadius) > 1e-12
                    || Math.Abs(t0.MinorRadius - t1.MinorRadius) > 1e-12;

            default:
                return false;
        }
    }

    private static Vec3? TryPickCardinalSnap(Vec3 dir, double angleTolRad)
    {
        Vec3? best = null;
        double bestAng = angleTolRad;
        foreach (var card in CardinalAxes)
        {
            double ang = UnsignedAxisAngleRad(dir, card);
            if (ang <= bestAng)
            {
                bestAng = ang;
                best = AlignSign(card, dir);
            }
        }
        return best;
    }

    private static double TransverseDistance(Vec3 p, Vec3 linePoint, Vec3 unitAxis)
    {
        var d = p - linePoint;
        return (d - unitAxis * Vec3.Dot(d, unitAxis)).Length;
    }

    private static bool IsMonotoneAccepted(double origMax, double newMax, double fitTolerance) =>
        double.IsFinite(newMax) && newMax <= fitTolerance && (origMax > fitTolerance ? newMax <= origMax : true);

    private static Vec3 CanonicalizeDirection(Vec3 d)
    {
        if (Math.Abs(d.X) > 1e-9) return d.X < 0 ? -d : d;
        if (Math.Abs(d.Y) > 1e-9) return d.Y < 0 ? -d : d;
        return d.Z < 0 ? -d : d;
    }

    private static double UnsignedAxisAngleRad(Vec3 a, Vec3 b)
    {
        double dot = Math.Abs(Math.Clamp(Vec3.Dot(a, b), -1.0, 1.0));
        double cross = Vec3.Cross(a, b).Length;
        return Math.Atan2(cross, dot);
    }

    private static Vec3 AlignSign(Vec3 dir, Vec3 reference) =>
        Vec3.Dot(dir, reference) < 0.0 ? -dir : dir;

    private static double MaxVertexResidual(Primitive prim, Vec3[] verts)
    {
        double max = 0.0;
        for (int i = 0; i < verts.Length; i++)
        {
            double d = Math.Abs(prim.DistanceTo(verts[i]));
            if (!double.IsFinite(d)) return double.NaN;
            if (d > max) max = d;
        }
        return max;
    }

    private static void EvaluateResiduals(Primitive prim, Vec3[] verts, out double maxErr, out double meanErr)
    {
        maxErr = 0.0;
        double sum = 0.0;
        for (int i = 0; i < verts.Length; i++)
        {
            double d = Math.Abs(prim.DistanceTo(verts[i]));
            if (!double.IsFinite(d))
            {
                maxErr = double.NaN;
                meanErr = double.NaN;
                return;
            }
            if (d > maxErr) maxErr = d;
            sum += d;
        }
        meanErr = verts.Length > 0 ? sum / verts.Length : 0.0;
    }
}
