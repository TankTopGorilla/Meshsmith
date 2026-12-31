using System.Globalization;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Import;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Seg;

namespace Meshsmith.Mcp;

/// <summary>
/// Offline analytic Feature Graph extractor powering <c>meshsmith_extract_features</c>.
/// Runs <see cref="MeshDnaProfiler"/>, <see cref="ScanAwarePrismaticPreprocessor"/>,
/// <see cref="PrimitiveClassifier"/> / <see cref="FastRansacSegmenter"/>,
/// <see cref="AxialConstraintRecognizer"/>, <see cref="GlobalConstraintAligner"/>, and
/// <see cref="HoleClassifier"/> over open boundary loops to emit exact CAD primitive equations
/// and detected mounting holes for CadQuery, Build123d, FreeCAD, SolidWorks, and local AI agents.
/// </summary>
public static class FeatureGraphExtractor
{
    public sealed record BoundsDto(
        double[] Min,
        double[] Max,
        double[] SizeMm,
        double DiagonalMm);

    public sealed record FeatureSummaryDto(
        int TotalRegions,
        int PlaneCount,
        int CylinderCount,
        int ConeCount,
        int TorusCount,
        int SphereCount,
        int FacetedCount,
        double AnalyticAreaShare,
        int MountingHoleCount,
        int FeatureOpeningCount);

    public sealed record PlaneFeatureDto(
        int Id,
        double[] Point,
        double[] Normal,
        double AreaMm2,
        int Triangles,
        double FitMeanMm,
        double FitMaxMm,
        double[] BoundsMin,
        double[] BoundsMax);

    public sealed record CylinderFeatureDto(
        int Id,
        double[] PointOnAxis,
        double[] Axis,
        double RadiusMm,
        double DiameterMm,
        double HeightMm,
        double AxialMin,
        double AxialMax,
        bool IsInternalBore,
        double AreaMm2,
        int Triangles,
        double FitMeanMm,
        double FitMaxMm);

    public sealed record ConeFeatureDto(
        int Id,
        double[] Apex,
        double[] Axis,
        double HalfAngleDeg,
        double HalfAngleRad,
        double AreaMm2,
        int Triangles,
        double FitMeanMm,
        double FitMaxMm);

    public sealed record TorusFeatureDto(
        int Id,
        double[] PointOnAxis,
        double[] Axis,
        double MajorRadiusMm,
        double MinorRadiusMm,
        double AreaMm2,
        int Triangles,
        double FitMeanMm,
        double FitMaxMm);

    public sealed record SphereFeatureDto(
        int Id,
        double[] Center,
        double RadiusMm,
        double DiameterMm,
        double AreaMm2,
        int Triangles,
        double FitMeanMm,
        double FitMaxMm);

    public sealed record AxialConstraintsDto(
        int RevolutionAxesDetected,
        int ExtrusionAxesDetected,
        int RegionsAligned,
        int CoaxialSnaps,
        double[]? DominantAxis);

    public sealed record GlobalAlignmentDto(
        int DirectionsAligned,
        int OrthogonalSnaps,
        int CoplanarSnaps,
        int CoaxialSnaps,
        int RejectedSnaps);

    public sealed record HoleFeatureDto(
        int Id,
        string Kind,
        double[] Center,
        double[] Normal,
        double DiameterMm,
        double Circularity,
        double PerimeterMm,
        double AreaMm2,
        int EdgeCount,
        double PlanarityRmsRatio,
        string Reason);

    public sealed record FeatureGraphReport(
        string Path,
        string Format,
        string UnitNote,
        double AppliedScale,
        int Triangles,
        int Vertices,
        BoundsDto Bounds,
        double ToleranceMm,
        bool ScanAwareApplied,
        double EstimatedNoiseMm,
        string TopologyClass,
        FeatureSummaryDto Summary,
        IReadOnlyList<PlaneFeatureDto> Planes,
        IReadOnlyList<CylinderFeatureDto> Cylinders,
        IReadOnlyList<ConeFeatureDto> Cones,
        IReadOnlyList<TorusFeatureDto> Tori,
        IReadOnlyList<SphereFeatureDto> Spheres,
        AxialConstraintsDto AxialConstraints,
        GlobalAlignmentDto GlobalAlignment,
        IReadOnlyList<HoleFeatureDto> MountingHoles,
        IReadOnlyList<HoleFeatureDto> FeatureOpenings,
        IReadOnlyList<string> Warnings);

    public static FeatureGraphReport Extract(
        string path,
        InputUnitMode unitMode = InputUnitMode.Auto,
        double? toleranceMm = null,
        bool? scanAware = null,
        CancellationToken cancellationToken = default)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(path);
        if (!File.Exists(path))
            throw new FileNotFoundException($"Mesh file not found: '{path}'.", path);

        cancellationToken.ThrowIfCancellationRequested();

        var read = MeshReaderRegistry.Read(
            path,
            new MeshReadOptions
            {
                UnitMode = unitMode,
                TreatNumbersAsMillimetres = unitMode.ToTreatAsMillimetres()
            },
            byteProgress: null,
            cancellationToken);

        double soupDiag = ComputeSoupDiagonal(read.Soup);
        var welded = MeshWelder.Weld(read.Soup, Math.Max(1e-9, 1e-6 * soupDiag));
        if (welded.TriangleCount == 0)
            throw new MeshFormatException($"'{System.IO.Path.GetFileName(path)}' produced zero valid triangles after welding.", "no triangle geometry");

        var warnings = new List<string>(read.Warnings);
        var advisory = MeshUnitAdvisor.Analyze(welded, read.Format, unitMode);
        if (advisory is not null)
            warnings.Add(advisory.Message);

        // Classify open boundary loops on the welded mesh before preprocessing modifies geometry.
        var (mountingHoles, featureOpenings) = ClassifyOpenBoundaryHoles(welded, cancellationToken);

        var profile = MeshDnaProfiler.Profile(welded, cancellationToken);
        var prep = ScanAwarePrismaticPreprocessor.Prepare(
            welded,
            profile,
            toleranceOverride: toleranceMm,
            forceScanAware: scanAware,
            cancellationToken: cancellationToken);

        var workingMesh = prep.Mesh;
        double tol = prep.EffectiveToleranceMm;

        List<ClassifiedRegion> regions;
        if (prep.Applied)
        {
            var initialRegions = PrimitiveClassifier.Classify(
                workingMesh,
                new PrimitiveClassifier.Options(tol, 12, 3),
                cancellationToken);

            double seedTotalArea = initialRegions.Sum(r => r.Area);
            var strongSeeds = new List<ClassifiedRegion>();
            foreach (var r in initialRegions)
            {
                if (r.Primitive is FacetedPrimitive) continue;
                if (r.Primitive is PlanePrimitive)
                {
                    if (r.Triangles.Length >= 64 && r.Area >= 0.04 * seedTotalArea && r.Primitive.FitMax <= tol * 0.85)
                        strongSeeds.Add(r);
                }
                else if (r.Triangles.Length >= 16 && r.Primitive.FitMax <= tol)
                {
                    strongSeeds.Add(r);
                }
            }

            var fastOpts = new FastRansacOptions(
                Tolerance: tol,
                NormalAngleToleranceDeg: 22.0,
                MinRegionTriangles: 16,
                MinAreaShare: 0.002,
                MaxRounds: 64,
                SeedsPerRound: 160);

            regions = FastRansacSegmenter.Classify(
                workingMesh,
                fastOpts,
                prep.SmoothedNormals,
                seedAnalyticRegions: strongSeeds.Count > 0 ? strongSeeds : null,
                cancellationToken: cancellationToken);
            if (regions.Count == 0)
                regions = initialRegions;
        }
        else
        {
            regions = PrimitiveClassifier.Classify(
                workingMesh,
                new PrimitiveClassifier.Options(tol, 12, 3),
                cancellationToken);
        }

        AxialConstraintReport axialReport;
        ConstraintAlignmentReport alignReport;
        if (regions.Count > 0)
        {
            (regions, axialReport) = AxialConstraintRecognizer.RecognizeAndAlign(
                workingMesh, regions, tol, cancellationToken: cancellationToken);
            (regions, alignReport) = GlobalConstraintAligner.Align(workingMesh, regions, tol);
        }
        else
        {
            axialReport = new AxialConstraintReport(0, 0, 0, 0, null);
            alignReport = new ConstraintAlignmentReport(0, 0, 0, 0, 0);
        }

        var planes = new List<PlaneFeatureDto>();
        var cylinders = new List<CylinderFeatureDto>();
        var cones = new List<ConeFeatureDto>();
        var tori = new List<TorusFeatureDto>();
        var spheres = new List<SphereFeatureDto>();
        int facetedCount = 0;

        double totalArea = 0.0;
        double analyticArea = 0.0;

        for (int i = 0; i < regions.Count; i++)
        {
            var r = regions[i];
            double area = Safe(r.Area);
            totalArea += area;

            switch (r.Primitive)
            {
                case PlanePrimitive p:
                    analyticArea += area;
                    var (pMin, pMax) = ComputeRegionBounds(workingMesh, r.Triangles);
                    planes.Add(new PlaneFeatureDto(
                        Id: planes.Count,
                        Point: ToArray(p.Point),
                        Normal: ToArray(p.Normal.Normalized()),
                        AreaMm2: area,
                        Triangles: r.Triangles.Length,
                        FitMeanMm: Safe(p.FitMean),
                        FitMaxMm: Safe(p.FitMax),
                        BoundsMin: ToArray(pMin),
                        BoundsMax: ToArray(pMax)));
                    break;

                case CylinderPrimitive c:
                    analyticArea += area;
                    var axis = c.Axis.Normalized();
                    ComputeCylinderMetrics(workingMesh, r.Triangles, c.PointOnAxis, axis,
                        out double axMin, out double axMax, out bool isInternal);
                    double radius = Safe(c.Radius);
                    cylinders.Add(new CylinderFeatureDto(
                        Id: cylinders.Count,
                        PointOnAxis: ToArray(c.PointOnAxis),
                        Axis: ToArray(axis),
                        RadiusMm: radius,
                        DiameterMm: Safe(2.0 * radius),
                        HeightMm: Safe(Math.Max(0.0, axMax - axMin)),
                        AxialMin: Safe(axMin),
                        AxialMax: Safe(axMax),
                        IsInternalBore: isInternal,
                        AreaMm2: area,
                        Triangles: r.Triangles.Length,
                        FitMeanMm: Safe(c.FitMean),
                        FitMaxMm: Safe(c.FitMax)));
                    break;

                case ConePrimitive k:
                    analyticArea += area;
                    double halfRad = Safe(k.HalfAngle);
                    cones.Add(new ConeFeatureDto(
                        Id: cones.Count,
                        Apex: ToArray(k.Apex),
                        Axis: ToArray(k.Axis.Normalized()),
                        HalfAngleDeg: Safe(halfRad * (180.0 / Math.PI)),
                        HalfAngleRad: halfRad,
                        AreaMm2: area,
                        Triangles: r.Triangles.Length,
                        FitMeanMm: Safe(k.FitMean),
                        FitMaxMm: Safe(k.FitMax)));
                    break;

                case TorusPrimitive t:
                    analyticArea += area;
                    tori.Add(new TorusFeatureDto(
                        Id: tori.Count,
                        PointOnAxis: ToArray(t.PointOnAxis),
                        Axis: ToArray(t.Axis.Normalized()),
                        MajorRadiusMm: Safe(t.MajorRadius),
                        MinorRadiusMm: Safe(t.MinorRadius),
                        AreaMm2: area,
                        Triangles: r.Triangles.Length,
                        FitMeanMm: Safe(t.FitMean),
                        FitMaxMm: Safe(t.FitMax)));
                    break;

                case SpherePrimitive s:
                    analyticArea += area;
                    double sr = Safe(s.Radius);
                    spheres.Add(new SphereFeatureDto(
                        Id: spheres.Count,
                        Center: ToArray(s.Center),
                        RadiusMm: sr,
                        DiameterMm: Safe(2.0 * sr),
                        AreaMm2: area,
                        Triangles: r.Triangles.Length,
                        FitMeanMm: Safe(s.FitMean),
                        FitMaxMm: Safe(s.FitMax)));
                    break;

                default:
                    facetedCount++;
                    break;
            }
        }

        // Order features deterministically by descending surface area for CAD script readability.
        planes.Sort((a, b) => b.AreaMm2.CompareTo(a.AreaMm2));
        cylinders.Sort((a, b) => b.AreaMm2.CompareTo(a.AreaMm2));
        cones.Sort((a, b) => b.AreaMm2.CompareTo(a.AreaMm2));
        tori.Sort((a, b) => b.AreaMm2.CompareTo(a.AreaMm2));
        spheres.Sort((a, b) => b.AreaMm2.CompareTo(a.AreaMm2));

        var (bMin, bMax) = workingMesh.Bounds();
        var size = bMax - bMin;

        var summary = new FeatureSummaryDto(
            TotalRegions: regions.Count,
            PlaneCount: planes.Count,
            CylinderCount: cylinders.Count,
            ConeCount: cones.Count,
            TorusCount: tori.Count,
            SphereCount: spheres.Count,
            FacetedCount: facetedCount,
            AnalyticAreaShare: totalArea > 1e-12 ? Safe(analyticArea / totalArea) : 0.0,
            MountingHoleCount: mountingHoles.Count,
            FeatureOpeningCount: featureOpenings.Count);

        return new FeatureGraphReport(
            Path: path,
            Format: read.Format,
            UnitNote: read.UnitNote,
            AppliedScale: Safe(read.AppliedScale),
            Triangles: workingMesh.TriangleCount,
            Vertices: workingMesh.Vertices.Length,
            Bounds: new BoundsDto(
                Min: ToArray(bMin),
                Max: ToArray(bMax),
                SizeMm: ToArray(size),
                DiagonalMm: Safe(workingMesh.Diagonal)),
            ToleranceMm: Safe(tol),
            ScanAwareApplied: prep.Applied,
            EstimatedNoiseMm: Safe(profile.EstimatedNoiseMm),
            TopologyClass: profile.TopologyClass.ToString(),
            Summary: summary,
            Planes: planes,
            Cylinders: cylinders,
            Cones: cones,
            Tori: tori,
            Spheres: spheres,
            AxialConstraints: new AxialConstraintsDto(
                RevolutionAxesDetected: axialReport.RevolutionAxesDetected,
                ExtrusionAxesDetected: axialReport.ExtrusionAxesDetected,
                RegionsAligned: axialReport.RegionsAligned,
                CoaxialSnaps: axialReport.CoaxialSnaps,
                DominantAxis: axialReport.DominantAxis is { } dom ? ToArray(dom.Normalized()) : null),
            GlobalAlignment: new GlobalAlignmentDto(
                DirectionsAligned: alignReport.DirectionsAligned,
                OrthogonalSnaps: alignReport.OrthogonalSnaps,
                CoplanarSnaps: alignReport.CoplanarSnaps,
                CoaxialSnaps: alignReport.CoaxialSnaps,
                RejectedSnaps: alignReport.RejectedSnaps),
            MountingHoles: mountingHoles,
            FeatureOpenings: featureOpenings,
            Warnings: warnings);
    }

    internal static double ComputeSoupDiagonal(TriangleSoup soup)
    {
        if (soup.Points.Length == 0) return 0.0;
        double minX = double.MaxValue, minY = double.MaxValue, minZ = double.MaxValue;
        double maxX = double.MinValue, maxY = double.MinValue, maxZ = double.MinValue;
        bool any = false;
        foreach (var p in soup.Points)
        {
            if (!p.IsFinite) continue;
            any = true;
            if (p.X < minX) minX = p.X;
            if (p.Y < minY) minY = p.Y;
            if (p.Z < minZ) minZ = p.Z;
            if (p.X > maxX) maxX = p.X;
            if (p.Y > maxY) maxY = p.Y;
            if (p.Z > maxZ) maxZ = p.Z;
        }
        if (!any) return 0.0;
        double dx = maxX - minX, dy = maxY - minY, dz = maxZ - minZ;
        double d = Math.Sqrt(dx * dx + dy * dy + dz * dz);
        return double.IsFinite(d) ? d : 0.0;
    }

    private static (List<HoleFeatureDto> MountingHoles, List<HoleFeatureDto> FeatureOpenings) ClassifyOpenBoundaryHoles(
        MeshData mesh,
        CancellationToken cancellationToken)
    {
        var mounting = new List<HoleFeatureDto>();
        var openings = new List<HoleFeatureDto>();
        int triCount = mesh.TriangleCount;
        if (triCount == 0) return (mounting, openings);

        var edgeCounts = new Dictionary<(int Lo, int Hi), int>(triCount);
        var idx = mesh.Indices;
        for (int t = 0; t < triCount; t++)
        {
            if ((t & 2047) == 0) cancellationToken.ThrowIfCancellationRequested();
            for (int e = 0; e < 3; e++)
            {
                int a = idx[t * 3 + e];
                int b = idx[t * 3 + (e + 1) % 3];
                if (a == b) continue;
                var key = a < b ? (a, b) : (b, a);
                edgeCounts[key] = edgeCounts.TryGetValue(key, out int c) ? c + 1 : 1;
            }
        }

        // Collect directed open boundary half-edges.
        var outgoing = new Dictionary<int, List<int>>();
        var boundaryEdges = new List<(int A, int B)>();
        for (int t = 0; t < triCount; t++)
        {
            for (int e = 0; e < 3; e++)
            {
                int a = idx[t * 3 + e];
                int b = idx[t * 3 + (e + 1) % 3];
                if (a == b) continue;
                var key = a < b ? (a, b) : (b, a);
                if (edgeCounts.TryGetValue(key, out int c) && c == 1)
                {
                    boundaryEdges.Add((a, b));
                    if (!outgoing.TryGetValue(a, out var list))
                    {
                        list = new List<int>(2);
                        outgoing[a] = list;
                    }
                    list.Add(b);
                }
            }
        }

        if (boundaryEdges.Count == 0)
            return (mounting, openings);

        var usedDirected = new HashSet<(int A, int B)>(boundaryEdges.Count);
        var verts = mesh.Vertices;

        foreach (var startEdge in boundaryEdges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!usedDirected.Add(startEdge)) continue;

            var loopVertIds = new List<int>(32) { startEdge.A };
            int cur = startEdge.B;
            bool closed = false;
            int guard = boundaryEdges.Count + 4;

            while (guard-- > 0)
            {
                if (cur == startEdge.A)
                {
                    closed = true;
                    break;
                }

                loopVertIds.Add(cur);
                if (!outgoing.TryGetValue(cur, out var nextCandidates))
                    break;

                int picked = -1;
                foreach (int cand in nextCandidates)
                {
                    if (usedDirected.Add((cur, cand)))
                    {
                        picked = cand;
                        break;
                    }
                }
                if (picked < 0) break;
                cur = picked;
            }

            if (!closed || loopVertIds.Count < 3) continue;

            var pts = new Vec3[loopVertIds.Count];
            for (int i = 0; i < loopVertIds.Count; i++)
                pts[i] = verts[loopVertIds[i]];

            var cls = HoleClassifier.Classify(pts);
            if (cls.Kind is not (HoleKind.MountingHole or HoleKind.FeatureOpening))
                continue;

            var center = Vec3.Mean(pts);
            var normal = ComputeLoopNormal(pts, center);

            double sumRadial = 0.0;
            for (int i = 0; i < pts.Length; i++)
            {
                var d = pts[i] - center;
                var inPlane = d - normal * Vec3.Dot(d, normal);
                sumRadial += inPlane.Length;
            }
            double diameterMm = pts.Length > 0 && sumRadial > 1e-12
                ? 2.0 * (sumRadial / pts.Length)
                : cls.PerimeterMm / Math.PI;

            var dto = new HoleFeatureDto(
                Id: cls.Kind == HoleKind.MountingHole ? mounting.Count : openings.Count,
                Kind: cls.Kind.ToString(),
                Center: ToArray(center),
                Normal: ToArray(normal),
                DiameterMm: Safe(diameterMm),
                Circularity: Safe(cls.Circularity),
                PerimeterMm: Safe(cls.PerimeterMm),
                AreaMm2: Safe(cls.AreaMm2),
                EdgeCount: cls.EdgeCount,
                PlanarityRmsRatio: Safe(cls.PlanarityRmsRatio),
                Reason: cls.Reason);

            if (cls.Kind == HoleKind.MountingHole)
                mounting.Add(dto);
            else
                openings.Add(dto);
        }

        mounting.Sort((a, b) => a.DiameterMm.CompareTo(b.DiameterMm));
        openings.Sort((a, b) => b.PerimeterMm.CompareTo(a.PerimeterMm));
        return (mounting, openings);
    }

    private static Vec3 ComputeLoopNormal(Vec3[] pts, Vec3 center)
    {
        double nx = 0, ny = 0, nz = 0;
        int n = pts.Length;
        for (int i = 0; i < n; i++)
        {
            var c = pts[i] - center;
            var next = pts[(i + 1) % n] - center;
            nx += (c.Y - next.Y) * (c.Z + next.Z);
            ny += (c.Z - next.Z) * (c.X + next.X);
            nz += (c.X - next.X) * (c.Y + next.Y);
        }
        var nrm = new Vec3(nx, ny, nz).Normalized();
        return nrm.Length > 0.5 ? nrm : new Vec3(0, 0, 1);
    }

    private static (Vec3 Min, Vec3 Max) ComputeRegionBounds(MeshData mesh, int[] triangles)
    {
        double minX = double.MaxValue, minY = double.MaxValue, minZ = double.MaxValue;
        double maxX = double.MinValue, maxY = double.MinValue, maxZ = double.MinValue;
        bool any = false;
        foreach (int t in triangles)
        {
            for (int k = 0; k < 3; k++)
            {
                var p = mesh.V(t, k);
                if (!p.IsFinite) continue;
                any = true;
                if (p.X < minX) minX = p.X;
                if (p.Y < minY) minY = p.Y;
                if (p.Z < minZ) minZ = p.Z;
                if (p.X > maxX) maxX = p.X;
                if (p.Y > maxY) maxY = p.Y;
                if (p.Z > maxZ) maxZ = p.Z;
            }
        }
        return any ? (new Vec3(minX, minY, minZ), new Vec3(maxX, maxY, maxZ)) : (Vec3.Zero, Vec3.Zero);
    }

    private static void ComputeCylinderMetrics(
        MeshData mesh,
        int[] triangles,
        Vec3 pointOnAxis,
        Vec3 axis,
        out double axialMin,
        out double axialMax,
        out bool isInternalBore)
    {
        axialMin = double.MaxValue;
        axialMax = double.MinValue;
        double outwardScore = 0.0;

        foreach (int t in triangles)
        {
            for (int k = 0; k < 3; k++)
            {
                var p = mesh.V(t, k);
                if (!p.IsFinite) continue;
                double s = Vec3.Dot(p - pointOnAxis, axis);
                if (s < axialMin) axialMin = s;
                if (s > axialMax) axialMax = s;
            }

            var c = mesh.Centroid(t);
            var n = mesh.Normal(t);
            var area = mesh.Area(t);
            var d = c - pointOnAxis;
            var radial = d - axis * Vec3.Dot(d, axis);
            if (radial.Length > 1e-12 && n.Length > 0.5 && double.IsFinite(area))
                outwardScore += area * Vec3.Dot(radial.Normalized(), n);
        }

        if (axialMin > axialMax)
        {
            axialMin = 0.0;
            axialMax = 0.0;
        }
        isInternalBore = outwardScore < 0.0;
    }

    private static double[] ToArray(Vec3 v) => [Safe(v.X), Safe(v.Y), Safe(v.Z)];

    private static double Safe(double value) =>
        double.IsFinite(value) ? (value == 0.0 ? 0.0 : value) : 0.0;
}
