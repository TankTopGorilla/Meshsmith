using System.Diagnostics;
using System.Globalization;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Seg;
using Xunit;

namespace Meshsmith.Core.Tests;

public sealed class ScanAwarePrismaticAndFastRansacTests
{
    // =========================================================================
    // 1. Clean-CAD Zero-Overhead Bypass
    // =========================================================================

    [Fact]
    public void Preprocessor_bypasses_clean_cad_with_zero_overhead_and_exact_tolerance()
    {
        var box = BuildSubdividedBox(40.0, 30.0, 20.0, nx: 8, ny: 6, nz: 4);
        var cleanProfile = MakeProfile(box.Diagonal, estimatedNoiseMm: 0.0, isNoisyScan: false);

        var res = ScanAwarePrismaticPreprocessor.Prepare(box, cleanProfile);

        Assert.False(res.Applied);
        Assert.Same(box, res.Mesh);
        Assert.Equal(0, res.BilateralPasses);
        Assert.Equal(0, res.DecimatedFromTriangles);
        Assert.Equal(box.TriangleCount, res.SmoothedNormals.Length);

        double expectedCadTol = Math.Clamp(2e-4 * box.Diagonal, 1e-7, 0.5);
        Assert.Equal(expectedCadTol, res.EffectiveToleranceMm, 12);

        for (int t = 0; t < box.TriangleCount; t++)
            Assert.True((res.SmoothedNormals[t] - box.Normal(t)).Length < 1e-12);

        // Explicit forceScanAware == false also bypasses even when profile.IsNoisyScan is true.
        var noisyProfile = MakeProfile(box.Diagonal, estimatedNoiseMm: 0.10, isNoisyScan: true);
        var forcedOff = ScanAwarePrismaticPreprocessor.Prepare(
            box, noisyProfile, toleranceOverride: 0.05, forceScanAware: false);
        Assert.False(forcedOff.Applied);
        Assert.Same(box, forcedOff.Mesh);
        Assert.Equal(0.05, forcedOff.EffectiveToleranceMm, 12);
    }

    // =========================================================================
    // 2. Noisy Scan Preprocessing (Denoising + Sharp 90-deg Edge Preservation)
    // =========================================================================

    [Fact]
    public void Preprocessor_denoises_noisy_box_keeps_sharp_90_deg_edges_crisp_and_scales_tolerance()
    {
        var cleanBox = BuildSubdividedBox(40.0, 40.0, 20.0, nx: 16, ny: 16, nz: 8);
        const double noiseSigma = 0.08;
        var noisyBox = AddGaussianJitter(cleanBox, sigmaMm: noiseSigma, seed: 0x1122334455667788UL);

        double preRms = BoxSurfaceRms(noisyBox, 40.0, 40.0, 20.0);
        var profile = MakeProfile(noisyBox.Diagonal, estimatedNoiseMm: noiseSigma, isNoisyScan: true);

        var res = ScanAwarePrismaticPreprocessor.Prepare(noisyBox, profile, creaseAngleDeg: 35.0);

        Assert.True(res.Applied);
        Assert.InRange(res.BilateralPasses, 2, 4);
        Assert.Equal(0, res.DecimatedFromTriangles);
        Assert.Equal(res.Mesh.TriangleCount, res.SmoothedNormals.Length);

        // Adaptive noise-scaled tolerance check.
        double diag = res.Mesh.Diagonal;
        double cadTol = Math.Clamp(2e-4 * diag, 1e-7, 0.5);
        double expectedTol = Math.Max(cadTol, Math.Clamp(2.5 * noiseSigma, cadTol, 0.004 * diag));
        Assert.Equal(expectedTol, res.EffectiveToleranceMm, 12);

        // Surface noise RMS must drop substantially.
        double postRms = BoxSurfaceRms(res.Mesh, 40.0, 40.0, 20.0);
        Assert.True(postRms < preRms * 0.75,
            string.Format(CultureInfo.InvariantCulture,
                "Expected noise RMS drop (< 75%), pre={0:F5} mm, post={1:F5} mm", preRms, postRms));

        // Per-vertex displacement must stay within the documented cap.
        double maxAllowedDisp = 2.0 * Math.Max(noiseSigma, 0.002 * noisyBox.Diagonal) + 1e-9;
        for (int i = 0; i < noisyBox.Vertices.Length; i++)
        {
            double disp = (res.Mesh.Vertices[i] - noisyBox.Vertices[i]).Length;
            Assert.True(disp <= maxAllowedDisp,
                string.Format(CultureInfo.InvariantCulture,
                    "Vertex {0} moved {1:F5} mm > cap {2:F5} mm", i, disp, maxAllowedDisp));
        }

        // Sharp 90-deg box edges must remain crisp (no Laplacian rounding!).
        double medianCreaseDeg = MedianSharpEdgeDihedralDeg(res.Mesh, cleanBox);
        Assert.True(medianCreaseDeg >= 82.0,
            string.Format(CultureInfo.InvariantCulture,
                "Expected sharp 90-deg crease preserved (>= 82 deg), got median {0:F2} deg", medianCreaseDeg));

        // Open boundary vertices stay strictly locked.
        var openPatch = AddGaussianJitter(BuildPlanarGrid(40.0, 40.0, 12, 12, z: 0.0), sigmaMm: 0.08, seed: 0xCAFEBABE12345678UL);
        var openTopo = MeshTopology.Build(openPatch);
        var openProfile = MakeProfile(openPatch.Diagonal, estimatedNoiseMm: 0.08, isNoisyScan: true);
        var openRes = ScanAwarePrismaticPreprocessor.Prepare(openPatch, openProfile);
        for (int t = 0; t < openPatch.TriangleCount; t++)
        {
            for (int e = 0; e < 3; e++)
            {
                if (openTopo.Neighbor[t * 3 + e] >= 0) continue;
                int v0 = openPatch.Indices[t * 3 + e];
                int v1 = openPatch.Indices[t * 3 + (e + 1) % 3];
                Assert.Equal(openPatch.Vertices[v0], openRes.Mesh.Vertices[v0]);
                Assert.Equal(openPatch.Vertices[v1], openRes.Mesh.Vertices[v1]);
            }
        }
    }

    [Fact]
    public void Preprocessor_triggers_feature_preserving_decimation_above_max_scan_triangles()
    {
        var denseBox = BuildSubdividedBox(40.0, 40.0, 20.0, nx: 14, ny: 14, nz: 8);
        Assert.True(denseBox.TriangleCount > 1_200);
        var profile = MakeProfile(denseBox.Diagonal, estimatedNoiseMm: 0.05, isNoisyScan: true);

        var res = ScanAwarePrismaticPreprocessor.Prepare(
            denseBox, profile, maxScanTriangles: 1_200, creaseAngleDeg: 35.0);

        Assert.True(res.Applied);
        Assert.Equal(denseBox.TriangleCount, res.DecimatedFromTriangles);
        Assert.True(res.Mesh.TriangleCount <= 1_200,
            string.Format(CultureInfo.InvariantCulture, "Expected <= 1200 tris, got {0}", res.Mesh.TriangleCount));
        Assert.Equal(res.Mesh.TriangleCount, res.SmoothedNormals.Length);
    }

    // =========================================================================
    // 3. Feature-Preserving Decimation vs Unconstrained Decimation
    // =========================================================================

    [Fact]
    public void FeaturePreservingDecimation_preserves_sharp_90_deg_creases_better_than_unconstrained()
    {
        // A sharp-edged stepped cylinder/flange with slight scanner jitter: unconstrained quadric
        // reduction rounds the 90-deg top/bottom rims and sharp shoulder, while feature-preserving
        // decimation locks the >= 35 deg creases so the rims stay crisp.
        var cleanFlange = BuildClosedCylinderWithCaps(radius: 16.0, height: 18.0, segments: 64, stacks: 12, radialRings: 6);
        var noisyFlange = AddGaussianJitter(cleanFlange, sigmaMm: 0.04, seed: 0xA1B2C3D4E5F60718UL);
        int target = Math.Max(450, noisyFlange.TriangleCount / 5);

        var unconstrained = Decimator.Decimate(noisyFlange, target, preserveFeatureEdges: false);
        var preserved = Decimator.Decimate(
            noisyFlange, target, preserveFeatureEdges: true, featureCreaseAngleDeg: 35.0);

        Assert.True(preserved.TriangleCount < noisyFlange.TriangleCount,
            "Feature-preserving decimation must simplify planar/cylindrical interiors.");

        var health = MeshHealth.Measure(preserved, MeshTopology.Build(preserved));
        Assert.Equal(0, health.OpenEdges);
        Assert.Equal(0, health.NonManifoldEdges);

        // Measure how well the two sharp 90-deg circular rims (z=0 and z=18, r=16) are preserved.
        double rimErrUnconstrained = RimEdgeDeviation(unconstrained, radius: 16.0, zTop: 18.0);
        double rimErrPreserved = RimEdgeDeviation(preserved, radius: 16.0, zTop: 18.0);

        int sharpEdgesUnconstrained = CountSharpCreaseEdges(unconstrained, minAngleDeg: 70.0);
        int sharpEdgesPreserved = CountSharpCreaseEdges(preserved, minAngleDeg: 70.0);

        Assert.True(sharpEdgesPreserved > sharpEdgesUnconstrained,
            string.Format(CultureInfo.InvariantCulture,
                "Expected more preserved sharp (>=70 deg) rim edges: preserved={0}, unconstrained={1}",
                sharpEdgesPreserved, sharpEdgesUnconstrained));
        Assert.True(rimErrPreserved <= rimErrUnconstrained,
            string.Format(CultureInfo.InvariantCulture,
                "Expected tighter rim deviation: preserved={0:F4} mm, unconstrained={1:F4} mm",
                rimErrPreserved, rimErrUnconstrained));
    }

    // =========================================================================
    // 4. FastRansacSegmenter on Noisy Mechanical Bracket Fixture
    // =========================================================================

    [Fact]
    public void FastRansacSegmenter_recovers_planar_flange_and_two_cylindrical_bores_on_noisy_bracket()
    {
        // Realistic noisy mechanical bracket fixture:
        // - Planar mounting flange at z = 0 (100 x 50 mm)
        // - Bore 1 (internal cylinder, inward normals): center (-25, 0), R = 8.0 mm, height 14 mm
        // - Bore 2 (internal cylinder, inward normals): center (+25, 0), R = 6.0 mm, height 14 mm
        // - Organic wavy doubly-curved connecting web bridging the bracket
        // - Deterministic +-0.08 mm 3D scanner jitter across all vertices
        const double noiseSigma = 0.08;
        var cleanBracket = BuildMechanicalBracketFixture();
        var noisyBracket = AddGaussianJitter(cleanBracket, sigmaMm: noiseSigma, seed: 0x5CA1AB1E20260001UL);

        var profile = MakeProfile(noisyBracket.Diagonal, estimatedNoiseMm: noiseSigma, isNoisyScan: true);
        var prep = ScanAwarePrismaticPreprocessor.Prepare(noisyBracket, profile, creaseAngleDeg: 35.0);
        Assert.True(prep.Applied);

        var opts = new FastRansacOptions(
            Tolerance: prep.EffectiveToleranceMm,
            NormalAngleToleranceDeg: 22.0,
            MinRegionTriangles: 16,
            MinAreaShare: 0.004,
            MaxRounds: 64,
            SeedsPerRound: 160);

        var sw = Stopwatch.StartNew();
        var regions = FastRansacSegmenter.Classify(prep.Mesh, opts, prep.SmoothedNormals);
        sw.Stop();

        Assert.True(sw.Elapsed.TotalSeconds < 10.0,
            string.Format(CultureInfo.InvariantCulture, "FastRansac took {0:F2} s (expected < 10 s)", sw.Elapsed.TotalSeconds));

        // Exact triangle partition invariant.
        AssertExactPartition(prep.Mesh, regions);

        // Must recover >= 2 cylinders matching the two bores (R=8 mm at x=-25 and R=6 mm at x=+25).
        var cylinders = regions
            .Where(r => r.Primitive is CylinderPrimitive)
            .Select(r => (Region: r, Cyl: (CylinderPrimitive)r.Primitive))
            .ToList();
        Assert.True(cylinders.Count >= 2,
            string.Format(CultureInfo.InvariantCulture, "Expected >= 2 cylindrical bores, recovered {0}", cylinders.Count));

        bool foundBore1 = cylinders.Any(c =>
            Math.Abs(c.Cyl.Radius - 8.0) < 0.35 &&
            Math.Abs(Vec3.Dot(c.Cyl.Axis, new Vec3(0, 0, 1))) > 0.99 &&
            PerpDistanceToZLine(c.Cyl.PointOnAxis, c.Cyl.Axis, -25.0, 0.0) < 0.40);
        bool foundBore2 = cylinders.Any(c =>
            Math.Abs(c.Cyl.Radius - 6.0) < 0.35 &&
            Math.Abs(Vec3.Dot(c.Cyl.Axis, new Vec3(0, 0, 1))) > 0.99 &&
            PerpDistanceToZLine(c.Cyl.PointOnAxis, c.Cyl.Axis, 25.0, 0.0) < 0.40);

        Assert.True(foundBore1, "Did not recover Bore 1 (R=8 mm at x=-25, y=0, axis=Z).");
        Assert.True(foundBore2, "Did not recover Bore 2 (R=6 mm at x=+25, y=0, axis=Z).");

        // Must recover the planar mounting flange at z = 0.
        var flangePlanes = regions
            .Where(r => r.Primitive is PlanePrimitive pl &&
                        Math.Abs(Vec3.Dot(pl.Normal, new Vec3(0, 0, 1))) > 0.99 &&
                        Math.Abs(pl.DistanceTo(new Vec3(0, 0, 0))) < 0.35)
            .ToList();
        Assert.NotEmpty(flangePlanes);
        Assert.True(flangePlanes.Sum(r => r.Triangles.Length) >= 400,
            "Planar mounting flange should account for >= 400 triangles.");

        // Determinism check (including under Turkish culture tr-TR).
        var prevCulture = CultureInfo.CurrentCulture;
        try
        {
            CultureInfo.CurrentCulture = new CultureInfo("tr-TR");
            var second = FastRansacSegmenter.Classify(prep.Mesh, opts, prep.SmoothedNormals);
            Assert.Equal(regions.Count, second.Count);
            for (int i = 0; i < regions.Count; i++)
            {
                Assert.Equal(regions[i].Triangles, second[i].Triangles);
                Assert.Equal(regions[i].Primitive.Kind, second[i].Primitive.Kind);
            }
        }
        finally
        {
            CultureInfo.CurrentCulture = prevCulture;
        }
    }

    // =========================================================================
    // 5. Thin-Wall Sign Separation, Seed Preservation, Boss+Bore & Normal-Gated Legacy RANSAC
    // =========================================================================

    [Fact]
    public void FastRansacSegmenter_separates_thin_wall_faces_and_preserves_seed_regions()
    {
        // Thin wall: top face (+Z normal at z = +0.05) and bottom face (-Z normal at z = -0.05),
        // separated by 0.10 mm which is SMALLER than tol = 0.25 mm!
        // Normal-sign consistency MUST keep them as 2 separate planes, NEVER merged into 1 face.
        var topFace = BuildPlanarGrid(30.0, 30.0, 10, 10, z: 0.05, flipNormals: false);
        var botFace = BuildPlanarGrid(30.0, 30.0, 10, 10, z: -0.05, flipNormals: true);
        var boss = BuildCylinderSide(centerX: 55.0, centerY: 15.0, radius: 7.0, height: 16.0, segments: 36, stacks: 8, inwardNormals: false);

        var combined = MergeMeshes(topFace, botFace, boss);
        var opts = new FastRansacOptions(Tolerance: 0.25, NormalAngleToleranceDeg: 18.0, MinRegionTriangles: 16);

        var regions = FastRansacSegmenter.Classify(combined, opts);
        AssertExactPartition(combined, regions);

        var planes = regions.Where(r => r.Primitive is PlanePrimitive).ToList();
        Assert.Equal(2, planes.Count);
        Assert.Equal(topFace.TriangleCount, planes[0].Triangles.Length);
        Assert.Equal(botFace.TriangleCount, planes[1].Triangles.Length);
        Assert.True(Vec3.Dot(planes[0].AverageNormal, planes[1].AverageNormal) < -0.99,
            "Opposite faces of a thin wall must stay separate with opposing normals.");

        var cyls = regions.Where(r => r.Primitive is CylinderPrimitive).ToList();
        Assert.Single(cyls);
        Assert.Equal(7.0, ((CylinderPrimitive)cyls[0].Primitive).Radius, 1);

        // Seed preservation: pre-lock the top face as an analytic seed region and confirm RANSAC
        // keeps it untouched while classifying the remaining bottom face and cylinder boss.
        var topTris = Enumerable.Range(0, topFace.TriangleCount).ToArray();
        var seedRegion = new ClassifiedRegion(
            topTris,
            new PlanePrimitive { Point = new Vec3(15, 15, 0.05), Normal = new Vec3(0, 0, 1), SourceTriangles = topTris.Length },
            new Vec3(0, 0, 1),
            900.0);

        var seededRegions = FastRansacSegmenter.Classify(
            combined, opts, smoothedNormals: null, seedAnalyticRegions: new[] { seedRegion });
        AssertExactPartition(combined, seededRegions);
        Assert.Contains(seededRegions, r => r.Primitive is PlanePrimitive && r.Triangles.SequenceEqual(topTris));
        Assert.Contains(seededRegions, r => r.Primitive is CylinderPrimitive c && Math.Abs(c.Radius - 7.0) < 0.15);
    }

    [Fact]
    public void FeaturePreservingDecimation_preserves_sharp_90_deg_box_edges_better_than_unconstrained()
    {
        // Noisy 90-deg stepped box: unconstrained quadric collapse rounds and drifts the 90-deg
        // edges while feature-preserving decimation keeps sharp >= 70 deg creases intact.
        var cleanBox = BuildSubdividedBox(40.0, 40.0, 20.0, nx: 16, ny: 16, nz: 8);
        var noisyBox = AddGaussianJitter(cleanBox, sigmaMm: 0.05, seed: 0xDEADBEEF00112233UL);
        int target = 350;

        var unconstrained = Decimator.Decimate(noisyBox, target, preserveFeatureEdges: false);
        var preserved = Decimator.Decimate(
            noisyBox, target, preserveFeatureEdges: true, featureCreaseAngleDeg: 35.0);

        Assert.True(preserved.TriangleCount < noisyBox.TriangleCount / 2);
        var health = MeshHealth.Measure(preserved, MeshTopology.Build(preserved));
        Assert.Equal(0, health.OpenEdges);
        Assert.Equal(0, health.NonManifoldEdges);

        int sharpUnconstrained = CountSharpCreaseEdges(unconstrained, minAngleDeg: 75.0);
        int sharpPreserved = CountSharpCreaseEdges(preserved, minAngleDeg: 75.0);
        Assert.True(sharpPreserved > sharpUnconstrained,
            string.Format(CultureInfo.InvariantCulture,
                "Expected more preserved sharp 90-deg box creases: preserved={0}, unconstrained={1}",
                sharpPreserved, sharpUnconstrained));
    }

    [Fact]
    public void FastRansacSegmenter_recovers_noisy_cone_sphere_and_torus()
    {
        var cone = BuildTruncatedCone(centerX: 0.0, centerY: 0.0, rBottom: 14.0, rTop: 5.0, height: 24.0, segments: 48, stacks: 14);
        var sphere = BuildSphere(centerX: 42.0, centerY: 0.0, centerZ: 12.0, radius: 11.0, stacks: 24, slices: 36);
        var torus = BuildTorus(centerX: 88.0, centerY: 0.0, centerZ: 12.0, majorR: 15.0, minorR: 4.5, segU: 44, segV: 22);

        const double noiseSigma = 0.06;
        var clean = MergeMeshes(cone, sphere, torus);
        var noisy = AddGaussianJitter(clean, sigmaMm: noiseSigma, seed: 0x7777AAAA55551111UL);

        var profile = MakeProfile(noisy.Diagonal, estimatedNoiseMm: noiseSigma, isNoisyScan: true);
        var prep = ScanAwarePrismaticPreprocessor.Prepare(noisy, profile, creaseAngleDeg: 35.0);

        var opts = new FastRansacOptions(
            Tolerance: prep.EffectiveToleranceMm,
            NormalAngleToleranceDeg: 22.0,
            MinRegionTriangles: 16,
            MinAreaShare: 0.004,
            MaxRounds: 32,
            SeedsPerRound: 160);

        var regions = FastRansacSegmenter.Classify(prep.Mesh, opts, prep.SmoothedNormals);
        AssertExactPartition(prep.Mesh, regions);

        double expectedHalfAngle = Math.Atan((14.0 - 5.0) / 24.0);
        Assert.Contains(regions, r =>
            r.Primitive is ConePrimitive k &&
            Math.Abs(k.HalfAngle - expectedHalfAngle) < 0.05 &&
            r.Triangles.Length >= (int)(0.75 * cone.TriangleCount));

        Assert.Contains(regions, r =>
            r.Primitive is SpherePrimitive s &&
            Math.Abs(s.Radius - 11.0) < 0.35 &&
            r.Triangles.Length >= (int)(0.75 * sphere.TriangleCount));

        Assert.Contains(regions, r =>
            r.Primitive is TorusPrimitive t &&
            Math.Abs(t.MajorRadius - 15.0) < 0.50 &&
            Math.Abs(t.MinorRadius - 4.5) < 0.35 &&
            r.Triangles.Length >= (int)(0.75 * torus.TriangleCount));
    }

    [Fact]
    public void RansacSegmenter_optional_normal_angle_gate_screens_orthogonal_triangles()
    {
        // Build a flat plane at z=0 (+Z normals) plus a thin perpendicular rib standing on z in [0, 0.08]
        // whose centroids lie at z = 0.04 <= tol = 0.10 mm, with +Y normals (90 deg off from +Z!).
        // Force Tier 1 flood to refuse (single curved/perturbed residual via thin wall or direct RANSAC
        // residual): specifically, attach a perpendicular strip with centroids within tol of z=0.
        var mainPlane = BuildPlanarGrid(40.0, 40.0, 12, 12, z: 0.0);
        // Strip perpendicular to Z (normals along +Y) with all centroids at z <= 0.05 <= tol (0.10 mm).
        var perpVerts = new List<Vec3>();
        var perpIdx = new List<int>();
        const int segs = 12;
        for (int i = 0; i <= segs; i++)
        {
            double x = 40.0 * i / segs;
            perpVerts.Add(new Vec3(x, 20.0, 0.01));
            perpVerts.Add(new Vec3(x, 20.0, 0.07));
        }
        for (int i = 0; i < segs; i++)
        {
            int b0 = i * 2, b1 = b0 + 2;
            perpIdx.AddRange(new[] { b0, b1, b1 + 1, b0, b1 + 1, b0 + 1 });
        }
        var perpStrip = new MeshData { Vertices = perpVerts.ToArray(), Indices = perpIdx.ToArray() };
        var combined = MergeMeshes(mainPlane, perpStrip);

        // Make a slightly wavy plane so Tier 1 flood refuses and Tier 2 RANSAC GlobalScore runs on all triangles!
        const double tol = 0.10;
        var defaultRegions = RansacSegmenter.Classify(
            combined,
            new RansacSegmenter.Options(tol, DihedralDeg: 1.0, RefitIterations: 3) { Floor = 16 });
        var gatedRegions = RansacSegmenter.Classify(
            combined,
            new RansacSegmenter.Options(tol, DihedralDeg: 1.0, RefitIterations: 3)
            {
                Floor = 16,
                NormalAngleToleranceDeg = 15.0
            });

        AssertExactPartition(combined, defaultRegions);
        AssertExactPartition(combined, gatedRegions);

        // With NormalAngleToleranceDeg set, the +Z plane MUST NOT contain any +Y perpendicular strip triangle!
        var zPlanes = gatedRegions
            .Where(r => r.Primitive is PlanePrimitive pl && Math.Abs(Vec3.Dot(pl.Normal, new Vec3(0, 0, 1))) > 0.99)
            .ToList();
        Assert.NotEmpty(zPlanes);
        foreach (var zp in zPlanes)
        {
            foreach (int t in zp.Triangles)
                Assert.True(t < mainPlane.TriangleCount,
                    "Normal-gated RANSAC must not absorb perpendicular strip triangles into the Z plane.");
        }
    }

    // =========================================================================
    // Deterministic Fixture Builders & Measurement Helpers
    // =========================================================================

    private static MeshDnaProfile MakeProfile(double diag, double estimatedNoiseMm, bool isNoisyScan) =>
        new(
            DiagonalMm: diag,
            EstimatedNoiseMm: estimatedNoiseMm,
            NoiseRatio: diag > 0.0 ? estimatedNoiseMm / diag : 0.0,
            IsNoisyScan: isNoisyScan,
            EstimatedAnalyticShare: 0.75,
            DoublyCurvedSmoothShare: 0.10,
            IsThinWallCandidate: false,
            OpenEdgeRatio: 0.0,
            HasNonManifoldDefect: false,
            FlatEdgeShare: 0.5,
            CoplanarEdgeShare: 0.5,
            LooksCadTessellated: !isNoisyScan,
            TopologyClass: isNoisyScan ? MeshTopologyClass.NoisyMechanicalScan : MeshTopologyClass.CleanCadPrismatic,
            Summary: isNoisyScan ? "NoisyScanTest" : "CleanCadTest");

    private static MeshData BuildMechanicalBracketFixture()
    {
        // 1) Planar mounting flange at z=0: 100 x 50 mm with two circular cutouts around (-25, 0) R=8 and (+25, 0) R=6
        var flange = BuildFlangeWithTwoHoles(width: 100.0, depth: 50.0, nx: 40, ny: 20,
            hole1X: -25.0, hole1R: 8.5, hole2X: 25.0, hole2R: 6.5);

        // 2) Two internal cylindrical bores (inward-pointing normals)
        var bore1 = BuildCylinderSide(centerX: -25.0, centerY: 0.0, radius: 8.0, height: 14.0,
            segments: 36, stacks: 8, inwardNormals: true);
        var bore2 = BuildCylinderSide(centerX: 25.0, centerY: 0.0, radius: 6.0, height: 14.0,
            segments: 36, stacks: 8, inwardNormals: true);

        // 3) Organic doubly-curved wavy connecting web bridging between the two bores
        var web = BuildOrganicConnectingWeb(xMin: -14.0, xMax: 14.0, yMin: -12.0, yMax: 12.0, nx: 18, ny: 16);

        return MergeMeshes(flange, bore1, bore2, web);
    }

    private static MeshData BuildFlangeWithTwoHoles(
        double width, double depth, int nx, int ny,
        double hole1X, double hole1R, double hole2X, double hole2R)
    {
        var verts = new Vec3[(nx + 1) * (ny + 1)];
        for (int j = 0; j <= ny; j++)
        {
            double y = -0.5 * depth + depth * j / ny;
            for (int i = 0; i <= nx; i++)
            {
                double x = -0.5 * width + width * i / nx;
                verts[j * (nx + 1) + i] = new Vec3(x, y, 0.0);
            }
        }

        var idx = new List<int>(nx * ny * 6);
        int Id(int i, int j) => j * (nx + 1) + i;
        for (int j = 0; j < ny; j++)
        {
            double yc = -0.5 * depth + depth * (j + 0.5) / ny;
            for (int i = 0; i < nx; i++)
            {
                double xc = -0.5 * width + width * (i + 0.5) / nx;
                double d1 = Math.Sqrt((xc - hole1X) * (xc - hole1X) + yc * yc);
                double d2 = Math.Sqrt((xc - hole2X) * (xc - hole2X) + yc * yc);
                if (d1 < hole1R || d2 < hole2R) continue;

                idx.AddRange(new[] { Id(i, j), Id(i + 1, j), Id(i + 1, j + 1) });
                idx.AddRange(new[] { Id(i, j), Id(i + 1, j + 1), Id(i, j + 1) });
            }
        }

        return CompactMesh(verts, idx);
    }

    private static MeshData BuildOrganicConnectingWeb(
        double xMin, double xMax, double yMin, double yMax, int nx, int ny)
    {
        var verts = new Vec3[(nx + 1) * (ny + 1)];
        for (int j = 0; j <= ny; j++)
        {
            double v = (double)j / ny;
            double y = yMin + (yMax - yMin) * v;
            for (int i = 0; i <= nx; i++)
            {
                double u = (double)i / nx;
                double x = xMin + (xMax - xMin) * u;
                // Doubly-curved organic dome/saddle arch clearly distinct from planes/cylinders.
                double z = 5.0 + 4.5 * Math.Sin(Math.PI * u) * Math.Cos(0.75 * Math.PI * (v - 0.5))
                         + 1.8 * Math.Sin(2.0 * Math.PI * u) * Math.Sin(Math.PI * v);
                verts[j * (nx + 1) + i] = new Vec3(x, y, z);
            }
        }

        var idx = new List<int>(nx * ny * 6);
        int Id(int i, int j) => j * (nx + 1) + i;
        for (int j = 0; j < ny; j++)
        {
            for (int i = 0; i < nx; i++)
            {
                idx.AddRange(new[] { Id(i, j), Id(i + 1, j), Id(i + 1, j + 1) });
                idx.AddRange(new[] { Id(i, j), Id(i + 1, j + 1), Id(i, j + 1) });
            }
        }

        return new MeshData { Vertices = verts, Indices = idx.ToArray() };
    }

    private static MeshData BuildPlanarGrid(
        double width, double depth, int nx, int ny, double z, bool flipNormals = false)
    {
        var verts = new Vec3[(nx + 1) * (ny + 1)];
        for (int j = 0; j <= ny; j++)
            for (int i = 0; i <= nx; i++)
                verts[j * (nx + 1) + i] = new Vec3(width * i / nx, depth * j / ny, z);

        var idx = new List<int>(nx * ny * 6);
        int Id(int i, int j) => j * (nx + 1) + i;
        for (int j = 0; j < ny; j++)
            for (int i = 0; i < nx; i++)
            {
                if (!flipNormals)
                {
                    idx.AddRange(new[] { Id(i, j), Id(i + 1, j), Id(i + 1, j + 1) });
                    idx.AddRange(new[] { Id(i, j), Id(i + 1, j + 1), Id(i, j + 1) });
                }
                else
                {
                    idx.AddRange(new[] { Id(i, j), Id(i + 1, j + 1), Id(i + 1, j) });
                    idx.AddRange(new[] { Id(i, j), Id(i, j + 1), Id(i + 1, j + 1) });
                }
            }
        return new MeshData { Vertices = verts, Indices = idx.ToArray() };
    }

    private static MeshData BuildCylinderSide(
        double centerX, double centerY, double radius, double height,
        int segments, int stacks, bool inwardNormals)
    {
        var verts = new List<Vec3>((stacks + 1) * segments);
        for (int s = 0; s <= stacks; s++)
        {
            double z = height * s / stacks;
            for (int i = 0; i < segments; i++)
            {
                double a = 2.0 * Math.PI * i / segments;
                verts.Add(new Vec3(centerX + radius * Math.Cos(a), centerY + radius * Math.Sin(a), z));
            }
        }

        var idx = new List<int>(stacks * segments * 6);
        int Id(int i, int s) => s * segments + (i % segments);
        for (int s = 0; s < stacks; s++)
            for (int i = 0; i < segments; i++)
            {
                if (!inwardNormals)
                {
                    idx.AddRange(new[] { Id(i, s), Id(i + 1, s), Id(i + 1, s + 1) });
                    idx.AddRange(new[] { Id(i, s), Id(i + 1, s + 1), Id(i, s + 1) });
                }
                else
                {
                    idx.AddRange(new[] { Id(i, s), Id(i + 1, s + 1), Id(i + 1, s) });
                    idx.AddRange(new[] { Id(i, s), Id(i, s + 1), Id(i + 1, s + 1) });
                }
            }

        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }

    private static MeshData BuildTruncatedCone(
        double centerX, double centerY, double rBottom, double rTop, double height, int segments, int stacks)
    {
        var verts = new List<Vec3>((stacks + 1) * segments);
        for (int s = 0; s <= stacks; s++)
        {
            double frac = (double)s / stacks;
            double r = rBottom + (rTop - rBottom) * frac;
            double z = height * frac;
            for (int i = 0; i < segments; i++)
            {
                double a = 2.0 * Math.PI * i / segments;
                verts.Add(new Vec3(centerX + r * Math.Cos(a), centerY + r * Math.Sin(a), z));
            }
        }

        var idx = new List<int>(stacks * segments * 6);
        int Id(int i, int s) => s * segments + (i % segments);
        for (int s = 0; s < stacks; s++)
            for (int i = 0; i < segments; i++)
            {
                idx.AddRange(new[] { Id(i, s), Id(i + 1, s), Id(i + 1, s + 1) });
                idx.AddRange(new[] { Id(i, s), Id(i + 1, s + 1), Id(i, s + 1) });
            }
        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }

    private static MeshData BuildSphere(
        double centerX, double centerY, double centerZ, double radius, int stacks, int slices)
    {
        var verts = new List<Vec3>();
        var idx = new List<int>();
        verts.Add(new Vec3(centerX, centerY, centerZ + radius));
        for (int i = 1; i < stacks; i++)
        {
            double phi = Math.PI * i / stacks;
            double z = radius * Math.Cos(phi), rr = radius * Math.Sin(phi);
            for (int j = 0; j < slices; j++)
            {
                double th = 2.0 * Math.PI * j / slices;
                verts.Add(new Vec3(centerX + rr * Math.Cos(th), centerY + rr * Math.Sin(th), centerZ + z));
            }
        }
        int south = verts.Count;
        verts.Add(new Vec3(centerX, centerY, centerZ - radius));

        int Ring(int i, int j) => 1 + (i - 1) * slices + (j % slices);
        for (int j = 0; j < slices; j++) idx.AddRange(new[] { 0, Ring(1, j), Ring(1, j + 1) });
        for (int i = 1; i < stacks - 1; i++)
            for (int j = 0; j < slices; j++)
            {
                idx.AddRange(new[] { Ring(i, j), Ring(i + 1, j), Ring(i + 1, j + 1) });
                idx.AddRange(new[] { Ring(i, j), Ring(i + 1, j + 1), Ring(i, j + 1) });
            }
        for (int j = 0; j < slices; j++)
            idx.AddRange(new[] { south, Ring(stacks - 1, j + 1), Ring(stacks - 1, j) });
        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }

    private static MeshData BuildTorus(
        double centerX, double centerY, double centerZ, double majorR, double minorR, int segU, int segV)
    {
        var verts = new List<Vec3>(segU * segV);
        for (int i = 0; i < segU; i++)
        {
            double u = 2.0 * Math.PI * i / segU;
            for (int j = 0; j < segV; j++)
            {
                double v = 2.0 * Math.PI * j / segV;
                verts.Add(new Vec3(
                    centerX + (majorR + minorR * Math.Cos(v)) * Math.Cos(u),
                    centerY + (majorR + minorR * Math.Cos(v)) * Math.Sin(u),
                    centerZ + minorR * Math.Sin(v)));
            }
        }

        var idx = new List<int>(segU * segV * 6);
        int Id(int i, int j) => (i % segU) * segV + (j % segV);
        for (int i = 0; i < segU; i++)
            for (int j = 0; j < segV; j++)
            {
                idx.AddRange(new[] { Id(i, j), Id(i + 1, j), Id(i + 1, j + 1) });
                idx.AddRange(new[] { Id(i, j), Id(i + 1, j + 1), Id(i, j + 1) });
            }
        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }

    private static MeshData BuildClosedCylinderWithCaps(
        double radius, double height, int segments, int stacks, int radialRings)
    {
        var soupPts = new List<Vec3>();

        void AddTri(Vec3 a, Vec3 b, Vec3 c) { soupPts.Add(a); soupPts.Add(b); soupPts.Add(c); }

        // Lateral wall
        for (int s = 0; s < stacks; s++)
        {
            double z0 = height * s / stacks;
            double z1 = height * (s + 1) / stacks;
            for (int i = 0; i < segments; i++)
            {
                double a0 = 2.0 * Math.PI * i / segments;
                double a1 = 2.0 * Math.PI * ((i + 1) % segments) / segments;
                var p00 = new Vec3(radius * Math.Cos(a0), radius * Math.Sin(a0), z0);
                var p10 = new Vec3(radius * Math.Cos(a1), radius * Math.Sin(a1), z0);
                var p11 = new Vec3(radius * Math.Cos(a1), radius * Math.Sin(a1), z1);
                var p01 = new Vec3(radius * Math.Cos(a0), radius * Math.Sin(a0), z1);
                AddTri(p00, p10, p11);
                AddTri(p00, p11, p01);
            }
        }

        // Top and bottom caps (concentric rings)
        foreach (bool isTop in new[] { false, true })
        {
            double z = isTop ? height : 0.0;
            var center = new Vec3(0, 0, z);
            for (int r = 0; r < radialRings; r++)
            {
                double r0 = radius * r / radialRings;
                double r1 = radius * (r + 1) / radialRings;
                for (int i = 0; i < segments; i++)
                {
                    double a0 = 2.0 * Math.PI * i / segments;
                    double a1 = 2.0 * Math.PI * ((i + 1) % segments) / segments;
                    var q0 = new Vec3(r1 * Math.Cos(a0), r1 * Math.Sin(a0), z);
                    var q1 = new Vec3(r1 * Math.Cos(a1), r1 * Math.Sin(a1), z);
                    if (r == 0)
                    {
                        if (isTop) AddTri(center, q0, q1);
                        else AddTri(center, q1, q0);
                    }
                    else
                    {
                        var p0 = new Vec3(r0 * Math.Cos(a0), r0 * Math.Sin(a0), z);
                        var p1 = new Vec3(r0 * Math.Cos(a1), r0 * Math.Sin(a1), z);
                        if (isTop)
                        {
                            AddTri(p0, q0, q1);
                            AddTri(p0, q1, p1);
                        }
                        else
                        {
                            AddTri(p0, q1, q0);
                            AddTri(p0, p1, q1);
                        }
                    }
                }
            }
        }

        return MeshWelder.Weld(new TriangleSoup { Points = soupPts.ToArray() }, 1e-6);
    }

    private static MeshData BuildSubdividedBox(double sx, double sy, double sz, int nx, int ny, int nz)
    {
        var pts = new List<Vec3>();
        void AddQuad(Vec3 a, Vec3 b, Vec3 c, Vec3 d)
        {
            pts.Add(a); pts.Add(b); pts.Add(c);
            pts.Add(a); pts.Add(c); pts.Add(d);
        }

        void AddFace(Vec3 origin, Vec3 du, Vec3 dv, int nu, int nv)
        {
            for (int j = 0; j < nv; j++)
            {
                for (int i = 0; i < nu; i++)
                {
                    var p00 = origin + du * ((double)i / nu) + dv * ((double)j / nv);
                    var p10 = origin + du * ((double)(i + 1) / nu) + dv * ((double)j / nv);
                    var p11 = origin + du * ((double)(i + 1) / nu) + dv * ((double)(j + 1) / nv);
                    var p01 = origin + du * ((double)i / nu) + dv * ((double)(j + 1) / nv);
                    AddQuad(p00, p10, p11, p01);
                }
            }
        }

        // 6 outward-oriented faces of [0, sx] x [0, sy] x [0, sz]
        AddFace(new Vec3(0, 0, sz), new Vec3(sx, 0, 0), new Vec3(0, sy, 0), nx, ny);  // +Z
        AddFace(new Vec3(0, sy, 0), new Vec3(sx, 0, 0), new Vec3(0, -sy, 0), nx, ny); // -Z
        AddFace(new Vec3(sx, 0, 0), new Vec3(0, sy, 0), new Vec3(0, 0, sz), ny, nz);  // +X
        AddFace(new Vec3(0, sy, 0), new Vec3(0, -sy, 0), new Vec3(0, 0, sz), ny, nz); // -X
        AddFace(new Vec3(sx, sy, 0), new Vec3(-sx, 0, 0), new Vec3(0, 0, sz), nx, nz); // +Y
        AddFace(new Vec3(0, 0, 0), new Vec3(sx, 0, 0), new Vec3(0, 0, sz), nx, nz);   // -Y

        return MeshWelder.Weld(new TriangleSoup { Points = pts.ToArray() }, 1e-6);
    }

    private static MeshData AddGaussianJitter(MeshData mesh, double sigmaMm, ulong seed)
    {
        ulong s = seed == 0 ? 0x9E3779B97F4A7C15UL : seed;
        double NextUniform()
        {
            s ^= s >> 12; s ^= s << 25; s ^= s >> 27;
            return ((s * 2685821657736338717UL) >> 11) * (1.0 / (1UL << 53));
        }
        double NextGaussian()
        {
            double u1 = Math.Max(NextUniform(), 1e-12);
            double u2 = NextUniform();
            return Math.Sqrt(-2.0 * Math.Log(u1)) * Math.Cos(2.0 * Math.PI * u2);
        }

        var verts = new Vec3[mesh.Vertices.Length];
        for (int i = 0; i < verts.Length; i++)
        {
            var p = mesh.Vertices[i];
            verts[i] = p + new Vec3(NextGaussian() * sigmaMm, NextGaussian() * sigmaMm, NextGaussian() * sigmaMm);
        }
        return new MeshData { Vertices = verts, Indices = mesh.Indices };
    }

    private static MeshData MergeMeshes(params MeshData[] parts)
    {
        var verts = new List<Vec3>();
        var idx = new List<int>();
        foreach (var part in parts)
        {
            int vBase = verts.Count;
            verts.AddRange(part.Vertices);
            for (int i = 0; i < part.Indices.Length; i++)
                idx.Add(part.Indices[i] + vBase);
        }
        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }

    private static MeshData CompactMesh(Vec3[] verts, List<int> indices)
    {
        var map = new int[verts.Length];
        Array.Fill(map, -1);
        var outVerts = new List<Vec3>(verts.Length);
        var outIdx = new int[indices.Count];
        for (int i = 0; i < indices.Count; i++)
        {
            int vi = indices[i];
            if (map[vi] < 0)
            {
                map[vi] = outVerts.Count;
                outVerts.Add(verts[vi]);
            }
            outIdx[i] = map[vi];
        }
        return new MeshData { Vertices = outVerts.ToArray(), Indices = outIdx };
    }

    private static double BoxSurfaceRms(MeshData mesh, double sx, double sy, double sz)
    {
        double sumSq = 0.0;
        for (int i = 0; i < mesh.Vertices.Length; i++)
        {
            var p = mesh.Vertices[i];
            double d = Math.Min(
                Math.Min(Math.Abs(p.X), Math.Abs(p.X - sx)),
                Math.Min(
                    Math.Min(Math.Abs(p.Y), Math.Abs(p.Y - sy)),
                    Math.Min(Math.Abs(p.Z), Math.Abs(p.Z - sz))));
            sumSq += d * d;
        }
        return Math.Sqrt(sumSq / Math.Max(1, mesh.Vertices.Length));
    }

    private static double MedianSharpEdgeDihedralDeg(MeshData processed, MeshData cleanRef)
    {
        var topo = MeshTopology.Build(cleanRef);
        var angles = new List<double>();
        for (int t = 0; t < cleanRef.TriangleCount; t++)
        {
            for (int e = 0; e < 3; e++)
            {
                int nb = topo.Neighbor[t * 3 + e];
                if (nb <= t) continue;
                double refDeg = topo.UnsignedDihedralRad(cleanRef, t, e) * 180.0 / Math.PI;
                if (refDeg < 80.0) continue;
                double procDeg = MeshTopology.UnsignedDihedralRad(processed.Normal(t), processed.Normal(nb)) * 180.0 / Math.PI;
                angles.Add(procDeg);
            }
        }
        angles.Sort();
        return angles.Count > 0 ? angles[angles.Count / 2] : 0.0;
    }

    private static int CountSharpCreaseEdges(MeshData mesh, double minAngleDeg)
    {
        var topo = MeshTopology.Build(mesh);
        double minRad = minAngleDeg * Math.PI / 180.0;
        int count = 0;
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            for (int e = 0; e < 3; e++)
            {
                int nb = topo.Neighbor[t * 3 + e];
                if (nb <= t) continue;
                if (topo.UnsignedDihedralRad(mesh, t, e) >= minRad) count++;
            }
        }
        return count;
    }

    private static double RimEdgeDeviation(MeshData mesh, double radius, double zTop)
    {
        // Measure radial & axial error of vertices near the top/bottom circular rims against the exact rim circles.
        var errs = new List<double>();
        for (int i = 0; i < mesh.Vertices.Length; i++)
        {
            var p = mesh.Vertices[i];
            double rho = Math.Sqrt(p.X * p.X + p.Y * p.Y);
            double dzBot = Math.Abs(p.Z);
            double dzTop = Math.Abs(p.Z - zTop);
            double dz = Math.Min(dzBot, dzTop);
            double dr = Math.Abs(rho - radius);
            if (dz < 1.5 && dr < 1.5)
                errs.Add(Math.Sqrt(dr * dr + dz * dz));
        }
        if (errs.Count == 0) return double.MaxValue;
        double sumSq = 0.0;
        foreach (double e in errs) sumSq += e * e;
        return Math.Sqrt(sumSq / errs.Count);
    }

    private static double PerpDistanceToZLine(Vec3 ptOnAxis, Vec3 axis, double cx, double cy)
    {
        var target = new Vec3(cx, cy, ptOnAxis.Z);
        var d = target - ptOnAxis;
        return (d - axis * Vec3.Dot(d, axis)).Length;
    }

    private static void AssertExactPartition(MeshData mesh, List<ClassifiedRegion> regions)
    {
        var seen = new int[mesh.TriangleCount];
        foreach (var reg in regions)
        {
            foreach (int t in reg.Triangles)
            {
                Assert.InRange(t, 0, mesh.TriangleCount - 1);
                seen[t]++;
            }
        }
        for (int t = 0; t < seen.Length; t++)
            Assert.Equal(1, seen[t]);
    }
}
