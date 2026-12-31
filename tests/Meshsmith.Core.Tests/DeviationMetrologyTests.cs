using System.Text.Json;
using Meshsmith.Core.Export;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Report;
using Meshsmith.Core.Validation;
using OCC.Core.BRepBuilderAPI;
using OCC.Core.BRepPrimAPI;
using OCC.Core.gp;

namespace Meshsmith.Core.Tests;

public class DeviationMetrologyTests
{
    private static string TempWorkDir()
    {
        var dir = Path.Combine(Path.GetTempPath(), "meshsmith-metrology-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(dir);
        return dir;
    }

    private static string FixtureOrGenerated(string fileName, Func<string> generate)
    {
        var path = Path.Combine(CliTestLocator.RepoRoot(), "fixtures", fileName);
        return File.Exists(path) ? path : generate();
    }

    [Fact]
    public void TriangleGrid_SignedDistanceToSurface_returns_signed_distances_and_falls_back_to_triangle_normal()
    {
        // Welded 10 mm cube spans [0, 10]^3 with outward right-hand-rule winding.
        var cubeMesh = MeshWelder.Weld(StlReader.Read(StlFixtures.WriteCube(10)), 1e-6);
        var cubeGrid = new TriangleGrid(cubeMesh);

        // Closest point query on a point 2.5 mm above the top face center (z = 10).
        var outsideTop = new Vec3(5, 5, 12.5);
        Assert.True(cubeGrid.TryClosestPoint(outsideTop, out var closest, out double dist, out int triIdx));
        Assert.Equal(5.0, closest.X, 9);
        Assert.Equal(5.0, closest.Y, 9);
        Assert.Equal(10.0, closest.Z, 9);
        Assert.Equal(2.5, dist, 9);
        Assert.InRange(triIdx, 0, cubeMesh.TriangleCount - 1);

        // Outward normal (+Z): outside is positive, inside is negative, on-surface is zero.
        var topOutward = new Vec3(0, 0, 1);
        Assert.Equal(2.5, cubeGrid.SignedDistanceToSurface(outsideTop, topOutward), 9);
        Assert.Equal(-1.5, cubeGrid.SignedDistanceToSurface(new Vec3(5, 5, 8.5), topOutward), 9);
        Assert.Equal(0.0, cubeGrid.SignedDistanceToSurface(new Vec3(5, 5, 10.0), topOutward), 9);

        // Zero-length surfaceNormal falls back to the closest mesh triangle's outward normal.
        Assert.Equal(2.5, cubeGrid.SignedDistanceToSurface(outsideTop, Vec3.Zero), 9);
        Assert.Equal(-1.5, cubeGrid.SignedDistanceToSurface(new Vec3(5, 5, 8.5), Vec3.Zero), 9);

        // Explicit inward normal reverses the sign via delta . surfaceNormal.
        Assert.Equal(-2.5, cubeGrid.SignedDistanceToSurface(outsideTop, new Vec3(0, 0, -1)), 9);

        // Single planar quad on z = 0 with outward +Z winding.
        var planeMesh = new MeshData
        {
            Vertices = new[]
            {
                new Vec3(0, 0, 0),
                new Vec3(10, 0, 0),
                new Vec3(10, 10, 0),
                new Vec3(0, 10, 0)
            },
            Indices = new[] { 0, 1, 2, 0, 2, 3 }
        };
        var planeGrid = new TriangleGrid(planeMesh);
        Assert.Equal(3.0, planeGrid.SignedDistanceToSurface(new Vec3(4, 6, 3.0), new Vec3(0, 0, 1)), 9);
        Assert.Equal(-3.0, planeGrid.SignedDistanceToSurface(new Vec3(4, 6, -3.0), new Vec3(0, 0, 1)), 9);
        Assert.Equal(0.0, planeGrid.SignedDistanceToSurface(new Vec3(4, 6, 0.0), Vec3.Zero), 9);
        Assert.Equal(3.0, planeGrid.SignedDistanceToSurface(new Vec3(4, 6, 3.0), Vec3.Zero), 9);
        Assert.Equal(-3.0, planeGrid.SignedDistanceToSurface(new Vec3(4, 6, -3.0), Vec3.Zero), 9);
    }

    [Fact]
    public void TriangleGrid_SignedDistanceToSurface_handles_empty_mesh_and_non_finite_inputs()
    {
        var emptyMesh = new MeshData
        {
            Vertices = Array.Empty<Vec3>(),
            Indices = Array.Empty<int>()
        };
        var emptyGrid = new TriangleGrid(emptyMesh);

        Assert.False(emptyGrid.TryClosestPoint(new Vec3(1, 2, 3), out _, out _, out _));
        Assert.Equal(0.0, emptyGrid.SignedDistanceToSurface(new Vec3(1, 2, 3), new Vec3(0, 0, 1)));
        Assert.Equal(0.0, emptyGrid.SignedDistanceToSurface(new Vec3(1, 2, 3), Vec3.Zero));

        var cubeMesh = MeshWelder.Weld(StlReader.Read(StlFixtures.WriteCube(10)), 1e-6);
        var cubeGrid = new TriangleGrid(cubeMesh);

        var nanPoint = new Vec3(double.NaN, 5, 12);
        var infPoint = new Vec3(5, double.PositiveInfinity, 12);
        var negInfPoint = new Vec3(5, 5, double.NegativeInfinity);

        Assert.False(cubeGrid.TryClosestPoint(nanPoint, out _, out _, out _));
        Assert.False(cubeGrid.TryClosestPoint(infPoint, out _, out _, out _));
        Assert.False(cubeGrid.TryClosestPoint(negInfPoint, out _, out _, out _));

        Assert.Equal(0.0, cubeGrid.SignedDistanceToSurface(nanPoint, new Vec3(0, 0, 1)));
        Assert.Equal(0.0, cubeGrid.SignedDistanceToSurface(infPoint, new Vec3(0, 0, 1)));
        Assert.Equal(0.0, cubeGrid.SignedDistanceToSurface(negInfPoint, new Vec3(0, 0, 1)));

        // Non-finite surface normal must fall back safely to the closest triangle normal.
        double fallbackOut = cubeGrid.SignedDistanceToSurface(new Vec3(5, 5, 12.5), new Vec3(double.NaN, 0, 1));
        double fallbackIn = cubeGrid.SignedDistanceToSurface(new Vec3(5, 5, 8.5), new Vec3(0, double.PositiveInfinity, 0));
        Assert.True(double.IsFinite(fallbackOut));
        Assert.True(double.IsFinite(fallbackIn));
        Assert.Equal(2.5, fallbackOut, 9);
        Assert.Equal(-1.5, fallbackIn, 9);
    }

    [Fact]
    public void DeviationStats_FromSignedSamples_computes_exact_metrics_and_filters_non_finite_values()
    {
        // 7 finite samples mixed with NaN and +/-Infinity.
        // Sorted |d|: [0.0, 0.05, 0.1, 0.1, 0.2, 0.4, 0.5]
        // Sum(|d|) = 1.35, Sum(d^2) = 0.4725, Count(|d| <= 0.1) = 4.
        double[] samples =
        {
            -0.4,
            double.NaN,
            -0.1,
            double.PositiveInfinity,
            0.0,
            0.05,
            0.1,
            double.NegativeInfinity,
            0.2,
            0.5
        };

        var stats = DeviationStats.FromSignedSamples(samples, toleranceMm: 0.1);

        Assert.Equal(7, stats.SampleCount);
        Assert.Equal(0.1, stats.ToleranceMm, 12);
        Assert.Equal(-0.4, stats.MinSigned, 12);
        Assert.Equal(0.5, stats.MaxSigned, 12);
        Assert.Equal(0.5, stats.MaxAbs, 12);
        Assert.Equal(1.35 / 7.0, stats.MeanAbs, 12);
        Assert.Equal(Math.Sqrt(0.4725 / 7.0), stats.Rms, 12);
        Assert.Equal(0.1, stats.P50, 12);
        Assert.InRange(stats.P95, 0.4 - 1e-12, 0.5 + 1e-12);
        Assert.InRange(stats.P99, 0.4 - 1e-12, 0.5 + 1e-12);
        Assert.True(stats.P50 <= stats.P95 + 1e-12);
        Assert.True(stats.P95 <= stats.P99 + 1e-12);
        Assert.True(stats.P99 <= stats.MaxAbs + 1e-12);
        Assert.Equal(4.0 / 7.0, stats.WithinToleranceShare, 12);

        // 101-sample alternating-sign ramp 0.00..1.00 pins exact P50/P95/P99 across linear and indexed quantiles.
        var ramp = new double[101];
        for (int i = 0; i <= 100; i++)
            ramp[i] = (i % 2 == 0 ? 1.0 : -1.0) * (i / 100.0);

        var rampStats = DeviationStats.FromSignedSamples(ramp, toleranceMm: 0.25);
        Assert.Equal(101, rampStats.SampleCount);
        Assert.Equal(-0.99, rampStats.MinSigned, 12);
        Assert.Equal(1.00, rampStats.MaxSigned, 12);
        Assert.Equal(1.00, rampStats.MaxAbs, 12);
        Assert.Equal(0.50, rampStats.P50, 12);
        Assert.Equal(0.95, rampStats.P95, 12);
        Assert.Equal(0.99, rampStats.P99, 12);
        Assert.Equal(26.0 / 101.0, rampStats.WithinToleranceShare, 12);
    }

    [Fact]
    public void DeviationStats_FromSignedSamples_returns_empty_for_empty_or_all_non_finite_samples()
    {
        Assert.Equal(0, DeviationStats.Empty.SampleCount);
        Assert.Equal(1.0, DeviationStats.Empty.WithinToleranceShare, 12);
        Assert.Equal(0.0, DeviationStats.Empty.MaxAbs, 12);
        Assert.Equal(0.0, DeviationStats.Empty.Rms, 12);

        var emptyStats = DeviationStats.FromSignedSamples(ReadOnlySpan<double>.Empty, toleranceMm: 0.05);
        Assert.Equal(0, emptyStats.SampleCount);
        Assert.Equal(0.05, emptyStats.ToleranceMm, 12);
        Assert.Equal(1.0, emptyStats.WithinToleranceShare, 12);
        Assert.Equal(0.0, emptyStats.MinSigned, 12);
        Assert.Equal(0.0, emptyStats.MaxSigned, 12);
        Assert.Equal(0.0, emptyStats.MaxAbs, 12);
        Assert.Equal(0.0, emptyStats.MeanAbs, 12);
        Assert.Equal(0.0, emptyStats.Rms, 12);
        Assert.Equal(0.0, emptyStats.P50, 12);
        Assert.Equal(0.0, emptyStats.P95, 12);
        Assert.Equal(0.0, emptyStats.P99, 12);

        double[] onlyBad = { double.NaN, double.PositiveInfinity, double.NegativeInfinity };
        var badStats = DeviationStats.FromSignedSamples(onlyBad, toleranceMm: -2.0);
        Assert.Equal(0, badStats.SampleCount);
        Assert.Equal(0.0, badStats.ToleranceMm, 12);
        Assert.Equal(1.0, badStats.WithinToleranceShare, 12);

        // Non-positive tolerance clamps to 0.
        var clampedTol = DeviationStats.FromSignedSamples(new[] { -0.05, 0.0, 0.05 }, toleranceMm: -1.0);
        Assert.Equal(0.0, clampedTol.ToleranceMm, 12);
        Assert.Equal(1.0 / 3.0, clampedTol.WithinToleranceShare, 12);
    }

    [Fact]
    public void DeviationChecker_ComputeShapeStats_and_ComputeStats_measure_signed_offsets_accurately()
    {
        NativeLoader.Configure();

        var cubeMesh = MeshWelder.Weld(StlReader.Read(StlFixtures.WriteCube(10)), 1e-6);
        var exactBox = new BRepPrimAPI_MakeBox(new gp_Pnt(0, 0, 0), new gp_Pnt(10, 10, 10)).Shape();

        var exactStats = DeviationChecker.ComputeShapeStats(cubeMesh, exactBox, tol: 0.05);
        Assert.True(exactStats.SampleCount > 0);
        Assert.InRange(exactStats.MaxAbs, 0.0, 1e-3);
        Assert.InRange(exactStats.Rms, 0.0, 1e-3);
        Assert.Equal(1.0, exactStats.WithinToleranceShare, 6);

        // ComputeStats two-way maximum must agree with legacy DeviationChecker.Compute.
        var regions = PrimitiveClassifier.Classify(cubeMesh, new PrimitiveClassifier.Options(0.05, 12, 3));
        var triangleRegion = Enumerable.Repeat(-1, cubeMesh.TriangleCount).ToArray();
        for (int r = 0; r < regions.Count; r++)
            foreach (int t in regions[r].Triangles) triangleRegion[t] = r;

        double legacyMax = DeviationChecker.Compute(cubeMesh, regions, triangleRegion, exactBox, tol: 0.05);
        var twoWayStats = DeviationChecker.ComputeStats(cubeMesh, regions, triangleRegion, exactBox, tol: 0.05);
        Assert.True(twoWayStats.SampleCount > 0);
        Assert.Equal(legacyMax, twoWayStats.MaxAbs, 6);

        // Face offset +0.25 mm outward above the cube top face (away from cube edges/medial axis) -> +0.25 everywhere.
        var outwardFace = new BRepBuilderAPI_MakeFace(
            new gp_Pln(new gp_Pnt(0, 0, 10.25), new gp_Dir(0, 0, 1)), 2.0, 8.0, 2.0, 8.0).Face();
        var outwardStats = DeviationChecker.ComputeShapeStats(cubeMesh, outwardFace, tol: 0.05);
        Assert.True(outwardStats.SampleCount > 0);
        Assert.Equal(0.25, outwardStats.MinSigned, 4);
        Assert.Equal(0.25, outwardStats.MaxSigned, 4);
        Assert.Equal(0.25, outwardStats.Rms, 4);
        Assert.Equal(0.0, outwardStats.WithinToleranceShare, 6);

        // Face offset -0.25 mm inward below the cube top face -> -0.25 everywhere.
        var inwardFace = new BRepBuilderAPI_MakeFace(
            new gp_Pln(new gp_Pnt(0, 0, 9.75), new gp_Dir(0, 0, 1)), 2.0, 8.0, 2.0, 8.0).Face();
        var inwardStats = DeviationChecker.ComputeShapeStats(cubeMesh, inwardFace, tol: 0.05);
        Assert.True(inwardStats.SampleCount > 0);
        Assert.Equal(-0.25, inwardStats.MinSigned, 4);
        Assert.Equal(-0.25, inwardStats.MaxSigned, 4);
        Assert.Equal(0.25, inwardStats.Rms, 4);
        Assert.Equal(0.0, inwardStats.WithinToleranceShare, 6);
    }

    [Fact]
    public void PreviewMeshCodec_v3_round_trips_signed_deviation_and_summary_and_rejects_mismatched_lengths()
    {
        Assert.Equal(3, PreviewMeshCodec.CurrentVersion);

        var work = TempWorkDir();
        try
        {
            var path = Path.Combine(work, "part-preview-v3.bin");
            var summary = new PreviewDeviationSummary(
                MinSignedMm: -0.042f,
                MaxSignedMm: 0.068f,
                MaxAbsMm: 0.068f,
                RmsMm: 0.021f,
                P50Mm: 0.011f,
                P95Mm: 0.052f,
                P99Mm: 0.065f,
                WithinToleranceShare: 0.945f,
                ToleranceMm: 0.05f,
                SampleCount: 1024);

            var original = new PreviewMeshData(
                Buckets: new[]
                {
                    new PreviewSurfaceBucket(
                        PreviewSurfaceKind.Nurbs,
                        Positions: new float[] { 0, 0, 0, 10, 0, 0, 0, 10, 1 },
                        Indices: new[] { 0, 1, 2 },
                        Normals: new float[] { 0, 0, 1, 0, 0.1f, 0.995f, -0.1f, 0, 0.995f },
                        MeanCurvature: new float[] { -0.05f, 0.0f, 0.08f },
                        SignedDeviation: new float[] { -0.042f, 0.003f, 0.068f }),
                    new PreviewSurfaceBucket(
                        PreviewSurfaceKind.Plane,
                        Positions: new float[] { 1, 2, 3, 4, 5, 6, 7, 8, 9 },
                        Indices: new[] { 0, 1, 2 },
                        Normals: null,
                        MeanCurvature: null,
                        SignedDeviation: null)
                },
                EdgeSegments: new float[] { 0, 0, 0, 10, 0, 0 },
                IsoSegments: new float[] { 5, 0, 0, 5, 10, 1 },
                DeviationSummary: summary);

            PreviewMeshCodec.Write(path, original);

            using (var fs = File.OpenRead(path))
            using (var br = new BinaryReader(fs))
            {
                Assert.Equal(0x5048534Du, br.ReadUInt32());
                Assert.Equal(3, br.ReadInt32());
            }

            var read = PreviewMeshCodec.Read(path);

            Assert.Equal(2, read.Buckets.Count);
            Assert.Equal(original.Buckets[0].Positions, read.Buckets[0].Positions);
            Assert.Equal(original.Buckets[0].Indices, read.Buckets[0].Indices);
            Assert.Equal(original.Buckets[0].Normals, read.Buckets[0].Normals);
            Assert.Equal(original.Buckets[0].MeanCurvature, read.Buckets[0].MeanCurvature);
            Assert.Equal(original.Buckets[0].SignedDeviation, read.Buckets[0].SignedDeviation);

            Assert.Null(read.Buckets[1].Normals);
            Assert.Null(read.Buckets[1].MeanCurvature);
            Assert.Null(read.Buckets[1].SignedDeviation);

            Assert.Equal(original.EdgeSegments, read.EdgeSegments);
            Assert.Equal(original.IsoSegments, read.IsoSegments);
            Assert.Equal(summary, read.DeviationSummary);

            // Round-trip when DeviationSummary is null.
            var nullSummaryPath = Path.Combine(work, "part-preview-v3-nosummary.bin");
            var withoutSummary = original with { DeviationSummary = null };
            PreviewMeshCodec.Write(nullSummaryPath, withoutSummary);
            var readNoSummary = PreviewMeshCodec.Read(nullSummaryPath);
            Assert.Null(readNoSummary.DeviationSummary);
            Assert.Equal(original.Buckets[0].SignedDeviation, readNoSummary.Buckets[0].SignedDeviation);

            // Mismatched SignedDeviation length must throw ArgumentException on Write.
            var badLengthData = new PreviewMeshData(
                Buckets: new[]
                {
                    new PreviewSurfaceBucket(
                        PreviewSurfaceKind.Plane,
                        Positions: new float[] { 0, 0, 0, 1, 0, 0, 0, 1, 0 },
                        Indices: new[] { 0, 1, 2 },
                        SignedDeviation: new float[] { 0.01f, 0.02f }) // 2 != 3 vertices
                },
                EdgeSegments: Array.Empty<float>());

            Assert.Throws<ArgumentException>(() =>
                PreviewMeshCodec.Write(Path.Combine(work, "bad-dev-len.bin"), badLengthData));
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }

    [Fact]
    public void PreviewMeshCodec_reads_handcrafted_legacy_v1_and_v2_binaries_with_null_deviation_fields()
    {
        var work = TempWorkDir();
        try
        {
            // 1. Handcrafted legacy v1 binary.
            var v1Path = Path.Combine(work, "legacy-v1.bin");
            float[] v1Pos = { 0, 0, 0, 5, 0, 0, 0, 5, 0 };
            int[] v1Idx = { 0, 1, 2 };
            float[] v1Edges = { 0, 0, 0, 5, 0, 0 };

            using (var bw = new BinaryWriter(File.Create(v1Path)))
            {
                bw.Write(0x5048534Du); // magic 'MSHP'
                bw.Write(1);           // version 1
                bw.Write(1);           // bucket count
                bw.Write((byte)PreviewSurfaceKind.Cylinder);
                bw.Write(3);           // vertex count
                foreach (float f in v1Pos) bw.Write(f);
                bw.Write(v1Idx.Length);
                foreach (int idx in v1Idx) bw.Write(idx);
                bw.Write(2);           // edge point count (1 segment)
                foreach (float f in v1Edges) bw.Write(f);
            }

            var v1Read = PreviewMeshCodec.Read(v1Path);
            var v1Bucket = Assert.Single(v1Read.Buckets);
            Assert.Equal(PreviewSurfaceKind.Cylinder, v1Bucket.Kind);
            Assert.Equal(v1Pos, v1Bucket.Positions);
            Assert.Equal(v1Idx, v1Bucket.Indices);
            Assert.Null(v1Bucket.Normals);
            Assert.Null(v1Bucket.MeanCurvature);
            Assert.Null(v1Bucket.SignedDeviation);
            Assert.Equal(v1Edges, v1Read.EdgeSegments);
            Assert.NotNull(v1Read.IsoSegments);
            Assert.Empty(v1Read.IsoSegments!);
            Assert.Null(v1Read.DeviationSummary);

            // 2. Handcrafted legacy v2 binary (normals + curvature + iso-segments, no signed deviation).
            var v2Path = Path.Combine(work, "legacy-v2.bin");
            float[] v2Pos = { 0, 0, 0, 10, 0, 0, 0, 10, 2 };
            float[] v2Nrm = { 0, 0, 1, 0, 0, 1, 0, 0, 1 };
            float[] v2Curv = { -0.02f, 0.0f, 0.03f };
            int[] v2Idx = { 0, 1, 2 };
            float[] v2Edges = { 0, 0, 0, 10, 0, 0 };
            float[] v2Iso = { 5, 0, 0, 5, 10, 1 };

            using (var bw = new BinaryWriter(File.Create(v2Path)))
            {
                bw.Write(0x5048534Du); // magic 'MSHP'
                bw.Write(2);           // version 2
                bw.Write(1);           // bucket count
                bw.Write((byte)PreviewSurfaceKind.Nurbs);
                bw.Write(3);           // vertex count
                foreach (float f in v2Pos) bw.Write(f);
                bw.Write((byte)1);     // hasNormals
                foreach (float f in v2Nrm) bw.Write(f);
                bw.Write((byte)1);     // hasCurvature
                foreach (float f in v2Curv) bw.Write(f);
                bw.Write(v2Idx.Length);
                foreach (int idx in v2Idx) bw.Write(idx);
                bw.Write(2);           // edge point count
                foreach (float f in v2Edges) bw.Write(f);
                bw.Write(2);           // iso point count
                foreach (float f in v2Iso) bw.Write(f);
            }

            var v2Read = PreviewMeshCodec.Read(v2Path);
            var v2Bucket = Assert.Single(v2Read.Buckets);
            Assert.Equal(PreviewSurfaceKind.Nurbs, v2Bucket.Kind);
            Assert.Equal(v2Pos, v2Bucket.Positions);
            Assert.Equal(v2Nrm, v2Bucket.Normals);
            Assert.Equal(v2Curv, v2Bucket.MeanCurvature);
            Assert.Equal(v2Idx, v2Bucket.Indices);
            Assert.Null(v2Bucket.SignedDeviation);
            Assert.Equal(v2Edges, v2Read.EdgeSegments);
            Assert.Equal(v2Iso, v2Read.IsoSegments);
            Assert.Null(v2Read.DeviationSummary);

            // 3. Unknown future version must fail cleanly.
            var badVersionPath = Path.Combine(work, "future-v99.bin");
            using (var bw = new BinaryWriter(File.Create(badVersionPath)))
            {
                bw.Write(0x5048534Du);
                bw.Write(99);
            }
            Assert.Throws<InvalidDataException>(() => PreviewMeshCodec.Read(badVersionPath));
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }

    [Fact]
    public void PreviewMeshWriter_BuildFromShape_and_WriteFromShape_with_source_mesh_populate_signed_deviation_and_summary()
    {
        NativeLoader.Configure();

        var work = TempWorkDir();
        try
        {
            // 1. Cube fixture vs exact OCCT box.
            var cubeStl = FixtureOrGenerated("cube_10.stl", () => StlFixtures.WriteCube(10));
            var cubeMesh = MeshWelder.Weld(StlReader.Read(cubeStl), 1e-6);
            var boxShape = new BRepPrimAPI_MakeBox(new gp_Pnt(0, 0, 0), new gp_Pnt(10, 10, 10)).Shape();

            var cubePreview = PreviewMeshWriter.BuildFromShape(boxShape, cubeMesh.Diagonal, cubeMesh, toleranceMm: 0.05);
            Assert.NotEmpty(cubePreview.Buckets);
            foreach (var bucket in cubePreview.Buckets)
            {
                Assert.NotNull(bucket.SignedDeviation);
                Assert.Equal(bucket.Positions.Length / 3, bucket.SignedDeviation!.Length);
                Assert.All(bucket.SignedDeviation, d => Assert.True(float.IsFinite(d)));
            }
            Assert.NotNull(cubePreview.DeviationSummary);
            Assert.True(cubePreview.DeviationSummary!.SampleCount > 0);
            Assert.True(cubePreview.DeviationSummary.RmsMm >= 0f && float.IsFinite(cubePreview.DeviationSummary.RmsMm));
            Assert.InRange(cubePreview.DeviationSummary.WithinToleranceShare, 0.95f, 1.0f);

            // 2. Cylinder fixture vs exact OCCT cylinder, including WriteFromShape -> PreviewMeshCodec.Read round-trip.
            var cylStl = FixtureOrGenerated("cylinder_r20_h30.stl", () => StlFixtures.WriteCylinder(20, 30, 256));
            var cylMesh = MeshWelder.Weld(StlReader.Read(cylStl), 1e-6);
            var cylShape = new BRepPrimAPI_MakeCylinder(20.0, 30.0).Shape();

            var previewPath = Path.Combine(work, "cyl-preview.bin");
            PreviewMeshWriter.WriteFromShape(cylShape, previewPath, cylMesh.Diagonal, cylMesh, toleranceMm: 0.05);

            var cylPreview = PreviewMeshCodec.Read(previewPath);
            Assert.Contains(cylPreview.Buckets, b => b.Kind == PreviewSurfaceKind.Cylinder);
            Assert.Contains(cylPreview.Buckets, b => b.Kind == PreviewSurfaceKind.Plane);
            foreach (var bucket in cylPreview.Buckets)
            {
                Assert.NotNull(bucket.SignedDeviation);
                Assert.Equal(bucket.Positions.Length / 3, bucket.SignedDeviation!.Length);
                Assert.All(bucket.SignedDeviation, d => Assert.True(float.IsFinite(d)));
            }
            Assert.NotNull(cylPreview.DeviationSummary);
            Assert.True(cylPreview.DeviationSummary!.SampleCount > 0);
            Assert.InRange(cylPreview.DeviationSummary.WithinToleranceShare, 0.9f, 1.0f);

            // 3. Legacy overload without sourceMesh keeps SignedDeviation and DeviationSummary null.
            var legacyPreview = PreviewMeshWriter.BuildFromShape(boxShape, cubeMesh.Diagonal);
            Assert.Null(legacyPreview.DeviationSummary);
            Assert.All(legacyPreview.Buckets, b => Assert.Null(b.SignedDeviation));
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }

    [Fact]
    public void ConversionPipeline_Run_on_cylinder_fixture_populates_deviation_v3_preview_and_report_json()
    {
        NativeLoader.Configure();
        var work = TempWorkDir();
        try
        {
            var stlPath = FixtureOrGenerated("cylinder_r20_h30.stl", () => StlFixtures.WriteCylinder(20, 30, 256));
            var result = ConversionPipeline.Run(stlPath, new ConversionOptions
            {
                WorkingDirectory = work,
                WriteIges = false
            });

            Assert.True(result.IsValidSolid, string.Join("; ", result.Warnings));
            Assert.NotNull(result.Deviation);
            var dev = result.Deviation!;
            Assert.True(dev.SampleCount > 0);
            Assert.True(dev.Rms >= 0.0 && double.IsFinite(dev.Rms));
            Assert.True(dev.P50 >= 0.0 && dev.P50 <= dev.P95 + 1e-12);
            Assert.True(dev.P95 <= dev.P99 + 1e-12);
            Assert.True(dev.P99 <= dev.MaxAbs + 1e-12);
            Assert.True(dev.WithinToleranceShare > 0.9, $"Expected > 0.9 within tolerance, got {dev.WithinToleranceShare}");
            Assert.Equal(dev.MaxAbs, result.SurfaceDeviation, 9);

            // Verify part-preview.bin is v3 and carries signed deviation + summary.
            Assert.False(string.IsNullOrWhiteSpace(result.PreviewPath));
            Assert.True(File.Exists(result.PreviewPath));
            using (var fs = File.OpenRead(result.PreviewPath!))
            using (var br = new BinaryReader(fs))
            {
                Assert.Equal(0x5048534Du, br.ReadUInt32());
                Assert.Equal(3, br.ReadInt32());
            }

            var preview = PreviewMeshCodec.Read(result.PreviewPath!);
            Assert.NotEmpty(preview.Buckets);
            foreach (var bucket in preview.Buckets)
            {
                Assert.NotNull(bucket.SignedDeviation);
                Assert.Equal(bucket.Positions.Length / 3, bucket.SignedDeviation!.Length);
                Assert.All(bucket.SignedDeviation, d => Assert.True(float.IsFinite(d)));
            }
            Assert.NotNull(preview.DeviationSummary);
            Assert.True(preview.DeviationSummary!.SampleCount > 0);

            // Verify report.json carries the new metrology JSON fields and round-trips to ConversionReport.
            var reportPath = Path.Combine(work, "report.json");
            Assert.True(File.Exists(reportPath));
            var reportJson = File.ReadAllText(reportPath);

            using (var doc = JsonDocument.Parse(reportJson))
            {
                var root = doc.RootElement;
                foreach (var key in new[]
                {
                    "deviation_rms",
                    "deviation_p50",
                    "deviation_p95",
                    "deviation_p99",
                    "deviation_min_signed",
                    "deviation_max_signed",
                    "within_tolerance_share"
                })
                {
                    Assert.True(root.TryGetProperty(key, out var prop), $"report.json missing '{key}'");
                    Assert.Equal(JsonValueKind.Number, prop.ValueKind);
                    Assert.True(double.IsFinite(prop.GetDouble()));
                }
            }

            var report = JsonSerializer.Deserialize<ConversionReport>(reportJson);
            Assert.NotNull(report);
            Assert.NotNull(report!.DeviationRms);
            Assert.NotNull(report.DeviationP50);
            Assert.NotNull(report.DeviationP95);
            Assert.NotNull(report.DeviationP99);
            Assert.NotNull(report.DeviationMinSigned);
            Assert.NotNull(report.DeviationMaxSigned);
            Assert.NotNull(report.WithinToleranceShare);
            Assert.Equal(dev.Rms, report.DeviationRms!.Value, 6);
            Assert.Equal(dev.P95, report.DeviationP95!.Value, 6);
            Assert.Equal(dev.WithinToleranceShare, report.WithinToleranceShare!.Value, 6);
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }

    [Fact]
    public void ConversionPipeline_Run_on_cube_fixture_reports_near_zero_metrology_and_legacy_report_deserializes()
    {
        NativeLoader.Configure();
        var work = TempWorkDir();
        try
        {
            var stlPath = FixtureOrGenerated("cube_10.stl", () => StlFixtures.WriteCube(10));
            var result = ConversionPipeline.Run(stlPath, new ConversionOptions
            {
                WorkingDirectory = work,
                WriteIges = false
            });

            Assert.True(result.IsValidSolid, string.Join("; ", result.Warnings));
            Assert.NotNull(result.Deviation);
            Assert.True(result.Deviation!.SampleCount > 0);
            Assert.InRange(result.Deviation.Rms, 0.0, 0.01);
            Assert.True(result.Deviation.WithinToleranceShare > 0.99);

            Assert.False(string.IsNullOrWhiteSpace(result.PreviewPath));
            var preview = PreviewMeshCodec.Read(result.PreviewPath!);
            Assert.NotNull(preview.DeviationSummary);
            Assert.True(preview.DeviationSummary!.SampleCount > 0);
            Assert.All(preview.Buckets, b =>
            {
                Assert.NotNull(b.SignedDeviation);
                Assert.Equal(b.Positions.Length / 3, b.SignedDeviation!.Length);
            });

            var reportPath = Path.Combine(work, "report.json");
            Assert.True(File.Exists(reportPath));
            var reportJson = File.ReadAllText(reportPath);
            Assert.Contains("\"deviation_rms\"", reportJson);
            Assert.Contains("\"deviation_p95\"", reportJson);
            Assert.Contains("\"within_tolerance_share\"", reportJson);

            // Backward compatibility: pre-Phase-10 report.json without metrology keys deserializes cleanly.
            var legacy = JsonSerializer.Deserialize<ConversionReport>(
                "{\"result_kind\":\"prismatic\",\"output_faces\":6,\"triangles\":12,\"surface_deviation\":0.001}");
            Assert.NotNull(legacy);
            Assert.Null(legacy!.DeviationRms);
            Assert.Null(legacy.DeviationP95);
            Assert.Null(legacy.WithinToleranceShare);
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }

    [Fact]
    public void ConversionPipeline_Run_freeform_populates_deviation_stats_v3_preview_and_report_json()
    {
        NativeLoader.Configure();
        var work = TempWorkDir();
        try
        {
            var sheetTris = new List<(Vec3, Vec3, Vec3)>();
            const int n = 16;
            for (int iy = 0; iy < n; iy++)
            for (int ix = 0; ix < n; ix++)
            {
                Vec3 Pt(int x, int y)
                {
                    double u = x * 5.0, v = y * 5.0;
                    double z = 8.0 * Math.Sin(u * Math.PI / 80.0) * Math.Sin(v * Math.PI / 80.0);
                    return new Vec3(u, v, z);
                }
                var a = Pt(ix, iy); var b = Pt(ix + 1, iy);
                var c = Pt(ix + 1, iy + 1); var d = Pt(ix, iy + 1);
                sheetTris.Add((a, b, c));
                sheetTris.Add((a, c, d));
            }
            var sheetPath = Path.Combine(work, "sheet.stl");
            WriteBinaryStl(sheetPath, sheetTris);

            var result = ConversionPipeline.Run(sheetPath, new ConversionOptions
            {
                WorkingDirectory = work,
                Mode = ConversionMode.Freeform,
                WriteIges = false,
                Freeform = new FreeformOptions(Detail: FreeformDetailPreset.Coarse, TargetQuads: 80)
            });

            Assert.NotNull(result.Deviation);
            Assert.True(result.Deviation!.SampleCount > 0);
            Assert.True(result.Deviation.Rms >= 0.0 && double.IsFinite(result.Deviation.Rms));

            Assert.False(string.IsNullOrWhiteSpace(result.PreviewPath));
            var preview = PreviewMeshCodec.Read(result.PreviewPath!);
            var nurbsBucket = Assert.Single(preview.Buckets, b => b.Kind == PreviewSurfaceKind.Nurbs);
            Assert.NotNull(nurbsBucket.SignedDeviation);
            Assert.Equal(nurbsBucket.Positions.Length / 3, nurbsBucket.SignedDeviation!.Length);
            Assert.All(nurbsBucket.SignedDeviation, d => Assert.True(float.IsFinite(d)));
            Assert.NotNull(preview.DeviationSummary);
            Assert.True(preview.DeviationSummary!.SampleCount > 0);

            var reportJson = File.ReadAllText(Path.Combine(work, "report.json"));
            Assert.Contains("\"deviation_rms\"", reportJson);
            Assert.Contains("\"deviation_p95\"", reportJson);
            Assert.Contains("\"within_tolerance_share\"", reportJson);
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }

    private static void WriteBinaryStl(string path, List<(Vec3 A, Vec3 B, Vec3 C)> tris)
    {
        using var bw = new BinaryWriter(File.Create(path));
        bw.Write(new byte[80]);
        bw.Write((uint)tris.Count);
        foreach (var (a, b, c) in tris)
        {
            var n = Vec3.Cross(b - a, c - a);
            if (n.Length > 1e-12) n = n.Normalized();
            bw.Write((float)n.X); bw.Write((float)n.Y); bw.Write((float)n.Z);
            bw.Write((float)a.X); bw.Write((float)a.Y); bw.Write((float)a.Z);
            bw.Write((float)b.X); bw.Write((float)b.Y); bw.Write((float)b.Z);
            bw.Write((float)c.X); bw.Write((float)c.Y); bw.Write((float)c.Z);
            bw.Write((ushort)0);
        }
    }
}
