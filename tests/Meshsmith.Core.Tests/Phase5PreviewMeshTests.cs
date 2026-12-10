using Meshsmith.Core.Export;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Report;
using Occt;

namespace Meshsmith.Core.Tests;

public class Phase5PreviewMeshTests
{
    private static string TempWorkDir()
    {
        var dir = Path.Combine(Path.GetTempPath(), "meshsmith-p5-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(dir);
        return dir;
    }

    [Fact]
    public void PreviewMeshCodec_round_trips_buckets_and_edges_and_rejects_corrupt_header()
    {
        var work = TempWorkDir();
        try
        {
            var path = Path.Combine(work, "part-preview.bin");
            var original = new PreviewMeshData(
                Buckets: new[]
                {
                    new PreviewSurfaceBucket(
                        PreviewSurfaceKind.Plane,
                        new float[] { 0, 0, 0, 10, 0, 0, 0, 10, 0 },
                        new[] { 0, 1, 2 }),
                    new PreviewSurfaceBucket(
                        PreviewSurfaceKind.Torus,
                        new float[] { 1, 2, 3, 4, 5, 6, 7, 8, 9 },
                        new[] { 0, 1, 2 }),
                    new PreviewSurfaceBucket(
                        PreviewSurfaceKind.Nurbs,
                        new float[] { -1, -2, -3, 2, 0, 1, 0, 3, -1 },
                        new[] { 0, 1, 2 })
                },
                EdgeSegments: new float[] { 0, 0, 0, 10, 0, 0, 10, 0, 0, 0, 10, 0 });

            PreviewMeshCodec.Write(path, original);
            var read = PreviewMeshCodec.Read(path);

            Assert.Equal(3, read.Buckets.Count);
            Assert.Equal(PreviewSurfaceKind.Plane, read.Buckets[0].Kind);
            Assert.Equal(PreviewSurfaceKind.Torus, read.Buckets[1].Kind);
            Assert.Equal(PreviewSurfaceKind.Nurbs, read.Buckets[2].Kind);
            Assert.Equal(original.Buckets[1].Positions, read.Buckets[1].Positions);
            Assert.Equal(original.Buckets[2].Indices, read.Buckets[2].Indices);
            Assert.Equal(original.EdgeSegments, read.EdgeSegments);

            var badPath = Path.Combine(work, "bad.bin");
            File.WriteAllBytes(badPath, new byte[] { 1, 2, 3, 4, 5, 6, 7, 8 });
            Assert.Throws<InvalidDataException>(() => PreviewMeshCodec.Read(badPath));
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }

    [Fact]
    public void PreviewMeshWriter_applies_location_transform_and_outward_reversed_face_winding()
    {
        NativeLoader.Configure();
        var box = new BRepPrimAPI_MakeBox(new gp_Pnt(0, 0, 0), new gp_Pnt(10, 20, 30)).Shape;
        var trsf = new gp_Trsf();
        trsf.SetTranslation(new gp_Vec(100, 200, 300));
        var moved = box.Located(new TopLoc_Location(trsf));

        var preview = PreviewMeshWriter.BuildFromShape(moved, diagonalMm: 40.0);

        Assert.Single(preview.Buckets);
        var bucket = preview.Buckets[0];
        Assert.Equal(PreviewSurfaceKind.Plane, bucket.Kind);
        Assert.True(bucket.Indices.Length >= 36); // 6 faces * 2 tris * 3 indices
        Assert.True(preview.EdgeSegments.Length >= 12 * 6); // 12 edges * 6 floats

        // Every vertex must sit inside the translated [100..110] x [200..220] x [300..330] box.
        var center = new Vec3(105, 210, 315);
        for (int i = 0; i < bucket.Positions.Length; i += 3)
        {
            Assert.InRange(bucket.Positions[i], 99.9, 110.1);
            Assert.InRange(bucket.Positions[i + 1], 199.9, 220.1);
            Assert.InRange(bucket.Positions[i + 2], 299.9, 330.1);
        }

        // Every triangle winding must face outward away from the box centre.
        for (int i = 0; i < bucket.Indices.Length; i += 3)
        {
            int ia = bucket.Indices[i] * 3;
            int ib = bucket.Indices[i + 1] * 3;
            int ic = bucket.Indices[i + 2] * 3;
            var a = new Vec3(bucket.Positions[ia], bucket.Positions[ia + 1], bucket.Positions[ia + 2]);
            var b = new Vec3(bucket.Positions[ib], bucket.Positions[ib + 1], bucket.Positions[ib + 2]);
            var c = new Vec3(bucket.Positions[ic], bucket.Positions[ic + 1], bucket.Positions[ic + 2]);
            var normal = Vec3.Cross(b - a, c - a);
            var centroid = (a + b + c) / 3.0;
            Assert.True(Vec3.Dot(normal, centroid - center) > 0,
                "Expected outward-facing triangle winding after TopAbs_REVERSED handling.");
        }
    }

    [Fact]
    public void Prismatic_and_freeform_pipelines_write_readable_preview_bins()
    {
        NativeLoader.Configure();
        var work1 = TempWorkDir();
        var work2 = TempWorkDir();
        try
        {
            var washer = StlFixtures.WriteWasher(30, 10, 10, 48);

            var prismatic = ConversionPipeline.Run(washer, new ConversionOptions
            {
                WorkingDirectory = work1,
                WriteIges = false
            });

            Assert.False(string.IsNullOrWhiteSpace(prismatic.PreviewPath));
            Assert.True(File.Exists(prismatic.PreviewPath));
            var pData = PreviewMeshCodec.Read(prismatic.PreviewPath!);
            Assert.Contains(pData.Buckets, b => b.Kind == PreviewSurfaceKind.Plane);
            Assert.Contains(pData.Buckets, b => b.Kind == PreviewSurfaceKind.Cylinder);
            Assert.True(pData.EdgeSegments.Length > 0);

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
            var sheet = Path.Combine(work2, "p5sheet.stl");
            WriteBinaryStl(sheet, sheetTris);
            var freeform = ConversionPipeline.Run(sheet, new ConversionOptions
            {
                WorkingDirectory = work2,
                Mode = ConversionMode.Freeform,
                WriteIges = false,
                Freeform = new FreeformOptions(Detail: FreeformDetailPreset.Coarse, TargetQuads: 80)
            });

            Assert.False(string.IsNullOrWhiteSpace(freeform.PreviewPath));
            Assert.True(File.Exists(freeform.PreviewPath));
            var fData = PreviewMeshCodec.Read(freeform.PreviewPath!);
            Assert.Contains(fData.Buckets, b => b.Kind == PreviewSurfaceKind.Nurbs);
            Assert.True(fData.EdgeSegments.Length > 0);
        }
        finally
        {
            if (Directory.Exists(work1)) Directory.Delete(work1, true);
            if (Directory.Exists(work2)) Directory.Delete(work2, true);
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
