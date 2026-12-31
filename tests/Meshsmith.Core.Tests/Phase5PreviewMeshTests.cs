using Meshsmith.Core.Export;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Report;
using OCC.Core.BRepAlgoAPI;
using OCC.Core.BRepBuilderAPI;
using OCC.Core.BRepPrimAPI;
using OCC.Core.Geom;
using OCC.Core.TColStd;
using OCC.Core.TColgp;
using OCC.Core.TopLoc;
using OCC.Core.gp;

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
        var box = new BRepPrimAPI_MakeBox(new gp_Pnt(0, 0, 0), new gp_Pnt(10, 20, 30)).Shape();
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
            Assert.NotNull(fData.IsoSegments);
            Assert.True(fData.IsoSegments!.Length > 0);
        }
        finally
        {
            if (Directory.Exists(work1)) Directory.Delete(work1, true);
            if (Directory.Exists(work2)) Directory.Delete(work2, true);
        }
    }

    [Fact]
    public void PreviewMeshCodec_v2_round_trips_normals_curvature_and_iso_segments_and_rejects_unknown_version()
    {
        var work = TempWorkDir();
        try
        {
            var path = Path.Combine(work, "part-preview-v2.bin");
            var original = new PreviewMeshData(
                Buckets: new[]
                {
                    new PreviewSurfaceBucket(
                        PreviewSurfaceKind.Nurbs,
                        new float[] { 0, 0, 0, 10, 0, 0, 0, 10, 0 },
                        new[] { 0, 1, 2 },
                        Normals: new float[] { 0, 0, 1, 0, 0.1f, 0.995f, -0.1f, 0, 0.995f },
                        MeanCurvature: new float[] { -0.05f, 0.0f, 0.08f }),
                    new PreviewSurfaceBucket(
                        PreviewSurfaceKind.Plane,
                        new float[] { 1, 2, 3, 4, 5, 6, 7, 8, 9 },
                        new[] { 0, 1, 2 })
                },
                EdgeSegments: new float[] { 0, 0, 0, 10, 0, 0 },
                IsoSegments: new float[] { 5, 0, 0, 5, 10, 0, 0, 5, 0, 10, 5, 0 });

            PreviewMeshCodec.Write(path, original);

            using (var fs = File.OpenRead(path))
            using (var br = new BinaryReader(fs))
            {
                Assert.Equal(0x5048534Du, br.ReadUInt32());
                Assert.Equal(PreviewMeshCodec.CurrentVersion, br.ReadInt32());
            }

            var read = PreviewMeshCodec.Read(path);

            Assert.True(PreviewMeshCodec.CurrentVersion >= 2);
            Assert.Equal(2, read.Buckets.Count);
            Assert.Equal(original.Buckets[0].Normals, read.Buckets[0].Normals);
            Assert.Equal(original.Buckets[0].MeanCurvature, read.Buckets[0].MeanCurvature);
            Assert.Null(read.Buckets[1].Normals);
            Assert.Null(read.Buckets[1].MeanCurvature);
            Assert.Equal(original.EdgeSegments, read.EdgeSegments);
            Assert.Equal(original.IsoSegments, read.IsoSegments);

            var badVerPath = Path.Combine(work, "bad-version.bin");
            using (var bw = new BinaryWriter(File.Create(badVerPath)))
            {
                bw.Write(0x5048534Du);
                bw.Write(99);
            }
            Assert.Throws<InvalidDataException>(() => PreviewMeshCodec.Read(badVerPath));
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }

    [Fact]
    public void PreviewMeshCodec_reads_legacy_v1_files_with_null_normals_and_empty_iso_segments()
    {
        var work = TempWorkDir();
        try
        {
            var path = Path.Combine(work, "legacy-v1.bin");
            float[] expectedPos = { 0, 0, 0, 5, 0, 0, 0, 5, 0 };
            int[] expectedIdx = { 0, 1, 2 };
            float[] expectedEdges = { 0, 0, 0, 5, 0, 0 };

            using (var bw = new BinaryWriter(File.Create(path)))
            {
                bw.Write(0x5048534Du); // magic 'MSHP'
                bw.Write(1);           // legacy v1
                bw.Write(1);           // bucket count
                bw.Write((byte)PreviewSurfaceKind.Cylinder);
                bw.Write(3);           // vertex count
                foreach (float f in expectedPos) bw.Write(f);
                bw.Write(expectedIdx.Length);
                foreach (int idx in expectedIdx) bw.Write(idx);
                bw.Write(2);           // edge point count (1 segment)
                foreach (float f in expectedEdges) bw.Write(f);
            }

            var read = PreviewMeshCodec.Read(path);

            Assert.Single(read.Buckets);
            Assert.Equal(PreviewSurfaceKind.Cylinder, read.Buckets[0].Kind);
            Assert.Equal(expectedPos, read.Buckets[0].Positions);
            Assert.Equal(expectedIdx, read.Buckets[0].Indices);
            Assert.Null(read.Buckets[0].Normals);
            Assert.Null(read.Buckets[0].MeanCurvature);
            Assert.Equal(expectedEdges, read.EdgeSegments);
            Assert.NotNull(read.IsoSegments);
            Assert.Empty(read.IsoSegments!);
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }

    [Fact]
    public void PreviewMeshWriter_extracts_analytical_normals_curvature_and_iso_curves_on_curved_and_rotated_shapes()
    {
        NativeLoader.Configure();

        // 1. Rotated + translated box verifies analytical normals match face.Location without double-rotation.
        var box = new BRepPrimAPI_MakeBox(new gp_Pnt(-5, -10, -15), new gp_Pnt(5, 10, 15)).Shape();
        var rotTrsf = new gp_Trsf();
        rotTrsf.SetRotation(new gp_Ax1(new gp_Pnt(0, 0, 0), new gp_Dir(0, 0, 1)), Math.PI / 2.0);
        var transTrsf = new gp_Trsf();
        transTrsf.SetTranslation(new gp_Vec(40, -20, 10));
        var boxTrsf = transTrsf.Multiplied(rotTrsf);
        var movedBox = box.Located(new TopLoc_Location(boxTrsf));
        var boxPreview = PreviewMeshWriter.BuildFromShape(movedBox, diagonalMm: 40.0);

        Assert.Single(boxPreview.Buckets);
        var boxBucket = boxPreview.Buckets[0];
        Assert.NotNull(boxBucket.Normals);
        Assert.NotNull(boxBucket.MeanCurvature);
        Assert.Equal(boxBucket.Positions.Length, boxBucket.Normals!.Length);
        Assert.Equal(boxBucket.Positions.Length / 3, boxBucket.MeanCurvature!.Length);

        var boxCenter = new Vec3(40, -20, 10);
        for (int i = 0; i < boxBucket.Positions.Length; i += 3)
        {
            var p = new Vec3(boxBucket.Positions[i], boxBucket.Positions[i + 1], boxBucket.Positions[i + 2]);
            var n = new Vec3(boxBucket.Normals[i], boxBucket.Normals[i + 1], boxBucket.Normals[i + 2]);
            Assert.InRange(n.Length, 0.995, 1.005);
            Assert.True(Vec3.Dot(n, p - boxCenter) > 0, "Expected rotated box analytical vertex normal to point outward.");
            Assert.InRange(boxBucket.MeanCurvature[i / 3], -1e-4f, 1e-4f);
        }

        // 2. Convex sphere + hollow cylinder (outer convex vs inner concave) verify unit normals and curvature signs.
        var sphere = new BRepPrimAPI_MakeSphere(10.0).Shape();
        var spherePreview = PreviewMeshWriter.BuildFromShape(sphere, diagonalMm: 20.0);
        var sphereBucket = Assert.Single(spherePreview.Buckets);
        Assert.Equal(PreviewSurfaceKind.Sphere, sphereBucket.Kind);
        Assert.NotNull(sphereBucket.Normals);
        Assert.NotNull(sphereBucket.MeanCurvature);

        int positiveSphereCurv = 0;
        for (int v = 0; v < sphereBucket.Positions.Length / 3; v++)
        {
            var p = new Vec3(sphereBucket.Positions[v * 3], sphereBucket.Positions[v * 3 + 1], sphereBucket.Positions[v * 3 + 2]);
            var n = new Vec3(sphereBucket.Normals![v * 3], sphereBucket.Normals[v * 3 + 1], sphereBucket.Normals[v * 3 + 2]);
            Assert.InRange(n.Length, 0.995, 1.005);
            Assert.True(Vec3.Dot(n, p.Normalized()) > 0.98, "Expected outward analytical sphere normal.");
            float h = sphereBucket.MeanCurvature![v];
            Assert.True(float.IsFinite(h));
            if (h > 0.05f && h < 0.15f) positiveSphereCurv++;
        }
        Assert.True(positiveSphereCurv > sphereBucket.MeanCurvature!.Length / 2,
            $"Expected convex R=10 sphere to have positive mean curvature (~+0.1), got min={sphereBucket.MeanCurvature.Min():F4}, max={sphereBucket.MeanCurvature.Max():F4}, first={sphereBucket.MeanCurvature[0]:F4}.");

        var outerCyl = new BRepPrimAPI_MakeCylinder(20.0, 20.0).Shape();
        var innerCyl = new BRepPrimAPI_MakeCylinder(8.0, 20.0).Shape();
        var tube = new BRepAlgoAPI_Cut(outerCyl, innerCyl).Shape();
        var tubePreview = PreviewMeshWriter.BuildFromShape(tube, diagonalMm: 45.0);
        var cylBucket = Assert.Single(tubePreview.Buckets, b => b.Kind == PreviewSurfaceKind.Cylinder);
        Assert.NotNull(cylBucket.MeanCurvature);
        Assert.Contains(cylBucket.MeanCurvature!, h => h > 0.01f);   // convex outer wall
        Assert.Contains(cylBucket.MeanCurvature!, h => h < -0.04f);  // concave inner bore

        // 3. Curved multi-span B-spline dome verifies NURBS analytical normals, curvature, and non-empty IsoSegments.
        const int nPoles = 10; // 7 spans -> 6 internal knots (> 5 -> exercises subsampling)
        var poles = new TColgp_Array2OfPnt(1, nPoles, 1, nPoles);
        for (int iu = 1; iu <= nPoles; iu++)
        for (int iv = 1; iv <= nPoles; iv++)
        {
            double x = (iu - 1) * 10.0;
            double y = (iv - 1) * 10.0;
            double z = 12.0 * Math.Sin(x * Math.PI / 90.0) * Math.Sin(y * Math.PI / 90.0);
            poles.SetValue(iu, iv, new gp_Pnt(x, y, z));
        }

        const int nKnots = nPoles - 3 + 1; // 8 distinct clamped knots (0..7)
        var knots = new TColStd_Array1OfReal(1, nKnots);
        var mults = new TColStd_Array1OfInteger(1, nKnots);
        for (int k = 1; k <= nKnots; k++)
        {
            knots.SetValue(k, (k - 1) / (double)(nKnots - 1));
            mults.SetValue(k, (k == 1 || k == nKnots) ? 4 : 1);
        }

        var bspline = new Geom_BSplineSurface(poles, knots, knots, mults, mults, 3, 3);
        var bsplineFace = new BRepBuilderAPI_MakeFace(bspline, 1e-6).Face();
        var nurbsPreview = PreviewMeshWriter.BuildFromShape(bsplineFace, diagonalMm: 130.0);

        var nurbsBucket = Assert.Single(nurbsPreview.Buckets, b => b.Kind == PreviewSurfaceKind.Nurbs);
        Assert.NotNull(nurbsBucket.Normals);
        Assert.NotNull(nurbsBucket.MeanCurvature);
        Assert.Equal(nurbsBucket.Positions.Length, nurbsBucket.Normals!.Length);
        Assert.Equal(nurbsBucket.Positions.Length / 3, nurbsBucket.MeanCurvature!.Length);

        for (int i = 0; i < nurbsBucket.Normals.Length; i += 3)
        {
            var n = new Vec3(nurbsBucket.Normals[i], nurbsBucket.Normals[i + 1], nurbsBucket.Normals[i + 2]);
            Assert.InRange(n.Length, 0.995, 1.005);
        }
        Assert.All(nurbsBucket.MeanCurvature, h => Assert.True(float.IsFinite(h)));
        Assert.Contains(nurbsBucket.MeanCurvature, h => Math.Abs(h) > 1e-4f);

        Assert.NotNull(nurbsPreview.IsoSegments);
        Assert.True(nurbsPreview.IsoSegments!.Length > 0);
        Assert.Equal(0, nurbsPreview.IsoSegments.Length % 6);
        Assert.All(nurbsPreview.IsoSegments, v => Assert.True(float.IsFinite(v)));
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
