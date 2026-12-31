using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Xunit;

namespace Meshsmith.Core.Tests;

public sealed class DatumAlignerTests
{
    private static void AssertRigidRightHanded(double[] m)
    {
        Assert.Equal(16, m.Length);
        Assert.Equal(0.0, m[12], 12);
        Assert.Equal(0.0, m[13], 12);
        Assert.Equal(0.0, m[14], 12);
        Assert.Equal(1.0, m[15], 12);

        // Check R^T * R = I within 1e-10
        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                double dot = m[0 * 4 + i] * m[0 * 4 + j]
                           + m[1 * 4 + i] * m[1 * 4 + j]
                           + m[2 * 4 + i] * m[2 * 4 + j];
                double expected = i == j ? 1.0 : 0.0;
                Assert.True(Math.Abs(dot - expected) < 1e-10,
                    $"R^T*R[{i},{j}] = {dot}, expected {expected}");
            }
        }

        // Check det(R) == +1.0 (strictly right-handed, never a reflection)
        double det =
            m[0] * (m[5] * m[10] - m[6] * m[9]) -
            m[1] * (m[4] * m[10] - m[6] * m[8]) +
            m[2] * (m[4] * m[9] - m[5] * m[8]);
        Assert.True(Math.Abs(det - 1.0) < 1e-10, $"Expected det(R) == +1.0, got {det}");
    }

    private static Vec3 TransformPoint(double[] m, Vec3 p) => new(
        m[0] * p.X + m[1] * p.Y + m[2] * p.Z + m[3],
        m[4] * p.X + m[5] * p.Y + m[6] * p.Z + m[7],
        m[8] * p.X + m[9] * p.Y + m[10] * p.Z + m[11]);

    private static double[] BuildRotationTranslation(Vec3 axis, double angleRad, Vec3 translation)
    {
        var u = axis.Normalized();
        double c = Math.Cos(angleRad), s = Math.Sin(angleRad), t = 1.0 - c;
        return new[]
        {
            t * u.X * u.X + c,         t * u.X * u.Y - s * u.Z, t * u.X * u.Z + s * u.Y, translation.X,
            t * u.X * u.Y + s * u.Z,   t * u.Y * u.Y + c,       t * u.Y * u.Z - s * u.X, translation.Y,
            t * u.X * u.Z - s * u.Y,   t * u.Y * u.Z + s * u.X, t * u.Z * u.Z + c,       translation.Z,
            0.0,                       0.0,                     0.0,                     1.0
        };
    }

    /// <summary>
    /// Builds a watertight rectangular block [0..lx] x [0..ly] x [0..lz] with an off-center
    /// cylindrical through-bore along Z at (boreX, boreY) of radius boreR.
    /// </summary>
    private static MeshData BuildBlockWithThroughBore(
        double lx, double ly, double lz,
        double boreX, double boreY, double boreR,
        int segsPerSide = 12)
    {
        // Parameterize 4*segsPerSide outer perimeter vertices CCW around the rectangle and match
        // them 1:1 with 4*segsPerSide circular bore vertices CCW around (boreX, boreY).
        int n = 4 * segsPerSide;
        var outer2d = new Vec2[n];
        var inner2d = new Vec2[n];

        for (int i = 0; i < n; i++)
        {
            int side = i / segsPerSide;
            double frac = (double)(i % segsPerSide) / segsPerSide;
            outer2d[i] = side switch
            {
                0 => new Vec2(frac * lx, 0.0),               // bottom edge (y=0, +x)
                1 => new Vec2(lx, frac * ly),                // right edge (x=lx, +y)
                2 => new Vec2((1.0 - frac) * lx, ly),        // top edge (y=ly, -x)
                _ => new Vec2(0.0, (1.0 - frac) * ly)        // left edge (x=0, -y)
            };

            // Radial projection onto the bore circle from (boreX, boreY) so radial quads never twist.
            var d = new Vec2(outer2d[i].X - boreX, outer2d[i].Y - boreY);
            double ang = Math.Atan2(d.Y, d.X);
            inner2d[i] = new Vec2(boreX + boreR * Math.Cos(ang), boreY + boreR * Math.Sin(ang));
        }

        // Vertices:
        // [0 .. n-1]       : outer bottom (z = 0)
        // [n .. 2n-1]      : inner bottom (z = 0)
        // [2n .. 3n-1]     : outer top    (z = lz)
        // [3n .. 4n-1]     : inner top    (z = lz)
        var verts = new Vec3[4 * n];
        for (int i = 0; i < n; i++)
        {
            verts[i] = new Vec3(outer2d[i].X, outer2d[i].Y, 0.0);
            verts[n + i] = new Vec3(inner2d[i].X, inner2d[i].Y, 0.0);
            verts[2 * n + i] = new Vec3(outer2d[i].X, outer2d[i].Y, lz);
            verts[3 * n + i] = new Vec3(inner2d[i].X, inner2d[i].Y, lz);
        }

        var idx = new List<int>(n * 8 * 3);
        void AddTri(int a, int b, int c) { idx.Add(a); idx.Add(b); idx.Add(c); }

        for (int i = 0; i < n; i++)
        {
            int j = (i + 1) % n;

            // Bottom face (z = 0, outward normal -Z): CW when viewed from +Z
            int ob0 = i, ob1 = j, ib0 = n + i, ib1 = n + j;
            AddTri(ob0, ib0, ib1);
            AddTri(ob0, ib1, ob1);

            // Top face (z = lz, outward normal +Z): CCW when viewed from +Z
            int ot0 = 2 * n + i, ot1 = 2 * n + j, it0 = 3 * n + i, it1 = 3 * n + j;
            AddTri(ot0, ot1, it1);
            AddTri(ot0, it1, it0);

            // Outer side walls (outward normals +/-X, +/-Y)
            AddTri(ob0, ob1, ot1);
            AddTri(ob0, ot1, ot0);

            // Inner bore wall (normals pointing inward toward bore axis)
            AddTri(ib0, it1, ib1);
            AddTri(ib0, it0, it1);
        }

        return new MeshData { Vertices = verts, Indices = idx.ToArray() };
    }

    private static MeshData BuildBoxMesh(double lx, double ly, double lz)
    {
        var v = new[]
        {
            new Vec3(0, 0, 0), new Vec3(lx, 0, 0), new Vec3(lx, ly, 0), new Vec3(0, ly, 0),
            new Vec3(0, 0, lz), new Vec3(lx, 0, lz), new Vec3(lx, ly, lz), new Vec3(0, ly, lz)
        };
        var idx = new[]
        {
            0, 2, 1, 0, 3, 2, // z=0 (-Z)
            4, 5, 6, 4, 6, 7, // z=lz (+Z)
            0, 1, 5, 0, 5, 4, // y=0 (-Y)
            2, 3, 7, 2, 7, 6, // y=ly (+Y)
            1, 2, 6, 1, 6, 5, // x=lx (+X)
            3, 0, 4, 3, 4, 7  // x=0 (-X)
        };
        return new MeshData { Vertices = v, Indices = idx };
    }

    private static MeshData BuildSphereMesh(double radius, Vec3 center, int latSteps = 20, int lonSteps = 40)
    {
        var verts = new List<Vec3>();
        var idx = new List<int>();

        verts.Add(center + new Vec3(0, 0, -radius)); // south pole = 0
        for (int i = 1; i < latSteps; i++)
        {
            double phi = -Math.PI * 0.5 + Math.PI * i / latSteps;
            double z = radius * Math.Sin(phi);
            double r = radius * Math.Cos(phi);
            for (int j = 0; j < lonSteps; j++)
            {
                double theta = 2.0 * Math.PI * j / lonSteps;
                verts.Add(center + new Vec3(r * Math.Cos(theta), r * Math.Sin(theta), z));
            }
        }
        int northPole = verts.Count;
        verts.Add(center + new Vec3(0, 0, radius));

        int RingStart(int ring) => 1 + ring * lonSteps;

        // South cap
        for (int j = 0; j < lonSteps; j++)
        {
            int jn = (j + 1) % lonSteps;
            idx.Add(0); idx.Add(RingStart(0) + jn); idx.Add(RingStart(0) + j);
        }

        // Middle bands
        for (int r = 0; r < latSteps - 2; r++)
        {
            int a0 = RingStart(r);
            int b0 = RingStart(r + 1);
            for (int j = 0; j < lonSteps; j++)
            {
                int jn = (j + 1) % lonSteps;
                idx.Add(a0 + j); idx.Add(a0 + jn); idx.Add(b0 + jn);
                idx.Add(a0 + j); idx.Add(b0 + jn); idx.Add(b0 + j);
            }
        }

        // North cap
        int topRing = RingStart(latSteps - 2);
        for (int j = 0; j < lonSteps; j++)
        {
            int jn = (j + 1) % lonSteps;
            idx.Add(topRing + j); idx.Add(topRing + jn); idx.Add(northPole);
        }

        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }

    [Fact]
    public void None_mode_returns_original_mesh_and_identity_matrix()
    {
        var box = BuildBoxMesh(10, 20, 30);
        var (aligned, res) = DatumAligner.Align(box, AlignmentMode.None);

        Assert.Same(box, aligned);
        Assert.Equal(AlignmentMode.None, res.RequestedMode);
        Assert.Equal(AlignmentMode.None, res.AppliedMode);
        Assert.False(res.FellBackToPca);
        AssertRigidRightHanded(res.Matrix4x4);
        Assert.Equal(1.0, res.Matrix4x4[0], 12);
        Assert.Equal(1.0, res.Matrix4x4[5], 12);
        Assert.Equal(1.0, res.Matrix4x4[10], 12);
        Assert.Equal(0.0, res.Matrix4x4[3], 12);
        Assert.Equal(0.0, res.Matrix4x4[7], 12);
        Assert.Equal(0.0, res.Matrix4x4[11], 12);
    }

    [Fact]
    public void Pca_aligns_rotated_translated_block_canonically_with_rigid_det_plus_one()
    {
        var baseBox = BuildBoxMesh(60, 30, 10);
        var pose = BuildRotationTranslation(new Vec3(0.4, -0.7, 0.55), 1.23, new Vec3(120, -45, 78));
        var rotated = DatumAligner.ApplyMatrix(baseBox, pose);

        var (aligned, res) = DatumAligner.Align(rotated, AlignmentMode.Pca);

        Assert.Equal(AlignmentMode.Pca, res.RequestedMode);
        Assert.Equal(AlignmentMode.Pca, res.AppliedMode);
        Assert.False(res.FellBackToPca);
        AssertRigidRightHanded(res.Matrix4x4);

        var (mn, mx) = aligned.Bounds();
        var span = mx - mn;
        Assert.InRange(span.X, 59.9, 60.1);
        Assert.InRange(span.Y, 29.9, 30.1);
        Assert.InRange(span.Z, 9.9, 10.1);
        Assert.Equal(rotated.SignedVolume(), aligned.SignedVolume(), 3);
    }

    [Fact]
    public void Datum321_aligns_rotated_block_with_bore_to_Z0_axes_and_bore_origin()
    {
        const double lx = 60.0, ly = 40.0, lz = 20.0;
        const double boreX = 42.0, boreY = 26.0, boreR = 6.0;

        var localPart = BuildBlockWithThroughBore(lx, ly, lz, boreX, boreY, boreR, segsPerSide: 12);
        Assert.True(localPart.SignedVolume() > 0, "Synthetic block with bore must have positive outward volume.");

        var pose = BuildRotationTranslation(new Vec3(0.32, -0.71, 0.63), 1.15, new Vec3(145.0, -82.0, 61.0));
        var rotatedPart = DatumAligner.ApplyMatrix(localPart, pose);
        var rotatedBoreBot = TransformPoint(pose, new Vec3(boreX, boreY, 0.0));
        var rotatedBoreTop = TransformPoint(pose, new Vec3(boreX, boreY, lz));

        var (aligned, res) = DatumAligner.Align(rotatedPart, AlignmentMode.Datum321);

        Assert.Equal(AlignmentMode.Datum321, res.RequestedMode);
        Assert.Equal(AlignmentMode.Datum321, res.AppliedMode);
        Assert.False(res.FellBackToPca);
        AssertRigidRightHanded(res.Matrix4x4);

        // Primary plane at Z = 0, part extends into Z >= 0 with height lz = 20.
        var (mn, mx) = aligned.Bounds();
        var span = mx - mn;
        Assert.InRange(mn.Z, -1e-2, 1e-2);
        Assert.InRange(mx.Z, lz - 1e-2, lz + 1e-2);

        // Secondary datum aligns block side walls to X and Y axes (spans 60 and 40).
        double[] xySpans = { span.X, span.Y };
        Array.Sort(xySpans);
        Assert.InRange(xySpans[0], ly - 0.1, ly + 0.1);
        Assert.InRange(xySpans[1], lx - 0.1, lx + 0.1);

        // Tertiary datum centers the bore axis on (0, 0, 0) in XY.
        var alignedBoreBot = TransformPoint(res.Matrix4x4, rotatedBoreBot);
        var alignedBoreTop = TransformPoint(res.Matrix4x4, rotatedBoreTop);
        Assert.True(Math.Abs(alignedBoreBot.X) < 0.05 && Math.Abs(alignedBoreBot.Y) < 0.05,
            $"Expected bore bottom at XY=(0,0), got ({alignedBoreBot.X:F4}, {alignedBoreBot.Y:F4})");
        Assert.True(Math.Abs(alignedBoreTop.X) < 0.05 && Math.Abs(alignedBoreTop.Y) < 0.05,
            $"Expected bore top at XY=(0,0), got ({alignedBoreTop.X:F4}, {alignedBoreTop.Y:F4})");

        // Rigid transform preserves exact volume & aligns AABB back to tight unrotated local diagonal.
        Assert.Equal(rotatedPart.SignedVolume(), aligned.SignedVolume(), 2);
        Assert.Equal(localPart.Diagonal, aligned.Diagonal, 2);
    }

    [Fact]
    public void Datum321_block_without_bore_locks_bounding_corner_at_origin()
    {
        var baseBox = BuildBoxMesh(50, 30, 15);
        var pose = BuildRotationTranslation(new Vec3(-0.5, 0.6, 0.4), 0.9, new Vec3(-35, 80, -20));
        var rotated = DatumAligner.ApplyMatrix(baseBox, pose);

        var (aligned, res) = DatumAligner.Align(rotated, AlignmentMode.Datum321);

        Assert.Equal(AlignmentMode.Datum321, res.AppliedMode);
        Assert.False(res.FellBackToPca);
        AssertRigidRightHanded(res.Matrix4x4);

        var (mn, mx) = aligned.Bounds();
        Assert.InRange(mn.X, -1e-2, 1e-2);
        Assert.InRange(mn.Y, -1e-2, 1e-2);
        Assert.InRange(mn.Z, -1e-2, 1e-2);
        Assert.InRange(mx.Z, 14.99, 15.01);
    }

    [Fact]
    public void Datum321_on_pure_sphere_falls_back_honestly_to_Pca()
    {
        var sphere = BuildSphereMesh(radius: 25.0, center: new Vec3(50, -30, 15));

        var (aligned, res) = DatumAligner.Align(sphere, AlignmentMode.Datum321);

        Assert.Equal(AlignmentMode.Datum321, res.RequestedMode);
        Assert.Equal(AlignmentMode.Pca, res.AppliedMode);
        Assert.True(res.FellBackToPca);
        Assert.Contains("PCA", res.Description, StringComparison.OrdinalIgnoreCase);
        AssertRigidRightHanded(res.Matrix4x4);

        var (mn, mx) = aligned.Bounds();
        var center = (mn + mx) * 0.5;
        Assert.True(center.Length < 0.2, $"Expected sphere centered near origin after PCA fallback, got {center}");
    }

    [Fact]
    public void DatumAligner_handles_degenerate_unreferenced_outlier_and_nonfinite_meshes_safely()
    {
        // 1. Single triangle -> rigid right-handed finite matrix.
        var singleTri = new MeshData
        {
            Vertices = new[] { new Vec3(10, 20, 30), new Vec3(20, 20, 30), new Vec3(10, 35, 30) },
            Indices = new[] { 0, 1, 2 }
        };
        var (_, singleRes) = DatumAligner.Align(singleTri, AlignmentMode.Datum321);
        AssertRigidRightHanded(singleRes.Matrix4x4);
        Assert.All(singleRes.Matrix4x4, v => Assert.True(double.IsFinite(v)));

        // 2. Box with an unreferenced distant outlier vertex (-9999, -9999, 0) must NOT pull datum corner to -9999.
        var baseBox = BuildBoxMesh(40, 30, 10);
        var vertsWithOutlier = baseBox.Vertices.Concat(new[] { new Vec3(-9999, -9999, 0) }).ToArray();
        var boxWithOutlier = new MeshData { Vertices = vertsWithOutlier, Indices = baseBox.Indices };
        var (alignedBox, boxRes) = DatumAligner.Align(boxWithOutlier, AlignmentMode.Datum321);
        AssertRigidRightHanded(boxRes.Matrix4x4);
        Assert.All(boxRes.Matrix4x4, v => Assert.True(double.IsFinite(v)));
        // Referenced box vertices must sit near [0..40] x [0..40] x [0..10] (not shifted by +9999!).
        double refMinX = double.MaxValue, refMinY = double.MaxValue, refMinZ = double.MaxValue;
        for (int i = 0; i < baseBox.Vertices.Length; i++)
        {
            var p = alignedBox.Vertices[i];
            Assert.InRange(p.X, -1.0, 41.0);
            Assert.InRange(p.Y, -1.0, 41.0);
            Assert.InRange(p.Z, -1.0, 11.0);
            if (p.X < refMinX) refMinX = p.X;
            if (p.Y < refMinY) refMinY = p.Y;
            if (p.Z < refMinZ) refMinZ = p.Z;
        }
        Assert.InRange(refMinX, -1e-2, 1e-2);
        Assert.InRange(refMinY, -1e-2, 1e-2);
        Assert.InRange(refMinZ, -1e-2, 1e-2);

        // 3. All-NaN degenerate mesh returns finite identity without throwing.
        var nanMesh = new MeshData
        {
            Vertices = new[] { new Vec3(double.NaN, 0, 0), new Vec3(0, double.NaN, 0), new Vec3(0, 0, double.NaN) },
            Indices = new[] { 0, 1, 2 }
        };
        var (_, nanRes) = DatumAligner.Align(nanMesh, AlignmentMode.Pca);
        AssertRigidRightHanded(nanRes.Matrix4x4);
        Assert.All(nanRes.Matrix4x4, v => Assert.True(double.IsFinite(v)));
    }
}
