using Meshsmith.Core.Export;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Xunit;

namespace Meshsmith.Core.Tests.Freeform;

public sealed class Phase6FreeformTests
{
    private static MeshData CombineMeshes(params MeshData[] meshes)
    {
        var verts = new List<Vec3>();
        var indices = new List<int>();
        foreach (var m in meshes)
        {
            int offset = verts.Count;
            verts.AddRange(m.Vertices);
            for (int i = 0; i < m.Indices.Length; i++)
                indices.Add(m.Indices[i] + offset);
        }
        return new MeshData { Vertices = verts.ToArray(), Indices = indices.ToArray() };
    }

    private static MeshData BuildOrganicBlob(Vec3 center, double radius, int latSteps, int lonSteps)
    {
        double R(double phi, double theta) =>
            radius + radius * 0.12 * Math.Sin(3.0 * theta) * Math.Sin(2.0 * phi);

        var verts = new List<Vec3> { center + new Vec3(0, 0, R(0, 0)) };
        for (int j = 1; j < latSteps; j++)
        {
            double phi = Math.PI * j / latSteps;
            double sp = Math.Sin(phi), cp = Math.Cos(phi);
            for (int i = 0; i < lonSteps; i++)
            {
                double theta = 2.0 * Math.PI * i / lonSteps;
                double r = R(phi, theta);
                verts.Add(center + new Vec3(r * sp * Math.Cos(theta), r * sp * Math.Sin(theta), r * cp));
            }
        }
        int south = verts.Count;
        verts.Add(center + new Vec3(0, 0, -R(Math.PI, 0)));

        var idx = new List<int>();
        for (int i = 0; i < lonSteps; i++)
        {
            idx.Add(0); idx.Add(1 + i); idx.Add(1 + (i + 1) % lonSteps);
        }
        for (int j = 0; j < latSteps - 2; j++)
        {
            int r0 = 1 + j * lonSteps, r1 = r0 + lonSteps;
            for (int i = 0; i < lonSteps; i++)
            {
                int ni = (i + 1) % lonSteps;
                idx.Add(r0 + i); idx.Add(r1 + i); idx.Add(r1 + ni);
                idx.Add(r0 + i); idx.Add(r1 + ni); idx.Add(r0 + ni);
            }
        }
        int last = 1 + (latSteps - 2) * lonSteps;
        for (int i = 0; i < lonSteps; i++)
        {
            idx.Add(last + i); idx.Add(south); idx.Add(last + (i + 1) % lonSteps);
        }

        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }

    private static MeshData BuildCurvedSheet(Vec3 origin, double size, int grid)
    {
        var verts = new List<Vec3>((grid + 1) * (grid + 1));
        for (int iy = 0; iy <= grid; iy++)
        {
            for (int ix = 0; ix <= grid; ix++)
            {
                double u = size * ix / grid;
                double v = size * iy / grid;
                double z = 0.14 * size * Math.Sin(Math.PI * ix / grid) * Math.Sin(Math.PI * iy / grid);
                verts.Add(origin + new Vec3(u, v, z));
            }
        }
        var idx = new List<int>(grid * grid * 6);
        int V(int ix, int iy) => iy * (grid + 1) + ix;
        for (int iy = 0; iy < grid; iy++)
        {
            for (int ix = 0; ix < grid; ix++)
            {
                int a = V(ix, iy), b = V(ix + 1, iy), c = V(ix + 1, iy + 1), d = V(ix, iy + 1);
                idx.Add(a); idx.Add(b); idx.Add(c);
                idx.Add(a); idx.Add(c); idx.Add(d);
            }
        }
        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }

    [Fact]
    public void QuadTopologySanitizer_orients_each_closed_component_outward_independently()
    {
        // Large outward cube (volume = +8000) + smaller INWARD cube (volume = -1000).
        // Total signed volume is +7000 > 0, so a global sign check misses the inverted small cube.
        static (Vec3[] Verts, int[][] Quads) MakeCube(Vec3 origin, double s, bool invert)
        {
            var v = new[]
            {
                origin + new Vec3(0, 0, 0), origin + new Vec3(s, 0, 0),
                origin + new Vec3(s, s, 0), origin + new Vec3(0, s, 0),
                origin + new Vec3(0, 0, s), origin + new Vec3(s, 0, s),
                origin + new Vec3(s, s, s), origin + new Vec3(0, s, s)
            };
            int[][] q =
            [
                [0, 3, 2, 1], [4, 5, 6, 7],
                [0, 1, 5, 4], [1, 2, 6, 5],
                [2, 3, 7, 6], [3, 0, 4, 7]
            ];
            if (invert)
                foreach (var face in q) Array.Reverse(face);
            return (v, q);
        }

        // Subdivide each cube into 24 quads (2x2 per face) so the small cube exceeds the 16-quad keep threshold.
        static (Vec3[] Verts, int[][] Quads) Subdivide(Vec3[] v, int[][] q)
        {
            var outV = new List<Vec3>(v);
            var outQ = new List<int[]>();
            var mid = new Dictionary<(int, int), int>();
            int Mid(int a, int b)
            {
                var k = a < b ? (a, b) : (b, a);
                if (!mid.TryGetValue(k, out int m))
                {
                    m = outV.Count;
                    outV.Add((outV[a] + outV[b]) * 0.5);
                    mid[k] = m;
                }
                return m;
            }
            foreach (var f in q)
            {
                int c = outV.Count;
                outV.Add((outV[f[0]] + outV[f[1]] + outV[f[2]] + outV[f[3]]) * 0.25);
                int m01 = Mid(f[0], f[1]), m12 = Mid(f[1], f[2]), m23 = Mid(f[2], f[3]), m30 = Mid(f[3], f[0]);
                outQ.Add([f[0], m01, c, m30]);
                outQ.Add([m01, f[1], m12, c]);
                outQ.Add([c, m12, f[2], m23]);
                outQ.Add([m30, c, m23, f[3]]);
            }
            return (outV.ToArray(), outQ.ToArray());
        }

        var (vBig0, qBig0) = MakeCube(new Vec3(0, 0, 0), 20.0, invert: false);
        var (vBig, qBig) = Subdivide(vBig0, qBig0);
        var (vSmall0, qSmall0) = MakeCube(new Vec3(60, 0, 0), 10.0, invert: true);
        var (vSmall, qSmall) = Subdivide(vSmall0, qSmall0);

        var verts = new List<Vec3>(vBig);
        int off = verts.Count;
        verts.AddRange(vSmall);
        var quads = new List<int[]>(qBig);
        foreach (var q in qSmall)
            quads.Add([q[0] + off, q[1] + off, q[2] + off, q[3] + off]);

        var sanitized = QuadTopologySanitizer.Sanitize(new QuadMesh(verts.ToArray(), quads.ToArray()),
            keepLargestComponentOnly: false);

        Assert.Equal(48, sanitized.Quads.Length);
        var centerBig = new Vec3(10, 10, 10);
        var centerSmall = new Vec3(65, 5, 5);
        foreach (var q in sanitized.Quads)
        {
            var p0 = sanitized.Vertices[q[0]];
            var p1 = sanitized.Vertices[q[1]];
            var p2 = sanitized.Vertices[q[2]];
            var p3 = sanitized.Vertices[q[3]];
            var centroid = (p0 + p1 + p2 + p3) * 0.25;
            var normal = Vec3.Cross(p1 - p0, p2 - p0);
            var refCenter = centroid.X < 35.0 ? centerBig : centerSmall;
            Assert.True(Vec3.Dot(normal, centroid - refCenter) > 0,
                $"Expected outward quad normal on component centred at {refCenter}.");
        }
    }

    [Fact]
    public void Freeform_multi_body_two_disjoint_closed_organic_shells_exports_two_valid_solids()
    {
        NativeLoader.Configure();
        var bodyA = BuildOrganicBlob(new Vec3(0, 0, 0), radius: 30.0, latSteps: 16, lonSteps: 32);
        var bodyB = BuildOrganicBlob(new Vec3(110, 0, 0), radius: 24.0, latSteps: 16, lonSteps: 32);
        var combined = CombineMeshes(bodyA, bodyB);

        var stepPath = Path.Combine(Path.GetTempPath(), $"meshsmith-p6-multi-{Guid.NewGuid():N}.step");
        try
        {
            var engine = new FreeformAutoSurfacingEngine();
            var res = engine.Convert(
                combined,
                stepPath,
                new FreeformOptions(TargetQuads: 320, DenoiseIterations: 0));

            Assert.True(res.IsSolid);
            Assert.True(res.IsValid);
            Assert.Equal(2, res.SolidCount);
            Assert.Equal(0, res.FreeEdgeCount);
            Assert.True(res.Artifact.Status == ArtifactStatus.Verified,
                $"Artifact mismatch: {res.Artifact.Detail} (faces={res.NurbsFaceCount}, solids={res.SolidCount}, vol={res.VolumeMm3:F3})");
            Assert.True(res.VolumeMm3 > 100_000, $"Expected combined volume of two blobs, got {res.VolumeMm3}");
        }
        finally
        {
            if (File.Exists(stepPath)) File.Delete(stepPath);
        }
    }

    [Fact]
    public void Freeform_multi_body_two_disjoint_thickened_sheets_exports_two_valid_solids()
    {
        NativeLoader.Configure();
        var sheetA = BuildCurvedSheet(new Vec3(0, 0, 0), size: 60.0, grid: 14);
        var sheetB = BuildCurvedSheet(new Vec3(120, 0, 0), size: 50.0, grid: 14);
        var combined = CombineMeshes(sheetA, sheetB);

        var stepPath = Path.Combine(Path.GetTempPath(), $"meshsmith-p6-sheets-{Guid.NewGuid():N}.step");
        try
        {
            var engine = new FreeformAutoSurfacingEngine();
            var res = engine.Convert(
                combined,
                stepPath,
                new FreeformOptions(TargetQuads: 240, DenoiseIterations: 0, ThickenMm: 3.0));

            Assert.True(res.IsSolid);
            Assert.True(res.IsValid);
            Assert.Equal(2, res.SolidCount);
            Assert.Equal(0, res.FreeEdgeCount);
            Assert.True(res.Artifact.Status == ArtifactStatus.Verified,
                $"Artifact mismatch: {res.Artifact.Detail} (faces={res.NurbsFaceCount}, solids={res.SolidCount}, vol={res.VolumeMm3:F3})");
        }
        finally
        {
            if (File.Exists(stepPath)) File.Delete(stepPath);
        }
    }

    [Fact]
    public void Real_bumper_scan_if_present_still_classifies_as_Freeform_in_Auto_mode()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        string? root = null;
        while (dir is not null)
        {
            if (File.Exists(Path.Combine(dir.FullName, "Meshsmith.slnx"))) { root = dir.FullName; break; }
            dir = dir.Parent;
        }
        if (root is null) return;

        string s13 = Path.Combine(root, "benchmarks", "scans", "S13_Custom_Bumper.stl");
        if (File.Exists(s13))
        {
            var mesh = MeshWelder.Weld(StlReader.Read(s13), 1e-4);
            var cls = MeshModeClassifier.Classify(mesh);
            Assert.Equal(ConversionMode.Freeform, cls.Mode);
        }
    }
}
