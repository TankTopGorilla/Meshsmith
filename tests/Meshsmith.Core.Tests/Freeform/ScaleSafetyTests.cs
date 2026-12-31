using Meshsmith.Core.Freeform;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Xunit;
using Xunit.Abstractions;

namespace Meshsmith.Core.Tests.Freeform;

public sealed class ScaleSafetyTests(ITestOutputHelper output)
{
    private static MeshData MakeGrid(
        int nx, int ny, double cellSize,
        Func<double, double, double>? zFunc = null,
        Func<int, int, bool>? skipCell = null)
    {
        var verts = new Vec3[(nx + 1) * (ny + 1)];
        int cols = nx + 1;
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            double x = i * cellSize;
            double y = j * cellSize;
            verts[j * cols + i] = new Vec3(x, y, zFunc?.Invoke(x, y) ?? 0.0);
        }

        var idx = new List<int>(nx * ny * 6);
        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            if (skipCell is not null && skipCell(i, j)) continue;
            int a = j * cols + i;
            int b = a + 1;
            int c = a + cols + 1;
            int d = a + cols;
            idx.Add(a); idx.Add(b); idx.Add(c);
            idx.Add(a); idx.Add(c); idx.Add(d);
        }
        return new MeshData { Vertices = verts, Indices = idx.ToArray() };
    }

    private static MeshData MakeThinClosedBox(double sx, double sy, double sz, int subX = 8, int subY = 6, int subZ = 1)
    {
        var verts = new List<Vec3>();
        var idx = new List<int>();
        var vMap = new Dictionary<(long, long, long), int>();

        int AddV(Vec3 p)
        {
            var key = ((long)Math.Round(p.X * 1e6), (long)Math.Round(p.Y * 1e6), (long)Math.Round(p.Z * 1e6));
            if (!vMap.TryGetValue(key, out int id))
            {
                id = verts.Count;
                vMap[key] = id;
                verts.Add(p);
            }
            return id;
        }

        void AddFace(Vec3 origin, Vec3 uAxis, Vec3 vAxis, int nu, int nv)
        {
            for (int j = 0; j < nv; j++)
            for (int i = 0; i < nu; i++)
            {
                double u0 = (double)i / nu, u1 = (double)(i + 1) / nu;
                double v0 = (double)j / nv, v1 = (double)(j + 1) / nv;
                int a = AddV(origin + uAxis * u0 + vAxis * v0);
                int b = AddV(origin + uAxis * u1 + vAxis * v0);
                int c = AddV(origin + uAxis * u1 + vAxis * v1);
                int d = AddV(origin + uAxis * u0 + vAxis * v1);
                idx.Add(a); idx.Add(b); idx.Add(c);
                idx.Add(a); idx.Add(c); idx.Add(d);
            }
        }

        double hx = sx * 0.5, hy = sy * 0.5, hz = sz * 0.5;
        AddFace(new(-hx, -hy, hz), new(sx, 0, 0), new(0, sy, 0), subX, subY);
        AddFace(new(-hx, hy, -hz), new(sx, 0, 0), new(0, -sy, 0), subX, subY);
        AddFace(new(-hx, hy, hz), new(sx, 0, 0), new(0, 0, -sz), subX, subZ);
        AddFace(new(-hx, -hy, -hz), new(sx, 0, 0), new(0, 0, sz), subX, subZ);
        AddFace(new(hx, -hy, hz), new(0, sy, 0), new(0, 0, -sz), subY, subZ);
        AddFace(new(-hx, -hy, -hz), new(0, sy, 0), new(0, 0, sz), subY, subZ);

        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }

    [Fact]
    public void ScanCleanerClampsMaxHolePerimeterAgainstDiagonalOnSmallMesh()
    {
        // 4.8 x 3.6 mm sheet -> diagonal = exactly 6.0 mm (0.08 * diag = 0.48 mm).
        // Cell size = 0.1 mm (48 x 36 grid):
        //  - Major cavity: 10 x 10 cells = 1.0 x 1.0 mm -> perimeter = 4.0 mm (> 0.48 mm, << 18.0 mm!).
        //  - Tiny pinhole: 1 x 1 cell = 0.1 x 0.1 mm -> perimeter = 0.40 mm (<= 0.48 mm).
        var smallSheet = MakeGrid(48, 36, 0.1, skipCell: (i, j) =>
            (i >= 10 && i < 20 && j >= 10 && j < 20) ||
            (i == 35 && j == 20));

        Assert.InRange(smallSheet.Diagonal, 5.99, 6.01);

        // Even with default MaxHolePerimeterMm = 18.0 and PreserveMountingHoles = false,
        // the 4 mm cavity must NOT be filled while the tiny 0.40 mm pinhole IS filled.
        var (cleaned, report) = ScanCleaner.Clean(smallSheet, new ScanCleanOptions(
            MaxHolePerimeterMm: 18.0,
            DenoiseIterations: 0,
            PreserveMountingHoles: false));
        output.WriteLine($"Small 6 mm mesh (max=18): {report.Describe()}");

        Assert.Equal(1, report.HolesFilled); // only the 0.40 mm pinhole
        Assert.Equal(2, report.OpenLoopsPreserved); // outer border + 4 mm cavity preserved!
        Assert.DoesNotContain(true, MeshTopology.Build(cleaned).NonManifold);

        // Even if caller passes MaxHolePerimeterMm = 80.0 on a small < 100 mm mesh, 0.08 * diag still protects it!
        var (_, report80) = ScanCleaner.Clean(smallSheet, new ScanCleanOptions(
            MaxHolePerimeterMm: 80.0,
            DenoiseIterations: 0,
            PreserveMountingHoles: false));
        Assert.Equal(1, report80.HolesFilled);
        Assert.Equal(2, report80.OpenLoopsPreserved);
    }

    [Fact]
    public void BoundaryContourCleanerPreservesAllFourCornersOnSmall5MmSheet()
    {
        // 5.0 x 4.0 mm rectangular sheet (diag ~ 6.4 mm, perimeter = 18 mm) with +/-0.05 mm sawtooth jags.
        // Previously hardcoded 6.0 mm chord span broke corner detection on sheets smaller than ~30 mm.
        const int nx = 25;
        const int ny = 20;
        const double cell = 0.2;
        int cols = nx + 1;

        var verts = new Vec3[(nx + 1) * (ny + 1)];
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            double x = i * cell;
            double y = j * cell;
            bool isCorner = (i == 0 || i == nx) && (j == 0 || j == ny);
            if (!isCorner)
            {
                if (j == 0) y += (i % 2 == 0 ? 0.05 : -0.05);
                else if (j == ny) y += (i % 2 == 0 ? -0.05 : 0.05);
                else if (i == 0) x += (j % 2 == 0 ? 0.05 : -0.05);
                else if (i == nx) x += (j % 2 == 0 ? -0.05 : 0.05);
            }
            verts[j * cols + i] = new Vec3(x, y, 0.0);
        }

        var idx = new List<int>(nx * ny * 6);
        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            int a = j * cols + i, b = a + 1, c = a + cols + 1, d = a + cols;
            idx.Add(a); idx.Add(b); idx.Add(c);
            idx.Add(a); idx.Add(c); idx.Add(d);
        }
        var rectMesh = new MeshData { Vertices = verts, Indices = idx.ToArray() };

        var loopSet = BoundaryContourCleaner.ExtractAndFair(rectMesh, cornerAngleDeg: 32.0);
        Assert.Single(loopSet.Loops);
        var loop = loopSet.Loops[0];

        var corners = new List<Vec3>();
        for (int i = 0; i < loop.Points.Length; i++)
            if (loop.IsCorner[i]) corners.Add(loop.Points[i]);

        output.WriteLine($"Small 5x4 mm sheet corners detected: {corners.Count}");
        Assert.Equal(4, corners.Count);

        var expectedCorners = new Vec3[] { new(0, 0, 0), new(5, 0, 0), new(5, 4, 0), new(0, 4, 0) };
        foreach (var ec in expectedCorners)
            Assert.Contains(corners, c => (c - ec).Length < 1e-6);

        Assert.True(loopSet.TryProject(new Vec3(5.05, -0.05, 0.0), maxDist: 0.25, out var proj, out _, out bool hitCorner));
        Assert.True((proj - new Vec3(5, 0, 0)).Length < 1e-6);
        Assert.True(hitCorner);
    }

    [Fact]
    public void ThinWallDetectorDecomposesSmallScaleThinShellAccurately()
    {
        // Small 6.0 x 4.0 x 0.08 mm thin plate (diag = 7.21 mm, effThick / diag = 0.011 <= 0.025).
        var thinSmall = MakeThinClosedBox(6.0, 4.0, 0.08, subX: 8, subY: 6, subZ: 1);
        var decomp = ThinWallDetector.TryDecompose(thinSmall);

        Assert.NotNull(decomp);
        output.WriteLine($"Small thin wall: estThick={decomp!.EstimatedThicknessMm:F4} mm, ratio={decomp.CombinedSkinAreaRatio:F3}");
        Assert.InRange(decomp.EstimatedThicknessMm, 0.065, 0.095);
        Assert.True(decomp.CombinedSkinAreaRatio > 0.90);
        Assert.DoesNotContain(true, MeshTopology.Build(decomp.OuterSkin).NonManifold);
        Assert.DoesNotContain(true, MeshTopology.Build(decomp.InnerSkin).NonManifold);
    }

    [Fact]
    public void CageSolidifierAndFairNurbsRemainSafeOnSmallScale5MmMesh()
    {
        // Build a gently curved 5 x 4 mm open quad sheet (6 x 5 quads) and solidify to 0.15 mm thickness.
        const int nx = 6;
        const int ny = 5;
        double dx = 5.0 / nx;
        double dy = 4.0 / ny;
        int cols = nx + 1;

        var verts = new Vec3[(nx + 1) * (ny + 1)];
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            double x = i * dx;
            double y = j * dy;
            double z = 0.35 * Math.Sin(x / 5.0 * Math.PI) * Math.Sin(y / 4.0 * Math.PI);
            verts[j * cols + i] = new Vec3(x, y, z);
        }

        var quads = new int[nx * ny][];
        int qi = 0;
        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            int a = j * cols + i;
            quads[qi++] = [a, a + 1, a + cols + 1, a + cols];
        }

        var openQuad = new QuadMesh(verts, quads);
        var solidified = CageSolidifier.Solidify(openQuad, thicknessMm: 0.15);

        Assert.Equal(0, solidified.Cage.OpenEdgeCount);
        Assert.Equal(0, solidified.Cage.NonManifoldEdgeCount);

        // Verify solidified cage stayed cleanly bounded around the 5 x 4 mm scale (never blown up by hardcoded mm offsets)
        double minX = solidified.Cage.Vertices.Min(v => v.X);
        double maxX = solidified.Cage.Vertices.Max(v => v.X);
        double minZ = solidified.Cage.Vertices.Min(v => v.Z);
        double maxZ = solidified.Cage.Vertices.Max(v => v.Z);
        output.WriteLine($"Small solidified cage: X=[{minX:F3},{maxX:F3}], Z=[{minZ:F3},{maxZ:F3}], quads={solidified.Cage.Quads.Length}");

        Assert.InRange(maxX - minX, 4.5, 5.5);
        Assert.InRange(maxZ - minZ, 0.10, 0.70);

        // Also confirm FairNurbsSurfaceFitter builds valid C2 NURBS faces on this small-scale solidified cage
        // including two-phase opposite-wall clearance checks (0=outer, 1=inner, 2=rim).
        var eval = new CatmullClarkBezierEvaluator(solidified.Cage, solidified.CreaseEdges);
        var quadGroups = new int[solidified.Cage.Quads.Length];
        for (int i = 0; i < solidified.Cage.Quads.Length; i++)
            quadGroups[i] = i < solidified.OuterQuadCount ? 0 : (i < solidified.OuterQuadCount * 2 ? 1 : 2);

        var patches = PatchPacker.Pack(solidified.Cage, eval, solidified.CreaseEdges, quadGroups);
        var refTarget = MakeGrid(20, 16, 0.25, (x, y) => 0.35 * Math.Sin(x / 5.0 * Math.PI) * Math.Sin(y / 4.0 * Math.PI));
        var refIndex = new SpatialSurfaceIndex(refTarget);
        var build = FairNurbsSurfaceFitter.BuildFairFaces(
            solidified.Cage,
            eval,
            patches,
            solidified.CreaseEdges,
            refitTargetSelector: p => quadGroups[p.Cells[0, 0].Quad] == 0 ? refIndex : null,
            minOppositeWallClearanceMm: 0.03,
            quadGroupIds: quadGroups);

        output.WriteLine($"Small FairNurbs build: faces={build.Faces.Count}, failed={build.FailedFaces}, refitted={build.PatchesRefitted}");
        Assert.Equal(0, build.FailedFaces);
        Assert.True(build.Faces.Count >= patches.Count);
    }
}
