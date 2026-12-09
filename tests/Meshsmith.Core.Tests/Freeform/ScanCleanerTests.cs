using System.Diagnostics;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Xunit;
using Xunit.Abstractions;

namespace Meshsmith.Core.Tests.Freeform;

public sealed class ScanCleanerTests(ITestOutputHelper output)
{
    private static MeshData MakeGrid(int nx, int ny, double cellSize, Func<double, double, double>? zFunc = null,
        Func<int, int, bool>? skipCell = null)
    {
        var verts = new List<Vec3>();
        var idx = new List<int>();
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            double x = i * cellSize;
            double y = j * cellSize;
            double z = zFunc?.Invoke(x, y) ?? 0.0;
            verts.Add(new Vec3(x, y, z));
        }
        int cols = nx + 1;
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
        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }

    private static MeshData Combine(params MeshData[] meshes)
    {
        var verts = new List<Vec3>();
        var idx = new List<int>();
        foreach (var m in meshes)
        {
            int offset = verts.Count;
            verts.AddRange(m.Vertices);
            foreach (int i in m.Indices) idx.Add(i + offset);
        }
        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }

    private static MeshData MakeBox(double sx, double sy, double sz, int subX = 4, int subY = 4, int subZ = 4)
    {
        // Closed subdivided box centered at origin
        var verts = new List<Vec3>();
        var idx = new List<int>();
        var vMap = new Dictionary<(long, long, long), int>();

        int AddV(Vec3 p)
        {
            var key = (Math.Round(p.X * 1e4), Math.Round(p.Y * 1e4), Math.Round(p.Z * 1e4));
            if (!vMap.TryGetValue(((long)key.Item1, (long)key.Item2, (long)key.Item3), out int id))
            {
                id = verts.Count;
                vMap[((long)key.Item1, (long)key.Item2, (long)key.Item3)] = id;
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
        // +Z, -Z
        AddFace(new(-hx, -hy, hz), new(sx, 0, 0), new(0, sy, 0), subX, subY);
        AddFace(new(-hx, hy, -hz), new(sx, 0, 0), new(0, -sy, 0), subX, subY);
        // +Y, -Y
        AddFace(new(-hx, hy, hz), new(sx, 0, 0), new(0, 0, -sz), subX, subZ);
        AddFace(new(-hx, -hy, -hz), new(sx, 0, 0), new(0, 0, sz), subX, subZ);
        // +X, -X
        AddFace(new(hx, -hy, hz), new(0, sy, 0), new(0, 0, -sz), subY, subZ);
        AddFace(new(-hx, -hy, -hz), new(0, sy, 0), new(0, 0, sz), subY, subZ);

        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }

    [Fact]
    public void DropsFloatingNoiseIslandsAndKeepsMainShell()
    {
        var main = MakeGrid(10, 10, 10.0); // 100 x 100 mm = 10,000 mm2
        var scrap1 = MakeGrid(1, 1, 2.0, (x, y) => 50.0); // 4 mm2
        var scrap2 = MakeGrid(1, 1, 3.0, (x, y) => -40.0); // 9 mm2
        var combined = Combine(main, scrap1, scrap2);

        var (cleaned, report) = ScanCleaner.Clean(combined, new ScanCleanOptions(
            MinComponentAreaRatio: 0.02, MaxHolePerimeterMm: 0, DenoiseIterations: 0));

        Assert.Equal(3, report.ComponentsTotal);
        Assert.Equal(1, report.ComponentsKept);
        Assert.Equal(4, report.NoiseTrianglesDropped);
        Assert.Equal(main.TriangleCount, cleaned.TriangleCount);
    }

    [Fact]
    public void ResolvesNonManifoldEdgeFinCleanly()
    {
        // Two coplanar triangles sharing edge (0, 2), plus a perpendicular fin triangle attached to (0, 2)
        var verts = new Vec3[]
        {
            new(0, 0, 0), new(10, 0, 0), new(10, 10, 0), new(0, 10, 0),
            new(5, 5, 2) // small fin apex
        };
        var indices = new[]
        {
            0, 1, 2,
            0, 2, 3,
            0, 2, 4 // non-manifold fin on shared edge (0, 2)!
        };
        var mesh = new MeshData { Vertices = verts, Indices = indices };

        var (cleaned, report) = ScanCleaner.Clean(mesh, new ScanCleanOptions(
            MinComponentAreaRatio: 0.0, MaxHolePerimeterMm: 0, DenoiseIterations: 0));

        Assert.True(report.NonManifoldEdgesFixed >= 1);
        Assert.Equal(2, cleaned.TriangleCount);
        var topo = MeshTopology.Build(cleaned);
        Assert.DoesNotContain(true, topo.NonManifold);
    }

    [Fact]
    public void SplitsBowtiePinchVertex()
    {
        // Two triangles sharing only vertex 2 (pinch point)
        var verts = new Vec3[]
        {
            new(0, 0, 0), new(10, 0, 0), new(5, 5, 0),
            new(0, 10, 0), new(10, 10, 0)
        };
        var indices = new[] { 0, 1, 2, 2, 4, 3 };
        var mesh = new MeshData { Vertices = verts, Indices = indices };

        var (cleaned, report) = ScanCleaner.Clean(mesh, new ScanCleanOptions(
            MinComponentAreaRatio: 0.0, MaxHolePerimeterMm: 0, DenoiseIterations: 0));

        Assert.Equal(1, report.BowtieVerticesSplit);
        Assert.Equal(6, cleaned.Vertices.Length);
        Assert.Equal(2, cleaned.TriangleCount);
    }

    [Fact]
    public void FillsSmallPinholeWhilePreservingLargeOpeningAndOuterBoundary()
    {
        // 30x20 grid with 10 mm cells (300 x 200 mm, outer perimeter = 1000 mm)
        // Small pinhole: 1 cell missing at (4,4) -> perimeter 40 mm (<= 80 mm -> FILL)
        // Large cutout: 6x6 cells missing at (15..20, 7..12) -> perimeter 240 mm (> 80 mm -> PRESERVE)
        var mesh = MakeGrid(30, 20, 10.0, skipCell: (i, j) =>
            (i == 4 && j == 4) || (i >= 15 && i < 21 && j >= 7 && j < 13));

        var (cleaned, report) = ScanCleaner.Clean(mesh, new ScanCleanOptions(
            MinComponentAreaRatio: 0.02,
            MaxHolePerimeterMm: 80.0,
            DenoiseIterations: 0));

        Assert.Equal(1, report.HolesFilled);
        Assert.Equal(2, report.OpenLoopsPreserved); // outer perimeter + large cutout
        var topo = MeshTopology.Build(cleaned);
        Assert.DoesNotContain(true, topo.NonManifold);
        // Expected open edges: outer (30+20)*2 = 100, large cutout (6+6)*2 = 24 -> total 124
        Assert.Equal(124, report.OpenEdgesRemaining);
    }

    [Fact]
    public void BilateralDenoiseReducesNoiseWhilePreservingSharpStepAndBoundary()
    {
        // Build a stepped sheet: z = 0 for x < 100, z = 40 for x >= 100, with small sinusoidal noise on smooth faces
        var rng = new Random(42);
        var mesh = MakeGrid(20, 10, 10.0, (x, y) =>
        {
            double baseZ = x >= 100.0 ? 40.0 : 0.0;
            bool isBoundary = x <= 0 || x >= 200 || y <= 0 || y >= 100;
            bool isStep = Math.Abs(x - 100.0) <= 10.0;
            double noise = (isBoundary || isStep) ? 0.0 : (rng.NextDouble() - 0.5) * 2.0;
            return baseZ + noise;
        });

        double beforeErr = SmoothInteriorDeviation(mesh);
        var (cleaned, report) = ScanCleaner.Clean(mesh, new ScanCleanOptions(
            MinComponentAreaRatio: 0.02,
            MaxHolePerimeterMm: 0,
            DenoiseIterations: 3,
            CreaseAngleDeg: 30.0));

        double afterErr = SmoothInteriorDeviation(cleaned);
        Assert.Equal(3, report.DenoiseIterationsApplied);
        Assert.True(afterErr < beforeErr * 0.7, $"Expected bilateral denoise to reduce noise: before={beforeErr:F3}, after={afterErr:F3}");

        static double SmoothInteriorDeviation(MeshData m)
        {
            double sum = 0; int cnt = 0;
            foreach (var v in m.Vertices)
            {
                if (v.X > 15 && v.X < 85 && v.Y > 15 && v.Y < 85) { sum += Math.Abs(v.Z); cnt++; }
                if (v.X > 115 && v.X < 185 && v.Y > 15 && v.Y < 85) { sum += Math.Abs(v.Z - 40.0); cnt++; }
            }
            return sum / Math.Max(1, cnt);
        }
    }

    [Fact]
    public void CanonicalAlignCentersAndAlignsLongestAxisToX()
    {
        // Elongated box 400 x 100 x 40 rotated by 37 deg around Z and shifted
        var box = MakeBox(400, 100, 40, 4, 2, 2);
        double ang = 37.0 * Math.PI / 180.0;
        double c = Math.Cos(ang), s = Math.Sin(ang);
        var shift = new Vec3(120, -80, 55);
        var rotVerts = box.Vertices.Select(v => new Vec3(v.X * c - v.Y * s, v.X * s + v.Y * c, v.Z) + shift).ToArray();
        var rotated = new MeshData { Vertices = rotVerts, Indices = box.Indices };

        var (aligned, report) = ScanCleaner.Clean(rotated, new ScanCleanOptions(
            MinComponentAreaRatio: 0.0, MaxHolePerimeterMm: 0, DenoiseIterations: 0, AutoAlign: true));

        Assert.True(report.Aligned);
        Assert.NotNull(report.AlignmentMatrix4x4);
        Assert.Equal(16, report.AlignmentMatrix4x4!.Length);

        var (mn, mx) = aligned.Bounds();
        var size = mx - mn;
        Assert.InRange(size.X, 399.0, 401.0);
        Assert.InRange(size.Y, 99.0, 101.0);
        Assert.InRange(size.Z, 39.0, 41.0);
        Assert.InRange(Math.Abs((mn.X + mx.X) * 0.5), 0.0, 1e-3);
    }

    [Fact]
    public void ThinWallDetectorDetectsThinBoxAndRejectsThickBoxOrOpenSheet()
    {
        // Thin-walled plate: 300 x 150 x 3 mm (effThick ~ 3 mm, diag ~ 335 mm -> ratio 0.009)
        var thinPlate = MakeBox(300, 150, 3.0, 8, 6, 1);
        var decomp = ThinWallDetector.TryDecompose(thinPlate);
        Assert.NotNull(decomp);
        Assert.InRange(decomp!.EstimatedThicknessMm, 2.5, 3.5);
        Assert.True(decomp.CombinedSkinAreaRatio > 0.90);

        // Thick cube: 100 x 100 x 100 mm -> NOT thin-walled
        var thickCube = MakeBox(100, 100, 100, 4, 4, 4);
        Assert.Null(ThinWallDetector.TryDecompose(thickCube));

        // Open sheet -> NOT thin-walled closed shell
        var openSheet = MakeGrid(10, 10, 10.0);
        Assert.Null(ThinWallDetector.TryDecompose(openSheet));
    }

    [Fact]
    public void RealScansIfPresentCleanAndDecomposeAsExpected()
    {
        // Optional integration smoke against the gitignored locked benchmark scans when present locally.
        string? repoRoot = FindRepoRoot();
        if (repoRoot is null) return;

        using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(30));
        string s13Path = Path.Combine(repoRoot, "benchmarks", "scans", "S13_Custom_Bumper.stl");
        if (File.Exists(s13Path))
        {
            var sw = Stopwatch.StartNew();
            var s13 = MeshWelder.Weld(StlReader.Read(s13Path), 1e-4);
            output.WriteLine($"S13 read+weld: {sw.Elapsed.TotalSeconds:F2}s ({s13.TriangleCount} tris)");
            var (s13Clean, s13Rep) = ScanCleaner.Clean(s13, new ScanCleanOptions(DenoiseIterations: 0), cts.Token);
            output.WriteLine($"S13 clean: {sw.Elapsed.TotalSeconds:F2}s -> {s13Rep.Describe()}");
            Assert.Equal(1, s13Rep.ComponentsKept);
            Assert.Equal(0, s13Rep.OpenEdgesRemaining);

            var thin = ThinWallDetector.TryDecompose(s13Clean);
            output.WriteLine($"S13 thin: {sw.Elapsed.TotalSeconds:F2}s -> thick={thin?.EstimatedThicknessMm:F2}mm ratio={thin?.CombinedSkinAreaRatio:F3}");
            Assert.NotNull(thin);
            Assert.InRange(thin!.EstimatedThicknessMm, 1.5, 5.0);
            Assert.True(thin.CombinedSkinAreaRatio > 0.85);
        }

        string mr2Path = Path.Combine(repoRoot, "benchmarks", "scans", "Original_Scan_Border_Style_Front_Bumper.stl");
        if (File.Exists(mr2Path))
        {
            var sw = Stopwatch.StartNew();
            var mr2 = MeshWelder.Weld(StlReader.Read(mr2Path), 1e-4);
            output.WriteLine($"MR2 read+weld: {sw.Elapsed.TotalSeconds:F2}s ({mr2.TriangleCount} tris)");
            var (mr2Clean, mr2Rep) = ScanCleaner.Clean(mr2, new ScanCleanOptions(
                MinComponentAreaRatio: 0.02, MaxHolePerimeterMm: 80.0, DenoiseIterations: 1), cts.Token);
            output.WriteLine($"MR2 clean: {sw.Elapsed.TotalSeconds:F2}s -> {mr2Rep.Describe()}");

            Assert.Equal(1, mr2Rep.ComponentsKept);
            Assert.True(mr2Rep.ComponentsTotal > 10, "MR2 raw scan has floating noise islands that must be dropped");
            Assert.True(mr2Rep.NoiseTrianglesDropped > 1000);
            Assert.True(mr2Rep.OpenLoopsPreserved >= 6, $"Expected real bumper cutouts preserved, got {mr2Rep.OpenLoopsPreserved}");

            var topo = MeshTopology.Build(mr2Clean);
            Assert.DoesNotContain(true, topo.NonManifold);
            Assert.Null(ThinWallDetector.TryDecompose(mr2Clean)); // MR2 is an open shell, not a closed thin wall
        }
    }

    private static string? FindRepoRoot()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null)
        {
            if (File.Exists(Path.Combine(dir.FullName, "Meshsmith.slnx"))) return dir.FullName;
            dir = dir.Parent;
        }
        return null;
    }
}
