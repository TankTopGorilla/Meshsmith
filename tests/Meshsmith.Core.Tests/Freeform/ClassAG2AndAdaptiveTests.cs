using System.Globalization;
using System.Text;
using Meshsmith.Core.Export;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using OCC.Core.BOPAlgo;
using OCC.Core.BRepBuilderAPI;
using OCC.Core.BRepCheck;
using OCC.Core.BRepLib;
using OCC.Core.TopoDS;
using Xunit;
using Xunit.Abstractions;

namespace Meshsmith.Core.Tests.Freeform;

public sealed class ClassAG2AndAdaptiveTests(ITestOutputHelper output)
{
    private static string TempPath(string ext) =>
        Path.Combine(Path.GetTempPath(), $"meshsmith-classa-{Guid.NewGuid():N}{ext}");

    private static readonly object TestOcctLock = new();

    private static TopoDS_Shape SewFaces(List<TopoDS_Face> faces, double tol, out int freeEdges)
    {
        lock (TestOcctLock)
        {
            var sewer = new BRepBuilderAPI_Sewing(tol);
            foreach (var f in faces) sewer.Add(f);
            sewer.Perform();
            var sewed = sewer.SewedShape();
            BRepLib.BuildCurves3d(sewed, 1e-7);
            freeEdges = FreeformBrepAssembler.CountFreeEdges(sewed);
            GC.KeepAlive(sewer);
            return sewed;
        }
    }

    private static void AssertBopClean(TopoDS_Shape shape, string label)
    {
        lock (TestOcctLock)
        {
            var aa = new BOPAlgo_ArgumentAnalyzer();
            aa.SetShape1(shape);
            aa.ArgumentTypeMode() = false;
            aa.SelfInterMode() = false;
            aa.SmallEdgeMode() = true;
            aa.RebuildFaceMode() = false;
            aa.TangentMode() = false;
            aa.MergeVertexMode() = false;
            aa.MergeEdgeMode() = false;
            aa.ContinuityMode() = true;
            aa.CurveOnSurfaceMode() = true;
            aa.Perform();
            Assert.False(aa.HasFaulty(), $"BOPAlgo_ArgumentAnalyzer flagged faults on {label}");
        }
    }

    private static QuadMesh MakeCubeSphere(double radius, int div, Func<Vec3, double>? radialBump = null)
    {
        var vertList = new List<Vec3>();
        var vertMap = new Dictionary<(int, int, int), int>();
        int GetVert(int x, int y, int z)
        {
            var key = (x, y, z);
            if (!vertMap.TryGetValue(key, out int id))
            {
                double nx = (2.0 * x / div) - 1.0;
                double ny = (2.0 * y / div) - 1.0;
                double nz = (2.0 * z / div) - 1.0;
                var dir = new Vec3(nx, ny, nz).Normalized();
                double r = radius + (radialBump?.Invoke(dir) ?? 0.0);
                id = vertList.Count;
                vertList.Add(dir * r);
                vertMap[key] = id;
            }
            return id;
        }

        var quads = new List<int[]>(6 * div * div);
        for (int i = 0; i < div; i++)
        for (int j = 0; j < div; j++)
            quads.Add([GetVert(i, j, div), GetVert(i + 1, j, div), GetVert(i + 1, j + 1, div), GetVert(i, j + 1, div)]);
        for (int i = 0; i < div; i++)
        for (int j = 0; j < div; j++)
            quads.Add([GetVert(i, j + 1, 0), GetVert(i + 1, j + 1, 0), GetVert(i + 1, j, 0), GetVert(i, j, 0)]);
        for (int j = 0; j < div; j++)
        for (int k = 0; k < div; k++)
            quads.Add([GetVert(div, j, k), GetVert(div, j + 1, k), GetVert(div, j + 1, k + 1), GetVert(div, j, k + 1)]);
        for (int j = 0; j < div; j++)
        for (int k = 0; k < div; k++)
            quads.Add([GetVert(0, j, k + 1), GetVert(0, j + 1, k + 1), GetVert(0, j + 1, k), GetVert(0, j, k)]);
        for (int i = 0; i < div; i++)
        for (int k = 0; k < div; k++)
            quads.Add([GetVert(i + 1, div, k), GetVert(i, div, k), GetVert(i, div, k + 1), GetVert(i + 1, div, k + 1)]);
        for (int i = 0; i < div; i++)
        for (int k = 0; k < div; k++)
            quads.Add([GetVert(i, 0, k), GetVert(i + 1, 0, k), GetVert(i + 1, 0, k + 1), GetVert(i, 0, k + 1)]);

        return new QuadMesh(vertList.ToArray(), quads.ToArray());
    }

    private static MeshData QuadMeshToTriangleMesh(QuadMesh qm)
    {
        var idx = new int[qm.Quads.Length * 6];
        for (int i = 0; i < qm.Quads.Length; i++)
        {
            var q = qm.Quads[i];
            idx[i * 6 + 0] = q[0]; idx[i * 6 + 1] = q[1]; idx[i * 6 + 2] = q[2];
            idx[i * 6 + 3] = q[0]; idx[i * 6 + 4] = q[2]; idx[i * 6 + 5] = q[3];
        }
        return new MeshData { Vertices = (Vec3[])qm.Vertices.Clone(), Indices = idx };
    }

    private static QuadMesh MakePlateQuadMesh(int nx, int ny, double width, double height, Func<double, double, double> zFunc)
    {
        var verts = new Vec3[(nx + 1) * (ny + 1)];
        int cols = nx + 1;
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            double x = ((double)i / nx - 0.5) * width;
            double y = ((double)j / ny - 0.5) * height;
            verts[j * cols + i] = new Vec3(x, y, zFunc(x, y));
        }

        var quads = new int[nx * ny][];
        int qi = 0;
        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            int a = j * cols + i;
            quads[qi++] = [a, a + 1, a + cols + 1, a + cols];
        }
        return new QuadMesh(verts, quads);
    }

    private static MeshData MakePlateTriangleMesh(int nx, int ny, double width, double height, Func<double, double, double> zFunc)
    {
        var verts = new Vec3[(nx + 1) * (ny + 1)];
        int cols = nx + 1;
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            double x = ((double)i / nx - 0.5) * width;
            double y = ((double)j / ny - 0.5) * height;
            verts[j * cols + i] = new Vec3(x, y, zFunc(x, y));
        }

        var idx = new int[nx * ny * 6];
        int k = 0;
        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            int a = j * cols + i, b = a + 1, c = a + cols + 1, d = a + cols;
            idx[k++] = a; idx[k++] = b; idx[k++] = c;
            idx[k++] = a; idx[k++] = c; idx[k++] = d;
        }
        return new MeshData { Vertices = verts, Indices = idx };
    }

    /// <summary>
    /// Builds a clean watertight closed manifold block with <paramref name="holeCount"/> rectangular
    /// through-holes along Z, producing exact topological genus <c>g == holeCount</c> (<c>chi = 2 - 2*g</c>).
    /// </summary>
    private static MeshData BuildClosedMultiHoleBlock(int holeCount, double pitch = 30.0, double height = 20.0)
    {
        // Construct an integer 3D grid of cubes: nx = 2 * holeCount + 1, ny = 3, nz = 1.
        // All outer perimeter cells + separating ribs are filled; cells (2*h + 1, 1) are empty through-holes!
        int nx = 2 * holeCount + 1;
        const int ny = 3;
        var filled = new bool[nx, ny];
        for (int x = 0; x < nx; x++)
        for (int y = 0; y < ny; y++)
            filled[x, y] = true;
        for (int h = 0; h < holeCount; h++)
            filled[2 * h + 1, 1] = false;

        var verts = new List<Vec3>();
        var vMap = new Dictionary<(int, int, int), int>();
        int V(int ix, int iy, int iz)
        {
            var key = (ix, iy, iz);
            if (!vMap.TryGetValue(key, out int id))
            {
                id = verts.Count;
                verts.Add(new Vec3(ix * pitch, iy * pitch, iz * height));
                vMap[key] = id;
            }
            return id;
        }

        var idx = new List<int>();
        void AddQuad(int a, int b, int c, int d)
        {
            idx.Add(a); idx.Add(b); idx.Add(c);
            idx.Add(a); idx.Add(c); idx.Add(d);
        }

        for (int x = 0; x < nx; x++)
        for (int y = 0; y < ny; y++)
        {
            if (!filled[x, y]) continue;

            // +Z top (CCW outward)
            AddQuad(V(x, y, 1), V(x + 1, y, 1), V(x + 1, y + 1, 1), V(x, y + 1, 1));
            // -Z bottom
            AddQuad(V(x, y + 1, 0), V(x + 1, y + 1, 0), V(x + 1, y, 0), V(x, y, 0));

            // -X wall
            if (x == 0 || !filled[x - 1, y])
                AddQuad(V(x, y, 0), V(x, y, 1), V(x, y + 1, 1), V(x, y + 1, 0));
            // +X wall
            if (x == nx - 1 || !filled[x + 1, y])
                AddQuad(V(x + 1, y + 1, 0), V(x + 1, y + 1, 1), V(x + 1, y, 1), V(x + 1, y, 0));
            // -Y wall
            if (y == 0 || !filled[x, y - 1])
                AddQuad(V(x + 1, y, 0), V(x + 1, y, 1), V(x, y, 1), V(x, y, 0));
            // +Y wall
            if (y == ny - 1 || !filled[x, y + 1])
                AddQuad(V(x, y + 1, 0), V(x, y + 1, 1), V(x + 1, y + 1, 1), V(x + 1, y + 1, 0));
        }

        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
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
            0, 2, 1, 0, 3, 2,
            4, 5, 6, 4, 6, 7,
            0, 1, 5, 0, 5, 4,
            2, 3, 7, 2, 7, 6,
            1, 2, 6, 1, 6, 5,
            3, 0, 4, 3, 4, 7
        };
        return new MeshData { Vertices = v, Indices = idx };
    }

    private static double[] BuildRotationTranslation(Vec3 axis, double angleRad, Vec3 translation)
    {
        var u = axis.Normalized();
        double c = Math.Cos(angleRad), s = Math.Sin(angleRad), t = 1.0 - c;
        return
        [
            t * u.X * u.X + c,       t * u.X * u.Y - s * u.Z, t * u.X * u.Z + s * u.Y, translation.X,
            t * u.X * u.Y + s * u.Z, t * u.Y * u.Y + c,       t * u.Y * u.Z - s * u.X, translation.Y,
            t * u.X * u.Z - s * u.Y, t * u.Y * u.Z + s * u.X, t * u.Z * u.Z + c,       translation.Z,
            0.0,                     0.0,                     0.0,                     1.0
        ];
    }

    private static Vec3 RotateVector(double[] m, Vec3 v) => new(
        m[0] * v.X + m[1] * v.Y + m[2] * v.Z,
        m[4] * v.X + m[5] * v.Y + m[6] * v.Z,
        m[8] * v.X + m[9] * v.Y + m[10] * v.Z);

    private static void WriteBinaryStl(MeshData mesh, string path)
    {
        using var bw = new BinaryWriter(File.Create(path), Encoding.ASCII);
        bw.Write(new byte[80]);
        bw.Write(mesh.TriangleCount);
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            var n = mesh.Normal(t);
            var (a, b, c) = mesh.Tri(t);
            bw.Write((float)n.X); bw.Write((float)n.Y); bw.Write((float)n.Z);
            bw.Write((float)a.X); bw.Write((float)a.Y); bw.Write((float)a.Z);
            bw.Write((float)b.X); bw.Write((float)b.Y); bw.Write((float)b.Z);
            bw.Write((float)c.X); bw.Write((float)c.Y); bw.Write((float)c.Z);
            bw.Write((ushort)0);
        }
    }

    // =========================================================================
    // 1. Coupled Multi-Patch G1/G2 Fairing + FreeformQualityAuditor G2 Metrics
    // =========================================================================

    [Fact]
    public void CoupledG1G2Fairing_AchievesSmoothContinuityAndAuditorReportsFiniteNonNegativeG2Jumps()
    {
        NativeLoader.Configure();

        // A. Closed 24-patch curved cube-sphere (48 smooth shared seams)
        var sphere = MakeCubeSphere(radius: 60.0, div: 8);
        var eval = new CatmullClarkBezierEvaluator(sphere);
        var patches = MotorcyclePatchPacker.Pack(sphere, eval, maxSpan: 4);
        Assert.Equal(24, patches.Count);

        var build = FairNurbsSurfaceFitter.BuildFairFaces(sphere, eval, patches);
        Assert.Equal(0, build.FailedFaces);
        Assert.Equal(24, build.Faces.Count);

        var sewed = SewFaces(build.Faces, 1e-3, out int freeEdges);
        var report = FreeformQualityAuditor.Audit(sewed);

        output.WriteLine(string.Format(
            CultureInfo.InvariantCulture,
            "CubeSphere G1/G2: faces={0}, free={1}, smoothSeams={2}, G1med={3:F4} deg, G1p90={4:F4} deg, G2med={5:F4}, G2p90={6:F4}, C2={7}, C1mult2={8}",
            report.TotalFaces, freeEdges, report.SmoothSeamCount,
            report.G1KinkMedianDeg, report.G1KinkP90Deg,
            report.G2CurvatureJumpMedian, report.G2CurvatureJumpP90,
            report.C2InternalKnots, report.C1Mult2InternalKnots));

        Assert.Equal(0, freeEdges);
        Assert.Equal(0, report.C1Mult2InternalKnots);
        Assert.True(report.C2InternalKnots > 0);
        Assert.True(report.SmoothSeamCount >= 48);
        Assert.True(report.G1KinkMedianDeg < 0.30, $"Expected tight G1 median < 0.30 deg, got {report.G1KinkMedianDeg:F4}");
        Assert.True(double.IsFinite(report.G2CurvatureJumpMedian) && report.G2CurvatureJumpMedian >= 0.0);
        Assert.True(double.IsFinite(report.G2CurvatureJumpP90) && report.G2CurvatureJumpP90 >= 0.0);
        Assert.True(report.G2CurvatureJumpP90 >= report.G2CurvatureJumpMedian - 1e-12);
        Assert.True(report.G2CurvatureJumpMedian < 0.60, $"Expected tight G2 median jump < 0.60, got {report.G2CurvatureJumpMedian:F4}");
        AssertBopClean(sewed, "CubeSphereG2");

        // B. Curved multi-patch dome with parallel pure-C# Jacobi-PCG refit + deterministic repeatability
        var domeCage = MakePlateQuadMesh(12, 12, width: 160.0, height: 160.0,
            (x, y) => 26.0 * Math.Cos(x / 100.0) * Math.Cos(y / 100.0));
        var domeScan = MakePlateTriangleMesh(48, 48, width: 160.0, height: 160.0,
            (x, y) => 26.0 * Math.Cos(x / 100.0) * Math.Cos(y / 100.0));
        var domeIdx = new SpatialSurfaceIndex(domeScan, maxDimCells: 48);
        var domeEval = new CatmullClarkBezierEvaluator(domeCage);
        var domePatches = MotorcyclePatchPacker.Pack(domeCage, domeEval, maxSpan: 4);
        Assert.Equal(9, domePatches.Count);

        var grids1 = FairNurbsSurfaceFitter.BuildFairPatchGrids(
            domeCage, domeEval, domePatches,
            refitTargetSelector: _ => domeIdx,
            maxRefitShiftMm: 3.0,
            fairnessWeight: 0.02);
        var grids2 = FairNurbsSurfaceFitter.BuildFairPatchGrids(
            domeCage, domeEval, domePatches,
            refitTargetSelector: _ => domeIdx,
            maxRefitShiftMm: 3.0,
            fairnessWeight: 0.02);

        // Verify strict bit-identical determinism across parallel Jacobi-PCG runs
        Assert.Equal(grids1.Grids.Length, grids2.Grids.Length);
        for (int i = 0; i < grids1.Grids.Length; i++)
        {
            var p1 = grids1.Grids[i].Poles;
            var p2 = grids2.Grids[i].Poles;
            Assert.Equal(p1.GetLength(0), p2.GetLength(0));
            Assert.Equal(p1.GetLength(1), p2.GetLength(1));
            for (int r = 0; r < p1.GetLength(0); r++)
            for (int c = 0; c < p1.GetLength(1); c++)
                Assert.Equal(p1[r, c], p2[r, c]);
        }

        var domeBuild = FairNurbsSurfaceFitter.MaterializeFaces(grids1);
        Assert.Equal(0, domeBuild.FailedFaces);
        var domeSewed = SewFaces(domeBuild.Faces, 1e-3, out int domeFree);
        var domeAudit = FreeformQualityAuditor.Audit(domeSewed);

        output.WriteLine(string.Format(
            CultureInfo.InvariantCulture,
            "DomeRefit G1/G2: faces={0}, free={1}, smoothSeams={2}, G1med={3:F4} deg, G2med={4:F4}, G2p90={5:F4}, C1mult2={6}",
            domeAudit.TotalFaces, domeFree, domeAudit.SmoothSeamCount,
            domeAudit.G1KinkMedianDeg, domeAudit.G2CurvatureJumpMedian, domeAudit.G2CurvatureJumpP90,
            domeAudit.C1Mult2InternalKnots));

        Assert.Equal(12, domeFree); // 3x3 patches -> 12 outer boundary edges, 0 internal cracks
        Assert.Equal(0, domeAudit.C1Mult2InternalKnots);
        Assert.True(domeAudit.SmoothSeamCount >= 12);
        Assert.True(domeAudit.G1KinkMedianDeg < 0.35);
        Assert.True(double.IsFinite(domeAudit.G2CurvatureJumpMedian) && domeAudit.G2CurvatureJumpMedian >= 0.0);
        Assert.True(double.IsFinite(domeAudit.G2CurvatureJumpP90) && domeAudit.G2CurvatureJumpP90 >= 0.0);
        Assert.True(domeAudit.G2CurvatureJumpMedian < 0.80, $"Expected smooth dome G2 median jump < 0.80, got {domeAudit.G2CurvatureJumpMedian:F4}");
        AssertBopClean(domeSewed, "DomeRefitG2");

        // C. Asymmetric multi-patch curved scan (flat half x <= 0 meeting curved half x > 0 with
        //    independent per-patch interior refit): proves coupled G2 cross-seam fairing strictly
        //    reduces cross-seam G2 curvature jump while preserving G1 & strictly C1Mult2InternalKnots == 0!
        static double AsymScanZ(double x, double y) =>
            x <= 0.0 ? 0.0 : 14.0 * Math.Sin(Math.Min(Math.PI * 0.5, x / 50.0)) * (1.0 + 0.1 * Math.Cos(y / 25.0));

        var asymCage = MakePlateQuadMesh(8, 6, width: 160.0, height: 120.0, (x, y) => AsymScanZ(x, y));
        var asymScan = MakePlateTriangleMesh(64, 48, width: 160.0, height: 120.0, (x, y) => AsymScanZ(x, y));
        var asymIdx = new SpatialSurfaceIndex(asymScan, maxDimCells: 48);
        var asymEval = new CatmullClarkBezierEvaluator(asymCage);
        var asymPatches = MotorcyclePatchPacker.Pack(asymCage, asymEval, maxSpan: 4);
        Assert.True(asymPatches.Count >= 2);

        var asymNoG2 = FairNurbsSurfaceFitter.BuildFairPatchGrids(
            asymCage, asymEval, asymPatches,
            refitTargetSelector: _ => asymIdx,
            maxRefitShiftMm: 4.0,
            fairnessWeight: 0.005,
            enableG2Fairing: false);
        var asymWithG2 = FairNurbsSurfaceFitter.BuildFairPatchGrids(
            asymCage, asymEval, asymPatches,
            refitTargetSelector: _ => asymIdx,
            maxRefitShiftMm: 4.0,
            fairnessWeight: 0.005,
            enableG2Fairing: true);

        var asymAuditOff = FreeformQualityAuditor.Audit(SewFaces(FairNurbsSurfaceFitter.MaterializeFaces(asymNoG2).Faces, 1e-3, out _));
        var asymAuditOn = FreeformQualityAuditor.Audit(SewFaces(FairNurbsSurfaceFitter.MaterializeFaces(asymWithG2).Faces, 1e-3, out _));

        output.WriteLine(string.Format(
            CultureInfo.InvariantCulture,
            "AsymShell G2 comparison: off(G1med={0:F4} deg, G2med={1:F4}, G2p90={2:F4}) -> on(G1med={3:F4} deg, G2med={4:F4}, G2p90={5:F4})",
            asymAuditOff.G1KinkMedianDeg, asymAuditOff.G2CurvatureJumpMedian, asymAuditOff.G2CurvatureJumpP90,
            asymAuditOn.G1KinkMedianDeg, asymAuditOn.G2CurvatureJumpMedian, asymAuditOn.G2CurvatureJumpP90));

        Assert.Equal(0, asymAuditOn.C1Mult2InternalKnots);
        Assert.Equal(asymAuditOff.G1KinkMedianDeg, asymAuditOn.G1KinkMedianDeg, precision: 4); // G1 strictly preserved!
        Assert.True(asymAuditOff.G2CurvatureJumpP90 > 0.01, $"Setup check: expected measurable initial G2 jump, got {asymAuditOff.G2CurvatureJumpP90:F4}");
        Assert.True(asymAuditOn.G2CurvatureJumpP90 <= asymAuditOff.G2CurvatureJumpP90,
            $"Expected coupled G2 fairing not to worsen G2 P90 jump ({asymAuditOff.G2CurvatureJumpP90:F4} -> {asymAuditOn.G2CurvatureJumpP90:F4})");
        Assert.True(asymAuditOn.G2CurvatureJumpMedian < asymAuditOff.G2CurvatureJumpMedian ||
                    asymAuditOn.G2CurvatureJumpP90 < asymAuditOff.G2CurvatureJumpP90,
            $"Expected coupled G2 fairing to measurably reduce G2 jump ({asymAuditOff.G2CurvatureJumpMedian:F4}/{asymAuditOff.G2CurvatureJumpP90:F4} -> {asymAuditOn.G2CurvatureJumpMedian:F4}/{asymAuditOn.G2CurvatureJumpP90:F4})");
    }

    // =========================================================================
    // 2. Deviation-Driven Adaptive Local Patch Refinement
    // =========================================================================

    [Fact]
    public void AdaptivePatchRefiner_ReducesLocalBumpP95KeepsWatertightC2AndLeavesFlatPatchesUntouched()
    {
        NativeLoader.Configure();

        // Part A: 3x3 multi-patch plate (180x180 mm) where 8 outer patches are flat z=0 and ONLY
        // the center patch has a sharp localized bump/rib on the target scan.
        static double LocalizedRibZ(double x, double y)
        {
            // Sharp localized ridge/bump well inside the center patch [-30, 30] x [-30, 30]
            double r2 = x * x + y * y;
            double bump = 5.5 * Math.Exp(-r2 / (2.0 * 4.5 * 4.5));
            double rib = 2.8 * Math.Exp(-(x * x) / (2.0 * 3.5 * 3.5)) * Math.Exp(-(y * y) / (2.0 * 14.0 * 14.0));
            return bump + rib;
        }

        // Coarse 6x6 quad cage (30 mm cells, 2x2 per macro-patch) misses the narrow 8 mm rib completely
        var plateCage = MakePlateQuadMesh(6, 6, width: 180.0, height: 180.0, (_, _) => 0.0);
        var plateScan = MakePlateTriangleMesh(96, 96, width: 180.0, height: 180.0, LocalizedRibZ);
        var plateIdx = new SpatialSurfaceIndex(plateScan, maxDimCells: 64);

        var plateEval = new CatmullClarkBezierEvaluator(plateCage);
        var platePatches = MotorcyclePatchPacker.Pack(plateCage, plateEval, maxSpan: 2);
        Assert.Equal(9, platePatches.Count);

        var plateGrids = FairNurbsSurfaceFitter.BuildFairPatchGrids(
            plateCage, plateEval, platePatches,
            refitTargetSelector: _ => plateIdx,
            maxRefitShiftMm: 8.0,
            fairnessWeight: 0.002);

        // Record initial knot counts of flat corner patches (no bump near them)
        var initialFlatKnotCounts = new Dictionary<int, (int Nu, int Nv)>();
        int centerPatchIdx = -1;
        for (int i = 0; i < plateGrids.Grids.Length; i++)
        {
            var g = plateGrids.Grids[i];
            var p = g.Patch;
            var center = Vec3.Zero;
            for (int iu = 0; iu < p.M; iu++)
            for (int iv = 0; iv < p.N; iv++)
                center += plateCage.QuadCentroid(p.Cells[iu, iv].Quad);
            center /= (p.M * p.N);

            if (Math.Abs(center.X) < 10.0 && Math.Abs(center.Y) < 10.0)
                centerPatchIdx = i;
            else if (Math.Abs(center.X) > 40.0 && Math.Abs(center.Y) > 40.0)
                initialFlatKnotCounts[i] = (g.Poles.GetLength(0), g.Poles.GetLength(1));
        }
        Assert.True(centerPatchIdx >= 0, "Expected to locate center patch");
        Assert.Equal(4, initialFlatKnotCounts.Count);

        var beforeCenterStats = AdaptivePatchRefiner.EvaluatePatchDeviation(plateGrids.Grids[centerPatchIdx], plateIdx);

        var refineRes = AdaptivePatchRefiner.RefineOutlierPatches(
            plateGrids,
            _ => plateIdx,
            targetToleranceMm: 0.15,
            maxPasses: 2,
            maxRefitShiftMm: 8.0,
            fairnessWeight: 0.002);

        var afterCenterStats = AdaptivePatchRefiner.EvaluatePatchDeviation(plateGrids.Grids[centerPatchIdx], plateIdx);

        output.WriteLine(string.Format(
            CultureInfo.InvariantCulture,
            "Adaptive Plate: evaluated={0}, outliers={1}, refined={2}, reverted={3}, neighborSeamInserts={4}, centerP95={5:F3}->{6:F3} mm",
            refineRes.PatchesEvaluated, refineRes.OutlierPatchesDetected, refineRes.PatchesRefined,
            refineRes.PatchesReverted, refineRes.MatchedNeighborSeamInsertions,
            beforeCenterStats.P95Mm, afterCenterStats.P95Mm));

        Assert.True(refineRes.PatchesRefined >= 1, "Expected center bump patch to be adaptively refined");
        Assert.True(plateGrids.Grids[centerPatchIdx].AdaptivelyRefined);
        Assert.True(afterCenterStats.P95Mm < beforeCenterStats.P95Mm * 0.85,
            $"Expected adaptive refinement to significantly reduce center bump P95 ({beforeCenterStats.P95Mm:F3} -> {afterCenterStats.P95Mm:F3} mm)");
        Assert.True(refineRes.MatchedNeighborSeamInsertions > 0, "Expected matched boundary knot propagation to side neighbors");

        // Flat corner patches must NOT be blindly refined!
        foreach (var (fi, (origNu, origNv)) in initialFlatKnotCounts)
        {
            Assert.False(plateGrids.Grids[fi].AdaptivelyRefined, $"Flat corner patch {fi} should not be blindly refined");
            Assert.Equal(origNu, plateGrids.Grids[fi].Poles.GetLength(0));
            Assert.Equal(origNv, plateGrids.Grids[fi].Poles.GetLength(1));
        }

        var plateBuild = FairNurbsSurfaceFitter.MaterializeFaces(plateGrids);
        Assert.Equal(0, plateBuild.FailedFaces);
        Assert.Equal(9, plateBuild.Faces.Count); // Face count unchanged (in-place knot enrichment)
        var plateSewed = SewFaces(plateBuild.Faces, 1e-3, out int plateFree);
        var plateAudit = FreeformQualityAuditor.Audit(plateSewed);
        Assert.Equal(12, plateFree); // Zero internal seam cracks
        Assert.Equal(0, plateAudit.C1Mult2InternalKnots);
        AssertBopClean(plateSewed, "AdaptivePlate");

        // Part B: Closed watertight cube-sphere with a narrow localized boss on the +Z pole patch -> strictly FreeEdges == 0
        static double SphereBump(Vec3 dir)
        {
            double ang2 = dir.X * dir.X + dir.Y * dir.Y;
            return dir.Z > 0.7 ? 5.0 * Math.Exp(-ang2 / (2.0 * 0.08 * 0.08)) : 0.0;
        }

        var sphereCage = MakeCubeSphere(radius: 60.0, div: 2);
        var baseSphereTri = QuadMeshToTriangleMesh(MakeCubeSphere(radius: 60.0, div: 24));
        var cleanSphereIdx = new SpatialSurfaceIndex(baseSphereTri, maxDimCells: 48);
        CageShrinkwrapFitter.Fit(sphereCage, baseSphereTri, cleanSphereIdx, iterations: 10);

        var sphereScan = QuadMeshToTriangleMesh(MakeCubeSphere(radius: 60.0, div: 36, radialBump: SphereBump));
        var sphereIdx = new SpatialSurfaceIndex(sphereScan, maxDimCells: 64);
        var sphereEval = new CatmullClarkBezierEvaluator(sphereCage);
        var spherePatches = MotorcyclePatchPacker.Pack(sphereCage, sphereEval, maxSpan: 4);
        Assert.Equal(6, spherePatches.Count);

        var sphereGrids = FairNurbsSurfaceFitter.BuildFairPatchGrids(
            sphereCage, sphereEval, spherePatches,
            refitTargetSelector: _ => sphereIdx,
            maxRefitShiftMm: 8.0,
            fairnessWeight: 0.002);

        var sphereRef = AdaptivePatchRefiner.RefineOutlierPatches(
            sphereGrids,
            _ => sphereIdx,
            targetToleranceMm: 0.25,
            maxPasses: 2,
            maxRefitShiftMm: 8.0,
            fairnessWeight: 0.002);

        output.WriteLine(string.Format(
            CultureInfo.InvariantCulture,
            "Adaptive Closed Sphere: outliers={0}, refined={1}, maxP95={2:F3}->{3:F3} mm, neighborInserts={4}",
            sphereRef.OutlierPatchesDetected, sphereRef.PatchesRefined,
            sphereRef.BeforeMaxPatchP95Mm, sphereRef.AfterMaxPatchP95Mm,
            sphereRef.MatchedNeighborSeamInsertions));

        Assert.True(sphereRef.PatchesRefined >= 1);
        Assert.True(sphereRef.AfterMaxPatchP95Mm < sphereRef.BeforeMaxPatchP95Mm * 0.85,
            $"Expected adaptive refinement on closed bumped sphere to significantly cut max P95 ({sphereRef.BeforeMaxPatchP95Mm:F3} -> {sphereRef.AfterMaxPatchP95Mm:F3} mm)");

        var sphereBuild = FairNurbsSurfaceFitter.MaterializeFaces(sphereGrids);
        Assert.Equal(0, sphereBuild.FailedFaces);
        var sphereSewed = SewFaces(sphereBuild.Faces, 1e-3, out int sphereFree);
        var sphereAudit = FreeformQualityAuditor.Audit(sphereSewed);

        Assert.Equal(0, sphereFree);
        Assert.Equal(0, sphereAudit.C1Mult2InternalKnots);
        Assert.True(new BRepCheck_Analyzer(sphereSewed).IsValid(), "Adaptively refined closed sphere failed BRepCheck");
        AssertBopClean(sphereSewed, "AdaptiveClosedSphere");
    }

    // =========================================================================
    // 3. Genus- & Feature-Aware Quad Budget
    // =========================================================================

    [Fact]
    public void GenusAwareQuadBudget_RecommendsHigherBudgetOnHighGenusMultiHoleMeshThanGenus0Sphere()
    {
        const int baseTarget = 3000;

        var sphereMesh = QuadMeshToTriangleMesh(MakeCubeSphere(radius: 50.0, div: 12));
        var genus2Mesh = BuildClosedMultiHoleBlock(holeCount: 2);
        var genus3Mesh = BuildClosedMultiHoleBlock(holeCount: 3);

        double sphereRidgeMm = GenusAwareQuadBudget.EstimateFeatureRidgeLengthMm(sphereMesh, 35.0);
        double genus2RidgeMm = GenusAwareQuadBudget.EstimateFeatureRidgeLengthMm(genus2Mesh, 35.0);
        double genus3RidgeMm = GenusAwareQuadBudget.EstimateFeatureRidgeLengthMm(genus3Mesh, 35.0);

        var sphereBudget = GenusAwareQuadBudget.Compute(sphereMesh, boundaryLoopCount: 0, sphereRidgeMm, baseTarget);
        var genus2Budget = GenusAwareQuadBudget.Compute(genus2Mesh, boundaryLoopCount: 0, genus2RidgeMm, baseTarget);
        var genus3Budget = GenusAwareQuadBudget.Compute(genus3Mesh, boundaryLoopCount: 0, genus3RidgeMm, baseTarget);

        output.WriteLine($"Sphere budget: {sphereBudget.Summary}");
        output.WriteLine($"Genus-2 budget: {genus2Budget.Summary}");
        output.WriteLine($"Genus-3 budget: {genus3Budget.Summary}");

        Assert.Equal(0, sphereBudget.EstimatedGenus);
        Assert.Equal(baseTarget, sphereBudget.RecommendedTargetQuads);

        Assert.Equal(2, genus2Budget.EstimatedGenus);
        Assert.True(genus2Budget.RecommendedTargetQuads > sphereBudget.RecommendedTargetQuads,
            $"Expected genus-2 recommended quads ({genus2Budget.RecommendedTargetQuads}) > genus-0 sphere ({sphereBudget.RecommendedTargetQuads})");
        Assert.True(genus2Budget.RecommendedTargetQuads <= (int)(baseTarget * 1.65));
        Assert.True(genus2Budget.RecommendedTargetQuads <= 6500);

        Assert.Equal(3, genus3Budget.EstimatedGenus);
        Assert.True(genus3Budget.RecommendedTargetQuads >= genus2Budget.RecommendedTargetQuads);
        Assert.True(genus3Budget.RecommendedTargetQuads <= 6500);

        // Verify absolute 6500 ceiling even with a large Fine base target (4800)
        var fineGenus3 = GenusAwareQuadBudget.Compute(genus3Mesh, boundaryLoopCount: 0, genus3RidgeMm, baseTargetQuads: 4800);
        Assert.InRange(fineGenus3.RecommendedTargetQuads, 4800, 6500);
    }

    // =========================================================================
    // 4. Interactive Control Hooks: DatumNormalOverride & LockedHoleCenters
    // =========================================================================

    [Fact]
    public void DatumNormalOverride_AlignsTiltedBoxSelectedFaceNormalToPlusZ_DirectlyAndEndToEndViaPipeline()
    {
        NativeLoader.Configure();

        // Box [0..60] x [0..40] x [0..20]: largest face is 60x40 (local Z), smaller side face is 40x20 (local +X).
        // Select the rotated +X face normal as DatumNormalOverride to prove it overrides largest-plane auto selection!
        var baseBox = BuildBoxMesh(60.0, 40.0, 20.0);
        var pose = BuildRotationTranslation(new Vec3(0.35, -0.62, 0.70), 1.18, new Vec3(85.0, -40.0, 55.0));
        var tiltedBox = DatumAligner.ApplyMatrix(baseBox, pose);
        var selectedNormal = RotateVector(pose, new Vec3(1.0, 0.0, 0.0)).Normalized();
        double[] overrideVec = [selectedNormal.X, selectedNormal.Y, selectedNormal.Z];

        // 1. Direct DatumAligner.Align verification
        var (aligned, alignRes) = DatumAligner.Align(tiltedBox, AlignmentMode.Datum321, datumNormalOverride: overrideVec);

        Assert.Equal(AlignmentMode.Datum321, alignRes.RequestedMode);
        Assert.Equal(AlignmentMode.Datum321, alignRes.AppliedMode);
        Assert.False(alignRes.FellBackToPca);
        Assert.Contains("override", alignRes.Description, StringComparison.OrdinalIgnoreCase);

        var mappedNormal = RotateVector(alignRes.Matrix4x4, selectedNormal);
        Assert.InRange(mappedNormal.X, -1e-6, 1e-6);
        Assert.InRange(mappedNormal.Y, -1e-6, 1e-6);
        Assert.InRange(mappedNormal.Z, 1.0 - 1e-6, 1.0 + 1e-6);

        var (mn, mx) = aligned.Bounds();
        Assert.InRange(mn.Z, -1e-3, 1e-3);
        Assert.InRange(mx.Z, 59.99, 60.01); // 60 mm X-dimension now stands vertically along +Z!

        // 2. End-to-end ConversionPipeline.Run verification
        string stlPath = TempPath(".stl");
        string workDir = TempPath("-work");
        try
        {
            WriteBinaryStl(tiltedBox, stlPath);
            var conv = ConversionPipeline.Run(stlPath, new ConversionOptions
            {
                WorkingDirectory = workDir,
                Mode = ConversionMode.Prismatic,
                Alignment = AlignmentMode.Datum321,
                DatumNormalOverride = overrideVec,
                WriteIges = false
            });

            output.WriteLine(string.Format(
                CultureInfo.InvariantCulture,
                "Pipeline DatumNormalOverride: accepted={0}, solid={1}, alignment={2}, faces={3}",
                conv.Accepted, conv.IsValidSolid, conv.AlignmentApplied, conv.FaceCount));

            Assert.True(conv.Accepted);
            Assert.True(conv.IsValidSolid);
            Assert.Equal("datum321", conv.AlignmentApplied);
            Assert.NotNull(conv.AlignmentMatrix4x4);

            var pipelineMappedNormal = RotateVector(conv.AlignmentMatrix4x4!, selectedNormal);
            Assert.InRange(pipelineMappedNormal.X, -1e-5, 1e-5);
            Assert.InRange(pipelineMappedNormal.Y, -1e-5, 1e-5);
            Assert.InRange(pipelineMappedNormal.Z, 1.0 - 1e-5, 1.0 + 1e-5);
        }
        finally
        {
            if (File.Exists(stlPath)) File.Delete(stlPath);
            if (Directory.Exists(workDir)) Directory.Delete(workDir, recursive: true);
        }
    }

    [Fact]
    public void LockedHoleCenters_PreventsScanCleanerFromFillingJaggedPinholeEvenWhenPreserveMountingHolesIsFalse()
    {
        // Build a 24x24 flat grid (10 mm cells -> 240x240 mm) with TWO jagged 4-edge pinholes:
        //  - Hole A (locked):   missing cell (5, 5), centroid at (55, 55, 0)
        //  - Hole B (unlocked): missing cell (18, 18), centroid at (185, 185, 0)
        const int nx = 24, ny = 24;
        const double cell = 10.0;
        var verts = new List<Vec3>();
        var idx = new List<int>();
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
            verts.Add(new Vec3(i * cell, j * cell, 0.0));

        int cols = nx + 1;
        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            if ((i == 5 && j == 5) || (i == 18 && j == 18)) continue;
            int a = j * cols + i, b = a + 1, c = a + cols + 1, d = a + cols;
            idx.Add(a); idx.Add(b); idx.Add(c);
            idx.Add(a); idx.Add(c); idx.Add(d);
        }
        var mesh = new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };

        // Baseline without LockedHoleCenters and PreserveMountingHoles == false -> BOTH jagged pinholes filled
        var (_, baselineReport) = ScanCleaner.Clean(mesh, new ScanCleanOptions(
            MinComponentAreaRatio: 0.0,
            MaxHolePerimeterMm: 80.0,
            DenoiseIterations: 0,
            PreserveMountingHoles: false));

        Assert.Equal(2, baselineReport.HolesFilled);
        Assert.Equal(0, baselineReport.MountingHolesPreserved);
        Assert.Equal(96, baselineReport.OpenEdgesRemaining); // outer perimeter only

        // With LockedHoleCenters at Hole A (55, 55, 0) and PreserveMountingHoles == false ->
        // Hole A MUST remain open while unlocked Hole B is filled!
        var (cleaned, lockedReport) = ScanCleaner.Clean(mesh, new ScanCleanOptions(
            MinComponentAreaRatio: 0.0,
            MaxHolePerimeterMm: 80.0,
            DenoiseIterations: 0,
            PreserveMountingHoles: false,
            LockedHoleCenters: [new[] { 55.0, 55.0, 0.0 }]));

        output.WriteLine($"LockedHoleCenters test: {lockedReport.Describe()}");

        Assert.Equal(1, lockedReport.HolesFilled);
        Assert.Equal(1, lockedReport.MountingHolesPreserved);
        Assert.Equal(2, lockedReport.OpenLoopsPreserved); // outer boundary + locked jagged pinhole
        Assert.Equal(100, lockedReport.OpenEdgesRemaining); // 96 outer + 4 locked pinhole edges
        var topo = MeshTopology.Build(cleaned);
        Assert.DoesNotContain(true, topo.NonManifold);
    }
}
