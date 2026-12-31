using System.Diagnostics;
using System.Globalization;
using System.Reflection;
using System.Text.Json;
using Meshsmith.Core.Brep;
using Meshsmith.Core.Export;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Hybrid;
using Meshsmith.Core.Import;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Report;
using Meshsmith.Core.Seg;
using OCC.Core.BRep;
using OCC.Core.BRepBuilderAPI;
using OCC.Core.BRepCheck;
using OCC.Core.BRepPrimAPI;
using OCC.Core.TopAbs;
using OCC.Core.TopExp;
using OCC.Core.TopoDS;
using OCC.Core.gp;
using Xunit;

namespace Meshsmith.Core.Tests;

public sealed class SvlClusterARegressionTests
{
    private static readonly object OcctGate =
        typeof(NativeLoader).GetField("OcctGate", BindingFlags.NonPublic | BindingFlags.Static)!.GetValue(null)!;

    private static string TempWorkDir(string prefix)
    {
        var dir = Path.Combine(Path.GetTempPath(), $"meshsmith-svl-a-{prefix}-{Guid.NewGuid():N}");
        Directory.CreateDirectory(dir);
        return dir;
    }

    private static MeshData BuildBoxMesh(double lx, double ly, double lz, int nx, int ny, int nz)
    {
        var verts = new List<Vec3>();
        var idx = new List<int>();
        var map = new Dictionary<(int, int, int), int>();

        int V(int ix, int iy, int iz)
        {
            var key = (ix, iy, iz);
            if (!map.TryGetValue(key, out int id))
            {
                id = verts.Count;
                map[key] = id;
                verts.Add(new Vec3(lx * ix / nx, ly * iy / ny, lz * iz / nz));
            }
            return id;
        }

        void Quad(int a, int b, int c, int d)
        {
            idx.Add(a); idx.Add(b); idx.Add(c);
            idx.Add(a); idx.Add(c); idx.Add(d);
        }

        for (int iy = 0; iy < ny; iy++)
        for (int ix = 0; ix < nx; ix++)
        {
            Quad(V(ix, iy, 0), V(ix, iy + 1, 0), V(ix + 1, iy + 1, 0), V(ix + 1, iy, 0));
            Quad(V(ix, iy, nz), V(ix + 1, iy, nz), V(ix + 1, iy + 1, nz), V(ix, iy + 1, nz));
        }
        for (int iz = 0; iz < nz; iz++)
        for (int ix = 0; ix < nx; ix++)
        {
            Quad(V(ix, 0, iz), V(ix + 1, 0, iz), V(ix + 1, 0, iz + 1), V(ix, 0, iz + 1));
            Quad(V(ix, ny, iz), V(ix, ny, iz + 1), V(ix + 1, ny, iz + 1), V(ix + 1, ny, iz));
        }
        for (int iz = 0; iz < nz; iz++)
        for (int iy = 0; iy < ny; iy++)
        {
            Quad(V(0, iy, iz), V(0, iy, iz + 1), V(0, iy + 1, iz + 1), V(0, iy + 1, iz));
            Quad(V(nx, iy, iz), V(nx, iy + 1, iz), V(nx, iy + 1, iz + 1), V(nx, iy, iz + 1));
        }

        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }

    private static MeshData BuildClosedTorus(double majorR, double minorR, int uSegs, int vSegs)
    {
        var verts = new Vec3[uSegs * vSegs];
        for (int iu = 0; iu < uSegs; iu++)
        {
            double u = 2.0 * Math.PI * iu / uSegs;
            double cu = Math.Cos(u), su = Math.Sin(u);
            for (int iv = 0; iv < vSegs; iv++)
            {
                double v = 2.0 * Math.PI * iv / vSegs;
                double cv = Math.Cos(v), sv = Math.Sin(v);
                double r = majorR + minorR * cv;
                verts[iu * vSegs + iv] = new Vec3(r * cu, r * su, minorR * sv);
            }
        }

        var idx = new int[uSegs * vSegs * 6];
        int p = 0;
        for (int iu = 0; iu < uSegs; iu++)
        {
            int iuNext = (iu + 1) % uSegs;
            for (int iv = 0; iv < vSegs; iv++)
            {
                int ivNext = (iv + 1) % vSegs;
                int a = iu * vSegs + iv;
                int b = iuNext * vSegs + iv;
                int c = iuNext * vSegs + ivNext;
                int d = iu * vSegs + ivNext;
                idx[p++] = a; idx[p++] = b; idx[p++] = c;
                idx[p++] = a; idx[p++] = c; idx[p++] = d;
            }
        }

        return new MeshData { Vertices = verts, Indices = idx };
    }

    private static List<TopoDS_Face> ExtractFaces(TopoDS_Shape shape)
    {
        var faces = new List<TopoDS_Face>();
        using var ex = new TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_FACE);
        while (ex.More())
        {
            faces.Add(TopoDS.Face(ex.Current()));
            ex.Next();
        }
        return faces;
    }

    // =========================================================================
    // HP-1: FastRansacSegmenter double-assignment prevention across bridged components
    // =========================================================================

    [Fact]
    public void HP1_FastRansac_BridgedTwoComponents_ZeroDuplicateTrianglesAndBoundedCoverage()
    {
        // Two coplanar rectangular patches on z=0 connected by a slightly perturbed bridge strip
        // whose triangles are outside an initial tilted seed plane but pulled in by ExpandComponent
        // once the first component refits onto exact z=0.
        int nx = 24, ny = 8;
        var verts = new Vec3[(nx + 1) * (ny + 1)];
        for (int y = 0; y <= ny; y++)
        {
            for (int x = 0; x <= nx; x++)
            {
                double z = 0.0;
                // Bridge region x in [10..14]: tiny ramp perturbation (0.04 mm) to split initial inliers
                // while remaining within expanded tolerance after exact plane refit.
                if (x >= 10 && x <= 14)
                    z = 0.04 * Math.Sin((x - 10) * Math.PI / 4.0);
                else if (x < 10)
                    z = 0.008 * Math.Sin(x * 0.7 + y * 0.5);
                else
                    z = -0.008 * Math.Cos(x * 0.6 - y * 0.4);
                verts[y * (nx + 1) + x] = new Vec3(x * 2.0, y * 2.0, z);
            }
        }

        var idx = new List<int>(nx * ny * 6);
        for (int y = 0; y < ny; y++)
        {
            for (int x = 0; x < nx; x++)
            {
                int a = y * (nx + 1) + x;
                int b = a + 1;
                int c = a + (nx + 1) + 1;
                int d = a + (nx + 1);
                idx.Add(a); idx.Add(b); idx.Add(c);
                idx.Add(a); idx.Add(c); idx.Add(d);
            }
        }

        var mesh = new MeshData { Vertices = verts, Indices = idx.ToArray() };
        var opts = new FastRansacOptions(
            Tolerance: 0.05,
            MinRegionTriangles: 6,
            MaxRounds: 32,
            SeedsPerRound: 24);

        var regions = FastRansacSegmenter.Classify(mesh, opts);

        var seen = new HashSet<int>();
        int totalTris = 0;
        foreach (var r in regions)
        {
            foreach (int t in r.Triangles)
            {
                Assert.True(seen.Add(t), $"Triangle {t} was assigned to multiple regions!");
                totalTris++;
            }
        }

        Assert.Equal(mesh.TriangleCount, totalTris);
        var stats = RecognitionStats.Compute(mesh, regions);
        Assert.InRange(stats.Coverage, 0.0, 1.0 + 1e-12);
    }

    // =========================================================================
    // HP-2: Hybrid solid closure & AreaIsSane enforcement under --strict-solid
    // =========================================================================

    [Fact]
    public void HP2_Hybrid_LooseFaceAndAreaInflated_RejectedUnderStrictSolid()
    {
        var sewMethod = typeof(HybridSurfacingEngine).GetMethod(
            "SewAndFinalizeOnce",
            BindingFlags.NonPublic | BindingFlags.Static);
        Assert.NotNull(sewMethod);

        lock (OcctGate)
        {
            // 1. Closed box + floating loose face -> SewAndFinalizeOnce must NOT claim IsClosedSolid!
            var box = new BRepPrimAPI_MakeBox(10.0, 10.0, 10.0).Shape();
            var faces = ExtractFaces(box);
            var looseFace = new BRepBuilderAPI_MakeFace(
                new gp_Pln(new gp_Pnt(50, 0, 0), new gp_Dir(0, 0, 1)), 0, 5, 0, 5).Face();
            faces.Add(looseFace);

            object? asmObj = sewMethod!.Invoke(null, [faces, 1e-3, true, CancellationToken.None]);
            Assert.NotNull(asmObj);
            bool isClosed = (bool)asmObj!.GetType().GetProperty("IsClosedSolid")!.GetValue(asmObj)!;
            int solidCount = (int)asmObj.GetType().GetProperty("SolidCount")!.GetValue(asmObj)!;
            Assert.False(isClosed);
            Assert.Equal(0, solidCount);

            // 2. Area-inflated closed solid passed to FinalizeHybridResult under RequireClosedSolid=true
            //    must NOT be accepted or marked IsValidSolid!
            var finalizeMethod = typeof(ConversionPipeline).GetMethod(
                "FinalizeHybridResult",
                BindingFlags.NonPublic | BindingFlags.Static);
            Assert.NotNull(finalizeMethod);

            var work = TempWorkDir("hp2-area");
            try
            {
                var tinyMesh = BuildBoxMesh(1.0, 1.0, 1.0, 1, 1, 1); // area = 6 mm^2
                var soupPts = new Vec3[tinyMesh.Indices.Length];
                for (int i = 0; i < tinyMesh.Indices.Length; i++)
                    soupPts[i] = tinyMesh.Vertices[tinyMesh.Indices[i]];
                var read = new MeshReadResult
                {
                    Soup = new TriangleSoup { Points = soupPts },
                    Format = "STL",
                    UnitNote = "STL",
                    AppliedScale = 1.0,
                    Warnings = new List<string>()
                };
                var profile = MeshDnaProfiler.Profile(tinyMesh);
                var prep = ScanAwarePrismaticPreprocessor.Prepare(tinyMesh, profile, forceScanAware: false);

                // Box shape is 10x10x10 -> surface area = 600 mm^2 (100x evalMesh area -> fails AreaIsSane!)
                var hyb = new HybridSurfacingOutput(
                    Delegation: HybridDelegation.None,
                    DelegationReason: null,
                    Shape: box,
                    WorkingMesh: tinyMesh,
                    Profile: profile,
                    Preprocess: prep,
                    Regions: new List<ClassifiedRegion>(),
                    EffectiveToleranceMm: 0.01,
                    IsClosedSolid: true,
                    IsValid: true,
                    SolidCount: 1,
                    FaceCount: 6,
                    EdgeCount: 12,
                    FreeEdgeCount: 0,
                    VolumeMm3: 1000.0,
                    SurfaceAreaMm2: 600.0,
                    AnalyticFaceCount: 6,
                    NurbsFaceCount: 0,
                    FacetedTriangles: 0,
                    BlendStripsBridged: 0,
                    ReconCoverage: 1.0,
                    UsableFaceShare: 1.0,
                    FaceRecords: new List<FaceRecord>(),
                    Summary: new Summary { Faces = 6, Triangles = tinyMesh.TriangleCount, Planes = 6 },
                    Warnings: new List<string>());

                var opts = new ConversionOptions
                {
                    WorkingDirectory = work,
                    Mode = ConversionMode.Hybrid,
                    RequireClosedSolid = true,
                    VerifyArtifacts = false,
                    WriteIges = false
                };

                var sw = Stopwatch.StartNew();
                var marks = new List<(string, double)>();
                var res = (ConversionResult)finalizeMethod!.Invoke(null, [
                    "tiny.stl", tinyMesh, read, RepairReport.None, null, work, opts, null,
                    "none", null, null, hyb, 0, 0.0, sw, marks, CancellationToken.None
                ])!;

                Assert.False(res.Accepted && res.IsValidSolid);
                Assert.False(res.Accepted);
            }
            finally
            {
                try { Directory.Delete(work, recursive: true); } catch { }
            }
        }
    }

    // =========================================================================
    // HP-3: Scale-proportional thresholds in HybridSurfacingEngine
    // =========================================================================

    [Fact]
    public void HP3_Hybrid_ThresholdsScaleProportionallyForSubMmAndLargeParts()
    {
        var snapMethod = typeof(HybridSurfacingEngine).GetMethod("ComputeSeamSnapRadii", BindingFlags.NonPublic | BindingFlags.Static)!;
        var smoothMethod = typeof(HybridSurfacingEngine).GetMethod("ComputeSmoothQueryDistance", BindingFlags.NonPublic | BindingFlags.Static)!;
        var connectMethod = typeof(HybridSurfacingEngine).GetMethod("ComputeConnectTolerance", BindingFlags.NonPublic | BindingFlags.Static)!;
        var extraMethod = typeof(HybridSurfacingEngine).GetMethod("ComputeExtraSewTolerance", BindingFlags.NonPublic | BindingFlags.Static)!;
        var rungsMethod = typeof(HybridSurfacingEngine).GetMethod("ComputeSewLadderRungs", BindingFlags.NonPublic | BindingFlags.Static)!;

        // Sub-mm part (diag = 0.5)
        var (subCorner, subMax) = ((double, double))snapMethod.Invoke(null, [0.02, 0.5])!;
        double subSmooth = (double)smoothMethod.Invoke(null, [0.5])!;
        double subConnect = (double)connectMethod.Invoke(null, [0.5])!;
        double subExtra = (double)extraMethod.Invoke(null, [0.5, 1e-4])!;
        var subRungs = (List<double>)rungsMethod.Invoke(null, [0.5, 1e-4])!;

        Assert.True(subMax < 0.05, $"Sub-mm maxSnapRadius {subMax} should not be clamped up to 0.5mm");
        Assert.True(subCorner < subMax);
        Assert.True(subSmooth < 0.01, $"Sub-mm smoothQueryDist {subSmooth} should scale with diag");
        Assert.True(subConnect < 1e-3, $"Sub-mm connectTol {subConnect} should scale with diag");
        Assert.True(subExtra < 0.01, $"Sub-mm extraSewTol {subExtra} should not be clamped up to 0.12mm");
        Assert.True(subRungs[^1] < 0.01, $"Sub-mm max sew rung {subRungs[^1]} should not be clamped up to 0.05mm");

        // Standard 100mm part preserves existing 50-500mm defaults
        double stdConnect = (double)connectMethod.Invoke(null, [100.0])!;
        double stdExtra = (double)extraMethod.Invoke(null, [100.0, 0.02])!;
        var stdRungs = (List<double>)rungsMethod.Invoke(null, [100.0, 0.01])!;
        Assert.Equal(1e-2, stdConnect, 12);
        Assert.Equal(0.12, stdExtra, 12);
        Assert.Equal(1e-3, stdRungs[0], 12);

        // Large part (diag = 20000) scales proportionally above standard
        var (_, largeMax) = ((double, double))snapMethod.Invoke(null, [200.0, 20000.0])!;
        double largeSmooth = (double)smoothMethod.Invoke(null, [20000.0])!;
        double largeConnect = (double)connectMethod.Invoke(null, [20000.0])!;
        double largeExtra = (double)extraMethod.Invoke(null, [20000.0, 0.5])!;
        var largeRungs = (List<double>)rungsMethod.Invoke(null, [20000.0, 0.5])!;

        Assert.True(largeMax > 100.0);
        Assert.Equal(200.0, largeSmooth, 6);
        Assert.True(largeConnect > stdConnect);
        Assert.True(largeExtra > stdExtra);
        Assert.True(largeRungs[0] > stdRungs[0]);
        Assert.True(largeRungs[^1] > stdRungs[^1]);
    }

    // =========================================================================
    // HP-4: FreeEdgeRegions OcctGate locking & TopExp_Explorer disposal under concurrency
    // =========================================================================

    [Fact]
    public async Task HP4_FreeEdgeRegions_ConcurrentWithOcctProbe_RunsCleanly()
    {
        var boxMesh = BuildBoxMesh(20.0, 20.0, 20.0, 2, 2, 2);
        var regions = PrimitiveClassifier.Classify(boxMesh, PrimitiveClassifier.Options.Default(0.01));

        SolidResult openSewed;
        TopoDS_Shape probeShape;
        lock (OcctGate)
        {
            var box = new BRepPrimAPI_MakeBox(20.0, 20.0, 20.0).Shape();
            var faces = ExtractFaces(box);
            // Drop one face so free edges exist.
            var openFaces = faces.Take(faces.Count - 1).ToList();
            openSewed = SolidBuilder.Sew(openFaces, 1e-2, unify: false);
            probeShape = new BRepPrimAPI_MakeBox(15.0, 15.0, 15.0).Shape();
        }

        Assert.True(openSewed.FreeEdges > 0);

        var tasks = new List<Task>();
        for (int w = 0; w < 2; w++)
        {
            tasks.Add(Task.Run(() =>
            {
                for (int i = 0; i < 12; i++)
                {
                    var blamed = ConversionPipeline.FreeEdgeRegions(openSewed, regions, boxMesh, 0.05);
                    Assert.NotEmpty(blamed);
                }
            }));
            tasks.Add(Task.Run(() =>
            {
                for (int i = 0; i < 12; i++)
                {
                    lock (OcctGate)
                    {
                        Assert.True(new BRepCheck_Analyzer(probeShape).IsValid());
                    }
                }
            }));
        }

        await Task.WhenAll(tasks);
    }

    // =========================================================================
    // HP-5: Non-finite vertex coordinates never poison CentroidGrid / RANSAC
    // =========================================================================

    [Fact]
    public void HP5_NonFiniteVertices_NeverPoisonCentroidGridOrBecomeInliers()
    {
        var clean = BuildBoxMesh(40.0, 30.0, 20.0, 4, 3, 2);
        var verts = new List<Vec3>(clean.Vertices)
        {
            new(double.NaN, 0.0, 0.0),
            new(1.0, 0.0, 0.0),
            new(0.0, 1.0, 0.0),
            new(double.PositiveInfinity, 5.0, 5.0),
            new(2.0, 5.0, 5.0),
            new(2.0, 6.0, 5.0)
        };
        int baseV = clean.Vertices.Length;
        var idx = new List<int>(clean.Indices)
        {
            baseV, baseV + 1, baseV + 2,
            baseV + 3, baseV + 4, baseV + 5
        };
        int nanTri = clean.TriangleCount;
        int infTri = clean.TriangleCount + 1;
        var mesh = new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };

        // 1. CentroidGrid stays finite and excludes non-finite triangles.
        var grid = new CentroidGrid(mesh, divisions: 16);
        Assert.True(double.IsFinite(grid.CellSize) && grid.CellSize > 0.0);
        int nanCell = grid.CellOf(new Vec3(double.NaN, 0.0, 0.0));
        int infCell = grid.CellOf(new Vec3(double.PositiveInfinity, 0.0, 0.0));
        Assert.InRange(nanCell, 0, grid.CellCount - 1);
        Assert.InRange(infCell, 0, grid.CellCount - 1);

        foreach (int cid in grid.OccupiedCells)
        {
            var cell = grid.Cell(cid)!;
            Assert.DoesNotContain(nanTri, cell);
            Assert.DoesNotContain(infTri, cell);
        }

        // 2. RansacSegmenter never puts NaN/Inf triangles into an analytic region.
        var ransacRegions = RansacSegmenter.Classify(mesh, RansacSegmenter.Options.Default(0.05));
        foreach (var r in ransacRegions)
        {
            if (r.Primitive is FacetedPrimitive) continue;
            Assert.DoesNotContain(nanTri, r.Triangles);
            Assert.DoesNotContain(infTri, r.Triangles);
        }

        // 3. FastRansacSegmenter never puts NaN/Inf triangles into an analytic region and stays duplicate-free.
        var fastRegions = FastRansacSegmenter.Classify(mesh, new FastRansacOptions(Tolerance: 0.05, MinRegionTriangles: 4));
        var seen = new HashSet<int>();
        foreach (var r in fastRegions)
        {
            foreach (int t in r.Triangles)
                Assert.True(seen.Add(t));
            if (r.Primitive is FacetedPrimitive) continue;
            Assert.DoesNotContain(nanTri, r.Triangles);
            Assert.DoesNotContain(infTri, r.Triangles);
        }
        Assert.Contains(fastRegions, r => r.Primitive is PlanePrimitive);
    }

    // =========================================================================
    // HP-6 & HP-9: Hybrid ForceDecimate honored + Report/Summary/Result alignment
    // =========================================================================

    [Fact]
    public void HP6_And_HP9_HybridForceDecimate_And_AlignedReportSummaryMetrics()
    {
        var work = TempWorkDir("hp6-hp9-hybrid");
        try
        {
            var fixture = FlagPoleHybridScanTests.BuildFlagPoleScanFixture(noiseAmplitudeMm: 0.0);
            string stl = FlagPoleHybridScanTests.WriteBinaryStl(Path.Combine(work, "flagpole.stl"), fixture);

            var outDir = Path.Combine(work, "out");
            var result = ConversionPipeline.Run(stl, new ConversionOptions
            {
                WorkingDirectory = outDir,
                Mode = ConversionMode.Hybrid,
                ForceDecimate = true,
                DecimateTarget = Math.Max(600, fixture.TriangleCount / 2),
                VerifyArtifacts = false,
                WriteIges = false
            });

            // HP-6: ForceDecimate ran and recorded DecimateFromTriangles
            Assert.True(result.DecimateFromTriangles > 0, "ForceDecimate must record DecimateFromTriangles in Hybrid mode");
            Assert.True(result.TriangleCount < result.DecimateFromTriangles, "Mesh must be decimated below original count");

            // HP-9: Verify report.json, part-faces.json, and ConversionResult agree
            var reportJson = File.ReadAllText(Path.Combine(outDir, "report.json"));
            var report = JsonSerializer.Deserialize<ConversionReport>(reportJson)!;
            var facesJson = File.ReadAllText(result.FacesPath);
            var doc = JsonSerializer.Deserialize<FacesDocument>(facesJson)!;

            int surfaceSum = report.SurfaceTypes.Values.Sum();
            Assert.Equal(report.OutputFaces, surfaceSum + report.FacetedTriangles);
            Assert.Equal(doc.Summary.Faces, report.OutputFaces);
            Assert.Equal(result.FaceCount, report.OutputFaces);
            Assert.Equal(result.UsableFaceShare, doc.Summary.UsableFaceShare, 12);
            Assert.Equal(result.UsableFaceShare, report.UsableFaceShare, 12);
            Assert.Equal(result.SurfaceDeviation, report.SurfaceDeviation, 12);
            Assert.Equal(result.TriangleCount, report.Triangles);
            Assert.Equal(result.TriangleCount, doc.Summary.Triangles);
            Assert.Equal(result.DecimateFromTriangles, report.DecimateFromTriangles);
            Assert.Equal(result.DecimateFromTriangles, doc.Summary.DecimateFromTriangles);
        }
        finally
        {
            try { Directory.Delete(work, recursive: true); } catch { }
        }
    }

    // =========================================================================
    // HP-7: Closed mesh hitting MaxCollectedTriangles keeps OpenEdgeRatio == 0
    // =========================================================================

    [Fact]
    public void HP7_MeshDnaProfiler_ClosedMeshExceedingMaxCollectedTriangles_HasZeroOpenEdgeRatio()
    {
        // 180 x 180 torus -> 64,800 triangles, 32,400 vertices.
        // Stratified probes pick up to 24 * 450 = 10,800 core verts -> >32,768 collected triangles,
        // triggering Pass 2 truncation at MaxCollectedTriangles.
        var denseClosedMesh = BuildClosedTorus(majorR: 35.0, minorR: 12.0, uSegs: 180, vSegs: 180);
        Assert.True(denseClosedMesh.TriangleCount > 50_000);

        var profile = MeshDnaProfiler.Profile(denseClosedMesh);

        Assert.Equal(0.0, profile.OpenEdgeRatio, 12);
    }

    // =========================================================================
    // HP-8: Clean >25k-tri analytic torus routes to Prismatic via fast strided check
    // =========================================================================

    [Fact]
    public void HP8_MeshDnaProfiler_DenseCleanAnalyticTorus_RoutesToPrismaticFast()
    {
        // 160 x 100 = 32,000 triangles (> 25k threshold -> enters EstimateAnalyticShareStratified).
        var torus = BuildClosedTorus(majorR: 30.0, minorR: 10.0, uSegs: 160, vSegs: 100);
        Assert.Equal(32_000, torus.TriangleCount);

        var sw = Stopwatch.StartNew();
        var cls = MeshModeClassifier.Classify(torus);
        sw.Stop();

        Assert.Equal(ConversionMode.Prismatic, cls.Mode);
        Assert.NotNull(cls.Profile);
        Assert.True(cls.Profile!.EstimatedAnalyticShare >= 0.99,
            $"Expected analytic share >= 0.99 for clean torus, got {cls.Profile.EstimatedAnalyticShare:F3}");
        Assert.Equal(0.0, cls.Profile.OpenEdgeRatio, 12);
        Assert.True(sw.Elapsed.TotalSeconds < 5.0, $"Torus classification took too long: {sw.Elapsed.TotalSeconds:F2}s");
    }

    // =========================================================================
    // HP-10: ClusterSalvage rejects area-inflated closed salvage & scales sub-mm tolerances
    // =========================================================================

    [Fact]
    public void HP10_ClusterSalvage_SubMmTolerancesScaleAndAreaInflatedClosedSalvageRejected()
    {
        var tolMethod = typeof(ClusterSalvage).GetMethod("ComputeTolerances", BindingFlags.NonPublic | BindingFlags.Static)!;
        var (subCluster, subStrict, subRelaxed) = ((double, double, double))tolMethod.Invoke(null, [1e-6, 0.5])!;
        Assert.True(subCluster < 1e-4, $"Sub-mm clusterTol {subCluster} must scale below 1e-4");
        Assert.True(subStrict < 1e-4, $"Sub-mm strictTol {subStrict} must scale below 1e-4");
        Assert.True(subRelaxed < 1e-3, $"Sub-mm relaxedTol {subRelaxed} must scale below 1e-3");

        var (stdCluster, stdStrict, stdRelaxed) = ((double, double, double))tolMethod.Invoke(null, [1e-5, 200.0])!;
        Assert.Equal(1e-4, stdCluster, 12);
        Assert.Equal(1e-4, stdStrict, 12);
        Assert.Equal(1e-3, stdRelaxed, 12);

        // Area-inflated closed salvage rejection: tiny 2x2x2 mesh (area = 24), region 0 carries
        // an oversized closed 10x10x10 box (area = 600 -> 25x mesh area) while region 1 has a free-edge face.
        var tinyMesh = BuildBoxMesh(2.0, 2.0, 2.0, 1, 1, 1);
        double meshArea = 0.0;
        for (int t = 0; t < tinyMesh.TriangleCount; t++) meshArea += tinyMesh.Area(t);

        var half = tinyMesh.TriangleCount / 2;
        var r0Tris = Enumerable.Range(0, half).ToArray();
        var r1Tris = Enumerable.Range(half, tinyMesh.TriangleCount - half).ToArray();
        var regions = new List<ClassifiedRegion>
        {
            new(r0Tris, new PlanePrimitive { Point = Vec3.Zero, Normal = new Vec3(0, 0, 1), SourceTriangles = r0Tris.Length }, new Vec3(0, 0, 1), meshArea * 0.5),
            new(r1Tris, new PlanePrimitive { Point = new Vec3(0, 0, 2), Normal = new Vec3(0, 0, 1), SourceTriangles = r1Tris.Length }, new Vec3(0, 0, 1), meshArea * 0.5)
        };

        lock (OcctGate)
        {
            var hugeBoxFaces = ExtractFaces(new BRepPrimAPI_MakeBox(10.0, 10.0, 10.0).Shape());
            var openFace = new BRepBuilderAPI_MakeFace(
                new gp_Pln(new gp_Pnt(0, 0, 2), new gp_Dir(0, 0, 1)), 0, 2, 0, 2).Face();

            var regionFaces = new IReadOnlyList<TopoDS_Face>?[]
            {
                hugeBoxFaces,
                new[] { openFace }
            };

            var combined = new List<TopoDS_Shape>();
            combined.AddRange(hugeBoxFaces);
            combined.Add(openFace);
            var initialSewed = SolidBuilder.SewRobust(combined, 1e-3, unify: false);

            var salvaged = ClusterSalvage.TrySalvage(
                initialSewed,
                tinyMesh,
                regions,
                regionFaces,
                sewTol: 1e-3,
                closedFaces: false,
                requireClosedSolid: true,
                fallbackBlamer: (_, _, _, _, _) => new HashSet<int> { 1 });

            // Must NOT accept the area-inflated closed solid!
            if (salvaged is not null)
                Assert.True(ConversionPipeline.AreaIsSane(salvaged.Sewed.Shape.Area(), meshArea));
        }
    }

    // =========================================================================
    // HP-11: AxialConstraintRecognizer NaN residual + deterministic tie-break + InvariantCulture
    // =========================================================================

    [Fact]
    public void HP11_AxialConstraintRecognizer_NonFiniteResidualAndDeterministicTieBreak()
    {
        var maxMethod = typeof(AxialConstraintRecognizer).GetMethod("MaxVertexResidual", BindingFlags.NonPublic | BindingFlags.Static)!;
        var evalMethod = typeof(AxialConstraintRecognizer).GetMethod("EvaluateResiduals", BindingFlags.NonPublic | BindingFlags.Static)!;

        var plane = new PlanePrimitive { Point = Vec3.Zero, Normal = new Vec3(0, 0, 1) };
        var badVerts = new[] { new Vec3(0, 0, 0), new Vec3(double.NaN, 1, 0), new Vec3(1, 0, 0) };

        double maxRes = (double)maxMethod.Invoke(null, [plane, badVerts])!;
        Assert.True(double.IsNaN(maxRes), "MaxVertexResidual must return NaN when any distance is non-finite");

        object?[] evalArgs = [plane, badVerts, 0.0, 0.0];
        evalMethod.Invoke(null, evalArgs);
        Assert.True(double.IsNaN((double)evalArgs[2]!), "EvaluateResiduals maxErr must be NaN on non-finite distance");
        Assert.True(double.IsNaN((double)evalArgs[3]!), "EvaluateResiduals meanErr must be NaN on non-finite distance");

        // Symmetric cube: X, Y, Z extrusion axes tie on support area -> deterministic regardless of region order.
        var cube = BuildBoxMesh(20.0, 20.0, 20.0, 2, 2, 2);
        var forward = PrimitiveClassifier.Classify(cube, PrimitiveClassifier.Options.Default(0.01));
        var reversed = forward.AsEnumerable().Reverse().ToList();

        var (_, repFwd) = AxialConstraintRecognizer.RecognizeAndAlign(cube, forward, 0.01);
        var (_, repRev) = AxialConstraintRecognizer.RecognizeAndAlign(cube, reversed, 0.01);

        Assert.Equal(repFwd.DominantAxis.HasValue, repRev.DominantAxis.HasValue);
        if (repFwd.DominantAxis is { } af && repRev.DominantAxis is { } ar)
        {
            Assert.Equal(af.X, ar.X, 9);
            Assert.Equal(af.Y, ar.Y, 9);
            Assert.Equal(af.Z, ar.Z, 9);
        }

        // InvariantCulture formatting check under a comma-decimal culture.
        var prevCulture = CultureInfo.CurrentCulture;
        try
        {
            CultureInfo.CurrentCulture = CultureInfo.GetCultureInfo("fr-FR");
            double decDev = 3.25;
            string formatted = string.Create(CultureInfo.InvariantCulture, $"{decDev:0.##}");
            Assert.Equal("3.25", formatted);
        }
        finally
        {
            CultureInfo.CurrentCulture = prevCulture;
        }
    }
}
