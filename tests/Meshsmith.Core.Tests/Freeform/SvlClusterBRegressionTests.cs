using System.Globalization;
using System.Reflection;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using OCC.Core.BRepPrimAPI;
using OCC.Core.TopAbs;
using OCC.Core.TopExp;
using OCC.Core.TopTools;
using OCC.Core.TopoDS;
using Xunit;
using Xunit.Abstractions;

namespace Meshsmith.Core.Tests.Freeform;

public sealed class SvlClusterBRegressionTests(ITestOutputHelper output)
{
    private static (QuadMesh Cage, int[] QuadGroupIds) BuildTwoPhaseOpposingPlates(
        int nx,
        int ny,
        double width,
        double height,
        Func<double, double, double> zOuter,
        Func<double, double, double> zInner)
    {
        int cols = nx + 1;
        int vertsPerPlate = (nx + 1) * (ny + 1);
        var verts = new Vec3[vertsPerPlate * 2];

        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            double x = ((double)i / nx - 0.5) * width;
            double y = ((double)j / ny - 0.5) * height;
            verts[j * cols + i] = new Vec3(x, y, zOuter(x, y));
            verts[vertsPerPlate + j * cols + i] = new Vec3(x, y, zInner(x, y));
        }

        int quadsPerPlate = nx * ny;
        var quads = new int[quadsPerPlate * 2][];
        var groups = new int[quadsPerPlate * 2];

        int qi = 0;
        // Group 0: outer wall (+Z outward normal)
        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            int a = j * cols + i;
            quads[qi] = [a, a + 1, a + cols + 1, a + cols];
            groups[qi] = 0;
            qi++;
        }

        // Group 1: inner wall (-Z outward normal, reversed winding)
        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            int a = vertsPerPlate + j * cols + i;
            quads[qi] = [a, a + cols, a + cols + 1, a + 1];
            groups[qi] = 1;
            qi++;
        }

        return (new QuadMesh(verts, quads), groups);
    }

    private static MeshData MakePlateScan(
        int nx,
        int ny,
        double width,
        double height,
        Func<double, double, double> zFunc,
        bool flipWinding = false)
    {
        int cols = nx + 1;
        var verts = new Vec3[(nx + 1) * (ny + 1)];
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
            if (!flipWinding)
            {
                idx[k++] = a; idx[k++] = b; idx[k++] = c;
                idx[k++] = a; idx[k++] = c; idx[k++] = d;
            }
            else
            {
                idx[k++] = a; idx[k++] = c; idx[k++] = b;
                idx[k++] = a; idx[k++] = d; idx[k++] = c;
            }
        }
        return new MeshData { Vertices = verts, Indices = idx };
    }

    private static int FindSpan(int nPoles, int p, double u, double[] flat)
    {
        int n = nPoles - 1;
        if (u >= flat[n + 1]) return n;
        if (u <= flat[p]) return p;
        int lo = p, hi = n + 1, mid = (lo + hi) >> 1;
        while (u < flat[mid] || u >= flat[mid + 1])
        {
            if (u < flat[mid]) hi = mid;
            else lo = mid;
            mid = (lo + hi) >> 1;
        }
        return mid;
    }

    private static double[] BasisFuns(int span, double u, int p, double[] flat)
    {
        var n = new double[p + 1];
        var left = new double[p + 1];
        var right = new double[p + 1];
        n[0] = 1.0;
        for (int j = 1; j <= p; j++)
        {
            left[j] = u - flat[span + 1 - j];
            right[j] = flat[span + j] - u;
            double saved = 0.0;
            for (int r = 0; r < j; r++)
            {
                double temp = n[r] / (right[r + 1] + left[j - r]);
                n[r] = saved + right[r + 1] * temp;
                saved = left[j - r] * temp;
            }
            n[j] = saved;
        }
        return n;
    }

    private static Vec3 EvalBicubicGrid(FairPatchGrid grid, double u, double v)
    {
        int nu = grid.Poles.GetLength(0);
        int nv = grid.Poles.GetLength(1);
        int spU = FindSpan(nu, 3, u, grid.FlatU);
        int spV = FindSpan(nv, 3, v, grid.FlatV);
        var bU = BasisFuns(spU, u, 3, grid.FlatU);
        var bV = BasisFuns(spV, v, 3, grid.FlatV);

        var pt = Vec3.Zero;
        for (int a = 0; a <= 3; a++)
        {
            double wa = bU[a];
            int r = spU - 3 + a;
            for (int b = 0; b <= 3; b++)
                pt += grid.Poles[r, spV - 3 + b] * (wa * bV[b]);
        }
        return pt;
    }

    private static double MeasureMinVerticalWallClearance(FairPatchGridSet gridSet, int samplesPerAxis = 24)
    {
        var outerPts = new List<Vec3>();
        var innerPts = new List<Vec3>();

        for (int i = 0; i < gridSet.Grids.Length; i++)
        {
            var g = gridSet.Grids[i];
            int grp = gridSet.QuadGroupIds![g.Patch.Cells[0, 0].Quad];
            var targetList = grp == 0 ? outerPts : grp == 1 ? innerPts : null;
            if (targetList is null) continue;

            for (int iu = 0; iu <= samplesPerAxis; iu++)
            {
                double u = (double)g.Patch.M * iu / samplesPerAxis;
                for (int iv = 0; iv <= samplesPerAxis; iv++)
                {
                    double v = (double)g.Patch.N * iv / samplesPerAxis;
                    targetList.Add(EvalBicubicGrid(g, u, v));
                }
            }
        }

        double minClear = double.MaxValue;
        foreach (var po in outerPts)
        {
            double bestDist = double.MaxValue;
            double bestSigned = double.MaxValue;
            foreach (var pi in innerPts)
            {
                double dxy2 = (po.X - pi.X) * (po.X - pi.X) + (po.Y - pi.Y) * (po.Y - pi.Y);
                if (dxy2 < bestDist)
                {
                    bestDist = dxy2;
                    bestSigned = po.Z - pi.Z;
                }
            }
            if (bestSigned < minClear)
                minClear = bestSigned;
        }
        return minClear;
    }

    [Fact]
    public void CA1_AdaptiveRefiner_TwoPhaseWalls_SequentialSubPhasesPreserveClearance()
    {
        // Two opposing 60x60 mm walls initially 1.00 mm apart (outer z=+0.50, inner z=-0.50).
        // Both targets pull inward toward z=0 by 0.45 mm each:
        // - Against stale opposing walls, BOTH moves have 0.55 mm clearance and would both commit,
        //   collapsing final wall clearance to ~0.10 mm (< 0.45 mm).
        // - With sequential two-phase sub-phases (outer commits -> rebuild outerIdx -> inner checks),
        //   inner sees the updated outer wall and preserves clearance!
        var (cage, quadGroups) = BuildTwoPhaseOpposingPlates(
            nx: 4, ny: 4, width: 60.0, height: 60.0,
            zOuter: (_, _) => 0.50,
            zInner: (_, _) => -0.50);

        static double Bump(double x, double y) =>
            0.45 * Math.Exp(-(x * x + y * y) / (2.0 * 7.0 * 7.0));

        var outerScan = MakePlateScan(48, 48, 60.0, 60.0, (x, y) => 0.50 - Bump(x, y), flipWinding: false);
        var innerScan = MakePlateScan(48, 48, 60.0, 60.0, (x, y) => -0.50 + Bump(x, y), flipWinding: true);
        var outerIdx = new SpatialSurfaceIndex(outerScan, maxDimCells: 32);
        var innerIdx = new SpatialSurfaceIndex(innerScan, maxDimCells: 32);

        var eval = new CatmullClarkBezierEvaluator(cage);
        var patches = MotorcyclePatchPacker.Pack(cage, eval, maxSpan: 4);
        Assert.Equal(2, patches.Count);

        // Build unrefitted two-phase gridSet so both opposing patches start at z=+0.50 and z=-0.50
        var gridSet = FairNurbsSurfaceFitter.BuildFairPatchGrids(
            cage, eval, patches,
            refitTargetSelector: null,
            minOppositeWallClearanceMm: 0.50,
            quadGroupIds: quadGroups,
            enableG2Fairing: false);

        Assert.True(gridSet.TwoPhaseWalls);

        var result = AdaptivePatchRefiner.RefineOutlierPatches(
            gridSet,
            targetSelector: p => quadGroups[p.Cells[0, 0].Quad] == 0 ? outerIdx : innerIdx,
            targetToleranceMm: 0.05,
            maxPasses: 1,
            maxRefitShiftMm: 2.0,
            fairnessWeight: 0.001,
            minOppositeWallClearanceMm: 0.50,
            maxOutlierFraction: 1.0,
            maxOutliersPerPass: 10);

        double minClearMm = MeasureMinVerticalWallClearance(gridSet, samplesPerAxis: 20);
        output.WriteLine(string.Format(
            CultureInfo.InvariantCulture,
            "CA-1 TwoPhase Adaptive: outliers={0}, refined={1}, reverted={2}, minClear={3:F3} mm",
            result.OutlierPatchesDetected, result.PatchesRefined, result.PatchesReverted, minClearMm));

        Assert.Equal(2, result.OutlierPatchesDetected);
        Assert.True(result.PatchesRefined >= 1, "Expected outer outlier patch to refine");
        // Without sequential outer->rebuild->inner, both patches move by ~0.45mm leaving ~0.10mm clearance.
        // With sequential sub-phases, inner sees updated outer and respects the 0.45 mm clearance envelope.
        Assert.True(minClearMm >= 0.40,
            string.Format(CultureInfo.InvariantCulture,
                "Expected sequential two-phase refinement to keep >= 0.40 mm clearance, got {0:F3} mm", minClearMm));
    }

    [Fact]
    public void CA2_CoupleCrossSeamG2_TwoPhaseWalls_MultiPassPreservesBaselineClearance()
    {
        // Two opposing uniform-thickness (0.70 mm) multi-patch walls (2x1 macro-patches per wall
        // across a G1-smooth seam at x = 0). For x < 0 both walls curve downward (-Z); for x >= 0
        // both walls are flat. Across the seam, G2 harmonization pulls the outer flat patch downward
        // toward inner AND pulls the inner curved patch upward toward outer.
        // Snapshotting pre-G2 baseline poles once + rebuilding outerIdx/innerIdx between groups & passes
        // must prevent multi-pass clearance ratcheting and wall collapse.
        static double Profile(double x) => x < 0.0 ? -0.006 * x * x : 0.0;

        var (cage, quadGroups) = BuildTwoPhaseOpposingPlates(
            nx: 8, ny: 4, width: 80.0, height: 40.0,
            zOuter: (x, _) => 0.35 + Profile(x),
            zInner: (x, _) => -0.35 + Profile(x));

        var eval = new CatmullClarkBezierEvaluator(cage);
        var patches = MotorcyclePatchPacker.Pack(cage, eval, maxSpan: 4);
        Assert.True(patches.Count >= 4, $"Expected >= 4 patches across two walls, got {patches.Count}");

        var gridSet = FairNurbsSurfaceFitter.BuildFairPatchGrids(
            cage, eval, patches,
            refitTargetSelector: null,
            minOppositeWallClearanceMm: 0.60,
            quadGroupIds: quadGroups,
            enableG2Fairing: false);

        double initialMinClear = MeasureMinVerticalWallClearance(gridSet, samplesPerAxis: 16);

        // Invoke CoupleCrossSeamG2 directly with 6 aggressive passes so any multi-pass ratcheting
        // or stale-index opposing movement would immediately collapse clearance.
        var coupleMethod = typeof(FairNurbsSurfaceFitter).GetMethod(
            "CoupleCrossSeamG2",
            BindingFlags.Static | BindingFlags.NonPublic);
        Assert.NotNull(coupleMethod);

        var buildIdxMethod = typeof(FairNurbsSurfaceFitter).GetMethod(
            "BuildSampledPoleGridIndexGeneral",
            BindingFlags.Static | BindingFlags.NonPublic);
        Assert.NotNull(buildIdxMethod);

        int PatchGroup(PackedPatch p) => quadGroups[p.Cells[0, 0].Quad];
        var initOuterIdx = (SpatialSurfaceIndex?)buildIdxMethod!.Invoke(null, [gridSet.Grids, (Func<PackedPatch, bool>)(p => PatchGroup(p) == 0)]);
        var initInnerIdx = (SpatialSurfaceIndex?)buildIdxMethod!.Invoke(null, [gridSet.Grids, (Func<PackedPatch, bool>)(p => PatchGroup(p) == 1)]);

        Func<int, SpatialSurfaceIndex?> oppSelector = i => PatchGroup(gridSet.Patches[i]) switch
        {
            0 => initInnerIdx,
            1 => initOuterIdx,
            _ => null
        };

        coupleMethod!.Invoke(null, [
            gridSet.QuadMesh,
            gridSet.Patches,
            gridSet.Grids,
            gridSet.CreaseEdges,
            gridSet.QuadGroupIds,
            null, // refitTargetSelector
            oppSelector,
            0.55, // g2OppositeMinClearMm
            gridSet.ScaleFactor,
            6,    // passes
            0.65, // relax
            0.35, // maxShiftMm
            CancellationToken.None,
            null  // rimIndex
        ]);

        double afterMinClear = MeasureMinVerticalWallClearance(gridSet, samplesPerAxis: 16);
        output.WriteLine(string.Format(
            CultureInfo.InvariantCulture,
            "CA-2 Multi-pass TwoPhase G2: initialMinClear={0:F3} mm -> after6Passes={1:F3} mm",
            initialMinClear, afterMinClear));

        Assert.True(initialMinClear > 0.50);
        // Baseline 0.80x floor + sequential index refresh keeps clearance strictly protected
        Assert.True(afterMinClear >= initialMinClear * 0.72,
            string.Format(CultureInfo.InvariantCulture,
                "Expected multi-pass two-phase G2 to preserve baseline clearance (>= {0:F3} mm), got {1:F3} mm",
                initialMinClear * 0.72, afterMinClear));
    }

    [Fact]
    public void CA3_FreeformQualityAuditor_SingleVertexTorus_ComputesRealDiagonal()
    {
        var occtGate = typeof(NativeLoader).GetField("OcctGate", BindingFlags.Static | BindingFlags.NonPublic)?.GetValue(null)
            ?? new object();

        TopoDS_Shape torus;
        int vertexCount;
        lock (occtGate)
        {
            var maker = new BRepPrimAPI_MakeTorus(100.0, 20.0);
            torus = maker.Shape();
            var vertMap = new TopTools_IndexedMapOfShape();
            TopExp.MapShapes(torus, TopAbs_ShapeEnum.TopAbs_VERTEX, vertMap);
            vertexCount = vertMap.Extent();
            GC.KeepAlive(vertMap);
            GC.KeepAlive(maker);
        }

        // Confirm OCCT torus really has only 1 topological vertex (which previously collapsed diagonal to 1.0)
        Assert.Equal(1, vertexCount);

        var computeDiagMethod = typeof(FreeformQualityAuditor).GetMethod(
            "ComputeShapeDiagonal",
            BindingFlags.Static | BindingFlags.NonPublic);
        Assert.NotNull(computeDiagMethod);

        double diag = (double)computeDiagMethod!.Invoke(null, [torus])!;
        var report = FreeformQualityAuditor.Audit(torus);

        output.WriteLine(string.Format(
            CultureInfo.InvariantCulture,
            "CA-3 Single-vertex Torus (R=100, r=20): vertices={0}, diag={1:F2} mm, faces={2}",
            vertexCount, diag, report.TotalFaces));

        // BBox is [-120, 120] x [-120, 120] x [-20, 20] -> true diagonal ~341.76 mm (> 200 mm, not 1.0!)
        Assert.True(diag > 200.0 && diag < 400.0,
            string.Format(CultureInfo.InvariantCulture, "Expected torus diagonal > 200 mm, got {0:F3}", diag));
        Assert.Equal(1, report.TotalFaces);
    }

    [Fact]
    public void CA4_GenusAwareQuadBudget_ZeroValidFaces_ReturnsGenusZeroAndBaseBudget()
    {
        const int baseQuads = 1200;

        var degenerateMesh = new MeshData
        {
            Vertices = [new Vec3(0, 0, 0), new Vec3(10, 0, 0), new Vec3(0, 10, 0)],
            Indices = [0, 0, 1, 1, 1, 2, 2, 2, 2]
        };
        var nanMesh = new MeshData
        {
            Vertices = [new Vec3(double.NaN, 0, 0), new Vec3(10, 0, 0), new Vec3(0, 10, 0)],
            Indices = [0, 1, 2]
        };
        var oobMesh = new MeshData
        {
            Vertices = [new Vec3(0, 0, 0), new Vec3(10, 0, 0), new Vec3(0, 10, 0)],
            Indices = [99, 100, 101, -1, 0, 1]
        };
        var mixedInvalidMesh = new MeshData
        {
            Vertices = [new Vec3(0, 0, 0), new Vec3(double.PositiveInfinity, 1, 0), new Vec3(10, 0, 0)],
            Indices = [0, 0, 2, 0, 1, 2, 0, 2, 50]
        };

        foreach (var (label, mesh) in new[]
        {
            ("degenerate", degenerateMesh),
            ("nan", nanMesh),
            ("oob", oobMesh),
            ("mixed", mixedInvalidMesh)
        })
        {
            var res = GenusAwareQuadBudget.Compute(mesh, boundaryLoopCount: 0, featureRidgeLengthMm: 0.0, baseTargetQuads: baseQuads);
            output.WriteLine(string.Format(CultureInfo.InvariantCulture, "CA-4 ({0}): {1}", label, res.Summary));
            Assert.Equal(0, res.EstimatedGenus);
            Assert.Equal(baseQuads, res.RecommendedTargetQuads);
            Assert.Equal(0.0, res.FeatureRidgeLengthRatio);
            Assert.Equal(0.0, res.CurvatureComplexity);
        }
    }

    private static MeshData BuildAsymmetricTiltedWedge(double angleRad)
    {
        // Asymmetric tapered frustum in XY resting on Z=0 with strongly sloped (~45 deg) side walls
        // (|Dot(sideNormal, Z)| > 0.5 > SecondaryOrthoMaxAbsDot = 0.35) so Datum321 uses
        // ComputeProjectedPrincipalAxis + DisambiguateAxisSign for the secondary +X axis.
        double ca = Math.Cos(angleRad), sa = Math.Sin(angleRad);
        Vec3 Rot(double u, double v, double z) => new(ca * u - sa * v, sa * u + ca * v, z);

        // Bottom (Z=0): u in [-40, +20], width 18 at tail (u=-40) and 38 at nose (u=+20) -> strong skew
        // Top (Z=6): inset by >= 7 mm on every side -> all 4 side walls sloped > 45 deg from vertical
        var verts = new[]
        {
            // Bottom (Z = 0)
            Rot(-40, -9, 0),   // 0
            Rot( 20, -19, 0),  // 1
            Rot( 20,  19, 0),  // 2
            Rot(-40,  9, 0),   // 3
            // Top (Z = 6)
            Rot(-31, -2, 6),   // 4
            Rot( 11, -10, 6),  // 5
            Rot( 11,  10, 6),  // 6
            Rot(-31,  2, 6),   // 7
        };

        var idx = new[]
        {
            // Bottom (-Z)
            0, 2, 1,  0, 3, 2,
            // Top (+Z)
            4, 5, 6,  4, 6, 7,
            // 4 tilted sides
            0, 1, 5,  0, 5, 4,
            1, 2, 6,  1, 6, 5,
            2, 3, 7,  2, 7, 6,
            3, 0, 4,  3, 4, 7
        };

        return new MeshData { Vertices = verts, Indices = idx };
    }

    [Fact]
    public void CA5_DatumAligner_UnrepairedMeshWithNaNOrOob_ComputesFinitePrincipalAxisAndSkewSign()
    {
        var cleanMesh = BuildAsymmetricTiltedWedge(angleRad: 0.45);

        // Append 1 NaN vertex and 1 triangle referencing it
        var nanVerts = new Vec3[cleanMesh.Vertices.Length + 1];
        Array.Copy(cleanMesh.Vertices, nanVerts, cleanMesh.Vertices.Length);
        nanVerts[^1] = new Vec3(double.NaN, 0.0, 0.0);
        var nanIdx = new int[cleanMesh.Indices.Length + 3];
        Array.Copy(cleanMesh.Indices, nanIdx, cleanMesh.Indices.Length);
        nanIdx[^3] = 0; nanIdx[^2] = 1; nanIdx[^1] = nanVerts.Length - 1;
        var nanMesh = new MeshData { Vertices = nanVerts, Indices = nanIdx };

        // Append 1 OOB triangle index
        var oobIdx = new int[cleanMesh.Indices.Length + 3];
        Array.Copy(cleanMesh.Indices, oobIdx, cleanMesh.Indices.Length);
        oobIdx[^3] = 0; oobIdx[^2] = 1; oobIdx[^1] = 9999;
        var oobMesh = new MeshData { Vertices = (Vec3[])cleanMesh.Vertices.Clone(), Indices = oobIdx };

        // 1) Datum321 with custom normal override [0, 0, 1] -> directly exercises ComputeProjectedPrincipalAxis + DisambiguateAxisSign
        var (_, cleanOverride) = DatumAligner.Align(cleanMesh, AlignmentMode.Datum321, datumNormalOverride: [0.0, 0.0, 1.0]);
        Assert.Contains("projected XY principal axis", cleanOverride.Description, StringComparison.OrdinalIgnoreCase);
        var (_, nanOverride) = DatumAligner.Align(nanMesh, AlignmentMode.Datum321, datumNormalOverride: [0.0, 0.0, 1.0]);
        var (_, oobOverride) = DatumAligner.Align(oobMesh, AlignmentMode.Datum321, datumNormalOverride: [0.0, 0.0, 1.0]);

        foreach (var (label, res) in new[] { ("NaN-override", nanOverride), ("OOB-override", oobOverride) })
        {
            Assert.Equal(AlignmentMode.Datum321, res.AppliedMode);
            Assert.All(res.Matrix4x4, v => Assert.True(double.IsFinite(v), $"{label} produced non-finite matrix entry"));
            var cleanX = new Vec3(cleanOverride.Matrix4x4[0], cleanOverride.Matrix4x4[1], cleanOverride.Matrix4x4[2]);
            var dirtyX = new Vec3(res.Matrix4x4[0], res.Matrix4x4[1], res.Matrix4x4[2]);
            double dot = Vec3.Dot(cleanX, dirtyX);
            output.WriteLine(string.Format(CultureInfo.InvariantCulture, "CA-5 {0}: dot(cleanX, dirtyX)={1:F6}", label, dot));
            Assert.True(dot > 0.9999,
                string.Format(CultureInfo.InvariantCulture, "{0}: expected identical finite XY principal axis & skew sign (dot={1:F6})", label, dot));
        }

        // 2) Full Datum321 without override -> exercises ComputeTotalArea + RegionAreaCentroid + DisambiguateAxisSign
        var (_, cleanDatum) = DatumAligner.Align(cleanMesh, AlignmentMode.Datum321);
        var (_, nanDatum) = DatumAligner.Align(nanMesh, AlignmentMode.Datum321);
        Assert.Equal(cleanDatum.AppliedMode, nanDatum.AppliedMode);
        Assert.All(nanDatum.Matrix4x4, v => Assert.True(double.IsFinite(v)));

        // 3) PCA -> exercises ComputeAreaWeightedCentroidAndCovariance + DisambiguateAxisSign
        var (_, cleanPca) = DatumAligner.Align(cleanMesh, AlignmentMode.Pca);
        var (_, nanPca) = DatumAligner.Align(nanMesh, AlignmentMode.Pca);
        var (_, oobPca) = DatumAligner.Align(oobMesh, AlignmentMode.Pca);
        foreach (var (label, res) in new[] { ("NaN-pca", nanPca), ("OOB-pca", oobPca) })
        {
            Assert.Equal(AlignmentMode.Pca, res.AppliedMode);
            Assert.All(res.Matrix4x4, v => Assert.True(double.IsFinite(v)));
            var cleanX = new Vec3(cleanPca.Matrix4x4[0], cleanPca.Matrix4x4[1], cleanPca.Matrix4x4[2]);
            var dirtyX = new Vec3(res.Matrix4x4[0], res.Matrix4x4[1], res.Matrix4x4[2]);
            Assert.True(Vec3.Dot(cleanX, dirtyX) > 0.9999, $"{label}: PCA major axis & skew sign must match clean mesh");
        }
    }
}
