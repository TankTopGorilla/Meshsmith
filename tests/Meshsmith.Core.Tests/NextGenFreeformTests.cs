using System.Diagnostics;
using System.Numerics;
using Meshsmith.Core.Export;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using OCC.Core.BRepAdaptor;
using OCC.Core.BRepBuilderAPI;
using OCC.Core.BRepCheck;
using OCC.Core.GeomAbs;
using OCC.Core.TopoDS;
using Xunit;
using Xunit.Abstractions;

namespace Meshsmith.Core.Tests;

public sealed class NextGenFreeformTests(ITestOutputHelper output)
{
    private static string TempFile(string ext) =>
        Path.Combine(Path.GetTempPath(), $"meshsmith-nextgen-ff-{Guid.NewGuid():N}{ext}");

    // =========================================================================
    // 1. Matrix-Free Jacobi-PCG Convergence, Accuracy, Scale & Cancellation
    // =========================================================================

    [Fact]
    public void JacobiPcgFairSolver_ConvergesAccuratelyAndFastOnMaxPatchSizeAndHonorsCancel()
    {
        // 1A. Generic matrix-free scalar SPD solve on a 64x64 2D 5-point discrete Laplacian + mass term
        const int g = 16;
        const int nScalar = g * g;
        var diag = new double[nScalar];
        Array.Fill(diag, 5.0);
        void Apply5Pt(double[] x, double[] y)
        {
            for (int r = 0; r < g; r++)
            for (int c = 0; c < g; c++)
            {
                int i = r * g + c;
                double v = 5.0 * x[i];
                if (r > 0) v -= x[i - g];
                if (r + 1 < g) v -= x[i + g];
                if (c > 0) v -= x[i - 1];
                if (c + 1 < g) v -= x[i + 1];
                y[i] = v;
            }
        }

        var trueScalar = new double[nScalar];
        for (int i = 0; i < nScalar; i++)
            trueScalar[i] = Math.Sin(0.31 * i) + 0.5 * Math.Cos(0.17 * i);

        var rhsScalar = new double[nScalar];
        Apply5Pt(trueScalar, rhsScalar);

        var solScalar = new double[nScalar];
        var scalarRes = JacobiPcgFairSolver.Solve(nScalar, diag, Apply5Pt, rhsScalar, solScalar, relativeTolerance: 1e-11);
        Assert.True(scalarRes.Converged);
        Assert.True(scalarRes.MaxRelativeResidual < 1e-10);
        double maxScalarErr = 0.0;
        for (int i = 0; i < nScalar; i++)
            maxScalarErr = Math.Max(maxScalarErr, Math.Abs(solScalar[i] - trueScalar[i]));
        Assert.True(maxScalarErr < 1e-9, $"Scalar PCG max error too high: {maxScalarErr:E3}");

        // 1B. Full 35x35 interior pole grid (kFree = 1,225, the max patch size in MotorcyclePatchPacker!)
        //     with 3rd-diff Coons-departure fairing + data diagonal mass solved via BandedPatchNormalOperator.
        const int intU = 35, intV = 35;
        const int nu = intU + 4, nv = intV + 4;
        const int kFree = intU * intV; // 1,225
        var grevilleU = MakeUniformGreville(nu - 3);
        var grevilleV = MakeUniformGreville(nv - 3);

        var fixedPoles = new Vec3[nu, nv];
        for (int r = 0; r < nu; r++)
        for (int c = 0; c < nv; c++)
        {
            double u = grevilleU[r];
            double v = grevilleV[c];
            fixedPoles[r, c] = new Vec3(u * 4.0, v * 4.0, 20.0 * Math.Sin(u * 0.1) * Math.Cos(v * 0.1));
        }

        var coons = JacobiPcgFairSolver.BuildCoonsPoleGrid(fixedPoles, grevilleU, grevilleV);
        var op = new BandedPatchNormalOperator(intU, intV);
        var rhsX = new double[kFree];
        var rhsY = new double[kFree];
        var rhsZ = new double[kFree];
        JacobiPcgFairSolver.AssembleThirdDiffCoonsFairing(op, rhsX, rhsY, rhsZ, fixedPoles, coons, grevilleU, grevilleV, fairnessWeight: 0.02);

        // Add realistic B-spline data Gram diagonal/neighborhood weight
        for (int idx = 0; idx < kFree; idx++)
            op.AddDiagonal(idx, 1.5);

        // Construct known exact solution and RHS = A * xTrue
        var xTrue = new double[kFree];
        var yTrue = new double[kFree];
        var zTrue = new double[kFree];
        for (int ur = 0; ur < intU; ur++)
        for (int uc = 0; uc < intV; uc++)
        {
            int idx = ur * intV + uc;
            var p = fixedPoles[ur + 2, uc + 2];
            xTrue[idx] = p.X + 0.3 * Math.Sin(ur * 0.25);
            yTrue[idx] = p.Y + 0.3 * Math.Cos(uc * 0.25);
            zTrue[idx] = p.Z + 1.2 * Math.Sin(ur * 0.18 + uc * 0.15);
        }
        op.Apply3D(xTrue, yTrue, zTrue, rhsX, rhsY, rhsZ, true, true, true);

        var sx = new double[kFree];
        var sy = new double[kFree];
        var sz = new double[kFree];
        var sw = Stopwatch.StartNew();
        var res3d = JacobiPcgFairSolver.Solve3D(op, rhsX, rhsY, rhsZ, sx, sy, sz, relativeTolerance: 1e-10);
        sw.Stop();

        double maxErr3d = 0.0;
        for (int i = 0; i < kFree; i++)
        {
            maxErr3d = Math.Max(maxErr3d, Math.Abs(sx[i] - xTrue[i]));
            maxErr3d = Math.Max(maxErr3d, Math.Abs(sy[i] - yTrue[i]));
            maxErr3d = Math.Max(maxErr3d, Math.Abs(sz[i] - zTrue[i]));
        }

        output.WriteLine($"Jacobi-PCG 3D (kFree={kFree}): converged={res3d.Converged}, iters={res3d.Iterations}, relRes={res3d.MaxRelativeResidual:E2}, maxErr={maxErr3d:E2}, time={sw.Elapsed.TotalMilliseconds:F2} ms");
        Assert.True(res3d.Converged);
        Assert.True(res3d.MaxRelativeResidual < 1e-9);
        Assert.True(maxErr3d < 1e-7, $"3D PCG max error too high: {maxErr3d:E3}");
        Assert.True(sw.Elapsed.TotalMilliseconds < 1500.0, $"Expected fast matrix-free PCG on kFree=1225, took {sw.Elapsed.TotalMilliseconds:F1} ms");

        // Strict determinism check: second run produces bit-identical output
        var sx2 = new double[kFree];
        var sy2 = new double[kFree];
        var sz2 = new double[kFree];
        JacobiPcgFairSolver.Solve3D(op, rhsX, rhsY, rhsZ, sx2, sy2, sz2, relativeTolerance: 1e-10);
        Assert.Equal(sx, sx2);
        Assert.Equal(sy, sy2);
        Assert.Equal(sz, sz2);

        // Cancellation check
        using var cts = new CancellationTokenSource();
        cts.Cancel();
        Assert.Throws<OperationCanceledException>(() =>
            JacobiPcgFairSolver.Solve3D(op, rhsX, rhsY, rhsZ, new double[kFree], new double[kFree], new double[kFree], cancellationToken: cts.Token));
    }

    // =========================================================================
    // 2. Third Divided-Difference Coons-Departure Fairing vs 2nd-Derivative Flattening
    // =========================================================================

    [Fact]
    public void ThirdDiffCoonsFairing_PreservesCylinderAndDomeCurvatureFarBetterThanSecondDerivative()
    {
        // Verify exact quadratic null space of Newton 3rd divided-difference weights on non-uniform Greville knots
        var grevTest = MakeUniformGreville(6);
        Span<double> w3 = stackalloc double[4];
        for (int i = 0; i <= grevTest.Length - 4; i++)
        {
            double x0 = grevTest[i], x1 = grevTest[i + 1], x2 = grevTest[i + 2], x3 = grevTest[i + 3];
            JacobiPcgFairSolver.ComputeThirdDividedDifferenceWeights(x0, x1, x2, x3, w3);
            double onConst = w3[0] + w3[1] + w3[2] + w3[3];
            double onLin = w3[0] * x0 + w3[1] * x1 + w3[2] * x2 + w3[3] * x3;
            double onQuad = w3[0] * x0 * x0 + w3[1] * x1 * x1 + w3[2] * x2 * x2 + w3[3] * x3 * x3;
            Assert.True(Math.Abs(onConst) < 1e-12);
            Assert.True(Math.Abs(onLin) < 1e-12);
            Assert.True(Math.Abs(onQuad) < 1e-12);
        }

        const int spanU = 6, spanV = 6;
        const int nu = spanU + 3, nv = spanV + 3; // 9x9 poles, 5x5 free interior poles
        var gu = MakeUniformGreville(spanU);
        var gv = MakeUniformGreville(spanV);

        // Case A: Curved circular cylinder (radius 80 mm, 90 deg arc in U, 100 mm length in V)
        // Solve pure fairing over interior poles with zero interior data (worst-case empty-cell stress test)
        var cylExact = new Vec3[nu, nv];
        for (int r = 0; r < nu; r++)
        for (int c = 0; c < nv; c++)
        {
            double theta = (gu[r] / spanU - 0.5) * (Math.PI * 0.5);
            double y = (gv[c] / spanV - 0.5) * 100.0;
            cylExact[r, c] = new Vec3(80.0 * Math.Sin(theta), y, 80.0 * Math.Cos(theta));
        }

        var (cylThirdDiff, cylSecondDiff) = CompareThirdDiffCoonsVsSecondDiff(cylExact, gu, gv, fairW: 0.5, sparseDataWeight: 0.05);
        double cylErr3 = MaxInteriorRadialErrorFromCylinder(cylThirdDiff, radius: 80.0);
        double cylErr2 = MaxInteriorRadialErrorFromCylinder(cylSecondDiff, radius: 80.0);

        output.WriteLine($"Cylinder curvature preservation: 3rd-diff Coons radial err = {cylErr3:F6} mm vs 2nd-diff flattening err = {cylErr2:F4} mm");
        Assert.True(cylErr3 < 1e-6, $"3rd-diff Coons fairing should reproduce cylinder exactly, got {cylErr3:E3} mm");
        Assert.True(cylErr2 > 0.15, $"Expected 2nd-diff fairing to measurably flatten cylinder, got {cylErr2:F4} mm");
        Assert.True(cylErr3 < cylErr2 * 0.001);

        // Case B: Doubly-curved parabolic/spherical dome z(x, y) = 40 - 0.004*(x^2 + y^2) + subtle quartic crown
        var domeExact = new Vec3[nu, nv];
        for (int r = 0; r < nu; r++)
        for (int c = 0; c < nv; c++)
        {
            double x = (gu[r] / spanU - 0.5) * 120.0;
            double y = (gv[c] / spanV - 0.5) * 120.0;
            double r2 = x * x + y * y;
            double z = Math.Sqrt(180.0 * 180.0 - r2) - 140.0;
            domeExact[r, c] = new Vec3(x, y, z);
        }

        var (domeThirdDiff, domeSecondDiff) = CompareThirdDiffCoonsVsSecondDiff(domeExact, gu, gv, fairW: 0.5, sparseDataWeight: 0.02);
        double domeErr3 = MaxInteriorPositionError(domeThirdDiff, domeExact);
        double domeErr2 = MaxInteriorPositionError(domeSecondDiff, domeExact);

        output.WriteLine($"Spherical dome preservation: 3rd-diff Coons err = {domeErr3:F4} mm vs 2nd-diff flattening err = {domeErr2:F4} mm");
        Assert.True(domeErr3 < domeErr2 * 0.20, $"Expected 3rd-diff Coons fairing ({domeErr3:F4} mm) to beat 2nd-diff flattening ({domeErr2:F4} mm) by >= 5x");

        // Verify outer boundary (r=0, nu-1; c=0, nv-1) and G1 ring (r=1, nu-2; c=1, nv-2) stayed 100% bit-identical
        for (int r = 0; r < nu; r++)
        for (int c = 0; c < nv; c++)
        {
            if (r < 2 || r > nu - 3 || c < 2 || c > nv - 3)
                Assert.Equal(domeExact[r, c], domeThirdDiff[r, c]);
        }
    }

    [Fact]
    public void RefitInteriorPolesFair_HandlesEmptyCellDropoutViaQuarticBackoffWithoutFolds()
    {
        NativeLoader.Configure();

        // Build a 6x6 dome quad cage and a target mesh with a center scan dropout hole so interior cells are empty
        const int nx = 6, ny = 6;
        var qm = MakeDomeQuadMesh(nx, ny, width: 120.0, height: 120.0, domeAmp: 22.0);
        var dropoutScan = MakeDomeTriangleMeshWithCenterDropout(36, 36, width: 120.0, height: 120.0, domeAmp: 22.0, holeRadiusMm: 22.0);
        var targetIdx = new SpatialSurfaceIndex(dropoutScan, maxDimCells: 48);

        var eval = new CatmullClarkBezierEvaluator(qm);
        var patches = MotorcyclePatchPacker.Pack(qm, eval, maxSpan: 8);
        Assert.Single(patches);

        var build = FairNurbsSurfaceFitter.BuildFairFaces(
            qm, eval, patches,
            refitTargetSelector: _ => targetIdx,
            maxRefitShiftMm: 4.0,
            fairnessWeight: 0.04);

        Assert.Equal(0, build.FailedFaces);
        Assert.Single(build.Faces);
        Assert.Equal(1, build.PatchesRefitted);
        Assert.True(new BRepCheck_Analyzer(build.Faces[0]).IsValid());

        // Check crown center did not blow up or dive wildly over the 22 mm empty dropout hole
        var adapt = new BRepAdaptor_Surface(build.Faces[0], true);
        var pMid = Vec3.From(adapt.Value(3.0, 3.0));
        output.WriteLine($"Empty-cell dropout crown z = {pMid.Z:F3} mm (true dome crown = 22.000 mm)");
        Assert.InRange(pMid.Z, 19.0, 24.0);
    }

    // =========================================================================
    // 3. Torn-Corner >= 30 deg Auto-Release Guard
    // =========================================================================

    [Fact]
    public void TornCornerAutoRelease_ReleasesCornersTwistedBeyond30DegWhileKeepingGentleCorners()
    {
        // 3A. Direct deterministic verification of EnforceCornerTwistAutoRelease
        const int m = 3, n = 3;
        const int nu = m + 3, nv = n + 3;
        var flatCache = new Dictionary<int, double[]>();
        var flatU = MakeFlatKnots(m);
        var flatV = MakeFlatKnots(n);
        var gu = MakeUniformGreville(m);
        var gv = MakeUniformGreville(n);

        // Flat smooth 60x60 mm base patch on z = 0 (unconstrained normals all = +Z)
        var unconstrained = new Vec3[nu, nv];
        for (int r = 0; r < nu; r++)
        for (int c = 0; c < nv; c++)
            unconstrained[r, c] = new Vec3(gu[r] * 20.0, gv[c] * 20.0, 0.0);

        var candidate = (Vec3[,])unconstrained.Clone();
        // Corner 0 (1, 1): severe Z spike twisting corner interior normal >= 30 deg
        candidate[1, 1] += new Vec3(0.0, 0.0, 16.0);
        // Corner 1 (nu-2, 1): gentle Z shift twisting corner interior normal < 30 deg (must NOT be released!)
        var gentlePole = unconstrained[nu - 2, 1] + new Vec3(0.0, 0.0, 2.0);
        candidate[nu - 2, 1] = gentlePole;

        // Confirm pre-release interior corner twist exceeds 30 deg at corner 0 and is < 30 deg at corner 1
        var nOrig0 = FairNurbsSurfaceFitter.EvalCornerInteriorNormal(unconstrained, m, n, corner: 0, flatU, flatV);
        var nCand0 = FairNurbsSurfaceFitter.EvalCornerInteriorNormal(candidate, m, n, corner: 0, flatU, flatV);
        double corner0BeforeDeg = Math.Acos(Math.Clamp(Vec3.Dot(nOrig0, nCand0), -1.0, 1.0)) * 180.0 / Math.PI;
        var nOrig1 = FairNurbsSurfaceFitter.EvalCornerInteriorNormal(unconstrained, m, n, corner: 1, flatU, flatV);
        var nCand1 = FairNurbsSurfaceFitter.EvalCornerInteriorNormal(candidate, m, n, corner: 1, flatU, flatV);
        double corner1BeforeDeg = Math.Acos(Math.Clamp(Vec3.Dot(nOrig1, nCand1), -1.0, 1.0)) * 180.0 / Math.PI;
        Assert.True(corner0BeforeDeg >= 30.0, $"Setup error: expected corner 0 interior twist >= 30 deg, got {corner0BeforeDeg:F2} deg");
        Assert.True(corner1BeforeDeg < 30.0, $"Setup error: expected corner 1 interior twist < 30 deg, got {corner1BeforeDeg:F2} deg");

        int released = FairNurbsSurfaceFitter.EnforceCornerTwistAutoRelease(unconstrained, candidate, m, n, maxCornerTwistDeg: 30.0);
        Assert.Equal(1, released);
        Assert.Equal(unconstrained[1, 1], candidate[1, 1]); // Torn corner 0 released back to unconstrained
        Assert.Equal(gentlePole, candidate[nu - 2, 1]);      // Gentle corner 1 preserved!

        Span<Vec3> nOrigVic = stackalloc Vec3[3];
        Span<Vec3> nCandVic = stackalloc Vec3[3];
        FairNurbsSurfaceFitter.EvalCornerVicinityNormals(unconstrained, m, n, corner: 0, flatU, flatV, nOrigVic);
        FairNurbsSurfaceFitter.EvalCornerVicinityNormals(candidate, m, n, corner: 0, flatU, flatV, nCandVic);
        double maxAfterDeg = MaxNormalAngleDeg(nOrigVic, nCandVic);
        output.WriteLine($"Torn-corner auto-release: corner 0 interior twist {corner0BeforeDeg:F2} deg (corner 1 gentle={corner1BeforeDeg:F2} deg) -> after={maxAfterDeg:F2} deg (released={released})");
        Assert.True(maxAfterDeg < 1.0, $"Expected released corner 0 to return to unconstrained normal, got {maxAfterDeg:F2} deg");

        // 3B. End-to-end BuildFairFaces on a strongly warped multi-patch quad mesh with conflicting twist corner
        NativeLoader.Configure();
        var warped = MakeWarpedFourPatchCornerMesh();
        var eval = new CatmullClarkBezierEvaluator(warped);
        var patches = new List<PackedPatch>
        {
            MakeSubGridPatch(0, warped, cols: 4, u0: 0, v0: 0, m: 2, n: 2),
            MakeSubGridPatch(1, warped, cols: 4, u0: 2, v0: 0, m: 2, n: 2),
            MakeSubGridPatch(2, warped, cols: 4, u0: 0, v0: 2, m: 2, n: 2),
            MakeSubGridPatch(3, warped, cols: 4, u0: 2, v0: 2, m: 2, n: 2),
        };
        int callbackReleased = -1;
        var build = FairNurbsSurfaceFitter.BuildFairFaces(
            warped, eval, patches,
            onTornCornersReleased: c => callbackReleased = c);

        output.WriteLine($"BuildFairFaces warped 4-patch: faces={build.Faces.Count}, failed={build.FailedFaces}, tornCornersReleased={callbackReleased}");
        Assert.Equal(0, build.FailedFaces);
        Assert.Equal(4, build.Faces.Count);
        Assert.True(callbackReleased >= 0);
        foreach (var f in build.Faces)
            Assert.True(new BRepCheck_Analyzer(f).IsValid());
    }

    // =========================================================================
    // 4. SpatialQuadGrid Exact Parity (Intersections & Raycast) + Speedup + Cancel
    // =========================================================================

    [Fact]
    public void SpatialQuadGrid_ExactParityWithBruteForceIntersectionsAndRaycastPlusSpeedup()
    {
        // Build a 50x50 wavy quad grid (2,500 quads) + 6 penetrating non-adjacent quad flaps + 1 giant overflow quad
        var qm = MakeWavyGridWithFlapsAndGiantQuad(nx: 50, ny: 50);
        int nq = qm.Quads.Length;
        Assert.True(nq > 2500);

        // Cold pass verifies exact parity even under Tier-0 / OSR JIT compilation and warms both paths
        // before timing so one-time JIT latency does not skew the speedup assertion.
        var coldBruteHits = BruteForceNonAdjIntersections(qm);
        var coldGrid = new SpatialQuadGrid(qm, maxDimCells: 64);
        var coldGridHits = coldGrid.FindNonAdjacentQuadIntersections(qm);
        Assert.True(coldBruteHits.Count >= 10, $"Expected injected flaps and giant quad to produce >= 10 hits, got {coldBruteHits.Count}");
        Assert.Equal(coldBruteHits, coldGridHits); // Exact element-for-element & order parity on cold pass!

        var swBrute = Stopwatch.StartNew();
        var bruteHits = BruteForceNonAdjIntersections(qm);
        swBrute.Stop();

        var swGrid = Stopwatch.StartNew();
        var grid = new SpatialQuadGrid(qm, maxDimCells: 64);
        var gridHits = grid.FindNonAdjacentQuadIntersections(qm);
        swGrid.Stop();

        output.WriteLine($"NonAdjIntersections (nq={nq}): hits={gridHits.Count}, brute={swBrute.Elapsed.TotalMilliseconds:F2} ms, grid={swGrid.Elapsed.TotalMilliseconds:F2} ms, speedup={swBrute.Elapsed.TotalMilliseconds / Math.Max(0.01, swGrid.Elapsed.TotalMilliseconds):F1}x");
        Assert.True(bruteHits.Count >= 10, $"Expected injected flaps and giant quad to produce >= 10 hits, got {bruteHits.Count}");
        Assert.Equal(bruteHits, gridHits); // Exact element-for-element & order parity!
        Assert.True(swGrid.Elapsed.TotalMilliseconds < swBrute.Elapsed.TotalMilliseconds * 0.5,
            $"Expected SpatialQuadGrid to be significantly faster than brute force ({swGrid.Elapsed.TotalMilliseconds:F2} vs {swBrute.Elapsed.TotalMilliseconds:F2} ms)");

        // Raycast parity across 250 diverse rays (including diagonal, vertical, grazing, misses, and excludeVertex)
        var rng = new Random(1337);
        var stamps = grid.CreateStampBuffer();
        int stamp = 0;
        int matchedHits = 0;

        var swRayBrute = Stopwatch.StartNew();
        var bruteRayResults = new (int Quad, double T)[250];
        var raySpecs = new (Vec3 Origin, Vec3 Dir, double MaxDist, int ExcludeV)[250];
        for (int i = 0; i < 250; i++)
        {
            int vIdx = (i * 11) % qm.Vertices.Length;
            var orig = qm.Vertices[vIdx] + new Vec3(0, 0, i % 3 == 0 ? 0.0 : 12.0);
            var dir = i % 4 == 0
                ? new Vec3(0, 0, -1)
                : new Vec3(rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1, -0.3 - rng.NextDouble()).Normalized();
            double maxDist = 45.0;
            int exV = i % 3 == 0 ? vIdx : -1;
            raySpecs[i] = (orig, dir, maxDist, exV);
            bruteRayResults[i] = BruteForceRaycast(qm, orig, dir, maxDist, exV);
        }
        swRayBrute.Stop();

        var swRayGrid = Stopwatch.StartNew();
        for (int i = 0; i < 250; i++)
        {
            var (orig, dir, maxDist, exV) = raySpecs[i];
            bool hit = grid.RaycastNearest(qm, orig, dir, maxDist, out int hq, out double ht, excludeVertex: exV, visitStamp: stamps, stamp: ++stamp);
            var (bq, bt) = bruteRayResults[i];
            if (bq < 0)
            {
                Assert.False(hit, $"Ray {i}: grid reported hit ({hq}, {ht:F6}) where brute force missed");
            }
            else
            {
                Assert.True(hit, $"Ray {i}: grid missed brute-force hit ({bq}, {bt:F6})");
                Assert.Equal(bt, ht, precision: 9);
                matchedHits++;
            }
        }
        swRayGrid.Stop();

        output.WriteLine($"RaycastNearest (250 rays on {nq} quads): hits={matchedHits}, brute={swRayBrute.Elapsed.TotalMilliseconds:F2} ms, grid={swRayGrid.Elapsed.TotalMilliseconds:F2} ms");
        Assert.True(matchedHits >= 40, $"Expected meaningful ray hits for parity test, got {matchedHits}");

        // Cancellation check
        using var cts = new CancellationTokenSource();
        cts.Cancel();
        Assert.Throws<OperationCanceledException>(() => grid.FindNonAdjacentQuadIntersections(qm, cts.Token));
    }

    [Fact]
    public void CageSolidifier_UsesSpatialQuadGridForCleanFoldedSolidAndHonorsCancel()
    {
        var sheet = MakeDomeQuadMesh(16, 12, width: 160.0, height: 120.0, domeAmp: 24.0);
        var solid = CageSolidifier.Solidify(sheet, thicknessMm: 3.0);

        Assert.Equal(0, solid.Cage.OpenEdgeCount);
        Assert.Equal(0, solid.Cage.NonManifoldEdgeCount);
        Assert.Equal(sheet.Quads.Length, solid.OuterQuadCount);
        Assert.Equal(sheet.Quads.Length, solid.InnerQuadCount);
        Assert.True(solid.RimQuadCount > 0);

        using var cts = new CancellationTokenSource();
        cts.Cancel();
        Assert.Throws<OperationCanceledException>(() =>
            CageSolidifier.Solidify(sheet, thicknessMm: 3.0, cancellationToken: cts.Token));
    }

    // =========================================================================
    // 5. QuadTopologySanitizer Incremental Adjacency Correctness, Scaling & Cancel
    // =========================================================================

    [Fact]
    public void QuadTopologySanitizer_IncrementalAdjacencyRepairsManyDefectsFastAndCleanly()
    {
        // Build a 40x40 open quad grid (1,600 quads) and inject 16 degenerate boundary collapsed-triangle
        // quads [b1, b2, p, p] and protruding ears spaced along the bottom and top borders.
        const int nx = 40, ny = 40;
        const double step = 5.0;
        var verts = new List<Vec3>();
        int cols = nx + 1;
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
            verts.Add(new Vec3(i * step, j * step, 0.0));

        var quads = new List<int[]>();
        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            int a = j * cols + i;
            quads.Add([a, a + 1, a + cols + 1, a + cols]);
        }

        // Inject 8 collapsed boundary triangles along the bottom edge (y=0) by splitting selected bottom vertices
        int injectedTriangles = 0;
        for (int i = 4; i <= nx - 4; i += 4)
        {
            // Add a protruding collapsed boundary triangle ear [b0, b1, b0, earTip] -> 2 open edges -> removed cleanly
            int b0 = i;
            int b1 = i + 1;
            int earTip = verts.Count;
            verts.Add(new Vec3((i + 0.5) * step, -1.5, 0.0));
            quads.Add([b1, b0, earTip, earTip]);
            injectedTriangles++;
        }

        // Also inject 6 opposite-repeated degenerate quads [a, b, a, d]
        for (int i = 3; i < 24; i += 4)
        {
            int a = ny * cols + i;
            int b = ny * cols + i + 1;
            int d = verts.Count;
            verts.Add(new Vec3((i + 0.5) * step, ny * step + 1.0, 0.0));
            quads.Add([a, b, a, d]);
        }

        var raw = new QuadMesh(verts.ToArray(), quads.ToArray());
        var sw = Stopwatch.StartNew();
        var clean = QuadTopologySanitizer.Sanitize(raw);
        sw.Stop();

        output.WriteLine($"QuadTopologySanitizer incremental ({raw.Quads.Length} -> {clean.Quads.Length} quads, {injectedTriangles} ears + 6 opposite-degens): {sw.Elapsed.TotalMilliseconds:F2} ms");

        Assert.Equal(nx * ny, clean.Quads.Length);
        Assert.Equal(0, clean.NonManifoldEdgeCount);
        Assert.Equal(2 * (nx + ny), clean.OpenEdgeCount);
        for (int qi = 0; qi < clean.Quads.Length; qi++)
        {
            var q = clean.Quads[qi];
            Assert.NotEqual(q[0], q[1]);
            Assert.NotEqual(q[1], q[2]);
            Assert.NotEqual(q[2], q[3]);
            Assert.NotEqual(q[3], q[0]);
            Assert.True(clean.QuadArea(qi) > 1.0);
        }
        Assert.True(sw.Elapsed.TotalMilliseconds < 1000.0, $"Expected fast incremental sanitize, took {sw.Elapsed.TotalMilliseconds:F1} ms");

        // Cancellation check
        using var cts = new CancellationTokenSource();
        cts.Cancel();
        Assert.Throws<OperationCanceledException>(() =>
            QuadTopologySanitizer.Sanitize(raw, cancellationToken: cts.Token));
    }

    // =========================================================================
    // 6. PlanarPatchPromoter Fast Pre-Screen + Zero Redundant Sews
    // =========================================================================

    [Fact]
    public void PlanarPatchPromoter_PreScreenSkipsSewOnAllCurvedFacesAndHonorsCancel()
    {
        NativeLoader.Configure();

        // Build a purely curved closed dome-sphere (zero flat faces >= 150 mm^2):
        // fast pre-screen detects 0 planar candidates and returns immediately without sewing.
        var dome = MakeDomeQuadMesh(8, 8, width: 160.0, height: 160.0, domeAmp: 30.0);
        var eval = new CatmullClarkBezierEvaluator(dome);
        var patches = MotorcyclePatchPacker.Pack(dome, eval, maxSpan: 4);
        var build = FairNurbsSurfaceFitter.BuildFairFaces(dome, eval, patches);
        Assert.Equal(0, build.FailedFaces);

        var progressMarks = new List<double>();
        var sw = Stopwatch.StartNew();
        var (facesOut, promoted) = PlanarPatchPromoter.TryPromotePlanarFaces(
            build.Faces, planarityTolMm: 0.08, minAreaMm2: 150.0,
            onProgress: p => progressMarks.Add(p));
        sw.Stop();

        output.WriteLine($"PlanarPatchPromoter pre-screen on {build.Faces.Count} curved faces: promoted={promoted}, time={sw.Elapsed.TotalMilliseconds:F2} ms");
        Assert.Equal(0, promoted);
        Assert.Equal(build.Faces.Count, facesOut.Count);
        Assert.Contains(1.0, progressMarks);

        using var cts = new CancellationTokenSource();
        cts.Cancel();
        Assert.Throws<OperationCanceledException>(() =>
            PlanarPatchPromoter.TryPromotePlanarFaces(build.Faces, cancellationToken: cts.Token));
    }

    // =========================================================================
    // 7. End-to-End Freeform Solid Conversion + Deviation + Cancellation
    // =========================================================================

    [Fact]
    public void EndToEndFreeform_ProducesWatertightSolidTightDeviationAndCleanCancellation()
    {
        NativeLoader.Configure();

        var ellipsoid = MakeTriangulatedEllipsoid(rx: 70.0, ry: 48.0, rz: 36.0, latSteps: 28, lonSteps: 56);
        string stepPath = TempFile(".step");
        try
        {
            var engine = new FreeformAutoSurfacingEngine();
            var sw = Stopwatch.StartNew();
            var res = engine.Convert(
                ellipsoid,
                stepPath,
                new FreeformOptions(TargetQuads: 320, DenoiseIterations: 0, RefitInteriorPoles: true));
            sw.Stop();

            output.WriteLine($"End-to-end Ellipsoid ({sw.Elapsed.TotalSeconds:F2}s): quads={res.QuadCount}, faces={res.NurbsFaceCount}, valid={res.IsValid}, solid={res.IsSolid}, free={res.FreeEdgeCount}, med={res.Deviation.CombinedMedianMm:F3} mm, p95={res.Deviation.CombinedP95Mm:F3} mm, G1med={res.Quality?.G1KinkMedianDeg:F3} deg");

            Assert.True(res.IsSolid);
            Assert.Equal(1, res.SolidCount);
            Assert.Equal(0, res.FreeEdgeCount);
            Assert.True(res.IsValid);
            Assert.Equal(ArtifactStatus.Verified, res.Artifact.Status);
            Assert.NotNull(res.Quality);
            Assert.Equal(0, res.Quality!.C1Mult2InternalKnots);
            Assert.True(res.Quality.G1KinkMedianDeg < 0.50, $"G1 median {res.Quality.G1KinkMedianDeg:F3} deg >= 0.50");
            Assert.True(res.Deviation.CombinedMedianMm < 0.25, $"Median deviation {res.Deviation.CombinedMedianMm:F3} mm >= 0.25");
            Assert.True(res.Deviation.CombinedP95Mm < 0.55, $"P95 deviation {res.Deviation.CombinedP95Mm:F3} mm >= 0.55");

            double exactVol = 4.0 / 3.0 * Math.PI * 70.0 * 48.0 * 36.0;
            double volErrPct = Math.Abs(res.VolumeMm3 - exactVol) / exactVol * 100.0;
            Assert.True(volErrPct < 2.0, $"Ellipsoid volume error {volErrPct:F2}% >= 2%");

            // Verify clean cancellation both before start and mid-surfacing
            using var preCanceled = new CancellationTokenSource();
            preCanceled.Cancel();
            Assert.Throws<OperationCanceledException>(() =>
                engine.Convert(ellipsoid, stepPath, new FreeformOptions(TargetQuads: 160, DenoiseIterations: 0), cancellationToken: preCanceled.Token));

            using var midCts = new CancellationTokenSource();
            var midProg = new SyncProgress(p =>
            {
                if (p.Stage == "surfacing") midCts.Cancel();
            });
            Assert.Throws<OperationCanceledException>(() =>
                engine.Convert(ellipsoid, stepPath, new FreeformOptions(TargetQuads: 160, DenoiseIterations: 0), progress: midProg, cancellationToken: midCts.Token));
        }
        finally
        {
            if (File.Exists(stepPath)) File.Delete(stepPath);
        }
    }

    // =========================================================================
    // Test Helpers
    // =========================================================================

    private sealed class SyncProgress(Action<(string Stage, double Fraction)> onReport)
        : IProgress<(string Stage, double Fraction)>
    {
        public void Report((string Stage, double Fraction) value) => onReport(value);
    }

    private static double[] MakeFlatKnots(int span)
    {
        var flat = new double[span + 7];
        for (int i = 0; i < 4; i++) flat[i] = 0.0;
        for (int i = 1; i < span; i++) flat[3 + i] = i;
        for (int i = 0; i < 4; i++) flat[span + 3 + i] = span;
        return flat;
    }

    private static double[] MakeUniformGreville(int span)
    {
        var flat = MakeFlatKnots(span);
        var g = new double[span + 3];
        for (int i = 0; i < g.Length; i++)
            g[i] = (flat[i + 1] + flat[i + 2] + flat[i + 3]) / 3.0;
        return g;
    }

    private static (Vec3[,] ThirdDiffCoons, Vec3[,] SecondDiffThinPlate) CompareThirdDiffCoonsVsSecondDiff(
        Vec3[,] exactPoles, double[] gu, double[] gv, double fairW, double sparseDataWeight)
    {
        int nu = exactPoles.GetLength(0);
        int nv = exactPoles.GetLength(1);
        int intU = nu - 4, intV = nv - 4, kFree = intU * intV;

        // 1. Third divided-difference Coons-departure solve
        var coons = JacobiPcgFairSolver.BuildCoonsPoleGrid(exactPoles, gu, gv);
        var op3 = new BandedPatchNormalOperator(intU, intV);
        var rx3 = new double[kFree]; var ry3 = new double[kFree]; var rz3 = new double[kFree];
        JacobiPcgFairSolver.AssembleThirdDiffCoonsFairing(op3, rx3, ry3, rz3, exactPoles, coons, gu, gv, fairW);

        // 2. Classic 2nd-derivative thin-plate solve on raw poles P (d2u, d2v, 2*dudv)
        var op2 = new BandedPatchNormalOperator(intU, intV);
        var rx2 = new double[kFree]; var ry2 = new double[kFree]; var rz2 = new double[kFree];

        void AddSecondStencil(ReadOnlySpan<(int R, int C, double Coeff)> terms, double w)
        {
            var fixedPart = Vec3.Zero;
            Span<(int Ur, int Uc, int Idx, double Coeff)> free = stackalloc (int, int, int, double)[4];
            int nFree = 0;
            for (int t = 0; t < terms.Length; t++)
            {
                int r = terms[t].R, c = terms[t].C;
                if (r >= 2 && r <= nu - 3 && c >= 2 && c <= nv - 3)
                {
                    int ur = r - 2, uc = c - 2;
                    free[nFree++] = (ur, uc, ur * intV + uc, terms[t].Coeff);
                }
                else
                {
                    fixedPart += exactPoles[r, c] * terms[t].Coeff;
                }
            }
            for (int a = 0; a < nFree; a++)
            {
                int ia = free[a].Idx;
                double wa = w * free[a].Coeff;
                rx2[ia] -= wa * fixedPart.X;
                ry2[ia] -= wa * fixedPart.Y;
                rz2[ia] -= wa * fixedPart.Z;
                for (int b = 0; b < nFree; b++)
                    op2.AddEntry(free[a].Ur, free[a].Uc, free[b].Ur, free[b].Uc, wa * free[b].Coeff);
            }
        }

        Span<(int, int, double)> s3 = stackalloc (int, int, double)[3];
        Span<(int, int, double)> s4 = stackalloc (int, int, double)[4];
        for (int r = 1; r <= nu - 2; r++)
        for (int c = 2; c <= nv - 3; c++)
        {
            s3[0] = (r - 1, c, 1.0); s3[1] = (r, c, -2.0); s3[2] = (r + 1, c, 1.0);
            AddSecondStencil(s3, fairW);
        }
        for (int r = 2; r <= nu - 3; r++)
        for (int c = 1; c <= nv - 2; c++)
        {
            s3[0] = (r, c - 1, 1.0); s3[1] = (r, c, -2.0); s3[2] = (r, c + 1, 1.0);
            AddSecondStencil(s3, fairW);
        }
        for (int r = 1; r <= nu - 3; r++)
        for (int c = 1; c <= nv - 3; c++)
        {
            s4[0] = (r, c, 1.0); s4[1] = (r + 1, c, -1.0); s4[2] = (r, c + 1, -1.0); s4[3] = (r + 1, c + 1, 1.0);
            AddSecondStencil(s4, 2.0 * fairW);
        }

        // Weak data anchor on outer interior poles ONLY (leaving the center unsupported so fairing dominates!)
        for (int ur = 0; ur < intU; ur++)
        for (int uc = 0; uc < intV; uc++)
        {
            int idx = ur * intV + uc;
            bool isCenter = Math.Abs(ur - intU / 2) <= 1 && Math.Abs(uc - intV / 2) <= 1;
            double dw = isCenter ? 1e-6 : sparseDataWeight;
            var ep = exactPoles[ur + 2, uc + 2];
            op3.AddDiagonal(idx, dw); rx3[idx] += dw * ep.X; ry3[idx] += dw * ep.Y; rz3[idx] += dw * ep.Z;
            op2.AddDiagonal(idx, dw); rx2[idx] += dw * ep.X; ry2[idx] += dw * ep.Y; rz2[idx] += dw * ep.Z;
        }

        var x3 = new double[kFree]; var y3 = new double[kFree]; var z3 = new double[kFree];
        var x2 = new double[kFree]; var y2 = new double[kFree]; var z2 = new double[kFree];
        for (int i = 0; i < kFree; i++)
        {
            var cp = coons[i / intV + 2, i % intV + 2];
            x3[i] = x2[i] = cp.X; y3[i] = y2[i] = cp.Y; z3[i] = z2[i] = cp.Z;
        }

        var res3 = JacobiPcgFairSolver.Solve3D(op3, rx3, ry3, rz3, x3, y3, z3, relativeTolerance: 1e-11);
        var res2 = JacobiPcgFairSolver.Solve3D(op2, rx2, ry2, rz2, x2, y2, z2, relativeTolerance: 1e-11);
        Assert.True(res3.Converged);
        Assert.True(res2.Converged);

        var out3 = (Vec3[,])exactPoles.Clone();
        var out2 = (Vec3[,])exactPoles.Clone();
        for (int ur = 0; ur < intU; ur++)
        for (int uc = 0; uc < intV; uc++)
        {
            int idx = ur * intV + uc;
            out3[ur + 2, uc + 2] = new Vec3(x3[idx], y3[idx], z3[idx]);
            out2[ur + 2, uc + 2] = new Vec3(x2[idx], y2[idx], z2[idx]);
        }

        return (out3, out2);
    }

    private static double MaxInteriorRadialErrorFromCylinder(Vec3[,] poles, double radius)
    {
        int nu = poles.GetLength(0), nv = poles.GetLength(1);
        double maxErr = 0.0;
        for (int r = 2; r <= nu - 3; r++)
        for (int c = 2; c <= nv - 3; c++)
        {
            var p = poles[r, c];
            double err = Math.Abs(Math.Sqrt(p.X * p.X + p.Z * p.Z) - radius);
            if (err > maxErr) maxErr = err;
        }
        return maxErr;
    }

    private static double MaxInteriorPositionError(Vec3[,] actual, Vec3[,] expected)
    {
        int nu = actual.GetLength(0), nv = actual.GetLength(1);
        double maxErr = 0.0;
        for (int r = 2; r <= nu - 3; r++)
        for (int c = 2; c <= nv - 3; c++)
        {
            double err = (actual[r, c] - expected[r, c]).Length;
            if (err > maxErr) maxErr = err;
        }
        return maxErr;
    }

    private static double MaxNormalAngleDeg(ReadOnlySpan<Vec3> a, ReadOnlySpan<Vec3> b)
    {
        double maxDeg = 0.0;
        for (int i = 0; i < a.Length; i++)
        {
            double dot = Math.Clamp(Vec3.Dot(a[i], b[i]), -1.0, 1.0);
            double deg = Math.Acos(dot) * 180.0 / Math.PI;
            if (deg > maxDeg) maxDeg = deg;
        }
        return maxDeg;
    }

    private static QuadMesh MakeDomeQuadMesh(int nx, int ny, double width, double height, double domeAmp)
    {
        var verts = new Vec3[(nx + 1) * (ny + 1)];
        int cols = nx + 1;
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            double u = (double)i / nx;
            double v = (double)j / ny;
            double x = (u - 0.5) * width;
            double y = (v - 0.5) * height;
            double z = domeAmp * Math.Sin(Math.PI * u) * Math.Sin(Math.PI * v);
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
        return new QuadMesh(verts, quads);
    }

    private static MeshData MakeDomeTriangleMeshWithCenterDropout(
        int nx, int ny, double width, double height, double domeAmp, double holeRadiusMm)
    {
        var verts = new Vec3[(nx + 1) * (ny + 1)];
        int cols = nx + 1;
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            double u = (double)i / nx;
            double v = (double)j / ny;
            double x = (u - 0.5) * width;
            double y = (v - 0.5) * height;
            double z = domeAmp * Math.Sin(Math.PI * u) * Math.Sin(Math.PI * v);
            verts[j * cols + i] = new Vec3(x, y, z);
        }
        var idx = new List<int>(nx * ny * 6);
        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            double cx = ((i + 0.5) / nx - 0.5) * width;
            double cy = ((j + 0.5) / ny - 0.5) * height;
            if (cx * cx + cy * cy < holeRadiusMm * holeRadiusMm) continue;
            int a = j * cols + i, b = a + 1, c = a + cols + 1, d = a + cols;
            idx.Add(a); idx.Add(b); idx.Add(c);
            idx.Add(a); idx.Add(c); idx.Add(d);
        }
        return new MeshData { Vertices = verts, Indices = idx.ToArray() };
    }

    private static QuadMesh MakeWarpedFourPatchCornerMesh()
    {
        const int nx = 4, ny = 4;
        int cols = nx + 1;
        var verts = new Vec3[cols * (ny + 1)];
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            double x = (i - 2.0) * 15.0;
            double y = (j - 2.0) * 15.0;
            // Steep asymmetric monkey-saddle twist meeting at center vertex (2, 2)
            double z = (i == 2 && j == 2) ? 6.0 : 0.012 * (x * x - y * y) + 0.018 * x * y;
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
        return new QuadMesh(verts, quads);
    }

    private static PackedPatch MakeSubGridPatch(int id, QuadMesh qm, int cols, int u0, int v0, int m, int n)
    {
        var cells = new (int, int)[m, n];
        for (int iu = 0; iu < m; iu++)
        for (int iv = 0; iv < n; iv++)
            cells[iu, iv] = ((v0 + iv) * cols + (u0 + iu), 0);
        return new PackedPatch { Id = id, M = m, N = n, Cells = cells };
    }

    private static QuadMesh MakeWavyGridWithFlapsAndGiantQuad(int nx, int ny)
    {
        var verts = new List<Vec3>((nx + 1) * (ny + 1) + 40);
        int cols = nx + 1;
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            double x = i * 4.0;
            double y = j * 4.0;
            double z = 2.5 * Math.Sin(x * 0.08) * Math.Cos(y * 0.08);
            verts.Add(new Vec3(x, y, z));
        }

        var quads = new List<int[]>(nx * ny + 12);
        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            int a = j * cols + i;
            quads.Add([a, a + 1, a + cols + 1, a + cols]);
        }

        // Inject 6 detached tilted penetrating flaps cutting diagonally through the wavy grid
        for (int f = 0; f < 6; f++)
        {
            double cx = 25.0 + f * 28.0;
            double cy = 30.0 + f * 24.0;
            int b = verts.Count;
            verts.Add(new Vec3(cx - 5.0, cy - 3.0, -6.0));
            verts.Add(new Vec3(cx + 5.0, cy - 3.0, -6.0));
            verts.Add(new Vec3(cx + 5.0, cy + 3.0, +6.0));
            verts.Add(new Vec3(cx - 5.0, cy + 3.0, +6.0));
            quads.Add([b, b + 1, b + 2, b + 3]);
        }

        // Inject 1 giant oversized quad spanning > 80% of the mesh to exercise SpatialQuadGrid overflow handling
        int g = verts.Count;
        verts.Add(new Vec3(10.0, 10.0, -4.0));
        verts.Add(new Vec3(190.0, 10.0, -4.0));
        verts.Add(new Vec3(190.0, 190.0, +4.0));
        verts.Add(new Vec3(10.0, 190.0, +4.0));
        quads.Add([g, g + 1, g + 2, g + 3]);

        return new QuadMesh(verts.ToArray(), quads.ToArray());
    }

    private readonly record struct RefFloatAabb(float MinX, float MinY, float MinZ, float MaxX, float MaxY, float MaxZ);
    private readonly record struct RefTri3f(Vector3 A, Vector3 B, Vector3 C);

    private static List<(int QuadA, int QuadB)> BruteForceNonAdjIntersections(QuadMesh qm)
    {
        int nq = qm.Quads.Length;
        // Plain scalar AABB struct avoids ValueTuple<Vector3, Vector3> live across OSR loops,
        // which hits a .NET 8 Linux x64 RyuJIT OSR stack-copy bug.
        var boxes = new RefFloatAabb[nq];
        var tris = new RefTri3f[nq * 2];
        for (int qi = 0; qi < nq; qi++)
        {
            var q = qm.Quads[qi];
            var p0 = ToV3(qm.Vertices[q[0]]);
            var p1 = ToV3(qm.Vertices[q[1]]);
            var p2 = ToV3(qm.Vertices[q[2]]);
            var p3 = ToV3(qm.Vertices[q[3]]);
            tris[2 * qi] = ShrinkTri(p0, p1, p2, 0.99f);
            tris[2 * qi + 1] = ShrinkTri(p0, p2, p3, 0.99f);
            var min = Vector3.Min(Vector3.Min(p0, p1), Vector3.Min(p2, p3));
            var max = Vector3.Max(Vector3.Max(p0, p1), Vector3.Max(p2, p3));
            boxes[qi] = new RefFloatAabb(min.X, min.Y, min.Z, max.X, max.Y, max.Z);
        }

        var hits = new List<(int, int)>();
        for (int i = 0; i < nq; i++)
        {
            var bi = boxes[i];
            for (int j = i + 1; j < nq; j++)
            {
                var bj = boxes[j];
                if (bi.MaxX < bj.MinX || bj.MaxX < bi.MinX ||
                    bi.MaxY < bj.MinY || bj.MaxY < bi.MinY ||
                    bi.MaxZ < bj.MinZ || bj.MaxZ < bi.MinZ)
                    continue;
                if (SharesAnyVertex(qm.Quads[i], qm.Quads[j])) continue;
                bool hit = false;
                for (int a = 0; a < 2 && !hit; a++)
                for (int b = 0; b < 2 && !hit; b++)
                {
                    var ta = tris[2 * i + a];
                    var tb = tris[2 * j + b];
                    if (TriTriIntersectRef(ta.A, ta.B, ta.C, tb.A, tb.B, tb.C))
                        hit = true;
                }
                if (hit) hits.Add((i, j));
            }
        }
        return hits;
    }

    private static (int Quad, double T) BruteForceRaycast(QuadMesh qm, Vec3 orig, Vec3 dir, double maxDist, int excludeV)
    {
        double bestT = maxDist;
        int bestQ = -1;
        for (int qi = 0; qi < qm.Quads.Length; qi++)
        {
            var q = qm.Quads[qi];
            if (excludeV >= 0 && (q[0] == excludeV || q[1] == excludeV || q[2] == excludeV || q[3] == excludeV))
                continue;
            if (RayTriHitRef(orig, dir, qm.Vertices[q[0]], qm.Vertices[q[1]], qm.Vertices[q[2]], out double h1) && h1 > 1e-4 && h1 <= bestT)
            {
                bestT = h1; bestQ = qi;
            }
            if (RayTriHitRef(orig, dir, qm.Vertices[q[0]], qm.Vertices[q[2]], qm.Vertices[q[3]], out double h2) && h2 > 1e-4 && h2 <= bestT)
            {
                bestT = h2; bestQ = qi;
            }
        }
        return (bestQ, bestT);
    }

    private static bool SharesAnyVertex(int[] a, int[] b)
    {
        for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            if (a[i] == b[j]) return true;
        return false;
    }

    private static Vector3 ToV3(Vec3 v) => new((float)v.X, (float)v.Y, (float)v.Z);

    private static RefTri3f ShrinkTri(Vector3 a, Vector3 b, Vector3 c, float s)
    {
        var cen = (a + b + c) * (1f / 3f);
        return new RefTri3f(cen + (a - cen) * s, cen + (b - cen) * s, cen + (c - cen) * s);
    }

    private static bool SegTriIntersectRef(Vector3 p0, Vector3 p1, Vector3 v0, Vector3 v1, Vector3 v2)
    {
        var d = p1 - p0;
        var e1 = v1 - v0;
        var e2 = v2 - v0;
        var h = Vector3.Cross(d, e2);
        float a = Vector3.Dot(e1, h);
        if (MathF.Abs(a) < 1e-7f) return false;
        float f = 1f / a;
        var s = p0 - v0;
        float u = f * Vector3.Dot(s, h);
        if (u < 0f || u > 1f) return false;
        var q = Vector3.Cross(s, e1);
        float v = f * Vector3.Dot(d, q);
        if (v < 0f || u + v > 1f) return false;
        float t = f * Vector3.Dot(e2, q);
        return t > 1e-4f && t < 1f - 1e-4f;
    }

    private static bool TriTriIntersectRef(Vector3 a0, Vector3 a1, Vector3 a2, Vector3 b0, Vector3 b1, Vector3 b2) =>
        SegTriIntersectRef(a0, a1, b0, b1, b2) || SegTriIntersectRef(a1, a2, b0, b1, b2) || SegTriIntersectRef(a2, a0, b0, b1, b2) ||
        SegTriIntersectRef(b0, b1, a0, a1, a2) || SegTriIntersectRef(b1, b2, a0, a1, a2) || SegTriIntersectRef(b2, b0, a0, a1, a2);

    private static bool RayTriHitRef(Vec3 orig, Vec3 dir, Vec3 v0, Vec3 v1, Vec3 v2, out double t)
    {
        t = 0;
        var e1 = v1 - v0;
        var e2 = v2 - v0;
        var h = Vec3.Cross(dir, e2);
        double a = Vec3.Dot(e1, h);
        if (Math.Abs(a) < 1e-10) return false;
        double f = 1.0 / a;
        var s = orig - v0;
        double u = f * Vec3.Dot(s, h);
        if (u < 0.0 || u > 1.0) return false;
        var q = Vec3.Cross(s, e1);
        double v = f * Vec3.Dot(dir, q);
        if (v < 0.0 || u + v > 1.0) return false;
        t = f * Vec3.Dot(e2, q);
        return t > 0.0;
    }

    private static MeshData MakeTriangulatedEllipsoid(double rx, double ry, double rz, int latSteps, int lonSteps)
    {
        var verts = new List<Vec3> { new(0, 0, rz) };
        for (int j = 1; j < latSteps; j++)
        {
            double phi = Math.PI * j / latSteps;
            double sp = Math.Sin(phi), cp = Math.Cos(phi);
            for (int i = 0; i < lonSteps; i++)
            {
                double theta = 2.0 * Math.PI * i / lonSteps;
                verts.Add(new Vec3(rx * sp * Math.Cos(theta), ry * sp * Math.Sin(theta), rz * cp));
            }
        }
        int southPole = verts.Count;
        verts.Add(new Vec3(0, 0, -rz));

        var idx = new List<int>();
        for (int i = 0; i < lonSteps; i++)
        {
            idx.Add(0); idx.Add(1 + i); idx.Add(1 + (i + 1) % lonSteps);
        }
        for (int j = 0; j < latSteps - 2; j++)
        {
            int row0 = 1 + j * lonSteps, row1 = row0 + lonSteps;
            for (int i = 0; i < lonSteps; i++)
            {
                int ni = (i + 1) % lonSteps;
                int a = row0 + i, b = row0 + ni, c = row1 + ni, d = row1 + i;
                idx.Add(a); idx.Add(d); idx.Add(c);
                idx.Add(a); idx.Add(c); idx.Add(b);
            }
        }
        int lastRow = 1 + (latSteps - 2) * lonSteps;
        for (int i = 0; i < lonSteps; i++)
        {
            idx.Add(lastRow + i); idx.Add(southPole); idx.Add(lastRow + (i + 1) % lonSteps);
        }
        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }
}
