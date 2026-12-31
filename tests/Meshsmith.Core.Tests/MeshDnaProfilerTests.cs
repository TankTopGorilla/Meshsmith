using System.Diagnostics;
using System.Globalization;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Xunit;
using Xunit.Abstractions;

namespace Meshsmith.Core.Tests;

public sealed class MeshDnaProfilerTests(ITestOutputHelper output)
{
    // =========================================================================
    // 1. Clean CAD Meshes -> IsNoisyScan == false, Prismatic, ScanAware == false
    // =========================================================================

    [Fact]
    public void CleanCadMeshes_ProfileAsNotNoisy_AndRouteToPrismatic()
    {
        var box = BuildSubdividedBox(80.0, 50.0, 30.0, nx: 12, ny: 8, nz: 6);
        var boxProfile = MeshDnaProfiler.Profile(box);
        var boxCls = MeshModeClassifier.Classify(box);
        output.WriteLine($"Clean Box: {boxProfile.Summary}");

        Assert.False(boxProfile.IsNoisyScan);
        Assert.True(boxProfile.EstimatedNoiseMm < 1e-4, $"Expected near-zero noise on clean box, got {boxProfile.EstimatedNoiseMm}");
        Assert.True(boxProfile.EstimatedAnalyticShare >= 0.85, $"Expected high analytic share on clean box, got {boxProfile.EstimatedAnalyticShare:F3}");
        Assert.True(boxProfile.LooksCadTessellated);
        Assert.Equal(MeshTopologyClass.CleanCadPrismatic, boxProfile.TopologyClass);
        Assert.Equal(ConversionMode.Prismatic, boxCls.Mode);
        Assert.False(boxCls.ScanAware);
        Assert.NotNull(boxCls.Profile);

        var cyl = BuildCylinderMesh(radius: 20.0, height: 60.0, radialSegs: 48, axialSegs: 12);
        var cylProfile = MeshDnaProfiler.Profile(cyl);
        var cylCls = MeshModeClassifier.Classify(cyl);
        output.WriteLine($"Clean Cylinder: {cylProfile.Summary}");

        Assert.False(cylProfile.IsNoisyScan);
        Assert.True(cylProfile.EstimatedNoiseMm < 1e-3, $"Smooth cylinder sagitta must not register as noise, got {cylProfile.EstimatedNoiseMm}");
        Assert.True(cylProfile.EstimatedAnalyticShare >= 0.85, $"Expected high analytic share on cylinder, got {cylProfile.EstimatedAnalyticShare:F3}");
        Assert.Equal(ConversionMode.Prismatic, cylCls.Mode);
        Assert.False(cylCls.ScanAware);

        var barbed = Issue1RegressionTests.BuildBarbedHoseFittingMesh(radialSegments: 48);
        var barbedProfile = MeshDnaProfiler.Profile(barbed);
        var barbedCls = MeshModeClassifier.Classify(barbed);
        output.WriteLine($"Clean Barbed Fitting: {barbedProfile.Summary}");

        Assert.False(barbedProfile.IsNoisyScan);
        Assert.True(barbedProfile.EstimatedAnalyticShare >= 0.80, $"Expected high analytic share on barbed fitting, got {barbedProfile.EstimatedAnalyticShare:F3}");
        Assert.Equal(ConversionMode.Prismatic, barbedCls.Mode);
        Assert.False(barbedCls.ScanAware);

        var razor = Issue1RegressionTests.BuildRazor5BodyMesh();
        var razorProfile = MeshDnaProfiler.Profile(razor);
        var razorCls = MeshModeClassifier.Classify(razor);
        output.WriteLine($"Clean Razor5-Body: {razorProfile.Summary}");

        Assert.False(razorProfile.IsNoisyScan);
        Assert.Equal(ConversionMode.Prismatic, razorCls.Mode);
        Assert.False(razorCls.ScanAware);
    }

    // =========================================================================
    // 2. Noisy Mechanical Scans -> IsNoisyScan == true, Prismatic + ScanAware
    // =========================================================================

    [Fact]
    public void NoisyMechanicalScans_DetectNoise_AndRouteToScanAwarePrismatic()
    {
        var cleanBox = BuildSubdividedBox(80.0, 50.0, 30.0, nx: 18, ny: 12, nz: 8);
        var noisyBox = AddDeterministicNormalNoise(cleanBox, amplitudeMm: 0.08, seed: 0x1020304050607081UL);

        var boxProfile = MeshDnaProfiler.Profile(noisyBox);
        var boxCls = MeshModeClassifier.Classify(noisyBox);
        output.WriteLine($"Noisy Box: {boxProfile.Summary}");

        Assert.True(boxProfile.IsNoisyScan, $"Expected IsNoisyScan=true on noisy box ({boxProfile.Summary})");
        Assert.True(boxProfile.EstimatedNoiseMm > 0.01, $"Expected EstimatedNoiseMm > 0.01, got {boxProfile.EstimatedNoiseMm}");
        Assert.True(boxProfile.NoiseRatio >= 1.5e-4, $"Expected NoiseRatio >= 1.5e-4, got {boxProfile.NoiseRatio}");
        Assert.True(boxProfile.EstimatedAnalyticShare >= 0.78, $"Expected >= 0.78 analytic share on noisy box, got {boxProfile.EstimatedAnalyticShare:F3}");
        Assert.Equal(MeshTopologyClass.NoisyMechanicalScan, boxProfile.TopologyClass);
        Assert.Equal(ConversionMode.Prismatic, boxCls.Mode);
        Assert.True(boxCls.ScanAware);

        // Noisy flange + cylinder mechanical scan
        var cleanFlangeCyl = MergeMeshes(
            BuildSubdividedBox(80.0, 60.0, 10.0, nx: 16, ny: 12, nz: 4),
            TranslateMesh(BuildCylinderMesh(radius: 16.0, height: 45.0, radialSegs: 40, axialSegs: 14), new Vec3(0, 0, 10.0)));
        var noisyFlangeCyl = AddDeterministicNormalNoise(cleanFlangeCyl, amplitudeMm: 0.08, seed: 0xABCDEF0123456789UL);

        var fcProfile = MeshDnaProfiler.Profile(noisyFlangeCyl);
        var fcCls = MeshModeClassifier.Classify(noisyFlangeCyl);
        output.WriteLine($"Noisy Flange+Cylinder: {fcProfile.Summary}");

        Assert.True(fcProfile.IsNoisyScan, $"Expected IsNoisyScan=true on noisy flange+cyl ({fcProfile.Summary})");
        Assert.True(fcProfile.EstimatedNoiseMm > 0.01);
        Assert.True(fcProfile.EstimatedAnalyticShare >= 0.78, $"Expected >= 0.78 analytic share on noisy flange+cyl, got {fcProfile.EstimatedAnalyticShare:F3}");
        Assert.Equal(ConversionMode.Prismatic, fcCls.Mode);
        Assert.True(fcCls.ScanAware);
    }

    // =========================================================================
    // 3. Mixed Mechanical + Organic Cast Hybrid Part (Clean & Noisy) -> Hybrid
    // =========================================================================

    [Fact]
    public void MixedHybridBracket_CleanAndNoisy_RoutesToHybrid()
    {
        // Flag_Pole_2_Scan archetype: planar mounting flange + 2 cylindrical bores/sockets + smooth organic cast body
        var cleanHybrid = BuildHybridBracketFixture();
        var cleanProfile = MeshDnaProfiler.Profile(cleanHybrid);
        var cleanCls = MeshModeClassifier.Classify(cleanHybrid);
        output.WriteLine($"Clean Hybrid Bracket: {cleanProfile.Summary}");

        Assert.False(cleanProfile.IsNoisyScan);
        Assert.InRange(cleanProfile.EstimatedAnalyticShare, 0.18, 0.779);
        Assert.Equal(MeshTopologyClass.MixedHybridPart, cleanProfile.TopologyClass);
        Assert.Equal(ConversionMode.Hybrid, cleanCls.Mode);
        Assert.False(cleanCls.ScanAware);

        var noisyHybrid = AddDeterministicNormalNoise(cleanHybrid, amplitudeMm: 0.08, seed: 0x778899AABBCCDDEEUL);
        var noisyProfile = MeshDnaProfiler.Profile(noisyHybrid);
        var noisyCls = MeshModeClassifier.Classify(noisyHybrid);
        output.WriteLine($"Noisy Hybrid Bracket: {noisyProfile.Summary}");

        Assert.True(noisyProfile.IsNoisyScan, $"Expected IsNoisyScan=true on noisy hybrid bracket ({noisyProfile.Summary})");
        Assert.InRange(noisyProfile.EstimatedAnalyticShare, 0.18, 0.779);
        Assert.Equal(MeshTopologyClass.MixedHybridPart, noisyProfile.TopologyClass);
        Assert.Equal(ConversionMode.Hybrid, noisyCls.Mode);
        Assert.True(noisyCls.ScanAware);
    }

    // =========================================================================
    // 4. Organic Blob & Curved Automotive Sheets (Open & Closed Thin-Wall) -> Freeform
    // =========================================================================

    [Fact]
    public void OrganicAndAutomotiveSheets_RouteToFreeform()
    {
        var organic = BuildOrganicBlob(radius: 45.0, latSteps: 24, lonSteps: 48, amplitude: 6.0);
        var orgProfile = MeshDnaProfiler.Profile(organic);
        var orgCls = MeshModeClassifier.Classify(organic);
        output.WriteLine($"Clean Organic Blob: {orgProfile.Summary}");

        Assert.False(orgProfile.IsNoisyScan, $"Clean smooth organic blob must not be flagged noisy ({orgProfile.Summary})");
        Assert.True(orgProfile.EstimatedAnalyticShare < 0.18, $"Organic blob analytic share too high: {orgProfile.EstimatedAnalyticShare:F3}");
        Assert.Equal(MeshTopologyClass.OrganicFreeform, orgProfile.TopologyClass);
        Assert.Equal(ConversionMode.Freeform, orgCls.Mode);

        // Open curved automotive bumper-like sheet
        var openSheet = BuildOpenCurvedAutomotiveSheet(width: 600.0, height: 240.0, nx: 40, ny: 24);
        var sheetProfile = MeshDnaProfiler.Profile(openSheet);
        var sheetCls = MeshModeClassifier.Classify(openSheet);
        output.WriteLine($"Open Curved Sheet: {sheetProfile.Summary}");

        Assert.True(sheetProfile.OpenEdgeRatio > 0.003);
        Assert.True(sheetProfile.IsThinWallCandidate, $"Expected thin-wall candidate on open curved automotive sheet ({sheetProfile.Summary})");
        Assert.Equal(MeshTopologyClass.ThinWallShell, sheetProfile.TopologyClass);
        Assert.Equal(ConversionMode.Freeform, sheetCls.Mode);

        // Closed thin-walled curved automotive shell (S13 bumper archetype: ~3 mm wall on ~600 mm span)
        var thinWallBumper = BuildClosedThinWallCurvedShell(width: 600.0, height: 240.0, thickness: 3.0, nx: 36, ny: 20);
        var twProfile = MeshDnaProfiler.Profile(thinWallBumper);
        var twCls = MeshModeClassifier.Classify(thinWallBumper);
        output.WriteLine($"Closed Thin-Wall Shell: {twProfile.Summary}");

        Assert.True(twProfile.OpenEdgeRatio < 0.005);
        Assert.True(twProfile.IsThinWallCandidate, $"Expected thin-wall candidate on closed thin-wall curved shell ({twProfile.Summary})");
        Assert.Equal(MeshTopologyClass.ThinWallShell, twProfile.TopologyClass);
        Assert.Equal(ConversionMode.Freeform, twCls.Mode);
    }

    // =========================================================================
    // 5. Dense Mesh Performance (< 0.5 s on > 60k and 250k+ triangle meshes)
    // =========================================================================

    [Fact]
    public void DenseMeshes_65kAnd250kTriangles_ProfileUnderHalfSecond()
    {
        // Warm up JIT once on a tiny mesh so timings measure pure algorithmic throughput
        _ = MeshDnaProfiler.Profile(BuildSubdividedBox(10, 10, 10, 2, 2, 2));

        // 1. 65,536-triangle dense organic blob
        var organic65k = BuildOrganicBlob(radius: 50.0, latSteps: 128, lonSteps: 256, amplitude: 7.0);
        Assert.True(organic65k.TriangleCount > 60_000, $"Expected > 60k tris, got {organic65k.TriangleCount}");

        var sw65 = Stopwatch.StartNew();
        var prof65 = MeshDnaProfiler.Profile(organic65k);
        sw65.Stop();
        var cls65 = MeshModeClassifier.Classify(organic65k);
        output.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"Dense Organic ({organic65k.TriangleCount} tris): {sw65.Elapsed.TotalMilliseconds:F1} ms | {prof65.Summary}"));

        Assert.True(sw65.Elapsed.TotalSeconds < 0.5, $"65k profile took {sw65.Elapsed.TotalSeconds:F3}s (limit < 0.5s)");
        Assert.Equal(ConversionMode.Freeform, cls65.Mode);
        Assert.True(prof65.EstimatedAnalyticShare < 0.18);

        // 2. 262,144-triangle dense subdivided CAD box (6 faces * 148 * 148 * 2 = 262,848 tris)
        var box260k = BuildSubdividedBox(120.0, 80.0, 60.0, nx: 148, ny: 148, nz: 148);
        Assert.True(box260k.TriangleCount >= 250_000, $"Expected >= 250k tris, got {box260k.TriangleCount}");

        var sw260 = Stopwatch.StartNew();
        var prof260 = MeshDnaProfiler.Profile(box260k);
        sw260.Stop();
        var cls260 = MeshModeClassifier.Classify(box260k);
        output.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"Dense CAD Box ({box260k.TriangleCount} tris): {sw260.Elapsed.TotalMilliseconds:F1} ms | {prof260.Summary}"));

        Assert.True(sw260.Elapsed.TotalSeconds < 0.5, $"260k profile took {sw260.Elapsed.TotalSeconds:F3}s (limit < 0.5s)");
        Assert.False(prof260.IsNoisyScan);
        Assert.True(prof260.EstimatedAnalyticShare >= 0.80, $"Expected >= 0.80 analytic share on 260k CAD box, got {prof260.EstimatedAnalyticShare:F3}");
        Assert.Equal(ConversionMode.Prismatic, cls260.Mode);

        // 3. 262,144-triangle dense organic blob (verifies stratified path stays < 0.5s and Freeform)
        var organic260k = BuildOrganicBlob(radius: 60.0, latSteps: 256, lonSteps: 512, amplitude: 8.0);
        Assert.True(organic260k.TriangleCount >= 250_000, $"Expected >= 250k tris, got {organic260k.TriangleCount}");

        var swOrg260 = Stopwatch.StartNew();
        var profOrg260 = MeshDnaProfiler.Profile(organic260k);
        swOrg260.Stop();
        output.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"Dense Organic ({organic260k.TriangleCount} tris): {swOrg260.Elapsed.TotalMilliseconds:F1} ms | {profOrg260.Summary}"));

        Assert.True(swOrg260.Elapsed.TotalSeconds < 0.5, $"260k organic profile took {swOrg260.Elapsed.TotalSeconds:F3}s (limit < 0.5s)");
        Assert.True(profOrg260.EstimatedAnalyticShare < 0.18);
        Assert.Equal(MeshTopologyClass.OrganicFreeform, profOrg260.TopologyClass);

        // 4. 1,048,576-triangle synthetic mesh (1M+ tris) -> strictly < 0.3 s in Release!
        var organic1M = BuildOrganicBlob(radius: 80.0, latSteps: 512, lonSteps: 1024, amplitude: 9.0);
        Assert.True(organic1M.TriangleCount >= 1_000_000, $"Expected >= 1M tris, got {organic1M.TriangleCount}");

        var sw1M = Stopwatch.StartNew();
        var prof1M = MeshDnaProfiler.Profile(organic1M);
        sw1M.Stop();
        output.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"Dense Organic ({organic1M.TriangleCount} tris): {sw1M.Elapsed.TotalMilliseconds:F1} ms | {prof1M.Summary}"));

        Assert.True(sw1M.Elapsed.TotalSeconds < 0.3, $"1M-tri profile took {sw1M.Elapsed.TotalSeconds:F3}s (limit < 0.3s)");
        Assert.True(prof1M.EstimatedAnalyticShare < 0.18);
        Assert.True(prof1M.DoublyCurvedSmoothShare >= 0.50, $"Expected tessellation-invariant dc >= 0.50 on 1M organic, got {prof1M.DoublyCurvedSmoothShare:F3}");
        Assert.Equal(MeshTopologyClass.OrganicFreeform, prof1M.TopologyClass);
    }

    // =========================================================================
    // 6. Real Benchmark Scan Check (S13 if present) + Determinism + Cancellation
    // =========================================================================

    [Fact]
    public void Determinism_NonManifoldDetection_And_Cancellation()
    {
        var hybrid = BuildHybridBracketFixture();
        var p1 = MeshDnaProfiler.Profile(hybrid);
        var p2 = MeshDnaProfiler.Profile(hybrid);
        Assert.Equal(p1, p2);

        // Non-manifold fin attached to an edge -> HasNonManifoldDefect == true
        var box = BuildSubdividedBox(20, 20, 20, 2, 2, 2);
        var nmVerts = new Vec3[box.Vertices.Length + 1];
        Array.Copy(box.Vertices, nmVerts, box.Vertices.Length);
        nmVerts[^1] = new Vec3(5, 5, 30);
        var nmIdx = new int[box.Indices.Length + 3];
        Array.Copy(box.Indices, nmIdx, box.Indices.Length);
        nmIdx[^3] = box.Indices[0];
        nmIdx[^2] = box.Indices[1];
        nmIdx[^1] = nmVerts.Length - 1;
        var nmMesh = new MeshData { Vertices = nmVerts, Indices = nmIdx };
        Assert.True(MeshDnaProfiler.Profile(nmMesh).HasNonManifoldDefect);

        // Cancellation honored immediately
        using var cts = new CancellationTokenSource();
        cts.Cancel();
        Assert.Throws<OperationCanceledException>(() => MeshDnaProfiler.Profile(hybrid, cts.Token));
    }

    [Fact]
    public void SeamlessHybridPart_DenseNoisyHybrid_And_TurkishLocaleInvariant()
    {
        // 1. Single connected watertight seamless hybrid part (flat bottom + flat perimeter walls +
        //    flat outer mounting flange wings smoothly transitioning into a tall doubly-curved organic
        //    sculpted cast dome in the center, plus 2 cylindrical bosses) — exercises mixed-region RANSAC probe.
        var seamless = BuildSeamlessHybridPart();
        var sProf = MeshDnaProfiler.Profile(seamless);
        var sCls = MeshModeClassifier.Classify(seamless);
        output.WriteLine($"Seamless Hybrid (clean): {sProf.Summary}");
        Assert.False(sProf.IsNoisyScan);
        Assert.InRange(sProf.EstimatedAnalyticShare, 0.18, 0.779);
        Assert.Equal(ConversionMode.Hybrid, sCls.Mode);

        var noisySeamless = AddDeterministicNormalNoise(seamless, amplitudeMm: 0.08, seed: 0x33445566778899AAUL);
        var nsProf = MeshDnaProfiler.Profile(noisySeamless);
        var nsCls = MeshModeClassifier.Classify(noisySeamless);
        output.WriteLine($"Seamless Hybrid (noisy): {nsProf.Summary}");
        Assert.True(nsProf.IsNoisyScan);
        Assert.InRange(nsProf.EstimatedAnalyticShare, 0.18, 0.779);
        Assert.Equal(ConversionMode.Hybrid, nsCls.Mode);
        Assert.True(nsCls.ScanAware);

        // 2. Dense noisy hybrid scan (> 40,000 tris -> exercises ScanStratified + EstimateAnalyticShareStratified)
        var denseHybrid = BuildDenseHybridBracketFixture();
        Assert.True(denseHybrid.TriangleCount > 40_000, $"Expected > 40k tris, got {denseHybrid.TriangleCount}");
        var noisyDenseHybrid = AddDeterministicNormalNoise(denseHybrid, amplitudeMm: 0.08, seed: 0x9988776655443322UL);
        var swDense = Stopwatch.StartNew();
        var dhProf = MeshDnaProfiler.Profile(noisyDenseHybrid);
        swDense.Stop();
        var dhCls = MeshModeClassifier.Classify(noisyDenseHybrid);
        output.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"Dense Noisy Hybrid ({noisyDenseHybrid.TriangleCount} tris): {swDense.Elapsed.TotalMilliseconds:F1} ms | {dhProf.Summary}"));

        Assert.True(swDense.Elapsed.TotalSeconds < 0.5, $"Dense noisy hybrid took {swDense.Elapsed.TotalSeconds:F3}s");
        Assert.True(dhProf.IsNoisyScan, $"Expected IsNoisyScan=true on dense noisy hybrid ({dhProf.Summary})");
        Assert.InRange(dhProf.EstimatedAnalyticShare, 0.18, 0.779);
        Assert.Equal(ConversionMode.Hybrid, dhCls.Mode);
        Assert.True(dhCls.ScanAware);

        // 3. Turkish locale (tr-TR) invariant-culture check: no decimal commas in Summary or Reason
        var prevCulture = CultureInfo.CurrentCulture;
        try
        {
            CultureInfo.CurrentCulture = new CultureInfo("tr-TR");
            var trProf = MeshDnaProfiler.Profile(noisySeamless);
            var trCls = MeshModeClassifier.Classify(noisySeamless);
            Assert.Equal(nsProf.Summary, trProf.Summary);
            Assert.Equal(nsCls.Reason, trCls.Reason);
            Assert.DoesNotContain(",0%", trProf.Summary);
            Assert.Contains(".", trProf.Summary);
            Assert.Contains(".", trCls.Reason);
        }
        finally
        {
            CultureInfo.CurrentCulture = prevCulture;
        }

        // 4. Real S13 automotive bumper scan (if present on disk): must route to Freeform & ThinWallShell fast
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        string? root = null;
        while (dir is not null)
        {
            if (File.Exists(Path.Combine(dir.FullName, "Meshsmith.slnx"))) { root = dir.FullName; break; }
            dir = dir.Parent;
        }
        if (root is not null)
        {
            string s13 = Path.Combine(root, "benchmarks", "scans", "S13_Custom_Bumper.stl");
            if (File.Exists(s13))
            {
                var s13Mesh = MeshWelder.Weld(StlReader.Read(s13), 1e-4);
                var swS13 = Stopwatch.StartNew();
                var s13Prof = MeshDnaProfiler.Profile(s13Mesh);
                swS13.Stop();
                var s13Cls = MeshModeClassifier.Classify(s13Mesh);
                output.WriteLine(string.Create(CultureInfo.InvariantCulture,
                    $"S13 Bumper ({s13Mesh.TriangleCount} tris): {swS13.Elapsed.TotalMilliseconds:F1} ms | {s13Prof.Summary}"));
                Assert.True(swS13.Elapsed.TotalSeconds < 0.5);
                Assert.True(s13Prof.IsThinWallCandidate, $"Expected S13 bumper to flag IsThinWallCandidate ({s13Prof.Summary})");
                Assert.Equal(MeshTopologyClass.ThinWallShell, s13Prof.TopologyClass);
                Assert.Equal(ConversionMode.Freeform, s13Cls.Mode);
            }
        }
    }

    // =========================================================================
    // Deterministic Synthetic Geometry Builders
    // =========================================================================

    private static MeshData BuildSubdividedBox(double lx, double ly, double lz, int nx, int ny, int nz)
    {
        var verts = new List<Vec3>();
        var idx = new List<int>();
        var vertMap = new Dictionary<(int, int, int), int>();

        int GetVert(int ix, int iy, int iz)
        {
            var key = (ix, iy, iz);
            if (!vertMap.TryGetValue(key, out int id))
            {
                id = verts.Count;
                vertMap[key] = id;
                verts.Add(new Vec3(
                    -0.5 * lx + lx * ix / nx,
                    -0.5 * ly + ly * iy / ny,
                    lz * iz / nz));
            }
            return id;
        }

        void AddQuad(int a, int b, int c, int d)
        {
            idx.Add(a); idx.Add(b); idx.Add(c);
            idx.Add(a); idx.Add(c); idx.Add(d);
        }

        // Bottom (z=0, -Z) & Top (z=nz, +Z)
        for (int iy = 0; iy < ny; iy++)
        for (int ix = 0; ix < nx; ix++)
        {
            AddQuad(GetVert(ix, iy, 0), GetVert(ix, iy + 1, 0), GetVert(ix + 1, iy + 1, 0), GetVert(ix + 1, iy, 0));
            AddQuad(GetVert(ix, iy, nz), GetVert(ix + 1, iy, nz), GetVert(ix + 1, iy + 1, nz), GetVert(ix, iy + 1, nz));
        }

        // -Y & +Y faces
        for (int iz = 0; iz < nz; iz++)
        for (int ix = 0; ix < nx; ix++)
        {
            AddQuad(GetVert(ix, 0, iz), GetVert(ix + 1, 0, iz), GetVert(ix + 1, 0, iz + 1), GetVert(ix, 0, iz + 1));
            AddQuad(GetVert(ix, ny, iz), GetVert(ix, ny, iz + 1), GetVert(ix + 1, ny, iz + 1), GetVert(ix + 1, ny, iz));
        }

        // -X & +X faces
        for (int iz = 0; iz < nz; iz++)
        for (int iy = 0; iy < ny; iy++)
        {
            AddQuad(GetVert(0, iy, iz), GetVert(0, iy, iz + 1), GetVert(0, iy + 1, iz + 1), GetVert(0, iy + 1, iz));
            AddQuad(GetVert(nx, iy, iz), GetVert(nx, iy + 1, iz), GetVert(nx, iy + 1, iz + 1), GetVert(nx, iy, iz + 1));
        }

        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }

    private static MeshData BuildCylinderMesh(double radius, double height, int radialSegs, int axialSegs)
    {
        var verts = new List<Vec3>();
        var idx = new List<int>();

        int botCenter = 0;
        verts.Add(new Vec3(0, 0, 0));
        int topCenter = 1;
        verts.Add(new Vec3(0, 0, height));

        int ringBase = 2;
        for (int iz = 0; iz <= axialSegs; iz++)
        {
            double z = height * iz / axialSegs;
            for (int i = 0; i < radialSegs; i++)
            {
                double a = 2.0 * Math.PI * i / radialSegs;
                verts.Add(new Vec3(radius * Math.Cos(a), radius * Math.Sin(a), z));
            }
        }

        // Bottom cap (-Z)
        for (int i = 0; i < radialSegs; i++)
        {
            int ni = (i + 1) % radialSegs;
            idx.Add(botCenter); idx.Add(ringBase + ni); idx.Add(ringBase + i);
        }
        // Top cap (+Z)
        int topRing = ringBase + axialSegs * radialSegs;
        for (int i = 0; i < radialSegs; i++)
        {
            int ni = (i + 1) % radialSegs;
            idx.Add(topCenter); idx.Add(topRing + i); idx.Add(topRing + ni);
        }
        // Lateral wall
        for (int iz = 0; iz < axialSegs; iz++)
        {
            int r0 = ringBase + iz * radialSegs;
            int r1 = r0 + radialSegs;
            for (int i = 0; i < radialSegs; i++)
            {
                int ni = (i + 1) % radialSegs;
                idx.Add(r0 + i); idx.Add(r0 + ni); idx.Add(r1 + ni);
                idx.Add(r0 + i); idx.Add(r1 + ni); idx.Add(r1 + i);
            }
        }

        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }

    private static MeshData BuildOrganicBlob(double radius, int latSteps, int lonSteps, double amplitude)
    {
        double R(double phi, double theta) =>
            radius + amplitude * Math.Sin(3.0 * theta) * Math.Sin(2.0 * phi)
                   + 0.4 * amplitude * Math.Cos(2.0 * theta + phi) * Math.Sin(phi);

        var verts = new List<Vec3> { new(0, 0, R(0, 0)) };
        for (int j = 1; j < latSteps; j++)
        {
            double phi = Math.PI * j / latSteps;
            double sp = Math.Sin(phi), cp = Math.Cos(phi);
            for (int i = 0; i < lonSteps; i++)
            {
                double theta = 2.0 * Math.PI * i / lonSteps;
                double r = R(phi, theta);
                verts.Add(new Vec3(r * sp * Math.Cos(theta), r * sp * Math.Sin(theta), r * cp));
            }
        }
        int south = verts.Count;
        verts.Add(new Vec3(0, 0, -R(Math.PI, 0)));

        var idx = new List<int>();
        for (int i = 0; i < lonSteps; i++) { idx.Add(0); idx.Add(1 + i); idx.Add(1 + (i + 1) % lonSteps); }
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
        for (int i = 0; i < lonSteps; i++) { idx.Add(last + i); idx.Add(south); idx.Add(last + (i + 1) % lonSteps); }

        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }

    /// <summary>
    /// Flag_Pole-style hybrid bracket fixture: planar mounting flange (~26% area) +
    /// two cylindrical bosses/bores (~17% area) + smooth doubly-curved sculpted organic cast body (~57% area).
    /// </summary>
    private static MeshData BuildHybridBracketFixture()
    {
        var flange = BuildSubdividedBox(64.0, 42.0, 6.0, nx: 14, ny: 10, nz: 3);
        var bore1 = TranslateMesh(BuildCylinderMesh(radius: 8.0, height: 28.0, radialSegs: 32, axialSegs: 10), new Vec3(-22.0, 0.0, 6.0));
        var bore2 = TranslateMesh(BuildCylinderMesh(radius: 8.0, height: 28.0, radialSegs: 32, axialSegs: 10), new Vec3(22.0, 0.0, 6.0));
        var castBody = TranslateMesh(BuildOrganicBlob(radius: 32.0, latSteps: 24, lonSteps: 48, amplitude: 6.5), new Vec3(0.0, 0.0, 38.0));
        return MergeMeshes(flange, bore1, bore2, castBody);
    }

    private static MeshData BuildDenseHybridBracketFixture()
    {
        var flange = BuildSubdividedBox(64.0, 42.0, 6.0, nx: 48, ny: 32, nz: 8);
        var bore1 = TranslateMesh(BuildCylinderMesh(radius: 8.0, height: 28.0, radialSegs: 80, axialSegs: 32), new Vec3(-22.0, 0.0, 6.0));
        var bore2 = TranslateMesh(BuildCylinderMesh(radius: 8.0, height: 28.0, radialSegs: 80, axialSegs: 32), new Vec3(22.0, 0.0, 6.0));
        var castBody = TranslateMesh(BuildOrganicBlob(radius: 32.0, latSteps: 80, lonSteps: 160, amplitude: 6.5), new Vec3(0.0, 0.0, 38.0));
        return MergeMeshes(flange, bore1, bore2, castBody);
    }

    /// <summary>
    /// Single connected watertight mesh whose planar mounting wings blend smoothly (C1 tangent,
    /// no sharp crease) into a sculpted doubly-curved organic cast web, paired with two cylindrical bosses.
    /// </summary>
    private static MeshData BuildSeamlessHybridPart()
    {
        const double lx = 80.0, ly = 50.0, baseZ = 4.0;
        const int nx = 44, ny = 28;
        int cols = nx + 1;
        int nGrid = (nx + 1) * (ny + 1);
        var verts = new Vec3[2 * nGrid];

        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            double u = (double)i / nx; // 0..1
            double v = (double)j / ny; // 0..1
            double x = (u - 0.5) * lx;
            double y = (v - 0.5) * ly;

            // Smooth C1 sculpted cast organic hood over [0.14..0.86] x [0.06..0.94],
            // blending seamlessly with zero sharp crease into flat planar mounting flange wings!
            double bx = 0.0, by = 0.0;
            if (u > 0.14 && u < 0.86)
            {
                double tu = (u - 0.14) / 0.72;
                double s = Math.Sin(Math.PI * tu);
                bx = s * s;
            }
            if (v > 0.06 && v < 0.94)
            {
                double tv = (v - 0.06) / 0.88;
                double s = Math.Sin(Math.PI * tv);
                by = s * s;
            }
            double zTop = baseZ + 78.0 * bx * by * (1.0 + 0.45 * Math.Sin(6.0 * Math.PI * u) * Math.Cos(4.0 * Math.PI * v));

            int id = j * cols + i;
            verts[id] = new Vec3(x, y, 0.0);
            verts[nGrid + id] = new Vec3(x, y, zTop);
        }

        var idx = new List<int>();
        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            int a = j * cols + i, b = a + 1, c = a + cols + 1, d = a + cols;
            idx.Add(a); idx.Add(c); idx.Add(b);
            idx.Add(a); idx.Add(d); idx.Add(c);
            int ta = nGrid + a, tb = nGrid + b, tc = nGrid + c, td = nGrid + d;
            idx.Add(ta); idx.Add(tb); idx.Add(tc);
            idx.Add(ta); idx.Add(tc); idx.Add(td);
        }

        void AddWall(int b0, int b1)
        {
            int t0 = nGrid + b0, t1 = nGrid + b1;
            idx.Add(b0); idx.Add(b1); idx.Add(t1);
            idx.Add(b0); idx.Add(t1); idx.Add(t0);
        }
        for (int i = 0; i < nx; i++) AddWall(i, i + 1);
        for (int j = 0; j < ny; j++) AddWall(j * cols + nx, (j + 1) * cols + nx);
        for (int i = nx; i > 0; i--) AddWall(ny * cols + i, ny * cols + i - 1);
        for (int j = ny; j > 0; j--) AddWall(j * cols, (j - 1) * cols);

        var basePart = new MeshData { Vertices = verts, Indices = idx.ToArray() };
        var boss1 = TranslateMesh(BuildCylinderMesh(radius: 6.5, height: 18.0, radialSegs: 32, axialSegs: 8), new Vec3(-34.0, 0.0, baseZ));
        var boss2 = TranslateMesh(BuildCylinderMesh(radius: 6.5, height: 18.0, radialSegs: 32, axialSegs: 8), new Vec3(34.0, 0.0, baseZ));
        return MergeMeshes(basePart, boss1, boss2);
    }

    private static MeshData BuildOpenCurvedAutomotiveSheet(double width, double height, int nx, int ny)
    {
        int cols = nx + 1;
        var verts = new Vec3[(nx + 1) * (ny + 1)];
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            double u = (double)i / nx - 0.5;
            double v = (double)j / ny - 0.5;
            double x = u * width;
            double y = v * height;
            double z = 80.0 * Math.Cos(u * 2.4) * Math.Cos(v * 1.8)
                     + 22.0 * Math.Sin(u * 5.0) * Math.Cos(v * 3.0)
                     + 12.0 * Math.Cos(u * 3.0 + v * 4.0);
            verts[j * cols + i] = new Vec3(x, y, z);
        }

        var idx = new List<int>(nx * ny * 6);
        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            int a = j * cols + i, b = a + 1, c = a + cols + 1, d = a + cols;
            idx.Add(a); idx.Add(b); idx.Add(c);
            idx.Add(a); idx.Add(c); idx.Add(d);
        }

        return new MeshData { Vertices = verts, Indices = idx.ToArray() };
    }

    private static MeshData BuildClosedThinWallCurvedShell(double width, double height, double thickness, int nx, int ny)
    {
        int cols = nx + 1;
        int nGrid = (nx + 1) * (ny + 1);
        var outer = new Vec3[nGrid];

        double Z(double u, double v) =>
            80.0 * Math.Cos(u * 2.4) * Math.Cos(v * 1.8)
            + 22.0 * Math.Sin(u * 5.0) * Math.Cos(v * 3.0)
            + 12.0 * Math.Cos(u * 3.0 + v * 4.0);

        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            double u = (double)i / nx - 0.5;
            double v = (double)j / ny - 0.5;
            outer[j * cols + i] = new Vec3(u * width, v * height, Z(u, v));
        }

        // Estimate smooth surface normal at each outer grid node and offset inward by thickness
        var verts = new Vec3[2 * nGrid];
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            int id = j * cols + i;
            int i0 = Math.Max(0, i - 1), i1 = Math.Min(nx, i + 1);
            int j0 = Math.Max(0, j - 1), j1 = Math.Min(ny, j + 1);
            var du = outer[j * cols + i1] - outer[j * cols + i0];
            var dv = outer[j1 * cols + i] - outer[j0 * cols + i];
            var n = Vec3.Cross(du, dv).Normalized();
            verts[id] = outer[id];
            verts[nGrid + id] = outer[id] - n * thickness;
        }

        var idx = new List<int>(nx * ny * 12 + (nx + ny) * 12);
        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            int a = j * cols + i, b = a + 1, c = a + cols + 1, d = a + cols;
            // Outer skin (+n)
            idx.Add(a); idx.Add(b); idx.Add(c);
            idx.Add(a); idx.Add(c); idx.Add(d);
            // Inner skin (-n)
            int ia = nGrid + a, ib = nGrid + b, ic = nGrid + c, id2 = nGrid + d;
            idx.Add(ia); idx.Add(ic); idx.Add(ib);
            idx.Add(ia); idx.Add(id2); idx.Add(ic);
        }

        void AddRim(int o0, int o1)
        {
            int i0 = nGrid + o0, i1 = nGrid + o1;
            idx.Add(o0); idx.Add(i0); idx.Add(i1);
            idx.Add(o0); idx.Add(i1); idx.Add(o1);
        }
        for (int i = 0; i < nx; i++) AddRim(i, i + 1);
        for (int j = 0; j < ny; j++) AddRim(j * cols + nx, (j + 1) * cols + nx);
        for (int i = nx; i > 0; i--) AddRim(ny * cols + i, ny * cols + i - 1);
        for (int j = ny; j > 0; j--) AddRim(j * cols, (j - 1) * cols);

        return new MeshData { Vertices = verts, Indices = idx.ToArray() };
    }

    private static MeshData AddDeterministicNormalNoise(MeshData mesh, double amplitudeMm, ulong seed)
    {
        var vNorm = new Vec3[mesh.Vertices.Length];
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            int ia = mesh.Indices[t * 3], ib = mesh.Indices[t * 3 + 1], ic = mesh.Indices[t * 3 + 2];
            var cr = Vec3.Cross(mesh.Vertices[ib] - mesh.Vertices[ia], mesh.Vertices[ic] - mesh.Vertices[ia]);
            vNorm[ia] += cr; vNorm[ib] += cr; vNorm[ic] += cr;
        }

        ulong state = seed == 0 ? 0x9E3779B97F4A7C15UL : seed;
        double NextSigned()
        {
            state ^= state >> 12;
            state ^= state << 25;
            state ^= state >> 27;
            ulong next = state * 2685821657736338717UL;
            double u = (next >> 11) * (1.0 / (1UL << 53)); // [0, 1)
            return 2.0 * u - 1.0;
        }

        var noisyVerts = new Vec3[mesh.Vertices.Length];
        for (int v = 0; v < mesh.Vertices.Length; v++)
        {
            var n = vNorm[v].Normalized();
            if (n.Length < 0.5) n = new Vec3(0, 0, 1);
            double jitter = amplitudeMm * NextSigned();
            noisyVerts[v] = mesh.Vertices[v] + n * jitter;
        }

        return new MeshData { Vertices = noisyVerts, Indices = (int[])mesh.Indices.Clone() };
    }

    private static MeshData TranslateMesh(MeshData mesh, Vec3 offset)
    {
        var verts = new Vec3[mesh.Vertices.Length];
        for (int i = 0; i < verts.Length; i++) verts[i] = mesh.Vertices[i] + offset;
        return new MeshData { Vertices = verts, Indices = (int[])mesh.Indices.Clone() };
    }

    private static MeshData MergeMeshes(params MeshData[] meshes)
    {
        int totalV = 0, totalI = 0;
        foreach (var m in meshes) { totalV += m.Vertices.Length; totalI += m.Indices.Length; }

        var verts = new Vec3[totalV];
        var idx = new int[totalI];
        int vOff = 0, iOff = 0;
        foreach (var m in meshes)
        {
            Array.Copy(m.Vertices, 0, verts, vOff, m.Vertices.Length);
            for (int k = 0; k < m.Indices.Length; k++)
                idx[iOff + k] = m.Indices[k] + vOff;
            vOff += m.Vertices.Length;
            iOff += m.Indices.Length;
        }

        return new MeshData { Vertices = verts, Indices = idx };
    }
}
