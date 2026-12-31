using System.Diagnostics;
using System.Globalization;
using System.Text.Json;
using Meshsmith.Core.Export;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Import;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Report;
using Xunit;
using Xunit.Abstractions;

namespace Meshsmith.Core.Tests;

public sealed class FlagPoleHybridScanTests(ITestOutputHelper output)
{
    private static string TempWorkDir(string prefix)
    {
        var dir = Path.Combine(Path.GetTempPath(), $"meshsmith-{prefix}-{Guid.NewGuid():N}");
        Directory.CreateDirectory(dir);
        return dir;
    }

    /// <summary>
    /// Builds a deterministic, 100% watertight, single-body manifold mechanical scan fixture modeled on
    /// <c>Flag_Pole_2_Scan</c>:
    /// <list type="bullet">
    ///   <item>Planar mounting flange base: 120 × 90 × 12 mm (bottom z=0, top z=12, 4 side walls)</item>
    ///   <item>Bore 1: Ø14 mm (R = 7.0 mm) cylindrical through-hole centered at (-44, 0)</item>
    ///   <item>Bore 2: Ø18 mm (R = 9.0 mm) cylindrical through-hole centered at (+44, 0)</item>
    ///   <item>Sculpted doubly-curved organic cast web/collar rising seamlessly from the center of the
    ///     top flange (z=12 to z≈104 mm, ~50% of total surface area)</item>
    ///   <item>Deterministic ±0.07 mm 3D scanner normal noise</item>
    /// </list>
    /// </summary>
    internal static MeshData BuildFlagPoleScanFixture(double noiseAmplitudeMm = 0.07, ulong seed = 0xF1A6901E20260001UL)
    {
        const double zBot = 0.0;
        const double zTop = 12.0;
        const int sideNy = 16;     // shared seam subdivisions along x = -28 and x = +28
        const int leftNx = 6;      // subdivisions across [-60, -28]
        const int centerNx = 8;    // subdivisions across [-28, +28]
        const int rightNx = 6;     // subdivisions across [+28, +60]
        const int wallNz = 3;      // vertical stacks on outer flange side walls
        const int boreNz = 5;      // vertical stacks inside cylindrical bores

        // Smooth sinh Y-distribution along [-45, +45] keeps bore angular steps uniform (~9-10 deg)
        // around the full 360 deg circumference while matching all 3 blocks bit-for-bit on x = +-28.
        static double SideY(int j)
        {
            double t = 2.0 * j / sideNy - 1.0;
            return 45.0 * Math.Sinh(1.8 * t) / Math.Sinh(1.8);
        }

        var rawPts = new List<Vec3>();

        void AddTri(Vec3 a, Vec3 b, Vec3 c)
        {
            rawPts.Add(a);
            rawPts.Add(b);
            rawPts.Add(c);
        }

        void AddQuad(Vec3 a, Vec3 b, Vec3 c, Vec3 d)
        {
            AddTri(a, b, c);
            AddTri(a, c, d);
        }

        // Helper: ordered CCW perimeter points around rectangle [x0, x1] x [-45, +45]
        static Vec3[] RectPerimeter(double x0, double x1, int nx, double z)
        {
            var pts = new List<Vec3>(2 * (nx + sideNy));
            for (int i = 0; i < nx; i++) pts.Add(new Vec3(x0 + (x1 - x0) * i / nx, SideY(0), z));
            for (int j = 0; j < sideNy; j++) pts.Add(new Vec3(x1, SideY(j), z));
            for (int i = 0; i < nx; i++) pts.Add(new Vec3(x1 - (x1 - x0) * i / nx, SideY(sideNy), z));
            for (int j = 0; j < sideNy; j++) pts.Add(new Vec3(x0, SideY(sideNy - j), z));
            return pts.ToArray();
        }

        // Helper: radial annular planar surface bridging an inner closed loop to a matching-count outer loop
        void AddAnnularRing(Vec3[] innerLoop, Vec3[] outerLoop, int radialRings, bool flipWinding)
        {
            int n = innerLoop.Length;
            for (int r = 0; r < radialRings; r++)
            {
                double t0 = (double)r / radialRings;
                double t1 = (double)(r + 1) / radialRings;
                for (int i = 0; i < n; i++)
                {
                    int ni = (i + 1) % n;
                    var p00 = innerLoop[i] + (outerLoop[i] - innerLoop[i]) * t0;
                    var p10 = innerLoop[ni] + (outerLoop[ni] - innerLoop[ni]) * t0;
                    var p11 = innerLoop[ni] + (outerLoop[ni] - innerLoop[ni]) * t1;
                    var p01 = innerLoop[i] + (outerLoop[i] - innerLoop[i]) * t1;
                    if (flipWinding) AddQuad(p00, p01, p11, p10);
                    else AddQuad(p00, p10, p11, p01);
                }
            }
        }

        // Helper: builds a planar flange block with a vertical cylindrical through-bore
        void AddBoreBlock(double x0, double x1, int nx, double cx, double cy, double radius)
        {
            var outerBot = RectPerimeter(x0, x1, nx, zBot);
            var outerTop = RectPerimeter(x0, x1, nx, zTop);
            int n = outerTop.Length;

            // Project each outer perimeter ray radially onto the bore circle so angles are strictly monotonic.
            var boreBot = new Vec3[n];
            var boreTop = new Vec3[n];
            for (int i = 0; i < n; i++)
            {
                double dx = outerTop[i].X - cx;
                double dy = outerTop[i].Y - cy;
                double ang = Math.Atan2(dy, dx);
                double bx = cx + radius * Math.Cos(ang);
                double by = cy + radius * Math.Sin(ang);
                boreBot[i] = new Vec3(bx, by, zBot);
                boreTop[i] = new Vec3(bx, by, zTop);
            }

            // Top face (+Z outward) & bottom face (-Z outward)
            AddAnnularRing(boreTop, outerTop, radialRings: 4, flipWinding: true);
            AddAnnularRing(boreBot, outerBot, radialRings: 4, flipWinding: false);

            // Inner cylindrical through-bore wall (normals point INWARD toward bore axis)
            for (int iz = 0; iz < boreNz; iz++)
            {
                double f0 = (double)iz / boreNz;
                double f1 = (double)(iz + 1) / boreNz;
                double z0 = zBot + (zTop - zBot) * f0;
                double z1 = zBot + (zTop - zBot) * f1;
                for (int i = 0; i < n; i++)
                {
                    int ni = (i + 1) % n;
                    var a = new Vec3(boreBot[i].X, boreBot[i].Y, z0);
                    var b = new Vec3(boreBot[ni].X, boreBot[ni].Y, z0);
                    var c = new Vec3(boreBot[ni].X, boreBot[ni].Y, z1);
                    var d = new Vec3(boreBot[i].X, boreBot[i].Y, z1);
                    AddQuad(a, d, c, b); // inward normal
                }
            }
        }

        // 1. Left Block [-60, -28] x [-45, 45] with Bore 1 (Ø14 mm -> R = 7.0 mm at (-44, 0))
        AddBoreBlock(-60.0, -28.0, leftNx, cx: -44.0, cy: 0.0, radius: 7.0);

        // 2. Right Block [+28, +60] x [-45, 45] with Bore 2 (Ø18 mm -> R = 9.0 mm at (+44, 0))
        AddBoreBlock(28.0, 60.0, rightNx, cx: 44.0, cy: 0.0, radius: 9.0);

        // 3. Center Block [-28, +28] x [-45, 45]:
        //    - Flat bottom face at z = 0 (-Z outward)
        for (int j = 0; j < sideNy; j++)
        for (int i = 0; i < centerNx; i++)
        {
            double xa = -28.0 + 56.0 * i / centerNx;
            double xb = -28.0 + 56.0 * (i + 1) / centerNx;
            double ya = SideY(j);
            double yb = SideY(j + 1);
            AddQuad(
                new Vec3(xa, ya, zBot),
                new Vec3(xa, yb, zBot),
                new Vec3(xb, yb, zBot),
                new Vec3(xb, ya, zBot));
        }

        //    - Top planar flange ring around oval organic collar footprint (rx = 21, ry = 30)
        var centerOuterTop = RectPerimeter(-28.0, 28.0, centerNx, zTop);
        int collarN = centerOuterTop.Length;
        var collarAngles = new double[collarN];
        var collarBaseRing = new Vec3[collarN];
        const double rxBase = 21.0;
        const double ryBase = 30.0;
        for (int i = 0; i < collarN; i++)
        {
            double ang = Math.Atan2(centerOuterTop[i].Y / ryBase, centerOuterTop[i].X / rxBase);
            collarAngles[i] = ang;
            collarBaseRing[i] = new Vec3(rxBase * Math.Cos(ang), ryBase * Math.Sin(ang), zTop);
        }
        AddAnnularRing(collarBaseRing, centerOuterTop, radialRings: 4, flipWinding: true);

        //    - Sculpted doubly-curved organic cast web/collar rising seamlessly from collarBaseRing (z=12 -> z≈104)
        const int collarStacks = 24;
        const double collarHeight = 92.0;
        var rings = new Vec3[collarStacks][];
        rings[0] = collarBaseRing;

        for (int s = 1; s < collarStacks; s++)
        {
            double u = (double)s / collarStacks; // (0, 1)
            // Smooth rounded dome closure as u -> 1
            double env = Math.Pow(Math.Cos(u * Math.PI * 0.5), 0.58);
            double bulge = 1.0 + 0.34 * Math.Sin(Math.PI * u);
            double sweepX = 11.0 * Math.Sin(Math.PI * u) * Math.Sqrt(u);
            double sweepY = 6.0 * Math.Sin(2.0 * Math.PI * u) * u;
            double zBase = zTop + collarHeight * Math.Sin(u * Math.PI * 0.5);

            var ring = new Vec3[collarN];
            for (int i = 0; i < collarN; i++)
            {
                double th = collarAngles[i];
                double mod = 1.0
                    + 0.16 * Math.Sin(3.0 * th + 2.2 * Math.PI * u) * Math.Sin(Math.PI * u)
                    + 0.11 * Math.Cos(2.0 * th - 3.0 * Math.PI * u) * Math.Sin(Math.PI * u);
                double rx = rxBase * env * bulge * mod;
                double ry = ryBase * env * bulge * mod;
                double dz = 3.5 * Math.Sin(2.0 * th) * Math.Sin(Math.PI * u);
                ring[i] = new Vec3(sweepX + rx * Math.Cos(th), sweepY + ry * Math.Sin(th), zBase + dz);
            }
            rings[s] = ring;
        }

        // Emit organic collar side quads (outward normals)
        for (int s = 0; s < collarStacks - 1; s++)
        {
            for (int i = 0; i < collarN; i++)
            {
                int ni = (i + 1) % collarN;
                AddQuad(rings[s][i], rings[s][ni], rings[s + 1][ni], rings[s + 1][i]);
            }
        }

        // Close top organic dome smoothly at apex
        var apex = new Vec3(0.0, 0.0, zTop + collarHeight + 2.5);
        var lastRing = rings[collarStacks - 1];
        for (int i = 0; i < collarN; i++)
        {
            int ni = (i + 1) % collarN;
            AddTri(lastRing[i], lastRing[ni], apex);
        }

        // 4. Outer 4 side walls of the 120 × 90 × 12 mm mounting flange (exact perimeter matching all 3 blocks!)
        var outerPerim = new List<Vec3>();
        // Bottom edge y = -45: [-60..-28], [-28..+28], [+28..+60]
        for (int i = 0; i < leftNx; i++) outerPerim.Add(new Vec3(-60.0 + 32.0 * i / leftNx, SideY(0), zBot));
        for (int i = 0; i < centerNx; i++) outerPerim.Add(new Vec3(-28.0 + 56.0 * i / centerNx, SideY(0), zBot));
        for (int i = 0; i < rightNx; i++) outerPerim.Add(new Vec3(28.0 + 32.0 * i / rightNx, SideY(0), zBot));
        // Right edge x = +60: [-45..+45]
        for (int j = 0; j < sideNy; j++) outerPerim.Add(new Vec3(60.0, SideY(j), zBot));
        // Top edge y = +45: [+60..+28], [+28..-28], [-28..-60]
        for (int i = 0; i < rightNx; i++) outerPerim.Add(new Vec3(60.0 - 32.0 * i / rightNx, SideY(sideNy), zBot));
        for (int i = 0; i < centerNx; i++) outerPerim.Add(new Vec3(28.0 - 56.0 * i / centerNx, SideY(sideNy), zBot));
        for (int i = 0; i < leftNx; i++) outerPerim.Add(new Vec3(-28.0 - 32.0 * i / leftNx, SideY(sideNy), zBot));
        // Left edge x = -60: [+45..-45]
        for (int j = 0; j < sideNy; j++) outerPerim.Add(new Vec3(-60.0, SideY(sideNy - j), zBot));

        for (int iz = 0; iz < wallNz; iz++)
        {
            double z0 = zBot + (zTop - zBot) * iz / wallNz;
            double z1 = zBot + (zTop - zBot) * (iz + 1) / wallNz;
            for (int i = 0; i < outerPerim.Count; i++)
            {
                int ni = (i + 1) % outerPerim.Count;
                var a = new Vec3(outerPerim[i].X, outerPerim[i].Y, z0);
                var b = new Vec3(outerPerim[ni].X, outerPerim[ni].Y, z0);
                var c = new Vec3(outerPerim[ni].X, outerPerim[ni].Y, z1);
                var d = new Vec3(outerPerim[i].X, outerPerim[i].Y, z1);
                AddQuad(a, b, c, d);
            }
        }

        var welded = MeshWelder.Weld(new TriangleSoup { Points = rawPts.ToArray() }, 1e-6);

        if (noiseAmplitudeMm <= 0.0)
            return welded;

        return AddDeterministicScannerNoise(welded, noiseAmplitudeMm, seed);
    }

    private static MeshData AddDeterministicScannerNoise(MeshData mesh, double amplitudeMm, ulong seed)
    {
        int nv = mesh.Vertices.Length;
        var vNorm = new Vec3[nv];
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            int ia = mesh.Indices[t * 3];
            int ib = mesh.Indices[t * 3 + 1];
            int ic = mesh.Indices[t * 3 + 2];
            var cr = Vec3.Cross(mesh.Vertices[ib] - mesh.Vertices[ia], mesh.Vertices[ic] - mesh.Vertices[ia]);
            vNorm[ia] += cr;
            vNorm[ib] += cr;
            vNorm[ic] += cr;
        }

        ulong state = seed == 0 ? 0x123456789ABCDEF0UL : seed;
        double NextSignedUnit()
        {
            state ^= state >> 12;
            state ^= state << 25;
            state ^= state >> 27;
            ulong r = state * 2685821657736338717UL;
            return ((r >> 11) * (1.0 / (1UL << 53))) * 2.0 - 1.0;
        }

        var noisy = new Vec3[nv];
        for (int i = 0; i < nv; i++)
        {
            var n = vNorm[i].Normalized();
            if (n.Length < 0.5) n = new Vec3(0, 0, 1);
            // Smooth triangular noise distribution in [-amplitudeMm, +amplitudeMm]
            double delta = 0.5 * (NextSignedUnit() + NextSignedUnit()) * amplitudeMm;
            noisy[i] = mesh.Vertices[i] + n * delta;
        }

        return new MeshData { Vertices = noisy, Indices = mesh.Indices };
    }

    internal static string WriteBinaryStl(string path, MeshData mesh, double coordScale = 1.0)
    {
        using var bw = new BinaryWriter(File.Create(path));
        bw.Write(new byte[80]);
        bw.Write((uint)mesh.TriangleCount);
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            var (a, b, c) = mesh.Tri(t);
            a *= coordScale;
            b *= coordScale;
            c *= coordScale;
            var n = Vec3.Cross(b - a, c - a);
            if (n.Length > 1e-12) n = n.Normalized();
            bw.Write((float)n.X); bw.Write((float)n.Y); bw.Write((float)n.Z);
            bw.Write((float)a.X); bw.Write((float)a.Y); bw.Write((float)a.Z);
            bw.Write((float)b.X); bw.Write((float)b.Y); bw.Write((float)b.Z);
            bw.Write((float)c.X); bw.Write((float)c.Y); bw.Write((float)c.Z);
            bw.Write((ushort)0);
        }
        return path;
    }

    // =========================================================================
    // Gate 1: Scan-Aware Prismatic on Noisy Flag_Pole_2_Scan
    // =========================================================================

    [Fact]
    public void Gate1_ScanAwarePrismatic_RecoversBothCylindricalBoresAndPlanarMountingBase()
    {
        var work = TempWorkDir("flagpole-gate1-prismatic");
        try
        {
            var mesh = BuildFlagPoleScanFixture(noiseAmplitudeMm: 0.07);
            var health = MeshHealth.Measure(mesh, MeshTopology.Build(mesh));
            Assert.True(health.IsWatertight, $"Fixture must be watertight, got {health.OpenEdges} open edges");
            Assert.Equal(0, health.NonManifoldEdges);
            Assert.Equal(1, health.Bodies);

            string stlPath = WriteBinaryStl(Path.Combine(work, "Flag_Pole_2_Scan.stl"), mesh);

            var sw = Stopwatch.StartNew();
            var result = ConversionPipeline.Run(stlPath, new ConversionOptions
            {
                WorkingDirectory = Path.Combine(work, "out"),
                Mode = ConversionMode.Prismatic,
                WriteIges = false
            });
            sw.Stop();

            var facesDoc = JsonSerializer.Deserialize<FacesDocument>(File.ReadAllText(result.FacesPath))!;
            output.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"Gate 1 Scan-Aware Prismatic: {sw.Elapsed.TotalSeconds:F2}s | kind={result.Kind} | scanAware={result.ScanAwareApplied} | noise={result.EstimatedNoiseMm:F4}mm | planes={facesDoc.Summary.Planes}, cyls={facesDoc.Summary.Cylinders}, nurbs={facesDoc.Summary.Nurbs}, faceted={result.FacetedTriangles}/{result.TriangleCount} | free={result.FreeEdges}"));

            Assert.True(result.ScanAwareApplied, "Automatic scan-aware preprocessing must activate on noisy mechanical scan.");
            Assert.True(result.EstimatedNoiseMm is > 0.01, $"Expected EstimatedNoiseMm > 0.01, got {result.EstimatedNoiseMm}");
            Assert.True(facesDoc.Summary.Cylinders >= 2,
                $"Expected >= 2 recognized cylindrical bores (NEVER 0!), got {facesDoc.Summary.Cylinders}");
            Assert.True(facesDoc.Summary.Planes >= 1,
                $"Expected >= 1 planar mounting base face, got {facesDoc.Summary.Planes}");
            Assert.True(result.AnalyticFaceCount >= 3,
                $"Expected AnalyticFaceCount >= 3, got {result.AnalyticFaceCount}");
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }

    // =========================================================================
    // Gate 2: Hybrid Mode on Noisy Flag_Pole_2_Scan (Millimetres AND Inches!)
    // =========================================================================

    [Fact]
    public void Gate2_HybridMode_ProducesWatertightVerifiedMixedSolidInMmAndInches()
    {
        var work = TempWorkDir("flagpole-gate2-hybrid");
        try
        {
            var mesh = BuildFlagPoleScanFixture(noiseAmplitudeMm: 0.07);
            string stlMm = WriteBinaryStl(Path.Combine(work, "Flag_Pole_2_Scan_mm.stl"), mesh, coordScale: 1.0);
            string stlIn = WriteBinaryStl(Path.Combine(work, "Flag_Pole_2_Scan_in.stl"), mesh, coordScale: 1.0 / 25.4);

            // 1) Millimetre run
            var swMm = Stopwatch.StartNew();
            var resMm = ConversionPipeline.Run(stlMm, new ConversionOptions
            {
                WorkingDirectory = Path.Combine(work, "out-mm"),
                Mode = ConversionMode.Hybrid,
                WriteIges = false
            });
            swMm.Stop();

            var docMm = JsonSerializer.Deserialize<FacesDocument>(File.ReadAllText(resMm.FacesPath))!;
            output.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"Gate 2 Hybrid (mm): {swMm.Elapsed.TotalSeconds:F2}s | kind={resMm.Kind} | validSolid={resMm.IsValidSolid} | free={resMm.FreeEdges} | artifact={resMm.Artifact.Status} | faces={resMm.FaceCount} (planes={docMm.Summary.Planes}, cyls={docMm.Summary.Cylinders}, nurbs={docMm.Summary.Nurbs}) | P50={resMm.MedianDeviation:F4}mm, P95={resMm.P95Deviation:F4}mm | vol={resMm.Volume:F1}mm3"));
            if (resMm.Warnings.Count > 0)
                output.WriteLine("Warnings (mm): " + string.Join(" | ", resMm.Warnings));

            Assert.Equal("hybrid", resMm.Kind);
            Assert.True(resMm.Accepted, string.Join("; ", resMm.Warnings));
            Assert.True(resMm.IsValidSolid, string.Join("; ", resMm.Warnings));
            Assert.False(resMm.IsOpenShell);
            Assert.Equal(0, resMm.FreeEdges);
            Assert.Equal(ArtifactStatus.Verified, resMm.Artifact.Status);
            Assert.True(resMm.ScanAwareApplied);
            Assert.True(docMm.Summary.Cylinders >= 2, $"Expected >= 2 exact analytic cylinders, got {docMm.Summary.Cylinders}");
            Assert.True(docMm.Summary.Planes >= 1, $"Expected >= 1 exact analytic plane, got {docMm.Summary.Planes}");
            Assert.True(docMm.Summary.Nurbs >= 1, $"Expected >= 1 C² NURBS face, got {docMm.Summary.Nurbs}");
            Assert.True(resMm.AnalyticFaceCount >= 3);
            Assert.True(resMm.NurbsFaceCount >= 1);
            Assert.Equal(0, resMm.FacetedTriangles);
            Assert.True(resMm.P95Deviation < 0.75,
                string.Create(CultureInfo.InvariantCulture, $"Expected tight P95 deviation (< 0.75 mm), got {resMm.P95Deviation:F4} mm"));
            Assert.True(resMm.ElapsedSeconds < 25.0,
                string.Create(CultureInfo.InvariantCulture, $"Expected fast Hybrid run (< 25 s), took {resMm.ElapsedSeconds:F2} s (wall {swMm.Elapsed.TotalSeconds:F2} s)"));

            // 2) Inch-scaled run loaded with InputUnitMode.Inches
            var swIn = Stopwatch.StartNew();
            var resIn = ConversionPipeline.Run(stlIn, new ConversionOptions
            {
                WorkingDirectory = Path.Combine(work, "out-in"),
                Mode = ConversionMode.Hybrid,
                InputUnits = InputUnitMode.Inches,
                WriteIges = false
            });
            swIn.Stop();

            var docIn = JsonSerializer.Deserialize<FacesDocument>(File.ReadAllText(resIn.FacesPath))!;
            output.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"Gate 2 Hybrid (in): {swIn.Elapsed.TotalSeconds:F2}s | scale={resIn.AppliedScale:F4} | kind={resIn.Kind} | validSolid={resIn.IsValidSolid} | free={resIn.FreeEdges} | artifact={resIn.Artifact.Status} | faces={resIn.FaceCount} (planes={docIn.Summary.Planes}, cyls={docIn.Summary.Cylinders}, nurbs={docIn.Summary.Nurbs}) | P95={resIn.P95Deviation:F4}mm | vol={resIn.Volume:F1}mm3"));

            Assert.Equal(25.4, resIn.AppliedScale, 3);
            Assert.Equal("hybrid", resIn.Kind);
            Assert.True(resIn.Accepted, string.Join("; ", resIn.Warnings));
            Assert.True(resIn.IsValidSolid, string.Join("; ", resIn.Warnings));
            Assert.Equal(0, resIn.FreeEdges);
            Assert.Equal(ArtifactStatus.Verified, resIn.Artifact.Status);
            Assert.True(docIn.Summary.Cylinders >= 2);
            Assert.True(docIn.Summary.Planes >= 1);
            Assert.True(docIn.Summary.Nurbs >= 1);
            Assert.True(resIn.P95Deviation < 0.75);
            Assert.True(resIn.ElapsedSeconds < 25.0,
                string.Create(CultureInfo.InvariantCulture, $"Expected fast Hybrid (in) run (< 25 s), took {resIn.ElapsedSeconds:F2} s (wall {swIn.Elapsed.TotalSeconds:F2} s)"));
            Assert.True(Math.Abs(resIn.Volume - resMm.Volume) / Math.Max(resMm.Volume, 1.0) < 0.03,
                string.Create(CultureInfo.InvariantCulture, $"Volume mismatch mm={resMm.Volume:F1} vs in={resIn.Volume:F1}"));
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }

    // =========================================================================
    // Gate 3: Auto v2 Automatically Selects Hybrid on Noisy Flag_Pole_2_Scan
    // =========================================================================

    [Fact]
    public void Gate3_AutoV2_AutomaticallySelectsHybridOnNoisyFlagPoleScan()
    {
        var work = TempWorkDir("flagpole-gate3-auto");
        try
        {
            var mesh = BuildFlagPoleScanFixture(noiseAmplitudeMm: 0.07);
            string stlPath = WriteBinaryStl(Path.Combine(work, "Flag_Pole_2_Scan_auto.stl"), mesh);

            var sw = Stopwatch.StartNew();
            var result = ConversionPipeline.Run(stlPath, new ConversionOptions
            {
                WorkingDirectory = Path.Combine(work, "out"),
                Mode = ConversionMode.Auto,
                WriteIges = false
            });
            sw.Stop();

            var doc = JsonSerializer.Deserialize<FacesDocument>(File.ReadAllText(result.FacesPath))!;
            output.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"Gate 3 Auto v2: {sw.Elapsed.TotalSeconds:F2}s | kind={result.Kind} | validSolid={result.IsValidSolid} | free={result.FreeEdges} | artifact={result.Artifact.Status} | planes={doc.Summary.Planes}, cyls={doc.Summary.Cylinders}, nurbs={doc.Summary.Nurbs}"));

            Assert.Equal("hybrid", result.Kind);
            Assert.True(result.Accepted, string.Join("; ", result.Warnings));
            Assert.True(result.IsValidSolid, string.Join("; ", result.Warnings));
            Assert.Equal(0, result.FreeEdges);
            Assert.Equal(ArtifactStatus.Verified, result.Artifact.Status);
            Assert.True(doc.Summary.Cylinders >= 2);
            Assert.True(doc.Summary.Planes >= 1);
            Assert.True(doc.Summary.Nurbs >= 1);
            Assert.True(result.ElapsedSeconds < 25.0,
                string.Create(CultureInfo.InvariantCulture, $"Expected fast Auto v2 Hybrid run (< 25 s), took {result.ElapsedSeconds:F2} s (wall {sw.Elapsed.TotalSeconds:F2} s)"));
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }
}
