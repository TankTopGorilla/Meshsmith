using System.Diagnostics;
using System.Globalization;
using System.Text.Json;
using Meshsmith.Core.Export;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Import;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Report;
using Xunit;
using Xunit.Abstractions;

namespace Meshsmith.Core.Tests;

public sealed class Issue1RegressionTests(ITestOutputHelper output)
{
    private static string TempWorkDir(string prefix)
    {
        var dir = Path.Combine(Path.GetTempPath(), $"meshsmith-{prefix}-{Guid.NewGuid():N}");
        Directory.CreateDirectory(dir);
        return dir;
    }

    /// <summary>
    /// Deterministic watertight synthetic triangle mesh reproducing GitHub Issue #1
    /// (<c>obj_7_Body9</c>): barbed garden hose fitting with a bottom flange, three stacked
    /// truncated-cone barbs with flat annular ledges, and a central cylindrical through-bore
    /// (~24 × 24 × 27.5 mm).
    /// </summary>
    internal static MeshData BuildBarbedHoseFittingMesh(int radialSegments = 48)
    {
        // Closed CCW profile in the (r, z) half-plane so outward normals point away from material.
        (double R, double Z)[] profile =
        {
            (5.0,  0.0),   // 0: bore bottom
            (12.0, 0.0),   // 1: flange outer bottom (24 mm OD)
            (12.0, 4.5),   // 2: flange outer top
            (7.0,  4.5),   // 3: flange step inward
            (7.0,  7.5),   // 4: lower shank top
            (9.5,  7.5),   // 5: barb 1 under-ledge outer
            (7.0,  13.5),  // 6: barb 1 truncated cone top
            (9.5,  13.5),  // 7: barb 2 under-ledge outer
            (7.0,  19.5),  // 8: barb 2 truncated cone top
            (9.5,  19.5),  // 9: barb 3 under-ledge outer
            (7.0,  25.5),  // 10: barb 3 truncated cone top
            (7.0,  27.5),  // 11: tip cylinder top
            (5.0,  27.5),  // 12: top annular rim -> bore top
        };

        int rings = profile.Length;
        var verts = new Vec3[rings * radialSegments];
        for (int k = 0; k < rings; k++)
        {
            double r = profile[k].R;
            double z = profile[k].Z;
            for (int i = 0; i < radialSegments; i++)
            {
                double ang = 2.0 * Math.PI * i / radialSegments;
                verts[k * radialSegments + i] = new Vec3(r * Math.Cos(ang), r * Math.Sin(ang), z);
            }
        }

        var indices = new List<int>(rings * radialSegments * 6);
        for (int k = 0; k < rings; k++)
        {
            int kNext = (k + 1) % rings;
            int row0 = k * radialSegments;
            int row1 = kNext * radialSegments;
            for (int i = 0; i < radialSegments; i++)
            {
                int iNext = (i + 1) % radialSegments;
                int a = row0 + i;
                int b = row0 + iNext;
                int c = row1 + iNext;
                int d = row1 + i;
                indices.Add(a); indices.Add(b); indices.Add(c);
                indices.Add(a); indices.Add(c); indices.Add(d);
            }
        }

        return new MeshData { Vertices = verts, Indices = indices.ToArray() };
    }

    /// <summary>
    /// Deterministic watertight synthetic triangle mesh reproducing Reddit <c>u/Big-Ratio8492</c>
    /// (<c>razor5-Body</c>): rectangular block 25.1 × 14.8 × 8.0 mm with a centered rounded
    /// stadium (obround) through-slot pocket.
    /// </summary>
    internal static MeshData BuildRazor5BodyMesh(
        double lx = 25.1, double ly = 14.8, double lz = 8.0,
        double slotLength = 13.0, double slotWidth = 5.6,
        int arcSegs = 24, int straightSegs = 8)
    {
        double cx = lx * 0.5;
        double cy = ly * 0.5;
        double r = slotWidth * 0.5;
        double halfStraight = (slotLength - slotWidth) * 0.5;
        double xRight = cx + halfStraight;
        double xLeft = cx - halfStraight;

        // Inner stadium loop CCW starting at angle 0: (xRight + r, cy).
        var innerPts = new List<Vec2>(2 * arcSegs + 2 * straightSegs);
        // Right upper quarter-arc: 0 -> +pi/2
        int halfArc = arcSegs / 2;
        for (int i = 0; i < halfArc; i++)
        {
            double a = (Math.PI * 0.5) * i / halfArc;
            innerPts.Add(new Vec2(xRight + r * Math.Cos(a), cy + r * Math.Sin(a)));
        }
        // Top straight: (xRight, cy+r) -> (xLeft, cy+r)
        for (int i = 0; i < straightSegs; i++)
        {
            double t = (double)i / straightSegs;
            innerPts.Add(new Vec2(xRight + (xLeft - xRight) * t, cy + r));
        }
        // Left semicircle: +pi/2 -> 3*pi/2
        for (int i = 0; i < arcSegs; i++)
        {
            double a = Math.PI * 0.5 + Math.PI * i / arcSegs;
            innerPts.Add(new Vec2(xLeft + r * Math.Cos(a), cy + r * Math.Sin(a)));
        }
        // Bottom straight: (xLeft, cy-r) -> (xRight, cy-r)
        for (int i = 0; i < straightSegs; i++)
        {
            double t = (double)i / straightSegs;
            innerPts.Add(new Vec2(xLeft + (xRight - xLeft) * t, cy - r));
        }
        // Right lower quarter-arc: -pi/2 -> 0
        for (int i = 0; i < halfArc; i++)
        {
            double a = -Math.PI * 0.5 + (Math.PI * 0.5) * i / halfArc;
            innerPts.Add(new Vec2(xRight + r * Math.Cos(a), cy + r * Math.Sin(a)));
        }

        // Outer rectangle perimeter CCW starting at angle 0: (lx, cy), hitting all 4 exact corners.
        var outerPts = new List<Vec2>();
        void AddOuterSeg(Vec2 p0, Vec2 p1, int steps)
        {
            for (int i = 0; i < steps; i++)
            {
                double t = (double)i / steps;
                outerPts.Add(new Vec2(p0.X + (p1.X - p0.X) * t, p0.Y + (p1.Y - p0.Y) * t));
            }
        }
        AddOuterSeg(new Vec2(lx, cy), new Vec2(lx, ly), 4);
        AddOuterSeg(new Vec2(lx, ly), new Vec2(0, ly), 8);
        AddOuterSeg(new Vec2(0, ly), new Vec2(0, 0), 8);
        AddOuterSeg(new Vec2(0, 0), new Vec2(lx, 0), 8);
        AddOuterSeg(new Vec2(lx, 0), new Vec2(lx, cy), 4);

        double Angle0To2Pi(Vec2 p)
        {
            double a = Math.Atan2(p.Y - cy, p.X - cx);
            if (a < -1e-12) a += 2.0 * Math.PI;
            return a < 0.0 ? 0.0 : a;
        }

        int nIn = innerPts.Count;
        int nOut = outerPts.Count;

        // Vertices layout:
        // [0 .. nOut-1]                   : outer bottom (z = 0)
        // [nOut .. 2*nOut-1]              : outer top    (z = lz)
        // [2*nOut .. 2*nOut+nIn-1]        : inner bottom (z = 0)
        // [2*nOut+nIn .. 2*nOut+2*nIn-1]  : inner top    (z = lz)
        int oBotBase = 0;
        int oTopBase = nOut;
        int iBotBase = 2 * nOut;
        int iTopBase = 2 * nOut + nIn;

        var verts = new Vec3[2 * nOut + 2 * nIn];
        for (int j = 0; j < nOut; j++)
        {
            verts[oBotBase + j] = new Vec3(outerPts[j].X, outerPts[j].Y, 0.0);
            verts[oTopBase + j] = new Vec3(outerPts[j].X, outerPts[j].Y, lz);
        }
        for (int i = 0; i < nIn; i++)
        {
            verts[iBotBase + i] = new Vec3(innerPts[i].X, innerPts[i].Y, 0.0);
            verts[iTopBase + i] = new Vec3(innerPts[i].X, innerPts[i].Y, lz);
        }

        var idx = new List<int>();
        void AddTri(int a, int b, int c) { idx.Add(a); idx.Add(b); idx.Add(c); }

        // Top & bottom annular triangulation via monotonic polar-angle merge.
        int ii = 0, jj = 0;
        while (ii < nIn || jj < nOut)
        {
            int curI = ii % nIn;
            int nxtI = (ii + 1) % nIn;
            int curJ = jj % nOut;
            int nxtJ = (jj + 1) % nOut;

            double nextInAng = ii + 1 < nIn ? Angle0To2Pi(innerPts[nxtI]) : 2.0 * Math.PI;
            double nextOutAng = jj + 1 < nOut ? Angle0To2Pi(outerPts[nxtJ]) : 2.0 * Math.PI;

            bool advanceOuter = jj < nOut && (ii >= nIn || nextOutAng <= nextInAng);
            if (advanceOuter)
            {
                // Top (+Z): (O[j], O[j+1], I[i])
                AddTri(oTopBase + curJ, oTopBase + nxtJ, iTopBase + curI);
                // Bottom (-Z): reversed
                AddTri(oBotBase + curJ, iBotBase + curI, oBotBase + nxtJ);
                jj++;
            }
            else
            {
                // Top (+Z): (O[j], I[i+1], I[i])
                AddTri(oTopBase + curJ, iTopBase + nxtI, iTopBase + curI);
                // Bottom (-Z): reversed
                AddTri(oBotBase + curJ, iBotBase + curI, iBotBase + nxtI);
                ii++;
            }
        }

        // Outer box side walls (outward normals)
        for (int j = 0; j < nOut; j++)
        {
            int jn = (j + 1) % nOut;
            AddTri(oBotBase + j, oBotBase + jn, oTopBase + jn);
            AddTri(oBotBase + j, oTopBase + jn, oTopBase + j);
        }

        // Inner stadium pocket walls (normals pointing inward into slot)
        for (int i = 0; i < nIn; i++)
        {
            int inxt = (i + 1) % nIn;
            AddTri(iBotBase + i, iTopBase + inxt, iBotBase + inxt);
            AddTri(iBotBase + i, iTopBase + i, iTopBase + inxt);
        }

        return new MeshData { Vertices = verts, Indices = idx.ToArray() };
    }

    private static MeshData BuildFlatBottomCurvedDomeBlock(double lx = 50.0, double ly = 36.0, double baseZ = 10.0, double domeAmp = 8.0)
    {
        // Closed block [0..lx] x [0..ly] with flat planar bottom (z = 0, > 20% area for Datum321)
        // and smooth curved dome top surface so Freeform + Datum321 works cleanly.
        const int nx = 14, ny = 10;
        int cols = nx + 1;
        int nGrid = (nx + 1) * (ny + 1);
        var verts = new Vec3[2 * nGrid];

        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            double u = (double)i / nx;
            double v = (double)j / ny;
            double x = u * lx;
            double y = v * ly;
            double zTop = baseZ + domeAmp * Math.Sin(Math.PI * u) * Math.Sin(Math.PI * v);
            int id = j * cols + i;
            verts[id] = new Vec3(x, y, 0.0);
            verts[nGrid + id] = new Vec3(x, y, zTop);
        }

        var idx = new List<int>();
        void AddTri(int a, int b, int c) { idx.Add(a); idx.Add(b); idx.Add(c); }

        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            int a = j * cols + i, b = a + 1, c = a + cols + 1, d = a + cols;
            // Bottom (-Z)
            AddTri(a, c, b);
            AddTri(a, d, c);
            // Top (+Z)
            int ta = nGrid + a, tb = nGrid + b, tc = nGrid + c, td = nGrid + d;
            AddTri(ta, tb, tc);
            AddTri(ta, tc, td);
        }

        // Side walls around perimeter
        void AddWall(int b0, int b1)
        {
            int t0 = nGrid + b0, t1 = nGrid + b1;
            AddTri(b0, b1, t1);
            AddTri(b0, t1, t0);
        }
        for (int i = 0; i < nx; i++) AddWall(i, i + 1);                                       // y=0 (-Y)
        for (int j = 0; j < ny; j++) AddWall(j * cols + nx, (j + 1) * cols + nx);              // x=lx (+X)
        for (int i = nx; i > 0; i--) AddWall(ny * cols + i, ny * cols + i - 1);                // y=ly (+Y)
        for (int j = ny; j > 0; j--) AddWall(j * cols, (j - 1) * cols);                        // x=0 (-X)

        return new MeshData { Vertices = verts, Indices = idx.ToArray() };
    }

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

    private static string WriteBinaryStl(string path, MeshData mesh)
    {
        using var bw = new BinaryWriter(File.Create(path));
        bw.Write(new byte[80]);
        bw.Write((uint)mesh.TriangleCount);
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            var (a, b, c) = mesh.Tri(t);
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

    [Fact]
    public void Issue1_BarbedHoseFitting_Auto_Prismatic_And_Freeform_RegressionLock()
    {
        var work = TempWorkDir("issue1");
        try
        {
            var mesh = BuildBarbedHoseFittingMesh(radialSegments: 48);
            var topo = MeshTopology.Build(mesh);
            var health = MeshHealth.Measure(mesh, topo);
            Assert.True(health.IsWatertight, $"Synthetic Issue #1 fixture must be watertight (open={health.OpenEdges}, nm={health.NonManifoldEdges})");
            Assert.Equal(0, health.NonManifoldEdges);
            double expectedVol = mesh.SignedVolume();
            Assert.True(expectedVol > 1000.0);

            var (mn, mx) = mesh.Bounds();
            var span = mx - mn;
            Assert.InRange(span.X, 23.9, 24.1);
            Assert.InRange(span.Y, 23.9, 24.1);
            Assert.InRange(span.Z, 27.4, 27.6);

            string stlPath = WriteBinaryStl(Path.Combine(work, "obj_7_Body9.stl"), mesh);

            // 1. Auto mode -> MUST resolve to Prismatic, valid closed solid, zero stall
            var swAuto = Stopwatch.StartNew();
            var autoRes = ConversionPipeline.Run(stlPath, new ConversionOptions
            {
                WorkingDirectory = Path.Combine(work, "auto"),
                Mode = ConversionMode.Auto,
                WriteIges = false
            });
            swAuto.Stop();
            output.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"Issue #1 Auto: kind={autoRes.Kind}, faces={autoRes.FaceCount}, solid={autoRes.IsValidSolid}, free={autoRes.FreeEdges}, vol={autoRes.Volume:F1} (mesh={expectedVol:F1}), time={swAuto.Elapsed.TotalSeconds:F2}s"));

            Assert.Equal("prismatic", autoRes.Kind);
            Assert.True(autoRes.IsValidSolid, string.Join("; ", autoRes.Warnings));
            Assert.True(autoRes.Accepted);
            Assert.Equal(0, autoRes.FreeEdges);
            Assert.Equal(1, autoRes.SolidCount);
            Assert.Equal(ArtifactStatus.Verified, autoRes.Artifact.Status);
            Assert.False(string.IsNullOrWhiteSpace(autoRes.PreviewPath));
            Assert.True(File.Exists(autoRes.PreviewPath));
            Assert.NotNull(autoRes.Deviation);
            Assert.True(autoRes.Deviation!.SampleCount > 0);
            Assert.True(autoRes.ElapsedSeconds < 10.0, $"Auto mode stalled: {autoRes.ElapsedSeconds:F2}s (wall {swAuto.Elapsed.TotalSeconds:F2}s)");

            // 2. Explicit Prismatic mode
            var swPris = Stopwatch.StartNew();
            var prisRes = ConversionPipeline.Run(stlPath, new ConversionOptions
            {
                WorkingDirectory = Path.Combine(work, "prismatic"),
                Mode = ConversionMode.Prismatic,
                WriteIges = false
            });
            swPris.Stop();
            output.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"Issue #1 Prismatic: faces={prisRes.FaceCount}, solid={prisRes.IsValidSolid}, free={prisRes.FreeEdges}, vol={prisRes.Volume:F1}, time={swPris.Elapsed.TotalSeconds:F2}s"));

            Assert.Equal("prismatic", prisRes.Kind);
            Assert.True(prisRes.IsValidSolid, string.Join("; ", prisRes.Warnings));
            Assert.True(prisRes.Accepted);
            Assert.Equal(0, prisRes.FreeEdges);
            Assert.InRange(Math.Abs(prisRes.Volume - expectedVol) / expectedVol, 0.0, 0.02);
            Assert.False(string.IsNullOrWhiteSpace(prisRes.PreviewPath));
            Assert.True(File.Exists(prisRes.PreviewPath));
            Assert.NotNull(prisRes.Deviation);
            Assert.True(prisRes.Deviation!.SampleCount > 0);

            // 3. Explicit Freeform mode (in-memory preview + deviation stats, no stall)
            var swFf = Stopwatch.StartNew();
            var ffRes = ConversionPipeline.Run(stlPath, new ConversionOptions
            {
                WorkingDirectory = Path.Combine(work, "freeform"),
                Mode = ConversionMode.Freeform,
                WriteIges = false,
                Freeform = new FreeformOptions(Detail: FreeformDetailPreset.Coarse, TargetQuads: 400, DenoiseIterations: 0)
            });
            swFf.Stop();
            output.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"Issue #1 Freeform: faces={ffRes.FaceCount}, solid={ffRes.IsValidSolid}, accepted={ffRes.Accepted}, free={ffRes.FreeEdges}, rms={ffRes.Deviation?.Rms:F4}, time={swFf.Elapsed.TotalSeconds:F2}s"));

            Assert.Equal("freeform", ffRes.Kind);
            Assert.True(ffRes.Accepted, string.Join("; ", ffRes.Warnings));
            Assert.True(ffRes.FaceCount > 0);
            Assert.True(File.Exists(ffRes.StepPath));
            Assert.False(string.IsNullOrWhiteSpace(ffRes.PreviewPath));
            Assert.True(File.Exists(ffRes.PreviewPath));
            var ffPreview = PreviewMeshCodec.Read(ffRes.PreviewPath!);
            Assert.NotEmpty(ffPreview.Buckets);
            Assert.NotNull(ffRes.Deviation);
            Assert.True(ffRes.Deviation!.SampleCount > 0);
            Assert.True(double.IsFinite(ffRes.Deviation.Rms));
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }

    [Fact]
    public void BigRatio8492_Razor5Body_Prismatic_Auto_And_Freeform_RegressionLock()
    {
        var work = TempWorkDir("bigratio8492");
        try
        {
            var mesh = BuildRazor5BodyMesh();
            var topo = MeshTopology.Build(mesh);
            var health = MeshHealth.Measure(mesh, topo);
            Assert.True(health.IsWatertight, $"Synthetic razor5-Body fixture must be watertight (open={health.OpenEdges}, nm={health.NonManifoldEdges})");
            Assert.Equal(0, health.NonManifoldEdges);

            var (mn, mx) = mesh.Bounds();
            var span = mx - mn;
            Assert.Equal(25.1, span.X, 3);
            Assert.Equal(14.8, span.Y, 3);
            Assert.Equal(8.0, span.Z, 3);

            double analyticSlotArea = (13.0 - 5.6) * 5.6 + Math.PI * 2.8 * 2.8;
            double analyticVol = (25.1 * 14.8 - analyticSlotArea) * 8.0;
            Assert.InRange(Math.Abs(mesh.SignedVolume() - analyticVol) / analyticVol, 0.0, 0.01);

            string stlPath = WriteBinaryStl(Path.Combine(work, "razor5-Body.stl"), mesh);

            // 1. Prismatic mode: valid closed solid < 5 s
            var swPris = Stopwatch.StartNew();
            var prisRes = ConversionPipeline.Run(stlPath, new ConversionOptions
            {
                WorkingDirectory = Path.Combine(work, "prismatic"),
                Mode = ConversionMode.Prismatic,
                WriteIges = false
            });
            swPris.Stop();
            output.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"razor5-Body Prismatic: faces={prisRes.FaceCount}, solid={prisRes.IsValidSolid}, free={prisRes.FreeEdges}, vol={prisRes.Volume:F2} (analytic={analyticVol:F2}), time={swPris.Elapsed.TotalSeconds:F2}s"));

            Assert.Equal("prismatic", prisRes.Kind);
            Assert.True(prisRes.IsValidSolid, string.Join("; ", prisRes.Warnings));
            Assert.True(prisRes.Accepted);
            Assert.Equal(0, prisRes.FreeEdges);
            Assert.Equal(ArtifactStatus.Verified, prisRes.Artifact.Status);
            Assert.InRange(Math.Abs(prisRes.Volume - analyticVol) / analyticVol, 0.0, 0.01);
            Assert.True(prisRes.ElapsedSeconds < 5.0, $"Prismatic took {prisRes.ElapsedSeconds:F2}s (>= 5s; wall {swPris.Elapsed.TotalSeconds:F2}s)");
            Assert.NotNull(prisRes.Deviation);
            Assert.True(prisRes.Deviation!.SampleCount > 0);

            // 2. Auto mode: valid closed solid < 5 s
            var swAuto = Stopwatch.StartNew();
            var autoRes = ConversionPipeline.Run(stlPath, new ConversionOptions
            {
                WorkingDirectory = Path.Combine(work, "auto"),
                Mode = ConversionMode.Auto,
                WriteIges = false
            });
            swAuto.Stop();
            output.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"razor5-Body Auto: kind={autoRes.Kind}, faces={autoRes.FaceCount}, solid={autoRes.IsValidSolid}, free={autoRes.FreeEdges}, time={swAuto.Elapsed.TotalSeconds:F2}s"));

            Assert.Equal("prismatic", autoRes.Kind);
            Assert.True(autoRes.IsValidSolid, string.Join("; ", autoRes.Warnings));
            Assert.True(autoRes.Accepted);
            Assert.Equal(0, autoRes.FreeEdges);
            Assert.True(autoRes.ElapsedSeconds < 5.0, $"Auto took {autoRes.ElapsedSeconds:F2}s (>= 5s; wall {swAuto.Elapsed.TotalSeconds:F2}s)");

            // 3. Freeform mode: clean valid closed solid
            var swFf = Stopwatch.StartNew();
            var ffRes = ConversionPipeline.Run(stlPath, new ConversionOptions
            {
                WorkingDirectory = Path.Combine(work, "freeform"),
                Mode = ConversionMode.Freeform,
                WriteIges = false,
                Freeform = new FreeformOptions(Detail: FreeformDetailPreset.Coarse, TargetQuads: 400, DenoiseIterations: 0)
            });
            swFf.Stop();
            output.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"razor5-Body Freeform: faces={ffRes.FaceCount}, solid={ffRes.IsValidSolid}, accepted={ffRes.Accepted}, free={ffRes.FreeEdges}, time={swFf.Elapsed.TotalSeconds:F2}s"));

            Assert.Equal("freeform", ffRes.Kind);
            Assert.True(ffRes.IsValidSolid, string.Join("; ", ffRes.Warnings));
            Assert.True(ffRes.Accepted);
            Assert.Equal(0, ffRes.FreeEdges);
            Assert.False(string.IsNullOrWhiteSpace(ffRes.PreviewPath));
            Assert.True(File.Exists(ffRes.PreviewPath));
            Assert.NotNull(ffRes.Deviation);
            Assert.True(ffRes.Deviation!.SampleCount > 0);
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }

    [Fact]
    public void RunFreeform_InMemoryPreview_And_EndToEnd_Ap242_Datum321_Sections_HtmlReport()
    {
        var work = TempWorkDir("ff-e2e");
        try
        {
            // Rotated & translated curved-top block with flat planar bottom so Datum321 locks Z=0 cleanly
            var localMesh = BuildFlatBottomCurvedDomeBlock();
            var pose = BuildRotationTranslation(new Vec3(0.35, -0.65, 0.50), 0.85, new Vec3(60.0, -40.0, 25.0));
            var rotatedMesh = DatumAligner.ApplyMatrix(localMesh, pose);
            string stlPath = WriteBinaryStl(Path.Combine(work, "curved_housing.stl"), rotatedMesh);

            string sectionsDir = Path.Combine(work, "sections");
            string htmlPath = Path.Combine(work, "metrology-report.html");
            string runWork = Path.Combine(work, "out");

            var res = ConversionPipeline.Run(stlPath, new ConversionOptions
            {
                WorkingDirectory = runWork,
                Mode = ConversionMode.Freeform,
                WriteIges = false,
                StepSchema = StepSchema.Ap242,
                Alignment = AlignmentMode.Datum321,
                CrossSectionsDirectory = sectionsDir,
                HtmlReportPath = htmlPath,
                Freeform = new FreeformOptions(Detail: FreeformDetailPreset.Coarse, TargetQuads: 240, DenoiseIterations: 0)
            });

            output.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"Freeform E2E: solid={res.IsValidSolid}, schema={res.StepSchema}, align={res.AlignmentApplied}, sections={res.CrossSectionPaths.Count}, rms={res.Deviation?.Rms:F4}, p95={res.Deviation?.P95:F4}"));

            Assert.Equal("freeform", res.Kind);
            Assert.True(res.IsValidSolid, string.Join("; ", res.Warnings));
            Assert.True(res.Accepted);
            Assert.Equal("AP242DIS", res.StepSchema);
            Assert.Equal("datum321", res.AlignmentApplied);
            Assert.NotNull(res.AlignmentMatrix4x4);
            Assert.Equal(16, res.AlignmentMatrix4x4!.Length);

            // STEP file uses AP242 schema
            string stepText = File.ReadAllText(res.StepPath);
            Assert.Contains("AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF", stepText, StringComparison.OrdinalIgnoreCase);

            // In-memory preview v3 + full DeviationStats populated
            Assert.False(string.IsNullOrWhiteSpace(res.PreviewPath));
            Assert.True(File.Exists(res.PreviewPath));
            var preview = PreviewMeshCodec.Read(res.PreviewPath!);
            Assert.NotEmpty(preview.Buckets);
            Assert.NotNull(preview.DeviationSummary);
            Assert.True(preview.DeviationSummary!.SampleCount > 0);
            Assert.NotNull(res.Deviation);
            Assert.True(res.Deviation!.SampleCount > 0);
            Assert.True(res.Deviation.Rms >= 0.0 && double.IsFinite(res.Deviation.Rms));
            Assert.True(res.Deviation.MeanAbs >= 0.0 && double.IsFinite(res.Deviation.MeanAbs));
            Assert.True(res.Deviation.P50 <= res.Deviation.P95 + 1e-9);
            Assert.True(res.Deviation.P95 <= res.Deviation.P99 + 1e-9);

            // 2D cross-sections exported directly from in-memory shape (3 DXF + 3 SVG)
            Assert.Equal(6, res.CrossSectionPaths.Count);
            foreach (var p in res.CrossSectionPaths)
                Assert.True(File.Exists(p), $"Missing cross-section file: {p}");
            Assert.Contains(res.CrossSectionPaths, p => p.EndsWith("-xy.dxf", StringComparison.OrdinalIgnoreCase));
            Assert.Contains(res.CrossSectionPaths, p => p.EndsWith("-xy.svg", StringComparison.OrdinalIgnoreCase));

            // Standalone offline HTML metrology report generated
            Assert.Equal(htmlPath, res.HtmlReportPath);
            Assert.True(File.Exists(htmlPath));
            string html = File.ReadAllText(htmlPath);
            Assert.Contains("<!DOCTYPE html>", html);
            Assert.Contains("curved_housing.stl", html);
            Assert.Contains("AP242DIS", html);
            Assert.Contains("datum321", html);
            Assert.Contains("<svg", html);
            Assert.DoesNotContain("http://", html, StringComparison.OrdinalIgnoreCase);
            Assert.DoesNotContain("https://", html, StringComparison.OrdinalIgnoreCase);

            // report.json records Wave A metadata
            var report = JsonSerializer.Deserialize<ConversionReport>(File.ReadAllText(Path.Combine(runWork, "report.json")));
            Assert.NotNull(report);
            Assert.Equal("AP242DIS", report!.StepSchema);
            Assert.Equal("datum321", report.Alignment);
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }

    [Fact]
    public void Prismatic_EndToEnd_WiresUnits_Advisor_Ap214_Datum321_Sections_And_HtmlReport()
    {
        var work = TempWorkDir("pris-wavea");
        try
        {
            // 1. Inch-unit rotated block (2.0 x 1.0 x 0.5 in -> 50.8 x 25.4 x 12.7 mm), AP214, Datum321, Sections, HTML
            var unitBox = MeshWelder.Weld(StlReader.Read(StlFixtures.WriteCube(2.0)), 1e-6);
            var scaledVerts = unitBox.Vertices.Select(v => new Vec3(v.X, v.Y * 0.5, v.Z * 0.25)).ToArray();
            var rectIn = new MeshData { Vertices = scaledVerts, Indices = unitBox.Indices };
            var pose = BuildRotationTranslation(new Vec3(0.4, 0.5, -0.6), 0.75, new Vec3(5.0, -3.0, 2.0));
            var rotRectIn = DatumAligner.ApplyMatrix(rectIn, pose);
            string inchStl = WriteBinaryStl(Path.Combine(work, "block_inches.stl"), rotRectIn);

            string sectionsDir = Path.Combine(work, "sections");
            string htmlPath = Path.Combine(work, "prismatic-report.html");
            string runWork = Path.Combine(work, "out-in");

            var res = ConversionPipeline.Run(inchStl, new ConversionOptions
            {
                WorkingDirectory = runWork,
                Mode = ConversionMode.Prismatic,
                WriteIges = false,
                InputUnits = InputUnitMode.Inches,
                StepSchema = StepSchema.Ap214,
                Alignment = AlignmentMode.Datum321,
                CrossSectionsDirectory = sectionsDir,
                HtmlReportPath = htmlPath
            });

            Assert.True(res.IsValidSolid, string.Join("; ", res.Warnings));
            Assert.Equal(25.4, res.AppliedScale, 6);
            Assert.Null(res.UnitAdvisoryWarning); // explicit Inches must NOT warn
            Assert.Equal("AP214CD", res.StepSchema);
            Assert.Equal("datum321", res.AlignmentApplied);
            Assert.NotNull(res.AlignmentMatrix4x4);
            Assert.Equal(16, res.AlignmentMatrix4x4!.Length);
            Assert.Equal(50.8 * 25.4 * 12.7, res.Volume, 20.0);

            string stepText = File.ReadAllText(res.StepPath);
            Assert.Contains("AUTOMOTIVE_DESIGN", stepText, StringComparison.OrdinalIgnoreCase);

            Assert.Equal(6, res.CrossSectionPaths.Count);
            foreach (var p in res.CrossSectionPaths)
                Assert.True(File.Exists(p));

            Assert.Equal(htmlPath, res.HtmlReportPath);
            Assert.True(File.Exists(htmlPath));
            string html = File.ReadAllText(htmlPath);
            Assert.Contains("AP214CD", html);
            Assert.Contains("datum321", html);
            Assert.DoesNotContain("http://", html, StringComparison.OrdinalIgnoreCase);

            // 2. Tiny unitless STL under Auto emits non-blocking UnitAdvisoryWarning without rescaling
            string tinyStl = StlFixtures.WriteCube(0.1);
            var tinyRes = ConversionPipeline.Run(tinyStl, new ConversionOptions
            {
                WorkingDirectory = Path.Combine(work, "out-tiny"),
                Mode = ConversionMode.Prismatic,
                WriteIges = false,
                InputUnits = InputUnitMode.Auto
            });
            Assert.True(tinyRes.IsValidSolid);
            Assert.Equal(1.0, tinyRes.AppliedScale, 6);
            Assert.False(string.IsNullOrWhiteSpace(tinyRes.UnitAdvisoryWarning));
            Assert.Contains(tinyRes.Warnings, w => w.Contains("unusually tiny", StringComparison.OrdinalIgnoreCase));

            var tinyReport = JsonSerializer.Deserialize<ConversionReport>(
                File.ReadAllText(Path.Combine(work, "out-tiny", "report.json")));
            Assert.NotNull(tinyReport);
            Assert.Equal(tinyRes.UnitAdvisoryWarning, tinyReport!.UnitAdvisory);
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }
}
