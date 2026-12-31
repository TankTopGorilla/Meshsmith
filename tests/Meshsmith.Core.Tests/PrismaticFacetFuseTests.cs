using System.Diagnostics;
using System.Globalization;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Report;
using Xunit;
using Xunit.Abstractions;

namespace Meshsmith.Core.Tests;

public sealed class PrismaticFacetFuseTests(ITestOutputHelper output)
{
    private static string TempWorkDir(string prefix)
    {
        var dir = Path.Combine(Path.GetTempPath(), $"meshsmith-{prefix}-{Guid.NewGuid():N}");
        Directory.CreateDirectory(dir);
        return dir;
    }

    /// <summary>
    /// Builds a deterministic watertight 5-level subdivided icosphere (20 * 4^5 = 20,480 triangles)
    /// displaced by multi-frequency organic harmonics so analytic surface recognition stays well
    /// below 15% area while remaining strictly manifold and closed.
    /// </summary>
    private static MeshData BuildDenseOrganicNoisyClosedMesh(int subdivisions = 5, double baseRadius = 50.0)
    {
        double phi = (1.0 + Math.Sqrt(5.0)) * 0.5;
        var verts = new List<Vec3>
        {
            new Vec3(-1,  phi, 0).Normalized(),
            new Vec3( 1,  phi, 0).Normalized(),
            new Vec3(-1, -phi, 0).Normalized(),
            new Vec3( 1, -phi, 0).Normalized(),

            new Vec3(0, -1,  phi).Normalized(),
            new Vec3(0,  1,  phi).Normalized(),
            new Vec3(0, -1, -phi).Normalized(),
            new Vec3(0,  1, -phi).Normalized(),

            new Vec3( phi, 0, -1).Normalized(),
            new Vec3( phi, 0,  1).Normalized(),
            new Vec3(-phi, 0, -1).Normalized(),
            new Vec3(-phi, 0,  1).Normalized()
        };

        var tris = new List<(int A, int B, int C)>
        {
            (0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11),
            (1, 5, 9), (5, 11, 4), (11, 10, 2), (10, 7, 6), (7, 1, 8),
            (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9),
            (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)
        };

        for (int level = 0; level < subdivisions; level++)
        {
            var midpointCache = new Dictionary<(int, int), int>(tris.Count * 2);
            int Midpoint(int i0, int i1)
            {
                var key = i0 < i1 ? (i0, i1) : (i1, i0);
                if (midpointCache.TryGetValue(key, out int idx)) return idx;
                idx = verts.Count;
                verts.Add(((verts[i0] + verts[i1]) * 0.5).Normalized());
                midpointCache[key] = idx;
                return idx;
            }

            var next = new List<(int, int, int)>(tris.Count * 4);
            foreach (var (a, b, c) in tris)
            {
                int ab = Midpoint(a, b);
                int bc = Midpoint(b, c);
                int ca = Midpoint(c, a);
                next.Add((a, ab, ca));
                next.Add((b, bc, ab));
                next.Add((c, ca, bc));
                next.Add((ab, bc, ca));
            }
            tris = next;
        }

        // Apply deterministic multi-frequency organic displacement so no analytic primitive fits.
        var displaced = new Vec3[verts.Count];
        for (int i = 0; i < verts.Count; i++)
        {
            var u = verts[i];
            double r = baseRadius
                + 4.5 * Math.Sin(3.0 * u.X + 2.0 * u.Y) * Math.Cos(2.0 * u.Z)
                + 2.8 * Math.Cos(5.0 * u.Y - 3.0 * u.Z)
                + 1.6 * Math.Sin(7.0 * u.X + 5.0 * u.Z)
                + 0.9 * Math.Cos(11.0 * u.X - 7.0 * u.Y + 9.0 * u.Z);
            displaced[i] = u * r;
        }

        var indices = new int[tris.Count * 3];
        for (int t = 0; t < tris.Count; t++)
        {
            indices[t * 3] = tris[t].A;
            indices[t * 3 + 1] = tris[t].B;
            indices[t * 3 + 2] = tris[t].C;
        }

        return new MeshData { Vertices = displaced, Indices = indices };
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
    public void DenseOrganicClosedMesh_TriggersPrismaticFacetFuse_FinishesFastAndRecommendsFreeform()
    {
        var work = TempWorkDir("facet-fuse-closed");
        try
        {
            var mesh = BuildDenseOrganicNoisyClosedMesh(subdivisions: 5);
            Assert.Equal(20_480, mesh.TriangleCount);
            var health = MeshHealth.Measure(mesh, MeshTopology.Build(mesh));
            Assert.True(health.IsWatertight);
            Assert.Equal(0, health.NonManifoldEdges);

            string stlPath = WriteBinaryStl(Path.Combine(work, "organic_20k.stl"), mesh);

            var sw = Stopwatch.StartNew();
            var result = ConversionPipeline.Run(stlPath, new ConversionOptions
            {
                WorkingDirectory = Path.Combine(work, "out"),
                Mode = ConversionMode.Prismatic,
                WriteIges = false
            });
            sw.Stop();

            string timingSummary = string.Join(", ", result.Timings.Select(kv =>
                string.Create(CultureInfo.InvariantCulture, $"{kv.Key}={kv.Value:F3}s")));
            output.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"FacetFuse closed ({mesh.TriangleCount} tris): wall={sw.Elapsed.TotalSeconds:F2}s, kind={result.Kind}, faces={result.FaceCount}, validSolid={result.IsValidSolid}, accepted={result.Accepted}, free={result.FreeEdges}, vol={result.Volume:F1}, timings=[{timingSummary}]"));
            output.WriteLine("Warnings: " + string.Join(" | ", result.Warnings));

            Assert.Equal("faceted_fallback", result.Kind);
            Assert.True(result.Accepted, string.Join("; ", result.Warnings));
            Assert.True(result.IsValidSolid, string.Join("; ", result.Warnings));
            Assert.Equal(0, result.FreeEdges);
            Assert.Equal(20_480, result.FaceCount);
            Assert.Equal(20_480, result.FacetedTriangles);
            Assert.Contains(result.Warnings, w =>
                w.Contains("Freeform", StringComparison.OrdinalIgnoreCase) &&
                w.Contains("--mode freeform", StringComparison.OrdinalIgnoreCase));
            Assert.True(File.Exists(result.StepPath));
            Assert.True(File.Exists(result.FacesPath));
            Assert.False(string.IsNullOrWhiteSpace(result.PreviewPath));
            Assert.True(File.Exists(result.PreviewPath));
            var preview = PreviewMeshCodec.Read(result.PreviewPath!);
            Assert.Contains(preview.Buckets, b => b.Kind == PreviewSurfaceKind.Faceted);
            Assert.NotNull(result.Deviation);
            Assert.True(result.Deviation!.SampleCount > 0);
            Assert.Equal(0.0, result.Deviation.MaxAbs, 9);

            double buildAndSew = result.Timings.GetValueOrDefault("building") + result.Timings.GetValueOrDefault("sewing");
            Assert.True(buildAndSew < 12.0,
                string.Create(CultureInfo.InvariantCulture, $"Expected fast building+sewing (< 12s), took {buildAndSew:F2}s [{timingSummary}]"));
            Assert.True(result.ElapsedSeconds < 30.0,
                string.Create(CultureInfo.InvariantCulture, $"Expected fast facet fuse (< 30s), took {result.ElapsedSeconds:F2}s (wall {sw.Elapsed.TotalSeconds:F2}s) [{timingSummary}]"));
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }

    [Fact]
    public void DenseOrganicOpenMesh_TriggersPrismaticFacetFuse_ExportsFastOpenCompound()
    {
        var work = TempWorkDir("facet-fuse-open");
        try
        {
            var closed = BuildDenseOrganicNoisyClosedMesh(subdivisions: 5);
            // Drop top cap (z > 35) to form an open >16k-triangle organic scan shell
            var openIdx = new List<int>(closed.Indices.Length);
            for (int t = 0; t < closed.TriangleCount; t++)
            {
                if (closed.Centroid(t).Z <= 35.0)
                {
                    openIdx.Add(closed.Indices[t * 3]);
                    openIdx.Add(closed.Indices[t * 3 + 1]);
                    openIdx.Add(closed.Indices[t * 3 + 2]);
                }
            }
            var openMesh = new MeshData { Vertices = closed.Vertices, Indices = openIdx.ToArray() };
            Assert.True(openMesh.TriangleCount > 15_500, $"Expected > 15,500 open triangles, got {openMesh.TriangleCount}");

            string stlPath = WriteBinaryStl(Path.Combine(work, "organic_open.stl"), openMesh);

            var sw = Stopwatch.StartNew();
            var result = ConversionPipeline.Run(stlPath, new ConversionOptions
            {
                WorkingDirectory = Path.Combine(work, "out"),
                Mode = ConversionMode.Prismatic,
                WriteIges = false
            });
            sw.Stop();

            string timingSummary = string.Join(", ", result.Timings.Select(kv =>
                string.Create(CultureInfo.InvariantCulture, $"{kv.Key}={kv.Value:F3}s")));
            output.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"FacetFuse open ({openMesh.TriangleCount} tris): wall={sw.Elapsed.TotalSeconds:F2}s, kind={result.Kind}, faces={result.FaceCount}, openShell={result.IsOpenShell}, validSolid={result.IsValidSolid}, free={result.FreeEdges}, timings=[{timingSummary}]"));

            Assert.Equal("faceted_fallback", result.Kind);
            Assert.True(result.IsOpenShell);
            Assert.False(result.IsValidSolid);
            Assert.True(result.FreeEdges > 0);
            Assert.Contains(result.Warnings, w => w.Contains("Freeform", StringComparison.OrdinalIgnoreCase));
            Assert.True(File.Exists(result.StepPath));
            string stepText = File.ReadAllText(result.StepPath);
            Assert.Contains("SHELL_BASED_SURFACE_MODEL", stepText, StringComparison.Ordinal);
            Assert.False(string.IsNullOrWhiteSpace(result.PreviewPath));
            Assert.True(File.Exists(result.PreviewPath));

            double buildAndSew = result.Timings.GetValueOrDefault("building") + result.Timings.GetValueOrDefault("sewing");
            Assert.True(buildAndSew < 12.0,
                string.Create(CultureInfo.InvariantCulture, $"Expected fast open building+sewing (< 12s), took {buildAndSew:F2}s [{timingSummary}]"));
            Assert.True(result.ElapsedSeconds < 30.0,
                string.Create(CultureInfo.InvariantCulture, $"Expected fast open facet fuse (< 30s), took {result.ElapsedSeconds:F2}s (wall {sw.Elapsed.TotalSeconds:F2}s) [{timingSummary}]"));

            // With --strict-solid (RequireClosedSolid = true), the open faceted fuse MUST be rejected.
            var strictRes = ConversionPipeline.Run(stlPath, new ConversionOptions
            {
                WorkingDirectory = Path.Combine(work, "out-strict"),
                Mode = ConversionMode.Prismatic,
                WriteIges = false,
                RequireClosedSolid = true
            });
            Assert.True(strictRes.IsOpenShell);
            Assert.False(strictRes.IsValidSolid);
            Assert.False(strictRes.Accepted);
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }

    [Fact]
    public void SolidVerdict_RefusesOpenShellInStrictModeEvenWhenArtifactCheckIsSkipped()
    {
        var skipped = Meshsmith.Core.Export.ArtifactCheck.Skipped("over verify limit");
        var strict = SolidVerdict.Decide(bodyValid: true, skipped, closed: false, freeEdges: 12, requireClosedSolid: true);
        Assert.False(strict.Valid);

        var relaxed = SolidVerdict.Decide(bodyValid: true, skipped, closed: false, freeEdges: 12, requireClosedSolid: false);
        Assert.True(relaxed.Valid);

        // Verified STEP with 0 solids (OPEN_SHELL) must also be refused in strict mode even when closed=true.
        var zeroSolidVerified = new Meshsmith.Core.Export.ArtifactCheck(
            Meshsmith.Core.Export.ArtifactStatus.Verified, 10, 0, 0, 0, true, "ok (solids regrouped 1 -> 0)");
        var strictZero = SolidVerdict.Decide(bodyValid: false, zeroSolidVerified, closed: true, freeEdges: 4, requireClosedSolid: true);
        Assert.False(strictZero.Valid);

        // Legacy non-strict behavior preserves verified read-back acceptance.
        var relaxedZero = SolidVerdict.Decide(bodyValid: false, zeroSolidVerified, closed: true, freeEdges: 4, requireClosedSolid: false);
        Assert.True(relaxedZero.Valid);
    }

    [Fact]
    public void MixedAnalyticAndFacetedOpenMeshAbove50k_EnteringRebuildAllFaceted_HonorsOpenShellStrictSolidAndFastPaths()
    {
        var work = TempWorkDir("facet-fuse-rebuild50k");
        try
        {
            // Build a >50k-triangle open mesh where analytic area >= 15% and initial faceted tris <= 50k,
            // so initial facetedFuseTriggered is false, sewing fails (open), and RebuildAllFaceted >50k fires.
            var verts = new List<Vec3>();
            var indices = new List<int>();

            // 1. Flat open planar deck: 140 x 140 grid = 39,200 triangles (area = 40,000 mm², 100% plane)
            const int deckN = 140;
            const double deckSize = 200.0;
            for (int j = 0; j <= deckN; j++)
            {
                for (int i = 0; i <= deckN; i++)
                {
                    verts.Add(new Vec3(deckSize * i / deckN, deckSize * j / deckN, 0.0));
                }
            }
            for (int j = 0; j < deckN; j++)
            {
                for (int i = 0; i < deckN; i++)
                {
                    int v00 = j * (deckN + 1) + i;
                    int v10 = v00 + 1;
                    int v01 = v00 + (deckN + 1);
                    int v11 = v01 + 1;
                    indices.Add(v00); indices.Add(v10); indices.Add(v11);
                    indices.Add(v00); indices.Add(v11); indices.Add(v01);
                }
            }

            // 2. Displaced noisy open organic sheet: 80 x 80 grid = 12,800 triangles (faceted)
            int baseOff = verts.Count;
            const int sheetN = 80;
            const double sheetSize = 120.0;
            for (int j = 0; j <= sheetN; j++)
            {
                for (int i = 0; i <= sheetN; i++)
                {
                    double x = 40.0 + sheetSize * i / sheetN;
                    double y = 40.0 + sheetSize * j / sheetN;
                    double z = 30.0
                        + 6.0 * Math.Sin(0.11 * x + 0.07 * y)
                        + 3.5 * Math.Cos(0.17 * y - 0.13 * x)
                        + 1.5 * Math.Sin(0.29 * x + 0.23 * y);
                    verts.Add(new Vec3(x, y, z));
                }
            }
            for (int j = 0; j < sheetN; j++)
            {
                for (int i = 0; i < sheetN; i++)
                {
                    int v00 = baseOff + j * (sheetN + 1) + i;
                    int v10 = v00 + 1;
                    int v01 = v00 + (sheetN + 1);
                    int v11 = v01 + 1;
                    indices.Add(v00); indices.Add(v10); indices.Add(v11);
                    indices.Add(v00); indices.Add(v11); indices.Add(v01);
                }
            }

            var mesh = new MeshData { Vertices = verts.ToArray(), Indices = indices.ToArray() };
            Assert.Equal(52_000, mesh.TriangleCount);
            string stlPath = WriteBinaryStl(Path.Combine(work, "mixed_52k_open.stl"), mesh);

            // Default (RequireClosedSolid = false): enters RebuildAllFaceted -> fast faceted fuse -> open compound.
            var sw = Stopwatch.StartNew();
            var relaxed = ConversionPipeline.Run(stlPath, new ConversionOptions
            {
                WorkingDirectory = Path.Combine(work, "out-relaxed"),
                Mode = ConversionMode.Prismatic,
                RepairMesh = false,
                WriteIges = false
            });
            sw.Stop();

            string timingSummary = string.Join(", ", relaxed.Timings.Select(kv =>
                string.Create(CultureInfo.InvariantCulture, $"{kv.Key}={kv.Value:F3}s")));
            output.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"Rebuild50k relaxed: wall={sw.Elapsed.TotalSeconds:F2}s, kind={relaxed.Kind}, faces={relaxed.FaceCount}, valid={relaxed.IsValidSolid}, open={relaxed.IsOpenShell}, accepted={relaxed.Accepted}, free={relaxed.FreeEdges}, timings=[{timingSummary}]"));

            Assert.Equal("faceted_fallback", relaxed.Kind);
            Assert.True(relaxed.IsOpenShell);
            Assert.False(relaxed.IsValidSolid);
            Assert.True(relaxed.Accepted);
            Assert.True(relaxed.FreeEdges > 0);
            Assert.NotNull(relaxed.Deviation);
            Assert.Equal(0.0, relaxed.Deviation!.MaxAbs, 9);
            Assert.False(string.IsNullOrWhiteSpace(relaxed.PreviewPath));
            Assert.True(File.Exists(relaxed.PreviewPath));
            double validating = relaxed.Timings.GetValueOrDefault("validating");
            Assert.True(validating < 5.0,
                string.Create(CultureInfo.InvariantCulture, $"Expected fast faceted preview/deviation validating < 5s, took {validating:F2}s [{timingSummary}]"));

            // Strict (--strict-solid): MUST reject open >50k RebuildAllFaceted output.
            var strict = ConversionPipeline.Run(stlPath, new ConversionOptions
            {
                WorkingDirectory = Path.Combine(work, "out-strict"),
                Mode = ConversionMode.Prismatic,
                RepairMesh = false,
                WriteIges = false,
                RequireClosedSolid = true
            });

            Assert.Equal("faceted_fallback", strict.Kind);
            Assert.True(strict.IsOpenShell);
            Assert.False(strict.IsValidSolid);
            Assert.False(strict.Accepted);
            Assert.True(strict.FreeEdges > 0);
            Assert.True(strict.Timings.GetValueOrDefault("validating") < 5.0);
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void StrictSolid_RejectsOpen10TriBoxAndOpen5kSheet_ConsistentlyWithAndWithoutVerification(bool verifyArtifacts)
    {
        var work = TempWorkDir($"strict-open-v{verifyArtifacts}");
        try
        {
            // 1. 10-triangle open box (5 faces, top face removed, 4 free edges, <4k verify cap)
            var boxVerts = new Vec3[]
            {
                new(0, 0, 0), new(10, 0, 0), new(10, 10, 0), new(0, 10, 0),
                new(0, 0, 10), new(10, 0, 10), new(10, 10, 10), new(0, 10, 10)
            };
            var boxIdx = new int[]
            {
                0, 2, 1, 0, 3, 2, // bottom
                0, 1, 5, 0, 5, 4, // front
                1, 2, 6, 1, 6, 5, // right
                2, 3, 7, 2, 7, 6, // back
                3, 0, 4, 3, 4, 7  // left (top omitted -> 4 free edges)
            };
            var openBox = new MeshData { Vertices = boxVerts, Indices = boxIdx };
            string boxStl = WriteBinaryStl(Path.Combine(work, "open_box_10.stl"), openBox);

            var boxRes = ConversionPipeline.Run(boxStl, new ConversionOptions
            {
                WorkingDirectory = Path.Combine(work, "out-box"),
                Mode = ConversionMode.Prismatic,
                RepairMesh = false,
                WriteIges = false,
                VerifyArtifacts = verifyArtifacts,
                RequireClosedSolid = true
            });
            Assert.False(boxRes.IsValidSolid);
            Assert.False(boxRes.Accepted);
            Assert.True(boxRes.FreeEdges > 0);

            // 2. 5,000-triangle open curved sheet (between 4k verify cap and 50k facet fuse)
            const int n = 50; // 50*50*2 = 5,000 tris
            var sheetVerts = new Vec3[(n + 1) * (n + 1)];
            for (int j = 0; j <= n; j++)
            {
                for (int i = 0; i <= n; i++)
                {
                    double x = 100.0 * i / n;
                    double y = 100.0 * j / n;
                    double z = 5.0 * Math.Sin(0.08 * x) * Math.Cos(0.08 * y);
                    sheetVerts[j * (n + 1) + i] = new Vec3(x, y, z);
                }
            }
            var sheetIdx = new int[n * n * 6];
            int k = 0;
            for (int j = 0; j < n; j++)
            {
                for (int i = 0; i < n; i++)
                {
                    int v00 = j * (n + 1) + i;
                    int v10 = v00 + 1;
                    int v01 = v00 + (n + 1);
                    int v11 = v01 + 1;
                    sheetIdx[k++] = v00; sheetIdx[k++] = v10; sheetIdx[k++] = v11;
                    sheetIdx[k++] = v00; sheetIdx[k++] = v11; sheetIdx[k++] = v01;
                }
            }
            var openSheet = new MeshData { Vertices = sheetVerts, Indices = sheetIdx };
            Assert.Equal(5_000, openSheet.TriangleCount);
            string sheetStl = WriteBinaryStl(Path.Combine(work, "open_sheet_5k.stl"), openSheet);

            var sheetRes = ConversionPipeline.Run(sheetStl, new ConversionOptions
            {
                WorkingDirectory = Path.Combine(work, "out-sheet"),
                Mode = ConversionMode.Prismatic,
                RepairMesh = false,
                WriteIges = false,
                VerifyArtifacts = verifyArtifacts,
                RequireClosedSolid = true
            });
            Assert.False(sheetRes.IsValidSolid);
            Assert.False(sheetRes.Accepted);
            Assert.True(sheetRes.FreeEdges > 0);
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }
}
