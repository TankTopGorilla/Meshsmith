using Meshsmith.Core.Freeform;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Xunit;
using Xunit.Abstractions;

namespace Meshsmith.Core.Tests.Freeform;

public sealed class BoundaryAndHolePreservationTests(ITestOutputHelper output)
{
    private static double CurvedBumperZ(double x, double y) =>
        18.0 * Math.Cos((x - 60.0) / 100.0) + 6.0 * Math.Sin((y - 40.0) / 60.0);

    /// <summary>
    /// Builds a curved bumper sheet (120 x 80 mm) with an exact circular 6 mm mounting hole,
    /// an exact circular 12 mm mounting hole, and a &lt; 3 mm jagged pinhole dropout.
    /// </summary>
    private static MeshData BuildCurvedBumperWithHolesAndPinhole(bool includeJaggedSlit = false)
    {
        const int nx = 120;
        const int ny = 80;
        const double cell = 1.0;

        var holes = new (double Cx, double Cy, double R)[]
        {
            (32.0, 40.0, 3.0), // Ø6 mm circular mounting hole (P ~ 18.85 mm)
            (84.0, 40.0, 6.0)  // Ø12 mm circular mounting hole (P ~ 37.70 mm)
        };

        bool SkipCell(int i, int j)
        {
            double cx = (i + 0.5) * cell;
            double cy = (j + 0.5) * cell;
            foreach (var h in holes)
            {
                double dx = cx - h.Cx, dy = cy - h.Cy;
                if (dx * dx + dy * dy <= h.R * h.R) return true;
            }
            // Small < 3 mm jagged pinhole (2 cells in L-shape -> diameter ~ 2.2 mm, P ~ 6 mm)
            if ((i == 56 && j == 20) || (i == 57 && j == 20))
                return true;

            // Optional narrow jagged crack/slit (1 x 10 mm -> P = 22 mm, low circularity ~ 0.26)
            if (includeJaggedSlit && j == 62 && i >= 52 && i < 62)
                return true;

            return false;
        }

        int cols = nx + 1;
        var verts = new Vec3[(nx + 1) * (ny + 1)];
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            double x = i * cell, y = j * cell;
            verts[j * cols + i] = new Vec3(x, y, CurvedBumperZ(x, y));
        }

        var idx = new List<int>(nx * ny * 6);
        var edgeUse = new Dictionary<(int, int), int>(nx * ny * 3);

        void AddTri(int a, int b, int c)
        {
            idx.Add(a); idx.Add(b); idx.Add(c);
            Inc(a, b); Inc(b, c); Inc(c, a);
        }
        void Inc(int u, int v)
        {
            var k = u < v ? (u, v) : (v, u);
            edgeUse[k] = edgeUse.TryGetValue(k, out int c) ? c + 1 : 1;
        }

        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            if (SkipCell(i, j)) continue;
            int a = j * cols + i;
            int b = a + 1;
            int c = a + cols + 1;
            int d = a + cols;
            AddTri(a, b, c);
            AddTri(a, c, d);
        }

        // Snap the boundary vertices of each circular mounting hole smoothly onto the exact circle
        // so the holes represent real machined circular cutouts on the curved bumper sheet.
        var openVerts = new HashSet<int>();
        foreach (var ((u, v), count) in edgeUse)
        {
            if (count != 1) continue;
            openVerts.Add(u);
            openVerts.Add(v);
        }

        foreach (int v in openVerts)
        {
            var p = verts[v];
            if (p.X <= 0.5 || p.X >= nx * cell - 0.5 || p.Y <= 0.5 || p.Y >= ny * cell - 0.5)
                continue;
            foreach (var h in holes)
            {
                double dx = p.X - h.Cx, dy = p.Y - h.Cy;
                double d = Math.Sqrt(dx * dx + dy * dy);
                if (d > 1e-6 && d <= h.R + 1.5)
                {
                    double sx = h.Cx + dx * (h.R / d);
                    double sy = h.Cy + dy * (h.R / d);
                    verts[v] = new Vec3(sx, sy, CurvedBumperZ(sx, sy));
                    break;
                }
            }
        }

        return new MeshData { Vertices = verts, Indices = idx.ToArray() };
    }

    [Fact]
    public void ScanCleanOptionsDefaultMaxHolePerimeterIs18Mm()
    {
        var opts = new ScanCleanOptions();
        Assert.Equal(18.0, opts.MaxHolePerimeterMm);
    }

    [Fact]
    public void IsFunctionalMountingHoleDistinguishesBoltHolesAndSlotsFromPinholesAndCracks()
    {
        // 1. Ø6 mm circular hole on curved bumper surface (16 vertices, P ~ 18.7 mm) -> TRUE
        var verts6 = new List<Vec3>();
        var loop6 = new List<int>();
        for (int i = 0; i < 16; i++)
        {
            double ang = 2.0 * Math.PI * i / 16;
            double x = 32.0 + 3.0 * Math.Cos(ang);
            double y = 40.0 + 3.0 * Math.Sin(ang);
            loop6.Add(verts6.Count);
            verts6.Add(new Vec3(x, y, CurvedBumperZ(x, y)));
        }
        Assert.True(ScanCleaner.IsFunctionalMountingHole(loop6, verts6));

        // 2. 2:1 stadium mounting slot (width 6 mm, straight run 6 mm -> circularity ~ 0.85) -> TRUE
        var vertsSlot = new List<Vec3>();
        var loopSlot = new List<int>();
        for (int i = 0; i < 8; i++)
        {
            double ang = -Math.PI * 0.5 + Math.PI * i / 7;
            loopSlot.Add(vertsSlot.Count);
            vertsSlot.Add(new Vec3(3.0 + 3.0 * Math.Cos(ang), 3.0 * Math.Sin(ang), 0.0));
        }
        for (int i = 0; i < 8; i++)
        {
            double ang = Math.PI * 0.5 + Math.PI * i / 7;
            loopSlot.Add(vertsSlot.Count);
            vertsSlot.Add(new Vec3(-3.0 + 3.0 * Math.Cos(ang), 3.0 * Math.Sin(ang), 0.0));
        }
        Assert.True(ScanCleaner.IsFunctionalMountingHole(loopSlot, vertsSlot));

        // 3. Tiny Ø2.4 mm pinhole (P ~ 7.5 mm < 10 mm) -> FALSE
        var vertsTiny = new List<Vec3>();
        var loopTiny = new List<int>();
        for (int i = 0; i < 12; i++)
        {
            double ang = 2.0 * Math.PI * i / 12;
            loopTiny.Add(vertsTiny.Count);
            vertsTiny.Add(new Vec3(1.2 * Math.Cos(ang), 1.2 * Math.Sin(ang), 0.0));
        }
        Assert.False(ScanCleaner.IsFunctionalMountingHole(loopTiny, vertsTiny));

        // 4. Jagged star pinhole with P > 10 mm but low circularity (< 0.58) -> FALSE
        var vertsStar = new List<Vec3>();
        var loopStar = new List<int>();
        for (int i = 0; i < 16; i++)
        {
            double ang = 2.0 * Math.PI * i / 16;
            double r = (i % 2 == 0) ? 5.0 : 1.0;
            loopStar.Add(vertsStar.Count);
            vertsStar.Add(new Vec3(r * Math.Cos(ang), r * Math.Sin(ang), 0.0));
        }
        Assert.False(ScanCleaner.IsFunctionalMountingHole(loopStar, vertsStar));

        // 5. Wildly non-planar 3D tear (max plane distance > 0.15 * effRadius) -> FALSE
        var vertsNonPlanar = new List<Vec3>();
        var loopNonPlanar = new List<int>();
        for (int i = 0; i < 16; i++)
        {
            double ang = 2.0 * Math.PI * i / 16;
            double z = 3.0 * Math.Sin(2.0 * ang);
            loopNonPlanar.Add(vertsNonPlanar.Count);
            vertsNonPlanar.Add(new Vec3(5.0 * Math.Cos(ang), 5.0 * Math.Sin(ang), z));
        }
        Assert.False(ScanCleaner.IsFunctionalMountingHole(loopNonPlanar, vertsNonPlanar));
    }

    [Fact]
    public void ScanCleanerPreserves6MmAnd12MmMountingHolesWhileFillingSmallPinholes()
    {
        // Default MaxHolePerimeterMm = 18.0: preserves Ø6 mm & Ø12 mm holes, fills < 3 mm pinhole
        var mesh = BuildCurvedBumperWithHolesAndPinhole(includeJaggedSlit: false);
        var (cleanedDefault, repDefault) = ScanCleaner.Clean(mesh, new ScanCleanOptions(DenoiseIterations: 0));
        output.WriteLine($"Default clean (18 mm): {repDefault.Describe()}");

        Assert.Equal(1, repDefault.HolesFilled);
        Assert.Equal(3, repDefault.OpenLoopsPreserved); // outer border + Ø6 mm + Ø12 mm
        Assert.DoesNotContain(true, MeshTopology.Build(cleanedDefault).NonManifold);

        // Even with legacy MaxHolePerimeterMm = 80.0 (<= 85.0): IsFunctionalMountingHole preserves
        // both Ø6 mm and Ø12 mm circular mounting holes while filling both the < 3 mm pinhole and jagged slit!
        var meshWithSlit = BuildCurvedBumperWithHolesAndPinhole(includeJaggedSlit: true);
        var (cleaned80, rep80) = ScanCleaner.Clean(meshWithSlit, new ScanCleanOptions(
            MaxHolePerimeterMm: 80.0, DenoiseIterations: 0));
        output.WriteLine($"80 mm clean + slit: {rep80.Describe()}");

        Assert.Equal(2, rep80.HolesFilled); // < 3 mm pinhole + narrow jagged slit
        Assert.Equal(3, rep80.OpenLoopsPreserved); // outer border + Ø6 mm + Ø12 mm
        Assert.DoesNotContain(true, MeshTopology.Build(cleaned80).NonManifold);
    }

    [Fact]
    public void ThinWallDetectorEliminatesSyntheticRimSawteethAndDecomposesS13Cleanly()
    {
        // Build a closed 200 x 100 x 3 mm thin plate with synthetic rim sawtooth defects on BOTH skins:
        //  (1) A 1-triangle beveled sawtooth ear tilted at 52 deg (< 60 deg so flood-fill grabs it,
        //      > 45 deg so morphological ear-trimming must remove it!).
        //  (2) A 1-triangle boundary notch tilted at 66 deg (> 60 deg so flood-fill skips it,
        //      <= 75 deg with 2 skin neighbors so morphological notch-filling must absorb it!).
        var plate = BuildThinPlateWithSyntheticRimSawteeth(
            nx: 16, ny: 8, width: 200.0, height: 100.0, thickness: 3.0);

        var decomp = ThinWallDetector.TryDecompose(plate);
        Assert.NotNull(decomp);
        Assert.InRange(decomp!.EstimatedThicknessMm, 2.5, 3.5);
        Assert.True(decomp.CombinedSkinAreaRatio > 0.85);

        // Verify zero remaining 1-triangle >45 deg beveled sawtooth ears on either extracted skin
        Assert.Equal(0, CountSteepSawtoothEars(decomp.OuterSkin, 45.0));
        Assert.Equal(0, CountSteepSawtoothEars(decomp.InnerSkin, 45.0));

        // Verify the 66 deg 1-triangle boundary notch was absorbed back into OuterSkin (4-tri notch cell
        // yields 16*8*2 + 2 = 258 tris) while the 52 deg beveled rim ear was trimmed off!
        var outerTopo = MeshTopology.Build(decomp.OuterSkin);
        Assert.DoesNotContain(true, outerTopo.NonManifold);
        var innerTopo = MeshTopology.Build(decomp.InnerSkin);
        Assert.DoesNotContain(true, innerTopo.NonManifold);
        Assert.Equal(16 * 8 * 2 + 2, decomp.OuterSkin.TriangleCount);
        Assert.Equal(16 * 8 * 2, decomp.InnerSkin.TriangleCount);

        // Integration check on real S13_Custom_Bumper.stl when present locally
        string? repoRoot = FindRepoRoot();
        if (repoRoot is not null)
        {
            string s13Path = Path.Combine(repoRoot, "benchmarks", "scans", "S13_Custom_Bumper.stl");
            if (File.Exists(s13Path))
            {
                var s13 = MeshWelder.Weld(StlReader.Read(s13Path), 1e-4);
                var (s13Clean, _) = ScanCleaner.Clean(s13, new ScanCleanOptions(DenoiseIterations: 0));
                var s13Thin = ThinWallDetector.TryDecompose(s13Clean);
                Assert.NotNull(s13Thin);
                Assert.InRange(s13Thin!.EstimatedThicknessMm, 1.5, 5.0);
                Assert.True(s13Thin.CombinedSkinAreaRatio > 0.85);
                Assert.DoesNotContain(true, MeshTopology.Build(s13Thin.OuterSkin).NonManifold);
                Assert.DoesNotContain(true, MeshTopology.Build(s13Thin.InnerSkin).NonManifold);
                int outerEars = CountSteepSawtoothEars(s13Thin.OuterSkin, 45.0);
                int innerEars = CountSteepSawtoothEars(s13Thin.InnerSkin, 45.0);
                output.WriteLine($"S13 ThinWall: outer={s13Thin.OuterSkin.TriangleCount} (ears={outerEars}), inner={s13Thin.InnerSkin.TriangleCount} (ears={innerEars}), thick={s13Thin.EstimatedThicknessMm:F3}mm");
                Assert.Equal(0, outerEars);
                Assert.Equal(0, innerEars);
            }
        }
    }

    private static int CountSteepSawtoothEars(MeshData skin, double angleDeg)
    {
        var topo = MeshTopology.Build(skin);
        double cosThresh = Math.Cos(angleDeg * Math.PI / 180.0);
        int ears = 0;
        for (int t = 0; t < skin.TriangleCount; t++)
        {
            int nbs = 0;
            int singleNb = -1;
            for (int e = 0; e < 3; e++)
            {
                int nb = topo.Neighbor[t * 3 + e];
                if (nb >= 0) { nbs++; singleNb = nb; }
            }
            if (nbs != 1) continue;
            if (Vec3.Dot(skin.Normal(t), skin.Normal(singleNb)) < cosThresh)
                ears++;
        }
        return ears;
    }

    private static MeshData BuildThinPlateWithSyntheticRimSawteeth(
        int nx, int ny, double width, double height, double thickness)
    {
        int cols = nx + 1;
        int nSheet = (nx + 1) * (ny + 1);
        double dx = width / nx;
        double dy = height / ny;

        var verts = new List<Vec3>(nSheet * 2 + 4);
        // Top (+Z) sheet
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
            verts.Add(new Vec3(i * dx, j * dy, thickness * 0.5));
        // Bottom (-Z) sheet
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
            verts.Add(new Vec3(i * dx, j * dy, -thickness * 0.5));

        var idx = new List<int>();

        // 1. Top and bottom grid faces, EXCEPT cell (nx/2, 0) on top has a 66-deg tilted boundary notch
        //    on its outer-edge triangle, and the rim edge at (nx/4, ny) gets a 52-deg beveled sawtooth ear!
        int notchI = nx / 2;
        int earI = nx / 4;

        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            int a = j * cols + i;
            int b = a + 1;
            int c = a + cols + 1;
            int d = a + cols;

            // For the notch cell (notchI, 0): triangulate with diagonal (b, d) so triangle (a, b, d)
            // shares edge (b, d) with (b, c, d) and edge (a, d) with cell (notchI-1, 0), and its 3rd
            // edge (a, b) is on the rim! By slightly dropping vertex a's rim partner? Even cleaner:
            // split edge (a, b) with an inset midpoint tilted 66 deg from +Z so it sits between two
            // top-sheet triangles (sharing >= 2 edges with top) yet has 66 deg dihedral (> 60, <= 75)!
            if (j == 0 && i == notchI)
            {
                // Make a 1-triangle boundary notch on y = 0 tilted at 70 deg toward +Y (+Z, +Y):
                // - Dihedral to both adjacent outerSet triangles (a, vNotch, d) and (vNotch, b, c) is ~70 deg (> 60 deg),
                //   so initial flood-fill skips it and leaves a 1-triangle notch in OuterSkin.
                // - Dihedral to the -Y rim is 160 deg, so it never merges with the rim.
                // - Average normal of its 2 outerSet neighbors is (0, 0, +1); Dot = cos(70 deg) = 0.342 >= cos(75 deg),
                //   so morphological notch-filling MUST absorb it back into OuterSkin!
                double xm = (i + 0.5) * dx;
                double dzNotch = 0.8;
                double dyNotch = dzNotch / Math.Tan(70.0 * Math.PI / 180.0);
                int vNotch = verts.Count;
                verts.Add(new Vec3(xm, dyNotch, thickness * 0.5 - dzNotch));

                idx.Add(a); idx.Add(b); idx.Add(vNotch);      // 70 deg notch (shares 2 edges with outerSet)
                idx.Add(a); idx.Add(vNotch); idx.Add(d);      // ~7 deg (in outerSet)
                idx.Add(vNotch); idx.Add(b); idx.Add(c);      // ~7 deg (in outerSet)
                idx.Add(d); idx.Add(vNotch); idx.Add(c);      // ~4 deg (in outerSet)
            }
            else
            {
                idx.Add(a); idx.Add(b); idx.Add(c);
                idx.Add(a); idx.Add(c); idx.Add(d);
            }

            // Bottom (-Z)
            int ia = a + nSheet, ib = b + nSheet, ic = c + nSheet, id = d + nSheet;
            idx.Add(ia); idx.Add(ic); idx.Add(ib);
            idx.Add(ia); idx.Add(id); idx.Add(ic);
        }

        // Build rim around perimeter, inserting a 52-deg beveled 1-triangle sawtooth ear at y = height, i = earI
        // on the top rim AND symmetrically on the bottom rim!
        void AddFlatRim(int a, int b)
        {
            int ia = a + nSheet, ib = b + nSheet;
            idx.Add(b); idx.Add(a); idx.Add(ia);
            idx.Add(b); idx.Add(ia); idx.Add(ib);
        }

        void AddBeveledEarRim(int a, int b)
        {
            // Insert an upward-flaring 52 deg 1-triangle sawtooth ear attached to top edge (b, a):
            // Normal of (b, a, vEar) = (0, -sin 52 deg, +cos 52 deg):
            // - Angle from top (+Z) = 52 deg (< 60 deg -> initial flood-fill grabs it into OuterSkin;
            //   > 45 deg -> morphological ear-trimming MUST strip it back out!).
            // - Angle from +Y rim / underside triangles > 110 deg, so it never bridges top to bottom.
            int ia = a + nSheet, ib = b + nSheet;
            var midTop = (verts[a] + verts[b]) * 0.5;
            double dzEar = 1.5;
            double dyOut = dzEar / Math.Tan(52.0 * Math.PI / 180.0);
            int vEar = verts.Count;
            verts.Add(new Vec3(midTop.X, midTop.Y + dyOut, midTop.Z + dzEar));

            idx.Add(b); idx.Add(a); idx.Add(vEar);
            idx.Add(a); idx.Add(ia); idx.Add(vEar);
            idx.Add(ia); idx.Add(ib); idx.Add(vEar);
            idx.Add(ib); idx.Add(b); idx.Add(vEar);
        }

        for (int i = 0; i < nx; i++) AddFlatRim(i, i + 1);
        for (int j = 0; j < ny; j++) AddFlatRim(j * cols + nx, (j + 1) * cols + nx);
        for (int i = nx; i > 0; i--)
        {
            if (i - 1 == earI) AddBeveledEarRim(ny * cols + i, ny * cols + i - 1);
            else AddFlatRim(ny * cols + i, ny * cols + i - 1);
        }
        for (int j = ny; j > 0; j--) AddFlatRim(j * cols, (j - 1) * cols);

        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }

    [Fact]
    public void BoundaryContourCleanerSmoothsSawtoothArcsKeeps90DegCornersAndProjectsAccurately()
    {
        // Part A: 100 x 80 mm rectangular sheet with alternating +/-1.2 mm sawtooth jags along its 4 sides,
        //         while its 4 geometric 90 deg corners remain crisp.
        const int nx = 25;
        const int ny = 20;
        const double cell = 4.0;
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
                if (j == 0) y += (i % 2 == 0 ? 1.2 : -1.2);
                else if (j == ny) y += (i % 2 == 0 ? -1.2 : 1.2);
                else if (i == 0) x += (j % 2 == 0 ? 1.2 : -1.2);
                else if (i == nx) x += (j % 2 == 0 ? -1.2 : 1.2);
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

        // Exactly 4 sharp 90 deg corners preserved at exact corner coordinates
        var detectedCorners = new List<Vec3>();
        for (int i = 0; i < loop.Points.Length; i++)
            if (loop.IsCorner[i]) detectedCorners.Add(loop.Points[i]);

        Assert.Equal(4, detectedCorners.Count);
        var expectedCorners = new Vec3[] { new(0, 0, 0), new(100, 0, 0), new(100, 80, 0), new(0, 80, 0) };
        foreach (var ec in expectedCorners)
            Assert.Contains(detectedCorners, dc => (dc - ec).Length < 1e-6);

        // Sawtooth RMS deviation from the exact rectangle boundary must drop significantly
        double rmsBefore = 0.0;
        int rawCnt = 0;
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            if (i != 0 && i != nx && j != 0 && j != ny) continue;
            double e = DistToRectBoundary(verts[j * cols + i], 100.0, 80.0);
            rmsBefore += e * e;
            rawCnt++;
        }
        rmsBefore = Math.Sqrt(rmsBefore / rawCnt);

        double rmsAfter = 0.0;
        foreach (var p in loop.Points)
        {
            double e = DistToRectBoundary(p, 100.0, 80.0);
            rmsAfter += e * e;
        }
        rmsAfter = Math.Sqrt(rmsAfter / loop.Points.Length);
        output.WriteLine($"Sawtooth rectangle boundary RMS: before={rmsBefore:F3} mm -> after={rmsAfter:F3} mm");
        Assert.True(rmsAfter < rmsBefore * 0.35, $"Expected sawtooth fairing to slash RMS deviation: before={rmsBefore:F3}, after={rmsAfter:F3}");

        // TryProject accuracy on smooth edge, sharp corner, and out-of-range query
        Assert.True(loopSet.TryProject(new Vec3(50.0, -2.0, 0.0), maxDist: 5.0, out var projEdge, out var tanEdge, out bool edgeCorner));
        Assert.InRange(projEdge.X, 49.5, 50.5);
        Assert.InRange(Math.Abs(projEdge.Y), 0.0, 0.4);
        Assert.False(edgeCorner);
        Assert.True(Math.Abs(tanEdge.X) > 0.95);

        Assert.True(loopSet.TryProject(new Vec3(101.5, -1.5, 0.0), maxDist: 5.0, out var projCorner, out _, out bool hitCorner));
        Assert.True((projCorner - new Vec3(100, 0, 0)).Length < 1e-6);
        Assert.True(hitCorner);

        Assert.False(loopSet.TryProject(new Vec3(50.0, -30.0, 0.0), maxDist: 5.0, out _, out _, out _));

        // SnapCornerIfNear snaps near corners and ignores mid-edge points
        var snappedCorner = loopSet.SnapCornerIfNear(new Vec3(98.5, 1.0, 0.0), cornerSnapRadius: 3.0, out bool didSnap);
        Assert.True(didSnap);
        Assert.True((snappedCorner - new Vec3(100, 0, 0)).Length < 1e-6);

        var unsnapped = loopSet.SnapCornerIfNear(new Vec3(50.0, 0.5, 0.0), cornerSnapRadius: 3.0, out bool didSnapMid);
        Assert.False(didSnapMid);
        Assert.Equal(new Vec3(50.0, 0.5, 0.0), unsnapped);

        // Part B: Annulus with +/-0.8 mm radial sawtooth on smooth R = 30 mm inner circle -> smooths sawtooth
        //         with 0 false corners and negligible radius shrinkage!
        const int segs = 48;
        const double rIn = 30.0;
        const double rOut = 80.0;
        var annVerts = new Vec3[segs * 2];
        var annIdx = new List<int>(segs * 6);
        for (int i = 0; i < segs; i++)
        {
            double ang = 2.0 * Math.PI * i / segs;
            double rJagged = rIn + (i % 2 == 0 ? 0.8 : -0.8);
            annVerts[i] = new Vec3(rJagged * Math.Cos(ang), rJagged * Math.Sin(ang), 0.0);
            annVerts[segs + i] = new Vec3(rOut * Math.Cos(ang), rOut * Math.Sin(ang), 0.0);
        }
        for (int i = 0; i < segs; i++)
        {
            int ni = (i + 1) % segs;
            int a = i, b = ni, c = segs + ni, d = segs + i;
            annIdx.Add(a); annIdx.Add(c); annIdx.Add(b);
            annIdx.Add(a); annIdx.Add(d); annIdx.Add(c);
        }
        var annulus = new MeshData { Vertices = annVerts, Indices = annIdx.ToArray() };
        var annLoops = BoundaryContourCleaner.ExtractAndFair(annulus, cornerAngleDeg: 32.0);
        Assert.Equal(2, annLoops.Loops.Count);
        var innerLoop = annLoops.Loops[1]; // sorted by descending perimeter

        Assert.DoesNotContain(true, innerLoop.IsCorner);
        double meanR = innerLoop.Points.Average(p => Math.Sqrt(p.X * p.X + p.Y * p.Y));
        double rmsRadial = Math.Sqrt(innerLoop.Points.Average(p =>
        {
            double dr = Math.Sqrt(p.X * p.X + p.Y * p.Y) - rIn;
            return dr * dr;
        }));
        output.WriteLine($"Sawtooth circle R=30 mm: meanR={meanR:F3} mm, radialRMS={rmsRadial:F3} mm (was 0.800 mm)");
        Assert.InRange(meanR, rIn - 0.25, rIn + 0.25); // no shrinkage!
        Assert.True(rmsRadial < 0.15, $"Expected sawtooth radial RMS < 0.15 mm, got {rmsRadial:F3} mm");
    }

    private static double DistToRectBoundary(Vec3 p, double w, double h) =>
        Math.Min(Math.Min(Math.Abs(p.X), Math.Abs(p.X - w)), Math.Min(Math.Abs(p.Y), Math.Abs(p.Y - h)));

    [Fact]
    public void QuadTopologySanitizerRepairsCollapsedBoundaryQuadWithoutNotch()
    {
        // 3 x 2 quad strip along open bottom boundary y = 0, where the middle-bottom quad has
        // 2 adjacent repeated vertices [p1, b1, b2, p1] (open edge b1->b2 along boundary y = 0).
        // Dropping it would open a deep V-notch up to p1 (y = 10) AND create a bowtie at p1.
        // Welding b1 <-> b2 cleanly stitches the left and right bottom quads with zero notch!
        var verts = new Vec3[]
        {
            // Bottom boundary y = 0: 0..3
            new(0, 0, 0), new(9, 0, 0), new(11, 0, 0), new(20, 0, 0),
            // Middle row y = 10: 4..6 (only 3 vertices: p0=4, p1=5, p2=6)
            new(0, 10, 0), new(10, 10, 0), new(20, 10, 0),
            // Top row y = 20: 7..9
            new(0, 20, 0), new(10, 20, 0), new(20, 20, 0)
        };
        var quads = new int[][]
        {
            [0, 1, 5, 4], // bottom-left
            [1, 2, 5, 5], // collapsed degenerate boundary quad [b1, b2, p1, p1]!
            [2, 3, 6, 5], // bottom-right
            [4, 5, 8, 7], // top-left
            [5, 6, 9, 8]  // top-right
        };

        var clean = QuadTopologySanitizer.Sanitize(new QuadMesh(verts, quads));

        Assert.Equal(4, clean.Quads.Length);
        Assert.Equal(0, clean.NonManifoldEdgeCount);
        Assert.Equal(8, clean.OpenEdgeCount); // clean 2x2 rectangular perimeter: 2+2+2+2 = 8 (NO notch!)
        for (int qi = 0; qi < clean.Quads.Length; qi++)
            Assert.True(clean.QuadArea(qi) > 1.0);

        // Verify the bottom boundary runs straight along y = 0 without dipping inward to p1 (y = 10)
        var interiorCenter = clean.Vertices.First(v => Math.Abs(v.X - 10.0) < 1e-6 && Math.Abs(v.Y - 10.0) < 1e-6);
        int centerIdx = Array.IndexOf(clean.Vertices, interiorCenter);
        Assert.False(clean.IsBoundaryVertex[centerIdx], "Interior vertex p1 must remain interior (no boundary notch!)");
    }

    [Fact]
    public void QuadTopologySanitizerRepairsPinchedBoundaryVSlitDoubletAndPinchedDiamond()
    {
        // Case A: Pinched V-slit boundary doublet along bottom boundary y = 0:
        //         Two quads q0 = [v, bOut, x, u] and q1 = [v, u, y, bIn] pinch sharply inward to v = (10, 8)
        //         with bOut = (9.5, 0) and bIn = (10.5, 0) separated by only 1 mm (< 35 deg acute slit).
        //         Sanitizer welds bOut <-> bIn and merges q0 + q1 into a single clean quad [u, y, m, x]!
        var verts = new Vec3[]
        {
            new(0, 0, 0),     // 0: bL
            new(9.5, 0, 0),   // 1: bOut
            new(10.5, 0, 0),  // 2: bIn
            new(20, 0, 0),    // 3: bR
            new(10, 8, 0),    // 4: v (pinched boundary apex!)
            new(0, 12, 0),    // 5: x
            new(10, 16, 0),   // 6: u
            new(20, 12, 0),   // 7: y
            new(0, 24, 0),    // 8: tL
            new(10, 24, 0),   // 9: tM
            new(20, 24, 0),   // 10: tR
        };
        var quads = new int[][]
        {
            // Left and right flanking quads sharing (bOut, x) and (y, bIn)? Keep it super clean:
            // q0 = [v(4), bOut(1), x(5), u(6)]? Wait: check CCW!
            // v=(10,8), bOut=(9.5,0), x=(0,12), u=(10,16):
            // Cross(bOut-v, x-v) = Cross((-0.5,-8), (-10,4)) = -2 - 80 = -82 (CW -> reverse to CCW!)
            // CCW: q0 = [v(4), u(6), x(5), bOut(1)] -> wait: in q0, edge (v->u) is shared with q1!
            //      q1 = [v(4), bIn(2), y(7), u(6)] -> Cross((0.5,-8),(10,4)) = +2 + 80 = +82 (CCW!)
            // Flanking outer quads on left (0,1,5) and right (2,3,7) plus top row (5,6,9,8) & (6,7,10,9):
            [4, 6, 5, 1],   // q0: CCW, shared interior edge (4, 6) = (v, u), open boundary edge (1 -> 4)
            [4, 2, 7, 6],   // q1: CCW, shared interior edge (6, 4) = (u, v), open boundary edge (4 -> 2)
            [0, 1, 5, 8],   // left flank sharing (1, 5)
            [2, 3, 10, 7],  // right flank sharing (7, 2)
            [5, 6, 9, 8],   // top-left sharing (5, 6) & (5, 8)
            [6, 7, 10, 9]   // top-right sharing (6, 7) & (7, 10)
        };

        var clean = QuadTopologySanitizer.Sanitize(new QuadMesh(verts, quads));

        Assert.Equal(5, clean.Quads.Length); // 6 quads -> 5 clean quads (q0 + q1 merged into 1!)
        Assert.Equal(0, clean.NonManifoldEdgeCount);
        for (int qi = 0; qi < clean.Quads.Length; qi++)
            Assert.True(clean.QuadArea(qi) > 10.0, $"Quad {qi} area too small: {clean.QuadArea(qi)}");

        // Verify the acute V-slit apex (10, 8) was completely eliminated
        Assert.DoesNotContain(clean.Vertices, p => Math.Abs(p.X - 10.0) < 0.5 && Math.Abs(p.Y - 8.0) < 0.5);

        // Case B: Pinched 2-open-edge boundary diamond quad [a, b, c, d] where |b - d| is tiny
        var dVerts = new Vec3[]
        {
            new(0, 0, 0),     // 0
            new(9.5, 0, 0),   // 1: d
            new(10.5, 0, 0),  // 2: b
            new(20, 0, 0),    // 3
            new(10, -2, 0),   // 4: c (isolated 2-open-edge diamond tip)
            new(0, 12, 0),    // 5
            new(10, 12, 0),   // 6: a
            new(20, 12, 0),   // 7
        };
        var dQuads = new int[][]
        {
            [0, 1, 6, 5],  // left quad sharing (1, 6)
            [6, 1, 4, 2],  // pinched boundary diamond: (1,4) & (4,2) open, |1-2| = 1.0 mm << side 12 mm!
            [2, 3, 7, 6]   // right quad sharing (6, 2)
        };

        var cleanDiamond = QuadTopologySanitizer.Sanitize(new QuadMesh(dVerts, dQuads));
        Assert.Equal(2, cleanDiamond.Quads.Length);
        Assert.Equal(0, cleanDiamond.NonManifoldEdgeCount);
        Assert.Equal(6, cleanDiamond.OpenEdgeCount); // clean 2-quad rectangle perimeter (2+1+2+1 = 6, zero notch!)
        for (int qi = 0; qi < cleanDiamond.Quads.Length; qi++)
            Assert.True(cleanDiamond.QuadArea(qi) > 50.0);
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
