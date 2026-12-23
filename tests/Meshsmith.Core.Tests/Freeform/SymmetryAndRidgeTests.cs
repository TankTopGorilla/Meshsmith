using Meshsmith.Core.Freeform;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Xunit;
using Xunit.Abstractions;

namespace Meshsmith.Core.Tests.Freeform;

public sealed class SymmetryAndRidgeTests(ITestOutputHelper output)
{
    private static MeshData MakeSymmetricCurvedSheet(
        int nx = 32,
        int ny = 20,
        double width = 300.0,
        double height = 180.0,
        bool asymmetricCutout = false)
    {
        var verts = new List<Vec3>((nx + 1) * (ny + 1));
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            double u = (double)i / nx - 0.5;
            double v = (double)j / ny - 0.5;
            double x = u * width;
            double y = v * height;
            // Symmetric in X (cos), asymmetric in Y (sin) -> unique bilateral plane X = 0
            double z = 35.0 * Math.Cos(u * Math.PI * 0.8) + 12.0 * Math.Sin(v * Math.PI);
            verts.Add(new Vec3(x, y, z));
        }

        int cols = nx + 1;
        var idx = new List<int>(nx * ny * 6);
        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            if (asymmetricCutout)
            {
                double cx = ((i + 0.5) / nx - 0.5) * width;
                double cy = ((j + 0.5) / ny - 0.5) * height;
                // Cut a hole strictly on the +X side (centroid X ~ 75 mm > 15 mm band)
                if (cx > 45.0 && cx < 105.0 && cy > -30.0 && cy < 30.0)
                    continue;
            }

            int a = j * cols + i, b = a + 1, c = a + cols + 1, d = a + cols;
            idx.Add(a); idx.Add(b); idx.Add(c);
            idx.Add(a); idx.Add(c); idx.Add(d);
        }

        return CompactMesh(verts, idx);
    }

    private static MeshData TransformMesh(MeshData mesh, double yawDeg, Vec3 translation)
    {
        double rad = yawDeg * Math.PI / 180.0;
        double c = Math.Cos(rad), s = Math.Sin(rad);
        var verts = new Vec3[mesh.Vertices.Length];
        for (int i = 0; i < verts.Length; i++)
        {
            var p = mesh.Vertices[i];
            verts[i] = new Vec3(c * p.X - s * p.Y, s * p.X + c * p.Y, p.Z) + translation;
        }
        return new MeshData { Vertices = verts, Indices = (int[])mesh.Indices.Clone() };
    }

    private static MeshData CompactMesh(List<Vec3> verts, List<int> indices)
    {
        var remap = new int[verts.Count];
        Array.Fill(remap, -1);
        var outV = new List<Vec3>(verts.Count);
        var outI = new int[indices.Count];
        for (int i = 0; i < indices.Count; i++)
        {
            int oldV = indices[i];
            int newV = remap[oldV];
            if (newV < 0)
            {
                newV = outV.Count;
                remap[oldV] = newV;
                outV.Add(verts[oldV]);
            }
            outI[i] = newV;
        }
        return new MeshData { Vertices = outV.ToArray(), Indices = outI };
    }

    private static QuadMesh BuildRegularGrid(int nx, int ny, double dx = 10.0, double dy = 10.0)
    {
        var verts = new Vec3[(nx + 1) * (ny + 1)];
        int cols = nx + 1;
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
            verts[j * cols + i] = new Vec3((i - nx * 0.5) * dx, (j - ny * 0.5) * dy, 0.0);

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

    /// <summary>
    /// Inserts one interior diamond quad by splitting interior grid vertex (ix, iy) along the SW-NE diagonal,
    /// creating a (3, 5, 3, 5) singularity quad whose collapse restores the regular all-valence-4 grid.
    /// </summary>
    private static QuadMesh InsertVertexSplitQuad(QuadMesh grid, int nx, int ix, int iy, double splitHalfOffset = 2.0)
    {
        int cols = nx + 1;
        int center = iy * cols + ix;
        int west = iy * cols + (ix - 1);
        int east = iy * cols + (ix + 1);
        int south = (iy - 1) * cols + ix;
        int north = (iy + 1) * cols + ix;

        // Replace vertex `center` with two vertices: vSW (attached to W, S) and vNE (attached to E, N),
        // inserting diamond quad [vSW, east?, ...]:
        // Around center before split, the 4 incident quads are:
        //   SW = (ix-1, iy-1), SE = (ix, iy-1), NE = (ix, iy), NW = (ix-1, iy).
        // Splitting center into vSW and vNE along the SW-NE diagonal:
        //   SW keeps vSW (valence 3: W, S, vNW_corner? Wait: W, S -> connected to SE via S and NW via W!)
        //   NE gets vNE (connected to SE via E and NW via N)
        //   SE connects to BOTH vSW and vNE? Wait: SE shares edge (S, center) with SW and (center, E) with NE!
        //   So inserting quad [vSW, south, vNE, west]?? Let's check exact adjacency:
        //   - SW = [sw, south, vSW, west]
        //   - NW = [west, vSW, north, nw]? No, NW shares (west, center) with SW and (center, north) with NE!
        //   Keep SW using vSW, NE using vNE, NW using north & west, SE using south & east:
        //   In NW: replace center with vNW? Better: split center into vA (for SW & NW -> west stays valence 4? No,
        //   we want south & north -> valence 5, vA & vB -> valence 3!):
        //   - SW = [sw, south, vA, west]
        //   - NW = [west, vA, north, nw] -> shares (west, vA) with SW!
        //   - SE = [south, se, east, vB]
        //   - NE = [vB, east, ne, north] -> shares (vB, east) with SE!
        //   - New diamond quad Q = [vA, south, vB, north]!!
        //   VERIFY EVERY EDGE & VALENCE:
        //   - Q shares (vA, south) with SW (SW has south->vA, Q has vA->south: OPPOSITE!)
        //   - Q shares (south, vB) with SE (SE has vB->south? SE=[south,se,east,vB] has vB->south, Q has south->vB: OPPOSITE!)
        //   - Q shares (vB, north) with NE (NE=[vB,east,ne,north] has north->vB, Q has vB->north: OPPOSITE!)
        //   - Q shares (north, vA) with NW (NW=[west,vA,north,nw] has vA->north, Q has north->vA: OPPOSITE!)
        //   - Valences:
        //     * vA: in SW, NW, Q -> VALENCE 3!
        //     * vB: in SE, NE, Q -> VALENCE 3!
        //     * south: gained Q -> VALENCE 5!
        //     * north: gained Q -> VALENCE 5!
        //     * west: in SW, NW + 2 left -> VALENCE 4!
        //     * east: in SE, NE + 2 right -> VALENCE 4!
        var verts = new List<Vec3>(grid.Vertices);
        var pC = verts[center];
        verts[center] = pC + new Vec3(-splitHalfOffset, 0.0, 0.0); // vA
        int vB = verts.Count;
        verts.Add(pC + new Vec3(+splitHalfOffset, 0.0, 0.0));

        var quads = new List<int[]>(grid.Quads.Length + 1);
        for (int qi = 0; qi < grid.Quads.Length; qi++)
        {
            var q = (int[])grid.Quads[qi].Clone();
            bool hasEast = Array.IndexOf(q, east) >= 0;
            if (hasEast)
            {
                for (int c = 0; c < 4; c++)
                    if (q[c] == center) q[c] = vB;
            }
            quads.Add(q);
        }

        // Insert diamond quad [vA, south, vB, north] (CCW in +Z: vA is left, south is down, vB is right, north is up!)
        quads.Add([center, south, vB, north]);
        return new QuadMesh(verts.ToArray(), quads.ToArray());
    }

    private static double ComputeQuadScore(QuadMesh qm, int qi)
    {
        var q = qm.Quads[qi];
        var v = qm.Vertices;
        var n = qm.QuadNormal(qi);
        double minCorner = 1.0;
        for (int i = 0; i < 4; i++)
        {
            var e1 = v[q[(i + 1) & 3]] - v[q[i]];
            var e2 = v[q[(i + 3) & 3]] - v[q[i]];
            double l1 = e1.Length, l2 = e2.Length;
            if (l1 < 1e-9 || l2 < 1e-9) return -1.0;
            double s = Vec3.Dot(Vec3.Cross(e1 / l1, e2 / l2), n);
            if (s < minCorner) minCorner = s;
        }
        var n1 = Vec3.Cross(v[q[1]] - v[q[0]], v[q[2]] - v[q[0]]);
        var n2 = Vec3.Cross(v[q[2]] - v[q[0]], v[q[3]] - v[q[0]]);
        if (n1.Length < 1e-9 || n2.Length < 1e-9) return -1.0;
        return Math.Min(minCorner, Vec3.Dot(n1.Normalized(), n2.Normalized()));
    }

    private static string? FindS13ScanPath()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null)
        {
            if (File.Exists(Path.Combine(dir.FullName, "Meshsmith.slnx")))
            {
                string direct = Path.Combine(dir.FullName, "benchmarks", "scans", "S13_Custom_Bumper.stl");
                if (File.Exists(direct))
                    return direct;

                // If running inside a git worktree, check the main repository root via .git file
                string dotGit = Path.Combine(dir.FullName, ".git");
                if (File.Exists(dotGit))
                {
                    string line = File.ReadAllText(dotGit).Trim();
                    const string prefix = "gitdir:";
                    if (line.StartsWith(prefix, StringComparison.OrdinalIgnoreCase))
                    {
                        string gitDir = line[prefix.Length..].Trim();
                        if (!Path.IsPathRooted(gitDir))
                            gitDir = Path.GetFullPath(Path.Combine(dir.FullName, gitDir));
                        string commonDirFile = Path.Combine(gitDir, "commondir");
                        if (File.Exists(commonDirFile))
                        {
                            string commonRel = File.ReadAllText(commonDirFile).Trim();
                            string commonGit = Path.GetFullPath(Path.Combine(gitDir, commonRel));
                            var mainRoot = Directory.GetParent(commonGit)?.FullName;
                            if (mainRoot is not null)
                            {
                                string mainScan = Path.Combine(mainRoot, "benchmarks", "scans", "S13_Custom_Bumper.stl");
                                if (File.Exists(mainScan))
                                    return mainScan;
                            }
                        }
                    }
                }
                break;
            }
            dir = dir.Parent;
        }
        return null;
    }

    [Fact]
    public void TryDetectPlane_FindsXZeroOnSymmetricCurvedSheet_AndRejectsAsymmetricCutout()
    {
        var symmetric = MakeSymmetricCurvedSheet(asymmetricCutout: false);
        var symIndex = new SpatialSurfaceIndex(symmetric, maxDimCells: 64);

        var plane = SymmetryDetector.TryDetectPlane(symmetric, symIndex);
        Assert.NotNull(plane);
        Assert.True(Math.Abs(plane!.Normal.X) > 0.999, $"Expected X-aligned normal, got {plane.Normal}");
        Assert.True(Math.Abs(plane.Offset) < 0.5, $"Expected X ~ 0 offset, got {plane.Offset:F4}");
        Assert.True(plane.MedianErrorMm < 0.5, $"Expected near-zero median error, got {plane.MedianErrorMm:F4} mm");
        Assert.True(plane.P95ErrorMm < 1.0, $"Expected low P95 error, got {plane.P95ErrorMm:F4} mm");

        // Same curved sheet with an asymmetric cutout on +X must be rejected by open-loop topological gate
        var asymmetric = MakeSymmetricCurvedSheet(asymmetricCutout: true);
        var asymIndex = new SpatialSurfaceIndex(asymmetric, maxDimCells: 64);

        var rejected = SymmetryDetector.TryDetectPlane(asymmetric, asymIndex);
        Assert.Null(rejected);
    }

    [Fact]
    public void TryDetectPlane_FindsRotatedAndTranslatedSymmetryPlaneViaPcaAndIcp()
    {
        var baseSheet = MakeSymmetricCurvedSheet();
        double yawDeg = 33.0;
        var shift = new Vec3(45.0, -20.0, 12.0);
        var transformed = TransformMesh(baseSheet, yawDeg, shift);
        var index = new SpatialSurfaceIndex(transformed, maxDimCells: 64);

        var plane = SymmetryDetector.TryDetectPlane(transformed, index);
        Assert.NotNull(plane);

        double rad = yawDeg * Math.PI / 180.0;
        var expectedNormal = new Vec3(Math.Cos(rad), Math.Sin(rad), 0.0);
        double expectedOffset = Vec3.Dot(expectedNormal, shift);

        double dot = Vec3.Dot(plane!.Normal, expectedNormal);
        Assert.True(Math.Abs(dot) > 0.999, $"Expected normal ~ {expectedNormal}, got {plane.Normal}");
        double signedOffset = dot >= 0 ? plane.Offset : -plane.Offset;
        Assert.True(Math.Abs(signedOffset - expectedOffset) < 0.75,
            $"Expected offset ~ {expectedOffset:F3}, got {signedOffset:F3}");
    }

    [Fact]
    public void TryRemeshSymmetrically_ProducesExactMirroredManifoldCage()
    {
        var sheet = MakeSymmetricCurvedSheet();
        var index = new SpatialSurfaceIndex(sheet, maxDimCells: 64);
        var plane = SymmetryDetector.TryDetectPlane(sheet, index);
        Assert.NotNull(plane);

        var remesher = new InstantMeshesRemesher();
        var opts = new QuadRemeshOptions(TargetQuadCount: 240, CreaseAngleDeg: 30.0, AlignToBoundaries: true, Deterministic: true);
        Assert.Equal(6, opts.SmoothIterations);

        var sym = SymmetryDetector.TryRemeshSymmetrically(sheet, plane!, remesher, opts);
        Assert.NotNull(sym);
        Assert.Equal(0, sym!.Cage.NonManifoldEdgeCount);
        Assert.True(sym.Cage.Quads.Length >= 60);
        Assert.Equal(0, sym.Cage.Quads.Length % 2);

        int leftQuads = 0, rightQuads = 0;
        for (int qi = 0; qi < sym.Cage.Quads.Length; qi++)
        {
            double sd = Vec3.Dot(sym.Plane.Normal, sym.Cage.QuadCentroid(qi)) - sym.Plane.Offset;
            if (sd > 0) rightQuads++;
            else if (sd < 0) leftQuads++;

            int mqi = sym.MirrorQuadOf[qi];
            Assert.NotEqual(qi, mqi);
            Assert.Equal(qi, sym.MirrorQuadOf[mqi]);
        }
        Assert.Equal(leftQuads, rightQuads);
        Assert.Equal(sym.Cage.Quads.Length, leftQuads + rightQuads);

        int centerlineVerts = 0;
        for (int v = 0; v < sym.Cage.Vertices.Length; v++)
        {
            int mv = sym.MirrorVertexOf[v];
            Assert.Equal(v, sym.MirrorVertexOf[mv]);
            double sd = Vec3.Dot(sym.Plane.Normal, sym.Cage.Vertices[v]) - sym.Plane.Offset;
            if (mv == v)
            {
                centerlineVerts++;
                Assert.True(Math.Abs(sd) < 1e-6, $"Centerline vertex {v} drifted {sd:E3} mm off plane");
            }
            else
            {
                var expectedMirror = sym.Cage.Vertices[v] - sym.Plane.Normal * (2.0 * sd);
                Assert.True((sym.Cage.Vertices[mv] - expectedMirror).Length < 1e-6);
            }
        }
        Assert.True(centerlineVerts >= 2);
    }

    [Fact]
    public void FeatureCreaseDetector_ExtractsHysteresisRidgeAndPrunesIsolatedInteriorDart()
    {
        // Build a 160x100 mm folded sheet with a styling ridge along X=0 that tapers from 50 deg to 28 deg
        int nx = 16, ny = 20;
        double width = 160.0, height = 100.0;
        var verts = new List<Vec3>();
        for (int j = 0; j <= ny; j++)
        {
            double v = (double)j / ny;
            double y = v * height;
            // Ridge slope angle transitions smoothly from 26 deg half-angle (52 deg dihedral) to 14 deg half-angle (28 deg dihedral)
            double halfAngleRad = (26.0 - 12.0 * v) * Math.PI / 180.0;
            double slope = Math.Tan(halfAngleRad);
            for (int i = 0; i <= nx; i++)
            {
                double x = ((double)i / nx - 0.5) * width;
                double z = -slope * Math.Abs(x);
                verts.Add(new Vec3(x, y, z));
            }
        }

        int cols = nx + 1;
        var triIdx = new List<int>();
        var quadList = new List<int[]>();
        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            int a = j * cols + i, b = a + 1, c = a + cols + 1, d = a + cols;
            triIdx.Add(a); triIdx.Add(b); triIdx.Add(c);
            triIdx.Add(a); triIdx.Add(c); triIdx.Add(d);
            quadList.Add([a, b, c, d]);
        }

        var triMesh = new MeshData { Vertices = verts.ToArray(), Indices = triIdx.ToArray() };
        var ridges = FeatureCreaseDetector.ExtractFromTriangleMesh(triMesh, highAngleDeg: 36.0, lowAngleDeg: 22.0, minChainLengthMm: 15.0);

        Assert.Equal(ny, ridges.SegmentCount);
        Assert.True(ridges.TryProjectToRidge(new Vec3(0.5, 50.0, 0.0), maxRadius: 5.0, out var rp, out var rdir));
        Assert.True(Math.Abs(rp.X) < 1e-6);
        Assert.True(Math.Abs(Vec3.Dot(rdir, new Vec3(0, 1, 0))) > 0.99);
        Assert.False(ridges.TryProjectToRidge(new Vec3(50.0, 50.0, 0.0), maxRadius: 5.0, out _, out _));

        // Add a single isolated sharp interior dart on a flat regular grid and verify it is pruned
        var flatGrid = BuildRegularGrid(6, 6, 10.0, 10.0);
        // Lift two adjacent interior vertices by +8 mm to create a sharp isolated 1-edge roof ridge?
        // Actually lifting 1 vertex creates 4 creased edges; to create a strictly 1-edge isolated dart,
        // crease only one interior edge by tilting two opposite corners symmetrically:
        var dartVerts = (Vec3[])flatGrid.Vertices.Clone();
        // On a 6x6 grid (7 cols), edge between (3,3) and (3,4) separates quad (2,3) and quad (3,3).
        // Tilt quad (2,3)'s left vertices (2,3),(2,4) down? That also creases (2,3)-(2,2).
        // Cleaner: pass quadHighDeg=38 on the folded sheet quad mesh and verify ALL ny ridge edges are detected
        // via hysteresis (including the 28-deg tail that single-threshold 38 deg misses!), AND verify dart pruning
        // directly on a controlled quad mesh with a single isolated >38 deg interior edge!
        var foldedQuad = new QuadMesh(verts.ToArray(), quadList.ToArray());
        var creases = FeatureCreaseDetector.DetectQuadCreases(foldedQuad, ridges, quadHighDeg: 38.0, quadLowDeg: 25.0);
        Assert.Equal(ny, creases.Count);

        // Controlled 1-edge isolated interior dart: 4x3 grid (5x4 vertices), lift only vertex (2,1) and (2,2) slightly?
        // Better: take a 3x3 grid of 9 quads; bend ONLY the center-left quad [4,5,9,8] down across edge (5,9) by bending
        // the 4 quads around it smoothly (20 deg each) while making the single shared center edge (5,9) 42 deg!
        var dartMesh = BuildIsolatedSingleEdgeDartMesh();
        var singleThresh = dartMesh.DetectCreaseEdges(38.0);
        Assert.Single(singleThresh); // Confirm exactly 1 interior edge exceeds 38 deg

        var prunedCreases = FeatureCreaseDetector.DetectQuadCreases(dartMesh, triRidges: null, quadHighDeg: 38.0, quadLowDeg: 25.0);
        Assert.Empty(prunedCreases); // Isolated 1-edge interior dart must be pruned cleanly
    }

    private static QuadMesh BuildIsolatedSingleEdgeDartMesh()
    {
        // 4x3 quad grid (5x4 vertices: cols=5, rows=4).
        // Interior vertices: (1,1),(2,1),(3,1) and (1,2),(2,2),(3,2).
        // Raise interior edge (2,1)-(2,2) to z=+5.0 while sloping (1,1),(1,2),(3,1),(3,2) to z=+2.8,
        // and outer ring to z=0.0.
        // At x=2: left slope from x=1 (z=2.8) to x=2 (z=5.0) is dz/dx = +2.2/10 = +0.22 (12.4 deg);
        // let's make it steeper at x=2 only!
        // Put x=2 at z=6.0, x=1 and x=3 at z=2.0 (slope 4/10 -> 21.8 deg -> dihedral at x=2 is 43.6 deg > 38 deg!),
        // and outer border x=0, x=4 at z=0.0 (slope 2/10 -> 11.3 deg -> dihedral at x=1 and x=3 is 21.8-11.3 = 10.5 deg < 25 deg!),
        // and y=0, y=3 borders at z=0.0 with wide y spacing (dy=30mm on outer rows, dy=10mm on middle row) so
        // the y-direction dihedrals at (2,1) and (2,2) are < 15 deg!
        double[] xs = [-20, -10, 0, 10, 20];
        double[] ys = [-35, -5, 5, 35];
        double[,] zs =
        {
            { 0.0, 0.0, 0.0, 0.0, 0.0 },
            { 0.0, 2.0, 6.0, 2.0, 0.0 },
            { 0.0, 2.0, 6.0, 2.0, 0.0 },
            { 0.0, 0.0, 0.0, 0.0, 0.0 }
        };

        var verts = new Vec3[5 * 4];
        for (int j = 0; j < 4; j++)
        for (int i = 0; i < 5; i++)
            verts[j * 5 + i] = new Vec3(xs[i], ys[j], zs[j, i]);

        var quads = new int[4 * 3][];
        int qi = 0;
        for (int j = 0; j < 3; j++)
        for (int i = 0; i < 4; i++)
        {
            int a = j * 5 + i;
            quads[qi++] = [a, a + 1, a + 6, a + 5];
        }
        return new QuadMesh(verts, quads);
    }

    [Fact]
    public void QuadSingularitySimplifier_Reduces35PairsViaDiagonalCollapseAndEdgeRotation()
    {
        // Case 1: Quad diagonal collapse on a (3,5,3,5) vertex-split diamond inside an 8x8 regular grid
        var grid = BuildRegularGrid(8, 8, 10.0, 10.0);
        var withDiamond = InsertVertexSplitQuad(grid, nx: 8, ix: 4, iy: 4, splitHalfOffset: 2.0);
        Assert.Equal(4, withDiamond.ExtraordinaryVertexCount);
        Assert.Equal(0, withDiamond.NonManifoldEdgeCount);

        var simplified = QuadSingularitySimplifier.Simplify(withDiamond);
        Assert.Equal(0, simplified.NonManifoldEdgeCount);
        Assert.Equal(0, simplified.ExtraordinaryVertexCount);
        Assert.Equal(grid.Quads.Length, simplified.Quads.Length);
        for (int qi = 0; qi < simplified.Quads.Length; qi++)
        {
            Assert.True(simplified.QuadNormal(qi).Z > 0.99, $"Quad {qi} inverted after diagonal collapse");
            Assert.True(ComputeQuadScore(simplified, qi) >= 0.28);
        }

        // Case 2: Locked edge protects the singularity quad from collapse
        var locked = new HashSet<(int, int)> { QuadMesh.EdgeKey(withDiamond.Quads[^1][0], withDiamond.Quads[^1][1]) };
        var lockedResult = QuadSingularitySimplifier.Simplify(withDiamond, lockedEdges: locked);
        Assert.Equal(4, lockedResult.ExtraordinaryVertexCount);

        // Case 3: 2-quad edge rotation on (5,5,3,3) created by rotating one interior edge of a 6x6 regular grid
        var grid6 = BuildRegularGrid(6, 6, 10.0, 10.0);
        // Find two adjacent interior quads sharing vertical edge (3,2)-(3,3): quad(2,2) and quad(3,2)
        int cols = 7;
        int a = 2 * cols + 3, b = 3 * cols + 3; // (3,2) -> (3,3)
        int qL = 2 * 6 + 2; // [ (2,2), (3,2), (3,3), (2,3) ] = [d, a, b, c]
        int qR = 2 * 6 + 3; // [ (3,2), (4,2), (4,3), (3,3) ] = [a, e, f, b]
        var rotQuads = new int[grid6.Quads.Length][];
        for (int i = 0; i < grid6.Quads.Length; i++) rotQuads[i] = (int[])grid6.Quads[i].Clone();
        int d = 2 * cols + 2, c = 3 * cols + 2, e = 2 * cols + 4, f = 3 * cols + 4;
        // Rotate (a,b) -> (c,e): new quads [d, a, e, c] and [e, f, b, c]
        rotQuads[qL] = [d, a, e, c];
        rotQuads[qR] = [e, f, b, c];
        var rotated = new QuadMesh(grid6.Vertices, rotQuads);
        Assert.Equal(4, rotated.ExtraordinaryVertexCount);
        Assert.Equal(0, rotated.NonManifoldEdgeCount);

        var restored = QuadSingularitySimplifier.Simplify(rotated);
        Assert.Equal(0, restored.NonManifoldEdgeCount);
        Assert.Equal(0, restored.ExtraordinaryVertexCount);
        Assert.Equal(grid6.Quads.Length, restored.Quads.Length);
        for (int qi = 0; qi < restored.Quads.Length; qi++)
            Assert.True(restored.QuadNormal(qi).Z > 0.99);
    }

    [Fact]
    public void QuadSingularitySimplifier_PreservesMirrorSymmetryWhenMirrorMapSupplied()
    {
        // Build a 10x6 symmetric grid around X=0 with mirrored (3,5,3,5) diamonds at ix=2 (X=-30) and ix=8 (X=+30)
        int nx = 10, ny = 6;
        var baseGrid = BuildRegularGrid(nx, ny, 10.0, 10.0);
        // Insert diamond at ix=2, iy=3 and mirrored diamond at ix=8, iy=3
        var step1 = InsertVertexSplitQuad(baseGrid, nx, ix: 2, iy: 3, splitHalfOffset: 2.0);
        // Notice: InsertVertexSplitQuad appended 1 vertex at the end, keeping grid indices 0..(nx+1)*(ny+1)-1 intact!
        var withBoth = InsertVertexSplitQuad(step1, nx, ix: 8, iy: 3, splitHalfOffset: 2.0);
        Assert.Equal(8, withBoth.ExtraordinaryVertexCount);

        // Build exact MirrorVertexOf across X = 0 by matching reflected vertex positions
        var mirrorV = new int[withBoth.Vertices.Length];
        for (int v = 0; v < withBoth.Vertices.Length; v++)
        {
            var p = withBoth.Vertices[v];
            var target = new Vec3(-p.X, p.Y, p.Z);
            int match = -1;
            for (int u = 0; u < withBoth.Vertices.Length; u++)
            {
                if ((withBoth.Vertices[u] - target).Length < 1e-6) { match = u; break; }
            }
            Assert.True(match >= 0, $"Missing mirror vertex for {v} at {p}");
            mirrorV[v] = match;
        }

        var simplified = QuadSingularitySimplifier.Simplify(withBoth, mirrorVertexOf: mirrorV);
        Assert.Equal(0, simplified.NonManifoldEdgeCount);
        Assert.Equal(0, simplified.ExtraordinaryVertexCount);

        int leftQ = 0, rightQ = 0;
        for (int qi = 0; qi < simplified.Quads.Length; qi++)
        {
            double cx = simplified.QuadCentroid(qi).X;
            if (cx < 0) leftQ++;
            else if (cx > 0) rightQ++;
        }
        Assert.Equal(leftQ, rightQ);
        Assert.Equal(nx * ny, simplified.Quads.Length);

        // Also test mirror-paired 2-quad edge rotation across X=0
        int cols = nx + 1;
        var rotQuads = new int[baseGrid.Quads.Length][];
        for (int i = 0; i < baseGrid.Quads.Length; i++) rotQuads[i] = (int[])baseGrid.Quads[i].Clone();
        // Left side: rotate vertical edge at ix=2 between iy=2..3
        {
            int a = 2 * cols + 2, b = 3 * cols + 2;
            int d = 2 * cols + 1, c = 3 * cols + 1, e = 2 * cols + 3, f = 3 * cols + 3;
            rotQuads[2 * nx + 1] = [d, a, e, c];
            rotQuads[2 * nx + 2] = [e, f, b, c];
        }
        // Right side (exact chiral mirror across X=0 of left quads [d,a,e,c] and [e,f,b,c])
        {
            int a = 2 * cols + 8, b = 3 * cols + 8;
            int e = 2 * cols + 7, f = 3 * cols + 7, d = 2 * cols + 9, c = 3 * cols + 9;
            rotQuads[2 * nx + 8] = [c, e, a, d];
            rotQuads[2 * nx + 7] = [c, b, f, e];
        }
        var symRotated = new QuadMesh(baseGrid.Vertices, rotQuads);
        Assert.Equal(8, symRotated.ExtraordinaryVertexCount);
        Assert.Equal(0, symRotated.NonManifoldEdgeCount);

        var rotMirrorV = new int[symRotated.Vertices.Length];
        for (int v = 0; v < symRotated.Vertices.Length; v++)
        {
            var p = symRotated.Vertices[v];
            var target = new Vec3(-p.X, p.Y, p.Z);
            for (int u = 0; u < symRotated.Vertices.Length; u++)
                if ((symRotated.Vertices[u] - target).Length < 1e-6) { rotMirrorV[v] = u; break; }
        }

        var symRestored = QuadSingularitySimplifier.Simplify(symRotated, mirrorVertexOf: rotMirrorV);
        Assert.Equal(0, symRestored.NonManifoldEdgeCount);
        Assert.Equal(0, symRestored.ExtraordinaryVertexCount);
        Assert.Equal(nx * ny, symRestored.Quads.Length);
    }

    [Fact]
    public void SymmetryModeEnumAndSmoothIterationsDefaultsMatchContract()
    {
        Assert.Equal(0, (int)SymmetryMode.None);
        Assert.Equal(1, (int)SymmetryMode.AutoTopology);
        Assert.Equal(2, (int)SymmetryMode.StrictSymmetric);

        var defaults = new QuadRemeshOptions();
        Assert.Equal(6, defaults.SmoothIterations);

        // Verify InstantMeshesRemesher honors custom SmoothIterations cleanly
        var sheet = MakeSymmetricCurvedSheet(nx: 16, ny: 10, width: 160.0, height: 100.0);
        var remesher = new InstantMeshesRemesher();
        var qm = remesher.Remesh(sheet, new QuadRemeshOptions(TargetQuadCount: 120, SmoothIterations: 4));
        Assert.True(qm.Quads.Length >= 32);
        Assert.Equal(0, qm.NonManifoldEdgeCount);
    }

    [Fact]
    public void S13CustomBumper_IfPresent_DetectsSymmetryRemeshesSymmetricallyAndExtractsRidges()
    {
        string? s13Path = FindS13ScanPath();
        if (s13Path is null)
            return;

        var raw = MeshWelder.Weld(StlReader.Read(s13Path), 1e-4);
        var (cleaned, _) = ScanCleaner.Clean(raw, new ScanCleanOptions(DenoiseIterations: 1, AutoAlign: false));
        var thinWall = ThinWallDetector.TryDecompose(cleaned);
        var skin = thinWall is not null ? thinWall.OuterSkin : cleaned;
        var skinIndex = new SpatialSurfaceIndex(skin, maxDimCells: 64);

        var plane = SymmetryDetector.TryDetectPlane(skin, skinIndex);
        Assert.NotNull(plane);
        output.WriteLine($"S13 plane={plane}");
        Assert.True(Math.Abs(plane!.Normal.X) > 0.995, $"Expected S13 symmetry plane ~ X-normal, got {plane.Normal}");
        Assert.True(Math.Abs(plane.Offset) < 15.0, $"Expected S13 symmetry plane near X ~ 0, got offset={plane.Offset:F3}");

        var remesher = new InstantMeshesRemesher();
        var opts = new QuadRemeshOptions(TargetQuadCount: 2400, CreaseAngleDeg: 40.0, AlignToBoundaries: true, Intrinsic: true, Deterministic: true, SmoothIterations: 6);
        var sym = SymmetryDetector.TryRemeshSymmetrically(skin, plane, remesher, opts);
        Assert.NotNull(sym);
        Assert.Equal(0, sym!.Cage.NonManifoldEdgeCount);

        int leftQuads = 0, rightQuads = 0;
        for (int qi = 0; qi < sym.Cage.Quads.Length; qi++)
        {
            double sd = Vec3.Dot(sym.Plane.Normal, sym.Cage.QuadCentroid(qi)) - sym.Plane.Offset;
            if (sd > 0) rightQuads++;
            else if (sd < 0) leftQuads++;
            int mqi = sym.MirrorQuadOf[qi];
            Assert.NotEqual(qi, mqi);
            Assert.Equal(qi, sym.MirrorQuadOf[mqi]);
        }
        Assert.Equal(leftQuads, rightQuads);
        Assert.Equal(sym.Cage.Quads.Length, leftQuads + rightQuads);

        // Hysteresis ridge + quad crease extraction on S13 outer skin must detect > 180 styling crease edges (vs ~16-25 at 85 deg)
        var triRidges = FeatureCreaseDetector.ExtractFromTriangleMesh(skin);
        var creases = FeatureCreaseDetector.DetectQuadCreases(sym.Cage, triRidges);
        var legacyHard = sym.Cage.DetectCreaseEdges(85.0);
        output.WriteLine($"S13 quads={sym.Cage.Quads.Length} (L={leftQuads}/R={rightQuads}), triRidges={triRidges.SegmentCount}, creases={creases.Count}, legacy85={legacyHard.Count}");

        Assert.True(triRidges.SegmentCount > 200, $"Expected rich triangle ridge graph on S13, got {triRidges.SegmentCount} segments");
        Assert.True(creases.Count > 180,
            $"Expected > 180 styling crease edges on S13 outer skin (vs {legacyHard.Count} at 85 deg), got {creases.Count}");
    }
}
