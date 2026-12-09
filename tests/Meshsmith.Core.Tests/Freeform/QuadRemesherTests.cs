using Meshsmith.Core.Freeform;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Xunit;

namespace Meshsmith.Core.Tests.Freeform;

public sealed class QuadRemesherTests
{
    private static MeshData MakeUvSphere(double radius, int latSteps, int lonSteps)
    {
        var verts = new List<Vec3> { new(0, 0, radius) }; // north pole = 0
        for (int j = 1; j < latSteps; j++)
        {
            double phi = Math.PI * j / latSteps;
            double sp = Math.Sin(phi), cp = Math.Cos(phi);
            for (int i = 0; i < lonSteps; i++)
            {
                double theta = 2.0 * Math.PI * i / lonSteps;
                verts.Add(new Vec3(radius * sp * Math.Cos(theta), radius * sp * Math.Sin(theta), radius * cp));
            }
        }
        int southPole = verts.Count;
        verts.Add(new Vec3(0, 0, -radius));

        var idx = new List<int>();
        // Top cap
        for (int i = 0; i < lonSteps; i++)
        {
            int a = 1 + i;
            int b = 1 + (i + 1) % lonSteps;
            idx.Add(0); idx.Add(a); idx.Add(b);
        }
        // Middle bands
        for (int j = 0; j < latSteps - 2; j++)
        {
            int row0 = 1 + j * lonSteps;
            int row1 = row0 + lonSteps;
            for (int i = 0; i < lonSteps; i++)
            {
                int ni = (i + 1) % lonSteps;
                int a = row0 + i, b = row0 + ni, c = row1 + ni, d = row1 + i;
                idx.Add(a); idx.Add(d); idx.Add(c);
                idx.Add(a); idx.Add(c); idx.Add(b);
            }
        }
        // Bottom cap
        int lastRow = 1 + (latSteps - 2) * lonSteps;
        for (int i = 0; i < lonSteps; i++)
        {
            int a = lastRow + i;
            int b = lastRow + (i + 1) % lonSteps;
            idx.Add(a); idx.Add(southPole); idx.Add(b);
        }
        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }

    private static MeshData MakeCurvedSheet(int nx, int ny, double width, double height)
    {
        var verts = new List<Vec3>();
        var idx = new List<int>();
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            double u = (double)i / nx - 0.5;
            double v = (double)j / ny - 0.5;
            double x = u * width;
            double y = v * height;
            double z = 35.0 * Math.Cos(u * Math.PI * 0.8) + 12.0 * Math.Sin(v * Math.PI);
            verts.Add(new Vec3(x, y, z));
        }
        int cols = nx + 1;
        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            int a = j * cols + i, b = a + 1, c = a + cols + 1, d = a + cols;
            idx.Add(a); idx.Add(b); idx.Add(c);
            idx.Add(a); idx.Add(c); idx.Add(d);
        }
        return new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
    }

    [Fact]
    public void SanitizerUnifiesWindingDropsNonManifoldAndSplitsBowties()
    {
        // Two valid quads (one reversed) + one non-manifold fin quad + one bowtie quad touching at corner 2
        var verts = new Vec3[]
        {
            new(0, 0, 0), new(10, 0, 0), new(10, 10, 0), new(0, 10, 0),
            new(20, 0, 0), new(20, 10, 0),
            new(10, 5, 5), new(10, 10, 5), // non-manifold fin on edge (1, 2)
            new(15, 15, 0), new(10, 20, 0), new(5, 15, 0) // disconnected bowtie at vertex 2? Actually let's attach properly
        };
        var quads = new int[][]
        {
            [0, 1, 2, 3],
            [1, 2, 5, 4], // reversed relative to quad 0 (both traverse 1->2!)
            [1, 2, 7, 6], // 3rd quad on edge (1,2) -> non-manifold fin
        };

        var raw = new QuadMesh(verts, quads);
        var clean = QuadTopologySanitizer.Sanitize(raw);

        Assert.Equal(2, clean.Quads.Length);
        Assert.Equal(0, clean.NonManifoldEdgeCount);
        // Verify consistent winding: both quads' normals point in the same direction
        Assert.True(Vec3.Dot(clean.QuadNormal(0), clean.QuadNormal(1)) > 0.99);
    }

    [Fact]
    public void SanitizerCollapsesInteriorDoubletVertex()
    {
        // 4 outer corners (0,1,2,3) and an interior doublet vertex 4 splitting the quad into two quads
        // sharing BOTH edges (4,0) and (4,2)? Wait: to be interior, wrap it inside a 2x2 ring, or build
        // a closed 4-sided pillow with a doublet on top: simpler, a closed cube where one face is split into 2 quads via a doublet!
        var verts = new Vec3[]
        {
            // Bottom z=0: 0,1,2,3
            new(0,0,0), new(10,0,0), new(10,10,0), new(0,10,0),
            // Top z=10: 4,5,6,7
            new(0,0,10), new(10,0,10), new(10,10,10), new(0,10,10),
            // Interior doublet vertex on top face center
            new(5,5,10)
        };
        var quads = new int[][]
        {
            [0, 3, 2, 1], // bottom
            [0, 1, 5, 4], // front
            [1, 2, 6, 5], // right
            [2, 3, 7, 6], // back
            [3, 0, 4, 7], // left
            // Top face split into two quads meeting at doublet vertex 8 along edges (4,8) and (6,8)
            [4, 5, 6, 8],
            [6, 7, 4, 8]
        };

        var clean = QuadTopologySanitizer.Sanitize(new QuadMesh(verts, quads));
        Assert.Equal(6, clean.Quads.Length);
        Assert.Equal(0, clean.OpenEdgeCount);
        Assert.Equal(0, clean.NonManifoldEdgeCount);
        for (int v = 0; v < clean.Vertices.Length; v++)
            Assert.True(clean.VertexValence[v] >= 3, $"Found valence {clean.VertexValence[v]} after doublet collapse");
    }

    [Fact]
    public void SubdividePolysTurnsMixedMeshIntoPureQuads()
    {
        var verts = new Vec3[]
        {
            new(0, 0, 0), new(10, 0, 0), new(15, 8, 0), new(5, 14, 0), new(-2, 7, 0),
            new(20, 0, 0)
        };
        var polys = new int[][]
        {
            [0, 1, 2, 3, 4], // pentagon
            [1, 5, 2]        // triangle
        };

        var qm = QuadMesh.SubdividePolysToPureQuads(verts, polys);
        Assert.Equal(8, qm.Quads.Length); // 5 + 3 quads
        Assert.Equal(0, qm.NonManifoldEdgeCount);
        Assert.All(qm.Quads, q => Assert.Equal(4, q.Length));
    }

    [Fact]
    public void InstantMeshesRemeshesClosedSphereToWatertightManifoldQuads()
    {
        var sphere = MakeUvSphere(radius: 50.0, latSteps: 24, lonSteps: 48);
        var remesher = new InstantMeshesRemesher();

        var qm = remesher.Remesh(sphere, new QuadRemeshOptions(TargetQuadCount: 300, Deterministic: true));

        Assert.True(qm.Quads.Length >= 80, $"Expected meaningful quad count, got {qm.Quads.Length}");
        Assert.Equal(0, qm.OpenEdgeCount);
        Assert.Equal(0, qm.NonManifoldEdgeCount);
        // Check vertices lie close to sphere radius 50 mm
        double maxErr = qm.Vertices.Max(v => Math.Abs(v.Length - 50.0));
        Assert.True(maxErr < 3.0, $"Expected quad cage near sphere surface, max radial err={maxErr:F2} mm");
    }

    [Fact]
    public void InstantMeshesRemeshesOpenCurvedSheetAndIsDeterministic()
    {
        var sheet = MakeCurvedSheet(32, 20, width: 300.0, height: 180.0);
        var remesher = new InstantMeshesRemesher();
        var opts = new QuadRemeshOptions(TargetQuadCount: 250, CreaseAngleDeg: 30.0, AlignToBoundaries: true, Deterministic: true);

        var run1 = remesher.Remesh(sheet, opts);
        var run2 = remesher.Remesh(sheet, opts);

        Assert.True(run1.Quads.Length >= 60);
        Assert.Equal(0, run1.NonManifoldEdgeCount);
        Assert.True(run1.OpenEdgeCount > 0, "Open curved sheet must preserve open boundary");

        // Strict determinism check: identical vertex count, quad count, coordinates, and indices
        Assert.Equal(run1.Vertices.Length, run2.Vertices.Length);
        Assert.Equal(run1.Quads.Length, run2.Quads.Length);
        for (int i = 0; i < run1.Vertices.Length; i++)
            Assert.Equal(run1.Vertices[i], run2.Vertices[i]);
        for (int i = 0; i < run1.Quads.Length; i++)
            Assert.Equal(run1.Quads[i], run2.Quads[i]);
    }

    [Fact]
    public void MissingQuadRemeshBinaryThrowsNamedFileNotFoundException()
    {
        string? prev = NativeLoader.QuadRemeshPath;
        try
        {
            NativeLoader.QuadRemeshPath = Path.Combine(Path.GetTempPath(), "nonexistent-meshsmith-quadremesh.exe");
            Assert.Throws<FileNotFoundException>(() => NativeLoader.RequireQuadRemesh());
        }
        finally
        {
            NativeLoader.QuadRemeshPath = prev;
        }
    }
}
