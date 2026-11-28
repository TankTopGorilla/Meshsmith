using Meshsmith.Core.Brep;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Occt;
using Xunit;

namespace Meshsmith.Core.Tests;

public class CadExtrusionRecognitionTests
{
    [Fact]
    public void Recognizes_unsubdivided_CAD_extrusion_walls_and_freed_fillets_and_delivers_solid()
    {
        var (mesh, stlPath) = BuildRoundedBar(width: 20, depth: 20, height: 100, filletRadius: 3, filletSegments: 8);
        try
        {
            double tol = Math.Clamp(2e-4 * mesh.Diagonal, 1e-7, 0.5);
            var regions = PrimitiveClassifier.Classify(mesh, PrimitiveClassifier.Options.Default(tol));

            var planes = regions.Where(r => r.Primitive is PlanePrimitive).ToList();
            var cylinders = regions.Where(r => r.Primitive is CylinderPrimitive).ToList();

            // 2 Z-end-caps + 4 longitudinal flat walls (2 triangles each) = 6 planes; 4 quarter-cylinder fillets = 4 cylinders.
            Assert.Equal(6, planes.Count);
            Assert.Equal(4, planes.Count(p => p.Triangles.Length == 2));
            Assert.Equal(4, cylinders.Count);
            Assert.All(cylinders, c => Assert.Equal(16, c.Triangles.Length));

            var result = ConversionPipeline.Run(stlPath, new ConversionOptions());
            Assert.True(result.IsValidSolid, string.Join("; ", result.Warnings));
            Assert.Equal(0, result.FreeEdges);
            Assert.True(result.DeliveredCoverage >= 0.85,
                $"expected DeliveredCoverage >= 0.85, got {result.DeliveredCoverage:F4}");
        }
        finally
        {
            if (File.Exists(stlPath)) File.Delete(stlPath);
        }
    }

    [Fact]
    public void Mixed_analytic_plane_and_faceted_cylinder_sews_with_zero_free_edges()
    {
        NativeLoader.Configure();
        VerifyMixedAnalyticAndFacetedSeam();
    }

    private static void VerifyMixedAnalyticAndFacetedSeam()
    {
        // Part 1: Direct B-Rep seam test on a 24-segment circular cylinder (turn angle 15 deg < 20 deg,
        // sagitta 0.171 mm >> sewTol 0.02 mm) whose side is marked faceted and caps are analytic planes.
        var (cylMesh, cylPath) = BuildEllipticalCylinder(rx: 20, ry: 20, height: 10, segments: 24);
        try
        {
            var topo = MeshTopology.Build(cylMesh);
            var sideTris = new List<int>();
            var botTris = new List<int>();
            var topTris = new List<int>();
            var triRegion = new int[cylMesh.TriangleCount];

            for (int i = 0; i < 24; i++)
            {
                int b = i * 4;
                sideTris.Add(b);
                sideTris.Add(b + 1);
                triRegion[b] = 0;
                triRegion[b + 1] = 0;

                botTris.Add(b + 2);
                triRegion[b + 2] = 1;

                topTris.Add(b + 3);
                triRegion[b + 3] = 2;
            }

            var caps = new[]
            {
                (Tris: botTris.ToArray(), Prim: new PlanePrimitive { Point = Vec3.Zero, Normal = new Vec3(0, 0, -1) }),
                (Tris: topTris.ToArray(), Prim: new PlanePrimitive { Point = new Vec3(0, 0, 10), Normal = new Vec3(0, 0, 1) }),
            };

            SolidResult SewWith(bool[]? regionIsFaceted)
            {
                var shapes = new List<TopoDS_Shape>();
                shapes.AddRange(FacetedBuilder.BuildShells(cylMesh, sideTris));

                foreach (var (tris, prim) in caps)
                {
                    var loops = BoundaryLoops.ExtractWithCorners(cylMesh, topo, tris, triRegion, regionIsFaceted);
                    var surface = SurfaceFactory.Create(prim, prim.Normal);
                    var uvLoops = new List<(double U, double V)[]>(loops.Count);
                    var forcedCorners = new List<bool[]>(loops.Count);
                    foreach (var loop in loops)
                    {
                        var pts = loop.Vertices.Select(vi => cylMesh.Vertices[vi]).ToArray();
                        var uv = UvProjector.Project(surface, pts);
                        uvLoops.Add(uv);

                        var fc = new bool[uv.Length];
                        Array.Copy(loop.Corners, fc, Math.Min(loop.Corners.Length, fc.Length));
                        if (fc.Length > 0 && loop.Corners.Length > 0) fc[^1] = loop.Corners[0];
                        forcedCorners.Add(fc);

                        var segs = CurveFitter2d.FitLoop(uv, uvTol: 0.01, cornerDeg: 20, forcedCorners: fc);
                        if (regionIsFaceted is not null)
                        {
                            Assert.Equal(24, segs.Count);
                            Assert.All(segs, s => Assert.IsType<Geom2d_Line>(s.Curve));
                        }
                        else
                        {
                            Assert.Single(segs);
                            Assert.IsType<Geom2d_Circle>(segs[0].Curve);
                        }
                    }

                    shapes.AddRange(FaceBuilder.Build(surface, prim, uvLoops, uvTol: 0.01,
                        cylMesh.Centroid(tris[0]), prim.Normal, forcedCorners));
                }

                return SolidBuilder.Sew(shapes, tolerance: 0.02);
            }

            var withoutSplit = SewWith(null);
            Assert.False(withoutSplit.IsValid);
            Assert.True(withoutSplit.FreeEdges > 0,
                $"expected smooth circle vs faceted chord gap to leave free edges, got {withoutSplit.FreeEdges}");

            var withSplit = SewWith(new[] { true, false, false });
            Assert.True(withSplit.IsValid);
            Assert.Equal(0, withSplit.FreeEdges);
        }
        finally
        {
            if (File.Exists(cylPath)) File.Delete(cylPath);
        }

        // Part 2: End-to-end ConversionPipeline check on a closed elliptical cylinder (rx=50, ry=47, h=5, n=20).
        // Without faceted-neighbor chord splitting, both planar caps fail to sew and fall back to facets
        // (DeliveredCoverage=0.20); with splitting, both caps sew cleanly with zero free edges.
        var (_, stlPath) = BuildEllipticalCylinder(rx: 50, ry: 47, height: 5, segments: 20);
        try
        {
            var result = ConversionPipeline.Run(stlPath, new ConversionOptions());
            Assert.True(result.IsValidSolid, string.Join("; ", result.Warnings));
            Assert.Equal(0, result.FreeEdges);
            Assert.Equal(0, result.RegionFallbacks);
            Assert.True(result.DeliveredCoverage >= 0.70,
                $"expected planar caps to survive sewing, got DeliveredCoverage={result.DeliveredCoverage:F4}");
        }
        finally
        {
            if (File.Exists(stlPath)) File.Delete(stlPath);
        }
    }

    private static (MeshData Mesh, string StlPath) BuildRoundedBar(
        double width, double depth, double height, double filletRadius, int filletSegments)
    {
        var ring = new List<(double X, double Y)>();
        var centers = new[]
        {
            (X: width - filletRadius, Y: filletRadius, StartAngle: -Math.PI / 2),
            (X: width - filletRadius, Y: depth - filletRadius, StartAngle: 0.0),
            (X: filletRadius, Y: depth - filletRadius, StartAngle: Math.PI / 2),
            (X: filletRadius, Y: filletRadius, StartAngle: Math.PI),
        };

        foreach (var (cx, cy, a0) in centers)
        {
            for (int i = 0; i <= filletSegments; i++)
            {
                double a = a0 + (Math.PI / 2) * i / filletSegments;
                ring.Add((cx + filletRadius * Math.Cos(a), cy + filletRadius * Math.Sin(a)));
            }
        }

        return BuildExtrudedPrism(ring, new Vec3(width / 2, depth / 2, 0), height, "cad-bar");
    }

    private static (MeshData Mesh, string StlPath) BuildEllipticalCylinder(
        double rx, double ry, double height, int segments)
    {
        var ring = new List<(double X, double Y)>(segments);
        for (int i = 0; i < segments; i++)
        {
            double a = 2 * Math.PI * i / segments;
            ring.Add((rx * Math.Cos(a), ry * Math.Sin(a)));
        }

        return BuildExtrudedPrism(ring, Vec3.Zero, height, "elliptical-cyl");
    }

    private static (MeshData Mesh, string StlPath) BuildExtrudedPrism(
        IReadOnlyList<(double X, double Y)> ring, Vec3 bottomCenter, double height, string name)
    {
        int n = ring.Count;
        var verts = new Vec3[2 * n + 2];
        int botCenterIdx = 2 * n;
        int topCenterIdx = 2 * n + 1;

        for (int i = 0; i < n; i++)
        {
            verts[i] = new Vec3(ring[i].X, ring[i].Y, bottomCenter.Z);
            verts[n + i] = new Vec3(ring[i].X, ring[i].Y, bottomCenter.Z + height);
        }
        verts[botCenterIdx] = bottomCenter;
        verts[topCenterIdx] = new Vec3(bottomCenter.X, bottomCenter.Y, bottomCenter.Z + height);

        var tris = new List<(Vec3 A, Vec3 B, Vec3 C)>(4 * n);
        var indices = new List<int>(12 * n);

        void AddTri(int ia, int ib, int ic)
        {
            indices.Add(ia);
            indices.Add(ib);
            indices.Add(ic);
            tris.Add((verts[ia], verts[ib], verts[ic]));
        }

        for (int i = 0; i < n; i++)
        {
            int j = (i + 1) % n;
            AddTri(i, j, n + j);
            AddTri(i, n + j, n + i);
            AddTri(botCenterIdx, j, i);
            AddTri(topCenterIdx, n + i, n + j);
        }

        var mesh = new MeshData { Vertices = verts, Indices = indices.ToArray() };
        var stlPath = WriteBinaryStl(name, tris);
        return (mesh, stlPath);
    }

    private static string WriteBinaryStl(string name, IReadOnlyList<(Vec3 A, Vec3 B, Vec3 C)> tris)
    {
        string path = Path.Combine(Path.GetTempPath(), $"cw-{name}-{Guid.NewGuid():N}.stl");
        using var fs = File.Create(path);
        using var w = new BinaryWriter(fs);
        w.Write(new byte[80]);
        w.Write((uint)tris.Count);
        foreach (var (a, b, c) in tris)
        {
            var n = Vec3.Cross(b - a, c - a).Normalized();
            w.Write((float)n.X); w.Write((float)n.Y); w.Write((float)n.Z);
            w.Write((float)a.X); w.Write((float)a.Y); w.Write((float)a.Z);
            w.Write((float)b.X); w.Write((float)b.Y); w.Write((float)b.Z);
            w.Write((float)c.X); w.Write((float)c.Y); w.Write((float)c.Z);
            w.Write((ushort)0);
        }
        return path;
    }
}
