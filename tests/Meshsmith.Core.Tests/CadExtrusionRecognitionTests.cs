using System.Globalization;
using Meshsmith.Core.Brep;
using Meshsmith.Core.Export;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using OCC.Core.BRepCheck;
using OCC.Core.Geom2d;
using OCC.Core.TopoDS;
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

    [Fact]
    public void Faceted_chord_splitting_preserves_curved_boundaries_and_multi_hole_orientation()
    {
        NativeLoader.Configure();
        VerifyScopedChordSplittingAndMixedHoleWinding();
    }

    private static void VerifyScopedChordSplittingAndMixedHoleWinding()
    {
        // 1) Scoping regionIsFaceted to PlanePrimitive leaves curved CylinderPrimitive boundaries
        // unfragmented even when bordering a faceted region, while splitting PlanePrimitive seams.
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
                triRegion[b + 2] = 1; // faceted bottom cap
                topTris.Add(b + 3);
                triRegion[b + 3] = 2; // analytic top cap
            }

            // Use a 180-degree half-cylinder patch (i = 0..11) bordering a faceted bottom cap (region 1)
            // and an analytic top cap (region 2).
            var halfSideTris = new List<int>();
            for (int i = 0; i < 12; i++)
            {
                halfSideTris.Add(i * 4);
                halfSideTris.Add(i * 4 + 1);
            }
            var regionIsFaceted = new[] { false, true, false };
            var sideSurf = SurfaceFactory.Create(new CylinderPrimitive
            {
                PointOnAxis = Vec3.Zero,
                Axis = new Vec3(0, 0, 1),
                Radius = 20
            }, new Vec3(0, 1, 0));

            // Simulate ConversionPipeline passing null for non-PlanePrimitive regions:
            var cylLoopsScoped = BoundaryLoops.ExtractWithCorners(cylMesh, topo, halfSideTris.ToArray(), triRegion, null);
            var cylLoopsUnscoped = BoundaryLoops.ExtractWithCorners(cylMesh, topo, halfSideTris.ToArray(), triRegion, regionIsFaceted);
            int CornerCount(List<BoundaryLoop> loops) => loops.Sum(l => l.Corners.Count(c => c));
            Assert.Equal(4, CornerCount(cylLoopsScoped)); // only the 4 rectangle corners of the patch
            Assert.True(CornerCount(cylLoopsUnscoped) >= 13,
                $"expected unscoped regionIsFaceted to mark >=13 corners on half-cylinder, got {CornerCount(cylLoopsUnscoped)}");

            var scopedLoop = Assert.Single(cylLoopsScoped);
            var scopedUv = UvProjector.Project(sideSurf, scopedLoop.Vertices.Select(vi => cylMesh.Vertices[vi]).ToArray());
            var fcScoped = new bool[scopedUv.Length];
            Array.Copy(scopedLoop.Corners, fcScoped, scopedLoop.Corners.Length);
            fcScoped[^1] = scopedLoop.Corners[0];
            var scopedSegs = CurveFitter2d.FitLoop(scopedUv, uvTol: 0.01 / 20.0, cornerDeg: 20, forcedCorners: fcScoped);
            Assert.Equal(4, scopedSegs.Count); // clean 4-sided rectangle in (u,v)

            var unscopedLoop = Assert.Single(cylLoopsUnscoped);
            var unscopedUv = UvProjector.Project(sideSurf, unscopedLoop.Vertices.Select(vi => cylMesh.Vertices[vi]).ToArray());
            var fcUnscoped = new bool[unscopedUv.Length];
            Array.Copy(unscopedLoop.Corners, fcUnscoped, unscopedLoop.Corners.Length);
            fcUnscoped[^1] = unscopedLoop.Corners[0];
            var fragSegs = CurveFitter2d.FitLoop(unscopedUv, uvTol: 0.01 / 20.0, cornerDeg: 20, forcedCorners: fcUnscoped);
            Assert.True(fragSegs.Count >= 14, $"expected unscoped regionIsFaceted to fragment rim, got {fragSegs.Count} segs");

            // 2) Mixed-winding holes on one PlanePrimitive (like Body110-1 reg 10):
            // Outer annulus boundary + one hole bordering an analytic cylinder (1-segment CCW circle
            // from CurveFitter2d) + one hole bordering a faceted cylinder (split into CW lines by
            // regionIsFaceted). FaceBuilder must normalize each wire by its actual 2D wire area so
            // both holes subtract and the face passes BRepCheck_Analyzer.
            var plane = new PlanePrimitive { Point = Vec3.Zero, Normal = new Vec3(0, 0, 1) };
            var planeSurf = SurfaceFactory.Create(plane, plane.Normal);
            const int N = 24;
            static (double U, double V)[] CircleUv(double cx, double cy, double r, int n, bool cw)
            {
                var pts = new (double U, double V)[n + 1];
                for (int i = 0; i <= n; i++)
                {
                    int idx = i % n;
                    double a = (cw ? -1 : 1) * 2 * Math.PI * idx / n;
                    pts[i] = (cx + r * Math.Cos(a), cy + r * Math.Sin(a));
                }
                return pts;
            }

            var outerUv = CircleUv(0, 0, 40, N, cw: false);
            var analyticHoleUv = CircleUv(-15, 0, 6, N, cw: true);   // no forced corners -> 1 CCW Geom2d_Circle!
            var facetedHoleUv = CircleUv(15, 0, 6, N, cw: true);     // forced corners -> N CW Geom2d_Line!
            var noForced = new bool[N + 1];
            var allForced = Enumerable.Repeat(true, N + 1).ToArray();

            var built = FaceBuilder.Build(
                planeSurf,
                plane,
                new[] { outerUv, analyticHoleUv, facetedHoleUv },
                uvTol: 0.05,
                samplePoint: Vec3.Zero,
                sampleNormal: plane.Normal,
                forcedCorners: new[] { noForced, noForced, allForced });

            var face = Assert.Single(built);
            Assert.True(new BRepCheck_Analyzer(face).IsValid(),
                "Plane face with mixed 1-circle and chord-split holes must pass BRepCheck_Analyzer");
            double expectedArea = Math.PI * (40 * 40 - 6 * 6 - 6 * 6);
            Assert.True(Math.Abs(face.Area() - expectedArea) < 50.0,
                string.Create(CultureInfo.InvariantCulture,
                    $"expected area ~{expectedArea:F1}, got {face.Area():F1}"));
        }
        finally
        {
            if (File.Exists(cylPath)) File.Delete(cylPath);
        }
    }

    [Fact]
    public void Long_slotted_extrusion_with_coarse_fillets_verifies_STEP_volume()
    {
        // A 1000 mm long 45x45 mm thin-web T-slotted profile with coarse fillets (3-segment R=3.0
        // corners and 5-segment R=1.5 / R=2.4 slot fillets): mesh.Diagonal ~ 1002 mm makes
        // tol ~ 0.20 mm, which tests STEP round-trip volume fidelity on long extruded profiles.
        const double half = 22.5, rCorner = 3.0, rFillet = 0.5, rInner = 1.5, height = 1000.0;
        const int cornerSegs = 8, arcSegs = 8;
        var ring = new List<(double X, double Y)>();

        // Rotate one canonical quadrant (deep narrow T-slot + top-right corner) 4 times around (0,0)
        var baseSide = new List<(double X, double Y)>();
        void AddArcSide(double cx, double cy, double r, double a0, double a1, int segs)
        {
            for (int i = 0; i <= segs; i++)
            {
                double a = a0 + (a1 - a0) * i / segs;
                baseSide.Add((cx + r * Math.Cos(a), cy + r * Math.Sin(a)));
            }
        }
        baseSide.Add((half, -4.5));
        baseSide.Add((half - 4.0, -4.5));
        AddArcSide(half - 5.5 - rFillet, -6.0 - rFillet, rFillet, 0, -Math.PI / 2, arcSegs);
        AddArcSide(half - 11.5 + rInner, -8.0 + rInner, rInner, -Math.PI / 2, -Math.PI, arcSegs);
        AddArcSide(half - 11.5 + rInner, 8.0 - rInner, rInner, Math.PI, Math.PI / 2, arcSegs);
        AddArcSide(half - 5.5 - rFillet, 6.0 + rFillet, rFillet, Math.PI / 2, 0, arcSegs);
        baseSide.Add((half - 4.0, 4.5));
        baseSide.Add((half, 4.5));
        AddArcSide(half - rCorner, half - rCorner, rCorner, 0, Math.PI / 2, cornerSegs);

        for (int q = 0; q < 4; q++)
        {
            double ang = q * Math.PI / 2.0;
            double ca = Math.Cos(ang), sa = Math.Sin(ang);
            foreach (var (x, y) in baseSide)
                ring.Add((x * ca - y * sa, x * sa + y * ca));
        }

        // Remove consecutive duplicate points if any
        var cleanRing = new List<(double X, double Y)>(ring.Count);
        foreach (var pt in ring)
            if (cleanRing.Count == 0 ||
                Math.Abs(pt.X - cleanRing[^1].X) > 1e-6 ||
                Math.Abs(pt.Y - cleanRing[^1].Y) > 1e-6)
                cleanRing.Add(pt);

        var (mesh, stlPath) = BuildEarClippedPrism(cleanRing, height, "sigma-1000");
        string work = Path.Combine(Path.GetTempPath(), $"sigma-work-{Guid.NewGuid():N}");
        Directory.CreateDirectory(work);
        try
        {
            double tol = Math.Clamp(2e-4 * mesh.Diagonal, 1e-7, 0.5);
            var regions = PrimitiveClassifier.Classify(mesh, PrimitiveClassifier.Options.Default(tol));
            var cylinders = regions.Select(r => r.Primitive).OfType<CylinderPrimitive>().ToList();
            // 4 R=3.0 corner fillets + 8 R=1.5 slot fillets + 8 R=0.5 fillets (not flattened into planes!) = 20 cylinders.
            Assert.Equal(20, cylinders.Count);
            var corners = cylinders.Where(c => c.Radius > 2.5).ToList();
            Assert.Equal(4, corners.Count);
            Assert.All(corners, c => Assert.True(Math.Abs(c.Radius - rCorner) < 0.005,
                string.Create(CultureInfo.InvariantCulture,
                    $"expected refined corner fillet R~{rCorner:F3}, got {c.Radius:F6}")));

            var result = ConversionPipeline.Run(stlPath, new ConversionOptions { WorkingDirectory = work });
            Assert.True(result.IsValidSolid, string.Join("; ", result.Warnings));
            Assert.True(result.DeliveredCoverage > 0.75,
                string.Create(CultureInfo.InvariantCulture,
                    $"expected DeliveredCoverage > 0.75, got {result.DeliveredCoverage:F4}"));
            Assert.Equal(ArtifactStatus.Verified, result.Artifact.Status);
            Assert.True(result.Artifact.VolumeDeltaPercent < 0.05,
                string.Create(CultureInfo.InvariantCulture,
                    $"expected STEP volume delta < 0.05 %, got {result.Artifact.VolumeDeltaPercent:F4} %"));
        }
        finally
        {
            if (File.Exists(stlPath)) File.Delete(stlPath);
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }

    private static (MeshData Mesh, string StlPath) BuildEarClippedPrism(
        IReadOnlyList<(double X, double Y)> ring, double height, string name)
    {
        // Ear-clipping triangulation of a CCW 2D polygon for concave T-slot end caps
        int n = ring.Count;
        var capTris = new List<(int A, int B, int C)>(n - 2);
        var rem = Enumerable.Range(0, n).ToList();
        static double Cross2((double X, double Y) o, (double X, double Y) a, (double X, double Y) b) =>
            (a.X - o.X) * (b.Y - o.Y) - (a.Y - o.Y) * (b.X - o.X);
        static bool PointInTri((double X, double Y) p, (double X, double Y) a, (double X, double Y) b, (double X, double Y) c) =>
            Cross2(a, b, p) >= -1e-9 && Cross2(b, c, p) >= -1e-9 && Cross2(c, a, p) >= -1e-9;

        int guard = 0;
        while (rem.Count > 3 && guard++ < n * n)
        {
            bool clipped = false;
            for (int i = 0; i < rem.Count; i++)
            {
                int prev = rem[(i - 1 + rem.Count) % rem.Count];
                int curr = rem[i];
                int next = rem[(i + 1) % rem.Count];
                if (Cross2(ring[prev], ring[curr], ring[next]) <= 1e-9) continue;
                bool anyInside = false;
                foreach (int idx in rem)
                {
                    if (idx == prev || idx == curr || idx == next) continue;
                    if (PointInTri(ring[idx], ring[prev], ring[curr], ring[next])) { anyInside = true; break; }
                }
                if (anyInside) continue;
                capTris.Add((prev, curr, next));
                rem.RemoveAt(i);
                clipped = true;
                break;
            }
            if (!clipped) throw new InvalidOperationException("ear-clipping failed");
        }
        capTris.Add((rem[0], rem[1], rem[2]));

        var verts = new Vec3[2 * n];
        for (int i = 0; i < n; i++)
        {
            verts[i] = new Vec3(ring[i].X, ring[i].Y, 0);
            verts[n + i] = new Vec3(ring[i].X, ring[i].Y, height);
        }

        var tris = new List<(Vec3 A, Vec3 B, Vec3 C)>(2 * n + 2 * capTris.Count);
        var indices = new List<int>(6 * n + 6 * capTris.Count);
        void AddTri(int ia, int ib, int ic)
        {
            indices.Add(ia); indices.Add(ib); indices.Add(ic);
            tris.Add((verts[ia], verts[ib], verts[ic]));
        }

        for (int i = 0; i < n; i++)
        {
            int j = (i + 1) % n;
            AddTri(i, j, n + j);
            AddTri(i, n + j, n + i);
        }
        foreach (var (a, b, c) in capTris)
        {
            AddTri(c, b, a);
            AddTri(n + a, n + b, n + c);
        }

        var mesh = new MeshData { Vertices = verts, Indices = indices.ToArray() };
        return (mesh, WriteBinaryStl(name, tris));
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
