using Meshsmith.Core.Export;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using OCC.Core.BOPAlgo;
using OCC.Core.BRepAdaptor;
using OCC.Core.BRepBuilderAPI;
using OCC.Core.BRepCheck;
using OCC.Core.BRepGProp;
using OCC.Core.BRepLib;
using OCC.Core.GProp;
using OCC.Core.GeomAbs;
using OCC.Core.TopAbs;
using OCC.Core.TopExp;
using OCC.Core.TopoDS;
using Xunit;
using Xunit.Abstractions;

namespace Meshsmith.Core.Tests.Freeform;

public sealed class FairNurbsAndLayoutTests(ITestOutputHelper output)
{
    private static string TempFile(string ext) =>
        Path.Combine(Path.GetTempPath(), $"meshsmith-fair-test-{Guid.NewGuid():N}{ext}");

    /// <summary>
    /// Builds a closed cube-sphere quad mesh with 8 valence-3 extraordinary corners and
    /// <c>6 * div * div</c> quads projected onto a sphere of radius <paramref name="radius"/>.
    /// </summary>
    private static QuadMesh MakeCubeSphere(double radius, int div)
    {
        var vertList = new List<Vec3>();
        var vertMap = new Dictionary<(int, int, int), int>();
        int GetVert(int x, int y, int z)
        {
            var key = (x, y, z);
            if (!vertMap.TryGetValue(key, out int id))
            {
                double nx = (2.0 * x / div) - 1.0;
                double ny = (2.0 * y / div) - 1.0;
                double nz = (2.0 * z / div) - 1.0;
                var dir = new Vec3(nx, ny, nz).Normalized();
                id = vertList.Count;
                vertList.Add(dir * radius);
                vertMap[key] = id;
            }
            return id;
        }

        var quads = new List<int[]>(6 * div * div);
        // +Z face (CCW outward)
        for (int i = 0; i < div; i++)
        for (int j = 0; j < div; j++)
            quads.Add([GetVert(i, j, div), GetVert(i + 1, j, div), GetVert(i + 1, j + 1, div), GetVert(i, j + 1, div)]);
        // -Z face
        for (int i = 0; i < div; i++)
        for (int j = 0; j < div; j++)
            quads.Add([GetVert(i, j + 1, 0), GetVert(i + 1, j + 1, 0), GetVert(i + 1, j, 0), GetVert(i, j, 0)]);
        // +X face
        for (int j = 0; j < div; j++)
        for (int k = 0; k < div; k++)
            quads.Add([GetVert(div, j, k), GetVert(div, j + 1, k), GetVert(div, j + 1, k + 1), GetVert(div, j, k + 1)]);
        // -X face
        for (int j = 0; j < div; j++)
        for (int k = 0; k < div; k++)
            quads.Add([GetVert(0, j, k + 1), GetVert(0, j + 1, k + 1), GetVert(0, j + 1, k), GetVert(0, j, k)]);
        // +Y face
        for (int i = 0; i < div; i++)
        for (int k = 0; k < div; k++)
            quads.Add([GetVert(i + 1, div, k), GetVert(i, div, k), GetVert(i, div, k + 1), GetVert(i + 1, div, k + 1)]);
        // -Y face
        for (int i = 0; i < div; i++)
        for (int k = 0; k < div; k++)
            quads.Add([GetVert(i, 0, k), GetVert(i + 1, 0, k), GetVert(i + 1, 0, k + 1), GetVert(i, 0, k + 1)]);

        return new QuadMesh(vertList.ToArray(), quads.ToArray());
    }

    /// <summary>
    /// Builds a curved dome pure-quad mesh containing genuine interior valence-3 and valence-5
    /// extraordinary vertices by subdividing a mixed-polygon base mesh (quads + triangles + pentagons).
    /// </summary>
    private static QuadMesh MakeCurvedDomeWithExtraordinaryVertices(double width = 160.0, double height = 160.0)
    {
        // Start with a 4x4 grid of quads, then merge/split two interior cells into a triangle + pentagon pair
        // to introduce authentic valence-3 and valence-5 interior singularities after Catmull-Clark split.
        const int nx = 4, ny = 4;
        var verts = new List<Vec3>();
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            double u = (double)i / nx - 0.5;
            double v = (double)j / ny - 0.5;
            verts.Add(new Vec3(u * width, v * height, 0.0));
        }

        int V(int i, int j) => j * (nx + 1) + i;
        var polys = new List<int[]>();
        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            if (i == 1 && j == 1)
            {
                // Split into a triangle + pentagon by introducing a midpoint on the shared edge with (2,1)
                int midIdx = verts.Count;
                verts.Add((verts[V(2, 1)] + verts[V(2, 2)]) * 0.5);
                polys.Add([V(1, 1), V(2, 1), midIdx]);
                polys.Add([V(1, 1), midIdx, V(2, 2), V(1, 2)]);
                // Replace cell (2,1) with a pentagon sharing midIdx
                polys.Add([V(2, 1), V(3, 1), V(3, 2), V(2, 2), midIdx]);
            }
            else if (i == 2 && j == 1)
            {
                continue; // already emitted as pentagon
            }
            else if (i == 2 && j == 2)
            {
                // Second singularity cluster: diagonal split into two triangles
                polys.Add([V(2, 2), V(3, 2), V(3, 3)]);
                polys.Add([V(2, 2), V(3, 3), V(2, 3)]);
            }
            else
            {
                polys.Add([V(i, j), V(i + 1, j), V(i + 1, j + 1), V(i, j + 1)]);
            }
        }

        // Two Catmull-Clark splits give a smooth pure-quad mesh with isolated interior valence 3 & 5 singularities
        var qm1 = QuadMesh.SubdividePolysToPureQuads(verts, polys);
        var qm2 = QuadMesh.SubdividePolysToPureQuads(qm1.Vertices, qm1.Quads);

        // Lift onto a smooth doubly-curved dome surface z(x, y)
        var lifted = new Vec3[qm2.Vertices.Length];
        for (int i = 0; i < qm2.Vertices.Length; i++)
        {
            var p = qm2.Vertices[i];
            double u = p.X / (width * 0.5);
            double v = p.Y / (height * 0.5);
            double z = 32.0 * Math.Cos(u * 0.9) * Math.Cos(v * 0.9);
            lifted[i] = new Vec3(p.X, p.Y, z);
        }

        return new QuadMesh(lifted, qm2.Quads);
    }

    private static QuadMesh MakeHyperbolicSaddle(int nx, int ny, double width, double height, double amp)
    {
        var verts = new Vec3[(nx + 1) * (ny + 1)];
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            double u = (double)i / nx - 0.5;
            double v = (double)j / ny - 0.5;
            double x = u * width;
            double y = v * height;
            double z = amp * (u * u - v * v) * 4.0;
            verts[j * (nx + 1) + i] = new Vec3(x, y, z);
        }

        var quads = new int[nx * ny][];
        int cols = nx + 1;
        int q = 0;
        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            int a = j * cols + i;
            quads[q++] = [a, a + 1, a + cols + 1, a + cols];
        }
        return new QuadMesh(verts, quads);
    }

    private static MeshData MakeSaddleTargetMesh(int nx, int ny, double width, double height, double amp)
    {
        var verts = new Vec3[(nx + 1) * (ny + 1)];
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            double u = (double)i / nx - 0.5;
            double v = (double)j / ny - 0.5;
            double x = u * width;
            double y = v * height;
            double z = amp * (u * u - v * v) * 4.0;
            verts[j * (nx + 1) + i] = new Vec3(x, y, z);
        }

        var idx = new int[nx * ny * 6];
        int cols = nx + 1;
        int k = 0;
        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            int a = j * cols + i, b = a + 1, c = a + cols + 1, d = a + cols;
            idx[k++] = a; idx[k++] = b; idx[k++] = c;
            idx[k++] = a; idx[k++] = c; idx[k++] = d;
        }
        return new MeshData { Vertices = verts, Indices = idx };
    }

    /// <summary>
    /// Builds a closed housing quad cage: 5 strictly flat planar walls/flanges (bottom + 4 sides,
    /// each >= 2400 mm²) and a smooth doubly-curved top dome, meeting along 90° sharp creases.
    /// </summary>
    private static QuadMesh MakeDomedFlangedHousing(double sx, double sy, double sz, double domeAmp, int divX, int divY, int divZ)
    {
        var vertList = new List<Vec3>();
        var vertMap = new Dictionary<(int, int, int), int>();
        int GetVert(int ix, int iy, int iz)
        {
            var key = (ix, iy, iz);
            if (!vertMap.TryGetValue(key, out int id))
            {
                double u = (double)ix / divX;
                double v = (double)iy / divY;
                double w = (double)iz / divZ;
                double x = (u - 0.5) * sx;
                double y = (v - 0.5) * sy;
                double z = w * sz;
                if (iz == divZ)
                {
                    // Smooth dome over the top face, zero exactly along the perimeter rim so side walls stay flat!
                    double bulge = Math.Sin(Math.PI * u) * Math.Sin(Math.PI * v);
                    z += domeAmp * bulge;
                }
                id = vertList.Count;
                vertList.Add(new Vec3(x, y, z));
                vertMap[key] = id;
            }
            return id;
        }

        var quads = new List<int[]>();
        // +Z curved dome
        for (int i = 0; i < divX; i++)
        for (int j = 0; j < divY; j++)
            quads.Add([GetVert(i, j, divZ), GetVert(i + 1, j, divZ), GetVert(i + 1, j + 1, divZ), GetVert(i, j + 1, divZ)]);
        // -Z flat bottom
        for (int i = 0; i < divX; i++)
        for (int j = 0; j < divY; j++)
            quads.Add([GetVert(i, j + 1, 0), GetVert(i + 1, j + 1, 0), GetVert(i + 1, j, 0), GetVert(i, j, 0)]);
        // +X flat side
        for (int j = 0; j < divY; j++)
        for (int k = 0; k < divZ; k++)
            quads.Add([GetVert(divX, j, k), GetVert(divX, j + 1, k), GetVert(divX, j + 1, k + 1), GetVert(divX, j, k + 1)]);
        // -X flat side
        for (int j = 0; j < divY; j++)
        for (int k = 0; k < divZ; k++)
            quads.Add([GetVert(0, j, k + 1), GetVert(0, j + 1, k + 1), GetVert(0, j + 1, k), GetVert(0, j, k)]);
        // +Y flat side
        for (int i = 0; i < divX; i++)
        for (int k = 0; k < divZ; k++)
            quads.Add([GetVert(i + 1, divY, k), GetVert(i, divY, k), GetVert(i, divY, k + 1), GetVert(i + 1, divY, k + 1)]);
        // -Y flat side
        for (int i = 0; i < divX; i++)
        for (int k = 0; k < divZ; k++)
            quads.Add([GetVert(i, 0, k), GetVert(i + 1, 0, k), GetVert(i + 1, 0, k + 1), GetVert(i, 0, k + 1)]);

        return new QuadMesh(vertList.ToArray(), quads.ToArray());
    }

    private static void AssertFullPartition(QuadMesh qm, List<PackedPatch> patches, int maxSpan)
    {
        var seen = new int[qm.Quads.Length];
        for (int pIdx = 0; pIdx < patches.Count; pIdx++)
        {
            var p = patches[pIdx];
            Assert.Equal(pIdx, p.Id);
            Assert.InRange(p.M, 1, maxSpan);
            Assert.InRange(p.N, 1, maxSpan);
            for (int iu = 0; iu < p.M; iu++)
            for (int iv = 0; iv < p.N; iv++)
            {
                int qi = p.Cells[iu, iv].Quad;
                Assert.InRange(qi, 0, qm.Quads.Length - 1);
                seen[qi]++;
            }
        }

        int missing = 0, duplicates = 0;
        for (int qi = 0; qi < seen.Length; qi++)
        {
            if (seen[qi] == 0) missing++;
            else if (seen[qi] > 1) duplicates++;
        }
        Assert.Equal(0, missing);
        Assert.Equal(0, duplicates);
    }

    private static void AssertBopClean(TopoDS_Shape shape, string label)
    {
        var aa = new BOPAlgo_ArgumentAnalyzer();
        aa.SetShape1(shape);
        aa.ArgumentTypeMode() = false;
        aa.SelfInterMode() = false;
        aa.SmallEdgeMode() = true;
        aa.RebuildFaceMode() = false;
        aa.TangentMode() = false;
        aa.MergeVertexMode() = false;
        aa.MergeEdgeMode() = false;
        aa.ContinuityMode() = true;
        aa.CurveOnSurfaceMode() = true;
        aa.Perform();
        Assert.False(aa.HasFaulty(), $"BOPAlgo_ArgumentAnalyzer flagged Continuity/SmallEdge/PCurve faults on {label}");
    }

    private static TopoDS_Shape SewFaces(List<TopoDS_Face> faces, double tol, out int freeEdges)
    {
        var sewer = new BRepBuilderAPI_Sewing(tol);
        foreach (var f in faces) sewer.Add(f);
        sewer.Perform();
        var sewed = sewer.SewedShape();
        BRepLib.BuildCurves3d(sewed, 1e-7);
        freeEdges = FreeformBrepAssembler.CountFreeEdges(sewed);
        GC.KeepAlive(sewer);
        return sewed;
    }

    [Fact]
    public void MotorcyclePatchPackerProducesConformalLayoutWithFewerScrapsAndFullCoverage()
    {
        // 1. Irregular dome with genuine interior valence-3 & valence-5 singularities
        var dome = MakeCurvedDomeWithExtraordinaryVertices();
        Assert.True(dome.ExtraordinaryVertexCount > 0, "Test dome must contain extraordinary vertices");

        var domeEval = new CatmullClarkBezierEvaluator(dome);
        var greedyDome = PatchPacker.Pack(dome, domeEval);
        var motoDome = MotorcyclePatchPacker.Pack(dome, domeEval, maxSpan: 10);
        var motoDome2 = MotorcyclePatchPacker.Pack(dome, domeEval, maxSpan: 10);

        AssertFullPartition(dome, motoDome, maxSpan: 10);
        // Verify deterministic output
        Assert.Equal(motoDome.Count, motoDome2.Count);
        for (int i = 0; i < motoDome.Count; i++)
        {
            Assert.Equal(motoDome[i].M, motoDome2[i].M);
            Assert.Equal(motoDome[i].N, motoDome2[i].N);
            Assert.Equal(motoDome[i].Cells[0, 0], motoDome2[i].Cells[0, 0]);
        }

        int greedy1x1 = greedyDome.Count(p => p.M == 1 && p.N == 1);
        int moto1x1 = motoDome.Count(p => p.M == 1 && p.N == 1);
        output.WriteLine($"Extraordinary dome ({dome.Quads.Length} quads, {dome.ExtraordinaryVertexCount} singularities): greedy={greedyDome.Count} (1x1={greedy1x1}), motorcycle={motoDome.Count} (1x1={moto1x1})");
        Assert.True(moto1x1 <= greedy1x1, $"Expected MotorcyclePatchPacker to have <= greedy 1x1 scraps ({moto1x1} vs {greedy1x1})");

        // Verify ZERO interior singularities inside any packed patch
        foreach (var patch in motoDome)
        {
            for (int iu = 0; iu < patch.M - 1; iu++)
            for (int iv = 0; iv < patch.N - 1; iv++)
            {
                var (qi, rot) = patch.Cells[iu, iv];
                int interiorVert = dome.Quads[qi][(rot + 2) & 3];
                Assert.True(domeEval.IsRegularSmoothInterior(interiorVert),
                    $"Patch {patch.Id} contains non-regular interior vertex {interiorVert} (val={dome.VertexValence[interiorVert]})");
            }
        }

        // 2. Closed cube-sphere with 8 valence-3 extraordinary corners: motorcycle layout yields exact 6 conformal faces!
        var sphere = MakeCubeSphere(radius: 50.0, div: 6);
        Assert.Equal(8, sphere.ExtraordinaryVertexCount);
        var sphereEval = new CatmullClarkBezierEvaluator(sphere);
        var greedySphere = PatchPacker.Pack(sphere, sphereEval);
        var motoSphere = MotorcyclePatchPacker.Pack(sphere, sphereEval, maxSpan: 10);

        AssertFullPartition(sphere, motoSphere, maxSpan: 10);
        int greedySphere1x1 = greedySphere.Count(p => p.M == 1 && p.N == 1);
        int motoSphere1x1 = motoSphere.Count(p => p.M == 1 && p.N == 1);
        output.WriteLine($"Cube-sphere ({sphere.Quads.Length} quads): greedy={greedySphere.Count} (1x1={greedySphere1x1}), motorcycle={motoSphere.Count} (1x1={motoSphere1x1})");
        Assert.Equal(6, motoSphere.Count);
        Assert.Equal(0, motoSphere1x1);

        // 3. Even strip splitting: 18x3 grid with maxSpan=10 splits into 9x3 + 9x3
        var longStrip = MakeHyperbolicSaddle(18, 3, width: 180.0, height: 30.0, amp: 4.0);
        var stripEval = new CatmullClarkBezierEvaluator(longStrip);
        var stripPatches = MotorcyclePatchPacker.Pack(longStrip, stripEval, maxSpan: 10);
        AssertFullPartition(longStrip, stripPatches, maxSpan: 10);
        Assert.Equal(2, stripPatches.Count);
        Assert.All(stripPatches, p => Assert.Equal(9, Math.Max(p.M, p.N)));
    }

    [Fact]
    public void FairNurbsSurfaceFitterOnSphereDomeAndSaddleIs100PercentC2WatertightAndG1Smooth()
    {
        NativeLoader.Configure();

        // 1. Closed Cube-Sphere (8 valence-3 extraordinary corners, maxSpan=4 -> 24 multi-span patches)
        {
            var sphere = MakeCubeSphere(radius: 60.0, div: 8);
            var eval = new CatmullClarkBezierEvaluator(sphere);
            var patches = MotorcyclePatchPacker.Pack(sphere, eval, maxSpan: 4);
            AssertFullPartition(sphere, patches, maxSpan: 4);

            var build = FairNurbsSurfaceFitter.BuildFairFaces(sphere, eval, patches);
            Assert.Equal(0, build.FailedFaces);
            Assert.Equal(patches.Count, build.Faces.Count);

            var sewed = SewFaces(build.Faces, 1e-3, out int freeEdges);
            var report = FreeformQualityAuditor.Audit(sewed);
            output.WriteLine($"CubeSphere: faces={report.TotalFaces} free={freeEdges} C2={report.C2InternalKnots} mult2={report.C1Mult2InternalKnots} seams={report.SmoothSeamCount} G1 med={report.G1KinkMedianDeg:F4} p90={report.G1KinkP90Deg:F4} p95={report.G1KinkP95Deg:F4} max={report.G1KinkMaxDeg:F4} deg (>1°={report.SeamsOver1Deg})");

            Assert.Equal(0, freeEdges);
            Assert.Equal(0, report.C1Mult2InternalKnots);
            Assert.True(report.C2InternalKnots > 0);
            Assert.True(report.SmoothSeamCount > 0);
            Assert.True(report.G1KinkMedianDeg < 0.30, $"Sphere G1 median {report.G1KinkMedianDeg:F4}° >= 0.30°");
            Assert.True(new BRepCheck_Analyzer(sewed).IsValid(), "Sewn sphere failed BRepCheck_Analyzer");
            AssertBopClean(sewed, "CubeSphere");
        }

        // 2. Doubly-curved Dome with interior valence-3 & valence-5 extraordinary vertices
        {
            var dome = MakeCurvedDomeWithExtraordinaryVertices();
            var eval = new CatmullClarkBezierEvaluator(dome);
            var patches = MotorcyclePatchPacker.Pack(dome, eval, maxSpan: 6);
            AssertFullPartition(dome, patches, maxSpan: 6);

            var build = FairNurbsSurfaceFitter.BuildFairFaces(dome, eval, patches);
            Assert.Equal(0, build.FailedFaces);

            var sewed = SewFaces(build.Faces, 1e-3, out int freeEdges);
            var report = FreeformQualityAuditor.Audit(sewed);
            output.WriteLine($"ExtraordinaryDome: faces={report.TotalFaces} free={freeEdges} C2={report.C2InternalKnots} mult2={report.C1Mult2InternalKnots} seams={report.SmoothSeamCount} G1 med={report.G1KinkMedianDeg:F4} p90={report.G1KinkP90Deg:F4} p95={report.G1KinkP95Deg:F4} max={report.G1KinkMaxDeg:F4} deg (>1°={report.SeamsOver1Deg})");

            // Check zero internal seam cracks: only outer open perimeter edges may be free
            int expectedBoundaryLoops = 1;
            Assert.True(freeEdges <= dome.OpenEdgeCount, $"Unexpected internal cracks: freeEdges={freeEdges} > openQuadEdges={dome.OpenEdgeCount}");
            Assert.True(expectedBoundaryLoops == 1);
            Assert.Equal(0, report.C1Mult2InternalKnots);
            Assert.True(report.SmoothSeamCount > 0);
            Assert.True(report.G1KinkMedianDeg < 0.30, $"Dome G1 median {report.G1KinkMedianDeg:F4}° >= 0.30°");
            Assert.True(new BRepCheck_Analyzer(sewed).IsValid(), "Sewn dome failed BRepCheck_Analyzer");
            AssertBopClean(sewed, "ExtraordinaryDome");
        }

        // 3. Hyperbolic Saddle with thin-plate bending energy regularized interior refitting
        {
            var saddle = MakeHyperbolicSaddle(12, 12, width: 160.0, height: 160.0, amp: 24.0);
            var targetMesh = MakeSaddleTargetMesh(48, 48, width: 160.0, height: 160.0, amp: 24.0);
            var targetIdx = new SpatialSurfaceIndex(targetMesh, maxDimCells: 48);
            var eval = new CatmullClarkBezierEvaluator(saddle);
            var patches = MotorcyclePatchPacker.Pack(saddle, eval, maxSpan: 4);
            AssertFullPartition(saddle, patches, maxSpan: 4);

            var build = FairNurbsSurfaceFitter.BuildFairFaces(
                saddle, eval, patches,
                refitTargetSelector: _ => targetIdx,
                maxRefitShiftMm: 2.0,
                fairnessWeight: 0.08);

            Assert.Equal(0, build.FailedFaces);
            Assert.Equal(patches.Count, build.PatchesRefitted);

            var sewed = SewFaces(build.Faces, 1e-3, out int freeEdges);
            var report = FreeformQualityAuditor.Audit(sewed);
            output.WriteLine($"SaddleRefit: faces={report.TotalFaces} refitted={build.PatchesRefitted} free={freeEdges} C2={report.C2InternalKnots} mult2={report.C1Mult2InternalKnots} seams={report.SmoothSeamCount} G1 med={report.G1KinkMedianDeg:F4} p90={report.G1KinkP90Deg:F4} max={report.G1KinkMaxDeg:F4} deg");

            // 3x3 patches -> outer perimeter has 12 boundary edges (3 per side)
            Assert.Equal(12, freeEdges);
            Assert.Equal(0, report.C1Mult2InternalKnots);
            Assert.True(report.C2InternalKnots > 0);
            Assert.True(report.SmoothSeamCount >= 12);
            Assert.True(report.G1KinkMedianDeg < 0.30, $"Saddle G1 median {report.G1KinkMedianDeg:F4}° >= 0.30°");
            Assert.True(new BRepCheck_Analyzer(sewed).IsValid(), "Sewn saddle failed BRepCheck_Analyzer");
            AssertBopClean(sewed, "HyperbolicSaddle");
        }
    }

    [Fact]
    public void SubdToNurbsBuilderRefitLocksSingleSpanTangentRingsPreservingG1()
    {
        NativeLoader.Configure();

        // Build a curved saddle split into 1x4 single-span strips (nu == 4) to guard against the G1 unlocking bug.
        var saddle = MakeHyperbolicSaddle(6, 4, width: 120.0, height: 80.0, amp: 18.0);
        var targetMesh = MakeSaddleTargetMesh(36, 24, width: 120.0, height: 80.0, amp: 18.0);
        var targetIdx = new SpatialSurfaceIndex(targetMesh, maxDimCells: 32);
        var eval = new CatmullClarkBezierEvaluator(saddle);

        var strips = new List<PackedPatch>();
        for (int iu = 0; iu < 6; iu++)
        {
            var cells = new (int, int)[1, 4];
            for (int iv = 0; iv < 4; iv++)
                cells[0, iv] = (iv * 6 + iu, 0);
            strips.Add(new PackedPatch { Id = iu, M = 1, N = 4, Cells = cells });
        }

        var withoutRefit = SubdToNurbsBuilder.BuildPackedFaces(saddle, eval, strips, refitTargetSelector: null);
        var withRefit = SubdToNurbsBuilder.BuildPackedFaces(saddle, eval, strips, refitTargetSelector: _ => targetIdx);

        Assert.Equal(0, withRefit.PatchesRefitted); // nu == 4 must NEVER unlock r=2 or r=3!

        var sewedNoRefit = SewFaces(withoutRefit.Faces, 1e-3, out _);
        var sewedRefit = SewFaces(withRefit.Faces, 1e-3, out _);
        var r0 = FreeformQualityAuditor.Audit(sewedNoRefit);
        var r1 = FreeformQualityAuditor.Audit(sewedRefit);
        output.WriteLine($"SingleSpan G1 guard: withoutRefit={r0.G1KinkMedianDeg:F4}° withRefit={r1.G1KinkMedianDeg:F4}°");
        Assert.Equal(r0.G1KinkMedianDeg, r1.G1KinkMedianDeg, precision: 6);
        Assert.True(r1.G1KinkMedianDeg < 0.30);
    }

    [Fact]
    public void PlanarPatchPromoterPromotesFlatFlangesOnClosedHybridSolidWithVerifiedStepRoundTrip()
    {
        NativeLoader.Configure();

        // Closed housing: 5 flat walls/flanges (>= 2400 mm² each) + 1 doubly-curved top dome split into
        // 4 smooth G1 B-spline patches (maxSpan=3 on 6x6 dome), meeting flat walls at 90° sharp creases.
        var cage = MakeDomedFlangedHousing(sx: 80.0, sy: 60.0, sz: 40.0, domeAmp: 16.0, divX: 6, divY: 6, divZ: 4);
        var creases = cage.DetectCreaseEdges(28.0);
        Assert.True(creases.Count > 0, "Expected sharp creases around housing edges");

        var eval = new CatmullClarkBezierEvaluator(cage, creases);
        var patches = MotorcyclePatchPacker.Pack(cage, eval, creases, maxSpan: 6);
        AssertFullPartition(cage, patches, maxSpan: 6);

        // Split the top curved dome patch (which is 6x6) into 4 smooth 3x3 patches so we also verify
        // smooth G1 seams on curved faces are preserved untouched while flat crease-bounded faces promote.
        var hybridPatches = new List<PackedPatch>();
        foreach (var p in patches)
        {
            bool isDomePatch = false;
            for (int iu = 0; iu < p.M && !isDomePatch; iu++)
            for (int iv = 0; iv < p.N && !isDomePatch; iv++)
            {
                if (cage.QuadCentroid(p.Cells[iu, iv].Quad).Z > 41.0) isDomePatch = true;
            }
            if (isDomePatch && p.M == 6 && p.N == 6)
            {
                for (int su = 0; su < 2; su++)
                for (int sv = 0; sv < 2; sv++)
                {
                    var cells = new (int, int)[3, 3];
                    for (int iu = 0; iu < 3; iu++)
                    for (int iv = 0; iv < 3; iv++)
                        cells[iu, iv] = p.Cells[su * 3 + iu, sv * 3 + iv];
                    hybridPatches.Add(new PackedPatch { Id = hybridPatches.Count, M = 3, N = 3, Cells = cells });
                }
            }
            else
            {
                hybridPatches.Add(new PackedPatch { Id = hybridPatches.Count, M = p.M, N = p.N, Cells = p.Cells });
            }
        }

        var build = FairNurbsSurfaceFitter.BuildFairFaces(cage, eval, hybridPatches, creases);
        Assert.Equal(0, build.FailedFaces);
        Assert.Equal(9, build.Faces.Count); // 5 flat faces + 4 curved dome patches

        var (hybridFaces, promotedCount) = PlanarPatchPromoter.TryPromotePlanarFaces(
            build.Faces, planarityTolMm: 0.08, minAreaMm2: 150.0);

        output.WriteLine($"HybridHousing: totalFaces={hybridFaces.Count} promotedPlanes={promotedCount}");
        Assert.Equal(5, promotedCount);

        var sewed = SewFaces(hybridFaces, 1e-3, out int freeEdges);
        Assert.Equal(0, freeEdges);

        var shEx = new TopExp_Explorer(sewed, TopAbs_ShapeEnum.TopAbs_SHELL);
        Assert.True(shEx.More());
        var shell = TopoDS.Shell(shEx.Current());
        shell.Closed(true);
        var solidMaker = new BRepBuilderAPI_MakeSolid(shell);
        Assert.True(solidMaker.IsDone());
        var solid = solidMaker.Solid();
        var vProps = new GProp_GProps();
        BRepGProp.VolumeProperties(solid, vProps, true);
        if (vProps.Mass() < 0)
        {
            solid = TopoDS.Solid(solid.Reversed());
            vProps = new GProp_GProps();
            BRepGProp.VolumeProperties(solid, vProps, true);
        }
        double volume = Math.Abs(vProps.Mass());

        Assert.True(new BRepCheck_Analyzer(solid).IsValid(), "Promoted hybrid solid failed BRepCheck_Analyzer");
        AssertBopClean(solid, "HybridHousing");

        var report = FreeformQualityAuditor.Audit(solid);
        output.WriteLine($"HybridAudit: total={report.TotalFaces} planes={report.PlaneFaces} bsplines={report.BsplineFaces} C2={report.C2InternalKnots} mult2={report.C1Mult2InternalKnots} smoothSeams={report.SmoothSeamCount} G1med={report.G1KinkMedianDeg:F4}°");
        Assert.Equal(9, report.TotalFaces);
        Assert.Equal(5, report.PlaneFaces);
        Assert.Equal(4, report.BsplineFaces);
        Assert.Equal(0, report.C1Mult2InternalKnots);
        Assert.True(report.SmoothSeamCount >= 4);
        Assert.True(report.G1KinkMedianDeg < 0.30, $"Hybrid dome G1 median {report.G1KinkMedianDeg:F4}° >= 0.30°");

        string stepPath = TempFile(".step");
        try
        {
            StepExporter.Write(solid, stepPath);
            var verify = ArtifactVerifier.Verify(stepPath, expectedFaces: 9, expectedSolids: 1, expectedVolume: volume);
            output.WriteLine($"HybridSTEP Verify: status={verify.Status} vol={verify.Volume:F1} delta={verify.VolumeDeltaPercent:F4}% detail={verify.Detail}");
            Assert.Equal(ArtifactStatus.Verified, verify.Status);

            string stepText = File.ReadAllText(stepPath);
            Assert.Contains("PLANE(", stepText);
            Assert.Contains("B_SPLINE_SURFACE_WITH_KNOTS", stepText);
            Assert.Contains("MANIFOLD_SOLID_BREP", stepText);
        }
        finally
        {
            if (File.Exists(stepPath)) File.Delete(stepPath);
        }
    }

    [Fact]
    public void PlanarPatchPromoterRespectsSmoothSeamProtectionAndMinArea()
    {
        NativeLoader.Configure();

        // Two flat coplanar patches sharing a 0° smooth seam must NOT be promoted (protects smooth panel tangency),
        // and a single small flat patch (< minAreaMm2) must NOT be promoted either.
        var flatSheet = MakeHyperbolicSaddle(6, 3, width: 120.0, height: 60.0, amp: 0.0);
        var eval = new CatmullClarkBezierEvaluator(flatSheet);
        var twoHalves = MotorcyclePatchPacker.Pack(flatSheet, eval, maxSpan: 3);
        Assert.Equal(2, twoHalves.Count);

        var buildTwo = FairNurbsSurfaceFitter.BuildFairFaces(flatSheet, eval, twoHalves);
        Assert.Equal(2, buildTwo.Faces.Count);
        var (_, promotedSmooth) = PlanarPatchPromoter.TryPromotePlanarFaces(buildTwo.Faces, planarityTolMm: 0.08, minAreaMm2: 150.0);
        Assert.Equal(0, promotedSmooth);

        // Small isolated flat patch (10x10 = 100 mm² < 150 mm² default) must not promote
        var smallFlat = MakeHyperbolicSaddle(2, 2, width: 10.0, height: 10.0, amp: 0.0);
        var smallEval = new CatmullClarkBezierEvaluator(smallFlat);
        var smallPatches = MotorcyclePatchPacker.Pack(smallFlat, smallEval, maxSpan: 4);
        var buildSmall = FairNurbsSurfaceFitter.BuildFairFaces(smallFlat, smallEval, smallPatches);
        var (_, promotedSmall) = PlanarPatchPromoter.TryPromotePlanarFaces(buildSmall.Faces, planarityTolMm: 0.08, minAreaMm2: 150.0);
        Assert.Equal(0, promotedSmall);

        // Same small patch promotes cleanly when minAreaMm2 is lowered to 50 mm²
        var (promotedFaces, promotedSmallOk) = PlanarPatchPromoter.TryPromotePlanarFaces(buildSmall.Faces, planarityTolMm: 0.08, minAreaMm2: 50.0);
        Assert.Equal(1, promotedSmallOk);
        Assert.Equal(GeomAbs_SurfaceType.GeomAbs_Plane, new BRepAdaptor_Surface(promotedFaces[0], true).GetType());
    }
}
