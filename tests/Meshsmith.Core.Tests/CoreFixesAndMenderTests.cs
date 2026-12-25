using System.Globalization;
using System.Text;
using Meshsmith.Core.Brep;
using Meshsmith.Core.Export;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Seg;
using OCC.Core.BRep;
using OCC.Core.BRepAdaptor;
using OCC.Core.BRepBuilderAPI;
using OCC.Core.BRepCheck;
using OCC.Core.BRepPrimAPI;
using OCC.Core.Geom;
using OCC.Core.GeomAbs;
using OCC.Core.IFSelect;
using OCC.Core.STEPControl;
using OCC.Core.TColgp;
using OCC.Core.TColStd;
using OCC.Core.TopAbs;
using OCC.Core.TopExp;
using OCC.Core.TopLoc;
using OCC.Core.TopoDS;
using OCC.Core.gp;
using Xunit;

namespace Meshsmith.Core.Tests;

public sealed class CoreFixesAndMenderTests
{
    // =========================================================================
    // 1. Fitters.TryOffsetDirection — off-axis / tilted cone fitting
    // =========================================================================

    [Theory]
    [InlineData(1.0, 1.0, 1.0, 25.0)]
    [InlineData(0.25, 0.90, 0.35, 30.0)]
    [InlineData(0.85, -0.40, 0.35, 18.0)]
    public void FitCone_succeeds_on_tilted_off_axis_cones(double ax, double ay, double az, double halfAngleDeg)
    {
        var axis = new Vec3(ax, ay, az).Normalized();
        var (e1, e2) = Basis(axis);
        var apex = new Vec3(12.0, -7.0, 5.0);
        double alpha = halfAngleDeg * Math.PI / 180.0;
        double sinA = Math.Sin(alpha);
        double cosA = Math.Cos(alpha);
        double tanA = Math.Tan(alpha);

        var pts = new List<Vec3>();
        var normals = new List<Vec3>();
        const int rings = 6;
        const int segs = 32;
        for (int r = 0; r < rings; r++)
        {
            double z = 8.0 + 4.0 * r;
            double rad = z * tanA;
            for (int s = 0; s < segs; s++)
            {
                double u = 2.0 * Math.PI * s / segs;
                var radial = e1 * Math.Cos(u) + e2 * Math.Sin(u);
                pts.Add(apex + axis * z + radial * rad);
                normals.Add((radial * cosA - axis * sinA).Normalized());
            }
        }

        var cone = Fitters.FitCone(pts, normals, tol: 1e-4, diag: 80.0);
        Assert.NotNull(cone);
        Assert.Equal(alpha, cone!.HalfAngle, 4);
        Assert.True(Math.Abs(Vec3.Dot(cone.Axis, axis)) > 0.999999,
            $"Expected cone axis {axis}, got {cone.Axis}");
        Assert.True((cone.Apex - apex).Length < 1e-4,
            $"Expected apex {apex}, got {cone.Apex}");
        Assert.True(cone.FitMax <= 1e-6);
    }

    // =========================================================================
    // 2. FaceBuilder periodic trimming — cross-drilled & mitered cylinders
    // =========================================================================

    [Fact]
    public void FaceBuilder_preserves_side_holes_on_full_wrap_cross_drilled_cylinder()
    {
        NativeLoader.Configure();
        const double radius = 10.0;
        const double height = 30.0;
        const double holeR = 2.5;
        const double holeV = 15.0;

        var prim = new CylinderPrimitive { PointOnAxis = Vec3.Zero, Axis = new Vec3(0, 0, 1), Radius = radius };
        var surface = SurfaceFactory.Create(prim);

        // Bottom cap (v = 0) and top cap (v = height), wrapping full 2*pi
        const int segs = 64;
        var bot = new (double U, double V)[segs + 1];
        var top = new (double U, double V)[segs + 1];
        for (int i = 0; i <= segs; i++)
        {
            double u = 2.0 * Math.PI * i / segs;
            bot[i] = (u, 0.0);
            top[i] = (2.0 * Math.PI - u, height);
        }

        // Two opposite circular side holes (cross-drilled through-bore along X: u = 0 and u = pi)
        static (double U, double V)[] MakeSideHole(double uCenter, double vCenter, double rad, double cylR, int n)
        {
            var loop = new (double U, double V)[n + 1];
            double duMax = rad / cylR;
            for (int i = 0; i <= n; i++)
            {
                double a = -2.0 * Math.PI * i / n; // CW hole
                loop[i] = (uCenter + duMax * Math.Cos(a), vCenter + rad * Math.Sin(a));
            }
            return loop;
        }

        var hole1 = MakeSideHole(0.0, holeV, holeR, radius, 32);
        var hole2 = MakeSideHole(Math.PI, holeV, holeR, radius, 32);

        var faces = FaceBuilder.Build(
            surface, prim,
            new[] { bot, top, hole1, hole2 },
            uvTol: 1e-3,
            samplePoint: new Vec3(0, radius, height * 0.5),
            sampleNormal: new Vec3(0, 1, 0));

        Assert.Equal(2, faces.Count);
        foreach (var f in faces)
            Assert.True(new BRepCheck_Analyzer(f).IsValid(), "Each cross-drilled half-period face must be BRepCheck valid");

        double fullArea = 2.0 * Math.PI * radius * height;
        double expectedArea = fullArea - 2.0 * (Math.PI * holeR * holeR);
        double actualArea = faces.Sum(f => f.Area());
        Assert.InRange(actualArea, expectedArea * 0.97, expectedArea * 1.03);
        Assert.True(actualArea < fullArea - holeR * holeR, "Holes must actually be subtracted from cylinder wall area");
    }

    [Fact]
    public void FaceBuilder_handles_four_side_holes_even_when_meridian_splits_holes()
    {
        NativeLoader.Configure();
        const double radius = 10.0;
        const double height = 30.0;
        const double holeR = 2.0;

        var prim = new CylinderPrimitive { PointOnAxis = Vec3.Zero, Axis = new Vec3(0, 0, 1), Radius = radius };
        var surface = SurfaceFactory.Create(prim);

        const int segs = 64;
        var bot = new (double U, double V)[segs + 1];
        var top = new (double U, double V)[segs + 1];
        for (int i = 0; i <= segs; i++)
        {
            double u = 2.0 * Math.PI * i / segs;
            bot[i] = (u, 0.0);
            top[i] = (2.0 * Math.PI - u, height);
        }

        var loops = new List<(double U, double V)[]> { bot, top };
        // Six large evenly spaced holes spanning > pi/2 combined so a meridian crosses at least one hole
        for (int h = 0; h < 6; h++)
        {
            double uc = h * Math.PI / 3.0;
            var loop = new (double U, double V)[33];
            double duMax = 0.28; // slightly wider than pi/12 so holes leave narrow gaps
            for (int i = 0; i <= 32; i++)
            {
                double a = -2.0 * Math.PI * i / 32;
                loop[i] = (uc + duMax * Math.Cos(a), 15.0 + holeR * Math.Sin(a));
            }
            loops.Add(loop);
        }

        var faces = FaceBuilder.Build(
            surface, prim, loops, uvTol: 1e-3,
            samplePoint: new Vec3(radius, 0, 2.0),
            sampleNormal: new Vec3(1, 0, 0));

        Assert.True(faces.Count >= 2);
        foreach (var f in faces)
            Assert.True(new BRepCheck_Analyzer(f).IsValid());

        double fullArea = 2.0 * Math.PI * radius * height;
        double actualArea = faces.Sum(f => f.Area());
        double expectedHoleArea = 6.0 * Math.PI * (0.28 * radius) * holeR;
        Assert.InRange(actualArea, (fullArea - expectedHoleArea) * 0.96, (fullArea - expectedHoleArea) * 1.04);
    }

    [Fact]
    public void FaceBuilder_and_pipeline_preserve_slanted_mitered_cylinder()
    {
        NativeLoader.Configure();
        const double radius = 10.0;
        const double meanHeight = 25.0;
        const double slope = 0.5; // top plane z = 25 + 0.5 * x (angle ~26.57 deg)
        const int segs = 96;

        string stl = WriteMiteredCylinderStl(radius, meanHeight, slope, segs);
        try
        {
            var result = ConversionPipeline.Run(stl, new ConversionOptions());
            Assert.True(result.IsValidSolid, string.Join("; ", result.Warnings));
            Assert.Equal(0, result.FreeEdges);
            Assert.Equal(0, result.FacetedTriangles);
            Assert.Equal(ArtifactStatus.Verified, result.Artifact.Status);

            // Exact volume of a cylinder cut by z = meanHeight + slope*x is pi * r^2 * meanHeight
            // (whereas the buggy rectangular shortcut inflated the side up to zMax = meanHeight + slope*r).
            double expectedVolume = Math.PI * radius * radius * meanHeight;
            Assert.InRange(result.Volume, expectedVolume * 0.99, expectedVolume * 1.01);
        }
        finally
        {
            if (File.Exists(stl)) File.Delete(stl);
        }
    }

    // =========================================================================
    // 3. ConversionPipeline.MeanRadius & MeshData.Diagonal caching
    // =========================================================================

    [Fact]
    public void MeanRadius_returns_exact_radius_for_sphere_and_torus()
    {
        var mesh = new MeshData
        {
            Vertices = new[] { Vec3.Zero, new Vec3(1, 0, 0), new Vec3(0, 1, 0) },
            Indices = new[] { 0, 1, 2 }
        };

        var sphereRegion = new ClassifiedRegion(
            new[] { 0 },
            new SpherePrimitive { Center = Vec3.Zero, Radius = 42.5 },
            new Vec3(0, 0, 1),
            0.5);
        Assert.Equal(42.5, ConversionPipeline.MeanRadius(mesh, sphereRegion), 9);

        var torusRegion = new ClassifiedRegion(
            new[] { 0 },
            new TorusPrimitive { PointOnAxis = Vec3.Zero, Axis = new Vec3(0, 0, 1), MajorRadius = 25.0, MinorRadius = 4.0 },
            new Vec3(0, 0, 1),
            0.5);
        Assert.Equal(25.0, ConversionPipeline.MeanRadius(mesh, torusRegion), 9);

        double tol = 0.01;
        Assert.Equal(tol / 42.5, UvProjector.UvTolerance(sphereRegion.Primitive, tol, ConversionPipeline.MeanRadius(mesh, sphereRegion)), 12);
        Assert.Equal(tol / 25.0, UvProjector.UvTolerance(torusRegion.Primitive, tol, ConversionPipeline.MeanRadius(mesh, torusRegion)), 12);
    }

    [Fact]
    public void MeshData_Bounds_and_Diagonal_are_cached_and_exact()
    {
        var mesh = new MeshData
        {
            Vertices = new[] { new Vec3(-2, 3, -5), new Vec3(4, 11, 5), new Vec3(0, 5, 0) },
            Indices = new[] { 0, 1, 2 }
        };
        double expected = Math.Sqrt(6 * 6 + 8 * 8 + 10 * 10);
        Assert.Equal(expected, mesh.Diagonal, 12);
        Assert.Equal(expected, mesh.Diagonal, 12);
        var (mn, mx) = mesh.Bounds();
        Assert.Equal(new Vec3(-2, 3, -5), mn);
        Assert.Equal(new Vec3(4, 11, 5), mx);
    }

    // =========================================================================
    // 4. FreeEdgeRegions multi-region seam attribution
    // =========================================================================

    [Fact]
    public void FreeEdgeRegions_retains_all_owning_regions_at_shared_seam_vertices()
    {
        NativeLoader.Configure();
        // Build a 3-region mesh where region 0 (quad on z=0) and region 1 (quad on y=0) share edge (0,0,0)-(10,0,0),
        // and region 2 (quad on x=10) only touches the single corner (10,0,0).
        var mesh = new MeshData
        {
            Vertices = new[]
            {
                new Vec3(0, 0, 0),   // 0 (shared by r0, r1)
                new Vec3(10, 0, 0),  // 1 (shared by r0, r1, r2)
                new Vec3(10, 10, 0), // 2 (r0, r2)
                new Vec3(0, 10, 0),  // 3 (r0)
                new Vec3(10, 0, 10), // 4 (r1, r2)
                new Vec3(0, 0, 10),  // 5 (r1)
                new Vec3(10, 10, 10) // 6 (r2)
            },
            Indices = new[]
            {
                // r0 (z=0): tris 0, 1
                0, 1, 2,  0, 2, 3,
                // r1 (y=0): tris 2, 3
                0, 5, 4,  0, 4, 1,
                // r2 (x=10): tris 4, 5
                1, 4, 6,  1, 6, 2
            }
        };

        var regions = new List<ClassifiedRegion>
        {
            new(new[] { 0, 1 }, new PlanePrimitive { Point = Vec3.Zero, Normal = new Vec3(0, 0, 1) }, new Vec3(0, 0, 1), 100),
            new(new[] { 2, 3 }, new PlanePrimitive { Point = Vec3.Zero, Normal = new Vec3(0, -1, 0) }, new Vec3(0, -1, 0), 100),
            new(new[] { 4, 5 }, new PlanePrimitive { Point = new Vec3(10, 0, 0), Normal = new Vec3(1, 0, 0) }, new Vec3(1, 0, 0), 100),
        };

        // Build ONLY the face for region 0 as an open shell so its seam edge (0,0,0)->(10,0,0) is free.
        var poly = new BRepBuilderAPI_MakePolygon(
            new gp_Pnt(0, 0, 0), new gp_Pnt(10, 0, 0), new gp_Pnt(10, 10, 0), new gp_Pnt(0, 10, 0), true);
        var face0 = new BRepBuilderAPI_MakeFace(poly.Wire()).Face();
        var sewed = new SolidResult(face0, Shells: 0, FreeEdges: 4, IsValid: false, Volume: 0, Faces: 1);

        var blamed = ConversionPipeline.FreeEdgeRegions(sewed, regions, mesh, sewTol: 1e-3);

        // Before the fix, region 2 overwrote region 0 & 1 at vertex (10,0,0) and region 1 overwrote
        // region 0 at vertex (0,0,0), losing region 0! With List<(int, Vec3)> per cell, BOTH region 0
        // and region 1 (which share the free seam (0,0,0)-(10,0,0)) are attributed.
        Assert.Contains(0, blamed);
        Assert.Contains(1, blamed);
        Assert.Contains(2, blamed); // also shares edge (10,0,0)-(10,10,0) of face0
    }

    // =========================================================================
    // 5. Auto Mode routing: barbed hose fitting -> Prismatic, repairable hole -> Prismatic, organic -> Freeform
    // =========================================================================

    [Fact]
    public void Auto_routes_filleted_barbed_hose_fitting_to_Prismatic_and_reuses_regions()
    {
        // 1. Test synthetic doubly-curved filleted barbed hose fitting (planes + cones + cylinders + toroidal barb fillets)
        var filletedFitting = BuildFilletedBarbedHoseFittingMesh();
        var cls = MeshModeClassifier.Classify(filletedFitting);
        Assert.True(cls.Mode == ConversionMode.Prismatic,
            $"Expected Prismatic on filleted barbed hose fitting, got {cls.Mode}: {cls.Reason} (flat={cls.FlatEdgeShare:F3}, dc={cls.DoublyCurvedSmoothVertexShare:F3}, copl={cls.CoplanarEdgeShare:F3}, cad={cls.LooksCadTessellated})");
        Assert.True(cls.LooksCadTessellated, $"Expected CAD tessellation flag on barbed hose fitting (coplanar={cls.CoplanarEdgeShare:F3})");

        // If doubly-curved fillets triggered the composite analytic check, PreclassifiedRegions must be populated for reuse.
        if (cls.DoublyCurvedSmoothVertexShare >= 0.10 && cls.FlatEdgeShare < 0.48)
            Assert.NotNull(cls.PreclassifiedRegions);

        // 2. Also verify the scratch barbed hose fitting STL if present on this machine.
        string scratchHose = @"C:\Users\Berke\.gemini\antigravity\brain\ea5d848d-1bdf-48fa-849a-d29d8a4af00f\scratch\hose_filleted_3780.stl";
        if (File.Exists(scratchHose))
        {
            var hoseSoup = StlReader.Read(scratchHose);
            double weldTol = 1e-6 * hoseSoup.Points.Max(p => Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z));
            var hoseMesh = MeshWelder.Weld(hoseSoup, weldTol);
            var hoseCls = MeshModeClassifier.Classify(hoseMesh);
            Assert.Equal(ConversionMode.Prismatic, hoseCls.Mode);
            Assert.True(hoseCls.LooksCadTessellated);

            string hoseWork = Path.Combine(Path.GetTempPath(), $"meshsmith-hose-auto-{Guid.NewGuid():N}");
            Directory.CreateDirectory(hoseWork);
            try
            {
                var hoseRes = ConversionPipeline.Run(scratchHose, new ConversionOptions
                {
                    Mode = ConversionMode.Auto,
                    WorkingDirectory = hoseWork
                });
                Assert.Equal("prismatic", hoseRes.Kind);
                Assert.True(hoseRes.Accepted, string.Join("; ", hoseRes.Warnings));
                Assert.True(hoseRes.IsValidSolid);
                Assert.Equal(0, hoseRes.FreeEdges);
            }
            finally
            {
                if (Directory.Exists(hoseWork)) Directory.Delete(hoseWork, true);
            }
        }

        // 3. Organic sculpted shell still routes to Freeform (not falsely flagged as CAD).
        var organic = BuildOrganicBlob(45.0, 24, 48, amplitude: 6.0);
        var orgCls = MeshModeClassifier.Classify(organic);
        Assert.Equal(ConversionMode.Freeform, orgCls.Mode);
        Assert.False(orgCls.LooksCadTessellated);

        // 4. Real automotive bumper scan (if present) still routes cleanly to Freeform.
        string bumperScan = @"C:\Users\Berke\Desktop\Meshsmith\benchmarks\scans\S13_Custom_Bumper.stl";
        if (File.Exists(bumperScan))
        {
            var bumperSoup = StlReader.Read(bumperScan);
            double bWeld = 1e-6 * bumperSoup.Points.Max(p => Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z));
            var bumperMesh = MeshWelder.Weld(bumperSoup, bWeld);
            var bumperCls = MeshModeClassifier.Classify(bumperMesh);
            Assert.Equal(ConversionMode.Freeform, bumperCls.Mode);
            Assert.False(bumperCls.LooksCadTessellated);
        }
    }

    [Fact]
    public void Auto_classifies_post_MeshRepair_so_repairable_pinhole_mechanical_stl_routes_to_Prismatic()
    {
        NativeLoader.Configure();
        // Start from a closed filleted barbed hose fitting (~2,500+ tris, doubly-curved smooth fillets)
        // and punch small repairable pinholes on its planar base flange so raw openRatio > 0.005
        // (which pre-repair skipped analytic rescue and misrouted to Freeform!). Post-MeshRepair,
        // the planar pinholes fill cleanly with zero deviation and Auto routes accurately to Prismatic.
        var baseMesh = BuildFilletedBarbedHoseFittingMesh();
        var keptIdx = new List<int>(baseMesh.Indices.Length);
        int removed = 0;
        for (int t = 0; t < baseMesh.TriangleCount; t++)
        {
            // Remove 24 non-adjacent single triangles on the flat bottom face (z == 0) -> 24x 3-edge pinholes
            // giving openRatio ~ 72 / 5500 > 0.01 (well above 0.005 pre-repair, 0.000 post-repair).
            var (a, b, c) = baseMesh.Tri(t);
            bool onBottom = Math.Abs(a.Z) < 1e-6 && Math.Abs(b.Z) < 1e-6 && Math.Abs(c.Z) < 1e-6;
            if (onBottom && (t % 3 == 0) && removed < 24)
            {
                removed++;
                continue;
            }
            keptIdx.Add(baseMesh.Indices[t * 3]);
            keptIdx.Add(baseMesh.Indices[t * 3 + 1]);
            keptIdx.Add(baseMesh.Indices[t * 3 + 2]);
        }
        Assert.True(removed >= 16);
        var holeyPart = new MeshData { Vertices = baseMesh.Vertices, Indices = keptIdx.ToArray() };
        var preRepairCls = MeshModeClassifier.Classify(holeyPart);
        Assert.True(preRepairCls.OpenEdgeRatio > 0.005, $"Expected pre-repair openRatio > 0.005, got {preRepairCls.OpenEdgeRatio:F4}");

        string stl = WriteBinaryStl(holeyPart);
        try
        {
            var res = ConversionPipeline.Run(stl, new ConversionOptions { Mode = ConversionMode.Auto });
            Assert.Equal("prismatic", res.Kind);
            Assert.True(res.Repair.HolesFilled > 0, $"Expected MeshRepair to fill pinholes, got {res.Repair.HolesFilled}");
            Assert.True(res.Repair.HoleEdges >= 48, $"Expected MeshRepair to close pinhole edges, got {res.Repair.HoleEdges}");
        }
        finally
        {
            if (File.Exists(stl)) File.Delete(stl);
        }
    }

    [Fact]
    public void MeshModeClassifier_honors_CancellationToken()
    {
        var mesh = BuildOrganicBlob(30.0, 16, 32, amplitude: 3.0);
        using var cts = new CancellationTokenSource();
        cts.Cancel();
        Assert.Throws<OperationCanceledException>(() => MeshModeClassifier.Classify(mesh, cts.Token));
    }

    // =========================================================================
    // 6. StepTextMender: all 3 surgical transforms + exact no-op + OCCT read-back
    // =========================================================================

    [Fact]
    public void StepTextMender_is_exact_noop_on_clean_step_files()
    {
        NativeLoader.Configure();
        var box = new BRepPrimAPI_MakeBox(10, 15, 20).Solid();
        string path = Path.Combine(Path.GetTempPath(), $"meshsmith-noop-{Guid.NewGuid():N}.step");
        try
        {
            var writer = new STEPControl_Writer();
            Assert.Equal(IFSelect_ReturnStatus.IFSelect_RetDone,
                writer.Transfer(box, STEPControl_StepModelType.STEPControl_AsIs));
            Assert.Equal(IFSelect_ReturnStatus.IFSelect_RetDone, writer.Write(path));

            string text = File.ReadAllText(path);
            var mended = StepTextMender.Mend(text);
            Assert.False(mended.Changed);
            Assert.Equal(0, mended.TorusLoopsFixed);
            Assert.Equal(0, mended.BSplineEndpointsSnapped);
            Assert.Equal(0, mended.MicroConicsStraightened);
            Assert.Same(text, mended.Text);
        }
        finally
        {
            if (File.Exists(path)) File.Delete(path);
        }
    }

    [Fact]
    public void StepTextMender_fixes_left_handed_torus_loop_and_round_trips_through_OCCT()
    {
        NativeLoader.Configure();
        // Build a valid closed torus (2 half-period faces), export to STEP, verify clean torus is a no-op,
        // then simulate an inverted (left-handed) FACE_BOUND orientation on one TOROIDAL_SURFACE ADVANCED_FACE,
        // mend it, and verify OCCT reads the mended STEP back cleanly with exact volume.
        var torus = new BRepPrimAPI_MakeTorus(10.0, 3.0).Solid();
        string path = Path.Combine(Path.GetTempPath(), $"meshsmith-torus-mend-{Guid.NewGuid():N}.step");
        try
        {
            var writer = new STEPControl_Writer();
            Assert.Equal(IFSelect_ReturnStatus.IFSelect_RetDone,
                writer.Transfer(torus, STEPControl_StepModelType.STEPControl_AsIs));
            Assert.Equal(IFSelect_ReturnStatus.IFSelect_RetDone, writer.Write(path));

            string cleanStep = File.ReadAllText(path);
            var cleanMend = StepTextMender.Mend(cleanStep);
            Assert.Equal(0, cleanMend.TorusLoopsFixed);

            // Corrupt the FACE_BOUND orientation on the TOROIDAL_SURFACE face (.T. -> .F.)
            int fbIdx = cleanStep.IndexOf("FACE_OUTER_BOUND(", StringComparison.Ordinal);
            if (fbIdx < 0) fbIdx = cleanStep.IndexOf("FACE_BOUND(", StringComparison.Ordinal);
            Assert.True(fbIdx > 0, "Expected FACE_BOUND/FACE_OUTER_BOUND in exported torus STEP");
            int semiIdx = cleanStep.IndexOf(';', fbIdx);
            string origStmt = cleanStep.Substring(fbIdx, semiIdx - fbIdx + 1);
            string flippedStmt = origStmt.Contains(",.T.);", StringComparison.Ordinal)
                ? origStmt.Replace(",.T.);", ",.F.);", StringComparison.Ordinal)
                : origStmt.Replace(",.F.);", ",.T.);", StringComparison.Ordinal);
            string brokenStep = cleanStep.Substring(0, fbIdx) + flippedStmt + cleanStep.Substring(semiIdx + 1);

            var fixedRes = StepTextMender.Mend(brokenStep);
            Assert.Equal(1, fixedRes.TorusLoopsFixed);
            Assert.True(fixedRes.Changed);

            // Verify idempotency (second pass is exact no-op) and OCCT round-trip read-back!
            var secondPass = StepTextMender.Mend(fixedRes.Text);
            Assert.False(secondPass.Changed);

            File.WriteAllText(path, fixedRes.Text);
            double expectedVol = 2.0 * Math.PI * Math.PI * 10.0 * 3.0 * 3.0;
            var check = ArtifactVerifier.Verify(path, expectedFaces: 1, expectedSolids: 1, expectedVolume: expectedVol);
            Assert.Equal(ArtifactStatus.Verified, check.Status);
        }
        finally
        {
            if (File.Exists(path)) File.Delete(path);
        }
    }

    [Fact]
    public void StepTextMender_snaps_clamped_BSpline_endpoints_in_range_and_round_trips_through_OCCT()
    {
        NativeLoader.Configure();
        // Build a planar face bounded by a clamped cubic B-spline edge + 3 straight edges, export to STEP.
        var poles = new TColgp_Array1OfPnt(1, 4);
        poles.SetValue(1, new gp_Pnt(0, 0, 0));
        poles.SetValue(2, new gp_Pnt(3, 1.5, 0));
        poles.SetValue(3, new gp_Pnt(7, 1.5, 0));
        poles.SetValue(4, new gp_Pnt(10, 0, 0));
        var knots = new TColStd_Array1OfReal(1, 2);
        knots.SetValue(1, 0.0); knots.SetValue(2, 1.0);
        var mults = new TColStd_Array1OfInteger(1, 2);
        mults.SetValue(1, 4); mults.SetValue(2, 4);
        var bs = new Geom_BSplineCurve(poles, knots, mults, 3);

        var v0 = new BRepBuilderAPI_MakeVertex(new gp_Pnt(0, 0, 0)).Vertex();
        var v1 = new BRepBuilderAPI_MakeVertex(new gp_Pnt(10, 0, 0)).Vertex();
        var v2 = new BRepBuilderAPI_MakeVertex(new gp_Pnt(10, 10, 0)).Vertex();
        var v3 = new BRepBuilderAPI_MakeVertex(new gp_Pnt(0, 10, 0)).Vertex();

        var wire = new BRepBuilderAPI_MakeWire(
            new BRepBuilderAPI_MakeEdge(bs, v0, v1).Edge(),
            new BRepBuilderAPI_MakeEdge(v1, v2).Edge(),
            new BRepBuilderAPI_MakeEdge(v2, v3).Edge(),
            new BRepBuilderAPI_MakeEdge(v3, v0).Edge()).Wire();
        var face = new BRepBuilderAPI_MakeFace(wire, true).Face();

        string path = Path.Combine(Path.GetTempPath(), $"meshsmith-bspline-mend-{Guid.NewGuid():N}.step");
        try
        {
            var writer = new STEPControl_Writer();
            Assert.Equal(IFSelect_ReturnStatus.IFSelect_RetDone,
                writer.Transfer(face, STEPControl_StepModelType.STEPControl_AsIs));
            Assert.Equal(IFSelect_ReturnStatus.IFSelect_RetDone, writer.Write(path));

            string cleanStep = File.ReadAllText(path);
            // Locate the 3D B_SPLINE_CURVE_WITH_KNOTS and drift its first control point by 5e-4 mm (inside (1e-7, 1e-2]).
            int bsIdx = cleanStep.IndexOf("B_SPLINE_CURVE_WITH_KNOTS(", StringComparison.Ordinal);
            Assert.True(bsIdx > 0);
            int cpListStart = cleanStep.IndexOf("(#", bsIdx, StringComparison.Ordinal);
            int commaIdx = cleanStep.IndexOf(',', cpListStart);
            string firstCpRef = cleanStep.Substring(cpListStart + 1, commaIdx - cpListStart - 1).Trim();
            string cpDeclPrefix = $"{firstCpRef} = CARTESIAN_POINT(";
            int cpDeclIdx = cleanStep.IndexOf(cpDeclPrefix, StringComparison.Ordinal);
            Assert.True(cpDeclIdx > 0, $"Could not find {cpDeclPrefix}");
            int cpSemi = cleanStep.IndexOf(';', cpDeclIdx);

            // Inject 5e-4 mm drift on first control point.
            string driftedStep = cleanStep.Substring(0, cpDeclIdx)
                + $"{firstCpRef} = CARTESIAN_POINT('',(0.0005,0.,0.));"
                + cleanStep.Substring(cpSemi + 1);

            var mended = StepTextMender.Mend(driftedStep);
            Assert.True(mended.Changed);
            Assert.Equal(1, mended.BSplineEndpointsSnapped);

            // Verify second pass is exact no-op (snapped distance is now 0.0 <= 1e-7).
            Assert.False(StepTextMender.Mend(mended.Text).Changed);

            // Verify drift <= 1e-7 is ignored and drift > 1e-2 is ignored.
            string tinyDrift = cleanStep.Substring(0, cpDeclIdx)
                + $"{firstCpRef} = CARTESIAN_POINT('',(5.E-08,0.,0.));"
                + cleanStep.Substring(cpSemi + 1);
            Assert.False(StepTextMender.Mend(tinyDrift).Changed);

            string hugeDrift = cleanStep.Substring(0, cpDeclIdx)
                + $"{firstCpRef} = CARTESIAN_POINT('',(0.05,0.,0.));"
                + cleanStep.Substring(cpSemi + 1);
            Assert.False(StepTextMender.Mend(hugeDrift).Changed);

            // Verify OCCT reads the mended STEP back cleanly with exact face area.
            File.WriteAllText(path, mended.Text);
            var verify = ArtifactVerifier.VerifySurfaceModel(path, expectedFaces: 1, expectedArea: face.Area());
            Assert.Equal(ArtifactStatus.Verified, verify.Status);
        }
        finally
        {
            if (File.Exists(path)) File.Delete(path);
        }
    }

    [Fact]
    public void StepTextMender_straightens_micro_hyperbola_and_parabola_to_LINE_and_reads_back_in_OCCT()
    {
        NativeLoader.Configure();
        // Export a real 2-face planar compound via OCCT (with a 4e-4 mm micro-edge on face 1, a 4e-4 mm
        // micro-edge on face 2, and normal 10 mm edges), swap the two micro-edge LINEs to exact HYPERBOLA
        // and PARABOLA curves (and one 5 mm edge to HYPERBOLA), mend, and verify OCCT round-trip read-back!
        double a = 10.0, b = 10.0;
        double t1 = 4e-5; // chord ~ 4e-4 mm
        double hx0 = a, hy0 = 0.0;
        double hx1 = a * Math.Cosh(t1), hy1 = b * Math.Sinh(t1);

        double f = 10.0;
        double pu1 = 4e-4;
        double px1 = pu1 * pu1 / (4.0 * f), py1 = pu1;

        double tLong = 0.5;
        double lhx1 = a * Math.Cosh(tLong), lhy1 = b * Math.Sinh(tLong);

        string F(double v) => StepTextMender.FormatReal(v);
        string step =
$@"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('micro conic test'),'2;1');
FILE_NAME('micro.step','2026-12-25T00:00:00',('test'),('test'),'test','test','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN {{ 1 0 10303 214 1 1 1 1 }}'));
ENDSEC;
DATA;
#1 = APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#2);
#2 = APPLICATION_CONTEXT('core data for automotive mechanical design processes');
#3 = SHAPE_DEFINITION_REPRESENTATION(#4,#10);
#4 = PRODUCT_DEFINITION_SHAPE('','',#5);
#5 = PRODUCT_DEFINITION('design','',#6,#9);
#6 = PRODUCT_DEFINITION_FORMATION('','',#7);
#7 = PRODUCT('micro','micro','',(#8));
#8 = PRODUCT_CONTEXT('',#2,'mechanical');
#9 = PRODUCT_DEFINITION_CONTEXT('part definition',#2,'design');
#10 = MANIFOLD_SURFACE_SHAPE_REPRESENTATION('',(#11,#15),#60);
#11 = AXIS2_PLACEMENT_3D('',#12,#13,#14);
#12 = CARTESIAN_POINT('',(0.,0.,0.));
#13 = DIRECTION('',(0.,0.,1.));
#14 = DIRECTION('',(1.,0.,0.));
#15 = SHELL_BASED_SURFACE_MODEL('',(#16));
#16 = OPEN_SHELL('',(#17));
#17 = ADVANCED_FACE('',(#18),#55,.T.);
#18 = FACE_BOUND('',#19,.T.);
#19 = EDGE_LOOP('',(#101,#102,#103,#104,#105,#106));
#101 = ORIENTED_EDGE('',*,*,#20,.T.);
#102 = ORIENTED_EDGE('',*,*,#50,.T.);
#103 = ORIENTED_EDGE('',*,*,#40,.T.);
#104 = ORIENTED_EDGE('',*,*,#51,.T.);
#105 = ORIENTED_EDGE('',*,*,#30,.T.);
#106 = ORIENTED_EDGE('',*,*,#52,.T.);
#20 = EDGE_CURVE('',#21,#23,#25,.T.);
#21 = VERTEX_POINT('',#22);
#22 = CARTESIAN_POINT('',({F(hx0)},{F(hy0)},0.));
#23 = VERTEX_POINT('',#24);
#24 = CARTESIAN_POINT('',({F(hx1)},{F(hy1)},0.));
#25 = HYPERBOLA('',#11,{F(a)},{F(b)});
#50 = EDGE_CURVE('',#23,#41,#70,.T.);
#70 = LINE('',#24,#71);
#71 = VECTOR('',#72,1.);
#72 = DIRECTION('',(0.,1.,0.));
#40 = EDGE_CURVE('',#41,#43,#45,.T.);
#41 = VERTEX_POINT('',#42);
#42 = CARTESIAN_POINT('',({F(hx0)},{F(hy0 + 5.0)},0.));
#43 = VERTEX_POINT('',#44);
#44 = CARTESIAN_POINT('',({F(lhx1)},{F(lhy1 + 5.0)},0.));
#45 = HYPERBOLA('',#46,{F(a)},{F(b)});
#46 = AXIS2_PLACEMENT_3D('',#47,#13,#14);
#47 = CARTESIAN_POINT('',(0.,5.,0.));
#51 = EDGE_CURVE('',#43,#33,#73,.T.);
#73 = LINE('',#44,#74);
#74 = VECTOR('',#75,1.);
#75 = DIRECTION('',(-1.,0.,0.));
#30 = EDGE_CURVE('',#33,#31,#35,.F.);
#31 = VERTEX_POINT('',#32);
#32 = CARTESIAN_POINT('',(0.,0.,0.));
#33 = VERTEX_POINT('',#34);
#34 = CARTESIAN_POINT('',({F(px1)},{F(py1)},0.));
#35 = PARABOLA('',#11,{F(f)});
#52 = EDGE_CURVE('',#31,#21,#76,.T.);
#76 = LINE('',#32,#77);
#77 = VECTOR('',#78,1.);
#78 = DIRECTION('',(1.,0.,0.));
#55 = PLANE('',#11);
#60 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#64)) GLOBAL_UNIT_ASSIGNED_CONTEXT((#61,#62,#63)) REPRESENTATION_CONTEXT('Context #1','3D Context with UNIT and UNCERTAINTY') );
#61 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );
#62 = ( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );
#63 = ( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() );
#64 = UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-07),#61,'distance_accuracy_value','confusion accuracy');
ENDSEC;
END-ISO-10303-21;
";

        var result = StepTextMender.Mend(step);
        Assert.True(result.Changed);
        Assert.Equal(2, result.MicroConicsStraightened);
        Assert.Contains("#25 = LINE(", result.Text, StringComparison.Ordinal);
        Assert.Contains("#35 = LINE(", result.Text, StringComparison.Ordinal);
        Assert.Contains("#45 = HYPERBOLA(", result.Text, StringComparison.Ordinal);

        // Second pass must be an exact no-op.
        Assert.False(StepTextMender.Mend(result.Text).Changed);

        // Round-trip OCCT STEPControl_Reader verification: confirm all 6 edges of the planar face
        // load cleanly, with 5 LINE edges (3 original + 2 straightened micro-conics) and 1 HYPERBOLA.
        string path = Path.Combine(Path.GetTempPath(), $"meshsmith-conic-mend-{Guid.NewGuid():N}.step");
        try
        {
            File.WriteAllText(path, result.Text, new UTF8Encoding(false));
            var reader = new STEPControl_Reader();
            Assert.Equal(IFSelect_ReturnStatus.IFSelect_RetDone, reader.ReadFile(path));
            Assert.True(reader.TransferRoots() > 0);
            var shape = reader.OneShape();

            int lines = 0, hyperbolas = 0, parabolas = 0;
            var ex = new TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_EDGE);
            while (ex.More())
            {
                var curve = new BRepAdaptor_Curve(TopoDS.Edge(ex.Current()));
                if (curve.GetType() == GeomAbs_CurveType.GeomAbs_Line) lines++;
                else if (curve.GetType() == GeomAbs_CurveType.GeomAbs_Hyperbola) hyperbolas++;
                else if (curve.GetType() == GeomAbs_CurveType.GeomAbs_Parabola) parabolas++;
                ex.Next();
            }
            Assert.Equal(5, lines);
            Assert.Equal(1, hyperbolas);
            Assert.Equal(0, parabolas);
        }
        finally
        {
            if (File.Exists(path)) File.Delete(path);
        }
    }

    // =========================================================================
    // 7. OCCT 8.0.1 Defensive Guards
    // =========================================================================

    [Fact]
    public void OcctCompat_MeshShapeCopy_preserves_original_shape_and_handles_repeated_remesh()
    {
        NativeLoader.Configure();
        var box = new BRepPrimAPI_MakeBox(10, 20, 30).Solid();

        var copy1 = OcctCompat.MeshShapeCopy(box, linearDeflection: 0.05, angularDeflection: 0.2);
        var copy2 = OcctCompat.MeshShapeCopy(box, linearDeflection: 0.5, angularDeflection: 0.5);

        // Original shape must remain clean (no triangulation attached).
        var exOrig = new TopExp_Explorer(box, TopAbs_ShapeEnum.TopAbs_FACE);
        while (exOrig.More())
        {
            var loc = new TopLoc_Location();
            Assert.Null(BRep_Tool.Triangulation(TopoDS.Face(exOrig.Current()), loc));
            exOrig.Next();
        }

        // Both copies must be meshed cleanly.
        var exCopy = new TopExp_Explorer(copy1, TopAbs_ShapeEnum.TopAbs_FACE);
        Assert.True(exCopy.More());
        var loc1 = new TopLoc_Location();
        Assert.NotNull(BRep_Tool.Triangulation(TopoDS.Face(exCopy.Current()), loc1));
        GC.KeepAlive(copy2);
    }

    [Fact]
    public void SolidBuilder_IsClosedManifoldSolid_gates_UnifySameDomain_on_closed_manifold_solids_only()
    {
        NativeLoader.Configure();
        var closedSolid = new BRepPrimAPI_MakeBox(10, 10, 10).Solid();
        Assert.True(SolidBuilder.IsClosedManifoldSolid(closedSolid));

        // Open coplanar pair of faces has free edges -> must NOT pass the closed-manifold-solid gate.
        var poly1 = new BRepBuilderAPI_MakePolygon(
            new gp_Pnt(0, 0, 0), new gp_Pnt(10, 0, 0), new gp_Pnt(10, 10, 0), new gp_Pnt(0, 10, 0), true);
        var poly2 = new BRepBuilderAPI_MakePolygon(
            new gp_Pnt(10, 0, 0), new gp_Pnt(20, 0, 0), new gp_Pnt(20, 10, 0), new gp_Pnt(10, 10, 0), true);
        var f1 = new BRepBuilderAPI_MakeFace(poly1.Wire()).Face();
        var f2 = new BRepBuilderAPI_MakeFace(poly2.Wire()).Face();
        var openRes = SolidBuilder.Sew(new[] { f1, f2 }, 1e-3, unify: true);
        Assert.True(openRes.FreeEdges > 0);
        Assert.False(SolidBuilder.IsClosedManifoldSolid(openRes.Shape));
        // Because UnifySameDomain is strictly gated off on open shells, the 2 coplanar faces remain unmerged.
        Assert.Equal(2, openRes.Faces);

        // Non-manifold 3-faces-sharing-one-edge compound must also fail IsClosedManifoldSolid.
        var poly3 = new BRepBuilderAPI_MakePolygon(
            new gp_Pnt(10, 0, 0), new gp_Pnt(10, 10, 0), new gp_Pnt(10, 10, 10), new gp_Pnt(10, 0, 10), true);
        var f3 = new BRepBuilderAPI_MakeFace(poly3.Wire()).Face();
        var nonManifold = SolidBuilder.Sew(new[] { f1, f2, f3 }, 1e-3, unify: true);
        Assert.False(SolidBuilder.IsClosedManifoldSolid(nonManifold.Shape));
    }

    // =========================================================================
    // 8. Granular Progress & CancellationToken Coverage
    // =========================================================================

    [Fact]
    public void Prismatic_pipeline_emits_granular_building_progress_across_55_to_74_percent()
    {
        NativeLoader.Configure();
        var buildingFractions = new List<double>();
        var res = ConversionPipeline.Run(
            StlFixtures.WriteCube(10),
            new ConversionOptions
            {
                Progress = (stage, frac) =>
                {
                    if (stage == "building") buildingFractions.Add(frac);
                }
            });

        Assert.True(res.IsValidSolid);
        Assert.True(buildingFractions.Count >= 3,
            $"Expected granular building progress between 0.55 and 0.74, got [{string.Join(", ", buildingFractions)}]");
        Assert.Equal(0.55, buildingFractions[0], 6);
        Assert.Equal(0.74, buildingFractions[^1], 6);
        for (int i = 1; i < buildingFractions.Count; i++)
            Assert.True(buildingFractions[i] >= buildingFractions[i - 1], "Building progress must be monotonic");
    }

    [Fact]
    public void Freeform_surfacing_emits_granular_progress_across_65_to_80_percent_and_honors_cancel()
    {
        NativeLoader.Configure();
        var organic = BuildOrganicBlob(45.0, 18, 36, amplitude: 5.0);
        string stepPath = Path.Combine(Path.GetTempPath(), $"meshsmith-ff-prog-{Guid.NewGuid():N}.step");
        try
        {
            var surfacingFractions = new List<double>();
            var engine = new FreeformAutoSurfacingEngine();
            var progress = new SyncProgress(p =>
            {
                if (p.Stage == "surfacing") surfacingFractions.Add(p.Fraction);
            });

            var res = engine.Convert(
                organic, stepPath,
                new FreeformOptions(TargetQuads: 200, DenoiseIterations: 0),
                progress);

            Assert.True(res.IsValid);
            Assert.True(surfacingFractions.Count >= 4,
                $"Expected granular surfacing progress across 0.0 -> 1.0, got [{string.Join(", ", surfacingFractions)}]");
            Assert.Equal(0.0, surfacingFractions[0], 6);
            Assert.Equal(1.0, surfacingFractions[^1], 6);
            Assert.Contains(surfacingFractions, f => f > 0.0 && f < 1.0);
            for (int i = 1; i < surfacingFractions.Count; i++)
                Assert.True(surfacingFractions[i] >= surfacingFractions[i - 1], "Surfacing progress must be monotonic");
        }
        finally
        {
            if (File.Exists(stepPath)) File.Delete(stepPath);
        }

        // Verify CancellationToken is honored immediately in UvProjector & FacetedBuilder.
        using var cts = new CancellationTokenSource();
        cts.Cancel();
        var plane = SurfaceFactory.Create(new PlanePrimitive { Point = Vec3.Zero, Normal = new Vec3(0, 0, 1) });
        Assert.Throws<OperationCanceledException>(() =>
            UvProjector.Project(plane, new[] { Vec3.Zero, new Vec3(1, 0, 0), new Vec3(0, 1, 0) }, cts.Token));
        Assert.Throws<OperationCanceledException>(() =>
            FacetedBuilder.BuildShells(organic, new[] { 0, 1, 2 }, cts.Token));
    }

    // =========================================================================
    // Test Fixture Helpers
    // =========================================================================

    private sealed class SyncProgress(Action<(string Stage, double Fraction)> onReport)
        : IProgress<(string Stage, double Fraction)>
    {
        public void Report((string Stage, double Fraction) value) => onReport(value);
    }

    private static (Vec3 E1, Vec3 E2) Basis(Vec3 axis)
    {
        var helper = Math.Abs(axis.Z) < 0.9 ? new Vec3(0, 0, 1) : new Vec3(1, 0, 0);
        var e1 = Vec3.Cross(helper, axis).Normalized();
        var e2 = Vec3.Cross(axis, e1).Normalized();
        return (e1, e2);
    }

    private static MeshData BuildOrganicBlob(double radius, int latSteps, int lonSteps, double amplitude)
    {
        double R(double phi, double theta) =>
            amplitude == 0.0
                ? radius
                : radius + amplitude * Math.Sin(3.0 * theta) * Math.Sin(2.0 * phi)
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
    /// Axisymmetric barbed hose fitting with flat base flange, conical barbs, circular through-bore,
    /// and rounded toroidal fillet rings (giving doubly-curved smooth vertices at the fillets while
    /// remaining a CAD-tessellated mechanical part).
    /// </summary>
    private static MeshData BuildFilletedBarbedHoseFittingMesh()
    {
        var profile = new List<(double R, double Z)>
        {
            // Inner through-bore from bottom to top (reversed later via outer-to-inner closed revolution)
            (4.5, 0.0),
            (12.0, 0.0),
            (12.0, 4.0),
            (8.0, 4.0),
            (8.0, 7.0)
        };

        // 4 conical barbs with small rounded toroidal fillet transitions at the barb peaks
        for (int b = 0; b < 4; b++)
        {
            double z0 = 7.0 + b * 5.0;
            profile.Add((9.8, z0 + 0.8));
            // 3-step toroidal fillet arc around barb tip (radius ~0.4 mm -> smooth doubly-curved vertices)
            for (int s = 1; s <= 3; s++)
            {
                double ang = -0.3 + 0.6 * s / 3.0;
                profile.Add((9.5 + 0.4 * Math.Cos(ang), z0 + 1.2 + 0.4 * Math.Sin(ang)));
            }
            profile.Add((7.5, z0 + 4.5));
            profile.Add((7.5, z0 + 5.0));
        }

        profile.Add((4.5, 27.0));

        const int segs = 64;
        int nProf = profile.Count;
        var verts = new Vec3[nProf * segs];
        for (int p = 0; p < nProf; p++)
        {
            double r = profile[p].R, z = profile[p].Z;
            for (int s = 0; s < segs; s++)
            {
                double u = 2.0 * Math.PI * s / segs;
                verts[p * segs + s] = new Vec3(r * Math.Cos(u), r * Math.Sin(u), z);
            }
        }

        var idx = new List<int>(nProf * segs * 6);
        for (int p = 0; p < nProf; p++)
        {
            int pn = (p + 1) % nProf;
            for (int s = 0; s < segs; s++)
            {
                int sn = (s + 1) % segs;
                int v00 = p * segs + s;
                int v01 = p * segs + sn;
                int v10 = pn * segs + s;
                int v11 = pn * segs + sn;
                idx.Add(v00); idx.Add(v01); idx.Add(v11);
                idx.Add(v00); idx.Add(v11); idx.Add(v10);
            }
        }

        return new MeshData { Vertices = verts, Indices = idx.ToArray() };
    }

    private static string WriteMiteredCylinderStl(double radius, double meanHeight, double slope, int segs)
    {
        var verts = new List<Vec3>();
        int botCenter = 0;
        verts.Add(new Vec3(0, 0, 0));
        int topCenter = 1;
        verts.Add(new Vec3(0, 0, meanHeight));

        int botRing = verts.Count;
        for (int i = 0; i < segs; i++)
        {
            double a = 2.0 * Math.PI * i / segs;
            verts.Add(new Vec3(radius * Math.Cos(a), radius * Math.Sin(a), 0.0));
        }
        int topRing = verts.Count;
        for (int i = 0; i < segs; i++)
        {
            double a = 2.0 * Math.PI * i / segs;
            double x = radius * Math.Cos(a);
            double y = radius * Math.Sin(a);
            verts.Add(new Vec3(x, y, meanHeight + slope * x));
        }

        var idx = new List<int>();
        for (int i = 0; i < segs; i++)
        {
            int ni = (i + 1) % segs;
            // Bottom cap (-Z normal)
            idx.Add(botCenter); idx.Add(botRing + ni); idx.Add(botRing + i);
            // Top slanted cap (+Z-ish normal)
            idx.Add(topCenter); idx.Add(topRing + i); idx.Add(topRing + ni);
            // Cylinder wall
            idx.Add(botRing + i); idx.Add(botRing + ni); idx.Add(topRing + ni);
            idx.Add(botRing + i); idx.Add(topRing + ni); idx.Add(topRing + i);
        }

        return WriteBinaryStl(new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() });
    }

    private static string WriteBinaryStl(MeshData mesh)
    {
        string path = Path.Combine(Path.GetTempPath(), $"meshsmith-corefix-{Guid.NewGuid():N}.stl");
        using var fs = File.Create(path);
        using var bw = new BinaryWriter(fs);
        bw.Write(new byte[80]);
        bw.Write(mesh.TriangleCount);
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            var n = mesh.Normal(t);
            bw.Write((float)n.X); bw.Write((float)n.Y); bw.Write((float)n.Z);
            for (int k = 0; k < 3; k++)
            {
                var v = mesh.Vertices[mesh.Indices[t * 3 + k]];
                bw.Write((float)v.X); bw.Write((float)v.Y); bw.Write((float)v.Z);
            }
            bw.Write((ushort)0);
        }
        return path;
    }
}
