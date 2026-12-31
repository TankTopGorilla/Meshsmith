using System.Globalization;
using Meshsmith.Core.Brep;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using OCC.Core.BRep;
using OCC.Core.BRepAdaptor;
using OCC.Core.BRepCheck;
using OCC.Core.Geom;
using OCC.Core.GeomAbs;
using OCC.Core.TopoDS;
using Xunit;

namespace Meshsmith.Core.Tests;

public sealed class FilletBridgeAndClusterSalvageTests
{
    // =========================================================================
    // 1. Cylindrical Fillet Recognition Between Two Orthogonal Planes
    // =========================================================================

    [Fact]
    public void FilletBridgeRecognizer_recognizes_cylindrical_fillet_between_two_orthogonal_planes()
    {
        const double radius = 3.0;
        const double length = 24.0;
        const double wallExtent = 12.0;
        const int nu = 12;
        const int nv = 8;

        // Plane 0 on X = 0 (Z in [radius, wallExtent]), Plane 1 on Z = 0 (X in [radius, wallExtent]),
        // bridged by a 90-deg concave cylindrical fillet centered at (radius, y, radius).
        var (mesh, plane0Tris, plane1Tris, filletTris) = BuildPlanarFilletStripMesh(
            length, wallExtent, nu, nv, _ => radius);

        var topo = MeshTopology.Build(mesh);
        var regions = new List<ClassifiedRegion>
        {
            new(plane0Tris,
                new PlanePrimitive { Point = new Vec3(0, length * 0.5, wallExtent * 0.5), Normal = new Vec3(1, 0, 0), SourceTriangles = plane0Tris.Length },
                new Vec3(1, 0, 0), RegionArea(mesh, plane0Tris)),
            new(plane1Tris,
                new PlanePrimitive { Point = new Vec3(wallExtent * 0.5, length * 0.5, 0), Normal = new Vec3(0, 0, 1), SourceTriangles = plane1Tris.Length },
                new Vec3(0, 0, 1), RegionArea(mesh, plane1Tris)),
            new(filletTris,
                new FacetedPrimitive { Triangles = filletTris.Length, SourceTriangles = filletTris.Length },
                RegionAverageNormal(mesh, filletTris), RegionArea(mesh, filletTris))
        };

        const double fitTol = 0.01;
        var (recognized, report) = FilletBridgeRecognizer.Recognize(mesh, topo, regions, fitTol);

        Assert.Equal(1, report.CylindricalFilletsRecognized);
        Assert.Equal(0, report.ToroidalFilletsRecognized);
        Assert.Equal(0, report.NurbsBlendStripsRecognized);
        Assert.Equal(filletTris.Length, report.TrianglesRecovered);

        var cyl = Assert.IsType<CylinderPrimitive>(recognized[2].Primitive);
        Assert.Equal(radius, cyl.Radius, 3);
        Assert.True(Math.Abs(Vec3.Dot(cyl.Axis, new Vec3(0, 1, 0))) > 0.9999,
            string.Create(CultureInfo.InvariantCulture, $"Expected cylinder axis along Y, got {cyl.Axis}"));
        Assert.True(cyl.FitMax <= fitTol * 1.5,
            string.Create(CultureInfo.InvariantCulture, $"Expected FitMax <= {fitTol * 1.5:F5}, got {cyl.FitMax:F6}"));
    }

    // =========================================================================
    // 2. Toroidal Fillet Recognition at a Plane-Cylinder Collar
    // =========================================================================

    [Fact]
    public void FilletBridgeRecognizer_recognizes_toroidal_fillet_at_plane_cylinder_collar()
    {
        const double cylRadius = 10.0;
        const double filletRadius = 3.0;
        const double majorRadius = cylRadius + filletRadius;
        const double cylTop = 18.0;
        const double flangeOuter = 20.0;
        const int segsU = 36;
        const int segsV = 8;

        // Vertical cylinder (r = 10, z in [3, 18]) + horizontal flange (z = 0, r in [13, 20])
        // bridged by a concave toroidal collar (R = 13, r = 3, center (0, 0, 3)).
        var verts = new List<Vec3>();
        var idx = new List<int>();

        // Ring layout (sharing exact welded ring vertices so topology connects all 3 regions):
        // Ring 0: cylinder top (r = 10, z = 18)
        // Ring 1..segsV+1: fillet arc from theta = pi (r=10, z=3) to theta = 1.5*pi (r=13, z=0)
        // Ring segsV+2: flange outer rim (r = 20, z = 0)
        var ringRadii = new List<double> { cylRadius };
        var ringZ = new List<double> { cylTop };
        for (int j = 0; j <= segsV; j++)
        {
            double theta = Math.PI + (Math.PI * 0.5) * j / segsV;
            ringRadii.Add(majorRadius + filletRadius * Math.Cos(theta));
            ringZ.Add(filletRadius + filletRadius * Math.Sin(theta));
        }
        ringRadii.Add(flangeOuter);
        ringZ.Add(0.0);

        int ringCount = ringRadii.Count;
        for (int r = 0; r < ringCount; r++)
        {
            for (int i = 0; i < segsU; i++)
            {
                double u = 2.0 * Math.PI * i / segsU;
                verts.Add(new Vec3(ringRadii[r] * Math.Cos(u), ringRadii[r] * Math.Sin(u), ringZ[r]));
            }
        }

        int Vid(int r, int i) => r * segsU + (i % segsU);

        int[] AddBand(int rStart, int rEnd)
        {
            int t0 = idx.Count / 3;
            for (int r = rStart; r < rEnd; r++)
            {
                for (int i = 0; i < segsU; i++)
                {
                    int a = Vid(r, i), b = Vid(r, i + 1), c = Vid(r + 1, i + 1), d = Vid(r + 1, i);
                    // Outward normals point radially +r on cylinder and +z on flange.
                    idx.AddRange(new[] { a, d, c, a, c, b });
                }
            }
            return Enumerable.Range(t0, idx.Count / 3 - t0).ToArray();
        }

        var cylTris = AddBand(0, 1);
        var filletTris = AddBand(1, 1 + segsV);
        var flangeTris = AddBand(1 + segsV, ringCount - 1);

        var mesh = new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
        var topo = MeshTopology.Build(mesh);

        var regions = new List<ClassifiedRegion>
        {
            new(cylTris,
                new CylinderPrimitive { PointOnAxis = new Vec3(0, 0, 10), Axis = new Vec3(0, 0, 1), Radius = cylRadius, SourceTriangles = cylTris.Length },
                RegionAverageNormal(mesh, cylTris), RegionArea(mesh, cylTris)),
            new(flangeTris,
                new PlanePrimitive { Point = new Vec3(16, 0, 0), Normal = new Vec3(0, 0, 1), SourceTriangles = flangeTris.Length },
                new Vec3(0, 0, 1), RegionArea(mesh, flangeTris)),
            new(filletTris,
                new FacetedPrimitive { Triangles = filletTris.Length, SourceTriangles = filletTris.Length },
                RegionAverageNormal(mesh, filletTris), RegionArea(mesh, filletTris))
        };

        const double fitTol = 0.01;
        var (recognized, report) = FilletBridgeRecognizer.Recognize(mesh, topo, regions, fitTol);

        Assert.Equal(0, report.CylindricalFilletsRecognized);
        Assert.Equal(1, report.ToroidalFilletsRecognized);
        Assert.Equal(0, report.NurbsBlendStripsRecognized);
        Assert.Equal(filletTris.Length, report.TrianglesRecovered);

        var torus = Assert.IsType<TorusPrimitive>(recognized[2].Primitive);
        Assert.Equal(majorRadius, torus.MajorRadius, 3);
        Assert.Equal(filletRadius, torus.MinorRadius, 3);
        Assert.True(Math.Abs(Vec3.Dot(torus.Axis, new Vec3(0, 0, 1))) > 0.9999);
        Assert.True((torus.PointOnAxis - new Vec3(0, 0, filletRadius)).Length < 1e-3);
        Assert.True(torus.FitMax <= fitTol * 1.5);
    }

    // =========================================================================
    // 3. Variable-Radius Swept Blend Strip -> BlendStripPrimitive + Valid C2 NURBS Face
    // =========================================================================

    [Fact]
    public void FilletBridgeRecognizer_recognizes_variable_radius_blend_and_builds_valid_bspline_face()
    {
        const double length = 30.0;
        const double wallExtent = 16.0;
        const int nu = 16;
        const int nv = 8;

        // Variable-radius fillet smoothly growing from r = 2.0 mm at y = 0 to r = 6.0 mm at y = 30 mm.
        // Neither a single cylinder nor a single torus can fit this within fitTol = 0.01 mm.
        var (mesh, plane0Tris, plane1Tris, blendTris) = BuildPlanarFilletStripMesh(
            length, wallExtent, nu, nv, s => 2.0 + 4.0 * s);

        var topo = MeshTopology.Build(mesh);
        var regions = new List<ClassifiedRegion>
        {
            new(plane0Tris,
                new PlanePrimitive { Point = new Vec3(0, length * 0.5, wallExtent * 0.75), Normal = new Vec3(1, 0, 0), SourceTriangles = plane0Tris.Length },
                new Vec3(1, 0, 0), RegionArea(mesh, plane0Tris)),
            new(plane1Tris,
                new PlanePrimitive { Point = new Vec3(wallExtent * 0.75, length * 0.5, 0), Normal = new Vec3(0, 0, 1), SourceTriangles = plane1Tris.Length },
                new Vec3(0, 0, 1), RegionArea(mesh, plane1Tris)),
            new(blendTris,
                new FacetedPrimitive { Triangles = blendTris.Length, SourceTriangles = blendTris.Length },
                RegionAverageNormal(mesh, blendTris), RegionArea(mesh, blendTris))
        };

        const double fitTol = 0.01;
        var (recognized, report) = FilletBridgeRecognizer.Recognize(mesh, topo, regions, fitTol);

        Assert.Equal(0, report.CylindricalFilletsRecognized);
        Assert.Equal(0, report.ToroidalFilletsRecognized);
        Assert.Equal(1, report.NurbsBlendStripsRecognized);
        Assert.Equal(blendTris.Length, report.TrianglesRecovered);

        var blendRegion = recognized[2];
        var blendPrim = Assert.IsType<BlendStripPrimitive>(blendRegion.Primitive);
        Assert.Equal(0, blendPrim.LeftRegionId);
        Assert.Equal(1, blendPrim.RightRegionId);
        Assert.Equal("nurbs_blend", blendPrim.BlendKind);
        Assert.Equal("nurbs", blendPrim.Kind);
        Assert.Equal(blendTris.Length, blendPrim.SourceTriangles);
        Assert.True(blendPrim.AverageAxis.Length > 0.5);

        var faces = FilletBridgeRecognizer.BuildBlendFaces(mesh, topo, blendRegion, recognized, fitTol);
        Assert.Single(faces);

        {
            var face = faces[0];
            Assert.True(new BRepCheck_Analyzer(face).IsValid(), "Built NURBS blend face must pass BRepCheck_Analyzer");

            var adaptor = new BRepAdaptor_Surface(face, true);
            Assert.Equal(GeomAbs_SurfaceType.GeomAbs_BSplineSurface, adaptor.GetType());
            var bspline = adaptor.BSpline();
            Assert.NotNull(bspline);
            Assert.True(bspline.UDegree() >= 3 && bspline.VDegree() >= 3);

            double faceArea = face.Area();
            double meshArea = blendRegion.Area;
            double ratio = faceArea / meshArea;
            Assert.InRange(ratio, 0.95, 1.05);

            // Sample points across the B-spline surface and confirm they stay tightly on the strip mesh.
            var stripGrid = new TriangleGrid(mesh, blendTris);
            double u1 = adaptor.FirstUParameter(), u2 = adaptor.LastUParameter();
            double v1 = adaptor.FirstVParameter(), v2 = adaptor.LastVParameter();
            double maxDist = 0.0;
            for (int iu = 0; iu <= 10; iu++)
            {
                double u = u1 + (u2 - u1) * iu / 10.0;
                for (int iv = 0; iv <= 8; iv++)
                {
                    double v = v1 + (v2 - v1) * iv / 8.0;
                    double d = stripGrid.DistanceToSurface(Vec3.From(adaptor.Value(u, v)));
                    if (d > maxDist) maxDist = d;
                }
            }
            Assert.True(maxDist <= 0.05,
                string.Create(CultureInfo.InvariantCulture, $"Expected BSpline surface within 0.05 mm of strip mesh, got {maxDist:F5} mm"));
            GC.KeepAlive(adaptor);
            GC.KeepAlive(bspline);
        }
    }

    // =========================================================================
    // 4. AxialConstraintRecognizer: Turned/Barbed Coaxial + Extrusion Alignment
    // =========================================================================

    [Fact]
    public void AxialConstraintRecognizer_aligns_perturbed_multi_ring_barbed_part_coaxially_within_tolerance()
    {
        var trueAxis = new Vec3(0, 0, 1);
        var centerXY = new Vec3(5.0, -3.0, 0.0);

        var verts = new List<Vec3>();
        var idx = new List<int>();

        int[] AddCylRing(double r, double z0, double z1, int segs = 32)
        {
            int t0 = idx.Count / 3;
            int v0 = verts.Count;
            for (int i = 0; i < segs; i++)
            {
                double a = 2.0 * Math.PI * i / segs;
                var rad = new Vec3(Math.Cos(a), Math.Sin(a), 0) * r;
                verts.Add(centerXY + new Vec3(0, 0, z0) + rad);
                verts.Add(centerXY + new Vec3(0, 0, z1) + rad);
            }
            for (int i = 0; i < segs; i++)
            {
                int a = v0 + i * 2, b = v0 + ((i + 1) % segs) * 2;
                idx.AddRange(new[] { a, b, b + 1, a, b + 1, a + 1 });
            }
            return Enumerable.Range(t0, segs * 2).ToArray();
        }

        int[] AddConeRing(double r0, double r1, double z0, double z1, int segs = 32)
        {
            int t0 = idx.Count / 3;
            int v0 = verts.Count;
            for (int i = 0; i < segs; i++)
            {
                double a = 2.0 * Math.PI * i / segs;
                var dir = new Vec3(Math.Cos(a), Math.Sin(a), 0);
                verts.Add(centerXY + new Vec3(0, 0, z0) + dir * r0);
                verts.Add(centerXY + new Vec3(0, 0, z1) + dir * r1);
            }
            for (int i = 0; i < segs; i++)
            {
                int a = v0 + i * 2, b = v0 + ((i + 1) % segs) * 2;
                idx.AddRange(new[] { a, b, b + 1, a, b + 1, a + 1 });
            }
            return Enumerable.Range(t0, segs * 2).ToArray();
        }

        int[] AddAnnulus(double rIn, double rOut, double z, int segs = 32)
        {
            int t0 = idx.Count / 3;
            int v0 = verts.Count;
            for (int i = 0; i < segs; i++)
            {
                double a = 2.0 * Math.PI * i / segs;
                var dir = new Vec3(Math.Cos(a), Math.Sin(a), 0);
                verts.Add(centerXY + new Vec3(0, 0, z) + dir * rIn);
                verts.Add(centerXY + new Vec3(0, 0, z) + dir * rOut);
            }
            for (int i = 0; i < segs; i++)
            {
                int a = v0 + i * 2, b = v0 + ((i + 1) % segs) * 2;
                idx.AddRange(new[] { a, b, b + 1, a, b + 1, a + 1 });
            }
            return Enumerable.Range(t0, segs * 2).ToArray();
        }

        var tCyl1 = AddCylRing(6.0, 0.0, 8.0);
        var tBarb1 = AddConeRing(6.0, 8.0, 8.0, 14.0);
        var tShoulder = AddAnnulus(6.0, 8.0, 14.0);
        var tCyl2 = AddCylRing(6.0, 14.0, 22.0);
        var tBarb2 = AddConeRing(6.0, 8.0, 22.0, 28.0);
        var tEndCap = AddAnnulus(4.0, 8.0, 28.0);

        // Add one large 60 mm wide flat plate intentionally tilted 1.0 deg from Z:
        // snapping its normal to Z would move its edges by 30*tan(1 deg) = 0.52 mm >> fitTol -> MUST be rejected!
        double bigTilt = 1.0 * Math.PI / 180.0;
        var bigTiltN = new Vec3(Math.Sin(bigTilt), 0, Math.Cos(bigTilt));
        double bigDz = 30.0 * Math.Tan(bigTilt);
        int tWideStart = idx.Count / 3;
        int vWide = verts.Count;
        verts.AddRange(new[]
        {
            new Vec3(-25.0, -5.0, 40.0 + bigDz),
            new Vec3(35.0, -5.0, 40.0 - bigDz),
            new Vec3(35.0, 5.0, 40.0 - bigDz),
            new Vec3(-25.0, 5.0, 40.0 + bigDz)
        });
        idx.AddRange(new[] { vWide, vWide + 1, vWide + 2, vWide, vWide + 2, vWide + 3 });
        var tWideTilted = new[] { tWideStart, tWideStart + 1 };

        var mesh = new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };

        static Vec3 Tilted(double degX, double degY)
        {
            double rx = degX * Math.PI / 180.0;
            double ry = degY * Math.PI / 180.0;
            return new Vec3(Math.Sin(rx), Math.Sin(ry), Math.Cos(rx) * Math.Cos(ry)).Normalized();
        }

        double coneHa = Math.Atan(2.0 / 6.0);
        var a1 = Tilted(0.6, -0.3);
        var a2 = Tilted(-0.5, 0.4);
        var a3 = Tilted(0.4, 0.5);
        var a4 = Tilted(-0.7, -0.2);
        var nSh = Tilted(0.5, -0.4);
        var nCap = Tilted(-0.4, 0.6);

        var regions = new List<ClassifiedRegion>
        {
            new(tCyl1, new CylinderPrimitive { PointOnAxis = new Vec3(5.004, -2.996, 4.0), Axis = a1, Radius = 6.0 }, new Vec3(1, 0, 0), RegionArea(mesh, tCyl1)),
            new(tBarb1, new ConePrimitive { Apex = new Vec3(4.996, -3.003, -10.0), Axis = a2, HalfAngle = coneHa }, new Vec3(1, 0, 0), RegionArea(mesh, tBarb1)),
            new(tShoulder, new PlanePrimitive { Point = new Vec3(5.0, -3.0, 14.0), Normal = nSh }, nSh, RegionArea(mesh, tShoulder)),
            new(tCyl2, new CylinderPrimitive { PointOnAxis = new Vec3(5.003, -3.004, 18.0), Axis = a3, Radius = 6.0 }, new Vec3(1, 0, 0), RegionArea(mesh, tCyl2)),
            new(tBarb2, new ConePrimitive { Apex = new Vec3(5.005, -2.997, 4.0), Axis = a4, HalfAngle = coneHa }, new Vec3(1, 0, 0), RegionArea(mesh, tBarb2)),
            new(tEndCap, new PlanePrimitive { Point = new Vec3(5.0, -3.0, 28.0), Normal = nCap }, nCap, RegionArea(mesh, tEndCap)),
            new(tWideTilted, new PlanePrimitive { Point = new Vec3(5.0, 0.0, 40.0), Normal = bigTiltN }, bigTiltN, RegionArea(mesh, tWideTilted))
        };

        const double fitTol = 0.02;
        var (aligned, report) = AxialConstraintRecognizer.RecognizeAndAlign(mesh, regions, fitTol, angleTolDeg: 1.5);

        Assert.True(report.RevolutionAxesDetected >= 1, "Expected revolution axis to be detected");
        Assert.True(report.CoaxialSnaps >= 4,
            string.Create(CultureInfo.InvariantCulture, $"Expected all 4 axial rings snapped coaxially, got {report.CoaxialSnaps}"));
        Assert.True(report.RegionsAligned >= 6,
            string.Create(CultureInfo.InvariantCulture, $"Expected >= 6 aligned regions (4 rings + 2 annular planes), got {report.RegionsAligned}"));
        Assert.NotNull(report.DominantAxis);
        Assert.True(Math.Abs(Vec3.Dot(report.DominantAxis!.Value, trueAxis)) > 0.999999);

        // Verify all 4 axial primitives share the exact same canonical axis and transverse center (5, -3).
        var c1 = Assert.IsType<CylinderPrimitive>(aligned[0].Primitive);
        var k1 = Assert.IsType<ConePrimitive>(aligned[1].Primitive);
        var pSh = Assert.IsType<PlanePrimitive>(aligned[2].Primitive);
        var c2 = Assert.IsType<CylinderPrimitive>(aligned[3].Primitive);
        var k2 = Assert.IsType<ConePrimitive>(aligned[4].Primitive);
        var pCap = Assert.IsType<PlanePrimitive>(aligned[5].Primitive);
        var pWide = Assert.IsType<PlanePrimitive>(aligned[6].Primitive);

        Assert.True(Math.Abs(Vec3.Dot(c1.Axis, trueAxis)) > 0.999999);
        Assert.True(Math.Abs(Vec3.Dot(k1.Axis, trueAxis)) > 0.999999);
        Assert.True(Math.Abs(Vec3.Dot(c2.Axis, trueAxis)) > 0.999999);
        Assert.True(Math.Abs(Vec3.Dot(k2.Axis, trueAxis)) > 0.999999);
        Assert.True(Math.Abs(Vec3.Dot(pSh.Normal, trueAxis)) > 0.999999);
        Assert.True(Math.Abs(Vec3.Dot(pCap.Normal, trueAxis)) > 0.999999);

        // Coaxial transverse centers match to sub-micron accuracy.
        Assert.Equal(c1.PointOnAxis.X, c2.PointOnAxis.X, 6);
        Assert.Equal(c1.PointOnAxis.Y, c2.PointOnAxis.Y, 6);
        Assert.Equal(c1.PointOnAxis.X, k1.Apex.X, 5);
        Assert.Equal(c1.PointOnAxis.Y, k1.Apex.Y, 5);
        Assert.Equal(c1.PointOnAxis.X, k2.Apex.X, 5);
        Assert.Equal(c1.PointOnAxis.Y, k2.Apex.Y, 5);

        // Wide tilted plate MUST NOT be snapped (strict monotonicity rejects overshoot).
        Assert.Equal(bigTiltN.X, pWide.Normal.X, 6);

        // Strict monotonicity invariant across EVERY region.
        for (int r = 0; r < aligned.Count; r++)
        {
            foreach (int t in aligned[r].Triangles)
            {
                for (int k = 0; k < 3; k++)
                {
                    double err = Math.Abs(aligned[r].Primitive.DistanceTo(mesh.V(t, k)));
                    Assert.True(err <= fitTol + 1e-12,
                        string.Create(CultureInfo.InvariantCulture, $"Region {r} exceeded fitTol: {err:F6} > {fitTol:F6}"));
                }
            }
        }
    }

    [Fact]
    public void AxialConstraintRecognizer_detects_dominant_extrusion_axis_and_aligns_walls_and_caps()
    {
        // Extruded rectangular bar along Z ([0,4] x [0,4] x [0,10]) with slightly perturbed wall/cap normals.
        var mesh = BuildSubdividedBoxMesh(4.0, 4.0, 10.0, subdiv: 2);
        var regions = GroupBoxFaceRegions(mesh, 4.0, 4.0, 10.0);

        // Perturb 4 side walls and 2 end caps by 0.2 deg (moves vertices <= 0.017 mm <= fitTol = 0.05 mm).
        double pert = 0.2 * Math.PI / 180.0;
        var perturbed = new List<ClassifiedRegion>(regions.Count);
        for (int i = 0; i < regions.Count; i++)
        {
            var r = regions[i];
            var pl = (PlanePrimitive)r.Primitive;
            Vec3 n = pl.Normal;
            Vec3 tilted = Math.Abs(n.Z) > 0.5
                ? new Vec3(Math.Sin(pert), 0, Math.Sign(n.Z) * Math.Cos(pert)).Normalized()
                : new Vec3(n.X, n.Y, Math.Sin(pert)).Normalized();
            perturbed.Add(r with { Primitive = pl with { Normal = tilted } });
        }

        const double fitTol = 0.05;
        var (aligned, report) = AxialConstraintRecognizer.RecognizeAndAlign(mesh, perturbed, fitTol, angleTolDeg: 1.5);

        Assert.True(report.ExtrusionAxesDetected >= 1, "Expected extrusion axis detection");
        Assert.True(report.RegionsAligned >= 6,
            string.Create(CultureInfo.InvariantCulture, $"Expected all 6 box faces aligned, got {report.RegionsAligned}"));
        Assert.NotNull(report.DominantAxis);

        var e = report.DominantAxis!.Value;
        for (int i = 0; i < aligned.Count; i++)
        {
            var pl = Assert.IsType<PlanePrimitive>(aligned[i].Primitive);
            double dot = Math.Abs(Vec3.Dot(pl.Normal, e));
            Assert.True(dot < 1e-6 || dot > 1.0 - 1e-6,
                string.Create(CultureInfo.InvariantCulture, $"Expected wall orthogonal or cap parallel to extrusion axis, got |dot|={dot:F6}"));
            foreach (int t in aligned[i].Triangles)
                for (int k = 0; k < 3; k++)
                    Assert.True(Math.Abs(pl.DistanceTo(mesh.V(t, k))) <= fitTol + 1e-12);
        }
    }

    // =========================================================================
    // 5. ClusterSalvage: Minimal Offending Seam Salvage Preserving Clean Faces
    // =========================================================================

    [Fact]
    public void ClusterSalvage_facets_only_corrupted_seam_region_and_preserves_all_innocent_analytic_regions()
    {
        var mesh = BuildSubdividedBoxMesh(10.0, 10.0, 10.0, subdiv: 2);
        var topo = MeshTopology.Build(mesh);
        var regions = GroupBoxFaceRegions(mesh, 10.0, 10.0, 10.0);
        Assert.Equal(6, regions.Count);

        // Region index of the top face (Z = 10).
        int topIdx = regions.FindIndex(r => r.Primitive is PlanePrimitive p && p.Normal.Z > 0.9);
        Assert.InRange(topIdx, 0, 5);

        const double sewTol = 0.01;
        const double uvTol = 1e-4;
        var regionFaces = new List<TopoDS_Face>?[regions.Count];
        var allFaces = new List<TopoDS_Face>();

        SolidResult initialSewed;
        HashSet<int> legacyBlamed;

        {
            var triRegion = new int[mesh.TriangleCount];
            for (int r = 0; r < regions.Count; r++)
                foreach (int t in regions[r].Triangles) triRegion[t] = r;

            for (int r = 0; r < regions.Count; r++)
            {
                var reg = regions[r];
                var pl = (PlanePrimitive)reg.Primitive;

                // Corrupt ONLY the top face by shifting its plane +0.15 mm outward in Z (15x sewTol!)
                // so its 4 boundary edges fail to sew while all 5 other analytic faces remain exact!
                var buildPrim = r == topIdx
                    ? pl with { Point = pl.Point + new Vec3(0, 0, 0.15) }
                    : pl;

                var loops = BoundaryLoops.ExtractWithCorners(mesh, topo, reg.Triangles, triRegion);
                var sampleTri = reg.Triangles[0];
                var samplePt = mesh.Centroid(sampleTri);
                var sampleNorm = mesh.Normal(sampleTri);
                var surf = SurfaceFactory.Create(buildPrim, sampleNorm);
                var uv = loops.Select(l => UvProjector.Project(surf, l.Vertices.Select(vi => mesh.Vertices[vi]).ToArray())).ToList();
                var fc = loops.Select(l =>
                {
                    var arr = new bool[l.Corners.Length + 1];
                    Array.Copy(l.Corners, arr, l.Corners.Length);
                    arr[^1] = l.Corners[0];
                    return arr;
                }).ToList();

                var built = FaceBuilder.Build(surf, buildPrim, uv, uvTol, samplePt, sampleNorm, fc);
                regionFaces[r] = built;
                allFaces.AddRange(built);
            }

            initialSewed = SolidBuilder.SewRobust(allFaces, sewTol, unify: false);
            Assert.False(initialSewed.IsValid && initialSewed.FreeEdges == 0,
                "Initial corrupted box must fail to sew cleanly");
            Assert.True(initialSewed.FreeEdges > 0);

            // Legacy FreeEdgeRegions blames the top face AND its 4 innocent neighboring side walls!
            legacyBlamed = ConversionPipeline.FreeEdgeRegions(initialSewed, regions, mesh, sewTol);
            Assert.True(legacyBlamed.Count >= 5,
                string.Create(CultureInfo.InvariantCulture, $"Expected legacy FreeEdgeRegions to over-blame >= 5 regions, got {legacyBlamed.Count}"));
        }

        // ClusterSalvage MUST isolate ONLY the single offending top face and keep all 5 innocent faces analytic!
        var salvage = ClusterSalvage.TrySalvage(
            initialSewed,
            mesh,
            regions,
            regionFaces,
            sewTol,
            closedFaces: false,
            requireClosedSolid: true,
            fallbackBlamer: ConversionPipeline.FreeEdgeRegions);

        Assert.NotNull(salvage);
        Assert.True(salvage!.ClustersFound >= 1);
        Assert.True(salvage.CandidateAttempts >= 1);
        Assert.False(salvage.AdmittedOpenShell);
        Assert.True(salvage.Sewed.IsValid, "Salvaged solid must be valid");
        Assert.Equal(0, salvage.Sewed.FreeEdges);
        Assert.Single(salvage.BlamedRegions);
        Assert.Contains(topIdx, salvage.BlamedRegions);
        Assert.Equal(1000.0, salvage.Sewed.Volume, 1);
    }

    [Fact]
    public void ClusterSalvage_respects_requireClosedSolid_and_admitOpen_monotone_gate()
    {
        // Build an OPEN box (missing bottom face Z = 0, so the mesh itself has 4 open bottom edges)
        // PLUS a corrupted top face shifted +0.15 mm in Z (adding extra free edges around Z = 10).
        // Faceting ONLY the top face closes the top seam (strictly reducing free edges) while
        // keeping the genuine open bottom edges -> cannot form a closed solid, so:
        //  - requireClosedSolid == true  -> returns null (strictly refuses open shell!)
        //  - requireClosedSolid == false -> admits open shell with strictly fewer free edges and sane area!
        var fullBox = BuildSubdividedBoxMesh(10.0, 10.0, 10.0, subdiv: 2);
        var keepIndices = new List<int>();
        for (int t = 0; t < fullBox.TriangleCount; t++)
        {
            if (fullBox.Normal(t).Z < -0.9) continue; // drop Z=0 bottom face
            keepIndices.Add(fullBox.Indices[t * 3]);
            keepIndices.Add(fullBox.Indices[t * 3 + 1]);
            keepIndices.Add(fullBox.Indices[t * 3 + 2]);
        }
        var openMesh = new MeshData { Vertices = fullBox.Vertices, Indices = keepIndices.ToArray() };
        var topo = MeshTopology.Build(openMesh);
        var regions = GroupBoxFaceRegions(openMesh, 10.0, 10.0, 10.0);
        Assert.Equal(5, regions.Count);

        int topIdx = regions.FindIndex(r => r.Primitive is PlanePrimitive p && p.Normal.Z > 0.9);
        Assert.InRange(topIdx, 0, 4);

        const double sewTol = 0.01;
        const double uvTol = 1e-4;
        var regionFaces = new List<TopoDS_Face>?[regions.Count];
        var allFaces = new List<TopoDS_Face>();
        SolidResult initialSewed;

        {
            var triRegion = new int[openMesh.TriangleCount];
            for (int r = 0; r < regions.Count; r++)
                foreach (int t in regions[r].Triangles) triRegion[t] = r;

            for (int r = 0; r < regions.Count; r++)
            {
                var reg = regions[r];
                var pl = (PlanePrimitive)reg.Primitive;
                var buildPrim = r == topIdx ? pl with { Point = pl.Point + new Vec3(0, 0, 0.15) } : pl;

                var loops = BoundaryLoops.ExtractWithCorners(openMesh, topo, reg.Triangles, triRegion);
                var sampleTri = reg.Triangles[0];
                var samplePt = openMesh.Centroid(sampleTri);
                var sampleNorm = openMesh.Normal(sampleTri);
                var surf = SurfaceFactory.Create(buildPrim, sampleNorm);
                var uv = loops.Select(l => UvProjector.Project(surf, l.Vertices.Select(vi => openMesh.Vertices[vi]).ToArray())).ToList();
                var fc = loops.Select(l =>
                {
                    var arr = new bool[l.Corners.Length + 1];
                    Array.Copy(l.Corners, arr, l.Corners.Length);
                    arr[^1] = l.Corners[0];
                    return arr;
                }).ToList();

                var built = FaceBuilder.Build(surf, buildPrim, uv, uvTol, samplePt, sampleNorm, fc);
                regionFaces[r] = built;
                allFaces.AddRange(built);
            }

            initialSewed = SolidBuilder.SewRobust(allFaces, sewTol, unify: false);
            Assert.True(initialSewed.FreeEdges > 4);
        }

        var strictResult = ClusterSalvage.TrySalvage(
            initialSewed, openMesh, regions, regionFaces, sewTol,
            closedFaces: false, requireClosedSolid: true,
            fallbackBlamer: ConversionPipeline.FreeEdgeRegions);
        Assert.Null(strictResult);

        var openResult = ClusterSalvage.TrySalvage(
            initialSewed, openMesh, regions, regionFaces, sewTol,
            closedFaces: false, requireClosedSolid: false,
            fallbackBlamer: ConversionPipeline.FreeEdgeRegions);
        Assert.NotNull(openResult);
        Assert.True(openResult!.AdmittedOpenShell);
        Assert.True(openResult.Sewed.FreeEdges > 0);
        Assert.True(openResult.Sewed.FreeEdges < initialSewed.FreeEdges);
        Assert.Single(openResult.BlamedRegions);
        Assert.Contains(topIdx, openResult.BlamedRegions);
    }

    // =========================================================================
    // 6. Regression Guards: Exact Coaxial Preservation & Sharp Extrusion Rejection
    // =========================================================================

    [Fact]
    public void AxialConstraintRecognizer_preserves_already_coaxial_cylinders_without_drift()
    {
        // Two coaxial cylinders along Z centered at (0,0) with PointOnAxis at Z=0 (algebraic convention)
        // and custom algebraic radii slightly inside vertex radius (as on a 256-gon washer).
        const int segs = 64;
        var verts = new List<Vec3>();
        var idx = new List<int>();

        int[] AddCyl(double r, double z0, double z1)
        {
            int t0 = idx.Count / 3;
            int v0 = verts.Count;
            for (int i = 0; i < segs; i++)
            {
                double a = 2.0 * Math.PI * i / segs;
                verts.Add(new Vec3(r * Math.Cos(a), r * Math.Sin(a), z0));
                verts.Add(new Vec3(r * Math.Cos(a), r * Math.Sin(a), z1));
            }
            for (int i = 0; i < segs; i++)
            {
                int a = v0 + i * 2, b = v0 + ((i + 1) % segs) * 2;
                idx.AddRange(new[] { a, b, b + 1, a, b + 1, a + 1 });
            }
            return Enumerable.Range(t0, segs * 2).ToArray();
        }

        var outerTris = AddCyl(30.0, 0.0, 10.0);
        var innerTris = AddCyl(10.0, 0.0, 10.0);
        var mesh = new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };

        // Algebraic radii slightly offset within tol (mirrors Fitters.TryFitCylinderAlgebraic on washer).
        var outerPrim = new CylinderPrimitive { PointOnAxis = Vec3.Zero, Axis = new Vec3(0, 0, 1), Radius = 29.998 };
        var innerPrim = new CylinderPrimitive { PointOnAxis = Vec3.Zero, Axis = new Vec3(0, 0, 1), Radius = 9.999 };
        var regions = new List<ClassifiedRegion>
        {
            new(outerTris, outerPrim, new Vec3(1, 0, 0), RegionArea(mesh, outerTris)),
            new(innerTris, innerPrim, new Vec3(-1, 0, 0), RegionArea(mesh, innerTris))
        };

        var (aligned, report) = AxialConstraintRecognizer.RecognizeAndAlign(mesh, regions, fitTolerance: 0.01);

        Assert.Equal(1, report.RevolutionAxesDetected);
        Assert.Equal(0, report.RegionsAligned);
        Assert.Equal(0, report.CoaxialSnaps);

        var outAfter = Assert.IsType<CylinderPrimitive>(aligned[0].Primitive);
        var inAfter = Assert.IsType<CylinderPrimitive>(aligned[1].Primitive);
        Assert.Equal(outerPrim.PointOnAxis, outAfter.PointOnAxis);
        Assert.Equal(outerPrim.Radius, outAfter.Radius);
        Assert.Equal(innerPrim.PointOnAxis, inAfter.PointOnAxis);
        Assert.Equal(innerPrim.Radius, inAfter.Radius);
    }

    [Fact]
    public void FilletBridgeRecognizer_rejects_sharp_90_deg_elliptical_extrusion_side_wall()
    {
        const double rx = 50.0, ry = 47.0, height = 5.0;
        const int segs = 20;

        var verts = new Vec3[2 * segs + 2];
        int botCenter = 2 * segs;
        int topCenter = 2 * segs + 1;
        for (int i = 0; i < segs; i++)
        {
            double a = 2.0 * Math.PI * i / segs;
            verts[i] = new Vec3(rx * Math.Cos(a), ry * Math.Sin(a), 0.0);
            verts[segs + i] = new Vec3(rx * Math.Cos(a), ry * Math.Sin(a), height);
        }
        verts[botCenter] = new Vec3(0, 0, 0);
        verts[topCenter] = new Vec3(0, 0, height);

        var idx = new List<int>(12 * segs);
        var sideTris = new List<int>(2 * segs);
        var botTris = new List<int>(segs);
        var topTris = new List<int>(segs);

        for (int i = 0; i < segs; i++)
        {
            int j = (i + 1) % segs;
            sideTris.Add(idx.Count / 3); idx.AddRange(new[] { i, j, segs + j });
            sideTris.Add(idx.Count / 3); idx.AddRange(new[] { i, segs + j, segs + i });
            botTris.Add(idx.Count / 3); idx.AddRange(new[] { botCenter, j, i });
            topTris.Add(idx.Count / 3); idx.AddRange(new[] { topCenter, segs + i, segs + j });
        }

        var mesh = new MeshData { Vertices = verts, Indices = idx.ToArray() };
        var topo = MeshTopology.Build(mesh);
        var regions = new List<ClassifiedRegion>
        {
            new(botTris.ToArray(), new PlanePrimitive { Point = Vec3.Zero, Normal = new Vec3(0, 0, -1) }, new Vec3(0, 0, -1), RegionArea(mesh, botTris.ToArray())),
            new(topTris.ToArray(), new PlanePrimitive { Point = new Vec3(0, 0, height), Normal = new Vec3(0, 0, 1) }, new Vec3(0, 0, 1), RegionArea(mesh, topTris.ToArray())),
            new(sideTris.ToArray(), new FacetedPrimitive { Triangles = sideTris.Count }, RegionAverageNormal(mesh, sideTris.ToArray()), RegionArea(mesh, sideTris.ToArray()))
        };

        var (recognized, report) = FilletBridgeRecognizer.Recognize(mesh, topo, regions, fitTolerance: 0.02);

        Assert.Equal(0, report.CylindricalFilletsRecognized);
        Assert.Equal(0, report.ToroidalFilletsRecognized);
        Assert.Equal(0, report.NurbsBlendStripsRecognized);
        Assert.Equal(0, report.TrianglesRecovered);
        Assert.IsType<FacetedPrimitive>(recognized[2].Primitive);
    }

    // =========================================================================
    // Synthetic Mesh Helpers
    // =========================================================================

    private static (MeshData Mesh, int[] Plane0Tris, int[] Plane1Tris, int[] StripTris)
        BuildPlanarFilletStripMesh(
            double length,
            double wallExtent,
            int nu,
            int nv,
            Func<double, double> radiusAtS)
    {
        // Columns across the L-profile at each longitudinal station y(s):
        // col 0: Plane 0 outer edge (0, y, wallExtent)
        // col 1..nv+1: concave fillet arc from (0, y, r) to (r, y, 0) centered at (r, y, r)
        // col nv+2: Plane 1 outer edge (wallExtent, y, 0)
        int cols = nv + 3;
        var verts = new List<Vec3>((nu + 1) * cols);
        var idx = new List<int>();

        for (int i = 0; i <= nu; i++)
        {
            double s = (double)i / nu;
            double y = s * length;
            double r = radiusAtS(s);

            verts.Add(new Vec3(0.0, y, wallExtent));
            for (int j = 0; j <= nv; j++)
            {
                double ang = Math.PI + (Math.PI * 0.5) * j / nv; // pi -> 1.5*pi
                double x = r + r * Math.Cos(ang);
                double z = r + r * Math.Sin(ang);
                verts.Add(new Vec3(x, y, z));
            }
            verts.Add(new Vec3(wallExtent, y, 0.0));
        }

        int Vid(int i, int c) => i * cols + c;

        int[] AddColBand(int cStart, int cEnd)
        {
            int t0 = idx.Count / 3;
            for (int i = 0; i < nu; i++)
            {
                for (int c = cStart; c < cEnd; c++)
                {
                    int a = Vid(i, c), b = Vid(i + 1, c), cc = Vid(i + 1, c + 1), d = Vid(i, c + 1);
                    // Winding gives outward normals (+X on Plane 0, +Z on Plane 1, +X/+Z on concave fillet).
                    idx.AddRange(new[] { a, d, cc, a, cc, b });
                }
            }
            return Enumerable.Range(t0, idx.Count / 3 - t0).ToArray();
        }

        var plane0Tris = AddColBand(0, 1);
        var stripTris = AddColBand(1, nv + 1);
        var plane1Tris = AddColBand(nv + 1, cols - 1);

        var mesh = new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
        return (mesh, plane0Tris, plane1Tris, stripTris);
    }

    private static MeshData BuildSubdividedBoxMesh(double sx, double sy, double sz, int subdiv)
    {
        var points = new List<Vec3>();

        void AddGridFace(Vec3 origin, Vec3 uVec, Vec3 vVec)
        {
            for (int j = 0; j < subdiv; j++)
            {
                double v0 = (double)j / subdiv, v1 = (double)(j + 1) / subdiv;
                for (int i = 0; i < subdiv; i++)
                {
                    double u0 = (double)i / subdiv, u1 = (double)(i + 1) / subdiv;
                    var a = origin + uVec * u0 + vVec * v0;
                    var b = origin + uVec * u1 + vVec * v0;
                    var c = origin + uVec * u1 + vVec * v1;
                    var d = origin + uVec * u0 + vVec * v1;
                    points.Add(a); points.Add(b); points.Add(c);
                    points.Add(a); points.Add(c); points.Add(d);
                }
            }
        }

        // Outward-facing 6 walls of [0, sx] x [0, sy] x [0, sz].
        AddGridFace(new Vec3(0, 0, 0), new Vec3(0, sy, 0), new Vec3(sx, 0, 0));       // -Z
        AddGridFace(new Vec3(0, 0, sz), new Vec3(sx, 0, 0), new Vec3(0, sy, 0));      // +Z
        AddGridFace(new Vec3(0, 0, 0), new Vec3(sx, 0, 0), new Vec3(0, 0, sz));       // -Y
        AddGridFace(new Vec3(0, sy, 0), new Vec3(0, 0, sz), new Vec3(sx, 0, 0));      // +Y
        AddGridFace(new Vec3(0, 0, 0), new Vec3(0, 0, sz), new Vec3(0, sy, 0));       // -X
        AddGridFace(new Vec3(sx, 0, 0), new Vec3(0, sy, 0), new Vec3(0, 0, sz));      // +X

        return MeshWelder.Weld(new TriangleSoup { Points = points.ToArray() }, 1e-6);
    }

    private static List<ClassifiedRegion> GroupBoxFaceRegions(MeshData mesh, double sx, double sy, double sz)
    {
        var specs = new (Vec3 Normal, Vec3 Point)[]
        {
            (new Vec3(0, 0, -1), new Vec3(sx * 0.5, sy * 0.5, 0)),
            (new Vec3(0, 0, 1), new Vec3(sx * 0.5, sy * 0.5, sz)),
            (new Vec3(0, -1, 0), new Vec3(sx * 0.5, 0, sz * 0.5)),
            (new Vec3(0, 1, 0), new Vec3(sx * 0.5, sy, sz * 0.5)),
            (new Vec3(-1, 0, 0), new Vec3(0, sy * 0.5, sz * 0.5)),
            (new Vec3(1, 0, 0), new Vec3(sx, sy * 0.5, sz * 0.5))
        };

        var regions = new List<ClassifiedRegion>(6);
        foreach (var (n, pt) in specs)
        {
            var tris = Enumerable.Range(0, mesh.TriangleCount)
                .Where(t => Vec3.Dot(mesh.Normal(t), n) > 0.9)
                .ToArray();
            if (tris.Length == 0) continue;
            regions.Add(new ClassifiedRegion(
                tris,
                new PlanePrimitive { Point = pt, Normal = n, SourceTriangles = tris.Length },
                n,
                RegionArea(mesh, tris)));
        }
        return regions;
    }

    private static double RegionArea(MeshData mesh, int[] tris)
    {
        double sum = 0.0;
        for (int i = 0; i < tris.Length; i++) sum += mesh.Area(tris[i]);
        return sum;
    }

    private static Vec3 RegionAverageNormal(MeshData mesh, int[] tris)
    {
        var sum = Vec3.Zero;
        for (int i = 0; i < tris.Length; i++) sum += mesh.Normal(tris[i]) * mesh.Area(tris[i]);
        return sum.Normalized();
    }
}
