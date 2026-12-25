using System.Globalization;
using Meshsmith.Core.Export;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Seg;
using Xunit;

namespace Meshsmith.Core.Tests;

public sealed class NextGenPrismaticTests
{
    // =========================================================================
    // 1. MeshWelder -0.0 Canonicalization
    // =========================================================================

    [Fact]
    public void MeshWelder_canonicalizes_negative_zero_across_symmetry_planes()
    {
        double negZero = BitConverter.Int64BitsToDouble(unchecked((long)0x8000_0000_0000_0000L));
        Assert.Equal(unchecked((long)0x8000_0000_0000_0000L), BitConverter.DoubleToInt64Bits(negZero));

        // Two quads sharing symmetry planes X=0, Y=0, Z=0 with opposite signed-zero bits.
        var soup = new TriangleSoup
        {
            Points = new[]
            {
                // Left half on X <= 0 using -0.0 along X=0 and Z=0
                new Vec3(-10, 0, negZero), new Vec3(negZero, 0, negZero), new Vec3(negZero, 10, negZero),
                new Vec3(-10, 0, negZero), new Vec3(negZero, 10, negZero), new Vec3(-10, 10, negZero),
                // Right half on X >= 0 using +0.0 along X=0 and -0.0 along Y=0
                new Vec3(0.0, negZero, 0.0), new Vec3(10, negZero, 0.0), new Vec3(10, 10, 0.0),
                new Vec3(0.0, negZero, 0.0), new Vec3(10, 10, 0.0), new Vec3(0.0, 10, 0.0),
            }
        };

        foreach (var mesh in new[] { MeshWelder.Weld(soup, 1e-6), MeshWelder.WeldExact(soup) })
        {
            // Exactly 6 unique welded vertices (shared seam at X=0 has zero micro-crack).
            Assert.Equal(6, mesh.Vertices.Length);
            Assert.Equal(4, mesh.TriangleCount);

            var topo = MeshTopology.Build(mesh);
            var health = MeshHealth.Measure(mesh, topo);
            Assert.Equal(1, health.Bodies);
            Assert.Equal(0, health.NonManifoldEdges);

            // No negative-zero IEEE-754 bit patterns remain in stored vertices.
            foreach (var v in mesh.Vertices)
            {
                if (v.X == 0.0) Assert.Equal(0L, BitConverter.DoubleToInt64Bits(v.X));
                if (v.Y == 0.0) Assert.Equal(0L, BitConverter.DoubleToInt64Bits(v.Y));
                if (v.Z == 0.0) Assert.Equal(0L, BitConverter.DoubleToInt64Bits(v.Z));
            }
        }
    }

    // =========================================================================
    // 2. MeshTopology Atan2 Dihedral Angles & Non-Manifold Radial Fan Pairing
    // =========================================================================

    [Fact]
    public void MeshTopology_dihedral_angles_use_atan2_with_precision_near_zero_and_180_deg()
    {
        var n0 = new Vec3(0, 0, 1);
        var edgeDir = new Vec3(1, 0, 0);

        // Tiny angle near 0 deg (where acos loses ~8 digits of precision).
        double tinyRad = 1e-7;
        var nTiny = new Vec3(0, -Math.Sin(tinyRad), Math.Cos(tinyRad));
        Assert.Equal(tinyRad, MeshTopology.UnsignedDihedralRad(n0, nTiny), 12);
        Assert.Equal(tinyRad, MeshTopology.SignedDihedralRad(n0, nTiny, edgeDir), 12);
        Assert.Equal(-tinyRad, MeshTopology.SignedDihedralRad(n0, nTiny, -edgeDir), 12);

        // Near 180 deg.
        double nearPiRad = Math.PI - 1e-6;
        var nNearPi = new Vec3(0, -Math.Sin(nearPiRad), Math.Cos(nearPiRad));
        Assert.Equal(nearPiRad, MeshTopology.UnsignedDihedralRad(n0, nNearPi), 11);
        Assert.Equal(nearPiRad, MeshTopology.SignedDihedralRad(n0, nNearPi, edgeDir), 11);
    }

    [Fact]
    public void MeshTopology_non_manifold_radial_fan_pairs_touching_bodies_cleanly()
    {
        // Two closed outward-oriented unit cubes touching along the Z-axis knife edge (0,0,0)-(0,0,1):
        // Cube A occupies [0, 1] x [0, 1] x [0, 1], Cube B occupies [-1, 0] x [-1, 0] x [0, 1].
        var trisA = CubeTriangles(0, 0, 0, 1);
        var trisB = CubeTriangles(-1, -1, 0, 1);
        var soup = new TriangleSoup
        {
            Points = trisA.Concat(trisB).SelectMany(t => new[] { t.A, t.B, t.C }).ToArray()
        };

        var mesh = MeshWelder.Weld(soup, 1e-6);
        Assert.Equal(24, mesh.TriangleCount);

        var topo = MeshTopology.Build(mesh);
        Assert.Equal(1, topo.NonManifoldEdgeCount);

        // All 4 triangles incident on the shared edge are still honestly flagged non-manifold.
        var health = MeshHealth.Measure(mesh, topo);
        Assert.Equal(1, health.NonManifoldEdges);

        // Radial fan pairing pairs Cube A's faces with Cube A and Cube B's faces with Cube B,
        // separating the two touching closed shells cleanly instead of cross-wiring them!
        Assert.Equal(2, health.Bodies);
        for (int t = 0; t < 12; t++)
        {
            for (int e = 0; e < 3; e++)
            {
                int nb = topo.Neighbor[t * 3 + e];
                Assert.InRange(nb, 0, 11);
            }
        }
        for (int t = 12; t < 24; t++)
        {
            for (int e = 0; e < 3; e++)
            {
                int nb = topo.Neighbor[t * 3 + e];
                Assert.InRange(nb, 12, 23);
            }
        }
    }

    // =========================================================================
    // 3. TriangleGrid Hollow-Shell Exactness & Tight Subset Bounds
    // =========================================================================

    [Fact]
    public void TriangleGrid_hollow_ring_distance_matches_bruteforce_and_subset_uses_tight_bounds()
    {
        // Large mesh: a 2 mm cube near the origin + a far-away 2 mm cube at (98, 98, 98).
        var nearTris = CubeTriangles(0, 0, 0, 2);
        var farTris = CubeTriangles(98, 98, 98, 2);
        var soup = new TriangleSoup
        {
            Points = nearTris.Concat(farTris).SelectMany(t => new[] { t.A, t.B, t.C }).ToArray()
        };
        var mesh = MeshWelder.Weld(soup, 1e-6);

        // Subset grid for only the near cube (triangles 0..11) MUST use tight [0,2]^3 bounds.
        var subsetTris = Enumerable.Range(0, 12).ToArray();
        var subGrid = new TriangleGrid(mesh, subsetTris);
        Assert.Equal(0.0, subGrid.Bounds.Min.X, 9);
        Assert.Equal(2.0, subGrid.Bounds.Max.X, 9);
        Assert.Equal(2.0, subGrid.Bounds.Max.Z, 9);
        Assert.True(subGrid.CellSize <= 2.0 / 32.0 + 1e-9,
            $"Expected tight subset cell size <= 0.0625, got {subGrid.CellSize}");

        // Full-mesh grid distance queries (interior, surface, corner, far exterior, empty mid-space)
        // must match brute-force exact triangle distance to machine precision.
        var fullGrid = new TriangleGrid(mesh);
        ulong rng = 0x123456789ABCDEF1UL;
        double Next(double lo, double hi)
        {
            rng ^= rng >> 12; rng ^= rng << 25; rng ^= rng >> 27;
            double u = ((rng * 2685821657736338717UL) >> 11) * (1.0 / (1UL << 53));
            return lo + (hi - lo) * u;
        }

        var probes = new List<Vec3>
        {
            new(0, 0, 0), new(1, 1, 0), new(1, 1, 5), new(50, 50, 50),
            new(-10, -5, 1), new(105, 99, 99), new(2.001, 1, 1), new(97.5, 98, 98)
        };
        for (int i = 0; i < 120; i++)
            probes.Add(new Vec3(Next(-15, 115), Next(-15, 115), Next(-15, 115)));

        foreach (var p in probes)
        {
            double gridDist = fullGrid.DistanceToSurface(p);
            double brute = double.MaxValue;
            for (int t = 0; t < mesh.TriangleCount; t++)
            {
                var (a, b, c) = mesh.Tri(t);
                double d = TriangleGrid.PointTriangleDistance(p, a, b, c);
                if (d < brute) brute = d;
            }
            Assert.Equal(brute, gridDist, 11);

            double subDist = subGrid.DistanceToSurface(p);
            double subBrute = double.MaxValue;
            foreach (int t in subsetTris)
            {
                var (a, b, c) = mesh.Tri(t);
                double d = TriangleGrid.PointTriangleDistance(p, a, b, c);
                if (d < subBrute) subBrute = d;
            }
            Assert.Equal(subBrute, subDist, 11);
        }
    }

    // =========================================================================
    // 4. 5-DOF Tangent-Plane GN Cylinder (Partial Arc + k*sigma Outlier Clipping)
    // =========================================================================

    [Fact]
    public void NonlinearFitters_5dof_cylinder_fits_partial_arc_and_clips_gross_outliers()
    {
        var axis = new Vec3(0.3, -0.7, 0.65).Normalized();
        var (e1, e2) = Basis(axis);
        var center = new Vec3(25.0, -14.0, 9.0);
        const double radius = 15.0;

        // Coarse 45-deg partial arc (6 angular segments x 4 stacks).
        var pts = new List<Vec3>();
        var norms = new List<Vec3>();
        for (int s = 0; s <= 4; s++)
        {
            double z = -10.0 + 5.0 * s;
            for (int i = 0; i <= 6; i++)
            {
                double a = (Math.PI / 4.0) * i / 6.0;
                var radial = e1 * Math.Cos(a) + e2 * Math.Sin(a);
                pts.Add(center + axis * z + radial * radius);
                norms.Add(radial);
            }
        }

        // Pure geometric 5-DOF fit (even with normals omitted!).
        var fitNoNorms = NonlinearFitters.FitCylinder5Dof(pts, null, tol: 1e-4, diag: 40.0);
        Assert.NotNull(fitNoNorms);
        Assert.Equal(radius, fitNoNorms!.Radius, 5);
        Assert.True(Math.Abs(Vec3.Dot(fitNoNorms.Axis, axis)) > 0.999999);
        Assert.True(fitNoNorms.FitMax < 1e-9);

        // Fitters.FitCylinder with normals also recovers exact radius on the 45-deg partial arc.
        var fitWithNorms = Fitters.FitCylinder(pts, norms, tol: 1e-4, diag: 40.0);
        Assert.NotNull(fitWithNorms);
        Assert.Equal(radius, fitWithNorms!.Radius, 5);

        // Contaminate 10% of points with +2.0 mm radial outliers and verify k*sigma clipping.
        var dirtyPts = new List<Vec3>(pts);
        for (int i = 0; i < dirtyPts.Count; i += 10)
            dirtyPts[i] += norms[i] * 2.0;

        var clipped = NonlinearFitters.FitCylinderClipped(dirtyPts, norms, tol: 1e-3, diag: 40.0);
        Assert.NotNull(clipped);
        Assert.Equal(radius, clipped!.Model.Radius, 4);
        Assert.True(Math.Abs(Vec3.Dot(clipped.Model.Axis, axis)) > 0.99999);
        Assert.True(clipped.InlierMax < 1e-6);
        Assert.True(clipped.InlierCount >= pts.Count - (pts.Count / 10 + 1));
    }

    // =========================================================================
    // 5. Apex-Free 6-DOF GN Cone (Shallow 1 deg Draft + 1-Strip Chamfer)
    // =========================================================================

    [Fact]
    public void NonlinearFitters_apex_free_cone_fits_shallow_1_deg_draft_and_1_strip_chamfer()
    {
        var axis = new Vec3(-0.4, 0.8, 0.45).Normalized();
        var (e1, e2) = Basis(axis);
        var anchor = new Vec3(-12.0, 30.0, 18.0);

        // Case A: Shallow 1.0 deg draft cone (apex is ~573 mm away, > 16x mesh diagonal!).
        double shallowPhi = 1.0 * Math.PI / 180.0;
        var shallowPts = new List<Vec3>();
        var shallowNorms = new List<Vec3>();
        for (int r = 0; r <= 4; r++)
        {
            double t = -10.0 + 5.0 * r;
            double rad = 10.0 + t * Math.Tan(shallowPhi);
            for (int s = 0; s < 32; s++)
            {
                double a = 2.0 * Math.PI * s / 32;
                var radial = e1 * Math.Cos(a) + e2 * Math.Sin(a);
                shallowPts.Add(anchor + axis * t + radial * rad);
                shallowNorms.Add((radial * Math.Cos(shallowPhi) - axis * Math.Sin(shallowPhi)).Normalized());
            }
        }

        var afShallow = NonlinearFitters.FitConeApexFree(shallowPts, shallowNorms, tol: 1e-4, diag: 35.0);
        Assert.NotNull(afShallow);
        Assert.Equal(shallowPhi, Math.Abs(afShallow!.HalfAngleRad), 5);
        Assert.True(Math.Abs(Vec3.Dot(afShallow.Axis, axis)) > 0.999999);
        Assert.True(afShallow.OrthogonalMax < 1e-8);

        // Fitters.FitCone also recovers the shallow 1 deg cone despite distant apex.
        var coneShallow = Fitters.FitCone(shallowPts, shallowNorms, tol: 1e-4, diag: 35.0);
        Assert.NotNull(coneShallow);
        Assert.Equal(shallowPhi, coneShallow!.HalfAngle, 4);

        // Case B: 1-strip 45 deg chamfer (ONLY 2 axial height rings!).
        double chamferPhi = 45.0 * Math.PI / 180.0;
        var chamferPts = new List<Vec3>();
        var chamferNorms = new List<Vec3>();
        for (int r = 0; r <= 1; r++)
        {
            double t = r == 0 ? 0.0 : 1.5;
            double rad = 8.0 + t * Math.Tan(chamferPhi);
            for (int s = 0; s < 24; s++)
            {
                double a = 2.0 * Math.PI * s / 24;
                var radial = e1 * Math.Cos(a) + e2 * Math.Sin(a);
                chamferPts.Add(anchor + axis * t + radial * rad);
                chamferNorms.Add((radial * Math.Cos(chamferPhi) - axis * Math.Sin(chamferPhi)).Normalized());
            }
        }

        var afChamfer = NonlinearFitters.FitConeApexFree(chamferPts, chamferNorms, tol: 1e-4, diag: 25.0);
        Assert.NotNull(afChamfer);
        Assert.Equal(chamferPhi, Math.Abs(afChamfer!.HalfAngleRad), 5);
        Assert.True(Math.Abs(Vec3.Dot(afChamfer.Axis, axis)) > 0.999999);
        Assert.True(afChamfer.OrthogonalMax < 1e-8);

        var coneChamfer = Fitters.FitCone(chamferPts, chamferNorms, tol: 1e-4, diag: 25.0);
        Assert.NotNull(coneChamfer);
        Assert.Equal(chamferPhi, coneChamfer!.HalfAngle, 5);
    }

    // =========================================================================
    // 6. Centroid-Shifted LM Sphere & Orientation-Independent Latitude Guard
    // =========================================================================

    [Fact]
    public void NonlinearFitters_lm_sphere_and_guard_accept_tilted_35_deg_cap_and_reject_tilted_2_ring_band()
    {
        var poleAxis = new Vec3(0.6, -0.5, 0.62).Normalized();
        var (e1, e2) = Basis(poleAxis);
        var center = new Vec3(120.0, -85.0, 45.0);
        const double radius = 18.0;

        // 35-deg partial spherical cap oriented around arbitrary tilted poleAxis.
        var capPts = new List<Vec3>();
        double maxTheta = 35.0 * Math.PI / 180.0;
        for (int ring = 1; ring <= 6; ring++)
        {
            double theta = maxTheta * ring / 6.0;
            double z = radius * Math.Cos(theta);
            double rr = radius * Math.Sin(theta);
            for (int s = 0; s < 24; s++)
            {
                double a = 2.0 * Math.PI * s / 24;
                var dir = poleAxis * z + (e1 * Math.Cos(a) + e2 * Math.Sin(a)) * rr;
                capPts.Add(center + dir);
            }
        }

        var sphere = Fitters.FitSphere(capPts, tol: 1e-4, diag: 30.0);
        Assert.NotNull(sphere);
        Assert.Equal(radius, sphere!.Radius, 5);
        Assert.True((sphere.Center - center).Length < 1e-5);
        Assert.True(PrimitiveClassifier.PlausibleSphere(capPts, sphere, diag: 30.0));

        // Tilted 2-ring cylinder band along the SAME arbitrary poleAxis:
        // algebraic sphere fits it to 1e-15, so the orientation-independent latitude guard MUST reject it!
        var bandPts = new List<Vec3>();
        foreach (double h in new[] { -6.0, 6.0 })
        {
            for (int s = 0; s < 32; s++)
            {
                double a = 2.0 * Math.PI * s / 32;
                bandPts.Add(center + poleAxis * h + (e1 * Math.Cos(a) + e2 * Math.Sin(a)) * 10.0);
            }
        }
        var bogusSphere = Fitters.FitSphere(bandPts, tol: 1e-4, diag: 30.0);
        Assert.NotNull(bogusSphere);
        Assert.False(PrimitiveClassifier.PlausibleSphere(bandPts, bogusSphere!, diag: 30.0));
    }

    // =========================================================================
    // 7. Partial Concave Toroidal Fillet (90 deg x 90 deg)
    // =========================================================================

    [Fact]
    public void NonlinearFitters_torus_captures_partial_90x90_concave_toroidal_fillet()
    {
        var axis = new Vec3(0.25, 0.75, -0.61).Normalized();
        var (e1, e2) = Basis(axis);
        var center = new Vec3(14.0, -9.0, 22.0);
        const double majorR = 16.0;
        const double minorR = 4.0;
        const int nu = 12, nv = 12;

        // Build a 90 deg x 90 deg CONCAVE toroidal fillet mesh (normals point TOWARD spine circle!).
        var verts = new List<Vec3>();
        var idx = new List<int>();
        for (int i = 0; i <= nu; i++)
        {
            double u = (Math.PI / 2.0) * i / nu;
            var radialU = e1 * Math.Cos(u) + e2 * Math.Sin(u);
            var spine = center + radialU * majorR;
            for (int j = 0; j <= nv; j++)
            {
                // Inner-bottom concave fillet arc: v in [pi, 1.5*pi]
                double v = Math.PI + (Math.PI / 2.0) * j / nv;
                var tubeOut = radialU * Math.Cos(v) + axis * Math.Sin(v);
                verts.Add(spine + tubeOut * minorR);
            }
        }

        int Id(int i, int j) => i * (nv + 1) + j;
        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                // Reversed winding so triangle normals point INWARD toward spine circle (concave fillet!).
                idx.AddRange(new[] { Id(i, j), Id(i + 1, j + 1), Id(i + 1, j) });
                idx.AddRange(new[] { Id(i, j), Id(i, j + 1), Id(i + 1, j + 1) });
            }
        }

        var mesh = new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
        var allTris = Enumerable.Range(0, mesh.TriangleCount).ToArray();
        var (pts, norms) = TorusFitTests.PointsAndNormals(mesh, allTris);

        // Verify mesh normals genuinely point inward (negative dot with outward torus normal).
        var truth = new TorusPrimitive { PointOnAxis = center, Axis = axis, MajorRadius = majorR, MinorRadius = minorR };
        double meanSignedDot = pts.Select((p, k) => Vec3.Dot(norms[k], truth.NormalAt(p))).Average();
        Assert.True(meanSignedDot < -0.95, $"Expected inward concave normals, got meanSignedDot={meanSignedDot:F3}");

        var tor = Fitters.FitTorus(pts, norms, tol: 1e-3, diag: mesh.Diagonal, allowPartial: true);
        Assert.NotNull(tor);
        Assert.Equal(majorR, tor!.MajorRadius, 3);
        Assert.Equal(minorR, tor.MinorRadius, 3);
        Assert.True(Math.Abs(Vec3.Dot(tor.Axis, axis)) > 0.9999);
        Assert.True((tor.PointOnAxis - center).Length < 1e-3);
        Assert.True(tor.FitMax < 1e-5);

        // FitRegion also classifies the 90x90 concave toroidal fillet as TorusPrimitive!
        var regionPrim = PrimitiveClassifier.FitRegion(mesh, allTris, tol: 1e-3, diag: mesh.Diagonal);
        var regionTor = Assert.IsType<TorusPrimitive>(regionPrim);
        Assert.Equal(majorR, regionTor.MajorRadius, 3);
        Assert.Equal(minorR, regionTor.MinorRadius, 3);
    }

    // =========================================================================
    // 8. Transition Rim Peeling
    // =========================================================================

    [Fact]
    public void TransitionRimPeeler_strips_tilted_fillet_rim_and_preserves_clean_walls()
    {
        // 10x10 grid on z=0 where the outermost ring (i=0,10 or j=0,10) bends downward by 0.25 mm
        // (~14 deg normal tilt), simulating fillet-tangency bleed into a flat wall.
        const int g = 10;
        var verts = new Vec3[(g + 1) * (g + 1)];
        for (int j = 0; j <= g; j++)
        {
            for (int i = 0; i <= g; i++)
            {
                bool onRim = i == 0 || i == g || j == 0 || j == g;
                verts[j * (g + 1) + i] = new Vec3(i, j, onRim ? -0.25 : 0.0);
            }
        }
        var idx = new List<int>(g * g * 6);
        for (int j = 0; j < g; j++)
        {
            for (int i = 0; i < g; i++)
            {
                int a = j * (g + 1) + i, b = a + 1, c = a + (g + 1) + 1, d = a + (g + 1);
                idx.AddRange(new[] { a, b, c, a, c, d });
            }
        }

        var mesh = new MeshData { Vertices = verts, Indices = idx.ToArray() };
        var topo = MeshTopology.Build(mesh);
        var allTris = Enumerable.Range(0, mesh.TriangleCount).ToArray();
        var loosePlane = Fitters.FitPlane(verts, tol: 0.5)!;
        Assert.NotNull(loosePlane);

        var (peeledTris, peeledPrim) = PrimitiveClassifier.PeelTransitionRims(mesh, topo, allTris, loosePlane, tol: 0.5);
        var peeledPlane = Assert.IsType<PlanePrimitive>(peeledPrim);
        // The 8x8 interior = 128 triangles (81 vertices >= 50% of 121 vertices), all exactly on z=0!
        Assert.Equal(128, peeledTris.Length);
        Assert.True(peeledPlane.FitMax < 1e-9, $"Expected exact z=0 core after peeling, got FitMax={peeledPlane.FitMax}");

        // Clean flat grid with zero rim tilt peels 0 triangles.
        var cleanVerts = verts.Select(p => new Vec3(p.X, p.Y, 0.0)).ToArray();
        var cleanMesh = new MeshData { Vertices = cleanVerts, Indices = mesh.Indices };
        var cleanTopo = MeshTopology.Build(cleanMesh);
        var cleanPlane = Fitters.FitPlane(cleanVerts, tol: 1e-3)!;
        var (keptClean, _) = PrimitiveClassifier.PeelTransitionRims(cleanMesh, cleanTopo, allTris, cleanPlane, tol: 1e-3);
        Assert.Equal(allTris.Length, keptClean.Length);
    }

    // =========================================================================
    // 9. Flatness-First Seeding, Origin-Shifted Moments, Height-Quadric & 2-Plane EM Split
    // =========================================================================

    [Fact]
    public void FlatnessFirst_seeding_origin_shifted_moments_and_height_quadric_discriminate_curvature()
    {
        // Origin-shifted plane moments stay exact at coordinates 10^6 mm from world origin.
        var offset = new Vec3(1_000_000.0, -2_000_000.0, 3_000_000.0);
        var nTrue = new Vec3(0.2, -0.5, 0.84).Normalized();
        var (uA, vA) = Basis(nTrue);
        var mom = new OriginShiftedPlaneMoments(offset);
        for (int i = -4; i <= 4; i++)
            for (int j = -4; j <= 4; j++)
                mom.Add(offset + uA * (i * 2.0) + vA * (j * 2.0));
        Assert.True(mom.TryFitPlane(out _, out var nFit, out _, out _, out double rms));
        Assert.True(Math.Abs(Vec3.Dot(nFit, nTrue)) > 0.999999999);
        Assert.True(rms < 1e-9);

        // Height-quadric: noisy flat plane -> IsCurved == false; curved cylinder strip -> IsCurved == true.
        ulong rng = 0x9E3779B97F4A7C15UL;
        double NextNoise()
        {
            rng ^= rng >> 12; rng ^= rng << 25; rng ^= rng >> 27;
            double u = ((rng * 2685821657736338717UL) >> 11) * (1.0 / (1UL << 53));
            return (u - 0.5) * 0.1;
        }

        var noisyFlat = new List<Vec3>();
        var curvedStrip = new List<Vec3>();
        for (int i = 0; i <= 12; i++)
        {
            for (int j = 0; j <= 6; j++)
            {
                noisyFlat.Add(new Vec3(i, j, NextNoise()));
                double ang = (Math.PI / 6.0) * i / 12.0; // 30-deg cylinder arc
                curvedStrip.Add(new Vec3(10.0 * Math.Cos(ang), 10.0 * Math.Sin(ang), j));
            }
        }

        var qFlat = HeightSurfaceFitter.FitHeightQuadric(noisyFlat);
        var qCurve = HeightSurfaceFitter.FitHeightQuadric(curvedStrip);
        Assert.NotNull(qFlat);
        Assert.NotNull(qCurve);
        Assert.False(qFlat!.IsCurved, $"Noisy flat plane must not look curved (planeRms={qFlat.PlaneRms}, quadRms={qFlat.QuadricRms})");
        Assert.True(qCurve!.IsCurved, $"30-deg cylinder strip must look curved (planeRms={qCurve.PlaneRms}, quadRms={qCurve.QuadricRms}, sag={qCurve.Sagitta})");

        // Flatness-bucketed seed ordering puts flat wall interior strictly before curved fillet triangles.
        var verts = new List<Vec3>();
        var idx = new List<int>();
        // 6 flat columns (x = 0..6) meeting 4 curved fillet columns (bending 10 deg per step)
        const int rows = 4;
        var profile = new List<(double X, double Z)>();
        for (int c = 0; c <= 6; c++) profile.Add((c * 2.0, 0.0));
        for (int k = 1; k <= 4; k++)
        {
            double a = k * 10.0 * Math.PI / 180.0;
            profile.Add((12.0 + 4.0 * Math.Sin(a), -4.0 * (1.0 - Math.Cos(a))));
        }
        for (int r = 0; r <= rows; r++)
            foreach (var (x, z) in profile)
                verts.Add(new Vec3(x, r * 2.0, z));
        int stride = profile.Count;
        for (int r = 0; r < rows; r++)
            for (int c = 0; c < stride - 1; c++)
            {
                int a = r * stride + c, b = a + 1, cc = a + stride + 1, d = a + stride;
                idx.AddRange(new[] { a, b, cc, a, cc, d });
            }

        var flatFilletMesh = new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
        var ffTopo = MeshTopology.Build(flatFilletMesh);
        var seedOrder = RegionGrower.ComputeFlatnessSeedOrder(flatFilletMesh, ffTopo);
        // The very first seed must lie strictly inside the flat interior (x < 10, z == 0).
        var firstCentroid = flatFilletMesh.Centroid(seedOrder[0]);
        Assert.True(firstCentroid.X < 10.0 && Math.Abs(firstCentroid.Z) < 1e-9,
            $"Expected flat interior seed first, got centroid {firstCentroid}");
    }

    [Fact]
    public void TwoPlaneEmSplit_splits_shallow_8_deg_crease_and_refuses_smooth_cylinder_arc()
    {
        // Case A: Two flat walls meeting at a shallow 8 deg roof crease (< 12 deg dihedral flood).
        double slope = Math.Tan(8.0 * Math.PI / 180.0);
        var roofVerts = new List<Vec3>();
        var roofIdx = new List<int>();
        const int nx = 10, ny = 6; // x in [-5..+5], crease at x=0
        for (int j = 0; j <= ny; j++)
            for (int i = 0; i <= nx; i++)
            {
                double x = (i - nx / 2) * 2.0;
                double z = x <= 0 ? 0.0 : -x * slope;
                roofVerts.Add(new Vec3(x, j * 2.0, z));
            }
        for (int j = 0; j < ny; j++)
            for (int i = 0; i < nx; i++)
            {
                int a = j * (nx + 1) + i, b = a + 1, c = a + (nx + 1) + 1, d = a + (nx + 1);
                roofIdx.AddRange(new[] { a, b, c, a, c, d });
            }

        var roofMesh = new MeshData { Vertices = roofVerts.ToArray(), Indices = roofIdx.ToArray() };
        var roofTris = Enumerable.Range(0, roofMesh.TriangleCount).ToArray();

        var split = HeightSurfaceFitter.TrySplitTwoPlanes(roofMesh, roofTris, tol: 0.01);
        Assert.NotNull(split);
        Assert.Equal(roofMesh.TriangleCount, split!.TrianglesA.Length + split.TrianglesB.Length);
        Assert.Equal(60, split.TrianglesA.Length);
        Assert.Equal(60, split.TrianglesB.Length);
        Assert.True(split.TwoPlaneRms < 1e-9);
        Assert.True(split.TwoPlaneRms < split.SingleQuadricRms * 0.1);
        double creaseDeg = MeshTopology.UnsignedDihedralRad(split.PlaneA.Normal, split.PlaneB.Normal) * 180.0 / Math.PI;
        Assert.Equal(8.0, creaseDeg, 3);

        // End-to-end PrimitiveClassifier splits the 8-deg crease into 2 exact planes!
        var classifiedRoof = PrimitiveClassifier.Classify(roofMesh, PrimitiveClassifier.Options.Default(0.01));
        Assert.Equal(2, classifiedRoof.Count);
        Assert.All(classifiedRoof, r => Assert.IsType<PlanePrimitive>(r.Primitive));

        // Case B: Smooth 16-deg cylinder arc — 1 quadric beats 2 planes, so TrySplitTwoPlanes MUST refuse!
        var arcVerts = new List<Vec3>();
        var arcIdx = new List<int>();
        for (int j = 0; j <= ny; j++)
            for (int i = 0; i <= nx; i++)
            {
                double a = (16.0 * Math.PI / 180.0) * i / nx;
                arcVerts.Add(new Vec3(20.0 * Math.Cos(a), 20.0 * Math.Sin(a), j * 2.0));
            }
        for (int j = 0; j < ny; j++)
            for (int i = 0; i < nx; i++)
            {
                int a = j * (nx + 1) + i, b = a + 1, c = a + (nx + 1) + 1, d = a + (nx + 1);
                arcIdx.AddRange(new[] { a, b, c, a, c, d });
            }

        var arcMesh = new MeshData { Vertices = arcVerts.ToArray(), Indices = arcIdx.ToArray() };
        var arcTris = Enumerable.Range(0, arcMesh.TriangleCount).ToArray();
        Assert.Null(HeightSurfaceFitter.TrySplitTwoPlanes(arcMesh, arcTris, tol: 0.05));
    }

    // =========================================================================
    // 10. Full Coaxial / Concentric Surface Merging
    // =========================================================================

    [Fact]
    public void MergeSameSurface_merges_coaxial_cylinders_cones_concentric_spheres_and_coaxial_tori()
    {
        // Build a single mesh holding pairs of matching primitives + one mismatched radius cylinder.
        var verts = new List<Vec3>();
        var idx = new List<int>();

        int[] AddCylinderArc(double r, double a0, double a1, double z0, double z1, double ox = 0)
        {
            int startTri = idx.Count / 3;
            int vBase = verts.Count;
            const int segs = 12;
            for (int i = 0; i <= segs; i++)
            {
                double a = a0 + (a1 - a0) * i / segs;
                verts.Add(new Vec3(ox + r * Math.Cos(a), r * Math.Sin(a), z0));
                verts.Add(new Vec3(ox + r * Math.Cos(a), r * Math.Sin(a), z1));
            }
            for (int i = 0; i < segs; i++)
            {
                int b0 = vBase + i * 2, b1 = b0 + 2;
                idx.AddRange(new[] { b0, b1, b1 + 1, b0, b1 + 1, b0 + 1 });
            }
            return Enumerable.Range(startTri, segs * 2).ToArray();
        }

        int[] AddConeArc(double r0, double r1, double a0, double a1, double z0, double z1)
        {
            int startTri = idx.Count / 3;
            int vBase = verts.Count;
            const int segs = 12;
            for (int i = 0; i <= segs; i++)
            {
                double a = a0 + (a1 - a0) * i / segs;
                verts.Add(new Vec3(r0 * Math.Cos(a), r0 * Math.Sin(a), z0));
                verts.Add(new Vec3(r1 * Math.Cos(a), r1 * Math.Sin(a), z1));
            }
            for (int i = 0; i < segs; i++)
            {
                int b0 = vBase + i * 2, b1 = b0 + 2;
                idx.AddRange(new[] { b0, b1, b1 + 1, b0, b1 + 1, b0 + 1 });
            }
            return Enumerable.Range(startTri, segs * 2).ToArray();
        }

        int[] AddSpherePatch(Vec3 c, double r, double u0, double u1)
        {
            int startTri = idx.Count / 3;
            int vBase = verts.Count;
            const int nu = 6, nv = 6;
            for (int i = 0; i <= nu; i++)
            {
                double u = u0 + (u1 - u0) * i / nu;
                for (int j = 0; j <= nv; j++)
                {
                    double v = -0.6 + 1.2 * j / nv;
                    verts.Add(c + new Vec3(r * Math.Cos(v) * Math.Cos(u), r * Math.Cos(v) * Math.Sin(u), r * Math.Sin(v)));
                }
            }
            int Id(int i, int j) => vBase + i * (nv + 1) + j;
            for (int i = 0; i < nu; i++)
                for (int j = 0; j < nv; j++)
                    idx.AddRange(new[] { Id(i, j), Id(i + 1, j), Id(i + 1, j + 1), Id(i, j), Id(i + 1, j + 1), Id(i, j + 1) });
            return Enumerable.Range(startTri, nu * nv * 2).ToArray();
        }

        int[] AddTorusPatch(Vec3 c, double majorR, double minorR, double u0, double u1)
        {
            int startTri = idx.Count / 3;
            int vBase = verts.Count;
            const int nu = 6, nv = 6;
            for (int i = 0; i <= nu; i++)
            {
                double u = u0 + (u1 - u0) * i / nu;
                for (int j = 0; j <= nv; j++)
                {
                    double v = 0.2 + 1.2 * j / nv;
                    verts.Add(c + new Vec3((majorR + minorR * Math.Cos(v)) * Math.Cos(u),
                                           (majorR + minorR * Math.Cos(v)) * Math.Sin(u),
                                           minorR * Math.Sin(v)));
                }
            }
            int Id(int i, int j) => vBase + i * (nv + 1) + j;
            for (int i = 0; i < nu; i++)
                for (int j = 0; j < nv; j++)
                    idx.AddRange(new[] { Id(i, j), Id(i + 1, j), Id(i + 1, j + 1), Id(i, j), Id(i + 1, j + 1), Id(i, j + 1) });
            return Enumerable.Range(startTri, nu * nv * 2).ToArray();
        }

        var cylA = AddCylinderArc(10, 0, Math.PI, 0, 10);
        var cylB = AddCylinderArc(10, Math.PI, 2 * Math.PI, 0, 10);
        var cylDiffR = AddCylinderArc(12, 0, Math.PI, 0, 10);
        var coneA = AddConeArc(10, 5, 0, Math.PI, 0, 10);
        var coneB = AddConeArc(10, 5, Math.PI, 2 * Math.PI, 0, 10);
        var sphA = AddSpherePatch(new Vec3(30, 0, 0), 8, 0, Math.PI / 2);
        var sphB = AddSpherePatch(new Vec3(30, 0, 0), 8, Math.PI / 2, Math.PI);
        var torA = AddTorusPatch(new Vec3(60, 0, 0), 12, 3, 0, Math.PI / 2);
        var torB = AddTorusPatch(new Vec3(60, 0, 0), 12, 3, Math.PI / 2, Math.PI);

        var mesh = new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
        double ha = Math.Atan(5.0 / 10.0);

        var regions = new List<ClassifiedRegion>
        {
            new(cylA, new CylinderPrimitive { PointOnAxis = Vec3.Zero, Axis = new Vec3(0, 0, 1), Radius = 10 }, new Vec3(0, 1, 0), 100),
            new(cylB, new CylinderPrimitive { PointOnAxis = new Vec3(0, 0, 5), Axis = new Vec3(0, 0, -1), Radius = 10 }, new Vec3(0, -1, 0), 100),
            new(cylDiffR, new CylinderPrimitive { PointOnAxis = Vec3.Zero, Axis = new Vec3(0, 0, 1), Radius = 12 }, new Vec3(0, 1, 0), 120),
            new(coneA, new ConePrimitive { Apex = new Vec3(0, 0, 20), Axis = new Vec3(0, 0, -1), HalfAngle = ha }, new Vec3(0, 1, 0), 80),
            new(coneB, new ConePrimitive { Apex = new Vec3(0, 0, 20), Axis = new Vec3(0, 0, -1), HalfAngle = ha }, new Vec3(0, -1, 0), 80),
            new(sphA, new SpherePrimitive { Center = new Vec3(30, 0, 0), Radius = 8 }, new Vec3(1, 0, 0), 50),
            new(sphB, new SpherePrimitive { Center = new Vec3(30, 0, 0), Radius = 8 }, new Vec3(0, 1, 0), 50),
            new(torA, new TorusPrimitive { PointOnAxis = new Vec3(60, 0, 0), Axis = new Vec3(0, 0, 1), MajorRadius = 12, MinorRadius = 3 }, new Vec3(1, 0, 0), 60),
            new(torB, new TorusPrimitive { PointOnAxis = new Vec3(60, 0, 0), Axis = new Vec3(0, 0, -1), MajorRadius = 12, MinorRadius = 3 }, new Vec3(0, 1, 0), 60),
        };

        var merged = PrimitiveClassifier.MergeSameSurface(mesh, regions, tol: 1e-3);

        // 2 coaxial R=10 cylinders merged + 1 R=12 cylinder kept separate = 2 cylinders
        Assert.Equal(2, merged.Count(r => r.Primitive is CylinderPrimitive));
        Assert.Single(merged, r => r.Primitive is CylinderPrimitive c && Math.Abs(c.Radius - 10) < 1e-6 && r.Triangles.Length == cylA.Length + cylB.Length);
        // 2 coaxial cones -> 1 cone
        Assert.Single(merged, r => r.Primitive is ConePrimitive && r.Triangles.Length == coneA.Length + coneB.Length);
        // 2 concentric spheres -> 1 sphere
        Assert.Single(merged, r => r.Primitive is SpherePrimitive && r.Triangles.Length == sphA.Length + sphB.Length);
        // 2 coaxial tori -> 1 torus
        Assert.Single(merged, r => r.Primitive is TorusPrimitive && r.Triangles.Length == torA.Length + torB.Length);
    }

    // =========================================================================
    // 11. Global Primitive Constraint Alignment (Strictly Monotone)
    // =========================================================================

    [Fact]
    public void GlobalConstraintAligner_snaps_within_tolerance_and_strictly_rejects_overshoot()
    {
        var verts = new List<Vec3>();
        var idx = new List<int>();

        int[] AddQuad(Vec3 a, Vec3 b, Vec3 c, Vec3 d)
        {
            int start = idx.Count / 3;
            int v0 = verts.Count;
            verts.AddRange(new[] { a, b, c, d });
            idx.AddRange(new[] { v0, v0 + 1, v0 + 2, v0, v0 + 2, v0 + 3 });
            return new[] { start, start + 1 };
        }

        int[] AddCylinder(Vec3 center, Vec3 axis, double r, double h, int segs = 24)
        {
            var (e1, e2) = Basis(axis);
            int start = idx.Count / 3;
            int vBase = verts.Count;
            for (int i = 0; i < segs; i++)
            {
                double a = 2.0 * Math.PI * i / segs;
                var rad = (e1 * Math.Cos(a) + e2 * Math.Sin(a)) * r;
                verts.Add(center + rad);
                verts.Add(center + axis * h + rad);
            }
            for (int i = 0; i < segs; i++)
            {
                int b0 = vBase + i * 2, b1 = vBase + ((i + 1) % segs) * 2;
                idx.AddRange(new[] { b0, b1, b1 + 1, b0, b1 + 1, b0 + 1 });
            }
            return Enumerable.Range(start, segs * 2).ToArray();
        }

        // 1) Small 2 mm plane tilted 0.25 deg from +Z (snapping to +Z moves vertices by 0.0044 mm <= 0.02 mm).
        double tiltSmall = 0.25 * Math.PI / 180.0;
        var nSmall = new Vec3(Math.Sin(tiltSmall), 0, Math.Cos(tiltSmall));
        var tPlane1 = AddQuad(
            new Vec3(-1, -1, Math.Tan(tiltSmall)), new Vec3(1, -1, -Math.Tan(tiltSmall)),
            new Vec3(1, 1, -Math.Tan(tiltSmall)), new Vec3(-1, 1, Math.Tan(tiltSmall)));

        // 2) Second near-coplanar plane shifted by +0.003 mm in Z (snapping coplanar moves each by <= 0.002 mm).
        var tPlane2 = AddQuad(
            new Vec3(10, -1, 0.003), new Vec3(12, -1, 0.003),
            new Vec3(12, 1, 0.003), new Vec3(10, 1, 0.003));

        // 3) Two near-coaxial Z cylinders offset by 0.004 mm in X.
        var tCyl1 = AddCylinder(new Vec3(0, 0, 0), new Vec3(0, 0, 1), r: 5.0, h: 10.0);
        var tCyl2 = AddCylinder(new Vec3(0.004, 0, 15), new Vec3(0, 0, 1), r: 8.0, h: 10.0);

        // 4) Huge 100 mm wide plane tilted 0.4 deg from +Z: snapping to +Z would move edges by 0.35 mm >> 0.02 mm!
        //    STRICT MONOTONICITY MUST REJECT THIS SNAP!
        double tiltWide = 0.40 * Math.PI / 180.0;
        var nWide = new Vec3(0, Math.Sin(tiltWide), Math.Cos(tiltWide));
        double dzWide = 50.0 * Math.Tan(tiltWide);
        var tWide = AddQuad(
            new Vec3(0, -50, 30 + dzWide), new Vec3(10, -50, 30 + dzWide),
            new Vec3(10, 50, 30 - dzWide), new Vec3(0, 50, 30 - dzWide));

        var mesh = new MeshData { Vertices = verts.ToArray(), Indices = idx.ToArray() };
        var regions = new List<ClassifiedRegion>
        {
            new(tPlane1, new PlanePrimitive { Point = Vec3.Zero, Normal = nSmall }, nSmall, 4.0),
            new(tPlane2, new PlanePrimitive { Point = new Vec3(11, 0, 0.003), Normal = new Vec3(0, 0, 1) }, new Vec3(0, 0, 1), 4.0),
            new(tCyl1, new CylinderPrimitive { PointOnAxis = new Vec3(0, 0, 5), Axis = new Vec3(0, 0, 1), Radius = 5.0 }, new Vec3(1, 0, 0), 314.0),
            new(tCyl2, new CylinderPrimitive { PointOnAxis = new Vec3(0.004, 0, 20), Axis = new Vec3(0, 0, 1), Radius = 8.0 }, new Vec3(1, 0, 0), 502.0),
            new(tWide, new PlanePrimitive { Point = new Vec3(5, 0, 30), Normal = nWide }, nWide, 1000.0),
        };

        const double fitTol = 0.02;
        var (aligned, report) = GlobalConstraintAligner.Align(mesh, regions, fitTol, angleTolDeg: 0.5);

        Assert.True(report.DirectionsAligned >= 1);
        Assert.True(report.CoplanarSnaps >= 2);
        Assert.True(report.CoaxialSnaps >= 2);
        Assert.True(report.RejectedSnaps >= 1, "Wide 0.4 deg wall snap must be rejected by strict monotonicity");

        // Plane 1 snapped to exact +Z, coplanar with Plane 2!
        var p1 = Assert.IsType<PlanePrimitive>(aligned[0].Primitive);
        var p2 = Assert.IsType<PlanePrimitive>(aligned[1].Primitive);
        Assert.Equal(1.0, Math.Abs(p1.Normal.Z), 9);
        Assert.Equal(p1.Point.Z, p2.Point.Z, 9);

        // Cylinders 1 & 2 snapped to exact shared axis!
        var c1 = Assert.IsType<CylinderPrimitive>(aligned[2].Primitive);
        var c2 = Assert.IsType<CylinderPrimitive>(aligned[3].Primitive);
        Assert.Equal(c1.PointOnAxis.X, c2.PointOnAxis.X, 9);
        Assert.Equal(c1.PointOnAxis.Y, c2.PointOnAxis.Y, 9);

        // Wide plane 4 stayed tilted at 0.4 deg (NOT corrupted to +Z)!
        var pWide = Assert.IsType<PlanePrimitive>(aligned[4].Primitive);
        Assert.True(Math.Abs(pWide.Normal.Y - nWide.Y) < 1e-9);

        // Strict monotonicity invariant: EVERY aligned region's max vertex residual <= fitTol.
        for (int i = 0; i < aligned.Count; i++)
        {
            foreach (int t in aligned[i].Triangles)
                for (int k = 0; k < 3; k++)
                    Assert.True(Math.Abs(aligned[i].Primitive.DistanceTo(mesh.V(t, k))) <= fitTol + 1e-12);
        }
    }

    // =========================================================================
    // 12. End-to-End Conversion Quality Benchmark on hose_filleted_3780.stl
    // =========================================================================

    [Fact]
    public void EndToEnd_hose_filleted_3780_converts_to_compact_valid_analytic_solid()
    {
        const string path = @"C:\Users\Berke\.gemini\antigravity\brain\ea5d848d-1bdf-48fa-849a-d29d8a4af00f\scratch\hose_filleted_3780.stl";
        if (!File.Exists(path)) return;

        string work = Path.Combine(Path.GetTempPath(), $"meshsmith-hose-nextgen-{Guid.NewGuid():N}");
        Directory.CreateDirectory(work);
        try
        {
            var result = ConversionPipeline.Run(path, new ConversionOptions
            {
                WorkingDirectory = work,
                WriteIges = false
            });

            Assert.True(result.IsValidSolid, string.Join("; ", result.Warnings));
            Assert.True(result.Accepted);
            Assert.Equal(1, result.SolidCount);
            Assert.Equal(0, result.FreeEdges);
            Assert.Equal(ArtifactStatus.Verified, result.Artifact.Status);

            // Phase 0/2 baseline: 1,189 faces, 66.7% analytic coverage, 1,260 faceted triangles.
            // Next-gen prismatic engine recovers all 20 exact analytic surfaces (0 faceted triangles).
            Assert.True(result.FaceCount <= 60,
                $"Expected compact analytic solid (<= 60 faces vs Phase 0's 1,189), got {result.FaceCount}");
            Assert.Equal(0, result.FacetedTriangles);
            Assert.True(result.DeliveredCoverage >= 0.99,
                string.Create(CultureInfo.InvariantCulture,
                    $"Expected >= 99% analytic coverage, got {result.DeliveredCoverage:P2}"));
            Assert.True(result.SurfaceDeviation <= 0.02,
                string.Create(CultureInfo.InvariantCulture,
                    $"Expected surface deviation <= 0.02 mm, got {result.SurfaceDeviation:F6} mm"));
        }
        finally
        {
            try { Directory.Delete(work, recursive: true); } catch (IOException) { }
        }
    }

    // =========================================================================
    // Helpers
    // =========================================================================

    private static (Vec3 E1, Vec3 E2) Basis(Vec3 axis)
    {
        var helper = Math.Abs(axis.Z) < 0.9 ? new Vec3(0, 0, 1) : new Vec3(1, 0, 0);
        var e1 = Vec3.Cross(helper, axis).Normalized();
        var e2 = Vec3.Cross(axis, e1).Normalized();
        return (e1, e2);
    }

    private static List<(Vec3 A, Vec3 B, Vec3 C)> CubeTriangles(double ox, double oy, double oz, double s)
    {
        var v = new Vec3[8];
        for (int i = 0; i < 8; i++)
            v[i] = new Vec3(ox + ((i & 1) != 0 ? s : 0),
                            oy + ((i & 2) != 0 ? s : 0),
                            oz + ((i & 4) != 0 ? s : 0));
        int[] quads = { 0, 3, 2, 1, 4, 5, 6, 7, 0, 1, 5, 4, 1, 2, 6, 5, 2, 3, 7, 6, 3, 0, 4, 7 };
        var tris = new List<(Vec3, Vec3, Vec3)>(12);
        for (int q = 0; q < quads.Length; q += 4)
        {
            tris.Add((v[quads[q]], v[quads[q + 1]], v[quads[q + 2]]));
            tris.Add((v[quads[q]], v[quads[q + 2]], v[quads[q + 3]]));
        }
        return tris;
    }
}
