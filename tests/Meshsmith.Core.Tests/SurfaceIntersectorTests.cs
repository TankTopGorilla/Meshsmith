using Meshsmith.Core.Brep;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Rag;
using Occt;
using Xunit;

namespace Meshsmith.Core.Tests;

public class SurfaceIntersectorTests
{
    private static readonly CylinderPrimitive Cyl = new()
    { PointOnAxis = new Vec3(0, 0, 0), Axis = new Vec3(0, 0, 1), Radius = 20 };

    private static readonly PlanePrimitive Flat = new()
    { Point = new Vec3(0, 0, 5), Normal = new Vec3(0, 0, 1) };

    [Fact]
    public void Cylinder_meets_a_plane_in_exactly_one_closed_curve()
    {
        var pieces = SurfaceIntersector.Intersect(Cyl, Flat,
            SurfaceFactory.Create(Cyl), SurfaceFactory.Create(Flat));

        var piece = Assert.Single(pieces);
        Assert.True(piece.Closed);

        // Every sample lies on the plane (z = 5) and on the cylinder (r = 20).
        for (int k = 0; k <= 32; k++)
        {
            double t = piece.T0 + (piece.T1 - piece.T0) * k / 32.0;
            var p = piece.Curve.Value(t);
            Assert.Equal(20.0, Math.Sqrt(p.X * p.X + p.Y * p.Y), 6);
            Assert.Equal(5.0, p.Z, 6);
        }
    }

    [Fact]
    public void Parallel_planes_intersect_in_nothing_and_do_not_throw()
    {
        var a = new PlanePrimitive { Point = new Vec3(0, 0, 0), Normal = new Vec3(0, 0, 1) };
        var b = new PlanePrimitive { Point = new Vec3(0, 0, 5), Normal = new Vec3(0, 0, 1) };

        var pieces = SurfaceIntersector.Intersect(a, b, SurfaceFactory.Create(a), SurfaceFactory.Create(b));
        Assert.Empty(pieces);
    }

    [Fact]
    public void Coincident_planes_intersect_in_nothing_and_do_not_throw()
    {
        var a = new PlanePrimitive { Point = new Vec3(0, 0, 0), Normal = new Vec3(0, 0, 1) };
        var b = new PlanePrimitive { Point = new Vec3(0, 0, 0), Normal = new Vec3(0, 0, 1) };

        Assert.Empty(SurfaceIntersector.Intersect(a, b, SurfaceFactory.Create(a), SurfaceFactory.Create(b)));
    }

    [Fact]
    public void Duplicate_pieces_are_filtered()
    {
        // CORRECTED against measurement - the plan's premise here is wrong on this binding.
        //
        // The plan says IntSS(cyl, cyl) returns 3 lines "for the 2 curves that exist". It returns
        // 3 lines for 3 DISTINCT loci: x = -20 arrives as one closed curve, and x = +20 arrives as
        // that same ellipse split into two OPEN halves that meet end-to-end (arc1.end to arc3.start
        // = 2.8e-15). Nothing is a duplicate. Measured over 268 multi-line pairs from 500 random
        // pairs, plus every targeted construction tried: zero duplicate loci.
        //
        // So the gate is the property the name promises - no returned piece is the same curve as
        // another - plus the exact count, which is what catches a kernel that starts duplicating.
        // The plan's `Count <= 2` would have failed on a correct result.
        var cylX = new CylinderPrimitive
        { PointOnAxis = new Vec3(0, 0, 0), Axis = new Vec3(1, 0, 0), Radius = 12 };

        var pieces = SurfaceIntersector.Intersect(Cyl, cylX,
            SurfaceFactory.Create(Cyl), SurfaceFactory.Create(cylX));

        Assert.Equal(3, pieces.Count);
        for (int i = 0; i < pieces.Count; i++)
            for (int j = 0; j < pieces.Count; j++)
            {
                if (i == j) continue;
                Assert.False(LiesOn(pieces[i], pieces[j]),
                    $"piece {i} duplicates piece {j}: {pieces.Count} pieces survived dedupe");
            }
    }

    [Fact]
    public void A_pair_is_intersected_once_regardless_of_order()
    {
        var first = SurfaceIntersector.Intersect(Cyl, Flat,
            SurfaceFactory.Create(Cyl), SurfaceFactory.Create(Flat));
        var second = SurfaceIntersector.Intersect(Flat, Cyl,
            SurfaceFactory.Create(Flat), SurfaceFactory.Create(Cyl));

        Assert.Equal(first.Count, second.Count);
        // Same locus: sample both and require coincidence to 1e-6.
        var a = first[0];
        var b = second[0];
        for (int k = 0; k <= 16; k++)
        {
            double t = a.T0 + (a.T1 - a.T0) * k / 16.0;
            var pa = a.Curve.Value(t);
            double best = double.MaxValue;
            for (int j = 0; j <= 64; j++)
            {
                double u = b.T0 + (b.T1 - b.T0) * j / 64.0;
                var pb = b.Curve.Value(u);
                double dx = pa.X - pb.X, dy = pa.Y - pb.Y, dz = pa.Z - pb.Z;
                best = Math.Min(best, Math.Sqrt(dx * dx + dy * dy + dz * dz));
            }
            Assert.True(best < 1e-6, $"order changed the locus by {best:E3}");
        }
    }

    [Fact]
    public void The_budget_stops_further_pairs_and_reports_it()
    {
        var budget = new PairBudget(milliseconds: 1);
        var a = SpherePrimitiveFactory(0);
        var b = SpherePrimitiveFactory(50);            // disjoint: cheap, and returns nothing
        Assert.Equal(0, SurfaceIntersector.Intersect(a, b,
            SurfaceFactory.Create(a), SurfaceFactory.Create(b)).Count);

        Assert.True(budget.TryReserve());
        Assert.False(budget.Exhausted);

        // Deterministic replacement for the plan's `Thread.Sleep(5)`: that is a wall-clock race
        // with whatever else the machine is doing, and a flaky gate is worse than a different gate.
        // Reserving in a bounded loop until the budget refuses proves the same thing - the ceiling
        // is enforced and it reports itself - without depending on how long a sleep actually slept.
        // 200 ms is far outside any scheduling jitter that could let 1 ms of budget survive.
        var deadline = System.Diagnostics.Stopwatch.StartNew();
        bool refused = false;
        while (!refused && deadline.ElapsedMilliseconds < 200)
        {
            refused = !budget.TryReserve();
            if (!refused) Thread.Sleep(1);
        }

        Assert.True(refused, "the 1 ms budget still granted reservations after 200 ms of wall clock");
        Assert.True(budget.Exhausted);
        Assert.True(budget.Refused >= 1);
    }

    private static SpherePrimitive SpherePrimitiveFactory(double z) => new()
    { Center = new Vec3(0, 0, z), Radius = 10 };

    /// <summary>True when every sample of <paramref name="a"/> lands within 1e-6 of
    /// <paramref name="b"/> - i.e. a lies on b, so the two are the same locus.</summary>
    private static bool LiesOn(IntersectionPiece a, IntersectionPiece b)
    {
        for (int k = 0; k <= 8; k++)
        {
            double ta = a.T0 + (a.T1 - a.T0) * k / 8.0;
            var pa = a.Curve.Value(ta);
            bool hit = false;
            for (int j = 0; j <= 64; j++)
            {
                double tb = b.T0 + (b.T1 - b.T0) * j / 64.0;
                var pb = b.Curve.Value(tb);
                double dx = pa.X - pb.X, dy = pa.Y - pb.Y, dz = pa.Z - pb.Z;
                if (dx * dx + dy * dy + dz * dz <= 1e-12) { hit = true; break; }
            }
            if (!hit) return false;
        }
        return true;
    }
}
