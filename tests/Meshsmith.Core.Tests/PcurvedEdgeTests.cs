using Meshsmith.Core.Brep;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Rag;
using OCC.Core.BRep;
using OCC.Core.BRepBuilderAPI;
using OCC.Core.BRepLib;
using OCC.Core.Geom;
using OCC.Core.GeomAPI;
using OCC.Core.GeomProjLib;
using OCC.Core.TopAbs;
using OCC.Core.TopExp;
using OCC.Core.TopoDS;
using OCC.Core.gp;
using Xunit;

namespace Meshsmith.Core.Tests;

public class PcurvedEdgeTests
{
    private static Geom_Surface Cylinder() =>
        new Geom_CylindricalSurface(new gp_Ax3(new gp_Pnt(0, 0, 0), new gp_Dir(0, 0, 1)), 20.0);

    [Fact]
    public void A_pcurved_wire_trims_a_curved_surface_exactly()
    {
        // The drawing-board quarter band: u in [0,pi], v in [0,10]. Exact area = pi*20*10.
        var cyl = Cylinder();
        var wire = PcurvedEdgeBuilder.BandWire(cyl, u0: 0, u1: Math.PI, v0: 0, v1: 10);

        // Every edge must carry a 3D curve, not just a pcurve. Measured: with BuildCurves3d skipped,
        // BRep_Tool.Curve returns NULL with span [0,0] on all four edges - while the face AREA stays
        // exactly 628.3185, so the area assertion below cannot see the omission. This loop can.
        int edges = 0;
        for (var ex = new TopExp_Explorer(wire, TopAbs_ShapeEnum.TopAbs_EDGE); ex.More(); ex.Next())
        {
            var e = TopoDS.Edge(ex.Current());
            double f = 0, l = 0;
            var curve = BRep_Tool.Curve(e, ref f, ref l);
            Assert.True(curve is not null && l > f,
                $"band edge {edges} has no usable 3D curve - BuildCurves3d was skipped or failed " +
                $"(span [{f.ToString("F6", System.Globalization.CultureInfo.InvariantCulture)}, " +
                $"{l.ToString("F6", System.Globalization.CultureInfo.InvariantCulture)}])");
            edges++;
        }
        Assert.Equal(4, edges);

        var maker = new BRepBuilderAPI_MakeFace(cyl, wire);
        Assert.True(maker.IsDone());
        Assert.Equal(Math.PI * 20 * 10, maker.Face().Area(), 3);
        // 628.3185 measured; the 3-decimal equality is 1e-3, ~1.6e-6 relative.
    }

    [Fact]
    public void The_same_wire_built_from_bare_3d_lines_has_zero_area()
    {
        // The trap, pinned so nobody "simplifies" BandWire into MakeEdge(pnt, pnt).
        var cyl = Cylinder();
        var a = new BRepBuilderAPI_MakeEdge(
            new gp_Pnt(20, 0, 0), new gp_Pnt(0, 20, 0)).Edge();
        var b = new BRepBuilderAPI_MakeEdge(
            new gp_Pnt(0, 20, 0), new gp_Pnt(0, 20, 10)).Edge();
        var c = new BRepBuilderAPI_MakeEdge(
            new gp_Pnt(0, 20, 10), new gp_Pnt(20, 0, 10)).Edge();
        var d = new BRepBuilderAPI_MakeEdge(
            new gp_Pnt(20, 0, 10), new gp_Pnt(20, 0, 0)).Edge();

        var wire = new BRepBuilderAPI_MakeWire();
        wire.Add(a); wire.Add(b); wire.Add(c); wire.Add(d);

        var maker = new BRepBuilderAPI_MakeFace(cyl, wire.Wire());
        Assert.True(maker.IsDone());                       // it claims success...
        Assert.Equal(0.0, maker.Face().Area(), 6);         // ...and produces nothing
    }

    [Fact]
    public void A_pcurved_edge_gains_a_3d_curve_only_after_BuildCurves3d()
    {
        var cyl = Cylinder();
        var curve = new GeomAPI_IntSS(cyl,
            new Geom_Plane(new gp_Pln(new gp_Pnt(0, 0, 0), new gp_Dir(0, 0, 1))), 1e-7).Line(1);

        // Fact 8, pinned: Curve2d IGNORES the (0, pi) it is asked for and reports the FULL span, so
        // an edge trimmed at pcurve.FirstParameter..LastParameter is the WHOLE circle. The only
        // correct trim is the original 0..pi. Measured on this exact construction: 6.283185.
        var pcurve = GeomProjLib.Curve2d(curve, 0.0, Math.PI, cyl);
        Assert.NotNull(pcurve);
        Assert.Equal(2 * Math.PI, pcurve!.LastParameter() - pcurve.FirstParameter(), 6);

        var edge = PcurvedEdgeBuilder.EdgeOn(cyl, curve, 0, Math.PI);

        // Before: no 3D curve at all (measured span [0,0], null-valued endpoints).
        double f0 = 0, l0 = 0;
        var before = BRep_Tool.Curve(edge, ref f0, ref l0);
        Assert.True(before is null || Math.Abs(l0 - f0) < 1e-12);

        // After BuildCurves3d on the wire that owns it, the 3D curve exists and is the arc.
        var wire = new BRepBuilderAPI_MakeWire();
        wire.Add(edge);
        Assert.True(BRepLib.BuildCurves3d(wire.Wire()));

        double f1 = 0, l1 = 0;
        var after = BRep_Tool.Curve(edge, ref f1, ref l1);
        Assert.NotNull(after);
        Assert.True(l1 > f1);
        var start = after!.Value(f1);
        Assert.Equal(20.0, Math.Sqrt(start.X() * start.X() + start.Y() * start.Y()), 6);
        Assert.Equal(0.0, start.Z(), 6);

        // The HALF arc, not the whole circle the pcurve reports: span pi (a full period is 2*pi)
        // and the far end is (-20, 0, 0) instead of back at the start. Measured: 3.141593 and
        // (-20, 0, 0). An EdgeOn that takes its parameters from the pcurve fails these.
        Assert.Equal(Math.PI, l1 - f1, 6);
        var end = after.Value(l1);
        Assert.Equal(-20.0, end.X(), 6);
        Assert.Equal(0.0, end.Y(), 6);
        Assert.Equal(0.0, end.Z(), 6);
    }

    [Fact]
    public void A_band_wire_rebuilt_3d_curves_are_tighter_than_the_sew_tolerance()
    {
        // THE CROSS-PHASE DEFECT THIS PINS. BRepLib.BuildCurves3d's DEFAULT overload re-derives the
        // 3D curve from the pcurve by approximation and lands 1.475e-6 off an r=20 circle - 15x
        // looser than the 1e-7 sew this feature exists to reach. A body built from such edges cannot
        // close at 1e-7 however its faces are arranged. Measured on an exact half-arc:
        //     default -> radial max 1.475e-6
        //     1e-7    -> radial max 6.052e-9
        //     1e-9    -> radial max 5.891e-10
        // BandWire must therefore pass CurveTolerance. This test fails if it reverts to the default.
        var cyl = Cylinder();
        var wire = PcurvedEdgeBuilder.BandWire(cyl, u0: 0, u1: Math.PI, v0: 0, v1: 10);

        int examined = 0;
        var ex = new TopExp_Explorer(wire, TopAbs_ShapeEnum.TopAbs_EDGE);
        while (ex.More())
        {
            var edge = TopoDS.Edge(ex.Current());
            double f = 0, l = 0;
            var c3 = BRep_Tool.Curve(edge, ref f, ref l);
            if (c3 is not null && l > f)
            {
                // Every point of a cylinder band edge lies ON the r=20 cylinder.
                for (int k = 0; k <= 16; k++)
                {
                    double t = f + (l - f) * k / 16.0;
                    var p = c3.Value(t);
                    double radial = Math.Abs(Math.Sqrt(p.X() * p.X() + p.Y() * p.Y()) - 20.0);
                    Assert.True(radial <= 1e-8,
                        $"edge {examined} departs from the r=20 cylinder by {radial:E3} at sample {k} - " +
                        "looser than 1e-8, so BuildCurves3d ran without CurveTolerance " +
                        $"(the default overload measures 1.475e-6). Examined {examined} edges.");
                }
                examined++;
            }
            ex.Next();   // unconditional: a continue that skips this is an infinite native loop
        }

        Assert.True(examined >= 4, $"only {examined} band edges carried a 3D curve; expected 4");
    }
}
