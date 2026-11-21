using Occt;
using Meshsmith.Core;

// The five facts the RAG fit-extend-intersect design depends on, each printed with the number
// that proves it. Run: dotnet run --project docs/probes/IntsProbe.csproj
internal static class Program
{
    private static int Main()
    {
        NativeLoader.Configure();   // must touch no Occt type
        return Run();               // every Occt type is below this line
    }

    private static int Run()
    {
        var cyl = new Geom_CylindricalSurface(new gp_Ax3(new gp_Pnt(0, 0, 0), new gp_Dir(0, 0, 1)), 20.0);
        var pln = new Geom_Plane(new gp_Pln(new gp_Pnt(0, 0, 0), new gp_Dir(0, 0, 1)));
        var obliq = new Geom_Plane(new gp_Pln(new gp_Pnt(0, 0, 10), new gp_Dir(0.3, 0.2, 1)));

        // 1. IntSS exists, returns a Bezier, and is exact.
        var circ = new GeomAPI_IntSS(cyl, pln, 1e-7);
        var c = circ.Line(1);
        double worst = 0;
        for (int k = 0; k <= 200; k++)
        {
            double t = c.FirstParameter + (c.LastParameter - c.FirstParameter) * k / 200.0;
            var p = c.Value(t);
            worst = Math.Max(worst, Math.Abs(Math.Sqrt(p.X * p.X + p.Y * p.Y) - 20.0));
        }
        Console.WriteLine($"1) IsDone={circ.IsDone} NbLines={circ.NbLines} type={c.GetType().Name} " +
                          $"radialError={worst:E3}");

        // 2. IntSS(a,b) == IntSS(b,a) - so each pair needs ONE call.
        var ba = new GeomAPI_IntSS(pln, cyl, 1e-7).Line(1);
        double sym = 0;
        for (int k = 0; k <= 16; k++)
        {
            double ta = c.FirstParameter + (c.LastParameter - c.FirstParameter) * k / 16.0;
            var pa = c.Value(ta);
            double best = double.MaxValue;
            for (int j = 0; j <= 64; j++)
            {
                double tb = ba.FirstParameter + (ba.LastParameter - ba.FirstParameter) * j / 64.0;
                var pb = ba.Value(tb);
                double dx = pa.X - pb.X, dy = pa.Y - pb.Y, dz = pa.Z - pb.Z;
                best = Math.Min(best, Math.Sqrt(dx * dx + dy * dy + dz * dz));
            }
            sym = Math.Max(sym, best);
        }
        Console.WriteLine($"2) symmetryWorst={sym:E3} (0 means one call per pair)");

        // 3. Zero intersections is not an error.
        var par = new GeomAPI_IntSS(pln, new Geom_Plane(new gp_Pln(new gp_Pnt(0, 0, 5), new gp_Dir(0, 0, 1))), 1e-7);
        var coin = new GeomAPI_IntSS(pln, new Geom_Plane(new gp_Pln(new gp_Pnt(0, 0, 0), new gp_Dir(0, 0, 1))), 1e-7);
        Console.WriteLine($"3) parallel IsDone={par.IsDone} NbLines={par.NbLines} | " +
                          $"coincident IsDone={coin.IsDone} NbLines={coin.NbLines}");

        // 4. Duplicates: cyl x cyl yields 3 lines for 2 curves.
        var cylX = new Geom_CylindricalSurface(new gp_Ax3(new gp_Pnt(0, 0, 0), new gp_Dir(1, 0, 0)), 12.0);
        var cc = new GeomAPI_IntSS(cyl, cylX, 1e-7);
        Console.WriteLine($"4) cycNbLines={cc.NbLines} (2 curves exist -> dedupe required)");

        // 5. The Curve2d trap: it ignores t0/t1 and reports the full span.
        var pc = GeomProjLib.Curve2d(c, 0.0, Math.PI, cyl);
        Console.WriteLine($"5) Curve2d asked (0,pi) reported=[{pc!.FirstParameter:F4},{pc.LastParameter:F4}] " +
                          $"(trim at the ORIGINAL t0..t1, not this)");

        // 6. The drawing-board case: a quarter band with pcurved edges is exact.
        TopoDS_Edge Arc(double v, double u0, double u1) =>
            new BRepBuilderAPI_MakeEdge(
                new Geom2d_TrimmedCurve(new Geom2d_Line(new gp_Pnt2d(u0, v), new gp_Dir2d(1, 0)), 0, u1 - u0),
                cyl, 0, u1 - u0).Edge;
        TopoDS_Edge Seam(double u, double v0, double v1) =>
            new BRepBuilderAPI_MakeEdge(
                new Geom2d_TrimmedCurve(new Geom2d_Line(new gp_Pnt2d(u, v0), new gp_Dir2d(0, 1)), 0, v1 - v0),
                cyl, 0, v1 - v0).Edge;

        var w = new BRepBuilderAPI_MakeWire();
        w.Add(Arc(0, 0, Math.PI));
        w.Add(Seam(Math.PI, 0, 10));
        w.Add((TopoDS_Edge)Arc(10, Math.PI, 0).Reversed);
        w.Add((TopoDS_Edge)Seam(0, 10, 0).Reversed);
        BRepLib.BuildCurves3d(w.Wire);          // required: pcurve-only edges have no 3D curve
        var fm = new BRepBuilderAPI_MakeFace(cyl, w.Wire);
        Console.WriteLine($"6) quarterBand IsDone={fm.IsDone} area={fm.Face.Area:F4} " +
                          $"(exact {Math.PI * 20 * 10:F4})");

        return 0;
    }
}
