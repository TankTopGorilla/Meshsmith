using Occt;

namespace Meshsmith.Core.Tests;

/// <summary>Two quads sharing one edge: a deterministic, OCCT-only open shell.</summary>
internal static class OpenShellFixture
{
    public static List<TopoDS_Face> TwoFacesMeetingOnOneEdge()
    {
        var p = new[] { new gp_Pnt(0, 0, 0), new gp_Pnt(1, 0, 0), new gp_Pnt(0, 1, 0),
                        new gp_Pnt(1, 1, 0), new gp_Pnt(0, 2, 0), new gp_Pnt(1, 2, 0) };
        var faces = new List<TopoDS_Face>();
        foreach (var idx in new[] { new[] { 0, 1, 3, 2 }, new[] { 2, 3, 5, 4 } })
            faces.Add(Quad(p, idx));
        return faces;
    }

    public static TopoDS_Shape Compound(IEnumerable<TopoDS_Face> faces)
    {
        var compound = new TopoDS_Compound();
        var builder = new BRep_Builder();
        builder.MakeCompound(out compound);
        foreach (var f in faces) builder.Add(compound, f);
        return compound;
    }

    /// <summary>The one shell those faces form, unsewn - grouping only, so no tolerance is invented.</summary>
    public static TopoDS_Shell Shell(IEnumerable<TopoDS_Face> faces)
    {
        var shell = new TopoDS_Shell();
        var builder = new BRep_Builder();
        builder.MakeShell(out shell);
        foreach (var f in faces) builder.Add(shell, f);
        return shell;
    }

    /// <summary>A genuinely closed body: the plain writer must keep claiming a manifold solid for it.</summary>
    public static TopoDS_Shape ClosedBox() => new BRepPrimAPI_MakeBox(10, 10, 10).Shape;

    // `Face` is a PROPERTY on this binding, not a method - see Brep/FacetedBuilder.cs:16 and
    // Rag/RagBody.cs:189. The quad is built from its own wire exactly as FacetedBuilder does it:
    // this binding's Geom_Plane has no three-point constructor (measured - the ctors are
    // (gp_Pln), (gp_Pnt,gp_Dir), (gp_Ax3), (double,double,double,double)), so the brief's
    // `new Geom_Plane(p[0], p[1], p[2])` and `Geom_Plane.Pln()` do not bind.
    private static TopoDS_Face Quad(gp_Pnt[] p, int[] idx)
    {
        var poly = new BRepBuilderAPI_MakePolygon(p[idx[0]], p[idx[1]], p[idx[2]], p[idx[3]], true);
        return new BRepBuilderAPI_MakeFace(poly.Wire).Face;
    }
}
