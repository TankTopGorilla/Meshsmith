using System.Runtime.InteropServices;
using Meshsmith.Core.Brep;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Import;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Occt;

// SANITY CHECK for the "0 free edges on analytic faces" result.
//
// That result is absolute, so before believing it I must prove the identity test works at all.
// If sewing rebuilds faces (fresh TShapes), then IsSame against the pre-sew faces returns false for
// EVERYTHING and "0" means "my matcher is broken", not "no analytic face is involved".
//
// Checks:
//   1. how many pre-sew faces have a surviving IsSame match in the sewn shape?
//   2. compare IsSame against a geometric test: face centroid distance
//   3. are faceted faces distinguishable from analytic ones by area/vertex count?
internal static class Loader
{
    [DllImport("kernel32", SetLastError = true, CharSet = CharSet.Unicode)]
    private static extern bool SetDefaultDllDirectories(uint directoryFlags);
    [DllImport("kernel32", SetLastError = true, CharSet = CharSet.Unicode)]
    private static extern IntPtr AddDllDirectory(string newDirectory);
    public static void Configure()
    {
        string nativeDir = Path.Combine(AppContext.BaseDirectory, "occt", "x64");
        SetDefaultDllDirectories(0x1000);
        if (Directory.Exists(nativeDir)) AddDllDirectory(nativeDir);
        NativeLibrary.SetDllImportResolver(typeof(Loader).Assembly, (name, asm, p) =>
        {
            var c = Path.Combine(nativeDir, name + ".dll");
            return File.Exists(c) ? NativeLibrary.Load(c) : IntPtr.Zero;
        });
    }
}
internal static class Program { public static int Main(string[] a) { Loader.Configure(); return P.Run(a); } }

internal static class P
{
    public static int Run(string[] args)
    {
        string stl = args[0];
        var read = MeshReaderRegistry.Read(stl);
        var mesh = MeshWelder.Weld(read.Soup, Math.Max(1e-9, 1e-6 * Diag(read.Soup)));
        var (rep, _) = MeshRepair.Repair(mesh, new RepairOptions(64));
        mesh = rep;
        var topo = MeshTopology.Build(mesh);
        double tol = Math.Clamp(2e-4 * mesh.Diagonal, 1e-3, 0.5);
        double sewTol = Math.Max(2 * tol, 1e-3);
        var regions = PrimitiveClassifier.Classify(mesh, new PrimitiveClassifier.Options(tol, 12, 3));

        var analytic = new List<TopoDS_Face>();
        var faceted = new List<TopoDS_Face>();
        var faces = new List<TopoDS_Face>();
        bool closedFaces = false;
        for (int id = 0; id < regions.Count; id++)
        {
            var region = regions[id];
            if (region.Primitive is FacetedPrimitive)
            { foreach (var f in FacetedBuilder.Build(mesh, region.Triangles)) { faces.Add(f); faceted.Add(f); } continue; }
            try
            {
                var surface = SurfaceFactory.Create(region.Primitive);
                var loops = BoundaryLoops.Extract(mesh, topo, region.Triangles);
                var st = region.Triangles.OrderByDescending(mesh.Area).First();
                List<TopoDS_Face> built;
                if (loops.Count == 0)
                {
                    built = ClosedFaceBuilder.Build(region.Primitive, surface, mesh, region.Triangles, tol, mesh.Centroid(st), mesh.Normal(st));
                    closedFaces = true;
                }
                else
                {
                    var uv = new List<(double U, double V)[]>(loops.Count);
                    foreach (var loop in loops) uv.Add(UvProjector.Project(surface, loop.Select(i => mesh.Vertices[i]).ToArray()));
                    built = FaceBuilder.Build(surface, region.Primitive, uv, UvProjector.UvTolerance(region.Primitive, tol, MR(mesh, region)), mesh.Centroid(st), mesh.Normal(st));
                }
                foreach (var f in built) { faces.Add(f); analytic.Add(f); }
            }
            catch { foreach (var f in FacetedBuilder.Build(mesh, region.Triangles)) { faces.Add(f); faceted.Add(f); } }
        }

        var sewed = SolidBuilder.SewRobust(faces, sewTol, unify: !closedFaces);
        var sewnFaces = new List<TopoDS_Face>();
        var ex = new TopExp_Explorer(sewed.Shape, TopAbs_ShapeEnum.TopAbs_FACE);
        while (ex.More) { sewnFaces.Add((TopoDS_Face)ex.Current); ex.Next(); }

        Console.WriteLine($"### {Path.GetFileName(stl)}");
        Console.WriteLine($"  pre-sew: fed={faces.Count} analytic={analytic.Count} faceted={faceted.Count}");
        Console.WriteLine($"  post-sew faces={sewnFaces.Count}   (equal to fed? {(sewnFaces.Count == faces.Count ? "YES" : "NO")})");

        int aMatch = sewnFaces.Count(s => analytic.Any(a => a.IsSame(s)));
        int fMatch = sewnFaces.Count(s => faceted.Any(f => f.IsSame(s)));
        Console.WriteLine($"  sewn faces IsSame-matching an ANALYTIC pre-sew face = {aMatch}");
        Console.WriteLine($"  sewn faces IsSame-matching a FACETED  pre-sew face = {fMatch}");

        // GEOMETRIC fallback: a bedge shared by a triangle face and a many-edged face is a facet->analytic
        // seam. Count, for every free edge, the edge counts of the faces that use it.
        var eL = new List<TopoDS_Edge>(); var eC = new List<int>(); var eF = new List<List<TopoDS_Face>>();
        foreach (var f in sewnFaces)
        {
            var ea = new TopExp_Explorer(f, TopAbs_ShapeEnum.TopAbs_EDGE);
            while (ea.More)
            {
                var e = (TopoDS_Edge)ea.Current;
                int at = -1;
                for (int i = 0; i < eL.Count; i++) if (eL[i].IsSame(e)) { at = i; break; }
                if (at < 0) { at = eL.Count; eL.Add(e); eC.Add(0); eF.Add(new List<TopoDS_Face>()); }
                eC[at]++; eF[at].Add(f); ea.Next();
            }
        }
        int freeTotal = 0, freeTri = 0, freePoly = 0, freeMixed = 0;
        for (int i = 0; i < eL.Count; i++)
        {
            if (eC[i] != 1 || BRep_Tool.Degenerated(eL[i])) continue;
            freeTotal++;
            int tri = eF[i].Count(f => CountEdges(f) == 3);
            int poly = eF[i].Count(f => CountEdges(f) > 3);
            if (tri > 0 && poly > 0) freeMixed++; else if (tri > 0) freeTri++; else freePoly++;
        }
        Console.WriteLine($"  GEOMETRIC: free edges on a TRIANGLE face={freeTri}  on a >3-edge face={freePoly}  mixed={freeMixed}  total={freeTotal}");

        // geometric fallback: does the count of faces with >3 edges differ?
        int big = sewnFaces.Count(s => CountEdges(s) > 3);
        Console.WriteLine($"  sewn faces with >3 edges = {big}  (faceted triangles have exactly 3)");

        Console.WriteLine();
        Console.WriteLine($"  VERDICT: {(aMatch > 0 ? "identity matching WORKS - the 0 result is real" : "identity matching BROKEN - the 0 result was my matcher, not the geometry")}");
        return 0;
    }

    static int CountEdges(TopoDS_Face f)
    {
        int n = 0; var e = new TopExp_Explorer(f, TopAbs_ShapeEnum.TopAbs_EDGE);
        while (e.More) { n++; e.Next(); }
        return n;
    }
    static double MR(MeshData mesh, ClassifiedRegion region)
    {
        if (region.Primitive is not (CylinderPrimitive or ConePrimitive)) return 1;
        var ap = region.Primitive is CylinderPrimitive c ? c.PointOnAxis : ((ConePrimitive)region.Primitive).Apex;
        var ax = region.Primitive is CylinderPrimitive cc ? cc.Axis : ((ConePrimitive)region.Primitive).Axis;
        double s = 0; int n = 0;
        foreach (var t in region.Triangles) foreach (var p in new[] { mesh.V0(t), mesh.V1(t), mesh.V2(t) })
            { var d = p - ap; s += (d - ax * Vec3.Dot(d, ax)).Length; n++; }
        return n == 0 ? 1 : s / n;
    }
    static double Diag(TriangleSoup s)
    {
        if (s.Points.Length == 0) return 1;
        var mn = new Vec3(double.MaxValue, double.MaxValue, double.MaxValue);
        var mx = new Vec3(double.MinValue, double.MinValue, double.MinValue);
        foreach (var p in s.Points) { mn = new Vec3(Math.Min(mn.X, p.X), Math.Min(mn.Y, p.Y), Math.Min(mn.Z, p.Z)); mx = new Vec3(Math.Max(mx.X, p.X), Math.Max(mx.Y, p.Y), Math.Max(mx.Z, p.Z)); }
        return Math.Max((mx - mn).Length, 1e-9);
    }
}
