using System.Runtime.InteropServices;
using Meshsmith.Core.Brep;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Import;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Occt;

// TEST C, version 3 — attribution by GEOMETRY, because IsSame breaks across sewing.
//
// v1 blamed faceted regions (meaningless: they have no analytic face to lose).
// v2 used IsSame to detect analytic faces -> always false after sewing -> "0" was a matcher bug.
// v3 classifies a sewn face by TOPOLOGY (>3 edges == a trimmed analytic face; a facet has exactly 3)
//     and maps it back to a region by matching its vertices to the region's mesh vertices.
//
// Question: are the ANALYTIC regions whose faces leave free edges the ones bounded by SHARP edges?
// If yes -> corner-aware tolerance is the lever. If no -> it is not, and the brainstorm's falsifier
// says revise rather than implement.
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
    static int Edges(TopoDS_Face f)
    {
        int n = 0; var e = new TopExp_Explorer(f, TopAbs_ShapeEnum.TopAbs_EDGE);
        while (e.More) { n++; e.Next(); }
        return n;
    }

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

        var faces = new List<TopoDS_Face>();
        bool closedFaces = false;
        for (int id = 0; id < regions.Count; id++)
        {
            var region = regions[id];
            if (region.Primitive is FacetedPrimitive)
            { faces.AddRange(FacetedBuilder.Build(mesh, region.Triangles)); continue; }
            try
            {
                var surface = SurfaceFactory.Create(region.Primitive);
                var loops = BoundaryLoops.Extract(mesh, topo, region.Triangles);
                var st = region.Triangles.OrderByDescending(mesh.Area).First();
                if (loops.Count == 0)
                {
                    faces.AddRange(ClosedFaceBuilder.Build(region.Primitive, surface, mesh, region.Triangles, tol, mesh.Centroid(st), mesh.Normal(st)));
                    closedFaces = true;
                }
                else
                {
                    var uv = new List<(double U, double V)[]>(loops.Count);
                    foreach (var loop in loops) uv.Add(UvProjector.Project(surface, loop.Select(i => mesh.Vertices[i]).ToArray()));
                    faces.AddRange(FaceBuilder.Build(surface, region.Primitive, uv, UvProjector.UvTolerance(region.Primitive, tol, MR(mesh, region)), mesh.Centroid(st), mesh.Normal(st)));
                }
            }
            catch { faces.AddRange(FacetedBuilder.Build(mesh, region.Triangles)); }
        }

        var sewed = SolidBuilder.SewRobust(faces, sewTol, unify: !closedFaces);
        var sewn = new List<TopoDS_Face>();
        var ex = new TopExp_Explorer(sewed.Shape, TopAbs_ShapeEnum.TopAbs_FACE);
        while (ex.More) { sewn.Add((TopoDS_Face)ex.Current); ex.Next(); }

        Console.WriteLine($"### {Path.GetFileName(stl)}");
        Console.WriteLine($"  tris={mesh.TriangleCount} diag={mesh.Diagonal:F1} tol={tol:F4} freeEdges={sewed.FreeEdges}");

        // vertex -> region map, for mapping a sewn face back to the region that produced it
        var vRegion = new Dictionary<int, int>();
        for (int r = 0; r < regions.Count; r++)
            foreach (var t in regions[r].Triangles)
                for (int c = 0; c < 3; c++) vRegion.TryAdd(mesh.Indices[t * 3 + c], r);

        double cell = Math.Max(sewTol, 1e-9);
        var grid = new Dictionary<(long, long, long), List<int>>();
        for (int v = 0; v < mesh.Vertices.Length; v++)
        {
            var p = mesh.Vertices[v];
            var k = ((long)Math.Floor(p.X / cell), (long)Math.Floor(p.Y / cell), (long)Math.Floor(p.Z / cell));
            if (!grid.TryGetValue(k, out var l)) grid[k] = l = new List<int>();
            l.Add(v);
        }

        int RegionOfFace(TopoDS_Face f)
        {
            var counts = new Dictionary<int, int>();
            var ve = new TopExp_Explorer(f, TopAbs_ShapeEnum.TopAbs_VERTEX);
            while (ve.More)
            {
                var p = Vec3.From(BRep_Tool.Pnt((TopoDS_Vertex)ve.Current));
                var k = ((long)Math.Floor(p.X / cell), (long)Math.Floor(p.Y / cell), (long)Math.Floor(p.Z / cell));
                int best = -1; double bd = double.MaxValue;
                for (int dx = -1; dx <= 1; dx++) for (int dy = -1; dy <= 1; dy++) for (int dz = -1; dz <= 1; dz++)
                    if (grid.TryGetValue((k.Item1 + dx, k.Item2 + dy, k.Item3 + dz), out var l))
                        foreach (var v in l) { double d = (mesh.Vertices[v] - p).Length; if (d < bd) { bd = d; best = v; } }
                if (best >= 0 && vRegion.TryGetValue(best, out int rr)) counts[rr] = counts.GetValueOrDefault(rr) + 1;
                ve.Next();
            }
            return counts.Count == 0 ? -1 : counts.OrderByDescending(kv => kv.Value).First().Key;
        }

        // free edges -> owning face -> region
        var eL = new List<TopoDS_Edge>(); var eC = new List<int>(); var eOwner = new List<TopoDS_Face>();
        foreach (var f in sewn)
        {
            var ea = new TopExp_Explorer(f, TopAbs_ShapeEnum.TopAbs_EDGE);
            while (ea.More)
            {
                var e = (TopoDS_Edge)ea.Current;
                int at = -1;
                for (int i = 0; i < eL.Count; i++) if (eL[i].IsSame(e)) { at = i; break; }
                if (at < 0) { at = eL.Count; eL.Add(e); eC.Add(0); eOwner.Add(f); }
                eC[at]++; ea.Next();
            }
        }

        var blamed = new Dictionary<int, int>();
        int onAnalytic = 0, onTriangle = 0;
        for (int i = 0; i < eL.Count; i++)
        {
            if (eC[i] != 1 || BRep_Tool.Degenerated(eL[i])) continue;
            bool analyticFace = Edges(eOwner[i]) > 3;
            if (!analyticFace) { onTriangle++; continue; }
            onAnalytic++;
            int r = RegionOfFace(eOwner[i]);
            if (r >= 0) blamed[r] = blamed.GetValueOrDefault(r) + 1;
        }
        Console.WriteLine($"  free edges on ANALYTIC faces={onAnalytic}  on TRIANGLE faces={onTriangle}  blamed regions={blamed.Count}");

        List<double> Boundary(int r)
        {
            var set = new HashSet<int>(regions[r].Triangles);
            var res = new List<double>();
            foreach (var t in regions[r].Triangles)
                for (int e = 0; e < 3; e++)
                {
                    int nb = topo.Neighbor[t * 3 + e];
                    if (nb < 0 || set.Contains(nb)) continue;
                    res.Add(Math.Acos(Math.Clamp(Vec3.Dot(mesh.Normal(t), mesh.Normal(nb)), -1, 1)) * 180.0 / Math.PI);
                }
            return res;
        }

        var bd = new List<double>(); var cd = new List<double>();
        foreach (var kv in blamed)
        {
            if (regions[kv.Key].Primitive is FacetedPrimitive) continue;
            bd.AddRange(Boundary(kv.Key));
        }
        for (int r = 0; r < regions.Count; r++)
        {
            if (regions[r].Primitive is FacetedPrimitive) continue;
            if (blamed.ContainsKey(r)) continue;
            cd.AddRange(Boundary(r));
        }
        bd.Sort(); cd.Sort();
        double Med(List<double> d) => d.Count == 0 ? 0 : d[d.Count / 2];
        double Sh(List<double> d) => d.Count == 0 ? 0 : 100.0 * d.Count(x => x >= 60) / d.Count;

        Console.WriteLine();
        Console.WriteLine($"  blamed analytic regions : n={bd.Count,6}  median={Med(bd),6:F1}deg  share>=60deg={Sh(bd),5:F1}%");
        Console.WriteLine($"  healthy analytic regions: n={cd.Count,6}  median={Med(cd),6:F1}deg  share>=60deg={Sh(cd),5:F1}%");
        Console.WriteLine();
        double mb = Med(bd), mc = Med(cd);
        bool corner = bd.Count > 0 && mb >= 60 && Sh(bd) > Sh(cd) + 10;
        Console.WriteLine($"  === VERDICT ===");
        Console.WriteLine($"  delta median = {mb - mc:+0.0;-0.0}deg   delta sharp-share = {Sh(bd) - Sh(cd):+0.0;-0.0} points");
        Console.WriteLine(corner
            ? "  CORNER-DOMINATED -> corner-aware tolerance (C) is the right lever."
            : "  NOT corner-dominated -> C is the WRONG lever; revise per the falsifier.");
        return 0;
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
