using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using Meshsmith.Core.Brep;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Import;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Occt;

// TEST F - does rejecting the over-tolerance regions close the body?
//
// Body328-1 facts established so far:
//   resolution      ruled out (decimation to 2000 tris: delivered still 0.0%)
//   mesh defects    ruled out (0 boundary edges, 0 non-manifold edges)
//   corner sharpness ruled out (blamed regions are the GENTLE ones, 13.1 vs 44.8 deg)
//   tolerance       ruled out (0.0% delivered at 1x..8x, cost 9.8x)
//   boundary        ruled out (0 folded loops; worst trace error 1.9x tol)
// Of 104 analytic regions, exactly 2 build faces whose own deviation exceeds the fit tolerance
// (region 24 at 1.86x, region 12 at 1.04x). The hypothesis: one bad face poisons the whole sew.
//
// This probe runs three builds on the SAME face set:
//   A. baseline        - every region analytic (expected: 231 free edges)
//   B. reject > tol    - regions whose maxDev > tol fall back to facets
//   C. report overlap  - are the over-tolerance regions actually in the blamed set?
//
// READ-ONLY.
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

internal static class Program
{
    public static int Main(string[] a)
    {
        Loader.Configure();
        try { return Run(a); }
        catch (Exception ex) { Console.WriteLine("UNCAUGHT: " + ex); return 9; }
    }
    [MethodImpl(MethodImplOptions.NoInlining)] static int Run(string[] a) => P.Run(a);
}

internal static class P
{
    sealed class Built
    {
        public List<TopoDS_Face> Faces = new();
        public List<int> RegionOfFace = new();
        public List<bool> Analytic = new();
        public HashSet<int> Rejected = new();
    }

    static int EdgeCount(TopoDS_Face f)
    {
        int n = 0; var e = new TopExp_Explorer(f, TopAbs_ShapeEnum.TopAbs_EDGE);
        while (e.More) { n++; e.Next(); }
        return n;
    }

    static (int Free, int Total) FreeEdges(SolidResult s)
    {
        var list = new List<TopoDS_Edge>(); var cnt = new List<int>();
        var ex = new TopExp_Explorer(s.Shape, TopAbs_ShapeEnum.TopAbs_FACE);
        while (ex.More)
        {
            var f = (TopoDS_Face)ex.Current;
            var ea = new TopExp_Explorer(f, TopAbs_ShapeEnum.TopAbs_EDGE);
            while (ea.More)
            {
                var e = (TopoDS_Edge)ea.Current;
                int at = -1;
                for (int i = 0; i < list.Count; i++) if (list[i].IsSame(e)) { at = i; break; }
                if (at < 0) { at = list.Count; list.Add(e); cnt.Add(0); }
                cnt[at]++; ea.Next();
            }
            ex.Next();
        }
        int free = 0;
        for (int i = 0; i < list.Count; i++) if (cnt[i] == 1 && !BRep_Tool.Degenerated(list[i])) free++;
        return (free, list.Count);
    }

    static Built Build(MeshData mesh, MeshTopology topo, List<ClassifiedRegion> regions,
                       double tol, HashSet<int> reject)
    {
        var b = new Built { Rejected = reject };
        bool closedFaces = false;
        for (int r = 0; r < regions.Count; r++)
        {
            var region = regions[r];
            bool analytic = region.Primitive is not FacetedPrimitive && !reject.Contains(r);
            if (!analytic)
            {
                foreach (var f in FacetedBuilder.Build(mesh, region.Triangles))
                { b.Faces.Add(f); b.RegionOfFace.Add(r); b.Analytic.Add(false); }
                continue;
            }
            List<TopoDS_Face> built;
            try
            {
                var surface = SurfaceFactory.Create(region.Primitive);
                var loops = BoundaryLoops.Extract(mesh, topo, region.Triangles);
                var st = region.Triangles.OrderByDescending(mesh.Area).First();
                if (loops.Count == 0)
                {
                    built = ClosedFaceBuilder.Build(region.Primitive, surface, mesh, region.Triangles, tol,
                                                    mesh.Centroid(st), mesh.Normal(st));
                    closedFaces = true;
                }
                else
                {
                    var uv = new List<(double U, double V)[]>(loops.Count);
                    foreach (var loop in loops)
                        uv.Add(UvProjector.Project(surface, loop.Select(i => mesh.Vertices[i]).ToArray()));
                    built = FaceBuilder.Build(surface, region.Primitive, uv,
                        UvProjector.UvTolerance(region.Primitive, tol, MR(mesh, region)),
                        mesh.Centroid(st), mesh.Normal(st));
                }
            }
            catch
            {
                foreach (var f in FacetedBuilder.Build(mesh, region.Triangles))
                { b.Faces.Add(f); b.RegionOfFace.Add(r); b.Analytic.Add(false); }
                continue;
            }
            foreach (var f in built) { b.Faces.Add(f); b.RegionOfFace.Add(r); b.Analytic.Add(true); }
        }
        return b;
    }

    // which regions own a face that carries a free edge of the sewn shape
    static Dictionary<int, int> BlamedRegions(SolidResult sewed, Built b)
    {
        var faceRegion = new Dictionary<TopoDS_Face, int>();
        // rebuild the mapping by index: faces are fed in b.Faces order, sewn shape preserves order
        var sewn = new List<TopoDS_Face>();
        var ex = new TopExp_Explorer(sewed.Shape, TopAbs_ShapeEnum.TopAbs_FACE);
        while (ex.More) { sewn.Add((TopoDS_Face)ex.Current); ex.Next(); }

        // sewing may drop degenerate faces, so match by geometry: a sewn face belongs to the built
        // face with the same edge count and a coincident vertex. Cheap and sufficient here.
        var eList = new List<TopoDS_Edge>(); var eCnt = new List<int>(); var eFaces = new List<List<int>>();
        var idx = new Dictionary<TopoDS_Face, int>();
        for (int i = 0; i < sewn.Count; i++) idx[sewn[i]] = i;
        foreach (var f in sewn)
        {
            var ea = new TopExp_Explorer(f, TopAbs_ShapeEnum.TopAbs_EDGE);
            while (ea.More)
            {
                var e = (TopoDS_Edge)ea.Current;
                int at = -1;
                for (int i = 0; i < eList.Count; i++) if (eList[i].IsSame(e)) { at = i; break; }
                if (at < 0) { at = eList.Count; eList.Add(e); eCnt.Add(0); eFaces.Add(new List<int>()); }
                eCnt[at]++; eFaces[at].Add(idx[f]); ea.Next();
            }
        }

        // sewn face -> built face by nearest face centroid, then built face -> region.
        // UnifySameDomain may merge faces, so a sewn face can have no 1:1 built partner; count those
        // instead of silently dropping them, or a thin mapping looks like "few blamed regions".
        var builtCentroid = new List<Vec3>(); var sewnCentroid = new List<Vec3>();
        foreach (var f in b.Faces) builtCentroid.Add(FaceCentroid(f));
        foreach (var f in sewn) sewnCentroid.Add(FaceCentroid(f));

        int MapSewnToBuilt(int si)
        {
            int best = -1; double bd = double.MaxValue;
            for (int i = 0; i < builtCentroid.Count; i++)
            {
                double d = (builtCentroid[i] - sewnCentroid[si]).Length;
                if (d < bd) { bd = d; best = i; }
            }
            return bd < 1e-3 ? best : -1;
        }

        int unmapped = 0;
        var blamed = new Dictionary<int, int>();
        for (int i = 0; i < eList.Count; i++)
        {
            if (eCnt[i] != 1 || BRep_Tool.Degenerated(eList[i])) continue;
            foreach (var si in eFaces[i])
            {
                int bi = MapSewnToBuilt(si);
                if (bi < 0) { unmapped++; continue; }
                if (!b.Analytic[bi]) continue;          // only analytic faces matter here
                int r = b.RegionOfFace[bi];
                blamed[r] = blamed.GetValueOrDefault(r) + 1;
            }
        }
        if (unmapped > 0) Console.WriteLine($"     (mapping gap: {unmapped} free-edge face refs had no built partner)");
        return blamed;
    }

    static Vec3 FaceCentroid(TopoDS_Face f)
    {
        double sx = 0, sy = 0, sz = 0; int n = 0;
        var ve = new TopExp_Explorer(f, TopAbs_ShapeEnum.TopAbs_VERTEX);
        while (ve.More)
        {
            var p = BRep_Tool.Pnt((TopoDS_Vertex)ve.Current);
            sx += p.X; sy += p.Y; sz += p.Z; n++;
            ve.Next();
        }
        return n == 0 ? new Vec3(0, 0, 0) : new Vec3(sx / n, sy / n, sz / n);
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

        Console.WriteLine($"### {Path.GetFileName(stl)}");
        Console.WriteLine($"  tris={mesh.TriangleCount} diag={mesh.Diagonal:F2} tol={tol:F5} sewTol={sewTol:F5}");

        // per-region max deviation from its own fitted surface
        var dev = new Dictionary<int, double>();
        for (int r = 0; r < regions.Count; r++)
        {
            var gm = regions[r].Primitive;
            if (gm is FacetedPrimitive) continue;
            Geom_Surface surf;
            try { surf = SurfaceFactory.Create(gm); } catch { continue; }
            double mx = 0;
            foreach (var t in regions[r].Triangles)
                foreach (var p in new[] { mesh.V0(t), mesh.V1(t), mesh.V2(t) })
                {
                    var pr = new GeomAPI_ProjectPointOnSurf(p.ToPnt(), surf);
                    if (pr.NbPoints > 0) mx = Math.Max(mx, pr.LowerDistance);
                }
            dev[r] = mx;
        }
        var over = dev.Where(kv => kv.Value > tol).Select(kv => kv.Key).OrderBy(k => k).ToList();
        Console.WriteLine($"  analytic regions with a fitted surface={dev.Count}");
        Console.WriteLine($"  OVER tolerance ({tol:F5} mm): {over.Count} regions -> [{string.Join(", ", over.Select(r => $"{r}:{dev[r] / tol:F2}x"))}]");

        // ---- A. baseline ----
        var A = Build(mesh, topo, regions, tol, new HashSet<int>());
        var sewedA = SolidBuilder.SewRobust(A.Faces, sewTol, unify: true);
        var (freeA, _) = FreeEdges(sewedA);
        var blamedA = BlamedRegions(sewedA, A);
        Console.WriteLine();
        Console.WriteLine($"  A. BASELINE      fed={A.Faces.Count} faces  sewnFreeEdges={freeA}  valid={sewedA.IsValid}  blamedRegions={blamedA.Count}");

        var overlap = blamedA.Keys.Where(over.Contains).OrderBy(k => k).ToList();
        Console.WriteLine($"     over-tolerance regions that are BLAMED: {(overlap.Count == 0 ? "none" : string.Join(", ", overlap))}");

        // ---- B. reject the over-tolerance regions ----
        var B = Build(mesh, topo, regions, tol, new HashSet<int>(over));
        var sewedB = SolidBuilder.SewRobust(B.Faces, sewTol, unify: true);
        var (freeB, _) = FreeEdges(sewedB);
        Console.WriteLine($"  B. REJECT >tol   fed={B.Faces.Count} faces  sewnFreeEdges={freeB}  valid={sewedB.IsValid}");

        Console.WriteLine();
        Console.WriteLine($"  === VERDICT ===");
        Console.WriteLine($"  free edges {freeA} -> {freeB}   ({(freeA == 0 ? 0 : 100.0 * (freeA - freeB) / freeA):F1}% reduction)");
        if (freeB == 0)
            Console.WriteLine("  CLOSED. Rejecting the over-tolerance regions fixes this part. Small, evidence-backed change.");
        else if (freeB < freeA / 2)
            Console.WriteLine("  PARTIAL. Rejection helps materially but does not close the body; more than 2 bad faces matter.");
        else
            Console.WriteLine("  NO MATERIAL GAIN. The over-tolerance regions are not the cause; the hypothesis is wrong.");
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
        foreach (var p in s.Points)
        {
            mn = new Vec3(Math.Min(mn.X, p.X), Math.Min(mn.Y, p.Y), Math.Min(mn.Z, p.Z));
            mx = new Vec3(Math.Max(mx.X, p.X), Math.Max(mx.Y, p.Y), Math.Max(mx.Z, p.Z));
        }
        return Math.Max((mx - mn).Length, 1e-9);
    }
}
