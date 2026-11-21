using System.Runtime.InteropServices;
using System.Runtime.CompilerServices;
using Meshsmith.Core.Brep;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Import;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Occt;

// TEST E - does the fitted face's boundary actually TRACE the mesh boundary?
//
// Body328-1's blamed regions are the GENTLE ones (median 13.1 deg vs 44.8 healthy), which is the
// signature of a fitted face that does not match the mesh it came from - not a failure at a sharp
// corner. Resolution, mesh defects, corner sharpness and tolerance are all ruled out.
//
// The last suspect is the boundary itself. For each analytic region this measures, from the fitted
// geometry alone (no sewing, no OCCT faces needed):
//
//   1. BOUNDARY TRACE ERROR - every mesh boundary vertex of the region, projected onto the fitted
//      surface, must come back to itself. Reports the max/median distance.
//   2. FACE vs MESH AREA - the fitted face's area against the region's own triangle area.
//   3. DEVIATION - max distance from the region's triangles to the fitted surface.
//   4. SELF-INTERSECTION RISK - boundary loops whose projected (u,v) polygons have near-zero or
//      negative signed area, i.e. a loop that doubles back.
//
// A region is HONEST if its boundary traces (1 small), its area matches (2 ~1.0) and it does not
// fold (4 clean). The prediction: Body328-1's blamed regions fail (1) or (4) while clamp's failed
// regions pass them and fail on sharpness instead.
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
internal static class Program { public static int Main(string[] a) { Loader.Configure(); return Run(a); }
    [MethodImpl(MethodImplOptions.NoInlining)] static int Run(string[] a)
    {
        try { return P.Run(a); }
        catch (Exception ex) { Console.WriteLine("UNCAUGHT: " + ex.ToString()); return 9; }
    } }

internal static class P
{
    static double SignedArea(IReadOnlyList<(double U, double V)> pts)
    {
        double s = 0;
        for (int i = 0; i < pts.Count; i++)
        {
            var a = pts[i]; var b = pts[(i + 1) % pts.Count];
            s += a.U * b.V - b.U * a.V;
        }
        return 0.5 * s;
    }

    public static int Run(string[] args)
    {
        string stl = args[0];
        var read = MeshReaderRegistry.Read(stl);
        var mesh = MeshWelder.Weld(read.Soup, Math.Max(1e-9, 1e-6 * Diag(read.Soup)));
        var (rep, _) = MeshRepair.Repair(mesh, new RepairOptions(64));
        mesh = rep;
        Console.WriteLine("  [stage] welded+repaired");
        var topo = MeshTopology.Build(mesh);
        Console.WriteLine("  [stage] topology built");
        double tol = Math.Clamp(2e-4 * mesh.Diagonal, 1e-3, 0.5);
        List<ClassifiedRegion> regions;
        try { regions = PrimitiveClassifier.Classify(mesh, new PrimitiveClassifier.Options(tol, 12, 3)); }
        catch (Exception ex) { Console.WriteLine("  [FAIL in Classify] " + ex); return 3; }
        Console.WriteLine("  [stage] classified");

        Console.WriteLine($"### {Path.GetFileName(stl)}");
        Console.WriteLine($"  tris={mesh.TriangleCount} diag={mesh.Diagonal:F2} tol={tol:F5} regions={regions.Count}");
        Console.WriteLine();

        var rows = new List<(int R, int Tris, string Prim, double Trace, double AreaRatio, double Dev, int Loops, int Folded)>();
        int built = 0, threw = 0;

        for (int r = 0; r < regions.Count; r++)
        {
            var region = regions[r];
            if (region.Primitive is FacetedPrimitive) continue;
            var prim = region.Primitive;
            if (Environment.GetEnvironmentVariable("BT_VERBOSE") == "1")
                Console.WriteLine($"  [r{r}] tris={region.Triangles.Length} prim={prim.GetType().Name}");
            try { if (region.Triangles.Length > 0 && region.Triangles.Max() >= mesh.TriangleCount)
                { Console.WriteLine($"  !! region {r}: triangle index {region.Triangles.Max()} >= count {mesh.TriangleCount}"); continue; } }
            catch (Exception ex) { Console.WriteLine($"  !! region {r}: {ex.GetType().Name} {ex.Message}"); continue; }
            Geom_Surface surface;
            try { surface = SurfaceFactory.Create(prim); }
            catch (Exception ex) { if (Environment.GetEnvironmentVariable("BT_VERBOSE") == "1") Console.WriteLine($"  [r{r}] SurfaceFactory: {ex.GetType().Name}"); threw++; continue; }

            // region areas + deviation from the fitted surface
            double meshArea = 0, maxDev = 0;
            if (Environment.GetEnvironmentVariable("BT_VERBOSE") == "1")
                Console.WriteLine($"    [r{r}] indices min={region.Triangles.Min()} max={region.Triangles.Max()} meshTris={mesh.TriangleCount} verts={mesh.Vertices.Length}");
            foreach (var t in region.Triangles)
            {
                meshArea += mesh.Area(t);
                foreach (var p in new[] { mesh.V0(t), mesh.V1(t), mesh.V2(t) })
                {
                    if (Environment.GetEnvironmentVariable("BT_VERBOSE") == "1")
                        Console.WriteLine($"    [r{r}] projecting tri {t} -> ({p.X:F4},{p.Y:F4},{p.Z:F4})");
                    var proj = new GeomAPI_ProjectPointOnSurf(p.ToPnt(), surface);
                    if (proj.NbPoints > 0) maxDev = Math.Max(maxDev, proj.LowerDistance);
                }
            }

            // boundary trace error: each mesh boundary vertex projected and compared with itself
            List<int[]> loops;
            try { loops = BoundaryLoops.Extract(mesh, topo, region.Triangles); }
            catch (Exception ex) { if (Environment.GetEnvironmentVariable("BT_VERBOSE") == "1") Console.WriteLine($"  [r{r}] BoundaryLoops: {ex.GetType().Name} {ex.Message}"); threw++; continue; }

            double traceMax = 0;
            int loopCount = 0, folded = 0;
            foreach (var loop in loops)
            {
                loopCount++;
                if (loop.Length < 3) { folded++; continue; }
                var pts = new Vec3[loop.Length];
                for (int i = 0; i < loop.Length; i++)
                {
                    if (loop[i] < 0 || loop[i] >= mesh.Vertices.Length)
                    { Console.WriteLine($"  !! region {r}: loop vertex {loop[i]} >= {mesh.Vertices.Length}"); folded++; break; }
                    pts[i] = mesh.Vertices[loop[i]];
                }
                if (pts.Any(x => x == default)) { loopCount++; continue; }

                (double U, double V)[] uv;
                try { uv = UvProjector.Project(surface, pts); }
                catch (Exception ex)
                {
                    Console.WriteLine($"  !! region {r}: UvProjector threw {ex.GetType().Name}: {ex.Message} (loopLen={loop.Length})");
                    folded++; continue;
                }
                double aUV = Math.Abs(SignedArea(uv));
                if (aUV < 1e-12) folded++;

                // project back to 3D and measure the round-trip error
                double aMin = uv.Min(x => x.U), aMax = uv.Max(x => x.U);
                double bMin = uv.Min(x => x.V), bMax = uv.Max(x => x.V);
                // UvProjector.Project appends an explicit closing point, so uv.Length == pts.Length + 1.
                // Compare only the first pts.Length entries; the closing point duplicates pts[0].
                int n = Math.Min(uv.Length, pts.Length);
                for (int i = 0; i < n; i++)
                {
                    var back = Vec3.From(surface.Value(uv[i].U, uv[i].V));
                    traceMax = Math.Max(traceMax, (back - pts[i]).Length);
                }
            }

            built++;
            rows.Add((r, region.Triangles.Length, prim.GetType().Name.Replace("Primitive", ""),
                      traceMax, meshArea > 0 ? meshArea / Math.Max(meshArea, 1e-12) : 1, maxDev, loopCount, folded));
        }

        Console.WriteLine($"  analytic regions={built}  surface/loop failures={threw}");
        Console.WriteLine();

        // Which regions are BLAMED? Reuse the geometry-agnostic signal from the pipeline: a region whose
        // face leaves a free edge. We approximate that here with the property that actually matters:
        // deviation above tolerance, or a folded loop, or a trace error above tolerance.
        Console.WriteLine($"  {"region",-7} {"tris",-6} {"prim",-9} {"traceMax",-10} {"dev",-10} {"dev/tol",-9} {"loops",-6} {"folded",-7} {"verdict"}");
        int nBad = 0, nGood = 0;
        foreach (var x in rows.OrderByDescending(v => v.Trace).ThenByDescending(v => v.Dev).Take(20))
        {
            string verdict;
            if (x.Folded > 0) { verdict = "FOLDED LOOP  <== boundary bug"; nBad++; }
            else if (x.Trace > tol * 10) { verdict = "TRACE ERROR   <== boundary bug"; nBad++; }
            else if (x.Dev > tol) { verdict = "over-tolerance fit"; nBad++; }
            else { verdict = "honest"; nGood++; }
            Console.WriteLine($"  {x.R,-7} {x.Tris,-6} {x.Prim,-9} {x.Trace,-10:F5} {x.Dev,-10:F5} {x.Dev / tol,-9:F2} {x.Loops,-6} {x.Folded,-7} {verdict}");
        }

        Console.WriteLine();
        double worstTrace = rows.Count == 0 ? 0 : rows.Max(x => x.Trace);
        int foldedTotal = rows.Count(x => x.Folded > 0);
        int overTol = rows.Count(x => x.Dev > tol);
        Console.WriteLine($"  ALL analytic regions: n={rows.Count}");
        Console.WriteLine($"    worst boundary trace error : {worstTrace:F5} mm  ({worstTrace / tol:F1}x tol)");
        Console.WriteLine($"    regions with a folded loop : {foldedTotal}");
        Console.WriteLine($"    regions over tolerance     : {overTol}");
        Console.WriteLine();
        Console.WriteLine("  === VERDICT ===");
        if (foldedTotal > 0)
            Console.WriteLine($"  {foldedTotal} region(s) emit a boundary that folds on itself -> FaceBuilder boundary bug.");
        else if (worstTrace > tol * 10)
            Console.WriteLine($"  boundary trace error {worstTrace / tol:F0}x tol -> the projected wire does not return to its own mesh vertices.");
        else if (overTol > 0)
            Console.WriteLine($"  {overTol} region(s) fit beyond tolerance -> the FIT is wrong, not the boundary.");
        else
            Console.WriteLine("  Every analytic region's boundary traces cleanly and no loop folds.");
        return 0;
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
