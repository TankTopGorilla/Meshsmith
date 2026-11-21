using System.Collections.Concurrent;
using System.Diagnostics;
using System.Globalization;
using System.Text;
using Meshsmith.Core;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Rag;

internal static class Program
{
    private static int Main() { NativeLoader.Configure(); return Run(); }

    // PASS 1 of the corpus sweep: everything that needs NO OCCT. The recognition path
    // (StlReader -> MeshWelder -> PrimitiveClassifier -> RegionAdjacencyGraph) is pure managed, so
    // this runs in parallel across all 1,707 parts in minutes instead of the days the OCCT-gated
    // pipeline would take. delivered_coverage is Pass 2.
    private static int Run()
    {
        string root = args(0, @"C:\Users\Berke\Desktop\Lastik Solid");
        string outCsv = args(1, @"C:\Users\Berke\AppData\Local\Temp\rag-sweep\pass1.csv");

        var files = Directory.EnumerateFiles(root, "*.stl", SearchOption.AllDirectories)
                             .OrderBy(f => f, StringComparer.OrdinalIgnoreCase)
                             .ToList();
        Console.WriteLine($"parts={files.Count}");
        Console.WriteLine("file\tstatus\ttriangles\tregions\tanalytic\tarea_coverage\tanalytic_coverage\tnodes\tedges\tiso0\tiso1\tiso_ratio\tcrumbs\tsecs");

        var sb = new StringBuilder();
        sb.AppendLine("path\tstatus\ttriangles\tregions\tanalytic_regions\tarea_coverage\tanalytic_coverage\tnodes\tedges\tdegree0\tdegree1\tisolated_ratio\tcrumb_regions\tcrumb_area_share\tmax_region_tris\tsecs");

        int done = 0;
        var swAll = Stopwatch.StartNew();
        object gate = new();

        // 16 cores here; leave headroom so the machine stays usable.
        var options = new ParallelOptions { MaxDegreeOfParallelism = Math.Max(1, Environment.ProcessorCount - 2) };

        Parallel.ForEach(files, options, path =>
        {
            var row = Measure(path);
            lock (gate)
            {
                sb.AppendLine(row);
                done++;
                if (done % 50 == 0)
                {
                    double el = swAll.Elapsed.TotalSeconds;
                    Console.Error.WriteLine($"  {done}/{files.Count}  {el:0}s  eta {el / done * (files.Count - done):0}s");
                }
            }
        });

        var dir = Path.GetDirectoryName(Path.GetFullPath(outCsv));
        if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
        File.WriteAllText(outCsv, sb.ToString(), new UTF8Encoding(false));
        Console.WriteLine($"\nwrote {outCsv}  ({files.Count} rows, {swAll.Elapsed.TotalSeconds:0}s)");
        return 0;
    }

    private static string args(int i, string fallback) =>
        Environment.GetCommandLineArgs().Length > i + 1 ? Environment.GetCommandLineArgs()[i + 1] : fallback;

    private static string Measure(string path)
    {
        var sw = Stopwatch.StartNew();
        try
        {
            var soup = StlReader.Read(path);
            if (soup.TriangleCount == 0) return Row(path, "empty", 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, sw);

            double diag = SoupDiag(soup);
            var mesh = MeshWelder.Weld(soup, Math.Max(1e-9, 1e-6 * diag));
            if (mesh.TriangleCount == 0) return Row(path, "degenerate", 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, sw);

            var topo = MeshTopology.Build(mesh);
            double tol = Math.Clamp(2e-4 * mesh.Diagonal, 1e-3, 0.5);
            var regions = PrimitiveClassifier.Classify(mesh, new PrimitiveClassifier.Options(tol, 12, 3));

            // AREA coverage: the honest measure the quality report insists on. Triangle counts flatter
            // a part whose analytic regions are tiny.
            double totalArea = 0, analyticArea = 0, crumbArea = 0;
            int analytic = 0, crumbs = 0;
            int maxRegion = 0;
            foreach (var r in regions)
            {
                totalArea += r.Area;
                if (r.Triangles.Length > maxRegion) maxRegion = r.Triangles.Length;
                if (r.Primitive is FacetedPrimitive) continue;
                analytic++;
                analyticArea += r.Area;
                if (r.Triangles.Length < 16) { crumbs++; crumbArea += r.Area; }
            }

            int analyticTris = regions.Where(r => r.Primitive is not FacetedPrimitive).Sum(r => r.Triangles.Length);
            double triCoverage = mesh.TriangleCount == 0 ? 0 : (double)analyticTris / mesh.TriangleCount;
            double areaCoverage = totalArea <= 0 ? 0 : analyticArea / totalArea;

            var rag = RegionAdjacencyGraph.Build(mesh, topo, regions);
            var deg = rag.Nodes.ToDictionary(n => n, n => rag.Neighbours(n).Count());
            int iso0 = deg.Values.Count(d => d == 0);
            int iso1 = deg.Values.Count(d => d == 1);
            double isoRatio = rag.Nodes.Count == 0 ? 0 : (double)(iso0 + iso1) / rag.Nodes.Count;
            double crumbShare = totalArea <= 0 ? 0 : crumbArea / totalArea;

            return Row(path, "ok", mesh.TriangleCount, regions.Count, analytic, areaCoverage, triCoverage,
                       rag.Nodes.Count, rag.Edges.Count, iso0, iso1, isoRatio, crumbs, crumbShare, maxRegion, sw);
        }
        catch (Exception ex)
        {
            return $"{Escape(path)}\tERROR:{ex.GetType().Name}\t\t\t\t\t\t\t\t\t\t\t\t\t\t{sw.Elapsed.TotalSeconds:0.00}";
        }
    }

    private static string Row(string path, string status, int tris, int regions, int analytic,
                              double areaCov, double triCov, int nodes, int edges, int iso0, int iso1,
                              double isoRatio, int crumbs, double crumbShare, int maxRegion, Stopwatch sw) =>
        string.Join("\t",
            Escape(path), status,
            I(tris), I(regions), I(analytic),
            F(areaCov, 4), F(triCov, 4),
            I(nodes), I(edges), I(iso0), I(iso1), F(isoRatio, 4),
            I(crumbs), F(crumbShare, 4), I(maxRegion),
            F(sw.Elapsed.TotalSeconds, 2));

    private static string I(int v) => v.ToString(CultureInfo.InvariantCulture);
    private static string F(double v, int dp) => v.ToString("0." + new string('0', dp), CultureInfo.InvariantCulture);
    private static string Escape(string s) => s.Replace('\t', ' ');

    private static double SoupDiag(TriangleSoup soup)
    {
        var min = new double[] { double.MaxValue, double.MaxValue, double.MaxValue };
        var max = new double[] { double.MinValue, double.MinValue, double.MinValue };
        foreach (var p in soup.Points)
        {
            min[0] = Math.Min(min[0], p.X); max[0] = Math.Max(max[0], p.X);
            min[1] = Math.Min(min[1], p.Y); max[1] = Math.Max(max[1], p.Y);
            min[2] = Math.Min(min[2], p.Z); max[2] = Math.Max(max[2], p.Z);
        }
        double dx = max[0] - min[0], dy = max[1] - min[1], dz = max[2] - min[2];
        return Math.Max(Math.Sqrt(dx * dx + dy * dy + dz * dz), 1e-9);
    }
}
