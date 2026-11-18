using System.Runtime.InteropServices;
using Meshsmith.Core.Brep;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Occt;

// Is the failed seam a TOLERANCE problem or a TOPOLOGY problem?
//
// Instead of modelling the pipeline (my earlier probe did that badly), drive the REAL pipeline
// and vary the one knob the seam depends on: the fit tolerance. If the same part closes at a
// slightly looser tolerance, the 4 free edges are a sub-tolerance displacement and the fix is a
// snap/bridge. If it never closes no matter the tolerance, the fitted face does not share a
// boundary with the exact facets at all and a refit is required.
//
//   SeamProbe <part.stl>
internal static class Loader
{
    [DllImport("kernel32", SetLastError = true, CharSet = CharSet.Unicode)]
    private static extern bool SetDefaultDllDirectories(uint directoryFlags);
    [DllImport("kernel32", SetLastError = true, CharSet = CharSet.Unicode)]
    private static extern IntPtr AddDllDirectory(string newDirectory);
    private const uint LoadLibrarySearchDefaultDirs = 0x1000;
    public static void Configure()
    {
        string nativeDir = Path.Combine(AppContext.BaseDirectory, "occt", "x64");
        SetDefaultDllDirectories(LoadLibrarySearchDefaultDirs);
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
    public static int Main(string[] args) { Loader.Configure(); return P.Run(args); }
}

internal static class P
{
    public static int Run(string[] args)
    {
        string stl = args[0];
        double baseTol = 0.5;   // overwritten from the first result below
        Console.WriteLine($"part={Path.GetFileName(stl)}");
        Console.WriteLine();
        Console.WriteLine($"{"tol",-12} {"xbase",-7} {"faces",-7} {"faceted",-8} {"fac%",-8} {"regfb",-6} {"valid",-6} {"solids",-7} {"time",-7}");

        foreach (double mult in new[] { 1.0, 2.0, 4.0, 8.0, 16.0 })
        {
            double tol = baseTol * mult;
            var sw = System.Diagnostics.Stopwatch.StartNew();
            var result = ConversionPipeline.Run(stl, new ConversionOptions
            {
                ToleranceOverride = tol,
                VerifyArtifacts = false,
                Progress = null
            });
            sw.Stop();
            if (mult == 1.0) baseTol = result.FitTolerance;
            int tris = result.TriangleCount;
            double facPct = tris > 0 ? 100.0 * result.FacetedTriangles / tris : 0;
            Console.WriteLine($"{result.FitTolerance,-12:0.0000} {mult,-7:0.0} {result.FaceCount,-7} " +
                              $"{result.FacetedTriangles,-8} {(facPct):-7:0.0}% {result.RegionFallbacks,-6} " +
                              $"{(result.IsValidSolid ? "yes" : "NO"),-6} {result.SolidCount,-7} {sw.Elapsed.TotalSeconds,-7:0.00}");
        }

        Console.WriteLine();
        Console.WriteLine("Reading: if 'faceted' stays >90% of triangles at EVERY tolerance, the");
        Console.WriteLine("seam is topological (refit). If it collapses at some rung, it is a snap/bridge fix.");
        return 0;
    }
}
