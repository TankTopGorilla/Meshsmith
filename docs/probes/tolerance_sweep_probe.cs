using System.Runtime.InteropServices;
using Meshsmith.Core.Pipeline;
using Occt;

// TOLERANCE SWEEP on FINELY-FEATURED parts.
//
// The corner-attribution test split the residual failures by mechanism: clamp_body0 is
// corner-dominated (blamed regions median 73.9 deg vs 40.3 healthy) while Body328-1 is INVERTED
// (13.1 deg vs 44.8). The prediction: a fine-featured part responds to raw TOLERANCE where a
// box-like part does not, because its failures are bounded by shallow folds at a 1/5000
// tolerance-to-size ratio rather than by sharp corners.
//
// This drives the REAL pipeline (ConversionPipeline.Run) at 1x..16x base tolerance and reports
// the DELIVERED analytic share - the honest number - not just the free-edge count.
//
//   TolSweep <part.stl>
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
        Console.WriteLine($"### {Path.GetFileName(stl)}");

        // establish the pipeline's own base tolerance from an unmodified run
        var first = ConversionPipeline.Run(stl, new ConversionOptions { VerifyArtifacts = false });
        double baseTol = first.FitTolerance;
        int tris = first.TriangleCount;
        Console.WriteLine($"  tris={tris} baseTol={baseTol:F5} mm");
        Console.WriteLine();
        Console.WriteLine($"  {"xbase",-6} {"tol(mm)",-11} {"faces",-7} {"faceted",-8} {"fac%",-7} {"DELIVERED",-10} {"regFall",-7} {"valid",-6} {"solid",-6} {"secs",-7}");

        void Row(string mult, ConversionResult r, double secs)
        {
            int t = r.TriangleCount;
            double facPct = t > 0 ? 100.0 * r.FacetedTriangles / t : 0;
            double delivered = t > 0 ? 100.0 * (t - r.FacetedTriangles) / t : 0;
            Console.WriteLine($"  {mult,-6} {r.FitTolerance,-11:F5} {r.FaceCount,-7} {r.FacetedTriangles,-8} " +
                              $"{facPct,-7:F1} {delivered,-10:F1} {r.RegionFallbacks,-7} " +
                              $"{(r.IsValidSolid ? "yes" : "NO"),-6} {r.SolidCount,-6} {secs,-7:F2}");
        }

        Row("1.0", first, first.ElapsedSeconds);

        foreach (double m in new[] { 2.0, 4.0, 8.0, 16.0 })
        {
            var sw = System.Diagnostics.Stopwatch.StartNew();
            var r = ConversionPipeline.Run(stl, new ConversionOptions
            {
                ToleranceOverride = baseTol * m,
                VerifyArtifacts = false
            });
            sw.Stop();
            Row(m.ToString("0.0"), r, sw.Elapsed.TotalSeconds);
        }

        Console.WriteLine();
        Console.WriteLine("  Reading: if DELIVERED rises materially at a higher rung, the part responds to");
        Console.WriteLine("  tolerance -> the fix is a policy change (P1-T1), not a corner rewrite.");
        return 0;
    }
}
