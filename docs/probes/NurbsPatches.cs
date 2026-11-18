using System.Diagnostics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using Occt;

// Is the NURBS failure the METHOD (one global patch on a plane parameterisation, which
// folds on a curved part) or the INPUT?
//
// Splits the region into K x K patches, each with its OWN plane parameterisation and its
// OWN B-spline surface, then reports the deviation per patch. If patch-based reaches the
// tolerance where one global fit cannot, the useful path is patch-based reverse
// engineering, and this repo's 18.8 % primitive ceiling is not the end of the story.
//   patches <parts.bin> <partName> <K>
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
    private sealed class Part { public string Name = ""; public double[] Xyz = Array.Empty<double>(); public int[] Tris = Array.Empty<int>(); }

    private static List<Part> Read(string path)
    {
        using var fs = File.OpenRead(path);
        using var br = new BinaryReader(fs);
        br.ReadBytes(4);
        int n = br.ReadInt32();
        var parts = new List<Part>(n);
        for (int i = 0; i < n; i++)
        {
            int nl = br.ReadInt32();
            string name = System.Text.Encoding.UTF8.GetString(br.ReadBytes(nl));
            int np = br.ReadInt32();
            var xyz = new double[np * 3];
            for (int k = 0; k < xyz.Length; k++) xyz[k] = br.ReadDouble();
            int nt = br.ReadInt32();
            var tris = new int[nt * 3];
            for (int k = 0; k < tris.Length; k++) tris[k] = br.ReadInt32();
            br.ReadSingle(); br.ReadSingle(); br.ReadSingle();
            parts.Add(new Part { Name = name, Xyz = xyz, Tris = tris });
        }
        return parts;
    }

    /// Best-fit plane for a point cloud -> (origin, u axis, v axis, normal).
    private static (double[] o, double[] eu, double[] ev, double[] en, double res) Plane(IReadOnlyList<double[]> pts)
    {
        int n = pts.Count;
        double[] c = { 0, 0, 0 };
        foreach (var p in pts) { c[0] += p[0]; c[1] += p[1]; c[2] += p[2]; }
        c[0] /= n; c[1] /= n; c[2] /= n;

        double bestRes = double.MaxValue;
        double[] bestN = { 0, 0, 1 };
        for (int drop = 0; drop < 3; drop++)
        {
            int i0 = (drop + 1) % 3, i1 = (drop + 2) % 3, id = drop;
            double s00 = 0, s01 = 0, s02 = 0, s11 = 0, s12 = 0, s22 = 0, t0 = 0, t1 = 0, t2 = 0;
            foreach (var p in pts)
            {
                double x = p[i0] - c[i0], y = p[i1] - c[i1], z = p[id] - c[id];
                s00 += x * x; s01 += x * y; s02 += x; s11 += y * y; s12 += y; s22 += 1;
                t0 += x * z; t1 += y * z; t2 += z;
            }
            double det = s00 * (s11 * s22 - s12 * s12) - s01 * (s01 * s22 - s12 * s02) + s02 * (s01 * s12 - s11 * s02);
            if (Math.Abs(det) < 1e-20) continue;
            double a = (t0 * (s11 * s22 - s12 * s12) - s01 * (t1 * s22 - s12 * t2) + s02 * (t1 * s12 - s11 * t2)) / det;
            double b = (s00 * (t1 * s22 - s12 * t2) - t0 * (s01 * s22 - s12 * s02) + s02 * (s01 * t2 - t1 * s02)) / det;
            double cc = (s00 * (s11 * t2 - t1 * s12) - s01 * (s01 * t2 - t1 * s02) + t0 * (s01 * s12 - s11 * s02)) / det;
            double res = 0;
            foreach (var p in pts)
            {
                double x = p[i0] - c[i0], y = p[i1] - c[i1], z = p[id] - c[id];
                res = Math.Max(res, Math.Abs(z - (a * x + b * y + cc)));
            }
            if (res < bestRes)
            {
                bestRes = res;
                var nn = new double[3]; nn[id] = 1; nn[i0] = -a; nn[i1] = -b;
                double len = Math.Sqrt(nn[0] * nn[0] + nn[1] * nn[1] + nn[2] * nn[2]);
                bestN = new[] { nn[0] / len, nn[1] / len, nn[2] / len };
            }
        }

        var nv = new V3(bestN[0], bestN[1], bestN[2]);
        var e1 = Math.Abs(nv.X) < 0.9 ? new V3(1, 0, 0) : new V3(0, 1, 0);
        e1 = (e1 - nv * (e1 * nv)).Normalized();
        var e2 = nv.Cross(e1);
        return (c, new[] { e1.X, e1.Y, e1.Z }, new[] { e2.X, e2.Y, e2.Z }, bestN, bestRes);
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    public static int Run(string[] args)
    {
        var parts = Read(args[0]);
        string want = args[1];
        int K = args.Length > 2 ? int.Parse(args[2]) : 4;
        var part = parts.FirstOrDefault(p => p.Name == want);
        if (part is null) { Console.WriteLine($"no part '{want}'"); return 2; }

        int np = part.Xyz.Length / 3;
        var pts = new double[np][];
        for (int i = 0; i < np; i++) pts[i] = new[] { part.Xyz[i * 3], part.Xyz[i * 3 + 1], part.Xyz[i * 3 + 2] };

        var (o, eu, ev, en, planeRes) = Plane(pts);
        Console.WriteLine($"part '{part.Name}': {np} verts, {part.Tris.Length / 3} tris. " +
                          $"global plane residual={planeRes:0.0} mm. K={K} patches");

        // global (u,v) from the best-fit plane - only used to BUCKET vertices into patches
        var uv = new (double U, double V)[np];
        double uMin = double.MaxValue, uMax = double.MinValue, vMin = double.MaxValue, vMax = double.MinValue;
        for (int i = 0; i < np; i++)
        {
            double dx = pts[i][0] - o[0], dy = pts[i][1] - o[1], dz = pts[i][2] - o[2];
            double u = dx * eu[0] + dy * eu[1] + dz * eu[2];
            double v = dx * ev[0] + dy * ev[1] + dz * ev[2];
            uv[i] = (u, v);
            uMin = Math.Min(uMin, u); uMax = Math.Max(uMax, u);
            vMin = Math.Min(vMin, v); vMax = Math.Max(vMax, v);
        }

        // bucket
        var cells = new List<double[]>[K, K];
        for (int i = 0; i < np; i++)
        {
            int iu = Math.Min(K - 1, (int)((uv[i].U - uMin) / Math.Max(1e-9, uMax - uMin) * K));
            int iv = Math.Min(K - 1, (int)((uv[i].V - vMin) / Math.Max(1e-9, vMax - vMin) * K));
            (cells[iu, iv] ??= new List<double[]>()).Add(pts[i]);
        }

        int built = 0, valid = 0, empty = 0;
        double globalMax = 0;
        var p95s = new List<double>();
        var sw = Stopwatch.StartNew();
        for (int iu = 0; iu < K; iu++)
            for (int iv = 0; iv < K; iv++)
            {
                var cell = cells[iu, iv];
                if (cell is null || cell.Count < 9) { empty++; continue; }
                // per-patch plane -> own (u,v)
                var (po, peu, pev, pen, _) = Plane(cell);
                double a0 = double.MaxValue, a1 = double.MinValue, b0 = double.MaxValue, b1 = double.MinValue;
                var loc = new (double A, double B, double H)[cell.Count];
                for (int k = 0; k < cell.Count; k++)
                {
                    double dx = cell[k][0] - po[0], dy = cell[k][1] - po[1], dz = cell[k][2] - po[2];
                    double a = dx * peu[0] + dy * peu[1] + dz * peu[2];
                    double b = dx * pev[0] + dy * pev[1] + dz * pev[2];
                    double h = dx * pen[0] + dy * pen[1] + dz * pen[2];
                    loc[k] = (a, b, h);
                    a0 = Math.Min(a0, a); a1 = Math.Max(a1, a);
                    b0 = Math.Min(b0, b); b1 = Math.Max(b1, b);
                }
                int g = Math.Max(4, Math.Min(10, (int)Math.Sqrt(cell.Count)));
                var sum = new double[g, g]; var cnt = new int[g, g];
                foreach (var (A, B, H) in loc)
                {
                    int ia = Math.Min(g - 1, (int)((A - a0) / Math.Max(1e-9, a1 - a0) * (g - 1)));
                    int ib = Math.Min(g - 1, (int)((B - b0) / Math.Max(1e-9, b1 - b0) * (g - 1)));
                    sum[ia, ib] += H; cnt[ia, ib]++;
                }
                for (int pass = 0; pass < 3; pass++)
                    for (int i = 0; i < g; i++)
                        for (int j = 0; j < g; j++)
                        {
                            if (cnt[i, j] != 0) continue;
                            double s = 0; int c = 0;
                            for (int di = -1; di <= 1; di++)
                                for (int dj = -1; dj <= 1; dj++)
                                {
                                    int a = i + di, b = j + dj;
                                    if (a < 0 || b < 0 || a >= g || b >= g || cnt[a, b] <= 0) continue;
                                    s += sum[a, b] / cnt[a, b]; c++;
                                }
                            if (c > 0) { sum[i, j] = s / c; cnt[i, j] = -c; }
                        }
                var grid = new TColgp_Array2OfPnt(1, g, 1, g);
                for (int i = 0; i < g; i++)
                    for (int j = 0; j < g; j++)
                    {
                        double a = a0 + (a1 - a0) * i / (g - 1);
                        double b = b0 + (b1 - b0) * j / (g - 1);
                        double h = cnt[i, j] == 0 ? 0 : (cnt[i, j] > 0 ? sum[i, j] / cnt[i, j] : sum[i, j]);
                        grid[i + 1, j + 1] = new gp_Pnt(po[0] + peu[0] * a + pev[0] * b + pen[0] * h,
                                                        po[1] + peu[1] * a + pev[1] * b + pen[1] * h,
                                                        po[2] + peu[2] * a + pev[2] * b + pen[2] * h);
                    }
                var fitter = new GeomAPI_PointsToBSplineSurface(grid, 3, 8, GeomAbs_Shape.GeomAbs_C2, 1.0);
                if (!fitter.IsDone || fitter.Surface is null) continue;
                built++;
                var surf = fitter.Surface;
                var devs = new List<double>(cell.Count);
                double mx = 0;
                foreach (var p in cell)
                {
                    var proj = new GeomAPI_ProjectPointOnSurf(new gp_Pnt(p[0], p[1], p[2]), surf);
                    if (proj.NbPoints == 0) { devs.Add(999); continue; }
                    devs.Add(proj.LowerDistance);
                    mx = Math.Max(mx, proj.LowerDistance);
                }
                devs.Sort();
                if (devs.Count > 0) p95s.Add(devs[(int)(devs.Count * 0.95)]);
                globalMax = Math.Max(globalMax, mx);

                var bs = (Geom_BSplineSurface)surf;
                var maker = new BRepBuilderAPI_MakeFace();
                maker.Init(surf, bs.UKnot(bs.FirstUKnotIndex), bs.UKnot(bs.LastUKnotIndex),
                                bs.VKnot(bs.FirstVKnotIndex), bs.VKnot(bs.LastVKnotIndex), 1e-7);
                if (maker.IsDone && new BRepCheck_Analyzer(maker.Face).IsValid) valid++;
            }
        p95s.Sort();
        double medP95 = p95s.Count > 0 ? p95s[p95s.Count / 2] : 0;
        Console.WriteLine($"patches: built={built} valid={valid} skipped(too few pts)={empty}  {sw.Elapsed.TotalSeconds:0.0}s");
        Console.WriteLine($"per-patch p95 deviation: median={medP95:0.000} mm  worst={globalMax:0.000} mm");
        Console.WriteLine($"verdict: {(medP95 <= 2.0 ? "PATCH-BASED NURBS REACHES ~2mm - viable editable path" : "still far above tolerance")}");
        return 0;
    }
}

internal readonly struct V3
{
    public readonly double X, Y, Z;
    public V3(double x, double y, double z) { X = x; Y = y; Z = z; }
    public static V3 operator +(V3 a, V3 b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static V3 operator -(V3 a, V3 b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static V3 operator *(V3 a, double s) => new(a.X * s, a.Y * s, a.Z * s);
    public static double operator *(V3 a, V3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
    public V3 Cross(V3 b) => new(Y * b.Z - Z * b.Y, Z * b.X - X * b.Z, X * b.Y - Y * b.X);
    public V3 Normalized() { double l = Math.Sqrt(X * X + Y * Y + Z * Z); return l < 1e-15 ? this : new(X / l, Y / l, Z / l); }
}
