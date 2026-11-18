using System.Diagnostics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using Occt;

// THE ONE UNTESTED METHOD: fit a NURBS (B-spline) surface to an organic region and ask
// whether it becomes an EDITABLE SURFACE within tolerance.
//
// Planes and cylinders were measured to fail on a car (18.8 % / ~0 % of area). NURBS is
// what the scan-to-CAD tools use for the rest, and this repo has never measured it.
//
// Method: best-fit plane gives (u,v); sample vertices onto a regular grid; fit
// GeomAPI_PointsToBSplineSurface; report max + p95 deviation of the ORIGINAL vertices
// from the fitted surface; build a face and validate it.
//   nurbs <parts.bin> <partName>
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
    public static int Main(string[] args) { Loader.Configure(); return N.Run(args); }
}

internal static class N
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

    [MethodImpl(MethodImplOptions.NoInlining)]
    public static int Run(string[] args)
    {
        string stream = args[0];
        string want = args[1];
        var parts = Read(stream);
        var part = parts.FirstOrDefault(p => p.Name == want);
        if (part is null)
        {
            Console.WriteLine($"no part '{want}'");
            return 2;
        }
        int np = part.Xyz.Length / 3;
        Console.WriteLine($"part '{part.Name}': {np} vertices, {part.Tris.Length / 3} triangles");

        var pts = new gp_Pnt[np];
        for (int i = 0; i < np; i++) pts[i] = new gp_Pnt(part.Xyz[i * 3], part.Xyz[i * 3 + 1], part.Xyz[i * 3 + 2]);

        // ---- best-fit plane -> (u,v) parameterisation ----
        double cx = 0, cy = 0, cz = 0;
        foreach (var p in pts) { cx += p.X; cy += p.Y; cz += p.Z; }
        cx /= np; cy /= np; cz /= np;
        var C = new gp_Pnt(cx, cy, cz);
        double[,] cov = new double[3, 3];
        foreach (var p in pts)
        {
            double[] d = { p.X - cx, p.Y - cy, p.Z - cz };
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++) cov[i, j] += d[i] * d[j];
        }
        // power iteration for the smallest eigenvector is awkward; use Jacobi-free trick:
        // normal = direction with the SMALLEST spread, found by 2-parameter least squares.
        // Fit z = A x + B y + D  in the frame where |normal.z| is largest (try all 3).
        double bestRes = double.MaxValue; double[] bestN = { 0, 0, 1 };
        for (int drop = 0; drop < 3; drop++)
        {
            int i0 = (drop + 1) % 3, i1 = (drop + 2) % 3, id = drop;
            // solve  val[id] = a*val[i0] + b*val[i1] + c
            double s00 = 0, s01 = 0, s02 = 0, s11 = 0, s12 = 0, s22 = 0;
            double t0 = 0, t1 = 0, t2 = 0;
            foreach (var p in pts)
            {
                double[] d = { p.X - cx, p.Y - cy, p.Z - cz };
                double x = d[i0], y = d[i1], z = d[id];
                s00 += x * x; s01 += x * y; s02 += x; s11 += y * y; s12 += y; s22 += 1;
                t0 += x * z; t1 += y * z; t2 += z;
            }
            double det = s00 * (s11 * s22 - s12 * s12) - s01 * (s01 * s22 - s12 * s02) + s02 * (s01 * s12 - s11 * s02);
            if (Math.Abs(det) < 1e-18) continue;
            double a = (t0 * (s11 * s22 - s12 * s12) - s01 * (t1 * s22 - s12 * t2) + s02 * (t1 * s12 - s11 * t2)) / det;
            double b = (s00 * (t1 * s22 - s12 * t2) - t0 * (s01 * s22 - s12 * s02) + s02 * (s01 * t2 - t1 * s02)) / det;
            double c0 = (s00 * (s11 * t2 - t1 * s12) - s01 * (s01 * t2 - t1 * s02) + t0 * (s01 * s12 - s11 * s02)) / det;
            double res = 0;
            foreach (var p in pts)
            {
                double[] d = { p.X - cx, p.Y - cy, p.Z - cz };
                res = Math.Max(res, Math.Abs(d[id] - (a * d[i0] + b * d[i1] + c0)));
            }
            if (res < bestRes)
            {
                bestRes = res;
                var n = new double[3]; n[id] = 1; n[i0] = -a; n[i1] = -b;
                double len = Math.Sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
                bestN = new[] { n[0] / len, n[1] / len, n[2] / len };
            }
        }
        Console.WriteLine($"best-fit plane residual (max) = {bestRes:0.00} mm  normal=({bestN[0]:0.000},{bestN[1]:0.000},{bestN[2]:0.000})");

        // orthonormal frame
        var nv = new Vec3d(bestN[0], bestN[1], bestN[2]);
        var e1 = Math.Abs(nv.X) < 0.9 ? new Vec3d(1, 0, 0) : new Vec3d(0, 1, 0);
        e1 = (e1 - nv * (e1 * nv)).Normalized();
        var e2 = nv.Cross(e1);

        // (u,v,h) per vertex
        var uv = new (double U, double V, double H)[np];
        double uMin = double.MaxValue, uMax = double.MinValue, vMin = double.MaxValue, vMax = double.MinValue;
        for (int i = 0; i < np; i++)
        {
            var d = new Vec3d(pts[i].X - cx, pts[i].Y - cy, pts[i].Z - cz);
            double u = d * e1, v = d * e2, h = d * nv;
            uv[i] = (u, v, h);
            uMin = Math.Min(uMin, u); uMax = Math.Max(uMax, u);
            vMin = Math.Min(vMin, v); vMax = Math.Max(vMax, v);
        }
        Console.WriteLine($"uv extent = {uMax - uMin:0.0} x {vMax - vMin:0.0} mm");

        // ---- regular grid of samples: average h in each cell ----
        foreach (int g in new[] { 8, 16, 24, 32 })
        {
            var sum = new double[g, g];
            var cnt = new int[g, g];
            for (int i = 0; i < np; i++)
            {
                int iu = (int)((uv[i].U - uMin) / Math.Max(1e-9, uMax - uMin) * (g - 1));
                int iv = (int)((uv[i].V - vMin) / Math.Max(1e-9, vMax - vMin) * (g - 1));
                sum[iu, iv] += uv[i].H; cnt[iu, iv]++;
            }
            // fill empty cells by neighbour average so the fit has no holes
            for (int pass = 0; pass < 3; pass++)
            {
                for (int i = 0; i < g; i++)
                    for (int j = 0; j < g; j++)
                    {
                        if (cnt[i, j] > 0) continue;
                        double s = 0; int k = 0;
                        for (int di = -1; di <= 1; di++)
                            for (int dj = -1; dj <= 1; dj++)
                            {
                                int a = i + di, b = j + dj;
                                if (a < 0 || b < 0 || a >= g || b >= g || cnt[a, b] == 0) continue;
                                s += sum[a, b] / cnt[a, b]; k++;
                            }
                        if (k > 0) { sum[i, j] = s / k * 1; cnt[i, j] = -k; }
                    }
            }
            var grid = new TColgp_Array2OfPnt(1, g, 1, g);
            for (int i = 0; i < g; i++)
                for (int j = 0; j < g; j++)
                {
                    double u = uMin + (uMax - uMin) * i / (g - 1);
                    double v = vMin + (vMax - vMin) * j / (g - 1);
                    double h = cnt[i, j] == 0 ? 0 : (cnt[i, j] > 0 ? sum[i, j] / cnt[i, j] : sum[i, j]);
                    var w = C.Translated(new gp_Vec(e1.X * u + e2.X * v + nv.X * h, e1.Y * u + e2.Y * v + nv.Y * h, e1.Z * u + e2.Z * v + nv.Z * h));
                    grid[i + 1, j + 1] = w;
                }
            var sw = Stopwatch.StartNew();
            var fitter = new GeomAPI_PointsToBSplineSurface(grid, 3, 8, GeomAbs_Shape.GeomAbs_C2, 1.0);
            bool done = fitter.IsDone;
            var surf = fitter.Surface;
            double t = sw.Elapsed.TotalSeconds;
            if (!done || surf is null)
            {
                Console.WriteLine($"grid {g}x{g}: fit FAILED");
                continue;
            }
            double maxDev = 0, sumDev = 0;
            var devs = new List<double>(np);
            for (int i = 0; i < np; i++)
            {
                var P = pts[i];
                var proj = new GeomAPI_ProjectPointOnSurf(P, surf);
                if (proj.NbPoints == 0) { devs.Add(999); continue; }
                double d = proj.LowerDistance;
                devs.Add(d);
                maxDev = Math.Max(maxDev, d); sumDev += d;
            }
            devs.Sort();
            double p95 = devs[(int)(devs.Count * 0.95)];
            Console.WriteLine($"grid {g}x{g} ({g * g} ctrl pts): fit {t:0.00}s  " +
                              $"max_dev={maxDev:0.000} p95={p95:0.000} mean={sumDev / np:0.000} mm  " +
                              $"degree=({surf.UDegree},{surf.VDegree})");

            // ---- can it become a FACE, and is that face valid? ----
            var bs = (Geom_BSplineSurface)surf;
            double u0 = bs.UKnot(bs.FirstUKnotIndex), u1 = bs.UKnot(bs.LastUKnotIndex);
            double v0 = bs.VKnot(bs.FirstVKnotIndex), v1 = bs.VKnot(bs.LastVKnotIndex);
            var maker = new BRepBuilderAPI_MakeFace();
            maker.Init(surf, u0, u1, v0, v1, 1e-7);
            if (!maker.IsDone) { Console.WriteLine("   face build FAILED"); continue; }
            bool valid = new BRepCheck_Analyzer(maker.Face).IsValid();
            var props = new BRepGProp_Face(maker.Face);
            double area = 0;
            // gaussian quadrature-free: use mass properties
            var mp = new GProp_GProps();
            BRepGProp.SurfaceProperties(maker.Face, out mp);
            area = mp.Mass;
            string verdict = valid && p95 <= 2.0 ? "EDITABLE NURBS SURFACE" : "rejected (deviation or validity)";
            Console.WriteLine($"   FACE: built={maker.IsDone} valid={valid} area={area:0.0} mm2  => {verdict}");
        }
        return 0;
    }
}

internal readonly struct Vec3d
{
    public readonly double X, Y, Z;
    public Vec3d(double x, double y, double z) { X = x; Y = y; Z = z; }
    public static Vec3d operator +(Vec3d a, Vec3d b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static Vec3d operator -(Vec3d a, Vec3d b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static Vec3d operator *(Vec3d a, double s) => new(a.X * s, a.Y * s, a.Z * s);
    public static double operator *(Vec3d a, Vec3d b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
    public Vec3d Cross(Vec3d b) => new(Y * b.Z - Z * b.Y, Z * b.X - X * b.Z, X * b.Y - Y * b.X);
    public Vec3d Normalized() { double l = Math.Sqrt(X * X + Y * Y + Z * Z); return l < 1e-15 ? this : new(X / l, Y / l, Z / l); }
}
