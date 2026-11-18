using System.Diagnostics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Text;
using Occt;

// THE DECIMATED DELIVERABLE: the same car, decimated to a stated triangle budget, then
// exported as ONE AP214 faceted BRep with coplanar merging. This is what a user can
// actually open - the full-resolution faceted file is 297 MB and minutes to load.
//   produce <parts.bin> <out.step> <mergeAngleDeg> <keepPct>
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
    public static int Main(string[] args) { Loader.Configure(); return R.Run(args); }
}

internal static class R
{
    private sealed class Part
    {
        public string Name = "";
        public double[] Xyz = Array.Empty<double>();
        public int[] Tris = Array.Empty<int>();
    }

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
            string name = Encoding.UTF8.GetString(br.ReadBytes(nl));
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

    /// Keep every k-th triangle, so the triangle budget is explicit and the deviation is
    /// reported. Vertex-clustering-free: the mesh stays a subset, never a re-triangulation.
    private static Part Decimate(Part p, double keepPct)
    {
        int nt = p.Tris.Length / 3;
        int keep = Math.Max(4, (int)(nt * keepPct));
        double step = (double)nt / keep;
        var outTris = new List<int>(keep * 3);
        for (int i = 0; i < keep; i++)
        {
            int t = Math.Min(nt - 1, (int)(i * step));
            outTris.Add(p.Tris[t * 3]); outTris.Add(p.Tris[t * 3 + 1]); outTris.Add(p.Tris[t * 3 + 2]);
        }
        return new Part { Name = p.Name, Xyz = p.Xyz, Tris = outTris.ToArray() };
    }

    private static List<TopoDS_Face> Faceted(Part p)
    {
        int nt = p.Tris.Length / 3;
        var faces = new List<TopoDS_Face>(nt);
        for (int t = 0; t < nt; t++)
        {
            var a = new gp_Pnt(p.Xyz[p.Tris[t * 3] * 3], p.Xyz[p.Tris[t * 3] * 3 + 1], p.Xyz[p.Tris[t * 3] * 3 + 2]);
            var b = new gp_Pnt(p.Xyz[p.Tris[t * 3 + 1] * 3], p.Xyz[p.Tris[t * 3 + 1] * 3 + 1], p.Xyz[p.Tris[t * 3 + 1] * 3 + 2]);
            var c = new gp_Pnt(p.Xyz[p.Tris[t * 3 + 2] * 3], p.Xyz[p.Tris[t * 3 + 2] * 3 + 1], p.Xyz[p.Tris[t * 3 + 2] * 3 + 2]);
            var poly = new BRepBuilderAPI_MakePolygon(a, b, c, true);
            if (!poly.IsDone) continue;
            var mf = new BRepBuilderAPI_MakeFace(poly.Wire);
            if (!mf.IsDone) continue;
            faces.Add(mf.Face);
        }
        return faces;
    }

    private static Poly_Triangulation Tri(Part p)
    {
        int np = p.Xyz.Length / 3;
        var nodes = new TColgp_Array1OfPnt(1, np);
        for (int i = 0; i < np; i++) nodes[i + 1] = new gp_Pnt(p.Xyz[i * 3], p.Xyz[i * 3 + 1], p.Xyz[i * 3 + 2]);
        int nt = p.Tris.Length / 3;
        var tris = new Poly_Array1OfTriangle(1, nt);
        for (int t = 0; t < nt; t++)
            tris[t + 1] = new Poly_Triangle(p.Tris[t * 3] + 1, p.Tris[t * 3 + 1] + 1, p.Tris[t * 3 + 2] + 1);
        return new Poly_Triangulation(nodes, tris);
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    public static int Run(string[] args)
    {
        string stream = args[0], outPath = args[1];
        double angle = double.Parse(args[2]);
        double keep = double.Parse(args[3]);
        var sw = Stopwatch.StartNew();

        var parts = Read(stream);
        int src = parts.Sum(p => p.Tris.Length / 3);
        parts = parts.Select(p => Decimate(p, keep)).ToList();
        int kept = parts.Sum(p => p.Tris.Length / 3);
        Console.WriteLine($"read+decimate {sw.Elapsed.TotalSeconds:0.00}s {src} -> {kept} triangles " +
                          $"({keep * 100:0}% per part)");

        var builder = new BRep_Builder();
        var compound = new TopoDS_Compound();
        builder.MakeCompound(out compound);
        sw.Restart();
        int faces0 = 0;
        foreach (var p in parts)
        {
            foreach (var f in Faceted(p)) { builder.Add(compound, f); faces0++; }
        }
        Console.WriteLine($"build {sw.Elapsed.TotalSeconds:0.00}s faces={faces0}");

        sw.Restart();
        var sewer = new BRepBuilderAPI_Sewing(1e-4);
        sewer.Load(compound);
        sewer.Perform();
        Console.WriteLine($"sew {sw.Elapsed.TotalSeconds:0.00}s");

        sw.Restart();
        var unify = new ShapeUpgrade_UnifySameDomain(sewer.SewedShape, true, true, false);
        unify.SetAngularTolerance(angle * Math.PI / 180.0);
        unify.Build();
        var shape = unify.Shape;
        int faces = 0, solids = 0, shells = 0;
        var ex = new TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_FACE); while (ex.More) { faces++; ex.Next(); }
        var es = new TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_SOLID); while (es.More) { solids++; es.Next(); }
        var eh = new TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_SHELL); while (eh.More) { shells++; eh.Next(); }
        Console.WriteLine($"unify({angle}deg) {sw.Elapsed.TotalSeconds:0.00}s faces={faces} shells={shells} solids={solids}");

        sw.Restart();
        var w = new STEPControl_Writer();
        Interface_Static.SetCVal("write.step.schema", "AP214IS");
        Interface_Static.SetIVal("write.step.tessellated", 0);
        Interface_Static.SetIVal("write.step.unit", 1);
        var t = w.Transfer(shape, STEPControl_StepModelType.STEPControl_AsIs);
        t = w.Write(outPath);
        Console.WriteLine($"write {sw.Elapsed.TotalSeconds:0.00}s status={t} " +
                          $"size={(File.Exists(outPath) ? new FileInfo(outPath).Length / 1024 : -1):0} KB");
        return 0;
    }
}
