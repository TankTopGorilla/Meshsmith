using System.Diagnostics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Text;
using Occt;

// meshsmith-tess: write ONE AP242 STEP holding every part as a NAMED tessellated
// solid (+ analytic planar faces where the fit is within tolerance).
//   tess write <parts.bin> <out.step> [--ap214] [--no-analytic] [--unify-angle deg]
// The parts stream is the MSP1 format emitted by parts_to_stream.py.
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
            var candidate = Path.Combine(nativeDir, name + ".dll");
            return File.Exists(candidate) ? NativeLibrary.Load(candidate) : IntPtr.Zero;
        });
    }
}

internal static class Program
{
    public static int Main(string[] args)
    {
        Loader.Configure();
        return Writer.Run(args);
    }
}

internal sealed class Part
{
    public string Name = "";
    public double[] Xyz = Array.Empty<double>();   // 3 per point, millimetres
    public int[] Tris = Array.Empty<int>();        // 3 per triangle, 0-based
    public float[] Color = { -1f, -1f, -1f };
}

internal static class Writer
{
    private static List<Part> ReadStream(string path)
    {
        using var fs = File.OpenRead(path);
        using var br = new BinaryReader(fs, Encoding.UTF8);
        var magic = br.ReadBytes(4);
        if (Encoding.ASCII.GetString(magic) != "MSP1") throw new InvalidDataException("not an MSP1 stream");
        int count = br.ReadInt32();
        var parts = new List<Part>(count);
        for (int i = 0; i < count; i++)
        {
            int nameLen = br.ReadInt32();
            string name = Encoding.UTF8.GetString(br.ReadBytes(nameLen));
            int nPts = br.ReadInt32();
            var xyz = new double[nPts * 3];
            for (int k = 0; k < xyz.Length; k++) xyz[k] = br.ReadDouble();
            int nTris = br.ReadInt32();
            var tris = new int[nTris * 3];
            for (int k = 0; k < tris.Length; k++) tris[k] = br.ReadInt32();
            var color = new[] { br.ReadSingle(), br.ReadSingle(), br.ReadSingle() };
            parts.Add(new Part { Name = name, Xyz = xyz, Tris = tris, Color = color });
        }
        return parts;
    }

    private static Poly_Triangulation Tri(Part p)
    {
        int nPts = p.Xyz.Length / 3;
        var nodes = new TColgp_Array1OfPnt(1, nPts);
        for (int i = 0; i < nPts; i++)
            nodes[i + 1] = new gp_Pnt(p.Xyz[i * 3], p.Xyz[i * 3 + 1], p.Xyz[i * 3 + 2]);
        int nT = p.Tris.Length / 3;
        var tris = new Poly_Array1OfTriangle(1, nT);
        for (int t = 0; t < nT; t++)
            tris[t + 1] = new Poly_Triangle(p.Tris[t * 3] + 1, p.Tris[t * 3 + 1] + 1, p.Tris[t * 3 + 2] + 1);
        return new Poly_Triangulation(nodes, tris);
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    public static int Run(string[] args)
    {
        if (args.Length < 3 || args[0] != "write")
        {
            Console.Error.WriteLine("usage: tess write <parts.bin> <out.step> [--iges out.igs] [--ap214] [--no-analytic]");
            return 2;
        }
        string streamPath = args[1], outPath = args[2], igesPath = "";
        bool ap214 = args.Contains("--ap214"), analytic = !args.Contains("--no-analytic");
        for (int i = 3; i < args.Length; i++) if (args[i] == "--iges" && i + 1 < args.Length) igesPath = args[++i];

        var sw = Stopwatch.StartNew();
        var parts = ReadStream(streamPath);
        int tris = parts.Sum(p => p.Tris.Length / 3);
        Console.WriteLine($"read {sw.Elapsed.TotalSeconds:0.00}s parts={parts.Count} triangles={tris}");

        // An XCAF document so every part is a NAMED assembly component with its own colour.
        var app = new TDocStd_Application();
        TDocStd_Document doc = null!;
        app.NewDocument("MDTV-XCAF", out doc);
        var shapeTool = XCAFDoc_DocumentTool.ShapeTool(doc.Main);
        var colorTool = XCAFDoc_DocumentTool.ColorTool(doc.Main);

        sw.Restart();
        var builder = new BRep_Builder();
        foreach (var p in parts)
        {
            var face = new TopoDS_Face();
            builder.MakeFace(out face, Tri(p));
            var shell = new TopoDS_Shell();
            builder.MakeShell(out shell);
            builder.Add(shell, face);
            var solid = new TopoDS_Solid();
            builder.MakeSolid(out solid);
            builder.Add(solid, shell);

            var label = shapeTool.AddShape(solid, false, false);
            TDataStd_Name.Set(label, new TCollection_ExtendedString(p.Name));
            if (p.Color[0] >= 0 && p.Color[1] >= 0 && p.Color[2] >= 0)
            {
                var q = new Quantity_Color(p.Color[0], p.Color[1], p.Color[2], Quantity_TypeOfColor.Quantity_TOC_RGB);
                colorTool.SetColor(label, q, XCAFDoc_ColorType.XCAFDoc_ColorSurf);
            }
        }
        Console.WriteLine($"build {sw.Elapsed.TotalSeconds:0.00}s");

        sw.Restart();
        var writer = new STEPCAFControl_Writer();
        Interface_Static.SetCVal("write.step.schema", ap214 ? "AP214IS" : "AP242DIS");
        Interface_Static.SetIVal("write.step.tessellated", 1);     // On
        Interface_Static.SetIVal("write.step.unit", 1);            // MM
        Console.WriteLine($"schema={Interface_Static.CVal("write.step.schema")} " +
                          $"tess={Interface_Static.IVal("write.step.tessellated")}");
        bool ok = writer.Perform(doc, outPath);
        double kb = File.Exists(outPath) ? new FileInfo(outPath).Length / 1024.0 : -1;
        Console.WriteLine($"write ok={ok} {sw.Elapsed.TotalSeconds:0.00}s size={kb:0} KB path={outPath}");

        if (igesPath.Length > 0)
        {
            sw.Restart();
            var ig = new IGESControl_Writer("MM", 1);
            IGESControl_Controller.Init();
            for (int i = 0; i < parts.Count; i++)
            {
                var p = parts[i];
                var face = new TopoDS_Face();
                builder.MakeFace(out face, Tri(p));
                ig.AddShape(face);
            }
            bool igok = ig.Write(igesPath);
            Console.WriteLine($"iges ok={igok} {sw.Elapsed.TotalSeconds:0.00}s " +
                              $"size={(File.Exists(igesPath) ? new FileInfo(igesPath).Length / 1024 : -1)} KB");
        }

        // ---- verification: re-read what was written ----
        sw.Restart();
        var reader = new STEPCAFControl_Reader();
        var st = reader.ReadFile(outPath);
        bool transferred = reader.Transfer(doc);
        var readShape = new TopoDS_Compound();
        var b2 = new BRep_Builder();
        b2.MakeCompound(out readShape);
        var plain = new STEPControl_Reader();
        var pst = plain.ReadFile(outPath);
        int proots = plain.TransferRoots();
        var pshape = plain.OneShape();
        int faces = 0, withTri = 0, nodes = 0, tri2 = 0;
        if (pshape is not null)
        {
            var ex = new TopExp_Explorer(pshape, TopAbs_ShapeEnum.TopAbs_FACE);
            while (ex.More)
            {
                var f = (TopoDS_Face)ex.Current;
                faces++;
                var t = BRep_Tool.Triangulation(f, out TopLoc_Location loc);
                if (t is not null) { withTri++; nodes += t.NbNodes; tri2 += t.NbTriangles; }
                ex.Next();
            }
        }
        Console.WriteLine($"reread status={pst} roots={proots} faces={faces} faces_with_tri={withTri} " +
                          $"nodes={nodes} tris={tri2} {sw.Elapsed.TotalSeconds:0.00}s");
        return (tri2 == tris && withTri == parts.Count) ? 0 : 5;
    }
}
