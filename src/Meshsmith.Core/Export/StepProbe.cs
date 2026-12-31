using System.Text;
using System.Text.RegularExpressions;
using OCC.Core.Bnd;
using OCC.Core.BRep;
using OCC.Core.BRepAdaptor;
using OCC.Core.BRepBndLib;
using OCC.Core.BRepCheck;
using OCC.Core.BRepGProp;
using OCC.Core.GeomAbs;
using OCC.Core.GProp;
using OCC.Core.IFSelect;
using OCC.Core.IGESControl;
using OCC.Core.STEPControl;
using OCC.Core.TopAbs;
using OCC.Core.TopExp;
using OCC.Core.TopoDS;
using OCC.Core.TopTools;

namespace Meshsmith.Core.Export;

/// <summary>Structured topology, metrology, and surface census report produced by <see cref="StepProbe"/>.</summary>
public sealed record StepProbeReport(
    string Path,
    string Format,
    string Schema,
    int Solids,
    int Shells,
    int Faces,
    int Edges,
    int FreeEdges,
    bool IsValid,
    double VolumeMm3,
    double SurfaceAreaMm2,
    double[] BoundsMin,
    double[] BoundsMax,
    IReadOnlyDictionary<string, int> SurfaceTypeCounts);

/// <summary>
/// Thread-safe Open CASCADE STEP/IGES inspector serialized under <see cref="NativeLoader.OcctGate"/>.
/// Reads a STEP (<c>.step</c>/<c>.stp</c>) or IGES (<c>.igs</c>/<c>.iges</c>) file and reports its
/// protocol schema, exact B-Rep topology counts, free-edge count, validity verdict, volume, surface
/// area, axis-aligned bounding box, and per-surface-type census.
/// </summary>
public static class StepProbe
{
    private const int HeaderScanLimitBytes = 65_536;
    private static readonly Regex FileSchemaRegex = new(
        @"FILE_SCHEMA\s*\(\s*\(\s*'([^']+)'",
        RegexOptions.IgnoreCase | RegexOptions.Singleline | RegexOptions.CultureInvariant);

    public static StepProbeReport Inspect(string path, CancellationToken cancellationToken = default)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(path);
        if (!File.Exists(path))
            throw new FileNotFoundException($"CAD file not found: '{path}'.", path);

        cancellationToken.ThrowIfCancellationRequested();
        NativeLoader.Configure();

        bool isIges = path.EndsWith(".igs", StringComparison.OrdinalIgnoreCase)
                   || path.EndsWith(".iges", StringComparison.OrdinalIgnoreCase);

        string format = isIges ? "IGES" : "STEP";
        string schema = isIges ? "IGES 5.3" : ReadStepHeaderSchema(path);

        lock (NativeLoader.OcctGate)
        {
            cancellationToken.ThrowIfCancellationRequested();

            TopoDS_Shape shape;
            object readerKeepAlive;
            if (isIges)
            {
                var iges = new IGESControl_Reader();
                var status = iges.ReadFile(path);
                if (status != IFSelect_ReturnStatus.IFSelect_RetDone)
                    throw new InvalidOperationException($"Could not read IGES file '{path}': {status}.");
                if (iges.TransferRoots() <= 0 || iges.NbShapes() == 0)
                    throw new InvalidOperationException($"IGES file '{path}' contains no transferable shapes.");
                shape = iges.OneShape();
                readerKeepAlive = iges;
            }
            else
            {
                var step = new STEPControl_Reader();
                var status = step.ReadFile(path);
                if (status != IFSelect_ReturnStatus.IFSelect_RetDone)
                    throw new InvalidOperationException($"Could not read STEP file '{path}': {status}.");
                if (step.TransferRoots() <= 0)
                    throw new InvalidOperationException($"STEP file '{path}' contains no transferable roots.");
                shape = step.OneShape();
                readerKeepAlive = step;
            }

            if (shape is null || shape.IsNull())
                throw new InvalidOperationException($"{format} file '{path}' produced a null B-Rep shape.");

            cancellationToken.ThrowIfCancellationRequested();

            var solidMap = new TopTools_IndexedMapOfShape();
            var shellMap = new TopTools_IndexedMapOfShape();
            var faceMap = new TopTools_IndexedMapOfShape();
            var edgeMap = new TopTools_IndexedMapOfShape();
            TopExp.MapShapes(shape, TopAbs_ShapeEnum.TopAbs_SOLID, solidMap);
            TopExp.MapShapes(shape, TopAbs_ShapeEnum.TopAbs_SHELL, shellMap);
            TopExp.MapShapes(shape, TopAbs_ShapeEnum.TopAbs_FACE, faceMap);
            TopExp.MapShapes(shape, TopAbs_ShapeEnum.TopAbs_EDGE, edgeMap);

            int solids = solidMap.Extent();
            int shells = shellMap.Extent();
            int faces = faceMap.Extent();
            int edges = edgeMap.Extent();

            // Count genuine open free edges while respecting periodic seam edges (closed on 1 face).
            var edgeFaces = new TopTools_IndexedDataMapOfShapeListOfShape();
            TopExp.MapShapesAndAncestors(shape, TopAbs_ShapeEnum.TopAbs_EDGE, TopAbs_ShapeEnum.TopAbs_FACE, edgeFaces);
            int freeEdges = 0;
            int totalMappedEdges = edgeFaces.Extent();
            for (int i = 1; i <= totalMappedEdges; i++)
            {
                var edge = TopoDS.Edge(edgeFaces.FindKey(i));
                if (BRep_Tool.Degenerated(edge)) continue;

                var ancestors = edgeFaces.FindFromIndex(i);
                if (ancestors.Extent() == 1)
                {
                    var face = TopoDS.Face(ancestors.First());
                    if (!BRep_Tool.IsClosed(edge, face))
                        freeEdges++;
                }
            }

            var surfaceCounts = new SortedDictionary<string, int>(StringComparer.Ordinal);
            for (int i = 1; i <= faces; i++)
            {
                if ((i & 255) == 0) cancellationToken.ThrowIfCancellationRequested();
                var face = TopoDS.Face(faceMap.FindKey(i));
                var adaptor = new BRepAdaptor_Surface(face);
                string kind = MapSurfaceKind(adaptor.GetType());
                surfaceCounts[kind] = surfaceCounts.TryGetValue(kind, out int prev) ? prev + 1 : 1;
                GC.KeepAlive(adaptor);
            }

            var volProps = new GProp_GProps();
            BRepGProp.VolumeProperties(shape, volProps);
            double volume = SafeFinite(volProps.Mass());

            var areaProps = new GProp_GProps();
            BRepGProp.SurfaceProperties(shape, areaProps);
            double surfaceArea = SafeFinite(areaProps.Mass());

            var analyzer = new BRepCheck_Analyzer(shape);
            bool isValid = analyzer.IsValid();

            var (boundsMin, boundsMax) = ComputeBounds(shape);

            GC.KeepAlive(analyzer);
            GC.KeepAlive(areaProps);
            GC.KeepAlive(volProps);
            GC.KeepAlive(edgeFaces);
            GC.KeepAlive(edgeMap);
            GC.KeepAlive(faceMap);
            GC.KeepAlive(shellMap);
            GC.KeepAlive(solidMap);
            GC.KeepAlive(shape);
            GC.KeepAlive(readerKeepAlive);

            return new StepProbeReport(
                Path: path,
                Format: format,
                Schema: schema,
                Solids: solids,
                Shells: shells,
                Faces: faces,
                Edges: edges,
                FreeEdges: freeEdges,
                IsValid: isValid,
                VolumeMm3: volume,
                SurfaceAreaMm2: surfaceArea,
                BoundsMin: boundsMin,
                BoundsMax: boundsMax,
                SurfaceTypeCounts: surfaceCounts);
        }
    }

    private static string ReadStepHeaderSchema(string path)
    {
        try
        {
            using var fs = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read);
            int toRead = (int)Math.Min(fs.Length, HeaderScanLimitBytes);
            if (toRead <= 0) return "unknown";

            var buffer = new byte[toRead];
            int total = 0;
            while (total < toRead)
            {
                int n = fs.Read(buffer, total, toRead - total);
                if (n <= 0) break;
                total += n;
            }

            string header = Encoding.ASCII.GetString(buffer, 0, total);
            var match = FileSchemaRegex.Match(header);
            if (match.Success)
            {
                string raw = match.Groups[1].Value.Trim();
                if (raw.Length > 0)
                    return Regex.Replace(raw, @"\s+", " ");
            }
        }
        catch (IOException)
        {
            // Fall through to unknown if header snippet cannot be inspected.
        }

        return "unknown";
    }

    private static (double[] Min, double[] Max) ComputeBounds(TopoDS_Shape shape)
    {
        var box = new Bnd_Box();
        try
        {
            BRepBndLib.AddOptimal(shape, ref box, true, false);
        }
        catch
        {
            box = new Bnd_Box();
        }

        if (box.IsVoid())
            BRepBndLib.Add(shape, ref box);

        if (box.IsVoid())
        {
            GC.KeepAlive(box);
            return ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]);
        }

        double xMin = SafeFinite(box.GetXMin());
        double yMin = SafeFinite(box.GetYMin());
        double zMin = SafeFinite(box.GetZMin());
        double xMax = SafeFinite(box.GetXMax());
        double yMax = SafeFinite(box.GetYMax());
        double zMax = SafeFinite(box.GetZMax());
        GC.KeepAlive(box);

        return ([xMin, yMin, zMin], [xMax, yMax, zMax]);
    }

    private static string MapSurfaceKind(GeomAbs_SurfaceType surfaceType) => surfaceType switch
    {
        GeomAbs_SurfaceType.GeomAbs_Plane => "plane",
        GeomAbs_SurfaceType.GeomAbs_Cylinder => "cylinder",
        GeomAbs_SurfaceType.GeomAbs_Cone => "cone",
        GeomAbs_SurfaceType.GeomAbs_Sphere => "sphere",
        GeomAbs_SurfaceType.GeomAbs_Torus => "torus",
        GeomAbs_SurfaceType.GeomAbs_BSplineSurface => "bspline",
        GeomAbs_SurfaceType.GeomAbs_BezierSurface => "bezier",
        GeomAbs_SurfaceType.GeomAbs_SurfaceOfRevolution => "revolution",
        GeomAbs_SurfaceType.GeomAbs_SurfaceOfExtrusion => "extrusion",
        GeomAbs_SurfaceType.GeomAbs_OffsetSurface => "offset",
        _ => "other"
    };

    private static double SafeFinite(double value) =>
        double.IsFinite(value) ? (value == 0.0 ? 0.0 : value) : 0.0;
}
