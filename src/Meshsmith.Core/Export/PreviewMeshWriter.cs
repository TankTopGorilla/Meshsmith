using Meshsmith.Core.Report;
using Occt;

namespace Meshsmith.Core.Export;

/// <summary>
/// Tessellates an in-memory OCCT <see cref="TopoDS_Shape"/> inside the conversion worker and writes
/// a compact <c>part-preview.bin</c> file so the WPF UI renders the converted CAD solid and its
/// boundary edges without ever loading OCCT in the UI process.
/// </summary>
public static class PreviewMeshWriter
{
    private const int MaxEdgeSegments = 200_000;

    /// <summary>Computes adaptive linear deflection from the model's bounding diagonal so tiny
    /// parts stay crisp and 1.5 m automotive scans do not explode triangle counts.</summary>
    public static double AdaptiveDeflection(double diagonalMm) =>
        Math.Clamp(diagonalMm > 1e-6 ? diagonalMm * 0.001 : 0.2, 0.02, 1.5);

    public static PreviewMeshData BuildFromShape(TopoDS_Shape shape, double diagonalMm)
    {
        ArgumentNullException.ThrowIfNull(shape);

        double deflection = AdaptiveDeflection(diagonalMm);
        _ = new BRepMesh_IncrementalMesh(shape, deflection, false, 0.35);

        const int kindCount = 7;
        var posByKind = new List<float>[kindCount];
        var idxByKind = new List<int>[kindCount];
        for (int k = 0; k < kindCount; k++)
        {
            posByKind[k] = new List<float>();
            idxByKind[k] = new List<int>();
        }

        var faceExplorer = new TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_FACE);
        while (faceExplorer.More)
        {
            var face = (TopoDS_Face)faceExplorer.Current;
            var tri = BRep_Tool.Triangulation(face, out var loc);
            if (tri is not null && tri.NbNodes > 0 && tri.NbTriangles > 0)
            {
                var kind = ClassifySurface(face);
                var positions = posByKind[(int)kind];
                var indices = idxByKind[(int)kind];

                int baseVertex = positions.Count / 3;
                var trsf = loc.Transformation;
                int nbNodes = tri.NbNodes;
                for (int i = 1; i <= nbNodes; i++)
                {
                    var p = tri.Node(i).Transformed(trsf);
                    positions.Add((float)p.X);
                    positions.Add((float)p.Y);
                    positions.Add((float)p.Z);
                }

                bool reversed = face.Orientation == TopAbs_Orientation.TopAbs_REVERSED;
                int nbTriangles = tri.NbTriangles;
                for (int i = 1; i <= nbTriangles; i++)
                {
                    var t = tri.Triangle(i);
                    t.Get(out int i1, out int i2, out int i3);
                    if (reversed)
                    {
                        indices.Add(baseVertex + i1 - 1);
                        indices.Add(baseVertex + i3 - 1);
                        indices.Add(baseVertex + i2 - 1);
                    }
                    else
                    {
                        indices.Add(baseVertex + i1 - 1);
                        indices.Add(baseVertex + i2 - 1);
                        indices.Add(baseVertex + i3 - 1);
                    }
                }
            }
            faceExplorer.Next();
        }

        var buckets = new List<PreviewSurfaceBucket>(kindCount);
        for (int k = 0; k < kindCount; k++)
        {
            if (idxByKind[k].Count > 0)
                buckets.Add(new PreviewSurfaceBucket(
                    (PreviewSurfaceKind)k,
                    posByKind[k].ToArray(),
                    idxByKind[k].ToArray()));
        }

        var edgeSegments = ExtractEdgeSegments(shape);
        GC.KeepAlive(shape);

        return new PreviewMeshData(buckets, edgeSegments);
    }

    public static void WriteFromShape(TopoDS_Shape shape, string path, double diagonalMm)
    {
        var data = BuildFromShape(shape, diagonalMm);
        PreviewMeshCodec.Write(path, data);
    }

    private static PreviewSurfaceKind ClassifySurface(TopoDS_Face face)
    {
        try
        {
            return new BRepAdaptor_Surface(face).Type switch
            {
                GeomAbs_SurfaceType.GeomAbs_Plane => PreviewSurfaceKind.Plane,
                GeomAbs_SurfaceType.GeomAbs_Cylinder => PreviewSurfaceKind.Cylinder,
                GeomAbs_SurfaceType.GeomAbs_Cone => PreviewSurfaceKind.Cone,
                GeomAbs_SurfaceType.GeomAbs_Torus => PreviewSurfaceKind.Torus,
                GeomAbs_SurfaceType.GeomAbs_Sphere => PreviewSurfaceKind.Sphere,
                GeomAbs_SurfaceType.GeomAbs_BSplineSurface => PreviewSurfaceKind.Nurbs,
                GeomAbs_SurfaceType.GeomAbs_BezierSurface => PreviewSurfaceKind.Nurbs,
                _ => PreviewSurfaceKind.Faceted
            };
        }
        catch
        {
            return PreviewSurfaceKind.Faceted;
        }
    }

    private static float[] ExtractEdgeSegments(TopoDS_Shape shape)
    {
        TopExp.MapShapes(shape, TopAbs_ShapeEnum.TopAbs_EDGE, out var edgeMap);
        int totalEdges = edgeMap.Extent;
        if (totalEdges == 0) return Array.Empty<float>();

        int defaultCurveSteps = totalEdges > 8_000 ? 4 : totalEdges > 2_000 ? 8 : 14;
        var segments = new List<float>(Math.Min(totalEdges * 12, 120_000));

        for (int i = 1; i <= totalEdges; i++)
        {
            if (segments.Count / 6 >= MaxEdgeSegments) break;

            var edge = (TopoDS_Edge)edgeMap.FindKey(i);
            if (BRep_Tool.Degenerated(edge)) continue;

            try
            {
                var curve = new BRepAdaptor_Curve(edge);
                double t0 = curve.FirstParameter;
                double t1 = curve.LastParameter;
                if (!double.IsFinite(t0) || !double.IsFinite(t1) || Math.Abs(t1 - t0) < 1e-12)
                    continue;

                int steps = curve.Type switch
                {
                    GeomAbs_CurveType.GeomAbs_Line => 1,
                    GeomAbs_CurveType.GeomAbs_Circle or GeomAbs_CurveType.GeomAbs_Ellipse =>
                        Math.Clamp((int)Math.Ceiling(Math.Abs(t1 - t0) / 0.2), 6, Math.Max(6, defaultCurveSteps * 2)),
                    _ => defaultCurveSteps
                };

                var prev = curve.Value(t0);
                for (int s = 1; s <= steps; s++)
                {
                    double u = t0 + (t1 - t0) * s / steps;
                    var cur = curve.Value(u);
                    segments.Add((float)prev.X);
                    segments.Add((float)prev.Y);
                    segments.Add((float)prev.Z);
                    segments.Add((float)cur.X);
                    segments.Add((float)cur.Y);
                    segments.Add((float)cur.Z);
                    prev = cur;
                }
            }
            catch
            {
                // Skip topological edges without a valid 3D curve representation.
            }
        }

        return segments.ToArray();
    }
}
