using System.Windows;
using System.Windows.Media;
using System.Windows.Media.Media3D;
using Meshsmith.App.Services;
using Meshsmith.Core.Brep;
using Meshsmith.Core.Import;
using Meshsmith.Core.Report;
using OCC.Core.BRep;
using OCC.Core.BRepAdaptor;
using OCC.Core.GeomAbs;
using OCC.Core.STEPControl;
using OCC.Core.TopAbs;
using OCC.Core.TopExp;
using OCC.Core.TopLoc;
using OCC.Core.TopoDS;

namespace Meshsmith.App;

/// <summary>Worker-tessellated CAD surface group plus its topological boundary edges, optional
/// NURBS U/V isoparametric curve segments, and optional Class-A inspection surfaces (mean-curvature
/// heatmap, signed ±mm deviation heatmap, and zebra reflection stripes).</summary>
public sealed record StepPreviewScene(
    Model3DGroup Surface,
    Point3DCollection Edges,
    Point3DCollection? IsoEdges = null,
    Model3DGroup? CurvatureSurface = null,
    Model3DGroup? DeviationSurface = null,
    Model3DGroup? ZebraSurface = null,
    double DeviationScaleMm = 0,
    PreviewDeviationSummary? DeviationSummary = null);

/// <summary>Builds the WPF 3D scene. Every group is frozen so it can cross threads.</summary>
public static class MeshPreview
{
    // These colours are mirrored by Tokens.xaml Kind* brushes — keep them in sync.
    private static readonly Color Steel = Color.FromRgb(0x7E, 0x8A, 0x99);
    private static readonly Color Plane = Color.FromRgb(0x93, 0xA3, 0xB5);
    private static readonly Color Cylinder = Color.FromRgb(0xE3, 0xA4, 0x55);
    private static readonly Color Cone = Color.FromRgb(0x7F, 0xC0, 0x8D);
    private static readonly Color Torus = Color.FromRgb(0xB7, 0x8B, 0xFA);
    private static readonly Color Sphere = Color.FromRgb(0x4C, 0xC9, 0xB0);
    private static readonly Color Nurbs = Color.FromRgb(0x5B, 0xC0, 0xEB);
    private static readonly Color Faceted = Color.FromRgb(0xE2, 0x70, 0x5E);

    private static readonly Material CurvatureFrontMaterial = BuildCurvatureMaterial(darkenFactor: 1.0, specularPower: 22);
    private static readonly Material CurvatureBackMaterial = BuildCurvatureMaterial(darkenFactor: 0.65, specularPower: 12);
    private static readonly Material DeviationFrontMaterial = BuildDeviationMaterial(darkenFactor: 1.0, specularPower: 22);
    private static readonly Material DeviationBackMaterial = BuildDeviationMaterial(darkenFactor: 0.65, specularPower: 12);
    private static readonly Material ZebraFrontMaterial = BuildZebraMaterial(darkenFactor: 1.0, emissiveFactor: 0.35, specularPower: 28);
    private static readonly Material ZebraBackMaterial = BuildZebraMaterial(darkenFactor: 0.65, emissiveFactor: 0.20, specularPower: 12);
    private static readonly Vector3D ZebraReflectionAxis = NormalizeVector(0.35, -0.45, 0.82);

    /// <summary>Builds the source mesh preview directly from cached probe data without touching
    /// disk a second time or welding the mesh.</summary>
    public static Model3DGroup FromSourcePreview(SourcePreviewMesh preview)
    {
        var geometry = BuildGeometry(preview.Positions, preview.Indices);
        var front = MaterialFor(Steel, 18);
        var back = MaterialFor(Darken(Steel, 0.65), 10);

        var model = new GeometryModel3D(geometry, front) { BackMaterial = back };
        model.Freeze();

        var group = new Model3DGroup();
        group.Children.Add(model);
        group.Freeze();
        return group;
    }

    /// <summary>The source mesh as a preview. Reads <b>any</b> format the registry opens - STL, OBJ,
    /// PLY, glTF, GLB or FBX - using the single-pass LOD probe cap so dense scans never stall WPF.</summary>
    public static Model3DGroup FromStl(string path)
    {
        var probe = new MeshProbe().Probe(path);
        if (probe.Preview is { } preview)
            return FromSourcePreview(preview);

        var empty = new Model3DGroup();
        empty.Freeze();
        return empty;
    }

    /// <summary>Loads the worker-tessellated <c>part-preview.bin</c> in pure managed code (zero
    /// OCCT calls in the WPF UI process) and builds the shaded B-Rep surfaces, CAD boundary edges,
    /// NURBS U/V iso-curves, mean-curvature heatmap, signed ±mm deviation heatmap, and zebra
    /// reflection stripes.</summary>
    public static StepPreviewScene FromPreviewFile(string previewPath) =>
        FromPreviewData(PreviewMeshCodec.Read(previewPath));

    /// <summary>Builds all frozen WPF 3D inspection scenes directly from decoded
    /// <see cref="PreviewMeshData"/> without touching disk.</summary>
    public static StepPreviewScene FromPreviewData(PreviewMeshData data)
    {
        var group = new Model3DGroup();

        foreach (var bucket in data.Buckets)
        {
            if (bucket.Indices.Length == 0 || bucket.Positions.Length == 0) continue;

            var colour = ColourFor(bucket.Kind);
            var geometry = BuildGeometry(bucket.Positions, bucket.Indices, bucket.Normals);
            var model = new GeometryModel3D(geometry, MaterialFor(colour, 26))
            {
                BackMaterial = MaterialFor(Darken(colour, 0.65), 12)
            };
            model.Freeze();
            group.Children.Add(model);
        }
        group.Freeze();

        var edges = BuildLinePoints(data.EdgeSegments);
        var isoEdges = BuildLinePoints(data.IsoSegments);
        var curvatureSurface = BuildCurvatureSurface(data);
        var deviationSurface = BuildDeviationSurface(data, out double deviationScaleMm);
        var zebraSurface = BuildZebraSurface(data);

        return new StepPreviewScene(
            group,
            edges,
            isoEdges,
            curvatureSurface,
            deviationSurface,
            zebraSurface,
            deviationScaleMm,
            data.DeviationSummary);
    }

    /// <summary>Fallback path when no <c>part-preview.bin</c> exists: tessellates the exported
    /// STEP directly with adaptive deflection, location transforms, and reversed-face winding.</summary>
    public static Model3DGroup FromStep(string path)
    {
        var reader = new STEPControl_Reader();
        reader.ReadFile(path);
        reader.TransferRoots();
        var shape = reader.OneShape();

        double diag = EstimateDiagonal(shape);
        double deflection = Math.Clamp(diag > 1e-6 ? diag * 0.001 : 0.2, 0.02, 1.5);
        OcctCompat.MeshShape(shape, deflection, isRelative: false, angularDeflection: 0.35);
        var group = new Model3DGroup();

        var explorer = new TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_FACE);
        while (explorer.More())
        {
            var face = TopoDS.Face(explorer.Current());
            var loc = new TopLoc_Location();
            var triangulation = BRep_Tool.Triangulation(face, loc);
            if (triangulation != null && triangulation.NbNodes() > 0 && triangulation.NbTriangles() > 0)
            {
                var trsf = loc.Transformation();
                bool reversed = face.Orientation() == TopAbs_Orientation.TopAbs_REVERSED;
                int nbNodes = triangulation.NbNodes();
                var positions = new float[nbNodes * 3];
                for (int i = 1; i <= nbNodes; i++)
                {
                    var point = triangulation.Node(i).Transformed(trsf);
                    int o = (i - 1) * 3;
                    positions[o] = (float)point.X();
                    positions[o + 1] = (float)point.Y();
                    positions[o + 2] = (float)point.Z();
                }
                int nbTriangles = triangulation.NbTriangles();
                var indices = new int[nbTriangles * 3];
                for (int i = 1; i <= nbTriangles; i++)
                {
                    var triangle = triangulation.Triangle(i);
                    int i1 = 0, i2 = 0, i3 = 0;
                    triangle.Get(ref i1, ref i2, ref i3);
                    int o = (i - 1) * 3;
                    if (reversed)
                    {
                        indices[o] = i1 - 1;
                        indices[o + 1] = i3 - 1;
                        indices[o + 2] = i2 - 1;
                    }
                    else
                    {
                        indices[o] = i1 - 1;
                        indices[o + 1] = i2 - 1;
                        indices[o + 2] = i3 - 1;
                    }
                }
                var geometry = BuildGeometry(positions, indices);

                var kind = new BRepAdaptor_Surface(face).GetType();
                var colour = kind switch
                {
                    GeomAbs_SurfaceType.GeomAbs_Plane => Plane,
                    GeomAbs_SurfaceType.GeomAbs_Cylinder => Cylinder,
                    GeomAbs_SurfaceType.GeomAbs_Cone => Cone,
                    GeomAbs_SurfaceType.GeomAbs_Torus => Torus,
                    GeomAbs_SurfaceType.GeomAbs_Sphere => Sphere,
                    GeomAbs_SurfaceType.GeomAbs_BSplineSurface => Nurbs,
                    GeomAbs_SurfaceType.GeomAbs_BezierSurface => Nurbs,
                    _ => Faceted
                };
                var model = new GeometryModel3D(geometry, MaterialFor(colour, 26))
                {
                    BackMaterial = MaterialFor(Darken(colour, 0.65), 12)
                };
                model.Freeze();
                group.Children.Add(model);
            }
            explorer.Next();
        }

        GC.KeepAlive(shape);
        group.Freeze();
        return group;
    }

    private static double EstimateDiagonal(TopoDS_Shape shape)
    {
        double minX = double.MaxValue, minY = double.MaxValue, minZ = double.MaxValue;
        double maxX = double.MinValue, maxY = double.MinValue, maxZ = double.MinValue;
        bool any = false;

        var vex = new TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_VERTEX);
        while (vex.More())
        {
            var p = BRep_Tool.Pnt(TopoDS.Vertex(vex.Current()));
            double x = p.X(), y = p.Y(), z = p.Z();
            if (x < minX) minX = x; if (x > maxX) maxX = x;
            if (y < minY) minY = y; if (y > maxY) maxY = y;
            if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
            any = true;
            vex.Next();
        }

        if (!any) return 200.0;
        double dx = maxX - minX, dy = maxY - minY, dz = maxZ - minZ;
        return Math.Sqrt(dx * dx + dy * dy + dz * dz);
    }

    private static Point3DCollection BuildLinePoints(float[]? segments)
    {
        if (segments is not { Length: > 0 })
        {
            var empty = new Point3DCollection();
            empty.Freeze();
            return empty;
        }

        var points = new Point3DCollection(segments.Length / 3);
        for (int i = 0; i + 2 < segments.Length; i += 3)
            points.Add(new Point3D(segments[i], segments[i + 1], segments[i + 2]));
        points.Freeze();
        return points;
    }

    private static Model3DGroup? BuildCurvatureSurface(PreviewMeshData data)
    {
        var absCurvatures = new List<double>();
        bool hasAnyCurvature = false;

        foreach (var bucket in data.Buckets)
        {
            if (bucket.Indices.Length == 0 || bucket.Positions.Length == 0) continue;
            if (bucket.MeanCurvature is { Length: > 0 } mc && mc.Length == bucket.Positions.Length / 3)
            {
                hasAnyCurvature = true;
                for (int i = 0; i < mc.Length; i++)
                {
                    float h = mc[i];
                    if (float.IsFinite(h))
                        absCurvatures.Add(Math.Abs(h));
                }
            }
        }

        if (!hasAnyCurvature) return null;

        double scale = 1e-4;
        if (absCurvatures.Count > 0)
        {
            absCurvatures.Sort();
            int p95Idx = Math.Clamp((int)Math.Floor(0.95 * (absCurvatures.Count - 1)), 0, absCurvatures.Count - 1);
            scale = Math.Max(absCurvatures[p95Idx], 1e-4);
        }

        var curvatureGroup = new Model3DGroup();
        foreach (var bucket in data.Buckets)
        {
            if (bucket.Indices.Length == 0 || bucket.Positions.Length == 0) continue;

            int vertexCount = bucket.Positions.Length / 3;
            var mc = bucket.MeanCurvature;
            var texCoords = new PointCollection(vertexCount);
            for (int v = 0; v < vertexCount; v++)
            {
                float h = mc is not null && v < mc.Length && float.IsFinite(mc[v]) ? mc[v] : 0f;
                double t = Math.Clamp(0.5 + 0.5 * (h / scale), 0.02, 0.98);
                texCoords.Add(new Point(t, 0.5));
            }
            texCoords.Freeze();

            var geometry = BuildGeometry(bucket.Positions, bucket.Indices, bucket.Normals, texCoords);
            var model = new GeometryModel3D(geometry, CurvatureFrontMaterial)
            {
                BackMaterial = CurvatureBackMaterial
            };
            model.Freeze();
            curvatureGroup.Children.Add(model);
        }

        curvatureGroup.Freeze();
        return curvatureGroup;
    }

    private static Material BuildCurvatureMaterial(double darkenFactor, double specularPower)
    {
        Color Scale(byte r, byte g, byte b) =>
            darkenFactor >= 0.999 ? Color.FromRgb(r, g, b) : Darken(Color.FromRgb(r, g, b), darkenFactor);

        var gradient = new LinearGradientBrush
        {
            StartPoint = new Point(0, 0.5),
            EndPoint = new Point(1, 0.5),
            SpreadMethod = GradientSpreadMethod.Pad
        };
        gradient.GradientStops.Add(new GradientStop(Scale(0x25, 0x63, 0xEB), 0.00)); // deep concave
        gradient.GradientStops.Add(new GradientStop(Scale(0x06, 0xB6, 0xD4), 0.25)); // mild concave
        gradient.GradientStops.Add(new GradientStop(Scale(0x10, 0xB9, 0x81), 0.50)); // zero / flat
        gradient.GradientStops.Add(new GradientStop(Scale(0xF5, 0x9E, 0x0B), 0.75)); // mild convex
        gradient.GradientStops.Add(new GradientStop(Scale(0xEF, 0x44, 0x44), 1.00)); // high convex
        gradient.Freeze();

        var specularBrush = new SolidColorBrush(Scale(0x64, 0x70, 0x7E));
        specularBrush.Freeze();

        var material = new MaterialGroup();
        material.Children.Add(new DiffuseMaterial(gradient));
        material.Children.Add(new SpecularMaterial(specularBrush, specularPower));
        material.Freeze();
        return material;
    }

    private static Model3DGroup? BuildDeviationSurface(PreviewMeshData data, out double scaleMm)
    {
        var absDeviations = new List<double>();
        bool hasAnyDeviation = false;

        foreach (var bucket in data.Buckets)
        {
            if (bucket.Indices.Length == 0 || bucket.Positions.Length == 0) continue;
            if (bucket.SignedDeviation is { Length: > 0 } sd && sd.Length == bucket.Positions.Length / 3)
            {
                hasAnyDeviation = true;
                for (int i = 0; i < sd.Length; i++)
                {
                    float d = sd[i];
                    if (float.IsFinite(d))
                        absDeviations.Add(Math.Abs(d));
                }
            }
        }

        if (!hasAnyDeviation)
        {
            scaleMm = 0;
            return null;
        }

        double vertexP95 = 0.0;
        if (absDeviations.Count > 0)
        {
            absDeviations.Sort();
            int p95Idx = Math.Clamp((int)Math.Floor(0.95 * (absDeviations.Count - 1)), 0, absDeviations.Count - 1);
            vertexP95 = absDeviations[p95Idx];
        }

        if (data.DeviationSummary is { } summary)
        {
            double tolPart = float.IsFinite(summary.ToleranceMm) && summary.ToleranceMm > 0
                ? summary.ToleranceMm * 2.0
                : 0.0;
            double p95Part = float.IsFinite(summary.P95Mm) && summary.P95Mm > 0
                ? summary.P95Mm
                : vertexP95;
            scaleMm = Math.Max(Math.Max(tolPart, p95Part), 1e-4);
        }
        else
        {
            scaleMm = Math.Max(vertexP95, 1e-4);
        }

        var deviationGroup = new Model3DGroup();
        foreach (var bucket in data.Buckets)
        {
            if (bucket.Indices.Length == 0 || bucket.Positions.Length == 0) continue;

            int vertexCount = bucket.Positions.Length / 3;
            var sd = bucket.SignedDeviation;
            var texCoords = new PointCollection(vertexCount);
            for (int v = 0; v < vertexCount; v++)
            {
                float d = sd is not null && v < sd.Length && float.IsFinite(sd[v]) ? sd[v] : 0f;
                double t = Math.Clamp(0.5 + 0.5 * (d / scaleMm), 0.02, 0.98);
                texCoords.Add(new Point(t, 0.5));
            }
            texCoords.Freeze();

            var geometry = BuildGeometry(bucket.Positions, bucket.Indices, bucket.Normals, texCoords);
            var model = new GeometryModel3D(geometry, DeviationFrontMaterial)
            {
                BackMaterial = DeviationBackMaterial
            };
            model.Freeze();
            deviationGroup.Children.Add(model);
        }

        deviationGroup.Freeze();
        return deviationGroup;
    }

    private static Material BuildDeviationMaterial(double darkenFactor, double specularPower)
    {
        Color Scale(byte r, byte g, byte b) =>
            darkenFactor >= 0.999 ? Color.FromRgb(r, g, b) : Darken(Color.FromRgb(r, g, b), darkenFactor);

        var gradient = new LinearGradientBrush
        {
            StartPoint = new Point(0, 0.5),
            EndPoint = new Point(1, 0.5),
            SpreadMethod = GradientSpreadMethod.Pad
        };
        gradient.GradientStops.Add(new GradientStop(Scale(0x25, 0x63, 0xEB), 0.00)); // deep negative
        gradient.GradientStops.Add(new GradientStop(Scale(0x06, 0xB6, 0xD4), 0.25)); // mild negative
        gradient.GradientStops.Add(new GradientStop(Scale(0x10, 0xB9, 0x81), 0.50)); // zero / within tolerance
        gradient.GradientStops.Add(new GradientStop(Scale(0xF5, 0x9E, 0x0B), 0.75)); // mild positive
        gradient.GradientStops.Add(new GradientStop(Scale(0xEF, 0x44, 0x44), 1.00)); // high positive
        gradient.Freeze();

        var specularBrush = new SolidColorBrush(Scale(0x64, 0x70, 0x7E));
        specularBrush.Freeze();

        var material = new MaterialGroup();
        material.Children.Add(new DiffuseMaterial(gradient));
        material.Children.Add(new SpecularMaterial(specularBrush, specularPower));
        material.Freeze();
        return material;
    }

    private static Model3DGroup? BuildZebraSurface(PreviewMeshData data)
    {
        bool hasAnyGeometry = false;
        foreach (var bucket in data.Buckets)
        {
            if (bucket.Indices.Length > 0 && bucket.Positions.Length > 0)
            {
                hasAnyGeometry = true;
                break;
            }
        }

        if (!hasAnyGeometry) return null;

        var zebraGroup = new Model3DGroup();
        var axis = ZebraReflectionAxis;

        foreach (var bucket in data.Buckets)
        {
            if (bucket.Indices.Length == 0 || bucket.Positions.Length == 0) continue;

            var nrms = ResolveVertexNormals(bucket.Positions, bucket.Indices, bucket.Normals);
            int vertexCount = nrms.Count;
            var texCoords = new PointCollection(vertexCount);
            for (int v = 0; v < vertexCount; v++)
            {
                var n = nrms[v];
                double dot = Math.Clamp(n.X * axis.X + n.Y * axis.Y + n.Z * axis.Z, -1.0, 1.0);
                double u = Math.Clamp(Math.Acos(dot) / Math.PI, 0.005, 0.995);
                texCoords.Add(new Point(u, 0.5));
            }
            texCoords.Freeze();

            var geometry = BuildGeometryWithNormals(bucket.Positions, bucket.Indices, nrms, texCoords);
            var model = new GeometryModel3D(geometry, ZebraFrontMaterial)
            {
                BackMaterial = ZebraBackMaterial
            };
            model.Freeze();
            zebraGroup.Children.Add(model);
        }

        zebraGroup.Freeze();
        return zebraGroup;
    }

    private static Material BuildZebraMaterial(double darkenFactor, double emissiveFactor, double specularPower)
    {
        static LinearGradientBrush CreateZebraGradient(double factor)
        {
            Color Scale(byte r, byte g, byte b) =>
                factor >= 0.999 ? Color.FromRgb(r, g, b) : Darken(Color.FromRgb(r, g, b), factor);

            var dark = Scale(0x10, 0x15, 0x1C);
            var light = Scale(0xF4, 0xF7, 0xFB);

            var gradient = new LinearGradientBrush
            {
                StartPoint = new Point(0, 0.5),
                EndPoint = new Point(1, 0.5),
                SpreadMethod = GradientSpreadMethod.Pad
            };

            const int bandCount = 12;
            const double feather = 0.004;
            for (int i = 0; i < bandCount; i++)
            {
                double start = i / (double)bandCount;
                double end = (i + 1) / (double)bandCount;
                double p0 = i == 0 ? 0.0 : start + feather;
                double p1 = i == bandCount - 1 ? 1.0 : end - feather;
                var colour = (i & 1) == 0 ? dark : light;
                gradient.GradientStops.Add(new GradientStop(colour, p0));
                gradient.GradientStops.Add(new GradientStop(colour, p1));
            }
            gradient.Freeze();
            return gradient;
        }

        var diffuseGradient = CreateZebraGradient(darkenFactor);
        var emissiveGradient = CreateZebraGradient(darkenFactor * emissiveFactor);
        var specularBrush = new SolidColorBrush(Darken(Color.FromRgb(0x90, 0x9C, 0xAA), darkenFactor));
        specularBrush.Freeze();

        var material = new MaterialGroup();
        material.Children.Add(new DiffuseMaterial(diffuseGradient));
        material.Children.Add(new EmissiveMaterial(emissiveGradient));
        material.Children.Add(new SpecularMaterial(specularBrush, specularPower));
        material.Freeze();
        return material;
    }

    private static Vector3D NormalizeVector(double x, double y, double z)
    {
        double len = Math.Sqrt(x * x + y * y + z * z);
        return len > 1e-12 ? new Vector3D(x / len, y / len, z / len) : new Vector3D(0, 0, 1);
    }

    private static MeshGeometry3D BuildGeometry(
        float[] positions,
        int[] indices,
        float[]? normals = null,
        PointCollection? textureCoordinates = null)
    {
        var nrms = ResolveVertexNormals(positions, indices, normals);
        return BuildGeometryWithNormals(positions, indices, nrms, textureCoordinates);
    }

    private static MeshGeometry3D BuildGeometryWithNormals(
        float[] positions,
        int[] indices,
        Vector3DCollection normals,
        PointCollection? textureCoordinates = null)
    {
        var geometry = new MeshGeometry3D();
        int vertexCount = positions.Length / 3;
        var pts = new Point3DCollection(vertexCount);
        for (int i = 0; i + 2 < positions.Length; i += 3)
            pts.Add(new Point3D(positions[i], positions[i + 1], positions[i + 2]));

        var idx = new Int32Collection(indices.Length);
        for (int i = 0; i < indices.Length; i++)
            idx.Add(indices[i]);

        geometry.Positions = pts;
        geometry.TriangleIndices = idx;
        geometry.Normals = normals;
        if (textureCoordinates is not null)
            geometry.TextureCoordinates = textureCoordinates;
        geometry.Freeze();
        return geometry;
    }

    private static Vector3DCollection ResolveVertexNormals(float[] positions, int[] indices, float[]? normals)
    {
        int vertexCount = positions.Length / 3;
        if (normals is not null && normals.Length == positions.Length)
        {
            var nrms = new Vector3DCollection(vertexCount);
            for (int i = 0; i + 2 < normals.Length; i += 3)
            {
                double nx = normals[i], ny = normals[i + 1], nz = normals[i + 2];
                double len = Math.Sqrt(nx * nx + ny * ny + nz * nz);
                if (double.IsFinite(len) && len > 1e-9)
                    nrms.Add(new Vector3D(nx / len, ny / len, nz / len));
                else
                    nrms.Add(new Vector3D(0, 0, 1));
            }
            return nrms;
        }

        return ComputeSmoothVertexNormals(positions, indices);
    }

    private static Vector3DCollection ComputeSmoothVertexNormals(float[] positions, int[] indices)
    {
        int vertexCount = positions.Length / 3;
        var accum = new double[vertexCount * 3];

        for (int t = 0; t + 2 < indices.Length; t += 3)
        {
            int a = indices[t];
            int b = indices[t + 1];
            int c = indices[t + 2];
            if ((uint)a >= (uint)vertexCount || (uint)b >= (uint)vertexCount || (uint)c >= (uint)vertexCount)
                continue;

            int pa = a * 3, pb = b * 3, pc = c * 3;
            double abx = positions[pb] - positions[pa];
            double aby = positions[pb + 1] - positions[pa + 1];
            double abz = positions[pb + 2] - positions[pa + 2];
            double acx = positions[pc] - positions[pa];
            double acy = positions[pc + 1] - positions[pa + 1];
            double acz = positions[pc + 2] - positions[pa + 2];

            double nx = aby * acz - abz * acy;
            double ny = abz * acx - abx * acz;
            double nz = abx * acy - aby * acx;

            accum[pa] += nx; accum[pa + 1] += ny; accum[pa + 2] += nz;
            accum[pb] += nx; accum[pb + 1] += ny; accum[pb + 2] += nz;
            accum[pc] += nx; accum[pc + 1] += ny; accum[pc + 2] += nz;
        }

        var result = new Vector3DCollection(vertexCount);
        for (int v = 0; v < vertexCount; v++)
        {
            int o = v * 3;
            double nx = accum[o], ny = accum[o + 1], nz = accum[o + 2];
            double len = Math.Sqrt(nx * nx + ny * ny + nz * nz);
            if (double.IsFinite(len) && len > 1e-12)
                result.Add(new Vector3D(nx / len, ny / len, nz / len));
            else
                result.Add(new Vector3D(0, 0, 1));
        }
        return result;
    }

    private static Color ColourFor(PreviewSurfaceKind kind) => kind switch
    {
        PreviewSurfaceKind.Plane => Plane,
        PreviewSurfaceKind.Cylinder => Cylinder,
        PreviewSurfaceKind.Cone => Cone,
        PreviewSurfaceKind.Torus => Torus,
        PreviewSurfaceKind.Sphere => Sphere,
        PreviewSurfaceKind.Nurbs => Nurbs,
        _ => Faceted
    };

    private static Color Darken(Color c, double factor) =>
        Color.FromRgb(
            (byte)Math.Clamp(c.R * factor, 0, 255),
            (byte)Math.Clamp(c.G * factor, 0, 255),
            (byte)Math.Clamp(c.B * factor, 0, 255));

    private static Material MaterialFor(Color colour, double specularPower)
    {
        var diffuseBrush = new SolidColorBrush(colour);
        diffuseBrush.Freeze();
        var specularBrush = new SolidColorBrush(Color.FromRgb(0xB8, 0xC8, 0xDA));
        specularBrush.Freeze();

        var material = new MaterialGroup();
        material.Children.Add(new DiffuseMaterial(diffuseBrush));
        material.Children.Add(new SpecularMaterial(specularBrush, specularPower));
        material.Freeze();
        return material;
    }
}
