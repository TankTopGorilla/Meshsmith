using System.Windows.Media;
using System.Windows.Media.Media3D;
using Meshsmith.App.Services;
using Meshsmith.Core.Import;
using Meshsmith.Core.Report;
using Occt;

namespace Meshsmith.App;

/// <summary>Worker-tessellated CAD surface group plus its topological boundary edge segments.</summary>
public sealed record StepPreviewScene(Model3DGroup Surface, Point3DCollection Edges);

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
    /// OCCT calls in the WPF UI process) and builds both the shaded B-Rep surfaces and CAD edges.</summary>
    public static StepPreviewScene FromPreviewFile(string previewPath)
    {
        var data = PreviewMeshCodec.Read(previewPath);
        var group = new Model3DGroup();

        foreach (var bucket in data.Buckets)
        {
            if (bucket.Indices.Length == 0 || bucket.Positions.Length == 0) continue;

            var colour = ColourFor(bucket.Kind);
            var geometry = BuildGeometry(bucket.Positions, bucket.Indices);
            var model = new GeometryModel3D(geometry, MaterialFor(colour, 26))
            {
                BackMaterial = MaterialFor(Darken(colour, 0.65), 12)
            };
            model.Freeze();
            group.Children.Add(model);
        }
        group.Freeze();

        var edges = new Point3DCollection(data.EdgeSegments.Length / 3);
        var seg = data.EdgeSegments;
        for (int i = 0; i + 2 < seg.Length; i += 3)
            edges.Add(new Point3D(seg[i], seg[i + 1], seg[i + 2]));
        edges.Freeze();

        return new StepPreviewScene(group, edges);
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
        _ = new BRepMesh_IncrementalMesh(shape, deflection, false, 0.35);
        var group = new Model3DGroup();

        var explorer = new TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_FACE);
        while (explorer.More)
        {
            var face = (TopoDS_Face)explorer.Current;
            var triangulation = BRep_Tool.Triangulation(face, out var loc);
            if (triangulation != null && triangulation.NbNodes > 0 && triangulation.NbTriangles > 0)
            {
                var trsf = loc.Transformation;
                bool reversed = face.Orientation == TopAbs_Orientation.TopAbs_REVERSED;
                var geometry = new MeshGeometry3D();
                for (int i = 1; i <= triangulation.NbNodes; i++)
                {
                    var point = triangulation.Node(i).Transformed(trsf);
                    geometry.Positions.Add(new Point3D(point.X, point.Y, point.Z));
                }
                for (int i = 1; i <= triangulation.NbTriangles; i++)
                {
                    var triangle = triangulation.Triangle(i);
                    triangle.Get(out int i1, out int i2, out int i3);
                    if (reversed)
                    {
                        geometry.TriangleIndices.Add(i1 - 1);
                        geometry.TriangleIndices.Add(i3 - 1);
                        geometry.TriangleIndices.Add(i2 - 1);
                    }
                    else
                    {
                        geometry.TriangleIndices.Add(i1 - 1);
                        geometry.TriangleIndices.Add(i2 - 1);
                        geometry.TriangleIndices.Add(i3 - 1);
                    }
                }
                geometry.Freeze();

                var kind = new BRepAdaptor_Surface(face).Type;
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
        while (vex.More)
        {
            var p = BRep_Tool.Pnt((TopoDS_Vertex)vex.Current);
            if (p.X < minX) minX = p.X; if (p.X > maxX) maxX = p.X;
            if (p.Y < minY) minY = p.Y; if (p.Y > maxY) maxY = p.Y;
            if (p.Z < minZ) minZ = p.Z; if (p.Z > maxZ) maxZ = p.Z;
            any = true;
            vex.Next();
        }

        if (!any) return 200.0;
        double dx = maxX - minX, dy = maxY - minY, dz = maxZ - minZ;
        return Math.Sqrt(dx * dx + dy * dy + dz * dz);
    }

    private static MeshGeometry3D BuildGeometry(float[] positions, int[] indices)
    {
        var geometry = new MeshGeometry3D();
        var pts = new Point3DCollection(positions.Length / 3);
        for (int i = 0; i + 2 < positions.Length; i += 3)
            pts.Add(new Point3D(positions[i], positions[i + 1], positions[i + 2]));

        var idx = new Int32Collection(indices.Length);
        for (int i = 0; i < indices.Length; i++)
            idx.Add(indices[i]);

        geometry.Positions = pts;
        geometry.TriangleIndices = idx;
        geometry.Freeze();
        return geometry;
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
