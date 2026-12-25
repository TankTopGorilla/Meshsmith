using Meshsmith.Core.Brep;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using OCC.Core.BRep;
using OCC.Core.TopAbs;
using OCC.Core.TopExp;
using OCC.Core.TopLoc;
using OCC.Core.TopoDS;

namespace Meshsmith.Core.Validation;

public static class DeviationChecker
{
    /// <summary>Farthest sampled distance mesh->model and model->mesh, in model units.</summary>
    public static double Compute(MeshData mesh, IReadOnlyList<ClassifiedRegion> regions,
                                 int[] triangleRegion, TopoDS_Shape shape, double tol,
                                 bool[]? regionShippedAsAnalytic = null,
                                 CancellationToken cancellationToken = default)
    {
        double worst = 0;

        // mesh -> model: every triangle vertex and centroid against its own face's surface
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            if ((t & 255) == 0) cancellationToken.ThrowIfCancellationRequested();
            int id = triangleRegion[t];
            if (id < 0 || id >= regions.Count) continue;
            if (regionShippedAsAnalytic is not null && !regionShippedAsAnalytic[id]) continue;
            var prim = regions[id].Primitive;
            if (prim is FacetedPrimitive) continue;

            foreach (var p in new[] { mesh.V0(t), mesh.V1(t), mesh.V2(t), mesh.Centroid(t) })
                worst = Math.Max(worst, Math.Abs(prim.DistanceTo(p)));
        }

        // model -> mesh: tessellate a clean copy of the ACTUAL faces (points inside the trims)
        // so the original shape is never left with stale triangulation for downstream preview meshing.
        var meshed = OcctCompat.MeshShapeCopy(shape, Math.Max(tol * 0.25, 1e-4), isRelative: false,
                                              angularDeflection: 0.3, cancellationToken: cancellationToken);
        var grid = new TriangleGrid(mesh);

        var ex = new TopExp_Explorer(meshed, TopAbs_ShapeEnum.TopAbs_FACE);
        while (ex.More())
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = TopoDS.Face(ex.Current());
            var loc = new TopLoc_Location();
            var tri = BRep_Tool.Triangulation(face, loc);
            if (tri != null)
            {
                var trsf = loc.Transformation();
                int nbNodes = tri.NbNodes();
                for (int i = 1; i <= nbNodes; i++)
                {
                    if ((i & 255) == 0) cancellationToken.ThrowIfCancellationRequested();
                    worst = Math.Max(worst, grid.DistanceToSurface(Vec3.From(tri.Node(i).Transformed(trsf))));
                }
            }
            ex.Next();   // unconditional: a continue that skips this is an infinite native loop
        }

        GC.KeepAlive(meshed);
        return worst;
    }
}
