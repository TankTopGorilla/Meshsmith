using System.Runtime.InteropServices;
using Meshsmith.Core.Brep;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using OCC.Core.BRep;
using OCC.Core.GeomLProp;
using OCC.Core.Poly;
using OCC.Core.TopAbs;
using OCC.Core.TopExp;
using OCC.Core.TopLoc;
using OCC.Core.TopoDS;

namespace Meshsmith.Core.Validation;

/// <summary>
/// Full signed/unsigned metrology deviation summary computed across surface samples (mm).
/// </summary>
public sealed record DeviationStats(
    double MinSigned,
    double MaxSigned,
    double MaxAbs,
    double MeanAbs,
    double Rms,
    double P50,
    double P95,
    double P99,
    double WithinToleranceShare,
    double ToleranceMm,
    int SampleCount)
{
    public static readonly DeviationStats Empty = new(0, 0, 0, 0, 0, 0, 0, 0, 1.0, 0, 0);

    public static DeviationStats FromSignedSamples(ReadOnlySpan<double> signedSamples, double toleranceMm)
    {
        double safeTol = double.IsFinite(toleranceMm) && toleranceMm > 0.0 ? toleranceMm : 0.0;

        int count = 0;
        for (int i = 0; i < signedSamples.Length; i++)
        {
            if (double.IsFinite(signedSamples[i]))
                count++;
        }

        if (count == 0)
            return Empty with { ToleranceMm = safeTol };

        var abs = new double[count];
        double minSigned = double.PositiveInfinity;
        double maxSigned = double.NegativeInfinity;
        double maxAbs = 0.0;
        double sumAbs = 0.0;
        double sumSq = 0.0;
        int within = 0;
        int k = 0;

        for (int i = 0; i < signedSamples.Length; i++)
        {
            double s = signedSamples[i];
            if (!double.IsFinite(s)) continue;

            if (s < minSigned) minSigned = s;
            if (s > maxSigned) maxSigned = s;

            double a = Math.Abs(s);
            abs[k++] = a;
            if (a > maxAbs) maxAbs = a;
            sumAbs += a;
            sumSq += s * s;
            if (a <= safeTol) within++;
        }

        Array.Sort(abs);

        double meanAbs = sumAbs / count;
        double rms = Math.Sqrt(sumSq / count);
        double p50 = Percentile(abs, 0.50);
        double p95 = Percentile(abs, 0.95);
        double p99 = Percentile(abs, 0.99);
        double withinShare = (double)within / count;

        return new DeviationStats(
            MinSigned: minSigned,
            MaxSigned: maxSigned,
            MaxAbs: maxAbs,
            MeanAbs: meanAbs,
            Rms: rms,
            P50: p50,
            P95: p95,
            P99: p99,
            WithinToleranceShare: withinShare,
            ToleranceMm: safeTol,
            SampleCount: count);
    }

    private static double Percentile(double[] sorted, double q)
    {
        int n = sorted.Length;
        if (n == 0) return 0.0;
        if (n == 1) return sorted[0];
        double pos = Math.Clamp(q, 0.0, 1.0) * (n - 1);
        int lo = (int)Math.Floor(pos);
        int hi = Math.Min(n - 1, lo + 1);
        double frac = pos - lo;
        return sorted[lo] * (1.0 - frac) + sorted[hi] * frac;
    }
}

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

    /// <summary>
    /// Computes full signed/unsigned two-way deviation metrology statistics (mesh-&gt;model analytic
    /// samples plus signed model-&gt;mesh samples against <paramref name="mesh"/>).
    /// </summary>
    public static DeviationStats ComputeStats(MeshData mesh, IReadOnlyList<ClassifiedRegion> regions,
                                              int[] triangleRegion, TopoDS_Shape shape, double tol,
                                              bool[]? regionShippedAsAnalytic = null,
                                              CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        ArgumentNullException.ThrowIfNull(regions);
        ArgumentNullException.ThrowIfNull(triangleRegion);
        ArgumentNullException.ThrowIfNull(shape);

        var samples = new List<double>(Math.Max(mesh.TriangleCount * 4, 256));

        // mesh -> model: signed distance of each triangle vertex and centroid against its analytic primitive
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            if ((t & 255) == 0) cancellationToken.ThrowIfCancellationRequested();
            int id = triangleRegion[t];
            if (id < 0 || id >= regions.Count) continue;
            if (regionShippedAsAnalytic is not null && !regionShippedAsAnalytic[id]) continue;
            var prim = regions[id].Primitive;
            if (prim is FacetedPrimitive) continue;

            samples.Add(prim.DistanceTo(mesh.V0(t)));
            samples.Add(prim.DistanceTo(mesh.V1(t)));
            samples.Add(prim.DistanceTo(mesh.V2(t)));
            samples.Add(prim.DistanceTo(mesh.Centroid(t)));
        }

        // model -> mesh: signed distance of tessellated B-Rep face nodes against source mesh
        CollectShapeToMeshSignedSamples(mesh, shape, tol, useAdaptiveDeflection: false, samples, cancellationToken);

        return DeviationStats.FromSignedSamples(CollectionsMarshal.AsSpan(samples), tol);
    }

    /// <summary>
    /// Computes signed/unsigned deviation metrology statistics by sampling tessellated faces of
    /// <paramref name="shape"/> against <paramref name="mesh"/> using outward face normals.
    /// </summary>
    public static DeviationStats ComputeShapeStats(MeshData mesh, TopoDS_Shape shape, double tol,
                                                   CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        ArgumentNullException.ThrowIfNull(shape);

        var samples = new List<double>(Math.Max(mesh.TriangleCount, 256));
        CollectShapeToMeshSignedSamples(mesh, shape, tol, useAdaptiveDeflection: true, samples, cancellationToken);
        return DeviationStats.FromSignedSamples(CollectionsMarshal.AsSpan(samples), tol);
    }

    private static void CollectShapeToMeshSignedSamples(
        MeshData mesh,
        TopoDS_Shape shape,
        double tol,
        bool useAdaptiveDeflection,
        List<double> samples,
        CancellationToken cancellationToken)
    {
        if (mesh.TriangleCount == 0 || shape.IsNull())
            return;

        double safeTol = double.IsFinite(tol) && tol > 0.0 ? tol : 0.0;
        double adaptive = Math.Clamp(mesh.Diagonal > 1e-6 ? mesh.Diagonal * 0.001 : 0.02, 0.02, 1.5);
        double deflection = useAdaptiveDeflection
            ? (safeTol > 0.0 ? Math.Max(safeTol * 0.25, adaptive) : adaptive)
            : (safeTol > 0.0 ? Math.Max(safeTol * 0.25, 1e-4) : adaptive);

        var meshed = OcctCompat.MeshShapeCopy(shape, deflection, isRelative: false,
                                              angularDeflection: 0.3, cancellationToken: cancellationToken);
        var grid = new TriangleGrid(mesh);

        var ex = new TopExp_Explorer(meshed, TopAbs_ShapeEnum.TopAbs_FACE);
        while (ex.More())
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = TopoDS.Face(ex.Current());
            var loc = new TopLoc_Location();
            var tri = BRep_Tool.Triangulation(face, loc);
            if (tri is not null && tri.NbNodes() > 0)
            {
                var trsf = loc.Transformation();
                int nbNodes = tri.NbNodes();
                var nodes = new Vec3[nbNodes];
                for (int i = 1; i <= nbNodes; i++)
                {
                    if ((i & 255) == 0) cancellationToken.ThrowIfCancellationRequested();
                    nodes[i - 1] = Vec3.From(tri.Node(i).Transformed(trsf));
                }

                bool reversed = face.Orientation() == TopAbs_Orientation.TopAbs_REVERSED;
                var normals = EvaluateFaceOutwardNormals(face, tri, nodes, reversed);

                if (nbNodes >= 512)
                {
                    var faceSamples = new double[nbNodes];
                    Parallel.For(0, nbNodes, new ParallelOptions { CancellationToken = cancellationToken }, v =>
                    {
                        faceSamples[v] = grid.SignedDistanceToSurface(nodes[v], normals[v]);
                    });
                    samples.AddRange(faceSamples);
                }
                else
                {
                    for (int v = 0; v < nbNodes; v++)
                    {
                        if ((v & 255) == 0) cancellationToken.ThrowIfCancellationRequested();
                        samples.Add(grid.SignedDistanceToSurface(nodes[v], normals[v]));
                    }
                }
            }
            ex.Next();   // unconditional: a continue that skips this is an infinite native loop
        }

        GC.KeepAlive(meshed);
        GC.KeepAlive(shape);
    }

    private static Vec3[] EvaluateFaceOutwardNormals(
        TopoDS_Face face,
        Poly_Triangulation tri,
        Vec3[] nodes,
        bool reversed)
    {
        int nbNodes = nodes.Length;
        var normals = new Vec3[nbNodes];
        var hasNormal = new bool[nbNodes];
        int validNormalCount = 0;

        if (tri.HasUVNodes())
        {
            GeomLProp_SLProps? props = null;
            try
            {
                // BRep_Tool.Surface(face) returns the surface already transformed by face.Location().
                var surf = BRep_Tool.Surface(face);
                if (surf is not null)
                    props = new GeomLProp_SLProps(surf, 1, 1e-6);
            }
            catch
            {
                props = null;
            }

            if (props is not null)
            {
                for (int i = 1; i <= nbNodes; i++)
                {
                    int v = i - 1;
                    try
                    {
                        var uv = tri.UVNode(i);
                        props.SetParameters(uv.X(), uv.Y());
                        if (props.IsNormalDefined())
                        {
                            var n = props.Normal();
                            double nx = n.X();
                            double ny = n.Y();
                            double nz = n.Z();
                            if (reversed)
                            {
                                nx = -nx;
                                ny = -ny;
                                nz = -nz;
                            }

                            double len = Math.Sqrt(nx * nx + ny * ny + nz * nz);
                            if (double.IsFinite(len) && len > 1e-9)
                            {
                                normals[v] = new Vec3(nx / len, ny / len, nz / len);
                                hasNormal[v] = true;
                                validNormalCount++;
                            }
                        }
                    }
                    catch
                    {
                        // Singular UV pole or degenerate derivative: fall back to triangle normals.
                    }
                }
            }
        }

        if (validNormalCount < nbNodes && tri.NbTriangles() > 0)
        {
            var accum = new Vec3[nbNodes];
            int nbTris = tri.NbTriangles();
            for (int i = 1; i <= nbTris; i++)
            {
                var t = tri.Triangle(i);
                int i1 = 0, i2 = 0, i3 = 0;
                t.Get(ref i1, ref i2, ref i3);
                int a = i1 - 1;
                int b = (reversed ? i3 : i2) - 1;
                int c = (reversed ? i2 : i3) - 1;
                if ((uint)a >= (uint)nbNodes || (uint)b >= (uint)nbNodes || (uint)c >= (uint)nbNodes)
                    continue;

                var fn = Vec3.Cross(nodes[b] - nodes[a], nodes[c] - nodes[a]);
                if (!fn.IsFinite) continue;
                accum[a] += fn;
                accum[b] += fn;
                accum[c] += fn;
            }

            for (int v = 0; v < nbNodes; v++)
            {
                if (hasNormal[v]) continue;
                double len = accum[v].Length;
                if (double.IsFinite(len) && len > 1e-12)
                    normals[v] = accum[v] / len;
            }
        }

        return normals;
    }
}
