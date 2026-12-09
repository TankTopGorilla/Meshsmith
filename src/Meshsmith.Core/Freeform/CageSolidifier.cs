using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Converts an open single-sheet quad mesh into a guaranteed watertight closed quad cage by
/// offsetting along smoothed vertex normals (or shrinkwrapping the inner cage onto a real inner
/// skin for closed thin-walled scans), reversing inner winding, stitching rim quads along every
/// open boundary edge, and tagging outer/inner rim edges as sharp creases.
/// </summary>
public static class CageSolidifier
{
    public sealed record SolidifiedCage(
        QuadMesh Cage,
        HashSet<(int, int)> CreaseEdges,
        int OuterQuadCount,
        int InnerQuadCount,
        int RimQuadCount);

    public static SolidifiedCage Solidify(
        QuadMesh outer,
        double thicknessMm,
        HashSet<(int, int)>? outerCreases = null,
        MeshData? innerTargetMesh = null,
        SpatialSurfaceIndex? innerIndex = null,
        CancellationToken cancellationToken = default)
    {
        if (outer.OpenEdgeCount == 0)
            throw new InvalidOperationException("Cannot solidify a quad mesh that is already closed.");
        if (thicknessMm <= 0 || !double.IsFinite(thicknessMm))
            throw new ArgumentOutOfRangeException(nameof(thicknessMm), "Wall thickness must be positive.");

        int nv = outer.Vertices.Length;
        var verts = new Vec3[nv * 2];
        Array.Copy(outer.Vertices, verts, nv);

        // Smooth vertex normals once over 1-ring to avoid tight concave corner folds
        var rawNorms = new Vec3[nv];
        for (int v = 0; v < nv; v++) rawNorms[v] = outer.VertexNormal(v);

        var smoothNorms = new Vec3[nv];
        for (int v = 0; v < nv; v++)
        {
            var acc = rawNorms[v] * 2.0;
            foreach (int nb in outer.RingP[v]) acc += rawNorms[nb];
            smoothNorms[v] = acc.Length > 1e-12 ? acc.Normalized() : rawNorms[v];
        }

        // Initial inner cage via inward normal offset, with anti-inversion relaxation on sharp concave corners
        var vertScale = new double[nv];
        Array.Fill(vertScale, 1.0);
        for (int v = 0; v < nv; v++)
            verts[nv + v] = outer.Vertices[v] - smoothNorms[v] * thicknessMm;

        if (innerTargetMesh is null)
        {
            // Check for any inner quad that folded/inverted due to tight concave curvature exceeding thicknessMm
            for (int relax = 0; relax < 4; relax++)
            {
                bool anyInverted = false;
                for (int qi = 0; qi < outer.Quads.Length; qi++)
                {
                    var q = outer.Quads[qi];
                    var outerN = outer.QuadNormal(qi);
                    var p0 = verts[nv + q[0]];
                    var p1 = verts[nv + q[1]];
                    var p2 = verts[nv + q[2]];
                    var p3 = verts[nv + q[3]];
                    var innerCross = Vec3.Cross(p2 - p0, p3 - p1);
                    double innerLen = innerCross.Length;
                    if (innerLen < 1e-9 || Vec3.Dot(innerCross / innerLen, outerN) < 0.25)
                    {
                        anyInverted = true;
                        for (int c = 0; c < 4; c++)
                            vertScale[q[c]] = Math.Max(0.25, vertScale[q[c]] * 0.65);
                    }
                }
                if (!anyInverted) break;
                for (int v = 0; v < nv; v++)
                    verts[nv + v] = outer.Vertices[v] - smoothNorms[v] * (thicknessMm * vertScale[v]);
            }
        }

        // Build closed quad list: [0..outerCount) = outer, [outerCount..2*outerCount) = inner, rest = rim
        int outerCount = outer.Quads.Length;
        var quads = new List<int[]>(outerCount * 2 + outer.OpenEdgeCount);
        foreach (var q in outer.Quads)
            quads.Add((int[])q.Clone());
        foreach (var q in outer.Quads)
            quads.Add([nv + q[3], nv + q[2], nv + q[1], nv + q[0]]);

        var creases = new HashSet<(int, int)>();
        if (outerCreases is not null)
        {
            foreach (var (u, v) in outerCreases)
            {
                creases.Add(QuadMesh.EdgeKey(u, v));
                creases.Add(QuadMesh.EdgeKey(nv + u, nv + v));
            }
        }

        // Deterministic rim quad ordering
        var openEdges = new List<(int A, int B)>(outer.OpenEdgeCount);
        foreach (var ((a, b), _) in outer.HalfEdges)
        {
            if (!outer.HalfEdges.ContainsKey((b, a)))
                openEdges.Add((a, b));
        }
        openEdges.Sort((x, y) => x.A != y.A ? x.A.CompareTo(y.A) : x.B.CompareTo(y.B));

        foreach (var (a, b) in openEdges)
        {
            // Outer half-edge is a -> b (outer quad on left).
            // Rim quad traverses b -> a on outer side and (nv+a) -> (nv+b) on inner side.
            quads.Add([b, a, nv + a, nv + b]);
            creases.Add(QuadMesh.EdgeKey(a, b));
            creases.Add(QuadMesh.EdgeKey(nv + a, nv + b));
        }

        var solid = new QuadMesh(verts, quads.ToArray());

        // When solidifying a real thin-walled closed scan (e.g. S13), shrinkwrap inner cage onto real inner skin!
        if (innerTargetMesh is not null && innerIndex is not null)
        {
            var innerDelta = new Vec3[nv];
            for (int iter = 0; iter < 6; iter++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var eval = new CatmullClarkBezierEvaluator(solid, creases);
                for (int v = 0; v < nv; v++)
                {
                    int iv = nv + v;
                    var lim = eval.LimitPosition(iv);
                    var (cp, dist) = innerIndex.ClosestPoint(lim);
                    // Guard against jumping across to an unrelated fold on the far side
                    innerDelta[v] = dist < thicknessMm * 3.0 ? (cp - lim) * 0.65 : Vec3.Zero;
                }
                for (int v = 0; v < nv; v++)
                    solid.Vertices[nv + v] += innerDelta[v];
            }
        }

        return new SolidifiedCage(solid, creases, outerCount, outerCount, openEdges.Count);
    }
}
