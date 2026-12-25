using Meshsmith.Core.Brep;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using OCC.Core.Geom;
using OCC.Core.TopoDS;

namespace Meshsmith.Core.Rag;

/// <summary>Faces for one region, plus what the assembly had to do to get them.
///
/// <para>A STRUCT, not a class: the brief's test reads <c>assembled.Value.Faces</c>, which only
/// compiles for <c>Nullable&lt;T&gt;</c>. A sealed record class would give CS1061 on the test.</para>
/// </summary>
public readonly record struct RagFace(
    List<TopoDS_Face> Faces,
    int AnalyticArcs,
    int MeshArcs,
    bool SplitForPeriodicity);

/// <summary>
/// Turns a region's neighbouring surfaces into the closed UV loops that FaceBuilder already knows
/// how to trim. This class deliberately does NOT build edges or wires itself - FaceBuilder.BuildWire
/// (src/Meshsmith.Core/Brep/FaceBuilder.cs:109) is the proven path, and it is used unchanged.
///
/// A region's boundary is made of two kinds of arc:
///   ANALYTIC - where a neighbour is also analytic, the boundary is that pair's clipped
///              intersection curve, which is exact and coincident for both faces.
///   MESH     - everywhere else (a faceted neighbour, or the part's open boundary), the boundary
///              is today's mesh loop, so the feature degrades to exactly the current behaviour.
/// </summary>
public static class RagFaceAssembler
{
    /// <summary>Corner threshold for CurveFitter2d, matching FaceBuilder's own 20 degrees.</summary>
    private const double CornerDeg = 20;

    /// <summary>
    /// Samples per clipped arc. 64 is the clipper's own resolution, and it is what makes the
    /// MESH-arc coverage test in <see cref="UncoveredRuns"/> sound: at the brief's 24 the chord
    /// sagitta on this test's r=20 circle is 20*(1-cos(pi/24)) = 0.171 mm, three times the 0.05
    /// tolerance the same call is given, so a mesh vertex that lies exactly on the analytic circle
    /// still measures "uncovered" and the mesh copy of the arc gets added twice.
    /// </summary>
    private const int ArcSamples = 64;

    public static RagFace? Build(int regionId, MeshData mesh, MeshTopology topo,
                                 IReadOnlyList<ClassifiedRegion> regions,
                                 RegionAdjacencyGraph rag, double tol)
    {
        var region = regions[regionId];
        if (region.Primitive is FacetedPrimitive) return null;
        if (region.Triangles.Length < 2) return null;          // the 1-triangle guard, kept

        var surface = SurfaceFactory.Create(region.Primitive);

        // ---- 1. analytic arcs: clipped intersection with every analytic neighbour ----
        var own = new TriangleGrid(mesh, region.Triangles);
        var analytic = new List<ClippedArc>();

        foreach (int other in rag.Neighbours(regionId))
        {
            var nb = regions[other];
            var pieces = SurfaceIntersector.Intersect(region.Primitive, nb.Primitive,
                                                      surface, SurfaceFactory.Create(nb.Primitive));
            if (pieces.Count == 0) continue;

            var otherGrid = new TriangleGrid(mesh, nb.Triangles);
            foreach (var piece in pieces)
                analytic.AddRange(IntersectionClipper.Clip(piece, own, otherGrid, tol));
        }

        // ---- 2. mesh arcs: whatever the analytic arcs do not cover ----
        var meshLoops = BoundaryLoops.Extract(mesh, topo, region.Triangles);
        if (meshLoops.Count == 0)
        {
            // A closed region (a whole torus or sphere) has no boundary at all. That case already
            // has a measured answer and this feature must not change it.
            var closed = ClosedFaceBuilder.Build(region.Primitive, surface, mesh, region.Triangles,
                                                  tol, mesh.Centroid(region.Triangles[0]),
                                                  mesh.Normal(region.Triangles[0]));
            return new RagFace(closed, 0, 0, SplitForPeriodicity: true);
        }
        if (analytic.Count == 0) return null;                 // nothing gained: let the caller use today's path

        // ---- 3. chain the arcs into closed UV loops and hand them to FaceBuilder ----
        var (loops, analyticUsed) = ChainLoops(surface, region, analytic, tol,
                                                meshLoops.Select(l => l.Select(i => mesh.Vertices[i]).ToArray()),
                                                out int meshUsed);
        if (loops.Count == 0) return null;

        var sampleTri = region.Triangles.OrderByDescending(mesh.Area).First();
        var uvTol = UvProjector.UvTolerance(region.Primitive, tol, MeanRadius(mesh, region));
        bool split = surface.IsUPeriodic() && loops.Any(l => SpansFullPeriod(l, surface));

        try
        {
            var faces = FaceBuilder.Build(surface, region.Primitive, loops, uvTol,
                                          mesh.Centroid(sampleTri), mesh.Normal(sampleTri));
            return new RagFace(faces, analyticUsed, meshUsed, SplitForPeriodicity: split);
        }
        catch (Exception ex) when (ex is not OperationCanceledException)
        {
            return null;      // the caller falls back per region; this must never fail a part
        }
    }

    /// <summary>
    /// Walks arcs end-to-end in parameter space. Each arc is projected onto the surface, unwrapped
    /// across the periodic seam the way UvProjector already does, and appended to whichever open
    /// chain currently owns an endpoint within <paramref name="joinTol"/>. A chain that closes into
    /// a loop becomes a FaceBuilder loop; a chain that does not is dropped, except for a band that
    /// wraps a full period, which closes across the seam instead - see <see cref="BandBox"/>.
    ///
    /// <para>A mesh loop contributes only the runs that no analytic arc already covers. Adding the
    /// whole loop unconditionally puts a faceted copy of an already-exact circle into the same chain
    /// as the exact circle, which turns a clean rectangle into a self-overlapping walk.</para>
    /// </summary>
    private static (List<(double U, double V)[]> Loops, int AnalyticUsed) ChainLoops(
        Geom_Surface surface,
        ClassifiedRegion region,
        List<ClippedArc> analytic,
        double tol3d,
        IEnumerable<Vec3[]> meshLoops,
        out int meshUsed)
    {
        // The join tolerance is in PARAMETER space, so it must be the same conversion the face
        // builder uses - a fixed 1e-3 would be 20 mm of angle on a 20 mm radius.
        double joinTol = UvProjector.UvTolerance(region.Primitive, ToleranceFor(region), MeanRadiusOf(region));

        var segments = new List<(double U, double V)[]>();
        foreach (var arc in analytic) segments.Add(ProjectOpen(surface, Sample(arc, ArcSamples)));

        meshUsed = 0;
        foreach (var loop in meshLoops)
            foreach (var run in UncoveredRuns(loop, analytic, tol3d))
            {
                segments.Add(ProjectOpen(surface, run));
                meshUsed++;
            }

        var loops = new List<(double U, double V)[]>();
        int used = 0;
        var chains = new List<List<(double U, double V)>>();

        foreach (var seg in segments)
        {
            if (seg.Length < 2) continue;

            int found = -1;
            bool reversed = false;
            for (int c = 0; c < chains.Count && found < 0; c++)
            {
                var head = chains[c][0];
                var tail = chains[c][^1];
                if (Near(head, seg[^1], joinTol)) { found = c; reversed = false; }
                else if (Near(tail, seg[0], joinTol)) { found = c; reversed = false; }
                else if (Near(tail, seg[^1], joinTol)) { found = c; reversed = true; }
                else if (Near(head, seg[0], joinTol)) { found = c; reversed = true; }
            }

            // Enumerable.Reverse, not the in-place MemoryExtensions.Reverse a bare array call binds
            // to: the body must be a COPY, or reversing would mutate the projected segment in place.
            var body = reversed ? Enumerable.Reverse(seg).ToArray() : seg;
            if (found < 0) { chains.Add(body.ToList()); used++; continue; }

            // The chain is kept in one direction: prepend when the segment meets its head.
            var chain = chains[found];
            if (Near(chain[0], body[^1], joinTol)) chain.InsertRange(0, body.Take(body.Length - 1));
            else chain.AddRange(body.Skip(1));
            used++;
        }

        foreach (var chain in chains)
        {
            if (chain.Count < 4) continue;
            if (!Near(chain[0], chain[^1], joinTol * 4)) continue;      // must actually close
            loops.Add(chain.ToArray());
        }

        // A band that wraps a whole period cannot close on itself: its two arcs are PARALLEL, so
        // their ends meet only across the seam, which no end-to-end walk can see. FaceBuilder's own
        // recipe for that shape is BuildPeriodicBand, and that method trims from the uv BOX (uMin,
        // +1 UPeriod, vMin, vMax) rather than from the wire - so the box is the loop it needs.
        if (loops.Count == 0 && surface.IsUPeriodic() && segments.Count > 0)
        {
            double span = segments.Max(s => s.Max(p => p.U)) - segments.Min(s => s.Min(p => p.U));
            if (span >= 0.75 * surface.UPeriod()) loops.Add(BandBox(segments, surface.UPeriod()));
        }

        return (loops, used);
    }

    /// <summary>The one-period rectangle a full-period band is, in the same parameter window as the
    /// arcs that bound it: exactly what <c>FaceBuilder.BuildPeriodicBand</c> reads.</summary>
    private static (double U, double V)[] BandBox(List<(double U, double V)[]> segments, double period)
    {
        double uMin = segments.Min(s => s.Min(p => p.U));
        double uMax = uMin + period;
        double vMin = segments.Min(s => s.Min(p => p.V));
        double vMax = segments.Max(s => s.Max(p => p.V));
        return new[] { (uMin, vMin), (uMax, vMin), (uMax, vMax), (uMin, vMax), (uMin, vMin) };
    }

    private static bool SpansFullPeriod((double U, double V)[] loop, Geom_Surface surface) =>
        loop.Max(p => p.U) - loop.Min(p => p.U) >= 0.75 * surface.UPeriod();

    /// <summary>
    /// <see cref="UvProjector.Project"/> closes the polyline it is handed by appending a point,
    /// because every caller before this one passed a closed loop. A boundary ARC is not a loop, and
    /// the extra point is not cosmetic: on a periodic surface ClosePoint adds a whole period to the
    /// last sample, so a full circle arrives as u = 0..2*pi followed by a jump to 4*pi. Dropping the
    /// appended point keeps the unwrapped prefix, which is the arc's real parameter span.
    /// </summary>
    private static (double U, double V)[] ProjectOpen(Geom_Surface surface, IReadOnlyList<Vec3> points)
    {
        var uv = UvProjector.Project(surface, points);
        return uv.Length > 2 ? uv[..^1] : uv;
    }

    /// <summary>
    /// The parts of a closed mesh loop that no analytic arc covers. Consecutive vertices within
    /// <paramref name="tol"/> of an arc belong to the analytic boundary already; the rest are what
    /// the mesh still has to supply. Each run keeps the covered vertex it starts and ends on, so a
    /// run begins where one analytic arc ends and stops where the next one starts - which is exactly
    /// what the chain walk needs to join the two.
    ///
    /// <para>The test is against the ARC, not a polyline drawn through its samples. Measured: on a
    /// 256-segment washer a 64-sample polyline of an r=30 circle dips 0.0361 mm inside the mesh
    /// vertices that lie exactly ON that circle, so a polyline test calls them uncovered and adds a
    /// second, faceted copy of a boundary it already has exactly.</para>
    /// </summary>
    private static IEnumerable<Vec3[]> UncoveredRuns(Vec3[] loop, List<ClippedArc> arcs, double tol)
    {
        int n = loop.Length;
        var covered = new bool[n];
        for (int i = 0; i < n; i++)
            covered[i] = arcs.Any(a => DistanceToArc(loop[i], a) <= tol);

        if (Array.TrueForAll(covered, c => c)) yield break;

        int cut = Array.IndexOf(covered, true);
        if (cut < 0)
        {
            // Nothing analytic here: the whole loop is still the mesh's job.
            yield return loop.Concat(new[] { loop[0] }).ToArray();
            yield break;
        }

        var run = new List<Vec3>();
        for (int k = 1; k <= n; k++)
        {
            int i = (cut + k) % n;
            if (!covered[i])
            {
                if (run.Count == 0) run.Add(loop[cut]);
                run.Add(loop[i]);
            }
            else if (run.Count > 0)
            {
                run.Add(loop[i]);
                yield return run.ToArray();
                run.Clear();
            }
        }
        if (run.Count >= 2) yield return run.ToArray();
    }

    /// <summary>Distance from a point to the exact clipped arc: a coarse scan to bracket the nearest
    /// sample, then a ternary search on the curve itself. No sampling resolution to get wrong.</summary>
    private static double DistanceToArc(Vec3 p, ClippedArc arc)
    {
        const int Coarse = 16;
        const int Refine = 50;

        double best = double.MaxValue;
        int at = 0;
        for (int k = 0; k <= Coarse; k++)
        {
            double d = (Vec3.From(arc.Curve.Value(Param(arc, k, Coarse))) - p).Length;
            if (d < best) { best = d; at = k; }
        }

        double lo = Param(arc, Math.Max(0, at - 1), Coarse);
        double hi = Param(arc, Math.Min(Coarse, at + 1), Coarse);
        for (int i = 0; i < Refine; i++)
        {
            double m1 = lo + (hi - lo) / 3;
            double m2 = hi - (hi - lo) / 3;
            if ((Vec3.From(arc.Curve.Value(m1)) - p).Length <= (Vec3.From(arc.Curve.Value(m2)) - p).Length) hi = m2;
            else lo = m1;
        }
        return Math.Min(best, (Vec3.From(arc.Curve.Value((lo + hi) / 2)) - p).Length);
    }

    private static double Param(ClippedArc arc, int index, int samples) =>
        arc.T0 + (arc.T1 - arc.T0) * index / samples;

    private static bool Near((double U, double V) a, (double U, double V) b, double tol) =>
        Math.Abs(a.U - b.U) <= tol && Math.Abs(a.V - b.V) <= tol;

    private static Vec3[] Sample(ClippedArc arc, int pieces)
    {
        var pts = new Vec3[pieces + 1];
        for (int k = 0; k <= pieces; k++)
        {
            double t = arc.T0 + (arc.T1 - arc.T0) * k / pieces;
            pts[k] = Vec3.From(arc.Curve.Value(t));
        }
        return pts;
    }

    // The two helpers below exist only because ChainLoops needs a tolerance before a region's fit
    // statistics are available; both are the same expressions ConversionPipeline uses.
    private static double ToleranceFor(ClassifiedRegion region) =>
        Math.Max(region.Primitive.FitMax, 1e-3);

    private static double MeanRadiusOf(ClassifiedRegion region) =>
        region.Primitive is CylinderPrimitive c ? c.Radius
        : region.Primitive is ConePrimitive k ? Math.Max(1e-3, k.FitMax)
        : 1.0;

    private static double MeanRadius(MeshData mesh, ClassifiedRegion region)
    {
        if (region.Primitive is not (CylinderPrimitive or ConePrimitive)) return 1;
        var point = region.Primitive is CylinderPrimitive c ? c.PointOnAxis
                  : ((ConePrimitive)region.Primitive).Apex;
        var axis = region.Primitive is CylinderPrimitive cc ? cc.Axis
                 : ((ConePrimitive)region.Primitive).Axis;

        double sum = 0; int n = 0;
        foreach (int t in region.Triangles)
            foreach (var p in new[] { mesh.V0(t), mesh.V1(t), mesh.V2(t) })
            {
                var d = p - point;
                sum += (d - axis * Vec3.Dot(d, axis)).Length;
                n++;
            }
        return n == 0 ? 1 : sum / n;
    }
}