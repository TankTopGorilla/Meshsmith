using System.Diagnostics;
using OCC.Core.BRep;
using OCC.Core.BRepBuilderAPI;
using OCC.Core.BRepCheck;
using OCC.Core.BRepGProp;
using OCC.Core.BRepLib;
using OCC.Core.GProp;
using OCC.Core.ShapeFix;
using OCC.Core.ShapeUpgrade;
using OCC.Core.TopAbs;
using OCC.Core.TopExp;
using OCC.Core.TopTools;
using OCC.Core.TopoDS;

namespace Meshsmith.Core.Brep;

public sealed record SolidResult(TopoDS_Shape Shape, int Shells, int FreeEdges, bool IsValid, double Volume, int Faces);

public static class SolidBuilder
{
    /// <summary>
    /// Coplanar face unification stalls for 30-120s on bodies above this face count (e.g. dense
    /// faceted meshes). Keep it enabled up to 10,000 faces (clamp_body0 is 5,076) and skip above.
    /// </summary>
    private const int UnifyFaceLimit = 10_000;

    public static SolidResult Sew(IEnumerable<TopoDS_Face> faces, double tolerance, bool unify = true, CancellationToken cancellationToken = default) =>
        Sew((IEnumerable<TopoDS_Shape>)faces, tolerance, unify, cancellationToken);

    public static SolidResult Sew(IEnumerable<TopoDS_Shape> shapes, double tolerance, bool unify = true, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var list = shapes.ToList();
        if (list.Count == 0) throw new InvalidOperationException("no faces to sew");

        if (list.All(s => s is TopoDS_Shell))
        {
            var preStitched = list.Cast<TopoDS_Shell>().ToList();
            if (TryBuildFromClosedShells(preStitched, unify, cancellationToken, out var directResult))
                return directResult;
        }

        using var sewing = new BRepBuilderAPI_Sewing(tolerance);
        foreach (var s in list) sewing.Add(s);
        if (cancellationToken.CanBeCanceled)
        {
            using var prog = new OcctProgressBridge(cancellationToken);
            using var range = prog.Start();
            sewing.Perform(range);
            cancellationToken.ThrowIfCancellationRequested();
        }
        else
        {
            sewing.Perform();
        }

        var sewed = sewing.SewedShape();
        int freeEdges = sewing.NbFreeEdges();

        var shells = new List<TopoDS_Shell>();
        var ex = new TopExp_Explorer(sewed, TopAbs_ShapeEnum.TopAbs_SHELL);
        while (ex.More()) { shells.Add(TopoDS.Shell(ex.Current())); ex.Next(); }

        // A seam edge of a periodic face is used twice by that same face; sewing counts it
        // as free. Do not fail on that: build the solid and let BRepCheck decide.
        if (shells.Count == 0)
            return new SolidResult(sewed, 0, freeEdges, false, 0, 0);

        return FinalizeShells(shells, sewed, freeEdges, unify, cancellationToken);
    }

    private static bool TryBuildFromClosedShells(List<TopoDS_Shell> shells, bool unify, CancellationToken cancellationToken, out SolidResult result)
    {
        foreach (var shell in shells)
        {
            if (HasOpenEdges(shell))
            {
                result = default!;
                return false;
            }
        }

        foreach (var shell in shells)
            shell.Closed(true);

        var candidate = FinalizeShells(shells, shells[0], freeEdges: 0, unify: unify, cancellationToken);
        if (candidate.IsValid)
        {
            result = candidate;
            return true;
        }

        result = default!;
        return false;
    }

    private static bool HasOpenEdges(TopoDS_Shell shell)
    {
        var edgeFaces = new TopTools_IndexedDataMapOfShapeListOfShape();
        TopExp.MapShapesAndAncestors(shell, TopAbs_ShapeEnum.TopAbs_EDGE, TopAbs_ShapeEnum.TopAbs_FACE, edgeFaces);
        int count = edgeFaces.Extent();
        if (count == 0) return true;
        for (int i = 1; i <= count; i++)
        {
            if (edgeFaces.FindFromIndex(i).Extent() != 2)
            {
                var edge = TopoDS.Edge(edgeFaces.FindKey(i));
                if (!BRep_Tool.Degenerated(edge)) return true;
            }
        }
        return false;
    }

    private static SolidResult FinalizeShells(List<TopoDS_Shell> shells, TopoDS_Shape fallbackShape, int freeEdges, bool unify, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        TopoDS_Shape shape;
        if (shells.Count == 1)
        {
            var maker = new BRepBuilderAPI_MakeSolid(shells[0]);
            if (!maker.IsDone()) return new SolidResult(fallbackShape, 1, freeEdges, false, 0, 0);
            shape = maker.Solid();
        }
        else
        {
            var builder = new BRep_Builder();
            var compound = new TopoDS_Compound();
            builder.MakeCompound(compound);
            foreach (var s in shells)
            {
                var maker = new BRepBuilderAPI_MakeSolid(s);
                if (!maker.IsDone()) return new SolidResult(fallbackShape, shells.Count, freeEdges, false, 0, 0);
                TopoDS_Shape solid = maker.Solid();
                var sProps = new GProp_GProps();
                BRepGProp.VolumeProperties(solid, sProps);
                if (sProps.Mass() < 0) solid.Reverse();
                builder.Add(compound, solid);
            }
            shape = compound;
        }

        var props = new GProp_GProps();
        BRepGProp.VolumeProperties(shape, props);
        if (props.Mass() < 0)
        {
            // sewn shells can come out inverted; fix by reversing, not by trusting a flag
            shape.Reverse();
            props = new GProp_GProps();
            BRepGProp.VolumeProperties(shape, props);
        }

        // Merge the half-period patches of periodic surfaces back into one face each - but only on a
        // body that is already valid. ShapeUpgrade_UnifySameDomain has taken an access violation out
        // of the whole process on real parts (exit code 0xC0000005), and every body it died on was
        // one the sews had left broken anyway. Unifying a broken body buys nothing; the pipeline
        // replaces it, so the pass is skipped there and the crash never happens.
        //
        // `unify: false` is for a CLOSED torus/sphere body. Measured on a two-torus part: merging its
        // two half-period torus faces gives ONE face periodic in both parameters that BRepCheck calls
        // valid, but the STEP writer transfers nothing for it and the export reads back as an empty
        // file (1,675 bytes, "no transferable shape"), while the same faces left unmerged write
        // 14,671 bytes and verify. The merge is an optimisation; the unmerged patches are exact.
        bool valid = new BRepCheck_Analyzer(shape).IsValid();
        int faceCount = CountFaces(shape);
        if (unify && valid && freeEdges == 0 && faceCount <= UnifyFaceLimit
            && IsClosedManifoldSolid(shape))
        {
            cancellationToken.ThrowIfCancellationRequested();
            // BRepBuilderAPI_Sewing can leave split/merged edges with only 2D pcurves and a null 3D
            // curve handle. ShapeUpgrade_UnifySameDomain.Build() dereferences the 3D curve unchecked
            // and terminates the process with AccessViolationException (0xC0000005) - measured on
            // Body308-1.STL and Body374-1.STL. Materialising missing 3D curves first avoids the crash.
            BRepLib.BuildCurves3d(shape);
            var unifier = new ShapeUpgrade_UnifySameDomain(shape, true, true, false);
            unifier.Build();
            cancellationToken.ThrowIfCancellationRequested();
            shape = MergeOrKeepExact(unifier.Shape(), shape, cancellationToken);
            props = new GProp_GProps();
            BRepGProp.VolumeProperties(shape, props);
            faceCount = CountFaces(shape);
            valid = new BRepCheck_Analyzer(shape).IsValid();
        }

        return new SolidResult(shape, shells.Count, freeEdges, valid, props.Mass(), faceCount);
    }

    /// <summary>
    /// Verifies that <paramref name="shape"/> contains at least one <see cref="TopoDS_Solid"/> and
    /// has zero free edges (allowing closed periodic seam edges on a single face) and zero
    /// non-manifold edges. Used to gate <see cref="ShapeUpgrade_UnifySameDomain"/> so unification
    /// only runs on closed manifold solids.
    /// </summary>
    public static bool IsClosedManifoldSolid(TopoDS_Shape shape)
    {
        if (shape is null || shape.IsNull()) return false;

        int solidCount = 0;
        var solEx = new TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_SOLID);
        while (solEx.More()) { solidCount++; solEx.Next(); }
        if (solidCount == 0) return false;

        var edgeFaces = new TopTools_IndexedDataMapOfShapeListOfShape();
        TopExp.MapShapesAndAncestors(shape, TopAbs_ShapeEnum.TopAbs_EDGE, TopAbs_ShapeEnum.TopAbs_FACE, edgeFaces);
        int count = edgeFaces.Extent();
        if (count == 0) return false;

        for (int i = 1; i <= count; i++)
        {
            var edge = TopoDS.Edge(edgeFaces.FindKey(i));
            if (BRep_Tool.Degenerated(edge)) continue;

            var ancestors = edgeFaces.FindFromIndex(i);
            int adj = ancestors.Extent();
            if (adj == 1)
            {
                // A periodic face's seam edge appears twice in its own wire; MapShapesAndAncestors
                // deduplicates per face so adj == 1 while BRep_Tool.IsClosed(edge, face) is true.
                var face = TopoDS.Face(ancestors.First());
                if (!BRep_Tool.IsClosed(edge, face))
                    return false;
            }
            else if (adj != 2)
            {
                return false;
            }
        }

        return true;
    }

    /// <summary>
    /// Takes the merged shape only if it passes the checker and stays a closed manifold solid.
    /// The merge can BUILD a defect the facets did not have: a coplanar region that is not a disc
    /// is merged into one face whose boundary touches itself, and BRepCheck reports the wire as
    /// self-intersecting and the face as unorientable. Measured on clamp.stl body 0 - the exact
    /// 5,076-facet shell is valid, the merged 3,788-face solid is not. The old code assigned the
    /// merged shape unchecked, so the pipeline discarded a valid faceted body and the part exited 5.
    ///
    /// A per-shell ShapeFix_Shell repairs it (FixFaceMode is what rebuilds the merged face's wires;
    /// ShapeFix_Shape alone does not, measured). When even that fails, the exact facets are returned:
    /// they are closed and valid - that is the precondition for getting here - so the fallback can
    /// only be more correct than a broken merge.
    /// </summary>
    private static TopoDS_Shape MergeOrKeepExact(TopoDS_Shape merged, TopoDS_Shape exact, CancellationToken cancellationToken)
    {
        if (new BRepCheck_Analyzer(merged).IsValid() && IsClosedManifoldSolid(merged))
            return merged;

        var repaired = new List<TopoDS_Shape>();
        var shells = new TopExp_Explorer(merged, TopAbs_ShapeEnum.TopAbs_SHELL);
        while (shells.More())
        {
            cancellationToken.ThrowIfCancellationRequested();
            var fixer = new ShapeFix_Shell(TopoDS.Shell(shells.Current()));
            fixer.FixFaceMode() = 1;
            fixer.FixOrientationMode() = 1;
            fixer.Perform();

            var fixedShells = new List<TopoDS_Shell>();
            var fixedShape = fixer.Shape();
            var inner = new TopExp_Explorer(fixedShape, TopAbs_ShapeEnum.TopAbs_SHELL);
            while (inner.More()) { fixedShells.Add(TopoDS.Shell(inner.Current())); inner.Next(); }

            if (fixedShells.Count == 1)
            {
                var maker = new BRepBuilderAPI_MakeSolid(fixedShells[0]);
                repaired.Add(maker.IsDone() ? maker.Solid() : fixedShape);
            }
            else repaired.Add(fixedShape);

            shells.Next();
        }

        if (repaired.Count == 0) return exact;

        TopoDS_Shape candidate;
        if (repaired.Count == 1) candidate = repaired[0];
        else
        {
            var builder = new BRep_Builder();
            var compound = new TopoDS_Compound();
            builder.MakeCompound(compound);
            foreach (var one in repaired) builder.Add(compound, one);
            candidate = compound;
        }

        return new BRepCheck_Analyzer(candidate).IsValid() ? candidate : exact;
    }

    /// <summary>
    /// Sews at the requested tolerance and, when that leaves the shell open, retries at 2x, 4x and 8x.
    /// A crack wider than the tolerance is the one failure a single sew cannot see: BRepBuilderAPI_Sewing
    /// already cuts an edge at a T-junction vertex that lies on it (measured), and ShapeFix_Shape repairs
    /// nothing on a sewn shell (measured: Perform() returns false), so the sewing tolerance is the only
    /// knob that closes a real gap. Returns the best attempt, valid-and-closed if any rung got there.
    /// </summary>
    public static SolidResult SewRobust(IEnumerable<TopoDS_Face> faces, double tolerance, bool unify = true, CancellationToken cancellationToken = default) =>
        SewRobust((IEnumerable<TopoDS_Shape>)faces, tolerance, unify, cancellationToken);

    public static SolidResult SewRobust(IEnumerable<TopoDS_Shape> shapes, double tolerance, bool unify = true, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var list = shapes.ToList();
        var sw = Stopwatch.StartNew();
        var best = Sew(list, tolerance, unify, cancellationToken);
        sw.Stop();
        if (best.IsValid && best.FreeEdges == 0) return best;

        // No free edges means there is nothing left for a wider tolerance to stitch: the seams are
        // already joined and the remaining defect is topological (a non-manifold edge, an inverted
        // face), which re-sewing cannot repair. The faceted fallback lands exactly here, and each
        // rung it burned on clamp.stl re-sewed 5,784 faces for 2.2 s with nothing to show for it.
        if (best.FreeEdges == 0) return best;

        bool slow = sw.Elapsed.TotalSeconds > 3.0;
        double[] factors = slow ? new[] { 2.0, 4.0 } : new[] { 2.0, 4.0, 8.0 };
        foreach (double factor in factors)
        {
            cancellationToken.ThrowIfCancellationRequested();
            int prevBestFree = best.FreeEdges;
            var attempt = Sew(list, tolerance * factor, unify, cancellationToken);
            if (attempt.IsValid && attempt.FreeEdges == 0) return attempt;
            if (attempt.FreeEdges < best.FreeEdges || (attempt.IsValid && !best.IsValid)) best = attempt;
            if (slow && attempt.FreeEdges >= prevBestFree && !attempt.IsValid) break;
        }
        return best;
    }

    private static int CountFaces(TopoDS_Shape shape)
    {
        int n = 0;
        var ex = new TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_FACE);
        while (ex.More()) { n++; ex.Next(); }
        return n;
    }
}
