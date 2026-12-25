using Meshsmith.Core.Fit;
using Meshsmith.Core.Mesh;
using OCC.Core.TopoDS;

namespace Meshsmith.Core.Rag;

/// <summary>Everything the pipeline needs from one RAG pass, plus what it could not do.</summary>
public sealed class RagPlan
{
    /// <summary>regionId -&gt; the faces to use for it. A region missing here uses today's path.</summary>
    public required Dictionary<int, List<TopoDS_Face>> Faces { get; init; }
    public required int AnalyticRegions { get; init; }
    public required int AssembledRegions { get; init; }
    public required int PairsRefused { get; init; }
    public required double ElapsedSeconds { get; init; }

    /// <summary>One line for the report, or null when the plan is inactive. A degraded plan must be
    /// visible: the whole point of the honest-reporting work is that a shortfall is never silent.</summary>
    public string? Describe() => AssembledRegions == 0 ? null
        : $"rag: {AssembledRegions.ToString(System.Globalization.CultureInfo.InvariantCulture)}" +
          $"/{AnalyticRegions.ToString(System.Globalization.CultureInfo.InvariantCulture)}" +
          " analytic regions from exact intersections" +
          // REGIONS, not pairs. TryReserve is called once per region (RagBuilder:57), so this count
          // is regions the budget refused to start - measured on clamp_body0 as "199 pairs over
          // budget" when 199 REGIONS had been skipped. Naming the wrong unit makes a reader think
          // 199 surface pairs were expensive when no pair was ever attempted.
          (PairsRefused > 0
              ? $", {PairsRefused.ToString(System.Globalization.CultureInfo.InvariantCulture)} regions over the time budget"
              : "");
}

public static class RagBuilder
{
    /// <summary>
    /// The sew tolerance the RAG path uses. Measured: a body of exact-intersection faces closes at
    /// 1e-7 - Precision::Confusion - which is 3-4 orders tighter than the pipeline's
    /// <c>max(2*tol, 1e-3)</c>. That gap is the feature: a seam that is coincident by construction
    /// needs no tolerance to bridge it.
    /// </summary>
    public const double SewTolerance = 1e-7;

    public static RagPlan? Build(MeshData mesh, MeshTopology topo,
                                 IReadOnlyList<ClassifiedRegion> regions,
                                 double tol, double budgetMilliseconds,
                                 CancellationToken cancellationToken = default)
    {
        var rag = RegionAdjacencyGraph.Build(mesh, topo, regions);
        if (rag.Nodes.Count < 2) return null;

        var budget = new PairBudget(budgetMilliseconds);
        var faces = new Dictionary<int, List<TopoDS_Face>>(rag.Nodes.Count);
        int assembledCount = 0;
        var started = System.Diagnostics.Stopwatch.StartNew();

        foreach (int region in rag.Nodes)
        {
            cancellationToken.ThrowIfCancellationRequested();

            // A region with no analytic neighbour has nothing to intersect: its boundary can only
            // come from the mesh, which is what the face builder already does. Skipping it here is
            // not an optimisation, it is the definition - and it is most of a real part. Measured on
            // clamp_body0: 56 of 206 nodes have degree 0 and 75 have degree 1, and 0 and 1 of each
            // group assembled respectively. Without this guard those regions are still *attempted*
            // (RagFaceAssembler returns null after doing the work), which is where a large share of
            // the pass's cost goes.
            if (!rag.Neighbours(region).Any()) continue;

            // Reserve BEFORE the work, so a part that has already spent its budget does not spend
            // more of it - the point of a ceiling is that it bounds the stage, not that it reports.
            if (!budget.TryReserve()) continue;

            RagFace? assembled;
            try
            {
                assembled = RagFaceAssembler.Build(region, mesh, topo, regions, rag, tol);
            }
            catch (Exception ex) when (ex is not OperationCanceledException)
            {
                assembled = null;    // per-region degradation, never per-part failure
            }

            // RagFace is a readonly record struct, so the result arrives as Nullable<T>: read .Value.
            if (assembled is null || assembled.Value.Faces.Count == 0) continue;
            faces[region] = assembled.Value.Faces;
            assembledCount++;
        }

        started.Stop();
        return new RagPlan
        {
            Faces = faces,
            AnalyticRegions = rag.Nodes.Count,
            AssembledRegions = assembledCount,
            PairsRefused = budget.Refused,
            ElapsedSeconds = started.Elapsed.TotalSeconds
        };
    }
}
