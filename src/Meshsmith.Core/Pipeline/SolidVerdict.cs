using Meshsmith.Core.Export;

namespace Meshsmith.Core.Pipeline;

/// <summary>
/// Decides whether a conversion counts as successful. The written file is the contract: when it was
/// checked, it decides - in both directions. The in-memory body only speaks for files that were not
/// checked, because a body that fails an in-memory check can still write a file that re-imports clean.
/// Measured on the user's own parts: three assembly exports failed the in-memory solid check while
/// their written STEP verified with matching faces and volume.
/// </summary>
public static class SolidVerdict
{
    /// <summary>Back-compatible entry point: a body is judged exactly as it was before open shells
    /// were admissible. Every existing caller keeps its behaviour through this overload.
    ///
    /// <para>`closed: true` is what preserves that behaviour, and it is not a claim about geometry -
    /// it says "the written file is the contract", which is the pre-open-shell policy this overload
    /// has always implemented. Passing `closed: bodyValid` here instead would route a body that
    /// failed the in-memory check but whose file verified into the open-shell branch, where
    /// `requireClosedSolid: true` rejects it - silently reversing the verdict for exactly the
    /// assembly exports the class doc calls out as measured-good. Open-shell admission is opt-in
    /// through the five-argument overload only.</para></summary>
    public static (bool Valid, string? Note) Decide(bool bodyValid, ArtifactCheck artifact) =>
        Decide(bodyValid, artifact, closed: true, freeEdges: 0, requireClosedSolid: true);

    /// <summary>
    /// Decides whether a conversion counts as successful.
    ///
    /// A body is a success when it is a closed valid solid, OR when it is an open shell that the
    /// caller agreed to accept. The open case is a deliberate product decision, not sloppiness: on
    /// Body11-1 the alternative discards 72.6 % of an editable surface to ship 100 % facets.
    ///
    /// The file still decides when it was checked - a mismatch fails in both modes, because what
    /// leaves the machine is the file.
    /// </summary>
    public static (bool Valid, string? Note) Decide(
        bool bodyValid, ArtifactCheck artifact, bool closed, int freeEdges, bool requireClosedSolid)
    {
        if (artifact.Status == ArtifactStatus.Mismatch) return (false, null);

        if (requireClosedSolid && (!closed || (artifact.Status == ArtifactStatus.Verified && artifact.Solids <= 0)))
            return (false, null);

        if (artifact.Status == ArtifactStatus.Skipped)
            return closed ? (bodyValid, null)
                          : (!requireClosedSolid, null);

        // The file was read back and matched.
        if (closed)
            return (true, bodyValid ? null : "the in-memory body failed the solid check; the " +
                                            "exported file reads back valid with matching faces and volume");

        if (requireClosedSolid) return (false, null);

        return (true, $"exported an open analytic shell ({freeEdges} free edges, watertight=false); " +
                      "pass --strict-solid to require a closed solid instead");
    }
}
