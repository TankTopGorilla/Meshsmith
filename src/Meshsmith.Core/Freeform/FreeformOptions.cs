using Meshsmith.Core.Export;
using Meshsmith.Core.Pipeline;

namespace Meshsmith.Core.Freeform;

/// <summary>Preset detail levels controlling target quad cage resolution and NURBS face count.</summary>
public enum FreeformDetailPreset
{
    /// <summary>Fastest, lowest NURBS face count (~120–260 faces).</summary>
    Coarse,
    /// <summary>Balanced automotive / industrial reverse-engineering default (~220–550 faces).</summary>
    Medium,
    /// <summary>Tightest accuracy on curved scans (~450–950 faces).</summary>
    Fine
}

/// <summary>User-facing configuration for the Freeform / 3D-Scan NURBS auto-surfacing engine.</summary>
public sealed record FreeformOptions(
    FreeformDetailPreset Detail = FreeformDetailPreset.Medium,
    int? TargetQuads = null,
    double CreaseAngleDeg = 35.0,
    double HardCreaseAngleDeg = 78.0,
    double MaxHolePerimeterMm = 18.0,
    int DenoiseIterations = 1,
    double? ThickenMm = null,
    bool AutoAlign = false,
    bool RefitInteriorPoles = true,
    double MinComponentAreaRatio = 0.02,
    bool AlignToBoundaries = true,
    bool IntrinsicRemesh = false,
    SymmetryMode Symmetry = SymmetryMode.AutoTopology,
    bool PromotePlanarFaces = true,
    bool PreserveMountingHoles = true,
    AlignmentMode Alignment = AlignmentMode.None,
    StepSchema StepSchema = StepSchema.Ap242,
    bool AdaptiveRefinement = true,
    int AdaptiveRefineMaxPasses = 1,
    double[]? DatumNormalOverride = null,
    IReadOnlyList<double[]>? LockedHoleCenters = null)
{
    public AlignmentMode ResolvedAlignment =>
        Alignment != AlignmentMode.None ? Alignment : (AutoAlign ? AlignmentMode.Pca : AlignmentMode.None);

    public int ResolvedTargetQuads => TargetQuads ?? Detail switch
    {
        FreeformDetailPreset.Coarse => 1400,
        FreeformDetailPreset.Fine => 4800,
        _ => 3000
    };
}

/// <summary>Two-way surface accuracy summary comparing the reconstructed NURBS B-Rep to the cleaned scan.</summary>
public sealed record FreeformDeviationReport(
    double MeshToNurbsMedianMm,
    double MeshToNurbsP95Mm,
    double MeshToNurbsMaxMm,
    double NurbsToMeshMedianMm,
    double NurbsToMeshP95Mm,
    double NurbsToMeshMaxMm)
{
    public double CombinedMedianMm => Math.Max(MeshToNurbsMedianMm, NurbsToMeshMedianMm);
    public double CombinedP95Mm => Math.Max(MeshToNurbsP95Mm, NurbsToMeshP95Mm);
    public double CombinedMaxMm => Math.Max(MeshToNurbsMaxMm, NurbsToMeshMaxMm);
}

/// <summary>Compact per-face summary for a constructed NURBS or promoted analytic plane patch.</summary>
public sealed record FreeformFaceSummary(
    int Id,
    double Area,
    double[] Center,
    double[] Normal,
    string Kind = "nurbs");

/// <summary>Complete structured output from <see cref="FreeformAutoSurfacingEngine"/>.</summary>
public sealed record FreeformResult(
    int QuadCount,
    int NurbsFaceCount,
    int FailedFaces,
    int InternalKnotsRemoved,
    int PatchesRefitted,
    int FreeEdgeCount,
    int SolidCount,
    bool IsSolid,
    bool IsValid,
    bool ThinWallDetected,
    double? AppliedThicknessMm,
    double SurfaceAreaMm2,
    double VolumeMm3,
    double OriginalAreaMm2,
    ScanCleanReport CleanReport,
    FreeformDeviationReport Deviation,
    ArtifactCheck Artifact,
    int EdgeCount = 0,
    bool ExpectedSolid = false,
    IReadOnlyList<FreeformFaceSummary>? FaceSummaries = null,
    FreeformQualityReport? Quality = null);
