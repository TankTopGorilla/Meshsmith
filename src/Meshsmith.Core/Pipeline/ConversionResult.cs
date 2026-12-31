using Meshsmith.Core.Export;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Validation;

namespace Meshsmith.Core.Pipeline;

public sealed class ConversionResult
{
    public required string StepPath { get; init; }
    public required string IgesPath { get; init; }
    public required string FacesPath { get; init; }
    /// <summary>Optional path to worker-tessellated <c>part-preview.bin</c> for OCCT-free WPF display.</summary>
    public string? PreviewPath { get; init; }
    public required int FaceCount { get; init; }
    public required int SolidCount { get; init; }
    public required bool IsValidSolid { get; init; }
    public required double Volume { get; init; }
    public required double SurfaceDeviation { get; init; }
    public required double FitTolerance { get; init; }
    public required double ElapsedSeconds { get; init; }
    public required int FacetedTriangles { get; init; }
    public required int Edges { get; init; }
    public required int TriangleCount { get; init; }
    public required string Kind { get; init; }

    /// <summary>Share of triangles the classifier turned into analytic surfaces (0..1). This is a
    /// statement about recognition, NOT about the export: a recognised region can still be discarded
    /// by the sew or the solid check. Read <see cref="DeliveredCoverage"/> for what shipped.</summary>
    public double ReconCoverage { get; init; }

    /// <summary>Regions that fell back to facets for a reason of their own.</summary>
    public int RegionFallbacks { get; init; }

    /// <summary>Share of triangles that actually reached the STEP as analytic surface (0..1) - the
    /// complement of <see cref="FacetedTriangles"/>. This is the honest coverage. Measured on
    /// clamp_body0: ReconCoverage 57.9 %, DeliveredCoverage 0 %. Derived, not stored, so it cannot
    /// drift away from the two counts it is made of.</summary>
    public double DeliveredCoverage =>
        TriangleCount == 0 ? 0 : 1.0 - (double)FacetedTriangles / TriangleCount;

    /// <summary>Input triangles per delivered face. 2-3 is a real analytic face; ~1 means every
    /// triangle got its own face and nothing was merged. Which face count this divides by is the
    /// document's own: here it is <see cref="FaceCount"/> (the sewed body), in report.json it is
    /// output_faces. Derived, so it always recomputes from the two numbers beside it.</summary>
    public double TrianglesPerFace => FaceCount == 0 ? 0 : (double)TriangleCount / FaceCount;

    /// <summary>Share of the delivered surface AREA that sits in faces aggregating at least 16 source
    /// triangles (0..1) - the size signal coverage cannot see. 16 is
    /// <c>PrimitiveClassifier.MinPieceTriangles</c>, the floor that already exists to refuse 1..15
    /// triangle crumbs. Measured: washer 1.0, clamp_body0 0.0. A 12-triangle cube scores 0.0 by
    /// definition (no face reaches 16), so read it next to <see cref="TrianglesPerFace"/>.</summary>
    public double UsableFaceShare { get; init; }

    /// <summary>True when the export is an OPEN analytic shell: analytic faces survived, but they do
    /// not enclose a volume. Deliberate, not a defect - see <see cref="ConversionOptions.RequireClosedSolid"/>.
    /// Reported separately from <see cref="IsValidSolid"/> so nothing downstream mistakes it for a solid.</summary>
    public bool IsOpenShell { get; init; }

    /// <summary>Free edges left after the final sew. 0 for a watertight result.</summary>
    public int FreeEdges { get; init; }

    /// <summary>Whether this conversion counts as a success under the options it was run with. Distinct
    /// from <see cref="IsValidSolid"/>: an admitted open shell is accepted but is not a solid. The CLI
    /// exit code follows this, and so should any caller.</summary>
    public bool Accepted { get; init; }

    /// <summary>What the written STEP contains, read back from disk.</summary>
    public required ArtifactCheck Artifact { get; init; }

    /// <summary>Seconds per pipeline stage, measured - not the progress percentages, which are
    /// effort guesses. "total" is the sum the stopwatch saw.</summary>
    public IReadOnlyDictionary<string, double> Timings { get; init; } = new Dictionary<string, double>();

    /// <summary>What the repair stage changed before anything was fitted.</summary>
    public RepairReport Repair { get; init; } = RepairReport.None;

    /// <summary>The triangle count the mesh came in with when a decimation ran, else 0 (R4).</summary>
    public int DecimateFromTriangles { get; init; }

    /// <summary>Farthest distance the decimation moved the surface, in fit tolerances (R4). 0 when no
    /// decimation ran. This is the number that answers "did we erase detail".</summary>
    public double DecimateDeviation { get; init; }

    /// <summary>The format the mesh actually came in as: "STL" | "glTF" | "GLB" | "FBX" (P10a).
    /// Defaulted so a faces.json written before P10a still deserialises.</summary>
    public string SourceFormat { get; init; } = "";

    /// <summary>One line saying what the file's numbers meant and what was done about it, e.g.
    /// "glTF · metres · ×1000" (P10a).</summary>
    public string UnitNote { get; init; } = "";

    /// <summary>The multiplier the reader applied to the file's numbers. 1 means "taken as mm", and
    /// that is also the sensible default for a pre-P10a result (P10a).</summary>
    public double AppliedScale { get; init; } = 1.0;

    /// <summary>What the reader had to skip or assume. Kept apart from <see cref="Warnings"/> because
    /// these are about the input file, not about what the converter did to it (P10a).</summary>
    public List<string> ImportWarnings { get; init; } = new();

    /// <summary>Median two-way surface deviation (mm) when Freeform NURBS mode ran; 0 otherwise.</summary>
    public double MedianDeviation { get; init; }

    /// <summary>95th-percentile surface deviation (mm) when Freeform NURBS mode ran; 0 otherwise.</summary>
    public double P95Deviation { get; init; }

    /// <summary>Full signed/unsigned metrology deviation distribution (RMS, P50, P95, P99, within-tolerance share).</summary>
    public DeviationStats? Deviation { get; init; }

    /// <summary>True when Freeform mode automatically detected a thin-walled closed shell.</summary>
    public bool ThinWallDetected { get; init; }

    /// <summary>Applied wall thickness in mm (either auto-detected thin wall or --thicken), if any.</summary>
    public double? AppliedThicknessMm { get; init; }

    /// <summary>STEP Application Protocol schema written into <see cref="StepPath"/> (e.g. <c>AP242DIS</c> or <c>AP214CD</c>).</summary>
    public string StepSchema { get; init; } = "AP242DIS";

    /// <summary>Effective alignment mode applied (<c>none</c>, <c>pca</c>, <c>datum321</c>, or <c>pca (fallback)</c>).</summary>
    public string AlignmentApplied { get; init; } = "none";

    /// <summary>Row-major 4x4 rigid alignment matrix applied to the mesh, or null when unaligned.</summary>
    public double[]? AlignmentMatrix4x4 { get; init; }

    /// <summary>Non-blocking unit-scale advisory emitted when input geometry dimensions suggest a plausible unit mismatch.</summary>
    public string? UnitAdvisoryWarning { get; init; }

    /// <summary>Paths of 2D cross-section DXF/SVG files written when requested.</summary>
    public IReadOnlyList<string> CrossSectionPaths { get; init; } = Array.Empty<string>();

    /// <summary>Path of the standalone offline HTML inspection report when requested.</summary>
    public string? HtmlReportPath { get; init; }

    /// <summary>True when Scan-Aware Prismatic preprocessing (bilateral normal smoothing, noise-scaled tolerance, FastRansac) ran.</summary>
    public bool ScanAwareApplied { get; init; }

    /// <summary>Estimated surface noise amplitude in mm from MeshDnaProfiler, if profiled.</summary>
    public double? EstimatedNoiseMm { get; init; }

    /// <summary>Estimated analytic surface share (0..1) from MeshDnaProfiler, if profiled.</summary>
    public double? EstimatedAnalyticShare { get; init; }

    /// <summary>Number of NURBS faces delivered in the converted B-Rep (Freeform, Hybrid, or Prismatic blend strips).</summary>
    public int NurbsFaceCount { get; init; }

    /// <summary>Number of exact analytic faces (plane, cylinder, cone, torus, sphere) delivered in the converted B-Rep.</summary>
    public int AnalyticFaceCount { get; init; }

    /// <summary>Number of narrow transition strips bridged into cylindrical/toroidal fillets or smooth NURBS blends.</summary>
    public int BlendStripsBridged { get; init; }

    public List<string> Warnings { get; init; } = new();
}
