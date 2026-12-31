namespace Meshsmith.Core.Pipeline;

public sealed class ConversionOptions
{
    public double? ToleranceOverride { get; init; }

    /// <summary>Diagnostics: keep intermediate files in WorkingDirectory. The caller owns
    /// cleanup either way - the pipeline never deletes its working directory.</summary>
    public bool KeepTemporaryFiles { get; init; }

    public string? WorkingDirectory { get; init; }

    /// <summary>Read the written file back and compare it with the body. On by default: an export
    /// nobody checked is a claim, not a result.</summary>
    public bool VerifyArtifacts { get; init; } = true;

    /// <summary>Also write an IGES 5.3 file beside the STEP. On by default for backwards compatibility;
    /// disable with <c>--no-iges</c> (CLI) or Settings to skip redundant IGES transfer on large parts.</summary>
    public bool WriteIges { get; init; } = true;

    /// <summary>Reading a STEP back costs roughly 10 ms per face, so the check is skipped above
    /// this size: on a 12,767-face body it added two minutes to a 30 s conversion. Raise it with
    /// <c>--verify</c> when the file matters more than the wait.</summary>
    public int VerifyFaceLimit { get; init; } = 4000;

    /// <summary>
    /// Refuse an open analytic shell; always ship a closed solid or the exact facets. Off by default
    /// because the alternative is worse for the user: on Body11-1 the body is 97.6 % recognised and the
    /// salvage keeps 72.6 % of the surface as editable faces, which today is discarded for 100 % facets.
    /// On, the pipeline reproduces its previous output exactly - the same rollback contract
    /// <see cref="RagTrim"/> and <see cref="Segmenter"/> already honour.
    /// </summary>
    public bool RequireClosedSolid { get; init; }

    /// <summary>Drop degenerates and duplicates, fix winding and close small holes before fitting.
    /// On by default; the report always says what was changed.</summary>
    public bool RepairMesh { get; init; } = true;

    /// <summary>Holes with more boundary edges than this are left open and reported.</summary>
    public int MaxHoleEdges { get; init; } = 64;

    /// <summary>Dense meshes are decimated before anything is fitted to them. The classifier's fits are
    /// per-triangle and its region growing is quadratic-ish in the count, so a part this large never
    /// finishes at all (the 386,266-triangle knob times out at 900 s). Measured: 386,266 -> 60,000
    /// triangles in 1.08 s through geometry3Sharp, still closed, one body; the classifier still fits
    /// a 40 k mesh at 0.9989x tol, so 60 k is strictly safer. 0 disables the branch.</summary>
    public int DecimateAbove { get; init; } = 200_000;

    /// <summary>What a mesh above <see cref="DecimateAbove"/> is reduced to. Lower it if the measured
    /// deviation ever exceeds 2x tol - that is the detail erasure the report prints.</summary>
    public int DecimateTarget { get; init; } = 60_000;

    /// <summary>Decimate whatever comes in, threshold or not. The CLI seam (<c>--decimate</c>) and the
    /// only way to exercise the path on a small part.</summary>
    public bool ForceDecimate { get; init; }

    /// <summary>The user's claim that a file's numbers are already millimetres. <c>null</c> - the
    /// default - leaves the decision to the format: glTF is metres by spec (x1000), FBX declares
    /// nothing and is taken as millimetres (x1). <c>false</c> says the numbers are metres, which is
    /// the only override a unit-less format needs.</summary>
    public bool? TreatNumbersAsMillimetres { get; init; }

    /// <summary>Explicit input coordinate unit override (<c>Auto</c>, <c>Millimetres</c>,
    /// <c>Centimetres</c>, <c>Metres</c>, <c>Inches</c>). When set, takes precedence over
    /// <see cref="TreatNumbersAsMillimetres"/>; when null, falls back to
    /// <see cref="TreatNumbersAsMillimetres"/> for backwards compatibility.</summary>
    public Import.InputUnitMode? InputUnits { get; init; }

    /// <summary>STEP Application Protocol schema written by <c>StepExporter</c>. Defaults to
    /// <see cref="Export.StepSchema.Ap242"/> (<c>AP242DIS</c>).</summary>
    public Export.StepSchema StepSchema { get; init; } = Export.StepSchema.Ap242;

    /// <summary>Coordinate-frame alignment applied prior to surfacing (<c>None</c>, <c>Pca</c>, or
    /// <c>Datum321</c>). In Freeform mode, <see cref="Freeform.FreeformOptions.AutoAlign"/> remains
    /// a backwards-compatible shorthand for <see cref="AlignmentMode.Pca"/> when this is <c>None</c>.</summary>
    public AlignmentMode Alignment { get; init; } = AlignmentMode.None;

    /// <summary>Optional user-selected primary datum plane normal (unit 3-vector [nx, ny, nz])
    /// overriding automatic largest-plane selection in 3-2-1 Datum alignment.</summary>
    public double[]? DatumNormalOverride { get; init; }

    /// <summary>Optional user-locked hole center positions ([x, y, z] in mm) that scan cleanup
    /// must never fill.</summary>
    public IReadOnlyList<double[]>? LockedHoleCenters { get; init; }

    /// <summary>Optional output directory for orthogonal XY/XZ/YZ 2D cross-section sketches (DXF + SVG).</summary>
    public string? CrossSectionsDirectory { get; init; }

    /// <summary>Optional output file path for a standalone offline HTML metrology inspection report.</summary>
    public string? HtmlReportPath { get; init; }

    /// <summary>Byte-level read progress, 0..1. Separate from <see cref="Progress"/>, which is the
    /// stage percentage: a 386 k STL and a 12-triangle one differ hugely here and not at all there.</summary>
    public IProgress<double>? ByteProgress { get; init; }

    /// <summary>The readers a conversion may use. Null means the built-in registry order; a list is the
    /// injection seam that proves the pipeline really goes through <c>MeshReaderRegistry</c>.</summary>
    public IReadOnlyList<Import.IMeshReader>? Readers { get; init; }

    /// <summary>Which segmenter turns the mesh into regions.</summary>
    public SegmenterKind Segmenter { get; init; } = SegmenterKind.Flood;

    /// <summary>
    /// Build each analytic face from the exact intersection of its neighbours' surfaces instead of
    /// from the mesh boundary. Off by default and byte-identical when off, so it is the rollback
    /// lever as well as the feature switch - the same contract <see cref="Segmenter"/> has.
    ///
    /// On, a region whose analytic neighbours clip cleanly gets an exact face and the body sews at
    /// <see cref="Rag.RagBuilder.SewTolerance"/> instead of <c>max(2*tol, 1e-3)</c>. Any region
    /// that cannot be assembled falls back to the mesh-boundary path individually, so the flag can
    /// never make a part worse than it is today.
    /// </summary>
    public bool RagTrim { get; init; }

    /// <summary>Wall-clock ceiling for the pairwise intersection stage, in milliseconds. Measured
    /// costs span 0.003 ms (plane x plane) to 184 ms (torus x torus), so a face-count limit would
    /// be blind to the one pair that matters. Pairs the budget refuses keep the mesh-boundary
    /// faces; the report names how many.</summary>
    public double RagBudgetMilliseconds { get; init; } = 5_000;

    /// <summary>Surfacing engine mode: <see cref="ConversionMode.Prismatic"/> (analytic CAD
    /// primitives, byte-identical default), <see cref="ConversionMode.Freeform"/> (packed bicubic
    /// NURBS auto-surfacing for 3D scans), <see cref="ConversionMode.Hybrid"/> (locked analytic
    /// primitives + boundary-constrained C² NURBS transitions), or <see cref="ConversionMode.Auto"/>
    /// (classifies the mesh automatically across all three modes).</summary>
    public ConversionMode Mode { get; init; } = ConversionMode.Prismatic;

    /// <summary>Controls Scan-Aware Prismatic preprocessing (bilateral normal smoothing,
    /// feature-preserving decimation, noise-scaled fit tolerance, and FastRansac residual recovery).
    /// <c>null</c> (default) activates automatically only when <c>MeshDnaProfiler</c> detects a noisy
    /// 3D scan and stays completely off on clean CAD meshes; <c>true</c> forces scan-aware mode;
    /// <c>false</c> forces classic clean-CAD mode.</summary>
    public bool? ScanAwarePrismatic { get; init; }

    /// <summary>Attempts cylindrical/toroidal fillet and smooth NURBS blend-strip bridging across
    /// narrow faceted transition strips separating adjacent analytic regions. On by default.</summary>
    public bool EnableFilletBridging { get; init; } = true;

    /// <summary>Uses minimal per-cluster seam salvage before whole-region fallback when sewing
    /// leaves free edges. On by default.</summary>
    public bool EnableClusterSalvage { get; init; } = true;

    /// <summary>Options for <see cref="ConversionMode.Freeform"/> / <see cref="ConversionMode.Hybrid"/>
    /// / <see cref="ConversionMode.Auto"/>. Null uses <see cref="Freeform.FreeformOptions"/> defaults.</summary>
    public Freeform.FreeformOptions? Freeform { get; init; }

    public Action<string, double>? Progress { get; init; }
}

public enum ConversionMode
{
    /// <summary>Analytic CAD primitives (plane / cylinder / cone / torus / sphere) — existing default. Wire ordinal 0 preserved.</summary>
    Prismatic = 0,

    /// <summary>Freeform / 3D-scan auto-surfacing: ScanCleaner -> Quad Remesh -> Shrinkwrap -> Packed Bicubic NURBS. Wire ordinal 1 preserved.</summary>
    Freeform = 1,

    /// <summary>Automatically selects Prismatic, Hybrid, or Freeform via MeshDnaProfiler. Wire ordinal 2 preserved.</summary>
    Auto = 2,

    /// <summary>True Hybrid CAD surfacing: locked analytic core (planes/cylinders/cones/spheres/tori) + boundary-constrained C² NURBS remainder. Wire ordinal 3.</summary>
    Hybrid = 3
}

/// <summary>
/// The two region producers. Both return the same <c>List&lt;ClassifiedRegion&gt;</c> and go through
/// the same merge-and-split tail, so everything downstream (FaceBuilder, the sew ladder, the report)
/// is indifferent to which one ran.
/// </summary>
public enum SegmenterKind
{
    /// <summary>
    /// Today's behaviour and the default: dihedral flood fill, then one fit per grown region. Every
    /// part must stay byte-identical until the hypothesis engine is proven on the knob, so this is
    /// the rollback lever as well as the default - with no flag the pipeline executes the identical
    /// <c>PrimitiveClassifier.Classify</c> call it executed before the flag existed.
    /// </summary>
    Flood,

    /// <summary>
    /// The hypothesis engine: flood first, then sequential RANSAC over the residual flood refused,
    /// then a per-component rescue. It only ever ADDS regions in the residual, so it cannot lose a
    /// region flood found.
    /// </summary>
    Ransac
}
