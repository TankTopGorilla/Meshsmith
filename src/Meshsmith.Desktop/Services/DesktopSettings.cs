using Meshsmith.Core.Export;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Import;
using Meshsmith.Core.Pipeline;

namespace Meshsmith.Desktop.Services;

/// <summary>Cross-platform persisted user preferences for the Avalonia Desktop app.
/// Every property carries an <c>init</c> default so sparse or downgraded JSON never silently
/// disables safety defaults such as mesh repair or artifact verification.</summary>
public sealed record DesktopSettings
{
    public const int CurrentVersion = 1;

    public int Version { get; init; } = CurrentVersion;
    public InputUnitMode InputUnitMode { get; init; } = InputUnitMode.Auto;
    public ConversionMode ConversionMode { get; init; } = ConversionMode.Prismatic;
    public FreeformDetailPreset FreeformDetailPreset { get; init; } = FreeformDetailPreset.Medium;
    public StepSchema StepSchema { get; init; } = StepSchema.Ap242;
    public AlignmentMode AlignmentMode { get; init; } = AlignmentMode.None;
    public SymmetryMode SymmetryMode { get; init; } = SymmetryMode.AutoTopology;
    public double CreaseAngleDeg { get; init; } = 35.0;
    public bool PreserveMountingHoles { get; init; } = true;
    public bool AdaptiveRefinement { get; init; } = true;
    public bool? ScanAwarePrismatic { get; init; }
    public bool WriteIges { get; init; } = true;
    public bool Repair { get; init; } = true;
    public bool VerifyArtifacts { get; init; } = true;
    public List<string> RecentFiles { get; init; } = new();

    public static DesktopSettings Default => new();
}
