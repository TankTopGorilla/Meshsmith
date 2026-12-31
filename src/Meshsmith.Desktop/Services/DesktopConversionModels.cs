using Meshsmith.Core.Export;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Import;
using Meshsmith.Core.Pipeline;

namespace Meshsmith.Desktop.Services;

/// <summary>One progress report or CPU liveness heartbeat from <c>Meshsmith.Worker</c>.</summary>
public readonly record struct DesktopConversionProgress(
    string Stage,
    double Fraction,
    double CpuPercent = 0,
    bool IsBeat = false,
    string? Detail = null,
    string? ResolvedMode = null,
    int? WorkerPid = null);

/// <summary>Complete user-selected conversion parameters sent out-of-process to <c>Meshsmith.Worker</c>.</summary>
public sealed record DesktopConversionSettings(
    bool Repair = true,
    bool VerifyArtifacts = true,
    bool WriteIges = true,
    double? ToleranceOverride = null,
    ConversionMode Mode = ConversionMode.Prismatic,
    InputUnitMode InputUnits = InputUnitMode.Auto,
    StepSchema StepSchema = StepSchema.Ap242,
    AlignmentMode Alignment = AlignmentMode.None,
    FreeformDetailPreset FreeformDetail = FreeformDetailPreset.Medium,
    double CreaseAngleDeg = 35.0,
    bool PreserveMountingHoles = true,
    bool AdaptiveRefinement = true,
    SymmetryMode Symmetry = SymmetryMode.AutoTopology,
    bool? ScanAwarePrismatic = null,
    double? ThickenMm = null,
    double[]? DatumNormalOverride = null,
    IReadOnlyList<double[]>? LockedHoleCenters = null)
{
    public static DesktopConversionSettings Default { get; } = new();
}

/// <summary>Out-of-process CAD conversion client contract.</summary>
public interface IDesktopConversionService
{
    Task<ConversionResult> ConvertAsync(
        string inputPath,
        DesktopConversionSettings settings,
        IProgress<DesktopConversionProgress> progress,
        CancellationToken cancellationToken);
}
