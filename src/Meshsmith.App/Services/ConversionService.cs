using Meshsmith.Core.Export;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Import;
using Meshsmith.Core.Pipeline;

namespace Meshsmith.App.Services;

/// <summary>One progress report from the conversion. <paramref name="IsBeat"/> marks a heartbeat:
/// the stage and fraction are unchanged, and only the CPU share is new.</summary>
public readonly record struct ConversionProgress(string Stage, double Fraction,
                                                double CpuPercent = 0, bool IsBeat = false,
                                                string? Detail = null, string? ResolvedMode = null,
                                                int? WorkerPid = null);

/// <summary>What the user chose, in the app's vocabulary. Each service maps it onto
/// <c>ConversionOptions</c>: in-process directly, out-of-process as worker flags. Core's
/// <c>ConversionOptions</c> is deliberately not the app's contract — it also carries the working
/// directory, the verification face limit and the temp-file switch, which are plumbing.</summary>
public sealed record ConversionSettings(bool Repair = true, bool VerifyArtifacts = true,
                                        double? ToleranceOverride = null,
                                        ConversionMode Mode = ConversionMode.Prismatic,
                                        FreeformDetailPreset FreeformDetail = FreeformDetailPreset.Medium,
                                        double? ThickenMm = null,
                                        bool AutoAlign = false,
                                        InputUnitMode InputUnits = InputUnitMode.Auto,
                                        bool WriteIges = true,
                                        SymmetryMode Symmetry = SymmetryMode.AutoTopology,
                                        StepSchema StepSchema = StepSchema.Ap242,
                                        AlignmentMode Alignment = AlignmentMode.None,
                                        bool PreserveMountingHoles = true,
                                        bool? ScanAwarePrismatic = null,
                                        double CreaseAngleDeg = 35.0,
                                        bool AdaptiveRefinement = true,
                                        double[]? DatumNormalOverride = null,
                                        IReadOnlyList<double[]>? LockedHoleCenters = null)
{
    public static ConversionSettings Default { get; } = new();

    public AlignmentMode ResolvedAlignment =>
        Alignment != AlignmentMode.None ? Alignment : (AutoAlign ? AlignmentMode.Pca : AlignmentMode.None);
}

public interface IConversionService
{
    Task<ConversionResult> ConvertAsync(string stlPath, ConversionSettings settings,
                                        IProgress<ConversionProgress> progress,
                                        CancellationToken cancellationToken);
}

public sealed class ConversionService : IConversionService
{
    public Task<ConversionResult> ConvertAsync(string stlPath, ConversionSettings settings,
                                               IProgress<ConversionProgress> progress,
                                               CancellationToken cancellationToken)
    {
        var resolvedAlignment = settings.ResolvedAlignment;
        // The token goes into the pipeline itself, not just into Task.Run: Task.Run only decides
        // whether the work starts, while the pipeline checks it between stages and per region.
        return Task.Run(() => ConversionPipeline.Run(stlPath, new ConversionOptions
        {
            RepairMesh = settings.Repair,
            VerifyArtifacts = settings.VerifyArtifacts,
            WriteIges = settings.WriteIges,
            TreatNumbersAsMillimetres = settings.InputUnits.ToTreatAsMillimetres(),
            InputUnits = settings.InputUnits,
            StepSchema = settings.StepSchema,
            Alignment = resolvedAlignment,
            DatumNormalOverride = settings.DatumNormalOverride,
            LockedHoleCenters = settings.LockedHoleCenters,
            ToleranceOverride = settings.ToleranceOverride,
            Mode = settings.Mode,
            ScanAwarePrismatic = settings.ScanAwarePrismatic,
            Freeform = new FreeformOptions(
                Detail: settings.FreeformDetail,
                CreaseAngleDeg: double.IsFinite(settings.CreaseAngleDeg)
                    ? Math.Clamp(settings.CreaseAngleDeg, 0.0, 180.0)
                    : 35.0,
                ThickenMm: settings.ThickenMm,
                AutoAlign: resolvedAlignment == AlignmentMode.Pca,
                Symmetry: settings.Symmetry,
                PreserveMountingHoles: settings.PreserveMountingHoles,
                Alignment: resolvedAlignment,
                StepSchema: settings.StepSchema,
                AdaptiveRefinement: settings.AdaptiveRefinement,
                DatumNormalOverride: settings.DatumNormalOverride,
                LockedHoleCenters: settings.LockedHoleCenters),
            Progress = (stage, fraction) => progress.Report(new ConversionProgress(stage, fraction))
        }, cancellationToken), cancellationToken);
    }
}
