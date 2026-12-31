using Meshsmith.Core.Pipeline;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Options controlling pre-remesh 3D scan cleanup in <see cref="ScanCleaner"/>.
/// Defaults are calibrated for real automotive/industrial 3D scans (100k–2M triangles).
/// </summary>
public sealed record ScanCleanOptions(
    double MinComponentAreaRatio = 0.02,
    double MaxHolePerimeterMm = 18.0,
    int MaxHoleEdges = 256,
    int DenoiseIterations = 1,
    double CreaseAngleDeg = 30.0,
    bool AutoAlign = false,
    bool PreserveMountingHoles = true,
    AlignmentMode Alignment = AlignmentMode.None,
    double[]? DatumNormalOverride = null,
    IReadOnlyList<double[]>? LockedHoleCenters = null)
{
    public AlignmentMode ResolvedAlignment =>
        Alignment != AlignmentMode.None ? Alignment : (AutoAlign ? AlignmentMode.Pca : AlignmentMode.None);
}

/// <summary>Structured summary of every cleanup operation performed on a 3D scan.</summary>
public sealed record ScanCleanReport(
    int OriginalTriangles,
    int CleanedTriangles,
    int DegenerateDropped,
    int DuplicatesDropped,
    int ComponentsTotal,
    int ComponentsKept,
    int NoiseTrianglesDropped,
    int NonManifoldEdgesFixed,
    int BowtieVerticesSplit,
    int FlippedTriangles,
    int HolesFilled,
    int OpenLoopsPreserved,
    int OpenEdgesRemaining,
    int DenoiseIterationsApplied,
    bool Aligned,
    double[]? AlignmentMatrix4x4,
    int MountingHolesPreserved = 0,
    string? AlignmentDescription = null)
{
    public string Describe()
    {
        var parts = new List<string>();
        if (DegenerateDropped > 0) parts.Add($"{DegenerateDropped} degenerate dropped");
        if (DuplicatesDropped > 0) parts.Add($"{DuplicatesDropped} duplicates dropped");
        if (ComponentsTotal > ComponentsKept)
            parts.Add($"{ComponentsTotal - ComponentsKept} noise island(s) dropped ({NoiseTrianglesDropped} tris)");
        if (NonManifoldEdgesFixed > 0) parts.Add($"{NonManifoldEdgesFixed} non-manifold edge(s) resolved");
        if (BowtieVerticesSplit > 0) parts.Add($"{BowtieVerticesSplit} bowtie vertex(es) split");
        if (FlippedTriangles > 0) parts.Add($"{FlippedTriangles} triangle(s) re-oriented");
        if (HolesFilled > 0) parts.Add($"{HolesFilled} small pinhole(s) filled");
        if (MountingHolesPreserved > 0) parts.Add($"{MountingHolesPreserved} mounting hole(s) preserved");
        if (OpenLoopsPreserved > 0) parts.Add($"{OpenLoopsPreserved} feature boundary loop(s) preserved");
        if (DenoiseIterationsApplied > 0) parts.Add($"{DenoiseIterationsApplied} bilateral denoise pass(es)");
        if (Aligned) parts.Add(string.IsNullOrWhiteSpace(AlignmentDescription) ? "canonical PCA alignment applied" : AlignmentDescription);
        return parts.Count == 0
            ? $"scan clean ({CleanedTriangles} tris, {OpenEdgesRemaining} open edges)"
            : $"scan cleaned ({OriginalTriangles} -> {CleanedTriangles} tris): " + string.Join(", ", parts);
    }
}
