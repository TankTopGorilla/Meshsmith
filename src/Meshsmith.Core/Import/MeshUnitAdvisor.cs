using System.Globalization;
using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Import;

/// <summary>
/// Non-intrusive pre-conversion unit mismatch advisory produced by <see cref="MeshUnitAdvisor"/>
/// when <see cref="InputUnitMode.Auto"/> yields implausible part dimensions for a format.
/// </summary>
public sealed record MeshUnitAdvisory(
    string Message,
    double DiagonalMm,
    InputUnitMode SuggestedUnit,
    InputUnitMode? AlternateSuggestedUnit = null);

/// <summary>
/// Heuristic pre-run advisor that warns when a mesh loaded under <see cref="InputUnitMode.Auto"/>
/// has dimensions strongly indicative of an inch/metre/millimetre export mismatch (for example,
/// an inch-exported 3D scan in a unitless STL/OBJ/PLY file or a mm-authored glTF scaled ×1000).
/// Never silently rescales coordinates and never fires when the user explicitly chose a unit.
/// </summary>
public static class MeshUnitAdvisor
{
    public static MeshUnitAdvisory? Analyze(MeshData mesh, string format, InputUnitMode unitMode)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        if (mesh.TriangleCount <= 0 || mesh.Vertices.Length == 0)
            return null;

        var (mn, mx) = mesh.Bounds();
        var size = mx - mn;
        return Analyze(mesh.TriangleCount, size.X, size.Y, size.Z, format, unitMode);
    }

    public static MeshUnitAdvisory? Analyze(
        int triangleCount,
        double sizeX,
        double sizeY,
        double sizeZ,
        string format,
        InputUnitMode unitMode)
    {
        // Only advise when Auto is active — respect explicit user unit selections silently.
        if (unitMode != InputUnitMode.Auto)
            return null;

        if (triangleCount <= 0 ||
            !double.IsFinite(sizeX) || !double.IsFinite(sizeY) || !double.IsFinite(sizeZ) ||
            sizeX < 0.0 || sizeY < 0.0 || sizeZ < 0.0)
            return null;

        double diag = Math.Sqrt(sizeX * sizeX + sizeY * sizeY + sizeZ * sizeZ);
        if (!double.IsFinite(diag) || diag <= 0.0)
            return null;

        string fmt = string.IsNullOrWhiteSpace(format) ? "mesh" : format.Trim();
        bool isMetreDeclaredFormat =
            fmt.Equals("glTF", StringComparison.OrdinalIgnoreCase) ||
            fmt.Equals("GLB", StringComparison.OrdinalIgnoreCase);

        var inv = CultureInfo.InvariantCulture;

        // 1. Extremely large mesh (> 20 metres diagonal) -> likely mm coordinates scaled ×1000 or scale mismatch.
        if (diag > 20_000.0)
        {
            string hint = isMetreDeclaredFormat
                ? "If this glTF/GLB was authored in millimetres instead of metres, switch Input Units to Millimetres (×1)."
                : "Verify the file's export units or switch Input Units to Millimetres if coordinates were over-scaled.";

            string msg =
                $"Mesh bounds are {sizeX.ToString("F1", inv)} × {sizeY.ToString("F1", inv)} × {sizeZ.ToString("F1", inv)} mm " +
                $"(diagonal {diag.ToString("F1", inv)} mm) — unusually large (> 20 m). {hint}";

            return new MeshUnitAdvisory(
                Message: msg,
                DiagonalMm: diag,
                SuggestedUnit: InputUnitMode.Millimetres,
                AlternateSuggestedUnit: null);
        }

        if (!isMetreDeclaredFormat)
        {
            // 2. Very tiny unitless mesh (< 1 mm diagonal at any resolution, or < 2 mm diagonal on regular meshes):
            //    strongly indicates metres exported to a unitless format (e.g. 0.08 × 0.05 × 0.03 m = 80 × 50 × 30 mm).
            if (diag < 2.0 && (triangleCount < 20_000 || diag < 1.0))
            {
                string msg =
                    $"Mesh bounds are {sizeX.ToString("F3", inv)} × {sizeY.ToString("F3", inv)} × {sizeZ.ToString("F3", inv)} mm " +
                    $"(diagonal {diag.ToString("F3", inv)} mm) — unusually tiny for a {fmt} file assumed to be in millimetres. " +
                    $"If exported in metres, switch Input Units to Metres (×1000 → ~{(diag * 1000.0).ToString("F0", inv)} mm diagonal) " +
                    $"or Inches (×25.4 → ~{(diag * 25.4).ToString("F1", inv)} mm diagonal).";

                return new MeshUnitAdvisory(
                    Message: msg,
                    DiagonalMm: diag,
                    SuggestedUnit: InputUnitMode.Metres,
                    AlternateSuggestedUnit: InputUnitMode.Inches);
            }

            // 3. High-resolution unitless scan with small numeric bounds (< 15 mm diagonal, >= 20k tris),
            //    classic signature of an inch-exported 3D scan (e.g. 4.8 × 3.7 × 2.8 in = 122 × 94 × 71 mm).
            if (triangleCount >= 20_000 && diag < 15.0)
            {
                InputUnitMode? alt = diag < 2.5 ? InputUnitMode.Metres : null;
                string altText = alt == InputUnitMode.Metres
                    ? $" or Metres (×1000 → ~{(diag * 1000.0).ToString("F0", inv)} mm diagonal)"
                    : string.Empty;

                string msg =
                    $"Mesh bounds are {sizeX.ToString("F2", inv)} × {sizeY.ToString("F2", inv)} × {sizeZ.ToString("F2", inv)} mm " +
                    $"(diagonal {diag.ToString("F2", inv)} mm) across {triangleCount.ToString("N0", inv)} triangles — " +
                    $"unusually small for a high-resolution {fmt} scan. If exported in inches, switch Input Units to Inches " +
                    $"(×25.4 → ~{(diag * 25.4).ToString("F0", inv)} mm diagonal){altText}.";

                return new MeshUnitAdvisory(
                    Message: msg,
                    DiagonalMm: diag,
                    SuggestedUnit: InputUnitMode.Inches,
                    AlternateSuggestedUnit: alt);
            }
        }

        return null;
    }
}
