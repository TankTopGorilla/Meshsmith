namespace Meshsmith.Core.Pipeline;

/// <summary>Coordinate-frame alignment applied before surfacing / B-Rep construction.</summary>
public enum AlignmentMode
{
    /// <summary>Keep input coordinates untouched.</summary>
    None,

    /// <summary>Canonical principal-component (PCA) alignment centered on the part.</summary>
    Pca,

    /// <summary>Engineering 3-2-1 datum alignment (primary plane -> +Z at Z=0, secondary axis/plane -> +X/+Y, datum origin -> (0,0,0)), falling back cleanly to PCA if insufficient datum features exist.</summary>
    Datum321
}

public static class AlignmentModeExtensions
{
    public static string ToCliToken(this AlignmentMode mode) => mode switch
    {
        AlignmentMode.Pca => "pca",
        AlignmentMode.Datum321 => "datum",
        _ => "none"
    };

    public static bool TryParseCliToken(string? token, out AlignmentMode mode)
    {
        switch (token?.Trim().ToLowerInvariant())
        {
            case "none":
            case "off":
                mode = AlignmentMode.None;
                return true;
            case "pca":
                mode = AlignmentMode.Pca;
                return true;
            case "datum":
            case "datum321":
            case "321":
            case "3-2-1":
                mode = AlignmentMode.Datum321;
                return true;
            default:
                mode = AlignmentMode.None;
                return false;
        }
    }
}
