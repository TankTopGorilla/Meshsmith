namespace Meshsmith.Core.Export;

/// <summary>ISO 10303-21 STEP Application Protocol schema written by <see cref="StepExporter"/>.</summary>
public enum StepSchema
{
    /// <summary>ISO 10303-242 (<c>AP242DIS</c>) — modern CAD interchange default.</summary>
    Ap242,

    /// <summary>ISO 10303-214 (<c>AP214CD</c>) — legacy CAD compatibility fallback.</summary>
    Ap214
}

public static class StepSchemaExtensions
{
    public static string ToOcctSchemaString(this StepSchema schema) => schema switch
    {
        StepSchema.Ap214 => "AP214CD",
        _ => "AP242DIS"
    };

    public static string ToCliToken(this StepSchema schema) => schema switch
    {
        StepSchema.Ap214 => "ap214",
        _ => "ap242"
    };

    public static bool TryParseCliToken(string? token, out StepSchema schema)
    {
        switch (token?.Trim().ToLowerInvariant())
        {
            case "ap242":
            case "ap242dis":
            case "242":
                schema = StepSchema.Ap242;
                return true;
            case "ap214":
            case "ap214cd":
            case "ap214is":
            case "214":
                schema = StepSchema.Ap214;
                return true;
            default:
                schema = StepSchema.Ap242;
                return false;
        }
    }
}
