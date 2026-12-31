namespace Meshsmith.Core.Import;

/// <summary>Input coordinate unit interpretation applied when loading a mesh file.</summary>
public enum InputUnitMode
{
    /// <summary>Follow the format's specification (glTF/GLB metres ×1000; STL/OBJ/PLY/FBX millimetres ×1).</summary>
    Auto = 0,
    /// <summary>Treat file coordinates as millimetres (×1.0).</summary>
    Millimetres = 1,
    /// <summary>Treat file coordinates as metres (×1000.0). Wire value 2 preserved for 0.2.0 settings.json compatibility.</summary>
    Metres = 2,
    /// <summary>Treat file coordinates as centimetres (×10.0).</summary>
    Centimetres = 3,
    /// <summary>Treat file coordinates as inches (×25.4).</summary>
    Inches = 4
}

public static class InputUnitModeExtensions
{
    public static string ToCliToken(this InputUnitMode mode) => mode switch
    {
        InputUnitMode.Millimetres => "mm",
        InputUnitMode.Centimetres => "cm",
        InputUnitMode.Metres => "m",
        InputUnitMode.Inches => "in",
        _ => "auto"
    };

    public static bool TryParseCliToken(string? token, out InputUnitMode mode)
    {
        switch (token?.Trim().ToLowerInvariant())
        {
            case "auto":
                mode = InputUnitMode.Auto;
                return true;
            case "mm":
            case "millimetre":
            case "millimetres":
            case "millimeter":
            case "millimeters":
                mode = InputUnitMode.Millimetres;
                return true;
            case "cm":
            case "centimetre":
            case "centimetres":
            case "centimeter":
            case "centimeters":
                mode = InputUnitMode.Centimetres;
                return true;
            case "m":
            case "metre":
            case "metres":
            case "meter":
            case "meters":
                mode = InputUnitMode.Metres;
                return true;
            case "in":
            case "inch":
            case "inches":
                mode = InputUnitMode.Inches;
                return true;
            default:
                mode = InputUnitMode.Auto;
                return false;
        }
    }

    /// <summary>Explicit multiplier to millimetres, or <c>null</c> for <see cref="InputUnitMode.Auto"/>.</summary>
    public static double? ExplicitScaleToMillimetres(this InputUnitMode mode) => mode switch
    {
        InputUnitMode.Millimetres => 1.0,
        InputUnitMode.Centimetres => 10.0,
        InputUnitMode.Metres => 1000.0,
        InputUnitMode.Inches => 25.4,
        _ => null
    };

    /// <summary>Backwards-compatible mapping to the legacy tri-state mm/m/auto boolean.</summary>
    public static bool? ToTreatAsMillimetres(this InputUnitMode mode) => mode switch
    {
        InputUnitMode.Millimetres => true,
        InputUnitMode.Metres => false,
        _ => null
    };

    public static InputUnitMode FromLegacyTreatAsMillimetres(bool? treatAsMillimetres) => treatAsMillimetres switch
    {
        true => InputUnitMode.Millimetres,
        false => InputUnitMode.Metres,
        null => InputUnitMode.Auto
    };

    public static string DisplayLabel(this InputUnitMode mode) => mode switch
    {
        InputUnitMode.Millimetres => "Millimetres (mm)",
        InputUnitMode.Centimetres => "Centimetres (cm)",
        InputUnitMode.Metres => "Metres (m)",
        InputUnitMode.Inches => "Inches (in)",
        _ => "Auto (format default)"
    };
}
