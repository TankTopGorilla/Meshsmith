using System.Globalization;

namespace Meshsmith.Desktop.ViewModels;

/// <summary>InvariantCulture number formatting helpers shared by ViewModels and tests.</summary>
public static class DesktopFormat
{
    public static string Count(int value) =>
        value.ToString("#,##0", CultureInfo.InvariantCulture);

    public static string Volume(double cubicMm) =>
        double.IsFinite(cubicMm)
            ? cubicMm.ToString("#,##0.000", CultureInfo.InvariantCulture) + " mm³"
            : "—";

    public static string Millimetres(double mm, string format = "0.0000") =>
        double.IsFinite(mm)
            ? mm.ToString(format, CultureInfo.InvariantCulture) + " mm"
            : "—";

    public static string SignedMillimetres(double mm, string format = "0.000")
    {
        if (!double.IsFinite(mm)) return "—";
        double clean = Math.Abs(mm) < 1e-7 ? 0.0 : mm;
        string sign = clean > 0.0 ? "+" : "";
        return sign + clean.ToString(format, CultureInfo.InvariantCulture) + " mm";
    }

    public static string SignedRange(double minSigned, double maxSigned) =>
        $"[{SignedMillimetres(minSigned, "0.000")}, {SignedMillimetres(maxSigned, "0.000")}]";

    public static string Percent(double share) =>
        double.IsFinite(share)
            ? (Math.Clamp(share, 0.0, 1.0) * 100.0).ToString("0.0", CultureInfo.InvariantCulture) + "%"
            : "—";

    public static string Seconds(double seconds) =>
        double.IsFinite(seconds)
            ? seconds.ToString("0.00", CultureInfo.InvariantCulture) + " s"
            : "—";

    public static string Dimensions(double x, double y, double z) =>
        string.Format(CultureInfo.InvariantCulture, "{0:0.0} × {1:0.0} × {2:0.0} mm",
            double.IsFinite(x) ? x : 0.0,
            double.IsFinite(y) ? y : 0.0,
            double.IsFinite(z) ? z : 0.0);

    public static bool TryParsePositiveDouble(string? text, out double value)
    {
        value = 0.0;
        if (string.IsNullOrWhiteSpace(text)) return false;

        string trimmed = text.Trim();
        if (double.TryParse(trimmed, NumberStyles.Float, CultureInfo.InvariantCulture, out double inv) &&
            double.IsFinite(inv) && inv > 0.0)
        {
            value = inv;
            return true;
        }

        string normalized = trimmed.Replace(',', '.');
        if (double.TryParse(normalized, NumberStyles.Float, CultureInfo.InvariantCulture, out double norm) &&
            double.IsFinite(norm) && norm > 0.0)
        {
            value = norm;
            return true;
        }

        return false;
    }
}
