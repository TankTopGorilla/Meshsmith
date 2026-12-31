using System.Globalization;
using Avalonia.Media;

namespace Meshsmith.Desktop.ViewModels;

public sealed record SurfaceCategoryItem(
    string Name,
    string ColorHex,
    int Count,
    double Share,
    double BarWidth)
{
    public IBrush SwatchBrush => new SolidColorBrush(Color.Parse(ColorHex));
    public string CountText => DesktopFormat.Count(Count);
    public string ShareText => string.Format(CultureInfo.InvariantCulture, "{0:0.0}%", Math.Clamp(Share, 0.0, 1.0) * 100.0);
}

public sealed record SurfaceLegendItem(string Name, string ColorHex, string Description)
{
    public IBrush SwatchBrush => new SolidColorBrush(Color.Parse(ColorHex));
}

public sealed record OptionItem<T>(T Value, string Label)
{
    public override string ToString() => Label;
}
