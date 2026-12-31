using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Import;

/// <summary>STL through the registry. <c>CanRead</c> trusts the extension only: every STL starts
/// with either "solid" or an 80-byte header, and <c>StlReader.LooksBinary</c> already owns that
/// decision - sniffing twice invites the two to disagree.
///
/// <para>The token and the byte fraction go all the way in: <see cref="StlReader"/> checks the
/// token every chunk and reports the bytes it has consumed, so a cancel lands inside the read
/// instead of after it, and the bar moves while a large file is parsed. The one part that stays
/// uninterruptible is <c>File.ReadAllBytes</c>, which is a single kernel call.</para></summary>
public sealed class StlMeshReader : IMeshReader
{
    public string Format => "STL";

    public bool CanRead(string path, ReadOnlySpan<byte> head) =>
        Path.GetExtension(path).Equals(".stl", StringComparison.OrdinalIgnoreCase);

    public MeshReadResult Read(string path, MeshReadOptions options,
                               IProgress<double>? byteProgress, CancellationToken token)
    {
        byteProgress?.Report(0.0);

        var (soup, skippedNonFinite) = StlReader.ReadWithDiagnostics(path, byteProgress, token);
        var resolved = (options ?? new MeshReadOptions()).ResolveScale(formatDefaultIsMetres: false);
        double scale = resolved.ScaleToMillimetres;

        if (Math.Abs(scale - 1.0) > 1e-12)
        {
            int srcPoints = soup.Points.Length;
            var scaled = new List<Geometry.Vec3>(srcPoints);
            for (int t = 0; t + 2 < srcPoints; t += 3)
            {
                var p0 = soup.Points[t] * scale;
                var p1 = soup.Points[t + 1] * scale;
                var p2 = soup.Points[t + 2] * scale;
                if (p0.IsFinite && p1.IsFinite && p2.IsFinite)
                {
                    scaled.Add(p0);
                    scaled.Add(p1);
                    scaled.Add(p2);
                }
                else
                {
                    skippedNonFinite++;
                }
            }
            if (srcPoints > 0 && scaled.Count == 0)
                throw new StlFormatException(
                    $"STL '{Path.GetFileName(path)}' contains no valid finite triangles after scaling ({skippedNonFinite} skipped)");
            soup = new TriangleSoup { Points = scaled.ToArray() };
        }

        string unitNote = resolved.ResolvedMode switch
        {
            InputUnitMode.Millimetres => "STL · millimetres",
            InputUnitMode.Centimetres => "STL · centimetres (user override) · ×10",
            InputUnitMode.Metres => "STL · metres (user override) · ×1000",
            InputUnitMode.Inches => "STL · inches (user override) · ×25.4",
            _ => $"STL · custom scale · ×{MeshReadOptions.FormatCustomScaleToken(scale)}"
        };

        var warnings = new List<string>();
        if (skippedNonFinite > 0)
            warnings.Add($"STL skipped {skippedNonFinite} triangle(s) with non-finite coordinates");

        return new MeshReadResult
        {
            Soup = soup,
            Format = Format,
            UnitNote = unitNote,
            AppliedScale = scale,
            Warnings = warnings
        };
    }
}
