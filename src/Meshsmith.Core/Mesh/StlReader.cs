using System.Globalization;
using System.Text;
using Meshsmith.Core.Geometry;

namespace Meshsmith.Core.Mesh;

public sealed class StlFormatException(string message) : Exception(message);

public static class StlReader
{
    /// <summary>How often the parse loop checks the token and reports its byte fraction, in
    /// triangles. 256 triangles is 12.8 kB: at the measured 25.7 M triangles/s that is ~0.01 ms of
    /// work between checks - three orders of magnitude inside the 200 ms a cancel is allowed to
    /// take - and fine enough that the fraction actually moves on a 2,048-triangle part. A coarser
    /// stride would be just as safe for the token and would report nothing at all on small files.</summary>
    private const int Stride = 0x100;

    /// <summary>Reads an STL with no cancellation and no progress: the form every existing caller uses.</summary>
    public static TriangleSoup Read(string path) => Read(path, null, CancellationToken.None);

    /// <summary>The same read, with the token honoured between chunks and the byte fraction
    /// reported as it advances.</summary>
    public static TriangleSoup Read(string path, IProgress<double>? progress, CancellationToken token) =>
        ReadWithDiagnostics(path, progress, token).Soup;

    internal static (TriangleSoup Soup, int SkippedNonFinite) ReadWithDiagnostics(
        string path, IProgress<double>? progress, CancellationToken token)
    {
        token.ThrowIfCancellationRequested();

        // The one part of the read a token cannot enter: File.ReadAllBytes is a single kernel call.
        // Measured at 2.5-3.6 ms for 19.31 MB warm - 14 % of the 200 ms budget, invisible here - but
        // on a cold disk or a network share it is seconds and NOT cancellable. A streamed
        // window-based read is the only real fix, and it is out of scope for this phase.
        var bytes = File.ReadAllBytes(path);

        return LooksBinary(bytes)
            ? ReadBinary(bytes, progress, token)
            : ReadAscii(path, progress, token);
    }

    private static bool LooksBinary(byte[] b)
    {
        if (b.Length < 84) return false;
        uint n = BitConverter.ToUInt32(b, 80);
        if (84L + 50L * n == b.Length) return true;
        var head = Encoding.ASCII.GetString(b, 0, Math.Min(512, b.Length)).TrimStart();
        return !(head.StartsWith("solid", StringComparison.OrdinalIgnoreCase)
                 && head.Contains("facet", StringComparison.OrdinalIgnoreCase));
    }

    private static (TriangleSoup Soup, int SkippedNonFinite) ReadBinary(
        byte[] b, IProgress<double>? progress, CancellationToken token)
    {
        if (b.Length < 84) throw new StlFormatException("binary STL shorter than header");
        uint n = BitConverter.ToUInt32(b, 80);
        if (84L + 50L * n != b.Length)
            throw new StlFormatException($"declared {n} triangles, file length {b.Length} does not match");

        var pts = new List<Vec3>((int)n * 3);
        int skippedNonFinite = 0;
        for (int t = 0; t < (int)n; t++)
        {
            if ((t & (Stride - 1)) == 0) token.ThrowIfCancellationRequested();

            int o = 84 + t * 50 + 12;   // skip the facet normal
            var v0 = ReadBinaryVertex(b, o + 0);
            var v1 = ReadBinaryVertex(b, o + 12);
            var v2 = ReadBinaryVertex(b, o + 24);

            if (v0.IsFinite && v1.IsFinite && v2.IsFinite)
            {
                pts.Add(v0);
                pts.Add(v1);
                pts.Add(v2);
            }
            else
            {
                skippedNonFinite++;
            }

            if ((t & (Stride - 1)) == Stride - 1)
                progress?.Report((84.0 + 50.0 * (t + 1)) / b.Length);
        }

        if (n > 0 && pts.Count == 0)
            throw new StlFormatException(
                $"binary STL contains no valid finite triangles ({skippedNonFinite} skipped)");

        progress?.Report(1.0);
        return (new TriangleSoup { Points = pts.ToArray() }, skippedNonFinite);
    }

    private static Vec3 ReadBinaryVertex(byte[] b, int offset) =>
        new(BitConverter.ToSingle(b, offset),
            BitConverter.ToSingle(b, offset + 4),
            BitConverter.ToSingle(b, offset + 8));

    private static (TriangleSoup Soup, int SkippedNonFinite) ReadAscii(
        string path, IProgress<double>? progress, CancellationToken token)
    {
        var text = File.ReadAllText(path);
        var nums = new List<double>(text.Length / 8);

        // One uninterruptible pass over the whole file: a token cannot enter a Split.
        foreach (var tok in text.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries))
            if (TryParseAsciiNumber(tok, out var d))
                nums.Add(d);

        // each facet is: normal 3 + 3 vertices * 3 = 12 numbers
        if (nums.Count % 12 != 0 || nums.Count == 0)
            throw new StlFormatException($"ASCII STL: {nums.Count} numbers is not a multiple of 12");

        int n = nums.Count / 12;
        var pts = new List<Vec3>(n * 3);
        int skippedNonFinite = 0;
        for (int t = 0; t < n; t++)
        {
            if ((t & (Stride - 1)) == 0) token.ThrowIfCancellationRequested();

            int baseOff = t * 12 + 3;
            var v0 = new Vec3(nums[baseOff + 0], nums[baseOff + 1], nums[baseOff + 2]);
            var v1 = new Vec3(nums[baseOff + 3], nums[baseOff + 4], nums[baseOff + 5]);
            var v2 = new Vec3(nums[baseOff + 6], nums[baseOff + 7], nums[baseOff + 8]);

            if (v0.IsFinite && v1.IsFinite && v2.IsFinite)
            {
                pts.Add(v0);
                pts.Add(v1);
                pts.Add(v2);
            }
            else
            {
                skippedNonFinite++;
            }

            if ((t & (Stride - 1)) == Stride - 1) progress?.Report((double)(t + 1) / n);
        }

        if (pts.Count == 0)
            throw new StlFormatException(
                $"ASCII STL contains no valid finite triangles ({skippedNonFinite} skipped)");

        progress?.Report(1.0);
        return (new TriangleSoup { Points = pts.ToArray() }, skippedNonFinite);
    }

    private static bool TryParseAsciiNumber(string tok, out double value)
    {
        if (double.TryParse(tok, NumberStyles.Float, CultureInfo.InvariantCulture, out value))
            return true;
        if (tok.Equals("inf", StringComparison.OrdinalIgnoreCase) ||
            tok.Equals("+inf", StringComparison.OrdinalIgnoreCase))
        {
            value = double.PositiveInfinity;
            return true;
        }
        if (tok.Equals("-inf", StringComparison.OrdinalIgnoreCase))
        {
            value = double.NegativeInfinity;
            return true;
        }
        if (tok.Equals("-nan", StringComparison.OrdinalIgnoreCase) ||
            tok.Equals("+nan", StringComparison.OrdinalIgnoreCase))
        {
            value = double.NaN;
            return true;
        }
        return false;
    }
}
