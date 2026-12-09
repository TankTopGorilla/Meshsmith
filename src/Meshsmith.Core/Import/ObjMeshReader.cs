using System.Globalization;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Import;

/// <summary>
/// Wavefront OBJ triangle/polygon reader. Handles <c>v</c> and <c>f</c> records (positive and
/// negative vertex indices, slash-separated texture/normal refs, and convex fan triangulation of
/// quads/n-gons). OBJ declares no unit, so coordinates are taken as millimetres unless the caller
/// specifies <see cref="MeshReadOptions.TreatNumbersAsMillimetres"/> = <c>false</c>.
/// </summary>
public sealed class ObjMeshReader : IMeshReader
{
    public string Format => "OBJ";

    public bool CanRead(string path, ReadOnlySpan<byte> head) =>
        Path.GetExtension(path).Equals(".obj", StringComparison.OrdinalIgnoreCase);

    public MeshReadResult Read(string path, MeshReadOptions options,
                               IProgress<double>? byteProgress, CancellationToken token)
    {
        token.ThrowIfCancellationRequested();
        byteProgress?.Report(0.0);

        double scale = options.TreatNumbersAsMillimetres == false ? 1000.0 : 1.0;
        string unitNote = scale == 1000.0
            ? "OBJ · metres (user override) · ×1000"
            : "OBJ · millimetres (assumed)";

        var verts = new List<Vec3>(4096);
        var pts = new List<Vec3>(12288);
        var warnings = new List<string>();
        int skippedFaces = 0;

        long totalBytes = 0;
        try { totalBytes = new FileInfo(path).Length; } catch { }

        using var fs = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 16);
        using var sr = new StreamReader(fs);
        var faceBuf = new int[32];
        int lineNum = 0;
        string? raw;
        while ((raw = sr.ReadLine()) is not null)
        {
            if ((++lineNum & 0x3FF) == 0)
            {
                token.ThrowIfCancellationRequested();
                if (totalBytes > 0)
                    byteProgress?.Report(Math.Clamp((double)fs.Position / totalBytes, 0.0, 1.0));
            }

            var span = raw.AsSpan().TrimStart();
            if (span.Length < 3 || span[0] == '#') continue;

            if (span[0] == 'v' && (span[1] == ' ' || span[1] == '\t'))
            {
                var parts = raw.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
                if (parts.Length < 4) continue;
                if (double.TryParse(parts[1], NumberStyles.Float, CultureInfo.InvariantCulture, out double x) &&
                    double.TryParse(parts[2], NumberStyles.Float, CultureInfo.InvariantCulture, out double y) &&
                    double.TryParse(parts[3], NumberStyles.Float, CultureInfo.InvariantCulture, out double z))
                {
                    verts.Add(new Vec3(x * scale, y * scale, z * scale));
                }
            }
            else if (span[0] == 'f' && (span[1] == ' ' || span[1] == '\t'))
            {
                var parts = raw.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
                if (parts.Length < 4) { skippedFaces++; continue; }

                int vCount = parts.Length - 1;
                if (vCount > faceBuf.Length) faceBuf = new int[vCount];
                bool ok = true;
                for (int i = 0; i < vCount; i++)
                {
                    var tok = parts[i + 1];
                    int slash = tok.IndexOf('/');
                    var numStr = slash >= 0 ? tok.AsSpan(0, slash) : tok.AsSpan();
                    if (!int.TryParse(numStr, NumberStyles.Integer, CultureInfo.InvariantCulture, out int idx))
                    {
                        ok = false;
                        break;
                    }
                    int zeroBased = idx > 0 ? idx - 1 : verts.Count + idx;
                    if (zeroBased < 0 || zeroBased >= verts.Count)
                    {
                        ok = false;
                        break;
                    }
                    faceBuf[i] = zeroBased;
                }

                if (!ok) { skippedFaces++; continue; }

                // Fan-triangulate polygons (tris, quads, n-gons)
                var v0 = verts[faceBuf[0]];
                for (int k = 1; k + 1 < vCount; k++)
                {
                    pts.Add(v0);
                    pts.Add(verts[faceBuf[k]]);
                    pts.Add(verts[faceBuf[k + 1]]);
                }
            }
        }

        if (pts.Count == 0)
            throw new MeshFormatException($"OBJ file '{Path.GetFileName(path)}' contains no triangle geometry.", "no triangle geometry");

        if (skippedFaces > 0)
            warnings.Add($"OBJ skipped {skippedFaces} malformed face record(s)");

        byteProgress?.Report(1.0);
        return new MeshReadResult
        {
            Soup = new TriangleSoup { Points = pts.ToArray() },
            Format = Format,
            UnitNote = unitNote,
            AppliedScale = scale,
            Warnings = warnings
        };
    }
}
