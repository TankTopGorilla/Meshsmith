using System.Buffers.Binary;
using System.Globalization;
using System.Text;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Import;

/// <summary>
/// Managed Stanford PLY reader supporting ASCII, <c>binary_little_endian</c>, and
/// <c>binary_big_endian</c> scanner exports with arbitrary extra vertex properties (normals, RGB,
/// confidence/quality) and polygon faces (triangles, quads, n-gons).
/// </summary>
public sealed class PlyMeshReader : IMeshReader
{
    public string Format => "PLY";

    public bool CanRead(string path, ReadOnlySpan<byte> head)
    {
        if (Path.GetExtension(path).Equals(".ply", StringComparison.OrdinalIgnoreCase))
            return true;
        return head.Length >= 4 && head[0] == (byte)'p' && head[1] == (byte)'l' && head[2] == (byte)'y'
            && (head[3] == (byte)'\n' || head[3] == (byte)'\r' || head[3] == (byte)' ');
    }

    private enum PlyFormat { Ascii, BinaryLittleEndian, BinaryBigEndian }

    private sealed record PlyProperty(string Name, bool IsList, string? CountType, string ValueType);
    private sealed record PlyElement(string Name, int Count, List<PlyProperty> Properties);

    public MeshReadResult Read(string path, MeshReadOptions options,
                               IProgress<double>? byteProgress, CancellationToken token)
    {
        token.ThrowIfCancellationRequested();
        byteProgress?.Report(0.0);

        var resolved = (options ?? new MeshReadOptions()).ResolveScale(formatDefaultIsMetres: false);
        double scale = resolved.ScaleToMillimetres;
        string unitNote = resolved.ResolvedMode switch
        {
            InputUnitMode.Millimetres => "PLY · millimetres (assumed)",
            InputUnitMode.Centimetres => "PLY · centimetres (user override) · ×10",
            InputUnitMode.Metres => "PLY · metres (user override) · ×1000",
            InputUnitMode.Inches => "PLY · inches (user override) · ×25.4",
            _ => $"PLY · custom scale · ×{MeshReadOptions.FormatCustomScaleToken(scale)}"
        };

        using var fs = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 16);
        var (format, elements, dataOffset) = ParseHeader(fs, path);

        fs.Position = dataOffset;
        long totalBytes = fs.Length;

        Vec3[] verts = [];
        var pts = new List<Vec3>();
        int skippedNonFiniteTris = 0;

        try
        {
            if (format == PlyFormat.Ascii)
                ReadAsciiBody(fs, elements, scale, ref verts, pts, ref skippedNonFiniteTris, totalBytes, byteProgress, token);
            else
                ReadBinaryBody(fs, elements, format == PlyFormat.BinaryBigEndian, scale, ref verts, pts, ref skippedNonFiniteTris, totalBytes, byteProgress, token);
        }
        catch (Exception ex) when (ex is FormatException or OverflowException or IndexOutOfRangeException or EndOfStreamException)
        {
            throw new MeshFormatException($"PLY '{Path.GetFileName(path)}' contains malformed data: {ex.Message}", "malformed ply");
        }

        if (pts.Count == 0)
            throw new MeshFormatException(
                skippedNonFiniteTris > 0
                    ? $"PLY file '{Path.GetFileName(path)}' contains no valid finite triangle faces ({skippedNonFiniteTris} non-finite triangle(s) skipped)."
                    : $"PLY file '{Path.GetFileName(path)}' contains no triangle faces.",
                "no triangle geometry");

        var warnings = new List<string>();
        if (skippedNonFiniteTris > 0)
            warnings.Add($"PLY skipped {skippedNonFiniteTris} triangle(s) with non-finite coordinates");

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

    private static (PlyFormat Format, List<PlyElement> Elements, long DataOffset) ParseHeader(FileStream fs, string path)
    {
        var elements = new List<PlyElement>();
        PlyElement? current = null;
        PlyFormat? format = null;
        bool sawMagic = false;

        while (true)
        {
            string? line = ReadAsciiLine(fs);
            if (line is null)
                throw new MeshFormatException($"PLY '{Path.GetFileName(path)}' ended before end_header.", "malformed header");

            line = line.Trim();
            if (line.Length == 0) continue;

            if (!sawMagic)
            {
                if (!line.Equals("ply", StringComparison.OrdinalIgnoreCase))
                    throw new MeshFormatException($"PLY '{Path.GetFileName(path)}' missing 'ply' magic header.", "malformed header");
                sawMagic = true;
                continue;
            }

            if (line.Equals("end_header", StringComparison.Ordinal))
                break;

            var p = line.Split(' ', StringSplitOptions.RemoveEmptyEntries);
            if (p.Length == 0 || p[0] == "comment" || p[0] == "obj_info") continue;

            if (p[0] == "format" && p.Length >= 2)
            {
                format = p[1] switch
                {
                    "ascii" => PlyFormat.Ascii,
                    "binary_little_endian" => PlyFormat.BinaryLittleEndian,
                    "binary_big_endian" => PlyFormat.BinaryBigEndian,
                    _ => throw new MeshFormatException($"Unsupported PLY format '{p[1]}'.", "unsupported ply format")
                };
            }
            else if (p[0] == "element" && p.Length >= 3)
            {
                if (!int.TryParse(p[2], NumberStyles.Integer, CultureInfo.InvariantCulture, out int count) || count < 0)
                    throw new MeshFormatException($"PLY '{Path.GetFileName(path)}' has invalid element count '{p[2]}'.", "malformed header");
                current = new PlyElement(p[1], count, new List<PlyProperty>());
                elements.Add(current);
            }
            else if (p[0] == "property" && current is not null)
            {
                if (p.Length >= 5 && p[1] == "list")
                    current.Properties.Add(new PlyProperty(p[4], true, p[2], p[3]));
                else if (p.Length >= 3)
                    current.Properties.Add(new PlyProperty(p[2], false, null, p[1]));
            }
        }

        if (format is null)
            throw new MeshFormatException($"PLY '{Path.GetFileName(path)}' declares no format.", "malformed header");

        return (format.Value, elements, fs.Position);
    }

    private static string? ReadAsciiLine(Stream s)
    {
        var bytes = new List<byte>(64);
        int b;
        while ((b = s.ReadByte()) != -1)
        {
            if (b == '\n') break;
            if (b != '\r') bytes.Add((byte)b);
        }
        if (b == -1 && bytes.Count == 0) return null;
        return Encoding.ASCII.GetString(bytes.ToArray());
    }

    private static void ReadAsciiBody(
        FileStream fs, List<PlyElement> elements, double scale,
        ref Vec3[] verts, List<Vec3> pts, ref int skippedNonFiniteTris, long totalBytes,
        IProgress<double>? byteProgress, CancellationToken token)
    {
        using var sr = new StreamReader(fs, Encoding.ASCII, detectEncodingFromByteOrderMarks: false, bufferSize: 1 << 16, leaveOpen: true);

        foreach (var elem in elements)
        {
            if (elem.Name == "vertex")
            {
                int ix = FindProp(elem, "x"), iy = FindProp(elem, "y"), iz = FindProp(elem, "z");
                if (ix < 0 || iy < 0 || iz < 0)
                    throw new MeshFormatException("PLY vertex element is missing x/y/z coordinates.", "malformed vertex");

                verts = new Vec3[elem.Count];
                for (int i = 0; i < elem.Count; i++)
                {
                    if ((i & 0x3FF) == 0)
                    {
                        token.ThrowIfCancellationRequested();
                        if (totalBytes > 0) byteProgress?.Report(Math.Clamp((double)fs.Position / totalBytes, 0.0, 1.0));
                    }
                    string line = NextNonEmptyLine(sr)
                        ?? throw new MeshFormatException("Unexpected EOF in PLY vertex section.", "truncated ply");
                    var tok = line.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
                    verts[i] = new Vec3(
                        ParsePlyDouble(tok[ix]) * scale,
                        ParsePlyDouble(tok[iy]) * scale,
                        ParsePlyDouble(tok[iz]) * scale);
                }
            }
            else if (elem.Name == "face")
            {
                int listPropIdx = elem.Properties.FindIndex(p => p.IsList && (p.Name == "vertex_indices" || p.Name == "vertex_index"));
                if (listPropIdx < 0) listPropIdx = elem.Properties.FindIndex(p => p.IsList);

                for (int i = 0; i < elem.Count; i++)
                {
                    if ((i & 0x3FF) == 0)
                    {
                        token.ThrowIfCancellationRequested();
                        if (totalBytes > 0) byteProgress?.Report(Math.Clamp((double)fs.Position / totalBytes, 0.0, 1.0));
                    }
                    string line = NextNonEmptyLine(sr)
                        ?? throw new MeshFormatException("Unexpected EOF in PLY face section.", "truncated ply");
                    if (listPropIdx < 0) continue;

                    var tok = line.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
                    int cursor = 0;
                    for (int p = 0; p < elem.Properties.Count && cursor < tok.Length; p++)
                    {
                        var prop = elem.Properties[p];
                        if (!prop.IsList) { cursor++; continue; }

                        int cnt = int.Parse(tok[cursor++], CultureInfo.InvariantCulture);
                        if (cnt < 0)
                            throw new MeshFormatException("PLY face vertex count is negative.", "malformed face");
                        if (p == listPropIdx && cnt >= 3 && cursor + cnt <= tok.Length)
                        {
                            int i0 = int.Parse(tok[cursor], CultureInfo.InvariantCulture);
                            if (i0 >= 0 && i0 < verts.Length)
                            {
                                var v0 = verts[i0];
                                for (int k = 1; k + 1 < cnt; k++)
                                {
                                    int i1 = int.Parse(tok[cursor + k], CultureInfo.InvariantCulture);
                                    int i2 = int.Parse(tok[cursor + k + 1], CultureInfo.InvariantCulture);
                                    if (i1 >= 0 && i1 < verts.Length && i2 >= 0 && i2 < verts.Length)
                                    {
                                        var v1 = verts[i1];
                                        var v2 = verts[i2];
                                        if (!v0.IsFinite || !v1.IsFinite || !v2.IsFinite)
                                        {
                                            skippedNonFiniteTris++;
                                            continue;
                                        }
                                        pts.Add(v0);
                                        pts.Add(v1);
                                        pts.Add(v2);
                                    }
                                }
                            }
                        }
                        cursor += cnt;
                    }
                }
            }
            else
            {
                for (int i = 0; i < elem.Count; i++) _ = NextNonEmptyLine(sr);
            }
        }
    }

    private static double ParsePlyDouble(string tok)
    {
        if (double.TryParse(tok, NumberStyles.Float, CultureInfo.InvariantCulture, out double d))
            return d;
        if (tok.Equals("inf", StringComparison.OrdinalIgnoreCase) ||
            tok.Equals("+inf", StringComparison.OrdinalIgnoreCase))
            return double.PositiveInfinity;
        if (tok.Equals("-inf", StringComparison.OrdinalIgnoreCase))
            return double.NegativeInfinity;
        if (tok.Equals("-nan", StringComparison.OrdinalIgnoreCase) ||
            tok.Equals("+nan", StringComparison.OrdinalIgnoreCase))
            return double.NaN;
        return double.Parse(tok, NumberStyles.Float, CultureInfo.InvariantCulture);
    }

    private static string? NextNonEmptyLine(StreamReader sr)
    {
        string? line;
        while ((line = sr.ReadLine()) is not null)
            if (!string.IsNullOrWhiteSpace(line)) return line;
        return null;
    }

    private static void ReadBinaryBody(
        FileStream fs, List<PlyElement> elements, bool bigEndian, double scale,
        ref Vec3[] verts, List<Vec3> pts, ref int skippedNonFiniteTris, long totalBytes,
        IProgress<double>? byteProgress, CancellationToken token)
    {
        using var br = new BinaryReader(fs, Encoding.ASCII, leaveOpen: true);

        foreach (var elem in elements)
        {
            if (elem.Name == "vertex")
            {
                int ix = FindProp(elem, "x"), iy = FindProp(elem, "y"), iz = FindProp(elem, "z");
                if (ix < 0 || iy < 0 || iz < 0)
                    throw new MeshFormatException("PLY vertex element is missing x/y/z coordinates.", "malformed vertex");

                verts = new Vec3[elem.Count];
                for (int i = 0; i < elem.Count; i++)
                {
                    if ((i & 0x3FF) == 0)
                    {
                        token.ThrowIfCancellationRequested();
                        if (totalBytes > 0) byteProgress?.Report(Math.Clamp((double)fs.Position / totalBytes, 0.0, 1.0));
                    }
                    double vx = 0, vy = 0, vz = 0;
                    for (int p = 0; p < elem.Properties.Count; p++)
                    {
                        var prop = elem.Properties[p];
                        if (prop.IsList)
                        {
                            int cnt = (int)ReadScalar(br, prop.CountType!, bigEndian);
                            for (int k = 0; k < cnt; k++) _ = ReadScalar(br, prop.ValueType, bigEndian);
                        }
                        else
                        {
                            double val = ReadScalar(br, prop.ValueType, bigEndian);
                            if (p == ix) vx = val;
                            else if (p == iy) vy = val;
                            else if (p == iz) vz = val;
                        }
                    }
                    verts[i] = new Vec3(vx * scale, vy * scale, vz * scale);
                }
            }
            else if (elem.Name == "face")
            {
                int listPropIdx = elem.Properties.FindIndex(p => p.IsList && (p.Name == "vertex_indices" || p.Name == "vertex_index"));
                if (listPropIdx < 0) listPropIdx = elem.Properties.FindIndex(p => p.IsList);

                int[] idxBuf = new int[16];
                for (int i = 0; i < elem.Count; i++)
                {
                    if ((i & 0x3FF) == 0)
                    {
                        token.ThrowIfCancellationRequested();
                        if (totalBytes > 0) byteProgress?.Report(Math.Clamp((double)fs.Position / totalBytes, 0.0, 1.0));
                    }
                    for (int p = 0; p < elem.Properties.Count; p++)
                    {
                        var prop = elem.Properties[p];
                        if (!prop.IsList)
                        {
                            _ = ReadScalar(br, prop.ValueType, bigEndian);
                            continue;
                        }

                        int cnt = (int)ReadScalar(br, prop.CountType!, bigEndian);
                        if (cnt < 0 || cnt > 10_000)
                            throw new MeshFormatException($"PLY binary face has invalid vertex count {cnt}.", "malformed face");
                        if (cnt > idxBuf.Length) idxBuf = new int[cnt];
                        for (int k = 0; k < cnt; k++)
                            idxBuf[k] = (int)ReadScalar(br, prop.ValueType, bigEndian);

                        if (p == listPropIdx && cnt >= 3)
                        {
                            int i0 = idxBuf[0];
                            if (i0 >= 0 && i0 < verts.Length)
                            {
                                var v0 = verts[i0];
                                for (int k = 1; k + 1 < cnt; k++)
                                {
                                    int i1 = idxBuf[k], i2 = idxBuf[k + 1];
                                    if (i1 >= 0 && i1 < verts.Length && i2 >= 0 && i2 < verts.Length)
                                    {
                                        var v1 = verts[i1];
                                        var v2 = verts[i2];
                                        if (!v0.IsFinite || !v1.IsFinite || !v2.IsFinite)
                                        {
                                            skippedNonFiniteTris++;
                                            continue;
                                        }
                                        pts.Add(v0);
                                        pts.Add(v1);
                                        pts.Add(v2);
                                    }
                                }
                            }
                        }
                    }
                }
            }
            else
            {
                for (int i = 0; i < elem.Count; i++)
                {
                    foreach (var prop in elem.Properties)
                    {
                        if (prop.IsList)
                        {
                            int cnt = (int)ReadScalar(br, prop.CountType!, bigEndian);
                            for (int k = 0; k < cnt; k++) _ = ReadScalar(br, prop.ValueType, bigEndian);
                        }
                        else
                        {
                            _ = ReadScalar(br, prop.ValueType, bigEndian);
                        }
                    }
                }
            }
        }
    }

    private static int FindProp(PlyElement elem, string name) =>
        elem.Properties.FindIndex(p => !p.IsList && p.Name.Equals(name, StringComparison.OrdinalIgnoreCase));

    private static double ReadScalar(BinaryReader br, string type, bool bigEndian)
    {
        Span<byte> b2 = stackalloc byte[2];
        Span<byte> b4 = stackalloc byte[4];
        Span<byte> b8 = stackalloc byte[8];

        switch (type)
        {
            case "char":
            case "int8":
                return br.ReadSByte();
            case "uchar":
            case "uint8":
                return br.ReadByte();
            case "short":
            case "int16":
                Fill(br, b2);
                return bigEndian ? BinaryPrimitives.ReadInt16BigEndian(b2) : BinaryPrimitives.ReadInt16LittleEndian(b2);
            case "ushort":
            case "uint16":
                Fill(br, b2);
                return bigEndian ? BinaryPrimitives.ReadUInt16BigEndian(b2) : BinaryPrimitives.ReadUInt16LittleEndian(b2);
            case "int":
            case "int32":
                Fill(br, b4);
                return bigEndian ? BinaryPrimitives.ReadInt32BigEndian(b4) : BinaryPrimitives.ReadInt32LittleEndian(b4);
            case "uint":
            case "uint32":
                Fill(br, b4);
                return bigEndian ? BinaryPrimitives.ReadUInt32BigEndian(b4) : BinaryPrimitives.ReadUInt32LittleEndian(b4);
            case "float":
            case "float32":
                Fill(br, b4);
                return bigEndian ? BinaryPrimitives.ReadSingleBigEndian(b4) : BinaryPrimitives.ReadSingleLittleEndian(b4);
            case "double":
            case "float64":
                Fill(br, b8);
                return bigEndian ? BinaryPrimitives.ReadDoubleBigEndian(b8) : BinaryPrimitives.ReadDoubleLittleEndian(b8);
            default:
                throw new MeshFormatException($"Unsupported PLY scalar type '{type}'.", "unsupported ply type");
        }
    }

    private static void Fill(BinaryReader br, Span<byte> dst)
    {
        int read = br.Read(dst);
        if (read != dst.Length)
            throw new MeshFormatException("Unexpected EOF reading binary PLY data.", "truncated ply");
    }
}
