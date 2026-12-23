using System.Runtime.InteropServices;

namespace Meshsmith.Core.Report;

/// <summary>Surface kind tags carried by <c>part-preview.bin</c>. Kept pure-managed so the WPF
/// process can colour B-Rep faces without loading OCCT.</summary>
public enum PreviewSurfaceKind : byte
{
    Plane = 0,
    Cylinder = 1,
    Cone = 2,
    Torus = 3,
    Sphere = 4,
    Nurbs = 5,
    Faceted = 6
}

/// <summary>One material bucket of pre-tessellated triangles (positions as x,y,z float triples),
/// optionally carrying analytical vertex normals (x,y,z float triples) and signed mean curvature
/// per vertex.</summary>
public sealed record PreviewSurfaceBucket(
    PreviewSurfaceKind Kind,
    float[] Positions,
    int[] Indices,
    float[]? Normals = null,
    float[]? MeanCurvature = null);

/// <summary>Complete worker-tessellated CAD preview: shaded surface buckets, topological CAD
/// boundary edge segments (pairs of x,y,z float triples), and optional NURBS U/V isoparametric
/// curve segments (pairs of x,y,z float triples).</summary>
public sealed record PreviewMeshData(
    IReadOnlyList<PreviewSurfaceBucket> Buckets,
    float[] EdgeSegments,
    float[]? IsoSegments = null);

/// <summary>Pure-managed binary reader and writer for <c>part-preview.bin</c> (zero OCCT dependency).</summary>
public static class PreviewMeshCodec
{
    private const uint Magic = 0x5048534D; // 'M','S','H','P' in little-endian
    private const int Version1 = 1;
    public const int CurrentVersion = 2;

    public static void Write(string path, PreviewMeshData data)
    {
        var dir = Path.GetDirectoryName(path);
        if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);

        using var stream = new FileStream(path, FileMode.Create, FileAccess.Write, FileShare.None, 65536);
        using var writer = new BinaryWriter(stream);

        writer.Write(Magic);
        writer.Write(CurrentVersion);
        writer.Write(data.Buckets.Count);

        foreach (var bucket in data.Buckets)
        {
            if (bucket.Positions.Length % 3 != 0)
                throw new ArgumentException("Bucket positions length must be a multiple of 3.");

            int vertexCount = bucket.Positions.Length / 3;
            bool hasNormals = bucket.Normals is not null;
            if (hasNormals && bucket.Normals!.Length != bucket.Positions.Length)
                throw new ArgumentException("Bucket normals length must match positions length.");

            bool hasCurvature = bucket.MeanCurvature is not null;
            if (hasCurvature && bucket.MeanCurvature!.Length != vertexCount)
                throw new ArgumentException("Bucket mean curvature length must match vertex count.");

            writer.Write((byte)bucket.Kind);
            writer.Write(vertexCount);
            WriteFloatArray(writer, bucket.Positions);
            writer.Write(hasNormals ? (byte)1 : (byte)0);
            if (hasNormals) WriteFloatArray(writer, bucket.Normals!);
            writer.Write(hasCurvature ? (byte)1 : (byte)0);
            if (hasCurvature) WriteFloatArray(writer, bucket.MeanCurvature!);
            writer.Write(bucket.Indices.Length);
            WriteIntArray(writer, bucket.Indices);
        }

        if (data.EdgeSegments.Length % 6 != 0)
            throw new ArgumentException("EdgeSegments length must be a multiple of 6.");

        writer.Write(data.EdgeSegments.Length / 3);
        WriteFloatArray(writer, data.EdgeSegments);

        var isoSegments = data.IsoSegments ?? Array.Empty<float>();
        if (isoSegments.Length % 6 != 0)
            throw new ArgumentException("IsoSegments length must be a multiple of 6.");

        writer.Write(isoSegments.Length / 3);
        WriteFloatArray(writer, isoSegments);
    }

    public static PreviewMeshData Read(string path)
    {
        using var stream = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read, 65536);
        using var reader = new BinaryReader(stream);

        uint magic = reader.ReadUInt32();
        if (magic != Magic)
            throw new InvalidDataException($"Invalid preview mesh header in '{Path.GetFileName(path)}'.");

        int version = reader.ReadInt32();
        if (version != Version1 && version != CurrentVersion)
            throw new InvalidDataException($"Unsupported preview mesh version {version}.");

        int bucketCount = reader.ReadInt32();
        if (bucketCount < 0 || bucketCount > 64)
            throw new InvalidDataException($"Invalid preview bucket count {bucketCount}.");

        var buckets = new List<PreviewSurfaceBucket>(bucketCount);
        for (int b = 0; b < bucketCount; b++)
        {
            var kind = (PreviewSurfaceKind)reader.ReadByte();
            int vertexCount = reader.ReadInt32();
            if (vertexCount < 0 || vertexCount > 50_000_000)
                throw new InvalidDataException($"Invalid vertex count {vertexCount}.");

            var positions = ReadFloatArray(reader, checked(vertexCount * 3));
            float[]? normals = null;
            float[]? meanCurvature = null;

            if (version >= 2)
            {
                byte hasNormals = reader.ReadByte();
                if (hasNormals > 1)
                    throw new InvalidDataException($"Invalid normals flag {hasNormals}.");
                if (hasNormals == 1)
                    normals = ReadFloatArray(reader, checked(vertexCount * 3));

                byte hasCurvature = reader.ReadByte();
                if (hasCurvature > 1)
                    throw new InvalidDataException($"Invalid curvature flag {hasCurvature}.");
                if (hasCurvature == 1)
                    meanCurvature = ReadFloatArray(reader, vertexCount);
            }

            int indexCount = reader.ReadInt32();
            if (indexCount < 0 || indexCount > 150_000_000)
                throw new InvalidDataException($"Invalid index count {indexCount}.");

            var indices = ReadIntArray(reader, indexCount);
            buckets.Add(new PreviewSurfaceBucket(kind, positions, indices, normals, meanCurvature));
        }

        int edgePointCount = reader.ReadInt32();
        if (edgePointCount < 0 || (edgePointCount & 1) != 0 || edgePointCount > 50_000_000)
            throw new InvalidDataException($"Invalid edge point count {edgePointCount}.");

        var edges = ReadFloatArray(reader, checked(edgePointCount * 3));

        float[] isoSegments = Array.Empty<float>();
        if (version >= 2)
        {
            int isoPointCount = reader.ReadInt32();
            if (isoPointCount < 0 || (isoPointCount & 1) != 0 || isoPointCount > 50_000_000)
                throw new InvalidDataException($"Invalid iso point count {isoPointCount}.");

            isoSegments = ReadFloatArray(reader, checked(isoPointCount * 3));
        }

        return new PreviewMeshData(buckets, edges, isoSegments);
    }

    private static void WriteFloatArray(BinaryWriter writer, float[] values)
    {
        if (values.Length == 0) return;
        writer.Write(MemoryMarshal.AsBytes(values.AsSpan()));
    }

    private static void WriteIntArray(BinaryWriter writer, int[] values)
    {
        if (values.Length == 0) return;
        writer.Write(MemoryMarshal.AsBytes(values.AsSpan()));
    }

    private static float[] ReadFloatArray(BinaryReader reader, int count)
    {
        if (count == 0) return Array.Empty<float>();
        var result = new float[count];
        var bytes = MemoryMarshal.AsBytes(result.AsSpan());
        reader.BaseStream.ReadExactly(bytes);
        return result;
    }

    private static int[] ReadIntArray(BinaryReader reader, int count)
    {
        if (count == 0) return Array.Empty<int>();
        var result = new int[count];
        var bytes = MemoryMarshal.AsBytes(result.AsSpan());
        reader.BaseStream.ReadExactly(bytes);
        return result;
    }
}
