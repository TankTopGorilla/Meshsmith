using System.IO;
using System.Windows;
using Meshsmith.Core.Import;
using Meshsmith.Core.Mesh;
using Microsoft.Win32;

namespace Meshsmith.App.Services;

public interface IFileDialogService
{
    string? PickStl();
    string? PickSave(string filter, string suggestedName, string? initialDirectory = null);
    string? PickFolder(string? initialDirectory);
}

public sealed class WpfFileDialogService : IFileDialogService
{
    /// <summary>Exactly what <see cref="MeshReaderRegistry"/> can open, in the order it tries the
    /// readers, so the dialog never offers a format the program would refuse. The first entry is the
    /// default: every existing project is an STL, and a grouped pattern keeps >1 format on one line.</summary>
    public const string MeshFilter =
        "Mesh files (*.stl;*.obj;*.ply;*.glb;*.gltf;*.fbx;*.3mf)|*.stl;*.obj;*.ply;*.glb;*.gltf;*.fbx;*.3mf|" +
        "STL meshes (*.stl)|*.stl|" +
        "OBJ meshes (*.obj)|*.obj|" +
        "PLY scans (*.ply)|*.ply|" +
        "glTF scenes (*.glb;*.gltf)|*.glb;*.gltf|" +
        "FBX meshes (*.fbx)|*.fbx|" +
        "3MF manufacturing files (*.3mf)|*.3mf|" +
        "All files (*.*)|*.*";

    private readonly Window _owner;

    public WpfFileDialogService(Window owner) => _owner = owner;

    public string? PickStl()
    {
        var dialog = new OpenFileDialog
        {
            Title = "Open mesh",
            Filter = MeshFilter,
            CheckFileExists = true
        };
        return dialog.ShowDialog(_owner) == true ? dialog.FileName : null;
    }

    public string? PickSave(string filter, string suggestedName, string? initialDirectory = null)
    {
        var dialog = new SaveFileDialog
        {
            Title = "Export",
            Filter = filter,
            FileName = suggestedName,
            OverwritePrompt = true
        };
        if (!string.IsNullOrWhiteSpace(initialDirectory) && Directory.Exists(initialDirectory))
            dialog.InitialDirectory = initialDirectory;

        return dialog.ShowDialog(_owner) == true ? dialog.FileName : null;
    }

    public string? PickFolder(string? initialDirectory)
    {
        var dialog = new OpenFolderDialog { Title = "Choose a default output folder" };
        if (!string.IsNullOrWhiteSpace(initialDirectory) && Directory.Exists(initialDirectory))
            dialog.InitialDirectory = initialDirectory;

        return dialog.ShowDialog(_owner) == true ? dialog.FolderName : null;
    }
}

/// <summary>Cheap facts about a mesh, read before any conversion starts. The file may be any format
/// the registry can open; the probe does not care which, it only wants triangles and bounds.</summary>
public readonly record struct MeshInfo(int TriangleCount, double SizeX, double SizeY, double SizeZ);

/// <summary>Lightweight preview geometry produced during the initial probe so the viewport
/// displays the source mesh immediately without reading or welding the file a second time.</summary>
public sealed record SourcePreviewMesh(
    float[] Positions,
    int[] Indices,
    int OriginalTriangleCount,
    int PreviewTriangleCount);

public readonly record struct MeshProbeResult(
    MeshInfo Info,
    SourcePreviewMesh? Preview = null,
    string SourceFormat = "",
    double AppliedScale = 1.0);

public interface IMeshProbe
{
    MeshInfo Describe(string path);

    MeshProbeResult Probe(string path, MeshReadOptions? options = null,
                          CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        return new MeshProbeResult(Describe(path), null, InferFormatFromExtension(path), 1.0);
    }

    internal static string InferFormatFromExtension(string? path)
    {
        string ext = string.IsNullOrWhiteSpace(path) ? "" : Path.GetExtension(path).ToLowerInvariant();
        return ext switch
        {
            ".stl" => "STL",
            ".obj" => "OBJ",
            ".ply" => "PLY",
            ".glb" => "GLB",
            ".gltf" => "glTF",
            ".fbx" => "FBX",
            ".3mf" => "3MF",
            _ => ""
        };
    }
}

public sealed class MeshProbe : IMeshProbe
{
    /// <summary>Caps WPF source-mesh preview triangles so 1M+ triangle 3D scans open smoothly
    /// without freezing Media3D while the full-resolution mesh is still sent to the worker.</summary>
    public const int MaxPreviewTriangles = 120_000;

    public MeshInfo Describe(string path) => Probe(path).Info;

    public MeshProbeResult Probe(string path, MeshReadOptions? options = null,
                                 CancellationToken cancellationToken = default)
    {
        // One seam for every format: the registry decides what the file is (extension, then
        // signature) and returns a triangle soup already in millimetres. No welding runs here -
        // bounds and LOD preview are computed directly from the soup in a single cancellable pass.
        var read = MeshReaderRegistry.Read(path, options ?? new MeshReadOptions(),
                                           byteProgress: null, cancellationToken);
        return BuildProbeResult(read.Soup, cancellationToken) with
        {
            SourceFormat = read.Format,
            AppliedScale = read.AppliedScale
        };
    }

    public static MeshProbeResult BuildProbeResult(TriangleSoup soup, CancellationToken cancellationToken = default)
    {
        var pts = soup.Points;
        int triCount = pts.Length / 3;
        if (triCount == 0)
            return new MeshProbeResult(new MeshInfo(0, 0, 0, 0), null);

        double minX = double.MaxValue, minY = double.MaxValue, minZ = double.MaxValue;
        double maxX = double.MinValue, maxY = double.MinValue, maxZ = double.MinValue;
        bool anyFinite = false;

        int pointCount = triCount * 3;
        for (int i = 0; i < pointCount; i++)
        {
            if ((i & 0xFFFF) == 0) cancellationToken.ThrowIfCancellationRequested();
            var p = pts[i];
            if (!p.IsFinite) continue;
            anyFinite = true;
            if (p.X < minX) minX = p.X; if (p.X > maxX) maxX = p.X;
            if (p.Y < minY) minY = p.Y; if (p.Y > maxY) maxY = p.Y;
            if (p.Z < minZ) minZ = p.Z; if (p.Z > maxZ) maxZ = p.Z;
        }

        if (!anyFinite)
            return new MeshProbeResult(new MeshInfo(0, 0, 0, 0), null);

        int stride = triCount <= MaxPreviewTriangles
            ? 1
            : (int)Math.Ceiling((double)triCount / MaxPreviewTriangles);
        int previewTris = (triCount + stride - 1) / stride;

        var positions = new float[previewTris * 9];
        var indices = new int[previewTris * 3];

        int dstTri = 0;
        for (int t = 0; t < triCount; t += stride)
        {
            if ((dstTri & 0x3FFF) == 0) cancellationToken.ThrowIfCancellationRequested();
            int srcBase = t * 3;

            var a = pts[srcBase];
            var b = pts[srcBase + 1];
            var c = pts[srcBase + 2];
            if (!a.IsFinite || !b.IsFinite || !c.IsFinite) continue;

            int posBase = dstTri * 9;
            int idxBase = dstTri * 3;

            positions[posBase + 0] = (float)a.X; positions[posBase + 1] = (float)a.Y; positions[posBase + 2] = (float)a.Z;
            positions[posBase + 3] = (float)b.X; positions[posBase + 4] = (float)b.Y; positions[posBase + 5] = (float)b.Z;
            positions[posBase + 6] = (float)c.X; positions[posBase + 7] = (float)c.Y; positions[posBase + 8] = (float)c.Z;

            indices[idxBase + 0] = idxBase;
            indices[idxBase + 1] = idxBase + 1;
            indices[idxBase + 2] = idxBase + 2;
            dstTri++;
        }

        if (dstTri < previewTris)
        {
            Array.Resize(ref positions, dstTri * 9);
            Array.Resize(ref indices, dstTri * 3);
        }

        var info = new MeshInfo(triCount, maxX - minX, maxY - minY, maxZ - minZ);
        var preview = dstTri > 0 ? new SourcePreviewMesh(positions, indices, triCount, dstTri) : null;
        return new MeshProbeResult(info, preview);
    }
}
