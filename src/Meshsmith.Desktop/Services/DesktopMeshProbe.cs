using Meshsmith.Core.Import;
using Meshsmith.Core.Mesh;

namespace Meshsmith.Desktop.Services;

/// <summary>Compact physical dimensions and triangle count of a loaded source mesh (in millimetres).</summary>
public readonly record struct DesktopMeshInfo(int TriangleCount, double SizeX, double SizeY, double SizeZ);

/// <summary>LOD-capped managed triangle preview of the source mesh for immediate interactive 3D display.</summary>
public sealed record SourcePreviewMesh(
    float[] Positions,
    int[] Indices,
    int OriginalTriangleCount,
    int PreviewTriangleCount);

/// <summary>Full fast-probe payload returned by <see cref="DesktopMeshProbe"/>.</summary>
public sealed record DesktopMeshProbeResult(
    DesktopMeshInfo Info,
    SourcePreviewMesh? Preview,
    string SourceFormat,
    double AppliedScale,
    string UnitNote,
    IReadOnlyList<string> ImportWarnings,
    MeshUnitAdvisory? UnitAdvisory);

public interface IDesktopMeshProbe
{
    DesktopMeshProbeResult Probe(
        string path,
        InputUnitMode unitMode = InputUnitMode.Auto,
        CancellationToken cancellationToken = default);
}

/// <summary>Fast managed mesh reader using <see cref="MeshReaderRegistry.Read"/> returning bounds,
/// triangle count, format, applied scale, LOD-capped source preview (&lt;= 120k tris), and
/// non-blocking <see cref="MeshUnitAdvisor"/> guidance.</summary>
public sealed class DesktopMeshProbe : IDesktopMeshProbe
{
    public const int MaxPreviewTriangles = 120_000;

    public DesktopMeshProbeResult Probe(
        string path,
        InputUnitMode unitMode = InputUnitMode.Auto,
        CancellationToken cancellationToken = default)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(path);
        cancellationToken.ThrowIfCancellationRequested();

        var options = new MeshReadOptions
        {
            UnitMode = unitMode,
            TreatNumbersAsMillimetres = unitMode.ToTreatAsMillimetres()
        };

        var read = MeshReaderRegistry.Read(path, options, byteProgress: null, cancellationToken);
        var (info, preview) = BuildGeometrySummary(read.Soup, cancellationToken);
        var advisory = MeshUnitAdvisor.Analyze(
            info.TriangleCount,
            info.SizeX,
            info.SizeY,
            info.SizeZ,
            read.Format,
            unitMode);

        return new DesktopMeshProbeResult(
            Info: info,
            Preview: preview,
            SourceFormat: read.Format,
            AppliedScale: read.AppliedScale,
            UnitNote: read.UnitNote,
            ImportWarnings: read.Warnings,
            UnitAdvisory: advisory);
    }

    public static (DesktopMeshInfo Info, SourcePreviewMesh? Preview) BuildGeometrySummary(
        TriangleSoup soup,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(soup);
        var pts = soup.Points;
        int triCount = pts.Length / 3;
        if (triCount == 0)
            return (new DesktopMeshInfo(0, 0, 0, 0), null);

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
            return (new DesktopMeshInfo(0, 0, 0, 0), null);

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

        var info = new DesktopMeshInfo(triCount, maxX - minX, maxY - minY, maxZ - minZ);
        var preview = dstTri > 0 ? new SourcePreviewMesh(positions, indices, triCount, dstTri) : null;
        return (info, preview);
    }
}
