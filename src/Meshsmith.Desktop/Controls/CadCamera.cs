using Meshsmith.Core.Report;
using Meshsmith.Desktop.Services;

namespace Meshsmith.Desktop.Controls;

public enum CadDisplayMode
{
    Solid = 0,
    SourceMesh = 1,
    DeviationHeatmap = 2,
    ZebraStripes = 3,
    MeanCurvature = 4
}

public readonly record struct CadBounds3D(
    double MinX, double MinY, double MinZ,
    double MaxX, double MaxY, double MaxZ)
{
    public bool IsValid =>
        double.IsFinite(MinX) && double.IsFinite(MaxX) && MaxX >= MinX &&
        double.IsFinite(MinY) && double.IsFinite(MaxY) && MaxY >= MinY &&
        double.IsFinite(MinZ) && double.IsFinite(MaxZ) && MaxZ >= MinZ;

    public double CenterX => 0.5 * (MinX + MaxX);
    public double CenterY => 0.5 * (MinY + MaxY);
    public double CenterZ => 0.5 * (MinZ + MaxZ);

    public double SizeX => Math.Max(0.0, MaxX - MinX);
    public double SizeY => Math.Max(0.0, MaxY - MinY);
    public double SizeZ => Math.Max(0.0, MaxZ - MinZ);

    public double Diagonal
    {
        get
        {
            double dx = SizeX, dy = SizeY, dz = SizeZ;
            double d = Math.Sqrt(dx * dx + dy * dy + dz * dz);
            return double.IsFinite(d) ? d : 0.0;
        }
    }

    public static CadBounds3D Empty => new(
        double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity,
        double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity);
}

/// <summary>Orbit/pan/zoom camera supporting both perspective and orthographic CAD projection.</summary>
public sealed class CadCamera
{
    public double YawDeg { get; set; } = 38.0;
    public double PitchDeg { get; set; } = 26.0;
    public double Distance { get; set; } = 200.0;
    public double TargetX { get; set; }
    public double TargetY { get; set; }
    public double TargetZ { get; set; }
    public double PanX { get; set; }
    public double PanY { get; set; }
    public bool IsOrthographic { get; set; }

    public CadCamera Clone() => new()
    {
        YawDeg = YawDeg,
        PitchDeg = PitchDeg,
        Distance = Distance,
        TargetX = TargetX,
        TargetY = TargetY,
        TargetZ = TargetZ,
        PanX = PanX,
        PanY = PanY,
        IsOrthographic = IsOrthographic
    };

    public void Orbit(double deltaPixelsX, double deltaPixelsY)
    {
        YawDeg = (YawDeg - deltaPixelsX * 0.45) % 360.0;
        PitchDeg = Math.Clamp(PitchDeg + deltaPixelsY * 0.45, -89.0, 89.0);
    }

    public void Zoom(double factor)
    {
        if (!double.IsFinite(factor) || factor <= 0.0) return;
        Distance = Math.Clamp(Distance * factor, 0.05, 1_000_000.0);
    }

    public void Pan(double deltaPixelsX, double deltaPixelsY, int viewportHeight)
    {
        double worldSpan = 2.0 * Distance * Math.Tan(19.0 * Math.PI / 180.0);
        double scale = worldSpan / Math.Max(viewportHeight, 1);
        PanX -= deltaPixelsX * scale;
        PanY += deltaPixelsY * scale;
    }

    public void SetIso()
    {
        YawDeg = 38.0;
        PitchDeg = 26.0;
        PanX = 0.0;
        PanY = 0.0;
    }

    public void SetFront()
    {
        YawDeg = -90.0;
        PitchDeg = 0.0;
        PanX = 0.0;
        PanY = 0.0;
    }

    public void SetTop()
    {
        YawDeg = -90.0;
        PitchDeg = 88.5;
        PanX = 0.0;
        PanY = 0.0;
    }

    public void SetRight()
    {
        YawDeg = 0.0;
        PitchDeg = 0.0;
        PanX = 0.0;
        PanY = 0.0;
    }

    public void FitToBounds(CadBounds3D bounds, bool resetOrientation = true)
    {
        if (!bounds.IsValid)
        {
            TargetX = 0.0;
            TargetY = 0.0;
            TargetZ = 0.0;
            Distance = 200.0;
            if (resetOrientation) SetIso();
            return;
        }

        TargetX = bounds.CenterX;
        TargetY = bounds.CenterY;
        TargetZ = bounds.CenterZ;
        PanX = 0.0;
        PanY = 0.0;

        double radius = Math.Max(bounds.Diagonal * 0.5, 1e-3);
        double halfFovRad = 19.0 * Math.PI / 180.0;
        Distance = Math.Clamp(radius / Math.Sin(halfFovRad) * 1.18, 0.1, 500_000.0);
        if (resetOrientation)
            SetIso();
    }
}

public sealed record CadRenderOptions(
    CadDisplayMode DisplayMode = CadDisplayMode.Solid,
    bool ShowBoundaryEdges = true,
    bool ShowIsoCurves = false,
    bool ShowGrid = true,
    bool ShowAxes = true,
    double DeviationScaleMm = 0.0);

public sealed record CadRenderResult(
    int Width,
    int Height,
    byte[] BgraPixels,
    int ShadedPixelCount,
    int EdgePixelCount,
    int IsoPixelCount,
    double EffectiveDeviationScaleMm);

/// <summary>Prepared renderable bucket with guaranteed unit-length smooth vertex normals.</summary>
public sealed class PreparedPreviewBucket
{
    public PreviewSurfaceKind Kind { get; }
    public float[] Positions { get; }
    public int[] Indices { get; }
    public float[] Normals { get; }
    public float[]? MeanCurvature { get; }
    public float[]? SignedDeviation { get; }

    public PreparedPreviewBucket(
        PreviewSurfaceKind kind,
        float[] positions,
        int[] indices,
        float[] normals,
        float[]? meanCurvature,
        float[]? signedDeviation)
    {
        Kind = kind;
        Positions = positions;
        Indices = indices;
        Normals = normals;
        MeanCurvature = meanCurvature;
        SignedDeviation = signedDeviation;
    }
}

/// <summary>Precomputed pure-managed CAD + source scene ready for fast software rasterization.</summary>
public sealed class CadSceneData
{
    public PreviewMeshData? CadPreview { get; }
    public SourcePreviewMesh? SourceMesh { get; }
    public IReadOnlyList<PreparedPreviewBucket> PreparedBuckets { get; }
    public CadBounds3D Bounds { get; }
    public double CurvatureScale { get; }
    public double DeviationScaleMm { get; }
    public bool HasCadGeometry => PreparedBuckets.Count > 0;
    public bool HasSourceGeometry => SourceMesh is { Indices.Length: >= 3, Positions.Length: >= 9 };
    public bool HasCurvatureData { get; }
    public bool HasDeviationData { get; }
    public bool HasIsoCurves => CadPreview?.IsoSegments is { Length: >= 6 };
    public bool HasBoundaryEdges => CadPreview?.EdgeSegments is { Length: >= 6 };

    public CadSceneData(PreviewMeshData? cadPreview, SourcePreviewMesh? sourceMesh)
    {
        CadPreview = cadPreview;
        SourceMesh = sourceMesh;

        var buckets = new List<PreparedPreviewBucket>();
        double minX = double.PositiveInfinity, minY = double.PositiveInfinity, minZ = double.PositiveInfinity;
        double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity, maxZ = double.NegativeInfinity;
        var absCurv = new List<double>();
        var absDev = new List<double>();
        bool hasCurv = false;
        bool hasDev = false;

        if (cadPreview is not null)
        {
            foreach (var bucket in cadPreview.Buckets)
            {
                if (bucket.Positions.Length < 9 || bucket.Indices.Length < 3) continue;

                float[] normals = ResolveSmoothNormals(bucket.Positions, bucket.Indices, bucket.Normals);
                buckets.Add(new PreparedPreviewBucket(
                    bucket.Kind,
                    bucket.Positions,
                    bucket.Indices,
                    normals,
                    bucket.MeanCurvature,
                    bucket.SignedDeviation));

                AccumulateBounds(bucket.Positions, ref minX, ref minY, ref minZ, ref maxX, ref maxY, ref maxZ);

                if (bucket.MeanCurvature is { Length: > 0 } mc && mc.Length == bucket.Positions.Length / 3)
                {
                    hasCurv = true;
                    for (int i = 0; i < mc.Length; i++)
                    {
                        if (float.IsFinite(mc[i]))
                            absCurv.Add(Math.Abs(mc[i]));
                    }
                }

                if (bucket.SignedDeviation is { Length: > 0 } sd && sd.Length == bucket.Positions.Length / 3)
                {
                    hasDev = true;
                    for (int i = 0; i < sd.Length; i++)
                    {
                        if (float.IsFinite(sd[i]))
                            absDev.Add(Math.Abs(sd[i]));
                    }
                }
            }
        }

        if (buckets.Count == 0 && sourceMesh is { Positions.Length: >= 9 })
            AccumulateBounds(sourceMesh.Positions, ref minX, ref minY, ref minZ, ref maxX, ref maxY, ref maxZ);

        PreparedBuckets = buckets;
        Bounds = double.IsFinite(minX)
            ? new CadBounds3D(minX, minY, minZ, maxX, maxY, maxZ)
            : CadBounds3D.Empty;
        HasCurvatureData = hasCurv;
        HasDeviationData = hasDev;

        CurvatureScale = ComputeP95(absCurv, fallbackMin: 1e-4);

        double vertexP95 = ComputeP95(absDev, fallbackMin: 0.0);
        if (cadPreview?.DeviationSummary is { } summary)
        {
            double tolPart = float.IsFinite(summary.ToleranceMm) && summary.ToleranceMm > 0f
                ? summary.ToleranceMm * 2.0
                : 0.0;
            double p95Part = float.IsFinite(summary.P95Mm) && summary.P95Mm > 0f
                ? summary.P95Mm
                : vertexP95;
            DeviationScaleMm = Math.Max(Math.Max(tolPart, p95Part), 1e-4);
        }
        else
        {
            DeviationScaleMm = Math.Max(vertexP95, 1e-4);
        }
    }

    private static double ComputeP95(List<double> values, double fallbackMin)
    {
        if (values.Count == 0) return fallbackMin;
        values.Sort();
        int idx = Math.Clamp((int)Math.Floor(0.95 * (values.Count - 1)), 0, values.Count - 1);
        return Math.Max(values[idx], fallbackMin);
    }

    private static void AccumulateBounds(
        float[] positions,
        ref double minX, ref double minY, ref double minZ,
        ref double maxX, ref double maxY, ref double maxZ)
    {
        for (int i = 0; i + 2 < positions.Length; i += 3)
        {
            float x = positions[i];
            float y = positions[i + 1];
            float z = positions[i + 2];
            if (!float.IsFinite(x) || !float.IsFinite(y) || !float.IsFinite(z)) continue;
            if (x < minX) minX = x; if (x > maxX) maxX = x;
            if (y < minY) minY = y; if (y > maxY) maxY = y;
            if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
        }
    }

    private static float[] ResolveSmoothNormals(float[] positions, int[] indices, float[]? provided)
    {
        int vertexCount = positions.Length / 3;
        var result = new float[vertexCount * 3];

        if (provided is not null && provided.Length == positions.Length)
        {
            for (int v = 0; v < vertexCount; v++)
            {
                int o = v * 3;
                double nx = provided[o], ny = provided[o + 1], nz = provided[o + 2];
                double len = Math.Sqrt(nx * nx + ny * ny + nz * nz);
                if (double.IsFinite(len) && len > 1e-9)
                {
                    result[o] = (float)(nx / len);
                    result[o + 1] = (float)(ny / len);
                    result[o + 2] = (float)(nz / len);
                }
                else
                {
                    result[o + 2] = 1f;
                }
            }
            return result;
        }

        var accum = new double[vertexCount * 3];
        for (int t = 0; t + 2 < indices.Length; t += 3)
        {
            int a = indices[t];
            int b = indices[t + 1];
            int c = indices[t + 2];
            if ((uint)a >= (uint)vertexCount || (uint)b >= (uint)vertexCount || (uint)c >= (uint)vertexCount)
                continue;

            int pa = a * 3, pb = b * 3, pc = c * 3;
            double abx = positions[pb] - positions[pa];
            double aby = positions[pb + 1] - positions[pa + 1];
            double abz = positions[pb + 2] - positions[pa + 2];
            double acx = positions[pc] - positions[pa];
            double acy = positions[pc + 1] - positions[pa + 1];
            double acz = positions[pc + 2] - positions[pa + 2];

            double nx = aby * acz - abz * acy;
            double ny = abz * acx - abx * acz;
            double nz = abx * acy - aby * acx;
            if (!double.IsFinite(nx) || !double.IsFinite(ny) || !double.IsFinite(nz)) continue;

            accum[pa] += nx; accum[pa + 1] += ny; accum[pa + 2] += nz;
            accum[pb] += nx; accum[pb + 1] += ny; accum[pb + 2] += nz;
            accum[pc] += nx; accum[pc + 1] += ny; accum[pc + 2] += nz;
        }

        for (int v = 0; v < vertexCount; v++)
        {
            int o = v * 3;
            double nx = accum[o], ny = accum[o + 1], nz = accum[o + 2];
            double len = Math.Sqrt(nx * nx + ny * ny + nz * nz);
            if (double.IsFinite(len) && len > 1e-12)
            {
                result[o] = (float)(nx / len);
                result[o + 1] = (float)(ny / len);
                result[o + 2] = (float)(nz / len);
            }
            else
            {
                result[o + 2] = 1f;
            }
        }

        return result;
    }
}
