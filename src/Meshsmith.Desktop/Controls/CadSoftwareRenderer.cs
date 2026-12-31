using System.Numerics;
using Meshsmith.Core.Report;

namespace Meshsmith.Desktop.Controls;

/// <summary>Pure-C# cross-platform z-buffered 3D CAD software rasterizer outputting BGRA8888 pixels.
/// Supports all CAD inspection modes (Solid surface categories, Before/After Source Mesh, CAD Boundary
/// Edges, NURBS Iso-Curves, Mean Curvature Map, ±mm Deviation Heatmap, and 12-Band View-Dependent
/// Zebra Reflection Stripes) with zero GPU driver or OpenGL/DirectX fragility.</summary>
public static class CadSoftwareRenderer
{
    // Exact dark CAD surface palette matching Themes/CadTokens.axaml.
    private static readonly (byte R, byte G, byte B) ColorPlane = (0x60, 0xA5, 0xFA);
    private static readonly (byte R, byte G, byte B) ColorCylinder = (0x34, 0xD3, 0x99);
    private static readonly (byte R, byte G, byte B) ColorCone = (0xFB, 0xBF, 0x24);
    private static readonly (byte R, byte G, byte B) ColorTorus = (0xA7, 0x8B, 0xFA);
    private static readonly (byte R, byte G, byte B) ColorSphere = (0xF4, 0x72, 0xB6);
    private static readonly (byte R, byte G, byte B) ColorNurbs = (0x22, 0xD3, 0xEE);
    private static readonly (byte R, byte G, byte B) ColorFaceted = (0x94, 0xA3, 0xB8);
    private static readonly (byte R, byte G, byte B) ColorSourceSteel = (0x8B, 0x98, 0xA8);

    private static readonly Vector3 KeyLightDir = Vector3.Normalize(new Vector3(0.42f, -0.58f, 0.70f));
    private static readonly Vector3 FillLightDir = Vector3.Normalize(new Vector3(-0.65f, 0.45f, 0.35f));
    private static readonly Vector3 RimLightDir = Vector3.Normalize(new Vector3(0.15f, 0.75f, -0.55f));
    private static readonly Vector3 ZebraAxis = Vector3.Normalize(new Vector3(0.28f, -0.35f, 0.89f));

    private readonly struct CameraFrame
    {
        public readonly Vector3 Eye;
        public readonly Vector3 Right;
        public readonly Vector3 Up;
        public readonly Vector3 Forward;
        public readonly float Focal;
        public readonly float OrthoScale;
        public readonly float HalfW;
        public readonly float HalfH;
        public readonly float NearZ;
        public readonly bool IsOrthographic;

        public CameraFrame(CadCamera camera, int width, int height)
        {
            double yaw = camera.YawDeg * (Math.PI / 180.0);
            double pitch = Math.Clamp(camera.PitchDeg, -89.0, 89.0) * (Math.PI / 180.0);

            double cp = Math.Cos(pitch);
            var dirToEye = new Vector3(
                (float)(cp * Math.Cos(yaw)),
                (float)(cp * Math.Sin(yaw)),
                (float)Math.Sin(pitch));

            Forward = Vector3.Normalize(-dirToEye);
            var worldUp = Vector3.UnitZ;
            var r = Vector3.Cross(Forward, worldUp);
            Right = r.LengthSquared() > 1e-10f ? Vector3.Normalize(r) : Vector3.UnitX;
            Up = Vector3.Normalize(Vector3.Cross(Right, Forward));

            var target = new Vector3((float)camera.TargetX, (float)camera.TargetY, (float)camera.TargetZ)
                         + Right * (float)camera.PanX
                         + Up * (float)camera.PanY;

            float dist = (float)Math.Clamp(camera.Distance, 0.05, 1_000_000.0);
            Eye = target + dirToEye * dist;

            HalfW = width * 0.5f;
            HalfH = height * 0.5f;
            const float halfFovRad = 19.0f * (MathF.PI / 180.0f);
            float tanHalf = MathF.Tan(halfFovRad);
            Focal = HalfH / tanHalf;
            float orthoHeight = MathF.Max(2.0f * dist * tanHalf, 1e-5f);
            OrthoScale = height / orthoHeight;
            NearZ = MathF.Max(dist * 0.002f, 1e-4f);
            IsOrthographic = camera.IsOrthographic;
        }

        public float ViewZ(Vector3 world) => Vector3.Dot(world - Eye, Forward);

        public bool Project(Vector3 world, out float sx, out float sy, out float depth)
        {
            var d = world - Eye;
            float vx = Vector3.Dot(d, Right);
            float vy = Vector3.Dot(d, Up);
            float vz = Vector3.Dot(d, Forward);

            if (IsOrthographic)
            {
                sx = HalfW + vx * OrthoScale;
                sy = HalfH - vy * OrthoScale;
                depth = vz;
                return float.IsFinite(sx) && float.IsFinite(sy) && float.IsFinite(depth);
            }

            if (vz <= NearZ)
            {
                sx = sy = depth = 0f;
                return false;
            }

            float invZ = 1.0f / vz;
            sx = HalfW + vx * invZ * Focal;
            sy = HalfH - vy * invZ * Focal;
            depth = vz;
            return float.IsFinite(sx) && float.IsFinite(sy) && float.IsFinite(depth);
        }

        public bool ProjectClipped(Vector3 world, out float sx, out float sy, out float depth)
        {
            var d = world - Eye;
            float vx = Vector3.Dot(d, Right);
            float vy = Vector3.Dot(d, Up);
            float vz = Vector3.Dot(d, Forward);

            if (IsOrthographic)
            {
                sx = HalfW + vx * OrthoScale;
                sy = HalfH - vy * OrthoScale;
                depth = vz;
                return float.IsFinite(sx) && float.IsFinite(sy) && float.IsFinite(depth);
            }

            if (vz <= NearZ * 0.5f)
            {
                sx = sy = depth = 0f;
                return false;
            }

            float safeZ = MathF.Max(vz, NearZ);
            float invZ = 1.0f / safeZ;
            sx = HalfW + vx * invZ * Focal;
            sy = HalfH - vy * invZ * Focal;
            depth = safeZ;
            return float.IsFinite(sx) && float.IsFinite(sy) && float.IsFinite(depth);
        }
    }

    private readonly struct ClipVertex
    {
        public readonly Vector3 Pos;
        public readonly Vector3 Normal;
        public readonly float Scalar;
        public readonly float Vz;

        public ClipVertex(Vector3 pos, Vector3 normal, float scalar, float vz)
        {
            Pos = pos;
            Normal = normal;
            Scalar = scalar;
            Vz = vz;
        }
    }

    private static ClipVertex LerpClipVertex(ClipVertex a, ClipVertex b, float clipZ)
    {
        float denom = b.Vz - a.Vz;
        float t = MathF.Abs(denom) > 1e-12f ? Math.Clamp((clipZ - a.Vz) / denom, 0f, 1f) : 0f;
        return new ClipVertex(
            Vector3.Lerp(a.Pos, b.Pos, t),
            Vector3.Lerp(a.Normal, b.Normal, t),
            a.Scalar + (b.Scalar - a.Scalar) * t,
            clipZ);
    }

    private static int ClipTriangleAgainstNearPlane(
        CameraFrame frame,
        ClipVertex v0,
        ClipVertex v1,
        ClipVertex v2,
        out ClipVertex t0a, out ClipVertex t0b, out ClipVertex t0c,
        out ClipVertex t1a, out ClipVertex t1b, out ClipVertex t1c)
    {
        t1a = default;
        t1b = default;
        t1c = default;

        if (frame.IsOrthographic)
        {
            t0a = v0; t0b = v1; t0c = v2;
            return 1;
        }

        float clipZ = frame.NearZ + MathF.Max(frame.NearZ * 1e-3f, 1e-5f);
        bool in0 = v0.Vz >= clipZ;
        bool in1 = v1.Vz >= clipZ;
        bool in2 = v2.Vz >= clipZ;
        int insideCount = (in0 ? 1 : 0) + (in1 ? 1 : 0) + (in2 ? 1 : 0);

        if (insideCount == 0)
        {
            t0a = t0b = t0c = default;
            return 0;
        }

        if (insideCount == 3)
        {
            t0a = v0; t0b = v1; t0c = v2;
            return 1;
        }

        if (insideCount == 1)
        {
            ClipVertex a, b, c;
            if (in0) { a = v0; b = v1; c = v2; }
            else if (in1) { a = v1; b = v2; c = v0; }
            else { a = v2; b = v0; c = v1; }

            t0a = a;
            t0b = LerpClipVertex(a, b, clipZ);
            t0c = LerpClipVertex(a, c, clipZ);
            return 1;
        }

        // insideCount == 2: rotate so a, b are inside and c is outside while preserving winding.
        ClipVertex p, q, r;
        if (!in2) { p = v0; q = v1; r = v2; }
        else if (!in0) { p = v1; q = v2; r = v0; }
        else { p = v2; q = v0; r = v1; }

        var pr = LerpClipVertex(p, r, clipZ);
        var qr = LerpClipVertex(q, r, clipZ);

        t0a = p; t0b = q; t0c = qr;
        t1a = p; t1b = qr; t1c = pr;
        return 2;
    }

    private static bool TryComputePixelBounds(
        float x0, float y0,
        float x1, float y1,
        float x2, float y2,
        int width, int height,
        out int minX, out int maxX, out int minY, out int maxY)
    {
        float rawMinX = MathF.Min(x0, MathF.Min(x1, x2));
        float rawMaxX = MathF.Max(x0, MathF.Max(x1, x2));
        float rawMinY = MathF.Min(y0, MathF.Min(y1, y2));
        float rawMaxY = MathF.Max(y0, MathF.Max(y1, y2));

        if (!float.IsFinite(rawMinX) || !float.IsFinite(rawMaxX) ||
            !float.IsFinite(rawMinY) || !float.IsFinite(rawMaxY) ||
            rawMaxX < 0f || rawMinX > width - 1 ||
            rawMaxY < 0f || rawMinY > height - 1)
        {
            minX = maxX = minY = maxY = 0;
            return false;
        }

        minX = (int)MathF.Floor(Math.Clamp(rawMinX, 0f, width - 1));
        maxX = (int)MathF.Ceiling(Math.Clamp(rawMaxX, 0f, width - 1));
        minY = (int)MathF.Floor(Math.Clamp(rawMinY, 0f, height - 1));
        maxY = (int)MathF.Ceiling(Math.Clamp(rawMaxY, 0f, height - 1));
        return minX <= maxX && minY <= maxY;
    }

    public static (byte R, byte G, byte B) ColorForSurfaceKind(PreviewSurfaceKind kind) => kind switch
    {
        PreviewSurfaceKind.Plane => ColorPlane,
        PreviewSurfaceKind.Cylinder => ColorCylinder,
        PreviewSurfaceKind.Cone => ColorCone,
        PreviewSurfaceKind.Torus => ColorTorus,
        PreviewSurfaceKind.Sphere => ColorSphere,
        PreviewSurfaceKind.Nurbs => ColorNurbs,
        _ => ColorFaceted
    };

    /// <summary>Renders the scene into a fresh BGRA8888 buffer (convenient for headless tests).</summary>
    public static CadRenderResult Render(
        int width,
        int height,
        CadSceneData? scene,
        CadCamera camera,
        CadRenderOptions? options = null)
    {
        int w = Math.Max(1, width);
        int h = Math.Max(1, height);
        var pixels = new byte[checked(w * h * 4)];
        var depth = new float[checked(w * h)];
        return RenderInto(pixels, depth, w, h, scene, camera, options ?? new CadRenderOptions());
    }

    /// <summary>Allocation-free software render into caller-owned BGRA8888 and float z-buffers.</summary>
    public static CadRenderResult RenderInto(
        byte[] bgraPixels,
        float[] depthBuffer,
        int width,
        int height,
        CadSceneData? scene,
        CadCamera camera,
        CadRenderOptions options)
    {
        ArgumentNullException.ThrowIfNull(bgraPixels);
        ArgumentNullException.ThrowIfNull(depthBuffer);
        ArgumentNullException.ThrowIfNull(camera);
        ArgumentNullException.ThrowIfNull(options);

        int pixelCount = checked(width * height);
        if (bgraPixels.Length < pixelCount * 4)
            throw new ArgumentException("BGRA pixel buffer is too small.", nameof(bgraPixels));
        if (depthBuffer.Length < pixelCount)
            throw new ArgumentException("Depth buffer is too small.", nameof(depthBuffer));

        ClearCanvas(bgraPixels, depthBuffer, width, height);

        var frame = new CameraFrame(camera, width, height);

        double effectiveDevScale = options.DeviationScaleMm > 1e-9
            ? options.DeviationScaleMm
            : (scene?.DeviationScaleMm ?? 1e-4);

        if (options.ShowGrid)
            DrawGroundGrid(bgraPixels, depthBuffer, width, height, frame, scene?.Bounds ?? CadBounds3D.Empty);

        if (options.ShowAxes)
            DrawWorldAxes(bgraPixels, depthBuffer, width, height, frame, scene?.Bounds ?? CadBounds3D.Empty);

        int shadedPixels = 0;
        int edgePixels = 0;
        int isoPixels = 0;

        if (scene is not null)
        {
            bool renderSource = options.DisplayMode == CadDisplayMode.SourceMesh || !scene.HasCadGeometry;

            if (renderSource)
            {
                if (scene.SourceMesh is { } src)
                    shadedPixels += RasterizeSourceMesh(bgraPixels, depthBuffer, width, height, frame, src);
            }
            else
            {
                var mode = options.DisplayMode;
                if (mode == CadDisplayMode.DeviationHeatmap && !scene.HasDeviationData)
                    mode = CadDisplayMode.Solid;
                else if (mode == CadDisplayMode.MeanCurvature && !scene.HasCurvatureData)
                    mode = CadDisplayMode.Solid;

                float curvScale = (float)Math.Max(scene.CurvatureScale, 1e-5);
                float devScale = (float)Math.Max(effectiveDevScale, 1e-5);

                foreach (var bucket in scene.PreparedBuckets)
                {
                    shadedPixels += RasterizeBucket(
                        bgraPixels, depthBuffer, width, height, frame,
                        bucket, mode, curvScale, devScale);
                }

                float depthBias = MathF.Max((float)camera.Distance * 0.0025f, 1e-4f);

                if (options.ShowIsoCurves && scene.CadPreview?.IsoSegments is { Length: >= 6 } iso)
                {
                    isoPixels += DrawLineSegments(
                        bgraPixels, depthBuffer, width, height, frame,
                        iso, r: 0x38, g: 0xBD, b: 0xF8, alpha: 0.72f, depthBias: depthBias * 0.85f);
                }

                if (options.ShowBoundaryEdges && scene.CadPreview?.EdgeSegments is { Length: >= 6 } edges)
                {
                    bool zebraMode = mode == CadDisplayMode.ZebraStripes;
                    byte er = zebraMode ? (byte)0x38 : (byte)0x0B;
                    byte eg = zebraMode ? (byte)0xBD : (byte)0x10;
                    byte eb = zebraMode ? (byte)0xF8 : (byte)0x18;
                    edgePixels += DrawLineSegments(
                        bgraPixels, depthBuffer, width, height, frame,
                        edges, er, eg, eb, alpha: 0.92f, depthBias: depthBias);
                }
            }
        }

        if (options.ShowAxes && width >= 96 && height >= 96)
            DrawCornerTriad(bgraPixels, width, height, frame);

        return new CadRenderResult(
            Width: width,
            Height: height,
            BgraPixels: bgraPixels,
            ShadedPixelCount: shadedPixels,
            EdgePixelCount: edgePixels,
            IsoPixelCount: isoPixels,
            EffectiveDeviationScaleMm: effectiveDevScale);
    }

    /// <summary>Ray-like z-buffer pick returning the world-space normal and surface kind under
    /// viewport pixel <c>(px, py)</c> so the user can click any face to assign a Custom Datum Z.</summary>
    public static bool TryPickSurfaceNormal(
        int px,
        int py,
        int width,
        int height,
        CadSceneData? scene,
        CadCamera camera,
        out double[] normal,
        out PreviewSurfaceKind kind)
    {
        normal = Array.Empty<double>();
        kind = PreviewSurfaceKind.Plane;
        if (scene is null || !scene.HasCadGeometry || px < 0 || py < 0 || px >= width || py >= height)
            return false;

        var frame = new CameraFrame(camera, width, height);
        float bestDepth = float.MaxValue;
        Vector3 bestNormal = Vector3.Zero;
        PreviewSurfaceKind bestKind = PreviewSurfaceKind.Plane;
        bool hit = false;

        float fx = px + 0.5f;
        float fy = py + 0.5f;

        foreach (var bucket in scene.PreparedBuckets)
        {
            var pos = bucket.Positions;
            var idx = bucket.Indices;
            var nrms = bucket.Normals;
            int vCount = pos.Length / 3;

            for (int t = 0; t + 2 < idx.Length; t += 3)
            {
                int i0 = idx[t], i1 = idx[t + 1], i2 = idx[t + 2];
                if ((uint)i0 >= (uint)vCount || (uint)i1 >= (uint)vCount || (uint)i2 >= (uint)vCount)
                    continue;

                var p0 = ReadVec3(pos, i0);
                var p1 = ReadVec3(pos, i1);
                var p2 = ReadVec3(pos, i2);
                if (!IsFinite(p0) || !IsFinite(p1) || !IsFinite(p2))
                    continue;

                var n0 = ReadVec3(nrms, i0);
                var n1 = ReadVec3(nrms, i1);
                var n2 = ReadVec3(nrms, i2);

                int clippedCount = ClipTriangleAgainstNearPlane(
                    frame,
                    new ClipVertex(p0, n0, 0f, frame.ViewZ(p0)),
                    new ClipVertex(p1, n1, 0f, frame.ViewZ(p1)),
                    new ClipVertex(p2, n2, 0f, frame.ViewZ(p2)),
                    out var t0a, out var t0b, out var t0c,
                    out var t1a, out var t1b, out var t1c);

                for (int ci = 0; ci < clippedCount; ci++)
                {
                    var cv0 = ci == 0 ? t0a : t1a;
                    var cv1 = ci == 0 ? t0b : t1b;
                    var cv2 = ci == 0 ? t0c : t1c;

                    if (!frame.ProjectClipped(cv0.Pos, out float x0, out float y0, out float z0) ||
                        !frame.ProjectClipped(cv1.Pos, out float x1, out float y1, out float z1) ||
                        !frame.ProjectClipped(cv2.Pos, out float x2, out float y2, out float z2))
                        continue;

                    float area = EdgeFunction(x0, y0, x1, y1, x2, y2);
                    if (MathF.Abs(area) < 1e-4f) continue;

                    float w0 = EdgeFunction(x1, y1, x2, y2, fx, fy) / area;
                    float w1 = EdgeFunction(x2, y2, x0, y0, fx, fy) / area;
                    float w2 = 1.0f - w0 - w1;
                    if (w0 < 0f || w1 < 0f || w2 < 0f) continue;

                    float depth;
                    float b0, b1, b2;
                    if (frame.IsOrthographic)
                    {
                        depth = w0 * z0 + w1 * z1 + w2 * z2;
                        b0 = w0; b1 = w1; b2 = w2;
                    }
                    else
                    {
                        float denom = w0 / z0 + w1 / z1 + w2 / z2;
                        if (denom <= 1e-12f) continue;
                        depth = 1.0f / denom;
                        b0 = (w0 / z0) * depth;
                        b1 = (w1 / z1) * depth;
                        b2 = 1.0f - b0 - b1;
                    }

                    if (depth < bestDepth)
                    {
                        bestDepth = depth;
                        var n = cv0.Normal * b0 + cv1.Normal * b1 + cv2.Normal * b2;
                        if (n.LengthSquared() < 1e-10f)
                            n = Vector3.Cross(p1 - p0, p2 - p0);
                        if (n.LengthSquared() > 1e-10f)
                        {
                            bestNormal = Vector3.Normalize(n);
                            bestKind = bucket.Kind;
                            hit = true;
                        }
                    }
                }
            }
        }

        if (!hit) return false;
        normal = new double[] { bestNormal.X, bestNormal.Y, bestNormal.Z };
        kind = bestKind;
        return true;
    }

    private static void ClearCanvas(byte[] bgra, float[] depth, int width, int height)
    {
        Array.Fill(depth, float.MaxValue, 0, width * height);

        // Dark CAD backdrop centered on #0F1117 with subtle studio vignette gradient (#141922 -> #0C0E14).
        for (int y = 0; y < height; y++)
        {
            float t = height > 1 ? (float)y / (height - 1) : 0f;
            byte r = (byte)(0x14 + (0x0C - 0x14) * t);
            byte g = (byte)(0x19 + (0x0E - 0x19) * t);
            byte b = (byte)(0x22 + (0x14 - 0x22) * t);

            int rowOffset = y * width * 4;
            for (int x = 0; x < width; x++)
            {
                int o = rowOffset + x * 4;
                bgra[o] = b;
                bgra[o + 1] = g;
                bgra[o + 2] = r;
                bgra[o + 3] = 255;
            }
        }
    }

    private static int RasterizeSourceMesh(
        byte[] bgra,
        float[] depthBuffer,
        int width,
        int height,
        CameraFrame frame,
        Services.SourcePreviewMesh src)
    {
        var pos = src.Positions;
        var idx = src.Indices;
        int vCount = pos.Length / 3;
        int shaded = 0;

        for (int t = 0; t + 2 < idx.Length; t += 3)
        {
            int i0 = idx[t], i1 = idx[t + 1], i2 = idx[t + 2];
            if ((uint)i0 >= (uint)vCount || (uint)i1 >= (uint)vCount || (uint)i2 >= (uint)vCount)
                continue;

            var p0 = ReadVec3(pos, i0);
            var p1 = ReadVec3(pos, i1);
            var p2 = ReadVec3(pos, i2);
            if (!IsFinite(p0) || !IsFinite(p1) || !IsFinite(p2)) continue;

            var faceNormal = Vector3.Cross(p1 - p0, p2 - p0);
            float lenSq = faceNormal.LengthSquared();
            if (lenSq < 1e-14f) continue;
            faceNormal /= MathF.Sqrt(lenSq);

            int clippedCount = ClipTriangleAgainstNearPlane(
                frame,
                new ClipVertex(p0, faceNormal, 0f, frame.ViewZ(p0)),
                new ClipVertex(p1, faceNormal, 0f, frame.ViewZ(p1)),
                new ClipVertex(p2, faceNormal, 0f, frame.ViewZ(p2)),
                out var t0a, out var t0b, out var t0c,
                out var t1a, out var t1b, out var t1c);

            for (int ci = 0; ci < clippedCount; ci++)
            {
                var cv0 = ci == 0 ? t0a : t1a;
                var cv1 = ci == 0 ? t0b : t1b;
                var cv2 = ci == 0 ? t0c : t1c;

                if (!frame.ProjectClipped(cv0.Pos, out float x0, out float y0, out float z0) ||
                    !frame.ProjectClipped(cv1.Pos, out float x1, out float y1, out float z1) ||
                    !frame.ProjectClipped(cv2.Pos, out float x2, out float y2, out float z2))
                    continue;

                var centroid = (cv0.Pos + cv1.Pos + cv2.Pos) * (1.0f / 3.0f);
                Vector3 viewDir;
                if (frame.IsOrthographic)
                {
                    viewDir = -frame.Forward;
                }
                else
                {
                    var toEye = frame.Eye - centroid;
                    float toEyeLenSq = toEye.LengthSquared();
                    viewDir = toEyeLenSq > 1e-12f ? toEye / MathF.Sqrt(toEyeLenSq) : -frame.Forward;
                }

                var orientedNormal = faceNormal;
                bool backFace = Vector3.Dot(orientedNormal, viewDir) < 0f;
                if (backFace) orientedNormal = -orientedNormal;

                var (cr, cg, cb) = ShadePbr(ColorSourceSteel, orientedNormal, viewDir, backFace ? 0.72f : 1.0f, specularBoost: 0.22f);

                shaded += FillFlatTriangle(
                    bgra, depthBuffer, width, height, frame.IsOrthographic,
                    x0, y0, z0, x1, y1, z1, x2, y2, z2, cr, cg, cb);
            }
        }

        return shaded;
    }

    private static int RasterizeBucket(
        byte[] bgra,
        float[] depthBuffer,
        int width,
        int height,
        CameraFrame frame,
        PreparedPreviewBucket bucket,
        CadDisplayMode mode,
        float curvScale,
        float devScale)
    {
        var pos = bucket.Positions;
        var idx = bucket.Indices;
        var nrms = bucket.Normals;
        var curv = bucket.MeanCurvature;
        var dev = bucket.SignedDeviation;
        int vCount = pos.Length / 3;
        var baseColor = ColorForSurfaceKind(bucket.Kind);
        int shaded = 0;

        for (int t = 0; t + 2 < idx.Length; t += 3)
        {
            int i0 = idx[t], i1 = idx[t + 1], i2 = idx[t + 2];
            if ((uint)i0 >= (uint)vCount || (uint)i1 >= (uint)vCount || (uint)i2 >= (uint)vCount)
                continue;

            var p0 = ReadVec3(pos, i0);
            var p1 = ReadVec3(pos, i1);
            var p2 = ReadVec3(pos, i2);
            if (!IsFinite(p0) || !IsFinite(p1) || !IsFinite(p2)) continue;

            var n0Orig = ReadVec3(nrms, i0);
            var n1Orig = ReadVec3(nrms, i1);
            var n2Orig = ReadVec3(nrms, i2);

            float s0Orig = 0f, s1Orig = 0f, s2Orig = 0f;
            if (mode == CadDisplayMode.MeanCurvature && curv is not null && i0 < curv.Length && i1 < curv.Length && i2 < curv.Length)
            {
                s0Orig = float.IsFinite(curv[i0]) ? curv[i0] : 0f;
                s1Orig = float.IsFinite(curv[i1]) ? curv[i1] : 0f;
                s2Orig = float.IsFinite(curv[i2]) ? curv[i2] : 0f;
            }
            else if (mode == CadDisplayMode.DeviationHeatmap && dev is not null && i0 < dev.Length && i1 < dev.Length && i2 < dev.Length)
            {
                s0Orig = float.IsFinite(dev[i0]) ? dev[i0] : 0f;
                s1Orig = float.IsFinite(dev[i1]) ? dev[i1] : 0f;
                s2Orig = float.IsFinite(dev[i2]) ? dev[i2] : 0f;
            }

            int clippedCount = ClipTriangleAgainstNearPlane(
                frame,
                new ClipVertex(p0, n0Orig, s0Orig, frame.ViewZ(p0)),
                new ClipVertex(p1, n1Orig, s1Orig, frame.ViewZ(p1)),
                new ClipVertex(p2, n2Orig, s2Orig, frame.ViewZ(p2)),
                out var t0a, out var t0b, out var t0c,
                out var t1a, out var t1b, out var t1c);

            bool ortho = frame.IsOrthographic;

            for (int ci = 0; ci < clippedCount; ci++)
            {
                var cv0 = ci == 0 ? t0a : t1a;
                var cv1 = ci == 0 ? t0b : t1b;
                var cv2 = ci == 0 ? t0c : t1c;

                if (!frame.ProjectClipped(cv0.Pos, out float x0, out float y0, out float z0) ||
                    !frame.ProjectClipped(cv1.Pos, out float x1, out float y1, out float z1) ||
                    !frame.ProjectClipped(cv2.Pos, out float x2, out float y2, out float z2))
                    continue;

                float area = EdgeFunction(x0, y0, x1, y1, x2, y2);
                if (MathF.Abs(area) < 1e-4f) continue;

                if (!TryComputePixelBounds(x0, y0, x1, y1, x2, y2, width, height, out int minX, out int maxX, out int minY, out int maxY))
                    continue;

                var cp0 = cv0.Pos;
                var cp1 = cv1.Pos;
                var cp2 = cv2.Pos;
                var n0 = cv0.Normal;
                var n1 = cv1.Normal;
                var n2 = cv2.Normal;
                float s0 = cv0.Scalar;
                float s1 = cv1.Scalar;
                float s2 = cv2.Scalar;

                float invArea = 1.0f / area;
                float invZ0 = ortho ? 1.0f : 1.0f / z0;
                float invZ1 = ortho ? 1.0f : 1.0f / z1;
                float invZ2 = ortho ? 1.0f : 1.0f / z2;

                for (int y = minY; y <= maxY; y++)
                {
                    float py = y + 0.5f;
                    int row = y * width;

                    for (int x = minX; x <= maxX; x++)
                    {
                        float px = x + 0.5f;
                        float w0 = EdgeFunction(x1, y1, x2, y2, px, py) * invArea;
                        if (w0 < -1e-5f) continue;
                        float w1 = EdgeFunction(x2, y2, x0, y0, px, py) * invArea;
                        if (w1 < -1e-5f) continue;
                        float w2 = 1.0f - w0 - w1;
                        if (w2 < -1e-5f) continue;

                        float depth;
                        float b0, b1, b2;
                        if (ortho)
                        {
                            depth = w0 * z0 + w1 * z1 + w2 * z2;
                            b0 = w0; b1 = w1; b2 = w2;
                        }
                        else
                        {
                            float denom = w0 * invZ0 + w1 * invZ1 + w2 * invZ2;
                            if (denom <= 1e-12f) continue;
                            depth = 1.0f / denom;
                            b0 = (w0 * invZ0) * depth;
                            b1 = (w1 * invZ1) * depth;
                            b2 = 1.0f - b0 - b1;
                        }

                        int idxPix = row + x;
                        if (depth >= depthBuffer[idxPix]) continue;
                        depthBuffer[idxPix] = depth;

                        var n = n0 * b0 + n1 * b1 + n2 * b2;
                        float nLenSq = n.LengthSquared();
                        n = nLenSq > 1e-12f ? n / MathF.Sqrt(nLenSq) : Vector3.UnitZ;

                        Vector3 viewDir;
                        if (ortho)
                        {
                            viewDir = -frame.Forward;
                        }
                        else
                        {
                            var worldPos = cp0 * b0 + cp1 * b1 + cp2 * b2;
                            var v = frame.Eye - worldPos;
                            float vLenSq = v.LengthSquared();
                            viewDir = vLenSq > 1e-12f ? v / MathF.Sqrt(vLenSq) : -frame.Forward;
                        }

                        bool backFace = Vector3.Dot(n, viewDir) < 0f;
                        if (backFace) n = -n;
                        float sideMul = backFace ? 0.74f : 1.0f;

                        byte r, g, b;
                        switch (mode)
                        {
                            case CadDisplayMode.ZebraStripes:
                                (r, g, b) = ShadeZebra(n, viewDir, sideMul);
                                break;

                            case CadDisplayMode.DeviationHeatmap:
                            {
                                float dVal = s0 * b0 + s1 * b1 + s2 * b2;
                                float norm = Math.Clamp(0.5f + 0.5f * (dVal / devScale), 0f, 1f);
                                var rampColor = SampleDeviationRamp(norm);
                                (r, g, b) = ShadeDiagnostic(rampColor, n, viewDir, sideMul);
                                break;
                            }

                            case CadDisplayMode.MeanCurvature:
                            {
                                float hVal = s0 * b0 + s1 * b1 + s2 * b2;
                                float norm = Math.Clamp(0.5f + 0.5f * (hVal / curvScale), 0f, 1f);
                                var rampColor = SampleCurvatureRamp(norm);
                                (r, g, b) = ShadeDiagnostic(rampColor, n, viewDir, sideMul);
                                break;
                            }

                            default:
                                (r, g, b) = ShadePbr(baseColor, n, viewDir, sideMul, specularBoost: 0.30f);
                                break;
                        }

                        int o = idxPix * 4;
                        bgra[o] = b;
                        bgra[o + 1] = g;
                        bgra[o + 2] = r;
                        bgra[o + 3] = 255;
                        shaded++;
                    }
                }
            }
        }

        return shaded;
    }

    private static int FillFlatTriangle(
        byte[] bgra,
        float[] depthBuffer,
        int width,
        int height,
        bool ortho,
        float x0, float y0, float z0,
        float x1, float y1, float z1,
        float x2, float y2, float z2,
        byte r, byte g, byte b)
    {
        float area = EdgeFunction(x0, y0, x1, y1, x2, y2);
        if (MathF.Abs(area) < 1e-4f) return 0;

        if (!TryComputePixelBounds(x0, y0, x1, y1, x2, y2, width, height, out int minX, out int maxX, out int minY, out int maxY))
            return 0;

        float invArea = 1.0f / area;
        float invZ0 = ortho ? 1.0f : 1.0f / z0;
        float invZ1 = ortho ? 1.0f : 1.0f / z1;
        float invZ2 = ortho ? 1.0f : 1.0f / z2;
        int shaded = 0;

        for (int y = minY; y <= maxY; y++)
        {
            float py = y + 0.5f;
            int row = y * width;
            for (int x = minX; x <= maxX; x++)
            {
                float px = x + 0.5f;
                float w0 = EdgeFunction(x1, y1, x2, y2, px, py) * invArea;
                if (w0 < -1e-5f) continue;
                float w1 = EdgeFunction(x2, y2, x0, y0, px, py) * invArea;
                if (w1 < -1e-5f) continue;
                float w2 = 1.0f - w0 - w1;
                if (w2 < -1e-5f) continue;

                float depth;
                if (ortho)
                {
                    depth = w0 * z0 + w1 * z1 + w2 * z2;
                }
                else
                {
                    float denom = w0 * invZ0 + w1 * invZ1 + w2 * invZ2;
                    if (denom <= 1e-12f) continue;
                    depth = 1.0f / denom;
                }

                int idx = row + x;
                if (depth >= depthBuffer[idx]) continue;
                depthBuffer[idx] = depth;

                int o = idx * 4;
                bgra[o] = b;
                bgra[o + 1] = g;
                bgra[o + 2] = r;
                bgra[o + 3] = 255;
                shaded++;
            }
        }

        return shaded;
    }

    private static (byte R, byte G, byte B) ShadePbr(
        (byte R, byte G, byte B) albedo,
        Vector3 normal,
        Vector3 viewDir,
        float sideMul,
        float specularBoost)
    {
        float key = MathF.Max(0f, Vector3.Dot(normal, KeyLightDir));
        float fill = MathF.Max(0f, Vector3.Dot(normal, FillLightDir));
        float rim = MathF.Pow(1.0f - Math.Clamp(Vector3.Dot(normal, viewDir), 0f, 1f), 2.5f) * 0.14f;
        float backRim = MathF.Max(0f, Vector3.Dot(normal, RimLightDir)) * 0.12f;

        var halfSum = KeyLightDir + viewDir;
        float halfLenSq = halfSum.LengthSquared();
        float spec = halfLenSq > 1e-12f
            ? MathF.Pow(MathF.Max(0f, Vector3.Dot(normal, halfSum / MathF.Sqrt(halfLenSq))), 28.0f) * specularBoost
            : 0f;

        float diffuse = (0.28f + 0.62f * key + 0.18f * fill + backRim) * sideMul;
        float rr = albedo.R * diffuse + (220f * spec + 140f * rim);
        float gg = albedo.G * diffuse + (230f * spec + 160f * rim);
        float bb = albedo.B * diffuse + (245f * spec + 195f * rim);

        return (ClampByte(rr), ClampByte(gg), ClampByte(bb));
    }

    private static (byte R, byte G, byte B) ShadeDiagnostic(
        (byte R, byte G, byte B) rampColor,
        Vector3 normal,
        Vector3 viewDir,
        float sideMul)
    {
        float key = MathF.Max(0f, Vector3.Dot(normal, KeyLightDir));
        float fill = MathF.Max(0f, Vector3.Dot(normal, FillLightDir));
        float light = (0.48f + 0.44f * key + 0.14f * fill) * sideMul;

        var halfSum = KeyLightDir + viewDir;
        float halfLenSq = halfSum.LengthSquared();
        float spec = halfLenSq > 1e-12f
            ? MathF.Pow(MathF.Max(0f, Vector3.Dot(normal, halfSum / MathF.Sqrt(halfLenSq))), 24.0f) * 0.16f
            : 0f;

        return (
            ClampByte(rampColor.R * light + 220f * spec),
            ClampByte(rampColor.G * light + 220f * spec),
            ClampByte(rampColor.B * light + 220f * spec));
    }

    /// <summary>View-dependent 12-band sinusoidal zebra reflection stripes using smooth vertex normals.</summary>
    private static (byte R, byte G, byte B) ShadeZebra(Vector3 normal, Vector3 viewDir, float sideMul)
    {
        float ndv = Math.Clamp(Vector3.Dot(normal, viewDir), 0f, 1f);
        var reflection = 2.0f * ndv * normal - viewDir;
        float rLenSq = reflection.LengthSquared();
        if (rLenSq > 1e-12f)
            reflection /= MathF.Sqrt(rLenSq);

        float cosTheta = Math.Clamp(Vector3.Dot(reflection, ZebraAxis), -1f, 1f);
        float theta = MathF.Acos(cosTheta);

        // 12 crisp alternating dark/light reflection bands across [0, pi].
        float wave = MathF.Sin(12.0f * theta);
        float stripe = Math.Clamp(0.5f + wave * 4.5f, 0f, 1f);

        float shade = (0.86f + 0.14f * ndv) * sideMul;
        float lum = (16.0f + stripe * (244.0f - 16.0f)) * shade;
        byte v = ClampByte(lum);
        return (v, v, v);
    }

    /// <summary>5-stop ±mm deviation heatmap ramp: blue (-max) -> cyan -> green (0) -> yellow -> red (+max).</summary>
    public static (byte R, byte G, byte B) SampleDeviationRamp(float t)
    {
        t = Math.Clamp(t, 0f, 1f);
        if (t < 0.25f) return LerpColor((0x25, 0x63, 0xEB), (0x06, 0xB6, 0xD4), t / 0.25f);
        if (t < 0.50f) return LerpColor((0x06, 0xB6, 0xD4), (0x22, 0xC5, 0x5E), (t - 0.25f) / 0.25f);
        if (t < 0.75f) return LerpColor((0x22, 0xC5, 0x5E), (0xF5, 0x9E, 0x0B), (t - 0.50f) / 0.25f);
        return LerpColor((0xF5, 0x9E, 0x0B), (0xEF, 0x44, 0x44), (t - 0.75f) / 0.25f);
    }

    /// <summary>Blue-white-red diverging mean curvature ramp (concave blue -> flat white -> convex red).</summary>
    public static (byte R, byte G, byte B) SampleCurvatureRamp(float t)
    {
        t = Math.Clamp(t, 0f, 1f);
        if (t < 0.25f) return LerpColor((0x1D, 0x4E, 0xD8), (0x60, 0xA5, 0xFA), t / 0.25f);
        if (t < 0.50f) return LerpColor((0x60, 0xA5, 0xFA), (0xF1, 0xF5, 0xF9), (t - 0.25f) / 0.25f);
        if (t < 0.75f) return LerpColor((0xF1, 0xF5, 0xF9), (0xFB, 0x92, 0x3C), (t - 0.50f) / 0.25f);
        return LerpColor((0xFB, 0x92, 0x3C), (0xDC, 0x26, 0x26), (t - 0.75f) / 0.25f);
    }

    private static (byte R, byte G, byte B) LerpColor(
        (byte R, byte G, byte B) a,
        (byte R, byte G, byte B) b,
        float t)
    {
        t = Math.Clamp(t, 0f, 1f);
        return (
            ClampByte(a.R + (b.R - a.R) * t),
            ClampByte(a.G + (b.G - a.G) * t),
            ClampByte(a.B + (b.B - a.B) * t));
    }

    private static int DrawLineSegments(
        byte[] bgra,
        float[] depthBuffer,
        int width,
        int height,
        CameraFrame frame,
        float[] segments,
        byte r, byte g, byte b,
        float alpha,
        float depthBias)
    {
        int drawn = 0;
        for (int i = 0; i + 5 < segments.Length; i += 6)
        {
            var a = new Vector3(segments[i], segments[i + 1], segments[i + 2]);
            var c = new Vector3(segments[i + 3], segments[i + 4], segments[i + 5]);
            if (!IsFinite(a) || !IsFinite(c)) continue;
            drawn += DrawSegment3D(bgra, depthBuffer, width, height, frame, a, c, r, g, b, alpha, depthBias);
        }
        return drawn;
    }

    private static int DrawSegment3D(
        byte[] bgra,
        float[] depthBuffer,
        int width,
        int height,
        CameraFrame frame,
        Vector3 p0,
        Vector3 p1,
        byte r, byte g, byte b,
        float alpha,
        float depthBias)
    {
        if (!frame.IsOrthographic)
        {
            float z0 = Vector3.Dot(p0 - frame.Eye, frame.Forward);
            float z1 = Vector3.Dot(p1 - frame.Eye, frame.Forward);
            if (z0 <= frame.NearZ && z1 <= frame.NearZ) return 0;
            if (z0 <= frame.NearZ)
            {
                float t = (frame.NearZ + 1e-4f - z0) / MathF.Max(z1 - z0, 1e-6f);
                p0 = Vector3.Lerp(p0, p1, Math.Clamp(t, 0f, 1f));
            }
            else if (z1 <= frame.NearZ)
            {
                float t = (frame.NearZ + 1e-4f - z1) / MathF.Max(z0 - z1, 1e-6f);
                p1 = Vector3.Lerp(p1, p0, Math.Clamp(t, 0f, 1f));
            }
        }

        if (!frame.ProjectClipped(p0, out float x0, out float y0, out float d0) ||
            !frame.ProjectClipped(p1, out float x1, out float y1, out float d1))
            return 0;

        double dx = (double)x1 - x0;
        double dy = (double)y1 - y0;
        if (!double.IsFinite(dx) || !double.IsFinite(dy))
            return 0;

        // Liang-Barsky 2D clip in double precision so extreme projected coordinates (>1e10) stay accurate
        // and never overflow int or collapse to a single pixel.
        double tMin = 0.0;
        double tMax = 1.0;
        if (!ClipLineEdge(-dx, x0 + 1.0, ref tMin, ref tMax) ||
            !ClipLineEdge(dx, width - (double)x0, ref tMin, ref tMax) ||
            !ClipLineEdge(-dy, y0 + 1.0, ref tMin, ref tMax) ||
            !ClipLineEdge(dy, height - (double)y0, ref tMin, ref tMax))
            return 0;

        double cx0 = x0 + dx * tMin;
        double cy0 = y0 + dy * tMin;
        double cx1 = x0 + dx * tMax;
        double cy1 = y0 + dy * tMax;
        double cdx = cx1 - cx0;
        double cdy = cy1 - cy0;
        double stepsD = Math.Max(Math.Abs(cdx), Math.Abs(cdy));
        if (!double.IsFinite(stepsD))
            return 0;

        double maxStepsD = (width + height) * 2.0;
        int steps = (int)Math.Ceiling(Math.Min(stepsD, maxStepsD));
        if (steps <= 0)
        {
            if (cx0 < -0.5 || cx0 > width - 0.5 || cy0 < -0.5 || cy0 > height - 0.5)
                return 0;
            float invD0Single = frame.IsOrthographic ? 1f : 1f / d0;
            float invD1Single = frame.IsOrthographic ? 1f : 1f / d1;
            float tSingle = (float)tMin;
            float depthSingle = frame.IsOrthographic
                ? d0 + (d1 - d0) * tSingle
                : 1.0f / (invD0Single + (invD1Single - invD0Single) * tSingle);
            return PlotDepthPixel(bgra, depthBuffer, width, height, (int)Math.Round(cx0), (int)Math.Round(cy0), depthSingle - depthBias, r, g, b, alpha) ? 1 : 0;
        }

        double invSteps = 1.0 / steps;
        float invD0 = frame.IsOrthographic ? 1f : 1f / d0;
        float invD1 = frame.IsOrthographic ? 1f : 1f / d1;
        int count = 0;

        for (int s = 0; s <= steps; s++)
        {
            double frac = s * invSteps;
            double fx = cx0 + cdx * frac;
            double fy = cy0 + cdy * frac;
            if (!double.IsFinite(fx) || !double.IsFinite(fy) || fx < -0.5 || fx > width - 0.5 || fy < -0.5 || fy > height - 0.5)
                continue;

            int px = (int)Math.Round(fx);
            int py = (int)Math.Round(fy);
            if ((uint)px >= (uint)width || (uint)py >= (uint)height) continue;

            float t = (float)(tMin + (tMax - tMin) * frac);
            float depth = frame.IsOrthographic
                ? d0 + (d1 - d0) * t
                : 1.0f / (invD0 + (invD1 - invD0) * t);

            if (PlotDepthPixel(bgra, depthBuffer, width, height, px, py, depth - depthBias, r, g, b, alpha))
                count++;
        }

        return count;
    }

    private static bool ClipLineEdge(double p, double q, ref double tMin, ref double tMax)
    {
        if (Math.Abs(p) < 1e-12)
            return q >= 0.0;

        double r = q / p;
        if (p < 0.0)
        {
            if (r > tMax) return false;
            if (r > tMin) tMin = r;
        }
        else
        {
            if (r < tMin) return false;
            if (r < tMax) tMax = r;
        }

        return true;
    }

    private static bool PlotDepthPixel(
        byte[] bgra,
        float[] depthBuffer,
        int width,
        int height,
        int x,
        int y,
        float depth,
        byte r, byte g, byte b,
        float alpha)
    {
        if ((uint)x >= (uint)width || (uint)y >= (uint)height) return false;
        int idx = y * width + x;
        if (depth > depthBuffer[idx]) return false;

        int o = idx * 4;
        if (alpha >= 0.99f)
        {
            bgra[o] = b;
            bgra[o + 1] = g;
            bgra[o + 2] = r;
            bgra[o + 3] = 255;
        }
        else
        {
            float inv = 1.0f - alpha;
            bgra[o] = ClampByte(b * alpha + bgra[o] * inv);
            bgra[o + 1] = ClampByte(g * alpha + bgra[o + 1] * inv);
            bgra[o + 2] = ClampByte(r * alpha + bgra[o + 2] * inv);
            bgra[o + 3] = 255;
        }

        return true;
    }

    private static void DrawGroundGrid(
        byte[] bgra,
        float[] depthBuffer,
        int width,
        int height,
        CameraFrame frame,
        CadBounds3D bounds)
    {
        double diag = bounds.IsValid && bounds.Diagonal > 1e-4 ? bounds.Diagonal : 100.0;
        double step = NiceGridStep(diag / 8.0);
        double halfExtent = step * 6.0;
        float z = bounds.IsValid ? (float)bounds.MinZ : 0f;
        float cx = bounds.IsValid ? (float)(Math.Round(bounds.CenterX / step) * step) : 0f;
        float cy = bounds.IsValid ? (float)(Math.Round(bounds.CenterY / step) * step) : 0f;

        for (int i = -6; i <= 6; i++)
        {
            float offset = (float)(i * step);
            bool major = i == 0 || i % 3 == 0;
            byte r = major ? (byte)0x28 : (byte)0x1B;
            byte g = major ? (byte)0x32 : (byte)0x23;
            byte b = major ? (byte)0x42 : (byte)0x30;
            float a = major ? 0.65f : 0.45f;

            DrawSegment3D(bgra, depthBuffer, width, height, frame,
                new Vector3(cx + offset, cy - (float)halfExtent, z),
                new Vector3(cx + offset, cy + (float)halfExtent, z), r, g, b, a, 0f);
            DrawSegment3D(bgra, depthBuffer, width, height, frame,
                new Vector3(cx - (float)halfExtent, cy + offset, z),
                new Vector3(cx + (float)halfExtent, cy + offset, z), r, g, b, a, 0f);
        }
    }

    private static void DrawWorldAxes(
        byte[] bgra,
        float[] depthBuffer,
        int width,
        int height,
        CameraFrame frame,
        CadBounds3D bounds)
    {
        float len = (float)(bounds.IsValid && bounds.Diagonal > 1e-4 ? bounds.Diagonal * 0.22 : 25.0);
        var origin = bounds.IsValid
            ? new Vector3((float)bounds.MinX, (float)bounds.MinY, (float)bounds.MinZ)
            : Vector3.Zero;

        DrawSegment3D(bgra, depthBuffer, width, height, frame, origin, origin + new Vector3(len, 0f, 0f), 0xEF, 0x44, 0x44, 0.85f, 0f);
        DrawSegment3D(bgra, depthBuffer, width, height, frame, origin, origin + new Vector3(0f, len, 0f), 0x22, 0xC5, 0x5E, 0.85f, 0f);
        DrawSegment3D(bgra, depthBuffer, width, height, frame, origin, origin + new Vector3(0f, 0f, len), 0x3B, 0x82, 0xF6, 0.85f, 0f);
    }

    private static void DrawCornerTriad(byte[] bgra, int width, int height, CameraFrame frame)
    {
        int ox = 38;
        int oy = height - 38;
        const float len = 24f;

        void DrawAxis(Vector3 axis, byte r, byte g, byte b)
        {
            float sx = Vector3.Dot(axis, frame.Right);
            float sy = -Vector3.Dot(axis, frame.Up);
            int ex = ox + (int)MathF.Round(sx * len);
            int ey = oy + (int)MathF.Round(sy * len);
            DrawScreenLine2D(bgra, width, height, ox, oy, ex, ey, r, g, b);
        }

        DrawAxis(Vector3.UnitX, 0xEF, 0x44, 0x44);
        DrawAxis(Vector3.UnitY, 0x22, 0xC5, 0x5E);
        DrawAxis(Vector3.UnitZ, 0x3B, 0x82, 0xF6);
    }

    private static void DrawScreenLine2D(byte[] bgra, int width, int height, int x0, int y0, int x1, int y1, byte r, byte g, byte b)
    {
        int dx = Math.Abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
        int dy = -Math.Abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
        int err = dx + dy;

        while (true)
        {
            if ((uint)x0 < (uint)width && (uint)y0 < (uint)height)
            {
                int o = (y0 * width + x0) * 4;
                bgra[o] = b; bgra[o + 1] = g; bgra[o + 2] = r; bgra[o + 3] = 255;
            }
            if (x0 == x1 && y0 == y1) break;
            int e2 = 2 * err;
            if (e2 >= dy) { err += dy; x0 += sx; }
            if (e2 <= dx) { err += dx; y0 += sy; }
        }
    }

    private static double NiceGridStep(double rough)
    {
        if (!double.IsFinite(rough) || rough <= 1e-6) return 10.0;
        double exp = Math.Floor(Math.Log10(rough));
        double pow = Math.Pow(10.0, exp);
        double frac = rough / pow;
        double nice = frac <= 1.5 ? 1.0 : (frac <= 3.5 ? 2.0 : (frac <= 7.5 ? 5.0 : 10.0));
        return nice * pow;
    }

    private static float EdgeFunction(float ax, float ay, float bx, float by, float px, float py) =>
        (px - ax) * (by - ay) - (py - ay) * (bx - ax);

    private static Vector3 ReadVec3(float[] array, int vertexIndex)
    {
        int o = vertexIndex * 3;
        return new Vector3(array[o], array[o + 1], array[o + 2]);
    }

    private static bool IsFinite(Vector3 v) =>
        float.IsFinite(v.X) && float.IsFinite(v.Y) && float.IsFinite(v.Z);

    private static byte ClampByte(float v) =>
        !float.IsFinite(v) || v <= 0f ? (byte)0 : (v >= 255f ? (byte)255 : (byte)v);
}
