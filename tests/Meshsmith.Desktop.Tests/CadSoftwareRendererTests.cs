using Meshsmith.Core.Report;
using Meshsmith.Desktop.Controls;
using Meshsmith.Desktop.Services;

namespace Meshsmith.Desktop.Tests;

public sealed class CadSoftwareRendererTests
{
    /// <summary>Builds a realistic v3 PreviewMeshData containing analytic Plane + curved Cylinder
    /// + curved NURBS buckets, smooth vertex normals, topological boundary edges, NURBS iso-curves,
    /// signed mean curvature, signed ±mm deviations, and metrology summary, round-tripped through
    /// <see cref="PreviewMeshCodec"/>.</summary>
    private static (PreviewMeshData Cad, SourcePreviewMesh Source) CreateRichPreviewScene()
    {
        // Bucket 1: Analytic Plane (base plate at z = 0)
        var planePos = new float[]
        {
            -40, -30, 0,
             40, -30, 0,
             40,  30, 0,
            -40,  30, 0
        };
        var planeNrm = new float[]
        {
            0, 0, 1,
            0, 0, 1,
            0, 0, 1,
            0, 0, 1
        };
        var planeIdx = new[] { 0, 1, 2, 0, 2, 3 };
        var planeCurv = new float[] { 0f, 0f, 0f, 0f };
        var planeDev = new float[] { -0.04f, -0.01f, 0.01f, 0.04f };

        // Bucket 2: Analytic Cylinder (standing boss centered at (-15, 0), radius 14, height 35)
        const int segs = 24;
        var cylPos = new float[(segs + 1) * 2 * 3];
        var cylNrm = new float[(segs + 1) * 2 * 3];
        var cylCurv = new float[(segs + 1) * 2];
        var cylDev = new float[(segs + 1) * 2];
        var cylIdx = new List<int>(segs * 6);
        for (int i = 0; i <= segs; i++)
        {
            float a = i * (2f * MathF.PI / segs);
            float ca = MathF.Cos(a), sa = MathF.Sin(a);
            float x = -15f + 14f * ca;
            float y = 14f * sa;

            int vBot = i * 2;
            int vTop = i * 2 + 1;
            cylPos[vBot * 3] = x; cylPos[vBot * 3 + 1] = y; cylPos[vBot * 3 + 2] = 0f;
            cylPos[vTop * 3] = x; cylPos[vTop * 3 + 1] = y; cylPos[vTop * 3 + 2] = 35f;

            cylNrm[vBot * 3] = ca; cylNrm[vBot * 3 + 1] = sa; cylNrm[vBot * 3 + 2] = 0f;
            cylNrm[vTop * 3] = ca; cylNrm[vTop * 3 + 1] = sa; cylNrm[vTop * 3 + 2] = 0f;

            cylCurv[vBot] = 0.07f;
            cylCurv[vTop] = 0.07f;
            cylDev[vBot] = -0.08f * ca;
            cylDev[vTop] = 0.09f * sa;

            if (i < segs)
            {
                int nBot = (i + 1) * 2;
                int nTop = (i + 1) * 2 + 1;
                cylIdx.Add(vBot); cylIdx.Add(nBot); cylIdx.Add(nTop);
                cylIdx.Add(vBot); cylIdx.Add(nTop); cylIdx.Add(vTop);
            }
        }

        // Bucket 3: Doubly-curved NURBS dome patch centered at (+18, 0, z = 12..34)
        const int nu = 10, nv = 10;
        var nurbsPos = new float[(nu + 1) * (nv + 1) * 3];
        var nurbsNrm = new float[(nu + 1) * (nv + 1) * 3];
        var nurbsCurv = new float[(nu + 1) * (nv + 1)];
        var nurbsDev = new float[(nu + 1) * (nv + 1)];
        var nurbsIdx = new List<int>(nu * nv * 6);
        var isoList = new List<float>();

        for (int iv = 0; iv <= nv; iv++)
        {
            float v = iv / (float)nv;
            float y = -22f + 44f * v;
            for (int iu = 0; iu <= nu; iu++)
            {
                float u = iu / (float)nu;
                float x = 2f + 34f * u;
                float dx = (u - 0.5f) * 2f;
                float dy = (v - 0.5f) * 2f;
                float z = 14f + 18f * MathF.Cos(dx * 1.15f) * MathF.Cos(dy * 1.15f);

                // Analytic surface gradient for smooth vertex normals
                float dzdx = -18f * 1.15f * MathF.Sin(dx * 1.15f) * MathF.Cos(dy * 1.15f) * (2f / 34f);
                float dzdy = -18f * 1.15f * MathF.Cos(dx * 1.15f) * MathF.Sin(dy * 1.15f) * (2f / 44f);
                float nx = -dzdx, ny = -dzdy, nz = 1f;
                float len = MathF.Sqrt(nx * nx + ny * ny + nz * nz);

                int vid = iv * (nu + 1) + iu;
                nurbsPos[vid * 3] = x; nurbsPos[vid * 3 + 1] = y; nurbsPos[vid * 3 + 2] = z;
                nurbsNrm[vid * 3] = nx / len; nurbsNrm[vid * 3 + 1] = ny / len; nurbsNrm[vid * 3 + 2] = nz / len;
                nurbsCurv[vid] = (dx * dx - dy * dy) * 0.12f;
                nurbsDev[vid] = (u - 0.5f) * 0.20f;

                if (iu < nu && iv < nv)
                {
                    int v00 = vid;
                    int v10 = vid + 1;
                    int v01 = vid + (nu + 1);
                    int v11 = v01 + 1;
                    nurbsIdx.Add(v00); nurbsIdx.Add(v10); nurbsIdx.Add(v11);
                    nurbsIdx.Add(v00); nurbsIdx.Add(v11); nurbsIdx.Add(v01);
                }

                // U and V isoparametric curves
                if ((iv == 2 || iv == 5 || iv == 8) && iu < nu)
                {
                    float uNext = (iu + 1) / (float)nu;
                    float xNext = 2f + 34f * uNext;
                    float dxNext = (uNext - 0.5f) * 2f;
                    float zNext = 14f + 18f * MathF.Cos(dxNext * 1.15f) * MathF.Cos(dy * 1.15f);
                    isoList.Add(x); isoList.Add(y); isoList.Add(z);
                    isoList.Add(xNext); isoList.Add(y); isoList.Add(zNext);
                }
            }
        }

        var edgeSegments = new float[]
        {
            -40, -30, 0,  40, -30, 0,
             40, -30, 0,  40,  30, 0,
             40,  30, 0, -40,  30, 0,
            -40,  30, 0, -40, -30, 0,
            -29,   0, 0, -29,   0, 35,
             -1,   0, 0,  -1,   0, 35
        };

        var summary = new PreviewDeviationSummary(
            MinSignedMm: -0.10f,
            MaxSignedMm: 0.10f,
            MaxAbsMm: 0.10f,
            RmsMm: 0.045f,
            P50Mm: 0.035f,
            P95Mm: 0.095f,
            P99Mm: 0.10f,
            WithinToleranceShare: 0.88f,
            ToleranceMm: 0.05f,
            SampleCount: 200);

        var raw = new PreviewMeshData(
            Buckets: new[]
            {
                new PreviewSurfaceBucket(PreviewSurfaceKind.Plane, planePos, planeIdx, planeNrm, planeCurv, planeDev),
                new PreviewSurfaceBucket(PreviewSurfaceKind.Cylinder, cylPos, cylIdx.ToArray(), cylNrm, cylCurv, cylDev),
                new PreviewSurfaceBucket(PreviewSurfaceKind.Nurbs, nurbsPos, nurbsIdx.ToArray(), nurbsNrm, nurbsCurv, nurbsDev)
            },
            EdgeSegments: edgeSegments,
            IsoSegments: isoList.ToArray(),
            DeviationSummary: summary);

        // Round-trip through PreviewMeshCodec v3 on disk to verify real binary format fidelity.
        string tmp = Path.Combine(Path.GetTempPath(), $"meshsmith-preview-test-{Guid.NewGuid():N}.bin");
        try
        {
            PreviewMeshCodec.Write(tmp, raw);
            var roundTripped = PreviewMeshCodec.Read(tmp);
            var source = new SourcePreviewMesh(planePos, planeIdx, 2, 2);
            return (roundTripped, source);
        }
        finally
        {
            if (File.Exists(tmp)) File.Delete(tmp);
        }
    }

    [Fact]
    public void Renders_all_modes_with_non_blank_shaded_pixels_and_distinct_color_distributions()
    {
        var (cad, source) = CreateRichPreviewScene();
        var scene = new CadSceneData(cad, source);
        var camera = new CadCamera();
        camera.FitToBounds(scene.Bounds);

        const int W = 320, H = 240;

        var solid = CadSoftwareRenderer.Render(W, H, scene, camera, new CadRenderOptions(
            DisplayMode: CadDisplayMode.Solid, ShowBoundaryEdges: false, ShowIsoCurves: false, ShowGrid: false, ShowAxes: false));
        var heatmap = CadSoftwareRenderer.Render(W, H, scene, camera, new CadRenderOptions(
            DisplayMode: CadDisplayMode.DeviationHeatmap, ShowBoundaryEdges: false, ShowIsoCurves: false, ShowGrid: false, ShowAxes: false));
        var zebra = CadSoftwareRenderer.Render(W, H, scene, camera, new CadRenderOptions(
            DisplayMode: CadDisplayMode.ZebraStripes, ShowBoundaryEdges: false, ShowIsoCurves: false, ShowGrid: false, ShowAxes: false));
        var curvature = CadSoftwareRenderer.Render(W, H, scene, camera, new CadRenderOptions(
            DisplayMode: CadDisplayMode.MeanCurvature, ShowBoundaryEdges: false, ShowIsoCurves: false, ShowGrid: false, ShowAxes: false));
        var srcRender = CadSoftwareRenderer.Render(W, H, scene, camera, new CadRenderOptions(
            DisplayMode: CadDisplayMode.SourceMesh, ShowBoundaryEdges: false, ShowIsoCurves: false, ShowGrid: false, ShowAxes: false));

        Assert.True(solid.ShadedPixelCount > 5_000, $"Expected > 5000 shaded pixels in Solid, got {solid.ShadedPixelCount}");
        Assert.True(heatmap.ShadedPixelCount > 5_000);
        Assert.True(zebra.ShadedPixelCount > 5_000);
        Assert.True(curvature.ShadedPixelCount > 5_000);
        Assert.True(srcRender.ShadedPixelCount > 1_000);

        // Verify Zebra stripes produce strictly monochrome high-contrast light & dark bands!
        int zebraDark = 0, zebraBright = 0, zebraChromatic = 0;
        int heatmapChromatic = 0, solidChromatic = 0;
        int solidVsHeatmapDiff = 0, solidVsCurvatureDiff = 0, solidVsZebraDiff = 0;

        var bg = CadSoftwareRenderer.Render(W, H, null, camera, new CadRenderOptions(ShowGrid: false, ShowAxes: false));

        for (int i = 0; i < W * H; i++)
        {
            int o = i * 4;
            bool isShaded = solid.BgraPixels[o] != bg.BgraPixels[o] ||
                            solid.BgraPixels[o + 1] != bg.BgraPixels[o + 1] ||
                            solid.BgraPixels[o + 2] != bg.BgraPixels[o + 2];
            if (!isShaded) continue;

            byte zb = zebra.BgraPixels[o], zg = zebra.BgraPixels[o + 1], zr = zebra.BgraPixels[o + 2];
            int zChroma = Math.Max(Math.Abs(zr - zg), Math.Abs(zg - zb));
            if (zChroma > 3) zebraChromatic++;
            if (zr < 65) zebraDark++;
            if (zr > 175) zebraBright++;

            byte hb = heatmap.BgraPixels[o], hg = heatmap.BgraPixels[o + 1], hr = heatmap.BgraPixels[o + 2];
            if (Math.Max(Math.Abs(hr - hg), Math.Abs(hg - hb)) > 30) heatmapChromatic++;

            byte sb = solid.BgraPixels[o], sg = solid.BgraPixels[o + 1], sr = solid.BgraPixels[o + 2];
            if (Math.Max(Math.Abs(sr - sg), Math.Abs(sg - sb)) > 25) solidChromatic++;

            if (Math.Abs(sr - hr) + Math.Abs(sg - hg) + Math.Abs(sb - hb) > 25) solidVsHeatmapDiff++;
            if (Math.Abs(sr - curvature.BgraPixels[o + 2]) + Math.Abs(sg - curvature.BgraPixels[o + 1]) + Math.Abs(sb - curvature.BgraPixels[o]) > 25) solidVsCurvatureDiff++;
            if (Math.Abs(sr - zr) + Math.Abs(sg - zg) + Math.Abs(sb - zb) > 25) solidVsZebraDiff++;
        }

        Assert.Equal(0, zebraChromatic);
        Assert.True(zebraDark > 500, $"Expected dark zebra bands (>500 px), got {zebraDark}");
        Assert.True(zebraBright > 500, $"Expected bright zebra bands (>500 px), got {zebraBright}");
        Assert.True(heatmapChromatic > 2_000, $"Expected colorful deviation heatmap (>2000 chromatic px), got {heatmapChromatic}");
        Assert.True(solidChromatic > 2_000, $"Expected category-colored solid (>2000 chromatic px), got {solidChromatic}");
        Assert.True(solidVsHeatmapDiff > 2_000);
        Assert.True(solidVsCurvatureDiff > 2_000);
        Assert.True(solidVsZebraDiff > 2_000);
    }

    [Fact]
    public void Boundary_edges_iso_curves_and_camera_orbit_zoom_change_rendered_output()
    {
        var (cad, source) = CreateRichPreviewScene();
        var scene = new CadSceneData(cad, source);
        var camera = new CadCamera();
        camera.FitToBounds(scene.Bounds);

        const int W = 280, H = 200;

        var plain = CadSoftwareRenderer.Render(W, H, scene, camera, new CadRenderOptions(
            DisplayMode: CadDisplayMode.Solid, ShowBoundaryEdges: false, ShowIsoCurves: false, ShowGrid: false, ShowAxes: false));
        var withOverlays = CadSoftwareRenderer.Render(W, H, scene, camera, new CadRenderOptions(
            DisplayMode: CadDisplayMode.Solid, ShowBoundaryEdges: true, ShowIsoCurves: true, ShowGrid: true, ShowAxes: true));

        Assert.True(withOverlays.EdgePixelCount > 50, $"Expected boundary edges drawn, got {withOverlays.EdgePixelCount}");
        Assert.True(withOverlays.IsoPixelCount > 50, $"Expected NURBS iso-curves drawn, got {withOverlays.IsoPixelCount}");
        Assert.True(CountDifferentPixels(plain.BgraPixels, withOverlays.BgraPixels) > 100);

        // Orbit & zoom must move projected geometry distinctly.
        var orbited = camera.Clone();
        orbited.Orbit(65, -25);
        orbited.Zoom(0.75);
        var afterOrbit = CadSoftwareRenderer.Render(W, H, scene, orbited, new CadRenderOptions(
            DisplayMode: CadDisplayMode.Solid, ShowBoundaryEdges: true, ShowIsoCurves: false, ShowGrid: false, ShowAxes: false));

        Assert.True(afterOrbit.ShadedPixelCount > 4_000);
        Assert.True(CountDifferentPixels(plain.BgraPixels, afterOrbit.BgraPixels) > 2_000);

        // Orthographic mode renders cleanly too.
        var orthoCam = camera.Clone();
        orthoCam.IsOrthographic = true;
        var orthoRender = CadSoftwareRenderer.Render(W, H, scene, orthoCam, new CadRenderOptions(DisplayMode: CadDisplayMode.Solid));
        Assert.True(orthoRender.ShadedPixelCount > 4_000);

        // Face normal pick at viewport center hits geometry and returns a unit normal.
        bool picked = CadSoftwareRenderer.TryPickSurfaceNormal(W / 2, H / 2, W, H, scene, camera, out var normal, out _);
        Assert.True(picked);
        Assert.Equal(3, normal.Length);
        double normLen = Math.Sqrt(normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]);
        Assert.InRange(normLen, 0.99, 1.01);
    }

    [Fact]
    public void Empty_and_degenerate_geometry_never_crashes_renderer()
    {
        var camera = new CadCamera();

        // Null scene
        var emptyResult = CadSoftwareRenderer.Render(64, 64, null, camera, new CadRenderOptions());
        Assert.Equal(0, emptyResult.ShadedPixelCount);

        // Degenerate / NaN / Inf / out-of-range indices
        var badBucket = new PreviewSurfaceBucket(
            PreviewSurfaceKind.Nurbs,
            Positions: new float[] { float.NaN, float.PositiveInfinity, 0f, 1f, 1f, 1f, 1f, 1f, 1f },
            Indices: new[] { 0, 1, 2, 0, 99, -1 },
            Normals: new float[] { float.NaN, 0f, 0f, 0f, 0f, 0f, float.NegativeInfinity, 0f, 1f },
            MeanCurvature: new float[] { float.NaN, float.PositiveInfinity, 0f },
            SignedDeviation: new float[] { float.NegativeInfinity, float.NaN, 0f });

        var badData = new PreviewMeshData(
            Buckets: new[] { badBucket },
            EdgeSegments: new float[] { float.NaN, 0, 0, 1, 1, 1 },
            IsoSegments: new float[] { 0, 0, float.PositiveInfinity, 1, 1, 1 });

        var badScene = new CadSceneData(badData, new SourcePreviewMesh(Array.Empty<float>(), Array.Empty<int>(), 0, 0));

        foreach (var mode in Enum.GetValues<CadDisplayMode>())
        {
            var res = CadSoftwareRenderer.Render(32, 32, badScene, camera, new CadRenderOptions(
                DisplayMode: mode, ShowBoundaryEdges: true, ShowIsoCurves: true));
            Assert.Equal(32 * 32 * 4, res.BgraPixels.Length);
        }

        // Tiny 1x1 viewport edge case
        var tiny = CadSoftwareRenderer.Render(1, 1, badScene, camera, new CadRenderOptions());
        Assert.Equal(4, tiny.BgraPixels.Length);
    }

    private static int CountDifferentPixels(byte[] a, byte[] b)
    {
        int diff = 0;
        for (int i = 0; i + 3 < a.Length; i += 4)
        {
            if (a[i] != b[i] || a[i + 1] != b[i + 1] || a[i + 2] != b[i + 2])
                diff++;
        }
        return diff;
    }
}
