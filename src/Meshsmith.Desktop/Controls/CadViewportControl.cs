using System.Runtime.InteropServices;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Media;
using Avalonia.Media.Imaging;
using Avalonia.Platform;
using Meshsmith.Core.Report;

namespace Meshsmith.Desktop.Controls;

public sealed record SurfacePickEventArgs(double[] Normal, PreviewSurfaceKind Kind);

/// <summary>Cross-platform interactive 3D CAD viewport backed by an Avalonia <see cref="WriteableBitmap"/>
/// and pure-C# <see cref="CadSoftwareRenderer"/>. Supports smooth orbit (left drag), pan (right/middle drag),
/// wheel zoom, view presets, double-click reset, and Shift+Click face normal picking for custom Datum Z.</summary>
public sealed class CadViewportControl : Control
{
    public static readonly StyledProperty<CadSceneData?> SceneProperty =
        AvaloniaProperty.Register<CadViewportControl, CadSceneData?>(nameof(Scene));

    public static readonly StyledProperty<CadDisplayMode> DisplayModeProperty =
        AvaloniaProperty.Register<CadViewportControl, CadDisplayMode>(nameof(DisplayMode), CadDisplayMode.Solid);

    public static readonly StyledProperty<bool> ShowBoundaryEdgesProperty =
        AvaloniaProperty.Register<CadViewportControl, bool>(nameof(ShowBoundaryEdges), true);

    public static readonly StyledProperty<bool> ShowIsoCurvesProperty =
        AvaloniaProperty.Register<CadViewportControl, bool>(nameof(ShowIsoCurves), false);

    public static readonly StyledProperty<bool> ShowGridProperty =
        AvaloniaProperty.Register<CadViewportControl, bool>(nameof(ShowGrid), true);

    public static readonly StyledProperty<bool> ShowAxesProperty =
        AvaloniaProperty.Register<CadViewportControl, bool>(nameof(ShowAxes), true);

    public static readonly StyledProperty<bool> IsOrthographicProperty =
        AvaloniaProperty.Register<CadViewportControl, bool>(nameof(IsOrthographic), false);

    private readonly CadCamera _camera = new();
    private WriteableBitmap? _bitmap;
    private byte[] _bgraBuffer = Array.Empty<byte>();
    private float[] _depthBuffer = Array.Empty<float>();
    private int _bufferWidth;
    private int _bufferHeight;

    private bool _isDragging;
    private bool _isPanning;
    private Point _lastPointerPos;

    static CadViewportControl()
    {
        AffectsRender<CadViewportControl>(
            SceneProperty,
            DisplayModeProperty,
            ShowBoundaryEdgesProperty,
            ShowIsoCurvesProperty,
            ShowGridProperty,
            ShowAxesProperty,
            IsOrthographicProperty);
    }

    public CadViewportControl()
    {
        ClipToBounds = true;
        Focusable = true;
    }

    public event EventHandler<SurfacePickEventArgs>? SurfaceNormalPicked;

    public CadCamera Camera => _camera;
    public bool IsDragging => _isDragging;
    public bool IsPanning => _isPanning;

    public CadSceneData? Scene
    {
        get => GetValue(SceneProperty);
        set => SetValue(SceneProperty, value);
    }

    public CadDisplayMode DisplayMode
    {
        get => GetValue(DisplayModeProperty);
        set => SetValue(DisplayModeProperty, value);
    }

    public bool ShowBoundaryEdges
    {
        get => GetValue(ShowBoundaryEdgesProperty);
        set => SetValue(ShowBoundaryEdgesProperty, value);
    }

    public bool ShowIsoCurves
    {
        get => GetValue(ShowIsoCurvesProperty);
        set => SetValue(ShowIsoCurvesProperty, value);
    }

    public bool ShowGrid
    {
        get => GetValue(ShowGridProperty);
        set => SetValue(ShowGridProperty, value);
    }

    public bool ShowAxes
    {
        get => GetValue(ShowAxesProperty);
        set => SetValue(ShowAxesProperty, value);
    }

    public bool IsOrthographic
    {
        get => GetValue(IsOrthographicProperty);
        set => SetValue(IsOrthographicProperty, value);
    }

    public void SetViewIso()
    {
        _camera.FitToBounds(Scene?.Bounds ?? CadBounds3D.Empty, resetOrientation: false);
        _camera.SetIso();
        InvalidateVisual();
    }

    public void SetViewFront()
    {
        _camera.FitToBounds(Scene?.Bounds ?? CadBounds3D.Empty, resetOrientation: false);
        _camera.SetFront();
        InvalidateVisual();
    }

    public void SetViewTop()
    {
        _camera.FitToBounds(Scene?.Bounds ?? CadBounds3D.Empty, resetOrientation: false);
        _camera.SetTop();
        InvalidateVisual();
    }

    public void SetViewRight()
    {
        _camera.FitToBounds(Scene?.Bounds ?? CadBounds3D.Empty, resetOrientation: false);
        _camera.SetRight();
        InvalidateVisual();
    }

    public void ResetView()
    {
        _camera.FitToBounds(Scene?.Bounds ?? CadBounds3D.Empty, resetOrientation: true);
        InvalidateVisual();
    }

    protected override void OnPropertyChanged(AvaloniaPropertyChangedEventArgs change)
    {
        base.OnPropertyChanged(change);
        if (change.Property == SceneProperty)
        {
            var newScene = change.GetNewValue<CadSceneData?>();
            if (newScene is not null && newScene.Bounds.IsValid)
                _camera.FitToBounds(newScene.Bounds, resetOrientation: change.GetOldValue<CadSceneData?>() is null);
        }
        else if (change.Property == IsOrthographicProperty)
        {
            _camera.IsOrthographic = change.GetNewValue<bool>();
        }
    }

    protected override void OnPointerPressed(PointerPressedEventArgs e)
    {
        base.OnPointerPressed(e);
        var pt = e.GetCurrentPoint(this);
        _lastPointerPos = pt.Position;

        if (e.ClickCount >= 2 && pt.Properties.IsLeftButtonPressed)
        {
            ResetView();
            e.Handled = true;
            return;
        }

        if (pt.Properties.IsLeftButtonPressed && e.KeyModifiers.HasFlag(KeyModifiers.Shift))
        {
            TryPickAt(pt.Position);
            e.Handled = true;
            return;
        }

        if (pt.Properties.IsLeftButtonPressed)
        {
            _isDragging = true;
            _isPanning = false;
            e.Pointer.Capture(this);
            e.Handled = true;
        }
        else if (pt.Properties.IsRightButtonPressed || pt.Properties.IsMiddleButtonPressed)
        {
            _isDragging = true;
            _isPanning = true;
            e.Pointer.Capture(this);
            e.Handled = true;
        }
    }

    protected override void OnPointerMoved(PointerEventArgs e)
    {
        base.OnPointerMoved(e);
        if (!_isDragging) return;

        var pos = e.GetPosition(this);
        double dx = pos.X - _lastPointerPos.X;
        double dy = pos.Y - _lastPointerPos.Y;
        _lastPointerPos = pos;

        if (_isPanning)
            _camera.Pan(dx, dy, Math.Max(1, (int)Bounds.Height));
        else
            _camera.Orbit(dx, dy);

        InvalidateVisual();
        e.Handled = true;
    }

    protected override void OnPointerReleased(PointerReleasedEventArgs e)
    {
        base.OnPointerReleased(e);
        if (!_isDragging) return;

        _isDragging = false;
        _isPanning = false;
        e.Pointer.Capture(null);
        InvalidateVisual();
        e.Handled = true;
    }

    protected override void OnPointerCaptureLost(PointerCaptureLostEventArgs e)
    {
        base.OnPointerCaptureLost(e);
        if (_isDragging || _isPanning)
        {
            _isDragging = false;
            _isPanning = false;
            InvalidateVisual();
        }
    }

    protected override void OnPointerWheelChanged(PointerWheelEventArgs e)
    {
        base.OnPointerWheelChanged(e);
        double factor = e.Delta.Y > 0 ? 0.86 : 1.16;
        _camera.Zoom(factor);
        InvalidateVisual();
        e.Handled = true;
    }

    public override void Render(DrawingContext context)
    {
        base.Render(context);
        int targetW = Math.Clamp((int)Math.Round(Bounds.Width), 1, 2048);
        int targetH = Math.Clamp((int)Math.Round(Bounds.Height), 1, 2048);
        if (targetW < 2 || targetH < 2) return;

        // Keep interactive drag smooth on dense meshes while snapping to crisp full resolution on release.
        bool downscale = _isDragging && EstimateActiveTriangles() > 45_000;
        int renderW = downscale ? Math.Max(160, targetW / 2) : targetW;
        int renderH = downscale ? Math.Max(120, targetH / 2) : targetH;

        EnsureBuffers(renderW, renderH);
        _camera.IsOrthographic = IsOrthographic;

        var options = new CadRenderOptions(
            DisplayMode: DisplayMode,
            ShowBoundaryEdges: ShowBoundaryEdges,
            ShowIsoCurves: ShowIsoCurves,
            ShowGrid: ShowGrid,
            ShowAxes: ShowAxes);

        CadSoftwareRenderer.RenderInto(
            _bgraBuffer,
            _depthBuffer,
            renderW,
            renderH,
            Scene,
            _camera,
            options);

        using (var fb = _bitmap!.Lock())
        {
            int srcStride = renderW * 4;
            if (fb.RowBytes == srcStride)
            {
                Marshal.Copy(_bgraBuffer, 0, fb.Address, srcStride * renderH);
            }
            else
            {
                for (int y = 0; y < renderH; y++)
                {
                    Marshal.Copy(_bgraBuffer, y * srcStride, IntPtr.Add(fb.Address, y * fb.RowBytes), srcStride);
                }
            }
        }

        context.DrawImage(
            _bitmap,
            new Rect(0, 0, renderW, renderH),
            new Rect(0, 0, Bounds.Width, Bounds.Height));
    }

    public static (int Px, int Py, int TargetW, int TargetH) MapPickCoordinates(
        double posX,
        double posY,
        double boundsWidth,
        double boundsHeight)
    {
        int targetW = Math.Clamp((int)Math.Round(boundsWidth), 1, 2048);
        int targetH = Math.Clamp((int)Math.Round(boundsHeight), 1, 2048);
        double scaleX = boundsWidth > 1e-6 ? targetW / boundsWidth : 1.0;
        double scaleY = boundsHeight > 1e-6 ? targetH / boundsHeight : 1.0;
        int px = Math.Clamp((int)Math.Floor(posX * scaleX), 0, targetW - 1);
        int py = Math.Clamp((int)Math.Floor(posY * scaleY), 0, targetH - 1);
        return (px, py, targetW, targetH);
    }

    public bool TryPickAt(Point pos)
    {
        if (DisplayMode == CadDisplayMode.SourceMesh)
            return false;

        if (Bounds.Width < 1 || Bounds.Height < 1)
            return false;

        var (px, py, targetW, targetH) = MapPickCoordinates(pos.X, pos.Y, Bounds.Width, Bounds.Height);
        _camera.IsOrthographic = IsOrthographic;

        if (CadSoftwareRenderer.TryPickSurfaceNormal(px, py, targetW, targetH, Scene, _camera, out var normal, out var kind))
        {
            SurfaceNormalPicked?.Invoke(this, new SurfacePickEventArgs(normal, kind));
            return true;
        }

        return false;
    }

    private int EstimateActiveTriangles()
    {
        var scene = Scene;
        if (scene is null) return 0;
        if (DisplayMode == CadDisplayMode.SourceMesh || !scene.HasCadGeometry)
            return scene.SourceMesh?.PreviewTriangleCount ?? 0;

        int total = 0;
        foreach (var b in scene.PreparedBuckets)
            total += b.Indices.Length / 3;
        return total;
    }

    private void EnsureBuffers(int width, int height)
    {
        if (_bitmap is not null && _bufferWidth == width && _bufferHeight == height)
            return;

        _bitmap?.Dispose();
        _bitmap = new WriteableBitmap(
            new PixelSize(width, height),
            new Vector(96, 96),
            PixelFormat.Bgra8888,
            AlphaFormat.Premul);

        int count = width * height;
        if (_bgraBuffer.Length < count * 4)
            _bgraBuffer = new byte[count * 4];
        if (_depthBuffer.Length < count)
            _depthBuffer = new float[count];

        _bufferWidth = width;
        _bufferHeight = height;
    }

    protected override void OnDetachedFromVisualTree(VisualTreeAttachmentEventArgs e)
    {
        base.OnDetachedFromVisualTree(e);
        _bitmap?.Dispose();
        _bitmap = null;
        _bufferWidth = 0;
        _bufferHeight = 0;
    }
}
