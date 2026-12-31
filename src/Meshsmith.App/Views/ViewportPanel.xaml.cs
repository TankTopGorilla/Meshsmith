using System.IO;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Media3D;
using Meshsmith.App.ViewModels;
using Meshsmith.Core.Pipeline;
using HelixToolkit.Wpf;

namespace Meshsmith.App.Views;

public partial class ViewportPanel : UserControl
{
    private MainViewModel? _viewModel;
    private ModelVisual3D? _sceneVisual;
    private Model3DGroup? _sourceGroup;
    private Model3DGroup? _resultGroup;
    private Model3DGroup? _curvatureGroup;
    private Model3DGroup? _deviationGroup;
    private Model3DGroup? _zebraGroup;
    private LinesVisual3D? _edgesVisual;
    private LinesVisual3D? _isoVisual;
    private Point3DCollection? _isoPoints;
    private LinesVisual3D? _minorGrid;
    private LinesVisual3D? _majorGrid;
    private bool _gridVisible = true;
    private bool _showSourceMesh;
    private bool _showEdges = true;
    private bool _showIsoCurves;
    private bool _showCurvatureMap;
    private bool _showDeviationMap;
    private bool _showZebraStripes;
    private Task _activePreviewTask = Task.CompletedTask;
    private Point? _pointerDownPos;

    /// <summary>The padded model frame used by the last ReplaceScene, so Fit reframes the part
    /// rather than the (much larger) ground grid. Null when no model is loaded.</summary>
    private Rect3D? _modelFrame;

    /// <summary>Increments per load/result call; only the newest result may touch the scene.</summary>
    private int _showGeneration;

    public ViewportPanel()
    {
        InitializeComponent();
        DataContextChanged += OnDataContextChanged;
        Viewport.PreviewMouseLeftButtonDown += OnViewportMouseLeftButtonDown;
        Viewport.PreviewMouseLeftButtonUp += OnViewportMouseLeftButtonUp;
        DropTarget.Attach(this);
    }

    /// <summary>Completes once any in-flight source or converted preview load finishes applying to
    /// the 3D viewport. Used by off-screen screenshot capture and deterministic UI tests.</summary>
    public Task WaitForPreviewAsync() => _activePreviewTask;

    private void OnDataContextChanged(object sender, DependencyPropertyChangedEventArgs e)
    {
        if (_viewModel is not null)
        {
            _viewModel.SourceLoaded -= OnSourceLoaded;
            _viewModel.SourceCleared -= OnSourceCleared;
            _viewModel.ResultReady -= OnResultReady;
            _viewModel.PropertyChanged -= OnViewModelPropertyChanged;
        }

        _viewModel = e.NewValue as MainViewModel;

        if (_viewModel is not null)
        {
            _viewModel.SourceLoaded += OnSourceLoaded;
            _viewModel.SourceCleared += OnSourceCleared;
            _viewModel.ResultReady += OnResultReady;
            _viewModel.PropertyChanged += OnViewModelPropertyChanged;
            SetGridVisible(_viewModel.ShowGrid);
            _showSourceMesh = _viewModel.ShowSourceMesh;
            _showEdges = _viewModel.ShowEdges;
            _showIsoCurves = _viewModel.ShowIsoCurves;
            _showCurvatureMap = _viewModel.ShowCurvatureMap;
            _showDeviationMap = _viewModel.ShowDeviationMap;
            _showZebraStripes = _viewModel.ShowZebraStripes;
            ApplyDisplayedModel();
        }
    }

    private void OnViewModelPropertyChanged(object? sender, System.ComponentModel.PropertyChangedEventArgs e)
    {
        if (_viewModel is null) return;
        bool all = string.IsNullOrEmpty(e.PropertyName);
        bool modelChanged = false;

        if (all || e.PropertyName == nameof(MainViewModel.ShowGrid))
            SetGridVisible(_viewModel.ShowGrid);
        if (all || e.PropertyName == nameof(MainViewModel.ShowSourceMesh))
        {
            _showSourceMesh = _viewModel.ShowSourceMesh;
            modelChanged = true;
        }
        if (all || e.PropertyName == nameof(MainViewModel.ShowEdges))
        {
            _showEdges = _viewModel.ShowEdges;
            SyncEdgesAttachment();
        }
        if (all || e.PropertyName == nameof(MainViewModel.ShowIsoCurves))
        {
            _showIsoCurves = _viewModel.ShowIsoCurves;
            SyncIsoAttachment();
        }
        if (all || e.PropertyName == nameof(MainViewModel.ShowCurvatureMap))
        {
            _showCurvatureMap = _viewModel.ShowCurvatureMap;
            modelChanged = true;
        }
        if (all || e.PropertyName == nameof(MainViewModel.ShowDeviationMap))
        {
            _showDeviationMap = _viewModel.ShowDeviationMap;
            modelChanged = true;
        }
        if (all || e.PropertyName == nameof(MainViewModel.ShowZebraStripes))
        {
            _showZebraStripes = _viewModel.ShowZebraStripes;
            modelChanged = true;
        }

        if (modelChanged)
            ApplyDisplayedModel();
    }

    private void OnSourceLoaded(object? sender, string path)
    {
        _activePreviewTask = LoadSourceAsync(path);
    }

    private async Task LoadSourceAsync(string path)
    {
        int generation = ++_showGeneration;
        var cachedPreview = _viewModel?.LastSourcePreview;
        _resultGroup = null;
        _curvatureGroup = null;
        _deviationGroup = null;
        _zebraGroup = null;
        _viewModel?.UpdatePreviewMetrology(0, null);
        RemoveEdges();
        RemoveIso();

        try
        {
            var group = cachedPreview is not null
                ? await Task.Run(() => MeshPreview.FromSourcePreview(cachedPreview))
                : await Task.Run(() => MeshPreview.FromStl(path));

            if (generation != _showGeneration) return;

            _sourceGroup = group;
            ReplaceScene(group);
            RenderError.Visibility = Visibility.Collapsed;
        }
        catch (Exception ex)
        {
            if (generation != _showGeneration) return;
            RenderErrorText.Text = "Preview failed: " + ex.Message;
            RenderError.Visibility = Visibility.Visible;
        }
    }

    private void OnResultReady(object? sender, ConversionResult result)
    {
        _activePreviewTask = LoadResultAsync(result);
    }

    private async Task LoadResultAsync(ConversionResult result)
    {
        int generation = ++_showGeneration;
        try
        {
            StepPreviewScene scene;
            if (!string.IsNullOrWhiteSpace(result.PreviewPath) && File.Exists(result.PreviewPath))
            {
                scene = await Task.Run(() => MeshPreview.FromPreviewFile(result.PreviewPath));
            }
            else
            {
                var fallback = await Task.Run(() => MeshPreview.FromStep(result.StepPath));
                var emptyEdges = new Point3DCollection();
                emptyEdges.Freeze();
                var emptyIso = new Point3DCollection();
                emptyIso.Freeze();
                scene = new StepPreviewScene(
                    fallback,
                    emptyEdges,
                    emptyIso,
                    CurvatureSurface: null,
                    DeviationSurface: null,
                    ZebraSurface: null,
                    DeviationScaleMm: 0,
                    DeviationSummary: null);
            }

            if (generation != _showGeneration) return;

            _resultGroup = scene.Surface;
            _curvatureGroup = scene.CurvatureSurface;
            _deviationGroup = scene.DeviationSurface;
            _zebraGroup = scene.ZebraSurface;
            _viewModel?.UpdatePreviewMetrology(scene.DeviationScaleMm, scene.DeviationSummary);
            SetEdgesGeometry(scene.Edges);
            SetIsoGeometry(scene.IsoEdges);

            var active = ResolveActiveModel() ?? _resultGroup;
            ReplaceScene(active);
            SyncEdgesAttachment();
            SyncIsoAttachment();
            RenderError.Visibility = Visibility.Collapsed;
        }
        catch (Exception ex)
        {
            if (generation != _showGeneration) return;
            _resultGroup = null;
            _curvatureGroup = null;
            _deviationGroup = null;
            _zebraGroup = null;
            _viewModel?.UpdatePreviewMetrology(0, null);
            RemoveEdges();
            RemoveIso();
            RenderErrorText.Text = "Preview failed: " + ex.Message;
            RenderError.Visibility = Visibility.Visible;
        }
    }

    private void OnSourceCleared(object? sender, EventArgs e)
    {
        _showGeneration++;               // a preview still decoding must not land on an empty viewport
        _activePreviewTask = Task.CompletedTask;
        _modelFrame = null;
        _sourceGroup = null;
        _resultGroup = null;
        _curvatureGroup = null;
        _deviationGroup = null;
        _zebraGroup = null;
        _viewModel?.UpdatePreviewMetrology(0, null);
        RemoveEdges();
        RemoveIso();
        if (_sceneVisual is not null)
        {
            Viewport.Children.Remove(_sceneVisual);
            _sceneVisual = null;
        }
        EmptyState.Visibility = Visibility.Visible;
        RenderError.Visibility = Visibility.Collapsed;
    }

    private Model3DGroup? ResolveActiveModel()
    {
        if (_showSourceMesh || _resultGroup is null)
            return _sourceGroup;
        if (_showDeviationMap && _deviationGroup is not null)
            return _deviationGroup;
        if (_showZebraStripes && _zebraGroup is not null)
            return _zebraGroup;
        if (_showCurvatureMap && _curvatureGroup is not null)
            return _curvatureGroup;
        return _resultGroup;
    }

    /// <summary>Swaps between source mesh, converted B-Rep, curvature map, deviation heatmap, and
    /// zebra reflection stripes without moving the camera.</summary>
    private void ApplyDisplayedModel()
    {
        var active = ResolveActiveModel();
        if (active is not null)
        {
            if (_sceneVisual is null)
                ReplaceScene(active);
            else
                _sceneVisual.Content = active;
        }
        SyncEdgesAttachment();
        SyncIsoAttachment();
    }

    private void ReplaceScene(Model3DGroup group)
    {
        if (_sceneVisual is not null) Viewport.Children.Remove(_sceneVisual);

        _sceneVisual = new ModelVisual3D { Content = group };
        Viewport.Children.Add(_sceneVisual);
        EmptyState.Visibility = Visibility.Collapsed;

        var bounds = group.Bounds;
        double span = Math.Max(Math.Max(bounds.SizeX, bounds.SizeY), bounds.SizeZ);
        if (span <= 0 || double.IsInfinity(span) || double.IsNaN(span)) span = 100;

        BuildGround(span, new Point3D(bounds.X + bounds.SizeX / 2,
                                      bounds.Y + bounds.SizeY / 2,
                                      bounds.Z - span * 0.04));

        // Frame the model itself, not the grid, and leave margin: ZoomExtents() fits the rect's
        // bounding sphere to the viewport width, so a tall model can still overflow top and bottom.
        // No animation: the camera must be framed by the time this returns (the --shot harness renders right after).
        var frame = new Rect3D(bounds.X - bounds.SizeX * 0.15, bounds.Y - bounds.SizeY * 0.15,
                               bounds.Z - bounds.SizeZ * 0.15,
                               bounds.SizeX * 1.30, bounds.SizeY * 1.30, bounds.SizeZ * 1.30);
        _modelFrame = frame;
        Viewport.ZoomExtents(frame, 0);
    }

    private void SetEdgesGeometry(Point3DCollection edges)
    {
        RemoveEdges();
        if (edges.Count < 2) return;

        _edgesVisual = new LinesVisual3D
        {
            Points = edges,
            Color = Color.FromRgb(0x16, 0x1E, 0x28),
            Thickness = 0.9
        };
    }

    private void RemoveEdges()
    {
        if (_edgesVisual is not null)
        {
            Viewport.Children.Remove(_edgesVisual);
            _edgesVisual = null;
        }
    }

    private void SyncEdgesAttachment()
    {
        if (_edgesVisual is null) return;

        bool shouldShow = _showEdges && !_showSourceMesh && _resultGroup is not null;
        bool attached = Viewport.Children.Contains(_edgesVisual);
        if (shouldShow && !attached)
            Viewport.Children.Add(_edgesVisual);
        else if (!shouldShow && attached)
            Viewport.Children.Remove(_edgesVisual);
    }

    private void SetIsoGeometry(Point3DCollection? isoEdges)
    {
        RemoveIso();
        if (isoEdges is not { Count: >= 2 }) return;

        _isoPoints = isoEdges;
        _isoVisual = new LinesVisual3D
        {
            Points = isoEdges,
            Color = Color.FromRgb(0x7D, 0xD3, 0xFC),
            Thickness = 0.85
        };
    }

    private void RemoveIso()
    {
        if (_isoVisual is not null)
        {
            Viewport.Children.Remove(_isoVisual);
            _isoVisual = null;
        }
        _isoPoints = null;
    }

    private void SyncIsoAttachment()
    {
        if (_isoVisual is null) return;

        bool shouldShow = _showIsoCurves && !_showSourceMesh && _resultGroup is not null && _isoPoints is { Count: > 0 };
        bool attached = Viewport.Children.Contains(_isoVisual);
        if (shouldShow && !attached)
            Viewport.Children.Add(_isoVisual);
        else if (!shouldShow && attached)
            Viewport.Children.Remove(_isoVisual);
    }

    /// <summary>Two screen-space line sets: a faint minor grid and a brighter major grid every fifth line.</summary>
    private void BuildGround(double span, Point3D center)
    {
        RemoveGround();

        const int steps = 10;
        double step = span / steps;
        double half = step * steps;

        var minor = new Point3DCollection();
        var major = new Point3DCollection();

        for (int i = -steps; i <= steps; i++)
        {
            double offset = i * step;
            var target = i % 5 == 0 ? major : minor;
            target.Add(new Point3D(center.X + offset, center.Y - half, center.Z));
            target.Add(new Point3D(center.X + offset, center.Y + half, center.Z));
            target.Add(new Point3D(center.X - half, center.Y + offset, center.Z));
            target.Add(new Point3D(center.X + half, center.Y + offset, center.Z));
        }

        _minorGrid = new LinesVisual3D
        {
            Points = minor,
            Color = (Color)FindResource("GridMinorColor"),
            Thickness = 0.6
        };
        _majorGrid = new LinesVisual3D
        {
            Points = major,
            Color = (Color)FindResource("GridMajorColor"),
            Thickness = 1.0
        };

        if (_gridVisible)
        {
            Viewport.Children.Add(_minorGrid);
            Viewport.Children.Add(_majorGrid);
        }
    }

    private void RemoveGround()
    {
        if (_minorGrid is not null) Viewport.Children.Remove(_minorGrid);
        if (_majorGrid is not null) Viewport.Children.Remove(_majorGrid);
        _minorGrid = null;
        _majorGrid = null;
    }

    private void SetGridVisible(bool visible)
    {
        _gridVisible = visible;
        if (_minorGrid is null || _majorGrid is null) return;

        bool attached = Viewport.Children.Contains(_minorGrid);
        if (visible && !attached)
        {
            Viewport.Children.Add(_minorGrid);
            Viewport.Children.Add(_majorGrid);
        }
        else if (!visible && attached)
        {
            Viewport.Children.Remove(_minorGrid);
            Viewport.Children.Remove(_majorGrid);
        }
    }

    /// <summary>Reframe the model with the same padded rect the load used. The no-rect overload
    /// includes the ground grid, which shrinks the part to roughly half the intended size.</summary>
    private void OnFit(object sender, RoutedEventArgs e)
    {
        if (_modelFrame is { } frame) Viewport.ZoomExtents(frame, 0);
        else Viewport.ZoomExtents(220);
    }

    public static bool IsMainViewportHitSource(object? originalSource, object? mainViewport) =>
        mainViewport is not null && ReferenceEquals(originalSource, mainViewport);

    private void OnViewportMouseLeftButtonDown(object sender, MouseButtonEventArgs e)
    {
        if (e.ChangedButton != MouseButton.Left || !IsMainViewportHitSource(e.OriginalSource, Viewport.Viewport))
        {
            _pointerDownPos = null;
            return;
        }

        _pointerDownPos = e.GetPosition(Viewport);
    }

    private void OnViewportMouseLeftButtonUp(object sender, MouseButtonEventArgs e)
    {
        if (e.ChangedButton != MouseButton.Left || _pointerDownPos is not { } downPos)
            return;

        _pointerDownPos = null;
        if (!IsMainViewportHitSource(e.OriginalSource, Viewport.Viewport))
            return;

        if (_viewModel is null || !_viewModel.HasResult || _showSourceMesh || _resultGroup is null || _sceneVisual is null)
            return;

        Point upPos = e.GetPosition(Viewport);
        double dx = upPos.X - downPos.X;
        double dy = upPos.Y - downPos.Y;
        if (dx * dx + dy * dy > 25.0)
            return; // orbit drag, not a face pick click

        RayMeshGeometry3DHitTestResult? closestHit = null;
        double closestDistance = double.MaxValue;

        VisualTreeHelper.HitTest(
            Viewport.Viewport,
            null,
            result =>
            {
                if (result is RayMeshGeometry3DHitTestResult meshHit
                    && ReferenceEquals(meshHit.VisualHit, _sceneVisual)
                    && meshHit.DistanceToRayOrigin < closestDistance)
                {
                    closestDistance = meshHit.DistanceToRayOrigin;
                    closestHit = meshHit;
                }
                return HitTestResultBehavior.Continue;
            },
            new PointHitTestParameters(upPos));

        if (closestHit is not { MeshHit: MeshGeometry3D mesh })
            return;

        if (!TryComputeHitNormal(mesh, closestHit, out var normal))
            return;

        var pt = closestHit.PointHit;
        _viewModel.SelectPickedSurface(normal, new[] { pt.X, pt.Y, pt.Z });
    }

    private static bool TryComputeHitNormal(
        MeshGeometry3D mesh,
        RayMeshGeometry3DHitTestResult hit,
        out double[] normal)
    {
        normal = Array.Empty<double>();
        int i1 = hit.VertexIndex1;
        int i2 = hit.VertexIndex2;
        int i3 = hit.VertexIndex3;
        if (i1 < 0 || i2 < 0 || i3 < 0) return false;

        if (mesh.Normals is { Count: > 0 } normals
            && i1 < normals.Count && i2 < normals.Count && i3 < normals.Count)
        {
            var n1 = normals[i1];
            var n2 = normals[i2];
            var n3 = normals[i3];
            double nx = n1.X * hit.VertexWeight1 + n2.X * hit.VertexWeight2 + n3.X * hit.VertexWeight3;
            double ny = n1.Y * hit.VertexWeight1 + n2.Y * hit.VertexWeight2 + n3.Y * hit.VertexWeight3;
            double nz = n1.Z * hit.VertexWeight1 + n2.Z * hit.VertexWeight2 + n3.Z * hit.VertexWeight3;
            double len = Math.Sqrt(nx * nx + ny * ny + nz * nz);
            if (double.IsFinite(len) && len > 1e-12)
            {
                normal = new[] { nx / len, ny / len, nz / len };
                return true;
            }
        }

        if (mesh.Positions is { Count: > 0 } positions
            && i1 < positions.Count && i2 < positions.Count && i3 < positions.Count)
        {
            var p1 = positions[i1];
            var p2 = positions[i2];
            var p3 = positions[i3];
            var cross = Vector3D.CrossProduct(p2 - p1, p3 - p1);
            double len = cross.Length;
            if (double.IsFinite(len) && len > 1e-12)
            {
                normal = new[] { cross.X / len, cross.Y / len, cross.Z / len };
                return true;
            }
        }

        return false;
    }
}
