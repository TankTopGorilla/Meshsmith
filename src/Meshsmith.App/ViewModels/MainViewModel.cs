using System.Collections.ObjectModel;
using System.Globalization;
using System.IO;
using Meshsmith.App.Mvvm;
using Meshsmith.App.Services;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Import;
using Meshsmith.Core.Pipeline;

namespace Meshsmith.App.ViewModels;

public sealed class MainViewModel : ObservableObject
{
    private readonly IFileDialogService _dialogs;
    private readonly IConversionService _converter;
    private readonly IMeshProbe _probe;
    private readonly IDiagnosticService? _diagnostics;
    private readonly IClipboard _clipboard;
    private readonly SynchronizationContext? _ui;
    private readonly SettingsStore? _settings;
    private readonly Func<DateTime> _utcNow;
    private readonly TimeSpan? _cancelStallThreshold;
    private readonly Action<string> _log;
    private readonly object _runEventsGate = new();
    private readonly List<string> _runEvents = new();
    private AppSettings _preferences;
    private string _toleranceInput = "";
    private string _thickenInput = "";
    private bool _autoAlign;
    private bool _strictSymmetry;
    private bool _isRecentOpen;

    private const string ConversionFailedTitle = "CONVERSION FAILED";
    private const string CouldNotOpenTitle = "COULD NOT OPEN FILE";
    private const string CancelledAfterStallTitle = "CONVERSION CANCELLED AFTER STALL";
    private const int MaxRunEvents = 120;

    private string? _sourcePath;
    private MeshInfo? _sourceInfo;
    private SourcePreviewMesh? _lastSourcePreview;
    private ConversionResult? _result;
    private FaceMix _mix = FaceMix.Empty;
    private string _stage = "";
    private string _lastFailedStage = "";
    private string? _lastLoggedStage;
    private double _lastLoggedFraction = -1;
    private ConversionMode _requestedMode;
    private string? _resolvedMode;
    private int? _workerPid;
    private int _lastStallWarningBucket;
    private double _progress;
    private bool _isBusy;

    /// <summary>How many operations hold the shell at once: a load can overlap a conversion (it
    /// supersedes one, or fails while one is still running). Whichever finishes first must not
    /// report the other idle — Convert's enabled state and the Cancel button hang off this.</summary>
    private int _busyOperations;
    private string? _error;
    private string _errorTitle = ConversionFailedTitle;
    private string? _feedback;
    private string? _diagnosticPath;
    private bool _showGrid = true;
    private bool _showAxes = true;
    private bool _showSourceMesh;
    private bool _showEdges = true;
    private bool _showIsoCurves;
    private bool _showCurvatureMap;

    /// <summary>Turns progress messages and worker beats into a line that moves even when the
    /// percentage does not, so a long sew reads as "2:13 · 97% CPU" rather than a frozen bar.</summary>
    private readonly ActivityClock _activity = new();

    /// <summary>The percentage is an effort fraction, not a time fraction; this is the honest
    /// answer to "how long left", fitted to the stages that have actually finished.</summary>
    private readonly EtaEstimator _eta = new();
    private string _etaText = "";
    private Timer? _ticker;

    /// <summary>The run currently in flight, if any. Cancelling it is what the Cancel button and a
    /// superseding load do; the pipeline observes the token between stages and per region.</summary>
    private CancellationTokenSource? _conversion;

    /// <summary>The mesh probe currently in flight, if any, so large 3D scans can be cancelled
    /// mid-load without freezing the shell.</summary>
    private CancellationTokenSource? _loadCts;

    /// <summary>Bumped as soon as a file is picked, before the probe runs: a slow probe for a file
    /// the user has already replaced must not overwrite the newer selection.</summary>
    private int _loadGeneration;

    /// <summary>Bumped only when the source really changes. A conversion from an older generation
    /// describes a file that is no longer on screen, so its result must be dropped.</summary>
    private int _generation;

    public MainViewModel(IFileDialogService dialogs, IConversionService converter, IMeshProbe probe,
                         SynchronizationContext? uiContext = null, IDiagnosticService? diagnostics = null,
                         SettingsStore? settings = null, AppSettings? preferences = null,
                         IClipboard? clipboard = null, Func<DateTime>? utcNow = null,
                         TimeSpan? cancelStallThreshold = null, Action<string>? log = null)
    {
        _dialogs = dialogs;
        _converter = converter;
        _probe = probe;
        _diagnostics = diagnostics;
        _clipboard = clipboard ?? new WpfClipboard();
        _ui = uiContext;
        _settings = settings;
        _utcNow = utcNow ?? (() => DateTime.UtcNow);
        _cancelStallThreshold = cancelStallThreshold;
        _log = log ?? App.Log;
        _preferences = preferences ?? AppSettings.Default;

        // A restart shows what the last session had open, newest first.
        foreach (var entry in _preferences.Recent) RecentFiles.Add(entry);

        OpenCommand = new AsyncRelayCommand(_ => OpenAsync(), _ => !IsBusy);
        ConvertCommand = new AsyncRelayCommand(_ => ConvertAsync(), _ => CanConvert);
        CancelCommand = new RelayCommand(_ => Cancel(), _ => CanCancel);
        SaveStepCommand = new RelayCommand(_ => Save(_result?.StepPath), _ => CanExport);
        SaveIgesCommand = new RelayCommand(_ => Save(_result?.IgesPath), _ => CanExportIges);
        ClearCommand = new RelayCommand(_ => Clear(), _ => HasSource && !IsBusy);
        SaveDiagnosticBundleCommand = new RelayCommand(_ => SaveDiagnosticBundle(), _ => HasDiagnostic);
        CopyDiagnosticsCommand = new RelayCommand(_ => CopyDiagnostics(), _ => HasDiagnostic || LogExists);
        ExportDiagnosticsCommand = new AsyncRelayCommand(_ => ExportDiagnosticsAsync(), _ => CanExportDiagnostics);
        ReRunCommand = new AsyncRelayCommand(_ => ConvertAsync(), _ => CanRerun);
        SettingsCommand = new RelayCommand(_ => SettingsRequested?.Invoke(this, EventArgs.Empty));
        OpenRecentCommand = new AsyncRelayCommand(p => OpenRecentAsync(p as string),
                                                  p => !IsBusy && p is string);
        SyncStageLabels();
    }

    /// <summary>The viewport listens to these; the view model never touches WPF 3D.</summary>
    public event EventHandler<string>? SourceLoaded;
    public event EventHandler? SourceCleared;
    public event EventHandler<ConversionResult>? ResultReady;

    /// <summary>Raised when the user asks for the settings dialog. The view owns the window; the
    /// view model owns the state it comes back with.</summary>
    public event EventHandler? SettingsRequested;

    public ObservableCollection<string> Warnings { get; } = new();

    /// <summary>The five pipeline stages, in execution order. Drives the checklist in the source rail.</summary>
    public ObservableCollection<PipelineStage> Stages { get; } = new()
    {
        new PipelineStage("Read mesh"),
        new PipelineStage("Recognise surfaces"),
        new PipelineStage("Build faces"),
        new PipelineStage("Sew solid"),
        new PipelineStage("Validate")
    };

    private static readonly string[] StageKeys = { "reading", "recognising", "building", "sewing", "validating" };
    private int _stageIndex = -1;

    public AsyncRelayCommand OpenCommand { get; }
    public AsyncRelayCommand ConvertCommand { get; }
    public RelayCommand CancelCommand { get; }
    public RelayCommand SaveStepCommand { get; }
    public RelayCommand SaveIgesCommand { get; }
    public RelayCommand ClearCommand { get; }
    public RelayCommand SaveDiagnosticBundleCommand { get; }

    /// <summary>Puts the failure, the version and a path that exists on the clipboard: no dialog,
    /// no bundling, no waiting for a save.</summary>
    public RelayCommand CopyDiagnosticsCommand { get; }
    /// <summary>Always-available action to capture a diagnostic bundle (latest log, report/settings,
    /// and active model) into %TEMP%\meshsmith-diag-*.zip and copy its path.</summary>
    public AsyncRelayCommand ExportDiagnosticsCommand { get; }
    public AsyncRelayCommand ReRunCommand { get; }
    public RelayCommand SettingsCommand { get; }        // raises SettingsRequested
    public AsyncRelayCommand OpenRecentCommand { get; } // parameter: the full path
    public ObservableCollection<string> RecentFiles { get; } = new();

    // ── preferences ──────────────────────────────────────────────────
    /// <summary>Free text, millimetres. Empty or unparseable means "derive it from the model".</summary>
    public string ToleranceInput
    {
        get => _toleranceInput;
        set => Set(ref _toleranceInput, value);
    }

    public ConversionMode Mode
    {
        get => _preferences.Mode;
        set
        {
            if (_preferences.Mode == value) return;
            _preferences = _preferences with { Mode = value };
            _settings?.Save(_preferences);
            SyncStageLabels();
            OnPropertyChanged(nameof(Mode));
            OnPropertyChanged(nameof(IsPrismaticMode));
            OnPropertyChanged(nameof(IsFreeformMode));
            OnPropertyChanged(nameof(IsAutoMode));
            OnPropertyChanged(nameof(ShowFreeformOptions));
            OnPropertyChanged(nameof(ShowPrismaticOptions));
        }
    }

    public bool IsPrismaticMode
    {
        get => Mode == ConversionMode.Prismatic;
        set { if (value) Mode = ConversionMode.Prismatic; }
    }

    public bool IsFreeformMode
    {
        get => Mode == ConversionMode.Freeform;
        set { if (value) Mode = ConversionMode.Freeform; }
    }

    public bool IsAutoMode
    {
        get => Mode == ConversionMode.Auto;
        set { if (value) Mode = ConversionMode.Auto; }
    }

    public bool ShowFreeformOptions => Mode != ConversionMode.Prismatic;
    public bool ShowPrismaticOptions => Mode != ConversionMode.Freeform;
    public bool HasRecentFiles => RecentFiles.Count > 0;

    public FreeformDetailPreset FreeformDetail
    {
        get => _preferences.FreeformDetail;
        set
        {
            if (_preferences.FreeformDetail == value) return;
            _preferences = _preferences with { FreeformDetail = value };
            _settings?.Save(_preferences);
            OnPropertyChanged(nameof(FreeformDetail));
            OnPropertyChanged(nameof(IsCoarseDetail));
            OnPropertyChanged(nameof(IsMediumDetail));
            OnPropertyChanged(nameof(IsFineDetail));
        }
    }

    public bool IsCoarseDetail
    {
        get => FreeformDetail == FreeformDetailPreset.Coarse;
        set { if (value) FreeformDetail = FreeformDetailPreset.Coarse; }
    }

    public bool IsMediumDetail
    {
        get => FreeformDetail == FreeformDetailPreset.Medium;
        set { if (value) FreeformDetail = FreeformDetailPreset.Medium; }
    }

    public bool IsFineDetail
    {
        get => FreeformDetail == FreeformDetailPreset.Fine;
        set { if (value) FreeformDetail = FreeformDetailPreset.Fine; }
    }

    /// <summary>Optional wall thickness (mm) to solidify an open 3D scan in Freeform mode.</summary>
    public string ThickenInput
    {
        get => _thickenInput;
        set => Set(ref _thickenInput, value);
    }

    public bool AutoAlign
    {
        get => _autoAlign;
        set => Set(ref _autoAlign, value);
    }

    /// <summary>When enabled in Freeform mode, strictly mirrors fitted NURBS control-cage positions across the detected bilateral symmetry plane.</summary>
    public bool StrictSymmetry
    {
        get => _strictSymmetry;
        set => Set(ref _strictSymmetry, value);
    }

    /// <summary>Re-run exists only once there is something to re-run: a result or a failure.</summary>
    public bool CanRerun => (_result is not null || _error is not null) && HasSource && !IsBusy;

    /// <summary>Fallback only: the popup binds IsOpen to its toggle with ElementName, so this
    /// carries no state unless that binding fails the visual check.</summary>
    public bool IsRecentOpen
    {
        get => _isRecentOpen;
        set => Set(ref _isRecentOpen, value);
    }

    /// <summary>The dialog's answer, applied to everything the next run reads. Nothing else on the
    /// view model changes, so an open result stays on screen after OK.</summary>
    public void ApplySettings(AppSettings settings)
    {
        _preferences = settings;
        SyncStageLabels();
        OnPropertyChanged(nameof(Preferences));
        OnPropertyChanged(nameof(Mode));
        OnPropertyChanged(nameof(IsPrismaticMode));
        OnPropertyChanged(nameof(IsFreeformMode));
        OnPropertyChanged(nameof(IsAutoMode));
        OnPropertyChanged(nameof(ShowFreeformOptions));
        OnPropertyChanged(nameof(ShowPrismaticOptions));
        OnPropertyChanged(nameof(FreeformDetail));
        OnPropertyChanged(nameof(IsCoarseDetail));
        OnPropertyChanged(nameof(IsMediumDetail));
        OnPropertyChanged(nameof(IsFineDetail));
        RefreshCommands();
    }

    /// <summary>The live preferences. The window saves this on close, never a copy taken at startup.</summary>
    public AppSettings Preferences => _preferences;

    // ── source ───────────────────────────────────────────────────────
    public bool HasSource => _sourcePath is not null;
    public string SourceName => _sourcePath is null ? "" : Path.GetFileName(_sourcePath);
    public string SourcePath => _sourcePath ?? "";
    public SourcePreviewMesh? LastSourcePreview => _lastSourcePreview;
    public string TrianglesText => _sourceInfo is { } info ? Format.Count(info.TriangleCount) : "—";
    public string DimensionsText => _sourceInfo is { } info
        ? Format.Dimensions(info.SizeX, info.SizeY, info.SizeZ)
        : "—";

    // ── run state ────────────────────────────────────────────────────
    public bool IsBusy => _isBusy;
    public bool CanConvert => HasSource && !IsBusy;
    public bool CanCancel => _conversion is not null || _loadCts is not null;
    public bool CanExport => HasResult && !IsBusy;
    public bool CanExportIges => CanExport && !string.IsNullOrEmpty(_result?.IgesPath);
    public string StageText => string.IsNullOrEmpty(_stage) ? "READY" : _stage.ToUpperInvariant();

    /// <summary>"2:13 · 97% CPU", plus "no progress update for 1:40" when the last real progress is
    /// old. Empty when nothing is running.</summary>
    public string ActivityText => _activity.Describe(_utcNow());
    public double Progress => _progress;
    public double ProgressShare => _progress / 100.0;
    public string ProgressText => _progress.ToString("0", CultureInfo.InvariantCulture) + "%";

    /// <summary>"~2 min" next to the percentage; empty until a stage has completed and the estimate
    /// has something measured to stand on.</summary>
    public string EtaText => _etaText;
    public string ErrorText => _error ?? "";
    public bool HasError => _error is not null;

    /// <summary>Honest caption for the error card: a file that never opened is not a failed conversion.</summary>
    public string ErrorTitle => _errorTitle;

    /// <summary>Where the bundle from the last failure was written, if one was captured.</summary>
    public string? DiagnosticPath => _diagnosticPath;
    public bool HasDiagnostic => _diagnosticPath is not null;
    public bool CanExportDiagnostics => _diagnostics is not null;
    public string? ResolvedMode => _resolvedMode;
    public int? WorkerPid => _workerPid;

    /// <summary>Whether there is a log to point at when no bundle was captured: the path a bug
    /// report can be given even when the failure never reached the bundle stage.</summary>
    public bool LogExists => File.Exists(App.LogFilePath);
    public string DiagnosticName => _diagnosticPath is null ? "" : Path.GetFileName(_diagnosticPath);

    /// <summary>The last action's own words ("Saved part.step", "Conversion cancelled"). It takes
    /// precedence over the size summary so a silent Save or an export failure always says something.</summary>
    public string StatusRight => _feedback
        ?? (_result is not null
            ? $"{Format.Count(_result.TriangleCount)} triangles   ·   {Format.Seconds(_result.ElapsedSeconds)}"
            : HasSource ? $"{TrianglesText} triangles" : "No model loaded");

    public bool ShowGrid
    {
        get => _showGrid;
        set => Set(ref _showGrid, value);
    }

    public bool ShowAxes
    {
        get => _showAxes;
        set => Set(ref _showAxes, value);
    }

    /// <summary>When a result exists, swaps the 3D viewport between the original source mesh
    /// (Before) and the converted CAD B-Rep (After) without moving the camera.</summary>
    public bool ShowSourceMesh
    {
        get => _showSourceMesh;
        set => Set(ref _showSourceMesh, value);
    }

    /// <summary>Toggles topological CAD boundary edge lines over the converted B-Rep.</summary>
    public bool ShowEdges
    {
        get => _showEdges;
        set => Set(ref _showEdges, value);
    }

    /// <summary>Toggles NURBS U/V isoparametric curves over the converted B-Rep.</summary>
    public bool ShowIsoCurves
    {
        get => _showIsoCurves;
        set => Set(ref _showIsoCurves, value);
    }

    /// <summary>Switches the converted B-Rep shading to a signed mean-curvature heatmap.</summary>
    public bool ShowCurvatureMap
    {
        get => _showCurvatureMap;
        set => Set(ref _showCurvatureMap, value);
    }

    // ── result ───────────────────────────────────────────────────────
    public bool HasResult => _result is not null;
    public bool IsValid => _result?.Accepted == true;
    public string ValidityText => _result is null
        ? "NO RESULT"
        : _result.IsOpenShell
            ? $"OPEN SHELL ({_result.FreeEdges} FREE EDGES)"
            : _result.IsValidSolid ? "VALID SOLID" : "NOT VALID";
    public string FacesText => _result is null ? "—" : Format.Count(_result.FaceCount);
    public string SolidsText => _result is null ? "—" : Format.Count(_result.SolidCount);
    public string VolumeText => _result is null ? "—" : Format.Volume(_result.Volume);
    public string DeviationLabel => _result?.Kind == "freeform" ? "P95 DEVIATION  ·  MM" : "MAX DEVIATION  ·  MM";
    public string DeviationText => _result is null ? "—" : Format.Millimetres(_result.SurfaceDeviation);
    public string ToleranceText => _result is null ? "—" : Format.Millimetres(_result.FitTolerance);
    public string EdgesText => _result is null ? "—" : Format.Count(_result.Edges);
    public string TriangleCountText => _result is null ? "—" : Format.Count(_result.TriangleCount);
    public string ElapsedText => _result is null ? "—" : Format.Seconds(_result.ElapsedSeconds);
    public string KindText => _result is null ? "—" : _result.Kind switch
    {
        "prismatic" => "PRISMATIC",
        "freeform" => "FREEFORM NURBS",
        _ => "FACETED FALLBACK"
    };
    public bool IsFreeformResult => _result?.Kind == "freeform";
    public bool IsPrismaticResult => _result is not null && !IsFreeformResult;
    public bool HasFormatUnits => _result is not null && (!string.IsNullOrWhiteSpace(_result.UnitNote) || !string.IsNullOrWhiteSpace(_result.SourceFormat));
    public string FormatUnitsText => _result is null ? "—"
        : !string.IsNullOrWhiteSpace(_result.UnitNote) ? _result.UnitNote
        : _result.SourceFormat;
    public string CoverageText => _result is null ? "—"
        : string.Create(CultureInfo.InvariantCulture,
            $"{_result.DeliveredCoverage * 100:0.0}% delivered ({_result.ReconCoverage * 100:0.0}% recognised)");
    public string FreeformDeviationDetailText => _result is null ? "—"
        : string.Create(CultureInfo.InvariantCulture,
            $"med {_result.MedianDeviation:0.000} mm · p95 {_result.P95Deviation:0.000} mm");
    public bool HasWallThickness => _result?.AppliedThicknessMm is > 0;
    public string WallThicknessText => _result?.AppliedThicknessMm is > 0
        ? string.Create(CultureInfo.InvariantCulture,
            $"{_result.AppliedThicknessMm:0.00} mm ({(_result.ThinWallDetected ? "thin-wall" : "thickened")})")
        : "—";

    // ── surface mix ──────────────────────────────────────────────────
    public int PlaneCount => _mix.Planes;
    public int CylinderCount => _mix.Cylinders;
    public int ConeCount => _mix.Cones;
    public int TorusCount => _mix.Toruses;
    public int SphereCount => _mix.Spheres;
    public int NurbsCount => _mix.Nurbs;
    public double PlaneShare => _mix.PlaneShare;
    public double CylinderShare => _mix.CylinderShare;
    public double ConeShare => _mix.ConeShare;
    public double TorusShare => _mix.TorusShare;
    public double SphereShare => _mix.SphereShare;
    public double NurbsShare => _mix.NurbsShare;
    public string PlanePercentText => Percent(_mix.PlaneShare);
    public string CylinderPercentText => Percent(_mix.CylinderShare);
    public string ConePercentText => Percent(_mix.ConeShare);
    public string TorusPercentText => Percent(_mix.TorusShare);
    public string SpherePercentText => Percent(_mix.SphereShare);
    public string NurbsPercentText => Percent(_mix.NurbsShare);

    private static string Percent(double share) =>
        (share * 100).ToString("0", CultureInfo.InvariantCulture) + "%";

    public bool HasMix => _mix.Total > 0;
    public int FacetedTriangles => _mix.FacetedTriangles;
    public bool HasFacetedFallback => _mix.FacetedTriangles > 0;
    public string FacetedText => $"{Format.Count(_mix.FacetedTriangles)} triangles fell back to faceted";

    public bool HasWarnings => Warnings.Count > 0;

    // ── commands ─────────────────────────────────────────────────────
    public async Task OpenAsync()
    {
        var path = _dialogs.PickStl();
        if (path is not null) await LoadFileAsync(path);
    }

    /// <summary>Probes the mesh off the UI thread in a single cancellable pass so large scans stay
    /// responsive and the viewport reuses the LOD preview without reading disk twice.</summary>
    public async Task LoadFileAsync(string path)
    {
        if (!File.Exists(path))
        {
            SetError($"File not found: {path}", CouldNotOpenTitle);
            return;
        }

        int load = ++_loadGeneration;
        var previousStage = _stage;      // a failed or cancelled probe must not leave the bar stuck on LOADING
        _loadCts?.Cancel();
        var loadCts = new CancellationTokenSource();
        _loadCts = loadCts;

        BeginBusy();
        _stage = "loading";
        _progress = 0;
        _feedback = null;
        OnAllChanged();
        RefreshCommands();

        try
        {
            var readOptions = new MeshReadOptions
            {
                TreatNumbersAsMillimetres = _preferences.InputUnits.ToTreatAsMillimetres()
            };
            var probed = await Task.Run(() => _probe.Probe(path, readOptions, loadCts.Token));

            // Another pick started while this one was probing: that one owns the shell now.
            if (load != _loadGeneration) return;

            _conversion?.Cancel();     // the old source is gone, so its work is wasted
            _generation++;
            _sourcePath = path;
            _sourceInfo = probed.Info;
            _lastSourcePreview = probed.Preview;
            _result = null;
            _showSourceMesh = false;
            _mix = FaceMix.Empty;
            _progress = 0;
            _stage = "";
            _lastFailedStage = "";
            _resolvedMode = null;
            _workerPid = null;
            _stageIndex = -1;
            SyncStageLabels();
            MarkStages(-1);
            _error = null;
            _errorTitle = ConversionFailedTitle;
            _diagnosticPath = null;
            Warnings.Clear();
            SourceLoaded?.Invoke(this, path);
            RememberRecent(path);
        }
        catch (OperationCanceledException)
        {
            if (load != _loadGeneration) return;
            _stage = previousStage;
            _progress = 0;
            _feedback = "Load cancelled";
        }
        catch (Exception ex)
        {
            if (load != _loadGeneration) return;
            _stage = previousStage;      // a conversion, if one is running, still owns the stage line
            SetError(ex.Message, CouldNotOpenTitle);
        }
        finally
        {
            if (ReferenceEquals(_loadCts, loadCts)) _loadCts = null;
            loadCts.Dispose();
            EndBusy();
        }
    }

    public async Task ConvertAsync()
    {
        if (_sourcePath is null || _isBusy) return;

        var generation = _generation;
        var cancellation = new CancellationTokenSource();
        _conversion = cancellation;

        BeginBusy();
        var startedAt = _utcNow();
        var settings = CurrentSettings;
        _progress = 0;
        _stage = "starting";
        _lastFailedStage = "";
        _lastLoggedStage = null;
        _lastLoggedFraction = -1;
        _requestedMode = settings.Mode;
        _resolvedMode = settings.Mode == ConversionMode.Auto ? null : settings.Mode.ToString();
        _workerPid = null;
        _lastStallWarningBucket = 0;
        lock (_runEventsGate) _runEvents.Clear();
        _stageIndex = 0;
        _feedback = null;
        _diagnosticPath = null;
        SyncStageLabels();
        _eta.Start(startedAt, _sourceInfo?.TriangleCount ?? 0, settings.Mode);
        _etaText = "";
        MarkStages(0);
        _error = null;
        _errorTitle = ConversionFailedTitle;
        RecordRunEvent($"conversion start file={SourceName} mode={settings.Mode} settings=\"{BuildSettingsSummary(settings, _resolvedMode)}\"");
        OnAllChanged();
        RefreshCommands();

        _activity.Start(startedAt);
        StartTicker();

        var progress = new UiProgress(p => ApplyProgress(p, generation), _ui);
        try
        {
            var result = await _converter.ConvertAsync(_sourcePath, settings, progress, cancellation.Token);

            // A load or clear happened while this ran: the result describes a file that is no
            // longer on screen, so publishing it would mislabel the model and let Save export
            // the wrong shape. Drop it; `finally` still releases the busy flag.
            if (generation != _generation) return;

            if (string.Equals(result.Kind, "freeform", StringComparison.OrdinalIgnoreCase))
            {
                _resolvedMode = "Freeform";
                SyncStageLabels(ConversionMode.Freeform);
            }
            else if (_resolvedMode is null)
            {
                _resolvedMode = "Prismatic";
                SyncStageLabels(ConversionMode.Prismatic);
            }

            RecordRunEvent(string.Create(CultureInfo.InvariantCulture,
                $"conversion done kind={result.Kind} mode={_requestedMode} resolved={_resolvedMode} faces={result.FaceCount} solids={result.SolidCount} valid={result.IsValidSolid} elapsed={result.ElapsedSeconds:0.00}s{(_workerPid is { } pid ? $" pid={pid}" : "")}"));

            _result = result;
            _showSourceMesh = false;
            _mix = FaceMix.FromFile(result.FacesPath);
            Warnings.Clear();
            foreach (var warning in result.ImportWarnings) Warnings.Add(warning);
            foreach (var warning in result.Warnings) Warnings.Add(warning);
            _progress = 100;
            _stage = "";
            _etaText = "";
            _stageIndex = Stages.Count;
            MarkStages(Stages.Count);
            ResultReady?.Invoke(this, result);
        }
        catch (OperationCanceledException)
        {
            // Cancelled by the user (a superseding load returns earlier and keeps its own state).
            if (generation != _generation) return;

            var now = _utcNow();
            string cancelledStage = _stage;
            double cancelledProgress = _progress;
            TimeSpan elapsed = _activity.Elapsed(now);
            TimeSpan quiet = _activity.QuietFor(now);
            TimeSpan zeroCpu = _activity.ZeroCpuFor(now);
            TimeSpan silent = _activity.SilentFor(now);
            double cpu = _activity.LastCpuPercent;
            bool wasStalled = _activity.IsQuietOrStalled(now, _cancelStallThreshold);

            RecordRunEvent(string.Create(CultureInfo.InvariantCulture,
                $"conversion cancelled stage={cancelledStage} progress={cancelledProgress:0}% mode={_requestedMode} resolved={_resolvedMode ?? "unknown"} elapsed={elapsed.TotalSeconds:0.0}s quiet={quiet.TotalSeconds:0.0}s zero_cpu={zeroCpu.TotalSeconds:0.0}s silent={silent.TotalSeconds:0.0}s cpu={cpu:0}% stalled={wasStalled}{(_workerPid is { } pid ? $" pid={pid}" : "")}"));

            _lastFailedStage = cancelledStage;
            _stage = "";
            _progress = 0;
            _etaText = "";
            _stageIndex = -1;
            MarkStages(-1);

            if (wasStalled && _diagnostics is not null)
            {
                string workerPidTag = _workerPid is { } workerPid
                    ? string.Create(CultureInfo.InvariantCulture, $" worker_pid={workerPid}")
                    : "";
                string stallDetail = string.Create(CultureInfo.InvariantCulture,
                    $"User cancelled after stall at stage '{cancelledStage}' ({cancelledProgress:0}%). elapsed={elapsed.TotalSeconds:0.0}s quiet={quiet.TotalSeconds:0.0}s zero_cpu={zeroCpu.TotalSeconds:0.0}s silent={silent.TotalSeconds:0.0}s last_cpu={cpu:0}%{workerPidTag}");
                var inputs = BuildDiagnosticInputs(CancelledAfterStallTitle, stallDetail, cancelledStage, now);
                _diagnosticPath = await Task.Run(() => _diagnostics.Capture(inputs));
                OnPropertyChanged(nameof(DiagnosticPath));
                OnPropertyChanged(nameof(HasDiagnostic));
                OnPropertyChanged(nameof(DiagnosticName));
                RefreshCommands();

                if (_diagnosticPath is not null)
                {
                    RecordRunEvent($"cancel-after-stall diagnostic bundle saved: {_diagnosticPath}");
                    _feedback = $"Conversion cancelled — diagnostics saved to {_diagnosticPath}";
                }
                else
                {
                    _feedback = "Conversion cancelled";
                }
            }
            else
            {
                _feedback = "Conversion cancelled";
            }
        }
        catch (Exception ex)
        {
            if (generation != _generation) return;
            string failedStage = _stage;
            double failedProgress = _progress;
            _lastFailedStage = failedStage;
            _error = ex.Message;
            _errorTitle = ConversionFailedTitle;
            _stage = "";
            MarkStages(Math.Max(_stageIndex, 0), failed: true);

            RecordRunEvent(string.Create(CultureInfo.InvariantCulture,
                $"conversion failed stage={failedStage} progress={failedProgress:0}% mode={_requestedMode} resolved={_resolvedMode ?? "unknown"}{(_workerPid is { } pid ? $" pid={pid}" : "")} error={ex.Message}"));

            // A bundle is the difference between a bug report and a screenshot. It is written off
            // the UI thread: hashing the model is disk work, and the window must stay alive.
            if (_diagnostics is not null)
            {
                var inputs = BuildDiagnosticInputs(_errorTitle, ex.Message, failedStage, _utcNow());
                _diagnosticPath = await Task.Run(() => _diagnostics.Capture(inputs));
                OnPropertyChanged(nameof(DiagnosticPath));
                OnPropertyChanged(nameof(HasDiagnostic));
                OnPropertyChanged(nameof(DiagnosticName));
                RefreshCommands();
            }
        }
        finally
        {
            StopTicker();
            _activity.Stop();
            OnPropertyChanged(nameof(ActivityText));
            if (ReferenceEquals(_conversion, cancellation)) _conversion = null;
            cancellation.Dispose();
            EndBusy();
        }
    }

    public void Cancel()
    {
        _conversion?.Cancel();
        _loadCts?.Cancel();
    }

    public void Clear()
    {
        _conversion?.Cancel();
        _loadCts?.Cancel();
        _loadGeneration++;      // a probe still running must not resurrect the cleared source
        _generation++;
        _sourcePath = null;
        _sourceInfo = null;
        _lastSourcePreview = null;
        _result = null;
        _showSourceMesh = false;
        _mix = FaceMix.Empty;
        _progress = 0;
        _stage = "";
        _lastFailedStage = "";
        _resolvedMode = null;
        _workerPid = null;
        _etaText = "";
        _stageIndex = -1;
        _feedback = null;
        SyncStageLabels();
        MarkStages(-1);
        _error = null;
        _errorTitle = ConversionFailedTitle;
        _diagnosticPath = null;
        Warnings.Clear();
        SourceCleared?.Invoke(this, EventArgs.Empty);
        OnAllChanged();
        RefreshCommands();
    }

    // ── internals ────────────────────────────────────────────────────
    private void Save(string? pipelinePath)
    {
        if (pipelinePath is null)
        {
            SetFeedback("Export unavailable: convert a model first");
            return;
        }

        var isIges = Path.GetExtension(pipelinePath).Equals(".igs", StringComparison.OrdinalIgnoreCase);
        if (!File.Exists(pipelinePath))
        {
            // The pipeline writes into the temp directory; the OS may have cleaned it since.
            SetFeedback("Export unavailable: the conversion output is no longer on disk");
            return;
        }

        var filter = isIges ? "IGES (*.igs)|*.igs" : "STEP (*.step)|*.step";
        var extension = isIges ? ".igs" : ".step";
        var stem = HasSource ? Path.GetFileNameWithoutExtension(SourceName) : "part";
        var target = _dialogs.PickSave(filter, stem + extension,
                                       initialDirectory: _preferences.DefaultOutputFolder);
        if (target is null) return;      // the user closed the dialog: no news is good news

        try
        {
            File.Copy(pipelinePath, target, overwrite: true);
            SetFeedback($"Saved {Path.GetFileName(target)}");
        }
        catch (Exception ex)
        {
            // Export problems belong next to the action that caused them (the status bar), not in
            // the source rail's card, and they are not conversion failures.
            SetFeedback($"Export failed: {ex.Message}");
        }
    }

    /// <summary>Copies the captured bundle where the user wants it; the original stays in %TEMP%.</summary>
    private void SaveDiagnosticBundle()
    {
        if (_diagnosticPath is null || !File.Exists(_diagnosticPath))
        {
            SetFeedback("Diagnostic bundle is no longer on disk");
            return;
        }

        var target = _dialogs.PickSave("Zip archive (*.zip)|*.zip", Path.GetFileName(_diagnosticPath),
                                       initialDirectory: _preferences.DefaultOutputFolder);
        if (target is null) return;

        try
        {
            File.Copy(_diagnosticPath, target, overwrite: true);
            SetFeedback($"Saved {Path.GetFileName(target)}");
        }
        catch (Exception ex)
        {
            SetFeedback($"Could not save the bundle: {ex.Message}");
        }
    }

    /// <summary>Copies the four lines a bug report actually needs, onto the clipboard, with no
    /// dialog in the way. The path it names always exists: the bundle when one was captured, the
    /// live log otherwise.</summary>
    private void CopyDiagnostics()
    {
        string evidence = _diagnosticPath is { } bundle && File.Exists(bundle)
            ? $"bundle: {bundle}"
            : $"log: {App.LogFilePath}";

        string version = typeof(MainViewModel).Assembly.GetName().Version?.ToString(3) ?? "unknown";
        string failure = HasError ? $"{_errorTitle}: {_error}" : "no failure recorded";
        string reportedStage = !string.IsNullOrEmpty(_stage) ? _stage
            : !string.IsNullOrEmpty(_lastFailedStage) ? _lastFailedStage
            : "none";

        _clipboard.SetText(string.Join(Environment.NewLine, new[]
        {
            $"Meshsmith {version} · {DateTime.Now:yyyy-MM-dd HH:mm:ss zzz}",
            failure,
            $"stage: {reportedStage}",
            evidence
        }));

        SetFeedback("Diagnostics copied");
    }

    /// <summary>Captures a diagnostic bundle (latest log, report/settings, and active model) on
    /// demand into <c>%TEMP%\meshsmith-diag-*.zip</c>, stores its path, and copies the path to the
    /// clipboard cleanly. Usable after failure, after cancellation, while running, or when idle.</summary>
    public async Task<string?> ExportDiagnosticsAsync()
    {
        if (_diagnostics is null) return null;

        var now = _utcNow();
        RecordRunEvent("manual diagnostic export requested");

        string reportedStage = !string.IsNullOrEmpty(_stage) ? _stage
            : !string.IsNullOrEmpty(_lastFailedStage) ? _lastFailedStage
            : _result is not null ? "completed"
            : "idle";

        string title = HasError ? _errorTitle
            : IsBusy ? "MANUAL DIAGNOSTIC EXPORT (IN PROGRESS)"
            : "MANUAL DIAGNOSTIC EXPORT";

        string summary;
        if (HasError)
        {
            summary = _error!;
        }
        else if (IsBusy && _activity.Running)
        {
            summary = string.Create(CultureInfo.InvariantCulture,
                $"Conversion in progress at stage '{reportedStage}' ({_progress:0}%). elapsed={_activity.Elapsed(now).TotalSeconds:0.0}s quiet={_activity.QuietFor(now).TotalSeconds:0.0}s zero_cpu={_activity.ZeroCpuFor(now).TotalSeconds:0.0}s last_cpu={_activity.LastCpuPercent:0}%");
        }
        else if (_result is not null)
        {
            summary = string.Create(CultureInfo.InvariantCulture,
                $"Last conversion succeeded: kind={_result.Kind} faces={_result.FaceCount} solids={_result.SolidCount} valid={_result.IsValidSolid} elapsed={_result.ElapsedSeconds:0.00}s");
        }
        else if (!string.IsNullOrWhiteSpace(_feedback))
        {
            summary = _feedback;
        }
        else
        {
            summary = HasSource
                ? $"Session snapshot with model loaded ({SourceName})"
                : "Session diagnostic snapshot (no model loaded)";
        }

        var inputs = BuildDiagnosticInputs(title, summary, reportedStage, now);
        var path = await Task.Run(() => _diagnostics.Capture(inputs));
        if (path is null)
        {
            SetFeedback("Could not export diagnostics");
            return null;
        }

        _diagnosticPath = path;
        OnPropertyChanged(nameof(DiagnosticPath));
        OnPropertyChanged(nameof(HasDiagnostic));
        OnPropertyChanged(nameof(DiagnosticName));
        RefreshCommands();

        try
        {
            _clipboard.SetText(path);
        }
        catch (Exception)
        {
            // A busy clipboard must never hide the exported bundle path.
        }

        RecordRunEvent($"diagnostics exported: {path}");
        SetFeedback($"Diagnostics saved to {path} (path copied)");
        return path;
    }

    private void ApplyProgress(ConversionProgress progress, int generation)
    {
        if (generation != _generation) return;   // stale reporter from a superseded conversion

        var now = _utcNow();

        if (progress.WorkerPid is { } pid && _workerPid != pid)
        {
            _workerPid = pid;
            RecordRunEvent($"worker pid={pid}");
            OnPropertyChanged(nameof(WorkerPid));
        }

        string? resolved = progress.ResolvedMode;
        if (resolved is null && !progress.IsBeat)
            resolved = InferResolvedMode(_requestedMode, _resolvedMode, progress.Stage, progress.Fraction);

        if (resolved is not null && !string.Equals(_resolvedMode, resolved, StringComparison.OrdinalIgnoreCase))
        {
            _resolvedMode = resolved;
            RecordRunEvent($"mode resolved requested={_requestedMode} resolved={_resolvedMode}");
            if (string.Equals(_resolvedMode, "Freeform", StringComparison.OrdinalIgnoreCase))
            {
                SyncStageLabels(ConversionMode.Freeform);
                _eta.SetMode(ConversionMode.Freeform);
            }
            else if (string.Equals(_resolvedMode, "Prismatic", StringComparison.OrdinalIgnoreCase))
            {
                SyncStageLabels(ConversionMode.Prismatic);
                _eta.SetMode(ConversionMode.Prismatic);
            }
            OnPropertyChanged(nameof(ResolvedMode));
        }

        // A beat proves the child is alive and busy; it says nothing about where the work is.
        if (progress.IsBeat)
        {
            _activity.Beat(progress.CpuPercent, now);
            CheckZeroCpuStallWarning(now);
            OnPropertyChanged(nameof(ActivityText));
            return;
        }

        _activity.Progress(now);
        _lastStallWarningBucket = 0;

        double clamped = Math.Clamp(progress.Fraction, 0, 1);
        bool stageChanged = !string.Equals(progress.Stage, _lastLoggedStage, StringComparison.Ordinal);
        bool fractionJumped = _lastLoggedFraction < 0 || Math.Abs(clamped - _lastLoggedFraction) >= 0.05 - 1e-9;
        if (stageChanged || fractionJumped)
        {
            _lastLoggedStage = progress.Stage;
            _lastLoggedFraction = clamped;
            string detail = string.IsNullOrWhiteSpace(progress.Detail) ? "" : $" ({progress.Detail})";
            string modeTag = _resolvedMode is null ? "" : $" mode={_resolvedMode}";
            RecordRunEvent(string.Create(CultureInfo.InvariantCulture,
                $"stage {progress.Stage}{detail} {clamped * 100:0}%{modeTag} at {now.ToLocalTime():HH:mm:ss}"));
        }

        _eta.Report(progress.Stage, progress.Fraction, now);
        _etaText = _eta.Text(now);

        _progress = clamped * 100;
        _stage = progress.Stage;
        int index = Array.IndexOf(StageKeys, progress.Stage);
        if (index >= 0)
        {
            _stageIndex = index;
            MarkStages(index);
        }
        OnPropertyChanged(nameof(Progress));
        OnPropertyChanged(nameof(ProgressShare));
        OnPropertyChanged(nameof(ProgressText));
        OnPropertyChanged(nameof(EtaText));
        OnPropertyChanged(nameof(StageText));
        OnPropertyChanged(nameof(ActivityText));
    }

    private void CheckZeroCpuStallWarning(DateTime now)
    {
        TimeSpan zeroCpu = _activity.ZeroCpuFor(now);
        if (zeroCpu < TimeSpan.FromSeconds(15)) return;

        int bucket = (int)(zeroCpu.TotalSeconds / 15.0);
        if (bucket <= _lastStallWarningBucket) return;

        _lastStallWarningBucket = bucket;
        RecordRunEvent(string.Create(CultureInfo.InvariantCulture,
            $"0% CPU stall warning: stage={_stage} progress={_progress:0}% elapsed={_activity.Elapsed(now).TotalSeconds:0.0}s quiet={_activity.QuietFor(now).TotalSeconds:0.0}s zero_cpu={zeroCpu.TotalSeconds:0.0}s{(_workerPid is { } pid ? $" pid={pid}" : "")}"));
    }

    internal static string? InferResolvedMode(ConversionMode requested, string? currentResolved,
                                              string stage, double fraction)
    {
        if (requested != ConversionMode.Auto) return requested.ToString();

        if (string.Equals(stage, "recognising", StringComparison.OrdinalIgnoreCase))
        {
            if (Math.Abs(fraction - 0.20) > 0.001) return "Freeform";
            return currentResolved ?? "Prismatic";
        }

        if (string.Equals(stage, "building", StringComparison.OrdinalIgnoreCase))
        {
            if (fraction < 0.549) return "Freeform";
            return currentResolved ?? "Prismatic";
        }

        return currentResolved;
    }

    private void RecordRunEvent(string message)
    {
        _log(message);
        lock (_runEventsGate)
        {
            if (_runEvents.Count >= MaxRunEvents) _runEvents.RemoveAt(0);
            _runEvents.Add($"{_utcNow().ToLocalTime():HH:mm:ss.fff} {message}");
        }
    }

    private IReadOnlyList<string> SnapshotRunEvents()
    {
        lock (_runEventsGate) return _runEvents.ToArray();
    }

    private DiagnosticInputs BuildDiagnosticInputs(string title, string detail, string stage, DateTime nowUtc)
    {
        var settings = CurrentSettings;
        string requestedMode = settings.Mode.ToString();
        string? resolvedMode = _resolvedMode ?? (settings.Mode == ConversionMode.Auto ? null : requestedMode);
        return new DiagnosticInputs(
            _sourcePath,
            title,
            detail,
            stage,
            typeof(MainViewModel).Assembly.GetName().Version?.ToString() ?? "unknown",
            nowUtc,
            BuildSettingsSummary(settings, resolvedMode),
            RequestedMode: requestedMode,
            ResolvedMode: resolvedMode,
            WorkerPid: _workerPid,
            RunEvents: SnapshotRunEvents());
    }

    private static string BuildSettingsSummary(ConversionSettings settings, string? resolvedMode) =>
        string.Create(CultureInfo.InvariantCulture,
            $"mode={settings.Mode}{(resolvedMode is not null && !string.Equals(resolvedMode, settings.Mode.ToString(), StringComparison.OrdinalIgnoreCase) ? $"->{resolvedMode}" : "")} detail={settings.FreeformDetail} units={settings.InputUnits} repair={settings.Repair} verify={settings.VerifyArtifacts} iges={settings.WriteIges}") +
        (settings.ToleranceOverride is { } tolVal ? string.Create(CultureInfo.InvariantCulture, $" tol={tolVal:G}") : "") +
        (settings.ThickenMm is { } thVal ? string.Create(CultureInfo.InvariantCulture, $" thicken={thVal:G}") : "") +
        (settings.AutoAlign ? " align=true" : "") +
        (settings.Symmetry != SymmetryMode.AutoTopology ? $" symmetry={settings.Symmetry}" : "");

    private void StartTicker()
    {
        _ticker?.Dispose();
        _ticker = new Timer(_ => Post(() =>
        {
            CheckZeroCpuStallWarning(_utcNow());
            OnPropertyChanged(nameof(ActivityText));
        }), null, 250, 250);
    }

    private void StopTicker()
    {
        _ticker?.Dispose();
        _ticker = null;
    }

    /// <summary>Inline without a UI context (tests), posted to it otherwise.</summary>
    private void Post(Action action)
    {
        if (_ui is null) action();
        else _ui.Post(_ => action(), null);
    }

    /// <summary>Everything before <paramref name="activeIndex"/> is Done, that one is Active, the rest Pending.</summary>
    private void MarkStages(int activeIndex, bool failed = false)
    {
        for (int i = 0; i < Stages.Count; i++)
        {
            Stages[i].State = i < activeIndex ? StageState.Done
                : i == activeIndex ? (failed ? StageState.Failed : StageState.Active)
                : StageState.Pending;
        }
    }

    private void SetError(string message, string? title = null)
    {
        _error = message;
        _errorTitle = title ?? ConversionFailedTitle;
        OnPropertyChanged(nameof(ErrorText));
        OnPropertyChanged(nameof(ErrorTitle));
        OnPropertyChanged(nameof(HasError));
    }

    private void SetFeedback(string message)
    {
        _feedback = message;
        OnPropertyChanged(nameof(StatusRight));
    }

    private void BeginBusy()
    {
        _busyOperations++;
        _isBusy = true;
    }

    /// <summary>Pairs with <see cref="BeginBusy"/>; the flag clears only when the last one leaves.</summary>
    private void EndBusy()
    {
        if (_busyOperations > 0) _busyOperations--;
        _isBusy = _busyOperations > 0;
        OnAllChanged();
        RefreshCommands();
    }

    private ConversionSettings CurrentSettings => new(_preferences.Repair,
                                                      _preferences.VerifyArtifacts,
                                                      ParseTolerance(),
                                                      _preferences.Mode,
                                                      _preferences.FreeformDetail,
                                                      ParseThicken(),
                                                      _autoAlign,
                                                      _preferences.InputUnits,
                                                      _preferences.WriteIges,
                                                      _strictSymmetry ? SymmetryMode.StrictSymmetric : SymmetryMode.AutoTopology);

    private void SyncStageLabels(ConversionMode? effectiveMode = null)
    {
        var mode = effectiveMode ?? _preferences.Mode;
        string[] labels = mode == ConversionMode.Freeform
            ? new[] { "Read mesh", "Clean & remesh", "Fit & surface", "Sew & export", "Validate" }
            : new[] { "Read mesh", "Recognise surfaces", "Build faces", "Sew solid", "Validate" };
        for (int i = 0; i < Math.Min(Stages.Count, labels.Length); i++)
            Stages[i].Name = labels[i];
    }

    /// <summary>Records the file the user just opened and writes the list straight through: the
    /// recent list is the one setting whose whole point is surviving a crash, not a clean close.</summary>
    private void RememberRecent(string path)
    {
        // The property of the same name shadows the static class inside this type.
        var updated = Services.RecentFiles.Touch(RecentFiles, path);
        RecentFiles.Clear();
        foreach (var entry in updated) RecentFiles.Add(entry);
        OnPropertyChanged(nameof(HasRecentFiles));

        _preferences = _preferences with { Recent = updated };
        _settings?.Save(_preferences);
    }

    /// <summary>A missing file is a fact about the disk, not an error: the entry is dropped with a
    /// sentence in the status bar and nothing else happens.</summary>
    public async Task OpenRecentAsync(string? path)
    {
        if (string.IsNullOrEmpty(path)) return;

        if (!File.Exists(path))
        {
            var kept = Services.RecentFiles.Without(RecentFiles, path);
            RecentFiles.Clear();
            foreach (var entry in kept) RecentFiles.Add(entry);
            OnPropertyChanged(nameof(HasRecentFiles));
            _preferences = _preferences with { Recent = kept };
            _settings?.Save(_preferences);
            SetFeedback($"Removed {Path.GetFileName(path)}: the file is no longer on disk");
            return;
        }

        await LoadFileAsync(path);
    }

    /// <summary>Both separators, because the machine is Turkish and the datasheets are not.</summary>
    private double? ParseTolerance() =>
        Services.ToleranceInput.TryParse(_toleranceInput, out double value) ? value : null;

    private double? ParseThicken() =>
        Services.ToleranceInput.TryParse(_thickenInput, out double value) && value > 0 ? value : null;

    private void RefreshCommands()
    {
        OpenCommand.RaiseCanExecuteChanged();
        ConvertCommand.RaiseCanExecuteChanged();
        CancelCommand.RaiseCanExecuteChanged();
        SaveStepCommand.RaiseCanExecuteChanged();
        SaveIgesCommand.RaiseCanExecuteChanged();
        ClearCommand.RaiseCanExecuteChanged();
        SaveDiagnosticBundleCommand.RaiseCanExecuteChanged();
        CopyDiagnosticsCommand.RaiseCanExecuteChanged();
        ExportDiagnosticsCommand.RaiseCanExecuteChanged();
        ReRunCommand.RaiseCanExecuteChanged();
    }

    /// <summary>Runs inline when there is no UI context (tests), posts to the UI otherwise.</summary>
    private sealed class UiProgress : IProgress<ConversionProgress>
    {
        private readonly Action<ConversionProgress> _apply;
        private readonly SynchronizationContext? _ui;

        public UiProgress(Action<ConversionProgress> apply, SynchronizationContext? ui)
        {
            _apply = apply;
            _ui = ui;
        }

        public void Report(ConversionProgress value)
        {
            if (_ui is null) _apply(value);
            else _ui.Post(_ => _apply(value), null);
        }
    }
}
