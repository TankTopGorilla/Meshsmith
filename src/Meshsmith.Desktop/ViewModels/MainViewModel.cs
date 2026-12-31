using System.Collections.ObjectModel;
using System.Globalization;
using System.Text.Json;
using Meshsmith.Core.Export;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Import;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Report;
using Meshsmith.Desktop.Controls;
using Meshsmith.Desktop.Mvvm;
using Meshsmith.Desktop.Services;

namespace Meshsmith.Desktop.ViewModels;

/// <summary>Main cross-platform MVVM ViewModel coordinating mesh probing, pre-run unit advising,
/// out-of-process worker conversion, 3D inspection modes, metrology KPIs, exports, and diagnostics.</summary>
public sealed class MainViewModel : ObservableObject
{
    private const int MaxRunEvents = 120;
    private const double SurfaceMixBarMaxWidth = 220.0;

    private readonly IDesktopDialogService _dialogs;
    private readonly IDesktopConversionService _converter;
    private readonly IDesktopMeshProbe _probe;
    private readonly IDesktopDiagnosticService _diagnostics;
    private readonly DesktopSettingsStore? _settingsStore;
    private readonly Action<Action> _uiDispatch;
    private readonly Func<DateTime> _utcNow;
    private readonly Func<string, string, string, CancellationToken, CrossSectionExportResult> _exportSections;
    private readonly Action<ConversionResult, string, string?, string?> _exportHtmlReport;

    private readonly DesktopActivityClock _activityClock = new();
    private readonly DesktopEtaEstimator _etaEstimator = new();
    private readonly object _runEventsGate = new();
    private readonly List<string> _runEvents = new();
    private Timer? _statusTicker;

    private DesktopSettings _settings;
    private CancellationTokenSource? _conversionCts;
    private CancellationTokenSource? _loadCts;
    private int _loadGeneration;
    private int _sourceGeneration;

    private string? _sourcePath;
    private DesktopMeshInfo _sourceInfo;
    private string _sourceFormat = "";
    private string _sourceUnitNote = "";
    private SourcePreviewMesh? _sourcePreview;
    private MeshUnitAdvisory? _unitAdvisory;
    private bool _unitAdvisoryDismissed;

    private ConversionResult? _result;
    private PreviewMeshData? _cadPreview;
    private CadSceneData? _viewportScene;
    private CadDisplayMode _displayMode = CadDisplayMode.Solid;
    private bool _showBoundaryEdges = true;
    private bool _showIsoCurves;
    private bool _showGrid = true;
    private bool _showAxes = true;
    private bool _isOrthographic;

    private string _toleranceInput = "";
    private string _thickenInput = "";
    private double[]? _customDatumNormal;
    private string? _customDatumSourceLabel;
    private readonly List<double[]> _lockedHoleCenters = new();

    private bool _isBusy;
    private int _busyOps;
    private double _progressPercent;
    private string _stageText = "Ready";
    private string _stageDetailText = "";
    private string _etaText = "";
    private string _activityText = "";
    private string _statusMessage = "Open a 3D mesh (.stl, .obj, .ply, .glb, .gltf, .fbx, .3mf) to begin.";
    private string? _errorMessage;
    private string? _lastDiagnosticPath;
    private string? _resolvedMode;

    public MainViewModel(
        IDesktopDialogService dialogs,
        IDesktopConversionService converter,
        IDesktopMeshProbe probe,
        IDesktopDiagnosticService? diagnostics = null,
        DesktopSettingsStore? settingsStore = null,
        DesktopSettings? initialSettings = null,
        Action<Action>? uiDispatch = null,
        Func<DateTime>? utcNow = null,
        Func<string, string, string, CancellationToken, CrossSectionExportResult>? exportSections = null,
        Action<ConversionResult, string, string?, string?>? exportHtmlReport = null)
    {
        _dialogs = dialogs ?? throw new ArgumentNullException(nameof(dialogs));
        _converter = converter ?? throw new ArgumentNullException(nameof(converter));
        _probe = probe ?? throw new ArgumentNullException(nameof(probe));
        _diagnostics = diagnostics ?? new DesktopDiagnosticService();
        _settingsStore = settingsStore;
        _uiDispatch = uiDispatch ?? (action => action());
        _utcNow = utcNow ?? (() => DateTime.UtcNow);
        _exportSections = exportSections ?? ((stepPath, outDir, baseName, ct) =>
            CrossSectionExporter.ExportFromStepFile(stepPath, outDir, baseName, planeOffsetsMm: null, cancellationToken: ct));
        _exportHtmlReport = exportHtmlReport ?? MetrologyReportWriter.WriteReport;
        _settings = initialSettings ?? settingsStore?.Load() ?? DesktopSettings.Default;

        OpenMeshCommand = new AsyncRelayCommand(OpenMeshAsync, () => !IsBusy);
        ConvertCommand = new AsyncRelayCommand(ConvertAsync, () => HasSource && !IsBusy);
        CancelCommand = new RelayCommand(Cancel, () => IsBusy);
        SaveStepCommand = new AsyncRelayCommand(SaveStepAsync, () => CanExportStep);
        SaveIgesCommand = new AsyncRelayCommand(SaveIgesAsync, () => CanExportIges);
        ExportSectionsCommand = new AsyncRelayCommand(ExportSectionsAsync, () => CanExportStep);
        ExportHtmlReportCommand = new AsyncRelayCommand(ExportHtmlReportAsync, () => CanExportStep);
        ExportDiagnosticsCommand = new AsyncRelayCommand(ExportDiagnosticsAsync);
        ClearCommand = new RelayCommand(Clear, () => HasSource && !IsBusy);

        SwitchToInchesCommand = new RelayCommand(() => InputUnits = InputUnitMode.Inches, () => !IsBusy);
        SwitchToMetresCommand = new RelayCommand(() => InputUnits = InputUnitMode.Metres, () => !IsBusy);
        SwitchToMillimetresCommand = new RelayCommand(() => InputUnits = InputUnitMode.Millimetres, () => !IsBusy);
        DismissUnitAdvisoryCommand = new RelayCommand(DismissUnitAdvisory, () => ShowUnitAdvisoryBanner);
        ClearCustomDatumCommand = new RelayCommand(ClearCustomDatum, () => HasCustomDatumNormal);
        ClearLockedHolesCommand = new RelayCommand(ClearLockedHoles, () => LockedHoleCount > 0);
    }

    // ── Static option catalogs & dark CAD legend ─────────────────────
    public IReadOnlyList<OptionItem<InputUnitMode>> InputUnitItems { get; } = new[]
    {
        new OptionItem<InputUnitMode>(InputUnitMode.Auto, "Auto (format default)"),
        new OptionItem<InputUnitMode>(InputUnitMode.Millimetres, "Millimetres (mm)"),
        new OptionItem<InputUnitMode>(InputUnitMode.Centimetres, "Centimetres (cm)"),
        new OptionItem<InputUnitMode>(InputUnitMode.Metres, "Metres (m)"),
        new OptionItem<InputUnitMode>(InputUnitMode.Inches, "Inches (in)")
    };

    public IReadOnlyList<OptionItem<AlignmentMode>> AlignmentItems { get; } = new[]
    {
        new OptionItem<AlignmentMode>(AlignmentMode.None, "None (keep origin)"),
        new OptionItem<AlignmentMode>(AlignmentMode.Pca, "PCA Principal Axes"),
        new OptionItem<AlignmentMode>(AlignmentMode.Datum321, "3-2-1 Datum Plane")
    };

    public IReadOnlyList<OptionItem<FreeformDetailPreset>> DetailPresetItems { get; } = new[]
    {
        new OptionItem<FreeformDetailPreset>(FreeformDetailPreset.Coarse, "Coarse (fast, lighter faces)"),
        new OptionItem<FreeformDetailPreset>(FreeformDetailPreset.Medium, "Medium (balanced Class-A)"),
        new OptionItem<FreeformDetailPreset>(FreeformDetailPreset.Fine, "Fine (tightest curvature)")
    };

    public IReadOnlyList<OptionItem<SymmetryMode>> SymmetryItems { get; } = new[]
    {
        new OptionItem<SymmetryMode>(SymmetryMode.AutoTopology, "Auto Symmetry"),
        new OptionItem<SymmetryMode>(SymmetryMode.StrictSymmetric, "Strict Symmetric"),
        new OptionItem<SymmetryMode>(SymmetryMode.None, "None")
    };

    public IReadOnlyList<SurfaceLegendItem> SurfaceLegendItems { get; } = new[]
    {
        new SurfaceLegendItem("Plane", "#60A5FA", "Analytic flat face"),
        new SurfaceLegendItem("Cylinder", "#34D399", "Cylindrical boss / bore"),
        new SurfaceLegendItem("Cone", "#FBBF24", "Taper / chamfer"),
        new SurfaceLegendItem("Torus", "#A78BFA", "Fillet / toroidal blend"),
        new SurfaceLegendItem("Sphere", "#F472B6", "Spherical cap / dome"),
        new SurfaceLegendItem("NURBS", "#22D3EE", "Class-A B-Spline patch"),
        new SurfaceLegendItem("Faceted", "#94A3B8", "Fallback mesh patch")
    };

    // ── Commands ─────────────────────────────────────────────────────
    public AsyncRelayCommand OpenMeshCommand { get; }
    public AsyncRelayCommand ConvertCommand { get; }
    public RelayCommand CancelCommand { get; }
    public AsyncRelayCommand SaveStepCommand { get; }
    public AsyncRelayCommand SaveIgesCommand { get; }
    public AsyncRelayCommand ExportSectionsCommand { get; }
    public AsyncRelayCommand ExportHtmlReportCommand { get; }
    public AsyncRelayCommand ExportDiagnosticsCommand { get; }
    public RelayCommand ClearCommand { get; }
    public RelayCommand SwitchToInchesCommand { get; }
    public RelayCommand SwitchToMetresCommand { get; }
    public RelayCommand SwitchToMillimetresCommand { get; }
    public RelayCommand DismissUnitAdvisoryCommand { get; }
    public RelayCommand ClearCustomDatumCommand { get; }
    public RelayCommand ClearLockedHolesCommand { get; }

    // ── Observable Collections ───────────────────────────────────────
    public ObservableCollection<SurfaceCategoryItem> SurfaceMixItems { get; } = new();
    public ObservableCollection<string> Warnings { get; } = new();
    public ObservableCollection<string> ImportWarnings { get; } = new();

    // ── Source File Properties ───────────────────────────────────────
    public string? SourcePath => _sourcePath;
    public bool HasSource => !string.IsNullOrWhiteSpace(_sourcePath);
    public string SourceFileName => string.IsNullOrWhiteSpace(_sourcePath) ? "No mesh loaded" : Path.GetFileName(_sourcePath);
    public string SourceFormat => string.IsNullOrWhiteSpace(_sourceFormat) ? "—" : _sourceFormat;
    public string SourceTrianglesText => _sourceInfo.TriangleCount > 0 ? DesktopFormat.Count(_sourceInfo.TriangleCount) + " tris" : "—";
    public string SourceDimensionsText => _sourceInfo.TriangleCount > 0
        ? DesktopFormat.Dimensions(_sourceInfo.SizeX, _sourceInfo.SizeY, _sourceInfo.SizeZ)
        : "—";
    public string SourceUnitNote => _sourceUnitNote;

    // ── Unit Advisor Banner Properties ───────────────────────────────
    public MeshUnitAdvisory? UnitAdvisory => _unitAdvisory;
    public bool ShowUnitAdvisoryBanner => _unitAdvisory is not null && !_unitAdvisoryDismissed && InputUnits == InputUnitMode.Auto;
    public string UnitAdvisoryMessage => _unitAdvisory?.Message ?? "";
    public bool ShowSwitchToInchesButton =>
        ShowUnitAdvisoryBanner &&
        (_unitAdvisory?.SuggestedUnit == InputUnitMode.Inches || _unitAdvisory?.AlternateSuggestedUnit == InputUnitMode.Inches);
    public bool ShowSwitchToMetresButton =>
        ShowUnitAdvisoryBanner &&
        (_unitAdvisory?.SuggestedUnit == InputUnitMode.Metres || _unitAdvisory?.AlternateSuggestedUnit == InputUnitMode.Metres);
    public bool ShowSwitchToMillimetresButton =>
        ShowUnitAdvisoryBanner &&
        (_unitAdvisory?.SuggestedUnit == InputUnitMode.Millimetres || _unitAdvisory?.AlternateSuggestedUnit == InputUnitMode.Millimetres);

    // ── Conversion Preferences (persisted via DesktopSettingsStore) ──
    public DesktopSettings CurrentSettings => _settings;

    public ConversionMode Mode
    {
        get => _settings.ConversionMode;
        set
        {
            if (_settings.ConversionMode == value) return;
            UpdateSettings(_settings with { ConversionMode = value });
            OnPropertyChanged(nameof(Mode));
            OnPropertyChanged(nameof(IsModePrismatic));
            OnPropertyChanged(nameof(IsModeFreeform));
            OnPropertyChanged(nameof(IsModeHybrid));
            OnPropertyChanged(nameof(IsModeAuto));
            OnPropertyChanged(nameof(ShowFreeformOptions));
        }
    }

    public bool IsModePrismatic { get => Mode == ConversionMode.Prismatic; set { if (value) Mode = ConversionMode.Prismatic; } }
    public bool IsModeFreeform { get => Mode == ConversionMode.Freeform; set { if (value) Mode = ConversionMode.Freeform; } }
    public bool IsModeHybrid { get => Mode == ConversionMode.Hybrid; set { if (value) Mode = ConversionMode.Hybrid; } }
    public bool IsModeAuto { get => Mode == ConversionMode.Auto; set { if (value) Mode = ConversionMode.Auto; } }
    public bool ShowFreeformOptions => Mode != ConversionMode.Prismatic;

    public InputUnitMode InputUnits
    {
        get => _settings.InputUnitMode;
        set
        {
            if (_settings.InputUnitMode == value) return;
            UpdateSettings(_settings with { InputUnitMode = value });
            _unitAdvisoryDismissed = false;
            OnPropertyChanged(nameof(InputUnits));
            OnPropertyChanged(nameof(SelectedInputUnitItem));
            if (value != InputUnitMode.Auto)
                _unitAdvisory = null;
            NotifyUnitAdvisoryChanged();

            if (!string.IsNullOrWhiteSpace(_sourcePath) && !IsBusy)
                _ = ReprobeCurrentSourceAsync();
        }
    }

    public OptionItem<InputUnitMode> SelectedInputUnitItem
    {
        get => InputUnitItems.FirstOrDefault(i => i.Value == InputUnits) ?? InputUnitItems[0];
        set
        {
            if (value is not null)
                InputUnits = value.Value;
        }
    }

    public AlignmentMode Alignment
    {
        get => _settings.AlignmentMode;
        set
        {
            if (_settings.AlignmentMode == value) return;
            UpdateSettings(_settings with { AlignmentMode = value });
            OnPropertyChanged(nameof(Alignment));
            OnPropertyChanged(nameof(SelectedAlignmentItem));
        }
    }

    public OptionItem<AlignmentMode> SelectedAlignmentItem
    {
        get => AlignmentItems.FirstOrDefault(i => i.Value == Alignment) ?? AlignmentItems[0];
        set
        {
            if (value is not null)
                Alignment = value.Value;
        }
    }

    public StepSchema StepSchema
    {
        get => _settings.StepSchema;
        set
        {
            if (_settings.StepSchema == value) return;
            UpdateSettings(_settings with { StepSchema = value });
            OnPropertyChanged(nameof(StepSchema));
            OnPropertyChanged(nameof(IsStepAp242));
            OnPropertyChanged(nameof(IsStepAp214));
        }
    }

    public bool IsStepAp242 { get => StepSchema == StepSchema.Ap242; set { if (value) StepSchema = StepSchema.Ap242; } }
    public bool IsStepAp214 { get => StepSchema == StepSchema.Ap214; set { if (value) StepSchema = StepSchema.Ap214; } }

    public FreeformDetailPreset FreeformDetail
    {
        get => _settings.FreeformDetailPreset;
        set
        {
            if (_settings.FreeformDetailPreset == value) return;
            UpdateSettings(_settings with { FreeformDetailPreset = value });
            OnPropertyChanged(nameof(FreeformDetail));
            OnPropertyChanged(nameof(SelectedDetailPresetItem));
        }
    }

    public OptionItem<FreeformDetailPreset> SelectedDetailPresetItem
    {
        get => DetailPresetItems.FirstOrDefault(i => i.Value == FreeformDetail) ?? DetailPresetItems[1];
        set
        {
            if (value is not null)
                FreeformDetail = value.Value;
        }
    }

    public double CreaseAngleDeg
    {
        get => _settings.CreaseAngleDeg;
        set
        {
            double clamped = double.IsFinite(value) ? Math.Clamp(value, 5.0, 175.0) : 35.0;
            if (Math.Abs(_settings.CreaseAngleDeg - clamped) < 1e-6) return;
            UpdateSettings(_settings with { CreaseAngleDeg = clamped });
            OnPropertyChanged(nameof(CreaseAngleDeg));
            OnPropertyChanged(nameof(CreaseAngleLabel));
        }
    }

    public string CreaseAngleLabel =>
        string.Format(CultureInfo.InvariantCulture, "{0:0.#}°", CreaseAngleDeg);

    public bool PreserveMountingHoles
    {
        get => _settings.PreserveMountingHoles;
        set
        {
            if (_settings.PreserveMountingHoles == value) return;
            UpdateSettings(_settings with { PreserveMountingHoles = value });
            OnPropertyChanged(nameof(PreserveMountingHoles));
        }
    }

    public bool AdaptiveRefinement
    {
        get => _settings.AdaptiveRefinement;
        set
        {
            if (_settings.AdaptiveRefinement == value) return;
            UpdateSettings(_settings with { AdaptiveRefinement = value });
            OnPropertyChanged(nameof(AdaptiveRefinement));
        }
    }

    public SymmetryMode Symmetry
    {
        get => _settings.SymmetryMode;
        set
        {
            if (_settings.SymmetryMode == value) return;
            UpdateSettings(_settings with { SymmetryMode = value });
            OnPropertyChanged(nameof(Symmetry));
            OnPropertyChanged(nameof(SelectedSymmetryItem));
        }
    }

    public OptionItem<SymmetryMode> SelectedSymmetryItem
    {
        get => SymmetryItems.FirstOrDefault(i => i.Value == Symmetry) ?? SymmetryItems[0];
        set
        {
            if (value is not null)
                Symmetry = value.Value;
        }
    }

    public bool? ScanAwarePrismatic
    {
        get => _settings.ScanAwarePrismatic;
        set
        {
            if (_settings.ScanAwarePrismatic == value) return;
            UpdateSettings(_settings with { ScanAwarePrismatic = value });
            OnPropertyChanged(nameof(ScanAwarePrismatic));
            OnPropertyChanged(nameof(IsScanAwareAuto));
            OnPropertyChanged(nameof(IsScanAwareOn));
            OnPropertyChanged(nameof(IsScanAwareOff));
        }
    }

    public bool IsScanAwareAuto { get => ScanAwarePrismatic is null; set { if (value) ScanAwarePrismatic = null; } }
    public bool IsScanAwareOn { get => ScanAwarePrismatic == true; set { if (value) ScanAwarePrismatic = true; } }
    public bool IsScanAwareOff { get => ScanAwarePrismatic == false; set { if (value) ScanAwarePrismatic = false; } }

    public bool WriteIges
    {
        get => _settings.WriteIges;
        set
        {
            if (_settings.WriteIges == value) return;
            UpdateSettings(_settings with { WriteIges = value });
            OnPropertyChanged(nameof(WriteIges));
        }
    }

    public bool Repair
    {
        get => _settings.Repair;
        set
        {
            if (_settings.Repair == value) return;
            UpdateSettings(_settings with { Repair = value });
            OnPropertyChanged(nameof(Repair));
        }
    }

    public bool VerifyArtifacts
    {
        get => _settings.VerifyArtifacts;
        set
        {
            if (_settings.VerifyArtifacts == value) return;
            UpdateSettings(_settings with { VerifyArtifacts = value });
            OnPropertyChanged(nameof(VerifyArtifacts));
        }
    }

    public string ThickenInput
    {
        get => _thickenInput;
        set => SetProperty(ref _thickenInput, value ?? "");
    }

    public string ToleranceInput
    {
        get => _toleranceInput;
        set => SetProperty(ref _toleranceInput, value ?? "");
    }

    // ── Custom Datum Z & Locked Holes ────────────────────────────────
    public double[]? CustomDatumNormal => _customDatumNormal;
    public bool HasCustomDatumNormal => _customDatumNormal is { Length: 3 };
    public string CustomDatumLabel => _customDatumNormal is { Length: 3 } n
        ? string.Format(CultureInfo.InvariantCulture, "Datum Z ({0:0.00}, {1:0.00}, {2:0.00}){3}",
            n[0], n[1], n[2], string.IsNullOrWhiteSpace(_customDatumSourceLabel) ? "" : $" · {_customDatumSourceLabel}")
        : "";

    public IReadOnlyList<double[]> LockedHoleCenters => _lockedHoleCenters;
    public int LockedHoleCount => _lockedHoleCenters.Count;

    public void SetCustomDatumNormal(double[] normal, string? sourceLabel = null)
    {
        if (normal is not { Length: 3 }) return;
        double x = normal[0], y = normal[1], z = normal[2];
        double len = Math.Sqrt(x * x + y * y + z * z);
        if (!double.IsFinite(len) || len <= 1e-12) return;

        _customDatumNormal = new[] { x / len, y / len, z / len };
        _customDatumSourceLabel = sourceLabel;
        Alignment = AlignmentMode.Datum321;

        OnPropertyChanged(nameof(CustomDatumNormal));
        OnPropertyChanged(nameof(HasCustomDatumNormal));
        OnPropertyChanged(nameof(CustomDatumLabel));
        ClearCustomDatumCommand.NotifyCanExecuteChanged();
        StatusMessage = $"Custom 3-2-1 Datum Z locked to {CustomDatumLabel}.";
    }

    public void ClearCustomDatum()
    {
        _customDatumNormal = null;
        _customDatumSourceLabel = null;
        OnPropertyChanged(nameof(CustomDatumNormal));
        OnPropertyChanged(nameof(HasCustomDatumNormal));
        OnPropertyChanged(nameof(CustomDatumLabel));
        ClearCustomDatumCommand.NotifyCanExecuteChanged();
    }

    public void AddLockedHoleCenter(double x, double y, double z)
    {
        if (!double.IsFinite(x) || !double.IsFinite(y) || !double.IsFinite(z)) return;
        _lockedHoleCenters.Add(new[] { x, y, z });
        OnPropertyChanged(nameof(LockedHoleCenters));
        OnPropertyChanged(nameof(LockedHoleCount));
        ClearLockedHolesCommand.NotifyCanExecuteChanged();
    }

    public void ClearLockedHoles()
    {
        _lockedHoleCenters.Clear();
        OnPropertyChanged(nameof(LockedHoleCenters));
        OnPropertyChanged(nameof(LockedHoleCount));
        ClearLockedHolesCommand.NotifyCanExecuteChanged();
    }

    // ── Viewport State ───────────────────────────────────────────────
    public CadSceneData? ViewportScene
    {
        get => _viewportScene;
        private set
        {
            if (SetProperty(ref _viewportScene, value))
            {
                OnPropertyChanged(nameof(HasViewportScene));
                OnPropertyChanged(nameof(HasCadPreview));
                OnPropertyChanged(nameof(HasDeviationData));
                OnPropertyChanged(nameof(HasCurvatureData));
                OnPropertyChanged(nameof(HasIsoCurves));
                NotifyDeviationLegendChanged();
            }
        }
    }

    public bool HasViewportScene => _viewportScene is not null && (_viewportScene.HasCadGeometry || _viewportScene.HasSourceGeometry);
    public bool HasCadPreview => _viewportScene?.HasCadGeometry == true;
    public bool HasDeviationData => _viewportScene?.HasDeviationData == true;
    public bool HasCurvatureData => _viewportScene?.HasCurvatureData == true;
    public bool HasIsoCurves => _viewportScene?.HasIsoCurves == true;

    public CadDisplayMode DisplayMode
    {
        get => _displayMode;
        set
        {
            if (!SetProperty(ref _displayMode, value)) return;
            OnPropertyChanged(nameof(IsDisplaySolid));
            OnPropertyChanged(nameof(IsDisplaySourceMesh));
            OnPropertyChanged(nameof(IsDisplayDeviation));
            OnPropertyChanged(nameof(IsDisplayZebra));
            OnPropertyChanged(nameof(IsDisplayCurvature));
            NotifyDeviationLegendChanged();
        }
    }

    public bool IsDisplaySolid { get => DisplayMode == CadDisplayMode.Solid; set { if (value) DisplayMode = CadDisplayMode.Solid; } }
    public bool IsDisplaySourceMesh { get => DisplayMode == CadDisplayMode.SourceMesh; set { if (value) DisplayMode = CadDisplayMode.SourceMesh; } }
    public bool IsDisplayDeviation { get => DisplayMode == CadDisplayMode.DeviationHeatmap; set { if (value) DisplayMode = CadDisplayMode.DeviationHeatmap; } }
    public bool IsDisplayZebra { get => DisplayMode == CadDisplayMode.ZebraStripes; set { if (value) DisplayMode = CadDisplayMode.ZebraStripes; } }
    public bool IsDisplayCurvature { get => DisplayMode == CadDisplayMode.MeanCurvature; set { if (value) DisplayMode = CadDisplayMode.MeanCurvature; } }

    public bool ShowBoundaryEdges { get => _showBoundaryEdges; set => SetProperty(ref _showBoundaryEdges, value); }
    public bool ShowIsoCurves { get => _showIsoCurves; set => SetProperty(ref _showIsoCurves, value); }
    public bool ShowGrid { get => _showGrid; set => SetProperty(ref _showGrid, value); }
    public bool ShowAxes { get => _showAxes; set => SetProperty(ref _showAxes, value); }
    public bool IsOrthographic { get => _isOrthographic; set => SetProperty(ref _isOrthographic, value); }

    public bool ShowDeviationLegend => DisplayMode == CadDisplayMode.DeviationHeatmap && HasDeviationData;
    public double DeviationScaleMm => _viewportScene?.DeviationScaleMm ?? 0.0;
    public string DeviationLegendMaxPos => DesktopFormat.SignedMillimetres(+DeviationScaleMm, "0.000");
    public string DeviationLegendMidPos => DesktopFormat.SignedMillimetres(+DeviationScaleMm * 0.5, "0.000");
    public string DeviationLegendZero => "0.000 mm";
    public string DeviationLegendMidNeg => DesktopFormat.SignedMillimetres(-DeviationScaleMm * 0.5, "0.000");
    public string DeviationLegendMaxNeg => DesktopFormat.SignedMillimetres(-DeviationScaleMm, "0.000");

    // ── Right Inspector Properties ───────────────────────────────────
    public ConversionResult? Result => _result;
    public bool HasResult => _result is not null;
    public bool CanExportStep => _result is not null && !string.IsNullOrWhiteSpace(_result.StepPath) && File.Exists(_result.StepPath) && !IsBusy;
    public bool CanExportIges => _result is not null && !string.IsNullOrWhiteSpace(_result.IgesPath) && File.Exists(_result.IgesPath) && !IsBusy;

    public string VerdictLabel => _result is null
        ? "NO RESULT"
        : _result.IsValidSolid
            ? "VALID SOLID"
            : (_result.IsOpenShell ? "OPEN SHELL" : "INVALID / UNCLOSED");

    public bool IsVerdictSolid => _result?.IsValidSolid == true;
    public bool IsVerdictOpenShell => _result is { IsValidSolid: false, IsOpenShell: true };
    public bool IsVerdictInvalid => _result is { IsValidSolid: false, IsOpenShell: false };

    public string ArtifactBadgeLabel => _result?.Artifact?.Status switch
    {
        ArtifactStatus.Verified => "STEP VERIFIED",
        ArtifactStatus.Mismatch => "STEP MISMATCH",
        _ => "VERIFY SKIPPED"
    };

    public bool IsArtifactVerified => _result?.Artifact?.Status == ArtifactStatus.Verified;
    public bool IsArtifactMismatch => _result?.Artifact?.Status == ArtifactStatus.Mismatch;
    public string ArtifactDetail => _result?.Artifact?.Detail ?? "—";

    public string ResolvedModeChip => _result is null
        ? (_resolvedMode ?? Mode.ToString())
        : _result.Kind.ToUpperInvariant();

    public string StepSchemaChip => string.IsNullOrWhiteSpace(_result?.StepSchema)
        ? StepSchema.ToOcctSchemaString()
        : _result!.StepSchema;

    public string AlignmentChip => string.IsNullOrWhiteSpace(_result?.AlignmentApplied)
        ? Alignment.ToCliToken()
        : _result!.AlignmentApplied;

    public bool ShowScanAwareChip => _result?.ScanAwareApplied == true;
    public string ScanAwareChip => _result?.EstimatedNoiseMm is { } nm && double.IsFinite(nm) && nm > 0.0
        ? string.Format(CultureInfo.InvariantCulture, "SCAN-AWARE · ~{0:0.000} mm", nm)
        : "SCAN-AWARE";

    public string FacesText => _result is null ? "—" : DesktopFormat.Count(_result.FaceCount);
    public string SolidsText => _result is null ? "—" : DesktopFormat.Count(_result.SolidCount);
    public string VolumeText => _result is null ? "—" : DesktopFormat.Volume(_result.Volume);
    public string ElapsedText => _result is null ? "—" : DesktopFormat.Seconds(_result.ElapsedSeconds);

    public string P50Text => _result is null ? "—" : DesktopFormat.Millimetres(ResolveP50(_result));
    public string P95Text => _result is null ? "—" : DesktopFormat.Millimetres(ResolveP95(_result));
    public string P99Text => _result is null ? "—" : DesktopFormat.Millimetres(ResolveP99(_result));
    public string RmsText => _result is null ? "—" : DesktopFormat.Millimetres(ResolveRms(_result));
    public string SignedRangeText => _result?.Deviation is { SampleCount: > 0 } d
        ? DesktopFormat.SignedRange(d.MinSigned, d.MaxSigned)
        : "—";
    public string WithinToleranceText => _result?.Deviation is { SampleCount: > 0 } d
        ? DesktopFormat.Percent(d.WithinToleranceShare)
        : "—";
    public string BlendStripsText => _result is null ? "—" : DesktopFormat.Count(_result.BlendStripsBridged);
    public bool HasSurfaceMix => SurfaceMixItems.Count > 0;
    public bool HasWarnings => Warnings.Count > 0;
    public bool HasImportWarnings => ImportWarnings.Count > 0;
    public bool HasNoWarnings => Warnings.Count == 0 && ImportWarnings.Count == 0;

    // ── Bottom Status Bar Properties ─────────────────────────────────
    public bool IsBusy
    {
        get => _isBusy;
        private set
        {
            if (SetProperty(ref _isBusy, value))
                RefreshAllCommandStates();
        }
    }

    public double ProgressPercent { get => _progressPercent; private set => SetProperty(ref _progressPercent, value); }
    public string StageText { get => _stageText; private set => SetProperty(ref _stageText, value); }
    public string StageDetailText { get => _stageDetailText; private set => SetProperty(ref _stageDetailText, value); }
    public string EtaText { get => _etaText; private set => SetProperty(ref _etaText, value); }
    public string ActivityText { get => _activityText; private set => SetProperty(ref _activityText, value); }
    public string StatusMessage { get => _statusMessage; private set => SetProperty(ref _statusMessage, value); }

    public string? ErrorMessage
    {
        get => _errorMessage;
        private set
        {
            if (SetProperty(ref _errorMessage, value))
                OnPropertyChanged(nameof(HasError));
        }
    }

    public bool HasError => !string.IsNullOrWhiteSpace(_errorMessage);

    public string? LastDiagnosticPath
    {
        get => _lastDiagnosticPath;
        private set
        {
            if (SetProperty(ref _lastDiagnosticPath, value))
                OnPropertyChanged(nameof(HasLastDiagnosticPath));
        }
    }

    public bool HasLastDiagnosticPath => !string.IsNullOrWhiteSpace(_lastDiagnosticPath);

    // ── Actions ──────────────────────────────────────────────────────
    public DesktopConversionSettings BuildConversionSettings()
    {
        double? tol = DesktopFormat.TryParsePositiveDouble(_toleranceInput, out double parsedTol) ? parsedTol : null;
        double? thicken = DesktopFormat.TryParsePositiveDouble(_thickenInput, out double parsedThicken) ? parsedThicken : null;

        return new DesktopConversionSettings(
            Repair: Repair,
            VerifyArtifacts: VerifyArtifacts,
            WriteIges: WriteIges,
            ToleranceOverride: tol,
            Mode: Mode,
            InputUnits: InputUnits,
            StepSchema: StepSchema,
            Alignment: Alignment,
            FreeformDetail: FreeformDetail,
            CreaseAngleDeg: CreaseAngleDeg,
            PreserveMountingHoles: PreserveMountingHoles,
            AdaptiveRefinement: AdaptiveRefinement,
            Symmetry: Symmetry,
            ScanAwarePrismatic: ScanAwarePrismatic,
            ThickenMm: thicken,
            DatumNormalOverride: Alignment == AlignmentMode.Datum321 && _customDatumNormal is { Length: 3 } d
                ? (double[])d.Clone()
                : null,
            LockedHoleCenters: _lockedHoleCenters.Count > 0 ? _lockedHoleCenters.Select(h => (double[])h.Clone()).ToList() : null);
    }

    public async Task OpenMeshAsync()
    {
        string? picked = await _dialogs.PickOpenMeshAsync();
        if (!string.IsNullOrWhiteSpace(picked))
            await LoadFileAsync(picked);
    }

    public async Task LoadFileAsync(string path)
    {
        if (string.IsNullOrWhiteSpace(path)) return;

        // Cancel any in-flight conversion so dropping/loading a new mesh supersedes it cleanly.
        _conversionCts?.Cancel();
        _loadCts?.Cancel();
        _loadCts?.Dispose();
        _loadCts = new CancellationTokenSource();
        var ct = _loadCts.Token;
        int myGen = Interlocked.Increment(ref _loadGeneration);

        ErrorMessage = null;
        StageText = "Loading mesh";
        StageDetailText = Path.GetFileName(path);
        StatusMessage = $"Reading {Path.GetFileName(path)}…";
        EnterBusy();

        try
        {
            var unitMode = InputUnits;
            var probed = await Task.Run(() => _probe.Probe(path, unitMode, ct), ct);
            if (myGen != Volatile.Read(ref _loadGeneration))
                return;

            Interlocked.Increment(ref _sourceGeneration);
            ClearCustomDatum();
            ClearLockedHoles();
            _sourcePath = path;
            _sourceInfo = probed.Info;
            _sourceFormat = probed.SourceFormat;
            _sourceUnitNote = probed.UnitNote;
            _sourcePreview = probed.Preview;
            _unitAdvisory = probed.UnitAdvisory;
            _unitAdvisoryDismissed = false;
            _result = null;
            _cadPreview = null;
            _resolvedMode = null;

            SurfaceMixItems.Clear();
            Warnings.Clear();
            ImportWarnings.Clear();
            foreach (string w in probed.ImportWarnings)
                ImportWarnings.Add(w);

            DisplayMode = CadDisplayMode.SourceMesh;
            ViewportScene = new CadSceneData(null, _sourcePreview);

            RecordRecentFile(path);
            RecordRunEvent($"loaded {Path.GetFileName(path)} ({probed.SourceFormat}, {probed.Info.TriangleCount} tris, scale={probed.AppliedScale.ToString("G", CultureInfo.InvariantCulture)})");
            StageText = "Loaded";
            StageDetailText = $"{SourceFormat} · {SourceTrianglesText}";
            StatusMessage = $"Loaded {SourceFileName} ({SourceTrianglesText}, {SourceDimensionsText}).";

            NotifySourceChanged();
            NotifyUnitAdvisoryChanged();
            NotifyResultChanged();
        }
        catch (OperationCanceledException)
        {
            StageText = "Cancelled";
            StatusMessage = "Mesh load cancelled.";
        }
        catch (Exception ex)
        {
            ErrorMessage = ex.Message;
            StageText = "Load failed";
            StatusMessage = $"Could not open file: {ex.Message}";
            DesktopLog.Write($"load failed: {ex.GetType().Name}: {ex.Message}");
        }
        finally
        {
            ExitBusy();
        }
    }

    public async Task ConvertAsync()
    {
        if (string.IsNullOrWhiteSpace(_sourcePath) || IsBusy)
            return;

        string inputPath = _sourcePath;
        int mySourceGen = Volatile.Read(ref _sourceGeneration);
        var convSettings = BuildConversionSettings();

        _conversionCts?.Cancel();
        _conversionCts?.Dispose();
        _conversionCts = new CancellationTokenSource();
        var ct = _conversionCts.Token;

        ErrorMessage = null;
        ProgressPercent = 2.0;
        StageText = "Starting worker";
        StageDetailText = convSettings.Mode.ToString();
        EtaText = "";
        ActivityText = "0:00";
        StatusMessage = $"Converting {SourceFileName} out-of-process in Meshsmith.Worker…";
        _resolvedMode = convSettings.Mode == ConversionMode.Auto ? null : convSettings.Mode.ToString();

        var startUtc = _utcNow();
        _activityClock.Start(startUtc);
        _etaEstimator.Start(startUtc, _sourceInfo.TriangleCount, convSettings.Mode);
        StartTicker();
        EnterBusy();

        RecordRunEvent($"convert start mode={convSettings.Mode} units={convSettings.InputUnits} schema={convSettings.StepSchema} align={convSettings.Alignment}");

        var progress = new Progress<DesktopConversionProgress>(update => HandleConversionProgress(update, mySourceGen, ct));

        try
        {
            var result = await _converter.ConvertAsync(inputPath, convSettings, progress, ct);
            if (mySourceGen != Volatile.Read(ref _sourceGeneration))
                return;

            PreviewMeshData? loadedPreview = null;
            if (!string.IsNullOrWhiteSpace(result.PreviewPath) && File.Exists(result.PreviewPath))
            {
                loadedPreview = await Task.Run(() => PreviewMeshCodec.Read(result.PreviewPath), ct);
            }

            FacesDocument? facesDoc = await Task.Run(() => TryLoadFacesDocument(result.FacesPath), ct);
            if (mySourceGen != Volatile.Read(ref _sourceGeneration))
                return;

            _result = result;
            _cadPreview = loadedPreview;
            _resolvedMode = result.Kind;

            PopulateWarnings(result);
            PopulateSurfaceMix(result, facesDoc);

            ViewportScene = new CadSceneData(_cadPreview, _sourcePreview);
            DisplayMode = HasCadPreview ? CadDisplayMode.Solid : CadDisplayMode.SourceMesh;

            ProgressPercent = 100.0;
            StageText = result.IsValidSolid ? "Complete · Valid Solid" : (result.IsOpenShell ? "Complete · Open Shell" : "Complete");
            StageDetailText = $"{FacesText} faces · {ElapsedText}";
            EtaText = "";
            StatusMessage = $"Converted {SourceFileName} in {ElapsedText}: {FacesText} faces, {VerdictLabel}.";
            RecordRunEvent($"convert complete kind={result.Kind} faces={result.FaceCount} valid={result.IsValidSolid} elapsed={result.ElapsedSeconds.ToString("0.00", CultureInfo.InvariantCulture)}s");
            NotifyResultChanged();
        }
        catch (OperationCanceledException)
        {
            if (mySourceGen == Volatile.Read(ref _sourceGeneration))
            {
                StageText = "Cancelled";
                StageDetailText = "";
                ProgressPercent = 0.0;
                StatusMessage = "Conversion cancelled.";
            }
            RecordRunEvent("convert cancelled");
        }
        catch (Exception ex)
        {
            if (mySourceGen == Volatile.Read(ref _sourceGeneration))
            {
                ErrorMessage = ex.Message;
                StageText = "Conversion failed";
                StageDetailText = "";
                ProgressPercent = 0.0;
                StatusMessage = $"Conversion failed: {ex.Message}";
            }
            RecordRunEvent($"convert failed: {ex.Message}");
            DesktopLog.Write($"conversion error: {ex.GetType().Name}: {ex.Message}");
        }
        finally
        {
            StopTicker();
            _activityClock.Stop();
            _etaEstimator.Stop();
            ActivityText = "";
            EtaText = "";
            ExitBusy();
        }
    }

    public void Cancel()
    {
        _conversionCts?.Cancel();
        _loadCts?.Cancel();
        StatusMessage = "Cancelling…";
    }

    public async Task SaveStepAsync()
    {
        if (!CanExportStep || _result is null) return;
        string suggested = Path.GetFileNameWithoutExtension(_sourcePath ?? "part") + ".step";
        string? dest = await _dialogs.PickSaveStepAsync(suggested);
        if (string.IsNullOrWhiteSpace(dest)) return;

        try
        {
            await Task.Run(() => File.Copy(_result.StepPath, dest, overwrite: true));
            StatusMessage = $"Saved STEP to {dest}";
        }
        catch (Exception ex)
        {
            ErrorMessage = ex.Message;
            StatusMessage = $"Could not save STEP: {ex.Message}";
        }
    }

    public async Task SaveIgesAsync()
    {
        if (!CanExportIges || _result is null) return;
        string suggested = Path.GetFileNameWithoutExtension(_sourcePath ?? "part") + ".iges";
        string? dest = await _dialogs.PickSaveIgesAsync(suggested);
        if (string.IsNullOrWhiteSpace(dest)) return;

        try
        {
            await Task.Run(() => File.Copy(_result.IgesPath, dest, overwrite: true));
            StatusMessage = $"Saved IGES to {dest}";
        }
        catch (Exception ex)
        {
            ErrorMessage = ex.Message;
            StatusMessage = $"Could not save IGES: {ex.Message}";
        }
    }

    public async Task ExportSectionsAsync()
    {
        if (!CanExportStep || _result is null) return;
        string? folder = await _dialogs.PickFolderAsync("Select Folder for 2D Cross-Sections (DXF + SVG)");
        if (string.IsNullOrWhiteSpace(folder)) return;

        string baseName = Path.GetFileNameWithoutExtension(_sourcePath ?? "section");
        EnterBusy();
        StageText = "Exporting 2D sections";
        StageDetailText = "XY / XZ / YZ";
        try
        {
            var export = await Task.Run(() => _exportSections(_result.StepPath, folder, baseName, CancellationToken.None));
            StatusMessage = string.Create(CultureInfo.InvariantCulture,
                $"Exported {export.WrittenFiles.Count} DXF/SVG files ({export.TotalEntities} entities) to {folder}");
            StageText = "Sections exported";
            RecordRunEvent($"exported 2d sections to {folder} ({export.WrittenFiles.Count} files)");
        }
        catch (Exception ex)
        {
            ErrorMessage = ex.Message;
            StatusMessage = $"2D section export failed: {ex.Message}";
        }
        finally
        {
            ExitBusy();
        }
    }

    public async Task ExportHtmlReportAsync()
    {
        if (!CanExportStep || _result is null) return;
        string suggested = Path.GetFileNameWithoutExtension(_sourcePath ?? "metrology-report") + "-report.html";
        string? dest = await _dialogs.PickSaveHtmlReportAsync(suggested);
        if (string.IsNullOrWhiteSpace(dest)) return;

        try
        {
            string? srcName = string.IsNullOrWhiteSpace(_sourcePath) ? null : Path.GetFileName(_sourcePath);
            await Task.Run(() => _exportHtmlReport(_result, dest, srcName, _result.FacesPath));
            StatusMessage = $"Exported offline HTML metrology report to {dest}";
            RecordRunEvent($"exported HTML report to {dest}");
        }
        catch (Exception ex)
        {
            ErrorMessage = ex.Message;
            StatusMessage = $"HTML report export failed: {ex.Message}";
        }
    }

    public async Task ExportDiagnosticsAsync()
    {
        try
        {
            IReadOnlyList<string> eventsSnapshot;
            lock (_runEventsGate) eventsSnapshot = _runEvents.ToList();

            var req = new DesktopDiagnosticRequest(
                SourcePath: _sourcePath,
                Settings: _settings,
                Stage: StageText,
                LastError: ErrorMessage,
                Warnings: Warnings.ToList(),
                ImportWarnings: ImportWarnings.ToList(),
                RunEvents: eventsSnapshot,
                TimestampUtc: _utcNow());

            string zipPath = await Task.Run(() => _diagnostics.ExportBundle(req));
            LastDiagnosticPath = zipPath;
            StatusMessage = $"Diagnostics archive written to {zipPath}";
        }
        catch (Exception ex)
        {
            ErrorMessage = ex.Message;
            StatusMessage = $"Diagnostics export failed: {ex.Message}";
        }
    }

    public void Clear()
    {
        if (IsBusy) return;
        Interlocked.Increment(ref _sourceGeneration);
        ClearCustomDatum();
        ClearLockedHoles();
        _sourcePath = null;
        _sourceInfo = default;
        _sourceFormat = "";
        _sourceUnitNote = "";
        _sourcePreview = null;
        _unitAdvisory = null;
        _unitAdvisoryDismissed = false;
        _result = null;
        _cadPreview = null;
        _resolvedMode = null;
        ErrorMessage = null;
        SurfaceMixItems.Clear();
        Warnings.Clear();
        ImportWarnings.Clear();
        ViewportScene = null;
        StageText = "Ready";
        StageDetailText = "";
        ProgressPercent = 0.0;
        StatusMessage = "Workspace cleared.";

        NotifySourceChanged();
        NotifyUnitAdvisoryChanged();
        NotifyResultChanged();
    }

    public void DismissUnitAdvisory()
    {
        _unitAdvisoryDismissed = true;
        NotifyUnitAdvisoryChanged();
    }

    private async Task ReprobeCurrentSourceAsync()
    {
        if (string.IsNullOrWhiteSpace(_sourcePath)) return;
        string path = _sourcePath;
        var units = InputUnits;
        int myGen = Interlocked.Increment(ref _loadGeneration);

        try
        {
            var probed = await Task.Run(() => _probe.Probe(path, units, CancellationToken.None));
            if (myGen != Volatile.Read(ref _loadGeneration) || !string.Equals(_sourcePath, path, StringComparison.Ordinal))
                return;

            _sourceInfo = probed.Info;
            _sourceFormat = probed.SourceFormat;
            _sourceUnitNote = probed.UnitNote;
            _sourcePreview = probed.Preview;
            _unitAdvisory = probed.UnitAdvisory;

            ViewportScene = new CadSceneData(_cadPreview, _sourcePreview);
            NotifySourceChanged();
            NotifyUnitAdvisoryChanged();
            StatusMessage = $"Re-read {SourceFileName} as {units.DisplayLabel()}: {SourceDimensionsText}.";
        }
        catch (Exception ex)
        {
            DesktopLog.Write($"re-probe failed: {ex.Message}");
        }
    }

    private void HandleConversionProgress(DesktopConversionProgress update, int expectedSourceGen, CancellationToken ct)
    {
        _uiDispatch(() =>
        {
            if (ct.IsCancellationRequested || expectedSourceGen != Volatile.Read(ref _sourceGeneration))
                return;

            var now = _utcNow();
            if (!string.IsNullOrWhiteSpace(update.ResolvedMode))
            {
                _resolvedMode = update.ResolvedMode;
                if (Enum.TryParse<ConversionMode>(update.ResolvedMode, ignoreCase: true, out var parsedMode))
                    _etaEstimator.SetMode(parsedMode);
                OnPropertyChanged(nameof(ResolvedModeChip));
            }

            if (update.IsBeat)
            {
                _activityClock.Beat(update.CpuPercent, now);
            }
            else
            {
                _activityClock.Progress(now);
                _etaEstimator.Report(update.Stage, update.Fraction, now);
                ProgressPercent = Math.Clamp(update.Fraction * 100.0, 0.0, 99.0);
                StageText = FormatStageTitle(update.Stage);
                StageDetailText = update.Detail ?? (_resolvedMode ?? "");
            }

            ActivityText = _activityClock.Describe(now);
            EtaText = _etaEstimator.Text(now);
        });
    }

    private void StartTicker()
    {
        StopTicker();
        _statusTicker = new Timer(_ =>
        {
            _uiDispatch(() =>
            {
                if (!_activityClock.Running) return;
                var now = _utcNow();
                ActivityText = _activityClock.Describe(now);
                EtaText = _etaEstimator.Text(now);
            });
        }, null, TimeSpan.FromSeconds(1), TimeSpan.FromSeconds(1));
    }

    private void StopTicker()
    {
        _statusTicker?.Dispose();
        _statusTicker = null;
    }

    private void EnterBusy()
    {
        if (Interlocked.Increment(ref _busyOps) == 1)
            IsBusy = true;
    }

    private void ExitBusy()
    {
        if (Interlocked.Decrement(ref _busyOps) <= 0)
        {
            Interlocked.Exchange(ref _busyOps, 0);
            IsBusy = false;
        }
    }

    private void PopulateWarnings(ConversionResult result)
    {
        Warnings.Clear();
        ImportWarnings.Clear();
        foreach (string w in result.ImportWarnings) ImportWarnings.Add(w);
        foreach (string w in result.Warnings) Warnings.Add(w);
        OnPropertyChanged(nameof(HasWarnings));
        OnPropertyChanged(nameof(HasImportWarnings));
        OnPropertyChanged(nameof(HasNoWarnings));
    }

    private void PopulateSurfaceMix(ConversionResult result, FacesDocument? facesDoc)
    {
        SurfaceMixItems.Clear();

        int planes = 0, cylinders = 0, cones = 0, toruses = 0, spheres = 0, nurbs = 0, faceted = 0;

        if (facesDoc is not null)
        {
            planes = facesDoc.Summary.Planes;
            cylinders = facesDoc.Summary.Cylinders;
            cones = facesDoc.Summary.Cones;
            toruses = facesDoc.Summary.Toruses;
            spheres = facesDoc.Summary.Spheres;
            nurbs = facesDoc.Summary.Nurbs;
            faceted = facesDoc.Faces.Count(f => string.Equals(f.Category, "faceted", StringComparison.OrdinalIgnoreCase));
            if (faceted == 0 && facesDoc.Summary.FacetedTriangles > 0)
                faceted = facesDoc.Summary.FacetedTriangles;
        }
        else
        {
            nurbs = Math.Max(0, result.NurbsFaceCount);
            planes = Math.Max(0, result.AnalyticFaceCount);
            if (planes == 0 && nurbs == 0 && result.FaceCount > 0)
            {
                if (string.Equals(result.Kind, "freeform", StringComparison.OrdinalIgnoreCase))
                    nurbs = result.FaceCount;
                else
                    planes = result.FaceCount;
            }
            faceted = Math.Max(0, result.FacetedTriangles);
        }

        var rows = new (string Name, string Color, int Count)[]
        {
            ("Plane", "#60A5FA", planes),
            ("Cylinder", "#34D399", cylinders),
            ("Cone", "#FBBF24", cones),
            ("Torus", "#A78BFA", toruses),
            ("Sphere", "#F472B6", spheres),
            ("NURBS", "#22D3EE", nurbs),
            ("Faceted", "#94A3B8", faceted)
        };

        int total = rows.Sum(r => Math.Max(0, r.Count));
        if (total <= 0)
        {
            OnPropertyChanged(nameof(HasSurfaceMix));
            return;
        }

        foreach (var (name, color, count) in rows)
        {
            if (count <= 0) continue;
            double share = (double)count / total;
            SurfaceMixItems.Add(new SurfaceCategoryItem(name, color, count, share, Math.Max(4.0, share * SurfaceMixBarMaxWidth)));
        }

        OnPropertyChanged(nameof(HasSurfaceMix));
    }

    private static FacesDocument? TryLoadFacesDocument(string? facesPath)
    {
        if (string.IsNullOrWhiteSpace(facesPath) || !File.Exists(facesPath))
            return null;
        try
        {
            return JsonSerializer.Deserialize<FacesDocument>(File.ReadAllText(facesPath));
        }
        catch
        {
            return null;
        }
    }

    private static double ResolveP50(ConversionResult r) =>
        r.Deviation is { SampleCount: > 0 } d ? d.P50 : r.MedianDeviation;

    private static double ResolveP95(ConversionResult r) =>
        r.Deviation is { SampleCount: > 0 } d ? d.P95 : r.P95Deviation;

    private static double ResolveP99(ConversionResult r) =>
        r.Deviation is { SampleCount: > 0 } d ? d.P99 : Math.Max(r.P95Deviation, r.SurfaceDeviation);

    private static double ResolveRms(ConversionResult r) =>
        r.Deviation is { SampleCount: > 0 } d ? d.Rms : r.SurfaceDeviation;

    private static string FormatStageTitle(string? stage) => (stage ?? "").Trim().ToLowerInvariant() switch
    {
        "reading" => "Reading mesh",
        "recognising" => "Recognising surfaces",
        "building" => "Building B-Rep faces",
        "sewing" => "Sewing solid",
        "writing" => "Writing STEP / IGES",
        "verifying" => "Verifying artifacts",
        "validating" => "Measuring metrology",
        "" => "Working",
        var other => char.ToUpperInvariant(other[0]) + other[1..]
    };

    private void UpdateSettings(DesktopSettings next)
    {
        _settings = next;
        _settingsStore?.Save(next);
    }

    private void RecordRecentFile(string path)
    {
        var recent = _settings.RecentFiles
            .Where(p => !string.Equals(p, path, StringComparison.OrdinalIgnoreCase))
            .Prepend(path)
            .Take(8)
            .ToList();
        UpdateSettings(_settings with { RecentFiles = recent });
    }

    private void RecordRunEvent(string line)
    {
        string entry = string.Create(CultureInfo.InvariantCulture, $"{_utcNow():HH:mm:ss}Z {line}");
        lock (_runEventsGate)
        {
            _runEvents.Add(entry);
            while (_runEvents.Count > MaxRunEvents)
                _runEvents.RemoveAt(0);
        }
    }

    private void NotifySourceChanged()
    {
        OnPropertyChanged(nameof(SourcePath));
        OnPropertyChanged(nameof(HasSource));
        OnPropertyChanged(nameof(SourceFileName));
        OnPropertyChanged(nameof(SourceFormat));
        OnPropertyChanged(nameof(SourceTrianglesText));
        OnPropertyChanged(nameof(SourceDimensionsText));
        OnPropertyChanged(nameof(SourceUnitNote));
        OnPropertyChanged(nameof(HasImportWarnings));
        OnPropertyChanged(nameof(HasNoWarnings));
        RefreshAllCommandStates();
    }

    private void NotifyUnitAdvisoryChanged()
    {
        OnPropertyChanged(nameof(UnitAdvisory));
        OnPropertyChanged(nameof(ShowUnitAdvisoryBanner));
        OnPropertyChanged(nameof(UnitAdvisoryMessage));
        OnPropertyChanged(nameof(ShowSwitchToInchesButton));
        OnPropertyChanged(nameof(ShowSwitchToMetresButton));
        OnPropertyChanged(nameof(ShowSwitchToMillimetresButton));
        DismissUnitAdvisoryCommand.NotifyCanExecuteChanged();
        SwitchToInchesCommand.NotifyCanExecuteChanged();
        SwitchToMetresCommand.NotifyCanExecuteChanged();
        SwitchToMillimetresCommand.NotifyCanExecuteChanged();
    }

    private void NotifyDeviationLegendChanged()
    {
        OnPropertyChanged(nameof(ShowDeviationLegend));
        OnPropertyChanged(nameof(DeviationScaleMm));
        OnPropertyChanged(nameof(DeviationLegendMaxPos));
        OnPropertyChanged(nameof(DeviationLegendMidPos));
        OnPropertyChanged(nameof(DeviationLegendZero));
        OnPropertyChanged(nameof(DeviationLegendMidNeg));
        OnPropertyChanged(nameof(DeviationLegendMaxNeg));
    }

    private void NotifyResultChanged()
    {
        OnPropertyChanged(nameof(Result));
        OnPropertyChanged(nameof(HasResult));
        OnPropertyChanged(nameof(CanExportStep));
        OnPropertyChanged(nameof(CanExportIges));
        OnPropertyChanged(nameof(VerdictLabel));
        OnPropertyChanged(nameof(IsVerdictSolid));
        OnPropertyChanged(nameof(IsVerdictOpenShell));
        OnPropertyChanged(nameof(IsVerdictInvalid));
        OnPropertyChanged(nameof(ArtifactBadgeLabel));
        OnPropertyChanged(nameof(IsArtifactVerified));
        OnPropertyChanged(nameof(IsArtifactMismatch));
        OnPropertyChanged(nameof(ArtifactDetail));
        OnPropertyChanged(nameof(ResolvedModeChip));
        OnPropertyChanged(nameof(StepSchemaChip));
        OnPropertyChanged(nameof(AlignmentChip));
        OnPropertyChanged(nameof(ShowScanAwareChip));
        OnPropertyChanged(nameof(ScanAwareChip));
        OnPropertyChanged(nameof(FacesText));
        OnPropertyChanged(nameof(SolidsText));
        OnPropertyChanged(nameof(VolumeText));
        OnPropertyChanged(nameof(ElapsedText));
        OnPropertyChanged(nameof(P50Text));
        OnPropertyChanged(nameof(P95Text));
        OnPropertyChanged(nameof(P99Text));
        OnPropertyChanged(nameof(RmsText));
        OnPropertyChanged(nameof(SignedRangeText));
        OnPropertyChanged(nameof(WithinToleranceText));
        OnPropertyChanged(nameof(BlendStripsText));
        OnPropertyChanged(nameof(HasSurfaceMix));
        OnPropertyChanged(nameof(HasWarnings));
        OnPropertyChanged(nameof(HasImportWarnings));
        OnPropertyChanged(nameof(HasNoWarnings));
        RefreshAllCommandStates();
    }

    private void RefreshAllCommandStates()
    {
        OpenMeshCommand.NotifyCanExecuteChanged();
        ConvertCommand.NotifyCanExecuteChanged();
        CancelCommand.NotifyCanExecuteChanged();
        SaveStepCommand.NotifyCanExecuteChanged();
        SaveIgesCommand.NotifyCanExecuteChanged();
        ExportSectionsCommand.NotifyCanExecuteChanged();
        ExportHtmlReportCommand.NotifyCanExecuteChanged();
        ClearCommand.NotifyCanExecuteChanged();
        SwitchToInchesCommand.NotifyCanExecuteChanged();
        SwitchToMetresCommand.NotifyCanExecuteChanged();
        SwitchToMillimetresCommand.NotifyCanExecuteChanged();
        DismissUnitAdvisoryCommand.NotifyCanExecuteChanged();
    }
}
