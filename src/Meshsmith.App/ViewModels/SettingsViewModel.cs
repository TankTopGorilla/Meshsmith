using Meshsmith.App.Mvvm;
using Meshsmith.App.Services;
using Meshsmith.Core.Export;
using Meshsmith.Core.Import;

namespace Meshsmith.App.ViewModels;

/// <summary>Edits a copy of the settings the dialog owns. Cancel needs no undo: nothing is
/// written until the caller takes <see cref="Accept"/>, and the recent list and window rectangle —
/// which the dialog never shows — are carried through untouched.</summary>
public sealed class SettingsViewModel : ObservableObject
{
    private readonly AppSettings _original;
    private readonly IFileDialogService _dialogs;
    private bool _repair;
    private bool _verifyArtifacts;
    private bool _writeIges;
    private InputUnitMode _inputUnits;
    private StepSchema _stepSchema;
    private bool? _scanAwarePrismatic;
    private double _creaseAngleDeg;
    private bool _adaptiveRefinement;
    private string _defaultOutputFolder;

    public SettingsViewModel(AppSettings original, IFileDialogService dialogs)
    {
        _original = original;
        _dialogs = dialogs;
        _repair = original.Repair;
        _verifyArtifacts = original.VerifyArtifacts;
        _writeIges = original.WriteIges;
        _inputUnits = original.InputUnits;
        _stepSchema = original.StepSchema;
        _scanAwarePrismatic = original.ScanAwarePrismatic;
        _creaseAngleDeg = double.IsFinite(original.CreaseAngleDeg)
            ? Math.Clamp(original.CreaseAngleDeg, 5.0, 175.0)
            : 35.0;
        _adaptiveRefinement = original.AdaptiveRefinement;
        _defaultOutputFolder = original.DefaultOutputFolder ?? "";
        BrowseCommand = new RelayCommand(_ => Browse());
        RestoreDefaultsCommand = new RelayCommand(_ => RestoreDefaults());
    }

    public bool Repair
    {
        get => _repair;
        set => Set(ref _repair, value);
    }

    public bool VerifyArtifacts
    {
        get => _verifyArtifacts;
        set => Set(ref _verifyArtifacts, value);
    }

    public bool WriteIges
    {
        get => _writeIges;
        set => Set(ref _writeIges, value);
    }

    public InputUnitMode InputUnits
    {
        get => _inputUnits;
        set
        {
            if (_inputUnits == value) return;
            _inputUnits = value;
            OnPropertyChanged(nameof(InputUnits));
            OnPropertyChanged(nameof(IsUnitsAuto));
            OnPropertyChanged(nameof(IsUnitsMillimetres));
            OnPropertyChanged(nameof(IsUnitsCentimetres));
            OnPropertyChanged(nameof(IsUnitsMetres));
            OnPropertyChanged(nameof(IsUnitsInches));
        }
    }

    public bool IsUnitsAuto
    {
        get => InputUnits == InputUnitMode.Auto;
        set { if (value) InputUnits = InputUnitMode.Auto; }
    }

    public bool IsUnitsMillimetres
    {
        get => InputUnits == InputUnitMode.Millimetres;
        set { if (value) InputUnits = InputUnitMode.Millimetres; }
    }

    public bool IsUnitsCentimetres
    {
        get => InputUnits == InputUnitMode.Centimetres;
        set { if (value) InputUnits = InputUnitMode.Centimetres; }
    }

    public bool IsUnitsMetres
    {
        get => InputUnits == InputUnitMode.Metres;
        set { if (value) InputUnits = InputUnitMode.Metres; }
    }

    public bool IsUnitsInches
    {
        get => InputUnits == InputUnitMode.Inches;
        set { if (value) InputUnits = InputUnitMode.Inches; }
    }

    public StepSchema StepSchema
    {
        get => _stepSchema;
        set
        {
            if (_stepSchema == value) return;
            _stepSchema = value;
            OnPropertyChanged(nameof(StepSchema));
            OnPropertyChanged(nameof(IsStepAp242));
            OnPropertyChanged(nameof(IsStepAp214));
        }
    }

    public bool IsStepAp242
    {
        get => StepSchema == StepSchema.Ap242;
        set { if (value) StepSchema = StepSchema.Ap242; }
    }

    public bool IsStepAp214
    {
        get => StepSchema == StepSchema.Ap214;
        set { if (value) StepSchema = StepSchema.Ap214; }
    }

    public bool? ScanAwarePrismatic
    {
        get => _scanAwarePrismatic;
        set
        {
            if (_scanAwarePrismatic == value) return;
            _scanAwarePrismatic = value;
            OnPropertyChanged(nameof(ScanAwarePrismatic));
            OnPropertyChanged(nameof(IsScanAwareAuto));
            OnPropertyChanged(nameof(IsScanAwareOn));
            OnPropertyChanged(nameof(IsScanAwareOff));
        }
    }

    public bool IsScanAwareAuto
    {
        get => ScanAwarePrismatic is null;
        set { if (value) ScanAwarePrismatic = null; }
    }

    public bool IsScanAwareOn
    {
        get => ScanAwarePrismatic == true;
        set { if (value) ScanAwarePrismatic = true; }
    }

    public bool IsScanAwareOff
    {
        get => ScanAwarePrismatic == false;
        set { if (value) ScanAwarePrismatic = false; }
    }

    public double CreaseAngleDeg
    {
        get => _creaseAngleDeg;
        set
        {
            if (!double.IsFinite(value)) return;
            Set(ref _creaseAngleDeg, Math.Clamp(value, 5.0, 175.0));
        }
    }

    public bool AdaptiveRefinement
    {
        get => _adaptiveRefinement;
        set => Set(ref _adaptiveRefinement, value);
    }

    public string DefaultOutputFolder
    {
        get => _defaultOutputFolder;
        set => Set(ref _defaultOutputFolder, value);
    }

    public RelayCommand BrowseCommand { get; }
    public RelayCommand RestoreDefaultsCommand { get; }

    /// <summary>The settings to persist: this dialog's fields on top of everything the
    /// session already had. A blank folder means "no suggestion", which is not the same as an empty
    /// string in the file.</summary>
    public AppSettings Accept() => _original with
    {
        Repair = _repair,
        VerifyArtifacts = _verifyArtifacts,
        WriteIges = _writeIges,
        InputUnits = _inputUnits,
        StepSchema = _stepSchema,
        ScanAwarePrismatic = _scanAwarePrismatic,
        CreaseAngleDeg = _creaseAngleDeg,
        AdaptiveRefinement = _adaptiveRefinement,
        DefaultOutputFolder = string.IsNullOrWhiteSpace(_defaultOutputFolder)
            ? null
            : _defaultOutputFolder.Trim()
    };

    private void Browse()
    {
        var picked = _dialogs.PickFolder(string.IsNullOrWhiteSpace(_defaultOutputFolder)
            ? null
            : _defaultOutputFolder);
        if (picked is not null) DefaultOutputFolder = picked;
    }

    /// <summary>Resets the form only. The recent list and the saved rectangle are not settings the
    /// dialog shows, so "defaults" cannot mean clearing them.</summary>
    private void RestoreDefaults()
    {
        var defaults = AppSettings.Default;
        Repair = defaults.Repair;
        VerifyArtifacts = defaults.VerifyArtifacts;
        WriteIges = defaults.WriteIges;
        InputUnits = defaults.InputUnits;
        StepSchema = defaults.StepSchema;
        ScanAwarePrismatic = defaults.ScanAwarePrismatic;
        CreaseAngleDeg = defaults.CreaseAngleDeg;
        AdaptiveRefinement = defaults.AdaptiveRefinement;
        DefaultOutputFolder = "";
    }
}
