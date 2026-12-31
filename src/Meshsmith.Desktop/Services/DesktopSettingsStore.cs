using System.Security;
using System.Text;
using System.Text.Json;
using System.Text.Json.Serialization;

namespace Meshsmith.Desktop.Services;

/// <summary>Reads and atomically writes <c>desktop-settings.json</c> under
/// <see cref="Environment.SpecialFolder.ApplicationData"/> (<c>Meshsmith/desktop-settings.json</c>)
/// across Windows, Linux, and macOS.</summary>
public sealed class DesktopSettingsStore
{
    private static readonly JsonSerializerOptions JsonOptions = new()
    {
        PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        PropertyNameCaseInsensitive = true,
        WriteIndented = true,
        DefaultIgnoreCondition = JsonIgnoreCondition.WhenWritingNull
    };

    private readonly string _path;
    private readonly Action<string>? _log;
    private readonly object _saveGate = new();
    private bool _readOnly;

    public DesktopSettingsStore(string? path = null, Action<string>? log = null)
    {
        _path = string.IsNullOrWhiteSpace(path) ? DefaultPath : path;
        _log = log;
    }

    public string FilePath => _path;

    public static string DefaultPath
    {
        get
        {
            string appData = Environment.GetFolderPath(Environment.SpecialFolder.ApplicationData);
            if (string.IsNullOrWhiteSpace(appData))
                appData = Path.GetTempPath();
            return Path.Combine(appData, "Meshsmith", "desktop-settings.json");
        }
    }

    public DesktopSettings Load()
    {
        if (!File.Exists(_path))
        {
            _log?.Invoke("desktop-settings: no file yet, using defaults");
            return DesktopSettings.Default;
        }

        try
        {
            string text = File.ReadAllText(_path, Encoding.UTF8);
            var loaded = JsonSerializer.Deserialize<DesktopSettings>(text, JsonOptions);
            if (loaded is null)
            {
                _log?.Invoke("desktop-settings: empty JSON payload, using defaults");
                return DesktopSettings.Default;
            }

            if (loaded.Version != DesktopSettings.CurrentVersion)
            {
                _readOnly = true;
                _log?.Invoke($"desktop-settings: version {loaded.Version} != {DesktopSettings.CurrentVersion}, using defaults read-only");
                return DesktopSettings.Default;
            }

            var defaults = DesktopSettings.Default;
            double clampedCrease = double.IsFinite(loaded.CreaseAngleDeg)
                ? Math.Clamp(loaded.CreaseAngleDeg, 5.0, 175.0)
                : defaults.CreaseAngleDeg;

            return loaded with
            {
                InputUnitMode = Enum.IsDefined(loaded.InputUnitMode) ? loaded.InputUnitMode : defaults.InputUnitMode,
                ConversionMode = Enum.IsDefined(loaded.ConversionMode) ? loaded.ConversionMode : defaults.ConversionMode,
                FreeformDetailPreset = Enum.IsDefined(loaded.FreeformDetailPreset) ? loaded.FreeformDetailPreset : defaults.FreeformDetailPreset,
                StepSchema = Enum.IsDefined(loaded.StepSchema) ? loaded.StepSchema : defaults.StepSchema,
                AlignmentMode = Enum.IsDefined(loaded.AlignmentMode) ? loaded.AlignmentMode : defaults.AlignmentMode,
                SymmetryMode = Enum.IsDefined(loaded.SymmetryMode) ? loaded.SymmetryMode : defaults.SymmetryMode,
                CreaseAngleDeg = clampedCrease,
                RecentFiles = loaded.RecentFiles ?? new List<string>()
            };
        }
        catch (Exception ex) when (ex is JsonException or IOException or UnauthorizedAccessException or NotSupportedException or SecurityException)
        {
            _log?.Invoke($"desktop-settings: load failed ({ex.GetType().Name}), using defaults");
            return DesktopSettings.Default;
        }
    }

    public bool Save(DesktopSettings settings)
    {
        ArgumentNullException.ThrowIfNull(settings);

        lock (_saveGate)
        {
            if (_readOnly)
            {
                _log?.Invoke("desktop-settings: skipped save over newer settings version");
                return false;
            }

            string tempPath = $"{_path}.{Environment.ProcessId}.{Guid.NewGuid():N}.tmp";
            try
            {
                string? dir = Path.GetDirectoryName(_path);
                if (!string.IsNullOrEmpty(dir))
                    Directory.CreateDirectory(dir);

                string json = JsonSerializer.Serialize(settings, JsonOptions);
                File.WriteAllText(tempPath, json, new UTF8Encoding(encoderShouldEmitUTF8Identifier: false));
                File.Move(tempPath, _path, overwrite: true);
                return true;
            }
            catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or NotSupportedException or SecurityException)
            {
                _log?.Invoke($"desktop-settings: save failed ({ex.GetType().Name})");
                TryDelete(tempPath);
                return false;
            }
        }
    }

    private static void TryDelete(string path)
    {
        try
        {
            if (File.Exists(path))
                File.Delete(path);
        }
        catch
        {
            // Best-effort cleanup of temp file.
        }
    }
}
