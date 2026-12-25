using System.IO;

namespace Meshsmith.App.Services;

/// <summary>Writes the bundle that makes a failure reproducible. Implementations must never throw.</summary>
public interface IDiagnosticService
{
    string? Capture(DiagnosticInputs inputs);
}

public sealed class DiagnosticService : IDiagnosticService
{
    private readonly string _logPath;
    private readonly long _maxModelBytes;

    public DiagnosticService(string logPath, long maxModelBytes = DiagnosticBundle.DefaultMaxModelBytes)
    {
        _logPath = logPath;
        _maxModelBytes = maxModelBytes;
    }

    public string? Capture(DiagnosticInputs inputs)
    {
        try
        {
            string temp = Path.GetTempPath();
            var now = DateTime.Now;
            string path = Path.Combine(temp, $"meshsmith-diag-{now:yyyyMMdd-HHmmss}.zip");
            if (File.Exists(path))
            {
                for (int i = 1; i <= 99; i++)
                {
                    string candidate = Path.Combine(temp, $"meshsmith-diag-{now:yyyyMMdd-HHmmss-fff}-{i}.zip");
                    if (!File.Exists(candidate))
                    {
                        path = candidate;
                        break;
                    }
                }
            }

            DiagnosticBundle.Create(path, inputs, _logPath, _maxModelBytes,
                                    previousLogPath: _logPath + ".1");
            return path;
        }
        catch (Exception)
        {
            // A bundle that cannot be written must never replace the failure it was meant to describe.
            return null;
        }
    }
}
