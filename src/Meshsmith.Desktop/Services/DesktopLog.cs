using System.Globalization;
using System.Text;

namespace Meshsmith.Desktop.Services;

/// <summary>Thread-safe local rolling log for the Avalonia Desktop app (<c>%TEMP%/meshsmith-desktop.log</c>).</summary>
public static class DesktopLog
{
    private static readonly object Gate = new();

    public static string LogPath { get; } = Path.Combine(Path.GetTempPath(), "meshsmith-desktop.log");

    public static void Write(string message)
    {
        if (string.IsNullOrWhiteSpace(message)) return;
        try
        {
            string line = string.Create(CultureInfo.InvariantCulture,
                $"{DateTime.UtcNow:yyyy-MM-dd HH:mm:ss.fff}Z [desktop] {message}\n");
            lock (Gate)
            {
                File.AppendAllText(LogPath, line, new UTF8Encoding(encoderShouldEmitUTF8Identifier: false));
            }
        }
        catch
        {
            // Never fail UI or conversion on a log write issue.
        }
    }
}
