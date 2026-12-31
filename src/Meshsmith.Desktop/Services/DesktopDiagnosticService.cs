using System.Globalization;
using System.IO.Compression;
using System.Runtime.InteropServices;
using System.Security;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;

namespace Meshsmith.Desktop.Services;

public sealed record DesktopDiagnosticRequest(
    string? SourcePath,
    DesktopSettings Settings,
    string Stage,
    string? LastError,
    IReadOnlyList<string> Warnings,
    IReadOnlyList<string> ImportWarnings,
    IReadOnlyList<string>? RunEvents = null,
    DateTime? TimestampUtc = null);

public interface IDesktopDiagnosticService
{
    string ExportBundle(DesktopDiagnosticRequest request);
}

/// <summary>Creates a local offline diagnostic zip under <c>%TEMP%/meshsmith-desktop-diag-&lt;timestamp&gt;.zip</c>
/// containing settings, desktop/worker log tails, warnings, and an optional copy of the active mesh.</summary>
public sealed class DesktopDiagnosticService : IDesktopDiagnosticService
{
    public const long DefaultMaxModelBytes = 100L * 1024 * 1024;
    private const int LogTailLines = 250;

    private static readonly JsonSerializerOptions JsonOptions = new()
    {
        PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        WriteIndented = true
    };

    private readonly string _outputDirectory;
    private readonly string _desktopLogPath;
    private readonly string _workerLogPath;
    private readonly long _maxModelBytes;

    public DesktopDiagnosticService(
        string? outputDirectory = null,
        string? desktopLogPath = null,
        string? workerLogPath = null,
        long maxModelBytes = DefaultMaxModelBytes)
    {
        _outputDirectory = string.IsNullOrWhiteSpace(outputDirectory) ? Path.GetTempPath() : outputDirectory;
        _desktopLogPath = string.IsNullOrWhiteSpace(desktopLogPath) ? DesktopLog.LogPath : desktopLogPath;
        _workerLogPath = string.IsNullOrWhiteSpace(workerLogPath)
            ? Path.Combine(Path.GetTempPath(), "meshsmith-app.log")
            : workerLogPath;
        _maxModelBytes = Math.Max(0L, maxModelBytes);
    }

    public string ExportBundle(DesktopDiagnosticRequest request)
    {
        ArgumentNullException.ThrowIfNull(request);

        Directory.CreateDirectory(_outputDirectory);
        var stamp = (request.TimestampUtc ?? DateTime.UtcNow).ToString("yyyyMMdd-HHmmss-fff", CultureInfo.InvariantCulture);
        string zipPath = Path.Combine(_outputDirectory, $"meshsmith-desktop-diag-{stamp}.zip");

        int suffix = 1;
        while (File.Exists(zipPath))
        {
            zipPath = Path.Combine(_outputDirectory, string.Create(CultureInfo.InvariantCulture,
                $"meshsmith-desktop-diag-{stamp}-{suffix++}.zip"));
        }

        bool modelExists = false;
        long? modelSizeBytes = null;
        bool shouldCopyModel = false;
        string? sha256 = null;
        string? modelError = null;

        if (!string.IsNullOrWhiteSpace(request.SourcePath))
        {
            try
            {
                var modelInfo = new FileInfo(request.SourcePath);
                modelExists = modelInfo.Exists;
                if (modelExists)
                {
                    modelSizeBytes = modelInfo.Length;
                    shouldCopyModel = modelSizeBytes.Value <= _maxModelBytes;
                    sha256 = ComputeSha256(request.SourcePath);
                }
            }
            catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or NotSupportedException or SecurityException or ArgumentException)
            {
                modelError = $"{ex.GetType().Name}: {ex.Message}";
            }
        }

        bool success = false;
        try
        {
            using (var stream = new FileStream(zipPath, FileMode.CreateNew, FileAccess.ReadWrite, FileShare.None))
            using (var archive = new ZipArchive(stream, ZipArchiveMode.Create))
            {
                bool modelIncluded = false;
                if (shouldCopyModel && !string.IsNullOrWhiteSpace(request.SourcePath))
                {
                    try
                    {
                        using var srcStream = new FileStream(
                            request.SourcePath,
                            FileMode.Open,
                            FileAccess.Read,
                            FileShare.ReadWrite | FileShare.Delete);
                        string ext = Path.GetExtension(request.SourcePath);
                        if (string.IsNullOrWhiteSpace(ext)) ext = ".stl";
                        var entry = archive.CreateEntry("model" + ext.ToLowerInvariant(), CompressionLevel.Optimal);
                        using var dstStream = entry.Open();
                        srcStream.CopyTo(dstStream);
                        modelIncluded = true;
                    }
                    catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or NotSupportedException or SecurityException)
                    {
                        modelError = $"{ex.GetType().Name}: {ex.Message}";
                    }
                }

                WriteTextEntry(archive, "diagnostic.txt", BuildSummary(request, modelExists, modelSizeBytes, sha256, modelIncluded, modelError));
                WriteTextEntry(archive, "settings.json", JsonSerializer.Serialize(request.Settings, JsonOptions));
                WriteTextEntry(archive, "warnings.txt", BuildWarningsText(request));
                WriteTextEntry(archive, "desktop-log-tail.txt", ReadTail(_desktopLogPath));
                if (File.Exists(_workerLogPath))
                    WriteTextEntry(archive, "worker-log-tail.txt", ReadTail(_workerLogPath));
            }

            success = true;
        }
        finally
        {
            if (!success)
                TryDeleteQuietly(zipPath);
        }

        DesktopLog.Write($"exported diagnostics archive: {zipPath}");
        return zipPath;
    }

    private string BuildSummary(
        DesktopDiagnosticRequest request,
        bool modelExists,
        long? modelSizeBytes,
        string? sha256,
        bool modelIncluded,
        string? modelError)
    {
        var ts = request.TimestampUtc ?? DateTime.UtcNow;
        var sb = new StringBuilder(1024);
        sb.AppendLine("Meshsmith Cross-Platform Desktop Diagnostic Bundle");
        sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"generated_utc: {ts:yyyy-MM-dd HH:mm:ss}Z"));
        sb.AppendLine($"os: {RuntimeInformation.OSDescription}");
        sb.AppendLine($"arch: {RuntimeInformation.ProcessArchitecture}");
        sb.AppendLine($"runtime: {RuntimeInformation.FrameworkDescription}");
        sb.AppendLine($"stage: {(string.IsNullOrWhiteSpace(request.Stage) ? "idle" : request.Stage)}");
        sb.AppendLine(string.Create(CultureInfo.InvariantCulture,
            $"mode: {request.Settings.ConversionMode} | units: {request.Settings.InputUnitMode} | schema: {request.Settings.StepSchema} | align: {request.Settings.AlignmentMode} | detail: {request.Settings.FreeformDetailPreset} | crease: {request.Settings.CreaseAngleDeg:0.##}"));
        sb.AppendLine(string.Create(CultureInfo.InvariantCulture,
            $"options: preserve_holes={request.Settings.PreserveMountingHoles} adaptive_refine={request.Settings.AdaptiveRefinement} symmetry={request.Settings.SymmetryMode} scan_aware={request.Settings.ScanAwarePrismatic?.ToString() ?? "auto"} iges={request.Settings.WriteIges} repair={request.Settings.Repair} verify={request.Settings.VerifyArtifacts}"));

        if (!string.IsNullOrWhiteSpace(request.LastError))
        {
            sb.AppendLine();
            sb.AppendLine("last_error:");
            sb.AppendLine(request.LastError);
        }

        sb.AppendLine();
        if (string.IsNullOrWhiteSpace(request.SourcePath))
        {
            sb.AppendLine("source: none");
        }
        else
        {
            sb.AppendLine($"source: {request.SourcePath}");
            if (modelExists && modelSizeBytes is { } bytes)
            {
                sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"size_bytes: {bytes}"));
                sb.AppendLine($"sha256: {sha256 ?? "unavailable"}");
                if (modelIncluded)
                    sb.AppendLine("model_included: true");
                else if (!string.IsNullOrWhiteSpace(modelError))
                    sb.AppendLine($"model_included: false (read error: {modelError})");
                else
                    sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"model_included: false (exceeds {_maxModelBytes} bytes)"));
            }
            else if (!string.IsNullOrWhiteSpace(modelError))
            {
                sb.AppendLine($"model_included: false (stat error: {modelError})");
            }
            else
            {
                sb.AppendLine("model_included: false (not found)");
            }
        }

        if (request.RunEvents is { Count: > 0 })
        {
            sb.AppendLine();
            sb.AppendLine("run_events:");
            foreach (string ev in request.RunEvents)
                sb.AppendLine("  " + ev);
        }

        return sb.ToString();
    }

    private static string BuildWarningsText(DesktopDiagnosticRequest request)
    {
        var sb = new StringBuilder();
        sb.AppendLine("# Import Warnings");
        if (request.ImportWarnings.Count == 0)
            sb.AppendLine("(none)");
        else
            foreach (string w in request.ImportWarnings) sb.AppendLine("- " + w);

        sb.AppendLine();
        sb.AppendLine("# Conversion Warnings");
        if (request.Warnings.Count == 0)
            sb.AppendLine("(none)");
        else
            foreach (string w in request.Warnings) sb.AppendLine("- " + w);

        return sb.ToString();
    }

    private static string ReadTail(string path)
    {
        if (string.IsNullOrWhiteSpace(path) || !File.Exists(path))
            return "";
        try
        {
            using var fs = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.ReadWrite | FileShare.Delete);
            using var reader = new StreamReader(fs, Encoding.UTF8, detectEncodingFromByteOrderMarks: true);
            var tail = new Queue<string>(LogTailLines);
            while (reader.ReadLine() is { } line)
            {
                if (tail.Count == LogTailLines)
                    tail.Dequeue();
                tail.Enqueue(line);
            }
            return tail.Count == 0 ? "" : string.Join("\n", tail) + "\n";
        }
        catch
        {
            return "";
        }
    }

    private static void WriteTextEntry(ZipArchive archive, string entryName, string content)
    {
        var entry = archive.CreateEntry(entryName, CompressionLevel.Optimal);
        using var entryStream = entry.Open();
        using var writer = new StreamWriter(entryStream, new UTF8Encoding(encoderShouldEmitUTF8Identifier: false));
        writer.Write(content);
    }

    private static string? ComputeSha256(string path)
    {
        try
        {
            using var stream = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.ReadWrite | FileShare.Delete);
            return Convert.ToHexString(SHA256.HashData(stream)).ToLowerInvariant();
        }
        catch
        {
            return null;
        }
    }

    private static void TryDeleteQuietly(string path)
    {
        try
        {
            if (File.Exists(path))
                File.Delete(path);
        }
        catch
        {
            // Best-effort cleanup of partial archive.
        }
    }
}
