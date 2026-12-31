using System.Globalization;
using System.Text.Json;
using System.Text.Json.Serialization;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Validation;

namespace Meshsmith.Core.Ipc;

/// <summary>One JSON object per line over the named pipe shared by the app and
/// <c>Meshsmith.Worker.exe</c>. A pipe rather than stdout: the OCCT exporters write their own
/// statistics to stdout, and a shared stream loses a message to one interleaved write.
///
/// <para>Wire schema compatibility: optional fields (such as <see cref="Detail"/>,
/// <see cref="ResolvedMode"/>, <see cref="Pid"/>, <see cref="ConversionResult.PreviewPath"/>,
/// and <see cref="ConversionResult.Deviation"/>) are omitted when null so older and newer
/// worker/app builds interoperate cleanly.</para></summary>
public sealed class WorkerMessage
{
    public const string Progress = "progress";
    /// <summary>A liveness beat from the child: the process is alive, and here is what its CPU has
    /// been doing since the previous beat. The parent uses it to tell "slow" from "stuck".</summary>
    public const string Beat = "beat";
    public const string Result = "result";
    public const string Error = "error";
    public const string Cancelled = "cancelled";

    [JsonPropertyName("type")] public string Type { get; set; } = "";
    [JsonPropertyName("stage")] public string? Stage { get; set; }
    [JsonPropertyName("fraction")] public double? Fraction { get; set; }
    [JsonPropertyName("cpu")] public double? Cpu { get; set; }
    [JsonPropertyName("message")] public string? Message { get; set; }
    [JsonPropertyName("detail")] public string? Detail { get; set; }
    [JsonPropertyName("resolvedMode")] public string? ResolvedMode { get; set; }
    [JsonPropertyName("pid")] public int? Pid { get; set; }
    [JsonPropertyName("result")] public ConversionResult? ResultBody { get; set; }
}

public static class WorkerLine
{
    private static readonly JsonSerializerOptions Options = new()
    {
        DefaultIgnoreCondition = JsonIgnoreCondition.WhenWritingNull,
        // Allow named floating-point literals ("NaN", "Infinity", "-Infinity") so a single
        // non-finite double in any metric can never crash WorkerLine.Write or cause
        // WorkerLine.Read to drop the entire Result message.
        NumberHandling = JsonNumberHandling.AllowNamedFloatingPointLiterals,
        PropertyNameCaseInsensitive = true
    };

    public static string Write(WorkerMessage message)
    {
        ArgumentNullException.ThrowIfNull(message);
        return JsonSerializer.Serialize(message, Options);
    }

    /// <summary>A malformed line must not kill a conversion: anything unreadable is dropped.</summary>
    public static WorkerMessage? Read(string? line)
    {
        if (string.IsNullOrWhiteSpace(line))
            return null;

        try
        {
            return JsonSerializer.Deserialize<WorkerMessage>(line, Options);
        }
        catch (JsonException)
        {
            return null;
        }
    }

    /// <summary>Formats a compact invariant-culture metrology summary suffix (<c>rms</c>,
    /// <c>p95</c>, <c>within_tol</c>) for worker and parent completion log lines, or an empty
    /// string when no deviation samples are present.</summary>
    public static string FormatMetrologyLogSuffix(DeviationStats? deviation)
    {
        if (deviation is not { SampleCount: > 0 })
            return "";

        double rms = double.IsFinite(deviation.Rms) && deviation.Rms > 0.0 ? deviation.Rms : 0.0;
        double p95 = double.IsFinite(deviation.P95) && deviation.P95 > 0.0 ? deviation.P95 : 0.0;
        double withinPct = double.IsFinite(deviation.WithinToleranceShare)
            ? Math.Clamp(deviation.WithinToleranceShare, 0.0, 1.0) * 100.0
            : 0.0;

        return string.Create(CultureInfo.InvariantCulture,
            $" rms={rms:0.0000} p95={p95:0.0000} within_tol={withinPct:0.0}%");
    }
}
