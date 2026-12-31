using System.Globalization;
using Meshsmith.App.Services;
using Meshsmith.Core.Export;
using Meshsmith.Core.Ipc;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Validation;
using Xunit;

namespace Meshsmith.App.Tests;

public class WorkerMessageTranslationTests
{
    [Fact]
    public void A_progress_message_becomes_a_progress_report()
    {
        var report = WorkerConversionService.Translate(new WorkerMessage
        {
            Type = WorkerMessage.Progress,
            Stage = "sewing",
            Fraction = 0.75
        });

        Assert.NotNull(report);
        Assert.False(report!.Value.IsBeat);
        Assert.Equal("sewing", report.Value.Stage);
        Assert.Equal(75, report.Value.Fraction * 100, 3);
    }

    [Fact]
    public void A_beat_becomes_a_beat_report_with_the_cpu_share()
    {
        var report = WorkerConversionService.Translate(new WorkerMessage
        {
            Type = WorkerMessage.Beat,
            Cpu = 97
        });

        Assert.NotNull(report);
        Assert.True(report!.Value.IsBeat);
        Assert.Equal(97, report.Value.CpuPercent);
    }

    [Fact]
    public void A_result_is_not_a_progress_report()
    {
        Assert.Null(WorkerConversionService.Translate(new WorkerMessage { Type = WorkerMessage.Result }));
        Assert.Null(WorkerConversionService.Translate(new WorkerMessage { Type = WorkerMessage.Error }));
    }

    [Fact]
    public void WorkerLine_round_trips_result_message_with_full_deviation_stats_and_preview_path()
    {
        var expectedDeviation = new DeviationStats(
            MinSigned: -0.04235,
            MaxSigned: 0.06812,
            MaxAbs: 0.06812,
            MeanAbs: 0.01425,
            Rms: 0.02178,
            P50: 0.01104,
            P95: 0.05231,
            P99: 0.06544,
            WithinToleranceShare: 0.9453125,
            ToleranceMm: 0.05,
            SampleCount: 2048);

        var original = new WorkerMessage
        {
            Type = WorkerMessage.Result,
            ResolvedMode = "Freeform",
            Pid = 4242,
            ResultBody = new ConversionResult
            {
                StepPath = @"C:\work\part.step",
                IgesPath = @"C:\work\part.igs",
                FacesPath = @"C:\work\faces.json",
                PreviewPath = @"C:\work\part-preview.bin",
                FaceCount = 38,
                SolidCount = 1,
                IsValidSolid = true,
                Accepted = true,
                Volume = 12345.678,
                SurfaceDeviation = 0.06812,
                FitTolerance = 0.05,
                ElapsedSeconds = 2.34,
                FacetedTriangles = 0,
                Edges = 94,
                TriangleCount = 8192,
                Kind = "freeform",
                ReconCoverage = 1.0,
                UsableFaceShare = 0.95,
                MedianDeviation = 0.01104,
                P95Deviation = 0.05231,
                Deviation = expectedDeviation,
                ThinWallDetected = true,
                AppliedThicknessMm = 2.5,
                SourceFormat = "STL",
                UnitNote = "STL · millimetres",
                AppliedScale = 1.0,
                Artifact = new ArtifactCheck(ArtifactStatus.Verified, 38, 1, 12345.678, 0.001, true, "ok"),
                Repair = new RepairReport(1, 2, 3, 4, 12, 0),
                Timings = new Dictionary<string, double>
                {
                    ["reading"] = 0.12,
                    ["building"] = 1.85,
                    ["total"] = 2.34
                },
                ImportWarnings = new List<string> { "import note" },
                Warnings = new List<string> { "pipeline note" }
            }
        };

        string json = WorkerLine.Write(original);
        Assert.DoesNotContain("\n", json, StringComparison.Ordinal);

        var parsed = WorkerLine.Read(json);
        Assert.NotNull(parsed);
        Assert.Equal(WorkerMessage.Result, parsed!.Type);
        Assert.Equal("Freeform", parsed.ResolvedMode);
        Assert.Equal(4242, parsed.Pid);

        var body = parsed.ResultBody;
        Assert.NotNull(body);
        Assert.Equal(@"C:\work\part-preview.bin", body!.PreviewPath);
        Assert.Equal(0.01104, body.MedianDeviation, 12);
        Assert.Equal(0.05231, body.P95Deviation, 12);
        Assert.Equal(0.06812, body.SurfaceDeviation, 12);
        Assert.True(body.ThinWallDetected);
        Assert.Equal(2.5, body.AppliedThicknessMm);
        Assert.Equal(original.ResultBody.Artifact, body.Artifact);
        Assert.Equal(original.ResultBody.Repair, body.Repair);
        Assert.Equal(1.85, body.Timings["building"], 12);

        var dev = body.Deviation;
        Assert.NotNull(dev);
        Assert.Equal(expectedDeviation.MinSigned, dev!.MinSigned, 12);
        Assert.Equal(expectedDeviation.MaxSigned, dev.MaxSigned, 12);
        Assert.Equal(expectedDeviation.MaxAbs, dev.MaxAbs, 12);
        Assert.Equal(expectedDeviation.MeanAbs, dev.MeanAbs, 12);
        Assert.Equal(expectedDeviation.Rms, dev.Rms, 12);
        Assert.Equal(expectedDeviation.P50, dev.P50, 12);
        Assert.Equal(expectedDeviation.P95, dev.P95, 12);
        Assert.Equal(expectedDeviation.P99, dev.P99, 12);
        Assert.Equal(expectedDeviation.WithinToleranceShare, dev.WithinToleranceShare, 12);
        Assert.Equal(expectedDeviation.ToleranceMm, dev.ToleranceMm, 12);
        Assert.Equal(expectedDeviation.SampleCount, dev.SampleCount);
        Assert.Equal(expectedDeviation, dev);
    }

    [Fact]
    public void WorkerLine_reads_legacy_result_json_without_deviation_field_as_null()
    {
        // Legacy pre-metrology worker JSON omits both "Deviation" and "PreviewPath".
        const string legacyJson = """
            {"type":"result","resolvedMode":"Prismatic","pid":101,"result":{"StepPath":"C:\\w\\a.step","IgesPath":"C:\\w\\a.igs","FacesPath":"C:\\w\\faces.json","FaceCount":6,"SolidCount":1,"IsValidSolid":true,"Volume":1000,"SurfaceDeviation":0.0012,"FitTolerance":0.01,"ElapsedSeconds":0.45,"FacetedTriangles":0,"Edges":12,"TriangleCount":12,"Kind":"prismatic","Accepted":true,"Artifact":{"Status":0,"Faces":6,"Solids":1,"Volume":1000,"VolumeDeltaPercent":0,"IsValid":true,"Detail":"ok"}}}
            """;

        var parsed = WorkerLine.Read(legacyJson);
        Assert.NotNull(parsed);
        Assert.Equal(WorkerMessage.Result, parsed!.Type);
        Assert.NotNull(parsed.ResultBody);
        Assert.Null(parsed.ResultBody!.Deviation);
        Assert.Null(parsed.ResultBody.PreviewPath);
        Assert.Equal(6, parsed.ResultBody.FaceCount);
        Assert.Equal(0.0012, parsed.ResultBody.SurfaceDeviation, 12);
        Assert.Equal(ArtifactStatus.Verified, parsed.ResultBody.Artifact.Status);

        // Serializing a ConversionResult with Deviation == null omits "Deviation" and round-trips to null.
        string serialized = WorkerLine.Write(new WorkerMessage
        {
            Type = WorkerMessage.Result,
            ResultBody = parsed.ResultBody
        });
        Assert.DoesNotContain("\"Deviation\"", serialized, StringComparison.Ordinal);

        var roundTripped = WorkerLine.Read(serialized);
        Assert.NotNull(roundTripped);
        Assert.NotNull(roundTripped!.ResultBody);
        Assert.Null(roundTripped.ResultBody!.Deviation);
    }

    [Fact]
    public void WorkerLine_preserves_result_when_non_finite_doubles_appear_and_drops_malformed_lines()
    {
        var withNonFinite = new WorkerMessage
        {
            Type = WorkerMessage.Result,
            Pid = 9001,
            ResultBody = new ConversionResult
            {
                StepPath = @"C:\w\b.step",
                IgesPath = "",
                FacesPath = @"C:\w\faces.json",
                FaceCount = 12,
                SolidCount = 1,
                IsValidSolid = true,
                Accepted = true,
                Volume = 500.0,
                SurfaceDeviation = 0.02,
                FitTolerance = 0.05,
                ElapsedSeconds = 0.8,
                FacetedTriangles = 0,
                Edges = 24,
                TriangleCount = 64,
                Kind = "prismatic",
                Artifact = new ArtifactCheck(ArtifactStatus.Verified, 12, 1, 500.0, double.PositiveInfinity, true, "ok"),
                Deviation = new DeviationStats(
                    MinSigned: double.NegativeInfinity,
                    MaxSigned: double.PositiveInfinity,
                    MaxAbs: 0.02,
                    MeanAbs: double.NaN,
                    Rms: 0.01,
                    P50: 0.005,
                    P95: 0.018,
                    P99: 0.019,
                    WithinToleranceShare: 0.95,
                    ToleranceMm: 0.05,
                    SampleCount: 128)
            }
        };

        string json = WorkerLine.Write(withNonFinite);
        var parsed = WorkerLine.Read(json);

        Assert.NotNull(parsed);
        Assert.NotNull(parsed!.ResultBody);
        Assert.Equal(12, parsed.ResultBody!.FaceCount);
        Assert.True(double.IsPositiveInfinity(parsed.ResultBody.Artifact.VolumeDeltaPercent));
        Assert.NotNull(parsed.ResultBody.Deviation);
        Assert.True(double.IsNegativeInfinity(parsed.ResultBody.Deviation!.MinSigned));
        Assert.True(double.IsPositiveInfinity(parsed.ResultBody.Deviation.MaxSigned));
        Assert.True(double.IsNaN(parsed.ResultBody.Deviation.MeanAbs));
        Assert.Equal(0.018, parsed.ResultBody.Deviation.P95, 12);
        Assert.Equal(128, parsed.ResultBody.Deviation.SampleCount);

        // Blank, null, or malformed lines still drop cleanly without throwing.
        Assert.Null(WorkerLine.Read(null));
        Assert.Null(WorkerLine.Read(""));
        Assert.Null(WorkerLine.Read("   "));
        Assert.Null(WorkerLine.Read("{truncated-json"));
    }

    [Fact]
    public void WorkerLine_FormatMetrologyLogSuffix_uses_invariant_culture_and_handles_empty_or_non_finite()
    {
        var previousCulture = CultureInfo.CurrentCulture;
        var previousUiCulture = CultureInfo.CurrentUICulture;
        try
        {
            var tr = CultureInfo.GetCultureInfo("tr-TR");
            CultureInfo.CurrentCulture = tr;
            CultureInfo.CurrentUICulture = tr;

            Assert.Equal("", WorkerLine.FormatMetrologyLogSuffix(null));
            Assert.Equal("", WorkerLine.FormatMetrologyLogSuffix(DeviationStats.Empty));

            var stats = new DeviationStats(
                MinSigned: -0.012,
                MaxSigned: 0.018,
                MaxAbs: 0.018,
                MeanAbs: 0.006,
                Rms: 0.008,
                P50: 0.005,
                P95: 0.015,
                P99: 0.017,
                WithinToleranceShare: 0.965,
                ToleranceMm: 0.02,
                SampleCount: 420);

            string suffix = WorkerLine.FormatMetrologyLogSuffix(stats);
            Assert.Equal(" rms=0.0080 p95=0.0150 within_tol=96.5%", suffix);
            Assert.DoesNotContain(",", suffix, StringComparison.Ordinal);

            var nonFinite = new DeviationStats(
                MinSigned: double.NaN,
                MaxSigned: double.PositiveInfinity,
                MaxAbs: double.NaN,
                MeanAbs: double.NaN,
                Rms: double.NaN,
                P50: double.NaN,
                P95: double.PositiveInfinity,
                P99: double.NaN,
                WithinToleranceShare: double.NaN,
                ToleranceMm: 0.02,
                SampleCount: 10);

            Assert.Equal(" rms=0.0000 p95=0.0000 within_tol=0.0%", WorkerLine.FormatMetrologyLogSuffix(nonFinite));
        }
        finally
        {
            CultureInfo.CurrentCulture = previousCulture;
            CultureInfo.CurrentUICulture = previousUiCulture;
        }
    }
}
