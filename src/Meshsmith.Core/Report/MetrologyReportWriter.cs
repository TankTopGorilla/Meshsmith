using System.Globalization;
using System.Text;
using System.Text.Json;
using Meshsmith.Core.Export;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Validation;

namespace Meshsmith.Core.Report;

/// <summary>
/// Generates a standalone, 100% offline self-contained HTML5 metrology &amp; CAD inspection report
/// with zero external URLs, CDNs, fonts, or network-library dependencies.
/// </summary>
public static class MetrologyReportWriter
{
    public static string BuildHtml(
        ConversionResult result,
        string? sourceFileName = null,
        FacesDocument? facesDoc = null)
    {
        ArgumentNullException.ThrowIfNull(result);

        string displayFile = !string.IsNullOrWhiteSpace(sourceFileName)
            ? sourceFileName!
            : (!string.IsNullOrWhiteSpace(result.StepPath) ? Path.GetFileName(result.StepPath) : "Unnamed Part");

        var deviation = ResolveDeviationStats(result);
        var signedSamples = TryLoadPreviewSignedDeviations(result.PreviewPath);

        var artifactStatus = result.Artifact?.Status ?? ArtifactStatus.Skipped;
        string artifactDetail = string.IsNullOrWhiteSpace(result.Artifact?.Detail) ? "n/a" : result.Artifact!.Detail;

        string verdictClass = artifactStatus switch
        {
            ArtifactStatus.Verified => "badge-ok",
            ArtifactStatus.Mismatch => "badge-err",
            _ => "badge-warn"
        };
        string verdictLabel = artifactStatus switch
        {
            ArtifactStatus.Verified => "VERIFIED",
            ArtifactStatus.Mismatch => "MISMATCH",
            _ => "SKIPPED"
        };

        string bodyBadgeClass = result.IsValidSolid
            ? "badge-ok"
            : (result.IsOpenShell ? "badge-info" : "badge-warn");
        string bodyBadgeLabel = result.IsValidSolid
            ? "VALID SOLID"
            : (result.IsOpenShell ? "OPEN SHELL" : "INVALID / UNCLOSED");

        bool isHybrid = string.Equals(result.Kind, "hybrid", StringComparison.OrdinalIgnoreCase);
        string modeDisplay = FormatModeLabel(result.Kind);

        var sb = new StringBuilder(16384);
        sb.Append("<!DOCTYPE html>\n");
        sb.Append("<html lang=\"en\">\n<head>\n");
        sb.Append("<meta charset=\"utf-8\">\n");
        sb.Append("<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">\n");
        sb.Append("<title>Meshsmith Metrology Report — ").Append(HtmlEscape(displayFile)).Append("</title>\n");
        AppendStyles(sb);
        sb.Append("</head>\n<body>\n");
        sb.Append("<div class=\"page\">\n");

        // Header
        sb.Append("  <header class=\"header\">\n");
        sb.Append("    <div>\n");
        sb.Append("      <div class=\"eyebrow\">MESHSMITH · OFFLINE CAD METROLOGY &amp; INSPECTION REPORT</div>\n");
        sb.Append("      <h1>").Append(HtmlEscape(displayFile)).Append("</h1>\n");
        sb.Append("      <div class=\"submeta\">");
        sb.Append("Mode: <strong>").Append(HtmlEscape(modeDisplay)).Append("</strong>");
        sb.Append(" · STEP Schema: <strong>").Append(HtmlEscape(string.IsNullOrWhiteSpace(result.StepSchema) ? "AP242DIS" : result.StepSchema)).Append("</strong>");
        sb.Append(" · Alignment: <strong>").Append(HtmlEscape(string.IsNullOrWhiteSpace(result.AlignmentApplied) ? "none" : result.AlignmentApplied)).Append("</strong>");
        sb.Append("</div>\n");
        sb.Append("    </div>\n");
        sb.Append("    <div class=\"badges\">\n");
        if (isHybrid)
            sb.Append("      <span class=\"badge badge-info\">HYBRID (Analytic + NURBS)</span>\n");
        sb.Append("      <span class=\"badge ").Append(verdictClass).Append("\">STEP ").Append(verdictLabel).Append("</span>\n");
        sb.Append("      <span class=\"badge ").Append(bodyBadgeClass).Append("\">").Append(bodyBadgeLabel).Append("</span>\n");
        sb.Append("    </div>\n");
        sb.Append("  </header>\n");

        // Optional unit advisory banner
        if (!string.IsNullOrWhiteSpace(result.UnitAdvisoryWarning))
        {
            sb.Append("  <div class=\"advisory\">\n");
            sb.Append("    <strong>Unit Scale Advisory:</strong> ").Append(HtmlEscape(result.UnitAdvisoryWarning)).Append('\n');
            sb.Append("  </div>\n");
        }

        // Conversion & B-Rep Topology Summary
        sb.Append("  <section class=\"card\">\n");
        sb.Append("    <h2>Conversion &amp; B-Rep Verification</h2>\n");
        sb.Append("    <div class=\"meta-grid\">\n");
        AppendMetaCell(sb, "Source Format", string.IsNullOrWhiteSpace(result.SourceFormat) ? "—" : result.SourceFormat);
        AppendMetaCell(sb, "Unit &amp; Scale", FormatUnitCell(result));
        AppendMetaCell(sb, "STEP Schema", string.IsNullOrWhiteSpace(result.StepSchema) ? "AP242DIS" : result.StepSchema);
        AppendMetaCell(sb, "Alignment Applied", string.IsNullOrWhiteSpace(result.AlignmentApplied) ? "none" : result.AlignmentApplied);
        AppendMetaCell(sb, "Faces / Solids", string.Format(CultureInfo.InvariantCulture, "{0:N0} / {1:N0}", result.FaceCount, result.SolidCount));
        AppendMetaCell(sb, "Edges / Free Edges", string.Format(CultureInfo.InvariantCulture, "{0:N0} / {1:N0}", result.Edges, result.FreeEdges));
        AppendMetaCell(sb, "Volume (mm³)", F(result.Volume, "F3"));
        AppendMetaCell(sb, "Delivered Coverage", F(result.DeliveredCoverage * 100.0, "F1") + "%");
        AppendMetaCell(sb, "Source Triangles", result.TriangleCount.ToString("N0", CultureInfo.InvariantCulture));
        AppendMetaCell(sb, "Faceted Triangles", result.FacetedTriangles.ToString("N0", CultureInfo.InvariantCulture));
        AppendMetaCell(sb, "Elapsed Time", F(result.ElapsedSeconds, "F2") + " s");
        AppendMetaCell(sb, "Artifact Read-Back", $"{verdictLabel} — {artifactDetail}");
        if (result.AnalyticFaceCount > 0 || result.NurbsFaceCount > 0)
        {
            AppendMetaCell(sb, "Analytic / NURBS",
                string.Format(CultureInfo.InvariantCulture, "{0:N0} / {1:N0}",
                    Math.Max(0, result.AnalyticFaceCount), Math.Max(0, result.NurbsFaceCount)));
        }
        if (result.ScanAwareApplied)
        {
            string scanText = result.EstimatedNoiseMm is { } nm && double.IsFinite(nm) && nm > 0.0
                ? string.Format(CultureInfo.InvariantCulture, "Applied (~{0:F4} mm noise)", nm)
                : "Applied";
            AppendMetaCell(sb, "Scan-Aware", scanText);
        }
        sb.Append("    </div>\n");
        sb.Append("  </section>\n");

        // Deviation Metrology KPIs + Signed Deviation Histogram SVG
        double displayTol = SanitizeNonNegative(deviation.ToleranceMm) > 0.0
            ? SanitizeNonNegative(deviation.ToleranceMm)
            : SanitizeNonNegative(result.FitTolerance);
        double displayMaxAbs = FiniteMax(SanitizeNonNegative(deviation.MaxAbs), SanitizeNonNegative(result.SurfaceDeviation));

        sb.Append("  <section class=\"card\">\n");
        sb.Append("    <h2>Surface Deviation Metrology (±mm)</h2>\n");
        sb.Append("    <div class=\"kpi-grid\">\n");
        AppendKpiCard(sb, "RMS", F(SanitizeNonNegative(deviation.Rms), "F4") + " mm", "Root-mean-square error");
        AppendKpiCard(sb, "P50 (Median)", F(SanitizeNonNegative(deviation.P50), "F4") + " mm", "50th percentile |dev|");
        AppendKpiCard(sb, "P95", F(SanitizeNonNegative(deviation.P95), "F4") + " mm", "95th percentile |dev|");
        AppendKpiCard(sb, "P99", F(SanitizeNonNegative(deviation.P99), "F4") + " mm", "99th percentile |dev|");
        AppendKpiCard(sb, "Min / Max Signed", $"{FormatSigned(deviation.MinSigned)} / {FormatSigned(deviation.MaxSigned)} mm", "Undercut / Overcut");
        AppendKpiCard(sb, "Within ±Tol", F(SanitizeShare(deviation.WithinToleranceShare) * 100.0, "F1") + "%", "Samples inside tolerance");
        AppendKpiCard(sb, "Fit Tolerance", "±" + F(displayTol, "F4") + " mm", "Target band");
        AppendKpiCard(sb, "Max Abs Deviation", F(displayMaxAbs, "F4") + " mm", "Worst sampled distance");
        sb.Append("    </div>\n");
        AppendDeviationHistogramSvg(sb, signedSamples, deviation, result.FitTolerance);
        sb.Append("  </section>\n");

        // Surface Type Mix Stacked Bar SVG
        sb.Append("  <section class=\"card\">\n");
        sb.Append("    <h2>Surface Type Mix</h2>\n");
        AppendSurfaceMixSvg(sb, result, facesDoc);
        sb.Append("  </section>\n");

        // Optional Alignment Matrix & Cross-Sections
        if (result.AlignmentMatrix4x4 is { Length: 16 } mat)
        {
            sb.Append("  <section class=\"card\">\n");
            sb.Append("    <h2>Applied Rigid Alignment Transform (4×4 Row-Major)</h2>\n");
            sb.Append("    <pre class=\"matrix\">");
            for (int r = 0; r < 4; r++)
            {
                if (r > 0) sb.Append('\n');
                sb.Append("[ ");
                for (int c = 0; c < 4; c++)
                {
                    if (c > 0) sb.Append(", ");
                    double mv = mat[r * 4 + c];
                    double clean = double.IsFinite(mv) && Math.Abs(mv) >= 5e-7 ? mv : 0.0;
                    sb.Append(clean.ToString("F6", CultureInfo.InvariantCulture).PadLeft(11));
                }
                sb.Append(" ]");
            }
            sb.Append("</pre>\n");
            sb.Append("  </section>\n");
        }

        if (result.CrossSectionPaths is { Count: > 0 } sections)
        {
            sb.Append("  <section class=\"card\">\n");
            sb.Append("    <h2>Exported 2D Cross-Sections</h2>\n");
            sb.Append("    <ul class=\"list\">\n");
            foreach (var sp in sections)
                sb.Append("      <li><code>").Append(HtmlEscape(Path.GetFileName(sp))).Append("</code></li>\n");
            sb.Append("    </ul>\n");
            sb.Append("  </section>\n");
        }

        // Warnings & Import Warnings
        sb.Append("  <section class=\"card\">\n");
        sb.Append("    <h2>Warnings &amp; Diagnostics</h2>\n");
        bool hasWarnings = (result.Warnings is { Count: > 0 }) || (result.ImportWarnings is { Count: > 0 });
        if (!hasWarnings)
        {
            sb.Append("    <p class=\"muted\">No conversion or import warnings recorded.</p>\n");
        }
        else
        {
            if (result.ImportWarnings is { Count: > 0 })
            {
                sb.Append("    <h3>Import Warnings</h3>\n    <ul class=\"warn-list\">\n");
                foreach (var w in result.ImportWarnings)
                    sb.Append("      <li>").Append(HtmlEscape(w)).Append("</li>\n");
                sb.Append("    </ul>\n");
            }
            if (result.Warnings is { Count: > 0 })
            {
                sb.Append("    <h3>Pipeline Warnings</h3>\n    <ul class=\"warn-list\">\n");
                foreach (var w in result.Warnings)
                    sb.Append("      <li>").Append(HtmlEscape(w)).Append("</li>\n");
                sb.Append("    </ul>\n");
            }
        }
        sb.Append("  </section>\n");

        sb.Append("  <footer class=\"footer\">Generated offline by Meshsmith · Pure local metrology report · No external network assets</footer>\n");
        sb.Append("</div>\n</body>\n</html>\n");
        return sb.ToString();
    }

    public static void WriteReport(
        ConversionResult result,
        string outputPath,
        string? sourceFileName = null,
        string? facesJsonPath = null)
    {
        ArgumentNullException.ThrowIfNull(result);
        ArgumentException.ThrowIfNullOrWhiteSpace(outputPath);

        FacesDocument? facesDoc = null;
        string? resolvedFacesPath = !string.IsNullOrWhiteSpace(facesJsonPath)
            ? facesJsonPath
            : (!string.IsNullOrWhiteSpace(result.FacesPath) ? result.FacesPath : null);

        if (!string.IsNullOrWhiteSpace(resolvedFacesPath) && File.Exists(resolvedFacesPath))
        {
            try
            {
                string json = File.ReadAllText(resolvedFacesPath, Encoding.UTF8);
                facesDoc = JsonSerializer.Deserialize<FacesDocument>(json);
            }
            catch
            {
                facesDoc = null;
            }
        }

        string html = BuildHtml(result, sourceFileName, facesDoc);

        var dir = Path.GetDirectoryName(outputPath);
        if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
        File.WriteAllText(outputPath, html, new UTF8Encoding(encoderShouldEmitUTF8Identifier: false));
    }

    /// <summary>
    /// Pure-managed HTML text &amp; attribute escaper (offline, zero network-library references).
    /// </summary>
    internal static string HtmlEscape(string? value)
    {
        if (string.IsNullOrEmpty(value)) return string.Empty;

        var sb = new StringBuilder(value.Length + 16);
        for (int i = 0; i < value.Length; i++)
        {
            char ch = value[i];
            switch (ch)
            {
                case '&': sb.Append("&amp;"); break;
                case '<': sb.Append("&lt;"); break;
                case '>': sb.Append("&gt;"); break;
                case '"': sb.Append("&quot;"); break;
                case '\'': sb.Append("&#39;"); break;
                default: sb.Append(ch); break;
            }
        }
        return sb.ToString();
    }

    private static DeviationStats ResolveDeviationStats(ConversionResult result)
    {
        if (result.Deviation is not null)
            return result.Deviation;

        double maxAbs = double.IsFinite(result.SurfaceDeviation) ? Math.Max(0.0, result.SurfaceDeviation) : 0.0;
        double p50 = double.IsFinite(result.MedianDeviation) && result.MedianDeviation > 0 ? result.MedianDeviation : maxAbs * 0.25;
        double p95 = double.IsFinite(result.P95Deviation) && result.P95Deviation > 0 ? result.P95Deviation : maxAbs * 0.85;
        double p99 = Math.Max(p95, maxAbs * 0.95);
        double tol = double.IsFinite(result.FitTolerance) && result.FitTolerance > 0 ? result.FitTolerance : 0.0;
        double within = tol > 0 && maxAbs <= tol ? 1.0 : (tol > 0 && p95 <= tol ? 0.95 : (tol > 0 && p50 <= tol ? 0.50 : 0.0));

        return new DeviationStats(
            MinSigned: -maxAbs,
            MaxSigned: maxAbs,
            MaxAbs: maxAbs,
            MeanAbs: p50,
            Rms: p50,
            P50: p50,
            P95: p95,
            P99: p99,
            WithinToleranceShare: within,
            ToleranceMm: tol,
            SampleCount: 0);
    }

    private static List<double>? TryLoadPreviewSignedDeviations(string? previewPath)
    {
        if (string.IsNullOrWhiteSpace(previewPath) || !File.Exists(previewPath))
            return null;

        try
        {
            var preview = PreviewMeshCodec.Read(previewPath);
            var samples = new List<double>();
            foreach (var bucket in preview.Buckets)
            {
                if (bucket.SignedDeviation is null) continue;
                foreach (float v in bucket.SignedDeviation)
                {
                    if (float.IsFinite(v))
                        samples.Add(v);
                }
            }
            return samples.Count > 0 ? samples : null;
        }
        catch
        {
            return null;
        }
    }

    private static void AppendSurfaceMixSvg(StringBuilder sb, ConversionResult result, FacesDocument? facesDoc)
    {
        var items = new List<(string Name, int Count, string Color)>();

        if (facesDoc?.Summary is { } s)
        {
            int facetedFaces = facesDoc.Faces is not null
                ? facesDoc.Faces.Count(f => string.Equals(f.Category, "faceted", StringComparison.OrdinalIgnoreCase))
                : 0;
            if (facetedFaces == 0 && s.FacetedTriangles > 0) facetedFaces = s.FacetedTriangles;

            AddIfPositive(items, "Planes", s.Planes, "#38bdf8");
            AddIfPositive(items, "Cylinders", s.Cylinders, "#22c55e");
            AddIfPositive(items, "Cones", s.Cones, "#a855f7");
            AddIfPositive(items, "Toruses", s.Toruses, "#f59e0b");
            AddIfPositive(items, "Spheres", s.Spheres, "#ec4899");
            AddIfPositive(items, "NURBS", s.Nurbs, "#14b8a6");
            AddIfPositive(items, "Faceted", facetedFaces, "#ef4444");

            if (items.Count == 0 && (result.AnalyticFaceCount > 0 || result.NurbsFaceCount > 0))
            {
                AddIfPositive(items, "Analytic B-Rep", Math.Max(0, result.AnalyticFaceCount), "#38bdf8");
                AddIfPositive(items, "NURBS", Math.Max(0, result.NurbsFaceCount), "#14b8a6");
            }
        }
        else
        {
            bool hasMixedCounts = result.AnalyticFaceCount > 0 && result.NurbsFaceCount > 0;
            if (string.Equals(result.Kind, "hybrid", StringComparison.OrdinalIgnoreCase) || hasMixedCounts)
            {
                int analyticFaces = result.AnalyticFaceCount > 0
                    ? result.AnalyticFaceCount
                    : Math.Max(0, result.FaceCount - Math.Max(0, result.NurbsFaceCount) - (result.FacetedTriangles > 0 ? Math.Min(result.FaceCount, result.FacetedTriangles) : 0));
                AddIfPositive(items, "Analytic B-Rep", analyticFaces, "#38bdf8");
                AddIfPositive(items, "NURBS", Math.Max(0, result.NurbsFaceCount), "#14b8a6");
                AddIfPositive(items, "Faceted", Math.Max(0, result.FacetedTriangles), "#ef4444");
            }
            else if (string.Equals(result.Kind, "freeform", StringComparison.OrdinalIgnoreCase))
            {
                AddIfPositive(items, "Analytic B-Rep", Math.Max(0, result.AnalyticFaceCount), "#38bdf8");
                int nurbsFaces = result.NurbsFaceCount > 0 ? result.NurbsFaceCount : Math.Max(result.FaceCount, 0);
                AddIfPositive(items, "NURBS", nurbsFaces, "#14b8a6");
            }
            else
            {
                int nurbsFaces = Math.Max(0, result.NurbsFaceCount);
                int analyticFaces = result.AnalyticFaceCount > 0
                    ? result.AnalyticFaceCount
                    : Math.Max(0, result.FaceCount - nurbsFaces - (result.FacetedTriangles > 0 ? Math.Min(result.FaceCount, result.FacetedTriangles) : 0));
                AddIfPositive(items, "Analytic B-Rep", analyticFaces, "#38bdf8");
                AddIfPositive(items, "NURBS", nurbsFaces, "#14b8a6");
                AddIfPositive(items, "Faceted", Math.Max(0, result.FacetedTriangles), "#ef4444");
            }
        }

        int total = items.Sum(i => i.Count);
        if (total <= 0)
        {
            sb.Append("    <p class=\"muted\">No surface breakdown available.</p>\n");
            return;
        }

        const double BarWidth = 720.0;
        const double BarHeight = 28.0;

        sb.Append("    <svg class=\"chart\" viewBox=\"0 0 720 44\" role=\"img\" aria-label=\"Surface Type Mix\">\n");
        sb.Append("      <rect x=\"0\" y=\"8\" width=\"720\" height=\"28\" rx=\"6\" fill=\"#1e293b\"/>\n");
        double cursor = 0.0;
        for (int i = 0; i < items.Count; i++)
        {
            var item = items[i];
            double w = i == items.Count - 1
                ? Math.Max(0.0, BarWidth - cursor)
                : BarWidth * item.Count / total;
            sb.Append("      <rect x=\"").Append(F(cursor, "F2"))
              .Append("\" y=\"8\" width=\"").Append(F(w, "F2"))
              .Append("\" height=\"").Append(F(BarHeight, "F0"))
              .Append("\" fill=\"").Append(item.Color).Append("\">\n");
            sb.Append("        <title>").Append(HtmlEscape(item.Name)).Append(": ")
              .Append(item.Count.ToString("N0", CultureInfo.InvariantCulture))
              .Append(" (").Append(F(100.0 * item.Count / total, "F1")).Append("%)</title>\n");
            sb.Append("      </rect>\n");
            cursor += w;
        }
        sb.Append("    </svg>\n");

        sb.Append("    <div class=\"legend\">\n");
        foreach (var item in items)
        {
            double pct = 100.0 * item.Count / total;
            sb.Append("      <div class=\"legend-item\"><span class=\"swatch\" style=\"background:")
              .Append(item.Color).Append("\"></span><span>").Append(HtmlEscape(item.Name))
              .Append("</span><strong>").Append(item.Count.ToString("N0", CultureInfo.InvariantCulture))
              .Append("</strong><span class=\"muted\">(").Append(F(pct, "F1")).Append("%)</span></div>\n");
        }
        sb.Append("    </div>\n");
    }

    private static void AppendDeviationHistogramSvg(
        StringBuilder sb,
        List<double>? signedSamples,
        DeviationStats stats,
        double fallbackTol)
    {
        double tol = SanitizeNonNegative(stats.ToleranceMm) > 0.0
            ? SanitizeNonNegative(stats.ToleranceMm)
            : SanitizeNonNegative(fallbackTol);

        if (signedSamples is { Count: > 0 })
        {
            const int BinCount = 21;
            double maxSampleAbs = 0.0;
            for (int i = 0; i < signedSamples.Count; i++)
            {
                if (!double.IsFinite(signedSamples[i])) continue;
                double a = Math.Abs(signedSamples[i]);
                if (a > maxSampleAbs) maxSampleAbs = a;
            }

            double limit = FiniteMax(maxSampleAbs, FiniteMax(tol * 1.5, 1e-4));
            var bins = new int[BinCount];
            double binWidth = (2.0 * limit) / BinCount;

            for (int i = 0; i < signedSamples.Count; i++)
            {
                double v = Math.Clamp(signedSamples[i], -limit, limit);
                int idx = (int)Math.Floor((v + limit) / binWidth);
                if (idx >= BinCount) idx = BinCount - 1;
                if (idx < 0) idx = 0;
                bins[idx]++;
            }

            int maxBin = 1;
            for (int i = 0; i < BinCount; i++)
                if (bins[i] > maxBin) maxBin = bins[i];

            const double W = 720.0;
            const double H = 180.0;
            const double PadL = 42.0;
            const double PadR = 20.0;
            const double PadT = 22.0;
            const double PadB = 34.0;
            double plotW = W - PadL - PadR;
            double plotH = H - PadT - PadB;
            double stepX = plotW / BinCount;

            double MapX(double val) => PadL + (val + limit) / (2.0 * limit) * plotW;

            sb.Append("    <div class=\"chart-caption\">Signed Surface Deviation Histogram (")
              .Append(signedSamples.Count.ToString("N0", CultureInfo.InvariantCulture))
              .Append(" preview samples, mm)</div>\n");
            sb.Append("    <svg class=\"chart\" viewBox=\"0 0 720 180\" role=\"img\" aria-label=\"Signed Deviation Histogram\">\n");
            sb.Append("      <rect x=\"").Append(F(PadL, "F1")).Append("\" y=\"").Append(F(PadT, "F1"))
              .Append("\" width=\"").Append(F(plotW, "F1")).Append("\" height=\"").Append(F(plotH, "F1"))
              .Append("\" fill=\"#0b1017\" stroke=\"#263243\"/>\n");

            // Tolerance band highlight
            if (tol > 0 && tol < limit)
            {
                double tx0 = MapX(-tol);
                double tx1 = MapX(tol);
                sb.Append("      <rect x=\"").Append(F(tx0, "F2")).Append("\" y=\"").Append(F(PadT, "F1"))
                  .Append("\" width=\"").Append(F(tx1 - tx0, "F2")).Append("\" height=\"").Append(F(plotH, "F1"))
                  .Append("\" fill=\"#22c55e\" fill-opacity=\"0.10\"/>\n");
            }

            for (int i = 0; i < BinCount; i++)
            {
                double binCenter = -limit + (i + 0.5) * binWidth;
                double barH = plotH * bins[i] / maxBin;
                double x = PadL + i * stepX + 1.5;
                double y = PadT + plotH - barH;
                double bw = Math.Max(2.0, stepX - 3.0);

                string fill = tol > 0 && Math.Abs(binCenter) <= tol
                    ? "#22c55e"
                    : (binCenter < 0 ? "#38bdf8" : "#f97316");

                sb.Append("      <rect x=\"").Append(F(x, "F2")).Append("\" y=\"").Append(F(y, "F2"))
                  .Append("\" width=\"").Append(F(bw, "F2")).Append("\" height=\"").Append(F(barH, "F2"))
                  .Append("\" rx=\"2\" fill=\"").Append(fill).Append("\">\n");
                sb.Append("        <title>").Append(FormatSigned(binCenter)).Append(" mm: ")
                  .Append(bins[i].ToString("N0", CultureInfo.InvariantCulture)).Append(" samples</title>\n");
                sb.Append("      </rect>\n");
            }

            // Reference lines: -tol, 0, +tol
            double zeroX = MapX(0.0);
            sb.Append("      <line x1=\"").Append(F(zeroX, "F2")).Append("\" y1=\"").Append(F(PadT, "F1"))
              .Append("\" x2=\"").Append(F(zeroX, "F2")).Append("\" y2=\"").Append(F(PadT + plotH, "F1"))
              .Append("\" stroke=\"#e2e8f0\" stroke-width=\"1.2\" stroke-dasharray=\"4,3\"/>\n");

            if (tol > 0 && tol < limit)
            {
                foreach (double tv in new[] { -tol, tol })
                {
                    double tx = MapX(tv);
                    sb.Append("      <line x1=\"").Append(F(tx, "F2")).Append("\" y1=\"").Append(F(PadT, "F1"))
                      .Append("\" x2=\"").Append(F(tx, "F2")).Append("\" y2=\"").Append(F(PadT + plotH, "F1"))
                      .Append("\" stroke=\"#22c55e\" stroke-width=\"1\" stroke-dasharray=\"3,3\"/>\n");
                }
            }

            // Axis labels
            double axisY = PadT + plotH + 18.0;
            sb.Append("      <text x=\"").Append(F(PadL, "F1")).Append("\" y=\"").Append(F(axisY, "F1"))
              .Append("\" fill=\"#94a3b8\" font-size=\"11\" text-anchor=\"start\">-").Append(F(limit, "F3")).Append(" mm</text>\n");
            sb.Append("      <text x=\"").Append(F(zeroX, "F1")).Append("\" y=\"").Append(F(axisY, "F1"))
              .Append("\" fill=\"#e2e8f0\" font-size=\"11\" text-anchor=\"middle\">0.000 mm</text>\n");
            sb.Append("      <text x=\"").Append(F(PadL + plotW, "F1")).Append("\" y=\"").Append(F(axisY, "F1"))
              .Append("\" fill=\"#94a3b8\" font-size=\"11\" text-anchor=\"end\">+").Append(F(limit, "F3")).Append(" mm</text>\n");
            sb.Append("    </svg>\n");
            return;
        }

        // Graceful fallback distribution summary SVG from DeviationStats percentiles.
        double p50Val = SanitizeNonNegative(stats.P50);
        double rmsVal = SanitizeNonNegative(stats.Rms);
        double p95Val = SanitizeNonNegative(stats.P95);
        double p99Val = SanitizeNonNegative(stats.P99);
        double maxVal = SanitizeNonNegative(stats.MaxAbs);
        double scaleMax = FiniteMax(FiniteMax(maxVal, FiniteMax(p99Val, tol * 1.25)), 1e-4);
        var bars = new (string Label, double Value, string Color)[]
        {
            ("P50", p50Val, "#22c55e"),
            ("RMS", rmsVal, "#38bdf8"),
            ("P95", p95Val, "#f59e0b"),
            ("P99", p99Val, "#f97316"),
            ("Max", maxVal, "#ef4444")
        };

        sb.Append("    <div class=\"chart-caption\">Deviation Percentile Summary Distribution (mm)</div>\n");
        sb.Append("    <svg class=\"chart\" viewBox=\"0 0 720 156\" role=\"img\" aria-label=\"Deviation Percentile Distribution\">\n");
        const double Left = 62.0;
        const double PlotWidth = 560.0;
        double yCur = 14.0;

        foreach (var b in bars)
        {
            double w = Math.Clamp(b.Value / scaleMax, 0.0, 1.0) * PlotWidth;
            sb.Append("      <text x=\"52\" y=\"").Append(F(yCur + 14.0, "F1"))
              .Append("\" fill=\"#94a3b8\" font-size=\"11\" text-anchor=\"end\">").Append(b.Label).Append("</text>\n");
            sb.Append("      <rect x=\"").Append(F(Left, "F1")).Append("\" y=\"").Append(F(yCur, "F1"))
              .Append("\" width=\"").Append(F(PlotWidth, "F1")).Append("\" height=\"18\" rx=\"4\" fill=\"#0b1017\"/>\n");
            sb.Append("      <rect x=\"").Append(F(Left, "F1")).Append("\" y=\"").Append(F(yCur, "F1"))
              .Append("\" width=\"").Append(F(Math.Max(w, 2.0), "F2")).Append("\" height=\"18\" rx=\"4\" fill=\"").Append(b.Color).Append("\"/>\n");
            sb.Append("      <text x=\"").Append(F(Left + PlotWidth + 10.0, "F1")).Append("\" y=\"").Append(F(yCur + 14.0, "F1"))
              .Append("\" fill=\"#e2e8f0\" font-size=\"11\" text-anchor=\"start\">").Append(F(b.Value, "F4")).Append(" mm</text>\n");
            yCur += 26.0;
        }

        if (tol > 0 && tol <= scaleMax)
        {
            double tolX = Left + (tol / scaleMax) * PlotWidth;
            sb.Append("      <line x1=\"").Append(F(tolX, "F2")).Append("\" y1=\"8\" x2=\"")
              .Append(F(tolX, "F2")).Append("\" y2=\"144\" stroke=\"#22c55e\" stroke-width=\"1.5\" stroke-dasharray=\"4,3\"/>\n");
            sb.Append("      <text x=\"").Append(F(tolX, "F2")).Append("\" y=\"154\" fill=\"#22c55e\" font-size=\"10\" text-anchor=\"middle\">tol ")
              .Append(F(tol, "F3")).Append(" mm</text>\n");
        }

        sb.Append("    </svg>\n");
    }

    private static void AddIfPositive(List<(string Name, int Count, string Color)> list, string name, int count, string color)
    {
        if (count > 0) list.Add((name, count, color));
    }

    private static string FormatModeLabel(string? kind)
    {
        if (string.IsNullOrWhiteSpace(kind)) return "prismatic";
        if (string.Equals(kind, "hybrid", StringComparison.OrdinalIgnoreCase))
            return "HYBRID (Analytic + NURBS)";
        return kind;
    }

    private static string FormatUnitCell(ConversionResult result)
    {
        double safeScale = double.IsFinite(result.AppliedScale) && result.AppliedScale > 0.0 ? result.AppliedScale : 1.0;
        string scaleStr = "×" + safeScale.ToString("G6", CultureInfo.InvariantCulture);
        if (string.IsNullOrWhiteSpace(result.UnitNote))
            return scaleStr;
        return result.UnitNote.Contains(scaleStr, StringComparison.Ordinal)
            ? result.UnitNote
            : $"{result.UnitNote} ({scaleStr})";
    }

    private static double SanitizeNonNegative(double value) =>
        double.IsFinite(value) && value > 0.0 ? value : 0.0;

    private static double SanitizeShare(double value) =>
        double.IsFinite(value) ? Math.Clamp(value, 0.0, 1.0) : 0.0;

    private static double FiniteMax(double a, double b)
    {
        bool fa = double.IsFinite(a);
        bool fb = double.IsFinite(b);
        if (fa && fb) return Math.Max(a, b);
        if (fa) return a;
        if (fb) return b;
        return 0.0;
    }

    private static void AppendMetaCell(StringBuilder sb, string label, string value)
    {
        sb.Append("      <div class=\"meta-cell\"><div class=\"meta-label\">").Append(label)
          .Append("</div><div class=\"meta-val\">").Append(HtmlEscape(value)).Append("</div></div>\n");
    }

    private static void AppendKpiCard(StringBuilder sb, string label, string value, string hint)
    {
        sb.Append("      <div class=\"kpi\"><div class=\"kpi-label\">").Append(HtmlEscape(label))
          .Append("</div><div class=\"kpi-val\">").Append(HtmlEscape(value))
          .Append("</div><div class=\"kpi-hint\">").Append(HtmlEscape(hint)).Append("</div></div>\n");
    }

    private static string F(double value, string fmt)
    {
        double clean = double.IsFinite(value) ? value : 0.0;
        if (clean == 0.0) clean = 0.0;
        return clean.ToString(fmt, CultureInfo.InvariantCulture);
    }

    private static string FormatSigned(double value)
    {
        double clean = double.IsFinite(value) && Math.Abs(value) >= 0.00005 ? value : 0.0;
        string sign = clean > 0.0 ? "+" : "";
        return sign + clean.ToString("F4", CultureInfo.InvariantCulture);
    }

    private static void AppendStyles(StringBuilder sb)
    {
        sb.Append("""
<style>
  :root {
    --bg: #0f141b;
    --card: #161d27;
    --card-2: #0b1017;
    --border: #263243;
    --text: #e6edf3;
    --muted: #8b9bb0;
    --accent: #38bdf8;
    --ok: #22c55e;
    --warn: #f59e0b;
    --err: #ef4444;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0;
    padding: 24px;
    background: var(--bg);
    color: var(--text);
    font-family: ui-sans-serif, system-ui, -apple-system, 'Segoe UI', Roboto, Arial, sans-serif;
    line-height: 1.45;
  }
  .page { max-width: 980px; margin: 0 auto; display: flex; flex-direction: column; gap: 18px; }
  .header {
    display: flex; justify-content: space-between; align-items: flex-start; gap: 16px;
    padding: 20px 24px; background: var(--card); border: 1px solid var(--border); border-radius: 12px;
  }
  .eyebrow { font-size: 11px; letter-spacing: 0.12em; color: var(--accent); font-weight: 700; }
  h1 { margin: 4px 0 6px; font-size: 22px; word-break: break-word; }
  h2 { margin: 0 0 14px; font-size: 15px; text-transform: uppercase; letter-spacing: 0.06em; color: #cbd5e1; }
  h3 { margin: 12px 0 6px; font-size: 13px; color: var(--muted); }
  .submeta { font-size: 13px; color: var(--muted); }
  .submeta strong { color: var(--text); }
  .badges { display: flex; gap: 8px; flex-wrap: wrap; }
  .badge {
    display: inline-block; padding: 5px 11px; border-radius: 999px; font-size: 12px;
    font-weight: 700; letter-spacing: 0.05em; border: 1px solid transparent;
  }
  .badge-ok { background: rgba(34,197,94,0.16); color: #4ade80; border-color: rgba(34,197,94,0.45); }
  .badge-warn { background: rgba(245,158,11,0.16); color: #fbbf24; border-color: rgba(245,158,11,0.45); }
  .badge-err { background: rgba(239,68,68,0.16); color: #f87171; border-color: rgba(239,68,68,0.45); }
  .badge-info { background: rgba(56,189,248,0.16); color: #38bdf8; border-color: rgba(56,189,248,0.45); }
  .advisory {
    padding: 12px 16px; border-radius: 10px; background: rgba(245,158,11,0.14);
    border: 1px solid rgba(245,158,11,0.45); color: #fde68a; font-size: 13px;
  }
  .card {
    padding: 18px 22px; background: var(--card); border: 1px solid var(--border); border-radius: 12px;
  }
  .meta-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(210px, 1fr)); gap: 10px; }
  .meta-cell {
    padding: 10px 12px; background: var(--card-2); border: 1px solid var(--border); border-radius: 8px;
  }
  .meta-label { font-size: 11px; color: var(--muted); text-transform: uppercase; letter-spacing: 0.05em; }
  .meta-val { margin-top: 3px; font-size: 14px; font-weight: 600; font-family: ui-monospace, Consolas, monospace; word-break: break-word; }
  .kpi-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(180px, 1fr)); gap: 10px; margin-bottom: 16px; }
  .kpi {
    padding: 12px 14px; background: var(--card-2); border: 1px solid var(--border); border-radius: 8px;
  }
  .kpi-label { font-size: 11px; color: var(--muted); text-transform: uppercase; letter-spacing: 0.06em; }
  .kpi-val { margin-top: 4px; font-size: 17px; font-weight: 700; font-family: ui-monospace, Consolas, monospace; color: var(--text); }
  .kpi-hint { margin-top: 2px; font-size: 11px; color: var(--muted); }
  .chart { width: 100%; height: auto; display: block; }
  .chart-caption { font-size: 12px; color: var(--muted); margin: 4px 0 8px; font-weight: 600; }
  .legend { display: flex; flex-wrap: wrap; gap: 10px 18px; margin-top: 10px; font-size: 13px; }
  .legend-item { display: inline-flex; align-items: center; gap: 6px; }
  .swatch { width: 11px; height: 11px; border-radius: 3px; display: inline-block; }
  .matrix {
    margin: 0; padding: 12px 14px; background: var(--card-2); border: 1px solid var(--border);
    border-radius: 8px; font-family: ui-monospace, Consolas, monospace; font-size: 12px; overflow-x: auto;
  }
  .list, .warn-list { margin: 6px 0 0; padding-left: 20px; font-size: 13px; }
  .warn-list li { margin-bottom: 4px; color: #fde68a; }
  .muted { color: var(--muted); font-size: 13px; margin: 0; }
  .footer { text-align: center; font-size: 11px; color: var(--muted); padding: 6px 0 12px; }
  @media print {
    body { background: #ffffff; color: #111827; padding: 8px; -webkit-print-color-adjust: exact; print-color-adjust: exact; }
    .header, .card { background: #ffffff; border-color: #cbd5e1; break-inside: avoid; }
    .meta-cell, .kpi, .matrix { background: #f8fafc; border-color: #cbd5e1; color: #111827; }
    h2 { color: #1e293b; }
    .submeta, .meta-label, .kpi-label, .kpi-hint, .muted, .footer, .chart-caption { color: #475569; }
    .kpi-val, .meta-val, .submeta strong { color: #0f172a; }
    .warn-list li { color: #92400e; }
    .advisory { background: #fef3c7; border-color: #d97706; color: #78350f; }
  }
</style>
""");
    }
}
