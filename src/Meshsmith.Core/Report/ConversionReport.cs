using System.Text.Json.Serialization;

namespace Meshsmith.Core.Report;

public sealed class ConversionReport
{
    [JsonPropertyName("result_kind")] public string ResultKind { get; set; } = "prismatic";
    [JsonPropertyName("output_faces")] public int OutputFaces { get; set; }
    [JsonPropertyName("surface_types")] public Dictionary<string, int> SurfaceTypes { get; set; } = new();
    [JsonPropertyName("faceted_triangles")] public int FacetedTriangles { get; set; }

    /// <summary>The triangle count delivered_coverage is measured against. report.json carried no
    /// total before, so the honest coverage could not be derived on this type - adding the
    /// denominator is what keeps the new number derived instead of stored.</summary>
    [JsonPropertyName("triangles")] public int Triangles { get; set; }
    [JsonPropertyName("fit_tolerance")] public double FitTolerance { get; set; }
    [JsonPropertyName("surface_deviation")] public double SurfaceDeviation { get; set; }
    [JsonPropertyName("deviation_rms"), JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)] public double? DeviationRms { get; set; }
    [JsonPropertyName("deviation_p50"), JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)] public double? DeviationP50 { get; set; }
    [JsonPropertyName("deviation_p95"), JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)] public double? DeviationP95 { get; set; }
    [JsonPropertyName("deviation_p99"), JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)] public double? DeviationP99 { get; set; }
    [JsonPropertyName("deviation_min_signed"), JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)] public double? DeviationMinSigned { get; set; }
    [JsonPropertyName("deviation_max_signed"), JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)] public double? DeviationMaxSigned { get; set; }
    [JsonPropertyName("within_tolerance_share"), JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)] public double? WithinToleranceShare { get; set; }

    // R4: what a decimation erased, in fit tolerances. 0 when none ran - older report.json files stay
    // readable, the same rule the R3 surface-kind fields follow.
    [JsonPropertyName("decimate_from_triangles")] public int DecimateFromTriangles { get; set; }
    [JsonPropertyName("decimate_deviation")] public double DecimateDeviation { get; set; }
    [JsonPropertyName("recon_coverage")] public double ReconCoverage { get; set; }

    /// <summary>Share of triangles that reached the STEP as analytic surface - the complement of
    /// faceted_triangles/triangles. Derived, so a hand-edited value cannot lie: the stored key is
    /// ignored on read and recomputed. Measured on clamp_body0: recon_coverage 0.579, this 0.0.</summary>
    [JsonPropertyName("delivered_coverage")]
    public double DeliveredCoverage => Triangles == 0 ? 0 : 1.0 - (double)FacetedTriangles / Triangles;

    /// <summary>Input triangles per delivered face (output_faces, this document's own face count).
    /// ~1 means nothing was merged; 2-3 is a real analytic face.</summary>
    [JsonPropertyName("tris_per_face")]
    public double TrianglesPerFace => OutputFaces == 0 ? 0 : (double)Triangles / OutputFaces;

    /// <summary>Share of AREA in faces of at least 16 source triangles - the size signal coverage
    /// cannot see. 16 is PrimitiveClassifier.MinPieceTriangles. Stored: this type holds no per-face
    /// data, so the pipeline computes it from the face records while they are in scope.</summary>
    [JsonPropertyName("usable_face_share")] public double UsableFaceShare { get; set; }

    [JsonPropertyName("region_fallbacks")] public int RegionFallbacks { get; set; }
    [JsonPropertyName("warnings")] public List<string> Warnings { get; set; } = new();

    /// <summary>Verified / Mismatch / Skipped — what the written file was found to contain.</summary>
    [JsonPropertyName("artifact_status")] public string ArtifactStatus { get; set; } = "Skipped";
    [JsonPropertyName("artifact_detail")] public string ArtifactDetail { get; set; } = "";
    [JsonPropertyName("step_schema"), JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)] public string? StepSchema { get; set; }
    [JsonPropertyName("alignment"), JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)] public string? Alignment { get; set; }
    [JsonPropertyName("unit_advisory"), JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)] public string? UnitAdvisory { get; set; }
    [JsonPropertyName("scan_aware"), JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)] public bool? ScanAware { get; set; }
    [JsonPropertyName("estimated_noise_mm"), JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)] public double? EstimatedNoiseMm { get; set; }
    [JsonPropertyName("estimated_analytic_share"), JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)] public double? EstimatedAnalyticShare { get; set; }
    [JsonPropertyName("blend_strips_bridged"), JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)] public int? BlendStripsBridged { get; set; }
    [JsonPropertyName("timings")] public Dictionary<string, double> Timings { get; set; } = new();
    [JsonPropertyName("repair")] public Dictionary<string, int> Repair { get; set; } = new();
    [JsonPropertyName("elapsed_seconds")] public double ElapsedSeconds { get; set; }
}
