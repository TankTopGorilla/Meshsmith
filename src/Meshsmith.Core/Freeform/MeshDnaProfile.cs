namespace Meshsmith.Core.Freeform;

/// <summary>High-level geometric and noise topology class determined by <c>MeshDnaProfiler</c>.</summary>
public enum MeshTopologyClass
{
    LowPolyCad = 0,
    CleanCadPrismatic = 1,
    NoisyMechanicalScan = 2,
    MixedHybridPart = 3,
    OrganicFreeform = 4,
    ThinWallShell = 5
}

/// <summary>
/// Fast O(N) / stratified-sampling geometric DNA profile used by Auto v2 routing,
/// scan-aware Prismatic preprocessing, and Hybrid surfacing.
/// </summary>
public sealed record MeshDnaProfile(
    double DiagonalMm,
    double EstimatedNoiseMm,
    double NoiseRatio,
    bool IsNoisyScan,
    double EstimatedAnalyticShare,
    double DoublyCurvedSmoothShare,
    bool IsThinWallCandidate,
    double OpenEdgeRatio,
    bool HasNonManifoldDefect,
    double FlatEdgeShare,
    double CoplanarEdgeShare,
    bool LooksCadTessellated,
    MeshTopologyClass TopologyClass,
    string Summary);
