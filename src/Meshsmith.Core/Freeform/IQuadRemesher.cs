using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Freeform;

/// <summary>Configuration for deterministic field-aligned quad remeshing.</summary>
public sealed record QuadRemeshOptions(
    int TargetQuadCount = 1500,
    double CreaseAngleDeg = 30.0,
    bool AlignToBoundaries = true,
    bool Intrinsic = false,
    bool Deterministic = true,
    int TimeoutSeconds = 180,
    int SmoothIterations = 6);

/// <summary>Abstraction for offline triangle-to-quad remeshing engines.</summary>
public interface IQuadRemesher
{
    QuadMesh Remesh(MeshData input, QuadRemeshOptions options, CancellationToken cancellationToken = default);
}
