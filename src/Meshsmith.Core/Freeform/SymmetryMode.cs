namespace Meshsmith.Core.Freeform;

/// <summary>Controls bilateral symmetry detection and half-space symmetric quad remeshing.</summary>
public enum SymmetryMode
{
    /// <summary>Disable symmetry detection and remesh the full mesh directly.</summary>
    None = 0,

    /// <summary>Detect bilateral symmetry and enforce mirrored quad topology while letting local fitting track real scan warp.</summary>
    AutoTopology = 1,

    /// <summary>Detect bilateral symmetry and strictly mirror both quad topology and control-cage positions across the symmetry plane.</summary>
    StrictSymmetric = 2
}
