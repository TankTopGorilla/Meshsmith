using OCC.Core.BRepGProp;
using OCC.Core.BRepMesh;
using OCC.Core.GProp;
using OCC.Core.Message;
using OCC.Core.TopoDS;

namespace Meshsmith.Core.Brep;

/// <summary>
/// Compatibility helpers and cooperative cancellation bridge for NetOcc (OCCT 8.0.1).
/// </summary>
public static class OcctCompat
{
    /// <summary>
    /// Computes the total surface area of a shape via <see cref="BRepGProp.SurfaceProperties"/>.
    /// Replaces <c>Occt.NET</c>'s proprietary <c>TopoDS_Shape.Area</c> property.
    /// </summary>
    public static double Area(this TopoDS_Shape shape)
    {
        if (shape is null || shape.IsNull()) return 0.0;
        var props = new GProp_GProps();
        BRepGProp.SurfaceProperties(shape, props);
        return props.Mass();
    }

    /// <summary>
    /// Runs <see cref="BRepMesh_IncrementalMesh"/> with cooperative <see cref="CancellationToken"/>
    /// cancellation and optional progress reporting via <see cref="OcctProgressBridge"/>.
    /// </summary>
    public static void MeshShape(
        TopoDS_Shape shape,
        double linearDeflection,
        bool isRelative = false,
        double angularDeflection = 0.5,
        bool inParallel = false,
        CancellationToken cancellationToken = default,
        Action<double>? onProgress = null)
    {
        cancellationToken.ThrowIfCancellationRequested();

        using var mesher = new BRepMesh_IncrementalMesh();
        mesher.SetShape(shape);
        ref var p = ref mesher.ChangeParameters();
        p.Deflection = linearDeflection;
        p.Angle = angularDeflection;
        p.Relative = isRelative ? (byte)1 : (byte)0;
        p.InParallel = inParallel ? (byte)1 : (byte)0;

        if (cancellationToken.CanBeCanceled || onProgress is not null)
        {
            using var progress = new OcctProgressBridge(cancellationToken, onProgress);
            using var range = progress.Start();
            mesher.Perform(range);
            cancellationToken.ThrowIfCancellationRequested();
        }
        else
        {
            mesher.Perform();
        }
    }
}

/// <summary>
/// Bridges a .NET <see cref="CancellationToken"/> (and optional progress callback) to OCCT's
/// <see cref="Message_ProgressIndicator"/> so long native operations (sewing, meshing, BOP checks)
/// can report progress and abort cooperatively mid-call.
/// <para>
/// Callers MUST dispose the <see cref="Message_ProgressRange"/> returned by
/// <see cref="Message_ProgressIndicator.Start()"/> BEFORE disposing the indicator itself
/// (<c>using var prog = new OcctProgressBridge(...); using var range = prog.Start();</c>):
/// if the native operation throws before consuming the range, a range finalised after the
/// indicator is destroyed dereferences a dangling native parent pointer.
/// </para>
/// </summary>
public sealed class OcctProgressBridge : Message_ProgressIndicator
{
    private readonly CancellationToken _ct;
    private readonly Action<double>? _onProgress;

    public OcctProgressBridge(CancellationToken ct = default, Action<double>? onProgress = null)
    {
        _ct = ct;
        _onProgress = onProgress;
    }

    protected override void Show(Message_ProgressScope theScope, bool isForce)
    {
        if (_onProgress is not null)
            _onProgress(GetPosition());
    }

    protected override bool UserBreak() => _ct.IsCancellationRequested;
}
