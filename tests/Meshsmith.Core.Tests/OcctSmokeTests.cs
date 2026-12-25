using Meshsmith.Core.Brep;
using OCC.Core.BRepBuilderAPI;
using OCC.Core.BRepGProp;
using OCC.Core.BRepPrimAPI;
using OCC.Core.GProp;
using OCC.Core.IFSelect;
using OCC.Core.Message;
using OCC.Core.STEPControl;
using OCC.Core.TopAbs;
using OCC.Core.TopExp;
using OCC.Core.TopoDS;
using Xunit;

namespace Meshsmith.Core.Tests;

public class OcctSmokeTests
{
    [Fact]
    public void Box_roundtrips_through_step()
    {
        var box = new BRepPrimAPI_MakeBox(10, 20, 30).Solid();
        var path = Path.Combine(Path.GetTempPath(), $"box-{Guid.NewGuid():N}.step");

        var writer = new STEPControl_Writer();
        Assert.Equal(IFSelect_ReturnStatus.IFSelect_RetDone,
            writer.Transfer(box, STEPControl_StepModelType.STEPControl_AsIs));
        Assert.Equal(IFSelect_ReturnStatus.IFSelect_RetDone, writer.Write(path));

        var reader = new STEPControl_Reader();
        Assert.Equal(IFSelect_ReturnStatus.IFSelect_RetDone, reader.ReadFile(path));
        Assert.True(reader.TransferRoots() > 0);
        var shape = reader.OneShape();

        var props = new GProp_GProps();
        BRepGProp.VolumeProperties(shape, props);
        Assert.Equal(6000.0, props.Mass(), 6);
        Assert.Equal(2200.0, shape.Area(), 6);

        File.Delete(path);
    }

    [Fact]
    public void NativeLoader_configure_silences_default_messenger_idempotently()
    {
        NativeLoader.Configure();
        NativeLoader.Configure();
        Assert.Equal(0, Message.DefaultMessenger().Printers().Length());
    }

    [Fact]
    public void OcctProgressBridge_reports_progress_and_cancels_mid_native_call()
    {
        var sphere = new BRepPrimAPI_MakeSphere(50.0).Shape();
        int callbacks = 0;
        using var cts = new CancellationTokenSource();

        Assert.Throws<OperationCanceledException>(() =>
            OcctCompat.MeshShape(
                sphere,
                linearDeflection: 0.05,
                cancellationToken: cts.Token,
                onProgress: _ =>
                {
                    callbacks++;
                    cts.Cancel();
                }));

        Assert.True(callbacks > 0, "Expected OCCT to invoke OcctProgressBridge.Show during meshing");

        // Also verify SolidBuilder.Sew respects cancellation via OcctProgressBridge.
        var faces = new List<TopoDS_Face>();
        var ex = new TopExp_Explorer(new BRepPrimAPI_MakeBox(10, 20, 30).Shape(), TopAbs_ShapeEnum.TopAbs_FACE);
        while (ex.More()) { faces.Add(TopoDS.Face(ex.Current())); ex.Next(); }

        using var sewCts = new CancellationTokenSource();
        sewCts.Cancel();
        Assert.Throws<OperationCanceledException>(() =>
            SolidBuilder.Sew(faces, tolerance: 1e-3, cancellationToken: sewCts.Token));
    }

    [Fact]
    public void OcctProgressBridge_disposes_range_before_indicator_when_native_call_throws()
    {
        // Regression test: if OCCT throws before closing Message_ProgressRange (e.g. negative
        // linear deflection -> Standard_NumericError), disposing the indicator before the range
        // causes a native UAF AccessViolationException when GC later finalises the range.
        var box = new BRepPrimAPI_MakeBox(10, 20, 30).Shape();
        using var cts = new CancellationTokenSource();

        for (int i = 0; i < 16; i++)
        {
            Assert.ThrowsAny<Exception>(() =>
                OcctCompat.MeshShape(box, linearDeflection: -1.0, cancellationToken: cts.Token));
        }

        GC.Collect();
        GC.WaitForPendingFinalizers();
        GC.Collect();
    }
}
