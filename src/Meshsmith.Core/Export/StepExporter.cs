using OCC.Core.BRep;
using OCC.Core.IFSelect;
using OCC.Core.Interface;
using OCC.Core.STEPControl;
using OCC.Core.TopoDS;

namespace Meshsmith.Core.Export;

public static class StepExporter
{
    public static void Write(TopoDS_Shape shape, string path, StepSchema schema = StepSchema.Ap242)
    {
        ArgumentNullException.ThrowIfNull(shape);
        ArgumentException.ThrowIfNullOrWhiteSpace(path);

        var dir = Path.GetDirectoryName(path);
        if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);

        WriteShapeLocked(shape, path, schema);
        StepTextMender.MendFile(path);
    }

    /// <summary>
    /// Writes a body that is NOT a closed solid as a shell-based surface model.
    ///
    /// <para>A compound of the body's shells makes OCCT emit SHELL_BASED_SURFACE_MODEL + OPEN_SHELL,
    /// which is what an open body actually is. A body wrapped in a SOLID instead claims
    /// MANIFOLD_SOLID_BREP: measured on this binding, a solid built from an open two-face shell writes
    /// MANIFOLD_SOLID_BREP=1 with CLOSED_SHELL=1, while the same shell written raw or in a compound
    /// writes SHELL_BASED_SURFACE_MODEL=1 / OPEN_SHELL=1. That fake solid is the STEP lie - a holey
    /// body reads as a solid in any closed-solid importer.</para>
    ///
    /// <para>The faces are grouped into ONE shell before the compound. A compound of loose faces is
    /// also open, but it reports one SHELL_BASED_SURFACE_MODEL per face (measured: 2 for two quads),
    /// so the file would claim two surface models for one body. Grouping is BRep_Builder.MakeShell,
    /// which stitches nothing and needs no tolerance: the caller's faces are written as they are.</para>
    /// </summary>
    public static void WriteSurfaceModel(IEnumerable<TopoDS_Face> faces, string path, StepSchema schema = StepSchema.Ap242)
    {
        ArgumentNullException.ThrowIfNull(faces);
        ArgumentException.ThrowIfNullOrWhiteSpace(path);

        var dir = Path.GetDirectoryName(path);
        if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);

        lock (NativeLoader.OcctGate)
        {
            var shell = new TopoDS_Shell();
            var builder = new BRep_Builder();
            builder.MakeShell(shell);
            foreach (var face in faces) builder.Add(shell, face);

            var compound = new TopoDS_Compound();
            builder.MakeCompound(compound);
            builder.Add(compound, shell);

            WriteShapeLocked(compound, path, schema);
            GC.KeepAlive(shell);
            GC.KeepAlive(builder);
        }
        StepTextMender.MendFile(path);
    }

    private static void WriteShapeLocked(TopoDS_Shape shape, string path, StepSchema schema)
    {
        NativeLoader.Configure();
        string occtSchema = schema.ToOcctSchemaString();

        lock (NativeLoader.OcctGate)
        {
            STEPControl_Controller.Init();
            if (!Interface_Static.SetCVal("write.step.schema", occtSchema))
                throw new InvalidOperationException($"Failed to set OCCT write.step.schema to '{occtSchema}'.");

            var writer = new STEPControl_Writer();
            var transfer = writer.Transfer(shape, STEPControl_StepModelType.STEPControl_AsIs);
            if (transfer != IFSelect_ReturnStatus.IFSelect_RetDone)
                throw new InvalidOperationException($"STEP transfer failed ({occtSchema}): {transfer}");
            if (writer.Write(path) != IFSelect_ReturnStatus.IFSelect_RetDone)
                throw new InvalidOperationException($"STEP write failed ({occtSchema}).");

            GC.KeepAlive(writer);
            GC.KeepAlive(shape);
        }
    }
}
