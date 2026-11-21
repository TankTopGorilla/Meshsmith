using Meshsmith.Core.Export;
using Occt;
using Xunit;

namespace Meshsmith.Core.Tests;

public sealed class OpenShellExportTests
{
    // An open body handed to the plain writer as a SOLID claims MANIFOLD_SOLID_BREP - a lie a
    // closed-solid reader believes. A shell model must be written as a compound of shells, which STEP
    // calls SHELL_BASED_SURFACE_MODEL / OPEN_SHELL. Measured on this binding (Occt.NET 7.9.0):
    //   SOLID wrapping an open shell -> MANIFOLD_SOLID_BREP=1, OPEN_SHELL=0, CLOSED_SHELL=1
    //   compound of one open shell  -> SHELL_BASED_SURFACE_MODEL=1, OPEN_SHELL=1
    //   compound of two bare faces  -> SHELL_BASED_SURFACE_MODEL=2, OPEN_SHELL=2
    // The last line is why WriteSurfaceModel groups the faces into ONE shell: a compound of loose
    // faces is still open, but it reports one surface model per face.
    [Fact]
    public void An_open_shell_is_written_as_a_shell_based_surface_model()
    {
        NativeLoader.Configure();
        var faces = OpenShellFixture.TwoFacesMeetingOnOneEdge();   // open: 4 free edges
        string path = Path.Combine(Path.GetTempPath(), $"openshell-{Guid.NewGuid():N}.step");

        try
        {
            StepExporter.WriteSurfaceModel(faces, path);

            var census = Census(path);
            Assert.Equal(1, census.GetValueOrDefault("SHELL_BASED_SURFACE_MODEL"));
            Assert.Equal(1, census.GetValueOrDefault("OPEN_SHELL"));
            Assert.Equal(0, census.GetValueOrDefault("MANIFOLD_SOLID_BREP"));
            Assert.Equal(2, census.GetValueOrDefault("ADVANCED_FACE"));
        }
        finally { if (File.Exists(path)) File.Delete(path); }
    }

    // The closed path must NOT be wrapped: wrapping a solid would downgrade it to a surface model.
    // The brief wrote this test against two open quads, which contradicts its own name and the
    // measurement above (loose faces never yield MANIFOLD_SOLID_BREP). A closed body is the case
    // that can prove Write() still claims a solid.
    [Fact]
    public void The_plain_writer_still_emits_a_manifold_solid_for_a_closed_body()
    {
        NativeLoader.Configure();
        var closed = OpenShellFixture.ClosedBox();
        string path = Path.Combine(Path.GetTempPath(), $"closed-{Guid.NewGuid():N}.step");
        try
        {
            StepExporter.Write(closed, path);
            Assert.Equal(1, Census(path).GetValueOrDefault("MANIFOLD_SOLID_BREP"));
            Assert.Equal(0, Census(path).GetValueOrDefault("OPEN_SHELL"));
        }
        finally { if (File.Exists(path)) File.Delete(path); }
    }

    private static Dictionary<string, int> Census(string path)
    {
        var d = new Dictionary<string, int>();
        foreach (string line in File.ReadLines(path))
        {
            int eq = line.IndexOf('=');
            if (eq < 0) continue;
            string rest = line[(eq + 1)..].TrimStart();
            int paren = rest.IndexOf('(');
            if (paren <= 0) continue;
            string ent = rest[..paren].Trim();
            if (ent.Length == 0 || !char.IsUpper(ent[0])) continue;
            d[ent] = d.TryGetValue(ent, out int n) ? n + 1 : 1;
        }
        return d;
    }
}
