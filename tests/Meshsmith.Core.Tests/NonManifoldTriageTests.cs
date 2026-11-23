using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Xunit;

namespace Meshsmith.Core.Tests;

public sealed class NonManifoldTriageTests
{
    // A non-manifold input is not a sewing failure and must not read as one. Body35-1 measured:
    // "10 edges shared by more than two triangles", then 9 free edges after every repair path.
    [Fact]
    public void A_non_manifold_input_is_named_as_an_input_defect()
    {
        var mesh = NonManifoldFixture.BowTie();      // 2 triangles sharing ONE edge twice + a fin
        Assert.True(MeshHealth.Measure(mesh, MeshTopology.Build(mesh)).NonManifoldEdges > 0);

        string stl = NonManifoldFixture.WriteStl(mesh);
        try
        {
            var result = ConversionPipeline.Run(stl, new ConversionOptions { RepairMesh = false });
            Assert.Contains(result.Warnings, w => w.Contains("INPUT DEFECT", StringComparison.Ordinal));
            Assert.DoesNotContain(result.Warnings, w => w.Contains("could not be sewn", StringComparison.Ordinal));
        }
        finally { File.Delete(stl); }
    }
}
