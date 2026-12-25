using Meshsmith.Core.Brep;
using Meshsmith.Core.Export;
using Xunit;

namespace Meshsmith.Core.Tests;

public sealed class OpenShellVerifyTests
{
    // Volume is SIGN-UNSTABLE for an open body: the salvaged Body11 read back as -11575.65 against
    // +10015.24 in memory, so comparing volume would mark every open shell as a Mismatch. Area is the
    // property that survives the round trip.
    //
    // Area must be read from TopoDS_Shape.Area, NOT from BRepGProp.SurfaceProperties: on this binding
    // (Occt.NET 7.9.0) SurfaceProperties returns the PERIMETER - measured on the 1x1 quad below it
    // returns 4.0 where the area is 1.0, identical to LinearProperties. BRepTests.cs:46 and
    // ConversionPipeline.cs:645 record the same trap.
    [Fact]
    public void An_open_shell_is_verified_by_area_not_volume()
    {
        NativeLoader.Configure();
        string path = Path.Combine(Path.GetTempPath(), $"verify-{Guid.NewGuid():N}.step");
        var faces = OpenShellFixture.TwoFacesMeetingOnOneEdge();
        try
        {
            StepExporter.WriteSurfaceModel(faces, path);

            double area = OpenShellFixture.Compound(faces).Area();
            Assert.True(area > 0, "fixture has no area");

            var ok = ArtifactVerifier.VerifySurfaceModel(path, expectedFaces: 2, expectedArea: area);
            Assert.Equal(ArtifactStatus.Verified, ok.Status);
            Assert.Contains("open", ok.Detail, StringComparison.OrdinalIgnoreCase);

            // A wrong expectation must still fail: this is not a check that always passes.
            var bad = ArtifactVerifier.VerifySurfaceModel(path, expectedFaces: 2, expectedArea: area * 2);
            Assert.Equal(ArtifactStatus.Mismatch, bad.Status);
        }
        finally { if (File.Exists(path)) File.Delete(path); }
    }
}
