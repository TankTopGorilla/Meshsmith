using System.Globalization;
using Meshsmith.Core.Rag;
using OCC.Core.Geom;
using OCC.Core.gp;
using Xunit;

namespace Meshsmith.Core.Tests;

public class RagBodyTests
{
    private const double BandAreaExact = 2 * Math.PI * 20 * 10;      // 1256.6370614359
    private const double VolumeExact = Math.PI * 400 * 10;           // 12566.3706143592

    private static (Geom_Surface Cyl, Geom_Surface Flat, Geom_Surface Obliq) Surfaces() =>
        (new Geom_CylindricalSurface(
            new gp_Ax3(new gp_Pnt(0, 0, 0), new gp_Dir(0, 0, 1)), 20.0),
         new Geom_Plane(new gp_Pln(new gp_Pnt(0, 0, 0), new gp_Dir(0, 0, 1))),
         new Geom_Plane(new gp_Pln(new gp_Pnt(0, 0, 10), new gp_Dir(0.3, 0.2, 1))));

    /// <summary>
    /// A cylinder r=20 h=10 truncated by an oblique plane at z=10 (slope 0.3, 0.2, 1). This is the
    /// shape that defeats FaceBuilder's natural-bounds band: the band is bounded below by a circle
    /// and above by an ellipse, so it cannot be a (u0,u1,v0,v1) rectangle. It is the smallest
    /// honest case for the whole feature.
    ///
    /// <para>The area is asserted with an ABSOLUTE tolerance, never xunit's int overload, which means
    /// DECIMAL PLACES and would have to be a 0.05 band for "1". The planning probes measured 936.637
    /// here - the second half-band reusing the first half's parameters - so this number is the
    /// feature's whole regression net.</para>
    /// </summary>
    [Fact]
    public void An_oblique_truncated_cylinder_builds_a_valid_solid_with_zero_free_edges()
    {
        var (cyl, flat, obliq) = Surfaces();

        var body = RagBody.Build(cyl, flat, obliq);

        Assert.NotNull(body);
        var b = body!.Value;

        // Two half-bands, each pi*20*(mean height 10) = 628.3185 -> 1256.6371 for the band.
        Assert.True(Math.Abs(b.BandArea - BandAreaExact) <= 0.01,
            $"band area {F(b.BandArea)} should be 2*pi*20*10 = {F(BandAreaExact)} " +
            $"(a value near 936.637 means the two half-bands overlap)");

        // Volume: pi*r^2*h at the centroid height = pi*400*10.
        Assert.True(Math.Abs(Math.Abs(b.Volume) - VolumeExact) <= 0.1,
            $"volume {F(Math.Abs(b.Volume))} should be pi*400*10 = {F(VolumeExact)}");

        Assert.True(b.Valid, $"body invalid, {b.FreeEdges} free edges, {b.Shells} shells");
        Assert.Equal(0, b.FreeEdges);
        Assert.Equal(1, b.Shells);
    }

    [Fact]
    public void The_body_sews_at_a_tolerance_two_orders_tighter_than_the_pipeline_default()
    {
        var (cyl, flat, obliq) = Surfaces();

        // The pipeline's own default is max(2*tol, 1e-3); this asserts the body closes at 1e-7.
        var body = RagBody.Build(cyl, flat, obliq, sewTolerance: 1e-7);

        Assert.NotNull(body);
        var b = body!.Value;

        Assert.True(b.Valid, $"body invalid at 1e-7: {b.FreeEdges} free edges, {b.Shells} shells");
        Assert.Equal(0, b.FreeEdges);
        Assert.Equal(1, b.Shells);
    }

    private static string F(double v) => v.ToString("F6", CultureInfo.InvariantCulture);
}
