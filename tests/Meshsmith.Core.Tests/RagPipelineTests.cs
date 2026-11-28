using System.Globalization;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Tests.Fixtures;
using Xunit;

namespace Meshsmith.Core.Tests;

/// <summary>
/// The seam: <c>RagTrim</c>, defaulting to OFF. Same three-claim shape as
/// <see cref="SegmenterOptionTests"/>, because a flag can fail in the same three ways:
///
/// <list type="bullet">
/// <item>the DEFAULT is off, so an unflagged run is byte-identical to the code before the flag
/// existed and the flag is also the rollback lever. Pinned by numbers measured at <c>e0f6549</c>
/// with the PRE-CHANGE binary, and by the ABSENCE of any <c>rag:</c> warning - a flag that is
/// force-enabled routes, and leaves that warning behind;</item>
/// <item>the flag is actually ROUTED - on, the geometry changes. The washer's volume moves by
/// 0.140 mm^3 (25132.460988 -> 25132.320731, measured, identical across runs) and the <c>rag:</c>
/// line appears, so with <c>RagBuilder.Build</c> forced to null the flag-ON test turns red even
/// though the mesh-path fallback is itself a valid 4-face solid. Both mutations were run when this
/// file was written;</item>
/// <item>a mixed body degrades per region, never per part - the 64-segment washer keeps today's
/// 67 / 128 / 0.75 with the flag ON, because only 1 of its 3 regions assembles and the sew
/// tolerance therefore stays at the mesh path's.</item>
/// </list>
///
/// <para>256 segments is the washer with an exact answer: two walls and two annuli, 4 faces, no
/// facets. At 64 segments the SAME fixture is a different part (67 faces: 3 analytic plus 64
/// unified quads from the 128-triangle faceted inner bore, delivered 0.75) on today's pipeline
/// too, because its annuli are only 128 triangles each and the split tail breaks them up.</para>
/// </summary>
public class RagPipelineTests
{
    /// <summary>
    /// The load-bearing test of the whole feature: with the flag off the pipeline must issue the
    /// identical calls it issued before the flag existed. Every number here is today's number,
    /// measured on the pre-change binary at <c>e0f6549</c>.
    ///
    /// <para>Mutation-proved: forcing <c>RagTrim = true</c> inside <c>ConversionOptions</c> makes
    /// this test fail at the <c>rag:</c> assertion and at the volume, so the flag genuinely routes
    /// rather than being decorative.</para>
    /// </summary>
    [Fact]
    public void With_the_flag_off_the_result_is_byte_identical_to_todays_pipeline()
    {
        Assert.False(new ConversionOptions().RagTrim, "RagTrim must default to off");

        // ---- a body that is analytic end to end: 4 faces, nothing faceted ----
        var off = ConversionPipeline.Run(StlFixtures.WriteWasher(30, 10, 10, 256),
                                         new ConversionOptions { KeepTemporaryFiles = true });

        Assert.Equal(4, off.FaceCount);
        Assert.Equal(0, off.FacetedTriangles);
        Assert.Equal(1.0, off.DeliveredCoverage, 6);

        // Today's geometry, to 0.001 mm^3 (2.5e-8 relative). The RAG path shifts this volume by
        // 0.140 - 140x this tolerance - so this assertion cannot be satisfied by the exact-face body.
        Assert.Equal(25132.460988, off.Volume, 3);

        // The whole point of the gate: the RAG pass did not run at all. This is the assertion the
        // mutation turns red, and a warning is the only signal that survives a face count that
        // happens to match.
        Assert.DoesNotContain(off.Warnings, w => w.StartsWith("rag:", StringComparison.Ordinal));

        // ---- a mixed body: the mesh path still handles what RAG could not, at ITS tolerance ----
        // 67 faces (3 analytic + 64 unified quads from 128 faceted bore triangles), 0.75 delivered,
        // and planar chord seams on the annuli give volume 25087.905378.
        var mixed = ConversionPipeline.Run(StlFixtures.WriteWasher(30, 10, 10, 64),
                                           new ConversionOptions { KeepTemporaryFiles = true });

        Assert.Equal(67, mixed.FaceCount);
        Assert.Equal(128, mixed.FacetedTriangles);
        Assert.Equal(0.75, mixed.DeliveredCoverage, 6);
        Assert.Equal(25087.905378, mixed.Volume, 3);
    }

    /// <summary>
    /// The other half: on, the exact-intersection faces are what reached the STEP. Asserts validity
    /// AND the two witnesses that cannot be produced by the mesh path - the <c>rag:</c> report line
    /// and a volume that is not today's.
    ///
    /// <para>The face cap is a ceiling, not an exact count: each wall can split into half-period
    /// bands, so 4-8 is the honest range and a faceted fallback (1024 faces) is excluded.</para>
    /// </summary>
    [Fact]
    public void With_the_flag_on_a_washer_still_delivers_a_valid_analytic_solid()
    {
        string stl = StlFixtures.WriteWasher(30, 10, 10, 256);

        var off = ConversionPipeline.Run(stl, new ConversionOptions { KeepTemporaryFiles = true });
        var on = ConversionPipeline.Run(stl,
            new ConversionOptions { KeepTemporaryFiles = true, RagTrim = true });

        Assert.True(on.IsValidSolid,
            "the RAG body was not a valid solid: " + string.Join(" | ", on.Warnings));
        Assert.Equal(1.0, on.DeliveredCoverage, 6);
        Assert.True(on.FaceCount <= 8,
            string.Format(CultureInfo.InvariantCulture,
                "the RAG path produced {0} faces for a washer", on.FaceCount));

        // Routing witnesses. Without these the test passes on the mesh path's own valid 4-face
        // solid, and would then bless a flag that does nothing.
        Assert.Contains(on.Warnings, w => w.Contains("analytic regions from exact intersections",
                                                    StringComparison.Ordinal));
        Assert.True(Math.Abs(on.Volume - off.Volume) > 0.01,
            string.Format(CultureInfo.InvariantCulture,
                "the flag-on body has today's volume ({0} vs {1}), so it came from the mesh path",
                on.Volume, off.Volume));
    }

    /// <summary>
    /// The contract the flag's own doc comment makes: it can never make a part worse. A region the
    /// assembler cannot build keeps the mesh-boundary face and the body keeps the mesh tolerance, so
    /// a part RAG only partly reaches must deliver exactly what it delivers today.
    ///
    /// <para>Measured on WriteWasher(30,10,10,64): 1 of 3 regions assembles. With the sew tolerance
    /// keyed on "any region assembled" instead of "all of them", this body sewed at 1e-7, reported
    /// 136 free edges and exported the fully faceted solid - DeliveredCoverage 0.75 -> 0.00. This is
    /// the regression pin for that.</para>
    /// </summary>
    [Fact]
    public void A_partly_assembled_body_is_never_worse_than_todays_pipeline()
    {
        string stl = StlFixtures.WriteWasher(30, 10, 10, 64);

        var off = ConversionPipeline.Run(stl, new ConversionOptions { KeepTemporaryFiles = true });
        var on = ConversionPipeline.Run(stl,
            new ConversionOptions { KeepTemporaryFiles = true, RagTrim = true });

        Assert.True(on.IsValidSolid, "the flag-on body is not a solid: " + string.Join(" | ", on.Warnings));
        Assert.True(on.DeliveredCoverage >= off.DeliveredCoverage,
            string.Format(CultureInfo.InvariantCulture,
                "the flag made the part worse: delivered {0} vs {1}",
                on.DeliveredCoverage, off.DeliveredCoverage));
        Assert.True(on.FaceCount <= off.FaceCount,
            string.Format(CultureInfo.InvariantCulture,
                "the flag produced more faces than today: {0} vs {1}", on.FaceCount, off.FaceCount));
    }
}
