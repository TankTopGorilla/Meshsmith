using Meshsmith.Core.Export;
using Meshsmith.Core.Pipeline;
using Occt;
using Xunit;

namespace Meshsmith.Core.Tests;

public sealed class OpenShellPolicyTests
{
    // An open body must be ADMITTED, not replaced by facets - but only when the caller has not
    // demanded a closed solid. `RequireClosedSolid` is the rollback lever and defaults to false.
    [Fact]
    public void An_open_shell_is_admitted_by_default_and_refused_in_strict_mode()
    {
        var open = new ArtifactCheck(ArtifactStatus.Verified, 425, 0, 0, 0, true,
                                     "ok (open shell: area matched, volume not compared)");

        var relaxed = SolidVerdict.Decide(bodyValid: false, artifact: open,
                                          closed: false, freeEdges: 36, requireClosedSolid: false);
        Assert.True(relaxed.Valid);
        Assert.Contains("open", relaxed.Note, StringComparison.OrdinalIgnoreCase);

        var strict = SolidVerdict.Decide(bodyValid: false, artifact: open,
                                         closed: false, freeEdges: 36, requireClosedSolid: true);
        Assert.False(strict.Valid);
    }

    // A closed body must be unaffected by the policy in both modes.
    [Fact]
    public void A_closed_body_is_valid_in_both_modes()
    {
        var closed = new ArtifactCheck(ArtifactStatus.Verified, 74, 1, 10015.2, 0.001, true, "ok");

        foreach (bool strict in new[] { false, true })
        {
            var v = SolidVerdict.Decide(bodyValid: true, artifact: closed,
                                        closed: true, freeEdges: 0, requireClosedSolid: strict);
            Assert.True(v.Valid);
            Assert.Null(v.Note);
        }
    }
}
