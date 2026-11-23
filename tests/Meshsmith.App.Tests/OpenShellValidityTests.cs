using Meshsmith.App.ViewModels;
using Xunit;

namespace Meshsmith.App.Tests;

public sealed class OpenShellValidityTests
{
    // An admitted open shell is a successful conversion, so the UI must say what it is rather than
    // "NOT VALID" - which reads as a failure. Bound in Views/InspectorPanel.xaml:48.
    [Fact]
    public async Task An_accepted_open_shell_is_reported_as_an_open_shell()
    {
        var conversion = new FakeConversion { Result = Results.OpenShell(TempFiles.Stl()) };
        var viewModel = new MainViewModel(new FakeFileDialogs(), conversion, new FakeMeshProbe());

        await viewModel.LoadFileAsync(TempFiles.Stl());
        await viewModel.ConvertAsync();

        Assert.True(viewModel.IsValid);
        Assert.Contains("OPEN", viewModel.ValidityText, StringComparison.OrdinalIgnoreCase);
        Assert.DoesNotContain("NOT VALID", viewModel.ValidityText, StringComparison.OrdinalIgnoreCase);
    }
}
