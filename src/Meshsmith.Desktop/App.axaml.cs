using Avalonia;
using Avalonia.Controls.ApplicationLifetimes;
using Avalonia.Markup.Xaml;
using Avalonia.Threading;
using Meshsmith.Desktop.Services;
using Meshsmith.Desktop.ViewModels;
using Meshsmith.Desktop.Views;

namespace Meshsmith.Desktop;

public sealed partial class App : Application
{
    public override void Initialize()
    {
        AvaloniaXamlLoader.Load(this);
    }

    public override void OnFrameworkInitializationCompleted()
    {
        if (ApplicationLifetime is IClassicDesktopStyleApplicationLifetime desktop)
        {
            var window = new MainWindow();
            var settingsStore = new DesktopSettingsStore(log: DesktopLog.Write);
            var viewModel = new MainViewModel(
                dialogs: new AvaloniaDialogService(window),
                converter: new DesktopWorkerService(log: DesktopLog.Write),
                probe: new DesktopMeshProbe(),
                diagnostics: new DesktopDiagnosticService(),
                settingsStore: settingsStore,
                uiDispatch: action => Dispatcher.UIThread.Post(action));

            window.DataContext = viewModel;
            desktop.MainWindow = window;
            desktop.ShutdownRequested += (_, _) => viewModel.Cancel();

            if (desktop.Args is { Length: > 0 } && File.Exists(desktop.Args[0]))
            {
                string initialFile = desktop.Args[0];
                window.Opened += async (_, _) => await viewModel.LoadFileAsync(initialFile);
            }
        }

        base.OnFrameworkInitializationCompleted();
    }
}
