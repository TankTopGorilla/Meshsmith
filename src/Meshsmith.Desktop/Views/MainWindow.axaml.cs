using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Interactivity;
using Avalonia.Platform.Storage;
using Meshsmith.Desktop.Controls;
using Meshsmith.Desktop.Services;
using Meshsmith.Desktop.ViewModels;

namespace Meshsmith.Desktop.Views;

public sealed partial class MainWindow : Window
{
    public MainWindow()
    {
        InitializeComponent();

        AddHandler(DragDrop.DragOverEvent, OnDragOver);
        AddHandler(DragDrop.DropEvent, OnDrop);
        ViewportControl.SurfaceNormalPicked += OnSurfaceNormalPicked;
        Closing += OnWindowClosing;
    }

    private void OnWindowClosing(object? sender, WindowClosingEventArgs e)
    {
        if (DataContext is MainViewModel vm)
            vm.Cancel();
    }

    private void OnViewIsoClick(object? sender, RoutedEventArgs e) => ViewportControl.SetViewIso();
    private void OnViewFrontClick(object? sender, RoutedEventArgs e) => ViewportControl.SetViewFront();
    private void OnViewTopClick(object? sender, RoutedEventArgs e) => ViewportControl.SetViewTop();
    private void OnViewRightClick(object? sender, RoutedEventArgs e) => ViewportControl.SetViewRight();
    private void OnViewResetClick(object? sender, RoutedEventArgs e) => ViewportControl.ResetView();

    private void OnSurfaceNormalPicked(object? sender, SurfacePickEventArgs e)
    {
        if (DataContext is MainViewModel vm)
            vm.SetCustomDatumNormal(e.Normal, e.Kind.ToString());
    }

    private static void OnDragOver(object? sender, DragEventArgs e)
    {
        e.DragEffects = e.DataTransfer.Contains(DataFormat.File)
            ? DragDropEffects.Copy
            : DragDropEffects.None;
    }

    private async void OnDrop(object? sender, DragEventArgs e)
    {
        if (DataContext is not MainViewModel vm) return;
        var files = e.DataTransfer.TryGetFiles();
        if (files is null) return;

        foreach (var item in files)
        {
            string? path = item.TryGetLocalPath();
            if (!string.IsNullOrWhiteSpace(path) && File.Exists(path))
            {
                try
                {
                    await vm.LoadFileAsync(path);
                }
                catch (Exception ex)
                {
                    DesktopLog.Write($"drop load failed: {ex.GetType().Name}: {ex.Message}");
                }
                break;
            }
        }
    }
}
