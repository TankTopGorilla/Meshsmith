namespace Meshsmith.Desktop.Services;

/// <summary>Cross-platform file and folder picker abstraction backed by Avalonia <c>IStorageProvider</c>.</summary>
public interface IDesktopDialogService
{
    Task<string?> PickOpenMeshAsync();
    Task<string?> PickSaveStepAsync(string suggestedName);
    Task<string?> PickSaveIgesAsync(string suggestedName);
    Task<string?> PickSaveHtmlReportAsync(string suggestedName);
    Task<string?> PickFolderAsync(string title);
}
