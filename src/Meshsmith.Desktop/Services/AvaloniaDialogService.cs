using Avalonia.Controls;
using Avalonia.Platform.Storage;

namespace Meshsmith.Desktop.Services;

/// <summary>Avalonia <see cref="IStorageProvider"/> implementation supporting STL, OBJ, PLY,
/// glTF/GLB, FBX, and 3MF meshes, STEP/IGES CAD export, offline HTML report save, and 2D section folder pick.</summary>
public sealed class AvaloniaDialogService : IDesktopDialogService
{
    public static readonly IReadOnlyList<string> SupportedMeshPatterns =
        new[] { "*.stl", "*.obj", "*.ply", "*.glb", "*.gltf", "*.fbx", "*.3mf" };

    private static readonly IReadOnlyList<FilePickerFileType> OpenMeshFileTypes =
        new[]
        {
            new FilePickerFileType("Supported 3D Meshes") { Patterns = SupportedMeshPatterns },
            new FilePickerFileType("STL Meshes") { Patterns = new[] { "*.stl" } },
            new FilePickerFileType("OBJ Meshes") { Patterns = new[] { "*.obj" } },
            new FilePickerFileType("PLY Scans") { Patterns = new[] { "*.ply" } },
            new FilePickerFileType("glTF / GLB Scenes") { Patterns = new[] { "*.glb", "*.gltf" } },
            new FilePickerFileType("FBX Meshes") { Patterns = new[] { "*.fbx" } },
            new FilePickerFileType("3MF Manufacturing Models") { Patterns = new[] { "*.3mf" } },
            FilePickerFileTypes.All
        };

    private static readonly IReadOnlyList<FilePickerFileType> StepFileTypes =
        new[]
        {
            new FilePickerFileType("STEP CAD Solid") { Patterns = new[] { "*.step", "*.stp" } },
            FilePickerFileTypes.All
        };

    private static readonly IReadOnlyList<FilePickerFileType> IgesFileTypes =
        new[]
        {
            new FilePickerFileType("IGES CAD Geometry") { Patterns = new[] { "*.iges", "*.igs" } },
            FilePickerFileTypes.All
        };

    private static readonly IReadOnlyList<FilePickerFileType> HtmlFileTypes =
        new[]
        {
            new FilePickerFileType("Offline Metrology Report (HTML)") { Patterns = new[] { "*.html", "*.htm" } },
            FilePickerFileTypes.All
        };

    private readonly TopLevel _topLevel;

    public AvaloniaDialogService(TopLevel topLevel)
    {
        _topLevel = topLevel ?? throw new ArgumentNullException(nameof(topLevel));
    }

    public async Task<string?> PickOpenMeshAsync()
    {
        var files = await _topLevel.StorageProvider.OpenFilePickerAsync(new FilePickerOpenOptions
        {
            Title = "Open 3D Mesh",
            AllowMultiple = false,
            FileTypeFilter = OpenMeshFileTypes
        });
        return files.Count > 0 ? files[0].TryGetLocalPath() : null;
    }

    public async Task<string?> PickSaveStepAsync(string suggestedName)
    {
        var file = await _topLevel.StorageProvider.SaveFilePickerAsync(new FilePickerSaveOptions
        {
            Title = "Save STEP File",
            SuggestedFileName = suggestedName,
            DefaultExtension = "step",
            FileTypeChoices = StepFileTypes,
            ShowOverwritePrompt = true
        });
        return file?.TryGetLocalPath();
    }

    public async Task<string?> PickSaveIgesAsync(string suggestedName)
    {
        var file = await _topLevel.StorageProvider.SaveFilePickerAsync(new FilePickerSaveOptions
        {
            Title = "Save IGES File",
            SuggestedFileName = suggestedName,
            DefaultExtension = "iges",
            FileTypeChoices = IgesFileTypes,
            ShowOverwritePrompt = true
        });
        return file?.TryGetLocalPath();
    }

    public async Task<string?> PickSaveHtmlReportAsync(string suggestedName)
    {
        var file = await _topLevel.StorageProvider.SaveFilePickerAsync(new FilePickerSaveOptions
        {
            Title = "Export Offline HTML Metrology Report",
            SuggestedFileName = suggestedName,
            DefaultExtension = "html",
            FileTypeChoices = HtmlFileTypes,
            ShowOverwritePrompt = true
        });
        return file?.TryGetLocalPath();
    }

    public async Task<string?> PickFolderAsync(string title)
    {
        var folders = await _topLevel.StorageProvider.OpenFolderPickerAsync(new FolderPickerOpenOptions
        {
            Title = title,
            AllowMultiple = false
        });
        return folders.Count > 0 ? folders[0].TryGetLocalPath() : null;
    }
}
