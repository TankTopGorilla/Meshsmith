using OCC.Core.Message;

namespace Meshsmith.Core;

/// <summary>
/// One-time native runtime initialization for OCCT (NetOcc), Assimp (FBX), and the offline quad remesher.
/// </summary>
public static class NativeLoader
{
    private static int _initialised;

    /// <summary>
    /// Performs idempotent one-time OCCT initialization: silences OCCT's default stdout messenger
    /// so STEP/IGES transfer banners never corrupt CLI or worker stdout.
    /// </summary>
    public static void Configure()
    {
        if (Interlocked.Exchange(ref _initialised, 1) != 0) return;

        // NetOcc loads its native win-x64 runtime automatically via standard .NET native resolution.
        // Silence OCCT's default console printer so STEP/IGES export stats do not pollute stdout.
        Message.DefaultMessenger().ChangePrinters().Clear();
    }

    /// <summary>Where the FBX native payload is expected. Null means "beside the app or under the
    /// package's runtimes/win-x64/native"; a test sets it to a bogus path to prove the failure stays
    /// a named <c>MeshFormatException</c> instead of a DllNotFoundException out of the marshaller.</summary>
    public static string? AssimpPath { get; set; }

    public static string ResolveAssimpPath()
    {
        if (!string.IsNullOrEmpty(AssimpPath)) return AssimpPath!;

        string beside = Path.Combine(AppContext.BaseDirectory, "assimp.dll");
        if (File.Exists(beside)) return beside;

        return Path.Combine(AppContext.BaseDirectory, "runtimes", "win-x64", "native", "assimp.dll");
    }

    /// <summary>Call before touching an Assimp type: assimp.dll is the one native dependency of the
    /// FBX reader, and a missing one is a named failure the UI can show, not a crash.</summary>
    public static void RequireAssimp()
    {
        string path = ResolveAssimpPath();
        if (!File.Exists(path))
            throw new Import.MeshFormatException(
                $"FBX support is not installed (assimp.dll missing at '{path}')", "assimp.dll missing");
    }

    /// <summary>Override path for the offline quad remesher binary (null uses <c>quadremesh/meshsmith-quadremesh.exe</c>).</summary>
    public static string? QuadRemeshPath { get; set; }

    public static string ResolveQuadRemeshPath()
    {
        if (!string.IsNullOrEmpty(QuadRemeshPath)) return QuadRemeshPath!;

        string sub = Path.Combine(AppContext.BaseDirectory, "quadremesh", "meshsmith-quadremesh.exe");
        if (File.Exists(sub)) return sub;

        string beside = Path.Combine(AppContext.BaseDirectory, "meshsmith-quadremesh.exe");
        if (File.Exists(beside)) return beside;

        return sub;
    }

    public static string RequireQuadRemesh()
    {
        string path = ResolveQuadRemeshPath();
        if (!File.Exists(path))
            throw new FileNotFoundException(
                $"Offline quad remesher binary not found at '{path}'. Rebuild or restore native/quadremesh/win-x64/meshsmith-quadremesh.exe.",
                path);
        return path;
    }
}
