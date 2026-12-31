using System.Runtime.InteropServices;
using OCC.Core.Message;

namespace Meshsmith.Core;

/// <summary>
/// One-time native runtime initialization for OCCT (NetOcc), Assimp (FBX), and the offline quad remesher.
/// </summary>
public static class NativeLoader
{
    /// <summary>Process-wide re-entrant lock serializing non-thread-safe Open CASCADE static state
    /// and kernel operations (STEP schema static variables, readers/writers, B-Rep sections).</summary>
    internal static readonly object OcctGate = new();

    private static int _initialised;
    private static int _assimpResolverInstalled;

    /// <summary>
    /// Performs idempotent one-time OCCT initialization: silences OCCT's default stdout messenger
    /// so STEP/IGES transfer banners never corrupt CLI or worker stdout.
    /// </summary>
    public static void Configure()
    {
        EnsureAssimpLinuxResolver();
        if (Interlocked.Exchange(ref _initialised, 1) != 0) return;

        // NetOcc loads its platform native runtime (win-x64 / linux-x64 / osx-arm64) via standard .NET native resolution.
        // Silence OCCT's default console printer so STEP/IGES export stats do not pollute stdout.
        Message.DefaultMessenger().ChangePrinters().Clear();
    }

    /// <summary>
    /// AssimpNet 4.1.0 P/Invokes unversioned <c>libdl.so</c> on Linux, which does not exist on modern
    /// glibc (&gt;= 2.34, e.g. Ubuntu 24.04+) without <c>libc6-dev</c>. Redirect it to <c>libdl.so.2</c>
    /// or <c>libc.so.6</c> so FBX import works cleanly out of the box on all Linux distributions.
    /// </summary>
    private static void EnsureAssimpLinuxResolver()
    {
        if (!OperatingSystem.IsLinux()) return;
        if (Interlocked.Exchange(ref _assimpResolverInstalled, 1) != 0) return;

        try
        {
            NativeLibrary.SetDllImportResolver(typeof(Assimp.AssimpContext).Assembly, (libraryName, assembly, searchPath) =>
            {
                if (string.Equals(libraryName, "libdl.so", StringComparison.Ordinal) ||
                    string.Equals(libraryName, "libdl", StringComparison.Ordinal))
                {
                    if (NativeLibrary.TryLoad("libdl.so.2", assembly, searchPath, out nint handle))
                        return handle;
                    if (NativeLibrary.TryLoad("libc.so.6", assembly, searchPath, out handle))
                        return handle;
                }
                return IntPtr.Zero;
            });
        }
        catch (InvalidOperationException)
        {
            // A resolver was already registered for AssimpNet.
        }
    }

    /// <summary>Platform-specific Assimp native shared library filename.</summary>
    public static string AssimpLibraryFileName =>
        OperatingSystem.IsWindows() ? "assimp.dll"
        : OperatingSystem.IsMacOS() ? "libassimp.dylib"
        : "libassimp.so";

    /// <summary>Platform-specific offline quad remesher executable filename.</summary>
    public static string QuadRemeshFileName =>
        OperatingSystem.IsWindows() ? "meshsmith-quadremesh.exe" : "meshsmith-quadremesh";

    /// <summary>Canonical runtime identifier for the current OS and process architecture.</summary>
    public static string CurrentRuntimeId
    {
        get
        {
            string os = OperatingSystem.IsWindows() ? "win"
                : OperatingSystem.IsMacOS() ? "osx"
                : "linux";
            string arch = RuntimeInformation.ProcessArchitecture switch
            {
                Architecture.Arm64 => "arm64",
                Architecture.X86 => "x86",
                _ => "x64"
            };
            return $"{os}-{arch}";
        }
    }

    /// <summary>Where the FBX native payload is expected. Null means "beside the app or under the
    /// package's runtimes/&lt;rid&gt;/native"; a test sets it to a bogus path to prove the failure stays
    /// a named <c>MeshFormatException</c> instead of a DllNotFoundException out of the marshaller.</summary>
    public static string? AssimpPath { get; set; }

    public static string ResolveAssimpPath()
    {
        if (!string.IsNullOrEmpty(AssimpPath)) return AssimpPath!;

        string fileName = AssimpLibraryFileName;
        string rid = CurrentRuntimeId;

        string beside = Path.Combine(AppContext.BaseDirectory, fileName);
        if (File.Exists(beside)) return beside;

        string ridNative = Path.Combine(AppContext.BaseDirectory, "runtimes", rid, "native", fileName);
        if (File.Exists(ridNative)) return ridNative;

        // Probe ABI-matched Assimp 4.x system library locations on macOS/Linux if installed.
        if (OperatingSystem.IsMacOS())
        {
            foreach (string candidate in new[]
            {
                "/opt/homebrew/lib/libassimp.4.dylib",
                "/usr/local/lib/libassimp.4.dylib"
            })
            {
                if (File.Exists(candidate)) return candidate;
            }
        }
        else if (OperatingSystem.IsLinux())
        {
            foreach (string candidate in new[]
            {
                "/usr/lib/x86_64-linux-gnu/libassimp.so.4",
                "/usr/lib64/libassimp.so.4",
                "/usr/local/lib/libassimp.so.4"
            })
            {
                if (File.Exists(candidate)) return candidate;
            }
        }

        return ridNative;
    }

    /// <summary>Call before touching an Assimp type: the native Assimp library is the one native
    /// dependency of the FBX reader, and a missing one is a named failure the UI/CLI can show, not a crash.</summary>
    public static string RequireAssimp()
    {
        EnsureAssimpLinuxResolver();
        string path = ResolveAssimpPath();
        if (!File.Exists(path))
            throw new Import.MeshFormatException(
                $"FBX support is not installed ({AssimpLibraryFileName} missing at '{path}')",
                $"{AssimpLibraryFileName} missing");
        return path;
    }

    /// <summary>Override path for the offline quad remesher binary (null uses <c>quadremesh/meshsmith-quadremesh[.exe]</c>).</summary>
    public static string? QuadRemeshPath { get; set; }

    public static string ResolveQuadRemeshPath()
    {
        if (!string.IsNullOrEmpty(QuadRemeshPath)) return QuadRemeshPath!;

        string exeName = QuadRemeshFileName;

        string sub = Path.Combine(AppContext.BaseDirectory, "quadremesh", exeName);
        if (File.Exists(sub)) return sub;

        string beside = Path.Combine(AppContext.BaseDirectory, exeName);
        if (File.Exists(beside)) return beside;

        return sub;
    }

    public static string RequireQuadRemesh()
    {
        string path = ResolveQuadRemeshPath();
        if (!File.Exists(path))
            throw new FileNotFoundException(
                $"Offline quad remesher binary not found at '{path}'. Rebuild or restore native/quadremesh/{CurrentRuntimeId}/{QuadRemeshFileName}.",
                path);

        if (!OperatingSystem.IsWindows())
            EnsureExecutableOnPosix(path);

        return path;
    }

    private static void EnsureExecutableOnPosix(string path)
    {
        if (OperatingSystem.IsWindows()) return;
        try
        {
            var mode = File.GetUnixFileMode(path);
            const UnixFileMode anyExec = UnixFileMode.UserExecute | UnixFileMode.GroupExecute | UnixFileMode.OtherExecute;
            if ((mode & anyExec) == 0)
            {
                File.SetUnixFileMode(path, mode | anyExec);
            }
        }
        catch (UnauthorizedAccessException ex)
        {
            throw new UnauthorizedAccessException(
                $"Offline quad remesher binary at '{path}' is not executable. Run: chmod +x \"{path}\"", ex);
        }
    }
}
