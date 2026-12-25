using Meshsmith.Core;
using Xunit;

namespace Meshsmith.Core.Tests;

public sealed class CrossPlatformNativeLoaderTests
{
    [Fact]
    public void Platform_filenames_and_rid_match_current_operating_system()
    {
        string rid = NativeLoader.CurrentRuntimeId;
        Assert.False(string.IsNullOrWhiteSpace(rid));

        if (OperatingSystem.IsWindows())
        {
            Assert.Equal("assimp.dll", NativeLoader.AssimpLibraryFileName);
            Assert.Equal("meshsmith-quadremesh.exe", NativeLoader.QuadRemeshFileName);
            Assert.StartsWith("win-", rid, StringComparison.Ordinal);
        }
        else if (OperatingSystem.IsMacOS())
        {
            Assert.Equal("libassimp.dylib", NativeLoader.AssimpLibraryFileName);
            Assert.Equal("meshsmith-quadremesh", NativeLoader.QuadRemeshFileName);
            Assert.StartsWith("osx-", rid, StringComparison.Ordinal);
        }
        else
        {
            Assert.Equal("libassimp.so", NativeLoader.AssimpLibraryFileName);
            Assert.Equal("meshsmith-quadremesh", NativeLoader.QuadRemeshFileName);
            Assert.StartsWith("linux-", rid, StringComparison.Ordinal);
        }
    }

    [Fact]
    public void QuadRemesh_override_restores_execute_bit_on_posix()
    {
        if (OperatingSystem.IsWindows()) return;

        string dir = Path.Combine(Path.GetTempPath(), $"meshsmith-chmod-{Guid.NewGuid():N}");
        Directory.CreateDirectory(dir);
        string fakeBin = Path.Combine(dir, "meshsmith-quadremesh");
        string? prev = NativeLoader.QuadRemeshPath;
        try
        {
            File.WriteAllText(fakeBin, "#!/bin/sh\nexit 0\n");
            File.SetUnixFileMode(fakeBin, UnixFileMode.UserRead | UnixFileMode.UserWrite);

            NativeLoader.QuadRemeshPath = fakeBin;
            string resolved = NativeLoader.RequireQuadRemesh();
            Assert.Equal(fakeBin, resolved);

            var mode = File.GetUnixFileMode(fakeBin);
            Assert.True((mode & UnixFileMode.UserExecute) != 0, "Expected RequireQuadRemesh to restore +x on POSIX");
        }
        finally
        {
            NativeLoader.QuadRemeshPath = prev;
            try { Directory.Delete(dir, recursive: true); } catch { }
        }
    }
}
