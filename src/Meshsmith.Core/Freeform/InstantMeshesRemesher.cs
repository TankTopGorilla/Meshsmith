using System.Diagnostics;
using System.Globalization;
using System.Text;
using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Offline deterministic quad remesher backed by our headless static build of Instant Meshes
/// (BSD-3-Clause, <c>quadremesh/meshsmith-quadremesh.exe</c>). Runs in an isolated temp directory,
/// honors cooperative cancellation by killing the child process tree, and passes output through
/// <see cref="QuadTopologySanitizer"/> so callers always receive a manifold pure-quad mesh.
/// </summary>
public sealed class InstantMeshesRemesher : IQuadRemesher
{
    private static int _activeChildProcessId;

    /// <summary>PID of the currently running <c>meshsmith-quadremesh.exe</c> child, or 0 when idle.
    /// Allows the conversion worker heartbeat to include Instant Meshes CPU usage.</summary>
    public static int ActiveChildProcessId => Volatile.Read(ref _activeChildProcessId);
    public QuadMesh Remesh(MeshData input, QuadRemeshOptions options, CancellationToken cancellationToken = default)
    {
        if (input.TriangleCount == 0 || input.Vertices.Length == 0)
            throw new ArgumentException("Input mesh is empty.", nameof(input));

        cancellationToken.ThrowIfCancellationRequested();
        string exePath = NativeLoader.RequireQuadRemesh();

        // Instant Meshes in pure-quad mode (without -D) internally performs one Catmull-Clark split,
        // yielding ~3.1x as many output quads as the -f face target. Scale -f so TargetQuadCount
        // matches the actual sanitized quad count intuitively.
        int imFaces = Math.Max(16, (int)Math.Round(options.TargetQuadCount / 3.1));

        string workDir = Path.Combine(Path.GetTempPath(), $"meshsmith-qr-{Guid.NewGuid():N}");
        Directory.CreateDirectory(workDir);
        try
        {
            string inObj = Path.Combine(workDir, "input.obj");
            string outObj = Path.Combine(workDir, "output.obj");
            WriteTriangleObj(input, inObj);

            cancellationToken.ThrowIfCancellationRequested();

            // Check if input has open edges to decide whether -b (boundary alignment) applies
            bool hasOpenBoundary = options.AlignToBoundaries && HasOpenEdges(input);

            var args = new List<string>
            {
                "-o", outObj,
                "-f", imFaces.ToString(CultureInfo.InvariantCulture),
                "-S", Math.Clamp(options.SmoothIterations, 0, 16).ToString(CultureInfo.InvariantCulture)
            };
            if (options.Deterministic) args.Add("-d");
            if (options.CreaseAngleDeg > 0 && options.CreaseAngleDeg < 180)
            {
                args.Add("-c");
                args.Add(options.CreaseAngleDeg.ToString("0.##", CultureInfo.InvariantCulture));
            }
            if (hasOpenBoundary) args.Add("-b");
            if (options.Intrinsic) args.Add("-i");
            args.Add(inObj);

            try
            {
                RunRemesherProcess(exePath, args, options.TimeoutSeconds, cancellationToken);
            }
            catch (InvalidOperationException) when (hasOpenBoundary)
            {
                // Fallback without -b if boundary alignment fails on a jagged scan perimeter
                args.Remove("-b");
                if (File.Exists(outObj)) File.Delete(outObj);
                RunRemesherProcess(exePath, args, options.TimeoutSeconds, cancellationToken);
            }

            if (!File.Exists(outObj))
                throw new InvalidOperationException("Quad remesher exited without producing an output mesh.");

            var rawQuad = QuadMesh.LoadObj(outObj);
            var sanitized = QuadTopologySanitizer.Sanitize(rawQuad, keepLargestComponentOnly: true);
            if (sanitized.Quads.Length == 0)
                throw new InvalidOperationException("Quad remesher produced no valid manifold quads.");

            // Align global quad winding with the cleaned input mesh normals
            var refIndex = new SpatialSurfaceIndex(input, maxDimCells: 64);
            sanitized.OrientToMatch(refIndex);

            return sanitized;
        }
        finally
        {
            try { Directory.Delete(workDir, recursive: true); } catch { }
        }
    }

    private static void RunRemesherProcess(
        string exePath, IReadOnlyList<string> args, int timeoutSeconds, CancellationToken cancellationToken)
    {
        var psi = new ProcessStartInfo
        {
            FileName = exePath,
            UseShellExecute = false,
            CreateNoWindow = true,
            RedirectStandardOutput = true,
            RedirectStandardError = true
        };
        foreach (string a in args) psi.ArgumentList.Add(a);

        using var proc = new Process { StartInfo = psi };
        var stderr = new StringBuilder();
        var stdout = new StringBuilder();
        proc.OutputDataReceived += (_, e) => { if (e.Data is not null) stdout.AppendLine(e.Data); };
        proc.ErrorDataReceived += (_, e) => { if (e.Data is not null) stderr.AppendLine(e.Data); };

        if (!proc.Start())
            throw new InvalidOperationException($"Failed to start quad remesher at '{exePath}'.");

        Volatile.Write(ref _activeChildProcessId, proc.Id);
        try
        {
            proc.BeginOutputReadLine();
            proc.BeginErrorReadLine();

            using var reg = cancellationToken.Register(() => TryKill(proc));
            int timeoutMs = Math.Max(5_000, timeoutSeconds * 1000);
            bool exited = proc.WaitForExit(timeoutMs);

            if (cancellationToken.IsCancellationRequested)
            {
                TryKill(proc);
                cancellationToken.ThrowIfCancellationRequested();
            }

            if (!exited)
            {
                TryKill(proc);
                throw new TimeoutException($"Quad remesher timed out after {timeoutSeconds}s.");
            }

            // Flush async output streams
            proc.WaitForExit();

            if (proc.ExitCode != 0)
            {
                string details = stderr.Length > 0 ? stderr.ToString().Trim() : stdout.ToString().Trim();
                throw new InvalidOperationException(
                    $"Quad remesher failed with exit code {proc.ExitCode}: {details}");
            }
        }
        finally
        {
            Volatile.Write(ref _activeChildProcessId, 0);
        }
    }

    private static void TryKill(Process proc)
    {
        try
        {
            if (!proc.HasExited) proc.Kill(entireProcessTree: true);
        }
        catch { }
    }

    private static void WriteTriangleObj(MeshData mesh, string path)
    {
        using var fs = new FileStream(path, FileMode.Create, FileAccess.Write, FileShare.None, 1 << 16);
        using var sw = new StreamWriter(fs, Encoding.ASCII, 1 << 16);
        var culture = CultureInfo.InvariantCulture;
        for (int i = 0; i < mesh.Vertices.Length; i++)
        {
            var v = mesh.Vertices[i];
            sw.Write("v ");
            sw.Write(v.X.ToString("G12", culture));
            sw.Write(' ');
            sw.Write(v.Y.ToString("G12", culture));
            sw.Write(' ');
            sw.WriteLine(v.Z.ToString("G12", culture));
        }
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            sw.Write("f ");
            sw.Write((mesh.Indices[t * 3] + 1).ToString(culture));
            sw.Write(' ');
            sw.Write((mesh.Indices[t * 3 + 1] + 1).ToString(culture));
            sw.Write(' ');
            sw.WriteLine((mesh.Indices[t * 3 + 2] + 1).ToString(culture));
        }
    }

    private static bool HasOpenEdges(MeshData mesh)
    {
        var counts = new Dictionary<(int, int), int>(Math.Min(mesh.TriangleCount * 2, 2_000_000));
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            int a = mesh.Indices[t * 3], b = mesh.Indices[t * 3 + 1], c = mesh.Indices[t * 3 + 2];
            Inc(a, b); Inc(b, c); Inc(c, a);
        }
        foreach (int c in counts.Values)
            if (c == 1) return true;
        return false;

        void Inc(int u, int v)
        {
            var k = u < v ? (u, v) : (v, u);
            counts[k] = counts.TryGetValue(k, out int n) ? n + 1 : 1;
        }
    }
}
