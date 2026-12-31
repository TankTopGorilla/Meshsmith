using System.Runtime.CompilerServices;
using System.Text;
using Meshsmith.Core;

namespace Meshsmith.Mcp;

internal static class Program
{
    private static int Main(string[] args)
    {
        // Configure native runtime BEFORE any OCCT type is JITted so Open CASCADE's default
        // stdout messenger is silenced before any transfer can emit stray text.
        NativeLoader.Configure();
        return RunServer(args);
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static int RunServer(string[] args)
    {
        if (args.Length > 0 && (args[0] == "--help" || args[0] == "-h"))
        {
            Console.Error.WriteLine("Meshsmith local stdio MCP server (offline JSON-RPC 2.0 over stdin/stdout).");
            Console.Error.WriteLine("Tools: meshsmith_profile_mesh, meshsmith_convert_mesh, meshsmith_extract_features, meshsmith_export_sections, meshsmith_probe_step");
            return 0;
        }

        var utf8NoBom = new UTF8Encoding(encoderShouldEmitUTF8Identifier: false);
        using var stdinStream = Console.OpenStandardInput();
        using var stdoutStream = Console.OpenStandardOutput();
        using var reader = new StreamReader(stdinStream, utf8NoBom, detectEncodingFromByteOrderMarks: true, bufferSize: 16_384, leaveOpen: true);
        using var writer = new StreamWriter(stdoutStream, utf8NoBom, bufferSize: 16_384, leaveOpen: true)
        {
            AutoFlush = true,
            NewLine = "\n"
        };

        // Redirect Console.Out to Console.Error after capturing the dedicated JSON-RPC output
        // stream so accidental Console.WriteLine calls from dependencies can never corrupt stdout.
        Console.SetOut(Console.Error);

        using var cts = new CancellationTokenSource();
        Console.CancelKeyPress += (_, e) =>
        {
            e.Cancel = true;
            cts.Cancel();
        };

        var server = new McpServer(reader, writer, Console.Error);
        return server.Run(cts.Token);
    }
}
