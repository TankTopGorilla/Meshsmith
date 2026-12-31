using System.Globalization;
using System.IO.Compression;
using System.Xml;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Import;

/// <summary>
/// Pure managed .NET reader for 3D Manufacturing Format (<c>.3mf</c>) Open Packaging Convention
/// (OPC) archives (Core Spec 1.2.3 + Production Extension <c>p:path</c> external component models).
///
/// <para>Units: unlike STL/OBJ/PLY, 3MF explicitly declares its coordinate unit on
/// <c>&lt;model unit="..."&gt;</c> (defaulting to <c>millimeter</c> when omitted). In
/// <see cref="InputUnitMode.Auto"/> mode this reader honours the declared unit; explicit caller
/// overrides via <see cref="MeshReadOptions"/> take precedence and are reported transparently in
/// <see cref="MeshReadResult.UnitNote"/>.</para>
/// </summary>
public sealed class ThreeMfMeshReader : IMeshReader
{
    private const long MaxModelXmlBytes = 256L * 1024 * 1024;
    private const long MaxArchiveXmlBytes = 256L * 1024 * 1024;
    private const long MaxRelsXmlBytes = 4L * 1024 * 1024;
    private const int MaxExternalModelParts = 256;
    private const int MaxComponentDepth = 128;
    private const int MaxComponentVisits = 1_000_000;
    private const int MaxMissingObjectWarnings = 32;
    private const int MaxExpandedTriangles = 25_000_000;
    private const string ModelRelTypeSuffix = "/2013/01/3dmodel";

    public string Format => "3MF";

    public bool CanRead(string path, ReadOnlySpan<byte> head)
    {
        if (Path.GetExtension(path).Equals(".3mf", StringComparison.OrdinalIgnoreCase))
            return true;

        // Empty head means extension-only probe (named pipes / first pass); never touch disk.
        if (head.Length < 4)
            return false;

        // ZIP local file header signature ("PK\x03\x04"): sniff safely without claiming
        // unrelated ZIP/DOCX/XLSX archives by confirming a 3MF model part exists inside.
        if (head[0] != (byte)'P' || head[1] != (byte)'K' || head[2] != 0x03 || head[3] != 0x04)
            return false;

        return SniffArchiveIsThreeMf(path);
    }

    public MeshReadResult Read(
        string path,
        MeshReadOptions options,
        IProgress<double>? byteProgress,
        CancellationToken token)
    {
        ArgumentNullException.ThrowIfNull(path);
        token.ThrowIfCancellationRequested();
        byteProgress?.Report(0.0);

        string fileName = Path.GetFileName(path);
        var opts = options ?? new MeshReadOptions();

        ZipArchive archive;
        FileStream fs;
        try
        {
            fs = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read);
            try
            {
                archive = new ZipArchive(fs, ZipArchiveMode.Read, leaveOpen: false);
            }
            catch
            {
                fs.Dispose();
                throw;
            }
        }
        catch (InvalidDataException ex)
        {
            throw new MeshFormatException($"'{fileName}' is not a valid 3MF archive: {ex.Message}", "malformed 3mf");
        }

        using (archive)
        {
            token.ThrowIfCancellationRequested();

            // Build case-insensitive normalized path lookup table for all entries in the OPC package.
            var entryMap = new Dictionary<string, ZipArchiveEntry>(StringComparer.OrdinalIgnoreCase);
            var canonicalPaths = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);
            foreach (var entry in archive.Entries)
            {
                if (string.IsNullOrWhiteSpace(entry.FullName))
                    continue;

                if (entry.Length == 0 && entry.FullName.EndsWith('/'))
                {
                    ValidateAndNormalizeOpcPath(entry.FullName, fileName, "archive entry", allowEmpty: true);
                    continue;
                }

                string norm = ValidateAndNormalizeOpcPath(entry.FullName, fileName, "archive entry", allowEmpty: false);
                if (norm.Length > 0 && !entryMap.ContainsKey(norm))
                {
                    entryMap[norm] = entry;
                    canonicalPaths[norm] = norm;
                }
            }

            var budget = new ArchiveBudget(MaxArchiveXmlBytes, MaxExternalModelParts, fileName);

            string? rootModelPath = DiscoverRootModelPath(entryMap, canonicalPaths, budget, fileName, token);
            if (rootModelPath is null || !entryMap.TryGetValue(rootModelPath, out _))
                throw new MeshFormatException(
                    $"'{fileName}' does not contain a 3MF 3D model part (expected _rels/.rels target or 3D/3dmodel.model).",
                    "missing 3dmodel");

            var warnings = new List<string>();
            var modelCache = new Dictionary<string, ParsedModel>(StringComparer.OrdinalIgnoreCase);

            ParsedModel rootModel = LoadModel(rootModelPath, entryMap, canonicalPaths, modelCache, budget, fileName, warnings, token);
            byteProgress?.Report(0.25);

            var (scale, unitNote, isExplicitOverride) = ResolveUnits(rootModel, opts);

            if (rootModel.BuildItems.Count == 0)
                throw new MeshFormatException(
                    $"'{fileName}' contains no <build><item> entries to read.",
                    "no triangle geometry");

            var points = new List<Vec3>(4096);
            var distinctMeshes = new HashSet<(string ModelPath, string ObjectId)>(ModelObjectKeyComparer.Instance);
            var visitStack = new HashSet<(string ModelPath, string ObjectId)>(ModelObjectKeyComparer.Instance);
            var stats = new ExpansionStats();

            int itemCount = rootModel.BuildItems.Count;
            for (int i = 0; i < itemCount; i++)
            {
                token.ThrowIfCancellationRequested();
                var item = rootModel.BuildItems[i];
                string targetModelPath = item.ExternalPath is not null
                    ? ResolveRelativePackagePath(rootModel.NormalizedPath, item.ExternalPath, fileName)
                    : rootModel.NormalizedPath;

                // Convert build item translation from root model units into millimetres so parent
                // translations are never rescaled by an external leaf model's unit scale.
                var rootTransformMm = item.Transform.WithScaledTranslation(scale);

                ExpandObject(
                    targetModelPath,
                    item.ObjectId,
                    rootTransformMm,
                    scale,
                    isExplicitOverride,
                    rootModel.DeclaredScaleToMm,
                    entryMap,
                    canonicalPaths,
                    modelCache,
                    budget,
                    fileName,
                    points,
                    distinctMeshes,
                    visitStack,
                    warnings,
                    stats,
                    token);

                byteProgress?.Report(0.25 + 0.70 * (i + 1) / itemCount);
            }

            if (stats.SuppressedMissingObjectWarnings > 0)
                warnings.Add(
                    $"3MF suppressed {stats.SuppressedMissingObjectWarnings.ToString(CultureInfo.InvariantCulture)} additional missing-object warning(s)");

            if (stats.InvalidVerticesEncountered > 0)
                warnings.Add(
                    $"3MF preserved index slots for {stats.InvalidVerticesEncountered.ToString(CultureInfo.InvariantCulture)} vertex record(s) with non-finite or malformed coordinates");

            if (stats.SkippedMalformedTriangles > 0)
                warnings.Add(
                    $"3MF skipped {stats.SkippedMalformedTriangles.ToString(CultureInfo.InvariantCulture)} triangle(s) with out-of-range or malformed vertex indices");

            if (stats.SkippedNonFiniteTriangles > 0)
                warnings.Add(
                    $"3MF skipped {stats.SkippedNonFiniteTriangles.ToString(CultureInfo.InvariantCulture)} triangle(s) with non-finite coordinates");

            int instancesExpanded = Math.Max(0, stats.TotalMeshExpansions - distinctMeshes.Count);
            if (instancesExpanded > 0)
                warnings.Add(
                    $"the 3MF build uses {distinctMeshes.Count.ToString(CultureInfo.InvariantCulture)} mesh object(s) across {stats.TotalMeshExpansions.ToString(CultureInfo.InvariantCulture)} instance(s); " +
                    $"every instance was expanded ({instancesExpanded.ToString(CultureInfo.InvariantCulture)} extra)");

            if (points.Count == 0)
                throw new MeshFormatException(
                    $"'{fileName}' holds no valid finite triangle geometry" +
                    (stats.SkippedNonFiniteTriangles > 0
                        ? $" ({stats.SkippedNonFiniteTriangles.ToString(CultureInfo.InvariantCulture)} non-finite triangle(s) skipped)"
                        : "") +
                    (stats.SkippedMalformedTriangles > 0
                        ? $" ({stats.SkippedMalformedTriangles.ToString(CultureInfo.InvariantCulture)} malformed triangle(s) skipped)"
                        : "") +
                    ".",
                    "no triangle geometry");

            byteProgress?.Report(1.0);
            return new MeshReadResult
            {
                Soup = new TriangleSoup { Points = points.ToArray() },
                Format = Format,
                UnitNote = unitNote,
                AppliedScale = scale,
                Warnings = warnings,
                InstancesExpanded = instancesExpanded
            };
        }
    }

    private static bool SniffArchiveIsThreeMf(string path)
    {
        try
        {
            string fileName = Path.GetFileName(path);
            using var fs = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read);
            using var archive = new ZipArchive(fs, ZipArchiveMode.Read, leaveOpen: false);
            var entryMap = new Dictionary<string, ZipArchiveEntry>(StringComparer.OrdinalIgnoreCase);
            foreach (var entry in archive.Entries)
            {
                if (string.IsNullOrWhiteSpace(entry.FullName))
                    continue;
                if (entry.Length == 0 && entry.FullName.EndsWith('/'))
                    continue;

                string norm = ValidateAndNormalizeOpcPath(entry.FullName, fileName, "archive entry", allowEmpty: false);
                if (norm.Length > 0 && !entryMap.ContainsKey(norm))
                    entryMap[norm] = entry;
            }

            if (entryMap.ContainsKey("3D/3dmodel.model"))
                return true;

            if (entryMap.TryGetValue("_rels/.rels", out var relsEntry))
            {
                var budget = new ArchiveBudget(MaxRelsXmlBytes, 0, fileName);
                return RelsHasThreeMfModelRelationship(relsEntry, budget, fileName, CancellationToken.None);
            }

            return false;
        }
        catch
        {
            return false;
        }
    }

    private static bool RelsHasThreeMfModelRelationship(
        ZipArchiveEntry relsEntry,
        ArchiveBudget budget,
        string fileName,
        CancellationToken token)
    {
        using var reader = OpenXmlReader(relsEntry, MaxRelsXmlBytes, budget, fileName, token);
        while (reader.Read())
        {
            token.ThrowIfCancellationRequested();
            if (reader.NodeType != XmlNodeType.Element ||
                !reader.LocalName.Equals("Relationship", StringComparison.OrdinalIgnoreCase))
                continue;

            string? type = null;
            string? targetMode = null;
            if (reader.HasAttributes)
            {
                while (reader.MoveToNextAttribute())
                {
                    if (reader.NamespaceURI.Length != 0) continue;
                    if (reader.LocalName.Equals("Type", StringComparison.OrdinalIgnoreCase))
                        type = reader.Value;
                    else if (reader.LocalName.Equals("TargetMode", StringComparison.OrdinalIgnoreCase))
                        targetMode = reader.Value;
                }
                reader.MoveToElement();
            }

            if (type is not null &&
                type.EndsWith(ModelRelTypeSuffix, StringComparison.OrdinalIgnoreCase) &&
                (string.IsNullOrWhiteSpace(targetMode) ||
                 targetMode.Equals("Internal", StringComparison.OrdinalIgnoreCase)))
            {
                return true;
            }
        }

        return false;
    }

    private static string? DiscoverRootModelPath(
        Dictionary<string, ZipArchiveEntry> entryMap,
        Dictionary<string, string> canonicalPaths,
        ArchiveBudget budget,
        string fileName,
        CancellationToken token)
    {
        token.ThrowIfCancellationRequested();

        if (entryMap.TryGetValue("_rels/.rels", out var relsEntry))
        {
            try
            {
                using var reader = OpenXmlReader(relsEntry, MaxRelsXmlBytes, budget, fileName, token);
                while (reader.Read())
                {
                    token.ThrowIfCancellationRequested();
                    if (reader.NodeType != XmlNodeType.Element ||
                        !reader.LocalName.Equals("Relationship", StringComparison.OrdinalIgnoreCase))
                        continue;

                    string? type = null;
                    string? target = null;
                    string? targetMode = null;
                    if (reader.HasAttributes)
                    {
                        while (reader.MoveToNextAttribute())
                        {
                            if (reader.NamespaceURI.Length != 0) continue;
                            if (reader.LocalName.Equals("Type", StringComparison.OrdinalIgnoreCase))
                                type = reader.Value;
                            else if (reader.LocalName.Equals("Target", StringComparison.OrdinalIgnoreCase))
                                target = reader.Value;
                            else if (reader.LocalName.Equals("TargetMode", StringComparison.OrdinalIgnoreCase))
                                targetMode = reader.Value;
                        }
                        reader.MoveToElement();
                    }

                    if (type is null || !type.EndsWith(ModelRelTypeSuffix, StringComparison.OrdinalIgnoreCase))
                        continue;

                    if (!string.IsNullOrWhiteSpace(targetMode) &&
                        !targetMode.Equals("Internal", StringComparison.OrdinalIgnoreCase))
                    {
                        throw new MeshFormatException(
                            $"'{fileName}' 3MF relationship specifies disallowed TargetMode='{targetMode}'.",
                            "malformed 3mf");
                    }

                    if (string.IsNullOrWhiteSpace(target))
                        continue;

                    string normalized = ValidateAndNormalizeOpcPath(target, fileName, "_rels/.rels Target", allowEmpty: false);
                    if (canonicalPaths.TryGetValue(normalized, out string? canonical))
                        return canonical;
                }
            }
            catch (MeshFormatException)
            {
                throw;
            }
            catch (Exception ex) when (ex is XmlException or InvalidDataException)
            {
                throw new MeshFormatException(
                    $"'{fileName}' contains malformed XML in '{relsEntry.FullName}': {ex.Message}",
                    "malformed 3mf");
            }
        }

        if (canonicalPaths.TryGetValue("3D/3dmodel.model", out string? defaultPath))
            return defaultPath;

        foreach (string key in entryMap.Keys)
        {
            if (key.EndsWith(".model", StringComparison.OrdinalIgnoreCase))
                return key;
        }

        return null;
    }

    private static ParsedModel LoadModel(
        string normalizedPath,
        Dictionary<string, ZipArchiveEntry> entryMap,
        Dictionary<string, string> canonicalPaths,
        Dictionary<string, ParsedModel> cache,
        ArchiveBudget budget,
        string fileName,
        List<string> warnings,
        CancellationToken token)
    {
        if (cache.TryGetValue(normalizedPath, out var cached))
            return cached;

        token.ThrowIfCancellationRequested();

        if (!entryMap.TryGetValue(normalizedPath, out var entry))
            throw new MeshFormatException(
                $"'{fileName}' references missing 3MF model part '{normalizedPath}'.",
                "missing 3dmodel");

        string canonicalPath = canonicalPaths.TryGetValue(normalizedPath, out string? canon)
            ? canon
            : normalizedPath;

        budget.RegisterModelPart(canonicalPath);

        try
        {
            using var reader = OpenXmlReader(entry, MaxModelXmlBytes, budget, fileName, token);

            reader.MoveToContent();
            if (reader.NodeType != XmlNodeType.Element ||
                !reader.LocalName.Equals("model", StringComparison.OrdinalIgnoreCase))
            {
                throw new MeshFormatException(
                    $"'{fileName}' model part '{canonicalPath}' has invalid root element '<{(reader.NodeType == XmlNodeType.Element ? reader.LocalName : "none")}>' (expected '<model>').",
                    "malformed 3mf");
            }

            string? rawUnit = null;
            if (reader.HasAttributes)
            {
                while (reader.MoveToNextAttribute())
                {
                    if (reader.NamespaceURI.Length == 0 &&
                        reader.LocalName.Equals("unit", StringComparison.OrdinalIgnoreCase))
                    {
                        rawUnit = reader.Value;
                        break;
                    }
                }
                reader.MoveToElement();
            }

            var (declaredScale, declaredName, unitWasOmitted, unknownUnit) = ParseDeclaredUnit(rawUnit);
            if (unknownUnit)
                warnings.Add($"3MF model '{canonicalPath}' declares unrecognized unit '{rawUnit}'; assuming millimeter (×1)");

            var objects = new Dictionary<string, ParsedObject>(StringComparer.Ordinal);
            var buildItems = new List<ParsedBuildItem>();

            if (!reader.IsEmptyElement)
            {
                int modelDepth = reader.Depth;
                while (reader.Read())
                {
                    if (reader.NodeType == XmlNodeType.EndElement && reader.Depth == modelDepth)
                        break;

                    if (reader.NodeType == XmlNodeType.Element && reader.Depth == modelDepth + 1)
                    {
                        if (reader.LocalName.Equals("resources", StringComparison.OrdinalIgnoreCase))
                            ReadResourcesElement(reader, objects, fileName, token);
                        else if (reader.LocalName.Equals("build", StringComparison.OrdinalIgnoreCase))
                            ReadBuildElement(reader, buildItems, fileName, token);
                    }
                }
            }

            // Drain any trailing nodes to validate full document well-formedness.
            while (reader.Read())
            {
                token.ThrowIfCancellationRequested();
            }

            var parsed = new ParsedModel(
                canonicalPath,
                declaredScale,
                declaredName,
                unitWasOmitted,
                objects,
                buildItems);
            cache[canonicalPath] = parsed;
            return parsed;
        }
        catch (MeshFormatException)
        {
            throw;
        }
        catch (Exception ex) when (ex is XmlException or InvalidDataException)
        {
            throw new MeshFormatException(
                $"'{fileName}' contains malformed XML in '{entry.FullName}': {ex.Message}",
                "malformed 3mf");
        }
    }

    private static void ReadResourcesElement(
        XmlReader reader,
        Dictionary<string, ParsedObject> objects,
        string fileName,
        CancellationToken token)
    {
        if (reader.IsEmptyElement) return;
        int resourcesDepth = reader.Depth;

        while (reader.Read())
        {
            if (reader.NodeType == XmlNodeType.EndElement && reader.Depth == resourcesDepth)
                break;

            if (reader.NodeType == XmlNodeType.Element &&
                reader.Depth == resourcesDepth + 1 &&
                reader.LocalName.Equals("object", StringComparison.OrdinalIgnoreCase))
            {
                token.ThrowIfCancellationRequested();
                ReadObjectElement(reader, objects, fileName, token);
            }
        }
    }

    private static void ReadObjectElement(
        XmlReader reader,
        Dictionary<string, ParsedObject> objects,
        string fileName,
        CancellationToken token)
    {
        string? id = null;
        if (reader.HasAttributes)
        {
            while (reader.MoveToNextAttribute())
            {
                if (reader.NamespaceURI.Length == 0 &&
                    reader.LocalName.Equals("id", StringComparison.OrdinalIgnoreCase))
                {
                    id = reader.Value;
                    break;
                }
            }
            reader.MoveToElement();
        }

        bool isEmpty = reader.IsEmptyElement;
        int objDepth = reader.Depth;

        if (string.IsNullOrWhiteSpace(id))
        {
            if (!isEmpty)
            {
                while (reader.Read())
                {
                    if (reader.NodeType == XmlNodeType.EndElement && reader.Depth == objDepth)
                        break;
                }
            }
            return;
        }

        ParsedMesh? parsedMesh = null;
        List<ParsedComponent>? parsedComponents = null;

        if (!isEmpty)
        {
            while (reader.Read())
            {
                if (reader.NodeType == XmlNodeType.EndElement && reader.Depth == objDepth)
                    break;

                if (reader.NodeType == XmlNodeType.Element && reader.Depth == objDepth + 1)
                {
                    if (reader.LocalName.Equals("mesh", StringComparison.OrdinalIgnoreCase))
                        parsedMesh = ReadMeshElement(reader, token);
                    else if (reader.LocalName.Equals("components", StringComparison.OrdinalIgnoreCase))
                        ReadComponentsElement(reader, ref parsedComponents, fileName, token);
                }
            }
        }

        objects[id] = new ParsedObject(id, parsedMesh, parsedComponents);
    }

    private static ParsedMesh ReadMeshElement(XmlReader reader, CancellationToken token)
    {
        var vertices = new List<Vec3>(256);
        var triangles = new List<(int V1, int V2, int V3)>(512);
        int invalidVertices = 0;
        int malformedTriangles = 0;

        if (!reader.IsEmptyElement)
        {
            int meshDepth = reader.Depth;
            while (reader.Read())
            {
                if (reader.NodeType == XmlNodeType.EndElement && reader.Depth == meshDepth)
                    break;

                if (reader.NodeType == XmlNodeType.Element && reader.Depth == meshDepth + 1)
                {
                    if (reader.LocalName.Equals("vertices", StringComparison.OrdinalIgnoreCase))
                    {
                        if (!reader.IsEmptyElement)
                        {
                            int sectionDepth = reader.Depth;
                            int idx = 0;
                            while (reader.Read())
                            {
                                if (reader.NodeType == XmlNodeType.EndElement && reader.Depth == sectionDepth)
                                    break;

                                if (reader.NodeType == XmlNodeType.Element &&
                                    reader.Depth == sectionDepth + 1 &&
                                    reader.LocalName.Equals("vertex", StringComparison.OrdinalIgnoreCase))
                                {
                                    if ((++idx & 0xFFF) == 0) token.ThrowIfCancellationRequested();

                                    string? sx = null;
                                    string? sy = null;
                                    string? sz = null;
                                    if (reader.HasAttributes)
                                    {
                                        while (reader.MoveToNextAttribute())
                                        {
                                            if (reader.NamespaceURI.Length != 0) continue;
                                            if (reader.LocalName.Equals("x", StringComparison.OrdinalIgnoreCase))
                                                sx = reader.Value;
                                            else if (reader.LocalName.Equals("y", StringComparison.OrdinalIgnoreCase))
                                                sy = reader.Value;
                                            else if (reader.LocalName.Equals("z", StringComparison.OrdinalIgnoreCase))
                                                sz = reader.Value;
                                        }
                                        reader.MoveToElement();
                                    }

                                    if (TryParseFiniteDouble(sx, out double x) &&
                                        TryParseFiniteDouble(sy, out double y) &&
                                        TryParseFiniteDouble(sz, out double z))
                                    {
                                        vertices.Add(new Vec3(x, y, z));
                                    }
                                    else
                                    {
                                        // Preserve exact 0-based vertex index slots so subsequent triangles do not shift.
                                        vertices.Add(new Vec3(double.NaN, double.NaN, double.NaN));
                                        invalidVertices++;
                                    }
                                }
                            }
                        }
                    }
                    else if (reader.LocalName.Equals("triangles", StringComparison.OrdinalIgnoreCase))
                    {
                        if (!reader.IsEmptyElement)
                        {
                            int sectionDepth = reader.Depth;
                            int idx = 0;
                            while (reader.Read())
                            {
                                if (reader.NodeType == XmlNodeType.EndElement && reader.Depth == sectionDepth)
                                    break;

                                if (reader.NodeType == XmlNodeType.Element &&
                                    reader.Depth == sectionDepth + 1 &&
                                    reader.LocalName.Equals("triangle", StringComparison.OrdinalIgnoreCase))
                                {
                                    if ((++idx & 0xFFF) == 0) token.ThrowIfCancellationRequested();

                                    string? sv1 = null;
                                    string? sv2 = null;
                                    string? sv3 = null;
                                    if (reader.HasAttributes)
                                    {
                                        while (reader.MoveToNextAttribute())
                                        {
                                            if (reader.NamespaceURI.Length != 0) continue;
                                            if (reader.LocalName.Equals("v1", StringComparison.OrdinalIgnoreCase))
                                                sv1 = reader.Value;
                                            else if (reader.LocalName.Equals("v2", StringComparison.OrdinalIgnoreCase))
                                                sv2 = reader.Value;
                                            else if (reader.LocalName.Equals("v3", StringComparison.OrdinalIgnoreCase))
                                                sv3 = reader.Value;
                                        }
                                        reader.MoveToElement();
                                    }

                                    if (int.TryParse(sv1, NumberStyles.Integer, CultureInfo.InvariantCulture, out int v1) &&
                                        int.TryParse(sv2, NumberStyles.Integer, CultureInfo.InvariantCulture, out int v2) &&
                                        int.TryParse(sv3, NumberStyles.Integer, CultureInfo.InvariantCulture, out int v3) &&
                                        v1 != v2 && v2 != v3 && v1 != v3)
                                    {
                                        triangles.Add((v1, v2, v3));
                                    }
                                    else
                                    {
                                        malformedTriangles++;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        return new ParsedMesh(vertices.ToArray(), triangles.ToArray(), invalidVertices, malformedTriangles);
    }

    private static void ReadComponentsElement(
        XmlReader reader,
        ref List<ParsedComponent>? parsedComponents,
        string fileName,
        CancellationToken token)
    {
        parsedComponents ??= new List<ParsedComponent>();
        if (reader.IsEmptyElement) return;

        int compsDepth = reader.Depth;
        while (reader.Read())
        {
            if (reader.NodeType == XmlNodeType.EndElement && reader.Depth == compsDepth)
                break;

            if (reader.NodeType == XmlNodeType.Element &&
                reader.Depth == compsDepth + 1 &&
                reader.LocalName.Equals("component", StringComparison.OrdinalIgnoreCase))
            {
                token.ThrowIfCancellationRequested();

                string? compObjId = null;
                string? extPath = null;
                string? rawTransform = null;

                if (reader.HasAttributes)
                {
                    while (reader.MoveToNextAttribute())
                    {
                        if (reader.NamespaceURI.Length == 0)
                        {
                            if (reader.LocalName.Equals("objectid", StringComparison.OrdinalIgnoreCase))
                                compObjId = reader.Value;
                            else if (reader.LocalName.Equals("transform", StringComparison.OrdinalIgnoreCase))
                                rawTransform = reader.Value;
                            else if (reader.LocalName.Equals("path", StringComparison.OrdinalIgnoreCase))
                                extPath = reader.Value;
                        }
                        else if (reader.LocalName.Equals("path", StringComparison.OrdinalIgnoreCase) &&
                                 reader.NamespaceURI.Contains("production", StringComparison.OrdinalIgnoreCase))
                        {
                            extPath = reader.Value;
                        }
                    }
                    reader.MoveToElement();
                }

                if (string.IsNullOrWhiteSpace(compObjId))
                    continue;

                Transform3D transform = ParseTransformOrThrow(rawTransform, fileName, $"component objectid='{compObjId}'");
                parsedComponents.Add(new ParsedComponent(compObjId, extPath, transform));
            }
        }
    }

    private static void ReadBuildElement(
        XmlReader reader,
        List<ParsedBuildItem> buildItems,
        string fileName,
        CancellationToken token)
    {
        if (reader.IsEmptyElement) return;

        int buildDepth = reader.Depth;
        while (reader.Read())
        {
            if (reader.NodeType == XmlNodeType.EndElement && reader.Depth == buildDepth)
                break;

            if (reader.NodeType == XmlNodeType.Element &&
                reader.Depth == buildDepth + 1 &&
                reader.LocalName.Equals("item", StringComparison.OrdinalIgnoreCase))
            {
                token.ThrowIfCancellationRequested();

                string? itemObjId = null;
                string? extPath = null;
                string? rawTransform = null;

                if (reader.HasAttributes)
                {
                    while (reader.MoveToNextAttribute())
                    {
                        if (reader.NamespaceURI.Length == 0)
                        {
                            if (reader.LocalName.Equals("objectid", StringComparison.OrdinalIgnoreCase))
                                itemObjId = reader.Value;
                            else if (reader.LocalName.Equals("transform", StringComparison.OrdinalIgnoreCase))
                                rawTransform = reader.Value;
                            else if (reader.LocalName.Equals("path", StringComparison.OrdinalIgnoreCase))
                                extPath = reader.Value;
                        }
                        else if (reader.LocalName.Equals("path", StringComparison.OrdinalIgnoreCase) &&
                                 reader.NamespaceURI.Contains("production", StringComparison.OrdinalIgnoreCase))
                        {
                            extPath = reader.Value;
                        }
                    }
                    reader.MoveToElement();
                }

                if (string.IsNullOrWhiteSpace(itemObjId))
                    continue;

                Transform3D transform = ParseTransformOrThrow(rawTransform, fileName, $"build item objectid='{itemObjId}'");
                buildItems.Add(new ParsedBuildItem(itemObjId, extPath, transform));
            }
        }
    }

    private static void ExpandObject(
        string modelPath,
        string objectId,
        Transform3D accumulatedTransformMm,
        double rootScaleToMm,
        bool isExplicitUnitOverride,
        double rootDeclaredScaleToMm,
        Dictionary<string, ZipArchiveEntry> entryMap,
        Dictionary<string, string> canonicalPaths,
        Dictionary<string, ParsedModel> modelCache,
        ArchiveBudget budget,
        string fileName,
        List<Vec3> points,
        HashSet<(string ModelPath, string ObjectId)> distinctMeshes,
        HashSet<(string ModelPath, string ObjectId)> visitStack,
        List<string> warnings,
        ExpansionStats stats,
        CancellationToken token)
    {
        token.ThrowIfCancellationRequested();

        if (++stats.ComponentVisits > MaxComponentVisits)
            throw new MeshFormatException(
                $"'{fileName}' exceeds the maximum supported component expansion visits ({MaxComponentVisits.ToString(CultureInfo.InvariantCulture)}).",
                "zip bomb");

        string canonicalModelPath = canonicalPaths.TryGetValue(modelPath, out string? canon)
            ? canon
            : modelPath;

        var key = (canonicalModelPath, objectId);
        if (!visitStack.Add(key) || visitStack.Count > MaxComponentDepth)
            throw new MeshFormatException(
                $"'{fileName}' contains a cyclic or overly deep component reference at '{canonicalModelPath}' object id='{objectId}'.",
                "cyclic components");

        try
        {
            ParsedModel model = LoadModel(canonicalModelPath, entryMap, canonicalPaths, modelCache, budget, fileName, warnings, token);
            var normalizedKey = (model.NormalizedPath, objectId);

            if (!model.Objects.TryGetValue(objectId, out var obj))
            {
                if (stats.WarnedMissingObjects.Add(normalizedKey))
                {
                    if (stats.WarnedMissingObjects.Count <= MaxMissingObjectWarnings)
                        warnings.Add($"3MF skipped missing object id='{objectId}' in '{model.NormalizedPath}'");
                    else
                        stats.SuppressedMissingObjectWarnings++;
                }
                return;
            }

            // Honour external model declared unit when in Auto mode; otherwise apply caller's explicit override.
            // Each model's own vertices and its own component translations are converted into millimetres
            // before composing with the already-millimetre accumulated parent transform.
            double modelScale = isExplicitUnitOverride
                ? rootScaleToMm
                : (model.UnitWasOmitted ? rootDeclaredScaleToMm : model.DeclaredScaleToMm);

            if (obj.Mesh is { } mesh)
            {
                bool firstVisit = distinctMeshes.Add(normalizedKey);
                stats.TotalMeshExpansions++;
                if (firstVisit)
                {
                    stats.InvalidVerticesEncountered += mesh.InvalidVertexCount;
                    stats.SkippedMalformedTriangles += mesh.MalformedTriangleCount;
                }

                bool flipWinding = accumulatedTransformMm.Determinant3x3 < 0.0;
                var verts = mesh.Vertices;
                var tris = mesh.Triangles;
                int vLen = verts.Length;

                for (int i = 0; i < tris.Length; i++)
                {
                    if ((i & 0xFFF) == 0) token.ThrowIfCancellationRequested();

                    var (v1, v2, v3) = tris[i];
                    if ((uint)v1 >= (uint)vLen || (uint)v2 >= (uint)vLen || (uint)v3 >= (uint)vLen)
                    {
                        stats.SkippedMalformedTriangles++;
                        continue;
                    }

                    var raw0 = verts[v1];
                    var raw1 = verts[v2];
                    var raw2 = verts[v3];
                    if (!raw0.IsFinite || !raw1.IsFinite || !raw2.IsFinite)
                    {
                        stats.SkippedNonFiniteTriangles++;
                        continue;
                    }

                    var p0 = accumulatedTransformMm.TransformPoint(raw0 * modelScale);
                    var p1 = accumulatedTransformMm.TransformPoint(raw1 * modelScale);
                    var p2 = accumulatedTransformMm.TransformPoint(raw2 * modelScale);
                    if (!p0.IsFinite || !p1.IsFinite || !p2.IsFinite)
                    {
                        stats.SkippedNonFiniteTriangles++;
                        continue;
                    }

                    if (points.Count / 3 >= MaxExpandedTriangles)
                        throw new MeshFormatException(
                            $"'{fileName}' exceeds the maximum supported expanded triangle limit ({MaxExpandedTriangles.ToString(CultureInfo.InvariantCulture)}).",
                            "zip bomb");

                    points.Add(p0);
                    if (flipWinding)
                    {
                        points.Add(p2);
                        points.Add(p1);
                    }
                    else
                    {
                        points.Add(p1);
                        points.Add(p2);
                    }
                }
            }

            if (obj.Components is { Count: > 0 } components)
            {
                foreach (var comp in components)
                {
                    // Convert child component's translation from this model's units into millimetres,
                    // then compose in row-vector convention: child transform first, then parent transform.
                    var compTransformMm = comp.Transform.WithScaledTranslation(modelScale);
                    var composedMm = Transform3D.Multiply(compTransformMm, accumulatedTransformMm);
                    string childModelPath = comp.ExternalPath is not null
                        ? ResolveRelativePackagePath(model.NormalizedPath, comp.ExternalPath, fileName)
                        : model.NormalizedPath;

                    ExpandObject(
                        childModelPath,
                        comp.ObjectId,
                        composedMm,
                        rootScaleToMm,
                        isExplicitUnitOverride,
                        rootDeclaredScaleToMm,
                        entryMap,
                        canonicalPaths,
                        modelCache,
                        budget,
                        fileName,
                        points,
                        distinctMeshes,
                        visitStack,
                        warnings,
                        stats,
                        token);
                }
            }
        }
        finally
        {
            visitStack.Remove(key);
        }
    }

    private static (double Scale, string UnitNote, bool IsExplicitOverride) ResolveUnits(
        ParsedModel rootModel,
        MeshReadOptions options)
    {
        double declaredScale = rootModel.DeclaredScaleToMm;
        string declaredLabel = rootModel.UnitWasOmitted
            ? $"{rootModel.DeclaredUnitName} (default)"
            : rootModel.DeclaredUnitName;

        if (options.UnitMode is { } unitMode)
        {
            if (unitMode.ExplicitScaleToMillimetres() is { } explicitScale)
            {
                string scaleTok = MeshReadOptions.FormatCustomScaleToken(explicitScale);
                string modeName = unitMode switch
                {
                    InputUnitMode.Millimetres => "millimetres",
                    InputUnitMode.Centimetres => "centimetres",
                    InputUnitMode.Metres => "metres",
                    InputUnitMode.Inches => "inches",
                    _ => unitMode.ToCliToken()
                };
                string note = $"3MF · {modeName} (user override; file declares {declaredLabel}) · ×{scaleTok}";
                return (explicitScale, note, true);
            }

            string autoTok = MeshReadOptions.FormatCustomScaleToken(declaredScale);
            return (declaredScale, $"3MF · {declaredLabel} · ×{autoTok}", false);
        }

        if (options.TreatNumbersAsMillimetres is { } asMm)
        {
            double overrideScale = asMm ? 1.0 : 1000.0;
            string modeName = asMm ? "millimetres" : "metres";
            string tok = MeshReadOptions.FormatCustomScaleToken(overrideScale);
            bool differs = Math.Abs(overrideScale - declaredScale) > 1e-9;
            string note = differs
                ? $"3MF · {modeName} (user override; file declares {declaredLabel}) · ×{tok}"
                : $"3MF · {declaredLabel} · ×{tok}";
            return (overrideScale, note, true);
        }

        if (double.IsFinite(options.UnitToMillimetres) &&
            options.UnitToMillimetres > 0.0 &&
            Math.Abs(options.UnitToMillimetres - 1.0) > 1e-12)
        {
            double custom = options.UnitToMillimetres;
            string tok = MeshReadOptions.FormatCustomScaleToken(custom);
            return (custom, $"3MF · custom scale (user override; file declares {declaredLabel}) · ×{tok}", true);
        }

        string defaultTok = MeshReadOptions.FormatCustomScaleToken(declaredScale);
        return (declaredScale, $"3MF · {declaredLabel} · ×{defaultTok}", false);
    }

    private static (double ScaleToMm, string CanonicalName, bool WasOmitted, bool WasUnknown) ParseDeclaredUnit(string? raw)
    {
        if (string.IsNullOrWhiteSpace(raw))
            return (1.0, "millimeter", true, false);

        return raw.Trim().ToLowerInvariant() switch
        {
            "millimeter" or "millimeters" or "millimetre" or "millimetres" or "mm" => (1.0, "millimeter", false, false),
            "centimeter" or "centimeters" or "centimetre" or "centimetres" or "cm" => (10.0, "centimeter", false, false),
            "meter" or "meters" or "metre" or "metres" or "m" => (1000.0, "meter", false, false),
            "inch" or "inches" or "in" => (25.4, "inch", false, false),
            "foot" or "feet" or "ft" => (304.8, "foot", false, false),
            "micron" or "microns" or "micrometer" or "micrometers" => (0.001, "micron", false, false),
            _ => (1.0, "millimeter", false, true)
        };
    }

    private static XmlReader OpenXmlReader(
        ZipArchiveEntry entry,
        long perEntryMaxBytes,
        ArchiveBudget budget,
        string fileName,
        CancellationToken token)
    {
        token.ThrowIfCancellationRequested();
        budget.CheckEntrySizeBeforeOpen(entry.Length, perEntryMaxBytes, entry.FullName);

        var settings = new XmlReaderSettings
        {
            DtdProcessing = DtdProcessing.Prohibit,
            XmlResolver = null,
            IgnoreComments = true,
            IgnoreProcessingInstructions = true,
            IgnoreWhitespace = true,
            CloseInput = true,
            MaxCharactersInDocument = perEntryMaxBytes,
            MaxCharactersFromEntities = 1024
        };

        Stream rawStream = entry.Open();
        BoundedReadStream? bounded = null;
        try
        {
            bounded = new BoundedReadStream(rawStream, perEntryMaxBytes, budget, fileName, entry.FullName, token);
            return XmlReader.Create(bounded, settings);
        }
        catch
        {
            if (bounded is not null)
                bounded.Dispose();
            else
                rawStream.Dispose();
            throw;
        }
    }

    private static Transform3D ParseTransformOrThrow(string? raw, string fileName, string context)
    {
        if (string.IsNullOrWhiteSpace(raw))
            return Transform3D.Identity;

        if (Transform3D.TryParse(raw, out var t))
            return t;

        throw new MeshFormatException(
            $"'{fileName}' has an invalid 3MF transform matrix on {context}: '{raw}'.",
            "malformed 3mf");
    }

    private static bool TryParseFiniteDouble(string? raw, out double value)
    {
        if (raw is not null &&
            double.TryParse(raw.Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out value) &&
            double.IsFinite(value))
            return true;

        value = double.NaN;
        return false;
    }

    private static string ValidateAndNormalizeOpcPath(
        string rawPath,
        string fileName,
        string context,
        bool allowEmpty)
    {
        if (string.IsNullOrWhiteSpace(rawPath))
        {
            if (allowEmpty) return "";
            throw new MeshFormatException(
                $"'{fileName}' contains an empty 3MF OPC path in {context}.",
                "malformed 3mf");
        }

        string unescaped = UnescapeAndValidateOpcUri(rawPath.Trim(), fileName, context);
        string relative = unescaped.StartsWith('/') ? unescaped[1..] : unescaped;
        return NormalizeUnescapedSegments(relative, rawPath, fileName, context, allowEmpty);
    }

    private static string ResolveRelativePackagePath(string currentModelPath, string referencedPath, string fileName)
    {
        if (string.IsNullOrWhiteSpace(referencedPath))
            throw new MeshFormatException(
                $"'{fileName}' contains an empty 3MF external model path reference.",
                "malformed 3mf");

        string unescaped = UnescapeAndValidateOpcUri(referencedPath.Trim(), fileName, "component/item path");

        if (unescaped.StartsWith('/'))
            return NormalizeUnescapedSegments(unescaped[1..], referencedPath, fileName, "component/item path", allowEmpty: false);

        int lastSlash = currentModelPath.LastIndexOf('/');
        string baseDir = lastSlash >= 0 ? currentModelPath[..(lastSlash + 1)] : "";
        return NormalizeUnescapedSegments(baseDir + unescaped, referencedPath, fileName, "component/item path", allowEmpty: false);
    }

    private static string UnescapeAndValidateOpcUri(string raw, string fileName, string context)
    {
        if (raw.Contains('\\') || raw.Contains('\0'))
            throw new MeshFormatException(
                $"'{fileName}' contains a disallowed backslash or control character in 3MF OPC {context}: '{raw}'.",
                "malformed 3mf");

        string unescaped = raw;
        if (raw.Contains('%', StringComparison.Ordinal))
        {
            try
            {
                unescaped = Uri.UnescapeDataString(raw);
            }
            catch (UriFormatException ex)
            {
                throw new MeshFormatException(
                    $"'{fileName}' contains malformed percent-encoding in 3MF OPC {context} ('{raw}'): {ex.Message}",
                    "malformed 3mf");
            }
        }

        if (unescaped.Contains('\\') || unescaped.Contains('\0'))
            throw new MeshFormatException(
                $"'{fileName}' contains a disallowed backslash or control character in 3MF OPC {context}: '{raw}'.",
                "malformed 3mf");

        if (unescaped.StartsWith("//", StringComparison.Ordinal))
            throw new MeshFormatException(
                $"'{fileName}' contains a UNC/authority prefix in 3MF OPC {context}: '{raw}'.",
                "malformed 3mf");

        string withoutLeadingSlash = unescaped.StartsWith('/') ? unescaped[1..] : unescaped;
        if (HasDriveOrSchemePrefix(unescaped) || HasDriveOrSchemePrefix(withoutLeadingSlash))
            throw new MeshFormatException(
                $"'{fileName}' contains a drive or URI-scheme prefix in 3MF OPC {context}: '{raw}'.",
                "malformed 3mf");

        return unescaped;
    }

    private static bool HasDriveOrSchemePrefix(string s)
    {
        if (s.Length >= 2 && char.IsAsciiLetter(s[0]) && s[1] == ':')
            return true;

        int colon = s.IndexOf(':');
        if (colon > 0)
        {
            int slash = s.IndexOf('/');
            if ((slash < 0 || colon < slash) && char.IsAsciiLetter(s[0]))
            {
                bool allSchemeChars = true;
                for (int i = 1; i < colon; i++)
                {
                    char c = s[i];
                    if (!char.IsAsciiLetterOrDigit(c) && c != '+' && c != '-' && c != '.')
                    {
                        allSchemeChars = false;
                        break;
                    }
                }
                if (allSchemeChars)
                    return true;
            }
        }

        return false;
    }

    private static string NormalizeUnescapedSegments(
        string path,
        string rawForError,
        string fileName,
        string context,
        bool allowEmpty)
    {
        var parts = path.Split('/', StringSplitOptions.RemoveEmptyEntries);
        var stack = new List<string>(parts.Length);
        foreach (string part in parts)
        {
            if (part == ".") continue;
            if (part == "..")
            {
                if (stack.Count == 0)
                    throw new MeshFormatException(
                        $"'{fileName}' contains a path escaping the 3MF package root in {context}: '{rawForError}'.",
                        "malformed 3mf");
                stack.RemoveAt(stack.Count - 1);
                continue;
            }
            stack.Add(part);
        }

        if (stack.Count == 0 && !allowEmpty)
            throw new MeshFormatException(
                $"'{fileName}' resolves to an empty 3MF OPC path in {context}: '{rawForError}'.",
                "malformed 3mf");

        return string.Join('/', stack);
    }

    private sealed class ModelObjectKeyComparer : IEqualityComparer<(string ModelPath, string ObjectId)>
    {
        public static readonly ModelObjectKeyComparer Instance = new();

        public bool Equals((string ModelPath, string ObjectId) x, (string ModelPath, string ObjectId) y) =>
            StringComparer.OrdinalIgnoreCase.Equals(x.ModelPath, y.ModelPath) &&
            StringComparer.Ordinal.Equals(x.ObjectId, y.ObjectId);

        public int GetHashCode((string ModelPath, string ObjectId) obj) =>
            HashCode.Combine(
                StringComparer.OrdinalIgnoreCase.GetHashCode(obj.ModelPath),
                StringComparer.Ordinal.GetHashCode(obj.ObjectId));
    }

    private sealed class ExpansionStats
    {
        public int ComponentVisits;
        public int TotalMeshExpansions;
        public int InvalidVerticesEncountered;
        public int SkippedMalformedTriangles;
        public int SkippedNonFiniteTriangles;
        public int SuppressedMissingObjectWarnings;
        public readonly HashSet<(string ModelPath, string ObjectId)> WarnedMissingObjects =
            new(ModelObjectKeyComparer.Instance);
    }

    internal sealed class ArchiveBudget
    {
        private readonly long _maxTotalBytes;
        private readonly int _maxExternalModelParts;
        private readonly string _fileName;
        private long _totalBytesRead;
        private int _modelPartsLoaded;

        public ArchiveBudget(long maxTotalBytes, int maxExternalModelParts, string fileName)
        {
            _maxTotalBytes = maxTotalBytes;
            _maxExternalModelParts = maxExternalModelParts;
            _fileName = fileName;
        }

        public void RegisterModelPart(string modelPath)
        {
            // Allow 1 root model part plus up to _maxExternalModelParts external model parts.
            if (_modelPartsLoaded >= 1 + _maxExternalModelParts)
                throw new MeshFormatException(
                    $"'{_fileName}' exceeds the maximum supported external 3MF model parts ({_maxExternalModelParts.ToString(CultureInfo.InvariantCulture)}) while loading '{modelPath}'.",
                    "zip bomb");
            _modelPartsLoaded++;
        }

        public void CheckEntrySizeBeforeOpen(long declaredLength, long perEntryMaxBytes, string entryName)
        {
            if (declaredLength > perEntryMaxBytes)
                throw new MeshFormatException(
                    $"'{_fileName}' entry '{entryName}' exceeds the maximum allowed XML size ({perEntryMaxBytes.ToString(CultureInfo.InvariantCulture)} bytes).",
                    "zip bomb");

            if (declaredLength > 0 && _totalBytesRead + declaredLength > _maxTotalBytes)
                throw new MeshFormatException(
                    $"'{_fileName}' exceeds the archive-wide maximum decompressed XML size ({_maxTotalBytes.ToString(CultureInfo.InvariantCulture)} bytes) at '{entryName}'.",
                    "zip bomb");
        }

        public void AddBytesRead(int count, string entryName)
        {
            _totalBytesRead += count;
            if (_totalBytesRead > _maxTotalBytes)
                throw new MeshFormatException(
                    $"'{_fileName}' exceeded archive-wide decompressed XML size limit ({_maxTotalBytes.ToString(CultureInfo.InvariantCulture)} bytes) while reading '{entryName}'.",
                    "zip bomb");
        }
    }

    private sealed record ParsedModel(
        string NormalizedPath,
        double DeclaredScaleToMm,
        string DeclaredUnitName,
        bool UnitWasOmitted,
        Dictionary<string, ParsedObject> Objects,
        List<ParsedBuildItem> BuildItems);

    private sealed record ParsedObject(
        string Id,
        ParsedMesh? Mesh,
        List<ParsedComponent>? Components);

    private sealed record ParsedMesh(
        Vec3[] Vertices,
        (int V1, int V2, int V3)[] Triangles,
        int InvalidVertexCount,
        int MalformedTriangleCount);

    private sealed record ParsedComponent(
        string ObjectId,
        string? ExternalPath,
        Transform3D Transform);

    private sealed record ParsedBuildItem(
        string ObjectId,
        string? ExternalPath,
        Transform3D Transform);

    /// <summary>
    /// 3MF 3×4 row-vector affine matrix:
    /// <c>x' = x*m00 + y*m10 + z*m20 + m30</c>,
    /// <c>y' = x*m01 + y*m11 + z*m21 + m31</c>,
    /// <c>z' = x*m02 + y*m12 + z*m22 + m32</c>.
    /// </summary>
    private readonly struct Transform3D
    {
        public readonly double M00, M01, M02;
        public readonly double M10, M11, M12;
        public readonly double M20, M21, M22;
        public readonly double M30, M31, M32;

        public static readonly Transform3D Identity = new(
            1, 0, 0,
            0, 1, 0,
            0, 0, 1,
            0, 0, 0);

        public Transform3D(
            double m00, double m01, double m02,
            double m10, double m11, double m12,
            double m20, double m21, double m22,
            double m30, double m31, double m32)
        {
            M00 = m00; M01 = m01; M02 = m02;
            M10 = m10; M11 = m11; M12 = m12;
            M20 = m20; M21 = m21; M22 = m22;
            M30 = m30; M31 = m31; M32 = m32;
        }

        public double Determinant3x3 =>
            M00 * (M11 * M22 - M12 * M21)
            - M01 * (M10 * M22 - M12 * M20)
            + M02 * (M10 * M21 - M11 * M20);

        public Transform3D WithScaledTranslation(double scale) => new(
            M00, M01, M02,
            M10, M11, M12,
            M20, M21, M22,
            M30 * scale, M31 * scale, M32 * scale);

        public Vec3 TransformPoint(Vec3 p) => new(
            p.X * M00 + p.Y * M10 + p.Z * M20 + M30,
            p.X * M01 + p.Y * M11 + p.Z * M21 + M31,
            p.X * M02 + p.Y * M12 + p.Z * M22 + M32);

        /// <summary>Composes <paramref name="first"/> followed by <paramref name="second"/> in
        /// row-vector convention: <c>p * (first * second) = (p * first) * second</c>.</summary>
        public static Transform3D Multiply(in Transform3D first, in Transform3D second) => new(
            first.M00 * second.M00 + first.M01 * second.M10 + first.M02 * second.M20,
            first.M00 * second.M01 + first.M01 * second.M11 + first.M02 * second.M21,
            first.M00 * second.M02 + first.M01 * second.M12 + first.M02 * second.M22,

            first.M10 * second.M00 + first.M11 * second.M10 + first.M12 * second.M20,
            first.M10 * second.M01 + first.M11 * second.M11 + first.M12 * second.M21,
            first.M10 * second.M02 + first.M11 * second.M12 + first.M12 * second.M22,

            first.M20 * second.M00 + first.M21 * second.M10 + first.M22 * second.M20,
            first.M20 * second.M01 + first.M21 * second.M11 + first.M22 * second.M21,
            first.M20 * second.M02 + first.M21 * second.M12 + first.M22 * second.M22,

            first.M30 * second.M00 + first.M31 * second.M10 + first.M32 * second.M20 + second.M30,
            first.M30 * second.M01 + first.M31 * second.M11 + first.M32 * second.M21 + second.M31,
            first.M30 * second.M02 + first.M31 * second.M12 + first.M32 * second.M22 + second.M32);

        public static bool TryParse(string raw, out Transform3D result)
        {
            var tokens = raw.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
            if (tokens.Length != 12)
            {
                result = Identity;
                return false;
            }

            Span<double> v = stackalloc double[12];
            for (int i = 0; i < 12; i++)
            {
                if (!double.TryParse(tokens[i], NumberStyles.Float, CultureInfo.InvariantCulture, out double d) ||
                    !double.IsFinite(d))
                {
                    result = Identity;
                    return false;
                }
                v[i] = d;
            }

            result = new Transform3D(
                v[0], v[1], v[2],
                v[3], v[4], v[5],
                v[6], v[7], v[8],
                v[9], v[10], v[11]);
            return true;
        }
    }

    internal sealed class BoundedReadStream : Stream
    {
        private readonly Stream _inner;
        private readonly long _maxBytes;
        private readonly ArchiveBudget? _budget;
        private readonly string _fileName;
        private readonly string _entryName;
        private readonly CancellationToken _token;
        private long _totalRead;

        public BoundedReadStream(
            Stream inner,
            long maxBytes,
            ArchiveBudget? budget,
            string fileName,
            string entryName,
            CancellationToken token)
        {
            _inner = inner;
            _maxBytes = maxBytes;
            _budget = budget;
            _fileName = fileName;
            _entryName = entryName;
            _token = token;
        }

        public override bool CanRead => _inner.CanRead;
        public override bool CanSeek => false;
        public override bool CanWrite => false;
        public override long Length => throw new NotSupportedException();
        public override long Position
        {
            get => _totalRead;
            set => throw new NotSupportedException();
        }

        public override int Read(byte[] buffer, int offset, int count)
        {
            _token.ThrowIfCancellationRequested();
            int n = _inner.Read(buffer, offset, count);
            RecordBytes(n);
            _token.ThrowIfCancellationRequested();
            return n;
        }

        public override int Read(Span<byte> buffer)
        {
            _token.ThrowIfCancellationRequested();
            int n = _inner.Read(buffer);
            RecordBytes(n);
            _token.ThrowIfCancellationRequested();
            return n;
        }

        public override int ReadByte()
        {
            _token.ThrowIfCancellationRequested();
            int b = _inner.ReadByte();
            if (b >= 0)
                RecordBytes(1);
            _token.ThrowIfCancellationRequested();
            return b;
        }

        private void RecordBytes(int n)
        {
            if (n <= 0) return;
            _totalRead += n;
            if (_totalRead > _maxBytes)
                throw new MeshFormatException(
                    $"'{_fileName}' entry '{_entryName}' exceeded decompressed size limit ({_maxBytes.ToString(CultureInfo.InvariantCulture)} bytes).",
                    "zip bomb");
            _budget?.AddBytesRead(n, _entryName);
        }

        protected override void Dispose(bool disposing)
        {
            if (disposing)
                _inner.Dispose();
            base.Dispose(disposing);
        }

        public override void Flush() { }
        public override long Seek(long offset, SeekOrigin origin) => throw new NotSupportedException();
        public override void SetLength(long value) => throw new NotSupportedException();
        public override void Write(byte[] buffer, int offset, int count) => throw new NotSupportedException();
    }
}
