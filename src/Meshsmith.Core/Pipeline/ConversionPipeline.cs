using System.Diagnostics;
using System.Globalization;
using Meshsmith.Core.Brep;
using Meshsmith.Core.Export;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Freeform;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Hybrid;
using Meshsmith.Core.Import;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Report;
using Meshsmith.Core.Seg;
using Meshsmith.Core.Validation;
using OCC.Core.BRep;
using OCC.Core.BRepBuilderAPI;
using OCC.Core.BRepCheck;
using OCC.Core.BRepGProp;
using OCC.Core.GProp;
using OCC.Core.TopAbs;
using OCC.Core.TopExp;
using OCC.Core.TopTools;
using OCC.Core.TopoDS;

namespace Meshsmith.Core.Pipeline;

public static class ConversionPipeline
{
    /// <summary>A delivered face aggregating fewer triangles than this is a crumb, not a face. 16 is
    /// PrimitiveClassifier.MinPieceTriangles - the floor that already exists for exactly this reason
    /// ("the coverage metric cannot tell that from recognition"). Reusing it keeps one definition of
    /// "crumb" in the codebase instead of two that can disagree.</summary>
    private const int UsableFaceTriangles = 16;

    /// <summary>
    /// How far a body's surface area may exceed the mesh it came from before the body is rejected as
    /// unsound. A fitted face re-parameterises the same surface the mesh sampled, and a faceted
    /// region contributes exactly its triangles' area, so a healthy body's area tracks the mesh's.
    /// Measured: the exact faceted body is 1.0000x its mesh; the unsound analytic body on Body11-1 is
    /// 5.74x. 1.5x tolerates fit slop and still refuses the inflated case outright.
    /// </summary>
    private const double MaxAreaInflation = 1.5;

    /// <summary>Below this a region cannot carry a fitted face: its boundary loop is 3 points,
    /// UvProjector closes it to 4, and the wire doubles back on itself. Measured on Body217-6
    /// (docs/recognition-vs-seam-findings.md §7): area 3.371 from a 0.0166 triangle, 4 wire edges over
    /// 3 distinct points, and one such face failed the sew for the whole body. Two triangles share an
    /// edge and trim cleanly.</summary>
    private const int MinTrianglesForFittedFace = 2;

    public static ConversionResult Run(string stlPath, ConversionOptions options,
                                       CancellationToken cancellationToken = default)
    {
        lock (NativeLoader.OcctGate)
        {
            return RunCore(stlPath, options, cancellationToken);
        }
    }

    private static ConversionResult RunCore(string stlPath, ConversionOptions options,
                                            CancellationToken cancellationToken)
    {
        // Cancellation is cooperative: checked before any work and between stages, because an
        // OCCT call in progress cannot be interrupted from managed code.
        cancellationToken.ThrowIfCancellationRequested();

        var sw = Stopwatch.StartNew();

        // Where the time actually goes. Progress percentages are guesses about effort; these are
        // measurements, and they are what tells a slow part apart from a slow stage.
        var marks = new List<(string Stage, double At)>();
        void Mark(string stage) => marks.Add((stage, sw.Elapsed.TotalSeconds));
        var work = string.IsNullOrWhiteSpace(options.WorkingDirectory)
            ? Path.Combine(Path.GetTempPath(), $"meshsmith-{Guid.NewGuid():N}")
            : options.WorkingDirectory;
        Directory.CreateDirectory(work);

        options.Progress?.Invoke("reading", 0.05);

        // One seam for every format: the registry picks the reader from extension and signature, and
        // the reader reports what the file's numbers meant. STL is byte-identical through this call
        // because StlMeshReader wraps StlReader.Read unchanged - that is the P10a contract.
        var read = MeshReaderRegistry.Read(stlPath,
            options.Readers ?? MeshReaderRegistry.Readers,
            new MeshReadOptions
            {
                TreatNumbersAsMillimetres = options.TreatNumbersAsMillimetres,
                UnitMode = options.InputUnits
            },
            options.ByteProgress, cancellationToken);

        var soup = read.Soup;
        var mesh = MeshWelder.Weld(soup, Math.Max(1e-9, 1e-6 * SoupDiagonal(soup)));

        var effectiveUnits = options.InputUnits
            ?? InputUnitModeExtensions.FromLegacyTreatAsMillimetres(options.TreatNumbersAsMillimetres);
        var unitAdvisory = MeshUnitAdvisor.Analyze(mesh, read.Format, effectiveUnits);

        // Mode dispatch: explicit Freeform goes directly to FreeformAutoSurfacingEngine (preserving
        // scan-aware ScanCleaner hole handling). Auto v2 routes 3-way across Prismatic, Hybrid, and
        // Freeform using MeshDnaProfiler. Explicit Hybrid runs HybridSurfacingEngine (which cleanly
        // delegates >=98% pure-analytic inputs to Prismatic and <3% zero-analytic inputs to Freeform).
        string? autoReason = null;
        MeshDnaProfile? dnaProfile = null;
        bool autoScanAware = false;
        var effectiveMode = options.Mode;
        if (effectiveMode == ConversionMode.Freeform)
        {
            return RunFreeform(stlPath, mesh, read, unitAdvisory, work, options, autoReason, dnaProfile, sw, marks, cancellationToken);
        }

        var rawWeldedMesh = mesh;
        var repair = RepairReport.None;
        if (options.RepairMesh)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (repaired, report) = MeshRepair.Repair(mesh, new RepairOptions(options.MaxHoleEdges));
            mesh = repaired;
            repair = report;
        }

        List<ClassifiedRegion>? preclassifiedRegions = null;
        double preclassifiedTolerance = 0.0;
        if (effectiveMode == ConversionMode.Auto)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var cls = MeshModeClassifier.Classify(mesh, cancellationToken, options.ToleranceOverride);
            effectiveMode = cls.Mode;
            autoReason = cls.Reason;
            dnaProfile = cls.Profile;
            autoScanAware = cls.ScanAware;
            if (effectiveMode == ConversionMode.Freeform)
            {
                return RunFreeform(stlPath, rawWeldedMesh, read, unitAdvisory, work, options, autoReason, dnaProfile, sw, marks, cancellationToken);
            }
            preclassifiedRegions = cls.PreclassifiedRegions;
            preclassifiedTolerance = cls.PreclassifiedTolerance;
        }

        var effectiveAlignment = options.Alignment != AlignmentMode.None
            ? options.Alignment
            : (options.Freeform?.ResolvedAlignment ?? AlignmentMode.None);
        var effectiveDatumNormal = options.DatumNormalOverride ?? options.Freeform?.DatumNormalOverride;
        string alignmentApplied = "none";
        double[]? alignmentMatrix = null;
        string? alignmentNote = null;
        if (effectiveAlignment != AlignmentMode.None && mesh.TriangleCount > 0)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (alignedMesh, alignRes) = DatumAligner.Align(
                mesh, effectiveAlignment, cancellationToken,
                datumNormalOverride: effectiveDatumNormal);
            if (alignRes.AppliedMode != AlignmentMode.None)
            {
                mesh = alignedMesh;
                preclassifiedRegions = null;
                alignmentMatrix = alignRes.Matrix4x4;
                alignmentApplied = alignRes.AppliedMode == AlignmentMode.Datum321
                    ? "datum321"
                    : (alignRes.FellBackToPca ? "pca (fallback)" : "pca");
                alignmentNote = alignRes.Description;
            }
        }

        Mark("reading");

        // Dense meshes: the classifier fits per triangle and its region growing is quadratic-ish in
        // the count, so a 386 k part never finishes. Decimating BEFORE recognition (and before
        // Hybrid Stage 1) is the only order that works - the fits have to see a tessellation fine
        // enough to resolve their surfaces, and an R3 finding says a mesh too coarse to resolve
        // sagitta under `tol` classifies as nothing. Below the threshold the branch never fires,
        // so every ordinary part is byte-identical.
        var decimationFrom = 0;
        var decimationDeviation = 0.0;
        if (options.DecimateTarget > 0 &&
            (options.ForceDecimate || (options.DecimateAbove > 0 && mesh.TriangleCount > options.DecimateAbove)))
        {
            var original = mesh;
            decimationFrom = original.TriangleCount;
            mesh = Decimator.Decimate(mesh, options.DecimateTarget, new RepairOptions(options.MaxHoleEdges));
            preclassifiedRegions = null;
            dnaProfile = null;

            // What the reduction erased, measured against the mesh that came in - the pipeline's own
            // deviation figure compares the export with the mesh it classified, which is the decimated
            // one and so cannot answer this. Stride 16: the same sample the R4 probe used, and dense
            // enough that a collapse anywhere shows up. Normalised by `tol` below, which the decimated
            // mesh itself sets.
            decimationDeviation = MeshDeviation(original, mesh, stride: 16, cancellationToken);

            options.Progress?.Invoke("reading", 0.15);

            // Its own mark. The reduction and the deviation it is measured by happen between the
            // `reading` mark above and the `recognising` one below, so without this line their cost
            // is charged to `recognising` - measured on a 24,000-triangle cylinder: recognising=0.07s
            // plain, 0.98s decimated, same classifier both times. The key only exists when the branch
            // fired, so a part below the threshold reports exactly the stages it reported before.
            Mark("decimating");
        }

        // True Hybrid Surfacing Engine dispatch (explicit Hybrid or Auto v2 -> Hybrid).
        ScanAwarePreprocessResult? hybridDelegatedPrep = null;
        List<ClassifiedRegion>? hybridDelegatedRegions = null;
        double hybridDelegatedTol = 0.0;
        string? hybridDelegationNote = null;
        if (effectiveMode == ConversionMode.Hybrid)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var hybridEngine = new HybridSurfacingEngine();
            var hyb = hybridEngine.Run(mesh, options, dnaProfile, options.Progress, cancellationToken);
            dnaProfile = hyb.Profile;

            if (hyb.Delegation == HybridDelegation.Freeform)
            {
                string combinedReason = string.IsNullOrWhiteSpace(autoReason)
                    ? (hyb.DelegationReason ?? "Hybrid delegated to Freeform Class-A NURBS")
                    : $"{autoReason}; {hyb.DelegationReason}";
                return RunFreeform(stlPath, rawWeldedMesh, read, unitAdvisory, work, options, combinedReason, dnaProfile, sw, marks, cancellationToken);
            }

            if (hyb.Delegation == HybridDelegation.None && hyb.Shape is not null)
            {
                return FinalizeHybridResult(
                    stlPath, mesh, read, repair, unitAdvisory, work, options, autoReason,
                    alignmentApplied, alignmentMatrix, alignmentNote, hyb,
                    decimationFrom, decimationDeviation, sw, marks, cancellationToken);
            }

            // Pure-analytic delegation (>=98% locked analytic area or empty remainder):
            // reuse Stage 1 preprocessing & classified regions straight into the Prismatic builder.
            hybridDelegatedPrep = hyb.Preprocess;
            hybridDelegatedRegions = hyb.Regions.Count > 0 ? hyb.Regions : null;
            hybridDelegatedTol = hyb.EffectiveToleranceMm;
            hybridDelegationNote = hyb.DelegationReason;
        }

        // Wave 2: DNA profile + Scan-Aware Prismatic preprocessing (zero-overhead bypass on clean CAD).
        dnaProfile ??= MeshDnaProfiler.Profile(mesh, cancellationToken);
        ScanAwarePreprocessResult scanPrep;
        double tol;
        if (hybridDelegatedPrep is not null)
        {
            scanPrep = hybridDelegatedPrep;
            mesh = scanPrep.Mesh;
            tol = hybridDelegatedTol > 0.0 ? hybridDelegatedTol : scanPrep.EffectiveToleranceMm;
            preclassifiedRegions = null;
        }
        else
        {
            bool? effectiveScanAwareFlag = options.ScanAwarePrismatic ?? (autoScanAware ? true : null);
            scanPrep = ScanAwarePrismaticPreprocessor.Prepare(
                mesh,
                dnaProfile,
                toleranceOverride: options.ToleranceOverride,
                forceScanAware: effectiveScanAwareFlag,
                cancellationToken: cancellationToken);
            if (scanPrep.Applied)
            {
                mesh = scanPrep.Mesh;
                tol = scanPrep.EffectiveToleranceMm;
                preclassifiedRegions = null;
                if (decimationFrom == 0 && scanPrep.DecimatedFromTriangles > 0)
                    decimationFrom = scanPrep.DecimatedFromTriangles;
            }
            else
            {
                double cleanDiag = mesh.Diagonal;
                tol = options.ToleranceOverride ?? Math.Clamp(2e-4 * cleanDiag, 1e-7, 0.5);
            }
        }

        var diag = mesh.Diagonal;
        if (decimationFrom > 0 && decimationDeviation > 0.0) decimationDeviation /= tol;

        cancellationToken.ThrowIfCancellationRequested();

        options.Progress?.Invoke("recognising", 0.20);
        // The one plumbing point. Flood is the default, so an unflagged run on clean CAD issues the
        // identical PrimitiveClassifier.Classify call it issued before; on noisy 3D scans where
        // ScanAwarePrismaticPreprocessor applied, FastRansacSegmenter recovers noisy cylinders &
        // planes using the bilateral-smoothed normals.
        List<ClassifiedRegion> regions;
        if (hybridDelegatedRegions is not null)
        {
            regions = hybridDelegatedRegions;
        }
        else if (scanPrep.Applied)
        {
            var initialRegions = options.Segmenter == SegmenterKind.Ransac
                ? RansacSegmenter.Classify(mesh, new RansacSegmenter.Options(tol, 12, 3), cancellationToken)
                : PrimitiveClassifier.Classify(mesh, new PrimitiveClassifier.Options(tol, 12, 3), cancellationToken);

            // Preserve only rock-solid non-ambiguous seeds from initial classification so small
            // noisy plane crumbs never fragment cylindrical bores before FastRansac runs.
            double seedTotalArea = initialRegions.Sum(r => r.Area);
            var strongSeeds = new List<ClassifiedRegion>();
            foreach (var r in initialRegions)
            {
                if (r.Primitive is FacetedPrimitive) continue;
                if (r.Primitive is PlanePrimitive)
                {
                    if (r.Triangles.Length >= 64 && r.Area >= 0.04 * seedTotalArea && r.Primitive.FitMax <= tol * 0.85)
                        strongSeeds.Add(r);
                }
                else if (r.Triangles.Length >= 16 && r.Primitive.FitMax <= tol)
                {
                    strongSeeds.Add(r);
                }
            }

            var fastRansacOpts = new FastRansacOptions(
                Tolerance: tol,
                NormalAngleToleranceDeg: 22.0,
                MinRegionTriangles: 16,
                MinAreaShare: 0.002,
                MaxRounds: 64,
                SeedsPerRound: 160);
            regions = FastRansacSegmenter.Classify(
                mesh,
                fastRansacOpts,
                scanPrep.SmoothedNormals,
                seedAnalyticRegions: strongSeeds.Count > 0 ? strongSeeds : null,
                cancellationToken: cancellationToken);
            if (regions.Count == 0) regions = initialRegions;
        }
        else if (preclassifiedRegions is not null
            && decimationFrom == 0
            && options.Segmenter == SegmenterKind.Flood
            && Math.Abs(tol - preclassifiedTolerance) <= 1e-12)
        {
            regions = preclassifiedRegions;
        }
        else
        {
            regions = options.Segmenter == SegmenterKind.Ransac
                ? RansacSegmenter.Classify(mesh, new RansacSegmenter.Options(tol, 12, 3), cancellationToken)
                : PrimitiveClassifier.Classify(mesh, new PrimitiveClassifier.Options(tol, 12, 3),
                                               cancellationToken);
        }
        if (regions.Count == 0) throw new InvalidOperationException("no regions recognised");

        // Moved up so FilletBridgeRecognizer can inspect adjacency right after constraint alignment.
        var topo = MeshTopology.Build(mesh);

        // Recognize global axial symmetries (coaxial turned parts & extruded profiles) and align
        // near-parallel/orthogonal directions before B-Rep construction (strictly monotone <= tol).
        int analyticFilletsBridged = 0;
        if (hybridDelegatedRegions is null)
        {
            (regions, _) = AxialConstraintRecognizer.RecognizeAndAlign(mesh, regions, tol, cancellationToken: cancellationToken);
            (regions, _) = GlobalConstraintAligner.Align(mesh, regions, tol);

            if (options.EnableFilletBridging && mesh.TriangleCount <= 100_000 &&
                regions.Count(r => r.Primitive is not FacetedPrimitive) >= 2)
            {
                var preBridgeKinds = regions.Select(r => r.Primitive.Kind).ToArray();
                var (bridgedRegions, filletReport) = FilletBridgeRecognizer.Recognize(mesh, topo, regions, tol, cancellationToken);
                regions = RejectHighCentroidErrorFillets(mesh, bridgedRegions, preBridgeKinds, tol, out int rejectedFillets);
                analyticFilletsBridged = Math.Max(0,
                    filletReport.CylindricalFilletsRecognized + filletReport.ToroidalFilletsRecognized - rejectedFillets);
            }
        }
        Mark("recognising");
        var recon = RecognitionStats.Compute(mesh, regions);

        double totalMeshArea = 0.0;
        double analyticArea = 0.0;
        int initialFacetedTriangles = 0;
        for (int id = 0; id < regions.Count; id++)
        {
            var r = regions[id];
            totalMeshArea += r.Area;
            if (r.Primitive is not FacetedPrimitive && r.Triangles.Length >= MinTrianglesForFittedFace)
                analyticArea += r.Area;
            else
                initialFacetedTriangles += r.Triangles.Length;
        }
        double analyticAreaShare = totalMeshArea > 0.0 ? analyticArea / totalMeshArea : 0.0;
        bool facetedFuseTriggered =
            (analyticAreaShare < 0.15 && initialFacetedTriangles > 15_000) ||
            initialFacetedTriangles > 50_000;
        bool usedFastFacetedFuse = facetedFuseTriggered;

        options.Progress?.Invoke("building", 0.55);
        var shapes = new List<TopoDS_Shape>(regions.Count);
        var facetedTriBuffer = new List<int>();
        var faceRecords = new List<FaceRecord>(regions.Count);
        var regionFaces = new List<TopoDS_Face>?[regions.Count];   // null => this region is faceted
        var triangleRegion = Enumerable.Repeat(-1, mesh.TriangleCount).ToArray();   // index into regions
        var triangleFace = Enumerable.Repeat(-1, mesh.TriangleCount).ToArray();     // id in faces.json

        // The reader's own warnings travel in ImportWarnings: they are about the input file (a unit
        // assumption changes every number downstream), and keeping the two lists apart is what stops
        // the CLI printing each one twice.
        var warnings = new List<string>();
        if (unitAdvisory is not null) warnings.Add(unitAdvisory.Message);
        if (alignmentNote is not null) warnings.Add(alignmentNote);
        if (hybridDelegationNote is not null) warnings.Add(hybridDelegationNote);

        // The RAG pass is a face PRODUCER, not a replacement: it either hands back faces for a
        // region or says nothing about it. Everything below is unchanged for regions it skips.
        // `options.RagTrim` is the ONLY gate, exactly as Segmenter is: off, ragPlan is null, every
        // branch below that reads it is dead, and the run issues the identical calls it issued before
        // the flag existed.
        var ragPlan = options.RagTrim && !facetedFuseTriggered
            ? Rag.RagBuilder.Build(mesh, topo, regions, tol, options.RagBudgetMilliseconds, cancellationToken)
            : null;
        if (ragPlan?.Describe() is { } ragNote) warnings.Add(ragNote);

        var health = MeshHealth.Measure(mesh, topo);
        if (health.NonManifoldEdges > 0)
            warnings.Add($"INPUT DEFECT: {health.NonManifoldEdges} edges are shared by more than two " +
                         "triangles (non-manifold). No sewing or surface fit can close a non-manifold " +
                         "shell - repair the input mesh; measured on Body35, which fails at 9 free " +
                         "edges however the body is sewn");
        else if (!health.IsWatertight)
            warnings.Add($"the mesh is not watertight: {health.OpenEdges} open edges - " +
                         "the export will carry those holes");
        else if (health.Bodies > 1)
            warnings.Add($"the mesh holds {health.Bodies} separate bodies");

        if (repair.Changed) warnings.Add(repair.Describe());

        int facetedTriangles = 0;
        int regionFallbacks = 0;      // regions that LOST an analytic face (build threw, or their body
                                      // would not sew). A region the classifier never made analytic did
                                      // not fall back, and neither did the all-or-nothing path - the
                                      // `faceted` count already shows that one.
        int blendStripsBridged = analyticFilletsBridged;
        bool closedFaces = false;     // a region used ClosedFaceBuilder: its patches must NOT be merged
                                      // back into one doubly-periodic face (measured: the merged face
                                      // writes an empty STEP)
        bool admittedOpenShell = false;   // the export is an open analytic shell, not a solid

        // A region that was never analytic, or one OCCT refuses to trim, becomes one face per triangle.
        void AddFaceted(int regionId, bool counted = true, bool queueGeometry = true)
        {
            var target = regions[regionId];
            regionFaces[regionId] = null;
            if (counted) regionFallbacks++;
            facetedTriangles += target.Triangles.Length;
            if (queueGeometry) facetedTriBuffer.AddRange(target.Triangles);

            // The documented schema gives a faceted face per mesh triangle.
            foreach (var t in target.Triangles)
            {
                int recordId = faceRecords.Count;
                triangleFace[t] = recordId;
                faceRecords.Add(new FaceRecord
                {
                    Id = recordId,
                    Category = "faceted",
                    Area = mesh.Area(t),
                    Center = new[] { mesh.Centroid(t).X, mesh.Centroid(t).Y, mesh.Centroid(t).Z },
                    Normal = new[] { mesh.Normal(t).X, mesh.Normal(t).Y, mesh.Normal(t).Z },
                    SourceTriangles = 1,
                    Surface = new Dictionary<string, object?> { ["kind"] = "faceted" }
                });
            }
        }

        for (int id = 0; id < regions.Count; id++)
            foreach (var t in regions[id].Triangles) triangleRegion[t] = id;

        SolidResult sewed;
        if (facetedFuseTriggered)
        {
            warnings.Add(string.Format(
                CultureInfo.InvariantCulture,
                "low analytic coverage ({0:F1}% area, {1:N0} faceted triangles); " +
                "skipped slow analytic trimming and iterative sewing to export a fast pre-stitched faceted B-Rep instead — " +
                "use Freeform mode (--mode freeform) for dense scanned or organic meshes",
                analyticAreaShare * 100.0,
                initialFacetedTriangles));

            for (int id = 0; id < regions.Count; id++)
                AddFaceted(id, counted: false);

            var fastShapes = FacetedBuilder.BuildShells(mesh, facetedTriBuffer, cancellationToken);
            cancellationToken.ThrowIfCancellationRequested();
            options.Progress?.Invoke("building", 0.74);
            Mark("building");

            options.Progress?.Invoke("sewing", 0.75);
            sewed = BuildFastFacetedSolid(fastShapes, cancellationToken);
            options.Progress?.Invoke("sewing", 0.85);
        }
        else
        {
        bool[] regionIsFaceted = regions
            .Select(r => r.Primitive is FacetedPrimitive || r.Triangles.Length < MinTrianglesForFittedFace)
            .ToArray();

        double lastBuildFrac = 0.55;
        long lastBuildTick = Stopwatch.GetTimestamp();
        void ReportBuildProgress(int completed)
        {
            if (options.Progress is null || regions.Count <= 0) return;
            double frac = 0.55 + 0.18 * completed / regions.Count;
            bool isLast = completed >= regions.Count;
            long now = Stopwatch.GetTimestamp();
            if (frac > lastBuildFrac &&
                (isLast || frac - lastBuildFrac >= 0.015 || (now - lastBuildTick) * 4 >= Stopwatch.Frequency))
            {
                lastBuildFrac = frac;
                lastBuildTick = now;
                options.Progress("building", frac);
            }
        }

        for (int id = 0; id < regions.Count; id++)
        {
            cancellationToken.ThrowIfCancellationRequested();

            var region = regions[id];

            if (region.Primitive is FacetedPrimitive)
            {
                AddFaceted(id, counted: false);
                ReportBuildProgress(id + 1);
                continue;
            }

            // A fitted face needs a boundary it can actually trim. A one-triangle region has a 3-point
            // loop, UvProjector closes it to 4, and the wire doubles back on itself - measured on
            // Body217-6 as area 3.371 from a 0.0166 triangle (203x) with 4 edges over 3 distinct
            // points. Such a face cannot sew at ANY tolerance (it is a self-overlapping patch, not a
            // displaced boundary) and one of them discarded 51 analytic faces for the whole body.
            // Facet these regions instead. `counted: false` matches the branch above: nothing was
            // lost, so region_fallbacks keeps counting only real losses.
            if (region.Triangles.Length < MinTrianglesForFittedFace)
            {
                AddFaceted(id, counted: false);
                ReportBuildProgress(id + 1);
                continue;
            }

            int faceId = faceRecords.Count;

            if (region.Primitive is BlendStripPrimitive)
            {
                try
                {
                    var blendFaces = FilletBridgeRecognizer.BuildBlendFaces(
                        mesh, topo, region, regions, tol, cancellationToken);
                    if (blendFaces.Count > 0)
                    {
                        shapes.AddRange(blendFaces);
                        regionFaces[id] = blendFaces;
                        foreach (int t in region.Triangles) triangleFace[t] = faceId;
                        faceRecords.Add(Record(faceId, region, mesh));
                        blendStripsBridged++;
                        ReportBuildProgress(id + 1);
                        continue;
                    }
                }
                catch (Exception ex) when (ex is not OperationCanceledException)
                {
                    warnings.Add($"blend strip region {id} fell back to faceted: {ex.Message}");
                }

                AddFaceted(id);
                ReportBuildProgress(id + 1);
                continue;
            }

            // Prefer the exact-intersection faces when the RAG pass produced them. `ragPlan` is null
            // unless the flag is on, so this branch is dead on a flag-off conversion.
            if (ragPlan is not null && ragPlan.Faces.TryGetValue(id, out var ragFaces))
            {
                int ragFaceId = faceRecords.Count;
                shapes.AddRange(ragFaces);
                regionFaces[id] = ragFaces;
                foreach (int t in region.Triangles) triangleFace[t] = ragFaceId;
                faceRecords.Add(Record(ragFaceId, region, mesh));
                ReportBuildProgress(id + 1);
                continue;
            }

            try
            {
                var loops = BoundaryLoops.ExtractWithCorners(
                    mesh, topo, region.Triangles, triangleRegion,
                    region.Primitive is PlanePrimitive ? regionIsFaceted : null);
                var sampleTri = region.Triangles.OrderByDescending(mesh.Area).First();
                var samplePoint = mesh.Centroid(sampleTri);
                var sampleNormal = mesh.Normal(sampleTri);
                var surface = loops.Count == 0
                    ? SurfaceFactory.Create(region.Primitive)
                    : SurfaceFactory.Create(region.Primitive, sampleNormal);

                List<TopoDS_Face> built;

                if (loops.Count == 0)
                {
                    // A CLOSED torus or sphere body has no boundary at all. FaceBuilder throws "face
                    // has no boundary" for it, and the old path then faceted the whole body. The
                    // measured repair is the region's own uv bounding box, split once per periodic
                    // direction: one natural-bounds face sews to zero shells, any 2-way split sews to
                    // a valid solid with the exact volume.
                    built = ClosedFaceBuilder.Build(region.Primitive, surface, mesh, region.Triangles,
                                                     tol, samplePoint, sampleNormal);
                    closedFaces = true;
                }
                else
                {
                    var uv = new List<(double U, double V)[]>(loops.Count);
                    var forcedCorners = new List<bool[]>(loops.Count);
                    foreach (var loop in loops)
                    {
                        cancellationToken.ThrowIfCancellationRequested();
                        var pts = loop.Vertices.Select(i => mesh.Vertices[i]).ToArray();
                        var projected = UvProjector.Project(surface, pts, cancellationToken);
                        uv.Add(projected);

                        // UvProjector appends the closing copy of vertex 0 at [^1].
                        var fc = new bool[projected.Length];
                        Array.Copy(loop.Corners, fc, Math.Min(loop.Corners.Length, fc.Length));
                        if (fc.Length > 0 && loop.Corners.Length > 0) fc[^1] = loop.Corners[0];
                        forcedCorners.Add(fc);
                    }

                    var uvTol = UvProjector.UvTolerance(region.Primitive, tol, MeanRadius(mesh, region));
                    if (region.Primitive is PlanePrimitive && uv.Count > 0)
                    {
                        double u0 = double.MaxValue, u1 = double.MinValue;
                        double v0 = double.MaxValue, v1 = double.MinValue;
                        foreach (var l in uv)
                            foreach (var p in l)
                            {
                                if (p.U < u0) u0 = p.U; if (p.U > u1) u1 = p.U;
                                if (p.V < v0) v0 = p.V; if (p.V > v1) v1 = p.V;
                            }
                        double uvDiag = Math.Sqrt((u1 - u0) * (u1 - u0) + (v1 - v0) * (v1 - v0));
                        uvTol = Math.Min(uvTol, Math.Max(2e-4 * uvDiag, 1e-7));
                    }
                    built = FaceBuilder.Build(surface, region.Primitive, uv, uvTol, samplePoint, sampleNormal,
                                              forcedCorners);
                    double builtArea = built.Sum(f => f.Area());
                    if (!RegionAreaIsSane(builtArea, region.Area))
                        throw new InvalidOperationException(string.Create(
                            CultureInfo.InvariantCulture,
                            $"fitted face area {builtArea:F3} exceeded 4x region mesh area {region.Area:F3}"));
                }

                shapes.AddRange(built);
                regionFaces[id] = built;

                foreach (var t in region.Triangles) triangleFace[t] = faceId;
                faceRecords.Add(Record(faceId, region, mesh));
            }
            catch (Exception ex) when (ex is not OperationCanceledException)
            {
                // A region the fit believes in can still be untrimmable: an open boundary, a
                // degenerate loop, a projection that lands off the surface, a trim OCCT refuses.
                // Text meshes are full of them, and the exception type differs per failure mode, so
                // the whole family degrades to facets rather than failing the part. Cancellation is
                // the one thing that must not be swallowed.
                warnings.Add($"region {id} fell back to faceted: {ex.Message}");
                AddFaceted(id);
            }

            ReportBuildProgress(id + 1);
        }

        if (facetedTriBuffer.Count > 0)
            shapes.AddRange(FacetedBuilder.BuildShells(mesh, facetedTriBuffer, cancellationToken));

        cancellationToken.ThrowIfCancellationRequested();
        if (lastBuildFrac < 0.74)
            options.Progress?.Invoke("building", 0.74);

        Mark("building");
        options.Progress?.Invoke("sewing", 0.75);
        // A body of exact-intersection faces is coincident at the seams by construction, so it
        // closes at Precision::Confusion. A body of mesh-boundary faces still needs the tolerance
        // its fit residual demands. Measured: 1e-7 closes the former; 1e-3 is what the latter needs.
        //
        // The condition is ALL analytic regions assembled, not merely one: a body that is part exact
        // and part mesh-boundary cannot close at 1e-7, because the mesh faces are trimmed to their
        // fit residual (up to 0.017 on a 64-segment washer) and can never meet an exact band that
        // tightly. Measured on WriteWasher(30,10,10,64): 1 of 3 regions assembles, `> 0` picks 1e-7,
        // and the body sews to 136 free edges and falls back to fully faceted - DeliveredCoverage
        // 0.75 -> 0.00, i.e. the flag made the part worse, which its whole contract forbids.
        var ragBody = ragPlan is not null && ragPlan.AssembledRegions > 0
                      && ragPlan.AssembledRegions == ragPlan.AnalyticRegions;
        var sewTol = ragBody
            ? Rag.RagBuilder.SewTolerance
            : Math.Max(2 * tol, 1e-7);

        SolidResult RebuildAllFaceted(bool resetFallbacks)
        {
            shapes.Clear();
            facetedTriBuffer.Clear();
            faceRecords.Clear();
            triangleFace = Enumerable.Repeat(-1, mesh.TriangleCount).ToArray();
            facetedTriangles = 0;
            if (resetFallbacks) regionFallbacks = 0;

            for (int i = 0; i < regions.Count; i++) AddFaceted(i, counted: false);
            if (facetedTriBuffer.Count > 0)
                shapes.AddRange(FacetedBuilder.BuildShells(mesh, facetedTriBuffer, cancellationToken));

            options.Progress?.Invoke("sewing", 0.85);
            if (facetedTriBuffer.Count > 50_000)
            {
                usedFastFacetedFuse = true;
                return BuildFastFacetedSolid(shapes, cancellationToken);
            }
            return SolidBuilder.SewRobust(shapes, sewTol, unify: !closedFaces, cancellationToken: cancellationToken);
        }

        if (facetedTriangles == mesh.TriangleCount && facetedTriBuffer.Count > 50_000)
        {
            usedFastFacetedFuse = true;
            sewed = BuildFastFacetedSolid(shapes, cancellationToken);
        }
        else
        {
            sewed = SolidBuilder.SewRobust(shapes, sewTol, unify: !closedFaces, cancellationToken: cancellationToken);
        }

        if (!sewed.IsValid)
        {
            // Per body, not per part. clamp.stl is four separate bodies; faceting all of them because one
            // will not close throws away the analytic faces of the other three. A component that will not
            // sew is replaced by its own exact triangles and the ones that closed keep their faces. This
            // is only sound between bodies - a crack inside one body cannot be faceted away - so when
            // every component fails the code falls through to the exact faceted solid below.
            var components = RegionComponents.Group(mesh, topo, regions);
            var keepAnalytic = new bool[regions.Count];
            bool anyKept = false, anyDropped = false;

            if (components.Count > 1)
            {
                foreach (var component in components)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var componentFaces = new List<TopoDS_Face>();
                    foreach (int r in component)
                        if (regionFaces[r] is { } builtFaces) componentFaces.AddRange(builtFaces);

                    bool ok = componentFaces.Count > 0 && SolidBuilder.SewRobust(componentFaces, sewTol, unify: false, cancellationToken: cancellationToken).IsValid;
                    foreach (int r in component) keepAnalytic[r] = ok;
                    if (ok) anyKept = true; else anyDropped = true;
                }
            }

            bool perBodyRebuilt = false;

            if (anyKept && anyDropped)
            {
                shapes.Clear();
                facetedTriBuffer.Clear();
                faceRecords.Clear();
                triangleFace = Enumerable.Repeat(-1, mesh.TriangleCount).ToArray();
                facetedTriangles = 0;
                regionFallbacks = 0;

                for (int r = 0; r < regions.Count; r++)
                {
                    if (keepAnalytic[r] && regionFaces[r] is { } kept)
                    {
                        int faceId = faceRecords.Count;
                        shapes.AddRange(kept);
                        foreach (var t in regions[r].Triangles) triangleFace[t] = faceId;
                        faceRecords.Add(Record(faceId, regions[r], mesh));
                    }
                    else
                    {
                        warnings.Add($"region {r} fell back to faceted: its body did not sew");
                        AddFaceted(r, counted: regionFaces[r] is not null);
                    }
                }
                if (facetedTriBuffer.Count > 0)
                    shapes.AddRange(FacetedBuilder.BuildShells(mesh, facetedTriBuffer, cancellationToken));

                options.Progress?.Invoke("sewing", 0.85);
                sewed = SolidBuilder.SewRobust(shapes, sewTol, unify: !closedFaces, cancellationToken: cancellationToken);
                perBodyRebuilt = true;
            }

            // A body rebuilt per component that CLOSED is kept even when BRepCheck still objects. The
            // defect sits inside a fully faceted component - the exact faceted fallback below reproduces
            // the same closed-but-invalid compound on the same part (measured on IKI P1: 7 of 8 solids
            // valid, the faceted one not) - so re-faceting cannot repair it, it only throws away the
            // analytic faces the degradation just saved. An OPEN body is still replaced: a sew that did
            // not close is exactly what facets do close. `perBodyRebuilt` keeps this relaxation off the
            // single-body path, where a closed-but-invalid analytic shell must still fall back.
            if (!sewed.IsValid && (!perBodyRebuilt || sewed.FreeEdges > 0))
            {
                bool clusterSalvageHandled = false;
                if (options.EnableClusterSalvage && sewed.FreeEdges > 0)
                {
                    var clusterRes = ClusterSalvage.TrySalvage(
                        sewed, mesh, regions, regionFaces, sewTol, closedFaces,
                        options.RequireClosedSolid, FreeEdgeRegions, cancellationToken);
                    if (clusterRes is not null)
                    {
                        var blamedCluster = clusterRes.BlamedRegions;
                        facetedTriBuffer.Clear();
                        faceRecords.Clear();
                        triangleFace = Enumerable.Repeat(-1, mesh.TriangleCount).ToArray();
                        facetedTriangles = 0;
                        regionFallbacks = 0;

                        for (int r = 0; r < regions.Count; r++)
                        {
                            if (!blamedCluster.Contains(r) && regionFaces[r] is { })
                            {
                                int faceId = faceRecords.Count;
                                foreach (var t in regions[r].Triangles) triangleFace[t] = faceId;
                                faceRecords.Add(Record(faceId, regions[r], mesh));
                            }
                            else
                            {
                                AddFaceted(r, counted: false, queueGeometry: false);
                            }
                        }

                        options.Progress?.Invoke("sewing", 0.85);
                        sewed = clusterRes.Sewed;
                        perBodyRebuilt = true;
                        admittedOpenShell = clusterRes.AdmittedOpenShell;
                        clusterSalvageHandled = true;

                        bool usableCluster = !clusterRes.AdmittedOpenShell && sewed.IsValid && sewed.FreeEdges == 0;
                        warnings.Add(usableCluster
                            ? $"kept {regions.Count - blamedCluster.Count} analytic regions; " +
                              $"{blamedCluster.Count} faceted via cluster salvage where the seam did not close"
                            : admittedOpenShell
                                ? $"exported an OPEN analytic shell: kept {regions.Count - blamedCluster.Count} " +
                                  $"analytic regions, {blamedCluster.Count} faceted, {sewed.FreeEdges} free " +
                                  "edges remain (watertight=false); pass --strict-solid to require a " +
                                  "closed solid"
                                : $"kept {regions.Count - blamedCluster.Count} analytic regions; " +
                                  $"{blamedCluster.Count} faceted via cluster salvage where the seam did not close");
                    }
                }

                // Before discarding the whole analytic body, try to keep the faces that never took part
                // in a bad seam and facet only the regions that own a free edge. The per-component
                // salvage above cannot help a single-body part (clamp_body0 is one component whose sew
                // is invalid, so anyKept&&anyDropped never opens), and the naive fallback below facets
                // every region of every body. A crack inside one body still cannot be faceted away, so
                // this remains all-or-nothing per REGION and the survivor is only kept when it is a
                // valid closed solid - a partial body that does not close is worse than the exact
                // facets, which always do.
                var blamed = clusterSalvageHandled
                    ? new HashSet<int>()
                    : FreeEdgeRegions(sewed, regions, mesh, sewTol, cancellationToken);
                if (!clusterSalvageHandled && blamed.Count == 0 && sewed.FreeEdges == 0)
                    blamed = InvalidFaceRegions(sewed, regions, regionFaces, mesh, sewTol, cancellationToken);
                if (blamed.Count > 0 && blamed.Count < regions.Count)
                {
                    var salvaged = new List<TopoDS_Shape>();
                    var salvagedTris = new List<int>();
                    for (int r = 0; r < regions.Count; r++)
                        if (!blamed.Contains(r) && regionFaces[r] is { } keptFaces) salvaged.AddRange(keptFaces);
                        else salvagedTris.AddRange(regions[r].Triangles);
                    if (salvagedTris.Count > 0)
                        salvaged.AddRange(FacetedBuilder.BuildShells(mesh, salvagedTris, cancellationToken));

                    var attempt = SolidBuilder.SewRobust(salvaged, sewTol, unify: !closedFaces, cancellationToken: cancellationToken);

                    // The salvage is a real improvement even when it does not close: it keeps 72.6 %
                    // of Body11's surface analytic against 0 % for the all-faceted fallback. It is
                    // accepted when it reduced the free edges and the caller has not demanded a
                    // closed solid; otherwise the old all-or-nothing rule stands, because an open
                    // body used to be strictly worse than exact facets.
                    //
                    // The AREA SANITY GUARD is what makes "improvement" mean something. Free-edge
                    // count alone cannot see the failure that matters: a body can close its seams and
                    // still be made of faces that are individually wrong. Measured on Body11-1 - the
                    // admitted body had 7,811.91 of surface against a mesh ground truth of 1,360.06
                    // (5.74x), with ONE face at 1,869.06, larger than the whole part. Admitting that
                    // ships editable geometry that is worse than facets: it looks analytic, measures
                    // 71 % "delivered", and is dimensionally meaningless. Fitted faces re-parameterise
                    // the same surface as the mesh, so a sound body's area tracks the mesh area; a
                    // faceted region contributes exactly its triangle area. 1.5x is generous for fit
                    // slop and still catches the 5.74x case by a wide margin.
                    double meshAreaTruth = 0;
                    for (int t = 0; t < mesh.TriangleCount; t++) meshAreaTruth += mesh.Area(t);
                    double attemptArea = SurfaceArea(attempt.Shape);
                    bool areaSane = AreaIsSane(attemptArea, meshAreaTruth);

                    bool improved = attempt.FreeEdges < sewed.FreeEdges || attempt.IsValid;
                    bool usable = attempt.IsValid && attempt.FreeEdges == 0;
                    bool admitOpen = improved && attempt.FreeEdges > 0 && areaSane && !options.RequireClosedSolid;

                    if (usable || admitOpen)
                    {
                        shapes = salvaged;
                        facetedTriBuffer.Clear();
                        faceRecords.Clear();
                        triangleFace = Enumerable.Repeat(-1, mesh.TriangleCount).ToArray();
                        facetedTriangles = 0;
                        regionFallbacks = 0;

                        for (int r = 0; r < regions.Count; r++)
                        {
                            if (!blamed.Contains(r) && regionFaces[r] is { })
                            {
                                int faceId = faceRecords.Count;
                                foreach (var t in regions[r].Triangles) triangleFace[t] = faceId;
                                faceRecords.Add(Record(faceId, regions[r], mesh));
                            }
                            else
                            {
                                AddFaceted(r, counted: false, queueGeometry: false);
                            }
                        }

                        options.Progress?.Invoke("sewing", 0.85);
                        sewed = attempt;
                        perBodyRebuilt = true;

                        // The re-sew decides whether the claim survives. Reported AFTER it, because the
                        // earlier warning was written before knowing: on the R2Drum fixture the salvage
                        // sews to 128 free edges, the all-faceted fallback then runs and produces a
                        // perfectly VALID closed solid, and announcing "exported an open analytic shell"
                        // for that body both contradicted the fallback's own message and marked a good
                        // faceted solid as not-a-solid (exit 5 instead of 0).
                        bool finalOpen = !usable && sewed.FreeEdges > 0;
                        admittedOpenShell = finalOpen;

                        warnings.Add(usable
                            ? $"kept {regions.Count - blamed.Count} analytic regions; " +
                              $"{blamed.Count} faceted where the seam did not close"
                            : finalOpen
                                ? $"exported an OPEN analytic shell: kept {regions.Count - blamed.Count} " +
                                  $"analytic regions, {blamed.Count} faceted, {sewed.FreeEdges} free " +
                                  "edges remain (watertight=false); pass --strict-solid to require a " +
                                  "closed solid"
                                : $"kept {regions.Count - blamed.Count} analytic regions; " +
                                  $"{blamed.Count} faceted where the seam did not close");
                    }
                }

                // An admitted open shell is the FINAL answer: this fallback exists to replace a body
                // that is worse than exact facets, and the salvage above has already established that
                // this one is better. Re-faceting here would ship 100 % facets while the result and the
                // export both still describe an open analytic shell - the one outcome the whole change
                // must never produce.
                if (!admittedOpenShell && !sewed.IsValid && (!perBodyRebuilt || sewed.FreeEdges > 0))
                {
                    warnings.Add(health.NonManifoldEdges > 0
                        ? $"input mesh is non-manifold ({health.NonManifoldEdges} non-manifold edges, " +
                          $"{sewed.FreeEdges} free edges); exported the exact faceted triangles instead"
                        : sewed.FreeEdges > 0
                            ? $"analytic faces could not be sewn ({sewed.FreeEdges} free edges); " +
                              "exported the exact faceted solid instead"
                            : "the analytic body did not pass the solid check; " +
                              "exported the exact faceted solid instead");

                    sewed = RebuildAllFaceted(resetFallbacks: false);
                }
            }
        }
        }

        cancellationToken.ThrowIfCancellationRequested();

        Mark("sewing");
        var stepPath = Path.Combine(work, "part.step");
        if (admittedOpenShell)
        {
            // A shell model, not a solid: writing the raw shape would claim MANIFOLD_SOLID_BREP.
            StepExporter.WriteSurfaceModel(
                FacesOf(sewed.Shape), stepPath, options.StepSchema);
        }
        else
        {
            StepExporter.Write(sewed.Shape, stepPath, options.StepSchema);
        }

        var igesPath = Path.Combine(work, "part.igs");
        if (options.WriteIges)
            IgesExporter.Write(sewed.Shape, igesPath);

        // The face cap keeps the happy path fast; it must never decide a verdict. A body that just
        // failed the in-memory check is exactly the case where the file has to be read back.
        bool bodyValid = sewed.IsValid;
        bool overTheLimit = sewed.Faces > options.VerifyFaceLimit;
        bool openFacetedFuse = usedFastFacetedFuse && sewed.FreeEdges > 0;

        Mark("writing");
        var artifact = !options.VerifyArtifacts
            ? ArtifactCheck.Skipped("artifact verification is switched off")
            : openFacetedFuse && overTheLimit && bodyValid
                ? ArtifactCheck.Skipped(
                    $"{sewed.Faces} faces is above the {options.VerifyFaceLimit}-face verification limit")
                : VerifyWrittenArtifact(options, admittedOpenShell || openFacetedFuse, stepPath, sewed, bodyValid, overTheLimit);

        if (admittedOpenShell && artifact.Status == Export.ArtifactStatus.Mismatch)
        {
            warnings.RemoveAll(w => w.StartsWith("exported an OPEN analytic shell:", StringComparison.Ordinal));
            warnings.Add($"open analytic shell failed STEP verification ({artifact.Detail}); exported the exact faceted solid instead");

            admittedOpenShell = false;
            shapes.Clear();
            facetedTriBuffer.Clear();
            faceRecords.Clear();
            triangleFace = Enumerable.Repeat(-1, mesh.TriangleCount).ToArray();
            facetedTriangles = 0;
            regionFallbacks = 0;

            for (int i = 0; i < regions.Count; i++) AddFaceted(i, counted: false);
            if (facetedTriBuffer.Count > 0)
                shapes.AddRange(FacetedBuilder.BuildShells(mesh, facetedTriBuffer, cancellationToken));

            var fallbackSewTol = Math.Max(2 * tol, 1e-7);
            options.Progress?.Invoke("sewing", 0.85);
            if (facetedTriBuffer.Count > 50_000)
            {
                usedFastFacetedFuse = true;
                sewed = BuildFastFacetedSolid(shapes, cancellationToken);
            }
            else
            {
                sewed = SolidBuilder.SewRobust(shapes, fallbackSewTol, unify: !closedFaces, cancellationToken: cancellationToken);
            }
            StepExporter.Write(sewed.Shape, stepPath, options.StepSchema);
            if (options.WriteIges)
                IgesExporter.Write(sewed.Shape, igesPath);

            bodyValid = sewed.IsValid;
            overTheLimit = sewed.Faces > options.VerifyFaceLimit;
            openFacetedFuse = usedFastFacetedFuse && sewed.FreeEdges > 0;
            artifact = !options.VerifyArtifacts
                ? ArtifactCheck.Skipped("artifact verification is switched off")
                : openFacetedFuse && overTheLimit && bodyValid
                    ? ArtifactCheck.Skipped(
                        $"{sewed.Faces} faces is above the {options.VerifyFaceLimit}-face verification limit")
                    : VerifyWrittenArtifact(options, admittedOpenShell || openFacetedFuse, stepPath, sewed, bodyValid, overTheLimit);
        }

        if (artifact.Status == Export.ArtifactStatus.Mismatch)
            warnings.Add($"the written STEP does not match the converted body: {artifact.Detail}");

        // `closed` describes the CONVERSION, not the geometry: it is false when an open shell was
        // admitted, when the fast faceted fuse produced an open compound, or when the caller
        // explicitly demanded a closed solid (--strict-solid) and the resulting body is open or
        // contains zero solids. Leaving RequireClosedSolid=false untouched preserves the legacy
        // single-region faceted fallback contract pinned by OpenShellPipelineTests.
        bool strictOpenViolation = options.RequireClosedSolid &&
            (sewed.FreeEdges > 0
                ? !SolidBuilder.IsClosedManifoldSolid(sewed.Shape)
                : (artifact.Status == Export.ArtifactStatus.Verified
                    ? artifact.Solids <= 0
                    : CountSolids(sewed.Shape) <= 0));

        var verdict = SolidVerdict.Decide(bodyValid, artifact,
                                          closed: !(admittedOpenShell || openFacetedFuse || strictOpenViolation),
                                          freeEdges: sewed.FreeEdges,
                                          requireClosedSolid: options.RequireClosedSolid);
        if (verdict.Note is not null) warnings.Add(verdict.Note);

        if (sewed.FreeEdges > 0 && !admittedOpenShell)
            warnings.Insert(0, $"{sewed.FreeEdges} free edges after sewing");

        Mark("verifying");
        options.Progress?.Invoke("validating", 0.90);
        DeviationStats deviationStats;
        if (usedFastFacetedFuse)
        {
            // Every face of the fast pre-stitched faceted B-Rep is built from the exact input mesh
            // triangles (zero geometric approximation), so signed deviation is identically zero.
            deviationStats = new DeviationStats(
                MinSigned: 0.0,
                MaxSigned: 0.0,
                MaxAbs: 0.0,
                MeanAbs: 0.0,
                Rms: 0.0,
                P50: 0.0,
                P95: 0.0,
                P99: 0.0,
                WithinToleranceShare: 1.0,
                ToleranceMm: tol,
                SampleCount: mesh.Vertices.Length);
        }
        else
        {
            var regionShippedAsAnalytic = new bool[regions.Count];
            for (int r = 0; r < regions.Count; r++) regionShippedAsAnalytic[r] = regionFaces[r] is not null;
            deviationStats = DeviationChecker.ComputeStats(mesh, regions, triangleRegion, sewed.Shape, tol, regionShippedAsAnalytic, cancellationToken);
        }
        var deviation = deviationStats.MaxAbs;

        // The last checkpoint: validation takes seconds on a dense mesh, and a cancel that lands
        // inside it must not still hand back a finished result.
        cancellationToken.ThrowIfCancellationRequested();

        if (decimationFrom > 0 && decimationDeviation > 2)
            warnings.Insert(0, string.Create(CultureInfo.InvariantCulture,
                $"the mesh was decimated {decimationFrom} -> {mesh.TriangleCount} triangles and the reduction moved the surface by {decimationDeviation:0.##}x the fit tolerance - detail was erased; lower DecimateTarget if the fits suffer"));

        // What the export actually kept. faceRecords is final by now: both fallback paths rebuilt it
        // (:277, :319) and every mesh triangle sits in exactly one record, so the summed areas ARE
        // the body's surface area. No new data is needed for this: FaceRecord already carries Area
        // and SourceTriangles, populated by Record() (Area = region.Area, SourceTriangles =
        // region.Triangles.Length) and by AddFaceted (mesh.Area(t), SourceTriangles = 1).
        double meshArea = faceRecords.Sum(f => f.Area);
        double usableArea = faceRecords.Where(f => f.SourceTriangles >= UsableFaceTriangles)
                                       .Sum(f => f.Area);
        double usableFaceShare = meshArea <= 0 ? 0 : usableArea / meshArea;

        int nurbsRecordCount = faceRecords.Count(f => f.Category == "nurbs");
        int planeRecordCount = faceRecords.Count(f => f.Category == "plane");
        int cylRecordCount = faceRecords.Count(f => f.Category == "cylinder");
        int coneRecordCount = faceRecords.Count(f => f.Category == "cone");
        int torusRecordCount = faceRecords.Count(f => f.Category == "torus");
        int sphereRecordCount = faceRecords.Count(f => f.Category == "sphere");
        int analyticRecordCount = planeRecordCount + cylRecordCount + coneRecordCount + torusRecordCount + sphereRecordCount;
        int effectiveBlendBridged = facetedTriangles == mesh.TriangleCount ? 0 : blendStripsBridged;

        var doc = new FacesDocument
        {
            Tolerance = tol,
            Kind = facetedTriangles == mesh.TriangleCount ? "faceted_fallback" : "prismatic",
            TriangleFace = triangleFace,
            Faces = faceRecords,
            Summary = new Summary
            {
                Faces = sewed.Faces,
                Triangles = mesh.TriangleCount,
                Planes = planeRecordCount,
                Cylinders = cylRecordCount,
                Cones = coneRecordCount,
                Toruses = torusRecordCount,
                Spheres = sphereRecordCount,
                Nurbs = nurbsRecordCount,
                FacetedTriangles = facetedTriangles,
                ReconCoverage = recon.Coverage,
                RegionFallbacks = regionFallbacks,
                Edges = CountEdges(sewed.Shape),
                UsableFaceShare = usableFaceShare,
                DecimateFromTriangles = decimationFrom,
                DecimateDeviation = decimationDeviation
            }
        };
        var facesPath = Path.Combine(work, "part-faces.json");
        File.WriteAllText(facesPath, System.Text.Json.JsonSerializer.Serialize(doc,
            new System.Text.Json.JsonSerializerOptions { WriteIndented = true }));

        string? previewPath = Path.Combine(work, "part-preview.bin");
        try
        {
            if (usedFastFacetedFuse)
            {
                var fastPreview = BuildFastFacetedPreview(mesh, topo, tol, cancellationToken);
                PreviewMeshCodec.Write(previewPath, fastPreview);
            }
            else
            {
                PreviewMeshWriter.WriteFromShape(sewed.Shape, previewPath, diag, mesh, tol, cancellationToken);
            }
        }
        catch (Exception ex) when (ex is not OperationCanceledException)
        {
            previewPath = null;
        }

        IReadOnlyList<string> crossSectionPaths = Array.Empty<string>();
        if (!string.IsNullOrWhiteSpace(options.CrossSectionsDirectory))
        {
            cancellationToken.ThrowIfCancellationRequested();
            try
            {
                string baseName = Path.GetFileNameWithoutExtension(stlPath);
                var secRes = CrossSectionExporter.ExportAll(
                    sewed.Shape,
                    options.CrossSectionsDirectory,
                    string.IsNullOrWhiteSpace(baseName) ? "section" : baseName,
                    cancellationToken: cancellationToken);
                crossSectionPaths = secRes.WrittenFiles;
            }
            catch (Exception ex) when (ex is not OperationCanceledException)
            {
                warnings.Add($"2D cross-section export failed: {ex.Message}");
            }
        }
        GC.KeepAlive(sewed.Shape);

        Mark("validating");
        var timings = new Dictionary<string, double>();
        double previousMark = 0;
        foreach (var (stage, at) in marks)
        {
            timings[stage] = Math.Round(at - previousMark, 3);
            previousMark = at;
        }
        timings["total"] = Math.Round(sw.Elapsed.TotalSeconds, 3);

        string stepSchemaString = options.StepSchema.ToOcctSchemaString();

        File.WriteAllText(Path.Combine(work, "report.json"),
            System.Text.Json.JsonSerializer.Serialize(new ConversionReport
            {
                ResultKind = doc.Kind,
                OutputFaces = sewed.Faces,
                SurfaceTypes = new Dictionary<string, int>
                {
                    ["PLANE"] = doc.Summary.Planes,
                    ["CYLINDER"] = doc.Summary.Cylinders,
                    ["CONE"] = doc.Summary.Cones,
                    ["TORUS"] = doc.Summary.Toruses,
                    ["SPHERE"] = doc.Summary.Spheres,
                    ["NURBS"] = doc.Summary.Nurbs
                },
                FacetedTriangles = facetedTriangles,
                Triangles = mesh.TriangleCount,
                FitTolerance = tol,
                SurfaceDeviation = deviation,
                DeviationRms = deviationStats.SampleCount > 0 ? deviationStats.Rms : null,
                DeviationP50 = deviationStats.SampleCount > 0 ? deviationStats.P50 : null,
                DeviationP95 = deviationStats.SampleCount > 0 ? deviationStats.P95 : null,
                DeviationP99 = deviationStats.SampleCount > 0 ? deviationStats.P99 : null,
                DeviationMinSigned = deviationStats.SampleCount > 0 ? deviationStats.MinSigned : null,
                DeviationMaxSigned = deviationStats.SampleCount > 0 ? deviationStats.MaxSigned : null,
                WithinToleranceShare = deviationStats.SampleCount > 0 ? deviationStats.WithinToleranceShare : null,
                DecimateFromTriangles = decimationFrom,
                DecimateDeviation = decimationDeviation,
                ReconCoverage = recon.Coverage,
                UsableFaceShare = usableFaceShare,
                RegionFallbacks = regionFallbacks,
                Warnings = warnings.Concat(read.Warnings).ToList(),
                ArtifactStatus = artifact.Status.ToString(),
                ArtifactDetail = artifact.Detail,
                StepSchema = stepSchemaString,
                Alignment = alignmentApplied,
                UnitAdvisory = unitAdvisory?.Message,
                ScanAware = scanPrep.Applied,
                EstimatedNoiseMm = dnaProfile?.EstimatedNoiseMm,
                EstimatedAnalyticShare = dnaProfile?.EstimatedAnalyticShare,
                BlendStripsBridged = effectiveBlendBridged,
                Repair = new Dictionary<string, int>
                {
                    ["degenerate_dropped"] = repair.DegenerateDropped,
                    ["duplicates_dropped"] = repair.DuplicatesDropped,
                    ["flipped"] = repair.Flipped,
                    ["holes_filled"] = repair.HolesFilled,
                    ["hole_edges"] = repair.HoleEdges,
                    ["non_manifold_edges"] = repair.NonManifoldEdges
                },
                Timings = timings,
                ElapsedSeconds = sw.Elapsed.TotalSeconds
            }, new System.Text.Json.JsonSerializerOptions { WriteIndented = true }));

        sw.Stop();

        string? htmlReportPath = !string.IsNullOrWhiteSpace(options.HtmlReportPath)
            ? options.HtmlReportPath
            : null;
        bool isOpenOutput = admittedOpenShell || openFacetedFuse;

        var result = new ConversionResult
        {
            StepPath = stepPath,
            IgesPath = options.WriteIges ? igesPath : "",
            FacesPath = facesPath,
            PreviewPath = previewPath,
            FaceCount = sewed.Faces,
            SolidCount = sewed.Shells,
            IsValidSolid = verdict.Valid && !isOpenOutput,
            IsOpenShell = isOpenOutput,
            FreeEdges = sewed.FreeEdges,
            Accepted = verdict.Valid,
            Timings = timings,
            Volume = sewed.Volume,
            SurfaceDeviation = deviation,
            MedianDeviation = deviationStats.P50,
            P95Deviation = deviationStats.P95,
            Deviation = deviationStats,
            FitTolerance = tol,
            ElapsedSeconds = sw.Elapsed.TotalSeconds,
            FacetedTriangles = facetedTriangles,
            ReconCoverage = recon.Coverage,
            UsableFaceShare = usableFaceShare,
            RegionFallbacks = regionFallbacks,
            Edges = doc.Summary.Edges,
            TriangleCount = mesh.TriangleCount,
            Kind = doc.Kind,
            Artifact = artifact,
            Repair = repair,
            DecimateFromTriangles = decimationFrom,
            DecimateDeviation = decimationDeviation,
            SourceFormat = read.Format,
            UnitNote = read.UnitNote,
            AppliedScale = read.AppliedScale,
            ImportWarnings = read.Warnings,
            StepSchema = stepSchemaString,
            AlignmentApplied = alignmentApplied,
            AlignmentMatrix4x4 = alignmentMatrix,
            UnitAdvisoryWarning = unitAdvisory?.Message,
            CrossSectionPaths = crossSectionPaths,
            HtmlReportPath = htmlReportPath,
            ScanAwareApplied = scanPrep.Applied,
            EstimatedNoiseMm = dnaProfile?.EstimatedNoiseMm,
            EstimatedAnalyticShare = dnaProfile?.EstimatedAnalyticShare,
            AnalyticFaceCount = analyticRecordCount,
            NurbsFaceCount = nurbsRecordCount,
            BlendStripsBridged = effectiveBlendBridged,
            Warnings = warnings
        };

        if (htmlReportPath is not null)
        {
            cancellationToken.ThrowIfCancellationRequested();
            MetrologyReportWriter.WriteReport(result, htmlReportPath, Path.GetFileName(stlPath), facesPath);
        }

        return result;
    }

    /// <summary>Farthest sampled distance from one mesh's surface to the other's, in model units.
    /// Stride skips triangles: a collapse anywhere still shows up in the max, and 386 k triangles at
    /// stride 16 is 24 k lookups instead of 386 k. This is the "did the decimation erase detail"
    /// number, and it is why the reduction is reported rather than assumed harmless.</summary>
    private static double MeshDeviation(MeshData from, MeshData to, int stride, CancellationToken cancellationToken = default)
    {
        var grid = new TriangleGrid(to);
        double worst = 0;
        for (int t = 0; t < from.TriangleCount; t += stride)
        {
            if ((t & 255) == 0) cancellationToken.ThrowIfCancellationRequested();
            foreach (var p in new[] { from.V0(t), from.V1(t), from.V2(t), from.Centroid(t) })
                worst = Math.Max(worst, grid.DistanceToSurface(p));
        }
        return worst;
    }

    private static double SoupDiagonal(TriangleSoup soup)
    {
        if (soup.Points.Length == 0) return 1;
        var min = new Vec3(double.MaxValue, double.MaxValue, double.MaxValue);
        var max = new Vec3(double.MinValue, double.MinValue, double.MinValue);
        bool anyFinite = false;
        foreach (var p in soup.Points)
        {
            if (!p.IsFinite) continue;
            anyFinite = true;
            min = new Vec3(Math.Min(min.X, p.X), Math.Min(min.Y, p.Y), Math.Min(min.Z, p.Z));
            max = new Vec3(Math.Max(max.X, p.X), Math.Max(max.Y, p.Y), Math.Max(max.Z, p.Z));
        }
        if (!anyFinite) return 1;
        double diag = (max - min).Length;
        return double.IsFinite(diag) ? Math.Max(diag, 1e-9) : 1;
    }

    /// <summary>The regions whose faces own a free edge after sewing - i.e. the ones a per-region
    /// salvage must re-facet. Attribution is by EDGE GEOMETRY, not by identity or area:
    /// BRepBuilderAPI_Sewing copies faces, so IsSame against the pre-sew face does not survive it
    /// (measured), and this wrapper's BRepGProp.SurfaceProperties binds to LinearProperties and
    /// returns the PERIMETER rather than the area (BRepTests records the same trap), so an area map
    /// would silently blame the wrong faces. Endpoint distance needs neither properties nor a
    /// Bnd_Box probe, so it cannot raise the native AccessViolationException those can.
    /// </summary>
    public static HashSet<int> FreeEdgeRegions(SolidResult sewed, IReadOnlyList<ClassifiedRegion> regions,
                                               MeshData mesh, double sewTol,
                                               CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var blamed = new HashSet<int>();

        // Region grid: every unique mesh vertex a region owns, bucketed on cells of one sew
        // tolerance. Each cell stores ALL owning (Region, Point) entries rather than overwriting a
        // single region ID, so seam vertices shared by multiple regions never lose a neighbor.
        double cell = Math.Max(sewTol, 1e-9);
        var owner = new Dictionary<(long, long, long), List<(int Region, Vec3 Point)>>();
        for (int r = 0; r < regions.Count; r++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var seen = new HashSet<int>();
            foreach (var t in regions[r].Triangles)
                for (int k = 0; k < 3; k++)
                {
                    int vi = mesh.Indices[t * 3 + k];
                    if (!seen.Add(vi)) continue;
                    var p = mesh.Vertices[vi];
                    var key = Cell(p, cell);
                    if (!owner.TryGetValue(key, out var list))
                        owner[key] = list = new List<(int, Vec3)>(2);
                    list.Add((r, p));
                }
        }

        HashSet<int> RegionsAt(Vec3 p)
        {
            var (cx, cy, cz) = Cell(p, cell);
            var matched = new HashSet<int>();
            for (long dx = -1; dx <= 1; dx++)
                for (long dy = -1; dy <= 1; dy++)
                    for (long dz = -1; dz <= 1; dz++)
                        if (owner.TryGetValue((cx + dx, cy + dy, cz + dz), out var entries))
                            foreach (var (r, q) in entries)
                                if (!matched.Contains(r) && (q - p).Length <= sewTol)
                                    matched.Add(r);
            return matched;
        }

        lock (NativeLoader.OcctGate)
        {
            // Walk the sewn shape once. An edge used by exactly one face is a seam that did not join; a
            // degenerate edge is a polar artefact, not a failed seam, so it never counts.
            var edgeMap = new TopTools_IndexedMapOfShape();
            var edges = new List<TopoDS_Edge>();
            var useCount = new List<int>();
            var faceEdges = new List<List<int>>();
            using (var fx = new TopExp_Explorer(sewed.Shape, TopAbs_ShapeEnum.TopAbs_FACE))
            {
                while (fx.More())
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var face = TopoDS.Face(fx.Current());
                    var ids = new List<int>();
                    using (var ea = new TopExp_Explorer(face, TopAbs_ShapeEnum.TopAbs_EDGE))
                    {
                        while (ea.More())
                        {
                            var e = TopoDS.Edge(ea.Current());
                            int at = edgeMap.Add(e) - 1;
                            if (at == edges.Count) { edges.Add(e); useCount.Add(1); }
                            else useCount[at]++;
                            ids.Add(at);
                            ea.Next();
                        }
                    }
                    faceEdges.Add(ids);
                    fx.Next();
                }
            }

            bool IsFree(int i) => useCount[i] == 1 && !BRep_Tool.Degenerated(edges[i]);

            if (!Enumerable.Range(0, edges.Count).Any(IsFree))
            {
                GC.KeepAlive(edgeMap);
                return blamed;
            }

            for (int f = 0; f < faceEdges.Count; f++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!faceEdges[f].Any(IsFree)) continue;

                // Blame the regions this face's free edges sit on. When both endpoints match a common
                // set of owning regions, prefer that intersection so unrelated corner-touching regions
                // are not blamed; otherwise blame all owning regions found at either endpoint.
                foreach (int i in faceEdges[f])
                {
                    if (!IsFree(i)) continue;
                    double t0 = 0, t1 = 0;
                    var curve = BRep_Tool.Curve(edges[i], ref t0, ref t1);
                    if (curve is null) continue;
                    var r0 = RegionsAt(Vec3.From(curve.Value(t0)));
                    var r1 = RegionsAt(Vec3.From(curve.Value(t1)));

                    bool anyShared = false;
                    foreach (int r in r0)
                    {
                        if (r1.Contains(r))
                        {
                            blamed.Add(r);
                            anyShared = true;
                        }
                    }
                    if (!anyShared)
                    {
                        foreach (int r in r0) blamed.Add(r);
                        foreach (int r in r1) blamed.Add(r);
                    }
                }
            }

            GC.KeepAlive(edgeMap);
            GC.KeepAlive(edges);
        }

        return blamed;
    }

    /// <summary>
    /// When a sewn body closed with zero free edges yet failed <see cref="BRepCheck_Analyzer"/>
    /// (for example a sphere patch whose mesh loop pinched on itself), attributes each invalid
    /// face to the single analytic region that owns the most of its boundary vertices so only those
    /// regions degrade to facets instead of discarding the entire analytic body.
    /// </summary>
    private static HashSet<int> InvalidFaceRegions(SolidResult sewed, IReadOnlyList<ClassifiedRegion> regions,
                                                   IReadOnlyList<TopoDS_Face>?[] regionFaces,
                                                   MeshData mesh, double sewTol,
                                                   CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var blamed = new HashSet<int>();
        var chk = new BRepCheck_Analyzer(sewed.Shape);

        var invalidFaces = new List<TopoDS_Face>();
        var fx = new TopExp_Explorer(sewed.Shape, TopAbs_ShapeEnum.TopAbs_FACE);
        while (fx.More())
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = TopoDS.Face(fx.Current());
            if (!chk.IsValid(face)) invalidFaces.Add(face);
            fx.Next();
        }
        if (invalidFaces.Count == 0) return blamed;

        double cell = Math.Max(sewTol, 1e-9);
        var regionVerts = new HashSet<int>[regions.Count];
        var cellRegions = new Dictionary<(long, long, long), List<int>>();
        for (int r = 0; r < regions.Count; r++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (regionFaces[r] is null) continue;
            var vset = new HashSet<int>();
            foreach (var t in regions[r].Triangles)
                for (int k = 0; k < 3; k++)
                {
                    int vi = mesh.Indices[t * 3 + k];
                    if (!vset.Add(vi)) continue;
                    var key = Cell(mesh.Vertices[vi], cell);
                    if (!cellRegions.TryGetValue(key, out var list)) cellRegions[key] = list = new List<int>(2);
                    if (!list.Contains(r)) list.Add(r);
                }
            regionVerts[r] = vset;
        }

        foreach (var face in invalidFaces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var seenVerts = new TopTools_IndexedMapOfShape();
            TopExp.MapShapes(face, TopAbs_ShapeEnum.TopAbs_VERTEX, seenVerts);
            var votes = new Dictionary<int, int>();

            for (int i = 1; i <= seenVerts.Extent(); i++)
            {
                var p = Vec3.From(BRep_Tool.Pnt(TopoDS.Vertex(seenVerts.FindKey(i))));
                var (cx, cy, cz) = Cell(p, cell);
                var matched = new HashSet<int>();
                for (long dx = -1; dx <= 1; dx++)
                    for (long dy = -1; dy <= 1; dy++)
                        for (long dz = -1; dz <= 1; dz++)
                            if (cellRegions.TryGetValue((cx + dx, cy + dy, cz + dz), out var candidates))
                                foreach (int r in candidates)
                                {
                                    if (matched.Contains(r)) continue;
                                    foreach (int vi in regionVerts[r])
                                        if ((mesh.Vertices[vi] - p).Length <= sewTol)
                                        {
                                            matched.Add(r);
                                            votes[r] = votes.GetValueOrDefault(r) + 1;
                                            break;
                                        }
                                }
            }

            if (votes.Count > 0)
            {
                int bestRegion = votes.OrderByDescending(kv => kv.Value).First().Key;
                blamed.Add(bestRegion);
            }
        }

        return blamed;
    }

    private static (long, long, long) Cell(Vec3 p, double size) =>
        ((long)Math.Floor(p.X / size), (long)Math.Floor(p.Y / size), (long)Math.Floor(p.Z / size));

    public static double MeanRadius(MeshData mesh, ClassifiedRegion region)
    {
        if (region.Primitive is SpherePrimitive s) return s.Radius;
        if (region.Primitive is TorusPrimitive t) return Math.Max(t.MinorRadius, t.MajorRadius);
        if (region.Primitive is not (CylinderPrimitive or ConePrimitive)) return 1;
        var axisPoint = region.Primitive is CylinderPrimitive c ? c.PointOnAxis : ((ConePrimitive)region.Primitive).Apex;
        var axis = region.Primitive is CylinderPrimitive cc ? cc.Axis : ((ConePrimitive)region.Primitive).Axis;

        double sum = 0; int n = 0;
        foreach (var tri in region.Triangles)
            foreach (var p in new[] { mesh.V0(tri), mesh.V1(tri), mesh.V2(tri) })
            {
                var d = p - axisPoint;
                sum += (d - axis * Vec3.Dot(d, axis)).Length;
                n++;
            }
        return n == 0 ? 1 : sum / n;
    }

    private static FaceRecord Record(int id, ClassifiedRegion region, MeshData mesh)
    {
        var prim = region.Primitive;
        return new FaceRecord
        {
            Id = id,
            Category = prim.Kind,
            Area = region.Area,
            Center = new[] { mesh.Centroid(region.Triangles[0]).X, mesh.Centroid(region.Triangles[0]).Y, mesh.Centroid(region.Triangles[0]).Z },
            Normal = new[] { region.AverageNormal.X, region.AverageNormal.Y, region.AverageNormal.Z },
            SourceTriangles = region.Triangles.Length,
            Fit = new FitRecord { Max = prim.FitMax, Mean = prim.FitMean },
            Surface = prim switch
            {
                PlanePrimitive p => new Dictionary<string, object?>
                {
                    ["kind"] = "plane",
                    ["point"] = new[] { p.Point.X, p.Point.Y, p.Point.Z },
                    ["normal"] = new[] { p.Normal.X, p.Normal.Y, p.Normal.Z }
                },
                CylinderPrimitive c => new Dictionary<string, object?>
                {
                    ["kind"] = "cylinder",
                    ["point"] = new[] { c.PointOnAxis.X, c.PointOnAxis.Y, c.PointOnAxis.Z },
                    ["axis"] = new[] { c.Axis.X, c.Axis.Y, c.Axis.Z },
                    ["radius"] = c.Radius
                },
                ConePrimitive k => new Dictionary<string, object?>
                {
                    ["kind"] = "cone",
                    ["apex"] = new[] { k.Apex.X, k.Apex.Y, k.Apex.Z },
                    ["axis"] = new[] { k.Axis.X, k.Axis.Y, k.Axis.Z },
                    ["half_angle_degrees"] = k.HalfAngle * 180 / Math.PI
                },
                TorusPrimitive t => new Dictionary<string, object?>
                {
                    ["kind"] = "torus",
                    ["point"] = new[] { t.PointOnAxis.X, t.PointOnAxis.Y, t.PointOnAxis.Z },
                    ["axis"] = new[] { t.Axis.X, t.Axis.Y, t.Axis.Z },
                    ["major_radius"] = t.MajorRadius,
                    ["minor_radius"] = t.MinorRadius
                },
                SpherePrimitive s => new Dictionary<string, object?>
                {
                    ["kind"] = "sphere",
                    ["center"] = new[] { s.Center.X, s.Center.Y, s.Center.Z },
                    ["radius"] = s.Radius
                },
                BlendStripPrimitive b => new Dictionary<string, object?>
                {
                    ["kind"] = "nurbs",
                    ["blend_kind"] = b.BlendKind,
                    ["left_region"] = b.LeftRegionId,
                    ["right_region"] = b.RightRegionId
                },
                _ => new Dictionary<string, object?> { ["kind"] = prim.Kind }
            }
        };
    }

    /// <summary>The body's own faces, for the surface-model export. An open shell is written as a
    /// SHELL_BASED_SURFACE_MODEL built from these, because the raw shape would be transferred as a
    /// MANIFOLD_SOLID_BREP - a claim the body cannot support.
    /// </summary>
    private static IEnumerable<TopoDS_Face> FacesOf(TopoDS_Shape shape)
    {
        var explorer = new TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_FACE);
        while (explorer.More())
        {
            yield return TopoDS.Face(explorer.Current());
            explorer.Next();
        }
    }

    /// <summary>Surface area of a body, for the open-shell artifact check.</summary>
    private static double SurfaceArea(TopoDS_Shape shape) => shape.Area();

    /// <summary>
    /// Whether a candidate body's surface area is plausible for the mesh it came from. The guard is
    /// one-sided on purpose: a body smaller than its mesh is ordinary (regions fall back to facets,
    /// trimming removes area), while a body LARGER than its mesh by a wide margin can only be
    /// mis-fitted faces. Returns true when nothing can be concluded (no measurable mesh area), so a
    /// degenerate input never causes a rejection.
    ///
    /// <para>Public rather than internal because this is a property of the conversion contract worth
    /// asserting directly: <c>OpenShellPipelineTests</c> pins the exact 1.5x boundary on the measured
    /// Body11 numbers, which a pipeline-level test could only observe indirectly.</para>
    /// </summary>
    public static bool AreaIsSane(double bodyArea, double meshArea) =>
        meshArea <= 1e-9 || bodyArea <= meshArea * MaxAreaInflation;

    /// <summary>
    /// Guards a single fitted region against mis-trimmed faces whose area exceeds four times the mesh
    /// triangles it came from, degrading only that region to facets.
    /// </summary>
    public static bool RegionAreaIsSane(double builtArea, double regionArea) =>
        regionArea <= 1e-9 || builtArea <= 4.0 * regionArea;

    private static ArtifactCheck VerifyWrittenArtifact(
        ConversionOptions options, bool admittedOpenShell, string stepPath,
        SolidResult sewed, bool bodyValid, bool overTheLimit) =>
        !options.VerifyArtifacts
            ? ArtifactCheck.Skipped("artifact verification is switched off")
            : admittedOpenShell
                ? ArtifactVerifier.VerifySurfaceModel(stepPath, sewed.Faces, SurfaceArea(sewed.Shape))
                : overTheLimit && bodyValid
                    ? ArtifactCheck.Skipped(
                        $"{sewed.Faces} faces is above the {options.VerifyFaceLimit}-face verification limit")
                    : ArtifactVerifier.Verify(stepPath, sewed.Faces, sewed.Shells, sewed.Volume);

    internal static ConversionResult FinalizeHybridResult(
        string stlPath,
        MeshData evalMesh,
        MeshReadResult read,
        RepairReport repair,
        MeshUnitAdvisory? unitAdvisory,
        string work,
        ConversionOptions options,
        string? autoReason,
        string alignmentApplied,
        double[]? alignmentMatrix,
        string? alignmentNote,
        HybridSurfacingOutput hyb,
        int decimationFrom,
        double decimationDeviation,
        Stopwatch sw,
        List<(string Stage, double At)> marks,
        CancellationToken cancellationToken)
    {
        void Mark(string stage) => marks.Add((stage, sw.Elapsed.TotalSeconds));
        Mark("surfacing");

        var shape = hyb.Shape!;
        var stepPath = Path.Combine(work, "part.step");
        var igesPath = Path.Combine(work, "part.igs");
        var facesPath = Path.Combine(work, "part-faces.json");
        var previewPath = Path.Combine(work, "part-preview.bin");

        var warnings = new List<string>();
        if (unitAdvisory is not null) warnings.Add(unitAdvisory.Message);
        if (autoReason is not null) warnings.Add(autoReason);
        if (alignmentNote is not null) warnings.Add(alignmentNote);
        if (repair.Changed) warnings.Add(repair.Describe());
        warnings.AddRange(hyb.Warnings);

        double evalArea = 0.0;
        for (int t = 0; t < evalMesh.TriangleCount; t++) evalArea += evalMesh.Area(t);
        bool areaSane = AreaIsSane(hyb.SurfaceAreaMm2, evalArea);
        if (!areaSane && !warnings.Any(w => w.Contains("exceeds sanity bound", StringComparison.Ordinal)))
        {
            warnings.Add(string.Create(CultureInfo.InvariantCulture,
                $"hybrid surface area {hyb.SurfaceAreaMm2:F2} mm^2 exceeds sanity bound for mesh area {evalArea:F2} mm^2; marking body invalid"));
        }

        bool effectiveClosedSolid = hyb.IsClosedSolid
            && hyb.FreeEdgeCount == 0
            && SolidBuilder.IsClosedManifoldSolid(shape);
        bool effectiveValid = hyb.IsValid && areaSane;

        bool isOpenShell = !effectiveClosedSolid;
        if (isOpenShell)
        {
            StepExporter.WriteSurfaceModel(FacesOf(shape), stepPath, options.StepSchema);
        }
        else
        {
            StepExporter.Write(shape, stepPath, options.StepSchema);
        }

        if (options.WriteIges)
            IgesExporter.Write(shape, igesPath);

        Mark("writing");

        bool overLimit = hyb.FaceCount > options.VerifyFaceLimit;
        var artifact = !options.VerifyArtifacts
            ? ArtifactCheck.Skipped("artifact verification is switched off")
            : isOpenShell
                ? ArtifactVerifier.VerifySurfaceModel(stepPath, hyb.FaceCount, hyb.SurfaceAreaMm2)
                : overLimit && effectiveValid
                    ? ArtifactCheck.Skipped($"{hyb.FaceCount} faces is above the {options.VerifyFaceLimit}-face verification limit")
                    : ArtifactVerifier.Verify(stepPath, hyb.FaceCount, hyb.SolidCount, hyb.VolumeMm3);

        if (artifact.Status == ArtifactStatus.Mismatch)
            warnings.Add($"the written STEP does not match the converted body: {artifact.Detail}");

        var verdict = SolidVerdict.Decide(
            effectiveValid,
            artifact,
            closed: effectiveClosedSolid,
            freeEdges: hyb.FreeEdgeCount,
            requireClosedSolid: options.RequireClosedSolid);
        if (verdict.Note is not null) warnings.Add(verdict.Note);

        Mark("verifying");
        options.Progress?.Invoke("validating", 0.92);

        double diag = evalMesh.Diagonal;
        double tol = hyb.EffectiveToleranceMm;
        double normalizedDecimationDev = decimationFrom > 0 && tol > 0.0 ? decimationDeviation / tol : 0.0;
        if (decimationFrom > 0 && normalizedDecimationDev > 2.0)
            warnings.Insert(0, string.Create(CultureInfo.InvariantCulture,
                $"the mesh was decimated {decimationFrom} -> {evalMesh.TriangleCount} triangles and the reduction moved the surface by {normalizedDecimationDev:0.##}x the fit tolerance - detail was erased; lower DecimateTarget if the fits suffer"));

        int reportedTriangles = hyb.WorkingMesh.TriangleCount;
        int effectiveDecimateFrom = decimationFrom > 0
            ? decimationFrom
            : hyb.Preprocess.DecimatedFromTriangles;
        double effectiveDecimateDev = decimationFrom > 0 ? normalizedDecimationDev : 0.0;
        string? writtenPreviewPath = null;
        DeviationStats? deviationStats = null;

        try
        {
            var previewData = PreviewMeshWriter.BuildFromShape(shape, diag, evalMesh, tol, cancellationToken);
            PreviewMeshCodec.Write(previewPath, previewData);
            if (File.Exists(previewPath))
                writtenPreviewPath = previewPath;

            if (previewData.DeviationSummary is { SampleCount: > 0 } ds)
            {
                double meanAbs = ComputeMeanAbs(previewData.Buckets);
                deviationStats = new DeviationStats(
                    MinSigned: ds.MinSignedMm,
                    MaxSigned: ds.MaxSignedMm,
                    MaxAbs: ds.MaxAbsMm,
                    MeanAbs: meanAbs,
                    Rms: ds.RmsMm,
                    P50: ds.P50Mm,
                    P95: ds.P95Mm,
                    P99: ds.P99Mm,
                    WithinToleranceShare: ds.WithinToleranceShare,
                    ToleranceMm: ds.ToleranceMm,
                    SampleCount: ds.SampleCount);
            }
        }
        catch (Exception ex) when (ex is not OperationCanceledException)
        {
            writtenPreviewPath = null;
        }

        deviationStats ??= DeviationChecker.ComputeShapeStats(evalMesh, shape, tol, cancellationToken);

        IReadOnlyList<string> crossSectionPaths = Array.Empty<string>();
        if (!string.IsNullOrWhiteSpace(options.CrossSectionsDirectory))
        {
            cancellationToken.ThrowIfCancellationRequested();
            try
            {
                string baseName = Path.GetFileNameWithoutExtension(stlPath);
                var secRes = CrossSectionExporter.ExportAll(
                    shape,
                    options.CrossSectionsDirectory,
                    string.IsNullOrWhiteSpace(baseName) ? "section" : baseName,
                    cancellationToken: cancellationToken);
                crossSectionPaths = secRes.WrittenFiles;
            }
            catch (Exception ex) when (ex is not OperationCanceledException)
            {
                warnings.Add($"2D cross-section export failed: {ex.Message}");
            }
        }
        GC.KeepAlive(shape);

        hyb.Summary.Triangles = reportedTriangles;
        hyb.Summary.UsableFaceShare = hyb.UsableFaceShare;
        hyb.Summary.DecimateFromTriangles = effectiveDecimateFrom;
        hyb.Summary.DecimateDeviation = effectiveDecimateDev;

        var doc = new FacesDocument
        {
            Kind = "hybrid",
            Tolerance = tol,
            Faces = hyb.FaceRecords,
            Summary = hyb.Summary
        };
        File.WriteAllText(facesPath, System.Text.Json.JsonSerializer.Serialize(doc,
            new System.Text.Json.JsonSerializerOptions { WriteIndented = true }));

        Mark("validating");
        var timings = new Dictionary<string, double>();
        double previousMark = 0;
        foreach (var (stage, at) in marks)
        {
            timings[stage] = Math.Round(at - previousMark, 3);
            previousMark = at;
        }
        timings["total"] = Math.Round(sw.Elapsed.TotalSeconds, 3);

        string stepSchemaString = options.StepSchema.ToOcctSchemaString();

        File.WriteAllText(Path.Combine(work, "report.json"),
            System.Text.Json.JsonSerializer.Serialize(new ConversionReport
            {
                ResultKind = "hybrid",
                OutputFaces = hyb.FaceCount,
                SurfaceTypes = new Dictionary<string, int>
                {
                    ["PLANE"] = hyb.Summary.Planes,
                    ["CYLINDER"] = hyb.Summary.Cylinders,
                    ["CONE"] = hyb.Summary.Cones,
                    ["TORUS"] = hyb.Summary.Toruses,
                    ["SPHERE"] = hyb.Summary.Spheres,
                    ["NURBS"] = hyb.Summary.Nurbs
                },
                FacetedTriangles = hyb.FacetedTriangles,
                Triangles = reportedTriangles,
                FitTolerance = tol,
                SurfaceDeviation = deviationStats.MaxAbs,
                DeviationRms = deviationStats.SampleCount > 0 ? deviationStats.Rms : null,
                DeviationP50 = deviationStats.SampleCount > 0 ? deviationStats.P50 : null,
                DeviationP95 = deviationStats.SampleCount > 0 ? deviationStats.P95 : null,
                DeviationP99 = deviationStats.SampleCount > 0 ? deviationStats.P99 : null,
                DeviationMinSigned = deviationStats.SampleCount > 0 ? deviationStats.MinSigned : null,
                DeviationMaxSigned = deviationStats.SampleCount > 0 ? deviationStats.MaxSigned : null,
                WithinToleranceShare = deviationStats.SampleCount > 0 ? deviationStats.WithinToleranceShare : null,
                DecimateFromTriangles = effectiveDecimateFrom,
                DecimateDeviation = effectiveDecimateDev,
                ReconCoverage = hyb.ReconCoverage,
                UsableFaceShare = hyb.UsableFaceShare,
                RegionFallbacks = 0,
                Warnings = warnings.Concat(read.Warnings).ToList(),
                ArtifactStatus = artifact.Status.ToString(),
                ArtifactDetail = artifact.Detail,
                StepSchema = stepSchemaString,
                Alignment = alignmentApplied,
                UnitAdvisory = unitAdvisory?.Message,
                ScanAware = hyb.Preprocess.Applied,
                EstimatedNoiseMm = hyb.Profile.EstimatedNoiseMm,
                EstimatedAnalyticShare = hyb.Profile.EstimatedAnalyticShare,
                BlendStripsBridged = hyb.BlendStripsBridged,
                Repair = new Dictionary<string, int>
                {
                    ["degenerate_dropped"] = repair.DegenerateDropped,
                    ["duplicates_dropped"] = repair.DuplicatesDropped,
                    ["flipped"] = repair.Flipped,
                    ["holes_filled"] = repair.HolesFilled,
                    ["hole_edges"] = repair.HoleEdges,
                    ["non_manifold_edges"] = repair.NonManifoldEdges
                },
                Timings = timings,
                ElapsedSeconds = sw.Elapsed.TotalSeconds
            }, new System.Text.Json.JsonSerializerOptions { WriteIndented = true }));

        options.Progress?.Invoke("validating", 1.0);
        sw.Stop();

        string? htmlReportPath = !string.IsNullOrWhiteSpace(options.HtmlReportPath)
            ? options.HtmlReportPath
            : null;

        var result = new ConversionResult
        {
            StepPath = stepPath,
            IgesPath = options.WriteIges ? igesPath : "",
            FacesPath = facesPath,
            PreviewPath = writtenPreviewPath,
            FaceCount = hyb.FaceCount,
            SolidCount = effectiveClosedSolid ? hyb.SolidCount : 0,
            IsValidSolid = verdict.Valid && !isOpenShell,
            IsOpenShell = isOpenShell,
            FreeEdges = hyb.FreeEdgeCount,
            Accepted = verdict.Valid,
            Timings = timings,
            Volume = hyb.VolumeMm3,
            SurfaceDeviation = deviationStats.MaxAbs,
            MedianDeviation = deviationStats.P50,
            P95Deviation = deviationStats.P95,
            Deviation = deviationStats,
            FitTolerance = tol,
            ElapsedSeconds = sw.Elapsed.TotalSeconds,
            FacetedTriangles = hyb.FacetedTriangles,
            ReconCoverage = hyb.ReconCoverage,
            UsableFaceShare = hyb.UsableFaceShare,
            RegionFallbacks = 0,
            Edges = hyb.EdgeCount,
            TriangleCount = reportedTriangles,
            Kind = "hybrid",
            Artifact = artifact,
            Repair = repair,
            DecimateFromTriangles = effectiveDecimateFrom,
            DecimateDeviation = effectiveDecimateDev,
            SourceFormat = read.Format,
            UnitNote = read.UnitNote,
            AppliedScale = read.AppliedScale,
            ImportWarnings = read.Warnings,
            StepSchema = stepSchemaString,
            AlignmentApplied = alignmentApplied,
            AlignmentMatrix4x4 = alignmentMatrix,
            UnitAdvisoryWarning = unitAdvisory?.Message,
            CrossSectionPaths = crossSectionPaths,
            HtmlReportPath = htmlReportPath,
            ScanAwareApplied = hyb.Preprocess.Applied,
            EstimatedNoiseMm = hyb.Profile.EstimatedNoiseMm,
            EstimatedAnalyticShare = hyb.Profile.EstimatedAnalyticShare,
            AnalyticFaceCount = hyb.AnalyticFaceCount,
            NurbsFaceCount = hyb.NurbsFaceCount,
            BlendStripsBridged = hyb.BlendStripsBridged,
            Warnings = warnings
        };

        if (htmlReportPath is not null)
        {
            cancellationToken.ThrowIfCancellationRequested();
            MetrologyReportWriter.WriteReport(result, htmlReportPath, Path.GetFileName(stlPath), facesPath);
        }

        return result;
    }

    private static ConversionResult RunFreeform(
        string stlPath,
        MeshData mesh,
        MeshReadResult read,
        MeshUnitAdvisory? unitAdvisory,
        string work,
        ConversionOptions options,
        string? autoReason,
        MeshDnaProfile? dnaProfile,
        Stopwatch sw,
        List<(string Stage, double At)> marks,
        CancellationToken cancellationToken)
    {
        void Mark(string stage) => marks.Add((stage, sw.Elapsed.TotalSeconds));
        dnaProfile ??= mesh.TriangleCount > 0 ? MeshDnaProfiler.Profile(mesh, cancellationToken) : null;
        Mark("reading");

        var stepPath = Path.Combine(work, "part.step");
        var igesPath = Path.Combine(work, "part.igs");
        var facesPath = Path.Combine(work, "part-faces.json");
        var previewPath = Path.Combine(work, "part-preview.bin");

        var baseFfOpts = options.Freeform ?? new FreeformOptions();
        var effectiveAlignment = options.Alignment != AlignmentMode.None
            ? options.Alignment
            : baseFfOpts.ResolvedAlignment;
        var effectiveStepSchema = options.StepSchema != StepSchema.Ap242
            ? options.StepSchema
            : baseFfOpts.StepSchema;
        var effectiveDatumNormal = options.DatumNormalOverride ?? baseFfOpts.DatumNormalOverride;
        var effectiveLockedHoles = options.LockedHoleCenters ?? baseFfOpts.LockedHoleCenters;
        var ffOpts = baseFfOpts with
        {
            Alignment = effectiveAlignment,
            AutoAlign = effectiveAlignment != AlignmentMode.None,
            StepSchema = effectiveStepSchema,
            DatumNormalOverride = effectiveDatumNormal,
            LockedHoleCenters = effectiveLockedHoles
        };

        var stageProgress = new SynchronousStageProgress((stage, frac) =>
        {
            // Map Freeform engine sub-stages onto the standard 5-stage progress vocabulary so the
            // WPF checklist, ETA estimator, and CLI progress parser work identically. Emit "sewing"
            // only once so EtaEstimator does not mistake completion for a Prismatic faceted fallback.
            switch (stage)
            {
                case "cleaning":
                    options.Progress?.Invoke("recognising", 0.15 + 0.10 * frac);
                    break;
                case "remeshing":
                    options.Progress?.Invoke("recognising", 0.25 + 0.20 * frac);
                    break;
                case "fitting":
                    options.Progress?.Invoke("building", 0.45 + 0.20 * frac);
                    break;
                case "surfacing":
                    options.Progress?.Invoke("building", 0.65 + 0.15 * frac);
                    break;
                case "exporting":
                    if (frac < 0.5)
                        options.Progress?.Invoke("sewing", 0.80);
                    else
                        options.Progress?.Invoke("validating", 0.94);
                    break;
            }
        });

        string? writtenPreviewPath = null;
        DeviationStats? freeformStats = null;
        double freeformTol = 0.0;
        IReadOnlyList<string> crossSectionPaths = Array.Empty<string>();
        string? crossSectionWarning = null;
        bool surfacingMarked = false;

        var engine = new FreeformAutoSurfacingEngine();
        var ff = engine.Convert(
            mesh,
            stepPath,
            ffOpts,
            stageProgress,
            cancellationToken,
            secondaryIgesPath: options.WriteIges ? igesPath : null,
            repairMesh: options.RepairMesh,
            verifyArtifacts: options.VerifyArtifacts,
            verifyFaceLimit: options.VerifyFaceLimit,
            previewPath: null,
            onShapeReady: (liveShape, cleanReport) =>
            {
                Mark("surfacing");
                surfacingMarked = true;
                options.Progress?.Invoke("validating", 0.96);

                MeshData freeformEvalMesh = cleanReport.Aligned && cleanReport.AlignmentMatrix4x4 is { Length: 16 } alignMat
                    ? TransformMesh(mesh, alignMat)
                    : mesh;
                double diag = freeformEvalMesh.Diagonal;
                freeformTol = options.ToleranceOverride ?? Math.Clamp(2e-4 * diag, 1e-7, 0.5);

                cancellationToken.ThrowIfCancellationRequested();
                try
                {
                    var previewData = PreviewMeshWriter.BuildFromShape(liveShape, diag, freeformEvalMesh, freeformTol, cancellationToken);
                    PreviewMeshCodec.Write(previewPath, previewData);
                    if (File.Exists(previewPath))
                        writtenPreviewPath = previewPath;
                    if (previewData.DeviationSummary is { SampleCount: > 0 } ds)
                    {
                        double meanAbs = ComputeMeanAbs(previewData.Buckets);
                        freeformStats = new DeviationStats(
                            MinSigned: ds.MinSignedMm,
                            MaxSigned: ds.MaxSignedMm,
                            MaxAbs: ds.MaxAbsMm,
                            MeanAbs: meanAbs,
                            Rms: ds.RmsMm,
                            P50: ds.P50Mm,
                            P95: ds.P95Mm,
                            P99: ds.P99Mm,
                            WithinToleranceShare: ds.WithinToleranceShare,
                            ToleranceMm: ds.ToleranceMm,
                            SampleCount: ds.SampleCount);
                    }
                }
                catch (Exception ex) when (ex is not OperationCanceledException)
                {
                    writtenPreviewPath = null;
                }

                if (!string.IsNullOrWhiteSpace(options.CrossSectionsDirectory))
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    try
                    {
                        string baseName = Path.GetFileNameWithoutExtension(stlPath);
                        var secRes = CrossSectionExporter.ExportAll(
                            liveShape,
                            options.CrossSectionsDirectory,
                            string.IsNullOrWhiteSpace(baseName) ? "section" : baseName,
                            cancellationToken: cancellationToken);
                        crossSectionPaths = secRes.WrittenFiles;
                    }
                    catch (Exception ex) when (ex is not OperationCanceledException)
                    {
                        crossSectionWarning = $"2D cross-section export failed: {ex.Message}";
                    }
                }

                GC.KeepAlive(liveShape);
            });

        if (!surfacingMarked)
        {
            Mark("surfacing");
            MeshData fallbackEvalMesh = ff.CleanReport.Aligned && ff.CleanReport.AlignmentMatrix4x4 is { Length: 16 } alignMat
                ? TransformMesh(mesh, alignMat)
                : mesh;
            freeformTol = options.ToleranceOverride ?? Math.Clamp(2e-4 * fallbackEvalMesh.Diagonal, 1e-7, 0.5);
        }

        string alignmentApplied = "none";
        if (ff.CleanReport.Aligned)
        {
            if (effectiveAlignment == AlignmentMode.Datum321)
            {
                bool fellBack = ff.CleanReport.AlignmentDescription?.Contains("fell back", StringComparison.OrdinalIgnoreCase) == true;
                alignmentApplied = fellBack ? "pca (fallback)" : "datum321";
            }
            else
            {
                alignmentApplied = "pca";
            }
        }
        double[]? alignmentMatrix = ff.CleanReport.Aligned ? ff.CleanReport.AlignmentMatrix4x4 : null;
        string stepSchemaString = effectiveStepSchema.ToOcctSchemaString();

        var warnings = new List<string>();
        if (unitAdvisory is not null) warnings.Add(unitAdvisory.Message);
        if (autoReason is not null) warnings.Add(autoReason);
        if (options.RepairMesh) warnings.Add(ff.CleanReport.Describe());
        else if (ff.CleanReport.Aligned && !string.IsNullOrWhiteSpace(ff.CleanReport.AlignmentDescription))
            warnings.Add(ff.CleanReport.AlignmentDescription);
        if (crossSectionWarning is not null) warnings.Add(crossSectionWarning);
        if (ff.ThinWallDetected)
            warnings.Add(string.Create(CultureInfo.InvariantCulture,
                $"thin-walled closed shell detected (~{ff.AppliedThicknessMm:0.00} mm); remeshed outer skin and solidified onto real inner wall"));
        else if (ff.AppliedThicknessMm is > 0)
            warnings.Add(string.Create(CultureInfo.InvariantCulture,
                $"open scan thickened by {ff.AppliedThicknessMm:0.00} mm into a closed solid body"));

        if (ff.ExpectedSolid && !ff.IsSolid)
            warnings.Add($"solidification did not close cleanly ({ff.FreeEdgeCount} free edges remain); exported open surface model instead");
        else if (!ff.IsSolid)
            warnings.Add($"open surface model exported ({ff.FreeEdgeCount} perimeter edges); pass --thicken <mm> for a solid body");
        if (ff.FailedFaces > 0)
            warnings.Add($"{ff.FailedFaces} NURBS patch(es) failed face creation");
        if (ff.Artifact.Status == ArtifactStatus.Mismatch)
            warnings.Add($"the written STEP does not match the converted body: {ff.Artifact.Detail}");

        var verdict = SolidVerdict.Decide(
            ff.IsValid,
            ff.Artifact,
            closed: ff.IsSolid,
            freeEdges: ff.FreeEdgeCount,
            requireClosedSolid: options.RequireClosedSolid);
        if (verdict.Note is not null && ff.IsSolid) warnings.Add(verdict.Note);

        bool isOpenShell = !ff.IsSolid;
        bool accepted = verdict.Valid;

        int edgeCount = ff.EdgeCount > 0 ? ff.EdgeCount : ff.NurbsFaceCount * 2;

        var nurbsFaceRecords = new List<FaceRecord>(ff.FaceSummaries?.Count ?? 0);
        if (ff.FaceSummaries is not null)
        {
            foreach (var fs in ff.FaceSummaries)
            {
                string kind = string.IsNullOrWhiteSpace(fs.Kind) ? "nurbs" : fs.Kind;
                nurbsFaceRecords.Add(new FaceRecord
                {
                    Id = fs.Id,
                    Category = kind,
                    Area = fs.Area,
                    Center = fs.Center,
                    Normal = fs.Normal,
                    SourceTriangles = 0,
                    Surface = new Dictionary<string, object?> { ["kind"] = kind }
                });
            }
        }

        int planeCount = nurbsFaceRecords.Count(f => f.Category == "plane");
        int nurbsCount = nurbsFaceRecords.Count > 0
            ? nurbsFaceRecords.Count(f => f.Category != "plane")
            : ff.NurbsFaceCount;

        var doc = new FacesDocument
        {
            Kind = "freeform",
            Tolerance = freeformTol,
            Faces = nurbsFaceRecords,
            Summary = new Summary
            {
                Faces = ff.NurbsFaceCount,
                Triangles = mesh.TriangleCount,
                Planes = planeCount,
                Nurbs = nurbsCount,
                FacetedTriangles = 0,
                ReconCoverage = 1.0,
                RegionFallbacks = ff.FailedFaces,
                Edges = edgeCount,
                UsableFaceShare = 1.0
            }
        };
        File.WriteAllText(facesPath, System.Text.Json.JsonSerializer.Serialize(doc,
            new System.Text.Json.JsonSerializerOptions { WriteIndented = true }));

        Mark("validating");
        var timings = new Dictionary<string, double>();
        double previousMark = 0;
        foreach (var (stage, at) in marks)
        {
            timings[stage] = Math.Round(at - previousMark, 3);
            previousMark = at;
        }
        timings["total"] = Math.Round(sw.Elapsed.TotalSeconds, 3);

        var repairReport = new RepairReport(
            DegenerateDropped: ff.CleanReport.DegenerateDropped,
            DuplicatesDropped: ff.CleanReport.DuplicatesDropped,
            Flipped: ff.CleanReport.FlippedTriangles,
            HolesFilled: ff.CleanReport.HolesFilled,
            HoleEdges: 0,
            NonManifoldEdges: ff.CleanReport.NonManifoldEdgesFixed);

        File.WriteAllText(Path.Combine(work, "report.json"),
            System.Text.Json.JsonSerializer.Serialize(new ConversionReport
            {
                ResultKind = "freeform",
                OutputFaces = ff.NurbsFaceCount,
                SurfaceTypes = new Dictionary<string, int>
                {
                    ["PLANE"] = planeCount,
                    ["CYLINDER"] = 0,
                    ["CONE"] = 0,
                    ["TORUS"] = 0,
                    ["SPHERE"] = 0,
                    ["NURBS"] = nurbsCount
                },
                FacetedTriangles = 0,
                Triangles = mesh.TriangleCount,
                FitTolerance = freeformTol,
                SurfaceDeviation = ff.Deviation.MeshToNurbsP95Mm,
                DeviationRms = freeformStats is { SampleCount: > 0 } ? freeformStats.Rms : null,
                DeviationP50 = freeformStats is { SampleCount: > 0 } ? freeformStats.P50 : null,
                DeviationP95 = freeformStats is { SampleCount: > 0 } ? freeformStats.P95 : null,
                DeviationP99 = freeformStats is { SampleCount: > 0 } ? freeformStats.P99 : null,
                DeviationMinSigned = freeformStats is { SampleCount: > 0 } ? freeformStats.MinSigned : null,
                DeviationMaxSigned = freeformStats is { SampleCount: > 0 } ? freeformStats.MaxSigned : null,
                WithinToleranceShare = freeformStats is { SampleCount: > 0 } ? freeformStats.WithinToleranceShare : null,
                ReconCoverage = 1.0,
                UsableFaceShare = 1.0,
                RegionFallbacks = ff.FailedFaces,
                Warnings = warnings.Concat(read.Warnings).ToList(),
                ArtifactStatus = ff.Artifact.Status.ToString(),
                ArtifactDetail = ff.Artifact.Detail,
                StepSchema = stepSchemaString,
                Alignment = alignmentApplied,
                UnitAdvisory = unitAdvisory?.Message,
                ScanAware = false,
                EstimatedNoiseMm = dnaProfile?.EstimatedNoiseMm,
                EstimatedAnalyticShare = dnaProfile?.EstimatedAnalyticShare,
                BlendStripsBridged = 0,
                Repair = new Dictionary<string, int>
                {
                    ["degenerate_dropped"] = repairReport.DegenerateDropped,
                    ["duplicates_dropped"] = repairReport.DuplicatesDropped,
                    ["flipped"] = repairReport.Flipped,
                    ["holes_filled"] = repairReport.HolesFilled,
                    ["hole_edges"] = repairReport.HoleEdges,
                    ["non_manifold_edges"] = repairReport.NonManifoldEdges
                },
                Timings = timings,
                ElapsedSeconds = sw.Elapsed.TotalSeconds
            }, new System.Text.Json.JsonSerializerOptions { WriteIndented = true }));

        options.Progress?.Invoke("validating", 1.0);
        sw.Stop();

        string? htmlReportPath = !string.IsNullOrWhiteSpace(options.HtmlReportPath)
            ? options.HtmlReportPath
            : null;

        var result = new ConversionResult
        {
            StepPath = stepPath,
            IgesPath = options.WriteIges ? igesPath : "",
            FacesPath = facesPath,
            PreviewPath = writtenPreviewPath,
            FaceCount = ff.NurbsFaceCount,
            SolidCount = ff.SolidCount,
            IsValidSolid = verdict.Valid && !isOpenShell,
            IsOpenShell = isOpenShell,
            FreeEdges = ff.FreeEdgeCount,
            Accepted = accepted,
            Timings = timings,
            Volume = ff.VolumeMm3,
            SurfaceDeviation = ff.Deviation.MeshToNurbsP95Mm,
            MedianDeviation = ff.Deviation.MeshToNurbsMedianMm,
            P95Deviation = ff.Deviation.MeshToNurbsP95Mm,
            Deviation = freeformStats,
            ThinWallDetected = ff.ThinWallDetected,
            AppliedThicknessMm = ff.AppliedThicknessMm,
            FitTolerance = freeformTol,
            ElapsedSeconds = sw.Elapsed.TotalSeconds,
            FacetedTriangles = 0,
            ReconCoverage = 1.0,
            UsableFaceShare = 1.0,
            RegionFallbacks = ff.FailedFaces,
            Edges = edgeCount,
            TriangleCount = mesh.TriangleCount,
            Kind = "freeform",
            Artifact = ff.Artifact,
            Repair = repairReport,
            SourceFormat = read.Format,
            UnitNote = read.UnitNote,
            AppliedScale = read.AppliedScale,
            ImportWarnings = read.Warnings,
            StepSchema = stepSchemaString,
            AlignmentApplied = alignmentApplied,
            AlignmentMatrix4x4 = alignmentMatrix,
            UnitAdvisoryWarning = unitAdvisory?.Message,
            CrossSectionPaths = crossSectionPaths,
            HtmlReportPath = htmlReportPath,
            ScanAwareApplied = false,
            EstimatedNoiseMm = dnaProfile?.EstimatedNoiseMm,
            EstimatedAnalyticShare = dnaProfile?.EstimatedAnalyticShare,
            AnalyticFaceCount = planeCount,
            NurbsFaceCount = nurbsCount,
            BlendStripsBridged = 0,
            Warnings = warnings
        };

        if (htmlReportPath is not null)
        {
            cancellationToken.ThrowIfCancellationRequested();
            MetrologyReportWriter.WriteReport(result, htmlReportPath, Path.GetFileName(stlPath), facesPath);
        }

        return result;
    }

    private sealed class SynchronousStageProgress(Action<string, double> onReport) : IProgress<(string Stage, double Fraction)>
    {
        public void Report((string Stage, double Fraction) value) => onReport(value.Stage, value.Fraction);
    }

    private static SolidResult BuildFastFacetedSolid(
        IReadOnlyList<TopoDS_Shape> builtShapes,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (builtShapes.Count == 0)
            throw new InvalidOperationException("no faceted shapes were built");

        var assembledParts = new List<TopoDS_Shape>(builtShapes.Count);
        int solidCount = 0;
        int openShellCount = 0;
        int totalFreeEdges = 0;
        double totalVolume = 0.0;
        bool hasOpenOrLoose = false;

        foreach (var s in builtShapes)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (s is TopoDS_Shell shell)
            {
                var (free, edgeCount) = CountFreeEdgesOnShape(shell);
                if (edgeCount > 0 && free == 0)
                {
                    shell.Closed(true);
                    var maker = new BRepBuilderAPI_MakeSolid(shell);
                    if (maker.IsDone())
                    {
                        TopoDS_Shape solid = maker.Solid();
                        var props = new GProp_GProps();
                        BRepGProp.VolumeProperties(solid, props);
                        if (props.Mass() < 0)
                        {
                            solid.Reverse();
                            props = new GProp_GProps();
                            BRepGProp.VolumeProperties(solid, props);
                        }
                        totalVolume += Math.Abs(props.Mass());
                        assembledParts.Add(solid);
                        solidCount++;
                        continue;
                    }
                }

                totalFreeEdges += free;
                assembledParts.Add(shell);
                openShellCount++;
                hasOpenOrLoose = true;
            }
            else
            {
                var (free, _) = CountFreeEdgesOnShape(s);
                totalFreeEdges += free;
                assembledParts.Add(s);
                hasOpenOrLoose = true;
            }
        }

        TopoDS_Shape finalShape;
        if (assembledParts.Count == 1 && !hasOpenOrLoose)
        {
            finalShape = assembledParts[0];
        }
        else
        {
            var builder = new BRep_Builder();
            var compound = new TopoDS_Compound();
            builder.MakeCompound(compound);
            foreach (var part in assembledParts)
                builder.Add(compound, part);
            finalShape = compound;
        }

        int faces = CountFaces(finalShape);
        int shells = solidCount + openShellCount;
        bool isValid = new BRepCheck_Analyzer(finalShape).IsValid();
        return new SolidResult(finalShape, shells, totalFreeEdges, isValid, totalVolume, faces);
    }

    private static (int FreeEdges, int TotalEdges) CountFreeEdgesOnShape(TopoDS_Shape shape)
    {
        var edgeFaces = new TopTools_IndexedDataMapOfShapeListOfShape();
        TopExp.MapShapesAndAncestors(shape, TopAbs_ShapeEnum.TopAbs_EDGE, TopAbs_ShapeEnum.TopAbs_FACE, edgeFaces);
        int free = 0;
        int count = edgeFaces.Extent();
        for (int i = 1; i <= count; i++)
        {
            if (edgeFaces.FindFromIndex(i).Extent() == 1)
            {
                var edge = TopoDS.Edge(edgeFaces.FindKey(i));
                if (!BRep_Tool.Degenerated(edge)) free++;
            }
        }
        return (free, count);
    }

    private static PreviewMeshData BuildFastFacetedPreview(
        MeshData mesh,
        MeshTopology topo,
        double tol,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        int nv = mesh.Vertices.Length;
        int nt = mesh.TriangleCount;

        var positions = new float[nv * 3];
        for (int i = 0; i < nv; i++)
        {
            var v = mesh.Vertices[i];
            positions[i * 3] = (float)v.X;
            positions[i * 3 + 1] = (float)v.Y;
            positions[i * 3 + 2] = (float)v.Z;
        }

        var accum = new Vec3[nv];
        var triNormals = new Vec3[nt];
        for (int t = 0; t < nt; t++)
        {
            if ((t & 2047) == 0) cancellationToken.ThrowIfCancellationRequested();
            int i0 = mesh.Indices[t * 3];
            int i1 = mesh.Indices[t * 3 + 1];
            int i2 = mesh.Indices[t * 3 + 2];
            var cross = Vec3.Cross(mesh.Vertices[i1] - mesh.Vertices[i0], mesh.Vertices[i2] - mesh.Vertices[i0]);
            double len = cross.Length;
            triNormals[t] = len > 1e-12 ? cross / len : new Vec3(0, 0, 1);
            if (cross.IsFinite)
            {
                accum[i0] += cross;
                accum[i1] += cross;
                accum[i2] += cross;
            }
        }

        var normals = new float[nv * 3];
        for (int i = 0; i < nv; i++)
        {
            double len = accum[i].Length;
            var n = len > 1e-12 ? accum[i] / len : new Vec3(0, 0, 1);
            normals[i * 3] = (float)n.X;
            normals[i * 3 + 1] = (float)n.Y;
            normals[i * 3 + 2] = (float)n.Z;
        }

        // Emit open boundary edges and sharp crease edges (> 30 deg) directly from mesh topology.
        const int MaxEdgeSegments = 200_000;
        double cosCrease = Math.Cos(30.0 * Math.PI / 180.0);
        var edgeSegments = new List<float>(Math.Min(nt * 2, 60_000));
        for (int t = 0; t < nt && edgeSegments.Count / 6 < MaxEdgeSegments; t++)
        {
            if ((t & 2047) == 0) cancellationToken.ThrowIfCancellationRequested();
            int i0 = mesh.Indices[t * 3];
            int i1 = mesh.Indices[t * 3 + 1];
            int i2 = mesh.Indices[t * 3 + 2];
            for (int e = 0; e < 3 && edgeSegments.Count / 6 < MaxEdgeSegments; e++)
            {
                int nb = topo.Neighbor[t * 3 + e];
                if (nb >= 0 && nb < t) continue; // emit each shared edge at most once
                bool emit = nb < 0 || Vec3.Dot(triNormals[t], triNormals[nb]) < cosCrease;
                if (!emit) continue;

                int a = e == 0 ? i0 : (e == 1 ? i1 : i2);
                int b = e == 0 ? i1 : (e == 1 ? i2 : i0);
                var pa = mesh.Vertices[a];
                var pb = mesh.Vertices[b];
                edgeSegments.Add((float)pa.X); edgeSegments.Add((float)pa.Y); edgeSegments.Add((float)pa.Z);
                edgeSegments.Add((float)pb.X); edgeSegments.Add((float)pb.Y); edgeSegments.Add((float)pb.Z);
            }
        }

        var indices = new int[mesh.Indices.Length];
        Array.Copy(mesh.Indices, indices, mesh.Indices.Length);

        var bucket = new PreviewSurfaceBucket(
            PreviewSurfaceKind.Faceted,
            positions,
            indices,
            normals,
            MeanCurvature: new float[nv],
            SignedDeviation: new float[nv]);

        var summary = new PreviewDeviationSummary(
            MinSignedMm: 0f,
            MaxSignedMm: 0f,
            MaxAbsMm: 0f,
            RmsMm: 0f,
            P50Mm: 0f,
            P95Mm: 0f,
            P99Mm: 0f,
            WithinToleranceShare: 1f,
            ToleranceMm: double.IsFinite(tol) ? (float)tol : 0f,
            SampleCount: nv);

        return new PreviewMeshData(
            Buckets: new[] { bucket },
            EdgeSegments: edgeSegments.ToArray(),
            IsoSegments: Array.Empty<float>(),
            DeviationSummary: summary);
    }

    private static int CountFaces(TopoDS_Shape shape)
    {
        int n = 0;
        var ex = new TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_FACE);
        while (ex.More()) { n++; ex.Next(); }
        return n;
    }

    private static int CountSolids(TopoDS_Shape shape)
    {
        int n = 0;
        var ex = new TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_SOLID);
        while (ex.More()) { n++; ex.Next(); }
        return n;
    }

    private static MeshData TransformMesh(MeshData mesh, double[] m)
    {
        var verts = new Vec3[mesh.Vertices.Length];
        for (int i = 0; i < mesh.Vertices.Length; i++)
        {
            var p = mesh.Vertices[i];
            verts[i] = new Vec3(
                m[0] * p.X + m[1] * p.Y + m[2] * p.Z + m[3],
                m[4] * p.X + m[5] * p.Y + m[6] * p.Z + m[7],
                m[8] * p.X + m[9] * p.Y + m[10] * p.Z + m[11]);
        }
        return new MeshData { Vertices = verts, Indices = mesh.Indices };
    }

    private static List<ClassifiedRegion> RejectHighCentroidErrorFillets(
        MeshData mesh,
        List<ClassifiedRegion> bridgedRegions,
        string[] preBridgeKinds,
        double tol,
        out int rejectedCount)
    {
        rejectedCount = 0;
        double centroidGate = Math.Max(5.0 * tol, 1e-4);

        for (int i = 0; i < bridgedRegions.Count; i++)
        {
            var r = bridgedRegions[i];
            if (r.Primitive is not (TorusPrimitive or CylinderPrimitive)) continue;
            bool wasAlreadyAnalytic = i < preBridgeKinds.Length && preBridgeKinds[i] != "faceted";
            if (wasAlreadyAnalytic) continue;

            // A 3-ring sharp-kinked cone+cylinder strip can satisfy 0-error vertex fit on a circle
            // while bulging > 0.5 mm away at triangle centroids. Guard against hallucinated bulges.
            double maxCentroidErr = 0.0;
            for (int k = 0; k < r.Triangles.Length; k++)
            {
                double d = Math.Abs(r.Primitive.DistanceTo(mesh.Centroid(r.Triangles[k])));
                if (d > maxCentroidErr) maxCentroidErr = d;
            }

            if (maxCentroidErr > centroidGate)
            {
                bridgedRegions[i] = r with
                {
                    Primitive = new FacetedPrimitive
                    {
                        Triangles = r.Triangles.Length,
                        SourceTriangles = r.Triangles.Length
                    }
                };
                rejectedCount++;
            }
        }

        return bridgedRegions;
    }

    private static double ComputeMeanAbs(IReadOnlyList<PreviewSurfaceBucket> buckets)
    {
        double sum = 0.0;
        int count = 0;
        for (int b = 0; b < buckets.Count; b++)
        {
            var dev = buckets[b].SignedDeviation;
            if (dev is null) continue;
            for (int i = 0; i < dev.Length; i++)
            {
                float d = dev[i];
                if (float.IsFinite(d))
                {
                    sum += Math.Abs(d);
                    count++;
                }
            }
        }
        return count > 0 ? sum / count : 0.0;
    }

    private static int CountEdges(TopoDS_Shape shape)
    {
        int n = 0;
        var ex = new TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_EDGE);
        while (ex.More()) { n++; ex.Next(); }
        return n;
    }
}
