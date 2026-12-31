using Meshsmith.Core.Brep;
using Meshsmith.Core.Export;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using OCC.Core.BRep;
using OCC.Core.BRepAdaptor;
using OCC.Core.BRepBuilderAPI;
using OCC.Core.BRepCheck;
using OCC.Core.BRepGProp;
using OCC.Core.BRepLib;
using OCC.Core.GProp;
using OCC.Core.GeomAbs;
using OCC.Core.ShapeFix;
using OCC.Core.TopAbs;
using OCC.Core.TopExp;
using OCC.Core.TopLoc;
using OCC.Core.TopTools;
using OCC.Core.TopoDS;
using OCC.Core.gp;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Sews bicubic NURBS faces into an honest OCCT B-Rep (closed <c>MANIFOLD_SOLID_BREP</c> when
/// watertight, knitted <c>SHELL_BASED_SURFACE_MODEL</c> when open), writes STEP or IGES, verifies
/// round-trip integrity via <see cref="ArtifactVerifier"/>, and computes two-way deviation against
/// the original scan.
/// </summary>
public static class FreeformBrepAssembler
{
    public sealed record AssemblyOutput(
        TopoDS_Shape Shape,
        int FaceCount,
        int FreeEdgeCount,
        int SolidCount,
        bool IsSolid,
        bool IsValid,
        double SurfaceAreaMm2,
        double VolumeMm3,
        ArtifactCheck Artifact,
        FreeformDeviationReport Deviation,
        int EdgeCount = 0,
        IReadOnlyList<FreeformFaceSummary>? FaceSummaries = null,
        FreeformQualityReport? Quality = null);

    public static AssemblyOutput AssembleExportAndVerify(
        List<TopoDS_Face> faces,
        bool expectSolid,
        string outputPath,
        MeshData referenceMesh,
        SpatialSurfaceIndex referenceIndex,
        bool measureOnlyAgainstReferenceMesh = true,
        string? secondaryIgesPath = null,
        CancellationToken cancellationToken = default,
        bool verifyArtifacts = true,
        int verifyFaceLimit = 4000,
        StepSchema stepSchema = StepSchema.Ap242)
    {
        if (faces.Count == 0)
            throw new InvalidOperationException("No valid NURBS faces were constructed.");

        cancellationToken.ThrowIfCancellationRequested();

        // 1. Tight sewing (1e-3 mm first on >= 50 mm parts; scaled proportionally on smaller parts)
        double refDiag = referenceMesh.Diagonal;
        double sewTolTight = double.IsFinite(refDiag) && refDiag > 0.0 && refDiag < 50.0
            ? Math.Clamp(refDiag * 2e-5, 1e-6, 1e-3)
            : 1e-3;
        double sewTolRelax = double.IsFinite(refDiag) && refDiag > 0.0 && refDiag < 50.0
            ? Math.Clamp(refDiag * 2e-4, 1e-5, 1e-2)
            : 1e-2;
        var (sewer, sewed, freeEdges) = SewFaces(faces, sewTolTight, cancellationToken);
        if (expectSolid && freeEdges > 0)
        {
            var (sewer2, sewed2, free2) = SewFaces(faces, sewTolRelax, cancellationToken);
            if (free2 < freeEdges)
            {
                sewer = sewer2;
                sewed = sewed2;
                freeEdges = free2;
            }
        }

        cancellationToken.ThrowIfCancellationRequested();

        TopoDS_Shape finalShape;
        int solids = 0;
        bool isSolid = false;
        double volume = 0.0;

        if (expectSolid && freeEdges == 0)
        {
            var solidList = new List<TopoDS_Solid>();
            var shEx = new TopExp_Explorer(sewed, TopAbs_ShapeEnum.TopAbs_SHELL);
            while (shEx.More())
            {
                var sh = TopoDS.Shell(shEx.Current());
                sh.Closed(true);
                var ms = new BRepBuilderAPI_MakeSolid(sh);
                if (ms.IsDone())
                {
                    var sol = ms.Solid();
                    var vp = new GProp_GProps();
                    BRepGProp.VolumeProperties(sol, vp, true);
                    if (vp.Mass() < 0) sol = TopoDS.Solid(sol.Reversed());
                    solidList.Add(sol);
                }
                shEx.Next();
            }

            if (solidList.Count == 1)
            {
                finalShape = solidList[0];
                solids = 1;
                isSolid = true;
            }
            else if (solidList.Count > 1)
            {
                var bld = new BRep_Builder();
                var comp = new TopoDS_Compound();
                bld.MakeCompound(comp);
                foreach (var s in solidList) bld.Add(comp, s);
                finalShape = comp;
                solids = solidList.Count;
                isSolid = true;
            }
            else
            {
                finalShape = WrapInCompound(sewed);
            }
        }
        else
        {
            // Honest open surface model: keep the SEWN shell (knitted edges preserved!) in a compound
            // so OCCT writes SHELL_BASED_SURFACE_MODEL + OPEN_SHELL instead of faking a solid.
            finalShape = WrapInCompound(sewed);
        }

        if (isSolid)
        {
            var vprops = new GProp_GProps();
            BRepGProp.VolumeProperties(finalShape, vprops);
            volume = Math.Abs(vprops.Mass());
        }

        var sprops = new GProp_GProps();
        BRepGProp.SurfaceProperties(finalShape, sprops, 1e-6);
        double surfaceArea = sprops.Mass();
        bool isValid = new BRepCheck_Analyzer(finalShape).IsValid();

        // If sewing closed all edges (freeEdges == 0) but BRepCheck flags a face/wire tolerance defect,
        // run per-shell ShapeFix_Shell (the same proven healing path used by SolidBuilder).
        if (isSolid && !isValid)
        {
            var healed = TryHealSolid(finalShape);
            if (healed is not null && new BRepCheck_Analyzer(healed).IsValid())
            {
                finalShape = healed;
                isValid = true;
                var vprops2 = new GProp_GProps();
                BRepGProp.VolumeProperties(finalShape, vprops2);
                volume = Math.Abs(vprops2.Mass());
                var sprops2 = new GProp_GProps();
                BRepGProp.SurfaceProperties(finalShape, sprops2, 1e-6);
                surfaceArea = sprops2.Mass();
            }
        }

        int finalFaces = CountShapes(finalShape, TopAbs_ShapeEnum.TopAbs_FACE);
        int finalEdges = CountUniqueEdges(finalShape);
        var faceSummaries = ExtractFaceSummaries(finalShape);
        var quality = FreeformQualityAuditor.Audit(finalShape);

        cancellationToken.ThrowIfCancellationRequested();

        // 2. Write STEP or IGES
        bool isIges = outputPath.EndsWith(".igs", StringComparison.OrdinalIgnoreCase)
                   || outputPath.EndsWith(".iges", StringComparison.OrdinalIgnoreCase);

        if (isIges)
            IgesExporter.Write(finalShape, outputPath);
        else
            StepExporter.Write(finalShape, outputPath, stepSchema);

        if (!string.IsNullOrWhiteSpace(secondaryIgesPath))
            IgesExporter.Write(finalShape, secondaryIgesPath);

        // Keep native sewer/face wrappers alive through OCCT transfer
        GC.KeepAlive(sewer);
        GC.KeepAlive(faces);

        // 3. Round-trip verification via ArtifactVerifier (honoring verifyArtifacts & face cap)
        ArtifactCheck artifact = !verifyArtifacts
            ? ArtifactCheck.Skipped("artifact verification is switched off")
            : isSolid
                ? (finalFaces > verifyFaceLimit && isValid
                    ? ArtifactCheck.Skipped($"{finalFaces} faces is above the {verifyFaceLimit}-face verification limit")
                    : ArtifactVerifier.Verify(outputPath, finalFaces, solids, volume))
                : ArtifactVerifier.VerifySurfaceModel(outputPath, finalFaces, surfaceArea);

        cancellationToken.ThrowIfCancellationRequested();

        // 4. Two-way deviation measurement against the cleaned original scan
        var deviation = MeasureTwoWayDeviation(finalShape, referenceMesh, referenceIndex, measureOnlyAgainstReferenceMesh, cancellationToken);

        return new AssemblyOutput(
            Shape: finalShape,
            FaceCount: finalFaces,
            FreeEdgeCount: freeEdges,
            SolidCount: solids,
            IsSolid: isSolid,
            IsValid: isValid,
            SurfaceAreaMm2: surfaceArea,
            VolumeMm3: volume,
            Artifact: artifact,
            Deviation: deviation,
            EdgeCount: finalEdges,
            FaceSummaries: faceSummaries,
            Quality: quality);
    }

    internal static int CountFreeEdgesAfterSew(List<TopoDS_Face> faces, double tol = 1e-3, CancellationToken cancellationToken = default)
    {
        var (sewer, _, freeEdges) = SewFaces(faces, tol, cancellationToken);
        GC.KeepAlive(sewer);
        return freeEdges;
    }

    private static (BRepBuilderAPI_Sewing Sewer, TopoDS_Shape Sewed, int FreeEdges) SewFaces(
        List<TopoDS_Face> faces, double tol, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var sewer = new BRepBuilderAPI_Sewing(tol);
        foreach (var f in faces) sewer.Add(f);
        if (cancellationToken.CanBeCanceled)
        {
            using var prog = new OcctProgressBridge(cancellationToken);
            using var range = prog.Start();
            sewer.Perform(range);
            cancellationToken.ThrowIfCancellationRequested();
        }
        else
        {
            sewer.Perform();
        }
        var sewed = sewer.SewedShape();
        BRepLib.BuildCurves3d(sewed, 1e-7);
        int freeEdges = CountFreeEdges(sewed);
        return (sewer, sewed, freeEdges);
    }

    private static TopoDS_Shape? TryHealSolid(TopoDS_Shape shape)
    {
        try
        {
            var repaired = new List<TopoDS_Shape>();
            var shEx = new TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_SHELL);
            while (shEx.More())
            {
                var fixer = new ShapeFix_Shell(TopoDS.Shell(shEx.Current()));
                fixer.FixFaceMode() = 1;
                fixer.FixOrientationMode() = 1;
                fixer.Perform();

                var inner = new TopExp_Explorer(fixer.Shape(), TopAbs_ShapeEnum.TopAbs_SHELL);
                while (inner.More())
                {
                    var sh = TopoDS.Shell(inner.Current());
                    sh.Closed(true);
                    var ms = new BRepBuilderAPI_MakeSolid(sh);
                    if (ms.IsDone())
                    {
                        var sol = ms.Solid();
                        var vp = new GProp_GProps();
                        BRepGProp.VolumeProperties(sol, vp, true);
                        if (vp.Mass() < 0) sol = TopoDS.Solid(sol.Reversed());
                        repaired.Add(sol);
                    }
                    inner.Next();
                }
                shEx.Next();
            }

            if (repaired.Count == 0) return null;
            if (repaired.Count == 1) return repaired[0];

            var bld = new BRep_Builder();
            var comp = new TopoDS_Compound();
            bld.MakeCompound(comp);
            foreach (var r in repaired) bld.Add(comp, r);
            return comp;
        }
        catch
        {
            return null;
        }
    }

    private static TopoDS_Compound WrapInCompound(TopoDS_Shape shape)
    {
        var bld = new BRep_Builder();
        var comp = new TopoDS_Compound();
        bld.MakeCompound(comp);
        bld.Add(comp, shape);
        return comp;
    }

    public static int CountFreeEdges(TopoDS_Shape shape)
    {
        var map = new TopTools_IndexedDataMapOfShapeListOfShape();
        TopExp.MapShapesAndAncestors(shape, TopAbs_ShapeEnum.TopAbs_EDGE, TopAbs_ShapeEnum.TopAbs_FACE, map);
        int free = 0;
        for (int i = 1; i <= map.Extent(); i++)
        {
            if (map.FindFromIndex(i).Extent() == 1)
            {
                var edge = TopoDS.Edge(map.FindKey(i));
                if (!BRep_Tool.Degenerated(edge)) free++;
            }
        }
        return free;
    }

    public static int CountShapes(TopoDS_Shape shape, TopAbs_ShapeEnum kind)
    {
        int n = 0;
        var ex = new TopExp_Explorer(shape, kind);
        while (ex.More()) { n++; ex.Next(); }
        return n;
    }

    public static int CountUniqueEdges(TopoDS_Shape shape)
    {
        var map = new TopTools_IndexedMapOfShape();
        TopExp.MapShapes(shape, TopAbs_ShapeEnum.TopAbs_EDGE, map);
        return map.Extent();
    }

    private static List<FreeformFaceSummary> ExtractFaceSummaries(TopoDS_Shape shape)
    {
        var summaries = new List<FreeformFaceSummary>();
        var fex = new TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_FACE);
        int id = 0;
        while (fex.More())
        {
            var face = TopoDS.Face(fex.Current());
            double area = 0.0;
            double[] center = [0, 0, 0];
            double[] normal = [0, 0, 1];
            string kind = "nurbs";
            try
            {
                var sp = new GProp_GProps();
                BRepGProp.SurfaceProperties(face, sp, 1e-4);
                area = Math.Max(0.0, sp.Mass());
                var adapt = new BRepAdaptor_Surface(face, true);
                kind = adapt.GetType() == GeomAbs_SurfaceType.GeomAbs_Plane ? "plane" : "nurbs";
                double uMid = 0.5 * (adapt.FirstUParameter() + adapt.LastUParameter());
                double vMid = 0.5 * (adapt.FirstVParameter() + adapt.LastVParameter());
                var p = adapt.Value(uMid, vMid);
                center = [p.X(), p.Y(), p.Z()];
                var d1p = new gp_Pnt();
                var du = new gp_Vec();
                var dv = new gp_Vec();
                adapt.D1(uMid, vMid, ref d1p, ref du, ref dv);
                var n = Vec3.Cross(new Vec3(du.X(), du.Y(), du.Z()), new Vec3(dv.X(), dv.Y(), dv.Z()));
                if (n.Length > 1e-12)
                {
                    n = n.Normalized();
                    if (face.Orientation() == TopAbs_Orientation.TopAbs_REVERSED) n = -n;
                    normal = [n.X, n.Y, n.Z];
                }
            }
            catch
            {
                // Keep safe fallback metrics if OCCT evaluation fails on a degenerate patch.
            }
            summaries.Add(new FreeformFaceSummary(id++, area, center, normal, kind));
            fex.Next();
        }
        return summaries;
    }

    private static FreeformDeviationReport MeasureTwoWayDeviation(
        TopoDS_Shape shape,
        MeshData referenceMesh,
        SpatialSurfaceIndex referenceIndex,
        bool measureSurfaceToMesh,
        CancellationToken cancellationToken = default)
    {
        if (referenceMesh.TriangleCount == 0 || referenceMesh.Vertices.Length == 0)
            return new FreeformDeviationReport(0, 0, 0, 0, 0, 0);

        double diag = referenceMesh.Diagonal;
        double minDeflection = double.IsFinite(diag) && diag > 0.0 && diag < 50.0
            ? Math.Max(1e-5, diag * 0.00025)
            : 0.05;
        double deflection = Math.Clamp(diag * 0.00025, minDeflection, 0.4);
        var meshed = OcctCompat.MeshShapeCopy(shape, deflection, isRelative: false, angularDeflection: 0.25,
                                              cancellationToken: cancellationToken);

        var surfPts = new List<Vec3>();
        var surfTris = new List<(Vec3 A, Vec3 B, Vec3 C)>();
        var fex = new TopExp_Explorer(meshed, TopAbs_ShapeEnum.TopAbs_FACE);
        while (fex.More())
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = TopoDS.Face(fex.Current());
            var loc = new TopLoc_Location();
            var tri = BRep_Tool.Triangulation(face, loc);
            if (tri is not null)
            {
                var trsf = loc.Transformation();
                int nNodes = tri.NbNodes();
                var nodes = new Vec3[nNodes + 1];
                for (int i = 1; i <= nNodes; i++)
                {
                    var p = tri.Node(i).Transformed(trsf);
                    nodes[i] = new Vec3(p.X(), p.Y(), p.Z());
                    surfPts.Add(nodes[i]);
                }
                int nTris = tri.NbTriangles();
                for (int i = 1; i <= nTris; i++)
                {
                    var t = tri.Triangle(i);
                    int i1 = 0, i2 = 0, i3 = 0;
                    t.Get(ref i1, ref i2, ref i3);
                    surfTris.Add((nodes[i1], nodes[i2], nodes[i3]));
                }
            }
            fex.Next();
        }

        if (surfTris.Count == 0)
            return new FreeformDeviationReport(0, 0, 0, 0, 0, 0);

        // Build spatial index over tessellated NURBS shape for mesh -> NURBS distance
        var nVerts = new Vec3[surfTris.Count * 3];
        var nIdx = new int[surfTris.Count * 3];
        for (int i = 0; i < surfTris.Count; i++)
        {
            nVerts[i * 3] = surfTris[i].A; nIdx[i * 3] = i * 3;
            nVerts[i * 3 + 1] = surfTris[i].B; nIdx[i * 3 + 1] = i * 3 + 1;
            nVerts[i * 3 + 2] = surfTris[i].C; nIdx[i * 3 + 2] = i * 3 + 2;
        }
        var nurbsMesh = new MeshData { Vertices = nVerts, Indices = nIdx };
        var nurbsIndex = new SpatialSurfaceIndex(nurbsMesh, maxDimCells: 64);

        var m2s = new List<double>(8192);
        int mStep = Math.Max(1, referenceMesh.Vertices.Length / 8000);
        for (int i = 0; i < referenceMesh.Vertices.Length; i += mStep)
            m2s.Add(nurbsIndex.ClosestPoint(referenceMesh.Vertices[i]).Dist);
        m2s.Sort();

        double s2mMed = 0, s2mP95 = 0, s2mMax = 0;
        if (measureSurfaceToMesh && surfPts.Count > 0)
        {
            var s2m = new List<double>(8192);
            int sStep = Math.Max(1, surfPts.Count / 8000);
            for (int i = 0; i < surfPts.Count; i += sStep)
                s2m.Add(referenceIndex.ClosestPoint(surfPts[i]).Dist);
            s2m.Sort();
            s2mMed = Percentile(s2m, 0.50);
            s2mP95 = Percentile(s2m, 0.95);
            s2mMax = s2m.Count > 0 ? s2m[^1] : 0;
        }

        return new FreeformDeviationReport(
            MeshToNurbsMedianMm: Percentile(m2s, 0.50),
            MeshToNurbsP95Mm: Percentile(m2s, 0.95),
            MeshToNurbsMaxMm: m2s.Count > 0 ? m2s[^1] : 0,
            NurbsToMeshMedianMm: s2mMed,
            NurbsToMeshP95Mm: s2mP95,
            NurbsToMeshMaxMm: s2mMax);
    }

    private static double Percentile(List<double> sorted, double q) =>
        sorted.Count == 0 ? 0 : sorted[Math.Min(sorted.Count - 1, (int)(sorted.Count * q))];
}
