using Meshsmith.Core.Report;
using Occt;

namespace Meshsmith.Core.Export;

/// <summary>
/// Tessellates an in-memory OCCT <see cref="TopoDS_Shape"/> inside the conversion worker and writes
/// a compact <c>part-preview.bin</c> file so the WPF UI renders the converted CAD solid and its
/// boundary edges without ever loading OCCT in the UI process.
/// </summary>
public static class PreviewMeshWriter
{
    private const int MaxEdgeSegments = 200_000;
    private const int MaxIsoSegments = 150_000;
    private const int MaxInteriorKnotsPerDirection = 5;
    private const int IsoSegmentsPerSpan = 10;
    private const int MaxIsoSegmentsPerCurve = 60;

    /// <summary>Computes adaptive linear deflection from the model's bounding diagonal so tiny
    /// parts stay crisp and 1.5 m automotive scans do not explode triangle counts.</summary>
    public static double AdaptiveDeflection(double diagonalMm) =>
        Math.Clamp(diagonalMm > 1e-6 ? diagonalMm * 0.001 : 0.2, 0.02, 1.5);

    public static PreviewMeshData BuildFromShape(TopoDS_Shape shape, double diagonalMm)
    {
        ArgumentNullException.ThrowIfNull(shape);

        double deflection = AdaptiveDeflection(diagonalMm);
        _ = new BRepMesh_IncrementalMesh(shape, deflection, false, 0.35);

        const int kindCount = 7;
        var posByKind = new List<float>[kindCount];
        var nrmByKind = new List<float>[kindCount];
        var curvByKind = new List<float>[kindCount];
        var idxByKind = new List<int>[kindCount];
        for (int k = 0; k < kindCount; k++)
        {
            posByKind[k] = new List<float>();
            nrmByKind[k] = new List<float>();
            curvByKind[k] = new List<float>();
            idxByKind[k] = new List<int>();
        }

        var faceExplorer = new TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_FACE);
        while (faceExplorer.More)
        {
            var face = (TopoDS_Face)faceExplorer.Current;
            var tri = BRep_Tool.Triangulation(face, out var loc);
            if (tri is not null && tri.NbNodes > 0 && tri.NbTriangles > 0)
            {
                BRepAdaptor_Surface? adaptor = TryCreateAdaptor(face);
                var kind = ClassifySurface(adaptor);
                var positions = posByKind[(int)kind];
                var normals = nrmByKind[(int)kind];
                var curvatures = curvByKind[(int)kind];
                var indices = idxByKind[(int)kind];

                int baseVertex = positions.Count / 3;
                var trsf = loc.Transformation;
                int nbNodes = tri.NbNodes;
                for (int i = 1; i <= nbNodes; i++)
                {
                    var p = tri.Node(i).Transformed(trsf);
                    positions.Add((float)p.X);
                    positions.Add((float)p.Y);
                    positions.Add((float)p.Z);
                }

                bool reversed = face.Orientation == TopAbs_Orientation.TopAbs_REVERSED;
                int nbTriangles = tri.NbTriangles;
                int baseIndexCount = indices.Count;
                for (int i = 1; i <= nbTriangles; i++)
                {
                    var t = tri.Triangle(i);
                    t.Get(out int i1, out int i2, out int i3);
                    if (reversed)
                    {
                        indices.Add(baseVertex + i1 - 1);
                        indices.Add(baseVertex + i3 - 1);
                        indices.Add(baseVertex + i2 - 1);
                    }
                    else
                    {
                        indices.Add(baseVertex + i1 - 1);
                        indices.Add(baseVertex + i2 - 1);
                        indices.Add(baseVertex + i3 - 1);
                    }
                }

                EvaluateFaceNormalsAndCurvature(
                    tri, adaptor, reversed, positions, baseVertex, indices, baseIndexCount,
                    nbNodes, normals, curvatures);
            }
            faceExplorer.Next();
        }

        var buckets = new List<PreviewSurfaceBucket>(kindCount);
        for (int k = 0; k < kindCount; k++)
        {
            if (idxByKind[k].Count > 0)
                buckets.Add(new PreviewSurfaceBucket(
                    (PreviewSurfaceKind)k,
                    posByKind[k].ToArray(),
                    idxByKind[k].ToArray(),
                    nrmByKind[k].ToArray(),
                    curvByKind[k].ToArray()));
        }

        var edgeSegments = ExtractEdgeSegments(shape);
        var isoSegments = ExtractIsoSegments(shape);
        GC.KeepAlive(shape);

        return new PreviewMeshData(buckets, edgeSegments, isoSegments);
    }

    public static void WriteFromShape(TopoDS_Shape shape, string path, double diagonalMm)
    {
        var data = BuildFromShape(shape, diagonalMm);
        PreviewMeshCodec.Write(path, data);
    }

    private static BRepAdaptor_Surface? TryCreateAdaptor(TopoDS_Face face)
    {
        try
        {
            return new BRepAdaptor_Surface(face, true);
        }
        catch
        {
            return null;
        }
    }

    private static PreviewSurfaceKind ClassifySurface(BRepAdaptor_Surface? adaptor)
    {
        if (adaptor is null) return PreviewSurfaceKind.Faceted;
        try
        {
            return adaptor.Type switch
            {
                GeomAbs_SurfaceType.GeomAbs_Plane => PreviewSurfaceKind.Plane,
                GeomAbs_SurfaceType.GeomAbs_Cylinder => PreviewSurfaceKind.Cylinder,
                GeomAbs_SurfaceType.GeomAbs_Cone => PreviewSurfaceKind.Cone,
                GeomAbs_SurfaceType.GeomAbs_Torus => PreviewSurfaceKind.Torus,
                GeomAbs_SurfaceType.GeomAbs_Sphere => PreviewSurfaceKind.Sphere,
                GeomAbs_SurfaceType.GeomAbs_BSplineSurface => PreviewSurfaceKind.Nurbs,
                GeomAbs_SurfaceType.GeomAbs_BezierSurface => PreviewSurfaceKind.Nurbs,
                _ => PreviewSurfaceKind.Faceted
            };
        }
        catch
        {
            return PreviewSurfaceKind.Faceted;
        }
    }

    private static void EvaluateFaceNormalsAndCurvature(
        Poly_Triangulation tri,
        BRepAdaptor_Surface? adaptor,
        bool reversed,
        List<float> positions,
        int baseVertex,
        List<int> indices,
        int baseIndexCount,
        int nbNodes,
        List<float> normalsOut,
        List<float> curvaturesOut)
    {
        var faceNormals = new float[nbNodes * 3];
        var faceCurvatures = new float[nbNodes];
        var hasNormal = new bool[nbNodes];
        int validNormalCount = 0;

        if (adaptor is not null && tri.HasUVNodes)
        {
            BRepLProp_SLProps? props = null;
            try
            {
                props = new BRepLProp_SLProps(adaptor, 2, 1e-6);
            }
            catch
            {
                props = null;
            }

            if (props is not null)
            {
                for (int i = 1; i <= nbNodes; i++)
                {
                    int v = i - 1;
                    try
                    {
                        var uv = tri.UVNode(i);
                        props.SetParameters(uv.X, uv.Y);

                        if (props.IsNormalDefined)
                        {
                            // BRepAdaptor_Surface already incorporates face.Location().Transformation(),
                            // so props.Normal is in world coordinates and must not be double-transformed.
                            var n = props.Normal;
                            double nx = n.X;
                            double ny = n.Y;
                            double nz = n.Z;
                            if (reversed)
                            {
                                nx = -nx;
                                ny = -ny;
                                nz = -nz;
                            }

                            double len = Math.Sqrt(nx * nx + ny * ny + nz * nz);
                            if (double.IsFinite(len) && len > 1e-9)
                            {
                                faceNormals[v * 3] = (float)(nx / len);
                                faceNormals[v * 3 + 1] = (float)(ny / len);
                                faceNormals[v * 3 + 2] = (float)(nz / len);
                                hasNormal[v] = true;
                                validNormalCount++;
                            }
                        }

                        if (props.IsCurvatureDefined)
                        {
                            // OCCT LProp_SLProps uses (D2 . N) / |D1|^2, which is negative on
                            // outward-convex surfaces (e.g. -1/R on a sphere). Negate so convex > 0
                            // (warm/red) and concave < 0 (cool/blue) relative to the outward normal.
                            double h = -props.MeanCurvature;
                            if (double.IsFinite(h))
                            {
                                if (reversed) h = -h;
                                float hf = (float)h;
                                faceCurvatures[v] = float.IsFinite(hf) ? hf : 0f;
                            }
                        }
                    }
                    catch
                    {
                        // Singular UV pole or degenerate derivative: leave for area-weighted fallback.
                    }
                }
            }
        }

        if (validNormalCount < nbNodes)
        {
            var accum = new double[nbNodes * 3];
            for (int t = baseIndexCount; t + 2 < indices.Count; t += 3)
            {
                int a = indices[t] - baseVertex;
                int b = indices[t + 1] - baseVertex;
                int c = indices[t + 2] - baseVertex;
                if ((uint)a >= (uint)nbNodes || (uint)b >= (uint)nbNodes || (uint)c >= (uint)nbNodes)
                    continue;

                int pa = indices[t] * 3;
                int pb = indices[t + 1] * 3;
                int pc = indices[t + 2] * 3;

                double abx = positions[pb] - positions[pa];
                double aby = positions[pb + 1] - positions[pa + 1];
                double abz = positions[pb + 2] - positions[pa + 2];
                double acx = positions[pc] - positions[pa];
                double acy = positions[pc + 1] - positions[pa + 1];
                double acz = positions[pc + 2] - positions[pa + 2];

                double nx = aby * acz - abz * acy;
                double ny = abz * acx - abx * acz;
                double nz = abx * acy - aby * acx;

                accum[a * 3] += nx; accum[a * 3 + 1] += ny; accum[a * 3 + 2] += nz;
                accum[b * 3] += nx; accum[b * 3 + 1] += ny; accum[b * 3 + 2] += nz;
                accum[c * 3] += nx; accum[c * 3 + 1] += ny; accum[c * 3 + 2] += nz;
            }

            for (int v = 0; v < nbNodes; v++)
            {
                if (hasNormal[v]) continue;
                double nx = accum[v * 3];
                double ny = accum[v * 3 + 1];
                double nz = accum[v * 3 + 2];
                double len = Math.Sqrt(nx * nx + ny * ny + nz * nz);
                if (double.IsFinite(len) && len > 1e-12)
                {
                    faceNormals[v * 3] = (float)(nx / len);
                    faceNormals[v * 3 + 1] = (float)(ny / len);
                    faceNormals[v * 3 + 2] = (float)(nz / len);
                }
                else
                {
                    faceNormals[v * 3] = 0f;
                    faceNormals[v * 3 + 1] = 0f;
                    faceNormals[v * 3 + 2] = 1f;
                }
            }
        }

        normalsOut.AddRange(faceNormals);
        curvaturesOut.AddRange(faceCurvatures);
    }

    private static float[] ExtractIsoSegments(TopoDS_Shape shape)
    {
        TopExp.MapShapes(shape, TopAbs_ShapeEnum.TopAbs_FACE, out var faceMap);
        int totalFaces = faceMap.Extent;
        if (totalFaces == 0) return Array.Empty<float>();

        var segments = new List<float>(Math.Min(totalFaces * 120, 120_000));

        for (int i = 1; i <= totalFaces; i++)
        {
            if (segments.Count / 6 >= MaxIsoSegments) break;

            var face = (TopoDS_Face)faceMap.FindKey(i);
            try
            {
                var adaptor = new BRepAdaptor_Surface(face, true);
                var surfType = adaptor.Type;
                if (surfType != GeomAbs_SurfaceType.GeomAbs_BSplineSurface &&
                    surfType != GeomAbs_SurfaceType.GeomAbs_BezierSurface)
                    continue;

                double u0 = adaptor.FirstUParameter;
                double u1 = adaptor.LastUParameter;
                double v0 = adaptor.FirstVParameter;
                double v1 = adaptor.LastVParameter;
                if (!double.IsFinite(u0) || !double.IsFinite(u1) ||
                    !double.IsFinite(v0) || !double.IsFinite(v1) ||
                    u1 - u0 <= 1e-9 || v1 - v0 <= 1e-9)
                    continue;

                Geom_BSplineSurface? bspline = surfType == GeomAbs_SurfaceType.GeomAbs_BSplineSurface
                    ? adaptor.BSpline
                    : null;

                var uIsoParams = CollectInteriorIsoParams(bspline, isU: true, u0, u1, out int uSpans);
                var vIsoParams = CollectInteriorIsoParams(bspline, isU: false, v0, v1, out int vSpans);

                BRepTopAdaptor_FClass2d? classifier = null;
                try
                {
                    classifier = new BRepTopAdaptor_FClass2d(face, 1e-6);
                }
                catch
                {
                    classifier = null;
                }

                int stepsAlongV = Math.Clamp(vSpans * IsoSegmentsPerSpan, IsoSegmentsPerSpan, MaxIsoSegmentsPerCurve);
                int stepsAlongU = Math.Clamp(uSpans * IsoSegmentsPerSpan, IsoSegmentsPerSpan, MaxIsoSegmentsPerCurve);

                // Constant-U isoparametric curves running along V.
                foreach (double uConst in uIsoParams)
                {
                    if (segments.Count / 6 >= MaxIsoSegments) break;
                    SampleIsoCurve(adaptor, classifier, isConstantU: true, uConst, v0, v1, stepsAlongV, segments);
                }

                // Constant-V isoparametric curves running along U.
                foreach (double vConst in vIsoParams)
                {
                    if (segments.Count / 6 >= MaxIsoSegments) break;
                    SampleIsoCurve(adaptor, classifier, isConstantU: false, vConst, u0, u1, stepsAlongU, segments);
                }
            }
            catch
            {
                // Skip degenerate NURBS/Bezier faces whose iso-curves cannot be evaluated.
            }
        }

        return segments.ToArray();
    }

    private static List<double> CollectInteriorIsoParams(
        Geom_BSplineSurface? bspline,
        bool isU,
        double t0,
        double t1,
        out int spanCount)
    {
        double span = t1 - t0;
        double edgeEps = span * 1e-3;
        var internalKnots = new List<double>();

        if (bspline is not null)
        {
            int nKnots = isU ? bspline.NbUKnots : bspline.NbVKnots;
            for (int k = 1; k <= nKnots; k++)
            {
                double kv = isU ? bspline.UKnot(k) : bspline.VKnot(k);
                if (kv > t0 + edgeEps && kv < t1 - edgeEps)
                {
                    if (internalKnots.Count == 0 || kv - internalKnots[^1] > edgeEps)
                        internalKnots.Add(kv);
                }
            }
        }

        spanCount = internalKnots.Count + 1;

        var selected = new List<double>(MaxInteriorKnotsPerDirection + 1);
        if (internalKnots.Count > MaxInteriorKnotsPerDirection)
        {
            for (int s = 0; s < MaxInteriorKnotsPerDirection; s++)
            {
                int idx = (int)((s + 0.5) * internalKnots.Count / MaxInteriorKnotsPerDirection);
                idx = Math.Clamp(idx, 0, internalKnots.Count - 1);
                double kv = internalKnots[idx];
                if (selected.Count == 0 || kv - selected[^1] > edgeEps)
                    selected.Add(kv);
            }
        }
        else
        {
            selected.AddRange(internalKnots);
        }

        double mid = 0.5 * (t0 + t1);
        double midMergeTol = span * 0.02;
        bool nearMid = false;
        for (int i = 0; i < selected.Count; i++)
        {
            if (Math.Abs(selected[i] - mid) <= midMergeTol)
            {
                nearMid = true;
                break;
            }
        }
        if (!nearMid)
        {
            selected.Add(mid);
            selected.Sort();
        }

        return selected;
    }

    private static void SampleIsoCurve(
        BRepAdaptor_Surface adaptor,
        BRepTopAdaptor_FClass2d? classifier,
        bool isConstantU,
        double fixedParam,
        double start,
        double end,
        int steps,
        List<float> segments)
    {
        double prevParam = start;
        var prevPt = isConstantU
            ? adaptor.Value(fixedParam, prevParam)
            : adaptor.Value(prevParam, fixedParam);

        for (int s = 1; s <= steps; s++)
        {
            if (segments.Count / 6 >= MaxIsoSegments) break;

            double curParam = start + (end - start) * s / steps;
            var curPt = isConstantU
                ? adaptor.Value(fixedParam, curParam)
                : adaptor.Value(curParam, fixedParam);

            bool inside = true;
            if (classifier is not null)
            {
                double midParam = 0.5 * (prevParam + curParam);
                var uvMid = isConstantU
                    ? new gp_Pnt2d(fixedParam, midParam)
                    : new gp_Pnt2d(midParam, fixedParam);
                try
                {
                    if (classifier.Perform(uvMid) == TopAbs_State.TopAbs_OUT)
                        inside = false;
                }
                catch
                {
                    // Treat classification errors conservatively as inside.
                }
            }

            if (inside)
            {
                segments.Add((float)prevPt.X);
                segments.Add((float)prevPt.Y);
                segments.Add((float)prevPt.Z);
                segments.Add((float)curPt.X);
                segments.Add((float)curPt.Y);
                segments.Add((float)curPt.Z);
            }

            prevParam = curParam;
            prevPt = curPt;
        }
    }

    private static float[] ExtractEdgeSegments(TopoDS_Shape shape)
    {
        TopExp.MapShapes(shape, TopAbs_ShapeEnum.TopAbs_EDGE, out var edgeMap);
        int totalEdges = edgeMap.Extent;
        if (totalEdges == 0) return Array.Empty<float>();

        int defaultCurveSteps = totalEdges > 8_000 ? 4 : totalEdges > 2_000 ? 8 : 14;
        var segments = new List<float>(Math.Min(totalEdges * 12, 120_000));

        for (int i = 1; i <= totalEdges; i++)
        {
            if (segments.Count / 6 >= MaxEdgeSegments) break;

            var edge = (TopoDS_Edge)edgeMap.FindKey(i);
            if (BRep_Tool.Degenerated(edge)) continue;

            try
            {
                var curve = new BRepAdaptor_Curve(edge);
                double t0 = curve.FirstParameter;
                double t1 = curve.LastParameter;
                if (!double.IsFinite(t0) || !double.IsFinite(t1) || Math.Abs(t1 - t0) < 1e-12)
                    continue;

                int steps = curve.Type switch
                {
                    GeomAbs_CurveType.GeomAbs_Line => 1,
                    GeomAbs_CurveType.GeomAbs_Circle or GeomAbs_CurveType.GeomAbs_Ellipse =>
                        Math.Clamp((int)Math.Ceiling(Math.Abs(t1 - t0) / 0.2), 6, Math.Max(6, defaultCurveSteps * 2)),
                    _ => defaultCurveSteps
                };

                var prev = curve.Value(t0);
                for (int s = 1; s <= steps; s++)
                {
                    double u = t0 + (t1 - t0) * s / steps;
                    var cur = curve.Value(u);
                    segments.Add((float)prev.X);
                    segments.Add((float)prev.Y);
                    segments.Add((float)prev.Z);
                    segments.Add((float)cur.X);
                    segments.Add((float)cur.Y);
                    segments.Add((float)cur.Z);
                    prev = cur;
                }
            }
            catch
            {
                // Skip topological edges without a valid 3D curve representation.
            }
        }

        return segments.ToArray();
    }
}
