using System.Globalization;
using System.Text;
using Meshsmith.Core.Geometry;
using OCC.Core.Bnd;
using OCC.Core.BRep;
using OCC.Core.BRepAdaptor;
using OCC.Core.BRepAlgoAPI;
using OCC.Core.BRepBndLib;
using OCC.Core.BRepBuilderAPI;
using OCC.Core.GeomAbs;
using OCC.Core.gp;
using OCC.Core.IFSelect;
using OCC.Core.STEPControl;
using OCC.Core.TopAbs;
using OCC.Core.TopExp;
using OCC.Core.TopoDS;
using OCC.Core.TopTools;

namespace Meshsmith.Core.Export;

public sealed record CrossSectionExportResult(
    IReadOnlyList<string> WrittenFiles,
    int TotalEntities,
    IReadOnlyDictionary<string, int> EntitiesPerPlane);

/// <summary>
/// Slices a B-Rep <see cref="TopoDS_Shape"/> (or STEP file) along the three principal planes
/// (XY, XZ, YZ) and exports valid CAD-importable ASCII DXF R12 (<c>AC1009</c>) sketches and
/// self-contained engineering SVG drawings in millimeters.
/// </summary>
public static class CrossSectionExporter
{
    private const double TwoPi = 2.0 * Math.PI;
    private const double RadToDeg = 180.0 / Math.PI;

    private abstract record SketchEntity2d;
    private sealed record Line2d(Vec2 Start, Vec2 End) : SketchEntity2d;
    private sealed record Circle2d(Vec2 Center, double Radius) : SketchEntity2d;
    private sealed record Arc2d(Vec2 Center, double Radius, double StartAngleRad, double EndAngleRad) : SketchEntity2d;
    private sealed record Polyline2d(IReadOnlyList<Vec2> Points, bool Closed) : SketchEntity2d;

    private readonly record struct SectionPlaneSpec(
        string Key,
        string AxisName,
        string ULabel,
        string VLabel,
        double OffsetMm,
        Vec3 Origin,
        Vec3 Normal,
        Vec3 UAxis,
        Vec3 VAxis);

    public static CrossSectionExportResult ExportAll(
        TopoDS_Shape shape,
        string outputDirectory,
        string baseName = "section",
        double[]? planeOffsetsMm = null,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(shape);
        ArgumentException.ThrowIfNullOrWhiteSpace(outputDirectory);
        if (shape.IsNull())
            throw new ArgumentException("Shape is null.", nameof(shape));

        cancellationToken.ThrowIfCancellationRequested();
        NativeLoader.Configure();

        Directory.CreateDirectory(outputDirectory);
        string safeBase = SanitizeBaseName(baseName);

        lock (NativeLoader.OcctGate)
        {
            var center = ComputeBoundingCenter(shape);

            double zOff = planeOffsetsMm is { Length: >= 1 } && double.IsFinite(planeOffsetsMm[0]) ? planeOffsetsMm[0] : center.Z;
            double yOff = planeOffsetsMm is { Length: >= 2 } && double.IsFinite(planeOffsetsMm[1]) ? planeOffsetsMm[1] : center.Y;
            double xOff = planeOffsetsMm is { Length: >= 3 } && double.IsFinite(planeOffsetsMm[2]) ? planeOffsetsMm[2] : center.X;

            var planes = new[]
            {
                new SectionPlaneSpec(
                    Key: "xy", AxisName: "Z", ULabel: "X", VLabel: "Y", OffsetMm: zOff,
                    Origin: new Vec3(0, 0, zOff), Normal: new Vec3(0, 0, 1),
                    UAxis: new Vec3(1, 0, 0), VAxis: new Vec3(0, 1, 0)),
                new SectionPlaneSpec(
                    Key: "xz", AxisName: "Y", ULabel: "X", VLabel: "Z", OffsetMm: yOff,
                    Origin: new Vec3(0, yOff, 0), Normal: new Vec3(0, 1, 0),
                    UAxis: new Vec3(1, 0, 0), VAxis: new Vec3(0, 0, 1)),
                new SectionPlaneSpec(
                    Key: "yz", AxisName: "X", ULabel: "Y", VLabel: "Z", OffsetMm: xOff,
                    Origin: new Vec3(xOff, 0, 0), Normal: new Vec3(1, 0, 0),
                    UAxis: new Vec3(0, 1, 0), VAxis: new Vec3(0, 0, 1))
            };

            var writtenFiles = new List<string>(6);
            var perPlane = new Dictionary<string, int>(3, StringComparer.OrdinalIgnoreCase);
            int totalEntities = 0;

            foreach (var plane in planes)
            {
                cancellationToken.ThrowIfCancellationRequested();

                var entities = SlicePlane(shape, plane, cancellationToken);
                perPlane[plane.Key] = entities.Count;
                totalEntities += entities.Count;

                string dxfPath = Path.Combine(outputDirectory, $"{safeBase}-{plane.Key}.dxf");
                string svgPath = Path.Combine(outputDirectory, $"{safeBase}-{plane.Key}.svg");

                WriteDxfR12(dxfPath, entities);
                WriteSvg(svgPath, plane, entities);

                writtenFiles.Add(dxfPath);
                writtenFiles.Add(svgPath);
            }

            GC.KeepAlive(shape);
            return new CrossSectionExportResult(writtenFiles, totalEntities, perPlane);
        }
    }

    public static CrossSectionExportResult ExportFromStepFile(
        string stepPath,
        string outputDirectory,
        string baseName = "section",
        double[]? planeOffsetsMm = null,
        CancellationToken cancellationToken = default)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(stepPath);
        if (!File.Exists(stepPath))
            throw new FileNotFoundException($"STEP file not found: '{stepPath}'.", stepPath);

        cancellationToken.ThrowIfCancellationRequested();
        NativeLoader.Configure();

        lock (NativeLoader.OcctGate)
        {
            var reader = new STEPControl_Reader();
            var readStatus = reader.ReadFile(stepPath);
            if (readStatus != IFSelect_ReturnStatus.IFSelect_RetDone)
                throw new InvalidOperationException($"Could not read STEP file '{stepPath}': {readStatus}.");

            if (reader.TransferRoots() <= 0)
                throw new InvalidOperationException($"STEP file '{stepPath}' contains no transferable roots.");

            var shape = reader.OneShape();
            if (shape is null || shape.IsNull())
                throw new InvalidOperationException($"STEP file '{stepPath}' produced a null shape.");

            var result = ExportAll(shape, outputDirectory, baseName, planeOffsetsMm, cancellationToken);
            GC.KeepAlive(shape);
            GC.KeepAlive(reader);
            return result;
        }
    }

    private static string SanitizeBaseName(string? baseName)
    {
        if (string.IsNullOrWhiteSpace(baseName))
            return "section";

        string leaf = Path.GetFileName(baseName.Trim());
        if (string.IsNullOrWhiteSpace(leaf))
            return "section";

        var invalid = Path.GetInvalidFileNameChars();
        var sb = new StringBuilder(leaf.Length);
        foreach (char ch in leaf)
        {
            sb.Append(Array.IndexOf(invalid, ch) >= 0 || ch is '/' or '\\' ? '_' : ch);
        }
        string cleaned = sb.ToString().Trim('.', ' ');
        return string.IsNullOrWhiteSpace(cleaned) ? "section" : cleaned;
    }

    private static Vec3 ComputeBoundingCenter(TopoDS_Shape shape)
    {
        var box = new Bnd_Box();
        try
        {
            BRepBndLib.AddOptimal(shape, ref box, true, false);
        }
        catch
        {
            box = new Bnd_Box();
        }

        if (box.IsVoid())
            BRepBndLib.Add(shape, ref box);

        if (box.IsVoid())
            return Vec3.Zero;

        double xMin = box.GetXMin();
        double yMin = box.GetYMin();
        double zMin = box.GetZMin();
        double xMax = box.GetXMax();
        double yMax = box.GetYMax();
        double zMax = box.GetZMax();

        GC.KeepAlive(box);
        GC.KeepAlive(shape);

        if (!double.IsFinite(xMin) || !double.IsFinite(xMax) ||
            !double.IsFinite(yMin) || !double.IsFinite(yMax) ||
            !double.IsFinite(zMin) || !double.IsFinite(zMax))
            return Vec3.Zero;

        return new Vec3(0.5 * (xMin + xMax), 0.5 * (yMin + yMax), 0.5 * (zMin + zMax));
    }

    private static List<SketchEntity2d> SlicePlane(
        TopoDS_Shape shape,
        SectionPlaneSpec plane,
        CancellationToken cancellationToken)
    {
        var entities = new List<SketchEntity2d>();

        var gpOrigin = plane.Origin.ToPnt();
        var gpDir = new gp_Dir(plane.Normal.X, plane.Normal.Y, plane.Normal.Z);
        var gpPlane = new gp_Pln(gpOrigin, gpDir);
        var makeFace = new BRepBuilderAPI_MakeFace(gpPlane);
        var planeFace = makeFace.Face();

        var section = new BRepAlgoAPI_Section(shape, planeFace, false);
        section.ComputePCurveOn1(false);
        section.ComputePCurveOn2(false);
        section.Approximation(true);
        section.Build();

        if (!section.IsDone())
        {
            GC.KeepAlive(section);
            GC.KeepAlive(planeFace);
            GC.KeepAlive(makeFace);
            return entities;
        }

        var secShape = section.Shape();
        if (secShape is null || secShape.IsNull())
        {
            GC.KeepAlive(section);
            GC.KeepAlive(planeFace);
            GC.KeepAlive(makeFace);
            return entities;
        }

        var edgeMap = new TopTools_IndexedMapOfShape();
        TopExp.MapShapes(secShape, TopAbs_ShapeEnum.TopAbs_EDGE, edgeMap);
        int edgeCount = edgeMap.Extent();

        for (int i = 1; i <= edgeCount; i++)
        {
            if ((i & 63) == 0) cancellationToken.ThrowIfCancellationRequested();

            var edge = TopoDS.Edge(edgeMap.FindKey(i));
            if (BRep_Tool.Degenerated(edge)) continue;

            var extracted = ExtractEdgeEntity(edge, plane);
            if (extracted is not null)
                entities.Add(extracted);
        }

        GC.KeepAlive(edgeMap);
        GC.KeepAlive(secShape);
        GC.KeepAlive(section);
        GC.KeepAlive(planeFace);
        GC.KeepAlive(makeFace);
        return entities;
    }

    private static SketchEntity2d? ExtractEdgeEntity(TopoDS_Edge edge, SectionPlaneSpec plane)
    {
        try
        {
            var curve = new BRepAdaptor_Curve(edge);
            double t0 = curve.FirstParameter();
            double t1 = curve.LastParameter();
            if (!double.IsFinite(t0) || !double.IsFinite(t1) || Math.Abs(t1 - t0) < 1e-12)
                return null;

            Vec2 Project(gp_Pnt p) => new(
                p.X() * plane.UAxis.X + p.Y() * plane.UAxis.Y + p.Z() * plane.UAxis.Z,
                p.X() * plane.VAxis.X + p.Y() * plane.VAxis.Y + p.Z() * plane.VAxis.Z);

            var kind = curve.GetType();
            if (kind == GeomAbs_CurveType.GeomAbs_Line)
            {
                var p0 = Project(curve.Value(t0));
                var p1 = Project(curve.Value(t1));
                GC.KeepAlive(curve);
                if (!IsFinite(p0) || !IsFinite(p1) || (p1 - p0).Length < 1e-9)
                    return null;
                return new Line2d(p0, p1);
            }

            if (kind == GeomAbs_CurveType.GeomAbs_Circle)
            {
                var circ = curve.Circle();
                double radius = circ.Radius();
                var center = Project(circ.Location());
                if (double.IsFinite(radius) && radius > 1e-9 && IsFinite(center))
                {
                    double paramSpan = Math.Abs(t1 - t0);
                    if (paramSpan >= TwoPi - 1e-4)
                    {
                        GC.KeepAlive(curve);
                        return new Circle2d(center, radius);
                    }

                    // Partial circular arc: determine exact CCW angle convention in the 2D (U, V) plane
                    // from start, midpoint, and end projections so all 3 slicing planes stay orientation-exact.
                    var pStart = Project(curve.Value(t0));
                    var pMid = Project(curve.Value(0.5 * (t0 + t1)));
                    var pEnd = Project(curve.Value(t1));
                    GC.KeepAlive(curve);

                    if (IsFinite(pStart) && IsFinite(pMid) && IsFinite(pEnd))
                    {
                        double aStart = NormalizeAngle2Pi(Math.Atan2(pStart.Y - center.Y, pStart.X - center.X));
                        double aMid = NormalizeAngle2Pi(Math.Atan2(pMid.Y - center.Y, pMid.X - center.X));
                        double aEnd = NormalizeAngle2Pi(Math.Atan2(pEnd.Y - center.Y, pEnd.X - center.X));

                        double ccwEnd = NormalizeAngle2Pi(aEnd - aStart);
                        double ccwMid = NormalizeAngle2Pi(aMid - aStart);

                        double startRad, endRad, sweep;
                        if (ccwMid <= ccwEnd + 1e-5)
                        {
                            startRad = aStart;
                            endRad = aEnd;
                            sweep = ccwEnd;
                        }
                        else
                        {
                            startRad = aEnd;
                            endRad = aStart;
                            sweep = TwoPi - ccwEnd;
                        }

                        if (sweep > 1e-5 && sweep < TwoPi - 1e-5)
                            return new Arc2d(center, radius, startRad, endRad);
                    }
                }
            }

            // General curve (B-Spline, Bezier, Ellipse, Hyperbola, Parabola, or degenerate arc fallback):
            // adaptive chordal sampling into 16..48 polyline points.
            var sampled = SampleCurveAdaptive(curve, t0, t1, Project);
            GC.KeepAlive(curve);
            if (sampled.Count < 2)
                return null;

            bool closed = sampled.Count >= 3 && (sampled[^1] - sampled[0]).Length < 1e-6;
            if (closed && sampled.Count >= 4)
                sampled.RemoveAt(sampled.Count - 1);

            return new Polyline2d(sampled, closed);
        }
        catch
        {
            return null;
        }
    }

    private static List<Vec2> SampleCurveAdaptive(
        BRepAdaptor_Curve curve,
        double t0,
        double t1,
        Func<gp_Pnt, Vec2> project)
    {
        // Measure approximate curvature via coarse probe to choose 16..48 segments deterministically.
        const int ProbeSteps = 8;
        var probe = new Vec2[ProbeSteps + 1];
        for (int i = 0; i <= ProbeSteps; i++)
            probe[i] = project(curve.Value(t0 + (t1 - t0) * i / ProbeSteps));

        double totalTurn = 0.0;
        for (int i = 1; i < ProbeSteps; i++)
        {
            var d0 = probe[i] - probe[i - 1];
            var d1 = probe[i + 1] - probe[i];
            double l0 = d0.Length;
            double l1 = d1.Length;
            if (l0 < 1e-12 || l1 < 1e-12) continue;
            double cos = Math.Clamp((d0.X * d1.X + d0.Y * d1.Y) / (l0 * l1), -1.0, 1.0);
            totalTurn += Math.Acos(cos);
        }

        int steps = Math.Clamp(16 + (int)Math.Ceiling(totalTurn / (Math.PI / 16.0)), 16, 48);
        var pts = new List<Vec2>(steps + 1);
        for (int i = 0; i <= steps; i++)
        {
            double u = t0 + (t1 - t0) * i / steps;
            var p = project(curve.Value(u));
            if (!IsFinite(p)) continue;
            if (pts.Count == 0 || (p - pts[^1]).Length > 1e-9 || i == steps)
                pts.Add(p);
        }
        return pts;
    }

    private static void WriteDxfR12(string path, List<SketchEntity2d> entities)
    {
        var sb = new StringBuilder(entities.Count * 96 + 256);

        void Pair(int code, string value)
        {
            sb.Append(code.ToString(CultureInfo.InvariantCulture)).Append('\n');
            sb.Append(value).Append('\n');
        }

        void PairReal(int code, double value)
        {
            double clean = Math.Abs(value) < 1e-12 ? 0.0 : value;
            sb.Append(code.ToString(CultureInfo.InvariantCulture)).Append('\n');
            sb.Append(clean.ToString("G12", CultureInfo.InvariantCulture)).Append('\n');
        }

        Pair(0, "SECTION");
        Pair(2, "HEADER");
        Pair(9, "$ACADVER");
        Pair(1, "AC1009");
        Pair(9, "$INSUNITS");
        Pair(70, "4");
        Pair(0, "ENDSEC");

        Pair(0, "SECTION");
        Pair(2, "ENTITIES");

        foreach (var entity in entities)
        {
            switch (entity)
            {
                case Line2d line:
                    Pair(0, "LINE");
                    Pair(8, "SECTION");
                    PairReal(10, line.Start.X);
                    PairReal(20, line.Start.Y);
                    PairReal(30, 0.0);
                    PairReal(11, line.End.X);
                    PairReal(21, line.End.Y);
                    PairReal(31, 0.0);
                    break;

                case Circle2d circle:
                    Pair(0, "CIRCLE");
                    Pair(8, "SECTION");
                    PairReal(10, circle.Center.X);
                    PairReal(20, circle.Center.Y);
                    PairReal(30, 0.0);
                    PairReal(40, circle.Radius);
                    break;

                case Arc2d arc:
                    Pair(0, "ARC");
                    Pair(8, "SECTION");
                    PairReal(10, arc.Center.X);
                    PairReal(20, arc.Center.Y);
                    PairReal(30, 0.0);
                    PairReal(40, arc.Radius);
                    PairReal(50, arc.StartAngleRad * RadToDeg);
                    PairReal(51, arc.EndAngleRad * RadToDeg);
                    break;

                case Polyline2d poly:
                    if (poly.Points.Count < 2) break;
                    Pair(0, "POLYLINE");
                    Pair(8, "SECTION");
                    Pair(66, "1");
                    PairReal(10, 0.0);
                    PairReal(20, 0.0);
                    PairReal(30, 0.0);
                    Pair(70, poly.Closed ? "1" : "0");
                    foreach (var pt in poly.Points)
                    {
                        Pair(0, "VERTEX");
                        Pair(8, "SECTION");
                        PairReal(10, pt.X);
                        PairReal(20, pt.Y);
                        PairReal(30, 0.0);
                    }
                    Pair(0, "SEQEND");
                    Pair(8, "SECTION");
                    break;
            }
        }

        Pair(0, "ENDSEC");
        Pair(0, "EOF");

        File.WriteAllText(path, sb.ToString(), new UTF8Encoding(encoderShouldEmitUTF8Identifier: false));
    }

    private static void WriteSvg(string path, SectionPlaneSpec plane, List<SketchEntity2d> entities)
    {
        Compute2dBounds(entities, out double minU, out double minV, out double maxU, out double maxV, out bool hasGeometry);

        if (!hasGeometry)
        {
            minU = -10.0; maxU = 10.0;
            minV = -10.0; maxV = 10.0;
        }

        double spanU = Math.Max(maxU - minU, 1e-4);
        double spanV = Math.Max(maxV - minV, 1e-4);
        double maxSpan = Math.Max(spanU, spanV);
        double margin = Math.Max(maxSpan * 0.14, 1e-4);

        double cleanOffset = double.IsFinite(plane.OffsetMm) && Math.Abs(plane.OffsetMm) >= 5e-3 ? plane.OffsetMm : 0.0;
        double cleanW = hasGeometry && double.IsFinite(maxU - minU) ? Math.Max(0.0, maxU - minU) : 0.0;
        double cleanH = hasGeometry && double.IsFinite(maxV - minV) ? Math.Max(0.0, maxV - minV) : 0.0;

        string title = string.Format(
            CultureInfo.InvariantCulture,
            "{0} Section ({1} = {2:F2} mm) · {3} entities · {4:F2}x{5:F2} mm",
            plane.Key.ToUpperInvariant(),
            plane.AxisName,
            cleanOffset,
            entities.Count,
            cleanW,
            cleanH);
        string axesNote = $"{plane.ULabel} horizontal · {plane.VLabel} vertical · units: mm";

        double vbX = minU - margin;
        double vbW = spanU + 2.0 * margin;

        // Bound fontSize to both horizontal viewBox width (preventing right-edge title clipping on
        // narrow or small-scale slices) and top/bottom margin height.
        double maxWidthBasedFont = (vbW * 0.90) / (Math.Max(title.Length, 24) * 0.62);
        double fontSize = Math.Max(Math.Min(Math.Min(maxSpan * 0.028, margin * 0.45), maxWidthBasedFont), 1e-5);
        double marginV = Math.Max(margin, fontSize * 2.4);

        double vbY = -(maxV + marginV);
        double vbH = spanV + 2.0 * marginV;

        double strokeW = Math.Max(maxSpan * 0.004, 1e-5);
        double axisStrokeW = strokeW * 0.55;

        static string F(double v)
        {
            double clean = Math.Abs(v) < 1e-12 ? 0.0 : v;
            return clean.ToString("0.######", CultureInfo.InvariantCulture);
        }

        var sb = new StringBuilder(entities.Count * 96 + 1024);
        sb.Append("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
        sb.Append("<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"")
          .Append(F(vbX)).Append(' ').Append(F(vbY)).Append(' ')
          .Append(F(vbW)).Append(' ').Append(F(vbH))
          .Append("\" width=\"800\" height=\"800\">\n");

        // Crisp dark engineering background.
        sb.Append("  <rect x=\"").Append(F(vbX)).Append("\" y=\"").Append(F(vbY))
          .Append("\" width=\"").Append(F(vbW)).Append("\" height=\"").Append(F(vbH))
          .Append("\" fill=\"#0f141b\"/>\n");

        // Geometry layer in upright engineering coordinates (+U right, +V up via scale(1,-1)).
        sb.Append("  <g transform=\"scale(1,-1)\">\n");

        // Subtle axis crosshairs through (0, 0).
        double xLeft = minU - margin * 0.8;
        double xRight = maxU + margin * 0.8;
        double yBot = minV - margin * 0.8;
        double yTop = maxV + margin * 0.8;
        sb.Append("    <g stroke=\"#2b3a4d\" stroke-width=\"").Append(F(axisStrokeW))
          .Append("\" stroke-dasharray=\"").Append(F(strokeW * 4.0)).Append(',').Append(F(strokeW * 3.0)).Append("\">\n");
        sb.Append("      <line x1=\"").Append(F(xLeft)).Append("\" y1=\"0\" x2=\"").Append(F(xRight)).Append("\" y2=\"0\"/>\n");
        sb.Append("      <line x1=\"0\" y1=\"").Append(F(yBot)).Append("\" x2=\"0\" y2=\"").Append(F(yTop)).Append("\"/>\n");
        sb.Append("    </g>\n");

        // Section contour entities.
        sb.Append("    <g fill=\"none\" stroke=\"#38bdf8\" stroke-width=\"").Append(F(strokeW))
          .Append("\" stroke-linecap=\"round\" stroke-linejoin=\"round\">\n");

        foreach (var entity in entities)
        {
            switch (entity)
            {
                case Line2d line:
                    sb.Append("      <line x1=\"").Append(F(line.Start.X))
                      .Append("\" y1=\"").Append(F(line.Start.Y))
                      .Append("\" x2=\"").Append(F(line.End.X))
                      .Append("\" y2=\"").Append(F(line.End.Y)).Append("\"/>\n");
                    break;

                case Circle2d circle:
                    sb.Append("      <circle cx=\"").Append(F(circle.Center.X))
                      .Append("\" cy=\"").Append(F(circle.Center.Y))
                      .Append("\" r=\"").Append(F(circle.Radius)).Append("\"/>\n");
                    break;

                case Arc2d arc:
                    double sx = arc.Center.X + arc.Radius * Math.Cos(arc.StartAngleRad);
                    double sy = arc.Center.Y + arc.Radius * Math.Sin(arc.StartAngleRad);
                    double ex = arc.Center.X + arc.Radius * Math.Cos(arc.EndAngleRad);
                    double ey = arc.Center.Y + arc.Radius * Math.Sin(arc.EndAngleRad);
                    double sweep = NormalizeAngle2Pi(arc.EndAngleRad - arc.StartAngleRad);
                    int largeArc = sweep > Math.PI ? 1 : 0;
                    // Inside scale(1,-1), sweep-flag=1 draws strictly CCW in mathematical (U,V) coordinates.
                    sb.Append("      <path d=\"M ").Append(F(sx)).Append(' ').Append(F(sy))
                      .Append(" A ").Append(F(arc.Radius)).Append(' ').Append(F(arc.Radius))
                      .Append(" 0 ").Append(largeArc).Append(" 1 ")
                      .Append(F(ex)).Append(' ').Append(F(ey)).Append("\"/>\n");
                    break;

                case Polyline2d poly:
                    if (poly.Points.Count < 2) break;
                    sb.Append("      <polyline points=\"");
                    for (int i = 0; i < poly.Points.Count; i++)
                    {
                        if (i > 0) sb.Append(' ');
                        sb.Append(F(poly.Points[i].X)).Append(',').Append(F(poly.Points[i].Y));
                    }
                    if (poly.Closed)
                    {
                        sb.Append(' ').Append(F(poly.Points[0].X)).Append(',').Append(F(poly.Points[0].Y));
                    }
                    sb.Append("\"/>\n");
                    break;
            }
        }

        sb.Append("    </g>\n");
        sb.Append("  </g>\n");

        // Upright engineering header and scale annotation (mm).
        double labelX = vbX + vbW * 0.04;
        double labelY = vbY + fontSize * 1.35;

        sb.Append("  <text x=\"").Append(F(labelX)).Append("\" y=\"").Append(F(labelY))
          .Append("\" fill=\"#cbd5e1\" font-family=\"ui-monospace, Consolas, monospace\" font-size=\"")
          .Append(F(fontSize)).Append("\">").Append(title).Append("</text>\n");

        sb.Append("  <text x=\"").Append(F(labelX)).Append("\" y=\"").Append(F(vbY + vbH - fontSize * 0.55))
          .Append("\" fill=\"#64748b\" font-family=\"ui-monospace, Consolas, monospace\" font-size=\"")
          .Append(F(fontSize * 0.85)).Append("\">").Append(axesNote).Append("</text>\n");

        sb.Append("</svg>\n");

        File.WriteAllText(path, sb.ToString(), new UTF8Encoding(encoderShouldEmitUTF8Identifier: false));
    }

    private static void Compute2dBounds(
        List<SketchEntity2d> entities,
        out double minU, out double minV, out double maxU, out double maxV,
        out bool hasGeometry)
    {
        double loU = double.PositiveInfinity;
        double loV = double.PositiveInfinity;
        double hiU = double.NegativeInfinity;
        double hiV = double.NegativeInfinity;
        bool any = false;

        void Include(double u, double v)
        {
            if (!double.IsFinite(u) || !double.IsFinite(v)) return;
            if (u < loU) loU = u;
            if (v < loV) loV = v;
            if (u > hiU) hiU = u;
            if (v > hiV) hiV = v;
            any = true;
        }

        foreach (var entity in entities)
        {
            switch (entity)
            {
                case Line2d line:
                    Include(line.Start.X, line.Start.Y);
                    Include(line.End.X, line.End.Y);
                    break;

                case Circle2d circle:
                    Include(circle.Center.X - circle.Radius, circle.Center.Y - circle.Radius);
                    Include(circle.Center.X + circle.Radius, circle.Center.Y + circle.Radius);
                    break;

                case Arc2d arc:
                    double sweep = NormalizeAngle2Pi(arc.EndAngleRad - arc.StartAngleRad);
                    const int ArcSamples = 16;
                    for (int i = 0; i <= ArcSamples; i++)
                    {
                        double a = arc.StartAngleRad + sweep * i / ArcSamples;
                        Include(arc.Center.X + arc.Radius * Math.Cos(a), arc.Center.Y + arc.Radius * Math.Sin(a));
                    }
                    break;

                case Polyline2d poly:
                    foreach (var p in poly.Points)
                        Include(p.X, p.Y);
                    break;
            }
        }

        minU = loU;
        minV = loV;
        maxU = hiU;
        maxV = hiV;
        hasGeometry = any;
    }

    private static double NormalizeAngle2Pi(double radians)
    {
        double a = radians % TwoPi;
        return a < 0.0 ? a + TwoPi : a;
    }

    private static bool IsFinite(Vec2 p) => double.IsFinite(p.X) && double.IsFinite(p.Y);
}
