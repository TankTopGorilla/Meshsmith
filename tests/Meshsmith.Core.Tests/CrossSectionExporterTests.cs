using System.Globalization;
using Meshsmith.Core.Export;
using OCC.Core.BRepAlgoAPI;
using OCC.Core.BRepBuilderAPI;
using OCC.Core.BRepPrimAPI;
using OCC.Core.Geom;
using OCC.Core.gp;
using OCC.Core.TColgp;
using OCC.Core.TColStd;
using OCC.Core.TopoDS;
using Xunit;

namespace Meshsmith.Core.Tests;

public sealed class CrossSectionExporterTests
{
    private static TopoDS_Shape BuildBoxWithVerticalBore()
    {
        var box = new BRepPrimAPI_MakeBox(40.0, 30.0, 20.0).Solid();
        var cylAx = new gp_Ax2(new gp_Pnt(20.0, 15.0, -5.0), new gp_Dir(0, 0, 1));
        var cyl = new BRepPrimAPI_MakeCylinder(cylAx, 6.0, 30.0).Solid();
        var cut = new BRepAlgoAPI_Cut(box, cyl);
        cut.Build();
        Assert.True(cut.IsDone());
        return cut.Shape();
    }

    [Fact]
    public void ExportAll_slices_box_with_bore_into_six_valid_dxf_and_svg_files()
    {
        NativeLoader.Configure();
        var shape = BuildBoxWithVerticalBore();
        string outDir = Path.Combine(Path.GetTempPath(), $"meshsmith-sections-{Guid.NewGuid():N}");
        try
        {
            var result = CrossSectionExporter.ExportAll(shape, outDir, baseName: "bracket");

            Assert.Equal(6, result.WrittenFiles.Count);
            Assert.True(result.TotalEntities >= 10, $"Expected >= 10 total section entities, got {result.TotalEntities}");
            Assert.True(result.EntitiesPerPlane["xy"] >= 5, $"Expected >= 5 XY entities (4 lines + 1 circle), got {result.EntitiesPerPlane["xy"]}");
            Assert.True(result.EntitiesPerPlane["xz"] >= 4);
            Assert.True(result.EntitiesPerPlane["yz"] >= 4);

            foreach (string file in result.WrittenFiles)
                Assert.True(File.Exists(file), $"Missing expected section file: {file}");

            string xyDxf = File.ReadAllText(Path.Combine(outDir, "bracket-xy.dxf"));
            Assert.Contains("SECTION\n2\nHEADER", xyDxf);
            Assert.Contains("$ACADVER\n1\nAC1009", xyDxf);
            Assert.Contains("$INSUNITS\n70\n4", xyDxf);
            Assert.Contains("SECTION\n2\nENTITIES", xyDxf);
            Assert.Contains("\n0\nLINE\n", xyDxf);
            Assert.Contains("\n0\nCIRCLE\n", xyDxf);
            Assert.Contains("\n0\nENDSEC\n0\nEOF", xyDxf);

            // Verify invariant decimal formatting and exact circle geometry (center (20,15), radius 6).
            var lines = xyDxf.Split('\n', StringSplitOptions.RemoveEmptyEntries);
            bool foundCircle = false;
            double circCx = double.NaN, circCy = double.NaN, circR = double.NaN;
            bool inCircle = false;
            for (int i = 0; i + 1 < lines.Length; i += 2)
            {
                if (int.TryParse(lines[i].Trim(), NumberStyles.Integer, CultureInfo.InvariantCulture, out int code))
                {
                    string val = lines[i + 1].Trim();
                    if (code == 0)
                    {
                        inCircle = val == "CIRCLE";
                        if (inCircle) foundCircle = true;
                    }
                    else if (code is 10 or 20 or 30 or 11 or 21 or 31 or 40 or 50 or 51)
                    {
                        Assert.DoesNotContain(',', val);
                        Assert.True(double.TryParse(val, NumberStyles.Float, CultureInfo.InvariantCulture, out double parsed),
                            $"Invalid invariant float '{val}' for DXF group {code}");
                        if (inCircle)
                        {
                            if (code == 10) circCx = parsed;
                            else if (code == 20) circCy = parsed;
                            else if (code == 40) circR = parsed;
                        }
                    }
                }
            }
            Assert.True(foundCircle, "Expected CIRCLE entity in XY DXF.");
            Assert.InRange(circCx, 19.99, 20.01);
            Assert.InRange(circCy, 14.99, 15.01);
            Assert.InRange(circR, 5.99, 6.01);

            string xySvg = File.ReadAllText(Path.Combine(outDir, "bracket-xy.svg"));
            Assert.Contains("<svg", xySvg);
            Assert.Contains("viewBox=", xySvg);
            Assert.Contains("<line ", xySvg);
            Assert.Contains("<circle ", xySvg);
            Assert.Contains("mm", xySvg);

            string xzDxf = File.ReadAllText(Path.Combine(outDir, "bracket-xz.dxf"));
            Assert.Contains("\n0\nLINE\n", xzDxf);
            Assert.Contains("\n0\nEOF", xzDxf);
        }
        finally
        {
            if (Directory.Exists(outDir)) Directory.Delete(outDir, true);
        }
    }

    [Fact]
    public void ExportAll_exports_partial_arc_and_bspline_polyline_entities()
    {
        NativeLoader.Configure();
        // Extrude a closed planar profile containing a cubic B-spline edge + straight edges so XY slice yields POLYLINE + LINE.
        var poles = new TColgp_Array1OfPnt(1, 4);
        poles.SetValue(1, new gp_Pnt(0, 0, 0));
        poles.SetValue(2, new gp_Pnt(10, 6, 0));
        poles.SetValue(3, new gp_Pnt(20, 6, 0));
        poles.SetValue(4, new gp_Pnt(30, 0, 0));
        var knots = new TColStd_Array1OfReal(1, 2);
        knots.SetValue(1, 0.0); knots.SetValue(2, 1.0);
        var mults = new TColStd_Array1OfInteger(1, 2);
        mults.SetValue(1, 4); mults.SetValue(2, 4);
        var bs = new Geom_BSplineCurve(poles, knots, mults, 3);

        // Also include a half-circle arc on the opposite side.
        var arcAx = new gp_Ax2(new gp_Pnt(15, 20, 0), new gp_Dir(0, 0, 1));
        var circ = new gp_Circ(arcAx, 15.0);

        var e0 = new BRepBuilderAPI_MakeEdge(bs).Edge();
        var e1 = new BRepBuilderAPI_MakeEdge(new gp_Pnt(30, 0, 0), new gp_Pnt(30, 20, 0)).Edge();
        var e2 = new BRepBuilderAPI_MakeEdge(circ, 0.0, Math.PI).Edge();
        var e3 = new BRepBuilderAPI_MakeEdge(new gp_Pnt(0, 20, 0), new gp_Pnt(0, 0, 0)).Edge();

        var wire = new BRepBuilderAPI_MakeWire(e0, e1, e2, e3).Wire();
        var face = new BRepBuilderAPI_MakeFace(wire, true).Face();
        var prism = new BRepPrimAPI_MakePrism(face, new gp_Vec(0, 0, 16.0)).Shape();

        string outDir = Path.Combine(Path.GetTempPath(), $"meshsmith-sec-curves-{Guid.NewGuid():N}");
        try
        {
            var res = CrossSectionExporter.ExportAll(prism, outDir, baseName: "profile", planeOffsetsMm: new[] { 8.0, 10.0, 15.0 });
            Assert.Equal(6, res.WrittenFiles.Count);

            string xyDxf = File.ReadAllText(Path.Combine(outDir, "profile-xy.dxf"));
            Assert.Contains("\n0\nLINE\n", xyDxf);
            Assert.Contains("\n0\nARC\n", xyDxf);
            Assert.Contains("\n0\nPOLYLINE\n", xyDxf);
            Assert.Contains("\n0\nVERTEX\n", xyDxf);
            Assert.Contains("\n0\nSEQEND\n", xyDxf);

            // Verify exact 2D CCW arc geometry: center (15,20), radius 15, start ~0 deg, end ~180 deg.
            var dxfLines = xyDxf.Split('\n', StringSplitOptions.RemoveEmptyEntries);
            bool inArc = false, foundArc = false;
            double ax = double.NaN, ay = double.NaN, ar = double.NaN, a0 = double.NaN, a1 = double.NaN;
            for (int i = 0; i + 1 < dxfLines.Length; i += 2)
            {
                if (!int.TryParse(dxfLines[i].Trim(), NumberStyles.Integer, CultureInfo.InvariantCulture, out int code))
                    continue;
                string val = dxfLines[i + 1].Trim();
                if (code == 0)
                {
                    inArc = val == "ARC";
                    if (inArc) foundArc = true;
                }
                else if (inArc && double.TryParse(val, NumberStyles.Float, CultureInfo.InvariantCulture, out double d))
                {
                    if (code == 10) ax = d;
                    else if (code == 20) ay = d;
                    else if (code == 40) ar = d;
                    else if (code == 50) a0 = d;
                    else if (code == 51) a1 = d;
                }
            }
            Assert.True(foundArc, "Expected ARC entity in profile XY DXF.");
            Assert.InRange(ax, 14.99, 15.01);
            Assert.InRange(ay, 19.99, 20.01);
            Assert.InRange(ar, 14.99, 15.01);
            Assert.True(a0 < 0.1 || a0 > 359.9, $"Expected CCW arc start ~0 deg, got {a0}");
            Assert.InRange(a1, 179.9, 180.1);

            string xySvg = File.ReadAllText(Path.Combine(outDir, "profile-xy.svg"));
            Assert.Contains("<line ", xySvg);
            Assert.Contains("<path d=\"M ", xySvg);
            Assert.Contains("<polyline points=\"", xySvg);
        }
        finally
        {
            if (Directory.Exists(outDir)) Directory.Delete(outDir, true);
        }
    }

    [Fact]
    public void ExportFromStepFile_roundtrips_AP242_step_file()
    {
        NativeLoader.Configure();
        var shape = BuildBoxWithVerticalBore();
        string workDir = Path.Combine(Path.GetTempPath(), $"meshsmith-sec-step-{Guid.NewGuid():N}");
        Directory.CreateDirectory(workDir);
        string stepPath = Path.Combine(workDir, "part.step");
        string secDir = Path.Combine(workDir, "sections");
        try
        {
            StepExporter.Write(shape, stepPath, StepSchema.Ap242);
            var res = CrossSectionExporter.ExportFromStepFile(stepPath, secDir, baseName: "stepsec");

            Assert.Equal(6, res.WrittenFiles.Count);
            Assert.True(res.TotalEntities >= 10);
            string xyDxf = File.ReadAllText(Path.Combine(secDir, "stepsec-xy.dxf"));
            Assert.Contains("\n0\nLINE\n", xyDxf);
            Assert.Contains("\n0\nCIRCLE\n", xyDxf);
        }
        finally
        {
            if (Directory.Exists(workDir)) Directory.Delete(workDir, true);
        }
    }

    [Fact]
    public void ExportAll_handles_empty_slices_submm_tall_narrow_parts_and_sanitizes_basename()
    {
        NativeLoader.Configure();
        string outDir = Path.Combine(Path.GetTempPath(), $"meshsmith-sec-edge-{Guid.NewGuid():N}");
        try
        {
            // 1. Out-of-bounds empty slices produce valid DXF/SVG with zero crashes and sanitized baseName.
            var box = new BRepPrimAPI_MakeBox(10.0, 10.0, 10.0).Solid();
            var emptyRes = CrossSectionExporter.ExportAll(
                box, outDir, baseName: @"../../evil\part",
                planeOffsetsMm: new[] { 999.0, -999.0, 999.0 });

            Assert.Equal(6, emptyRes.WrittenFiles.Count);
            Assert.Equal(0, emptyRes.TotalEntities);
            string fullOutDir = Path.GetFullPath(outDir);
            foreach (var f in emptyRes.WrittenFiles)
            {
                Assert.True(File.Exists(f));
                Assert.StartsWith(fullOutDir, Path.GetFullPath(f), StringComparison.OrdinalIgnoreCase);
            }

            // 2. Sub-mm + tall narrow slice: zero negative-zero "-0.00", title font fits inside viewBox width.
            var tallSubMm = new BRepPrimAPI_MakeBox(new gp_Pnt(-0.1, -0.5, -0.5), new gp_Pnt(0.1, 0.5, 0.5)).Shape();
            string subDir = Path.Combine(outDir, "submm");
            var subRes = CrossSectionExporter.ExportAll(
                tallSubMm, subDir, baseName: "micro",
                planeOffsetsMm: new[] { -1e-12, 0.0, 0.0 });

            Assert.Equal(6, subRes.WrittenFiles.Count);
            string xySvg = File.ReadAllText(Path.Combine(subDir, "micro-xy.svg"));
            Assert.DoesNotContain("-0.00 mm", xySvg, StringComparison.Ordinal);
            Assert.DoesNotContain("NaN", xySvg, StringComparison.Ordinal);

            // Parse viewBox width and title font-size to confirm title cannot overflow viewBox horizontally.
            var vbMatch = System.Text.RegularExpressions.Regex.Match(xySvg, @"viewBox=""([^""]+)""");
            var fsMatch = System.Text.RegularExpressions.Regex.Match(xySvg, @"font-size=""([^""]+)""");
            Assert.True(vbMatch.Success && fsMatch.Success);
            double vbW = double.Parse(vbMatch.Groups[1].Value.Split(' ')[2], CultureInfo.InvariantCulture);
            double fontSize = double.Parse(fsMatch.Groups[1].Value, CultureInfo.InvariantCulture);
            Assert.True(fontSize * 0.62 * 55 <= vbW * 0.96,
                $"SVG title overflows viewBox: fontSize={fontSize}, vbW={vbW}");
        }
        finally
        {
            if (Directory.Exists(outDir)) Directory.Delete(outDir, true);
        }
    }
}
