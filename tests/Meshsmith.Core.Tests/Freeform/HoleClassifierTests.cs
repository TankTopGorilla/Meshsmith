using Meshsmith.Core.Freeform;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Xunit;
using Xunit.Abstractions;

namespace Meshsmith.Core.Tests.Freeform;

public sealed class HoleClassifierTests(ITestOutputHelper output)
{
    private static Vec3[] MakeCircleLoop(double radius, int count, double zCurveRadius = 0.0)
    {
        var pts = new Vec3[count];
        for (int i = 0; i < count; i++)
        {
            double ang = 2.0 * Math.PI * i / count;
            double x = radius * Math.Cos(ang);
            double y = radius * Math.Sin(ang);
            double z = zCurveRadius > 0.0
                ? Math.Sqrt(Math.Max(0.0, zCurveRadius * zCurveRadius - x * x)) - zCurveRadius
                : 0.0;
            pts[i] = new Vec3(x, y, z);
        }
        return pts;
    }

    [Fact]
    public void ClassifiesCircularHolesSlotsAndMachinedRectanglesAsMountingHoles()
    {
        // Flat Ø4 mm, Ø6 mm, Ø12 mm circular mounting holes
        foreach (double diameter in new[] { 4.0, 6.0, 12.0 })
        {
            var cls = HoleClassifier.Classify(MakeCircleLoop(diameter * 0.5, 20));
            output.WriteLine($"Flat Ø{diameter} mm: {cls}");
            Assert.Equal(HoleKind.MountingHole, cls.Kind);
            Assert.True(cls.Circularity >= 0.90);
            Assert.True(cls.PlanarityRmsRatio < 1e-6);
            Assert.False(HoleClassifier.ShouldFill(cls, preserveMountingHoles: true));
            Assert.True(HoleClassifier.ShouldFill(cls, preserveMountingHoles: false));
        }

        // Ø8 mm circular bore on a Ø50 mm curved cylinder (R_cyl = 25 mm)
        var curvedCls = HoleClassifier.Classify(MakeCircleLoop(4.0, 24, zCurveRadius: 25.0));
        output.WriteLine($"Curved cyl Ø8 mm: {curvedCls}");
        Assert.Equal(HoleKind.MountingHole, curvedCls.Kind);
        Assert.True(curvedCls.Circularity >= 0.85);
        Assert.True(curvedCls.PlanarityRmsRatio <= 0.05);
        Assert.False(HoleClassifier.ShouldFill(curvedCls, preserveMountingHoles: true));

        // 2:1 stadium/oblong mounting slot
        var slotPts = new List<Vec3>();
        for (int i = 0; i < 8; i++)
        {
            double ang = -Math.PI * 0.5 + Math.PI * i / 7;
            slotPts.Add(new Vec3(3.0 + 3.0 * Math.Cos(ang), 3.0 * Math.Sin(ang), 0.0));
        }
        for (int i = 0; i < 8; i++)
        {
            double ang = Math.PI * 0.5 + Math.PI * i / 7;
            slotPts.Add(new Vec3(-3.0 + 3.0 * Math.Cos(ang), 3.0 * Math.Sin(ang), 0.0));
        }
        var slotCls = HoleClassifier.Classify(slotPts);
        output.WriteLine($"Stadium slot: {slotCls}");
        Assert.Equal(HoleKind.MountingHole, slotCls.Kind);
        Assert.False(HoleClassifier.ShouldFill(slotCls, preserveMountingHoles: true));

        // Clean machined rectangular cutout (16 edges, 8 x 6 mm, 4 crisp 90 deg corners)
        var rectPts = new List<Vec3>();
        for (int i = 0; i < 4; i++) rectPts.Add(new Vec3(i * 2.0, 0.0, 0.0));
        for (int i = 0; i < 4; i++) rectPts.Add(new Vec3(8.0, i * 1.5, 0.0));
        for (int i = 0; i < 4; i++) rectPts.Add(new Vec3(8.0 - i * 2.0, 6.0, 0.0));
        for (int i = 0; i < 4; i++) rectPts.Add(new Vec3(0.0, 6.0 - i * 1.5, 0.0));
        var rectCls = HoleClassifier.Classify(rectPts);
        output.WriteLine($"Machined rect: {rectCls}");
        Assert.Equal(HoleKind.MountingHole, rectCls.Kind);
        Assert.True(rectCls.CornerRegularity >= 0.70);
    }

    [Fact]
    public void ClassifiesJaggedPinholesTearsCracksAndTinyDropoutsAsScannerPinholes()
    {
        // 4-edge single missing grid cell
        var quad = new Vec3[] { new(0, 0, 0), new(2, 0, 0), new(2, 2, 0), new(0, 2, 0) };
        var quadCls = HoleClassifier.Classify(quad);
        Assert.Equal(HoleKind.ScannerPinhole, quadCls.Kind);
        Assert.True(HoleClassifier.ShouldFill(quadCls, preserveMountingHoles: true));

        // 16-edge jagged star pinhole
        var star = new Vec3[16];
        for (int i = 0; i < 16; i++)
        {
            double ang = 2.0 * Math.PI * i / 16;
            double r = (i % 2 == 0) ? 2.5 : 0.7;
            star[i] = new Vec3(r * Math.Cos(ang), r * Math.Sin(ang), 0.0);
        }
        var starCls = HoleClassifier.Classify(star);
        output.WriteLine($"Jagged star: {starCls}");
        Assert.Equal(HoleKind.ScannerPinhole, starCls.Kind);
        Assert.True(HoleClassifier.ShouldFill(starCls, preserveMountingHoles: true));

        // Narrow 10:1 crack/slit
        var slit = new List<Vec3>();
        for (int i = 0; i < 10; i++) slit.Add(new Vec3(i, 0, 0));
        slit.Add(new Vec3(10, 0, 0));
        for (int i = 10; i >= 1; i--) slit.Add(new Vec3(i, 1, 0));
        slit.Add(new Vec3(0, 1, 0));
        var slitCls = HoleClassifier.Classify(slit);
        output.WriteLine($"Narrow slit: {slitCls}");
        Assert.Equal(HoleKind.ScannerPinhole, slitCls.Kind);

        // Non-planar 3D tear
        var tear = new Vec3[16];
        for (int i = 0; i < 16; i++)
        {
            double ang = 2.0 * Math.PI * i / 16;
            tear[i] = new Vec3(3.0 * Math.Cos(ang), 3.0 * Math.Sin(ang), 2.0 * Math.Sin(2.0 * ang));
        }
        var tearCls = HoleClassifier.Classify(tear);
        output.WriteLine($"Non-planar tear: {tearCls}");
        Assert.Equal(HoleKind.ScannerPinhole, tearCls.Kind);
        Assert.True(tearCls.PlanarityRmsRatio > 0.15);
    }

    [Fact]
    public void ScanCleanerPreservesCircularMountingHoleOnFlatPlateWhileFillingJaggedPinhole()
    {
        // 200 x 150 mm flat plate (diag = 250 mm, 0.08 * diag = 20 mm >= default 18 mm)
        // with:
        //  (1) Ø4.6 mm circular mounting hole (P ~ 14.45 mm <= 18 mm -> evaluated by HoleClassifier!)
        //  (2) Irregular L-shaped jagged scanner pinhole (P ~ 10 mm <= 18 mm -> MUST be filled!)
        var plate = BuildSheetWithCircularHoleAndJaggedPinhole(
            widthMm: 200.0, heightMm: 150.0, cellMm: 1.0,
            holeCx: 60.0, holeCy: 75.0, holeRadiusMm: 2.3,
            pinholeI: 130, pinholeJ: 70,
            surfaceZ: (_, _) => 0.0);

        // Default PreserveMountingHoles = true
        var (cleanKeep, repKeep) = ScanCleaner.Clean(plate, new ScanCleanOptions(DenoiseIterations: 0));
        output.WriteLine($"Flat plate default (preserve=true): {repKeep.Describe()}");

        Assert.Equal(1, repKeep.HolesFilled); // jagged pinhole filled
        Assert.Equal(1, repKeep.MountingHolesPreserved); // Ø4.6 mm mounting hole preserved
        Assert.Equal(2, repKeep.OpenLoopsPreserved); // outer perimeter + Ø4.6 mm hole
        Assert.DoesNotContain(true, MeshTopology.Build(cleanKeep).NonManifold);

        // Explicit opt-out PreserveMountingHoles = false -> fills BOTH mounting hole and pinhole
        var (cleanFillAll, repFillAll) = ScanCleaner.Clean(plate, new ScanCleanOptions(
            DenoiseIterations: 0, PreserveMountingHoles: false));
        output.WriteLine($"Flat plate fill-all (preserve=false): {repFillAll.Describe()}");

        Assert.Equal(2, repFillAll.HolesFilled);
        Assert.Equal(0, repFillAll.MountingHolesPreserved);
        Assert.Equal(1, repFillAll.OpenLoopsPreserved); // outer perimeter only
        Assert.DoesNotContain(true, MeshTopology.Build(cleanFillAll).NonManifold);
    }

    [Fact]
    public void ScanCleanerPreserves12MmMountingHoleUnderRaisedThresholdAndFillsWhenOptedOut()
    {
        // 260 x 200 mm plate (diag = 328 mm) with Ø12 mm circular mounting hole (P ~ 37.7 mm)
        // and a larger irregular jagged pinhole (P ~ 14 mm) under MaxHolePerimeterMm = 50.0.
        var plate = BuildSheetWithCircularHoleAndJaggedPinhole(
            widthMm: 260.0, heightMm: 200.0, cellMm: 2.0,
            holeCx: 90.0, holeCy: 100.0, holeRadiusMm: 6.0,
            pinholeI: 90, pinholeJ: 50,
            surfaceZ: (_, _) => 0.0);

        var (_, repKeep) = ScanCleaner.Clean(plate, new ScanCleanOptions(
            MaxHolePerimeterMm: 50.0, DenoiseIterations: 0, PreserveMountingHoles: true));
        output.WriteLine($"Ø12 mm preserve=true: {repKeep.Describe()}");

        Assert.Equal(1, repKeep.HolesFilled);
        Assert.Equal(1, repKeep.MountingHolesPreserved);
        Assert.Equal(2, repKeep.OpenLoopsPreserved);

        var (_, repFill) = ScanCleaner.Clean(plate, new ScanCleanOptions(
            MaxHolePerimeterMm: 50.0, DenoiseIterations: 0, PreserveMountingHoles: false));
        output.WriteLine($"Ø12 mm preserve=false: {repFill.Describe()}");

        Assert.Equal(2, repFill.HolesFilled);
        Assert.Equal(0, repFill.MountingHolesPreserved);
        Assert.Equal(1, repFill.OpenLoopsPreserved);
    }

    [Fact]
    public void ScanCleanerPreservesCircularMountingHoleOnCurvedCylinderShell()
    {
        // Curved cylindrical shell arc: width 160 mm along cylinder axis Y, 120 mm arc along X on R = 45 mm cylinder
        // (diag ~ 188 mm, 0.08 * diag ~ 15.0 mm -> Ø4.4 mm hole has P ~ 13.8 mm <= 15.0 mm!).
        const double cylR = 45.0;
        var curvedShell = BuildCurvedCylinderPatchWithHoleAndPinhole(
            arcWidthMm: 80.0, axialLenMm: 180.0, cylRadiusMm: cylR, cellMm: 1.0,
            holeRadiusMm: 2.2);

        var (cleanKeep, repKeep) = ScanCleaner.Clean(curvedShell, new ScanCleanOptions(
            DenoiseIterations: 0, PreserveMountingHoles: true));
        output.WriteLine($"Curved cylinder preserve=true: {repKeep.Describe()}");

        Assert.Equal(1, repKeep.HolesFilled); // jagged pinhole filled
        Assert.Equal(1, repKeep.MountingHolesPreserved); // curved-surface Ø4.4 mm bore preserved
        Assert.Equal(2, repKeep.OpenLoopsPreserved); // outer border + mounting bore
        Assert.DoesNotContain(true, MeshTopology.Build(cleanKeep).NonManifold);

        var (cleanFill, repFill) = ScanCleaner.Clean(curvedShell, new ScanCleanOptions(
            DenoiseIterations: 0, PreserveMountingHoles: false));
        output.WriteLine($"Curved cylinder preserve=false: {repFill.Describe()}");

        Assert.Equal(2, repFill.HolesFilled);
        Assert.Equal(0, repFill.MountingHolesPreserved);
        Assert.Equal(1, repFill.OpenLoopsPreserved);
        Assert.DoesNotContain(true, MeshTopology.Build(cleanFill).NonManifold);
    }

    private static MeshData BuildSheetWithCircularHoleAndJaggedPinhole(
        double widthMm, double heightMm, double cellMm,
        double holeCx, double holeCy, double holeRadiusMm,
        int pinholeI, int pinholeJ,
        Func<double, double, double> surfaceZ)
    {
        int nx = (int)Math.Round(widthMm / cellMm);
        int ny = (int)Math.Round(heightMm / cellMm);
        int cols = nx + 1;

        var verts = new Vec3[(nx + 1) * (ny + 1)];
        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            double x = i * cellMm, y = j * cellMm;
            verts[j * cols + i] = new Vec3(x, y, surfaceZ(x, y));
        }

        bool SkipCell(int i, int j)
        {
            double cx = (i + 0.5) * cellMm;
            double cy = (j + 0.5) * cellMm;
            double dx = cx - holeCx, dy = cy - holeCy;
            if (dx * dx + dy * dy <= holeRadiusMm * holeRadiusMm) return true;

            // Irregular L-shaped 4-cell jagged pinhole (10 edges, reflex -90 deg corner -> ScannerPinhole)
            if ((i == pinholeI && j == pinholeJ) ||
                (i == pinholeI + 1 && j == pinholeJ) ||
                (i == pinholeI + 2 && j == pinholeJ) ||
                (i == pinholeI && j == pinholeJ + 1))
                return true;

            return false;
        }

        var idx = new List<int>(nx * ny * 6);
        var edgeUse = new Dictionary<(int, int), int>(nx * ny * 3);
        void Inc(int u, int v)
        {
            var k = u < v ? (u, v) : (v, u);
            edgeUse[k] = edgeUse.TryGetValue(k, out int c) ? c + 1 : 1;
        }

        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            if (SkipCell(i, j)) continue;
            int a = j * cols + i, b = a + 1, c = a + cols + 1, d = a + cols;
            idx.Add(a); idx.Add(b); idx.Add(c);
            idx.Add(a); idx.Add(c); idx.Add(d);
            Inc(a, b); Inc(b, c); Inc(c, a);
            Inc(a, c); Inc(c, d); Inc(d, a);
        }

        // Snap circular hole boundary vertices cleanly onto the exact machined circle.
        var openVerts = new HashSet<int>();
        foreach (var ((u, v), cnt) in edgeUse)
        {
            if (cnt != 1) continue;
            openVerts.Add(u);
            openVerts.Add(v);
        }

        foreach (int v in openVerts)
        {
            var p = verts[v];
            double dx = p.X - holeCx, dy = p.Y - holeCy;
            double dist = Math.Sqrt(dx * dx + dy * dy);
            if (dist > 1e-6 && dist <= holeRadiusMm + cellMm * 1.6)
            {
                double sx = holeCx + dx * (holeRadiusMm / dist);
                double sy = holeCy + dy * (holeRadiusMm / dist);
                verts[v] = new Vec3(sx, sy, surfaceZ(sx, sy));
            }
        }

        return new MeshData { Vertices = verts, Indices = idx.ToArray() };
    }

    private static MeshData BuildCurvedCylinderPatchWithHoleAndPinhole(
        double arcWidthMm, double axialLenMm, double cylRadiusMm, double cellMm, double holeRadiusMm)
    {
        int nx = (int)Math.Round(arcWidthMm / cellMm);
        int ny = (int)Math.Round(axialLenMm / cellMm);
        int cols = nx + 1;
        double halfArc = arcWidthMm * 0.5;
        double holeS = 0.0;
        double holeY = axialLenMm * 0.35;
        int pinI = nx / 2;
        int pinJ = (int)(ny * 0.72);

        Vec3 OnCyl(double s, double y)
        {
            double theta = s / cylRadiusMm;
            return new Vec3(cylRadiusMm * Math.Sin(theta), y, cylRadiusMm * Math.Cos(theta));
        }

        var verts = new Vec3[(nx + 1) * (ny + 1)];
        var sCoords = new double[(nx + 1) * (ny + 1)];
        var yCoords = new double[(nx + 1) * (ny + 1)];

        for (int j = 0; j <= ny; j++)
        for (int i = 0; i <= nx; i++)
        {
            double s = -halfArc + i * cellMm;
            double y = j * cellMm;
            int id = j * cols + i;
            sCoords[id] = s;
            yCoords[id] = y;
            verts[id] = OnCyl(s, y);
        }

        bool SkipCell(int i, int j)
        {
            double s = -halfArc + (i + 0.5) * cellMm;
            double y = (j + 0.5) * cellMm;
            double ds = s - holeS, dy = y - holeY;
            if (ds * ds + dy * dy <= holeRadiusMm * holeRadiusMm) return true;

            // Irregular L-shaped pinhole on curved cylinder wall
            if ((i == pinI && j == pinJ) ||
                (i == pinI + 1 && j == pinJ) ||
                (i == pinI + 2 && j == pinJ) ||
                (i == pinI && j == pinJ + 1))
                return true;

            return false;
        }

        var idx = new List<int>(nx * ny * 6);
        var edgeUse = new Dictionary<(int, int), int>(nx * ny * 3);
        void Inc(int u, int v)
        {
            var k = u < v ? (u, v) : (v, u);
            edgeUse[k] = edgeUse.TryGetValue(k, out int c) ? c + 1 : 1;
        }

        for (int j = 0; j < ny; j++)
        for (int i = 0; i < nx; i++)
        {
            if (SkipCell(i, j)) continue;
            int a = j * cols + i, b = a + 1, c = a + cols + 1, d = a + cols;
            idx.Add(a); idx.Add(b); idx.Add(c);
            idx.Add(a); idx.Add(c); idx.Add(d);
            Inc(a, b); Inc(b, c); Inc(c, a);
            Inc(a, c); Inc(c, d); Inc(d, a);
        }

        var openVerts = new HashSet<int>();
        foreach (var ((u, v), cnt) in edgeUse)
        {
            if (cnt != 1) continue;
            openVerts.Add(u);
            openVerts.Add(v);
        }

        foreach (int v in openVerts)
        {
            double ds = sCoords[v] - holeS;
            double dy = yCoords[v] - holeY;
            double dist = Math.Sqrt(ds * ds + dy * dy);
            if (dist > 1e-6 && dist <= holeRadiusMm + cellMm * 1.6)
            {
                double ns = holeS + ds * (holeRadiusMm / dist);
                double nyVal = holeY + dy * (holeRadiusMm / dist);
                verts[v] = OnCyl(ns, nyVal);
            }
        }

        return new MeshData { Vertices = verts, Indices = idx.ToArray() };
    }
}
