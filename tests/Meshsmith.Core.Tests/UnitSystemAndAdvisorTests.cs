using System.Buffers.Binary;
using System.Text;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Import;
using Meshsmith.Core.Mesh;
using Xunit;

namespace Meshsmith.Core.Tests;

public sealed class UnitSystemAndAdvisorTests
{
    private static string TempFile(string ext) =>
        Path.Combine(Path.GetTempPath(), $"meshsmith-units-{Guid.NewGuid():N}{ext}");

    private static string ImportFixture(string name) =>
        Path.Combine(AppContext.BaseDirectory, "fixtures", "import", name);

    private static (Vec3 Min, Vec3 Max) Bounds(TriangleSoup soup)
    {
        var min = new Vec3(double.MaxValue, double.MaxValue, double.MaxValue);
        var max = new Vec3(double.MinValue, double.MinValue, double.MinValue);
        foreach (var p in soup.Points)
        {
            min = new Vec3(Math.Min(min.X, p.X), Math.Min(min.Y, p.Y), Math.Min(min.Z, p.Z));
            max = new Vec3(Math.Max(max.X, p.X), Math.Max(max.Y, p.Y), Math.Max(max.Z, p.Z));
        }
        return (min, max);
    }

    [Fact]
    public void InputUnitModeCliTokensAndMultipliersRoundTrip()
    {
        Assert.Equal("auto", InputUnitMode.Auto.ToCliToken());
        Assert.Equal("mm", InputUnitMode.Millimetres.ToCliToken());
        Assert.Equal("cm", InputUnitMode.Centimetres.ToCliToken());
        Assert.Equal("m", InputUnitMode.Metres.ToCliToken());
        Assert.Equal("in", InputUnitMode.Inches.ToCliToken());

        Assert.Null(InputUnitMode.Auto.ExplicitScaleToMillimetres());
        Assert.Equal(1.0, InputUnitMode.Millimetres.ExplicitScaleToMillimetres());
        Assert.Equal(10.0, InputUnitMode.Centimetres.ExplicitScaleToMillimetres());
        Assert.Equal(1000.0, InputUnitMode.Metres.ExplicitScaleToMillimetres());
        Assert.Equal(25.4, InputUnitMode.Inches.ExplicitScaleToMillimetres());

        foreach (var (token, expected) in new (string, InputUnitMode)[]
        {
            ("auto", InputUnitMode.Auto),
            ("mm", InputUnitMode.Millimetres),
            ("millimeters", InputUnitMode.Millimetres),
            ("cm", InputUnitMode.Centimetres),
            ("centimetres", InputUnitMode.Centimetres),
            ("m", InputUnitMode.Metres),
            ("meters", InputUnitMode.Metres),
            ("in", InputUnitMode.Inches),
            ("inches", InputUnitMode.Inches),
        })
        {
            Assert.True(InputUnitModeExtensions.TryParseCliToken(token, out var parsed));
            Assert.Equal(expected, parsed);
        }

        Assert.False(InputUnitModeExtensions.TryParseCliToken("km", out _));

        // 0.2.0 settings.json wire compatibility: Auto=0, Millimetres=1, Metres=2 must never shift.
        Assert.Equal(0, (int)InputUnitMode.Auto);
        Assert.Equal(1, (int)InputUnitMode.Millimetres);
        Assert.Equal(2, (int)InputUnitMode.Metres);

        // Out-of-range enum cast and non-finite UnitToMillimetres fall back cleanly to format default.
        var badEnum = new MeshReadOptions { UnitMode = (InputUnitMode)99 }.ResolveScale(formatDefaultIsMetres: true);
        Assert.Equal(1000.0, badEnum.ScaleToMillimetres, 6);
        Assert.False(badEnum.IsExplicitOverride);

        foreach (double badScale in new[] { double.NaN, double.PositiveInfinity, double.NegativeInfinity, 0.0, -5.0 })
        {
            var rBad = new MeshReadOptions { UnitToMillimetres = badScale }.ResolveScale(formatDefaultIsMetres: false);
            Assert.Equal(1.0, rBad.ScaleToMillimetres, 6);
            Assert.False(rBad.IsExplicitOverride);
        }

        // Degenerate / negative / non-finite bounds never crash or warn in MeshUnitAdvisor.
        Assert.Null(MeshUnitAdvisor.Analyze(1000, double.NaN, 1.0, 1.0, "STL", InputUnitMode.Auto));
        Assert.Null(MeshUnitAdvisor.Analyze(1000, double.PositiveInfinity, 1.0, 1.0, "STL", InputUnitMode.Auto));
        Assert.Null(MeshUnitAdvisor.Analyze(1000, -1.0, 1.0, 1.0, "STL", InputUnitMode.Auto));
        Assert.Null(MeshUnitAdvisor.Analyze(1000, 0.0, 0.0, 0.0, "STL", InputUnitMode.Auto));
        Assert.Null(MeshUnitAdvisor.Analyze(0, 0.05, 0.05, 0.05, "STL", InputUnitMode.Auto));
    }

    [Fact]
    public void ResolveScalePrecedenceHonoursUnitModeThenLegacyThenCustomThenFormatDefault()
    {
        // UnitMode wins over TreatNumbersAsMillimetres and UnitToMillimetres
        var opts1 = new MeshReadOptions
        {
            UnitMode = InputUnitMode.Inches,
            TreatNumbersAsMillimetres = false,
            UnitToMillimetres = 10.0
        };
        var r1 = opts1.ResolveScale(formatDefaultIsMetres: true);
        Assert.Equal(25.4, r1.ScaleToMillimetres, 6);
        Assert.Equal(InputUnitMode.Inches, r1.ResolvedMode);
        Assert.True(r1.IsExplicitOverride);

        // Explicit UnitMode.Auto overrides legacy flag and uses format default
        var optsAuto = new MeshReadOptions
        {
            UnitMode = InputUnitMode.Auto,
            TreatNumbersAsMillimetres = true
        };
        var rAutoGltf = optsAuto.ResolveScale(formatDefaultIsMetres: true);
        Assert.Equal(1000.0, rAutoGltf.ScaleToMillimetres, 6);
        Assert.Equal(InputUnitMode.Metres, rAutoGltf.ResolvedMode);
        Assert.False(rAutoGltf.IsExplicitOverride);

        // Legacy TreatNumbersAsMillimetres wins over UnitToMillimetres when UnitMode is null
        var optsLegacy = new MeshReadOptions
        {
            TreatNumbersAsMillimetres = false,
            UnitToMillimetres = 25.4
        };
        var rLegacy = optsLegacy.ResolveScale(formatDefaultIsMetres: false);
        Assert.Equal(1000.0, rLegacy.ScaleToMillimetres, 6);
        Assert.Equal(InputUnitMode.Metres, rLegacy.ResolvedMode);

        // Non-default UnitToMillimetres wins over format default when UnitMode and legacy are null
        var optsCustom = new MeshReadOptions { UnitToMillimetres = 10.0 };
        var rCustom = optsCustom.ResolveScale(formatDefaultIsMetres: false);
        Assert.Equal(10.0, rCustom.ScaleToMillimetres, 6);
        Assert.Equal(InputUnitMode.Centimetres, rCustom.ResolvedMode);

        // Arbitrary custom UnitToMillimetres
        var optsArb = new MeshReadOptions { UnitToMillimetres = 2.5 };
        var rArb = optsArb.ResolveScale(formatDefaultIsMetres: false);
        Assert.Equal(2.5, rArb.ScaleToMillimetres, 6);
        Assert.Null(rArb.ResolvedMode);

        // All defaults -> format default
        var rDefUnitless = new MeshReadOptions().ResolveScale(formatDefaultIsMetres: false);
        Assert.Equal(1.0, rDefUnitless.ScaleToMillimetres, 6);
        Assert.False(rDefUnitless.IsExplicitOverride);

        var rDefGltf = new MeshReadOptions().ResolveScale(formatDefaultIsMetres: true);
        Assert.Equal(1000.0, rDefGltf.ScaleToMillimetres, 6);
        Assert.False(rDefGltf.IsExplicitOverride);
    }

    [Theory]
    [InlineData(InputUnitMode.Auto, 1.0, "STL · millimetres")]
    [InlineData(InputUnitMode.Millimetres, 1.0, "STL · millimetres")]
    [InlineData(InputUnitMode.Centimetres, 10.0, "×10")]
    [InlineData(InputUnitMode.Metres, 1000.0, "×1000")]
    [InlineData(InputUnitMode.Inches, 25.4, "×25.4")]
    public void StlReaderSupportsAllFiveUnitModes(InputUnitMode mode, double expectedScale, string expectedNoteFragment)
    {
        string path = StlFixtures.WriteCube(2.0);
        var res = MeshReaderRegistry.Read(path, new MeshReadOptions { UnitMode = mode });

        Assert.Equal("STL", res.Format);
        Assert.Equal(expectedScale, res.AppliedScale, 6);
        Assert.Contains(expectedNoteFragment, res.UnitNote);

        var (mn, mx) = Bounds(res.Soup);
        Assert.Equal(2.0 * expectedScale, mx.X - mn.X, 3);
        Assert.Equal(2.0 * expectedScale, mx.Y - mn.Y, 3);
        Assert.Equal(2.0 * expectedScale, mx.Z - mn.Z, 3);
    }

    [Theory]
    [InlineData(InputUnitMode.Auto, 1.0, "OBJ · millimetres")]
    [InlineData(InputUnitMode.Millimetres, 1.0, "OBJ · millimetres")]
    [InlineData(InputUnitMode.Centimetres, 10.0, "×10")]
    [InlineData(InputUnitMode.Metres, 1000.0, "×1000")]
    [InlineData(InputUnitMode.Inches, 25.4, "×25.4")]
    public void ObjReaderSupportsAllFiveUnitModes(InputUnitMode mode, double expectedScale, string expectedNoteFragment)
    {
        string path = TempFile(".obj");
        File.WriteAllText(path, "v 0 0 0\nv 4 0 0\nv 4 3 0\nv 0 3 0\nf 1 2 3 4\n");
        try
        {
            var res = MeshReaderRegistry.Read(path, new MeshReadOptions { UnitMode = mode });
            Assert.Equal("OBJ", res.Format);
            Assert.Equal(expectedScale, res.AppliedScale, 6);
            Assert.Contains(expectedNoteFragment, res.UnitNote);
            var (mn, mx) = Bounds(res.Soup);
            Assert.Equal(4.0 * expectedScale, mx.X - mn.X, 3);
            Assert.Equal(3.0 * expectedScale, mx.Y - mn.Y, 3);
        }
        finally
        {
            File.Delete(path);
        }
    }

    [Theory]
    [InlineData(InputUnitMode.Auto, 1.0, "PLY · millimetres")]
    [InlineData(InputUnitMode.Millimetres, 1.0, "PLY · millimetres")]
    [InlineData(InputUnitMode.Centimetres, 10.0, "×10")]
    [InlineData(InputUnitMode.Metres, 1000.0, "×1000")]
    [InlineData(InputUnitMode.Inches, 25.4, "×25.4")]
    public void PlyReaderSupportsAllFiveUnitModesAsciiAndBinary(InputUnitMode mode, double expectedScale, string expectedNoteFragment)
    {
        string asciiPath = TempFile(".ply");
        string binPath = TempFile(".ply");
        File.WriteAllText(asciiPath, """
            ply
            format ascii 1.0
            element vertex 3
            property float x
            property float y
            property float z
            element face 1
            property list uchar int vertex_indices
            end_header
            0 0 0
            5 0 0
            0 2 0
            3 0 1 2
            """);

        string header =
            "ply\nformat binary_little_endian 1.0\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\n" +
            "element face 1\nproperty list uchar int vertex_indices\nend_header\n";
        using (var fs = File.Create(binPath))
        {
            fs.Write(Encoding.ASCII.GetBytes(header));
            Span<byte> b4 = stackalloc byte[4];
            foreach (float v in new float[] { 0, 0, 0, 5, 0, 0, 0, 2, 0 })
            {
                BinaryPrimitives.WriteSingleLittleEndian(b4, v);
                fs.Write(b4);
            }
            fs.WriteByte(3);
            foreach (int i in new[] { 0, 1, 2 })
            {
                BinaryPrimitives.WriteInt32LittleEndian(b4, i);
                fs.Write(b4);
            }
        }

        try
        {
            foreach (string path in new[] { asciiPath, binPath })
            {
                var res = MeshReaderRegistry.Read(path, new MeshReadOptions { UnitMode = mode });
                Assert.Equal("PLY", res.Format);
                Assert.Equal(expectedScale, res.AppliedScale, 6);
                Assert.Contains(expectedNoteFragment, res.UnitNote);
                var (mn, mx) = Bounds(res.Soup);
                Assert.Equal(5.0 * expectedScale, mx.X - mn.X, 3);
                Assert.Equal(2.0 * expectedScale, mx.Y - mn.Y, 3);
            }
        }
        finally
        {
            File.Delete(asciiPath);
            File.Delete(binPath);
        }
    }

    [Theory]
    [InlineData("cube_10.glb", "GLB", InputUnitMode.Auto, 1000.0, "×1000")]
    [InlineData("cube_10.glb", "GLB", InputUnitMode.Millimetres, 1.0, "treated as mm")]
    [InlineData("cube_10.glb", "GLB", InputUnitMode.Centimetres, 10.0, "×10")]
    [InlineData("cube_10.glb", "GLB", InputUnitMode.Metres, 1000.0, "×1000")]
    [InlineData("cube_10.glb", "GLB", InputUnitMode.Inches, 25.4, "×25.4")]
    [InlineData("cube_10.gltf", "glTF", InputUnitMode.Auto, 1000.0, "×1000")]
    [InlineData("cube_10.gltf", "glTF", InputUnitMode.Inches, 25.4, "×25.4")]
    [InlineData("cube_10.gltf", "glTF", InputUnitMode.Centimetres, 10.0, "×10")]
    public void GltfAndGlbReadersSupportAllFiveUnitModes(
        string fixture, string expectedFormat, InputUnitMode mode, double expectedScale, string expectedNoteFragment)
    {
        var res = MeshReaderRegistry.Read(ImportFixture(fixture), new MeshReadOptions { UnitMode = mode });

        Assert.Equal(expectedFormat, res.Format);
        Assert.Equal(expectedScale, res.AppliedScale, 6);
        Assert.Contains(expectedNoteFragment, res.UnitNote);

        // cube_10.glb / cube_10.gltf are 10 scene units across.
        var (mn, mx) = Bounds(res.Soup);
        Assert.Equal(10.0 * expectedScale, mx.X - mn.X, 2);
    }

    [Theory]
    [InlineData(InputUnitMode.Auto, 1.0, "treated as millimetres")]
    [InlineData(InputUnitMode.Millimetres, 1.0, "treated as millimetres")]
    [InlineData(InputUnitMode.Centimetres, 10.0, "×10")]
    [InlineData(InputUnitMode.Metres, 1000.0, "×1000")]
    [InlineData(InputUnitMode.Inches, 25.4, "×25.4")]
    public void FbxReaderSupportsAllFiveUnitModes(InputUnitMode mode, double expectedScale, string expectedNoteFragment)
    {
        var baseMm = MeshReaderRegistry.Read(ImportFixture("cube_10.fbx"), new MeshReadOptions());
        var res = MeshReaderRegistry.Read(ImportFixture("cube_10.fbx"), new MeshReadOptions { UnitMode = mode });

        Assert.Equal("FBX", res.Format);
        Assert.Equal(expectedScale, res.AppliedScale, 6);
        Assert.Contains(expectedNoteFragment, res.UnitNote);
        Assert.NotEmpty(res.Warnings);

        var (bMin, bMax) = Bounds(baseMm.Soup);
        var (mn, mx) = Bounds(res.Soup);
        Assert.Equal((bMax.X - bMin.X) * expectedScale, mx.X - mn.X, 2);
    }

    [Fact]
    public void LegacyTreatNumbersAsMillimetresRemainsBackwardsCompatible()
    {
        var glbAsMm = MeshReaderRegistry.Read(
            ImportFixture("cube_10.glb"),
            new MeshReadOptions { TreatNumbersAsMillimetres = true });
        Assert.Equal(1.0, glbAsMm.AppliedScale);
        Assert.Equal("glTF · metres · ×1 (treated as mm)", glbAsMm.UnitNote);

        var stlAsMetres = MeshReaderRegistry.Read(
            StlFixtures.WriteCube(2.0),
            new MeshReadOptions { TreatNumbersAsMillimetres = false });
        Assert.Equal(1000.0, stlAsMetres.AppliedScale);
        Assert.Equal("STL · metres (user override) · ×1000", stlAsMetres.UnitNote);
    }

    [Fact]
    public void MeshUnitAdvisorDetectsInchScaleHighResScan()
    {
        // Classic Flag_Pole_2_Scan signature: 4.8 x 3.7 x 2.8 inches, 25k triangles, unitless STL.
        var adv = MeshUnitAdvisor.Analyze(25_000, 4.8, 3.7, 2.8, "STL", InputUnitMode.Auto);

        Assert.NotNull(adv);
        Assert.Equal(InputUnitMode.Inches, adv!.SuggestedUnit);
        Assert.Null(adv.AlternateSuggestedUnit);
        Assert.InRange(adv.DiagonalMm, 6.6, 6.8);
        Assert.Contains("Inches", adv.Message);
    }

    [Fact]
    public void MeshUnitAdvisorSuggestsAlternateMetresForVerySmallHighResScan()
    {
        // High-res scan with diag ~2.12 (< 2.5 and >= 1.0): Inches primary, Metres alternate.
        var adv = MeshUnitAdvisor.Analyze(30_000, 1.5, 1.2, 0.9, "OBJ", InputUnitMode.Auto);

        Assert.NotNull(adv);
        Assert.Equal(InputUnitMode.Inches, adv!.SuggestedUnit);
        Assert.Equal(InputUnitMode.Metres, adv.AlternateSuggestedUnit);
    }

    [Fact]
    public void MeshUnitAdvisorDetectsTinyMetreScalePart()
    {
        // 80 x 50 x 30 mm exported in metres (0.08 x 0.05 x 0.03), both low-res and dense.
        var lowRes = MeshUnitAdvisor.Analyze(240, 0.08, 0.05, 0.03, "STL", InputUnitMode.Auto);
        Assert.NotNull(lowRes);
        Assert.Equal(InputUnitMode.Metres, lowRes!.SuggestedUnit);
        Assert.Equal(InputUnitMode.Inches, lowRes.AlternateSuggestedUnit);

        var dense = MeshUnitAdvisor.Analyze(40_000, 0.08, 0.05, 0.03, "PLY", InputUnitMode.Auto);
        Assert.NotNull(dense);
        Assert.Equal(InputUnitMode.Metres, dense!.SuggestedUnit);
        Assert.Equal(InputUnitMode.Inches, dense.AlternateSuggestedUnit);
    }

    [Fact]
    public void MeshUnitAdvisorDetectsExtremelyLargeMesh()
    {
        var glbHuge = MeshUnitAdvisor.Analyze(1200, 25_000.0, 15_000.0, 8_000.0, "GLB", InputUnitMode.Auto);
        Assert.NotNull(glbHuge);
        Assert.Equal(InputUnitMode.Millimetres, glbHuge!.SuggestedUnit);
        Assert.True(glbHuge.DiagonalMm > 20_000.0);
        Assert.Contains("Millimetres", glbHuge.Message);

        var stlHuge = MeshUnitAdvisor.Analyze(500, 30_000.0, 10_000.0, 5_000.0, "STL", InputUnitMode.Auto);
        Assert.NotNull(stlHuge);
        Assert.Equal(InputUnitMode.Millimetres, stlHuge!.SuggestedUnit);
    }

    [Fact]
    public void MeshUnitAdvisorStaysSilentOnNormalMmPartsAndExplicitOverrides()
    {
        // Normal mm-scale parts
        Assert.Null(MeshUnitAdvisor.Analyze(12, 10.0, 10.0, 10.0, "STL", InputUnitMode.Auto));
        Assert.Null(MeshUnitAdvisor.Analyze(25_000, 10.0, 10.0, 10.0, "STL", InputUnitMode.Auto));
        Assert.Null(MeshUnitAdvisor.Analyze(4_000, 25.1, 14.8, 8.0, "STL", InputUnitMode.Auto));
        Assert.Null(MeshUnitAdvisor.Analyze(120_000, 150.0, 100.0, 60.0, "PLY", InputUnitMode.Auto));

        // Explicit unit overrides must NEVER warn
        foreach (var mode in new[]
        {
            InputUnitMode.Millimetres,
            InputUnitMode.Centimetres,
            InputUnitMode.Metres,
            InputUnitMode.Inches
        })
        {
            Assert.Null(MeshUnitAdvisor.Analyze(25_000, 4.8, 3.7, 2.8, "STL", mode));
            Assert.Null(MeshUnitAdvisor.Analyze(240, 0.08, 0.05, 0.03, "OBJ", mode));
            Assert.Null(MeshUnitAdvisor.Analyze(1000, 30_000.0, 20_000.0, 10_000.0, "GLB", mode));
        }

        // MeshData overload works identically
        var tinyMesh = new MeshData
        {
            Vertices = [new(0, 0, 0), new(0.08, 0, 0), new(0, 0.05, 0.03)],
            Indices = [0, 1, 2]
        };
        var fromMesh = MeshUnitAdvisor.Analyze(tinyMesh, "STL", InputUnitMode.Auto);
        Assert.NotNull(fromMesh);
        Assert.Equal(InputUnitMode.Metres, fromMesh!.SuggestedUnit);
    }

    [Fact]
    public void NonFiniteVertices_AreRejectedByWelderBoundsRepairAndAllReaders_WithoutDestroyingValidTriangles()
    {
        var cubeTris = StlFixtures.Cube(10.0).ToList();
        Assert.Equal(12, cubeTris.Count);

        // 1. MeshWelder.Weld rejects NaN / Infinity / non-positive tolerances and strips non-finite triangles.
        var badPoints = new List<Vec3>();
        foreach (var (a, b, c) in cubeTris) { badPoints.Add(a); badPoints.Add(b); badPoints.Add(c); }
        badPoints.Add(new Vec3(double.NaN, 0, 0));
        badPoints.Add(new Vec3(1, 0, 0));
        badPoints.Add(new Vec3(0, 1, 0));
        badPoints.Add(new Vec3(double.PositiveInfinity, 0, 0));
        badPoints.Add(new Vec3(1, 1, 0));
        badPoints.Add(new Vec3(0, 1, 1));
        var mixedSoup = new TriangleSoup { Points = badPoints.ToArray() };

        foreach (double badTol in new[] { double.NaN, double.PositiveInfinity, double.NegativeInfinity, 0.0, -1e-6 })
            Assert.Throws<ArgumentOutOfRangeException>(() => MeshWelder.Weld(mixedSoup, badTol));

        var welded = MeshWelder.Weld(mixedSoup, 1e-6);
        Assert.Equal(12, welded.TriangleCount);
        Assert.Equal(8, welded.Vertices.Length);
        Assert.All(welded.Vertices, v => Assert.True(v.IsFinite));
        Assert.Equal(1000.0, Math.Abs(welded.SignedVolume()), 4);

        var weldedExact = MeshWelder.WeldExact(mixedSoup);
        Assert.Equal(12, weldedExact.TriangleCount);
        Assert.Equal(8, weldedExact.Vertices.Length);
        Assert.All(weldedExact.Vertices, v => Assert.True(v.IsFinite));

        // 2. MeshData.Bounds() and MeshRepair.Repair() survive non-finite vertices cleanly.
        var meshWithNan = new MeshData
        {
            Vertices = welded.Vertices.Concat(new[] { new Vec3(double.NaN, 0, 0), new Vec3(double.NegativeInfinity, 1, 2) }).ToArray(),
            Indices = welded.Indices.Concat(new[] { 8, 0, 1, 9, 1, 2 }).ToArray()
        };
        var (mn, mx) = meshWithNan.Bounds();
        Assert.True(mn.IsFinite && mx.IsFinite);
        Assert.Equal(10.0, mx.X - mn.X, 6);
        Assert.True(double.IsFinite(meshWithNan.Diagonal) && meshWithNan.Diagonal > 17.0);

        var (repaired, repairReport) = MeshRepair.Repair(meshWithNan);
        Assert.Equal(2, repairReport.DegenerateDropped);
        Assert.Equal(12, repaired.TriangleCount);

        var allNanMesh = new MeshData
        {
            Vertices = [new(double.NaN, double.NaN, double.NaN)],
            Indices = [0, 0, 0]
        };
        Assert.Equal((Vec3.Zero, Vec3.Zero), allNanMesh.Bounds());
        Assert.Equal(0.0, allNanMesh.Diagonal);

        // 3. Readers (OBJ, PLY ASCII/Binary, STL Binary/ASCII) drop non-finite triangles, preserve index slots,
        //    emit a warning, and keep all 12 valid cube triangles intact across Prismatic & Freeform pipelines.
        string work = Path.Combine(Path.GetTempPath(), $"meshsmith-nan-readers-{Guid.NewGuid():N}");
        Directory.CreateDirectory(work);
        try
        {
            // OBJ with a NaN vertex at slot 1 (before valid cube vertices 2..9) to prove index slots never shift!
            string objPath = Path.Combine(work, "cube_nan.obj");
            File.WriteAllText(objPath, """
                v NaN 0 0
                v 0 0 0
                v 10 0 0
                v 10 10 0
                v 0 10 0
                v 0 0 10
                v 10 0 10
                v 10 10 10
                v 0 10 10
                f 1 2 3
                f 2 4 3
                f 2 5 4
                f 6 7 8
                f 6 8 9
                f 2 3 7
                f 2 7 6
                f 3 4 8
                f 3 8 7
                f 4 5 9
                f 4 9 8
                f 5 2 6
                f 5 6 9
                """);

            var objRead = MeshReaderRegistry.Read(objPath);
            Assert.Equal(12, objRead.Soup.TriangleCount);
            Assert.Contains(objRead.Warnings, w => w.Contains("non-finite", StringComparison.OrdinalIgnoreCase));

            // PLY ASCII with an Inf vertex at slot 0 (before valid cube vertices 1..8)
            string plyPath = Path.Combine(work, "cube_inf.ply");
            File.WriteAllText(plyPath, """
                ply
                format ascii 1.0
                element vertex 9
                property float x
                property float y
                property float z
                element face 13
                property list uchar int vertex_indices
                end_header
                Infinity 0 0
                0 0 0
                10 0 0
                10 10 0
                0 10 0
                0 0 10
                10 0 10
                10 10 10
                0 10 10
                3 0 1 2
                3 1 3 2
                3 1 4 3
                3 5 6 7
                3 5 7 8
                3 1 2 6
                3 1 6 5
                3 2 3 7
                3 2 7 6
                3 3 4 8
                3 3 8 7
                3 4 1 5
                3 4 5 8
                """);

            var plyRead = MeshReaderRegistry.Read(plyPath);
            Assert.Equal(12, plyRead.Soup.TriangleCount);
            Assert.Contains(plyRead.Warnings, w => w.Contains("non-finite", StringComparison.OrdinalIgnoreCase));

            // Binary STL with 12 valid cube triangles + 1 NaN triangle
            string stlPath = Path.Combine(work, "cube_nan.stl");
            using (var bw = new BinaryWriter(File.Create(stlPath)))
            {
                bw.Write(new byte[80]);
                bw.Write((uint)13);
                foreach (var (a, b, c) in cubeTris)
                {
                    bw.Write(0f); bw.Write(0f); bw.Write(0f);
                    bw.Write((float)a.X); bw.Write((float)a.Y); bw.Write((float)a.Z);
                    bw.Write((float)b.X); bw.Write((float)b.Y); bw.Write((float)b.Z);
                    bw.Write((float)c.X); bw.Write((float)c.Y); bw.Write((float)c.Z);
                    bw.Write((ushort)0);
                }
                bw.Write(0f); bw.Write(0f); bw.Write(0f);
                bw.Write(float.NaN); bw.Write(0f); bw.Write(0f);
                bw.Write(1f); bw.Write(0f); bw.Write(0f);
                bw.Write(0f); bw.Write(1f); bw.Write(0f);
                bw.Write((ushort)0);
            }

            var stlRead = MeshReaderRegistry.Read(stlPath);
            Assert.Equal(12, stlRead.Soup.TriangleCount);
            Assert.Contains(stlRead.Warnings, w => w.Contains("non-finite", StringComparison.OrdinalIgnoreCase));

            // All-NaN inputs throw clean format exceptions.
            string allNanObj = Path.Combine(work, "all_nan.obj");
            File.WriteAllText(allNanObj, "v NaN 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n");
            Assert.Throws<MeshFormatException>(() => MeshReaderRegistry.Read(allNanObj));

            string allNanStl = Path.Combine(work, "all_nan.stl");
            File.WriteAllText(allNanStl, """
                solid bad
                  facet normal 0 0 1
                    outer loop
                      vertex NaN 0 0
                      vertex 1 0 0
                      vertex 0 1 0
                    endloop
                  endfacet
                endsolid bad
                """);
            Assert.Throws<StlFormatException>(() => MeshReaderRegistry.Read(allNanStl));

            // End-to-end Prismatic pipeline on OBJ, PLY, and STL with NaN/Inf vertices.
            foreach (var (label, path) in new[] { ("obj", objPath), ("ply", plyPath), ("stl", stlPath) })
            {
                var pRes = Meshsmith.Core.Pipeline.ConversionPipeline.Run(path, new Meshsmith.Core.Pipeline.ConversionOptions
                {
                    WorkingDirectory = Path.Combine(work, $"prismatic-{label}"),
                    Mode = Meshsmith.Core.Pipeline.ConversionMode.Prismatic,
                    WriteIges = false
                });
                Assert.True(pRes.Accepted, $"{label} Prismatic failed: {string.Join("; ", pRes.Warnings)}");
                Assert.True(pRes.IsValidSolid);
                Assert.Equal(12, pRes.TriangleCount);
                Assert.InRange(pRes.Volume, 995.0, 1005.0);
                Assert.Contains(pRes.ImportWarnings, w => w.Contains("non-finite", StringComparison.OrdinalIgnoreCase));
            }

            // End-to-end Freeform pipeline on NaN-contaminated STL.
            var fRes = Meshsmith.Core.Pipeline.ConversionPipeline.Run(stlPath, new Meshsmith.Core.Pipeline.ConversionOptions
            {
                WorkingDirectory = Path.Combine(work, "freeform-stl"),
                Mode = Meshsmith.Core.Pipeline.ConversionMode.Freeform,
                WriteIges = false,
                Freeform = new Meshsmith.Core.Freeform.FreeformOptions(
                    Detail: Meshsmith.Core.Freeform.FreeformDetailPreset.Coarse)
            });
            Assert.True(fRes.Accepted, $"STL Freeform failed: {string.Join("; ", fRes.Warnings)}");
            Assert.Equal(12, fRes.TriangleCount);
            Assert.True(fRes.FaceCount > 0);
        }
        finally
        {
            if (Directory.Exists(work)) Directory.Delete(work, true);
        }
    }
}
