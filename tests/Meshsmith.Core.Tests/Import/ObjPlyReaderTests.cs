using System.Buffers.Binary;
using System.Text;
using Meshsmith.Core.Import;
using Meshsmith.Core.Mesh;
using Xunit;

namespace Meshsmith.Core.Tests.Import;

public sealed class ObjPlyReaderTests
{
    private static string TempFile(string ext) =>
        Path.Combine(Path.GetTempPath(), $"meshsmith-imp-{Guid.NewGuid():N}{ext}");

    [Fact]
    public void ObjReaderParsesTrianglesQuadsSlashRefsAndNegativeIndices()
    {
        string path = TempFile(".obj");
        File.WriteAllText(path, """
            # Test OBJ
            v 0 0 0
            v 10 0 0
            v 10 10 0
            v 0 10 0
            v 5 5 10
            vt 0 0
            vn 0 0 1
            f 1/1/1 2/1/1 3/1/1 4/1/1
            f -5 -4 -1
            """);
        try
        {
            var res = MeshReaderRegistry.Read(path);
            Assert.Equal("OBJ", res.Format);
            Assert.Equal(1.0, res.AppliedScale);
            // 1 quad (2 tris) + 1 triangle = 3 triangles
            Assert.Equal(3, res.Soup.TriangleCount);

            var metreRes = MeshReaderRegistry.Read(path, new MeshReadOptions { TreatNumbersAsMillimetres = false });
            Assert.Equal(1000.0, metreRes.AppliedScale);
            var mesh = MeshWelder.Weld(metreRes.Soup, 1e-3);
            var (mn, mx) = mesh.Bounds();
            Assert.Equal(10_000.0, mx.X - mn.X, 2);
        }
        finally
        {
            File.Delete(path);
        }
    }

    [Fact]
    public void PlyReaderParsesAsciiWithExtraPropertiesAndQuads()
    {
        string path = TempFile(".ply");
        File.WriteAllText(path, """
            ply
            format ascii 1.0
            comment Revopoint-style ASCII PLY
            element vertex 4
            property float x
            property float y
            property float z
            property uchar red
            property uchar green
            property uchar blue
            element face 1
            property list uchar int vertex_indices
            end_header
            0 0 0 255 0 0
            20 0 0 0 255 0
            20 15 0 0 0 255
            0 15 0 255 255 0
            4 0 1 2 3
            """);
        try
        {
            var res = MeshReaderRegistry.Read(path);
            Assert.Equal("PLY", res.Format);
            Assert.Equal(2, res.Soup.TriangleCount);
            var mesh = MeshWelder.Weld(res.Soup, 1e-5);
            var (mn, mx) = mesh.Bounds();
            Assert.Equal(20.0, mx.X - mn.X, 3);
            Assert.Equal(15.0, mx.Y - mn.Y, 3);
        }
        finally
        {
            File.Delete(path);
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void PlyReaderParsesBinaryLittleAndBigEndian(bool bigEndian)
    {
        string path = TempFile(".ply");
        string fmt = bigEndian ? "binary_big_endian" : "binary_little_endian";
        string header =
            "ply\n" +
            $"format {fmt} 1.0\n" +
            "element vertex 3\n" +
            "property float x\n" +
            "property float y\n" +
            "property float z\n" +
            "property uchar confidence\n" +
            "element face 1\n" +
            "property list uchar int vertex_indices\n" +
            "end_header\n";

        using (var fs = File.Create(path))
        {
            var hBytes = Encoding.ASCII.GetBytes(header);
            fs.Write(hBytes);

            void WriteFloat(float v)
            {
                Span<byte> b = stackalloc byte[4];
                if (bigEndian) BinaryPrimitives.WriteSingleBigEndian(b, v);
                else BinaryPrimitives.WriteSingleLittleEndian(b, v);
                fs.Write(b);
            }
            void WriteInt(int v)
            {
                Span<byte> b = stackalloc byte[4];
                if (bigEndian) BinaryPrimitives.WriteInt32BigEndian(b, v);
                else BinaryPrimitives.WriteInt32LittleEndian(b, v);
                fs.Write(b);
            }

            (float X, float Y, float Z)[] verts = [(0, 0, 0), (30, 0, 0), (0, 40, 0)];
            foreach (var (x, y, z) in verts)
            {
                WriteFloat(x); WriteFloat(y); WriteFloat(z);
                fs.WriteByte(200);
            }
            fs.WriteByte(3);
            WriteInt(0); WriteInt(1); WriteInt(2);
        }

        try
        {
            var res = MeshReaderRegistry.Read(path);
            Assert.Equal("PLY", res.Format);
            Assert.Equal(1, res.Soup.TriangleCount);
            var mesh = MeshWelder.Weld(res.Soup, 1e-5);
            var (mn, mx) = mesh.Bounds();
            Assert.Equal(30.0, mx.X - mn.X, 3);
            Assert.Equal(40.0, mx.Y - mn.Y, 3);
        }
        finally
        {
            File.Delete(path);
        }
    }

    [Fact]
    public void PlyReaderSniffsMagicHeaderWithUnknownExtension()
    {
        string path = TempFile(".scan");
        File.WriteAllText(path, """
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
            10 0 0
            0 10 0
            3 0 1 2
            """);
        try
        {
            var res = MeshReaderRegistry.Read(path);
            Assert.Equal("PLY", res.Format);
            Assert.Equal(1, res.Soup.TriangleCount);
        }
        finally
        {
            File.Delete(path);
        }
    }

    [Fact]
    public void EmptyObjThrowsNamedMeshFormatException()
    {
        string path = TempFile(".obj");
        File.WriteAllText(path, "# no faces\nv 0 0 0\nv 1 0 0\n");
        try
        {
            var ex = Assert.Throws<MeshFormatException>(() => MeshReaderRegistry.Read(path));
            Assert.Equal("no triangle geometry", ex.Feature);
        }
        finally
        {
            File.Delete(path);
        }
    }
}
