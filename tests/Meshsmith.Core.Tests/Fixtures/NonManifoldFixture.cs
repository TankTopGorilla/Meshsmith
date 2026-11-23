using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Tests;

internal static class NonManifoldFixture
{
    /// <summary>Three triangles around one shared edge: that edge is used three times, so the mesh
    /// is non-manifold by definition and no watertight shell can be built from it.</summary>
    public static MeshData BowTie()
    {
        var v = new[]
        {
            new Meshsmith.Core.Geometry.Vec3(0, 0, 0), new Meshsmith.Core.Geometry.Vec3(1, 0, 0),
            new Meshsmith.Core.Geometry.Vec3(0, 1, 0), new Meshsmith.Core.Geometry.Vec3(0, -1, 0),
            new Meshsmith.Core.Geometry.Vec3(0, 0, 1)
        };
        var idx = new[] { 0, 1, 2, 0, 3, 1, 0, 1, 4 };
        return new MeshData { Vertices = v, Indices = idx };   // required init properties, no ctor
    }

    public static string WriteStl(MeshData mesh)
    {
        string path = Path.Combine(Path.GetTempPath(), $"nonmanifold-{Guid.NewGuid():N}.stl");
        using var stream = File.Create(path);
        using var w = new BinaryWriter(stream);
        w.Write(new byte[80]);
        w.Write(mesh.TriangleCount);
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            w.Write(0f); w.Write(0f); w.Write(0f);
            foreach (int i in new[] { mesh.Indices[t * 3], mesh.Indices[t * 3 + 1], mesh.Indices[t * 3 + 2] })
            {
                var p = mesh.Vertices[i];
                w.Write((float)p.X); w.Write((float)p.Y); w.Write((float)p.Z);
            }
            w.Write((ushort)0);
        }
        return path;
    }
}
