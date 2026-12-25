using System.Runtime.InteropServices;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using OCC.Core.BRep;
using OCC.Core.BRepBuilderAPI;
using OCC.Core.TopoDS;

namespace Meshsmith.Core.Brep;

public static class FacetedBuilder
{
    public static List<TopoDS_Face> Build(MeshData mesh, int[] triangles)
    {
        var faces = new List<TopoDS_Face>(triangles.Length);
        foreach (var t in triangles)
        {
            var (a, b, c) = mesh.Tri(t);
            var poly = new BRepBuilderAPI_MakePolygon(a.ToPnt(), b.ToPnt(), c.ToPnt(), true);
            var face = new BRepBuilderAPI_MakeFace(poly.Wire()).Face();
            faces.Add(face);
        }
        return faces;
    }

    private struct EdgeEntry
    {
        public int ForwardCount;
        public int ReverseCount;
        public int FirstTri;
        public int SecondTri;
        public TopoDS_Edge? Edge;
        public bool EdgeFailed;
    }

    /// <summary>
    /// Builds pre-stitched faceted <see cref="TopoDS_Shell"/>s by sharing vertices and edges across
    /// manifold-adjacent triangles. Isolated 1-triangle components (and components that yield a
    /// single valid face) are emitted as individual <see cref="TopoDS_Face"/>s.
    /// </summary>
    public static List<TopoDS_Shape> BuildShells(MeshData mesh, IReadOnlyList<int> triangles,
                                                 CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        int n = triangles.Count;
        if (n == 0) return new List<TopoDS_Shape>();

        var valid = new bool[n];
        var triVerts = new (int I0, int I1, int I2)[n];
        var verts = new Dictionary<int, TopoDS_Vertex>(n);
        var edgeMap = new Dictionary<(int Min, int Max), EdgeEntry>(n * 2);

        for (int localIdx = 0; localIdx < n; localIdx++)
        {
            if ((localIdx & 255) == 0) cancellationToken.ThrowIfCancellationRequested();
            int t = triangles[localIdx];
            int i0 = mesh.Indices[t * 3];
            int i1 = mesh.Indices[t * 3 + 1];
            int i2 = mesh.Indices[t * 3 + 2];
            if (i0 == i1 || i1 == i2 || i2 == i0) continue;

            valid[localIdx] = true;
            triVerts[localIdx] = (i0, i1, i2);

            EnsureVertex(verts, mesh, i0);
            EnsureVertex(verts, mesh, i1);
            EnsureVertex(verts, mesh, i2);

            RecordEdge(edgeMap, i0, i1, localIdx);
            RecordEdge(edgeMap, i1, i2, localIdx);
            RecordEdge(edgeMap, i2, i0, localIdx);
        }

        var parent = new int[n];
        var rank = new int[n];
        for (int i = 0; i < n; i++) parent[i] = i;

        foreach (var entry in edgeMap.Values)
        {
            if (entry.ForwardCount == 1 && entry.ReverseCount == 1)
                Union(parent, rank, entry.FirstTri, entry.SecondTri);
        }

        var components = new Dictionary<int, List<int>>();
        for (int i = 0; i < n; i++)
        {
            if (!valid[i]) continue;
            int root = Find(parent, i);
            if (!components.TryGetValue(root, out var list))
            {
                list = new List<int>();
                components[root] = list;
            }
            list.Add(i);
        }

        var result = new List<TopoDS_Shape>(components.Count);
        var builder = new BRep_Builder();

        foreach (var comp in components.Values)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var builtFaces = new List<TopoDS_Face>(comp.Count);
            int processedInComp = 0;
            foreach (int localIdx in comp)
            {
                if ((processedInComp++ & 127) == 0) cancellationToken.ThrowIfCancellationRequested();
                var (i0, i1, i2) = triVerts[localIdx];
                var e0 = ResolveEdge(edgeMap, verts, mesh, i0, i1);
                var e1 = e0 is null ? null : ResolveEdge(edgeMap, verts, mesh, i1, i2);
                var e2 = e1 is null ? null : ResolveEdge(edgeMap, verts, mesh, i2, i0);
                if (e0 is null || e1 is null || e2 is null) continue;

                var wire = new TopoDS_Wire();
                builder.MakeWire(wire);
                builder.Add(wire, e0);
                builder.Add(wire, e1);
                builder.Add(wire, e2);
                wire.Closed(true);

                var mf = new BRepBuilderAPI_MakeFace(wire, true);
                if (!mf.IsDone()) continue;
                builtFaces.Add(mf.Face());
            }

            if (builtFaces.Count == 0) continue;
            if (comp.Count >= 2 && builtFaces.Count >= 2)
            {
                var shell = new TopoDS_Shell();
                builder.MakeShell(shell);
                foreach (var f in builtFaces) builder.Add(shell, f);
                result.Add(shell);
            }
            else
            {
                result.Add(builtFaces[0]);
            }
        }

        return result;
    }

    private static void EnsureVertex(Dictionary<int, TopoDS_Vertex> verts, MeshData mesh, int index)
    {
        if (!verts.ContainsKey(index))
            verts[index] = new BRepBuilderAPI_MakeVertex(mesh.Vertices[index].ToPnt()).Vertex();
    }

    private static void RecordEdge(Dictionary<(int Min, int Max), EdgeEntry> edgeMap, int a, int b, int triIdx)
    {
        int min = a < b ? a : b;
        int max = a < b ? b : a;
        ref var entry = ref CollectionsMarshal.GetValueRefOrAddDefault(edgeMap, (min, max), out bool exists);
        int uses = entry.ForwardCount + entry.ReverseCount;
        if (!exists || uses == 0) entry.FirstTri = triIdx;
        else if (uses == 1) entry.SecondTri = triIdx;
        if (a < b) entry.ForwardCount++;
        else entry.ReverseCount++;
    }

    private static TopoDS_Edge? ResolveEdge(
        Dictionary<(int Min, int Max), EdgeEntry> edgeMap,
        Dictionary<int, TopoDS_Vertex> verts,
        MeshData mesh,
        int a,
        int b)
    {
        int min = a < b ? a : b;
        int max = a < b ? b : a;
        ref var entry = ref CollectionsMarshal.GetValueRefOrNullRef(edgeMap, (min, max));
        int totalUses = entry.ForwardCount + entry.ReverseCount;
        bool shareable = totalUses == 1 || (entry.ForwardCount == 1 && entry.ReverseCount == 1);
        if (shareable)
        {
            if (entry.Edge is null)
            {
                if (entry.EdgeFailed) return null;
                var me = new BRepBuilderAPI_MakeEdge(verts[min], verts[max]);
                if (!me.IsDone())
                {
                    entry.EdgeFailed = true;
                    return null;
                }
                entry.Edge = me.Edge();
            }
            return a < b ? entry.Edge : TopoDS.Edge(entry.Edge.Reversed());
        }

        var unshared = new BRepBuilderAPI_MakeEdge(mesh.Vertices[a].ToPnt(), mesh.Vertices[b].ToPnt());
        return unshared.IsDone() ? unshared.Edge() : null;
    }

    private static int Find(int[] parent, int x)
    {
        while (parent[x] != x)
        {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        return x;
    }

    private static void Union(int[] parent, int[] rank, int a, int b)
    {
        int ra = Find(parent, a);
        int rb = Find(parent, b);
        if (ra == rb) return;
        if (rank[ra] < rank[rb]) parent[ra] = rb;
        else if (rank[ra] > rank[rb]) parent[rb] = ra;
        else { parent[rb] = ra; rank[ra]++; }
    }
}
