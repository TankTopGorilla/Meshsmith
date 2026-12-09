using System.Globalization;
using System.Text;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Pure-quad control cage with ordered CCW 1-ring topology per vertex, used for Catmull-Clark
/// shrinkwrap fitting, cage-level solidification, maximal patch packing, and exact bicubic NURBS conversion.
/// </summary>
public sealed class QuadMesh
{
    public Vec3[] Vertices { get; private set; }
    public int[][] Quads { get; private set; }

    public bool[] VertexUsed { get; private set; } = [];
    public bool[] IsBoundaryVertex { get; private set; } = [];
    public int[] VertexValence { get; private set; } = [];
    public Dictionary<(int U, int V), (int Quad, int Edge)> HalfEdges { get; private set; } = new();
    public int[][] RingP { get; private set; } = [];
    public int[][] RingQ { get; private set; } = [];
    public int[][] RingQuads { get; private set; } = [];

    public int OpenEdgeCount { get; private set; }
    public int NonManifoldEdgeCount { get; private set; }
    public int ExtraordinaryVertexCount { get; private set; }

    public QuadMesh(Vec3[] vertices, int[][] quads)
    {
        Vertices = vertices;
        Quads = quads;
        RebuildTopology();
    }

    /// <summary>
    /// Loads a Wavefront OBJ mesh as a pure-quad mesh. If the file contains any triangles or n-gons
    /// (n != 4), applies a single topological Catmull-Clark face-split pass so the returned mesh is 100% quads.
    /// </summary>
    public static QuadMesh LoadObj(string path)
    {
        var verts = new List<Vec3>();
        var polys = new List<int[]>();
        bool hasNonQuad = false;

        foreach (var rawLine in File.ReadLines(path))
        {
            var line = rawLine.TrimStart();
            if (line.StartsWith("v ", StringComparison.Ordinal))
            {
                var p = line.Split(' ', StringSplitOptions.RemoveEmptyEntries);
                if (p.Length < 4) continue;
                verts.Add(new Vec3(
                    double.Parse(p[1], CultureInfo.InvariantCulture),
                    double.Parse(p[2], CultureInfo.InvariantCulture),
                    double.Parse(p[3], CultureInfo.InvariantCulture)));
            }
            else if (line.StartsWith("f ", StringComparison.Ordinal))
            {
                var p = line.Split(' ', StringSplitOptions.RemoveEmptyEntries);
                if (p.Length < 4) continue;
                var face = new int[p.Length - 1];
                for (int i = 1; i < p.Length; i++)
                {
                    int slash = p[i].IndexOf('/');
                    var token = slash >= 0 ? p[i][..slash] : p[i];
                    int idx = int.Parse(token, CultureInfo.InvariantCulture);
                    face[i - 1] = idx > 0 ? idx - 1 : verts.Count + idx;
                }
                if (face.Length != 4) hasNonQuad = true;
                polys.Add(face);
            }
        }

        if (!hasNonQuad)
            return new QuadMesh(verts.ToArray(), polys.ToArray());

        return SubdividePolysToPureQuads(verts, polys);
    }

    /// <summary>Single topological Catmull-Clark split turning any mixed polygon mesh into 100% quads.</summary>
    public static QuadMesh SubdividePolysToPureQuads(IReadOnlyList<Vec3> verts, IReadOnlyList<int[]> polys)
    {
        var outVerts = new List<Vec3>(verts.Count + polys.Count * 3);
        outVerts.AddRange(verts);

        var edgeMid = new Dictionary<(int, int), int>(polys.Count * 2);
        var outQuads = new List<int[]>(polys.Count * 4);

        foreach (var poly in polys)
        {
            int k = poly.Length;
            if (k < 3) continue;

            // Face centroid vertex
            var fc = Vec3.Zero;
            for (int i = 0; i < k; i++) fc += verts[poly[i]];
            int fIdx = outVerts.Count;
            outVerts.Add(fc / k);

            // Edge midpoints
            var eIdx = new int[k];
            for (int i = 0; i < k; i++)
            {
                int a = poly[i], b = poly[(i + 1) % k];
                var key = EdgeKey(a, b);
                if (!edgeMid.TryGetValue(key, out int m))
                {
                    m = outVerts.Count;
                    outVerts.Add((verts[a] + verts[b]) * 0.5);
                    edgeMid[key] = m;
                }
                eIdx[i] = m;
            }

            // One quad per polygon corner
            for (int i = 0; i < k; i++)
            {
                int prevMid = eIdx[(i + k - 1) % k];
                outQuads.Add([poly[i], eIdx[i], fIdx, prevMid]);
            }
        }

        return new QuadMesh(outVerts.ToArray(), outQuads.ToArray());
    }

    public void SaveObj(string path)
    {
        using var sw = new StreamWriter(path, false, Encoding.ASCII);
        foreach (var v in Vertices)
            sw.WriteLine(string.Create(CultureInfo.InvariantCulture, $"v {v.X:G17} {v.Y:G17} {v.Z:G17}"));
        foreach (var q in Quads)
            sw.WriteLine(string.Create(CultureInfo.InvariantCulture, $"f {q[0] + 1} {q[1] + 1} {q[2] + 1} {q[3] + 1}"));
    }

    public void RebuildTopology()
    {
        int nv = Vertices.Length;
        VertexUsed = new bool[nv];
        IsBoundaryVertex = new bool[nv];
        VertexValence = new int[nv];
        HalfEdges = new Dictionary<(int, int), (int, int)>(Quads.Length * 4);
        var undirCount = new Dictionary<(int, int), int>(Quads.Length * 2);
        var incidentQuads = new List<int>[nv];
        for (int i = 0; i < nv; i++) incidentQuads[i] = new List<int>(4);

        for (int qi = 0; qi < Quads.Length; qi++)
        {
            var q = Quads[qi];
            for (int e = 0; e < 4; e++)
            {
                int a = q[e], b = q[(e + 1) & 3];
                VertexUsed[a] = true;
                incidentQuads[a].Add(qi);
                HalfEdges[(a, b)] = (qi, e);
                var key = EdgeKey(a, b);
                undirCount[key] = undirCount.TryGetValue(key, out int c) ? c + 1 : 1;
            }
        }

        OpenEdgeCount = 0;
        NonManifoldEdgeCount = 0;
        foreach (var ((a, b), c) in undirCount)
        {
            if (c == 1)
            {
                OpenEdgeCount++;
                IsBoundaryVertex[a] = true;
                IsBoundaryVertex[b] = true;
            }
            else if (c > 2)
            {
                NonManifoldEdgeCount++;
            }
        }

        RingP = new int[nv][];
        RingQ = new int[nv][];
        RingQuads = new int[nv][];
        ExtraordinaryVertexCount = 0;

        for (int v = 0; v < nv; v++)
        {
            if (!VertexUsed[v] || incidentQuads[v].Count == 0)
            {
                RingP[v] = [];
                RingQ[v] = [];
                RingQuads[v] = [];
                continue;
            }

            var outMap = new Dictionary<int, (int Opp, int Prev, int Quad)>();
            var inSet = new HashSet<int>();
            foreach (int qi in incidentQuads[v])
            {
                var q = Quads[qi];
                int ci = Array.IndexOf(q, v);
                int next = q[(ci + 1) & 3];
                int opp = q[(ci + 2) & 3];
                int prev = q[(ci + 3) & 3];
                outMap[next] = (opp, prev, qi);
                inSet.Add(prev);
            }

            // Boundary vertex: start on the outgoing boundary edge (not present in inSet), deterministically
            int startOut = -1;
            foreach (int k in outMap.Keys)
            {
                if (!inSet.Contains(k) && (startOut < 0 || k < startOut))
                    startOut = k;
            }
            bool isOpenFan = startOut != -1;
            if (!isOpenFan)
            {
                startOut = int.MaxValue;
                foreach (int k in outMap.Keys)
                    if (k < startOut) startOut = k;
            }
            else
            {
                IsBoundaryVertex[v] = true;
            }

            var pList = new List<int>(incidentQuads[v].Count + 1);
            var qList = new List<int>(incidentQuads[v].Count);
            var fList = new List<int>(incidentQuads[v].Count);
            var seenOut = new HashSet<int>();
            int cur = startOut;
            while (outMap.TryGetValue(cur, out var step) && seenOut.Add(cur))
            {
                pList.Add(cur);
                qList.Add(step.Opp);
                fList.Add(step.Quad);
                cur = step.Prev;
            }
            if (isOpenFan) pList.Add(cur);

            RingP[v] = pList.ToArray();
            RingQ[v] = qList.ToArray();
            RingQuads[v] = fList.ToArray();
            VertexValence[v] = pList.Count;
            if (!IsBoundaryVertex[v] && VertexValence[v] != 4)
                ExtraordinaryVertexCount++;
        }
    }

    public Vec3 QuadCentroid(int qi)
    {
        var q = Quads[qi];
        return (Vertices[q[0]] + Vertices[q[1]] + Vertices[q[2]] + Vertices[q[3]]) * 0.25;
    }

    public double QuadArea(int qi)
    {
        var q = Quads[qi];
        var v0 = Vertices[q[0]];
        var v1 = Vertices[q[1]];
        var v2 = Vertices[q[2]];
        var v3 = Vertices[q[3]];
        return 0.5 * (Vec3.Cross(v1 - v0, v2 - v0).Length + Vec3.Cross(v2 - v0, v3 - v0).Length);
    }

    public Vec3 QuadNormal(int qi)
    {
        var q = Quads[qi];
        var n = Vec3.Cross(Vertices[q[2]] - Vertices[q[0]], Vertices[q[3]] - Vertices[q[1]]);
        return n.Normalized();
    }

    public Vec3 VertexNormal(int v)
    {
        var n = Vec3.Zero;
        foreach (int qi in RingQuads[v]) n += QuadNormal(qi);
        return n.Length > 1e-12 ? n.Normalized() : new Vec3(0, 0, 1);
    }

    public bool TryGetTwin(int qi, int edge, out int twinQuad, out int twinEdge)
    {
        var q = Quads[qi];
        int a = q[edge], b = q[(edge + 1) & 3];
        if (HalfEdges.TryGetValue((b, a), out var twin))
        {
            twinQuad = twin.Quad;
            twinEdge = twin.Edge;
            return true;
        }
        twinQuad = -1;
        twinEdge = -1;
        return false;
    }

    /// <summary>
    /// Detects sharp feature crease edges whose adjacent quad dihedral angle is at least
    /// <paramref name="creaseAngleDeg"/>. Returns undirected edge keys (min, max).
    /// </summary>
    public HashSet<(int, int)> DetectCreaseEdges(double creaseAngleDeg)
    {
        var creases = new HashSet<(int, int)>();
        if (creaseAngleDeg <= 0 || creaseAngleDeg >= 180) return creases;
        double cosThresh = Math.Cos(creaseAngleDeg * Math.PI / 180.0);

        for (int qi = 0; qi < Quads.Length; qi++)
        {
            var n0 = QuadNormal(qi);
            if (n0.Length < 0.5) continue;
            var q = Quads[qi];
            for (int e = 0; e < 4; e++)
            {
                if (!TryGetTwin(qi, e, out int twin, out _)) continue;
                if (twin <= qi) continue;
                var n1 = QuadNormal(twin);
                if (n1.Length < 0.5) continue;
                if (Vec3.Dot(n0, n1) < cosThresh)
                    creases.Add(EdgeKey(q[e], q[(e + 1) & 3]));
            }
        }
        return creases;
    }

    /// <summary>
    /// Ensures global orientation agrees with the reference triangle mesh normals (critical so
    /// inward offsetting in <c>CageSolidifier</c> always moves in the true inward direction).
    /// Returns true if the quad mesh winding was flipped.
    /// </summary>
    public bool OrientToMatch(SpatialSurfaceIndex referenceIndex)
    {
        if (Quads.Length == 0) return false;
        int samples = Math.Min(256, Quads.Length);
        int step = Math.Max(1, Quads.Length / samples);
        double dotSum = 0;

        for (int qi = 0; qi < Quads.Length; qi += step)
        {
            var c = QuadCentroid(qi);
            var qn = QuadNormal(qi);
            var hit = referenceIndex.ClosestPointDetailed(c);
            if (hit.TriangleIndex >= 0)
                dotSum += Vec3.Dot(qn, hit.Normal);
        }

        if (dotSum >= 0) return false;

        foreach (var q in Quads) Array.Reverse(q);
        RebuildTopology();
        return true;
    }

    public static (int, int) EdgeKey(int a, int b) => a < b ? (a, b) : (b, a);
}
