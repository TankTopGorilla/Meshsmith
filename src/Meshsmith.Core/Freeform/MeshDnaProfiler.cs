using System.Globalization;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Fast O(N) / spatially-stratified geometric DNA profiler powering Auto v2 3-way routing
/// (Prismatic / Hybrid / Freeform), scan-aware Prismatic preprocessing, and Hybrid surfacing.
/// Uses exact topology on meshes up to 32,000 triangles and Complete-Star spatial-cell
/// stratification above 32,000 triangles so 1M–5M triangle scans profile in well under 0.5 s.
/// </summary>
public static class MeshDnaProfiler
{
    private const int ExactTopologyMaxTriangles = 32_000;
    private const int DirectRegionFitMaxTriangles = 20_000;
    private const int GridDim = 32;
    private const int MaxProbes = 44;
    private const int ReservoirPerCell = 6;
    private const int MaxCollectedTriangles = 80_000;

    private static readonly double CosFlat = Math.Cos(0.5 * Math.PI / 180.0);
    private static readonly double CosSharpCurvature = Math.Cos(25.0 * Math.PI / 180.0);
    private static readonly double CosSharpNoise = Math.Cos(45.0 * Math.PI / 180.0);

    public static MeshDnaProfile Profile(MeshData mesh, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        cancellationToken.ThrowIfCancellationRequested();

        int triCount = mesh.TriangleCount;
        int vertCount = mesh.Vertices.Length;
        if (triCount == 0 || vertCount == 0)
        {
            return new MeshDnaProfile(
                DiagonalMm: 0.0,
                EstimatedNoiseMm: 0.0,
                NoiseRatio: 0.0,
                IsNoisyScan: false,
                EstimatedAnalyticShare: 0.0,
                DoublyCurvedSmoothShare: 0.0,
                IsThinWallCandidate: false,
                OpenEdgeRatio: 0.0,
                HasNonManifoldDefect: false,
                FlatEdgeShare: 0.0,
                CoplanarEdgeShare: 0.0,
                LooksCadTessellated: false,
                TopologyClass: MeshTopologyClass.LowPolyCad,
                Summary: "Empty mesh (0 triangles)");
        }

        var (bMin, bMax) = mesh.Bounds();
        double diag = mesh.Diagonal;
        if (!double.IsFinite(diag) || diag <= 1e-12)
        {
            return new MeshDnaProfile(
                DiagonalMm: 0.0,
                EstimatedNoiseMm: 0.0,
                NoiseRatio: 0.0,
                IsNoisyScan: false,
                EstimatedAnalyticShare: 0.0,
                DoublyCurvedSmoothShare: 0.0,
                IsThinWallCandidate: false,
                OpenEdgeRatio: 0.0,
                HasNonManifoldDefect: false,
                FlatEdgeShare: 0.0,
                CoplanarEdgeShare: 0.0,
                LooksCadTessellated: false,
                TopologyClass: MeshTopologyClass.LowPolyCad,
                Summary: string.Create(CultureInfo.InvariantCulture, $"Degenerate mesh ({triCount} tris, diag=0 mm)"));
        }

        double maxCoord = Math.Max(
            Math.Max(Math.Abs(bMin.X), Math.Abs(bMax.X)),
            Math.Max(
                Math.Max(Math.Abs(bMin.Y), Math.Abs(bMax.Y)),
                Math.Max(Math.Abs(bMin.Z), Math.Abs(bMax.Z))));
        double coplanarTol = 2e-7 * (maxCoord + diag);

        // Step 1: Extract topology, curvature, coplanarity, noise, area/volume, and stratified context.
        GeometryScanResult scan = triCount <= ExactTopologyMaxTriangles
            ? ScanExact(mesh, bMin, bMax, diag, coplanarTol, cancellationToken)
            : ScanStratified(mesh, bMin, bMax, diag, coplanarTol, cancellationToken);

        double noiseRatio = scan.EstimatedNoiseMm / diag;
        bool lowCoplanarity = !scan.LooksCadTessellated && scan.CoplanarEdgeShare < 0.08;
        bool highFreqNoise = noiseRatio >= 2.0e-4 && lowCoplanarity && scan.BiLaplacianCorrelation < 0.45;
        bool strongNormalJitter = scan.TriangleNormalJitterDeg >= 2.5 && noiseRatio >= 8.0e-5 &&
                                  lowCoplanarity && scan.BiLaplacianCorrelation < 0.45;
        bool isNoisyScan = scan.NoiseSampleCount >= 12 && (highFreqNoise || strongNormalJitter);

        // Step 2: Estimate analytic share (planes, cylinders, cones, spheres, plus exact torus check)
        // using noise-aware tolerance so both clean CAD and noisy mechanical/hybrid scans score honestly.
        double cadTol = Math.Clamp(2e-4 * diag, 1e-7, 0.5);
        double fitTol = isNoisyScan
            ? Math.Clamp(Math.Max(cadTol, 3.5 * scan.EstimatedNoiseMm), cadTol, 0.003 * diag)
            : cadTol;

        double estimatedAnalyticShare = triCount <= DirectRegionFitMaxTriangles
            ? EstimateAnalyticShareDirect(mesh, scan, diag, fitTol, isNoisyScan, cancellationToken)
            : EstimateAnalyticShareStratified(mesh, scan, diag, fitTol, isNoisyScan, cancellationToken);
        estimatedAnalyticShare = Math.Clamp(estimatedAnalyticShare, 0.0, 1.0);

        // Step 3: Fast thin-wall candidate detection (closed thin-walled doubly-curved shells like S13
        // OR open curved organic/automotive sheets like MR2), without flagging flat sheet-metal CAD or pipes.
        bool isThinWallCandidate = DetectThinWallCandidate(
            mesh, scan, diag, estimatedAnalyticShare, cancellationToken);

        // Step 4: Determine high-level MeshTopologyClass.
        var topologyClass = ClassifyTopology(
            triCount, vertCount, isNoisyScan, estimatedAnalyticShare,
            scan.DoublyCurvedSmoothShare, isThinWallCandidate,
            scan.OpenEdgeRatio, scan.FlatEdgeShare, scan.LooksCadTessellated);

        string summary = string.Create(CultureInfo.InvariantCulture,
            $"class={topologyClass}, diag={diag:0.##}mm, noise={scan.EstimatedNoiseMm:0.####}mm ({noiseRatio * 1e4:0.##}e-4, noisy={isNoisyScan}), " +
            $"analytic={estimatedAnalyticShare * 100:0.0}%, dc={scan.DoublyCurvedSmoothShare * 100:0.0}%, " +
            $"flat={scan.FlatEdgeShare * 100:0.0}%, copl={scan.CoplanarEdgeShare * 100:0.0}%, " +
            $"open={scan.OpenEdgeRatio * 100:0.0}%, thinWall={isThinWallCandidate}, nm={scan.HasNonManifoldDefect}");

        return new MeshDnaProfile(
            DiagonalMm: diag,
            EstimatedNoiseMm: scan.EstimatedNoiseMm,
            NoiseRatio: noiseRatio,
            IsNoisyScan: isNoisyScan,
            EstimatedAnalyticShare: estimatedAnalyticShare,
            DoublyCurvedSmoothShare: scan.DoublyCurvedSmoothShare,
            IsThinWallCandidate: isThinWallCandidate,
            OpenEdgeRatio: scan.OpenEdgeRatio,
            HasNonManifoldDefect: scan.HasNonManifoldDefect,
            FlatEdgeShare: scan.FlatEdgeShare,
            CoplanarEdgeShare: scan.CoplanarEdgeShare,
            LooksCadTessellated: scan.LooksCadTessellated,
            TopologyClass: topologyClass,
            Summary: summary);
    }

    // =========================================================================
    // Data Structures for Exact & Stratified Scans
    // =========================================================================

    private sealed class GeometryScanResult
    {
        public double TotalArea;
        public double SignedVolume;
        public double OpenEdgeRatio;
        public bool HasNonManifoldDefect;
        public double FlatEdgeShare;
        public double CoplanarEdgeShare;
        public bool LooksCadTessellated;
        public double DoublyCurvedSmoothShare;
        public int SmoothInteriorVertexCount;
        public double EstimatedNoiseMm;
        public double BiLaplacianCorrelation;
        public double TriangleNormalJitterDeg;
        public int NoiseSampleCount;

        // Retained for analytic share & thin-wall analysis (exact path)
        public Vec3[]? TriNormals;
        public double[]? TriAreas;
        public int[]? TriNeighbors; // [t*3 + e] for exact path

        // Retained for analytic share & thin-wall analysis (stratified path, also optional spatial grid)
        public Vec3 GridMin;
        public double GridCellSize;
        public int GridNx, GridNy, GridNz;
        public double[]? CellAreas;
        public int[]? OccupiedCells;
        public int[]? CellReservoirTris;    // length = totalCells * ReservoirPerCell
        public byte[]? CellReservoirCounts; // length = totalCells

        // Stratified local sub-mesh (collected triangles touching core vertices)
        public int[]? CollectedTris;
        public int[]? CollectedTriProbeId;
        public int ProbeCount;
        public Vec3[]? CollectedNormals;
        public double[]? CollectedAreas;
        public int[]? CollectedNeighbors;   // [localT*3 + e] -> localT or -1
    }

    /// <summary>Compact open-addressed hash table keyed by undirected vertex-pair ulong.</summary>
    private sealed class EdgeTable
    {
        public readonly ulong[] Keys;
        public readonly int[] T0;
        public readonly int[] T1;
        public readonly byte[] E0;
        public readonly byte[] E1;
        public readonly byte[] Count;
        public readonly int[] UsedSlots;
        public int EdgeCount;
        private readonly int _mask;

        public EdgeTable(int estimatedEdges)
        {
            int cap = 16;
            int minCap = Math.Max(16, estimatedEdges * 2);
            while (cap < minCap) cap <<= 1;

            Keys = new ulong[cap];
            T0 = new int[cap];
            T1 = new int[cap];
            E0 = new byte[cap];
            E1 = new byte[cap];
            Count = new byte[cap];
            UsedSlots = new int[Math.Min(cap, Math.Max(16, estimatedEdges + estimatedEdges / 2 + 16))];
            _mask = cap - 1;
        }

        public void Add(int u, int v, int tri, byte edgeIdx)
        {
            if (u == v) return;
            uint lo = u < v ? (uint)u : (uint)v;
            uint hi = u < v ? (uint)v : (uint)u;
            ulong key = ((ulong)lo << 32) | hi;

            ulong h = key ^ (key >> 33);
            h *= 0xff51afd7ed558ccdUL;
            h ^= h >> 33;
            int slot = (int)h & _mask;

            while (true)
            {
                ulong existing = Keys[slot];
                if (existing == 0)
                {
                    Keys[slot] = key;
                    T0[slot] = tri;
                    T1[slot] = -1;
                    E0[slot] = edgeIdx;
                    Count[slot] = 1;
                    if (EdgeCount < UsedSlots.Length)
                        UsedSlots[EdgeCount] = slot;
                    EdgeCount++;
                    return;
                }
                if (existing == key)
                {
                    byte c = Count[slot];
                    if (c == 1)
                    {
                        T1[slot] = tri;
                        E1[slot] = edgeIdx;
                        Count[slot] = 2;
                    }
                    else if (c < 255)
                    {
                        Count[slot] = (byte)(c + 1);
                    }
                    return;
                }
                slot = (slot + 1) & _mask;
            }
        }
    }

    // =========================================================================
    // Path A: Exact Topology & Geometry Scan (<= 32,000 triangles)
    // =========================================================================

    private static GeometryScanResult ScanExact(
        MeshData mesh, Vec3 bMin, Vec3 bMax, double diag, double coplanarTol,
        CancellationToken cancellationToken)
    {
        int nTris = mesh.TriangleCount;
        int nVerts = mesh.Vertices.Length;
        var verts = mesh.Vertices;
        var idx = mesh.Indices;

        var triNormals = new Vec3[nTris];
        var triAreas = new double[nTris];
        var triNeighbors = new int[nTris * 3];
        Array.Fill(triNeighbors, -1);

        var angleSum = new double[nVerts];
        var dualArea = new double[nVerts];
        var vUsed = new bool[nVerts];
        var vNormSum = new Vec3[nVerts];
        var edges = new EdgeTable(nTris * 3 / 2 + 16);

        double totalArea = 0.0;
        double signedVol6 = 0.0;

        for (int t = 0; t < nTris; t++)
        {
            if ((t & 1023) == 0) cancellationToken.ThrowIfCancellationRequested();
            int ia = idx[t * 3], ib = idx[t * 3 + 1], ic = idx[t * 3 + 2];
            if ((uint)ia >= (uint)nVerts || (uint)ib >= (uint)nVerts || (uint)ic >= (uint)nVerts)
                continue;
            var a = verts[ia]; var b = verts[ib]; var c = verts[ic];
            if (!a.IsFinite || !b.IsFinite || !c.IsFinite) continue;

            var ab = b - a;
            var ac = c - a;
            var cr = Vec3.Cross(ab, ac);
            double len = cr.Length;
            double area = 0.5 * len;
            triAreas[t] = area;
            totalArea += area;
            signedVol6 += Vec3.Dot(a, Vec3.Cross(b, c));
            triNormals[t] = len > 1e-15 ? cr / len : Vec3.Zero;

            double thirdArea = area * (1.0 / 3.0);
            dualArea[ia] += thirdArea;
            dualArea[ib] += thirdArea;
            dualArea[ic] += thirdArea;

            vUsed[ia] = vUsed[ib] = vUsed[ic] = true;
            vNormSum[ia] += cr;
            vNormSum[ib] += cr;
            vNormSum[ic] += cr;

            angleSum[ia] += CornerAngle(ab, ac);
            angleSum[ib] += CornerAngle(c - b, a - b);
            angleSum[ic] += CornerAngle(a - c, b - c);

            edges.Add(ia, ib, t, 0);
            edges.Add(ib, ic, t, 1);
            edges.Add(ic, ia, t, 2);
        }

        var vNorm = new Vec3[nVerts];
        for (int v = 0; v < nVerts; v++)
            vNorm[v] = vNormSum[v].Normalized();

        var isSharpCurv = new bool[nVerts];
        var isSharpNoise = new bool[nVerts];
        var vNbrPosSum = new Vec3[nVerts];
        var vNbrCount = new int[nVerts];
        var vSmoothNormSum = new Vec3[nVerts];
        for (int v = 0; v < nVerts; v++) vSmoothNormSum[v] = vNorm[v];

        var triNbNormSum = new Vec3[nTris];
        var triNbCount = new byte[nTris];

        int openEdges = 0, nonManifoldEdges = 0, interiorEdges = 0, flatEdges = 0;
        int nonSliverPairs = 0, coplanarPairs = 0;

        int usedCount = Math.Min(edges.EdgeCount, edges.UsedSlots.Length);
        bool scanAllSlots = edges.EdgeCount > edges.UsedSlots.Length;
        int loopLimit = scanAllSlots ? edges.Keys.Length : usedCount;

        for (int i = 0; i < loopLimit; i++)
        {
            if ((i & 1023) == 0) cancellationToken.ThrowIfCancellationRequested();
            int slot = scanAllSlots ? i : edges.UsedSlots[i];
            ulong key = edges.Keys[slot];
            if (key == 0) continue;

            int u = (int)(key >> 32);
            int v = (int)(key & 0xFFFFFFFFUL);
            byte cnt = edges.Count[slot];

            if (cnt == 1)
            {
                openEdges++;
                isSharpCurv[u] = isSharpCurv[v] = true;
                isSharpNoise[u] = isSharpNoise[v] = true;
                continue;
            }
            if (cnt > 2)
            {
                nonManifoldEdges++;
                isSharpCurv[u] = isSharpCurv[v] = true;
                isSharpNoise[u] = isSharpNoise[v] = true;
                continue;
            }

            int t0 = edges.T0[slot], t1 = edges.T1[slot];
            triNeighbors[t0 * 3 + edges.E0[slot]] = t1;
            triNeighbors[t1 * 3 + edges.E1[slot]] = t0;

            interiorEdges++;
            var n0 = triNormals[t0];
            var n1 = triNormals[t1];
            double dot = Vec3.Dot(n0, n1);
            if (dot >= CosFlat) flatEdges++;
            if (dot < CosSharpCurvature) { isSharpCurv[u] = true; isSharpCurv[v] = true; }
            if (dot < CosSharpNoise) { isSharpNoise[u] = true; isSharpNoise[v] = true; }
            else
            {
                triNbNormSum[t0] += n1;
                triNbCount[t0]++;
                triNbNormSum[t1] += n0;
                triNbCount[t1]++;
            }

            vNbrPosSum[u] += verts[v]; vNbrCount[u]++;
            vNbrPosSum[v] += verts[u]; vNbrCount[v]++;
            vSmoothNormSum[u] += vNorm[v];
            vSmoothNormSum[v] += vNorm[u];

            // Coplanar adjacent triangle test (rejecting slivers where |e1 x e2| <= 1e-3 * |e1| * |e2|).
            int a0 = idx[t0 * 3], b0 = idx[t0 * 3 + 1], c0 = idx[t0 * 3 + 2];
            var e1 = verts[b0] - verts[a0];
            var e2 = verts[c0] - verts[a0];
            var cr0 = Vec3.Cross(e1, e2);
            double lc = cr0.Length;
            if (lc > 1e-3 * e1.Length * e2.Length)
            {
                int a1 = idx[t1 * 3], b1 = idx[t1 * 3 + 1], c1 = idx[t1 * 3 + 2];
                int opp = (a1 != u && a1 != v) ? a1 : (b1 != u && b1 != v) ? b1 : c1;
                if (opp != u && opp != v)
                {
                    nonSliverPairs++;
                    double dist = Math.Abs(Vec3.Dot(verts[opp] - verts[u], cr0 / lc));
                    if (dist <= coplanarTol) coplanarPairs++;
                }
            }
        }

        // Smooth vertex normals (1-pass average over 1-ring) & 1-ring signed plane residuals
        var vSmoothNorm = new Vec3[nVerts];
        var rVal = new double[nVerts];
        var hasR = new bool[nVerts];
        for (int v = 0; v < nVerts; v++)
        {
            vSmoothNorm[v] = vSmoothNormSum[v].Normalized();
            if (vUsed[v] && !isSharpNoise[v] && vNbrCount[v] >= 3 && vNorm[v].Length > 0.5)
            {
                var meanNbr = vNbrPosSum[v] / vNbrCount[v];
                rVal[v] = Vec3.Dot(verts[v] - meanNbr, vNorm[v]);
                hasR[v] = true;
            }
        }

        // Tessellation-invariant discrete Gaussian curvature on smooth interior vertices:
        // raw angle defect |2*pi - sum(theta)| shrinks as 1/V on dense meshes, whereas
        // dimensionless |K|*diag^2 = (defect / dualArea) * diag^2 stays invariant across 1k..5M tris.
        int smoothInterior = 0, doublyCurved = 0;
        const double TwoPi = 2.0 * Math.PI;
        double diagSq = diag * diag;
        double coplSq = coplanarTol * coplanarTol;
        for (int v = 0; v < nVerts; v++)
        {
            if (!vUsed[v] || isSharpCurv[v]) continue;
            smoothInterior++;
            double defect = Math.Abs(TwoPi - angleSum[v]);
            double aV = dualArea[v];
            double angleFloor = aV > 1e-18 ? Math.Max(1e-7, 20.0 * coplSq / aV) : 1e-4;
            if (defect > 0.002 || (defect > angleFloor && aV > 1e-18 && (defect / aV) * diagSq > 0.75))
                doublyCurved++;
        }

        // Compute noise signals on smooth interior edges & triangles
        var (estNoiseMm, biLapCorr, triJitterDeg, noiseSamples) = ComputeNoiseMetrics(
            verts, vSmoothNorm, isSharpNoise, rVal, hasR,
            triNormals, triNbNormSum, triNbCount,
            edges, localIsCore: null, cancellationToken);

        double openRatio = (double)openEdges / Math.Max(1, edges.EdgeCount);
        double flatShare = (double)flatEdges / Math.Max(1, interiorEdges);
        double coplanarShare = (double)coplanarPairs / Math.Max(1, nonSliverPairs);
        bool looksCad = nonSliverPairs >= 24 && coplanarShare >= 0.15;

        return new GeometryScanResult
        {
            TotalArea = totalArea,
            SignedVolume = signedVol6 / 6.0,
            OpenEdgeRatio = openRatio,
            HasNonManifoldDefect = nonManifoldEdges > 0,
            FlatEdgeShare = flatShare,
            CoplanarEdgeShare = coplanarShare,
            LooksCadTessellated = looksCad,
            DoublyCurvedSmoothShare = (double)doublyCurved / Math.Max(1, smoothInterior),
            SmoothInteriorVertexCount = smoothInterior,
            EstimatedNoiseMm = estNoiseMm,
            BiLaplacianCorrelation = biLapCorr,
            TriangleNormalJitterDeg = triJitterDeg,
            NoiseSampleCount = noiseSamples,
            TriNormals = triNormals,
            TriAreas = triAreas,
            TriNeighbors = triNeighbors,
            GridMin = bMin
        };
    }

    // =========================================================================
    // Path B: O(N) Complete-Star Stratified Scan (> 32,000 triangles)
    // =========================================================================

    private static GeometryScanResult ScanStratified(
        MeshData mesh, Vec3 bMin, Vec3 bMax, double diag, double coplanarTol,
        CancellationToken cancellationToken)
    {
        int nTris = mesh.TriangleCount;
        int nVerts = mesh.Vertices.Length;
        var verts = mesh.Vertices;
        var idx = mesh.Indices;

        var size = bMax - bMin;
        double maxExtent = Math.Max(size.X, Math.Max(size.Y, size.Z));
        double cellSize = Math.Max(maxExtent / GridDim, 1e-9);
        int nx = Math.Clamp((int)Math.Ceiling(size.X / cellSize), 1, GridDim);
        int ny = Math.Clamp((int)Math.Ceiling(size.Y / cellSize), 1, GridDim);
        int nz = Math.Clamp((int)Math.Ceiling(size.Z / cellSize), 1, GridDim);
        int totalCells = nx * ny * nz;
        double invCell = 1.0 / cellSize;

        var cellTriCount = new int[totalCells];
        var cellArea = new double[totalCells];
        var cellRepTri = new int[totalCells];
        Array.Fill(cellRepTri, -1);
        var cellReservoirTris = new int[totalCells * ReservoirPerCell];
        var cellReservoirCounts = new byte[totalCells];

        double totalArea = 0.0;
        double signedVol6 = 0.0;

        // Pass 1: single linear scan over all N triangles for area, signed volume, spatial cell occupancy & reservoir.
        for (int t = 0; t < nTris; t++)
        {
            if ((t & 4095) == 0) cancellationToken.ThrowIfCancellationRequested();
            int ia = idx[t * 3], ib = idx[t * 3 + 1], ic = idx[t * 3 + 2];
            if ((uint)ia >= (uint)nVerts || (uint)ib >= (uint)nVerts || (uint)ic >= (uint)nVerts)
                continue;
            var a = verts[ia]; var b = verts[ib]; var c = verts[ic];
            if (!a.IsFinite || !b.IsFinite || !c.IsFinite) continue;

            var cr = Vec3.Cross(b - a, c - a);
            double area = 0.5 * cr.Length;
            totalArea += area;
            signedVol6 += Vec3.Dot(a, Vec3.Cross(b, c));

            double cx = (a.X + b.X + c.X) * (1.0 / 3.0);
            double cy = (a.Y + b.Y + c.Y) * (1.0 / 3.0);
            double cz = (a.Z + b.Z + c.Z) * (1.0 / 3.0);
            int gx = Math.Clamp((int)((cx - bMin.X) * invCell), 0, nx - 1);
            int gy = Math.Clamp((int)((cy - bMin.Y) * invCell), 0, ny - 1);
            int gz = Math.Clamp((int)((cz - bMin.Z) * invCell), 0, nz - 1);
            int cid = (gz * ny + gy) * nx + gx;

            int count = ++cellTriCount[cid];
            cellArea[cid] += area;
            if (cellRepTri[cid] < 0) cellRepTri[cid] = t;

            // Deterministic reservoir sampling of up to ReservoirPerCell triangles per cell.
            byte rc = cellReservoirCounts[cid];
            if (rc < ReservoirPerCell)
            {
                cellReservoirTris[cid * ReservoirPerCell + rc] = t;
                cellReservoirCounts[cid] = (byte)(rc + 1);
            }
            else
            {
                ulong h = ((ulong)(uint)t * 2654435761UL) ^ ((ulong)(uint)cid * 2246822519UL);
                int slot = (int)(h % (ulong)count);
                if (slot < ReservoirPerCell)
                    cellReservoirTris[cid * ReservoirPerCell + slot] = t;
            }
        }

        // Collect occupied cells in deterministic ascending order
        var occupiedList = new List<int>(Math.Min(totalCells, 4096));
        for (int c = 0; c < totalCells; c++)
            if (cellTriCount[c] > 0) occupiedList.Add(c);
        var occupiedCells = occupiedList.ToArray();

        // Select up to MaxProbes spatially stratified probe cells (36 strided + up to 8 highest-area cells).
        var cellToProbe = new sbyte[totalCells];
        Array.Fill(cellToProbe, (sbyte)-1);
        var probeCellIds = new List<int>(MaxProbes);

        int stridedTarget = Math.Min(36, occupiedCells.Length);
        for (int i = 0; i < stridedTarget; i++)
        {
            int cid = occupiedCells[(int)((long)i * occupiedCells.Length / stridedTarget)];
            if (cellToProbe[cid] < 0)
            {
                cellToProbe[cid] = (sbyte)probeCellIds.Count;
                probeCellIds.Add(cid);
            }
        }

        if (probeCellIds.Count < MaxProbes && occupiedCells.Length > probeCellIds.Count)
        {
            var byArea = (int[])occupiedCells.Clone();
            Array.Sort(byArea, (a, b) => cellArea[b].CompareTo(cellArea[a]));
            for (int i = 0; i < byArea.Length && probeCellIds.Count < MaxProbes; i++)
            {
                int cid = byArea[i];
                if (cellToProbe[cid] < 0)
                {
                    cellToProbe[cid] = (sbyte)probeCellIds.Count;
                    probeCellIds.Add(cid);
                }
            }
        }

        int probeCount = probeCellIds.Count;
        var probeCenter = new Vec3[probeCount];
        var probeRadiusSq = new double[probeCount];
        var probePicked = new int[probeCount];

        for (int p = 0; p < probeCount; p++)
        {
            int cid = probeCellIds[p];
            int rt = cellRepTri[cid];
            probeCenter[p] = rt >= 0 ? mesh.Centroid(rt) : bMin;
            int estVerts = Math.Max(1, cellTriCount[cid] / 2);
            if (estVerts <= 400)
            {
                probeRadiusSq[p] = double.PositiveInfinity;
            }
            else
            {
                double r = 0.65 * cellSize * Math.Sqrt(400.0 / estVerts);
                probeRadiusSq[p] = r * r;
            }
        }

        // Mark core vertices inside selected probes (O(V) single pass).
        var inCore = new bool[nVerts];
        var vertProbe = new sbyte[nVerts];
        Array.Fill(vertProbe, (sbyte)-1);
        int totalCoreVerts = 0;

        for (int v = 0; v < nVerts; v++)
        {
            if ((v & 8191) == 0) cancellationToken.ThrowIfCancellationRequested();
            var pt = verts[v];
            if (!pt.IsFinite) continue;

            int gx = Math.Clamp((int)((pt.X - bMin.X) * invCell), 0, nx - 1);
            int gy = Math.Clamp((int)((pt.Y - bMin.Y) * invCell), 0, ny - 1);
            int gz = Math.Clamp((int)((pt.Z - bMin.Z) * invCell), 0, nz - 1);
            int p = cellToProbe[(gz * ny + gy) * nx + gx];
            if (p < 0 || probePicked[p] >= 450) continue;

            double rSq = probeRadiusSq[p];
            if (double.IsInfinity(rSq))
            {
                inCore[v] = true;
                vertProbe[v] = (sbyte)p;
                probePicked[p]++;
                totalCoreVerts++;
            }
            else
            {
                var d = pt - probeCenter[p];
                if (Vec3.Dot(d, d) <= rSq)
                {
                    inCore[v] = true;
                    vertProbe[v] = (sbyte)p;
                    probePicked[p]++;
                    totalCoreVerts++;
                }
            }
        }

        // Pass 2: Complete-Star collection over all N triangles — every triangle touching ANY core vertex.
        // Guarantees 100% exact edge counts and 100% exact 1-ring stars for every core vertex!
        var collectedTrisList = new List<int>(Math.Min(MaxCollectedTriangles, totalCoreVerts * 3 + 256));
        var collectedProbeList = new List<int>(Math.Min(MaxCollectedTriangles, totalCoreVerts * 3 + 256));
        int truncatedAt = -1;

        for (int t = 0; t < nTris; t++)
        {
            if ((t & 4095) == 0) cancellationToken.ThrowIfCancellationRequested();
            int ia = idx[t * 3], ib = idx[t * 3 + 1], ic = idx[t * 3 + 2];
            if ((uint)ia >= (uint)nVerts || (uint)ib >= (uint)nVerts || (uint)ic >= (uint)nVerts)
                continue;
            if (inCore[ia] | inCore[ib] | inCore[ic])
            {
                int p = inCore[ia] ? vertProbe[ia] : (inCore[ib] ? vertProbe[ib] : vertProbe[ic]);
                collectedTrisList.Add(t);
                collectedProbeList.Add(p);
                if (collectedTrisList.Count >= MaxCollectedTriangles)
                {
                    truncatedAt = t;
                    break;
                }
            }
        }

        // Preserve the Complete-Star invariant if Pass 2 hit MaxCollectedTriangles: any core vertex
        // appearing in uncollected trailing triangles has an incomplete 1-ring star and must be
        // demoted from core so its boundary edges are not miscounted as open mesh edges.
        if (truncatedAt >= 0 && truncatedAt + 1 < nTris)
        {
            for (int t = truncatedAt + 1; t < nTris; t++)
            {
                if ((t & 8191) == 0) cancellationToken.ThrowIfCancellationRequested();
                int ia = idx[t * 3], ib = idx[t * 3 + 1], ic = idx[t * 3 + 2];
                if ((uint)ia >= (uint)nVerts || (uint)ib >= (uint)nVerts || (uint)ic >= (uint)nVerts)
                    continue;
                if (inCore[ia]) inCore[ia] = false;
                if (inCore[ib]) inCore[ib] = false;
                if (inCore[ic]) inCore[ic] = false;
            }
        }

        var collectedTris = collectedTrisList.ToArray();
        var collectedProbe = collectedProbeList.ToArray();
        int nCol = collectedTris.Length;

        // Compact local vertex indexing over collected triangles
        var globalToLocal = new Dictionary<int, int>(nCol);
        var localVertsList = new List<Vec3>(nCol);
        var localIsCoreList = new List<bool>(nCol);
        var localIdx = new int[nCol * 3];

        int MapLocal(int gv)
        {
            if (!globalToLocal.TryGetValue(gv, out int lv))
            {
                lv = localVertsList.Count;
                globalToLocal[gv] = lv;
                localVertsList.Add(verts[gv]);
                localIsCoreList.Add(inCore[gv]);
            }
            return lv;
        }

        var colNormals = new Vec3[nCol];
        var colAreas = new double[nCol];
        var colNeighbors = new int[nCol * 3];
        Array.Fill(colNeighbors, -1);

        var edges = new EdgeTable(nCol * 3 / 2 + 16);

        for (int lt = 0; lt < nCol; lt++)
        {
            if ((lt & 1023) == 0) cancellationToken.ThrowIfCancellationRequested();
            int gt = collectedTris[lt];
            int ga = idx[gt * 3], gb = idx[gt * 3 + 1], gc = idx[gt * 3 + 2];
            int la = MapLocal(ga), lb = MapLocal(gb), lc = MapLocal(gc);
            localIdx[lt * 3] = la;
            localIdx[lt * 3 + 1] = lb;
            localIdx[lt * 3 + 2] = lc;

            var a = localVertsList[la]; var b = localVertsList[lb]; var c = localVertsList[lc];
            if (!a.IsFinite || !b.IsFinite || !c.IsFinite) continue;

            var cr = Vec3.Cross(b - a, c - a);
            double len = cr.Length;
            colAreas[lt] = 0.5 * len;
            colNormals[lt] = len > 1e-15 ? cr / len : Vec3.Zero;

            edges.Add(la, lb, lt, 0);
            edges.Add(lb, lc, lt, 1);
            edges.Add(lc, la, lt, 2);
        }

        var localVerts = localVertsList.ToArray();
        var localIsCore = localIsCoreList.ToArray();
        int nLocalVerts = localVerts.Length;

        var angleSum = new double[nLocalVerts];
        var dualArea = new double[nLocalVerts];
        var vNormSum = new Vec3[nLocalVerts];
        for (int lt = 0; lt < nCol; lt++)
        {
            int la = localIdx[lt * 3], lb = localIdx[lt * 3 + 1], lc = localIdx[lt * 3 + 2];
            var a = localVerts[la]; var b = localVerts[lb]; var c = localVerts[lc];
            if (!a.IsFinite || !b.IsFinite || !c.IsFinite) continue;
            var ab = b - a; var ac = c - a;
            var cr = Vec3.Cross(ab, ac);
            vNormSum[la] += cr; vNormSum[lb] += cr; vNormSum[lc] += cr;
            double thirdArea = colAreas[lt] * (1.0 / 3.0);
            dualArea[la] += thirdArea;
            dualArea[lb] += thirdArea;
            dualArea[lc] += thirdArea;
            angleSum[la] += CornerAngle(ab, ac);
            angleSum[lb] += CornerAngle(c - b, a - b);
            angleSum[lc] += CornerAngle(a - c, b - c);
        }

        var vNorm = new Vec3[nLocalVerts];
        for (int v = 0; v < nLocalVerts; v++) vNorm[v] = vNormSum[v].Normalized();

        var isSharpCurv = new bool[nLocalVerts];
        var isSharpNoise = new bool[nLocalVerts];
        var vNbrPosSum = new Vec3[nLocalVerts];
        var vNbrCount = new int[nLocalVerts];
        var vSmoothNormSum = new Vec3[nLocalVerts];
        for (int v = 0; v < nLocalVerts; v++) vSmoothNormSum[v] = vNorm[v];

        var triNbNormSum = new Vec3[nCol];
        var triNbCount = new byte[nCol];

        int openEdges = 0, nonManifoldEdges = 0, interiorEdges = 0, flatEdges = 0, coreEdges = 0;
        int nonSliverPairs = 0, coplanarPairs = 0;

        int usedCount = Math.Min(edges.EdgeCount, edges.UsedSlots.Length);
        bool scanAllSlots = edges.EdgeCount > edges.UsedSlots.Length;
        int loopLimit = scanAllSlots ? edges.Keys.Length : usedCount;

        for (int i = 0; i < loopLimit; i++)
        {
            if ((i & 1023) == 0) cancellationToken.ThrowIfCancellationRequested();
            int slot = scanAllSlots ? i : edges.UsedSlots[i];
            ulong key = edges.Keys[slot];
            if (key == 0) continue;

            int u = (int)(key >> 32);
            int v = (int)(key & 0xFFFFFFFFUL);
            bool touchesCore = localIsCore[u] | localIsCore[v];
            byte cnt = edges.Count[slot];

            if (cnt == 1)
            {
                if (touchesCore)
                {
                    coreEdges++;
                    openEdges++;
                    isSharpCurv[u] = isSharpCurv[v] = true;
                    isSharpNoise[u] = isSharpNoise[v] = true;
                }
                continue;
            }
            if (cnt > 2)
            {
                if (touchesCore)
                {
                    coreEdges++;
                    nonManifoldEdges++;
                    isSharpCurv[u] = isSharpCurv[v] = true;
                    isSharpNoise[u] = isSharpNoise[v] = true;
                }
                continue;
            }

            int t0 = edges.T0[slot], t1 = edges.T1[slot];
            colNeighbors[t0 * 3 + edges.E0[slot]] = t1;
            colNeighbors[t1 * 3 + edges.E1[slot]] = t0;

            var n0 = colNormals[t0];
            var n1 = colNormals[t1];
            double dot = Vec3.Dot(n0, n1);

            if (touchesCore)
            {
                coreEdges++;
                interiorEdges++;
                if (dot >= CosFlat) flatEdges++;
                if (dot < CosSharpCurvature) { isSharpCurv[u] = true; isSharpCurv[v] = true; }
                if (dot < CosSharpNoise) { isSharpNoise[u] = true; isSharpNoise[v] = true; }
                else
                {
                    triNbNormSum[t0] += n1; triNbCount[t0]++;
                    triNbNormSum[t1] += n0; triNbCount[t1]++;
                }

                // Coplanar test
                int a0 = localIdx[t0 * 3], b0 = localIdx[t0 * 3 + 1], c0 = localIdx[t0 * 3 + 2];
                var e1 = localVerts[b0] - localVerts[a0];
                var e2 = localVerts[c0] - localVerts[a0];
                var cr0 = Vec3.Cross(e1, e2);
                double lc = cr0.Length;
                if (lc > 1e-3 * e1.Length * e2.Length)
                {
                    int a1 = localIdx[t1 * 3], b1 = localIdx[t1 * 3 + 1], c1 = localIdx[t1 * 3 + 2];
                    int opp = (a1 != u && a1 != v) ? a1 : (b1 != u && b1 != v) ? b1 : c1;
                    if (opp != u && opp != v)
                    {
                        nonSliverPairs++;
                        double dist = Math.Abs(Vec3.Dot(localVerts[opp] - localVerts[u], cr0 / lc));
                        if (dist <= coplanarTol) coplanarPairs++;
                    }
                }
            }

            vNbrPosSum[u] += localVerts[v]; vNbrCount[u]++;
            vNbrPosSum[v] += localVerts[u]; vNbrCount[v]++;
            vSmoothNormSum[u] += vNorm[v];
            vSmoothNormSum[v] += vNorm[u];
        }

        var vSmoothNorm = new Vec3[nLocalVerts];
        var rVal = new double[nLocalVerts];
        var hasR = new bool[nLocalVerts];
        for (int v = 0; v < nLocalVerts; v++)
        {
            vSmoothNorm[v] = vSmoothNormSum[v].Normalized();
            if (localIsCore[v] && !isSharpNoise[v] && vNbrCount[v] >= 3 && vNorm[v].Length > 0.5)
            {
                var meanNbr = vNbrPosSum[v] / vNbrCount[v];
                rVal[v] = Vec3.Dot(localVerts[v] - meanNbr, vNorm[v]);
                hasR[v] = true;
            }
        }

        int smoothInterior = 0, doublyCurved = 0;
        const double TwoPi = 2.0 * Math.PI;
        double diagSq = diag * diag;
        double coplSq = coplanarTol * coplanarTol;
        for (int v = 0; v < nLocalVerts; v++)
        {
            if (!localIsCore[v] || isSharpCurv[v]) continue;
            smoothInterior++;
            double defect = Math.Abs(TwoPi - angleSum[v]);
            double aV = dualArea[v];
            double angleFloor = aV > 1e-18 ? Math.Max(1e-7, 20.0 * coplSq / aV) : 1e-4;
            if (defect > 0.002 || (defect > angleFloor && aV > 1e-18 && (defect / aV) * diagSq > 0.75))
                doublyCurved++;
        }

        var (estNoiseMm, biLapCorr, triJitterDeg, noiseSamples) = ComputeNoiseMetrics(
            localVerts, vSmoothNorm, isSharpNoise, rVal, hasR,
            colNormals, triNbNormSum, triNbCount,
            edges, localIsCore, cancellationToken);

        double openRatio = (double)openEdges / Math.Max(1, coreEdges);
        double flatShare = (double)flatEdges / Math.Max(1, interiorEdges);
        double coplanarShare = (double)coplanarPairs / Math.Max(1, nonSliverPairs);
        bool looksCad = nonSliverPairs >= 24 && coplanarShare >= 0.15;

        return new GeometryScanResult
        {
            TotalArea = totalArea,
            SignedVolume = signedVol6 / 6.0,
            OpenEdgeRatio = openRatio,
            HasNonManifoldDefect = nonManifoldEdges > 0,
            FlatEdgeShare = flatShare,
            CoplanarEdgeShare = coplanarShare,
            LooksCadTessellated = looksCad,
            DoublyCurvedSmoothShare = (double)doublyCurved / Math.Max(1, smoothInterior),
            SmoothInteriorVertexCount = smoothInterior,
            EstimatedNoiseMm = estNoiseMm,
            BiLaplacianCorrelation = biLapCorr,
            TriangleNormalJitterDeg = triJitterDeg,
            NoiseSampleCount = noiseSamples,
            GridMin = bMin,
            GridCellSize = cellSize,
            GridNx = nx,
            GridNy = ny,
            GridNz = nz,
            CellAreas = cellArea,
            OccupiedCells = occupiedCells,
            CellReservoirTris = cellReservoirTris,
            CellReservoirCounts = cellReservoirCounts,
            CollectedTris = collectedTris,
            CollectedTriProbeId = collectedProbe,
            ProbeCount = probeCount,
            CollectedNormals = colNormals,
            CollectedAreas = colAreas,
            CollectedNeighbors = colNeighbors
        };
    }

    // =========================================================================
    // Curvature-Canceling High-Frequency Noise Estimator
    // =========================================================================

    private static (double NoiseMm, double BiLapCorr, double TriJitterDeg, int SampleCount) ComputeNoiseMetrics(
        Vec3[] verts,
        Vec3[] vSmoothNorm,
        bool[] isSharpNoise,
        double[] rVal,
        bool[] hasR,
        Vec3[] triNormals,
        Vec3[] triNbNormSum,
        byte[] triNbCount,
        EdgeTable edges,
        bool[]? localIsCore,
        CancellationToken cancellationToken)
    {
        int nVerts = verts.Length;
        var vNbrRSum = new double[nVerts];
        var vNbrRCount = new int[nVerts];

        int usedCount = Math.Min(edges.EdgeCount, edges.UsedSlots.Length);
        bool scanAllSlots = edges.EdgeCount > edges.UsedSlots.Length;
        int loopLimit = scanAllSlots ? edges.Keys.Length : usedCount;

        var edgeResiduals = new List<double>(Math.Min(16_384, edges.EdgeCount / 2 + 16));

        for (int i = 0; i < loopLimit; i++)
        {
            if ((i & 2047) == 0) cancellationToken.ThrowIfCancellationRequested();
            int slot = scanAllSlots ? i : edges.UsedSlots[i];
            ulong key = edges.Keys[slot];
            if (key == 0 || edges.Count[slot] != 2) continue;

            int u = (int)(key >> 32);
            int v = (int)(key & 0xFFFFFFFFUL);
            if (isSharpNoise[u] || isSharpNoise[v]) continue;
            if (localIsCore is not null && (!localIsCore[u] || !localIsCore[v])) continue;

            if (hasR[u] && hasR[v])
            {
                vNbrRSum[u] += rVal[v]; vNbrRCount[u]++;
                vNbrRSum[v] += rVal[u]; vNbrRCount[v]++;
            }

            var nAvg = vSmoothNorm[u] + vSmoothNorm[v];
            double nLen = nAvg.Length;
            if (nLen > 0.5)
            {
                double dEdge = Math.Abs(Vec3.Dot(verts[v] - verts[u], nAvg / nLen));
                if (double.IsFinite(dEdge))
                    edgeResiduals.Add(dEdge);
            }
        }

        // Bi-Laplacian high-frequency residual b[v] = r[v] - mean(r[u]) cancels smooth curvature.
        var bVal = new double[nVerts];
        var hasB = new bool[nVerts];
        for (int v = 0; v < nVerts; v++)
        {
            if (hasR[v] && vNbrRCount[v] >= 2)
            {
                bVal[v] = rVal[v] - vNbrRSum[v] / vNbrRCount[v];
                hasB[v] = true;
            }
        }

        // Neighbor correlation rho(b_u, b_v) and high-frequency difference |b_u - b_v|:
        // Smooth curved surfaces (including organic blobs) have strong positive rho_b (~+0.80..+0.98),
        // whereas high-frequency scanner noise has negative or near-zero rho_b (~-0.35..+0.15).
        double sumB = 0.0, sumB2 = 0.0, sumBuBv = 0.0;
        int pairCount = 0;
        var hfDiffs = new List<double>(Math.Min(16_384, edgeResiduals.Count + 16));

        for (int i = 0; i < loopLimit; i++)
        {
            if ((i & 2047) == 0) cancellationToken.ThrowIfCancellationRequested();
            int slot = scanAllSlots ? i : edges.UsedSlots[i];
            ulong key = edges.Keys[slot];
            if (key == 0 || edges.Count[slot] != 2) continue;

            int u = (int)(key >> 32);
            int v = (int)(key & 0xFFFFFFFFUL);
            if (!hasB[u] || !hasB[v]) continue;
            if (localIsCore is not null && (!localIsCore[u] || !localIsCore[v])) continue;

            double bu = bVal[u], bv = bVal[v];
            sumB += bu + bv;
            sumB2 += bu * bu + bv * bv;
            sumBuBv += bu * bv;
            pairCount++;

            double diff = Math.Abs(bu - bv);
            if (double.IsFinite(diff))
                hfDiffs.Add(diff);
        }

        double biLapCorr = 0.0;
        if (pairCount >= 8)
        {
            double mean = sumB / (2.0 * pairCount);
            double variance = sumB2 / (2.0 * pairCount) - mean * mean;
            double cov = sumBuBv / pairCount - mean * mean;
            biLapCorr = variance > 1e-24 ? Math.Clamp(cov / variance, -1.0, 1.0) : 0.0;
        }

        // Triangle normal jitter relative to the average of its 3 smooth edge-neighbors:
        // Zero on spheres/cylinders/planes/cones (1st-order curvature tilts cancel across 3 sides),
        // large on noisy scans.
        var triJitters = new List<double>(Math.Min(16_384, triNormals.Length));
        for (int t = 0; t < triNormals.Length; t++)
        {
            if (triNbCount[t] != 3) continue;
            var nt = triNormals[t];
            var nbAvg = triNbNormSum[t].Normalized();
            if (nt.Length < 0.5 || nbAvg.Length < 0.5) continue;
            double angDeg = MeshTopology.UnsignedDihedralRad(nt, nbAvg) * (180.0 / Math.PI);
            if (double.IsFinite(angDeg))
                triJitters.Add(angDeg);
        }

        double edgeNoiseMm = edgeResiduals.Count >= 8 ? Median(edgeResiduals) / 0.85 : 0.0;
        double hfDiffNoiseMm = hfDiffs.Count >= 8 ? Median(hfDiffs) / 1.15 : edgeNoiseMm;
        double triJitterDeg = triJitters.Count >= 8 ? Median(triJitters) : 0.0;

        double estimatedNoiseMm;
        int samples = Math.Max(edgeResiduals.Count, hfDiffs.Count);
        if (samples < 8)
        {
            estimatedNoiseMm = 0.0;
        }
        else if (biLapCorr >= 0.45)
        {
            // Spatially correlated curvature (smooth organic surface / coarse curved CAD):
            // take the conservative lower estimate so smooth curvature is never mistaken for noise.
            estimatedNoiseMm = Math.Min(edgeNoiseMm, hfDiffNoiseMm);
        }
        else
        {
            estimatedNoiseMm = Math.Min(edgeNoiseMm, 1.35 * hfDiffNoiseMm);
        }

        if (!double.IsFinite(estimatedNoiseMm) || estimatedNoiseMm < 0.0)
            estimatedNoiseMm = 0.0;

        return (estimatedNoiseMm, biLapCorr, triJitterDeg, samples);
    }

    // =========================================================================
    // Analytic Share Estimation — Direct Path (<= 20,000 triangles)
    // =========================================================================

    private static double EstimateAnalyticShareDirect(
        MeshData mesh,
        GeometryScanResult scan,
        double diag,
        double fitTol,
        bool isNoisyScan,
        CancellationToken cancellationToken)
    {
        int nTris = mesh.TriangleCount;
        if (nTris == 0 || scan.TotalArea <= 1e-15) return 0.0;

        // 0. Fast whole-mesh exact sphere / torus check on closed meshes
        if (scan.OpenEdgeRatio < 0.005 && TryWholeMeshSphereOrTorus(mesh, diag, fitTol, isNoisyScan))
            return 1.0;

        var rawNormals = scan.TriNormals!;
        var areas = scan.TriAreas!;
        var neighbors = scan.TriNeighbors!;

        // 1. Bilateral normal smoothing (ONLY on local normal buffer) when noisy so dihedral growth
        //    separates flat flanges, cylindrical bores, and cast webs cleanly without blurring creases.
        var workNormals = isNoisyScan
            ? SmoothTriangleNormalsBilateral(rawNormals, neighbors, passes: 3, creaseDeg: 38.0, cancellationToken)
            : rawNormals;

        // 2. Grow normal-coherent dihedral regions
        double growDeg = isNoisyScan ? 15.0 : 12.0;
        double cosGrow = Math.Cos(growDeg * Math.PI / 180.0);
        var visited = new bool[nTris];
        var regions = new List<(double Area, int[] Tris)>();
        var queue = new Queue<int>();

        for (int seed = 0; seed < nTris; seed++)
        {
            if (visited[seed]) continue;
            if ((seed & 1023) == 0) cancellationToken.ThrowIfCancellationRequested();

            visited[seed] = true;
            queue.Enqueue(seed);
            var list = new List<int>();
            double area = 0.0;

            while (queue.Count > 0)
            {
                int u = queue.Dequeue();
                list.Add(u);
                area += areas[u];
                var nu = workNormals[u];
                if (nu.Length < 0.5) continue;

                for (int e = 0; e < 3; e++)
                {
                    int nb = neighbors[u * 3 + e];
                    if (nb < 0 || visited[nb]) continue;
                    if (Vec3.Dot(nu, workNormals[nb]) >= cosGrow)
                    {
                        visited[nb] = true;
                        queue.Enqueue(nb);
                    }
                }
            }

            regions.Add((area, list.ToArray()));
        }

        regions.Sort((a, b) => b.Area.CompareTo(a.Area));

        double analyticArea = 0.0;
        double scannedArea = 0.0;
        int minRegionTris = nTris < 200 ? 2 : 6;
        int maxRegionsToTest = Math.Min(regions.Count, 80);

        for (int r = 0; r < maxRegionsToTest; r++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (rArea, rTris) = regions[r];
            scannedArea += rArea;

            if (rTris.Length < minRegionTris && rArea < 0.015 * scan.TotalArea)
                continue;

            // Sample up to 360 representative triangles from the region for fast fitting
            var (pts, nrms, wts) = SampleRegionCentroids(mesh, rTris, workNormals, areas, maxSamples: 360);
            if (pts.Length < 3) continue;

            if (TryFitSingleRegionAnalytic(
                    mesh, rTris, pts, nrms, wts, diag, fitTol, scan.EstimatedNoiseMm, isNoisyScan))
            {
                analyticArea += rArea;
                continue;
            }

            // Failed single-primitive fit on a substantial region (e.g., tangent fillet bridged a planar
            // flange or cylindrical bore into a curved cast/organic web!). Run fast localized RANSAC probe
            // inside this region to measure honest analytic sub-surfaces without falsely accepting organic skin.
            if (rArea >= 0.08 * scan.TotalArea && rTris.Length >= 40)
            {
                double subShare = ProbeMixedRegionAnalyticArea(
                    mesh, rTris, workNormals, areas, scan.TotalArea, diag, fitTol,
                    scan.EstimatedNoiseMm, isNoisyScan, cancellationToken);
                analyticArea += subShare;
            }

            if (scannedArea >= 0.99 * scan.TotalArea && r >= 24) break;
        }

        return Math.Clamp(analyticArea / scan.TotalArea, 0.0, 1.0);
    }

    // =========================================================================
    // Analytic Share Estimation — Stratified Path (> 20,000 triangles)
    // =========================================================================

    private static double EstimateAnalyticShareStratified(
        MeshData mesh,
        GeometryScanResult scan,
        double diag,
        double fitTol,
        bool isNoisyScan,
        CancellationToken cancellationToken)
    {
        if (scan.TotalArea <= 1e-15) return 0.0;

        // 0. Fast whole-mesh sphere & torus checks (strided -> < 5 ms even on 5M tris!)
        if (scan.OpenEdgeRatio < 0.005 && TryWholeMeshSphereStrided(mesh, diag, fitTol, isNoisyScan))
            return 1.0;
        if (!isNoisyScan && scan.OpenEdgeRatio < 0.005 && TryWholeMeshTorusStrided(mesh, diag, fitTol))
            return 1.0;

        // Ensure we have the stratified cell pool & probes (when 20k < triCount <= 32k, build lightweight pool)
        if (scan.OccupiedCells is null || scan.CollectedTris is null)
            BuildLightweightPoolForMediumMesh(mesh, scan, cancellationToken);

        var occupied = scan.OccupiedCells!;
        var cellAreas = scan.CellAreas!;
        var resTris = scan.CellReservoirTris!;
        var resCounts = scan.CellReservoirCounts!;

        // 1. Build global unbiased area-weighted scoring pool (~3,600 real surface triangles across ALL occupied cells).
        var poolPos = new List<Vec3>(4096);
        var poolNrm = new List<Vec3>(4096);
        var poolWeight = new List<double>(4096);
        double totalPoolWeight = 0.0;

        int maxPerCell = occupied.Length <= 800 ? 4 : (occupied.Length <= 2000 ? 2 : 1);
        for (int i = 0; i < occupied.Length; i++)
        {
            if ((i & 511) == 0) cancellationToken.ThrowIfCancellationRequested();
            int cid = occupied[i];
            int cnt = resCounts[cid];
            if (cnt == 0) continue;
            int take = Math.Min(cnt, maxPerCell);
            double w = cellAreas[cid] / take;
            int baseOff = cid * ReservoirPerCell;

            for (int k = 0; k < take; k++)
            {
                int gt = resTris[baseOff + k];
                var c = mesh.Centroid(gt);
                var n = mesh.Normal(gt);
                if (!c.IsFinite || n.Length < 0.5) continue;
                poolPos.Add(c);
                poolNrm.Add(n);
                poolWeight.Add(w);
                totalPoolWeight += w;
            }
        }

        if (poolPos.Count < 16 || totalPoolWeight <= 1e-15) return 0.0;

        int poolN = poolPos.Count;
        var claimed = new bool[poolN];

        // 2. Smooth normals inside the Complete-Star probes when noisy
        var colTris = scan.CollectedTris!;
        var colProbes = scan.CollectedTriProbeId!;
        var colRawNormals = scan.CollectedNormals!;
        var colNeighbors = scan.CollectedNeighbors!;
        var colNormals = isNoisyScan
            ? SmoothTriangleNormalsBilateral(colRawNormals, colNeighbors, passes: 3, creaseDeg: 38.0, cancellationToken)
            : colRawNormals;

        // Group collected local triangles by probe ID
        int probeCount = Math.Max(1, scan.ProbeCount);
        var probeBuckets = new List<int>[probeCount];
        for (int p = 0; p < probeCount; p++) probeBuckets[p] = new List<int>(256);
        for (int lt = 0; lt < colTris.Length; lt++)
        {
            int p = colProbes[lt];
            if ((uint)p < (uint)probeCount) probeBuckets[p].Add(lt);
        }

        // Global normal scoring tolerance is slightly looser for raw reservoir normals on noisy scans
        double globalNormalDeg = isNoisyScan
            ? Math.Clamp(22.0 + 1.5 * scan.TriangleNormalJitterDeg, 22.0, 40.0)
            : 10.0;
        double cosGlobalNormal = Math.Cos(globalNormalDeg * Math.PI / 180.0);
        double minFeatureArea = 0.015 * totalPoolWeight;

        // 3. For each stratified probe, extract dominant normal-coherent patch(es), propose Plane/Cylinder/Cone/Sphere,
        //    and validate GLOBALLY across the unbiased pool (preventing micro-patch false positives on curved bumpers!).
        var visitedLocal = new bool[colTris.Length];
        var localQueue = new Queue<int>();
        double cosPatchGrow = Math.Cos((isNoisyScan ? 16.0 : 12.0) * Math.PI / 180.0);

        for (int p = 0; p < probeCount; p++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var bucket = probeBuckets[p];
            if (bucket.Count < 8) continue;

            // Find up to 2 largest normal-coherent local sub-patches inside this probe
            var subPatches = new List<List<int>>(4);
            for (int bi = 0; bi < bucket.Count; bi++)
            {
                int seed = bucket[bi];
                if (visitedLocal[seed]) continue;
                visitedLocal[seed] = true;
                localQueue.Enqueue(seed);
                var sub = new List<int>(64);
                while (localQueue.Count > 0 && sub.Count < 320)
                {
                    int u = localQueue.Dequeue();
                    sub.Add(u);
                    var nu = colNormals[u];
                    if (nu.Length < 0.5) continue;
                    for (int e = 0; e < 3; e++)
                    {
                        int nb = colNeighbors[u * 3 + e];
                        if (nb < 0 || visitedLocal[nb]) continue;
                        if (Vec3.Dot(nu, colNormals[nb]) >= cosPatchGrow)
                        {
                            visitedLocal[nb] = true;
                            localQueue.Enqueue(nb);
                        }
                    }
                }
                if (sub.Count >= 6) subPatches.Add(sub);
            }

            subPatches.Sort((a, b) => b.Count.CompareTo(a.Count));
            int toTry = Math.Min(subPatches.Count, 2);

            for (int sp = 0; sp < toTry; sp++)
            {
                var patch = subPatches[sp];
                int step = Math.Max(1, patch.Count / 160);
                var ptsList = new List<Vec3>(Math.Min(patch.Count, 160));
                var nrmList = new List<Vec3>(Math.Min(patch.Count, 160));
                for (int k = 0; k < patch.Count; k += step)
                {
                    int lt = patch[k];
                    var c = mesh.Centroid(colTris[lt]);
                    var n = colNormals[lt];
                    if (c.IsFinite && n.Length > 0.5) { ptsList.Add(c); nrmList.Add(n); }
                }
                if (ptsList.Count < 6) continue;
                var pts = ptsList.ToArray();
                var nrms = nrmList.ToArray();

                // Propose Plane -> validate & score globally (with anti-curvature flatness check!)
                var plane = TryFitLocalPlaneModel(pts, nrms, fitTol, isNoisyScan);
                if (plane is not null)
                {
                    ScoreAndClaimGlobalPlane(
                        plane, poolPos, poolNrm, poolWeight, claimed,
                        fitTol, scan.EstimatedNoiseMm, cosGlobalNormal, diag, minFeatureArea);
                }

                // Propose Cylinder (normal-covariance OR normal-pair) -> validate & score globally with >= 50 deg sweep!
                var cyl = TryFitLocalCylinderModel(pts, nrms, diag, fitTol, isNoisyScan);
                if (cyl is not null)
                {
                    ScoreAndClaimGlobalCylinder(
                        cyl, poolPos, poolNrm, poolWeight, claimed,
                        fitTol, cosGlobalNormal, diag, minFeatureArea, isNoisyScan);
                }

                // Propose Cone -> validate & score globally with >= 50 deg sweep!
                var cone = TryFitLocalConeModel(pts, nrms, diag, fitTol, isNoisyScan);
                if (cone is not null)
                {
                    ScoreAndClaimGlobalCone(
                        cone, poolPos, poolNrm, poolWeight, claimed,
                        fitTol, cosGlobalNormal, minFeatureArea);
                }

                // Propose Sphere -> validate & score globally with solid 2D angular sweep!
                var sphere = TryFitLocalSphereModel(pts, nrms, diag, fitTol, isNoisyScan);
                if (sphere is not null)
                {
                    ScoreAndClaimGlobalSphere(
                        sphere, poolPos, poolNrm, poolWeight, claimed,
                        fitTol, cosGlobalNormal, diag, minFeatureArea);
                }
            }
        }

        double claimedWeight = 0.0;
        for (int i = 0; i < poolN; i++)
            if (claimed[i]) claimedWeight += poolWeight[i];

        return Math.Clamp(claimedWeight / totalPoolWeight, 0.0, 1.0);
    }

    private static void BuildLightweightPoolForMediumMesh(
        MeshData mesh, GeometryScanResult scan, CancellationToken cancellationToken)
    {
        var (bMin, bMax) = mesh.Bounds();
        var size = bMax - bMin;
        double maxExtent = Math.Max(size.X, Math.Max(size.Y, size.Z));
        double cellSize = Math.Max(maxExtent / GridDim, 1e-9);
        int nx = Math.Clamp((int)Math.Ceiling(size.X / cellSize), 1, GridDim);
        int ny = Math.Clamp((int)Math.Ceiling(size.Y / cellSize), 1, GridDim);
        int nz = Math.Clamp((int)Math.Ceiling(size.Z / cellSize), 1, GridDim);
        int totalCells = nx * ny * nz;
        double invCell = 1.0 / cellSize;

        var cellTriCount = new int[totalCells];
        var cellArea = new double[totalCells];
        var resTris = new int[totalCells * ReservoirPerCell];
        var resCounts = new byte[totalCells];
        var triCell = new int[mesh.TriangleCount];

        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            if ((t & 2047) == 0) cancellationToken.ThrowIfCancellationRequested();
            var c = mesh.Centroid(t);
            int gx = Math.Clamp((int)((c.X - bMin.X) * invCell), 0, nx - 1);
            int gy = Math.Clamp((int)((c.Y - bMin.Y) * invCell), 0, ny - 1);
            int gz = Math.Clamp((int)((c.Z - bMin.Z) * invCell), 0, nz - 1);
            int cid = (gz * ny + gy) * nx + gx;
            triCell[t] = cid;

            int count = ++cellTriCount[cid];
            cellArea[cid] += scan.TriAreas![t];
            byte rc = resCounts[cid];
            if (rc < ReservoirPerCell)
            {
                resTris[cid * ReservoirPerCell + rc] = t;
                resCounts[cid] = (byte)(rc + 1);
            }
            else
            {
                ulong h = ((ulong)(uint)t * 2654435761UL) ^ ((ulong)(uint)cid * 2246822519UL);
                int slot = (int)(h % (ulong)count);
                if (slot < ReservoirPerCell)
                    resTris[cid * ReservoirPerCell + slot] = t;
            }
        }

        var occList = new List<int>(1024);
        for (int c = 0; c < totalCells; c++)
            if (cellTriCount[c] > 0) occList.Add(c);
        var occupied = occList.ToArray();

        var cellToProbe = new sbyte[totalCells];
        Array.Fill(cellToProbe, (sbyte)-1);
        int probeCount = Math.Min(MaxProbes, occupied.Length);
        for (int i = 0; i < probeCount; i++)
        {
            int cid = occupied[(int)((long)i * occupied.Length / probeCount)];
            cellToProbe[cid] = (sbyte)i;
        }

        var allTris = new int[mesh.TriangleCount];
        var allProbes = new int[mesh.TriangleCount];
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            allTris[t] = t;
            allProbes[t] = cellToProbe[triCell[t]];
        }

        scan.GridMin = bMin;
        scan.GridCellSize = cellSize;
        scan.GridNx = nx;
        scan.GridNy = ny;
        scan.GridNz = nz;
        scan.CellAreas = cellArea;
        scan.OccupiedCells = occupied;
        scan.CellReservoirTris = resTris;
        scan.CellReservoirCounts = resCounts;
        scan.CollectedTris = allTris;
        scan.CollectedTriProbeId = allProbes;
        scan.ProbeCount = probeCount;
        scan.CollectedNormals = scan.TriNormals;
        scan.CollectedAreas = scan.TriAreas;
        scan.CollectedNeighbors = scan.TriNeighbors;
    }

    // =========================================================================
    // Primitive Fitting & Anti-Curvature / Sweep Validation Helpers
    // =========================================================================

    private static bool TryWholeMeshSphereOrTorus(MeshData mesh, double diag, double fitTol, bool isNoisyScan)
    {
        if (TryWholeMeshSphereStrided(mesh, diag, fitTol, isNoisyScan))
            return true;

        if (!isNoisyScan && mesh.TriangleCount <= 20_000)
        {
            // Fast whole-mesh torus check on clean meshes (consistent with MeshModeClassifier).
            var vNormals = ComputeVertexNormals(mesh);
            double torusTol = Math.Max(fitTol * 3.0, 0.001 * diag);
            var torus = Fitters.FitTorus(mesh.Vertices, vNormals, torusTol, diag);
            if (torus is not null && torus.FitMax <= torusTol)
                return true;
        }
        return false;
    }

    private static bool TryWholeMeshSphereStrided(MeshData mesh, double diag, double fitTol, bool isNoisyScan)
    {
        int nVerts = mesh.Vertices.Length;
        if (nVerts < 12) return false;

        int sampleN = Math.Min(nVerts, 512);
        var sample = new Vec3[sampleN];
        for (int i = 0; i < sampleN; i++)
            sample[i] = mesh.Vertices[(int)((long)i * nVerts / sampleN)];

        double genTol = isNoisyScan ? fitTol * 2.0 : fitTol;
        var sphere = Fitters.FitSphere(sample, genTol, diag);
        if (sphere is null || sphere.Radius < 0.05 * diag || sphere.Radius > 2.0 * diag)
            return false;

        int verifyN = Math.Min(nVerts, 2048);
        int inliers = 0;
        for (int i = 0; i < verifyN; i++)
        {
            var p = mesh.Vertices[(int)((long)i * nVerts / verifyN)];
            if (Math.Abs((p - sphere.Center).Length - sphere.Radius) <= fitTol)
                inliers++;
        }

        double reqShare = isNoisyScan ? 0.90 : 0.995;
        return (double)inliers / verifyN >= reqShare &&
               PrimitiveClassifier.PlausibleSphere(sample, sphere, diag);
    }

    private static bool TryWholeMeshTorusStrided(MeshData mesh, double diag, double fitTol)
    {
        int nVerts = mesh.Vertices.Length;
        int nTris = mesh.TriangleCount;
        if (nVerts < 64 || nTris < 64) return false;

        int sampleTarget = Math.Min(nTris, 384);
        var pts = new List<Vec3>(sampleTarget);
        var nrms = new List<Vec3>(sampleTarget);
        for (int i = 0; i < sampleTarget; i++)
        {
            int t = (int)((long)i * nTris / sampleTarget);
            var c = mesh.Centroid(t);
            var n = mesh.Normal(t);
            if (!c.IsFinite || !n.IsFinite || n.Length < 0.5) continue;
            pts.Add(c);
            nrms.Add(n);
        }
        if (pts.Count < 48) return false;

        double torusTol = Math.Max(fitTol * 3.0, 0.001 * diag);
        var torus = Fitters.FitTorus(pts, nrms, torusTol, diag, allowPartial: false);
        if (torus is null ||
            !double.IsFinite(torus.MajorRadius) || !double.IsFinite(torus.MinorRadius) ||
            torus.MajorRadius < 0.05 * diag || torus.MajorRadius > 2.0 * diag ||
            torus.MinorRadius < 0.005 * diag || torus.MinorRadius >= 0.88 * torus.MajorRadius)
            return false;

        int verifyN = Math.Min(nVerts, 2048);
        int vertInliers = 0;
        int vertValid = 0;
        for (int i = 0; i < verifyN; i++)
        {
            var p = mesh.Vertices[(int)((long)i * nVerts / verifyN)];
            if (!p.IsFinite) continue;
            vertValid++;
            double d = Math.Abs(torus.DistanceTo(p));
            if (double.IsFinite(d) && d <= torusTol)
                vertInliers++;
        }
        if (vertValid < 32 || (double)vertInliers / vertValid < 0.99)
            return false;

        double cosNormalTol = Math.Cos(15.0 * Math.PI / 180.0);
        int verifyTriN = Math.Min(nTris, 512);
        int normInliers = 0;
        int normValid = 0;
        for (int i = 0; i < verifyTriN; i++)
        {
            int t = (int)((long)i * nTris / verifyTriN);
            var c = mesh.Centroid(t);
            var n = mesh.Normal(t);
            if (!c.IsFinite || !n.IsFinite || n.Length < 0.5) continue;
            var sn = torus.NormalAt(c);
            if (!sn.IsFinite || sn.Length < 0.5) continue;
            normValid++;
            if (Math.Abs(Vec3.Dot(n, sn)) >= cosNormalTol)
                normInliers++;
        }
        return normValid >= 32 && (double)normInliers / normValid >= 0.95;
    }

    private static bool TryFitSingleRegionAnalytic(
        MeshData mesh,
        int[] regionTris,
        Vec3[] pts,
        Vec3[] nrms,
        double[] wts,
        double diag,
        double fitTol,
        double noiseMm,
        bool isNoisyScan)
    {
        double normalTolCos = Math.Cos((isNoisyScan ? 16.0 : 8.0) * Math.PI / 180.0);
        double minInlierRatio = isNoisyScan ? 0.82 : 0.96;

        // 1. Plane check (with anti-curvature flatness validation!)
        var plane = FitPlanePca(pts, wts);
        if (plane is not null &&
            ValidatePlaneOnSamples(plane, pts, nrms, wts, fitTol, noiseMm, normalTolCos, diag, minInlierRatio, out double planeRms))
        {
            // Verify a clean narrow fillet cylinder isn't hiding inside tolerance of a plane
            if (!isNoisyScan && planeRms > fitTol * 0.15 && pts.Length >= 8)
            {
                var altCyl = TryFitLocalCylinderModel(pts, nrms, diag, fitTol, isNoisyScan: false);
                if (altCyl is not null && ValidateCylinderOnSamples(
                        altCyl, pts, nrms, wts, fitTol, normalTolCos, diag, minInlierRatio,
                        minSweepDeg: 25.0, planeRms: planeRms))
                    return true;
            }
            return true;
        }

        double refPlaneRms = plane is not null ? ComputePlaneRms(plane, pts) : double.MaxValue;

        // 2. Cylinder check (clean Fitters fast path + noise-aware fallback)
        if (!isNoisyScan && regionTris.Length <= 4000)
        {
            var (uPts, uNrms) = PrimitiveClassifier.UniquePointsAndNormals(mesh, regionTris);
            var cleanCyl = Fitters.FitCylinder(uPts, uNrms, fitTol, diag);
            if (cleanCyl is not null && cleanCyl.Radius <= 2.0 * diag)
                return true;
            var cleanCone = Fitters.FitCone(uPts, uNrms, fitTol, diag);
            if (cleanCone is not null)
                return true;
            var cleanTorus = Fitters.FitTorus(uPts, uNrms, fitTol, diag, allowPartial: true);
            if (cleanTorus is not null)
                return true;
            var cleanSphere = Fitters.FitSphere(uPts, fitTol, diag);
            if (cleanSphere is not null && PrimitiveClassifier.PlausibleSphere(uPts, cleanSphere, diag))
                return true;
        }

        var cyl = TryFitLocalCylinderModel(pts, nrms, diag, fitTol, isNoisyScan);
        if (cyl is not null && ValidateCylinderOnSamples(
                cyl, pts, nrms, wts, fitTol, normalTolCos, diag, minInlierRatio,
                minSweepDeg: isNoisyScan ? 50.0 : 30.0, planeRms: refPlaneRms))
            return true;

        var cone = TryFitLocalConeModel(pts, nrms, diag, fitTol, isNoisyScan);
        if (cone is not null && ValidateConeOnSamples(
                cone, pts, nrms, wts, fitTol, normalTolCos, minInlierRatio,
                minSweepDeg: isNoisyScan ? 50.0 : 35.0, planeRms: refPlaneRms))
            return true;

        var sphere = TryFitLocalSphereModel(pts, nrms, diag, fitTol, isNoisyScan);
        if (sphere is not null && ValidateSphereOnSamples(
                sphere, pts, nrms, wts, fitTol, normalTolCos, diag, minInlierRatio, planeRms: refPlaneRms))
            return true;

        return false;
    }

    /// <summary>
    /// Fast localized RANSAC probe over a mixed unfitted region (e.g., planar flange + bores smoothly
    /// blended into an organic cast web with no sharp crease separating them).
    /// </summary>
    private static double ProbeMixedRegionAnalyticArea(
        MeshData mesh,
        int[] regionTris,
        Vec3[] workNormals,
        double[] triAreas,
        double totalMeshArea,
        double diag,
        double fitTol,
        double noiseMm,
        bool isNoisyScan,
        CancellationToken cancellationToken)
    {
        int sampleN = Math.Min(regionTris.Length, 1000);
        var pts = new Vec3[sampleN];
        var nrms = new Vec3[sampleN];
        var wts = new double[sampleN];
        double totalSampleW = 0.0;
        double regionArea = 0.0;
        for (int i = 0; i < regionTris.Length; i++) regionArea += triAreas[regionTris[i]];

        for (int i = 0; i < sampleN; i++)
        {
            int t = regionTris[(int)((long)i * regionTris.Length / sampleN)];
            pts[i] = mesh.Centroid(t);
            nrms[i] = workNormals[t];
            wts[i] = triAreas[t];
            totalSampleW += wts[i];
        }
        if (totalSampleW <= 1e-15) return 0.0;

        var claimed = new bool[sampleN];
        double normalDeg = isNoisyScan ? 16.0 : 8.0;
        double cosNormal = Math.Cos(normalDeg * Math.PI / 180.0);
        double minFeatureSampleW = Math.Max(0.03 * totalSampleW, (0.025 * totalMeshArea / Math.Max(1e-12, regionArea)) * totalSampleW);
        int seeds = Math.Min(32, sampleN);

        var idxBuf = new List<int>(sampleN);

        for (int s = 0; s < seeds; s++)
        {
            if ((s & 7) == 0) cancellationToken.ThrowIfCancellationRequested();
            int seedIdx = (int)((long)s * sampleN / seeds);
            if (claimed[seedIdx]) continue;
            var p0 = pts[seedIdx];
            var n0 = nrms[seedIdx];
            if (n0.Length < 0.5) continue;

            // 1. Plane hypothesis from seed (p0, n0)
            idxBuf.Clear();
            double inlierW = 0.0;
            for (int i = 0; i < sampleN; i++)
            {
                if (claimed[i]) continue;
                if (Math.Abs(Vec3.Dot(nrms[i], n0)) < cosNormal) continue;
                if (Math.Abs(Vec3.Dot(pts[i] - p0, n0)) <= fitTol * 1.25)
                {
                    idxBuf.Add(i);
                    inlierW += wts[i];
                }
            }

            if (idxBuf.Count >= 12 && inlierW >= minFeatureSampleW)
            {
                var subPts = GatherVec3(pts, idxBuf);
                var subNrms = GatherVec3(nrms, idxBuf);
                var subWts = GatherDouble(wts, idxBuf);
                var refitPlane = FitPlanePca(subPts, subWts);
                if (refitPlane is not null &&
                    ValidatePlaneOnSamples(refitPlane, subPts, subNrms, subWts, fitTol, noiseMm, cosNormal, diag, 0.85, out _))
                {
                    // Re-collect final inliers against refined plane
                    double claimedW = 0.0;
                    var finalIdx = new List<int>(idxBuf.Count);
                    for (int i = 0; i < sampleN; i++)
                    {
                        if (claimed[i]) continue;
                        if (Math.Abs(Vec3.Dot(nrms[i], refitPlane.Normal)) >= cosNormal &&
                            Math.Abs(refitPlane.DistanceTo(pts[i])) <= fitTol)
                        {
                            finalIdx.Add(i);
                            claimedW += wts[i];
                        }
                    }
                    if (finalIdx.Count >= 12 && claimedW >= minFeatureSampleW)
                    {
                        var fPts = GatherVec3(pts, finalIdx);
                        var fNrms = GatherVec3(nrms, finalIdx);
                        var fWts = GatherDouble(wts, finalIdx);
                        if (ValidatePlaneOnSamples(refitPlane, fPts, fNrms, fWts, fitTol, noiseMm, cosNormal, diag, 0.90, out _))
                        {
                            foreach (int fi in finalIdx) claimed[fi] = true;
                            continue;
                        }
                    }
                }
            }

            // 2. Cylinder hypothesis from normal-pair (seedIdx, partner) in local proximity
            CylinderPrimitive? bestCyl = null;
            List<int>? bestCylInliers = null;
            double bestCylWeight = 0.0;
            double maxPairDistSq = (0.35 * diag) * (0.35 * diag);

            for (int k = 1; k <= 8; k++)
            {
                int partner = (seedIdx + k * Math.Max(1, sampleN / 48)) % sampleN;
                if (claimed[partner]) continue;
                var dp = pts[partner] - p0;
                if (Vec3.Dot(dp, dp) > maxPairDistSq) continue;

                var axisRaw = Vec3.Cross(n0, nrms[partner]);
                double sinAng = axisRaw.Length;
                if (sinAng < 0.25) continue;
                var axis = axisRaw / sinAng;

                double sinAxisTol = Math.Sin((isNoisyScan ? 18.0 : 10.0) * Math.PI / 180.0);
                var candPts = new List<Vec3>(64);
                for (int i = 0; i < sampleN; i++)
                {
                    if (claimed[i]) continue;
                    var d = pts[i] - p0;
                    if (Vec3.Dot(d, d) > maxPairDistSq) continue;
                    if (Math.Abs(Vec3.Dot(nrms[i], axis)) <= sinAxisTol)
                        candPts.Add(pts[i]);
                }
                if (candPts.Count < 10) continue;

                var cyl = FitCylinderGivenAxis(axis, candPts, diag, fitTol);
                if (cyl is null) continue;

                // Score globally on unclaimed samples in this region with consistent radial sign
                var posIn = new List<int>(64);
                var negIn = new List<int>(64);
                double posW = 0.0, negW = 0.0;
                for (int i = 0; i < sampleN; i++)
                {
                    if (claimed[i]) continue;
                    if (Math.Abs(cyl.DistanceTo(pts[i])) > fitTol) continue;
                    double rDot = Vec3.Dot(nrms[i], cyl.NormalAt(pts[i]));
                    if (rDot >= cosNormal) { posIn.Add(i); posW += wts[i]; }
                    else if (rDot <= -cosNormal) { negIn.Add(i); negW += wts[i]; }
                }

                var winIn = posW >= negW ? posIn : negIn;
                double winW = Math.Max(posW, negW);
                if (winIn.Count < 12 || winW < minFeatureSampleW || winW <= bestCylWeight) continue;

                var cPts = GatherVec3(pts, winIn);
                var cNrms = GatherVec3(nrms, winIn);
                var cWts = GatherDouble(wts, winIn);
                double sweepDeg = ComputeAxialAngularSweepDeg(cyl.PointOnAxis, cyl.Axis, cPts);
                if (sweepDeg < 55.0) continue;

                var planeRef = FitPlanePca(cPts, cWts);
                double pRms = planeRef is not null ? ComputePlaneRms(planeRef, cPts) : double.MaxValue;
                if (ValidateCylinderOnSamples(cyl, cPts, cNrms, cWts, fitTol, cosNormal, diag, 0.85, 55.0, pRms))
                {
                    bestCyl = cyl;
                    bestCylInliers = winIn;
                    bestCylWeight = winW;
                }
            }

            if (bestCyl is not null && bestCylInliers is not null)
            {
                foreach (int ci in bestCylInliers) claimed[ci] = true;
            }
        }

        double claimedSampleW = 0.0;
        for (int i = 0; i < sampleN; i++)
            if (claimed[i]) claimedSampleW += wts[i];

        return regionArea * Math.Clamp(claimedSampleW / totalSampleW, 0.0, 1.0);
    }

    // ---- Model Proposers & Validators -----------------------------------------

    private static PlanePrimitive? FitPlanePca(IReadOnlyList<Vec3> pts, IReadOnlyList<double>? weights = null)
    {
        int n = pts.Count;
        if (n < 3) return null;

        double wSum = 0.0;
        double cx = 0.0, cy = 0.0, cz = 0.0;
        for (int i = 0; i < n; i++)
        {
            double w = weights is not null ? Math.Max(weights[i], 1e-18) : 1.0;
            wSum += w;
            cx += w * pts[i].X;
            cy += w * pts[i].Y;
            cz += w * pts[i].Z;
        }
        if (wSum <= 0.0 || !double.IsFinite(wSum)) return null;
        var centroid = new Vec3(cx / wSum, cy / wSum, cz / wSum);

        double cxx = 0, cxy = 0, cxz = 0, cyy = 0, cyz = 0, czz = 0;
        for (int i = 0; i < n; i++)
        {
            double w = weights is not null ? Math.Max(weights[i], 1e-18) : 1.0;
            var d = pts[i] - centroid;
            cxx += w * d.X * d.X; cxy += w * d.X * d.Y; cxz += w * d.X * d.Z;
            cyy += w * d.Y * d.Y; cyz += w * d.Y * d.Z; czz += w * d.Z * d.Z;
        }

        var (_, _, _, v0, _, _) = NonlinearFitters.EigenSymmetric3x3(cxx, cxy, cxz, cyy, cyz, czz);
        var normal = v0.Normalized();
        if (normal.Length < 0.5 || !normal.IsFinite) return null;

        return new PlanePrimitive { Point = centroid, Normal = normal };
    }

    private static PlanePrimitive? TryFitLocalPlaneModel(Vec3[] pts, Vec3[] nrms, double fitTol, bool isNoisyScan)
    {
        var plane = FitPlanePca(pts);
        if (plane is null) return null;
        double cosNormal = Math.Cos((isNoisyScan ? 18.0 : 8.0) * Math.PI / 180.0);
        int inliers = 0;
        for (int i = 0; i < pts.Length; i++)
        {
            if (Math.Abs(plane.DistanceTo(pts[i])) <= fitTol * 1.2 &&
                Math.Abs(Vec3.Dot(nrms[i], plane.Normal)) >= cosNormal)
                inliers++;
        }
        return inliers >= Math.Max(5, (int)(pts.Length * (isNoisyScan ? 0.70 : 0.88))) ? plane : null;
    }

    private static bool ValidatePlaneOnSamples(
        PlanePrimitive plane,
        IReadOnlyList<Vec3> pts,
        IReadOnlyList<Vec3> nrms,
        IReadOnlyList<double> wts,
        double fitTol,
        double noiseMm,
        double normalTolCos,
        double diag,
        double minInlierRatio,
        out double planeRms)
    {
        planeRms = double.MaxValue;
        int n = pts.Count;
        if (n < 3) return false;

        double totalW = 0.0, inlierW = 0.0, sumSq = 0.0, nDotSum = 0.0;
        var inlierIdx = new List<int>(n);
        for (int i = 0; i < n; i++)
        {
            double w = Math.Max(wts[i], 1e-18);
            totalW += w;
            double d = Math.Abs(plane.DistanceTo(pts[i]));
            double nd = Math.Abs(Vec3.Dot(nrms[i], plane.Normal));
            if (d <= fitTol && nd >= normalTolCos)
            {
                inlierW += w;
                sumSq += d * d;
                nDotSum += nd;
                inlierIdx.Add(i);
            }
        }
        if (inlierIdx.Count < 3 || totalW <= 0.0) return false;
        if (inlierW / totalW < minInlierRatio) return false;
        if (nDotSum / inlierIdx.Count < normalTolCos) return false;

        planeRms = Math.Sqrt(sumSq / inlierIdx.Count);

        // Anti-curvature flatness check: reject gently curved automotive bumpers / organic domes & saddles
        // that happen to have sagitta <= fitTol by testing inner vs outer AND U-wing vs V-wing signed offset.
        if (inlierIdx.Count >= 16)
        {
            var (uAxis, vAxis) = Fitters.Basis(plane.Normal);
            int m = inlierIdx.Count;
            var rSqArr = new double[m];
            var uArr = new double[m];
            var vArr = new double[m];
            var dArr = new double[m];
            double maxRSq = 0.0;

            for (int k = 0; k < m; k++)
            {
                var rel = pts[inlierIdx[k]] - plane.Point;
                double u = Vec3.Dot(rel, uAxis);
                double v = Vec3.Dot(rel, vAxis);
                double r2 = u * u + v * v;
                uArr[k] = u; vArr[k] = v; rSqArr[k] = r2;
                dArr[k] = Vec3.Dot(rel, plane.Normal);
                if (r2 > maxRSq) maxRSq = r2;
            }

            double patchRadius = Math.Sqrt(maxRSq);
            if (patchRadius < Math.Max(3.0 * fitTol, 0.005 * diag))
                return false;

            var sortedR2 = (double[])rSqArr.Clone();
            Array.Sort(sortedR2);
            double medR2 = sortedR2[m / 2];

            double inSum = 0.0, outSum = 0.0, uSum = 0.0, vSum = 0.0;
            int inCnt = 0, outCnt = 0, uCnt = 0, vCnt = 0;
            for (int k = 0; k < m; k++)
            {
                if (rSqArr[k] <= medR2) { inSum += dArr[k]; inCnt++; }
                else { outSum += dArr[k]; outCnt++; }

                if (Math.Abs(uArr[k]) >= Math.Abs(vArr[k])) { uSum += dArr[k]; uCnt++; }
                else { vSum += dArr[k]; vCnt++; }
            }

            double domeGap = (inCnt > 0 && outCnt > 0) ? Math.Abs(inSum / inCnt - outSum / outCnt) : 0.0;
            double saddleGap = (uCnt > 0 && vCnt > 0) ? Math.Abs(uSum / uCnt - vSum / vCnt) : 0.0;
            double se = noiseMm > 0.0 ? 3.5 * noiseMm / Math.Sqrt(Math.Max(1.0, m * 0.5)) : 0.0;
            double curvThresh = Math.Max(se, Math.Max(0.35 * fitTol, 1.5e-4 * diag));

            if (domeGap > curvThresh || saddleGap > curvThresh)
                return false;
        }

        return true;
    }

    private static CylinderPrimitive? TryFitLocalCylinderModel(
        Vec3[] pts, Vec3[] nrms, double diag, double fitTol, bool isNoisyScan)
    {
        if (pts.Length < 8) return null;

        // 1. Normal-covariance null eigenvector (fast & works on noisy cylinders where Fitters.FitCylinder's
        //    0.17 deg axisRms threshold rejects scanned data!)
        double nxx = 0, nxy = 0, nxz = 0, nyy = 0, nyz = 0, nzz = 0;
        for (int i = 0; i < nrms.Length; i++)
        {
            var n = nrms[i];
            nxx += n.X * n.X; nxy += n.X * n.Y; nxz += n.X * n.Z;
            nyy += n.Y * n.Y; nyz += n.Y * n.Z; nzz += n.Z * n.Z;
        }
        var (l0, l1, _, v0, _, _) = NonlinearFitters.EigenSymmetric3x3(nxx, nxy, nxz, nyy, nyz, nzz);
        var axis = v0.Normalized();
        // Normals must be perpendicular to axis (small l0) AND span a non-planar arc (non-zero l1).
        double axisRms = Math.Sqrt(Math.Max(0.0, l0) / nrms.Length);
        double maxAxisRms = isNoisyScan ? 0.24 : 0.08;
        if (axis.Length > 0.5 && axisRms <= maxAxisRms && l1 > 0.008 * nrms.Length)
        {
            var cyl = FitCylinderGivenAxis(axis, pts, diag, fitTol);
            if (cyl is not null) return cyl;
        }

        // 2. Fallback: pick the most orthogonal normal pair in the patch (handles narrow noisy bore arcs).
        int step = Math.Max(1, pts.Length / 16);
        double bestSin = 0.15;
        Vec3 bestAxis = Vec3.Zero;
        for (int i = 0; i < pts.Length; i += step)
        {
            for (int j = i + step; j < pts.Length; j += step)
            {
                var cr = Vec3.Cross(nrms[i], nrms[j]);
                double sinA = cr.Length;
                if (sinA > bestSin)
                {
                    bestSin = sinA;
                    bestAxis = cr / sinA;
                }
            }
        }
        if (bestAxis.Length > 0.5)
        {
            var cyl = FitCylinderGivenAxis(bestAxis, pts, diag, fitTol);
            if (cyl is not null) return cyl;
        }

        return null;
    }

    private static CylinderPrimitive? FitCylinderGivenAxis(
        Vec3 axis, IReadOnlyList<Vec3> pts, double diag, double fitTol)
    {
        if (pts.Count < 6) return null;
        var (e1, e2) = Fitters.Basis(axis);
        var q = new (double X, double Y)[pts.Count];
        for (int i = 0; i < pts.Count; i++)
            q[i] = (Vec3.Dot(pts[i], e1), Vec3.Dot(pts[i], e2));

        if (!Fitters.TryCircle(q, out double cx, out double cy, out double radius))
            return null;
        if (!double.IsFinite(radius) || radius < Math.Max(2.0 * fitTol, 1e-4 * diag) || radius > 1.2 * diag)
            return null;

        var centre = e1 * cx + e2 * cy;
        if (!centre.IsFinite) return null;

        return new CylinderPrimitive
        {
            PointOnAxis = centre,
            Axis = axis,
            Radius = radius
        };
    }

    private static bool ValidateCylinderOnSamples(
        CylinderPrimitive cyl,
        IReadOnlyList<Vec3> pts,
        IReadOnlyList<Vec3> nrms,
        IReadOnlyList<double> wts,
        double fitTol,
        double normalTolCos,
        double diag,
        double minInlierRatio,
        double minSweepDeg,
        double planeRms)
    {
        if (cyl.Radius < Math.Max(2.0 * fitTol, 1e-4 * diag) || cyl.Radius > 1.2 * diag)
            return false;

        double totalW = 0.0, posW = 0.0, negW = 0.0;
        double posSumSq = 0.0, negSumSq = 0.0;
        var posPts = new List<Vec3>(pts.Count);
        var negPts = new List<Vec3>(pts.Count);

        for (int i = 0; i < pts.Count; i++)
        {
            double w = Math.Max(wts[i], 1e-18);
            totalW += w;
            double d = Math.Abs(cyl.DistanceTo(pts[i]));
            if (d > fitTol) continue;
            double rDot = Vec3.Dot(nrms[i], cyl.NormalAt(pts[i]));
            if (rDot >= normalTolCos) { posW += w; posSumSq += d * d; posPts.Add(pts[i]); }
            else if (rDot <= -normalTolCos) { negW += w; negSumSq += d * d; negPts.Add(pts[i]); }
        }

        var winPts = posW >= negW ? posPts : negPts;
        double winW = Math.Max(posW, negW);
        double winSumSq = posW >= negW ? posSumSq : negSumSq;
        if (winPts.Count < 6 || totalW <= 0.0 || winW / totalW < minInlierRatio)
            return false;

        double cylRms = Math.Sqrt(winSumSq / winPts.Count);
        if (planeRms < double.MaxValue && cylRms >= 0.45 * planeRms && planeRms <= 2.0 * fitTol)
            return false;

        double sweepDeg = ComputeAxialAngularSweepDeg(cyl.PointOnAxis, cyl.Axis, winPts);
        return sweepDeg >= minSweepDeg;
    }

    private static ConePrimitive? TryFitLocalConeModel(
        Vec3[] pts, Vec3[] nrms, double diag, double fitTol, bool isNoisyScan)
    {
        if (pts.Length < 10) return null;
        if (!Fitters.TryOffsetDirection(nrms, out var axis, out double c, out double rms))
            return null;
        if (rms > (isNoisyScan ? 0.09 : 0.015)) return null;

        double sinPhi = Math.Abs(c);
        if (sinPhi < 0.06 || sinPhi > 0.94) return null;
        double halfAngle = Math.Asin(sinPhi);

        double a11 = 0, a12 = 0, a13 = 0, a22 = 0, a23 = 0, a33 = 0;
        double b1 = 0, b2 = 0, b3 = 0;
        for (int i = 0; i < pts.Length; i++)
        {
            var p = pts[i]; var n = nrms[i];
            a11 += n.X * n.X; a12 += n.X * n.Y; a13 += n.X * n.Z;
            a22 += n.Y * n.Y; a23 += n.Y * n.Z; a33 += n.Z * n.Z;
            double np = Vec3.Dot(n, p);
            b1 += n.X * np; b2 += n.Y * np; b3 += n.Z * np;
        }
        double[,] m = { { a11, a12, a13 }, { a12, a22, a23 }, { a13, a23, a33 } };
        if (!Fitters.Solve(m, new[] { b1, b2, b3 }, out var x)) return null;
        var apex = new Vec3(x[0], x[1], x[2]);
        if (!apex.IsFinite) return null;

        var meanPt = Vec3.Mean(pts);
        if ((apex - meanPt).Length > 4.0 * diag) return null;
        if (Vec3.Dot(meanPt - apex, axis) < 0) axis = -axis;

        return new ConePrimitive { Apex = apex, Axis = axis, HalfAngle = halfAngle };
    }

    private static bool ValidateConeOnSamples(
        ConePrimitive cone,
        IReadOnlyList<Vec3> pts,
        IReadOnlyList<Vec3> nrms,
        IReadOnlyList<double> wts,
        double fitTol,
        double normalTolCos,
        double minInlierRatio,
        double minSweepDeg,
        double planeRms)
    {
        double cosPhi = Math.Cos(cone.HalfAngle);
        double sinPhi = Math.Sin(cone.HalfAngle);
        double totalW = 0.0, posW = 0.0, negW = 0.0;
        double posSumSq = 0.0, negSumSq = 0.0;
        var posPts = new List<Vec3>(pts.Count);
        var negPts = new List<Vec3>(pts.Count);

        for (int i = 0; i < pts.Count; i++)
        {
            double w = Math.Max(wts[i], 1e-18);
            totalW += w;
            var rel = pts[i] - cone.Apex;
            double z = Vec3.Dot(rel, cone.Axis);
            if (z <= 0) continue;
            double rho = (rel - cone.Axis * z).Length;
            double orthDist = Math.Abs(rho * cosPhi - z * sinPhi);
            if (orthDist > fitTol) continue;

            double nDot = Vec3.Dot(nrms[i], cone.NormalAt(pts[i]));
            if (nDot >= normalTolCos) { posW += w; posSumSq += orthDist * orthDist; posPts.Add(pts[i]); }
            else if (nDot <= -normalTolCos) { negW += w; negSumSq += orthDist * orthDist; negPts.Add(pts[i]); }
        }

        var winPts = posW >= negW ? posPts : negPts;
        double winW = Math.Max(posW, negW);
        double winSumSq = posW >= negW ? posSumSq : negSumSq;
        if (winPts.Count < 8 || totalW <= 0.0 || winW / totalW < minInlierRatio)
            return false;

        double coneRms = Math.Sqrt(winSumSq / winPts.Count);
        if (planeRms < double.MaxValue && coneRms >= 0.45 * planeRms && planeRms <= 2.0 * fitTol)
            return false;

        double sweepDeg = ComputeAxialAngularSweepDeg(cone.Apex, cone.Axis, winPts);
        return sweepDeg >= minSweepDeg;
    }

    private static SpherePrimitive? TryFitLocalSphereModel(
        Vec3[] pts, Vec3[] nrms, double diag, double fitTol, bool isNoisyScan)
    {
        if (pts.Length < 12) return null;
        double genTol = isNoisyScan ? fitTol * 2.0 : fitTol * 1.25;
        var sphere = Fitters.FitSphere(pts, genTol, diag);
        if (sphere is null) return null;
        if (sphere.Radius < Math.Max(3.0 * fitTol, 0.02 * diag) || sphere.Radius > 1.0 * diag)
            return null;
        return sphere;
    }

    private static bool ValidateSphereOnSamples(
        SpherePrimitive sphere,
        IReadOnlyList<Vec3> pts,
        IReadOnlyList<Vec3> nrms,
        IReadOnlyList<double> wts,
        double fitTol,
        double normalTolCos,
        double diag,
        double minInlierRatio,
        double planeRms)
    {
        if (sphere.Radius < Math.Max(3.0 * fitTol, 0.02 * diag) || sphere.Radius > 1.0 * diag)
            return false;

        double totalW = 0.0, posW = 0.0, negW = 0.0;
        double posSumSq = 0.0, negSumSq = 0.0;
        var posPts = new List<Vec3>(pts.Count);
        var negPts = new List<Vec3>(pts.Count);

        for (int i = 0; i < pts.Count; i++)
        {
            double w = Math.Max(wts[i], 1e-18);
            totalW += w;
            double d = Math.Abs(sphere.DistanceTo(pts[i]));
            if (d > fitTol) continue;
            double nDot = Vec3.Dot(nrms[i], sphere.NormalAt(pts[i]));
            if (nDot >= normalTolCos) { posW += w; posSumSq += d * d; posPts.Add(pts[i]); }
            else if (nDot <= -normalTolCos) { negW += w; negSumSq += d * d; negPts.Add(pts[i]); }
        }

        var winPts = posW >= negW ? posPts : negPts;
        double winW = Math.Max(posW, negW);
        double winSumSq = posW >= negW ? posSumSq : negSumSq;
        if (winPts.Count < 12 || totalW <= 0.0 || winW / totalW < minInlierRatio)
            return false;

        double sphereRms = Math.Sqrt(winSumSq / winPts.Count);
        if (planeRms < double.MaxValue && sphereRms >= 0.45 * planeRms && planeRms <= 2.0 * fitTol)
            return false;

        return PrimitiveClassifier.PlausibleSphere(winPts, sphere, diag) &&
               HasSolidSphericalSweep(sphere.Center, winPts, minSpreadDeg: 40.0);
    }

    // ---- Global Scoring Helpers (Stratified Large-Mesh Mode) ------------------

    private static void ScoreAndClaimGlobalPlane(
        PlanePrimitive plane,
        List<Vec3> poolPos, List<Vec3> poolNrm, List<double> poolW, bool[] claimed,
        double fitTol, double noiseMm, double cosNormal, double diag, double minFeatureArea)
    {
        var hitIdx = new List<int>(64);
        double hitW = 0.0;
        for (int i = 0; i < poolPos.Count; i++)
        {
            if (claimed[i]) continue;
            if (Math.Abs(plane.DistanceTo(poolPos[i])) <= fitTol &&
                Math.Abs(Vec3.Dot(poolNrm[i], plane.Normal)) >= cosNormal)
            {
                hitIdx.Add(i);
                hitW += poolW[i];
            }
        }
        if (hitIdx.Count < 8 || hitW < minFeatureArea) return;

        var subPts = GatherVec3(poolPos, hitIdx);
        var subNrms = GatherVec3(poolNrm, hitIdx);
        var subWts = GatherDouble(poolW, hitIdx);
        var refit = FitPlanePca(subPts, subWts) ?? plane;

        if (!ValidatePlaneOnSamples(refit, subPts, subNrms, subWts, fitTol, noiseMm, cosNormal, diag, 0.85, out _))
            return;

        foreach (int i in hitIdx) claimed[i] = true;
    }

    private static void ScoreAndClaimGlobalCylinder(
        CylinderPrimitive cyl,
        List<Vec3> poolPos, List<Vec3> poolNrm, List<double> poolW, bool[] claimed,
        double fitTol, double cosNormal, double diag, double minFeatureArea, bool isNoisyScan)
    {
        // Stage 1: gather rough global neighborhood around the initial narrow-arc hypothesis and refit
        // circle center & radius across the full 360° ring before strict 1x fitTol validation.
        double roughTol = Math.Min(Math.Max(3.0 * fitTol, 0.15 * cyl.Radius), 0.04 * diag);
        var roughPos = new List<Vec3>(64);
        var roughNeg = new List<Vec3>(64);
        for (int i = 0; i < poolPos.Count; i++)
        {
            if (claimed[i]) continue;
            if (Math.Abs(cyl.DistanceTo(poolPos[i])) > roughTol) continue;
            double rDot = Vec3.Dot(poolNrm[i], cyl.NormalAt(poolPos[i]));
            if (rDot >= cosNormal) roughPos.Add(poolPos[i]);
            else if (rDot <= -cosNormal) roughNeg.Add(poolPos[i]);
        }
        var roughWin = roughPos.Count >= roughNeg.Count ? roughPos : roughNeg;
        if (roughWin.Count >= 10)
        {
            var refined = FitCylinderGivenAxis(cyl.Axis, roughWin, diag, fitTol);
            if (refined is not null) cyl = refined;
        }

        var posIdx = new List<int>(64);
        var negIdx = new List<int>(64);
        double posW = 0.0, negW = 0.0;

        for (int i = 0; i < poolPos.Count; i++)
        {
            if (claimed[i]) continue;
            if (Math.Abs(cyl.DistanceTo(poolPos[i])) > fitTol) continue;
            double rDot = Vec3.Dot(poolNrm[i], cyl.NormalAt(poolPos[i]));
            if (rDot >= cosNormal) { posIdx.Add(i); posW += poolW[i]; }
            else if (rDot <= -cosNormal) { negIdx.Add(i); negW += poolW[i]; }
        }

        var winIdx = posW >= negW ? posIdx : negIdx;
        double winW = Math.Max(posW, negW);
        if (winIdx.Count < 10 || winW < minFeatureArea) return;

        var subPts = GatherVec3(poolPos, winIdx);
        var subNrms = GatherVec3(poolNrm, winIdx);
        var subWts = GatherDouble(poolW, winIdx);
        var pRef = FitPlanePca(subPts, subWts);
        double pRms = pRef is not null ? ComputePlaneRms(pRef, subPts) : double.MaxValue;

        if (!ValidateCylinderOnSamples(cyl, subPts, subNrms, subWts, fitTol, cosNormal, diag,
                minInlierRatio: 0.85, minSweepDeg: isNoisyScan ? 55.0 : 45.0, planeRms: pRms))
            return;

        foreach (int i in winIdx) claimed[i] = true;
    }

    private static void ScoreAndClaimGlobalCone(
        ConePrimitive cone,
        List<Vec3> poolPos, List<Vec3> poolNrm, List<double> poolW, bool[] claimed,
        double fitTol, double cosNormal, double minFeatureArea)
    {
        double cosPhi = Math.Cos(cone.HalfAngle);
        double sinPhi = Math.Sin(cone.HalfAngle);
        var posIdx = new List<int>(64);
        var negIdx = new List<int>(64);
        double posW = 0.0, negW = 0.0;

        for (int i = 0; i < poolPos.Count; i++)
        {
            if (claimed[i]) continue;
            var rel = poolPos[i] - cone.Apex;
            double z = Vec3.Dot(rel, cone.Axis);
            if (z <= 0) continue;
            double rho = (rel - cone.Axis * z).Length;
            if (Math.Abs(rho * cosPhi - z * sinPhi) > fitTol) continue;
            double nDot = Vec3.Dot(poolNrm[i], cone.NormalAt(poolPos[i]));
            if (nDot >= cosNormal) { posIdx.Add(i); posW += poolW[i]; }
            else if (nDot <= -cosNormal) { negIdx.Add(i); negW += poolW[i]; }
        }

        var winIdx = posW >= negW ? posIdx : negIdx;
        double winW = Math.Max(posW, negW);
        if (winIdx.Count < 10 || winW < minFeatureArea) return;

        var subPts = GatherVec3(poolPos, winIdx);
        var subNrms = GatherVec3(poolNrm, winIdx);
        var subWts = GatherDouble(poolW, winIdx);
        var pRef = FitPlanePca(subPts, subWts);
        double pRms = pRef is not null ? ComputePlaneRms(pRef, subPts) : double.MaxValue;

        if (!ValidateConeOnSamples(cone, subPts, subNrms, subWts, fitTol, cosNormal,
                minInlierRatio: 0.85, minSweepDeg: 55.0, planeRms: pRms))
            return;

        foreach (int i in winIdx) claimed[i] = true;
    }

    private static void ScoreAndClaimGlobalSphere(
        SpherePrimitive sphere,
        List<Vec3> poolPos, List<Vec3> poolNrm, List<double> poolW, bool[] claimed,
        double fitTol, double cosNormal, double diag, double minFeatureArea)
    {
        var posIdx = new List<int>(64);
        var negIdx = new List<int>(64);
        double posW = 0.0, negW = 0.0;

        for (int i = 0; i < poolPos.Count; i++)
        {
            if (claimed[i]) continue;
            if (Math.Abs(sphere.DistanceTo(poolPos[i])) > fitTol) continue;
            double nDot = Vec3.Dot(poolNrm[i], sphere.NormalAt(poolPos[i]));
            if (nDot >= cosNormal) { posIdx.Add(i); posW += poolW[i]; }
            else if (nDot <= -cosNormal) { negIdx.Add(i); negW += poolW[i]; }
        }

        var winIdx = posW >= negW ? posIdx : negIdx;
        double winW = Math.Max(posW, negW);
        if (winIdx.Count < 12 || winW < minFeatureArea) return;

        var subPts = GatherVec3(poolPos, winIdx);
        var subNrms = GatherVec3(poolNrm, winIdx);
        var subWts = GatherDouble(poolW, winIdx);
        var pRef = FitPlanePca(subPts, subWts);
        double pRms = pRef is not null ? ComputePlaneRms(pRef, subPts) : double.MaxValue;

        if (!ValidateSphereOnSamples(sphere, subPts, subNrms, subWts, fitTol, cosNormal, diag,
                minInlierRatio: 0.85, planeRms: pRms))
            return;

        foreach (int i in winIdx) claimed[i] = true;
    }

    // =========================================================================
    // Fast Thin-Wall Shell Candidate Heuristic
    // =========================================================================

    private static bool DetectThinWallCandidate(
        MeshData mesh,
        GeometryScanResult scan,
        double diag,
        double estimatedAnalyticShare,
        CancellationToken cancellationToken)
    {
        // High-analytic or clean CAD-tessellated parts (e.g. sheet-metal plates, washers, pipes)
        // are Prismatic CAD parts, NOT Freeform automotive thin-wall shells.
        if (scan.LooksCadTessellated || estimatedAnalyticShare >= 0.35)
            return false;

        // Case B: Open curved single-skin or open-backed organic/automotive scan sheet (e.g. MR2 bumper).
        if (scan.OpenEdgeRatio >= 0.003 &&
            scan.DoublyCurvedSmoothShare >= 0.10 &&
            scan.FlatEdgeShare < 0.45 &&
            estimatedAnalyticShare < 0.35)
        {
            return true;
        }

        // Case A: Closed thin-walled curved shell with opposing back-to-back skins (e.g. S13 bumper).
        if (scan.OpenEdgeRatio > 0.02 || scan.TotalArea <= 1e-12 || scan.DoublyCurvedSmoothShare < 0.08)
            return false;

        double absVol = Math.Abs(scan.SignedVolume);
        double effThick = 2.0 * absVol / scan.TotalArea;
        if (effThick <= 0.0 || !double.IsFinite(effThick) || effThick / diag > 0.030)
            return false;

        // Fast bounded opposing-normal spatial lookup (~0.2–2 ms even on 1M+ tris!)
        double maxSearchDist = Math.Max(4.0 * effThick, 0.005 * diag);
        double minSearchDist = 0.05 * effThick;
        double maxSearchDistSq = maxSearchDist * maxSearchDist;
        double minSearchDistSq = minSearchDist * minSearchDist;

        // Build or reuse a compact spatial lookup over <= 12,000 representative triangles
        int[] lookupTris;
        Vec3 gridMin;
        double cellSize;
        int nx, ny, nz;
        int[]? cellStart = null;
        int[]? cellData = null;

        if (scan.CellReservoirTris is not null && scan.CellReservoirCounts is not null && scan.OccupiedCells is not null)
        {
            // Reuse Pass 1 reservoir grid directly (zero extra mesh scan!).
            // Because a coarse 32^3 cell can span ~50 mm laterally while wall thickness is ~3-5 mm,
            // check normal-projected back-to-back thickness (along -n and -on) within a local lateral band.
            int sampleTarget = Math.Min(256, scan.OccupiedCells.Length);
            int hits = 0, tested = 0;
            int totalCells = scan.GridNx * scan.GridNy * scan.GridNz;
            int ringSpan = 1;
            double maxLateral = Math.Max(0.85 * scan.GridCellSize, 6.0 * effThick);
            double maxLateralSq = maxLateral * maxLateral;
            double minWall = 0.05 * effThick;
            double maxWall = Math.Max(4.5 * effThick, 0.008 * diag);

            for (int s = 0; s < sampleTarget; s++)
            {
                if ((s & 63) == 0) cancellationToken.ThrowIfCancellationRequested();
                int cid = scan.OccupiedCells[(int)((long)s * scan.OccupiedCells.Length / sampleTarget)];
                int rc = scan.CellReservoirCounts[cid];
                if (rc == 0) continue;

                int gt = scan.CellReservoirTris[cid * ReservoirPerCell];
                var p = mesh.Centroid(gt);
                var n = mesh.Normal(gt);
                if (!p.IsFinite || n.Length < 0.5) continue;
                tested++;

                int cx = cid % scan.GridNx;
                int cy = (cid / scan.GridNx) % scan.GridNy;
                int cz = cid / (scan.GridNx * scan.GridNy);

                bool foundOpposing = false;
                for (int gz = Math.Max(0, cz - ringSpan); gz <= Math.Min(scan.GridNz - 1, cz + ringSpan) && !foundOpposing; gz++)
                for (int gy = Math.Max(0, cy - ringSpan); gy <= Math.Min(scan.GridNy - 1, cy + ringSpan) && !foundOpposing; gy++)
                for (int gx = Math.Max(0, cx - ringSpan); gx <= Math.Min(scan.GridNx - 1, cx + ringSpan) && !foundOpposing; gx++)
                {
                    int ncid = (gz * scan.GridNy + gy) * scan.GridNx + gx;
                    if ((uint)ncid >= (uint)totalCells) continue;
                    int nrc = scan.CellReservoirCounts[ncid];
                    int off = ncid * ReservoirPerCell;
                    for (int k = 0; k < nrc; k++)
                    {
                        int ot = scan.CellReservoirTris[off + k];
                        if (ot == gt) continue;
                        var on = mesh.Normal(ot);
                        if (Vec3.Dot(n, on) > -0.50) continue;
                        var d = mesh.Centroid(ot) - p;
                        double d2 = Vec3.Dot(d, d);
                        double alongN = -Vec3.Dot(d, n);
                        double alongOn = Vec3.Dot(d, on);
                        double perpSq = d2 - alongN * alongN;
                        if (perpSq <= maxLateralSq &&
                            alongN >= minWall && alongN <= maxWall &&
                            alongOn >= minWall && alongOn <= maxWall)
                        {
                            foundOpposing = true;
                            break;
                        }
                    }
                }
                if (foundOpposing) hits++;
            }

            return tested >= 16 && (double)hits / tested >= 0.40;
        }
        else
        {
            // Exact path (<= 32k tris): lightweight 32^3 grid over strided <= 8,000 triangles
            var (bMin, bMax) = mesh.Bounds();
            gridMin = bMin;
            var size = bMax - bMin;
            double maxDim = Math.Max(size.X, Math.Max(size.Y, size.Z));
            cellSize = Math.Max(maxDim / GridDim, 1e-9);
            nx = Math.Clamp((int)Math.Ceiling(size.X / cellSize), 1, GridDim);
            ny = Math.Clamp((int)Math.Ceiling(size.Y / cellSize), 1, GridDim);
            nz = Math.Clamp((int)Math.Ceiling(size.Z / cellSize), 1, GridDim);
            int totalCells = nx * ny * nz;
            double invCell = 1.0 / cellSize;

            int cap = Math.Min(mesh.TriangleCount, 8000);
            lookupTris = new int[cap];
            var triPos = new Vec3[cap];
            var triNrm = new Vec3[cap];
            var counts = new int[totalCells];
            var cids = new int[cap];

            for (int i = 0; i < cap; i++)
            {
                int t = (int)((long)i * mesh.TriangleCount / cap);
                lookupTris[i] = t;
                var p = mesh.Centroid(t);
                triPos[i] = p;
                triNrm[i] = scan.TriNormals![t];
                int gx = Math.Clamp((int)((p.X - gridMin.X) * invCell), 0, nx - 1);
                int gy = Math.Clamp((int)((p.Y - gridMin.Y) * invCell), 0, ny - 1);
                int gz = Math.Clamp((int)((p.Z - gridMin.Z) * invCell), 0, nz - 1);
                int cid = (gz * ny + gy) * nx + gx;
                cids[i] = cid;
                counts[cid]++;
            }

            cellStart = new int[totalCells + 1];
            for (int c = 0; c < totalCells; c++) cellStart[c + 1] = cellStart[c] + counts[c];
            cellData = new int[cap];
            var write = (int[])cellStart.Clone();
            for (int i = 0; i < cap; i++) cellData[write[cids[i]]++] = i;

            int ringSpan = Math.Clamp((int)Math.Ceiling(maxSearchDist / cellSize), 1, 2);
            int sampleTarget = Math.Min(256, cap);
            int hits = 0, tested = 0;

            for (int s = 0; s < sampleTarget; s++)
            {
                int idxS = (int)((long)s * cap / sampleTarget);
                var p = triPos[idxS];
                var n = triNrm[idxS];
                if (!p.IsFinite || n.Length < 0.5) continue;
                tested++;

                int cid = cids[idxS];
                int cx = cid % nx;
                int cy = (cid / nx) % ny;
                int cz = cid / (nx * ny);

                bool foundOpposing = false;
                for (int gz = Math.Max(0, cz - ringSpan); gz <= Math.Min(nz - 1, cz + ringSpan) && !foundOpposing; gz++)
                for (int gy = Math.Max(0, cy - ringSpan); gy <= Math.Min(ny - 1, cy + ringSpan) && !foundOpposing; gy++)
                for (int gx = Math.Max(0, cx - ringSpan); gx <= Math.Min(nx - 1, cx + ringSpan) && !foundOpposing; gx++)
                {
                    int ncid = (gz * ny + gy) * nx + gx;
                    int st = cellStart[ncid], en = cellStart[ncid + 1];
                    for (int k = st; k < en; k++)
                    {
                        int j = cellData[k];
                        if (j == idxS) continue;
                        var d = triPos[j] - p;
                        double d2 = Vec3.Dot(d, d);
                        if (d2 < minSearchDistSq || d2 > maxSearchDistSq) continue;
                        if (Vec3.Dot(n, triNrm[j]) <= -0.45 && Vec3.Dot(d, n) < 0.0)
                        {
                            foundOpposing = true;
                            break;
                        }
                    }
                }
                if (foundOpposing) hits++;
            }

            return tested >= 16 && (double)hits / tested >= 0.40;
        }
    }

    // =========================================================================
    // Topology Classification & Math Utilities
    // =========================================================================

    private static MeshTopologyClass ClassifyTopology(
        int triCount,
        int vertCount,
        bool isNoisyScan,
        double estimatedAnalyticShare,
        double doublyCurvedSmoothShare,
        bool isThinWallCandidate,
        double openEdgeRatio,
        double flatEdgeShare,
        bool looksCadTessellated)
    {
        if (triCount < 200 || vertCount < 100)
            return MeshTopologyClass.LowPolyCad;

        if (isThinWallCandidate)
            return MeshTopologyClass.ThinWallShell;

        bool highAnalytic = estimatedAnalyticShare >= 0.78;
        bool cleanCadPrismatic = looksCadTessellated && estimatedAnalyticShare >= 0.55 && doublyCurvedSmoothShare < 0.35;
        bool developablePrismatic = !isNoisyScan && openEdgeRatio < 0.005 &&
                                    (estimatedAnalyticShare >= 0.50 || looksCadTessellated) &&
                                    ((flatEdgeShare >= 0.48 && doublyCurvedSmoothShare < 0.15) ||
                                     doublyCurvedSmoothShare < 0.10);

        if (highAnalytic || cleanCadPrismatic || developablePrismatic)
            return isNoisyScan ? MeshTopologyClass.NoisyMechanicalScan : MeshTopologyClass.CleanCadPrismatic;

        if (estimatedAnalyticShare >= 0.18 && estimatedAnalyticShare < 0.78 &&
            (doublyCurvedSmoothShare >= 0.10 || (1.0 - estimatedAnalyticShare) >= 0.22))
        {
            return MeshTopologyClass.MixedHybridPart;
        }

        return MeshTopologyClass.OrganicFreeform;
    }

    private static Vec3[] SmoothTriangleNormalsBilateral(
        Vec3[] rawNormals,
        int[] neighbors,
        int passes,
        double creaseDeg,
        CancellationToken cancellationToken)
    {
        int n = rawNormals.Length;
        double cosCrease = Math.Cos(creaseDeg * Math.PI / 180.0);
        double sigmaRad = 18.0 * Math.PI / 180.0;
        double invTwoSigma2 = 1.0 / (2.0 * sigmaRad * sigmaRad);

        var cur = (Vec3[])rawNormals.Clone();
        var next = new Vec3[n];

        for (int pass = 0; pass < passes; pass++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (int t = 0; t < n; t++)
            {
                var nt = cur[t];
                if (nt.Length < 0.5) { next[t] = nt; continue; }

                var sum = nt;
                for (int e = 0; e < 3; e++)
                {
                    int nb = neighbors[t * 3 + e];
                    if (nb < 0) continue;
                    var nnb = cur[nb];
                    if (nnb.Length < 0.5) continue;
                    double dot = Math.Clamp(Vec3.Dot(nt, nnb), -1.0, 1.0);
                    if (dot < cosCrease) continue;
                    double ang = Math.Acos(dot);
                    double w = Math.Exp(-ang * ang * invTwoSigma2);
                    sum += nnb * w;
                }
                next[t] = sum.Normalized();
            }
            (cur, next) = (next, cur);
        }

        return cur;
    }

    private static (Vec3[] Pts, Vec3[] Nrms, double[] Wts) SampleRegionCentroids(
        MeshData mesh, int[] tris, Vec3[] normals, double[] areas, int maxSamples)
    {
        int n = Math.Min(tris.Length, maxSamples);
        var pts = new Vec3[n];
        var nrms = new Vec3[n];
        var wts = new double[n];
        for (int i = 0; i < n; i++)
        {
            int t = tris[(int)((long)i * tris.Length / n)];
            pts[i] = mesh.Centroid(t);
            nrms[i] = normals[t];
            wts[i] = areas[t];
        }
        return (pts, nrms, wts);
    }

    private static double ComputePlaneRms(PlanePrimitive plane, IReadOnlyList<Vec3> pts)
    {
        if (pts.Count == 0) return 0.0;
        double sumSq = 0.0;
        for (int i = 0; i < pts.Count; i++)
        {
            double d = plane.DistanceTo(pts[i]);
            sumSq += d * d;
        }
        return Math.Sqrt(sumSq / pts.Count);
    }

    private static double ComputeAxialAngularSweepDeg(Vec3 origin, Vec3 axis, IReadOnlyList<Vec3> pts)
    {
        if (pts.Count < 3) return 0.0;
        var (e1, e2) = Fitters.Basis(axis);
        var angles = new double[pts.Count];
        for (int i = 0; i < pts.Count; i++)
        {
            var rel = pts[i] - origin;
            angles[i] = Math.Atan2(Vec3.Dot(rel, e2), Vec3.Dot(rel, e1));
        }
        Array.Sort(angles);
        double maxGap = 2.0 * Math.PI - (angles[^1] - angles[0]);
        for (int i = 1; i < angles.Length; i++)
        {
            double g = angles[i] - angles[i - 1];
            if (g > maxGap) maxGap = g;
        }
        double sweep = Math.Max(0.0, 2.0 * Math.PI - maxGap);
        return sweep * (180.0 / Math.PI);
    }

    private static bool HasSolidSphericalSweep(Vec3 center, IReadOnlyList<Vec3> pts, double minSpreadDeg)
    {
        if (pts.Count < 8) return false;
        var dirs = new Vec3[pts.Count];
        var meanDir = Vec3.Zero;
        for (int i = 0; i < pts.Count; i++)
        {
            dirs[i] = (pts[i] - center).Normalized();
            meanDir += dirs[i];
        }
        meanDir /= pts.Count;
        double cxx = 0, cxy = 0, cxz = 0, cyy = 0, cyz = 0, czz = 0;
        for (int i = 0; i < dirs.Length; i++)
        {
            var d = dirs[i] - meanDir;
            cxx += d.X * d.X; cxy += d.X * d.Y; cxz += d.X * d.Z;
            cyy += d.Y * d.Y; cyz += d.Y * d.Z; czz += d.Z * d.Z;
        }
        var (_, l1, l2, _, v1, v2) = NonlinearFitters.EigenSymmetric3x3(cxx, cxy, cxz, cyy, cyz, czz);
        if (l1 <= 1e-6 || l2 <= 1e-6) return false;

        // Project onto top two principal tangent axes; both must span at least minSpreadDeg.
        double minSin = Math.Sin(0.5 * minSpreadDeg * Math.PI / 180.0);
        double min1 = double.MaxValue, max1 = double.MinValue;
        double min2 = double.MaxValue, max2 = double.MinValue;
        for (int i = 0; i < dirs.Length; i++)
        {
            double p1 = Vec3.Dot(dirs[i], v1);
            double p2 = Vec3.Dot(dirs[i], v2);
            if (p1 < min1) min1 = p1; if (p1 > max1) max1 = p1;
            if (p2 < min2) min2 = p2; if (p2 > max2) max2 = p2;
        }
        return (max1 - min1) >= 2.0 * minSin && (max2 - min2) >= 2.0 * minSin;
    }

    private static Vec3[] ComputeVertexNormals(MeshData mesh)
    {
        var normals = new Vec3[mesh.Vertices.Length];
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            int ia = mesh.Indices[t * 3];
            int ib = mesh.Indices[t * 3 + 1];
            int ic = mesh.Indices[t * 3 + 2];
            var cross = Vec3.Cross(mesh.Vertices[ib] - mesh.Vertices[ia], mesh.Vertices[ic] - mesh.Vertices[ia]);
            normals[ia] += cross;
            normals[ib] += cross;
            normals[ic] += cross;
        }
        for (int i = 0; i < normals.Length; i++)
        {
            double len = normals[i].Length;
            normals[i] = len > 1e-12 ? normals[i] / len : new Vec3(0, 0, 1);
        }
        return normals;
    }

    private static Vec3[] GatherVec3(IReadOnlyList<Vec3> src, List<int> indices)
    {
        var arr = new Vec3[indices.Count];
        for (int i = 0; i < indices.Count; i++) arr[i] = src[indices[i]];
        return arr;
    }

    private static double[] GatherDouble(IReadOnlyList<double> src, List<int> indices)
    {
        var arr = new double[indices.Count];
        for (int i = 0; i < indices.Count; i++) arr[i] = src[indices[i]];
        return arr;
    }

    private static double Median(List<double> values)
    {
        if (values.Count == 0) return 0.0;
        values.Sort();
        int mid = values.Count / 2;
        return (values.Count & 1) == 1 ? values[mid] : 0.5 * (values[mid - 1] + values[mid]);
    }

    private static double CornerAngle(Vec3 e1, Vec3 e2)
    {
        double l1 = e1.Length, l2 = e2.Length;
        if (l1 < 1e-15 || l2 < 1e-15) return 0.0;
        double cos = Math.Clamp(Vec3.Dot(e1, e2) / (l1 * l2), -1.0, 1.0);
        return Math.Acos(cos);
    }
}
