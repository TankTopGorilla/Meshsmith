using Meshsmith.Core.Geometry;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Sparse symmetric banded normal-equation operator over a 2D grid of interior B-spline control
/// poles (<c>Rows x Cols</c>). Because cubic B-spline basis functions and 3rd-order divided-difference
/// fairing stencils interact only within a <c>[-3, +3] x [-3, +3]</c> index neighborhood, every row
/// stores at most 49 entries (<c>O(kFree)</c> memory instead of dense <c>O(kFree^2)</c>).
/// </summary>
public sealed class BandedPatchNormalOperator
{
    public const int HalfBand = 3;
    public const int BandSpan = 2 * HalfBand + 1;
    public const int StencilSize = BandSpan * BandSpan;
    public const int DiagOffset = HalfBand * BandSpan + HalfBand;

    public int Rows { get; }
    public int Cols { get; }
    public int Size { get; }
    internal double[] Weights { get; }

    public BandedPatchNormalOperator(int rows, int cols)
    {
        if (rows < 0) throw new ArgumentOutOfRangeException(nameof(rows));
        if (cols < 0) throw new ArgumentOutOfRangeException(nameof(cols));
        Rows = rows;
        Cols = cols;
        Size = rows * cols;
        Weights = new double[Size * StencilSize];
    }

    public void Clear() => Array.Clear(Weights);

    public void CopyFrom(BandedPatchNormalOperator source)
    {
        ArgumentNullException.ThrowIfNull(source);
        if (source.Rows != Rows || source.Cols != Cols)
            throw new ArgumentException("Operator dimensions must match.", nameof(source));
        Array.Copy(source.Weights, Weights, Weights.Length);
    }

    public void AddEntry(int rowU, int colV, int targetU, int targetV, double value)
    {
        int dr = targetU - rowU;
        int dc = targetV - colV;
        if ((uint)(dr + HalfBand) >= BandSpan || (uint)(dc + HalfBand) >= BandSpan)
            throw new ArgumentOutOfRangeException($"Entry offset ({dr}, {dc}) exceeds cubic 7x7 band.");
        int rowIdx = rowU * Cols + colV;
        Weights[rowIdx * StencilSize + (dr + HalfBand) * BandSpan + (dc + HalfBand)] += value;
    }

    public void AddEntry(int rowIdx, int colIdx, double value)
    {
        int rowU = rowIdx / Cols;
        int colV = rowIdx - rowU * Cols;
        int targetU = colIdx / Cols;
        int targetV = colIdx - targetU * Cols;
        AddEntry(rowU, colV, targetU, targetV, value);
    }

    public void AddDiagonal(int idx, double value) =>
        Weights[idx * StencilSize + DiagOffset] += value;

    public double GetDiagonal(int idx) =>
        Weights[idx * StencilSize + DiagOffset];

    public void Apply(ReadOnlySpan<double> x, Span<double> y)
    {
        int rows = Rows;
        int cols = Cols;
        var w = Weights;

        for (int ur = 0; ur < rows; ur++)
        {
            int drMin = ur < HalfBand ? -ur : -HalfBand;
            int drMax = rows - 1 - ur < HalfBand ? rows - 1 - ur : HalfBand;
            for (int uc = 0; uc < cols; uc++)
            {
                int dcMin = uc < HalfBand ? -uc : -HalfBand;
                int dcMax = cols - 1 - uc < HalfBand ? cols - 1 - uc : HalfBand;
                int rowIdx = ur * cols + uc;
                int baseOff = rowIdx * StencilSize;
                double sum = 0.0;

                for (int dr = drMin; dr <= drMax; dr++)
                {
                    int wRow = baseOff + (dr + HalfBand) * BandSpan + HalfBand;
                    int xRow = (ur + dr) * cols + uc;
                    for (int dc = dcMin; dc <= dcMax; dc++)
                    {
                        double a = w[wRow + dc];
                        if (a != 0.0)
                            sum += a * x[xRow + dc];
                    }
                }
                y[rowIdx] = sum;
            }
        }
    }

    /// <summary>
    /// Evaluates <c>A * px</c>, <c>A * py</c>, and <c>A * pz</c> in a single cache pass over the
    /// banded weights for all active coordinate channels.
    /// </summary>
    public void Apply3D(
        ReadOnlySpan<double> px,
        ReadOnlySpan<double> py,
        ReadOnlySpan<double> pz,
        Span<double> apx,
        Span<double> apy,
        Span<double> apz,
        bool activeX,
        bool activeY,
        bool activeZ)
    {
        int rows = Rows;
        int cols = Cols;
        var w = Weights;

        for (int ur = 0; ur < rows; ur++)
        {
            int drMin = ur < HalfBand ? -ur : -HalfBand;
            int drMax = rows - 1 - ur < HalfBand ? rows - 1 - ur : HalfBand;
            for (int uc = 0; uc < cols; uc++)
            {
                int dcMin = uc < HalfBand ? -uc : -HalfBand;
                int dcMax = cols - 1 - uc < HalfBand ? cols - 1 - uc : HalfBand;
                int rowIdx = ur * cols + uc;
                int baseOff = rowIdx * StencilSize;
                double sx = 0.0, sy = 0.0, sz = 0.0;

                for (int dr = drMin; dr <= drMax; dr++)
                {
                    int wRow = baseOff + (dr + HalfBand) * BandSpan + HalfBand;
                    int xRow = (ur + dr) * cols + uc;
                    for (int dc = dcMin; dc <= dcMax; dc++)
                    {
                        double a = w[wRow + dc];
                        if (a == 0.0) continue;
                        int colIdx = xRow + dc;
                        if (activeX) sx += a * px[colIdx];
                        if (activeY) sy += a * py[colIdx];
                        if (activeZ) sz += a * pz[colIdx];
                    }
                }

                if (activeX) apx[rowIdx] = sx;
                if (activeY) apy[rowIdx] = sy;
                if (activeZ) apz[rowIdx] = sz;
            }
        }
    }
}

/// <summary>
/// Deterministic matrix-free Jacobi-preconditioned Conjugate Gradient (PCG) solver and
/// non-flattening third divided-difference Coons-departure fairing assembler for interior
/// cubic B-spline control poles.
/// </summary>
public static class JacobiPcgFairSolver
{
    public readonly record struct SolveResult(bool Converged, int Iterations, double MaxRelativeResidual);

    /// <summary>
    /// Computes dimensionless Newton third divided-difference stencil weights over 4 strictly
    /// increasing abscissae. All polynomials of degree &lt;= 2 (constant, linear, quadratic) lie
    /// in the exact null space of this stencil, preventing inward curvature flattening on curved surfaces.
    /// </summary>
    public static void ComputeThirdDividedDifferenceWeights(
        double x0, double x1, double x2, double x3,
        Span<double> weights)
    {
        if (weights.Length < 4)
            throw new ArgumentException("Span must have length >= 4.", nameof(weights));

        double d01 = x0 - x1, d02 = x0 - x2, d03 = x0 - x3;
        double d12 = x1 - x2, d13 = x1 - x3, d23 = x2 - x3;

        double p0 = d01 * d02 * d03;
        double p1 = (-d01) * d12 * d13;
        double p2 = (-d02) * (-d12) * d23;
        double p3 = (-d03) * (-d13) * (-d23);

        if (Math.Abs(p0) < 1e-18 || Math.Abs(p1) < 1e-18 || Math.Abs(p2) < 1e-18 || Math.Abs(p3) < 1e-18)
        {
            weights[0] = weights[1] = weights[2] = weights[3] = 0.0;
            return;
        }

        double hBar = (x3 - x0) / 3.0;
        double scale = 3.0 * hBar * hBar * hBar;
        weights[0] = scale / p0;
        weights[1] = scale / p1;
        weights[2] = scale / p2;
        weights[3] = scale / p3;
    }

    /// <summary>
    /// Computes dimensionless Newton second divided-difference stencil weights over 3 strictly
    /// increasing abscissae (exact null space {1, x}).
    /// </summary>
    public static void ComputeSecondDividedDifferenceWeights(
        double x0, double x1, double x2,
        Span<double> weights)
    {
        if (weights.Length < 3)
            throw new ArgumentException("Span must have length >= 3.", nameof(weights));

        double d01 = x0 - x1, d02 = x0 - x2, d12 = x1 - x2;
        double p0 = d01 * d02;
        double p1 = (-d01) * d12;
        double p2 = (-d02) * (-d12);

        if (Math.Abs(p0) < 1e-18 || Math.Abs(p1) < 1e-18 || Math.Abs(p2) < 1e-18)
        {
            weights[0] = weights[1] = weights[2] = 0.0;
            return;
        }

        double hBar = 0.5 * (x2 - x0);
        double scale = hBar * hBar;
        weights[0] = scale / p0;
        weights[1] = scale / p1;
        weights[2] = scale / p2;
    }

    /// <summary>
    /// Builds the bilinearly blended Coons patch control-pole grid matching all four boundary pole
    /// rows/columns of <paramref name="poles"/> evaluated at the exact Greville abscissae.
    /// </summary>
    public static Vec3[,] BuildCoonsPoleGrid(
        Vec3[,] poles,
        ReadOnlySpan<double> grevilleU,
        ReadOnlySpan<double> grevilleV)
    {
        int nu = poles.GetLength(0);
        int nv = poles.GetLength(1);
        var coons = (Vec3[,])poles.Clone();
        if (nu <= 2 || nv <= 2) return coons;

        double uMin = grevilleU[0], uSpan = grevilleU[nu - 1] - uMin;
        double vMin = grevilleV[0], vSpan = grevilleV[nv - 1] - vMin;
        if (uSpan <= 1e-15) uSpan = 1.0;
        if (vSpan <= 1e-15) vSpan = 1.0;

        var c00 = poles[0, 0];
        var c10 = poles[nu - 1, 0];
        var c01 = poles[0, nv - 1];
        var c11 = poles[nu - 1, nv - 1];

        for (int r = 1; r < nu - 1; r++)
        {
            double s = (grevilleU[r] - uMin) / uSpan;
            double ms = 1.0 - s;
            for (int c = 1; c < nv - 1; c++)
            {
                double t = (grevilleV[c] - vMin) / vSpan;
                double mt = 1.0 - t;
                coons[r, c] =
                    poles[r, 0] * mt + poles[r, nv - 1] * t
                    + poles[0, c] * ms + poles[nu - 1, c] * s
                    - c00 * (ms * mt) - c10 * (s * mt) - c01 * (ms * t) - c11 * (s * t);
            }
        }

        return coons;
    }

    /// <summary>
    /// Assembles the third divided-difference Coons-departure fairing energy
    /// <c>||d3u(P - P_coons)||^2 + ||d3v(P - P_coons)||^2 + 1.5*||d2u_dv(P - P_coons)||^2 + 1.5*||du_d2v(P - P_coons)||^2</c>
    /// into <paramref name="op"/> and <paramref name="rhsX"/>/<paramref name="rhsY"/>/<paramref name="rhsZ"/>,
    /// keeping outer C0 boundary and G1 first-interior rings strictly locked to <paramref name="fixedPoles"/>.
    /// </summary>
    public static void AssembleThirdDiffCoonsFairing(
        BandedPatchNormalOperator op,
        double[] rhsX,
        double[] rhsY,
        double[] rhsZ,
        Vec3[,] fixedPoles,
        Vec3[,] coonsPoles,
        ReadOnlySpan<double> grevilleU,
        ReadOnlySpan<double> grevilleV,
        double fairnessWeight)
    {
        if (fairnessWeight <= 0.0) return;

        int nu = fixedPoles.GetLength(0);
        int nv = fixedPoles.GetLength(1);
        int intU = nu - 4;
        int intV = nv - 4;
        if (intU <= 0 || intV <= 0) return;

        void AddDepartureStencil(ReadOnlySpan<(int R, int C, double Coeff)> terms, double weight)
        {
            if (weight <= 0.0) return;
            var constPart = Vec3.Zero;
            Span<(int Ur, int Uc, int Idx, double Coeff)> freeTerms = stackalloc (int, int, int, double)[6];
            int nFree = 0;

            for (int t = 0; t < terms.Length; t++)
            {
                int r = terms[t].R;
                int c = terms[t].C;
                double coeff = terms[t].Coeff;
                if (coeff == 0.0) continue;

                if (r >= 2 && r <= nu - 3 && c >= 2 && c <= nv - 3)
                {
                    int ur = r - 2;
                    int uc = c - 2;
                    freeTerms[nFree++] = (ur, uc, ur * intV + uc, coeff);
                    constPart -= coonsPoles[r, c] * coeff;
                }
                else
                {
                    constPart += (fixedPoles[r, c] - coonsPoles[r, c]) * coeff;
                }
            }

            if (nFree == 0) return;

            for (int a = 0; a < nFree; a++)
            {
                int ia = freeTerms[a].Idx;
                int urA = freeTerms[a].Ur;
                int ucA = freeTerms[a].Uc;
                double wa = weight * freeTerms[a].Coeff;
                rhsX[ia] -= wa * constPart.X;
                rhsY[ia] -= wa * constPart.Y;
                rhsZ[ia] -= wa * constPart.Z;

                for (int b = 0; b < nFree; b++)
                    op.AddEntry(urA, ucA, freeTerms[b].Ur, freeTerms[b].Uc, wa * freeTerms[b].Coeff);
            }
        }

        Span<double> w3 = stackalloc double[4];
        Span<double> w2 = stackalloc double[3];
        Span<(int R, int C, double Coeff)> s4 = stackalloc (int, int, double)[4];
        Span<(int R, int C, double Coeff)> s6 = stackalloc (int, int, double)[6];

        // 1. Third divided differences along U: d3u(P - P_coons)
        for (int r = 0; r <= nu - 4; r++)
        {
            ComputeThirdDividedDifferenceWeights(grevilleU[r], grevilleU[r + 1], grevilleU[r + 2], grevilleU[r + 3], w3);
            for (int c = 2; c <= nv - 3; c++)
            {
                s4[0] = (r, c, w3[0]);
                s4[1] = (r + 1, c, w3[1]);
                s4[2] = (r + 2, c, w3[2]);
                s4[3] = (r + 3, c, w3[3]);
                AddDepartureStencil(s4, fairnessWeight);
            }
        }

        // 2. Third divided differences along V: d3v(P - P_coons)
        for (int c = 0; c <= nv - 4; c++)
        {
            ComputeThirdDividedDifferenceWeights(grevilleV[c], grevilleV[c + 1], grevilleV[c + 2], grevilleV[c + 3], w3);
            for (int r = 2; r <= nu - 3; r++)
            {
                s4[0] = (r, c, w3[0]);
                s4[1] = (r, c + 1, w3[1]);
                s4[2] = (r, c + 2, w3[2]);
                s4[3] = (r, c + 3, w3[3]);
                AddDepartureStencil(s4, fairnessWeight);
            }
        }

        // 3. Mixed third divided differences d2u_dv(P - P_coons) (annihilates all quadratics {1, u, v, u^2, uv, v^2})
        double mixedWeight = 1.5 * fairnessWeight;
        for (int r = 0; r <= nu - 3; r++)
        {
            ComputeSecondDividedDifferenceWeights(grevilleU[r], grevilleU[r + 1], grevilleU[r + 2], w2);
            for (int c = 1; c <= nv - 3; c++)
            {
                s6[0] = (r, c, -w2[0]);
                s6[1] = (r + 1, c, -w2[1]);
                s6[2] = (r + 2, c, -w2[2]);
                s6[3] = (r, c + 1, w2[0]);
                s6[4] = (r + 1, c + 1, w2[1]);
                s6[5] = (r + 2, c + 1, w2[2]);
                AddDepartureStencil(s6, mixedWeight);
            }
        }

        // 4. Mixed third divided differences du_d2v(P - P_coons)
        for (int c = 0; c <= nv - 3; c++)
        {
            ComputeSecondDividedDifferenceWeights(grevilleV[c], grevilleV[c + 1], grevilleV[c + 2], w2);
            for (int r = 1; r <= nu - 3; r++)
            {
                s6[0] = (r, c, -w2[0]);
                s6[1] = (r, c + 1, -w2[1]);
                s6[2] = (r, c + 2, -w2[2]);
                s6[3] = (r + 1, c, w2[0]);
                s6[4] = (r + 1, c + 1, w2[1]);
                s6[5] = (r + 1, c + 2, w2[2]);
                AddDepartureStencil(s6, mixedWeight);
            }
        }
    }

    /// <summary>
    /// Generic matrix-free Jacobi-preconditioned Conjugate Gradient solver for an SPD linear
    /// operator <paramref name="applyOperator"/>. Starts from the initial guess in <paramref name="x"/>.
    /// </summary>
    public static SolveResult Solve(
        int n,
        ReadOnlySpan<double> diagonal,
        Action<double[], double[]> applyOperator,
        ReadOnlySpan<double> rhs,
        double[] x,
        double relativeTolerance = 1e-9,
        int maxIterations = 0,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(applyOperator);
        ArgumentNullException.ThrowIfNull(x);
        if (n <= 0) return new SolveResult(true, 0, 0.0);
        if (diagonal.Length < n || rhs.Length < n || x.Length < n)
            throw new ArgumentException("Vector lengths must be >= n.");

        cancellationToken.ThrowIfCancellationRequested();

        if (n == 1)
        {
            double d = diagonal[0];
            if (!double.IsFinite(d) || d <= 1e-18)
                return new SolveResult(false, 0, double.PositiveInfinity);
            x[0] = rhs[0] / d;
            return new SolveResult(double.IsFinite(x[0]), 1, 0.0);
        }

        int maxIter = maxIterations > 0 ? maxIterations : Math.Clamp(n * 4, 250, 2500);
        var invDiag = new double[n];
        for (int i = 0; i < n; i++)
        {
            double d = diagonal[i];
            if (!double.IsFinite(d) || d <= 1e-18)
                return new SolveResult(false, 0, double.PositiveInfinity);
            invDiag[i] = 1.0 / d;
        }

        var r = new double[n];
        var z = new double[n];
        var p = new double[n];
        var ap = new double[n];

        applyOperator(x, ap);

        double bNorm2 = 0.0;
        double rNorm2 = 0.0;
        double rz = 0.0;
        for (int i = 0; i < n; i++)
        {
            double bi = rhs[i];
            bNorm2 += bi * bi;
            double ri = bi - ap[i];
            r[i] = ri;
            rNorm2 += ri * ri;
            double zi = invDiag[i] * ri;
            z[i] = zi;
            p[i] = zi;
            rz += ri * zi;
        }

        double bNorm = Math.Sqrt(bNorm2);
        double stopNorm2 = Math.Max(relativeTolerance * relativeTolerance * Math.Max(bNorm2, 1.0), 1e-24);
        if (rNorm2 <= stopNorm2)
            return new SolveResult(true, 0, bNorm > 0.0 ? Math.Sqrt(rNorm2) / bNorm : Math.Sqrt(rNorm2));

        int iter = 0;
        for (; iter < maxIter; iter++)
        {
            cancellationToken.ThrowIfCancellationRequested();

            applyOperator(p, ap);

            double pAp = 0.0;
            for (int i = 0; i < n; i++)
                pAp += p[i] * ap[i];

            if (!double.IsFinite(pAp) || pAp <= 1e-30)
                break;

            double alpha = rz / pAp;
            if (!double.IsFinite(alpha))
                break;

            double nextRNorm2 = 0.0;
            double nextRz = 0.0;
            for (int i = 0; i < n; i++)
            {
                x[i] += alpha * p[i];
                double ri = r[i] - alpha * ap[i];
                r[i] = ri;
                nextRNorm2 += ri * ri;
                double zi = invDiag[i] * ri;
                z[i] = zi;
                nextRz += ri * zi;
            }

            rNorm2 = nextRNorm2;
            if (rNorm2 <= stopNorm2)
            {
                iter++;
                return new SolveResult(true, iter, bNorm > 0.0 ? Math.Sqrt(rNorm2) / bNorm : Math.Sqrt(rNorm2));
            }

            if (Math.Abs(rz) <= 1e-30)
                break;

            double beta = nextRz / rz;
            if (!double.IsFinite(beta))
                break;

            for (int i = 0; i < n; i++)
                p[i] = z[i] + beta * p[i];

            rz = nextRz;
        }

        double relRes = bNorm > 0.0 ? Math.Sqrt(rNorm2) / bNorm : Math.Sqrt(rNorm2);
        return new SolveResult(relRes <= Math.Max(relativeTolerance * 100.0, 1e-6), iter, relRes);
    }

    /// <summary>
    /// Simultaneously solves X, Y, and Z coordinate channels over a shared
    /// <see cref="BandedPatchNormalOperator"/> using Jacobi-preconditioned Conjugate Gradient
    /// with independent exact per-channel step sizes and warm start in <paramref name="x"/>,
    /// <paramref name="y"/>, <paramref name="z"/>.
    /// </summary>
    public static SolveResult Solve3D(
        BandedPatchNormalOperator op,
        ReadOnlySpan<double> rhsX,
        ReadOnlySpan<double> rhsY,
        ReadOnlySpan<double> rhsZ,
        double[] x,
        double[] y,
        double[] z,
        double relativeTolerance = 1e-9,
        int maxIterations = 0,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(op);
        ArgumentNullException.ThrowIfNull(x);
        ArgumentNullException.ThrowIfNull(y);
        ArgumentNullException.ThrowIfNull(z);

        int n = op.Size;
        if (n <= 0) return new SolveResult(true, 0, 0.0);

        cancellationToken.ThrowIfCancellationRequested();

        if (n == 1)
        {
            double d = op.GetDiagonal(0);
            if (!double.IsFinite(d) || d <= 1e-18)
                return new SolveResult(false, 0, double.PositiveInfinity);
            double inv = 1.0 / d;
            x[0] = rhsX[0] * inv;
            y[0] = rhsY[0] * inv;
            z[0] = rhsZ[0] * inv;
            bool finite = double.IsFinite(x[0]) && double.IsFinite(y[0]) && double.IsFinite(z[0]);
            return new SolveResult(finite, 1, 0.0);
        }

        int maxIter = maxIterations > 0 ? maxIterations : Math.Clamp(n * 4, 250, 2500);
        var invDiag = new double[n];
        for (int i = 0; i < n; i++)
        {
            double d = op.GetDiagonal(i);
            if (!double.IsFinite(d) || d <= 1e-18)
                return new SolveResult(false, 0, double.PositiveInfinity);
            invDiag[i] = 1.0 / d;
        }

        var rx = new double[n]; var ry = new double[n]; var rzVec = new double[n];
        var zx = new double[n]; var zy = new double[n]; var zz = new double[n];
        var px = new double[n]; var py = new double[n]; var pz = new double[n];
        var apx = new double[n]; var apy = new double[n]; var apz = new double[n];

        op.Apply3D(x, y, z, apx, apy, apz, activeX: true, activeY: true, activeZ: true);

        double bx2 = 0.0, by2 = 0.0, bz2 = 0.0;
        double rx2 = 0.0, ry2 = 0.0, rz2 = 0.0;
        double rzx = 0.0, rzy = 0.0, rzz = 0.0;

        for (int i = 0; i < n; i++)
        {
            double id = invDiag[i];

            double bx = rhsX[i]; bx2 += bx * bx;
            double rxi = bx - apx[i]; rx[i] = rxi; rx2 += rxi * rxi;
            double zxi = id * rxi; zx[i] = zxi; px[i] = zxi; rzx += rxi * zxi;

            double by = rhsY[i]; by2 += by * by;
            double ryi = by - apy[i]; ry[i] = ryi; ry2 += ryi * ryi;
            double zyi = id * ryi; zy[i] = zyi; py[i] = zyi; rzy += ryi * zyi;

            double bz = rhsZ[i]; bz2 += bz * bz;
            double rzi = bz - apz[i]; rzVec[i] = rzi; rz2 += rzi * rzi;
            double zzi = id * rzi; zz[i] = zzi; pz[i] = zzi; rzz += rzi * zzi;
        }

        double tol2 = relativeTolerance * relativeTolerance;
        double stopX2 = Math.Max(tol2 * Math.Max(bx2, 1.0), 1e-24);
        double stopY2 = Math.Max(tol2 * Math.Max(by2, 1.0), 1e-24);
        double stopZ2 = Math.Max(tol2 * Math.Max(bz2, 1.0), 1e-24);

        bool activeX = rx2 > stopX2;
        bool activeY = ry2 > stopY2;
        bool activeZ = rz2 > stopZ2;

        int iter = 0;
        for (; iter < maxIter && (activeX || activeY || activeZ); iter++)
        {
            cancellationToken.ThrowIfCancellationRequested();

            op.Apply3D(px, py, pz, apx, apy, apz, activeX, activeY, activeZ);

            if (activeX)
            {
                double pAp = 0.0;
                for (int i = 0; i < n; i++) pAp += px[i] * apx[i];
                if (!double.IsFinite(pAp) || pAp <= 1e-30 || Math.Abs(rzx) <= 1e-30)
                {
                    activeX = false;
                }
                else
                {
                    double alpha = rzx / pAp;
                    if (!double.IsFinite(alpha)) { activeX = false; }
                    else
                    {
                        double nextR2 = 0.0, nextRz = 0.0;
                        for (int i = 0; i < n; i++)
                        {
                            x[i] += alpha * px[i];
                            double ri = rx[i] - alpha * apx[i];
                            rx[i] = ri;
                            nextR2 += ri * ri;
                            double zi = invDiag[i] * ri;
                            zx[i] = zi;
                            nextRz += ri * zi;
                        }
                        rx2 = nextR2;
                        if (rx2 <= stopX2)
                        {
                            activeX = false;
                        }
                        else
                        {
                            double beta = nextRz / rzx;
                            if (!double.IsFinite(beta)) activeX = false;
                            else
                            {
                                for (int i = 0; i < n; i++) px[i] = zx[i] + beta * px[i];
                                rzx = nextRz;
                            }
                        }
                    }
                }
            }

            if (activeY)
            {
                double pAp = 0.0;
                for (int i = 0; i < n; i++) pAp += py[i] * apy[i];
                if (!double.IsFinite(pAp) || pAp <= 1e-30 || Math.Abs(rzy) <= 1e-30)
                {
                    activeY = false;
                }
                else
                {
                    double alpha = rzy / pAp;
                    if (!double.IsFinite(alpha)) { activeY = false; }
                    else
                    {
                        double nextR2 = 0.0, nextRz = 0.0;
                        for (int i = 0; i < n; i++)
                        {
                            y[i] += alpha * py[i];
                            double ri = ry[i] - alpha * apy[i];
                            ry[i] = ri;
                            nextR2 += ri * ri;
                            double zi = invDiag[i] * ri;
                            zy[i] = zi;
                            nextRz += ri * zi;
                        }
                        ry2 = nextR2;
                        if (ry2 <= stopY2)
                        {
                            activeY = false;
                        }
                        else
                        {
                            double beta = nextRz / rzy;
                            if (!double.IsFinite(beta)) activeY = false;
                            else
                            {
                                for (int i = 0; i < n; i++) py[i] = zy[i] + beta * py[i];
                                rzy = nextRz;
                            }
                        }
                    }
                }
            }

            if (activeZ)
            {
                double pAp = 0.0;
                for (int i = 0; i < n; i++) pAp += pz[i] * apz[i];
                if (!double.IsFinite(pAp) || pAp <= 1e-30 || Math.Abs(rzz) <= 1e-30)
                {
                    activeZ = false;
                }
                else
                {
                    double alpha = rzz / pAp;
                    if (!double.IsFinite(alpha)) { activeZ = false; }
                    else
                    {
                        double nextR2 = 0.0, nextRz = 0.0;
                        for (int i = 0; i < n; i++)
                        {
                            z[i] += alpha * pz[i];
                            double ri = rzVec[i] - alpha * apz[i];
                            rzVec[i] = ri;
                            nextR2 += ri * ri;
                            double zi = invDiag[i] * ri;
                            zz[i] = zi;
                            nextRz += ri * zi;
                        }
                        rz2 = nextR2;
                        if (rz2 <= stopZ2)
                        {
                            activeZ = false;
                        }
                        else
                        {
                            double beta = nextRz / rzz;
                            if (!double.IsFinite(beta)) activeZ = false;
                            else
                            {
                                for (int i = 0; i < n; i++) pz[i] = zz[i] + beta * pz[i];
                                rzz = nextRz;
                            }
                        }
                    }
                }
            }
        }

        double relX = Math.Sqrt(rx2 / Math.Max(bx2, 1.0));
        double relY = Math.Sqrt(ry2 / Math.Max(by2, 1.0));
        double relZ = Math.Sqrt(rz2 / Math.Max(bz2, 1.0));
        double maxRel = Math.Max(relX, Math.Max(relY, relZ));
        bool ok = double.IsFinite(maxRel) && maxRel <= Math.Max(relativeTolerance * 100.0, 1e-6);
        return new SolveResult(ok, iter, maxRel);
    }

    /// <summary>
    /// Executes independent pure-C# per-patch math work items in parallel when beneficial while
    /// keeping deterministic index isolation (callers write only to their own per-index output slot).
    /// NEVER call OCCT native APIs inside <paramref name="body"/>.
    /// </summary>
    public static void ExecuteParallelDeterministic(
        int count,
        Action<int> body,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        if (count <= 0) return;

        cancellationToken.ThrowIfCancellationRequested();

        if (count < 4 || Environment.ProcessorCount <= 1)
        {
            for (int i = 0; i < count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                body(i);
            }
            return;
        }

        var parallelOptions = new ParallelOptions
        {
            CancellationToken = cancellationToken,
            MaxDegreeOfParallelism = Math.Min(Environment.ProcessorCount, count)
        };
        Parallel.For(0, count, parallelOptions, body);
    }

    /// <summary>
    /// Pure-C# Boehm single-knot insertion (multiplicity 1) for a clamped degree-3 B-spline surface
    /// along the U parameter direction. Returns the exact geometrically identical enriched control net
    /// and flat knot vector, or the original arrays untouched if <paramref name="uBar"/> already exists
    /// within <paramref name="duplicateTol"/> (strictly preserving <c>mult == 1</c> internal knots).
    /// </summary>
    public static bool TryInsertUniqueUKnot(
        Vec3[,] poles,
        double[] flatU,
        double uBar,
        out Vec3[,] newPoles,
        out double[] newFlatU,
        double duplicateTol = 1e-6)
    {
        int nu = poles.GetLength(0);
        int nv = poles.GetLength(1);
        newPoles = poles;
        newFlatU = flatU;

        if (nu < 4 || flatU.Length != nu + 4 || !double.IsFinite(uBar))
            return false;

        double uMin = flatU[3];
        double uMax = flatU[nu];
        if (uBar <= uMin + duplicateTol || uBar >= uMax - duplicateTol)
            return false;

        for (int i = 3; i <= nu; i++)
        {
            if (Math.Abs(flatU[i] - uBar) <= duplicateTol)
                return false;
        }

        int k = SubdToNurbsBuilder.FindSpan(nu, 3, uBar, flatU);
        newFlatU = new double[flatU.Length + 1];
        Array.Copy(flatU, 0, newFlatU, 0, k + 1);
        newFlatU[k + 1] = uBar;
        Array.Copy(flatU, k + 1, newFlatU, k + 2, flatU.Length - (k + 1));

        newPoles = new Vec3[nu + 1, nv];

        Span<double> alphas = stackalloc double[3];
        for (int idx = 0; idx < 3; idx++)
        {
            int i = k - 2 + idx;
            double denom = flatU[i + 3] - flatU[i];
            alphas[idx] = denom > 1e-15 ? (uBar - flatU[i]) / denom : 0.0;
        }

        for (int c = 0; c < nv; c++)
        {
            for (int i = 0; i <= k - 3; i++)
                newPoles[i, c] = poles[i, c];

            for (int idx = 0; idx < 3; idx++)
            {
                int i = k - 2 + idx;
                double a = alphas[idx];
                newPoles[i, c] = poles[i - 1, c] * (1.0 - a) + poles[i, c] * a;
            }

            for (int i = k + 1; i <= nu; i++)
                newPoles[i, c] = poles[i - 1, c];
        }

        return true;
    }

    /// <summary>
    /// Pure-C# Boehm single-knot insertion (multiplicity 1) for a clamped degree-3 B-spline surface
    /// along the V parameter direction. Strictly preserves <c>mult == 1</c> internal knots.
    /// </summary>
    public static bool TryInsertUniqueVKnot(
        Vec3[,] poles,
        double[] flatV,
        double vBar,
        out Vec3[,] newPoles,
        out double[] newFlatV,
        double duplicateTol = 1e-6)
    {
        int nu = poles.GetLength(0);
        int nv = poles.GetLength(1);
        newPoles = poles;
        newFlatV = flatV;

        if (nv < 4 || flatV.Length != nv + 4 || !double.IsFinite(vBar))
            return false;

        double vMin = flatV[3];
        double vMax = flatV[nv];
        if (vBar <= vMin + duplicateTol || vBar >= vMax - duplicateTol)
            return false;

        for (int j = 3; j <= nv; j++)
        {
            if (Math.Abs(flatV[j] - vBar) <= duplicateTol)
                return false;
        }

        int k = SubdToNurbsBuilder.FindSpan(nv, 3, vBar, flatV);
        newFlatV = new double[flatV.Length + 1];
        Array.Copy(flatV, 0, newFlatV, 0, k + 1);
        newFlatV[k + 1] = vBar;
        Array.Copy(flatV, k + 1, newFlatV, k + 2, flatV.Length - (k + 1));

        newPoles = new Vec3[nu, nv + 1];

        Span<double> alphas = stackalloc double[3];
        for (int idx = 0; idx < 3; idx++)
        {
            int j = k - 2 + idx;
            double denom = flatV[j + 3] - flatV[j];
            alphas[idx] = denom > 1e-15 ? (vBar - flatV[j]) / denom : 0.0;
        }

        for (int r = 0; r < nu; r++)
        {
            for (int j = 0; j <= k - 3; j++)
                newPoles[r, j] = poles[r, j];

            for (int idx = 0; idx < 3; idx++)
            {
                int j = k - 2 + idx;
                double a = alphas[idx];
                newPoles[r, j] = poles[r, j - 1] * (1.0 - a) + poles[r, j] * a;
            }

            for (int j = k + 1; j <= nv; j++)
                newPoles[r, j] = poles[r, j - 1];
        }

        return true;
    }

    /// <summary>
    /// Extracts the distinct strictly increasing internal knot values (excluding clamped endpoints)
    /// from a degree-3 flat knot vector.
    /// </summary>
    public static double[] ExtractUniqueKnotValues(double[] flatKnots, double tol = 1e-9)
    {
        if (flatKnots.Length < 8) return [];
        var unique = new List<double>(flatKnots.Length - 6);
        for (int i = 3; i <= flatKnots.Length - 4; i++)
        {
            double val = flatKnots[i];
            if (unique.Count == 0 || val - unique[^1] > tol)
                unique.Add(val);
        }
        return unique.ToArray();
    }

    /// <summary>
    /// Bisects every existing knot span in U and/or V via exact pure-C# degree-3 Boehm knot insertion,
    /// keeping every internal knot strictly simple (<c>mult == 1</c>).
    /// </summary>
    public static (Vec3[,] Poles, double[] FlatU, double[] FlatV, double[] InsertedU, double[] InsertedV)
        InsertSpanMidpoints(
            Vec3[,] poles,
            double[] flatU,
            double[] flatV,
            bool refineU,
            bool refineV,
            double duplicateTol = 1e-6)
    {
        var curPoles = poles;
        var curU = flatU;
        var curV = flatV;
        var insU = new List<double>();
        var insV = new List<double>();

        if (refineU)
        {
            var uniqueU = ExtractUniqueKnotValues(curU);
            for (int i = 0; i < uniqueU.Length - 1; i++)
            {
                double mid = 0.5 * (uniqueU[i] + uniqueU[i + 1]);
                if (TryInsertUniqueUKnot(curPoles, curU, mid, out var nextPoles, out var nextU, duplicateTol))
                {
                    curPoles = nextPoles;
                    curU = nextU;
                    insU.Add(mid);
                }
            }
        }

        if (refineV)
        {
            var uniqueV = ExtractUniqueKnotValues(curV);
            for (int j = 0; j < uniqueV.Length - 1; j++)
            {
                double mid = 0.5 * (uniqueV[j] + uniqueV[j + 1]);
                if (TryInsertUniqueVKnot(curPoles, curV, mid, out var nextPoles, out var nextV, duplicateTol))
                {
                    curPoles = nextPoles;
                    curV = nextV;
                    insV.Add(mid);
                }
            }
        }

        return (curPoles, curU, curV, insU.ToArray(), insV.ToArray());
    }
}
