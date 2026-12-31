using System.Globalization;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;

namespace Meshsmith.Core.Fit;

public sealed record DatumAlignmentResult(
    AlignmentMode RequestedMode,
    AlignmentMode AppliedMode,
    bool FellBackToPca,
    double[] Matrix4x4,
    string Description);

/// <summary>
/// Rigid right-handed coordinate-frame alignment for meshes prior to CAD surfacing.
/// Supports canonical area-weighted PCA alignment and engineering 3-2-1 datum alignment
/// (primary planar datum -> +Z at Z=0, secondary axis/plane -> +X/+Y, tertiary bore/corner -> (0,0,0)),
/// with honest fallback to PCA whenever insufficient planar datum features exist.
/// </summary>
public static class DatumAligner
{
    private const double MinPrimaryPlaneAreaShare = 0.05;
    private const double SecondaryOrthoMaxAbsDot = 0.35;
    private const double BoreParallelMinAbsDot = 0.90;

    public static (MeshData AlignedMesh, DatumAlignmentResult Result) Align(
        MeshData mesh,
        AlignmentMode mode,
        CancellationToken cancellationToken = default,
        double[]? datumNormalOverride = null)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        cancellationToken.ThrowIfCancellationRequested();

        if (mode == AlignmentMode.None || mesh.Vertices.Length == 0 || mesh.TriangleCount == 0)
        {
            return (mesh, new DatumAlignmentResult(
                RequestedMode: mode,
                AppliedMode: AlignmentMode.None,
                FellBackToPca: false,
                Matrix4x4: IdentityMatrix(),
                Description: mode == AlignmentMode.None
                    ? "No alignment applied (identity)."
                    : "Empty mesh: kept identity transform."));
        }

        if (mode == AlignmentMode.Pca)
            return AlignPca(mesh, requestedMode: AlignmentMode.Pca, fellBackFromDatum: false, fallbackReason: null, cancellationToken);

        if (TryParseValidNormal(datumNormalOverride, out var overrideAxis))
            return AlignDatum321WithNormalOverride(mesh, overrideAxis, cancellationToken);

        return AlignDatum321(mesh, cancellationToken);
    }

    private static bool TryParseValidNormal(double[]? raw, out Vec3 unitAxis)
    {
        unitAxis = Vec3.Zero;
        if (raw is not { Length: 3 }) return false;
        double x = raw[0], y = raw[1], z = raw[2];
        if (!double.IsFinite(x) || !double.IsFinite(y) || !double.IsFinite(z)) return false;
        double len = Math.Sqrt(x * x + y * y + z * z);
        if (!double.IsFinite(len) || len <= 1e-9) return false;
        unitAxis = new Vec3(x / len, y / len, z / len);
        return true;
    }

    /// <summary>
    /// Applies a row-major 4x4 homogeneous transform matrix to all vertices of <paramref name="mesh"/>,
    /// returning a new <see cref="MeshData"/> with cloned triangle indices.
    /// </summary>
    public static MeshData ApplyMatrix(MeshData mesh, double[] matrix4x4)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        ArgumentNullException.ThrowIfNull(matrix4x4);
        if (matrix4x4.Length != 16)
            throw new ArgumentException("Matrix4x4 must contain exactly 16 row-major elements.", nameof(matrix4x4));

        double m00 = matrix4x4[0], m01 = matrix4x4[1], m02 = matrix4x4[2], m03 = matrix4x4[3];
        double m10 = matrix4x4[4], m11 = matrix4x4[5], m12 = matrix4x4[6], m13 = matrix4x4[7];
        double m20 = matrix4x4[8], m21 = matrix4x4[9], m22 = matrix4x4[10], m23 = matrix4x4[11];

        var src = mesh.Vertices;
        var dst = new Vec3[src.Length];
        for (int i = 0; i < src.Length; i++)
        {
            var v = src[i];
            dst[i] = new Vec3(
                m00 * v.X + m01 * v.Y + m02 * v.Z + m03,
                m10 * v.X + m11 * v.Y + m12 * v.Z + m13,
                m20 * v.X + m21 * v.Y + m22 * v.Z + m23);
        }

        var indices = new int[mesh.Indices.Length];
        Array.Copy(mesh.Indices, indices, mesh.Indices.Length);

        return new MeshData
        {
            Vertices = dst,
            Indices = indices
        };
    }

    private static (MeshData AlignedMesh, DatumAlignmentResult Result) AlignPca(
        MeshData mesh,
        AlignmentMode requestedMode,
        bool fellBackFromDatum,
        string? fallbackReason,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();

        ComputeAreaWeightedCentroidAndCovariance(mesh, out var centroid, out double cxx, out double cxy, out double cxz, out double cyy, out double cyz, out double czz);

        if (!centroid.IsFinite ||
            !double.IsFinite(cxx) || !double.IsFinite(cxy) || !double.IsFinite(cxz) ||
            !double.IsFinite(cyy) || !double.IsFinite(cyz) || !double.IsFinite(czz))
        {
            return (mesh, new DatumAlignmentResult(
                RequestedMode: requestedMode,
                AppliedMode: AlignmentMode.None,
                FellBackToPca: false,
                Matrix4x4: IdentityMatrix(),
                Description: "Degenerate or non-finite mesh coordinates: kept identity transform."));
        }

        // EigenSymmetric3x3 returns eigenvalues sorted ascending: L0 <= L1 <= L2.
        // Major axis -> +X (V2), second -> +Y (V1), minor -> +Z (V0).
        var (_, _, _, v0, v1, v2) = NonlinearFitters.EigenSymmetric3x3(cxx, cxy, cxz, cyy, cyz, czz);

        var xRaw = v2.Length > 0.5 ? v2 : new Vec3(1, 0, 0);
        var yRaw = v1.Length > 0.5 ? v1 : new Vec3(0, 1, 0);

        xRaw = DisambiguateAxisSign(mesh, centroid, xRaw);
        yRaw = DisambiguateAxisSign(mesh, centroid, yRaw);

        // Build strictly right-handed orthonormal frame from xRaw and yRaw:
        // z = x x y, then re-orthogonalize y = z x x.
        var (xAxis, yAxis, zAxis) = BuildRightHandedFrameFromXY(xRaw, yRaw);

        // If the original minor eigenvector v0 had well-defined direction and was flipped, that is
        // still the exact same eigenspace line while strictly guaranteeing det(R) = +1.
        _ = v0;

        var matrix = BuildRigidMatrix(xAxis, yAxis, zAxis, centroid);
        var aligned = ApplyMatrix(mesh, matrix);

        string desc = fellBackFromDatum
            ? $"3-2-1 datum alignment fell back to canonical PCA ({fallbackReason ?? "insufficient planar datum features"})."
            : "Canonical area-weighted PCA alignment (major -> +X, second -> +Y, minor -> +Z, origin at centroid).";

        return (aligned, new DatumAlignmentResult(
            RequestedMode: requestedMode,
            AppliedMode: AlignmentMode.Pca,
            FellBackToPca: fellBackFromDatum,
            Matrix4x4: matrix,
            Description: desc));
    }

    private sealed record PlaneDatumCandidate(
        Vec3 Point,
        Vec3 Normal,
        Vec3 OutwardNormal,
        double Area,
        int TriangleCount);

    private sealed record AxisFeatureCandidate(
        string Kind,
        Vec3 AxisPoint,
        Vec3 Axis,
        double Area);

    private static (MeshData AlignedMesh, DatumAlignmentResult Result) AlignDatum321WithNormalOverride(
        MeshData mesh,
        Vec3 overrideNormal,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();

        double diag = mesh.Diagonal;
        if (!double.IsFinite(diag) || diag <= 1e-12) diag = 1.0;

        ComputeAreaWeightedCentroidAndCovariance(mesh, out var meshCentroid, out _, out _, out _, out _, out _, out _);
        if (!meshCentroid.IsFinite) meshCentroid = Vec3.Zero;

        var planeCandidates = new List<PlaneDatumCandidate>();
        var axisFeatures = new List<AxisFeatureCandidate>();
        if (mesh.TriangleCount >= 4)
        {
            double tol = Math.Clamp(2e-4 * diag, 1e-6, 0.5);
            try
            {
                var regions = PrimitiveClassifier.Classify(mesh, PrimitiveClassifier.Options.Default(tol), cancellationToken);
                planeCandidates = BuildPlaneDatumCandidates(mesh, regions, tol, diag);
                axisFeatures = BuildAxisFeatureCandidates(mesh, regions);
            }
            catch (OperationCanceledException)
            {
                throw;
            }
            catch
            {
                // Keep empty feature lists and fall through to orthogonal projected principal axis
                // without ever falling back to PCA.
            }
        }

        cancellationToken.ThrowIfCancellationRequested();

        // Primary Datum A: user-selected normalized vector -> +Z with resting plane at Z = 0
        Vec3 zAxis = overrideNormal.Normalized();
        double minZ = double.PositiveInfinity;
        var verts = mesh.Vertices;
        var indices = mesh.Indices;
        for (int i = 0; i < indices.Length; i++)
        {
            int vi = indices[i];
            if ((uint)vi >= (uint)verts.Length) continue;
            var v = verts[vi];
            if (!v.IsFinite) continue;
            double pz = Vec3.Dot(v, zAxis);
            if (pz < minZ) minZ = pz;
        }
        if (!double.IsFinite(minZ)) minZ = Vec3.Dot(meshCentroid, zAxis);
        var primaryPlanePoint = zAxis * minZ;

        // Secondary Datum B: +X orthogonal to zAxis
        string secondaryDesc;
        Vec3 xRaw;

        var orthoAxisFeature = axisFeatures.FirstOrDefault(f => Math.Abs(Vec3.Dot(f.Axis, zAxis)) < SecondaryOrthoMaxAbsDot);
        if (orthoAxisFeature is not null)
        {
            xRaw = ProjectOrthogonal(orthoAxisFeature.Axis, zAxis);
            xRaw = DisambiguateAxisSign(mesh, meshCentroid, xRaw);
            secondaryDesc = $"secondary {orthoAxisFeature.Kind} axis -> +X";
        }
        else
        {
            PlaneDatumCandidate? secondaryPlane = null;
            foreach (var cand in planeCandidates)
            {
                if (Math.Abs(Vec3.Dot(cand.Normal, zAxis)) < SecondaryOrthoMaxAbsDot)
                {
                    secondaryPlane = cand;
                    break;
                }
            }

            if (secondaryPlane is not null)
            {
                var sn = secondaryPlane.Normal;
                if (Vec3.Dot(meshCentroid - secondaryPlane.Point, sn) < -1e-9 * diag)
                    sn = -sn;
                xRaw = ProjectOrthogonal(sn, zAxis);
                secondaryDesc = "secondary planar datum -> +X";
            }
            else
            {
                xRaw = ComputeProjectedPrincipalAxis(mesh, meshCentroid, zAxis);
                xRaw = DisambiguateAxisSign(mesh, meshCentroid, xRaw);
                secondaryDesc = "projected XY principal axis -> +X";
            }
        }

        var (xAxis, yAxis, zFixed) = BuildRightHandedFrameFromZX(zAxis, xRaw);
        zAxis = zFixed;

        // Tertiary Datum C: origin locked onto resting Z = 0 plane
        string tertiaryDesc;
        Vec3 origin;

        var parallelBore = axisFeatures.FirstOrDefault(f => Math.Abs(Vec3.Dot(f.Axis, zAxis)) > BoreParallelMinAbsDot);
        if (parallelBore is not null)
        {
            double denom = Vec3.Dot(parallelBore.Axis, zAxis);
            double t = Vec3.Dot(primaryPlanePoint - parallelBore.AxisPoint, zAxis) / denom;
            origin = parallelBore.AxisPoint + parallelBore.Axis * t;
            tertiaryDesc = $"primary {parallelBore.Kind} bore center on Z=0 -> (0,0,0)";
        }
        else if (axisFeatures.Count > 0)
        {
            var feat = axisFeatures[0];
            double dz = Vec3.Dot(feat.AxisPoint - primaryPlanePoint, zAxis);
            origin = feat.AxisPoint - zAxis * dz;
            tertiaryDesc = $"primary {feat.Kind} axis projected to Z=0 -> (0,0,0)";
        }
        else
        {
            double minX = double.PositiveInfinity;
            double minY = double.PositiveInfinity;
            for (int i = 0; i < indices.Length; i++)
            {
                int vi = indices[i];
                if ((uint)vi >= (uint)verts.Length) continue;
                var v = verts[vi];
                if (!v.IsFinite) continue;
                double px = Vec3.Dot(v, xAxis);
                double py = Vec3.Dot(v, yAxis);
                if (px < minX) minX = px;
                if (py < minY) minY = py;
            }
            if (!double.IsFinite(minX) || !double.IsFinite(minY))
            {
                minX = Vec3.Dot(meshCentroid, xAxis);
                minY = Vec3.Dot(meshCentroid, yAxis);
            }
            origin = xAxis * minX + yAxis * minY + primaryPlanePoint;
            tertiaryDesc = "bounding datum corner (minX, minY, 0) -> (0,0,0)";
        }

        var matrix = BuildRigidMatrix(xAxis, yAxis, zAxis, origin);
        var aligned = ApplyMatrix(mesh, matrix);

        string desc = string.Format(
            CultureInfo.InvariantCulture,
            "3-2-1 datum alignment (custom datum normal override [{0:F4}, {1:F4}, {2:F4}] -> +Z at Z=0, {3}, {4}).",
            zAxis.X, zAxis.Y, zAxis.Z,
            secondaryDesc,
            tertiaryDesc);

        return (aligned, new DatumAlignmentResult(
            RequestedMode: AlignmentMode.Datum321,
            AppliedMode: AlignmentMode.Datum321,
            FellBackToPca: false,
            Matrix4x4: matrix,
            Description: desc));
    }

    private static (MeshData AlignedMesh, DatumAlignmentResult Result) AlignDatum321(
        MeshData mesh,
        CancellationToken cancellationToken)
    {
        double totalArea = ComputeTotalArea(mesh);
        double diag = mesh.Diagonal;
        if (mesh.TriangleCount < 4 || !double.IsFinite(totalArea) || totalArea <= 1e-18 || !double.IsFinite(diag) || diag <= 1e-12)
        {
            return AlignPca(mesh, AlignmentMode.Datum321, fellBackFromDatum: true,
                fallbackReason: "degenerate or tiny mesh", cancellationToken);
        }

        double tol = Math.Clamp(2e-4 * diag, 1e-6, 0.5);
        List<ClassifiedRegion> regions;
        try
        {
            regions = PrimitiveClassifier.Classify(mesh, PrimitiveClassifier.Options.Default(tol), cancellationToken);
        }
        catch (OperationCanceledException)
        {
            throw;
        }
        catch (Exception ex)
        {
            return AlignPca(mesh, AlignmentMode.Datum321, fellBackFromDatum: true,
                fallbackReason: $"primitive classification failed: {ex.Message}", cancellationToken);
        }

        cancellationToken.ThrowIfCancellationRequested();

        var planeCandidates = BuildPlaneDatumCandidates(mesh, regions, tol, diag);
        if (planeCandidates.Count == 0 || planeCandidates[0].Area < MinPrimaryPlaneAreaShare * totalArea)
        {
            double bestSharePct = planeCandidates.Count > 0 ? planeCandidates[0].Area / totalArea * 100.0 : 0.0;
            return AlignPca(mesh, AlignmentMode.Datum321, fellBackFromDatum: true,
                fallbackReason: string.Format(
                    CultureInfo.InvariantCulture,
                    "largest planar datum covers {0:F1}% of mesh area (< 5.0% threshold)",
                    bestSharePct),
                cancellationToken);
        }

        ComputeAreaWeightedCentroidAndCovariance(mesh, out var meshCentroid, out _, out _, out _, out _, out _, out _);

        // Gather cylindrical and conical axis features (ordered by area descending).
        var axisFeatures = BuildAxisFeatureCandidates(mesh, regions);

        // --- Primary datum (3 DOF): largest planar datum -> +Z with plane at Z = 0 ---
        var primaryPlane = SelectPrimaryPlane(planeCandidates, axisFeatures);
        Vec3 zAxis = primaryPlane.Normal.Normalized();

        // Orient +Z toward the part bulk so a part resting on its primary plane extends into Z >= 0.
        double bulkSigned = Vec3.Dot(meshCentroid - primaryPlane.Point, zAxis);
        if (bulkSigned < -1e-9 * diag)
        {
            zAxis = -zAxis;
        }
        else if (Math.Abs(bulkSigned) <= 1e-9 * diag)
        {
            // Symmetric mid-plane fallback: orient inward opposite to outward face normal or canonical sign.
            if (primaryPlane.OutwardNormal.Length > 0.5 && Vec3.Dot(primaryPlane.OutwardNormal, zAxis) > 0)
                zAxis = -zAxis;
            else
                zAxis = CanonicalAxisSign(zAxis);
        }

        // --- Secondary datum (2 DOF): +X orthogonal to zAxis ---
        string secondaryDesc;
        Vec3 xRaw;

        var orthoAxisFeature = axisFeatures.FirstOrDefault(f => Math.Abs(Vec3.Dot(f.Axis, zAxis)) < SecondaryOrthoMaxAbsDot);
        if (orthoAxisFeature is not null)
        {
            xRaw = ProjectOrthogonal(orthoAxisFeature.Axis, zAxis);
            xRaw = DisambiguateAxisSign(mesh, meshCentroid, xRaw);
            secondaryDesc = $"secondary {orthoAxisFeature.Kind} axis -> +X";
        }
        else
        {
            PlaneDatumCandidate? secondaryPlane = null;
            foreach (var cand in planeCandidates)
            {
                if (ReferenceEquals(cand, primaryPlane)) continue;
                if (Math.Abs(Vec3.Dot(cand.Normal, zAxis)) < SecondaryOrthoMaxAbsDot)
                {
                    secondaryPlane = cand;
                    break;
                }
            }

            if (secondaryPlane is not null)
            {
                var sn = secondaryPlane.Normal;
                if (Vec3.Dot(meshCentroid - secondaryPlane.Point, sn) < -1e-9 * diag)
                    sn = -sn;
                xRaw = ProjectOrthogonal(sn, zAxis);
                secondaryDesc = "secondary planar datum -> +X";
            }
            else
            {
                xRaw = ComputeProjectedPrincipalAxis(mesh, meshCentroid, zAxis);
                xRaw = DisambiguateAxisSign(mesh, meshCentroid, xRaw);
                secondaryDesc = "projected XY principal axis -> +X";
            }
        }

        // Build strictly rigid right-handed orthonormal frame (xAxis, yAxis, zAxis) with zAxis exact.
        var (xAxis, yAxis, zFixed) = BuildRightHandedFrameFromZX(zAxis, xRaw);
        zAxis = zFixed;

        // --- Tertiary datum (1 DOF / origin): always locked onto primary plane Z = 0 ---
        string tertiaryDesc;
        Vec3 origin;

        var parallelBore = axisFeatures.FirstOrDefault(f => Math.Abs(Vec3.Dot(f.Axis, zAxis)) > BoreParallelMinAbsDot);
        if (parallelBore is not null)
        {
            // Intersect bore/cylinder/cone axis line with primary datum plane Dot(P - p0, zAxis) = 0.
            double denom = Vec3.Dot(parallelBore.Axis, zAxis);
            double t = Vec3.Dot(primaryPlane.Point - parallelBore.AxisPoint, zAxis) / denom;
            origin = parallelBore.AxisPoint + parallelBore.Axis * t;
            tertiaryDesc = $"primary {parallelBore.Kind} bore center on Z=0 -> (0,0,0)";
        }
        else if (axisFeatures.Count > 0)
        {
            // Project primary cylinder/cone axis center orthogonally onto primary datum plane Z = 0.
            var feat = axisFeatures[0];
            double dz = Vec3.Dot(feat.AxisPoint - primaryPlane.Point, zAxis);
            origin = feat.AxisPoint - zAxis * dz;
            tertiaryDesc = $"primary {feat.Kind} axis projected to Z=0 -> (0,0,0)";
        }
        else
        {
            // Bounding datum corner (minX, minY, 0) on the primary plane -> (0, 0, 0).
            // Walk only finite vertices referenced by triangles so unreferenced or non-finite vertices cannot corrupt origin.
            double minX = double.PositiveInfinity;
            double minY = double.PositiveInfinity;
            var verts = mesh.Vertices;
            var indices = mesh.Indices;
            for (int i = 0; i < indices.Length; i++)
            {
                int vi = indices[i];
                if ((uint)vi >= (uint)verts.Length) continue;
                var v = verts[vi];
                if (!v.IsFinite) continue;
                double px = Vec3.Dot(v, xAxis);
                double py = Vec3.Dot(v, yAxis);
                if (px < minX) minX = px;
                if (py < minY) minY = py;
            }
            if (!double.IsFinite(minX) || !double.IsFinite(minY))
            {
                minX = Vec3.Dot(meshCentroid, xAxis);
                minY = Vec3.Dot(meshCentroid, yAxis);
            }
            double planeZ = Vec3.Dot(primaryPlane.Point, zAxis);
            origin = xAxis * minX + yAxis * minY + zAxis * planeZ;
            tertiaryDesc = "bounding datum corner (minX, minY, 0) -> (0,0,0)";
        }

        var matrix = BuildRigidMatrix(xAxis, yAxis, zAxis, origin);
        var aligned = ApplyMatrix(mesh, matrix);

        double primaryPct = primaryPlane.Area / totalArea * 100.0;
        string desc = string.Format(
            CultureInfo.InvariantCulture,
            "3-2-1 datum alignment: primary plane ({0:F1}% area) -> +Z at Z=0, {1}, {2}.",
            primaryPct,
            secondaryDesc,
            tertiaryDesc);

        return (aligned, new DatumAlignmentResult(
            RequestedMode: AlignmentMode.Datum321,
            AppliedMode: AlignmentMode.Datum321,
            FellBackToPca: false,
            Matrix4x4: matrix,
            Description: desc));
    }

    private static List<PlaneDatumCandidate> BuildPlaneDatumCandidates(
        MeshData mesh,
        List<ClassifiedRegion> regions,
        double tol,
        double diag)
    {
        double coplanarDistTol = Math.Max(tol * 2.0, 1e-4 * diag);
        var groups = new List<(Vec3 WeightedPt, Vec3 Normal, Vec3 WeightedOutward, double Area, int Tris)>();

        foreach (var r in regions)
        {
            if (r.Primitive is not PlanePrimitive plane || r.Area <= 1e-18)
                continue;

            var pn = plane.Normal.Normalized();
            if (pn.Length < 0.5) continue;

            var regionPt = RegionAreaCentroid(mesh, r.Triangles);
            var outward = r.AverageNormal.Length > 0.5 ? r.AverageNormal.Normalized() : pn;

            int match = -1;
            for (int i = 0; i < groups.Count; i++)
            {
                var g = groups[i];
                var gPt = g.WeightedPt / g.Area;
                if (Math.Abs(Vec3.Dot(g.Normal, pn)) > 0.999 &&
                    Vec3.Dot(g.WeightedOutward.Normalized(), outward) > 0.99 &&
                    Math.Abs(Vec3.Dot(regionPt - gPt, g.Normal)) <= coplanarDistTol)
                {
                    match = i;
                    break;
                }
            }

            if (match < 0)
            {
                groups.Add((regionPt * r.Area, pn, outward * r.Area, r.Area, r.Triangles.Length));
            }
            else
            {
                var g = groups[match];
                groups[match] = (
                    g.WeightedPt + regionPt * r.Area,
                    g.Normal,
                    g.WeightedOutward + outward * r.Area,
                    g.Area + r.Area,
                    g.Tris + r.Triangles.Length);
            }
        }

        var result = new List<PlaneDatumCandidate>(groups.Count);
        foreach (var g in groups)
        {
            result.Add(new PlaneDatumCandidate(
                Point: g.WeightedPt / g.Area,
                Normal: g.Normal.Normalized(),
                OutwardNormal: g.WeightedOutward.Normalized(),
                Area: g.Area,
                TriangleCount: g.Tris));
        }

        result.Sort((a, b) =>
        {
            double maxA = Math.Max(a.Area, b.Area);
            if (maxA > 0 && Math.Abs(a.Area - b.Area) > 1e-4 * maxA)
                return b.Area.CompareTo(a.Area);
            return CompareCanonicalDirection(a.OutwardNormal, b.OutwardNormal);
        });

        return result;
    }

    private static PlaneDatumCandidate SelectPrimaryPlane(
        List<PlaneDatumCandidate> planes,
        List<AxisFeatureCandidate> axisFeatures)
    {
        var best = planes[0];
        if (planes.Count == 1 || axisFeatures.Count == 0)
            return best;

        // If another plane is virtually tied in area with the largest plane (within 1%), prefer one
        // perpendicular to the primary bore/cylinder axis so flat bore end faces win over side walls.
        var mainAxis = axisFeatures[0].Axis;
        foreach (var cand in planes)
        {
            if (cand.Area < best.Area * 0.99) break;
            if (Math.Abs(Vec3.Dot(cand.Normal, mainAxis)) > BoreParallelMinAbsDot &&
                Math.Abs(Vec3.Dot(best.Normal, mainAxis)) <= BoreParallelMinAbsDot)
            {
                return cand;
            }
        }
        return best;
    }

    private static List<AxisFeatureCandidate> BuildAxisFeatureCandidates(
        MeshData mesh,
        List<ClassifiedRegion> regions)
    {
        var list = new List<AxisFeatureCandidate>();
        foreach (var r in regions)
        {
            if (r.Area <= 1e-18) continue;

            if (r.Primitive is CylinderPrimitive cyl)
            {
                var axis = cyl.Axis.Normalized();
                if (axis.Length < 0.5) continue;
                var cent = RegionAreaCentroid(mesh, r.Triangles);
                // Project region centroid onto cylinder axis so the anchor sits cleanly inside the feature.
                var anchor = cyl.PointOnAxis + axis * Vec3.Dot(cent - cyl.PointOnAxis, axis);
                list.Add(new AxisFeatureCandidate("cylinder", anchor, axis, r.Area));
            }
            else if (r.Primitive is ConePrimitive cone)
            {
                var axis = cone.Axis.Normalized();
                if (axis.Length < 0.5) continue;
                var cent = RegionAreaCentroid(mesh, r.Triangles);
                var anchor = cone.Apex + axis * Vec3.Dot(cent - cone.Apex, axis);
                list.Add(new AxisFeatureCandidate("cone", anchor, axis, r.Area));
            }
        }

        list.Sort((a, b) =>
        {
            double maxA = Math.Max(a.Area, b.Area);
            if (maxA > 0 && Math.Abs(a.Area - b.Area) > 1e-4 * maxA)
                return b.Area.CompareTo(a.Area);
            return CompareCanonicalDirection(a.Axis, b.Axis);
        });

        return list;
    }

    private static bool TryGetFiniteTriangle(
        MeshData mesh,
        int t,
        out Vec3 a,
        out Vec3 b,
        out Vec3 c,
        out double area)
    {
        a = b = c = Vec3.Zero;
        area = 0.0;
        var indices = mesh.Indices;
        var verts = mesh.Vertices;
        int baseIdx = t * 3;
        if ((uint)(baseIdx + 2) >= (uint)indices.Length)
            return false;

        int ia = indices[baseIdx];
        int ib = indices[baseIdx + 1];
        int ic = indices[baseIdx + 2];
        if ((uint)ia >= (uint)verts.Length ||
            (uint)ib >= (uint)verts.Length ||
            (uint)ic >= (uint)verts.Length)
            return false;

        a = verts[ia];
        b = verts[ib];
        c = verts[ic];
        if (!a.IsFinite || !b.IsFinite || !c.IsFinite)
            return false;

        area = Vec3.Cross(b - a, c - a).Length * 0.5;
        return double.IsFinite(area);
    }

    private static Vec3 ComputeProjectedPrincipalAxis(MeshData mesh, Vec3 centroid, Vec3 zAxis)
    {
        var (u0, v0) = Fitters.Basis(zAxis);
        if (!centroid.IsFinite)
            return u0;

        double suu = 0, suv = 0, svv = 0;

        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            if (!TryGetFiniteTriangle(mesh, t, out var a, out var b, out var c, out double area) || area <= 1e-18)
                continue;
            var m = (a + b + c) / 3.0 - centroid;
            double u = Vec3.Dot(m, u0);
            double v = Vec3.Dot(m, v0);
            double auu = area * u * u;
            double auv = area * u * v;
            double avv = area * v * v;
            if (!double.IsFinite(auu) || !double.IsFinite(auv) || !double.IsFinite(avv))
                continue;
            suu += auu;
            suv += auv;
            svv += avv;
        }

        if (!double.IsFinite(suu) || !double.IsFinite(suv) || !double.IsFinite(svv) || suu + svv <= 1e-18)
            return u0;

        // Major eigenvector of 2x2 symmetric matrix [[suu, suv], [suv, svv]].
        double diff = suu - svv;
        if (Math.Abs(suv) <= 1e-15 * (suu + svv) && Math.Abs(diff) <= 1e-15 * (suu + svv))
            return u0;

        double angle = 0.5 * Math.Atan2(2.0 * suv, diff);
        return (u0 * Math.Cos(angle) + v0 * Math.Sin(angle)).Normalized();
    }

    private static (Vec3 X, Vec3 Y, Vec3 Z) BuildRightHandedFrameFromXY(Vec3 xRaw, Vec3 yRaw)
    {
        var x = xRaw.Length > 1e-12 ? xRaw.Normalized() : new Vec3(1, 0, 0);
        var yProj = yRaw - x * Vec3.Dot(yRaw, x);
        if (yProj.Length < 1e-9)
        {
            var helper = Math.Abs(x.Z) < 0.9 ? new Vec3(0, 0, 1) : new Vec3(0, 1, 0);
            yProj = Vec3.Cross(helper, x);
        }
        var y = yProj.Normalized();
        var z = Vec3.Cross(x, y).Normalized();
        y = Vec3.Cross(z, x).Normalized();
        return (x, y, z);
    }

    private static (Vec3 X, Vec3 Y, Vec3 Z) BuildRightHandedFrameFromZX(Vec3 zRaw, Vec3 xRaw)
    {
        var z = zRaw.Length > 1e-12 ? zRaw.Normalized() : new Vec3(0, 0, 1);
        var xProj = ProjectOrthogonal(xRaw, z);
        if (xProj.Length < 1e-9)
        {
            var helper = Math.Abs(z.X) < 0.9 ? new Vec3(1, 0, 0) : new Vec3(0, 1, 0);
            xProj = ProjectOrthogonal(helper, z);
        }
        var x = xProj.Normalized();
        var y = Vec3.Cross(z, x).Normalized();
        x = Vec3.Cross(y, z).Normalized();
        return (x, y, z);
    }

    private static Vec3 ProjectOrthogonal(Vec3 v, Vec3 unitNormal)
    {
        var proj = v - unitNormal * Vec3.Dot(v, unitNormal);
        return proj.Length > 1e-12 ? proj.Normalized() : Vec3.Zero;
    }

    private static double[] BuildRigidMatrix(Vec3 xAxis, Vec3 yAxis, Vec3 zAxis, Vec3 origin)
    {
        // Row-major rigid transform mapping p -> (Dot(xAxis, p - origin), Dot(yAxis, p - origin), Dot(zAxis, p - origin)).
        double tx = -Vec3.Dot(xAxis, origin);
        double ty = -Vec3.Dot(yAxis, origin);
        double tz = -Vec3.Dot(zAxis, origin);

        return new[]
        {
            xAxis.X, xAxis.Y, xAxis.Z, tx,
            yAxis.X, yAxis.Y, yAxis.Z, ty,
            zAxis.X, zAxis.Y, zAxis.Z, tz,
            0.0,     0.0,     0.0,     1.0
        };
    }

    private static double[] IdentityMatrix() => new[]
    {
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0
    };

    private static void ComputeAreaWeightedCentroidAndCovariance(
        MeshData mesh,
        out Vec3 centroid,
        out double cxx, out double cxy, out double cxz,
        out double cyy, out double cyz, out double czz)
    {
        double totalArea = 0.0;
        var sumCentroid = Vec3.Zero;

        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            if (!TryGetFiniteTriangle(mesh, t, out var a, out var b, out var c, out double area) || area <= 1e-18)
                continue;
            totalArea += area;
            sumCentroid += ((a + b + c) / 3.0) * area;
        }

        if (totalArea > 1e-18)
        {
            centroid = sumCentroid / totalArea;
            cxx = cxy = cxz = cyy = cyz = czz = 0.0;

            for (int t = 0; t < mesh.TriangleCount; t++)
            {
                if (!TryGetFiniteTriangle(mesh, t, out var a, out var b, out var c, out double area) || area <= 1e-18)
                    continue;

                var pa = a - centroid;
                var pb = b - centroid;
                var pc = c - centroid;
                var pm = (pa + pb + pc) / 3.0;
                double w = area / 12.0;

                cxx += w * (pa.X * pa.X + pb.X * pb.X + pc.X * pc.X + 9.0 * pm.X * pm.X);
                cxy += w * (pa.X * pa.Y + pb.X * pb.Y + pc.X * pc.Y + 9.0 * pm.X * pm.Y);
                cxz += w * (pa.X * pa.Z + pb.X * pb.Z + pc.X * pc.Z + 9.0 * pm.X * pm.Z);
                cyy += w * (pa.Y * pa.Y + pb.Y * pb.Y + pc.Y * pc.Y + 9.0 * pm.Y * pm.Y);
                cyz += w * (pa.Y * pa.Z + pb.Y * pb.Z + pc.Y * pc.Z + 9.0 * pm.Y * pm.Z);
                czz += w * (pa.Z * pa.Z + pb.Z * pb.Z + pc.Z * pc.Z + 9.0 * pm.Z * pm.Z);
            }
            return;
        }

        // Degenerate zero-area mesh fallback: plain finite vertex covariance.
        var finiteSum = Vec3.Zero;
        int finiteCount = 0;
        for (int i = 0; i < mesh.Vertices.Length; i++)
        {
            var v = mesh.Vertices[i];
            if (!v.IsFinite) continue;
            finiteSum += v;
            finiteCount++;
        }
        if (finiteCount == 0)
        {
            centroid = new Vec3(double.NaN, double.NaN, double.NaN);
            cxx = cxy = cxz = cyy = cyz = czz = double.NaN;
            return;
        }
        centroid = finiteSum / finiteCount;
        cxx = cxy = cxz = cyy = cyz = czz = 0.0;
        for (int i = 0; i < mesh.Vertices.Length; i++)
        {
            var v = mesh.Vertices[i];
            if (!v.IsFinite) continue;
            var d = v - centroid;
            cxx += d.X * d.X; cxy += d.X * d.Y; cxz += d.X * d.Z;
            cyy += d.Y * d.Y; cyz += d.Y * d.Z; czz += d.Z * d.Z;
        }
    }

    private static double ComputeTotalArea(MeshData mesh)
    {
        double total = 0.0;
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            if (!TryGetFiniteTriangle(mesh, t, out _, out _, out _, out double area) || area <= 0.0)
                continue;
            total += area;
        }
        return total;
    }

    private static Vec3 RegionAreaCentroid(MeshData mesh, int[] triangles)
    {
        double total = 0.0;
        var sum = Vec3.Zero;
        Vec3? firstFiniteCentroid = null;
        int triCount = mesh.TriangleCount;
        for (int i = 0; i < triangles.Length; i++)
        {
            int t = triangles[i];
            if ((uint)t >= (uint)triCount) continue;
            if (!TryGetFiniteTriangle(mesh, t, out var a, out var b, out var c, out double area))
                continue;
            var cent = (a + b + c) / 3.0;
            firstFiniteCentroid ??= cent;
            if (area <= 1e-18) continue;
            total += area;
            sum += cent * area;
        }
        return total > 1e-18 ? sum / total : (firstFiniteCentroid ?? Vec3.Zero);
    }

    private static Vec3 DisambiguateAxisSign(MeshData mesh, Vec3 centroid, Vec3 axis)
    {
        var u = axis.Normalized();
        if (u.Length < 0.5 || !centroid.IsFinite) return new Vec3(1, 0, 0);

        double skew = 0.0;
        double scale = 0.0;
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            if (!TryGetFiniteTriangle(mesh, t, out var a, out var b, out var c, out double area) || area <= 1e-18)
                continue;
            double p = Vec3.Dot((a + b + c) / 3.0 - centroid, u);
            double term = area * p * p * p;
            if (!double.IsFinite(term)) continue;
            skew += term;
            scale += Math.Abs(term);
        }

        if (double.IsFinite(scale) && double.IsFinite(skew) && scale > 1e-18 && Math.Abs(skew) > 1e-3 * scale)
            return skew >= 0 ? u : -u;

        return CanonicalAxisSign(u);
    }

    private static Vec3 CanonicalAxisSign(Vec3 u)
    {
        double ax = Math.Abs(u.X), ay = Math.Abs(u.Y), az = Math.Abs(u.Z);
        if (ax >= ay && ax >= az) return u.X >= 0 ? u : -u;
        if (ay >= az) return u.Y >= 0 ? u : -u;
        return u.Z >= 0 ? u : -u;
    }

    private static int CompareCanonicalDirection(Vec3 a, Vec3 b)
    {
        int cmp = a.Z.CompareTo(b.Z);
        if (cmp != 0) return cmp;
        cmp = a.Y.CompareTo(b.Y);
        if (cmp != 0) return cmp;
        return a.X.CompareTo(b.X);
    }
}
