using System.Globalization;
using Meshsmith.Core.Fit;
using Meshsmith.Core.Geometry;
using Meshsmith.Core.Mesh;
using Meshsmith.Core.Pipeline;
using Meshsmith.Core.Report;

namespace Meshsmith.Core.Freeform;

/// <summary>
/// Fast deterministic 3-way Auto v2 classifier backing <see cref="ConversionMode.Auto"/>.
/// Uses <see cref="MeshDnaProfiler"/> to route meshes cleanly across:
/// <list type="bullet">
///   <item><see cref="ConversionMode.Prismatic"/> (clean CAD or scan-aware noisy mechanical parts),</item>
///   <item><see cref="ConversionMode.Hybrid"/> (mixed structural analytic primitives + smooth organic/cast transitions),</item>
///   <item><see cref="ConversionMode.Freeform"/> (organic doubly-curved surfaces and thin-wall automotive shells).</item>
/// </list>
/// </summary>
public static class MeshModeClassifier
{
    public sealed record Classification(
        ConversionMode Mode,
        double FlatEdgeShare,
        double DoublyCurvedSmoothVertexShare,
        double OpenEdgeRatio,
        string Reason,
        double CoplanarEdgeShare = 0.0,
        bool LooksCadTessellated = false,
        List<ClassifiedRegion>? PreclassifiedRegions = null,
        double PreclassifiedTolerance = 0.0,
        bool ScanAware = false,
        MeshDnaProfile? Profile = null);

    public static Classification Classify(
        MeshData mesh,
        CancellationToken cancellationToken = default,
        double? toleranceOverride = null)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        cancellationToken.ThrowIfCancellationRequested();

        var profile = MeshDnaProfiler.Profile(mesh, cancellationToken);

        // 1. Low-poly CAD fast path
        if (mesh.TriangleCount < 200 || mesh.Vertices.Length < 100)
        {
            return new Classification(
                ConversionMode.Prismatic,
                profile.FlatEdgeShare,
                profile.DoublyCurvedSmoothShare,
                profile.OpenEdgeRatio,
                $"Auto selected Prismatic ({mesh.TriangleCount} triangles is a low-poly CAD mesh)",
                profile.CoplanarEdgeShare,
                profile.LooksCadTessellated,
                PreclassifiedRegions: null,
                PreclassifiedTolerance: 0.0,
                ScanAware: profile.IsNoisyScan,
                Profile: profile);
        }

        double flatShare = profile.FlatEdgeShare;
        double doublyCurvedShare = profile.DoublyCurvedSmoothShare;
        double openRatio = profile.OpenEdgeRatio;
        double coplanarEdgeShare = profile.CoplanarEdgeShare;
        bool looksCadTessellated = profile.LooksCadTessellated;
        double analyticShare = profile.EstimatedAnalyticShare;
        bool scanAware = profile.IsNoisyScan;

        // 2. Closed clean doubly-curved CAD pre-check: detects exact spheres, exact tori, and
        //    composite analytic CAD models (e.g. filleted barbed fittings) while populating
        //    PreclassifiedRegions so ConversionPipeline can reuse the segmentation directly.
        bool isDoublyCurvedNonFlat = doublyCurvedShare >= 0.10 && flatShare < 0.48;
        if (!scanAware && isDoublyCurvedNonFlat && openRatio < 0.005 && mesh.TriangleCount <= 25_000)
        {
            if (TryDetectAnalyticMechanicalMesh(
                    mesh, coplanarEdgeShare, looksCadTessellated, doublyCurvedShare, analyticShare,
                    toleranceOverride, cancellationToken,
                    out string analyticReason, out var preclassified, out double preclassifiedTol))
            {
                return new Classification(
                    ConversionMode.Prismatic,
                    flatShare, doublyCurvedShare, openRatio,
                    $"Auto selected Prismatic ({analyticReason})",
                    coplanarEdgeShare, looksCadTessellated,
                    preclassified, preclassifiedTol,
                    ScanAware: false,
                    Profile: profile);
            }
        }

        // 3. Prismatic routing (clean CAD or scan-aware noisy mechanical scan):
        //    - High-analytic parts (>= 78% planes/cylinders/cones/spheres/tori)
        //    - Clean CAD tessellation (>= 55% analytic without substantial organic doubly-curved skin)
        //    - Developable prismatic closed shells (flat >= 48% without strong organic curvature,
        //      or doubly-curved < 10% and closed, and not a noisy scan / thin-wall bumper)
        bool highAnalytic = analyticShare >= 0.78 && !profile.IsThinWallCandidate;
        bool cleanCadPrismatic = looksCadTessellated && !scanAware &&
                                 analyticShare >= 0.55 && doublyCurvedShare < 0.35;
        bool developablePrismatic = !scanAware && !profile.IsThinWallCandidate && openRatio < 0.005 &&
                                    (analyticShare >= 0.50 || looksCadTessellated) &&
                                    ((flatShare >= 0.48 && doublyCurvedShare < 0.15) ||
                                     doublyCurvedShare < 0.10);

        if (highAnalytic || cleanCadPrismatic || developablePrismatic)
        {
            string tag = scanAware ? "scan-aware Prismatic" : "Prismatic";
            return new Classification(
                ConversionMode.Prismatic,
                flatShare, doublyCurvedShare, openRatio,
                string.Create(CultureInfo.InvariantCulture,
                    $"Auto selected {tag} (analytic={analyticShare * 100:0.0}%, flat={flatShare * 100:0.0}%, coplanar={coplanarEdgeShare * 100:0.0}%, doubly-curved={doublyCurvedShare * 100:0.0}%, noise={profile.EstimatedNoiseMm:0.####}mm)"),
                coplanarEdgeShare, looksCadTessellated,
                PreclassifiedRegions: null,
                PreclassifiedTolerance: 0.0,
                ScanAware: scanAware,
                Profile: profile);
        }

        // 4. Hybrid routing: mixed structural analytic primitives (18% <= analytic < 78%) alongside
        //    genuine smooth organic / cast transitions, excluding thin-wall automotive bumper shells.
        bool isHybrid = !profile.IsThinWallCandidate &&
                        analyticShare >= 0.18 &&
                        analyticShare < 0.78 &&
                        (doublyCurvedShare >= 0.10 || (1.0 - analyticShare) >= 0.22);

        if (isHybrid)
        {
            return new Classification(
                ConversionMode.Hybrid,
                flatShare, doublyCurvedShare, openRatio,
                string.Create(CultureInfo.InvariantCulture,
                    $"Auto selected Hybrid (analytic={analyticShare * 100:0.0}%, doubly-curved={doublyCurvedShare * 100:0.0}%, flat={flatShare * 100:0.0}%, noisy={scanAware})"),
                coplanarEdgeShare, looksCadTessellated,
                PreclassifiedRegions: null,
                PreclassifiedTolerance: 0.0,
                ScanAware: scanAware,
                Profile: profile);
        }

        // 5. Freeform routing: organic doubly-curved shells, thin-wall automotive bumpers (S13/MR2),
        //    and large open non-analytic scans.
        return new Classification(
            ConversionMode.Freeform,
            flatShare, doublyCurvedShare, openRatio,
            string.Create(CultureInfo.InvariantCulture,
                $"Auto selected Freeform NURBS (analytic={analyticShare * 100:0.0}%, doubly-curved={doublyCurvedShare * 100:0.0}%, flat={flatShare * 100:0.0}%, coplanar={coplanarEdgeShare * 100:0.0}%, open={openRatio * 100:0.0}%, thinWall={profile.IsThinWallCandidate})"),
            coplanarEdgeShare, looksCadTessellated,
            PreclassifiedRegions: null,
            PreclassifiedTolerance: 0.0,
            ScanAware: scanAware,
            Profile: profile);
    }

    /// <summary>Fast analytic pre-check: detects exact spheres, tori, and composite analytic
    /// mechanical CAD models (including parts with small conical/filleted rings) before handing
    /// a closed doubly-curved mesh off to Hybrid or Freeform NURBS.</summary>
    private static bool TryDetectAnalyticMechanicalMesh(
        MeshData mesh,
        double coplanarEdgeShare,
        bool looksCadTessellated,
        double doublyCurvedSmoothShare,
        double estimatedAnalyticShare,
        double? toleranceOverride,
        CancellationToken cancellationToken,
        out string reason,
        out List<ClassifiedRegion>? preclassifiedRegions,
        out double preclassifiedTolerance)
    {
        reason = "";
        preclassifiedRegions = null;
        preclassifiedTolerance = 0.0;

        cancellationToken.ThrowIfCancellationRequested();
        double diag = mesh.Diagonal;
        if (diag <= 1e-9) return false;
        double tol = toleranceOverride ?? Math.Clamp(2e-4 * diag, 1e-7, 0.5);

        // 1. Single exact analytic sphere
        var sphere = Fitters.FitSphere(mesh.Vertices, tol, diag);
        if (sphere is not null && sphere.Radius >= 0.05 * diag && sphere.FitMax <= tol)
        {
            reason = string.Create(CultureInfo.InvariantCulture,
                $"analytic sphere R={sphere.Radius:0.##} mm");
            return true;
        }

        // 2. Single exact analytic torus (area-weighted vertex normals have slight discrete sagitta
        // tilt on coarse minor rings, so allow up to 0.1% of diagonal while still rejecting organic scans)
        var vNormals = ComputeVertexNormals(mesh);
        double torusTol = Math.Max(tol * 3.0, 0.001 * diag);
        var torus = Fitters.FitTorus(mesh.Vertices, vNormals, torusTol, diag);
        if (torus is not null && torus.FitMax <= torusTol)
        {
            reason = string.Create(CultureInfo.InvariantCulture,
                $"analytic torus R={torus.MajorRadius:0.##}/r={torus.MinorRadius:0.##} mm");
            return true;
        }

        // 3. Composite analytic mechanical part (e.g., planes/cylinders/cones + small conical or
        //    toroidal fillet rings). Only invoke PrimitiveClassifier when CAD tessellation or
        //    profiler analytic share suggests a plausible prismatic mechanical candidate.
        if (!looksCadTessellated && estimatedAnalyticShare < 0.55)
            return false;

        int maxCompositeTris = looksCadTessellated ? 25_000 : 15_000;
        if (mesh.TriangleCount <= maxCompositeTris)
        {
            var regions = PrimitiveClassifier.Classify(mesh, new PrimitiveClassifier.Options(tol, 12, 3), cancellationToken);
            int usableAnalyticTris = 0;
            double usableAnalyticArea = 0.0;
            int analyticTris = 0;
            double totalArea = 0.0;
            double analyticArea = 0.0;

            foreach (var r in regions)
            {
                totalArea += r.Area;
                if (r.Primitive is not FacetedPrimitive)
                {
                    analyticTris += r.Triangles.Length;
                    analyticArea += r.Area;
                    if (r.Triangles.Length >= 16 || (r.Primitive is PlanePrimitive && r.Triangles.Length >= 2))
                    {
                        usableAnalyticTris += r.Triangles.Length;
                        usableAnalyticArea += r.Area;
                    }
                }
            }

            double usableShare = (double)usableAnalyticTris / Math.Max(1, mesh.TriangleCount);
            double usableAreaShare = totalArea > 1e-12 ? usableAnalyticArea / totalArea : 0.0;
            double analyticTriShare = (double)analyticTris / Math.Max(1, mesh.TriangleCount);
            double analyticAreaShare = totalArea > 1e-12 ? analyticArea / totalArea : 0.0;

            bool highAnalytic = usableShare >= 0.78 || usableAreaShare >= 0.78 || analyticAreaShare >= 0.78 ||
                                (looksCadTessellated && estimatedAnalyticShare >= 0.78 &&
                                 (analyticAreaShare >= 0.50 || analyticTriShare >= 0.50));
            bool cadMechanical = looksCadTessellated &&
                                 (analyticAreaShare >= 0.55 || analyticTriShare >= 0.55) &&
                                 doublyCurvedSmoothShare < 0.35;

            if (highAnalytic || cadMechanical)
            {
                preclassifiedRegions = regions;
                preclassifiedTolerance = tol;
                double reportedPct = Math.Max(analyticAreaShare, analyticTriShare) * 100.0;
                reason = string.Create(CultureInfo.InvariantCulture,
                    $"{reportedPct:0.0}% analytic mechanical surfaces (coplanar={coplanarEdgeShare * 100:0.0}%)");
                return true;
            }
        }

        return false;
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
}
