using System.IO;
using System.Text.Json;
using Meshsmith.Core.Report;

namespace Meshsmith.App.ViewModels;

/// <summary>Output faces grouped by surface kind, read back from the pipeline's faces.json.</summary>
public sealed record FaceMix(int Planes, int Cylinders, int Cones, int FacetedTriangles,
                             int Toruses = 0, int Spheres = 0, int Nurbs = 0)
{
    public static readonly FaceMix Empty = new(0, 0, 0, 0);

    // R3 + Freeform + Hybrid: all surface kinds count towards the mix while older faces.json files default to 0.
    public int AnalyticTotal => Planes + Cylinders + Cones + Toruses + Spheres;
    public int Total => AnalyticTotal + Nurbs;
    public bool IsHybridMix => AnalyticTotal > 0 && Nurbs > 0;

    public double PlaneShare => Share(Planes);
    public double CylinderShare => Share(Cylinders);
    public double ConeShare => Share(Cones);
    public double TorusShare => Share(Toruses);
    public double SphereShare => Share(Spheres);
    public double NurbsShare => Share(Nurbs);
    public double AnalyticShare => Share(AnalyticTotal);

    private double Share(int count) => Total == 0 ? 0 : (double)count / Total;

    public static FaceMix FromDocument(FacesDocument? document)
    {
        if (document is null) return Empty;

        int planes = document.Summary.Planes;
        int cylinders = document.Summary.Cylinders;
        int cones = document.Summary.Cones;
        int toruses = document.Summary.Toruses;
        int spheres = document.Summary.Spheres;
        int nurbs = document.Summary.Nurbs;
        int faceted = document.Summary.FacetedTriangles;

        // If a document populated per-face records without pre-aggregating summary counts, derive them cleanly.
        if (planes + cylinders + cones + toruses + spheres + nurbs == 0 && document.Faces.Count > 0)
        {
            foreach (var face in document.Faces)
            {
                switch (face.Category?.ToLowerInvariant())
                {
                    case "plane": planes++; break;
                    case "cylinder": cylinders++; break;
                    case "cone": cones++; break;
                    case "torus": toruses++; break;
                    case "sphere": spheres++; break;
                    case "nurbs":
                    case "bspline":
                    case "blend":
                    case "freeform":
                        nurbs++;
                        break;
                    case "faceted":
                        faceted += Math.Max(1, face.SourceTriangles);
                        break;
                }
            }
        }

        return new FaceMix(planes, cylinders, cones, faceted, toruses, spheres, nurbs);
    }

    public static FaceMix FromFile(string facesJsonPath)
    {
        try
        {
            var document = JsonSerializer.Deserialize<FacesDocument>(File.ReadAllText(facesJsonPath));
            return FromDocument(document);
        }
        catch (Exception)
        {
            // A missing or corrupt faces.json must never take the UI down; the numbers just stay empty.
            return Empty;
        }
    }
}
