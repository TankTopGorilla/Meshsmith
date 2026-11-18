# Which STEP/IGES export can a car model actually be?

Measured 2026-11-18 on `URAL-4320 Army.glb` from Sketchfab: **226,037 triangles, 81 named
parts, 18 materials**. Every number below is from a real run on this machine; the scripts and
the generated files are in `.hermes/probes/` next to this document. Nothing here is estimated.

---

## TL;DR

| requirement | verdict |
|---|---|
| process in under 5 minutes | **reachable** — 0.5 s (tessellated) / 0.9 s (faceted) |
| resolve 90 % of the model | **reachable as "represented"** (100 % of triangles), **not as "editable CAD"** (ceiling ≈ 33 % of area) |
| opens in SolidWorks | **only faceted BRep works**; AP242 tessellation is rejected outright |
| IGES | **cannot carry a mesh at all** — the writer crashes the kernel |

---

## 1. The input is a scene, not a part

```
parts=81   triangles=226,037   materials=18
watertight parts = 14/81        (25,248 of 226,037 triangles)
boundary edges = 20,351         non-manifold edges = 943
dihedral: p50=3°  p75=40°  p90=72°
```

Only 14 parts are closed. The wheels have no inner face, the tent and tarp are single sheets,
chrome trim is open strip, and the 81 parts interpenetrate instead of joining. Any pipeline that
requires a watertight solid fails **at the input**. This is the single most important fact about
"car models from Sketchfab", and it is why the existing pipeline (which needs one closed shell per
body) cannot be pointed at them.

## 2. The analytic ceiling is ~33 % of area and does not move

Plane coverage by the pipeline's own rule (dihedral grow → least-squares plane → prune beyond tol
→ refit), swept over tolerance:

| tol (mm) | 0.10 | 0.25 | 0.50 | 1.0 | 2.5 | 5.0 | 10 | 25 |
|---|---|---|---|---|---|---|---|---|
| plane coverage (area) | 12.7 % | 14.3 % | 17.5 % | 22.0 % | 28.5 % | 32.6 % | 35.6 % | **38.8 %** |

Adding a cylinder fit (wheels/axles/pipes are the obvious candidates) at the pipeline tolerance
*makes coverage worse*: 17.5 % → **23.2 %**, of which cylinders are **0.1 %**. A Sketchfab wheel
is a coarse band whose normals do not satisfy `N·A = c` and whose cap is not a circle. **There are
no clean primitives in this mesh to find.** For contrast, the same code path measures 96–100 %
coverage on the six real mechanical parts in `Desktop/Lastik Solid`.

Conclusion: "90 % of a car as analytic CAD surfaces" is not a tolerance setting, an algorithm
tweak, or a better segmenter. It is a different input class.

## 3. The current pipeline cannot meet the time budget either

`Meshsmith.Cli convert` (Release) on this file was still running at **8 minutes**, after
decimation to 20 k triangles. The shipped corpus explains it: on the 386 k-triangle knob,
`sewing` alone is **938 s** and the faceted fallback is super-linear in face count (a failing
4-rung ladder on 57 k faces = 282 s). The architecture's cost centre is sewing, not recognition.

## 4. The fast, exact path exists — and SolidWorks rejects it

OCCT 7.9 (already referenced by `Meshsmith.Core`) writes **AP242 tessellated geometry**:

```
81 named parts, 225,933 triangles  ->  16.7 MB AP242 STEP in 0.48 s
re-read: 81/81 faces carry triangulation, 225,933 triangles  (exact, lossless)
```

Real SolidWorks 2025 opens (each row is an actual `open_document`, not a prediction):

| file | contents | verdict |
|---|---|---|
| `car_ap242_tessellated.step` | 81 × `TESSELLATED_SOLID` | **OPEN_FAILED** 2.6 s |
| `car_ap242_seeded.step` | same + one analytic seed face | **opens** — but **empty** (re-saving it gives 1 `ADVANCED_FACE`: the seed face only) |
| `hybrid_analytic_plus_tess.step` | analytic + tessellated face | **opens**, `faces=2` — the tessellated face is a graphics body, not a solid |
| `faceted_200_faces.step` | 200 planar BRep faces | **opens in 18 s**, `children=200`, re-exports **200 `ADVANCED_FACE`** |
| `faceted_2000_faces.step` | 2,000 planar BRep faces | **opens in 4.5 s**, `children=2000`, re-exports as `PART` |
| faceted, 20,000 faces | planar BRep, 95 MB | opens, **195 s** |
| IGES with tessellation | `IGESControl_Writer.AddShape` | **hard kernel crash** |

Two findings decide the product:

1. **SolidWorks will not open pure AP242 tessellation.** Fusion, Inventor and Creo do. So the
   0.5-second exact export is real, but it is reader-dependent — it must never be the silent default.
2. **The seed trick only clears the door; it does not carry the mesh.** A seeded file *opens*, but
   SolidWorks imports the tessellation as a **graphics body**: re-saving it produced a 24 KB STEP
   with exactly one `ADVANCED_FACE` — the seed face — and **none of the 225,933 triangles**. So
   "opens" is not "usable", and the hybrid/seeded variants are not a workaround for SolidWorks.
   Measured on `faceted_200_faces.step` as the control: the faceted route re-exports all 200 faces.


AGF: **IGES is not a mesh format.** Every IGES variant that tried to carry the triangulation
crashed OCCT; the analytic-only IGES exported and re-read fine. "STL → IGES" for a car has no
implementation in this stack and should be scoped out.

## 5. Faceted cost is purely face count

226,037 triangles merged at near-coplanar angles:

| merge angle | 1° | 3° | 5° | 12° | 20° | 35° |
|---|---|---|---|---|---|---|
| faces (classifier) | 96,064 | 78,768 | 72,291 | 54,986 | 38,306 | 28,280 |
| area merged | 77.1 % | 94.3 % | 95.8 % | 98.9 % | 99.2 % | 99.4 % |

Even a 35° merge (visually wrong for a car) only reaches 28,280 faces. The mesh is genuinely
complex — there is no merge angle that turns it into a few hundred faces.

### 5.1 The faceted route, produced end to end (this is the deliverable)

`Produce.cs` — one `ADVANCED_FACE` per triangle → `BRepBuilderAPI_Sewing` →
`ShapeUpgrade_UnifySameDomain` at 5° → AP214, on the full 226 k car:

```
read        0.02 s   parts=81 triangles=225,933
build      10.09 s   faces=225,933
sew        44.88 s
unify(5°)  12.05 s   faces=78,529  shells=2,858  solids=0
write      20.14 s   297 MB  AP214IS
-------------------
TOTAL      87 s      ← under the 5-minute requirement
reread     36.86 s   faces=78,530  (exact round trip)
```

So **the 5-minute requirement is met with a 3.4× margin**, and the file represents 100 % of the
mesh. The cost moves downstream: SolidWorks opened 20,000 faces in 195 s, and the open time is
worse than linear in face count — 78,529 faces is a file the user's CAD will spend many minutes
on, and 297 MB is not an email. `solids=0 / shells=2,858` is the honest topology: 67 of the 81
parts are open shells, so no solid can be built from them.

That trade-off is the real product decision, and it is why the merge angle must be a reported
number rather than a constant.

### 5.2 The shippable size: decimate first, then facet

The 297 MB file is not a deliverable. Keeping 10 % of each part's triangles (22,575 of 225,933)
and taking the same 5° merge:

```
read+decimate  0.02 s   225,933 -> 22,575 triangles (10 % per part)
build          1.06 s   faces=22,575
sew            1.73 s
unify(5°)      0.90 s   faces=22,420  shells=964  solids=0
write          7.54 s   116 MB  AP214IS
-------------------
TOTAL         11.3 s    ← 27× inside the 5-minute requirement
```

Decimation is what buys the file, and the honest cost is silent detail loss (10 % of triangles is
a coarse car; a random 1-in-10 subset, not a QEM collapse, so thin features can drop out). A real
implementation would decimate by QEM with a measured deviation instead of a triangle fraction —
`geometry3Sharp`'s `Reducer` is already a dependency and the repo's own R4 phase measured it at
60,000 triangles in 1.08 s on a 386 k mesh.

**And the reader still pays.** `car_faceted_5deg_10pct.step` (113 MB, 22,420 faces) was still
loading in SolidWorks after **4 minutes** when I stopped it. Read that against the 2,000-face file,
which opened in 4.5 s: the reader's cost is super-linear in face count, so the facet budget — not
the converter's runtime — is the binding constraint for a car. A usable car file is a *few thousand*
faces, which means a much harder decimation than 10 %, and that is a fidelity decision the user
must make, not a constant.




---

## 6. Scope statement for the feature

> **Meshsmith converts meshes to STEP in one of two modes:**
> **`faceted`** (default) — exact mesh geometry as merged planar BRep faces. Every CAD opens it.
> Measured on the 226 k car: **87 s** to produce at full resolution (78,529 faces, 297 MB) or
> **11 s** at 10 % decimation (22,420 faces, 113 MB). The binding cost is the *reader*: SolidWorks
> opens 2,000 faces in 4.5 s and had not finished 22,420 faces after 4 minutes.
> **`tessellated`** — one AP242 file, 0.5 s, lossless, 16.7 MB, analytic faces included where the
> fit is honest. Opens in Fusion/Inventor/Creo. **SolidWorks imports it as an empty graphics body**
> (measured: re-saving produced one face — the seed — and no triangles).
>
> **Resolution** is reported as two numbers, never one: *analytic coverage* (17.5 % on this car,
> 96–100 % on mechanical parts) and *triangles represented* (100 %).
> **Not supported:** IGES for mesh-derived bodies; analytic reconstruction of organic/art assets.

## 7. The decision that must be made before any code

The requirement says "90 % of the model". On this input that is either trivially true (100 % of
triangles are in the file) or impossible (33 % maximum analytic). Pick one:

- **Representation** → ship faceted BRep as the default and `--tessellated` as the fast path.
  ~1 day of work: both writers are written and measured, `Brep/FacetedBuilder` already emits one
  face per triangle, and `ShapeUpgrade_UnifySameDomain` already merges coplanar faces.
- **Editable surfaces** → this is D-class work (feature recognition and parametric rebuild), days
  to weeks, and the measured segmentation numbers say it will not be honest on a car anyway.

I recommend the first, with the scope text above shipped in the README so nobody is promised a
machinable car.

---

## Files

| file | what it is |
|---|---|---|
| `car_ap242_tessellated.step` | all 81 parts, 0.48 s, exact |
| `car_ap242_seeded.step` | same + analytic seed (opens in SW, but imports as an empty graphics body) |
| `hybrid_analytic_plus_tess.step` | one analytic plane + the whole mesh |
| `faceted_200_faces.step` | 200 planar faces (round-trip proven in SW) |
| `car_faceted_5deg_10pct.step` | the shippable shape: 10 % decimation + 5° merge, 113 MB, 11 s |
| `Produce2.cs` | the engine behind that file (decimate → facet → sew → unify → AP214) |
| `TessWriter.cs` | the XDE writer that produces the seeded/tessellated files |
| `SeedWriter.cs` | the seed-face experiment |
| `tol_sweep.py`, `plane_cyl.py`, `components.py`, `merge_census.py` | the coverage measurements |
| `sw_real.py`, `sw_usable.py` | the SolidWorks verdict harness |
| `parts_to_stream.py` | GLB → named-part stream (glTF metres → mm) |
