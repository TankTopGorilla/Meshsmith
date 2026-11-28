# Meshsmith

An offline **STL → STEP / IGES** converter for mechanical parts. It reads a triangle mesh, finds the
analytic surfaces inside it (planes, cylinders, cones, tori, spheres), trims and sews them into a
solid, and writes an editable STEP AP214 or IGES 5.3 file.

No network, no server, no account. The same input gives the same output, and every export is read back
from disk and checked before the app calls it a success.

![Meshsmith converting pin.stl: 274 triangles become a 4-face valid solid — 2 planes, 1 cylinder, 1 cone, in 0.52 s](docs/images/meshsmith-pin.png)

## Status

- **0.1.6**, Windows desktop app (WPF, .NET 8) with a headless CLI and an isolated conversion worker. Full release history in [CHANGELOG.md](CHANGELOG.md).
- **0.1.6 highlights (measured):**
  - **Analytic delivery & seam quality:** region-junction boundary splitting, reflex-arc wrap repair, and actual 2D wire winding raised `Body11-1` delivered coverage `0.0 → 96.4 %` (`71` faces, valid solid) and lifted the 25-part corpus median to **`95.4 %`** (`23/25` valid, `0` crashes, `38.95 s → 27.69 s`).
  - **Open analytic shells:** salvaged open shells now export honestly as STEP `SHELL_BASED_SURFACE_MODEL` verified by surface area (`OPEN SHELL` in the UI, `--strict-solid` in the CLI to require a closed solid), with automatic faceted fallback if STEP verification fails.
  - **CAD extrusion & speed:** pre-stitched faceted shells (`FacetedBuilder.BuildShells`), coarse-fillet cross-section refit, and un-subdivided CAD wall recovery took a `1,000 mm` 45×45 aluminum sigma profile from **`52.2 s / 1.7 %` delivered** to **`5.8 s / 81.3 %` delivered** (`658` faces, `valid=True`, `artifact=verified`), and converted a `151 k`-triangle part (`Poşet Mandalı`) in `40.4 s` at **`83.8 %`** delivered (`valid=True`).
  - **Crash fix:** `BRepLib.BuildCurves3d` before `ShapeUpgrade_UnifySameDomain` eliminated native `0xC0000005` crashes on split edges (`Body308-1`, `Body374-1`).
- **Opens `.stl`, `.glb`, `.gltf` and `.fbx`** from the file dialog — glTF is metres by spec, so a
  `0.01`-unit cube arrives as **10 mm / 1,000 mm³ exactly** (the unit actually applied is printed in the
  report). FBX declares no usable unit (`UnitScaleFactor=1.0` whatever Blender's unit setting), so the
  app **warns on every FBX read** rather than guessing. Draco/meshopt-compressed glTF and points/lines
  fail with a named message instead of a stack trace.
- `Meshsmith.Core` **223** tests, `Meshsmith.App` **160** tests (383 total, all green).
- **R1.2**, measured through the CLI: IKI KATLI MONT P1 and Part 2 now export **2,024 faces** (was
  2,784) as 8 solids at 96.8 % analytic coverage, `artifact=verified`; `pin.stl` is unchanged at
  4 faces, valid.
- **R1.3**, measured through the CLI: `clamp.stl` now exports **4,444 faces, `valid=True`,
  `artifact=verified`, exit 0** (33.6 % coverage — every clamp body is faceted, so the face count is
  the fallback's). The faceted body was never the problem: its exact 5,076-triangle shell is a valid
  solid, and `ShapeUpgrade_UnifySameDomain` was turning it into an invalid one by merging a coplanar
  jaw region that is not a disc. `SolidBuilder` now verifies the merge and repairs it with
  `ShapeFix_Shell`, keeping the exact facets if that also fails.
- **R3**, measured through the CLI: a synthetic **two-torus** part (2 bodies, 8,192 triangles) now
  classifies **100.0 % as torus** with `faceted=0`, and exports **4 faces, 2 solids, `valid=True`,
  `artifact=verified`** — exact volume 3,553.06 mm³. Tori are fitted *after* cone (a sphere fit
  accepts a cylinder and a cone exactly, so trying it earlier drops `pin.stl` from 100 % to 32.5 %)
  and the sphere fit carries a latitude guard, because two concentric circles are exactly a sphere.
  No real part moved: `pin.stl` 4 faces / 100 %, `clamp.stl` 4,444 / 34.3 %,
  `IKI KATLI MONT P1` 2,024 / 96.8 %, `IKI KATLI MONT` 7,266 / 99.2 %, `ATLAS` 935 / 64.7 %.
- **R3, the honest half:** `clamp.stl`'s 3,372-triangle leftover is **not** a torus, not a sphere and
  not a surface of revolution about *any* axis — the best of 2,000 candidate axes leaves a
  meridional residual of 7.96 mm against a 0.012 mm tolerance (666×), and an unconstrained torus fit
  over 500 axis starts bottoms out at 10.75 mm. Clamp's coverage half of the R1 gate is therefore
  **not reachable** by adding primitives; it needs segmentation work, not a new surface.
- **R2**, measured through the CLI: the leftover region now gets a **second chance** — the residual is
  re-grown at 20°, refitted with exactly the rule the primary seeds use, and split 12/6/3 where the fit
  still fails, behind a 16-triangle floor and a **monotone acceptance rule** (a piece is kept only if
  its fit keeps at least as many triangles as the piece takes from analytic regions), so coverage
  cannot fall. `ATLAS` **64.7 → 79.0 %** (935 faces, `valid=True`, `artifact=verified`, exit 0),
  `clamp.stl` **34.3 → 55.4 %** (4,444 faces, `valid=True`, `artifact=verified`, exit 0), and the
  in-repo witness `fixtures/clamp_body0.stl` **33.9 → 57.9 %**. Nothing else moved: `pin.stl` 4 faces /
  100 %, `IKI KATLI MONT P1` 2,024 / 96.8 %, `IKI KATLI MONT` 7,266 / 99.2 %, the washer fixture
  4 faces / 100 %, the 64×32 two-torus 100 %.
- **R2, the honest half:** **the knob is not recognised by segmentation** — its classifier already
  returns one 369,852-triangle region (96 % of the mesh), and the split ladder only turns that into
  5,091 regions at **40.5 %** "coverage" (154,256 of the 156,522 gained triangles are planes), so it
  needs a primitive-hypothesis segmenter, not a grower. The coarse two-torus fixtures are unchanged at
  **33.3 %** (`24×12`, `48×24`) and **0 %** (`32×16`): `24×12` cannot fit at the pipeline tolerance for a
  tessellation reason, and `48×24` loses a third of each body to a bogus `cone`.
- **R4**, measured through the CLI: `knob.stl` (**386,266 triangles**, which previously died at the 900 s
  timeout) now **converts — `exit 0`, `valid=True`, `artifact=verified`**, 1 solid, `faces=59,849`
  (down from 386,266), volume 9575.456 mm³. Meshes above 200,000 triangles are reduced to 60,000 by
  geometry3Sharp 1.0.324's quadric-error `Reducer` *before* classification (the fits have to see a
  tessellation fine enough to resolve their surfaces — see R3's sagitta finding), then re-repaired so a
  collapse boundary cannot hand the sewer an open shell. The reduction itself is measured at **1.08 s**
  (R4 probe) and moves the surface by **0.228× the fit tolerance** — the measured "detail erased"
  number, printed as `decim=`. Below the threshold the branch never fires, which is why every corpus
  part, `clamp`, `pin` and all fixtures are byte-identical (the corpus table is unchanged).
- **R4, the honest half:** the knob is now **convertible, not analytic** — `coverage=4.5 %`, because
  the analytic sew failed (2,010 free edges) and the exact faceted solid was exported instead, at
  decimated density. Also measured and **not** met: the 10-minute bound. `total=1159.83s`, of which
  `sewing=938s` — re-sewing 60,000 facets is what makes the knob slow now, not recognition
  (`recognising=20.90s`). The decimation itself is not the cost.
- **R6, the answer we did not want: a better segmenter does not fix the knob.** A RANSAC-class
  primitive-hypothesis segmenter was built and passes every synthetic check (100 % per primitive, a
  two-primitive scene split exactly, 60 k triangles in 0.27 s) and ships behind `--segmenter ransac`
  with `flood` still the default. On the real knob it raises coverage only **4.5 % → 6.6 %** while
  making the exported solid **14.7× less accurate** against the source mesh (deviation 0.0058 →
  0.0850 mm) at **+66 %** runtime. That is a net loss, so it is not wired in. The knurled grip's ~95 %
  faceted mass is not a segmentation problem at this density — it needs a freeform/NURBS
  reverse-engineering engine, which is a different product, not another phase.
- **P10a**, measured through the CLI: `.glb`, `.gltf` and `.fbx` now open through one `IMeshReader`
  registry that carries cancellation and byte progress from birth. glTF is metres by spec, so a
  `0.01`-unit cube arrives as **10 mm / 1,000 mm³ exactly**, printed as `units="glTF · metres · ×1000"`;
  TRIANGLES/STRIP/FAN, non-indexed primitives, nested transforms and instances all expand correctly;
  Draco/meshopt glTF and points/lines fail with a **named** message instead of a stack trace. A
  Blender FBX reads its 12 triangles and **warns every time** that `UnitScaleFactor=1.0` is not a
  usable unit — the ambiguity is surfaced, never guessed. STL is untouched: all four fixtures keep
  byte-identical STEP output (masked-timestamp SHA-256 equal before and after the refactor).
- **P6**, measured: the ETA is keyed on **measured stage durations**, not the bar fraction — on Part 1
  the fraction implies 27.7 s left at `sewing` when 82.5 s remain (3.0×), and 133× on the knob, so the
  estimator re-fits on observed stages, smooths over the last three and allows exactly one labelled
  re-baseline for the faceted fallback. Cancel now works **during the read** (token checked every
  4,096 triangles ≈ 0.16 ms of parse), the log rotates to `meshsmith-app.1.log` instead of being
  deleted, `Copy diagnostics` puts a real path on the clipboard with no dialog, and a test reads the
  shipped assemblies' metadata and fails the build if any of them ever references `System.Net`.

## Requirements

- Windows 10 or 11, 64-bit
- .NET 8 Desktop Runtime (the app is framework-dependent)

## Build

```bash
dotnet build Meshsmith.slnx
dotnet test
```

Run the app: `src/Meshsmith.App/bin/Debug/net8.0-windows/Meshsmith.App.exe`
Run the CLI: `src/Meshsmith.Cli/bin/Debug/net8.0-windows7.0/Meshsmith.Cli.exe convert part.stl -o part.step`

The OCCT native payload is copied next to the executables by the build; nothing else needs installing.

## How it works

1. **Read and weld** the STL into a shared-vertex mesh, then repair it (degenerate triangles, exact
   duplicate faces, winding, holes on manifold surfaces). Every change is counted and reported.
2. **Classify** the mesh into regions and fit a primitive to each (plane, cylinder, cone, torus,
   sphere).
3. **Build** trimmed OCCT faces for the regions and **sew** them into a solid. If the analytic body does
   not close, the exact faceted solid is exported instead and the reason is reported.
4. **Write** STEP and IGES, then **read the file back** and compare face count, volume and validity.
   The checked file decides whether the conversion succeeded.
5. On any failure, write a diagnostic bundle (`%TEMP%\meshsmith-diag-*.zip`: error text, model, log
   tail) and show it on the error card.

The conversion runs in a separate worker process, so an OCCT crash cannot take the window down.

## Project layout

```
src/Meshsmith.Core     mesh, fitting, B-Rep building, exporters, verification
src/Meshsmith.App      WPF shell, view models, services
src/Meshsmith.Worker   the child process that owns the pipeline
src/Meshsmith.Cli      headless conversion
tests/                 Core and App test suites
fixtures/              small STL fixtures used by the tests
tools/                 corpus runner and other development scripts
HANDBOOK.md            engineering notes: pipeline, lessons, measurements
```

## Known limits

- The STL is read before the busy state appears; cancelling during that read is not possible yet.
- A part that needs the faceted fallback produces a large STEP (one face per triangle) and its surfaces
  are not editable as cylinders.
- Models above ~100k triangles are outside the tested envelope (they work, but slowly and with a large
  memory footprint).
- One conversion at a time; STEP AP214 and IGES 5.3 only.

## Third-party

- [OCCT](https://dev.opencascade.org/) via [Occt.NET](https://www.nuget.org/packages/Occt.NET) — LGPL 2.1
  with exception; shipped as separate native libraries.
- [HelixToolkit.Wpf](https://github.com/helix-toolkit/helix-toolkit) — MIT.

## License

**Source-available, free to use — not free to sell.** MIT, plus the
[Commons Clause](https://commonsclause.com/) condition:

- ✅ **Use it for anything, including commercial work.** Run it in your shop, in your company, on
  client parts, in your own products; modify it for your own use.
- ✅ **Share it**, with the licence attached.
- ❌ **Don't sell it** — not the app, not a bundle containing it, and not a paid service whose value
  derives substantially from Meshsmith itself.

That last line is the whole point: this is a tool for people who make things, not a product for
someone else to resell. It is *source-available*, not OSI "open source" — the phrase means exactly this
kind of restriction.

Third-party components keep their own licences (OCCT is LGPL 2.1 with exception; HelixToolkit is MIT)
and are not covered by the above.
