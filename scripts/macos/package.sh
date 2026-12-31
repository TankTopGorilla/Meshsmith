#!/usr/bin/env bash
set -euo pipefail

# Native macOS (osx-arm64) release packager for Meshsmith.
# Publishes Meshsmith.Cli, Meshsmith.Worker, Meshsmith.Mcp, and Meshsmith.Desktop (Avalonia 11.3.10)
# into a unified dist/Meshsmith-osx-arm64 bundle sharing one set of NetOcc/OCCT arm64 dylibs,
# attaches optional native quadremesh and libassimp, writes legal notices and README-macos.txt,
# verifies Mach-O/managed-PE invariants, and archives dist/Meshsmith-osx-arm64.tar.gz + .sha256.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
CONFIGURATION="${CONFIGURATION:-Release}"
DIST_DIR="${DIST_DIR:-$REPO_ROOT/dist}"
BUNDLE_NAME="${BUNDLE_NAME:-Meshsmith-osx-arm64}"
OUT_DIR="$DIST_DIR/$BUNDLE_NAME"
ARCHIVE_PATH="$DIST_DIR/${BUNDLE_NAME}.tar.gz"
SHA_PATH="${ARCHIVE_PATH}.sha256"

WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/meshsmith-pkg-XXXXXX")"
cleanup() {
  rm -rf "$WORK_DIR"
}
trap cleanup EXIT

WORKER_STAGE="$WORK_DIR/worker"
MCP_STAGE="$WORK_DIR/mcp"
DESKTOP_STAGE="$WORK_DIR/desktop"

echo "[package] Cleaning previous staging outputs..."
rm -rf "$OUT_DIR" "$ARCHIVE_PATH" "$SHA_PATH"
mkdir -p "$OUT_DIR" "$WORKER_STAGE" "$MCP_STAGE" "$DESKTOP_STAGE"

# Clear RID-specific obj directories so PlatformTarget=AnyCPU always emits neutral IL headers.
rm -rf "$REPO_ROOT/src/Meshsmith.Cli/obj/$CONFIGURATION/net8.0/osx-arm64"
rm -rf "$REPO_ROOT/src/Meshsmith.Worker/obj/$CONFIGURATION/net8.0/osx-arm64"
rm -rf "$REPO_ROOT/src/Meshsmith.Mcp/obj/$CONFIGURATION/net8.0/osx-arm64"
rm -rf "$REPO_ROOT/src/Meshsmith.Desktop/obj/$CONFIGURATION/net8.0/osx-arm64"

echo "[package] Publishing Meshsmith.Cli (-c $CONFIGURATION -r osx-arm64 --no-self-contained)..."
dotnet publish "$REPO_ROOT/src/Meshsmith.Cli/Meshsmith.Cli.csproj" \
  -c "$CONFIGURATION" \
  -r osx-arm64 \
  --no-self-contained \
  -p:PlatformTarget=AnyCPU \
  -o "$OUT_DIR" \
  --nologo

echo "[package] Publishing Meshsmith.Worker (-c $CONFIGURATION -r osx-arm64 --no-self-contained)..."
dotnet publish "$REPO_ROOT/src/Meshsmith.Worker/Meshsmith.Worker.csproj" \
  -c "$CONFIGURATION" \
  -r osx-arm64 \
  --no-self-contained \
  -p:PlatformTarget=AnyCPU \
  -o "$WORKER_STAGE" \
  --nologo

echo "[package] Publishing Meshsmith.Mcp (-c $CONFIGURATION -r osx-arm64 --no-self-contained)..."
dotnet publish "$REPO_ROOT/src/Meshsmith.Mcp/Meshsmith.Mcp.csproj" \
  -c "$CONFIGURATION" \
  -r osx-arm64 \
  --no-self-contained \
  -p:PlatformTarget=AnyCPU \
  -o "$MCP_STAGE" \
  --nologo

echo "[package] Publishing Meshsmith.Desktop (-c $CONFIGURATION -r osx-arm64 --no-self-contained)..."
dotnet publish "$REPO_ROOT/src/Meshsmith.Desktop/Meshsmith.Desktop.csproj" \
  -c "$CONFIGURATION" \
  -r osx-arm64 \
  --no-self-contained \
  -p:PlatformTarget=AnyCPU \
  -p:SkipWorkerPublishCopy=true \
  -o "$DESKTOP_STAGE" \
  --nologo

merge_stage() {
  local stage_dir="$1"
  local app_name="$2"
  echo "[package] Merging $app_name into unified bundle (single shared dylib set)..."
  for f in \
    "$app_name" \
    "${app_name}.dll" \
    "${app_name}.deps.json" \
    "${app_name}.runtimeconfig.json"; do
    if [[ ! -f "$stage_dir/$f" ]]; then
      echo "error: expected published $app_name artifact $stage_dir/$f" >&2
      exit 1
    fi
    cp "$stage_dir/$f" "$OUT_DIR/$f"
  done

  # Copy any additional non-PDB files emitted exclusively by this project without duplicating shared natives.
  while IFS= read -r -d '' src_file; do
    rel_path="${src_file#"$stage_dir/"}"
    case "$rel_path" in
      *.pdb) continue ;;
    esac
    if [[ ! -e "$OUT_DIR/$rel_path" ]]; then
      mkdir -p "$OUT_DIR/$(dirname "$rel_path")"
      cp "$src_file" "$OUT_DIR/$rel_path"
    fi
  done < <(find "$stage_dir" -type f -print0)
}

merge_stage "$WORKER_STAGE" "Meshsmith.Worker"
merge_stage "$MCP_STAGE" "Meshsmith.Mcp"
merge_stage "$DESKTOP_STAGE" "Meshsmith.Desktop"

# Bundle native quadremesh executable and its license if present.
mkdir -p "$OUT_DIR/quadremesh"
if [[ -f "$REPO_ROOT/native/quadremesh/LICENSE-InstantMeshes.txt" ]]; then
  cp "$REPO_ROOT/native/quadremesh/LICENSE-InstantMeshes.txt" "$OUT_DIR/quadremesh/LICENSE-InstantMeshes.txt"
fi
if [[ -f "$REPO_ROOT/native/quadremesh/osx-arm64/meshsmith-quadremesh" ]]; then
  echo "[package] Including native osx-arm64 meshsmith-quadremesh..."
  cp "$REPO_ROOT/native/quadremesh/osx-arm64/meshsmith-quadremesh" "$OUT_DIR/quadremesh/meshsmith-quadremesh"
  chmod 0755 "$OUT_DIR/quadremesh/meshsmith-quadremesh"
else
  echo "[package] Note: native/quadremesh/osx-arm64/meshsmith-quadremesh not found (run scripts/macos/build-quadremesh.sh on macOS to include it)."
fi

# Bundle native osx-arm64 libassimp.dylib if present.
if [[ -f "$REPO_ROOT/native/assimp/osx-arm64/libassimp.dylib" ]]; then
  echo "[package] Including native osx-arm64 libassimp.dylib..."
  cp "$REPO_ROOT/native/assimp/osx-arm64/libassimp.dylib" "$OUT_DIR/libassimp.dylib"
  chmod 0755 "$OUT_DIR/libassimp.dylib"
else
  echo "[package] Note: native/assimp/osx-arm64/libassimp.dylib not found (run scripts/macos/build-assimp.sh on macOS to enable native FBX import)."
fi

# Strip debug symbols and any accidental foreign-platform binaries.
find "$OUT_DIR" -type f \( -name '*.pdb' -o -name '*.exe' -o -name '*.so' -o -name '*.so.*' \) -delete
if [[ -d "$OUT_DIR/runtimes" ]]; then
  find "$OUT_DIR/runtimes" -mindepth 1 -maxdepth 1 ! -name 'osx-arm64' ! -name 'osx' -exec rm -rf {} +
fi
find "$OUT_DIR" -depth -type d -empty -delete

# Legal notices and macOS README.
cp "$REPO_ROOT/LICENSE" "$OUT_DIR/LICENSE"

NUGET_ROOT="${NUGET_PACKAGES:-$HOME/.nuget/packages}"
NETOCC_NOTICES="$NUGET_ROOT/netocc.runtime.osx-arm64/8.0.1.1/THIRD-PARTY-NOTICES.txt"
if [[ ! -f "$NETOCC_NOTICES" ]]; then
  NETOCC_NOTICES="$(find "$NUGET_ROOT/netocc.runtime.osx-arm64" -maxdepth 2 -name 'THIRD-PARTY-NOTICES.txt' 2>/dev/null | head -n 1 || true)"
fi

cat > "$OUT_DIR/THIRD-PARTY-NOTICES.txt" <<'EOF'
Meshsmith Third-Party Notices (macOS osx-arm64)
===============================================

Meshsmith itself is licensed under MIT + Commons Clause v1.0 (see LICENSE).
This macOS Apple Silicon (osx-arm64) distribution bundles or links the following
third-party software components, each under its own license:

1. Open CASCADE Technology (OCCT) 8.0.1 & NetOcc 8.0.1.1
   - NetOcc managed/native wrapper: MIT License (Copyright (c) 2026 Paul Buchner)
   - OCCT native libraries (libTK*.dylib): GNU LGPL v2.1 with the Open CASCADE
     Exception v1.0, shipped as separate, replaceable shared libraries.
   - Bundled OCCT support libraries: oneTBB (Apache-2.0), FreeType (FTL),
     libpng (PNG Reference Library License), zlib (zlib License),
     bzip2 (bzip2 License), brotli (MIT).

2. Avalonia UI 11.3.10, SkiaSharp 2.88.9 & HarfBuzzSharp 8.3.1.1
   - MIT License (HarfBuzz: Old MIT License)

3. Instant Meshes (meshsmith-quadremesh)
   - BSD 3-Clause License (Copyright (c) 2015 Wenzel Jakob et al.)
   - Full license text: quadremesh/LICENSE-InstantMeshes.txt

4. geometry3Sharp 1.0.324
   - Boost Software License 1.0

5. SharpGLTF.Core 1.0.7
   - MIT License

6. AssimpNet 4.1.0 & Open Asset Import Library (Assimp v4.1.0)
   - AssimpNet managed wrapper: MIT License
   - Assimp native library (libassimp.dylib, when bundled): BSD 3-Clause License
EOF

if [[ -n "$NETOCC_NOTICES" && -f "$NETOCC_NOTICES" ]]; then
  printf '\n\n==============================================================================\n' >> "$OUT_DIR/THIRD-PARTY-NOTICES.txt"
  printf 'NetOcc / Open CASCADE Technology Verbatim Third-Party Notices\n' >> "$OUT_DIR/THIRD-PARTY-NOTICES.txt"
  printf '==============================================================================\n\n' >> "$OUT_DIR/THIRD-PARTY-NOTICES.txt"
  cat "$NETOCC_NOTICES" >> "$OUT_DIR/THIRD-PARTY-NOTICES.txt"
fi

cat > "$OUT_DIR/README-macos.txt" <<'EOF'
Meshsmith for macOS (Apple Silicon / osx-arm64)
===============================================

Platform Support
----------------
- Architecture: Apple Silicon (arm64 / osx-arm64) ONLY.
  NetOcc 8.0.1.1 ships native Open CASCADE Mach-O arm64 libraries and does not
  provide osx-x64 binaries. Intel Macs are not supported.
- Runtime Requirement: .NET 8 Runtime (arm64) — framework-dependent build.
  Download from https://dotnet.microsoft.com/en-us/download/dotnet/8.0
  (or install via Homebrew: `brew install --cask dotnet-sdk` / `dotnet`).

What Is Included (Cross-Platform Desktop + MCP + Headless CAD Suite)
--------------------------------------------------------------------
- `Meshsmith.Desktop`: Native Apple Silicon Avalonia 11.3.10 CAD Desktop GUI
                       with interactive software-rendered 3D viewport (Solid,
                       Source Mesh, Edges, Iso-Curves, Curvature, +-mm Deviation
                       Heatmap, 12-Band Zebra Stripes).
- `Meshsmith.Mcp`    : Local offline stdio MCP server (JSON-RPC 2.0, zero network)
                       exposing 5 CAD tools for CadQuery, Build123d, FreeCAD & AI.
- `Meshsmith.Cli`    : Full headless mesh-to-CAD converter (STEP AP242 / AP214 /
                       IGES 5.3 / 2D DXF & SVG) and B-Rep geometry probe.
- `Meshsmith.Worker` : Crash-isolated worker process for OCCT and quad remeshing.
- `Meshsmith.Core`   : Shared Prismatic, Hybrid, and Class-A G2 Freeform NURBS
                       engine supporting .stl, .obj, .ply, .glb, .gltf, .fbx, .3mf.
- NetOcc / OCCT 8.0.1 native arm64 `.dylib` libraries (single shared copy).
- `quadremesh/meshsmith-quadremesh` (when built on macOS via
  `scripts/macos/build-quadremesh.sh`): native arm64 Instant Meshes binary for
  Freeform & Hybrid NURBS modes.
- `libassimp.dylib` (when built on macOS via `scripts/macos/build-assimp.sh`):
  ABI-matched Assimp v4.1.0 FBX-only arm64 library for `.fbx` import. When
  absent, `.stl`/`.obj`/`.ply`/`.glb`/`.gltf`/`.3mf` work normally and `.fbx`
  fails cleanly with an explicit diagnostic message.

First-Run Gatekeeper Quarantine Removal
---------------------------------------
If you downloaded this archive from the internet, macOS Gatekeeper marks
extracted executables and `.dylib` files with a quarantine attribute. Clear it
once after extracting:

  xattr -dr com.apple.quarantine ./Meshsmith-osx-arm64
  chmod +x ./Meshsmith-osx-arm64/Meshsmith.Desktop ./Meshsmith-osx-arm64/Meshsmith.Mcp ./Meshsmith-osx-arm64/Meshsmith.Cli ./Meshsmith-osx-arm64/Meshsmith.Worker

If `quadremesh/meshsmith-quadremesh` is present:

  chmod +x ./Meshsmith-osx-arm64/quadremesh/meshsmith-quadremesh

Quick Start & CLI Usage Examples
--------------------------------
  # Launch the native macOS Avalonia Desktop GUI
  ./Meshsmith.Desktop

  # Prismatic analytic CAD conversion (planes, cylinders, cones, tori, spheres)
  ./Meshsmith.Cli convert part.stl -o part.step
  ./Meshsmith.Cli convert assembly.3mf -o assembly.step

  # Freeform Class-A G2 NURBS auto-surfacing (3D scan -> bicubic NURBS STEP)
  ./Meshsmith.Cli convert scan.stl --mode freeform --detail medium --no-iges -o scan.step

  # Auto mode (Prismatic / Hybrid / Freeform) with 3-2-1 datum alignment
  ./Meshsmith.Cli convert bracket.obj --mode auto --align-mode datum -o bracket.step

  # Inspect an exported STEP or IGES file
  ./Meshsmith.Cli probe part.step

  # Start the local offline stdio MCP server
  ./Meshsmith.Mcp --help

Offline Guarantee & Licensing
-----------------------------
Meshsmith is 100% offline with zero telemetry and zero System.Net dependencies.
See LICENSE (MIT + Commons Clause v1.0) and THIRD-PARTY-NOTICES.txt.
EOF

# Ensure executable permissions on Mach-O executables.
chmod 0755 "$OUT_DIR/Meshsmith.Cli" "$OUT_DIR/Meshsmith.Worker" "$OUT_DIR/Meshsmith.Mcp" "$OUT_DIR/Meshsmith.Desktop"
if [[ -f "$OUT_DIR/quadremesh/meshsmith-quadremesh" ]]; then
  chmod 0755 "$OUT_DIR/quadremesh/meshsmith-quadremesh"
fi

echo "[package] Verifying macOS bundle invariants..."

# 1. Verify required docs and executables exist.
for req in \
  "$OUT_DIR/Meshsmith.Cli" \
  "$OUT_DIR/Meshsmith.Worker" \
  "$OUT_DIR/Meshsmith.Mcp" \
  "$OUT_DIR/Meshsmith.Desktop" \
  "$OUT_DIR/LICENSE" \
  "$OUT_DIR/THIRD-PARTY-NOTICES.txt" \
  "$OUT_DIR/README-macos.txt" \
  "$OUT_DIR/quadremesh/LICENSE-InstantMeshes.txt"; do
  if [[ ! -s "$req" ]]; then
    echo "error: required bundle file missing or empty: $req" >&2
    exit 1
  fi
done

# 2. Verify zero forbidden files (.exe, .so, .pdb, TxLib, Occt.NET).
for pattern in '*.exe' '*.so' '*.pdb' '*TxLib*' '*Occt.NET*'; do
  found="$(find "$OUT_DIR" -iname "$pattern" -print)"
  if [[ -n "$found" ]]; then
    echo "error: forbidden files matching $pattern found in bundle:" >&2
    echo "$found" >&2
    exit 1
  fi
done

# 3. Verify Mach-O arm64 binaries and dylibs.
for exe in "$OUT_DIR/Meshsmith.Cli" "$OUT_DIR/Meshsmith.Worker" "$OUT_DIR/Meshsmith.Mcp" "$OUT_DIR/Meshsmith.Desktop"; do
  desc="$(file "$exe")"
  if [[ "$desc" != *"Mach-O 64-bit"* || "$desc" != *"arm64"* ]]; then
    echo "error: expected Mach-O 64-bit arm64 executable for $exe, got: $desc" >&2
    exit 1
  fi
done

if [[ -f "$OUT_DIR/quadremesh/meshsmith-quadremesh" ]]; then
  desc="$(file "$OUT_DIR/quadremesh/meshsmith-quadremesh")"
  if [[ "$desc" != *"Mach-O 64-bit"* || "$desc" != *"arm64"* ]]; then
    echo "error: expected Mach-O 64-bit arm64 executable for meshsmith-quadremesh, got: $desc" >&2
    exit 1
  fi
fi

DYLIB_COUNT=0
while IFS= read -r -d '' dylib; do
  DYLIB_COUNT=$((DYLIB_COUNT + 1))
  desc="$(file "$dylib")"
  if [[ "$desc" != *"Mach-O 64-bit"* || "$desc" != *"arm64"* ]]; then
    echo "error: non-arm64 dylib in bundle: $dylib ($desc)" >&2
    exit 1
  fi
done < <(find "$OUT_DIR" -type f -name '*.dylib' -print0)

if [[ "$DYLIB_COUNT" -lt 50 ]]; then
  echo "error: expected NetOcc osx-arm64 dylibs in bundle, found only $DYLIB_COUNT" >&2
  exit 1
fi

# 4. Verify every .dll in the bundle is a valid managed CLR assembly (0 native Windows DLLs).
python3 - "$OUT_DIR" <<'PY'
import pathlib, struct, sys

out_dir = pathlib.Path(sys.argv[1])
dlls = sorted(out_dir.rglob("*.dll"))
if not dlls:
    sys.exit("error: no managed .dll assemblies found in bundle")

for dll in dlls:
    data = dll.read_bytes()
    if len(data) < 0x40 or data[:2] != b"MZ":
        sys.exit(f"error: {dll.name} is not a valid PE file")
    pe_off = struct.unpack_from("<I", data, 0x3C)[0]
    if data[pe_off:pe_off + 4] != b"PE\x00\x00":
        sys.exit(f"error: {dll.name} lacks PE signature")
    machine = struct.unpack_from("<H", data, pe_off + 4)[0]
    opt_magic = struct.unpack_from("<H", data, pe_off + 24)[0]
    clr_dir_off = pe_off + 24 + (208 if opt_magic == 0x10B else 224)
    clr_rva, clr_sz = struct.unpack_from("<II", data, clr_dir_off)
    if clr_rva == 0 or clr_sz < 72:
        sys.exit(f"error: native Windows DLL detected in macOS bundle: {dll}")
    if dll.name in ("Meshsmith.Core.dll", "Meshsmith.Cli.dll", "Meshsmith.Worker.dll", "Meshsmith.Mcp.dll", "Meshsmith.Desktop.dll") and machine == 0x8664:
        sys.exit(f"error: {dll.name} has AMD64 PE machine header instead of AnyCPU IL")

print(f"[package] Verified {len(dlls)} managed CLR .dll assemblies (0 native Windows DLLs).")
PY

# 5. On macOS, inspect dynamic linkage with otool -L for Homebrew/local path leaks.
if command -v otool >/dev/null 2>&1; then
  for check_lib in "$OUT_DIR"/libNetOcc*.dylib "$OUT_DIR/libassimp.dylib" "$OUT_DIR/libAvaloniaNative.dylib" "$OUT_DIR/libSkiaSharp.dylib" "$OUT_DIR/libHarfBuzzSharp.dylib" "$OUT_DIR/quadremesh/meshsmith-quadremesh"; do
    if [[ -f "$check_lib" ]]; then
      if [[ "$check_lib" == *.dylib ]]; then
        deps="$(otool -L -arch arm64 "$check_lib" | tail -n +3)"
      else
        deps="$(otool -L -arch arm64 "$check_lib" | tail -n +2)"
      fi
      if echo "$deps" | grep -Eq '(/opt/homebrew/|/usr/local/)'; then
        echo "error: external Homebrew/local dylib dependency in $check_lib:" >&2
        echo "$deps" >&2
        exit 1
      fi
    fi
  done
  echo "[package] Verified otool -L linkage (zero /opt/homebrew or /usr/local leaks)."
fi

echo "[package] Creating archive $ARCHIVE_PATH..."
COPYFILE_DISABLE=1 tar -czf "$ARCHIVE_PATH" -C "$DIST_DIR" "$BUNDLE_NAME"

echo "[package] Computing SHA-256 checksum $SHA_PATH..."
(
  cd "$DIST_DIR"
  if command -v shasum >/dev/null 2>&1; then
    shasum -a 256 "$(basename "$ARCHIVE_PATH")" > "$(basename "$SHA_PATH")"
  else
    sha256sum "$(basename "$ARCHIVE_PATH")" > "$(basename "$SHA_PATH")"
  fi
)

TOTAL_FILES="$(find "$OUT_DIR" -type f | wc -l | tr -d ' ')"
echo "[package] Bundle ready: $OUT_DIR ($TOTAL_FILES files, $DYLIB_COUNT dylibs)"
echo "[package] Archive:      $ARCHIVE_PATH"
echo "[package] Checksum:     $(cat "$SHA_PATH")"
