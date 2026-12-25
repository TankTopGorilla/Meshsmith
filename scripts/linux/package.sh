#!/usr/bin/env bash
set -euo pipefail

# Packages the unified Linux (linux-x64) headless CAD suite:
#   Meshsmith.Cli + Meshsmith.Worker + Meshsmith.Core + NetOcc linux-x64 natives
#   + optional native overlays (quadremesh/meshsmith-quadremesh & libassimp.so)
#   + LICENSE, THIRD-PARTY-NOTICES.txt, quadremesh/LICENSE-InstantMeshes.txt, README-linux.txt
# Produces:
#   dist/Meshsmith-linux-x64/
#   dist/Meshsmith-linux-x64.tar.gz
#   dist/Meshsmith-linux-x64.tar.gz.sha256

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"

CONFIGURATION="${CONFIGURATION:-Release}"
RID="${RID:-linux-x64}"
OUT_DIR="${OUT_DIR:-${REPO_ROOT}/dist/Meshsmith-${RID}}"
SKIP_ARCHIVE=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    -c|--configuration)
      CONFIGURATION="$2"
      shift 2
      ;;
    -r|--runtime)
      RID="$2"
      shift 2
      ;;
    -o|--output)
      OUT_DIR="$2"
      shift 2
      ;;
    --no-archive)
      SKIP_ARCHIVE=1
      shift
      ;;
    -h|--help)
      echo "Usage: $0 [-c Release] [-r linux-x64] [-o dist/Meshsmith-linux-x64] [--no-archive]"
      exit 0
      ;;
    *)
      echo "error: unknown argument: $1" >&2
      exit 2
      ;;
  esac
done

for tool in dotnet file ldd python3 tar sha256sum; do
  if ! command -v "${tool}" >/dev/null 2>&1; then
    echo "error: required tool '${tool}' not found in PATH" >&2
    exit 1
  fi
done

STAGE_ROOT="$(mktemp -d "${TMPDIR:-/tmp}/meshsmith-pkg-XXXXXX")"
trap 'rm -rf "${STAGE_ROOT}"' EXIT

STAGE_CLI="${STAGE_ROOT}/cli"
STAGE_WORKER="${STAGE_ROOT}/worker"

echo "==> Publishing Meshsmith.Cli (${CONFIGURATION}, ${RID}, framework-dependent)"
dotnet publish "${REPO_ROOT}/src/Meshsmith.Cli/Meshsmith.Cli.csproj" \
  -c "${CONFIGURATION}" \
  -r "${RID}" \
  --no-self-contained \
  -o "${STAGE_CLI}"

echo "==> Publishing Meshsmith.Worker (${CONFIGURATION}, ${RID}, framework-dependent)"
dotnet publish "${REPO_ROOT}/src/Meshsmith.Worker/Meshsmith.Worker.csproj" \
  -c "${CONFIGURATION}" \
  -r "${RID}" \
  --no-self-contained \
  -o "${STAGE_WORKER}"

echo "==> Assembling unified bundle at ${OUT_DIR}"
rm -rf "${OUT_DIR}"
mkdir -p "${OUT_DIR}"

# Copy CLI payload first (managed assemblies, NetOcc .so natives, quadremesh assets).
cp -a "${STAGE_CLI}/." "${OUT_DIR}/"

# Merge Worker entrypoints and any unique Worker files without duplicating shared .so natives.
for f in Meshsmith.Worker Meshsmith.Worker.dll Meshsmith.Worker.deps.json Meshsmith.Worker.runtimeconfig.json; do
  if [[ -f "${STAGE_WORKER}/${f}" ]]; then
    cp -a "${STAGE_WORKER}/${f}" "${OUT_DIR}/${f}"
  fi
done

while IFS= read -r -d '' src_file; do
  rel="${src_file#${STAGE_WORKER}/}"
  if [[ ! -e "${OUT_DIR}/${rel}" ]]; then
    mkdir -p "$(dirname "${OUT_DIR}/${rel}")"
    cp -a "${src_file}" "${OUT_DIR}/${rel}"
  fi
done < <(find "${STAGE_WORKER}" -type f -print0)

# Overlay native quad remesher binary if built on disk.
QUAD_SRC="${REPO_ROOT}/native/quadremesh/${RID}/meshsmith-quadremesh"
mkdir -p "${OUT_DIR}/quadremesh"
if [[ -f "${QUAD_SRC}" ]]; then
  echo "==> Overlaying native quadremesh binary from ${QUAD_SRC}"
  install -m 0755 "${QUAD_SRC}" "${OUT_DIR}/quadremesh/meshsmith-quadremesh"
fi
cp -f "${REPO_ROOT}/native/quadremesh/LICENSE-InstantMeshes.txt" "${OUT_DIR}/quadremesh/LICENSE-InstantMeshes.txt"

# Overlay self-contained Assimp v4.1.0 (zero external libminizip.so.1) if built on disk.
ASSIMP_SRC="${REPO_ROOT}/native/assimp/${RID}/libassimp.so"
if [[ -f "${ASSIMP_SRC}" ]]; then
  echo "==> Overlaying self-contained libassimp.so from ${ASSIMP_SRC}"
  install -m 0755 "${ASSIMP_SRC}" "${OUT_DIR}/libassimp.so"
  rm -f "${OUT_DIR}/runtimes/${RID}/native/libassimp.so"
fi

# Strip debug symbols (.pdb), foreign OS binaries/runtime folders, and empty dirs.
find "${OUT_DIR}" -type f \( -name '*.pdb' -o -name '*.exe' -o -name '*.dylib' \) -delete
rm -rf "${OUT_DIR}/runtimes/win"* "${OUT_DIR}/runtimes/osx"*
find "${OUT_DIR}" -depth -type d -empty -delete

# Ensure executable permissions on ELF binaries.
chmod +x "${OUT_DIR}/Meshsmith.Cli" "${OUT_DIR}/Meshsmith.Worker"
if [[ -f "${OUT_DIR}/quadremesh/meshsmith-quadremesh" ]]; then
  chmod +x "${OUT_DIR}/quadremesh/meshsmith-quadremesh"
fi

# Copy LICENSE.
cp -f "${REPO_ROOT}/LICENSE" "${OUT_DIR}/LICENSE"

# Generate THIRD-PARTY-NOTICES.txt including NetOcc / OCCT notices.
NUGET_ROOT="${NUGET_PACKAGES:-${HOME}/.nuget/packages}"
NETOCC_NOTICES="$(find "${NUGET_ROOT}/netocc.runtime.${RID}" -maxdepth 2 -name 'THIRD-PARTY-NOTICES.txt' 2>/dev/null | sort | tail -n 1 || true)"
OCCT_LICENSE="$(find "${NUGET_ROOT}/netocc" -maxdepth 2 -name 'OCCT-LICENSE.txt' 2>/dev/null | sort | tail -n 1 || true)"

cat > "${OUT_DIR}/THIRD-PARTY-NOTICES.txt" <<'EOF'
Meshsmith (Linux x86-64) - Third-Party Software Notices
=======================================================

Meshsmith itself is licensed under the MIT License + Commons Clause v1.0
(see LICENSE). The third-party components bundled or referenced in this
distribution retain their respective licenses below.

Component Summary
-----------------
- Open CASCADE Technology (OCCT) 8.0.1 via NetOcc 8.0.1.1
    License: GNU LGPL v2.1 with Open CASCADE Exception v1.0 (OCCT TK* shared
    libraries, shipped as separate unmodified replaceable .so libraries);
    NetOcc wrappers and NetOccRuntime: MIT License.
    Upstream: https://github.com/Open-Cascade-SAS/OCCT
- Instant Meshes (headless CLI: quadremesh/meshsmith-quadremesh)
    License: BSD 3-Clause License (full text in quadremesh/LICENSE-InstantMeshes.txt)
    Upstream: https://github.com/wjakob/instant-meshes
- geometry3Sharp 1.0.324
    License: Boost Software License 1.0 (BSL-1.0)
    Upstream: https://github.com/gradientspace/geometry3Sharp
- SharpGLTF.Core 1.0.7
    License: MIT License
    Upstream: https://github.com/vpenades/SharpGLTF
- AssimpNet 4.1.0 (MIT License) & Open Asset Import Library / assimp 4.1.0 (BSD 3-Clause)
    Upstream: https://github.com/assimp/assimp-net | https://github.com/assimp/assimp

EOF

if [[ -n "${NETOCC_NOTICES}" && -f "${NETOCC_NOTICES}" ]]; then
  cat >> "${OUT_DIR}/THIRD-PARTY-NOTICES.txt" <<'EOF'
==============================================================================
NetOcc & Bundled Native Dependency Notices (from NetOcc.runtime.linux-x64)
==============================================================================

EOF
  tr -d '\r' < "${NETOCC_NOTICES}" >> "${OUT_DIR}/THIRD-PARTY-NOTICES.txt"
else
  cat >> "${OUT_DIR}/THIRD-PARTY-NOTICES.txt" <<'EOF'
==============================================================================
NetOcc / Open CASCADE Technology (OCCT) Notice
==============================================================================

Meshsmith uses NetOcc (MIT) and Open CASCADE Technology (OCCT) libraries (libTK*.so.8.0),
which are licensed under the GNU Lesser General Public License version 2.1 with the
Open CASCADE Exception version 1.0, shipped as separate, replaceable shared libraries.
NetOcc is not affiliated with, endorsed by, or sponsored by Open Cascade SAS.
"Open CASCADE" and "Open CASCADE Technology" are trademarks of Open Cascade SAS.
Corresponding OCCT source: https://github.com/Open-Cascade-SAS/OCCT (tag V8_0_1).
Supporting vcpkg libraries shipped alongside OCCT: FreeType (FTL), zlib (zlib),
libpng (PNG Reference License), brotli (MIT), bzip2 (bzip2), fontconfig (MIT-style),
expat (MIT), oneTBB (Apache 2.0), hwloc (BSD 3-Clause).
EOF
fi

if [[ -n "${OCCT_LICENSE}" && -f "${OCCT_LICENSE}" ]]; then
  cat >> "${OUT_DIR}/THIRD-PARTY-NOTICES.txt" <<'EOF'

==============================================================================
Open CASCADE Technology License (GNU LGPL v2.1 + OCCT Exception v1.0)
==============================================================================

EOF
  tr -d '\r' < "${OCCT_LICENSE}" >> "${OUT_DIR}/THIRD-PARTY-NOTICES.txt"
fi

# Generate README-linux.txt.
cat > "${OUT_DIR}/README-linux.txt" <<'EOF'
Meshsmith for Linux (linux-x64)
===============================

Offline Mesh -> Editable CAD (STEP AP214 / IGES 5.3) Converter.
Zero cloud, zero telemetry, zero network dependencies.

What Is Included
----------------
This Linux package ships the complete headless CAD suite:
  - Meshsmith.Cli             Headless CLI converter & STEP/IGES probe
  - Meshsmith.Worker          Crash-isolated worker process (Unix-domain NamedPipe IPC)
  - Meshsmith.Core.dll        Prismatic analytic fitting & Freeform NURBS B-Rep engine
  - libNetOcc*.so / libTK*    Open CASCADE Technology (OCCT 8.0.1) linux-x64 natives
  - libassimp.so              FBX mesh importer native library (Assimp 4.1.0)
  - quadremesh/               Offline Instant Meshes quad remesher + BSD-3-Clause license

Note on Desktop GUI
-------------------
Meshsmith.App is a Windows-only WPF desktop application and is intentionally NOT
included in this Linux distribution. Linux ships the full headless CAD engine
(Meshsmith.Cli and Meshsmith.Worker). A future native Linux desktop UI would be
built on a true cross-platform framework such as Avalonia rather than faking WPF.

System Requirements
-------------------
  1. Linux x86-64 (glibc; tested on Ubuntu 24.04 / 26.04 LTS).
     Note: linux-arm64 is not currently provided because upstream NetOcc 8.0.1.1
     only publishes linux-x64 native binaries.
  2. .NET 8 Runtime (x64) - this package is framework-dependent:
       Ubuntu/Debian:  sudo apt-get install -y dotnet-runtime-8.0
       User-space:     curl -fsSL https://dot.net/v1/dotnet-install.sh | \
                         bash -s -- --channel 8.0 --runtime dotnet
  3. Core shared libraries (installed by default on standard distros):
       libstdc++6, zlib1g, libx11-6, libxcb1
  4. Globalization (minimal containers / WSL without libicu):
       Install libicu (e.g. libicu74), OR run with:
         DOTNET_SYSTEM_GLOBALIZATION_INVARIANT=1 ./Meshsmith.Cli ...
  5. FBX support:
       Release archives built on native Linux CI embed a self-contained Assimp 4.1.0
       (zero external libminizip dependency). If you cross-published from Windows
       using NuGet's stock libassimp.so, install libminizip1t64 (or libminizip1)
       for .fbx input, or build native/assimp/linux-x64/libassimp.so with
       scripts/linux/build-assimp.sh.

Quick Start
-----------
  chmod +x ./Meshsmith.Cli ./Meshsmith.Worker
  [ -f ./quadremesh/meshsmith-quadremesh ] && chmod +x ./quadremesh/meshsmith-quadremesh

  # Convert a prismatic mechanical STL to STEP AP214 (+ IGES)
  ./Meshsmith.Cli convert part.stl -o part.step

  # Convert a 3D scan / organic mesh to bicubic NURBS STEP (skip IGES)
  ./Meshsmith.Cli convert scan.stl --mode freeform --detail medium --no-iges -o scan.step

  # Auto-detect mode with wall thickening for an open scan
  ./Meshsmith.Cli convert open_scan.obj --mode auto --thicken 3.0 --align -o solid.step

  # Convert glTF / GLB / FBX / OBJ / PLY
  ./Meshsmith.Cli convert model.glb -o model.step

  # Inspect an exported STEP or IGES file
  ./Meshsmith.Cli probe part.step

License & Notices
-----------------
  - LICENSE                               Meshsmith license (MIT + Commons Clause v1.0)
  - THIRD-PARTY-NOTICES.txt               NetOcc / OCCT (LGPL 2.1 + OCCT Exception) & deps
  - quadremesh/LICENSE-InstantMeshes.txt  Instant Meshes (BSD 3-Clause)
EOF

echo "==> Auditing Linux bundle invariants"

# 1. Verify required executables and docs exist.
for req in Meshsmith.Cli Meshsmith.Worker Meshsmith.Core.dll LICENSE THIRD-PARTY-NOTICES.txt README-linux.txt quadremesh/LICENSE-InstantMeshes.txt; do
  if [[ ! -f "${OUT_DIR}/${req}" ]]; then
    echo "error: required file missing from bundle: ${req}" >&2
    exit 1
  fi
done

# 2. Verify ELF x86-64 on executables.
for exe in "${OUT_DIR}/Meshsmith.Cli" "${OUT_DIR}/Meshsmith.Worker"; do
  finfo="$(file "${exe}")"
  if [[ "${finfo}" != *"ELF 64-bit"* ]] || [[ "${finfo}" != *"x86-64"* ]]; then
    echo "error: expected ELF 64-bit x86-64 executable for ${exe}, got: ${finfo}" >&2
    exit 1
  fi
done

if [[ -f "${OUT_DIR}/quadremesh/meshsmith-quadremesh" ]]; then
  finfo="$(file "${OUT_DIR}/quadremesh/meshsmith-quadremesh")"
  if [[ "${finfo}" != *"ELF 64-bit"* ]] || [[ "${finfo}" != *"x86-64"* ]]; then
    echo "error: expected ELF 64-bit x86-64 for quadremesh, got: ${finfo}" >&2
    exit 1
  fi
  if ldd "${OUT_DIR}/quadremesh/meshsmith-quadremesh" | grep -q "not found"; then
    echo "error: missing ldd dependency in quadremesh/meshsmith-quadremesh" >&2
    ldd "${OUT_DIR}/quadremesh/meshsmith-quadremesh" >&2
    exit 1
  fi
fi

# 3. Verify every .so is ELF 64-bit x86-64 with zero missing ldd dependencies.
SO_COUNT=0
MISSING_LDD=0
while IFS= read -r -d '' so_file; do
  SO_COUNT=$((SO_COUNT + 1))
  finfo="$(file "${so_file}")"
  if [[ "${finfo}" != *"ELF 64-bit"* ]] || [[ "${finfo}" != *"x86-64"* ]]; then
    echo "error: non-x86-64 ELF shared library: ${so_file} (${finfo})" >&2
    exit 1
  fi
  ldd_out="$(ldd "${so_file}" 2>&1 || true)"
  if grep -q "not found" <<<"${ldd_out}"; then
    echo "error: missing ldd dependency in ${so_file}:" >&2
    grep "not found" <<<"${ldd_out}" >&2
    MISSING_LDD=$((MISSING_LDD + 1))
  fi
done < <(find "${OUT_DIR}" -type f \( -name '*.so' -o -name '*.so.*' \) -print0)

if [[ "${SO_COUNT}" -eq 0 ]]; then
  echo "error: no Linux .so native libraries found in ${OUT_DIR}" >&2
  exit 1
fi
if [[ "${MISSING_LDD}" -ne 0 ]]; then
  echo "error: ${MISSING_LDD} shared library(ies) have unresolved ldd dependencies" >&2
  exit 1
fi

# 4. Verify 0 .exe, 0 .dylib, 0 .pdb, 0 TxLib, and 0 native Windows DLLs (all .dll must be CLR).
python3 - "${OUT_DIR}" <<'PY'
import os
import struct
import sys

root = sys.argv[1]
bad_ext = []
txlib = []
native_dlls = []
managed_dlls = 0

def is_clr_assembly(path: str) -> bool:
    with open(path, "rb") as f:
        dos = f.read(64)
        if len(dos) < 64 or dos[:2] != b"MZ":
            return False
        pe_off = struct.unpack_from("<I", dos, 0x3C)[0]
        f.seek(pe_off)
        if f.read(4) != b"PE\x00\x00":
            return False
        coff = f.read(20)
        if len(coff) < 20:
            return False
        opt_size = struct.unpack_from("<H", coff, 16)[0]
        opt = f.read(opt_size)
        if len(opt) < 2:
            return False
        magic = struct.unpack_from("<H", opt, 0)[0]
        # DataDirectory[14] is the CLI/CLR header descriptor (RVA, Size).
        if magic == 0x10B:      # PE32
            dd_off = 96 + 14 * 8
        elif magic == 0x20B:    # PE32+
            dd_off = 112 + 14 * 8
        else:
            return False
        if len(opt) < dd_off + 8:
            return False
        clr_rva, clr_size = struct.unpack_from("<II", opt, dd_off)
        return clr_rva != 0 and clr_size != 0

for dirpath, _, filenames in os.walk(root):
    for name in filenames:
        full = os.path.join(dirpath, name)
        rel = os.path.relpath(full, root)
        low = name.lower()
        if low.endswith((".exe", ".dylib", ".pdb")):
            bad_ext.append(rel)
        if "txlib" in low:
            txlib.append(rel)
        if low.endswith(".dll"):
            if is_clr_assembly(full):
                managed_dlls += 1
            else:
                native_dlls.append(rel)

errors = []
if bad_ext:
    errors.append(f"forbidden files (.exe/.dylib/.pdb): {bad_ext}")
if txlib:
    errors.append(f"forbidden TxLib files: {txlib}")
if native_dlls:
    errors.append(f"native Windows DLLs found in Linux bundle: {native_dlls}")
if managed_dlls == 0:
    errors.append("no managed .NET assemblies found")

if errors:
    for e in errors:
        print(f"error: {e}", file=sys.stderr)
    sys.exit(1)

print(f"    audit ok: {managed_dlls} managed .NET DLLs, 0 native Windows DLLs, 0 .exe/.dylib/.pdb/TxLib")
PY

echo "    audit ok: ${SO_COUNT} ELF x86-64 .so libraries, 0 missing ldd deps"

if [[ "${SKIP_ARCHIVE}" -eq 0 ]]; then
  ARCHIVE_DIR="$(dirname "${OUT_DIR}")"
  BUNDLE_NAME="$(basename "${OUT_DIR}")"
  TAR_PATH="${ARCHIVE_DIR}/${BUNDLE_NAME}.tar.gz"
  SHA_PATH="${TAR_PATH}.sha256"

  echo "==> Writing ${TAR_PATH}"
  rm -f "${TAR_PATH}" "${SHA_PATH}"
  tar -C "${ARCHIVE_DIR}" -czf "${TAR_PATH}" "${BUNDLE_NAME}"

  (
    cd "${ARCHIVE_DIR}"
    sha256sum "${BUNDLE_NAME}.tar.gz" > "${BUNDLE_NAME}.tar.gz.sha256"
  )

  echo "==> Archive ready:"
  echo "    ${TAR_PATH} ($(stat -c%s "${TAR_PATH}") bytes)"
  echo "    ${SHA_PATH}: $(cat "${SHA_PATH}")"
fi
