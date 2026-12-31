#!/usr/bin/env bash
set -euo pipefail

# Builds ABI-exact assimp v4.1.0 (matching AssimpNet 4.1.0) with ONLY the FBX importer
# and bundled zlib/unzip (ZERO external libminizip.so.1 dependency), installing
# libassimp.so to native/assimp/linux-x64/libassimp.so.
#
# Environment / CLI overrides:
#   ASSIMP_SRC=<path>   Existing assimp v4.1.0 source checkout (optional)
#   BUILD_DIR=<path>    CMake build directory (default: <repo>/.build/linux-x64/assimp-build)
#   OUT_PATH=<path>     Destination shared library path (default: <repo>/native/assimp/linux-x64/libassimp.so)

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"

ASSIMP_TAG="v4.1.0"
ASSIMP_SRC="${ASSIMP_SRC:-${REPO_ROOT}/.build/linux-x64/assimp-${ASSIMP_TAG}}"
BUILD_DIR="${BUILD_DIR:-${REPO_ROOT}/.build/linux-x64/assimp-build}"
OUT_PATH="${OUT_PATH:-${REPO_ROOT}/native/assimp/linux-x64/libassimp.so}"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --src)
      ASSIMP_SRC="$2"
      shift 2
      ;;
    --build-dir)
      BUILD_DIR="$2"
      shift 2
      ;;
    --out)
      OUT_PATH="$2"
      shift 2
      ;;
    -h|--help)
      echo "Usage: $0 [--src <dir>] [--build-dir <dir>] [--out <path>]"
      exit 0
      ;;
    *)
      echo "error: unknown argument: $1" >&2
      exit 2
      ;;
  esac
done

for tool in cmake git file ldd readelf; do
  if ! command -v "${tool}" >/dev/null 2>&1; then
    echo "error: required tool '${tool}' not found in PATH" >&2
    exit 1
  fi
done

if ! command -v c++ >/dev/null 2>&1 && ! command -v g++ >/dev/null 2>&1 && ! command -v clang++ >/dev/null 2>&1; then
  echo "error: no C++ compiler (c++/g++/clang++) found in PATH; install build-essential" >&2
  exit 1
fi

if [[ ! -d "${ASSIMP_SRC}" ]]; then
  echo "==> Cloning assimp ${ASSIMP_TAG} into ${ASSIMP_SRC}"
  mkdir -p "$(dirname "${ASSIMP_SRC}")"
  git clone --depth 1 --branch "${ASSIMP_TAG}" https://github.com/assimp/assimp.git "${ASSIMP_SRC}"
fi

if [[ ! -f "${ASSIMP_SRC}/CMakeLists.txt" ]]; then
  echo "error: assimp source tree missing CMakeLists.txt at ${ASSIMP_SRC}" >&2
  exit 1
fi

# CMake 4.x removed OLD behavior for legacy policies (e.g. CMP0048 in contrib/zlib/CMakeLists.txt).
# Upgrade any `cmake_policy(SET CMPxxxx OLD)` to NEW inside the cloned source tree.
while IFS= read -r -d '' cmake_file; do
  sed -i -E 's/cmake_policy[[:space:]]*\([[:space:]]*SET[[:space:]]+(CMP[0-9]+)[[:space:]]+OLD[[:space:]]*\)/cmake_policy(SET \1 NEW)/g' "${cmake_file}"
done < <(find "${ASSIMP_SRC}" -name 'CMakeLists.txt' -print0)

JOBS="$(nproc 2>/dev/null || echo 4)"

echo "==> Configuring assimp ${ASSIMP_TAG} (FBX-only, bundled zlib, zero external minizip)"
rm -rf "${BUILD_DIR}"
mkdir -p "${BUILD_DIR}"

# CMAKE_DISABLE_FIND_PACKAGE_PkgConfig=ON prevents assimp's use_pkgconfig(UNZIP minizip)
# from ever linking a system libminizip.so.1 even on hosts where libminizip-dev is installed.
# -std=gnu11 keeps legacy K&R C in bundled zlib/unzip compatible with GCC 15 (which defaults to C23).
# -include cstdint keeps legacy 2017 C++ sources compatible with GCC 13/14/15 libstdc++.
cmake -S "${ASSIMP_SRC}" \
      -B "${BUILD_DIR}" \
      -DCMAKE_BUILD_TYPE=Release \
      -DBUILD_SHARED_LIBS=ON \
      -DASSIMP_BUILD_ALL_IMPORTERS_BY_DEFAULT=OFF \
      -DASSIMP_BUILD_FBX_IMPORTER=ON \
      -DASSIMP_NO_EXPORT=ON \
      -DASSIMP_BUILD_ZLIB=ON \
      -DASSIMP_BUILD_TESTS=OFF \
      -DASSIMP_BUILD_ASSIMP_TOOLS=OFF \
      -DASSIMP_WERROR=OFF \
      -DCMAKE_DISABLE_FIND_PACKAGE_PkgConfig=ON \
      -DCMAKE_C_FLAGS="-std=gnu11 -Wno-error -Wno-implicit-function-declaration" \
      -DCMAKE_CXX_FLAGS="-Wno-error -Wno-narrowing -include cstdint" \
      -DCMAKE_POLICY_VERSION_MINIMUM=3.5

echo "==> Building libassimp.so (-j${JOBS})"
cmake --build "${BUILD_DIR}" --config Release --parallel "${JOBS}"

CANDIDATE=""
for probe in \
  "${BUILD_DIR}/bin/libassimp.so" \
  "${BUILD_DIR}/code/libassimp.so" \
  "${BUILD_DIR}/lib/libassimp.so"; do
  if [[ -e "${probe}" ]]; then
    CANDIDATE="$(readlink -f "${probe}")"
    break
  fi
done

if [[ -z "${CANDIDATE}" ]]; then
  CANDIDATE="$(find "${BUILD_DIR}" -maxdepth 3 -type f -name 'libassimp.so*' | sort | head -n 1 || true)"
fi

if [[ -z "${CANDIDATE}" || ! -f "${CANDIDATE}" ]]; then
  echo "error: built libassimp.so not found under ${BUILD_DIR}" >&2
  exit 1
fi

mkdir -p "$(dirname "${OUT_PATH}")"
install -m 0755 "${CANDIDATE}" "${OUT_PATH}"
if command -v strip >/dev/null 2>&1; then
  strip --strip-unneeded "${OUT_PATH}" || true
fi

echo "==> Verifying ELF x86-64 shared object and zero external libminizip dependency"
FILE_INFO="$(file "${OUT_PATH}")"
echo "    file: ${FILE_INFO}"
if [[ "${FILE_INFO}" != *"ELF 64-bit"* ]] || [[ "${FILE_INFO}" != *"shared object"* ]] || [[ "${FILE_INFO}" != *"x86-64"* ]]; then
  echo "error: expected ELF 64-bit x86-64 shared object, got: ${FILE_INFO}" >&2
  exit 1
fi

DYNAMIC_NEEDED="$(readelf -d "${OUT_PATH}" | grep '(NEEDED)' || true)"
echo "${DYNAMIC_NEEDED}" | sed 's/^/    needed: /'
if grep -qi "minizip" <<<"${DYNAMIC_NEEDED}"; then
  echo "error: libassimp.so unexpectedly links libminizip!" >&2
  exit 1
fi

LDD_OUT="$(ldd -r "${OUT_PATH}" 2>&1)"
echo "${LDD_OUT}" | sed 's/^/    ldd: /'
if grep -q "not found" <<<"${LDD_OUT}"; then
  echo "error: missing shared library dependency in ${OUT_PATH}" >&2
  exit 1
fi
if grep -q "undefined symbol" <<<"${LDD_OUT}"; then
  echo "error: unresolved dynamic symbol in ${OUT_PATH}" >&2
  exit 1
fi
if grep -qi "minizip" <<<"${LDD_OUT}"; then
  echo "error: libassimp.so unexpectedly depends on libminizip!" >&2
  exit 1
fi

echo "==> Installed ${OUT_PATH} ($(stat -c%s "${OUT_PATH}") bytes)"
