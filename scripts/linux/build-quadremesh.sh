#!/usr/bin/env bash
set -euo pipefail

# Builds the offline headless Instant Meshes quad remesher (meshsmith-quadremesh)
# for Linux x86-64 and installs it to native/quadremesh/linux-x64/meshsmith-quadremesh.
#
# Environment / CLI overrides:
#   IM_ROOT=<path>      Existing wjakob/instant-meshes recursive checkout (optional)
#   BUILD_DIR=<path>    CMake build directory (default: <repo>/.build/linux-x64/quadremesh)
#   OUT_PATH=<path>     Destination executable path (default: <repo>/native/quadremesh/linux-x64/meshsmith-quadremesh)

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"

IM_ROOT="${IM_ROOT:-}"
BUILD_DIR="${BUILD_DIR:-${REPO_ROOT}/.build/linux-x64/quadremesh}"
OUT_PATH="${OUT_PATH:-${REPO_ROOT}/native/quadremesh/linux-x64/meshsmith-quadremesh}"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --im-root)
      IM_ROOT="$2"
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
      echo "Usage: $0 [--im-root <dir>] [--build-dir <dir>] [--out <path>]"
      exit 0
      ;;
    *)
      echo "error: unknown argument: $1" >&2
      exit 2
      ;;
  esac
done

for tool in cmake git file ldd; do
  if ! command -v "${tool}" >/dev/null 2>&1; then
    echo "error: required tool '${tool}' not found in PATH" >&2
    exit 1
  fi
done

if ! command -v c++ >/dev/null 2>&1 && ! command -v g++ >/dev/null 2>&1 && ! command -v clang++ >/dev/null 2>&1; then
  echo "error: no C++ compiler (c++/g++/clang++) found in PATH; install build-essential" >&2
  exit 1
fi

if [[ -z "${IM_ROOT}" ]]; then
  IM_ROOT="${REPO_ROOT}/.build/linux-x64/instant-meshes"
fi

if [[ ! -d "${IM_ROOT}" ]]; then
  echo "==> Cloning wjakob/instant-meshes (--recursive) into ${IM_ROOT}"
  mkdir -p "$(dirname "${IM_ROOT}")"
  git clone --recursive https://github.com/wjakob/instant-meshes.git "${IM_ROOT}"
elif [[ -d "${IM_ROOT}/.git" ]]; then
  echo "==> Ensuring submodules are initialized in ${IM_ROOT}"
  git -C "${IM_ROOT}" submodule update --init --recursive
fi

if [[ ! -f "${IM_ROOT}/src/batch.cpp" || ! -d "${IM_ROOT}/ext/tbb" || ! -d "${IM_ROOT}/ext/nanogui/ext/eigen" ]]; then
  echo "error: IM_ROOT (${IM_ROOT}) is missing Instant Meshes sources or submodules (ext/tbb, ext/nanogui/ext/eigen)" >&2
  exit 1
fi

JOBS="$(nproc 2>/dev/null || echo 4)"

echo "==> Configuring meshsmith-quadremesh (Release, linux-x64)"
rm -rf "${BUILD_DIR}"
mkdir -p "${BUILD_DIR}"

cmake -S "${REPO_ROOT}/native/quadremesh/src" \
      -B "${BUILD_DIR}" \
      -DIM_ROOT="${IM_ROOT}" \
      -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_POLICY_VERSION_MINIMUM=3.5

echo "==> Building meshsmith-quadremesh (-j${JOBS})"
cmake --build "${BUILD_DIR}" --config Release --parallel "${JOBS}"

BIN_SRC="${BUILD_DIR}/meshsmith-quadremesh"
if [[ ! -f "${BIN_SRC}" ]]; then
  echo "error: build succeeded but binary not found at ${BIN_SRC}" >&2
  exit 1
fi

mkdir -p "$(dirname "${OUT_PATH}")"
install -m 0755 "${BIN_SRC}" "${OUT_PATH}"
if command -v strip >/dev/null 2>&1; then
  strip --strip-unneeded "${OUT_PATH}" || true
fi
chmod +x "${OUT_PATH}"

echo "==> Verifying ELF x86-64 binary and shared library dependencies"
FILE_INFO="$(file "${OUT_PATH}")"
echo "    file: ${FILE_INFO}"
if [[ "${FILE_INFO}" != *"ELF 64-bit"* ]] || [[ "${FILE_INFO}" != *"x86-64"* ]]; then
  echo "error: expected ELF 64-bit x86-64 executable, got: ${FILE_INFO}" >&2
  exit 1
fi

LDD_OUT="$(ldd "${OUT_PATH}")"
echo "${LDD_OUT}" | sed 's/^/    ldd: /'
if grep -q "not found" <<<"${LDD_OUT}"; then
  echo "error: missing shared library dependency in ${OUT_PATH}" >&2
  exit 1
fi

echo "==> Smoke-checking --help"
"${OUT_PATH}" --help >/dev/null

echo "==> Installed ${OUT_PATH} ($(stat -c%s "${OUT_PATH}") bytes)"
