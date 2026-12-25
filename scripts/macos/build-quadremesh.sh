#!/usr/bin/env bash
set -euo pipefail

# Build the headless Instant Meshes quad remesher (meshsmith-quadremesh) for macOS Apple Silicon (osx-arm64).
# Installs the verified Mach-O arm64 executable to native/quadremesh/osx-arm64/meshsmith-quadremesh.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
SRC_DIR="$REPO_ROOT/native/quadremesh/src"
OUT_DIR="$REPO_ROOT/native/quadremesh/osx-arm64"
OUT_BIN="$OUT_DIR/meshsmith-quadremesh"

if [[ "$(uname -s)" != "Darwin" ]]; then
  echo "error: build-quadremesh.sh must be run on macOS (detected $(uname -s))." >&2
  exit 1
fi

JOBS="${JOBS:-$(sysctl -n hw.ncpu 2>/dev/null || echo 4)}"
WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/meshsmith-quadremesh-XXXXXX")"
cleanup() {
  rm -rf "$WORK_DIR"
}
trap cleanup EXIT

IM_SOURCE="${IM_ROOT:-}"
CLONED_IM=0
if [[ -z "$IM_SOURCE" ]]; then
  IM_SOURCE="$WORK_DIR/instant-meshes"
  echo "[quadremesh] Cloning wjakob/instant-meshes (--recursive)..."
  git clone --recursive https://github.com/wjakob/instant-meshes.git "$IM_SOURCE"
  CLONED_IM=1
else
  if [[ ! -d "$IM_SOURCE/src" ]]; then
    echo "error: IM_ROOT='$IM_SOURCE' does not look like an instant-meshes checkout." >&2
    exit 1
  fi
  echo "[quadremesh] Using existing IM_ROOT=$IM_SOURCE"
fi

# Bundled Instant Meshes ext/tbb predates Apple Silicon arm64; patch the temporary clone
# cleanly if needed so tbb_machine.h routes macOS arm64 to gcc_generic.h and drops x86 flags.
if [[ "$CLONED_IM" -eq 1 && -d "$IM_SOURCE/ext/tbb" ]]; then
  python3 - "$IM_SOURCE/ext/tbb" <<'PY'
import pathlib, re, sys

tbb_root = pathlib.Path(sys.argv[1])

machine_h = tbb_root / "include" / "tbb" / "tbb_machine.h"
generic_h = tbb_root / "include" / "tbb" / "machine" / "gcc_generic.h"
if machine_h.is_file() and generic_h.is_file():
    text = machine_h.read_text(encoding="utf-8", errors="replace")
    apple_idx = text.find("#elif __APPLE__")
    if apple_idx != -1:
        end_idx = text.find("#elif ", apple_idx + len("#elif __APPLE__"))
        if end_idx == -1:
            end_idx = len(text)
        apple_block = text[apple_idx:end_idx]
        if "__arm64__" not in apple_block and "__aarch64__" not in apple_block:
            patched = apple_block.replace(
                "#    else\n#        error Unknown processor",
                "#    elif defined(__aarch64__) || defined(__arm64__)\n"
                "#        include \"machine/gcc_generic.h\"\n"
                "#    else\n#        error Unknown processor",
                1,
            )
            if patched == apple_block:
                patched = re.sub(
                    r"(#\s*else\s*\n\s*#\s*error\s+Unknown processor)",
                    "#    elif defined(__aarch64__) || defined(__arm64__)\n"
                    "#        include \"machine/gcc_generic.h\"\n\\1",
                    apple_block,
                    count=1,
                )
            if patched != apple_block:
                machine_h.write_text(text[:apple_idx] + patched + text[end_idx:], encoding="utf-8")
                print("[quadremesh] Patched ext/tbb/include/tbb/tbb_machine.h for Apple Silicon arm64")

tbb_cmake = tbb_root / "CMakeLists.txt"
if tbb_cmake.is_file():
    cmake_text = tbb_cmake.read_text(encoding="utf-8", errors="replace")
    updated = cmake_text.replace("-mrtm", "").replace("-mwaitpkg", "").replace("-m64", "")
    if updated != cmake_text:
        tbb_cmake.write_text(updated, encoding="utf-8")
        print("[quadremesh] Stripped x86-only compiler flags from ext/tbb/CMakeLists.txt")
PY
fi

BUILD_DIR="$WORK_DIR/build"
echo "[quadremesh] Configuring CMake for osx-arm64..."
cmake -S "$SRC_DIR" -B "$BUILD_DIR" \
  -DIM_ROOT="$IM_SOURCE" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_OSX_ARCHITECTURES=arm64 \
  -DCMAKE_POLICY_VERSION_MINIMUM=3.5

echo "[quadremesh] Building meshsmith-quadremesh (-j $JOBS)..."
cmake --build "$BUILD_DIR" --config Release -j "$JOBS"

BUILT_BIN="$BUILD_DIR/meshsmith-quadremesh"
if [[ ! -f "$BUILT_BIN" ]]; then
  echo "error: expected built binary at $BUILT_BIN" >&2
  exit 1
fi

FILE_DESC="$(file "$BUILT_BIN")"
echo "[quadremesh] file: $FILE_DESC"
if [[ "$FILE_DESC" != *"Mach-O 64-bit"* || "$FILE_DESC" != *"arm64"* ]]; then
  echo "error: $BUILT_BIN is not a Mach-O 64-bit arm64 executable." >&2
  exit 1
fi

mkdir -p "$OUT_DIR"
cp "$BUILT_BIN" "$OUT_BIN"
chmod 0755 "$OUT_BIN"

echo "[quadremesh] Dynamic library linkage (otool -L):"
otool -L "$OUT_BIN"

if [[ "$(uname -m)" == "arm64" ]]; then
  "$OUT_BIN" --help >/dev/null
  echo "[quadremesh] Smoke check (--help) passed."
fi

echo "[quadremesh] Installed: $OUT_BIN"
