#!/usr/bin/env bash
set -euo pipefail

# Build ABI-exact Assimp v4.1.0 (FBX-only) as libassimp.dylib for macOS Apple Silicon (osx-arm64).
# AssimpNet 4.1.0 ships only osx-x64 on NuGet; building v4.1.0 natively enables FBX import on arm64.
# Installs the verified Mach-O arm64 shared library to native/assimp/osx-arm64/libassimp.dylib.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
OUT_DIR="$REPO_ROOT/native/assimp/osx-arm64"
OUT_LIB="$OUT_DIR/libassimp.dylib"

if [[ "$(uname -s)" != "Darwin" ]]; then
  echo "error: build-assimp.sh must be run on macOS (detected $(uname -s))." >&2
  exit 1
fi

JOBS="${JOBS:-$(sysctl -n hw.ncpu 2>/dev/null || echo 4)}"
WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/meshsmith-assimp-XXXXXX")"
cleanup() {
  rm -rf "$WORK_DIR"
}
trap cleanup EXIT

ASSIMP_DIR="${ASSIMP_SRC:-}"
CLONED_ASSIMP=0
if [[ -z "$ASSIMP_DIR" ]]; then
  ASSIMP_DIR="$WORK_DIR/assimp"
  echo "[assimp] Cloning assimp/assimp tag v4.1.0..."
  git clone --depth 1 --branch v4.1.0 https://github.com/assimp/assimp.git "$ASSIMP_DIR"
  CLONED_ASSIMP=1
else
  if [[ ! -f "$ASSIMP_DIR/CMakeLists.txt" ]]; then
    echo "error: ASSIMP_SRC='$ASSIMP_DIR' does not contain CMakeLists.txt." >&2
    exit 1
  fi
  echo "[assimp] Using existing ASSIMP_SRC=$ASSIMP_DIR"
fi

# Assimp v4.1.0 bundles legacy zlib whose zutil.h defines `#define fdopen(fd,mode) NULL`
# under TARGET_OS_MAC, breaking Xcode 15/16 macOS SDK <stdio.h>. Neutralize in the temp clone.
if [[ "$CLONED_ASSIMP" -eq 1 && -f "$ASSIMP_DIR/contrib/zlib/zutil.h" ]]; then
  python3 - "$ASSIMP_DIR/contrib/zlib/zutil.h" <<'PY'
import pathlib, sys

zutil = pathlib.Path(sys.argv[1])
text = zutil.read_text(encoding="utf-8", errors="replace")
needle = "#    define fdopen(fd,mode) NULL /* No fdopen() */"
if needle in text:
    zutil.write_text(text.replace(needle, "/* fdopen macro disabled for modern macOS SDK */"), encoding="utf-8")
    print("[assimp] Patched contrib/zlib/zutil.h fdopen macro for modern macOS SDK")
else:
    import re
    patched, count = re.subn(
        r"#\s*define\s+fdopen\s*\(\s*fd\s*,\s*mode\s*\)\s*NULL[^\n]*",
        "/* fdopen macro disabled for modern macOS SDK */",
        text,
    )
    if count:
        zutil.write_text(patched, encoding="utf-8")
        print("[assimp] Patched contrib/zlib/zutil.h fdopen macro for modern macOS SDK")
PY
fi

# CMake 4.x removed OLD behavior for legacy policies (e.g. CMP0048 in contrib/zlib/CMakeLists.txt).
if [[ "$CLONED_ASSIMP" -eq 1 ]]; then
  python3 - "$ASSIMP_DIR" <<'PY'
import pathlib, re, sys

root = pathlib.Path(sys.argv[1])
pattern = re.compile(r"cmake_policy\s*\(\s*SET\s+(CMP\d+)\s+OLD\s*\)")
for cm in root.rglob("CMakeLists.txt"):
    text = cm.read_text(encoding="utf-8", errors="replace")
    patched, count = pattern.subn(r"cmake_policy(SET \1 NEW)", text)
    if count:
        cm.write_text(patched, encoding="utf-8")
        print(f"[assimp] Updated {count} legacy OLD cmake_policy call(s) in {cm.relative_to(root)}")
PY
fi

BUILD_DIR="$WORK_DIR/build"
echo "[assimp] Configuring Assimp v4.1.0 (FBX-only) for osx-arm64..."
cmake -S "$ASSIMP_DIR" -B "$BUILD_DIR" \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_SHARED_LIBS=ON \
  -DASSIMP_BUILD_ALL_IMPORTERS_BY_DEFAULT=OFF \
  -DASSIMP_BUILD_FBX_IMPORTER=ON \
  -DASSIMP_NO_EXPORT=ON \
  -DASSIMP_BUILD_ZLIB=ON \
  -DASSIMP_BUILD_TESTS=OFF \
  -DASSIMP_BUILD_ASSIMP_TOOLS=OFF \
  -DASSIMP_WARNINGS_AS_ERRORS=OFF \
  -DCMAKE_C_FLAGS="-std=gnu11 -Wno-error -Wno-implicit-function-declaration" \
  -DCMAKE_CXX_FLAGS="-Wno-error -Wno-deprecated-declarations" \
  -DCMAKE_OSX_ARCHITECTURES=arm64 \
  -DCMAKE_POLICY_VERSION_MINIMUM=3.5

echo "[assimp] Building libassimp.dylib (-j $JOBS)..."
cmake --build "$BUILD_DIR" --config Release --target assimp -j "$JOBS"

BUILT_LIB=""
for candidate in \
  "$BUILD_DIR/code/libassimp.dylib" \
  "$BUILD_DIR/bin/libassimp.dylib" \
  "$BUILD_DIR/lib/libassimp.dylib"; do
  if [[ -e "$candidate" ]]; then
    BUILT_LIB="$candidate"
    break
  fi
done

if [[ -z "$BUILT_LIB" ]]; then
  echo "error: could not locate built libassimp.dylib under $BUILD_DIR" >&2
  find "$BUILD_DIR" -maxdepth 3 -name 'libassimp*' >&2 || true
  exit 1
fi

mkdir -p "$OUT_DIR"
cp -L "$BUILT_LIB" "$OUT_LIB"
chmod 0755 "$OUT_LIB"

# Normalize install_name to @rpath/libassimp.dylib and re-apply an ad-hoc signature
# (required on Apple Silicon arm64 after install_name_tool modifies Mach-O load commands).
install_name_tool -id "@rpath/libassimp.dylib" "$OUT_LIB"
if command -v codesign >/dev/null 2>&1; then
  codesign --force --sign - "$OUT_LIB"
fi

FILE_DESC="$(file "$OUT_LIB")"
echo "[assimp] file: $FILE_DESC"
if [[ "$FILE_DESC" != *"Mach-O 64-bit"* || "$FILE_DESC" != *"arm64"* ]]; then
  echo "error: $OUT_LIB is not a Mach-O 64-bit arm64 shared library." >&2
  exit 1
fi

echo "[assimp] Dynamic library linkage (otool -L):"
OTOOL_OUT="$(otool -L "$OUT_LIB")"
echo "$OTOOL_OUT"
if echo "$OTOOL_OUT" | grep -Eq '(/opt/homebrew/|/usr/local/)'; then
  echo "error: $OUT_LIB links against non-system Homebrew/local libraries." >&2
  exit 1
fi

echo "[assimp] Installed: $OUT_LIB"
