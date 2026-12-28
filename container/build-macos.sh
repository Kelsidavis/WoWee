#!/bin/bash
# macOS cross-compile entrypoint - runs INSIDE the macos container.
# Toolchain: osxcross + Apple Clang, target: arm64-apple-darwin (default) or
#            x86_64-apple-darwin when MACOS_ARCH=x86_64.
# Bind-mounts:
#   /src  (ro) - project source
#   /out  (rw) - host ./build/macos

set -euo pipefail

SRC=/src
OUT=/out
NPROC=$(nproc)

# Arch selection: arm64 (Apple Silicon) is the default primary target.
ARCH="${MACOS_ARCH:-arm64}"
case "${ARCH}" in
    arm64)   VCPKG_TRIPLET=arm64-osx-cross  ;;
    x86_64)  VCPKG_TRIPLET=x64-osx-cross    ;;
    *)  echo "ERROR: unsupported MACOS_ARCH '${ARCH}'. Use arm64 or x86_64." ; exit 1 ;;
esac

# Auto-detect darwin target from osxcross binaries (e.g. arm64-apple-darwin24.5).
OSXCROSS_BIN=/opt/osxcross/target/bin
TARGET=$(basename "$(ls "${OSXCROSS_BIN}/${ARCH}-apple-darwin"*-clang 2>/dev/null | head -1)" | sed 's/-clang$//')
if [[ -z "${TARGET}" ]]; then
    echo "ERROR: could not find osxcross ${ARCH} compiler in ${OSXCROSS_BIN}" >&2
    exit 1
fi
echo "==> Detected osxcross target: ${TARGET}"

echo "==> [macos/${ARCH}] Copying source tree..."
# Of Data/, which can hold an extracted game, the build reads only the opcode tables
# (tools/gen_opcode_registry.py). The FidelityFX SDKs run to gigabytes too: the AMD
# backends are off by default (CMakeLists.txt) and nothing here turns them on.
mkdir -p /wowee-build-src
tar -C "${SRC}" -X "${SRC}/container/source-excludes.txt" -cf - . Data/opcodes \
    | tar -C /wowee-build-src -xf -

cd /wowee-build-src

echo "==> [macos/${ARCH}] Configuring with CMake (Release, Ninja, osxcross ${TARGET})..."
cmake -S . -B "${OUT}" \
    -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_SYSTEM_NAME=Darwin \
    -DCMAKE_OSX_ARCHITECTURES="${ARCH}" \
    -DCMAKE_OSX_DEPLOYMENT_TARGET="${MACOSX_DEPLOYMENT_TARGET:-13.0}" \
    -DCMAKE_C_COMPILER="${OSXCROSS_BIN}/${TARGET}-clang" \
    -DCMAKE_CXX_COMPILER="${OSXCROSS_BIN}/${TARGET}-clang++" \
    -DCMAKE_AR="${OSXCROSS_BIN}/${TARGET}-ar" \
    -DCMAKE_RANLIB="${OSXCROSS_BIN}/${TARGET}-ranlib" \
    -DCMAKE_TOOLCHAIN_FILE="${VCPKG_ROOT}/scripts/buildsystems/vcpkg.cmake" \
    -DVCPKG_TARGET_TRIPLET="${VCPKG_TRIPLET}" \
    -DVCPKG_OVERLAY_TRIPLETS=/opt/vcpkg-triplets \
    -DCMAKE_INTERPROCEDURAL_OPTIMIZATION=OFF \
    -DWOWEE_ENABLE_ASAN=OFF

echo "==> [macos/${ARCH}] Building with ${NPROC} cores..."
cmake --build "${OUT}" --parallel "${NPROC}"

echo ""
echo "==> [macos/${ARCH}] Build complete. Artifacts in: ./build/macos/"
echo "    Binary: ./build/macos/bin/wowee"
