#!/bin/bash
# Linux amd64 build entrypoint - runs INSIDE the linux container.
# Mounts:
#   /src   (ro)     - project source
#   /out   (rw)     - host ./build/linux; receives the AppImage and nothing else
#   /build (volume) - the CMake build tree, kept between runs so the next one
#                     compiles only what changed
#
# Needs no network and no git: the image has the AppImage tools, and run-linux.sh
# asks the host's git for the version (WOWEE_GIT_DESCRIBE, see git-describe.sh).

set -euo pipefail

SRC=/src
OUT=/out
BUILD=/build
NPROC=$(nproc)

# Start over a build tree another image left. CMake caches library paths this image
# may not have (24.04's /usr/lib/libstorm.so is in /usr/lib/x86_64-linux-gnu/ on
# 26.04), and object files, LTO bytecode above all, do not mix between compilers.
# shellcheck source=/dev/null
BUILDER_ID="$(. /etc/os-release && echo "${ID}-${VERSION_ID}") $(dpkg --print-architecture) gcc-$(gcc -dumpfullversion)"
mkdir -p "${BUILD}"
if [ "$(cat "${BUILD}/.wowee-builder" 2>/dev/null)" != "${BUILDER_ID}" ]; then
    if [ -n "$(ls -A "${BUILD}")" ]; then
        echo "==> [linux] Build tree is from another image; starting it over"
        find "${BUILD}" -mindepth 1 -delete
    fi
    echo "${BUILDER_ID}" > "${BUILD}/.wowee-builder"
fi

echo "==> [linux] Copying source tree..."
# Of Data/, which can hold an extracted game, the build reads only the opcode tables
# (tools/gen_opcode_registry.py). The FidelityFX SDKs run to gigabytes too: the AMD
# backends are off by default (CMakeLists.txt) and nothing here turns them on.
mkdir -p /wowee-build-src
tar -C "${SRC}" -X "${SRC}/container/source-excludes.txt" -cf - . Data/opcodes \
    | tar -C /wowee-build-src -xf -

cd /wowee-build-src

# WOWEE_BUILD_TESTS=OFF to not compile tests as they aren't needed here
echo "==> [linux] Configuring with CMake (Release, Ninja)..."
cmake -S . -B "${BUILD}" \
    -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_C_COMPILER=gcc \
    -DCMAKE_CXX_COMPILER=g++ \
    -DCMAKE_INTERPROCEDURAL_OPTIMIZATION=ON \
    -DWOWEE_BUILD_TESTS=OFF

echo "==> [linux] Building with ${NPROC} cores..."
cmake --build "${BUILD}" --parallel "${NPROC}"

echo "==> [linux] Packaging the AppImage..."
# Run from the mounted checkout: the copy being built here has neither .git nor container/.
"${SRC}/container/appimage/build-appimage.sh" "${BUILD}"

# Replace whatever an earlier run left in /out with this build's AppImage.
rm -f "${OUT}"/wowee-*.AppImage
install -m 755 "${BUILD}"/wowee-*.AppImage "${OUT}/"

echo ""
echo "==> [linux] Build complete."
ls -1 "${OUT}"/wowee-*.AppImage
