#!/usr/bin/env bash
# run-linux.sh - Build WoWee for Linux (amd64) inside a Docker container.
#
# The build leaves one file: build/linux/wowee-<version>-<arch>.AppImage.
#
# Usage (run from project root):
#   ./container/run-linux.sh [--rebuild-image]
#
# The CMake build tree is kept in a Docker volume, one per checkout, so a second run
# compiles only what changed. `docker volume rm <the name it prints>` starts over.
#
# Environment variables:
#   REBUILD_IMAGE       - Set to 1 to force a fresh docker build (same as --rebuild-image)

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

IMAGE_NAME="wowee-builder-linux"
# One per checkout: they are all built at the same path in the container, so ninja
# would take another's newer objects for up to date.
BUILD_VOLUME="wowee-linux-build-$(printf '%s' "$PROJECT_ROOT" | cksum | cut -d' ' -f1)"
BUILD_OUTPUT="${PROJECT_ROOT}/build/linux"

# Revision label of the builder image: an image without the current one is
# rebuilt instead of run. Changing it rebuilds every existing image.
IMAGE_REV="ubuntu-26.04-2"

# Parse arguments
REBUILD_IMAGE="${REBUILD_IMAGE:-0}"
for arg in "$@"; do
  case "$arg" in
    --rebuild-image) REBUILD_IMAGE=1 ;;
    *) echo "Unknown argument: $arg" >&2; exit 1 ;;
  esac
done

# Verify Docker is available
if ! command -v docker &>/dev/null; then
  echo "Error: docker is not installed or not in PATH." >&2
  exit 1
fi

image_is_current() {
  [[ -n "$(docker images -q --filter "reference=${IMAGE_NAME}:latest" \
        --filter "label=wowee.builder.rev=${IMAGE_REV}")" ]]
}

# Build the image (skip if present, current, and --rebuild-image not given)
if [[ "$REBUILD_IMAGE" == "1" ]] || ! image_is_current; then
  echo "==> Building Docker image: ${IMAGE_NAME}"
  docker build \
    -f "${SCRIPT_DIR}/builder-linux.Dockerfile" \
    --label "wowee.builder.rev=${IMAGE_REV}" \
    -t "$IMAGE_NAME" \
    "${SCRIPT_DIR}"
else
  echo "==> Using existing Docker image: ${IMAGE_NAME}"
fi

# Create output directory on the host
mkdir -p "$BUILD_OUTPUT"

# What the client's version and the AppImage's name are made from. Worked out here:
# the image has no git, and a worktree's .git points outside the mount.
WOWEE_GIT_DESCRIBE="$("${SCRIPT_DIR}/git-describe.sh" "${PROJECT_ROOT}")"

echo "==> Starting Linux build (output: ${BUILD_OUTPUT}, build tree: volume ${BUILD_VOLUME})"

docker run --rm \
  --mount "type=bind,src=${PROJECT_ROOT},dst=/src,readonly" \
  --mount "type=bind,src=${BUILD_OUTPUT},dst=/out" \
  --mount "type=volume,src=${BUILD_VOLUME},dst=/build" \
  --env "WOWEE_GIT_DESCRIBE=${WOWEE_GIT_DESCRIBE}" \
  "$IMAGE_NAME"

# An unmatched pattern must give an empty array, not itself, for the check below.
shopt -s nullglob
APPIMAGES=("${BUILD_OUTPUT}"/wowee-*.AppImage)
if (( ${#APPIMAGES[@]} == 0 )); then
  echo "Error: the container finished but left no AppImage in ${BUILD_OUTPUT}." >&2
  exit 1
fi
echo "==> Linux build complete: ${APPIMAGES[*]}"
