# Container Builds

Build WoWee for **Linux**, **macOS**, or **Windows** with a single command.  
All builds run inside Docker - no toolchains to install on your host.

## Prerequisites

- [Docker](https://docs.docker.com/get-docker/) (Docker Desktop on Windows/macOS, or Docker Engine on Linux)
- git, on the host: the build is of a clone with its submodules
  (`git clone --recurse-submodules`, or `git submodule update --init` in an
  existing clone), and the `run-*` scripts ask git for the version the build
  reports, as the images cannot (see [Version](#version))
- ~20 GB free disk space (toolchains + vcpkg packages are cached in the Docker image)

## Quick Start

Run **from the project root directory**.

### Linux (native amd64)

```bash
# Bash / Linux / macOS terminal
./container/run-linux.sh
```
```powershell
# PowerShell (Windows)
.\container\run-linux.ps1
```

Output: `build/linux/wowee-<version>-<arch>.AppImage`
It carries the libraries from the image (Ubuntu 26.04, SDL3 3.4) instead of using
the host's; only glibc and the graphics stack, with a Vulkan 1.3 driver, come
from the machine that runs it. That glibc has to be 2.43 or newer, as on Ubuntu
26.04 or Fedora 44: the image's libraries and the client are built against it.
The release AppImages are built on Ubuntu 26.04 too. See
`container/appimage/build-appimage.sh` for what goes into it.

The build needs no network access: the image brings linuxdeploy, appimagetool
and the AppImage runtime, at pinned versions checked against their SHA-256
hashes, and `run-linux.sh` passes in the version, worked out with the host's git.
The image's Mesa drivers cannot load: an empty `mesa-libgallium` package stands
in for their shared core and the LLVM it brings, as nothing in a build loads
them (see `builder-linux.Dockerfile`).

The CMake build tree lives in a Docker volume rather than on the host, so a
second run compiles only what changed. Each checkout has its own,
`wowee-linux-build-<hash of its path>`; the script prints the name, and `docker
volume rm <name>` starts from scratch, or frees the space (`docker volume ls`
lists them) once the checkout is gone. A tree left by an image with another
distribution or compiler is started over on its own: neither CMake's cached
library paths nor object files carry over.

### macOS (cross-compile, arm64 default)

```bash
./container/run-macos.sh
```
```powershell
.\container\run-macos.ps1
```

Output: `build/macos/bin/wowee`

For Intel (x86_64):
```bash
MACOS_ARCH=x86_64 ./container/run-macos.sh
```
```powershell
.\container\run-macos.ps1 -Arch x86_64
```

### Windows (cross-compile, x86_64)

```bash
./container/run-windows.sh
```
```powershell
.\container\run-windows.ps1
```

Output: `build/windows/bin/wowee.exe`

## Options

| Option | Bash | PowerShell | Description |
|--------|------|------------|-------------|
| Rebuild image | `--rebuild-image` | `-RebuildImage` | Force a fresh Docker image build |
| macOS arch | `MACOS_ARCH=x86_64` | `-Arch x86_64` | Build for Intel instead of Apple Silicon |

The container builds leave the FidelityFX SDKs out: the AMD backends are off by
default (`CMakeLists.txt`) and none of the builds turns them on.

## Version

Built from a tagged commit, the client reports the tag: `v3.1.56 (built
2026-12-13)`. Any other build reports its commit and branch instead: `4ea3aba8 on
master (built 2026-12-13)`, or `4ea3aba8 on master with uncommitted changes
(built 2026-12-13)`. The branch is left out when none is checked out. The
compiled shaders (`assets/shaders/*.spv`), which a build rewrites, do not count as
changes, and neither do line endings, which Git for Windows checks out as CRLF.

The images build a copy of the tree without `.git`, and the Linux image has no
git at all, so the `run-*` scripts work this out on the host with
`git-describe.sh` (`git-describe.ps1` from PowerShell) and pass it in as
`WOWEE_GIT_DESCRIBE`; `cmake/GitVersion.cmake` turns it into the version, as it
does from git itself in a native build. The AppImage is named after it too:
`wowee-v3.1.56-119-g4ea3aba8-dirty-x86_64.AppImage`. Without git on the host,
the client reports `unknown` and the AppImage is named
`wowee-dev-<arch>.AppImage`.

## Docker Image Caching

The first build takes longer because Docker builds the toolchain image (installing compilers, vcpkg packages, etc.). Subsequent builds reuse the cached image and only run the compilation step.

An existing Linux image is rebuilt on its own when it does not carry the current
revision label (`IMAGE_REV` in `run-linux.sh`), as after the move to Ubuntu
26.04. Rebuild it yourself after a later change to the image, or to force a full
image rebuild:
```bash
./container/run-linux.sh --rebuild-image
```

## Output Locations

| Target | Binary | Size    |
|--------|--------|---------|
| Linux | `build/linux/wowee-<version>-<arch>.AppImage` | ~89 MB |
| macOS | `build/macos/bin/wowee` | ~40 MB  |
| Windows | `build/windows/bin/wowee.exe` | ~135 MB |

## File Structure

```
container/
├── run-linux.sh / .ps1          # Host launchers (bash / PowerShell)
├── run-macos.sh / .ps1
├── run-windows.sh / .ps1
├── git-describe.sh / .ps1       # What the version is made from, for the launchers
├── build-linux.sh               # Container entrypoints (run inside Docker)
├── build-macos.sh
├── build-windows.sh
├── source-excludes.txt          # What the entrypoints do not copy into the container
├── builder-linux.Dockerfile     # Docker image definitions
├── builder-macos.Dockerfile
├── builder-windows.Dockerfile
├── macos/
│   ├── sdk-fetcher.py           # Auto-fetches macOS SDK from Apple's catalog
│   ├── osxcross-toolchain.cmake # CMake toolchain for osxcross
│   └── triplets/                # vcpkg cross-compile triplets
│       ├── arm64-osx-cross.cmake
│       └── x64-osx-cross.cmake
├── appimage/                    # Linux AppImage packaging
│   ├── build-appimage.sh        # Packages a build tree as an AppImage
│   ├── AppRun                   # Entry point inside the AppImage
│   └── wowee.desktop            # Desktop entry inside the AppImage
├── README.md                    # This file
└── FLOW.md                      # Detailed build flow documentation
```

## Troubleshooting

**"docker is not installed or not in PATH"**  
Install Docker and ensure the `docker` command is available in your terminal.

**Build fails on first run**  
Some vcpkg packages (ffmpeg, SDL3) take a while to compile. Ensure you have enough RAM (4 GB+) and disk space.

**macOS build: "could not find osxcross compiler"**  
The Docker image may not have built correctly. Run with `--rebuild-image` to rebuild from scratch.

**Windows build: linker errors about vulkan-1.dll**  
The build script auto-generates a Vulkan import library. If this fails, ensure the Docker image has `libvulkan-dev` installed (it should, by default).
