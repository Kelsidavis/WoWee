# run-linux.ps1 - Build WoWee for Linux (amd64) inside a Docker container.
#
# The build leaves one file: build\linux\wowee-<version>-<arch>.AppImage.
#
# Usage (run from project root):
#   .\container\run-linux.ps1 [-RebuildImage]
#
# The CMake build tree is kept in a Docker volume, one per checkout, so a second run
# compiles only what changed. `docker volume rm <the name it prints>` starts over.

param(
    [switch]$RebuildImage
)

$ErrorActionPreference = "Stop"

$ScriptDir   = Split-Path -Parent $MyInvocation.MyCommand.Definition
$ProjectRoot = (Resolve-Path "$ScriptDir\..").Path

$ImageName   = "wowee-builder-linux"
# One per checkout: they are all built at the same path in the container, so ninja
# would take another's newer objects for up to date.
$rootHash    = [Security.Cryptography.SHA256]::Create().ComputeHash([Text.Encoding]::UTF8.GetBytes($ProjectRoot))
$BuildVolume = "wowee-linux-build-" + [BitConverter]::ToString($rootHash, 0, 4).Replace("-", "").ToLower()
$BuildOutput = "$ProjectRoot\build\linux"

# Revision label of the builder image: an image without the current one is
# rebuilt instead of run. Changing it rebuilds every existing image.
$ImageRev    = "ubuntu-26.04-2"

# Verify Docker is available
if (-not (Get-Command docker -ErrorAction SilentlyContinue)) {
    Write-Error "docker is not installed or not in PATH."
    exit 1
}

# The image's ID, if it is there with the current revision label. Not from `docker
# image inspect`, whose "No such image" on stderr stops Windows PowerShell here.
$imageCurrent = docker images -q --filter "reference=${ImageName}:latest" --filter "label=wowee.builder.rev=$ImageRev"

# Build the image (skip if present, current, and -RebuildImage not given)
if ($RebuildImage -or -not $imageCurrent) {
    Write-Host "==> Building Docker image: $ImageName"
    docker build `
        -f "$ScriptDir\builder-linux.Dockerfile" `
        --label "wowee.builder.rev=$ImageRev" `
        -t $ImageName `
        "$ScriptDir"
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
} else {
    Write-Host "==> Using existing Docker image: $ImageName"
}

# Create output directory on the host
New-Item -ItemType Directory -Force -Path $BuildOutput | Out-Null

# What the client's version and the AppImage's name are made from. Worked out here:
# the image has no git, and a worktree's .git points outside the mount.
$GitDescribe = & "$ScriptDir\git-describe.ps1" $ProjectRoot

Write-Host "==> Starting Linux build (output: $BuildOutput, build tree: volume $BuildVolume)"

$dockerArgs = @(
    "run", "--rm",
    "--mount", "type=bind,src=$ProjectRoot,dst=/src,readonly",
    "--mount", "type=bind,src=$BuildOutput,dst=/out",
    "--mount", "type=volume,src=$BuildVolume,dst=/build",
    "--env", "WOWEE_GIT_DESCRIBE=$GitDescribe",
    $ImageName
)

& docker @dockerArgs
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

$appImages = @(Get-ChildItem -Path $BuildOutput -Filter "wowee-*.AppImage" -File)
if ($appImages.Count -eq 0) {
    Write-Error "the container finished but left no AppImage in $BuildOutput."
    exit 1
}
Write-Host "==> Linux build complete: $($appImages.FullName -join ', ')"
