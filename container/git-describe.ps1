# git-describe.ps1 [checkout] - the PowerShell twin of git-describe.sh, for the
# run-*.ps1 scripts; see there. Returns "" without git or a checkout.

param(
    [string]$Root = "."
)

# The callers stop at any error, and Windows PowerShell takes a native program's
# stderr for one, even with 2>$null: a warning from git would lose the whole
# version, not just the "-dirty" or the branch.
$ErrorActionPreference = "Continue"

try {
    # safe.directory: the checkout may belong to another user.
    $describe = git -c 'safe.directory=*' -C $Root describe --tags --long --always 2>$null
    if ($LASTEXITCODE -ne 0 -or -not $describe) { return "" }
    $describe = "$describe".Trim()
    $changes = git -c 'safe.directory=*' -C $Root -c core.autocrlf=input --no-optional-locks `
        status --porcelain --untracked-files=no -- . ':(exclude)assets/shaders/*.spv' 2>$null
    if ($LASTEXITCODE -eq 0 -and $changes) { $describe += "-dirty" }
    $branch = git -c 'safe.directory=*' -C $Root branch --show-current 2>$null
    if ($LASTEXITCODE -eq 0 -and $branch) { $describe += " $branch" }
    return $describe
} catch {
    # No git here.
    return ""
}
