#!/usr/bin/env bash
# git-describe.sh [checkout] - print what the version of a build is made from:
# `git describe --tags --long --always`, plus "-dirty" when tracked files other than
# the compiled shaders differ from HEAD in more than line endings, and the branch, if
# one is checked out: "v3.1.56-119-g4ea3aba8-dirty master". Prints nothing without git
# or a checkout.
#
# The run-*.sh scripts pass it into the containers, which cannot ask git, as
# WOWEE_GIT_DESCRIBE. cmake/GitVersion.cmake makes the client's version from it,
# does the same itself where it has git, and says why. git-describe.ps1 is the
# PowerShell twin.

set -uo pipefail

root="${1:-.}"
# safe.directory: the checkout may belong to another user.
git_root() { git -c safe.directory='*' -C "$root" "$@"; }

describe="$(git_root describe --tags --long --always 2>/dev/null)" || exit 0
if [ -n "$(git_root -c core.autocrlf=input --no-optional-locks status --porcelain \
        --untracked-files=no -- . ':(exclude)assets/shaders/*.spv' 2>/dev/null)" ]; then
    describe+="-dirty"
fi
branch="$(git_root branch --show-current 2>/dev/null)"
printf '%s\n' "$describe${branch:+ $branch}"
