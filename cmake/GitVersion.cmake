# Writes core/version.hpp: the version the client reports is the tag of the commit
# it is built from, or that commit and its branch when it has no tag or the tree has
# uncommitted changes.
#
# Run as a script (cmake -P) from a build-time custom target, not just at configure
# time - otherwise a new tag or commit would not change the binary until someone
# happened to re-run cmake.
#
# Expects: SRC_DIR, IN_FILE, OUT_FILE
#
# Made from `git describe --tags --long --always`, plus "-dirty" when tracked files
# differ from HEAD, and the branch, if one is checked out:
# "v3.1.56-119-g4ea3aba8-dirty master", or only "4ea3aba8 master" without a tag.
# Not counted as changes:
# - Compiled shaders: the build writes them next to the GLSL, and glslc releases
#   differ in their output, so every build after the first would count as changed,
#   even in a fresh clone.
# - Line endings: Git for Windows checks text files out with CRLF (by default and on
#   GitHub's runners). A git without its settings, such as WSL's or MSYS2's (which
#   CMake finds in an MSYS2 shell), would take them all for changed.
#
# WOWEE_GIT_DESCRIBE in the environment replaces asking git. The container builds
# set it, as they copy the tree without .git and the Linux image has no git:
# container/git-describe.sh or .ps1 work it out on the host in the same way.

set(_describe "$ENV{WOWEE_GIT_DESCRIBE}")
if(_describe STREQUAL "")
    find_package(Git QUIET)
    if(GIT_FOUND)
        # They print nothing when they fail. safe.directory: the checkout may belong
        # to another user.
        execute_process(
            COMMAND ${GIT_EXECUTABLE} -c safe.directory=* describe --tags --long --always
            WORKING_DIRECTORY ${SRC_DIR}
            OUTPUT_VARIABLE _describe
            OUTPUT_STRIP_TRAILING_WHITESPACE
            ERROR_QUIET
        )
        # --no-optional-locks: this runs on every build, and must not hold the index
        # lock against a git command running beside it.
        # core.autocrlf=input: compare text files as git stores them, with LF.
        execute_process(
            COMMAND ${GIT_EXECUTABLE} -c safe.directory=* -c core.autocrlf=input
                    --no-optional-locks status --porcelain --untracked-files=no
                    -- . ":(exclude)assets/shaders/*.spv"
            WORKING_DIRECTORY ${SRC_DIR}
            OUTPUT_VARIABLE _changes
            ERROR_QUIET
        )
        execute_process(
            COMMAND ${GIT_EXECUTABLE} -c safe.directory=* branch --show-current
            WORKING_DIRECTORY ${SRC_DIR}
            OUTPUT_VARIABLE _branch
            OUTPUT_STRIP_TRAILING_WHITESPACE
            ERROR_QUIET
        )
        if(NOT _describe STREQUAL "" AND NOT _changes STREQUAL "")
            string(APPEND _describe "-dirty")
        endif()
        if(NOT _describe STREQUAL "" AND NOT _branch STREQUAL "")
            string(APPEND _describe " ${_branch}")
        endif()
    endif()
endif()

# Neither a tag nor a branch can have a space in its name.
set(_branch "")
if(_describe MATCHES "^([^ ]+) (.+)$")
    set(_describe "${CMAKE_MATCH_1}")
    set(_branch "${CMAKE_MATCH_2}")
endif()

# WOWEE_GIT_VERSION is the last tag, for the update check. WOWEE_GIT_SHOWN is what
# the player sees: the tag of a release, else the commit it was built from.
#
# Tag, commits since, commit, changes. Matched from the end: a tag may have dashes
# of its own ("v2.0.3-preview").
set(WOWEE_GIT_VERSION "unknown")
set(_commit "")
set(_dirty "")
if(_describe MATCHES "^(.+)-([0-9]+)-g([0-9a-f]+)(-dirty)?$")
    set(WOWEE_GIT_VERSION "${CMAKE_MATCH_1}")
    set(_dirty "${CMAKE_MATCH_4}")
    if(NOT CMAKE_MATCH_2 EQUAL 0 OR NOT _dirty STREQUAL "")
        set(_commit "${CMAKE_MATCH_3}")
    endif()
elseif(_describe MATCHES "^([0-9a-f]+)(-dirty)?$")
    # No tag (shallow clone, fresh fork): the commit is the version.
    set(WOWEE_GIT_VERSION "${CMAKE_MATCH_1}")
    set(_commit "${CMAKE_MATCH_1}")
    set(_dirty "${CMAKE_MATCH_2}")
elseif(NOT _describe STREQUAL "")
    # Anything else in WOWEE_GIT_DESCRIBE, such as a bare tag, is used as it is.
    set(WOWEE_GIT_VERSION "${_describe}")
endif()

set(WOWEE_GIT_SHOWN "${WOWEE_GIT_VERSION}")
if(NOT _commit STREQUAL "")
    # "4ea3aba8 on master with uncommitted changes"
    set(WOWEE_GIT_SHOWN "${_commit}")
    if(NOT _branch STREQUAL "")
        string(APPEND WOWEE_GIT_SHOWN " on ${_branch}")
    endif()
    if(NOT _dirty STREQUAL "")
        string(APPEND WOWEE_GIT_SHOWN " with uncommitted changes")
    endif()
endif()

# They go into C++ string literals.
foreach(_text WOWEE_GIT_VERSION WOWEE_GIT_SHOWN)
    string(REPLACE "\\" "\\\\" ${_text} "${${_text}}")
    string(REPLACE "\"" "\\\"" ${_text} "${${_text}}")
endforeach()

# Date only, no clock time: a timestamp would differ on every build and force a
# recompile of everything including this header.
string(TIMESTAMP WOWEE_BUILD_DATE "%Y-%m-%d" UTC)

# Leaves the header alone unless the version changed; rewriting it every build
# would rebuild every translation unit that includes it.
configure_file(${IN_FILE} ${OUT_FILE} @ONLY)
