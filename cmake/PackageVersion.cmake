# The version a package is made under: the client's own, less its "v". Read from the
# header cmake/GitVersion.cmake writes, so that the installer and the client it
# installs cannot name different versions (#261).
#
# A tree without a tag, such as a shallow clone, has only a commit for a version.
# A package cannot take that, and gets the fallback.
function(wowee_package_version out_var header fallback)
    set(_version "${fallback}")
    if(EXISTS "${header}")
        file(STRINGS "${header}" _line REGEX "kVersion = \"")
        if(_line MATCHES "\"v?([0-9]+\\.[0-9][^\"]*)\"")
            set(_version "${CMAKE_MATCH_1}")
        endif()
    endif()
    set(${out_var} "${_version}" PARENT_SCOPE)
endfunction()
