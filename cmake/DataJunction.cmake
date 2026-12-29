# Make LINK_PATH a directory junction to LINK_TARGET on a Windows host, unless
# something is already there. Run with cmake -P after wowee is linked.
if(EXISTS "${LINK_PATH}")
    return()
endif()
file(TO_NATIVE_PATH "${LINK_PATH}" link)
file(TO_NATIVE_PATH "${LINK_TARGET}" target)
execute_process(
    COMMAND cmd /c mklink /J "${link}" "${target}"
    RESULT_VARIABLE result
    OUTPUT_QUIET
    ERROR_VARIABLE error)
if(NOT result EQUAL 0)
    message(WARNING "Could not link ${link} to ${target}: ${error}\n"
                    "Without it the client finds no expansion profiles.")
endif()
