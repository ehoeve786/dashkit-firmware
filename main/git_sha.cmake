# Writes OUT (git_sha.h) with DASHKIT_GIT_SHA, the short commit of SRC ("-dirty" with uncommitted changes to tracked
# files, "unknown" without git). Run on every build by main/CMakeLists.txt; the file is rewritten only when the value
# changes, so an unchanged commit recompiles nothing.
execute_process(COMMAND git -C "${SRC}" rev-parse --short=7 HEAD
    OUTPUT_VARIABLE sha OUTPUT_STRIP_TRAILING_WHITESPACE RESULT_VARIABLE rc ERROR_QUIET)
if(NOT rc EQUAL 0 OR sha STREQUAL "")
    set(sha "unknown")
else()
    execute_process(COMMAND git -C "${SRC}" diff-index --quiet --ignore-submodules HEAD --
        RESULT_VARIABLE dirty ERROR_QUIET)
    if(NOT dirty EQUAL 0)
        set(sha "${sha}-dirty")
    endif()
endif()
set(content "#pragma once\n#define DASHKIT_GIT_SHA \"${sha}\"\n")
set(old "")
if(EXISTS "${OUT}")
    file(READ "${OUT}" old)
endif()
if(NOT old STREQUAL content)
    file(WRITE "${OUT}" "${content}")
endif()
