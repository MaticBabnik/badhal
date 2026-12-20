# BadHAL SDK entry point. Include this BEFORE project(), then call
# badhal_init() AFTER project(). (badhal_import.cmake does the include for you.)

cmake_minimum_required(VERSION 3.24)

if (DEFINED _BADHAL_INIT_INCLUDED)
    return()
endif()
set(_BADHAL_INIT_INCLUDED 1)

get_filename_component(BADHAL_PATH "${CMAKE_CURRENT_LIST_DIR}" REALPATH)
set(BADHAL_PATH "${BADHAL_PATH}" CACHE PATH "Path to the BadHAL SDK" FORCE)

if (NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "${BADHAL_PATH}/cmake/toolchain.cmake")
endif()

set(CMAKE_C_STANDARD 23)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

include("${BADHAL_PATH}/cmake/badhal_utils.cmake")

# Call after project(). Defines all BadHAL modules as INTERFACE libraries;
# link the ones you need with target_link_libraries().
#
# Default codegen flags are added here rather than in the toolchain file since
# -flto breaks CMake's compiler detection. They go before CMAKE_BUILD_TYPE and
# per-target options on the command line, so those can still override them.
set(BADHAL_OPT_FLAGS
    -g3
    -O3
    -flto
    -gdwarf
    -mno-unaligned-access # stop myself from pulling out my hair
)

macro(badhal_init)
    if (NOT TARGET badhal_hal)
        string(REPLACE ";" " " _badhal_opt_flags "${BADHAL_OPT_FLAGS}")
        string(APPEND CMAKE_C_FLAGS " ${_badhal_opt_flags}")
        string(APPEND CMAKE_ASM_FLAGS " ${_badhal_opt_flags}")
        string(APPEND CMAKE_EXE_LINKER_FLAGS " ${_badhal_opt_flags}")

        add_subdirectory("${BADHAL_PATH}/src" badhal)
        cmake_language(DEFER DIRECTORY "${CMAKE_SOURCE_DIR}"
            CALL _badhal_check_burn_target
        )
    endif()
endmacro()
