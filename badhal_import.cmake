# Copy this file into your project and include it BEFORE project():
#
#   cmake_minimum_required(VERSION 3.24)
#   include(badhal_import.cmake)
#   project(my_app C ASM)
#   badhal_init()
#
# The SDK is located via (in order): -DBADHAL_PATH=..., $ENV{BADHAL_PATH},
# or fetched from git when BADHAL_FETCH_FROM_GIT is ON.

if (DEFINED ENV{BADHAL_PATH} AND (NOT BADHAL_PATH))
    set(BADHAL_PATH $ENV{BADHAL_PATH})
    message(STATUS "Using BADHAL_PATH from environment ('${BADHAL_PATH}')")
endif()

if (DEFINED ENV{BADHAL_FETCH_FROM_GIT} AND (NOT BADHAL_FETCH_FROM_GIT))
    set(BADHAL_FETCH_FROM_GIT $ENV{BADHAL_FETCH_FROM_GIT})
endif()

set(BADHAL_PATH "${BADHAL_PATH}" CACHE PATH "Path to the BadHAL SDK")
set(BADHAL_FETCH_FROM_GIT "${BADHAL_FETCH_FROM_GIT}" CACHE BOOL "Fetch BadHAL from git if BADHAL_PATH is not set")
set(BADHAL_GIT_URL "" CACHE STRING "Git URL to fetch BadHAL from")
set(BADHAL_GIT_TAG "main" CACHE STRING "Git branch/tag/commit to fetch BadHAL from")

if (NOT BADHAL_PATH)
    if (BADHAL_FETCH_FROM_GIT)
        if (NOT BADHAL_GIT_URL)
            message(FATAL_ERROR "BADHAL_FETCH_FROM_GIT is set but BADHAL_GIT_URL is empty")
        endif()
        include(FetchContent)
        FetchContent_Declare(badhal
            GIT_REPOSITORY ${BADHAL_GIT_URL}
            GIT_TAG ${BADHAL_GIT_TAG}
        )
        FetchContent_GetProperties(badhal)
        if (NOT badhal_POPULATED)
            message(STATUS "Downloading BadHAL")
            FetchContent_Populate(badhal)
        endif()
        set(BADHAL_PATH ${badhal_SOURCE_DIR})
    else()
        message(FATAL_ERROR
            "BadHAL location was not specified. Set BADHAL_PATH (cmake -D or env), "
            "or set BADHAL_FETCH_FROM_GIT and BADHAL_GIT_URL."
        )
    endif()
endif()

get_filename_component(BADHAL_PATH "${BADHAL_PATH}" REALPATH BASE_DIR "${CMAKE_BINARY_DIR}")
if (NOT EXISTS "${BADHAL_PATH}/badhal_init.cmake")
    message(FATAL_ERROR "'${BADHAL_PATH}' does not look like a BadHAL checkout (no badhal_init.cmake)")
endif()

include("${BADHAL_PATH}/badhal_init.cmake")
