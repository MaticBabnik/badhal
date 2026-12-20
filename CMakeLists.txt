# Builds the in-tree examples. For your own app see badhal_import.cmake.
cmake_minimum_required(VERSION 3.24)

include(badhal_init.cmake)

project(BadHAL C ASM)

badhal_init()

message(STATUS "Using compiler: ${CMAKE_C_COMPILER}")

add_subdirectory(examples)
