# BadHAL toolchain file - Cortex-M7 (STM32H750), GCC or Clang.
#
# Picked up automatically by badhal_init.cmake; you shouldn't need to pass it
# yourself.

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_TRY_COMPILE_TARGET_TYPE "STATIC_LIBRARY")

set(GCC_PREFIX "arm-none-eabi-" CACHE STRING "Path and prefix for GCC and binutils")
set(CLANG_PATH "" CACHE STRING "Path for Clang and llvm tools")

# this one is for AUR "baremetal-compiler-rt" as of now (see commit date :) )
set(CLANG_RTLIB_PATH
    "/usr/lib/clang/22/lib/baremetal/libclang_rt.builtins-armv7em.a"
    CACHE STRING
    "Path to libclang_rt.builtins-armv7em.a"
)

option(USE_CLANG "Build with clang instead of gcc" OFF)

# try_compile() runs this file again in a fresh project; pass the knobs along
list(APPEND CMAKE_TRY_COMPILE_PLATFORM_VARIABLES
    GCC_PREFIX CLANG_PATH CLANG_RTLIB_PATH USE_CLANG
)

if (USE_CLANG)
    set(CMAKE_C_COMPILER "${CLANG_PATH}clang")
    set(CMAKE_ASM_COMPILER "${CLANG_PATH}clang")
    set(CMAKE_LINKER "${CLANG_PATH}clang")
    set(BADHAL_OBJCOPY "${CLANG_PATH}llvm-objcopy")
    set(BADHAL_OBJDUMP "${CLANG_PATH}llvm-objdump")
    set(BADHAL_SIZE "${CLANG_PATH}llvm-size")
else()
    set(CMAKE_C_COMPILER "${GCC_PREFIX}gcc")
    set(CMAKE_ASM_COMPILER "${GCC_PREFIX}gcc")
    set(CMAKE_LINKER "${GCC_PREFIX}ld")
    set(BADHAL_OBJCOPY "${GCC_PREFIX}objcopy")
    set(BADHAL_OBJDUMP "${GCC_PREFIX}objdump")
    set(BADHAL_SIZE "${GCC_PREFIX}size")
endif()

set(BADHAL_CPU_FLAGS
    -mthumb
    -mcpu=cortex-m7
    -mfpu=fpv5-d16
    -mfloat-abi=hard
    -march=armv7e-m+fp.dp
    -mtune=cortex-m7
)

if (USE_CLANG)
    list(PREPEND BADHAL_CPU_FLAGS --target=armv7em-none-eabi)
endif()

string(REPLACE ";" " " _badhal_cpu_flags "${BADHAL_CPU_FLAGS}")
set(CMAKE_C_FLAGS_INIT "${_badhal_cpu_flags}")
set(CMAKE_ASM_FLAGS_INIT "${_badhal_cpu_flags}")
set(CMAKE_EXE_LINKER_FLAGS_INIT "${_badhal_cpu_flags}")
