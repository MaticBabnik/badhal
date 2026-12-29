# BadHAL modules. Link what you need:
#
#   target_link_libraries(my_app badhal_hal badhal_gpio badhal_usart)
#
# Dependencies between modules are pulled in automatically.

# --- base ---------------------------------------------------------------------

# compiler flags, include root, core types/utils and the freestanding libc bits
badhal_add_module(badhal_core
    SOURCES
        ${CMAKE_CURRENT_LIST_DIR}/core/core.c
        ${CMAKE_CURRENT_LIST_DIR}/core/math.c
        ${CMAKE_CURRENT_LIST_DIR}/core/stdbad/ctype.c
        ${CMAKE_CURRENT_LIST_DIR}/core/stdbad/errno.c
        ${CMAKE_CURRENT_LIST_DIR}/core/stdbad/stdio.c
        ${CMAKE_CURRENT_LIST_DIR}/core/stdbad/stdlib.c
        ${CMAKE_CURRENT_LIST_DIR}/core/stdbad/string.c
)
target_include_directories(badhal_core INTERFACE ${CMAKE_CURRENT_LIST_DIR})
target_compile_options(badhal_core INTERFACE
    -ffreestanding
    -fno-builtin
    -nostdlib
    -fno-common
    -ffunction-sections
    -fdata-sections
)
target_link_options(badhal_core INTERFACE
    # repeated for the LTO backend, otherwise --gc-sections has nothing to cut
    -ffunction-sections
    -fdata-sections
    -nostdlib
    -nostartfiles
    -Wl,--gc-sections
)
if (USE_CLANG)
    target_compile_options(badhal_core INTERFACE -Wdouble-promotion)
    target_link_options(badhal_core INTERFACE -fuse-ld=lld)
    target_link_libraries(badhal_core INTERFACE "${CLANG_RTLIB_PATH}")
else()
    target_compile_options(badhal_core INTERFACE -fsingle-precision-constant)
    target_link_options(badhal_core INTERFACE --specs=nosys.specs)
endif()

# startup code, vector table, linker script, systick & sys_* helpers
badhal_add_module(badhal_hal
    SOURCES
        ${CMAKE_CURRENT_LIST_DIR}/hal/startup.c
        ${CMAKE_CURRENT_LIST_DIR}/hal/sys.c
    DEPS badhal_core
)
set(_badhal_ld "$<IF:$<BOOL:$<TARGET_PROPERTY:BADHAL_LINKER_SCRIPT>>,$<TARGET_PROPERTY:BADHAL_LINKER_SCRIPT>,${BADHAL_DEFAULT_LINKER_SCRIPT}>")
target_link_options(badhal_hal INTERFACE
    "-T${_badhal_ld}"
    "$<$<STREQUAL:$<TARGET_PROPERTY:BADHAL_STACK>,DTCM>:-Wl,--defsym=BAD_STACK_DTCM=1>"
    "-Wl,-Map=$<TARGET_PROPERTY:BINARY_DIR>/$<TARGET_PROPERTY:NAME>.map"
)
set_property(TARGET badhal_hal APPEND PROPERTY INTERFACE_LINK_DEPENDS "${_badhal_ld}")

# --- drivers ------------------------------------------------------------------

foreach (drv clock debug dma2d gpio jpeg ltdc mdma mpu nvic qspi usart)
    badhal_add_module(badhal_${drv}
        SOURCES ${CMAKE_CURRENT_LIST_DIR}/hal/driver/${drv}.c
        DEPS badhal_hal
    )
endforeach()

# --- board support ------------------------------------------------------------

# clocks, power, SDRAM; also bsp/crash.h (header only)
badhal_add_module(badhal_bsp
    SOURCES ${CMAKE_CURRENT_LIST_DIR}/bsp/bsp.c
    DEPS badhal_hal badhal_clock badhal_nvic
)

# --- libraries ----------------------------------------------------------------

badhal_add_module(badhal_sprintf
    SOURCES ${CMAKE_CURRENT_LIST_DIR}/lib/sprintf/stb_sprintf.c
    DEPS badhal_core
)

badhal_add_module(badhal_badfs
    SOURCES ${CMAKE_CURRENT_LIST_DIR}/lib/badfs/badfs.c
    DEPS badhal_core
)

badhal_add_module(badhal_text
    SOURCES ${CMAKE_CURRENT_LIST_DIR}/lib/text/text.c
    DEPS badhal_core
)

badhal_add_module(badhal_loader
    SOURCES ${CMAKE_CURRENT_LIST_DIR}/loader/loader.c
    DEPS badhal_hal badhal_usart
)

badhal_add_module(badhal_memtest
    SOURCES ${CMAKE_CURRENT_LIST_DIR}/misc/memtest67.c
    DEPS badhal_core
)

badhal_add_module(badhal_mjp
    SOURCES ${CMAKE_CURRENT_LIST_DIR}/lib/mjp/mjp.c
    DEPS badhal_core
)
