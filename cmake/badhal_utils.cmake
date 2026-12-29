# Helpers for BadHAL apps and modules.

set(BADHAL_DEFAULT_LINKER_SCRIPT "${BADHAL_PATH}/linker/badhal_flash.ld"
    CACHE FILEPATH "Linker script used when a target doesn't set its own"
)
set(BADHAL_FLASH_ADDRESS "0x8000000" CACHE STRING "Address st-flash writes images to")
set(BADHAL_BURN_TARGET "" CACHE STRING
    "Executable flashed by the plain `burn` target (empty: first one passed to badhal_add_extra_outputs)"
)

# badhal_add_module(<name> [SOURCES ...] [DEPS ...])
#
# Modules are INTERFACE libraries (like the pico SDK): their sources get
# compiled as part of every executable that links them, so the executable's
# compile definitions (e.g. BAD_RELOCATE_ISR) apply to the HAL code too.
function(badhal_add_module name)
    cmake_parse_arguments(M "" "" "SOURCES;DEPS" ${ARGN})
    add_library(${name} INTERFACE)
    if (M_SOURCES)
        target_sources(${name} INTERFACE ${M_SOURCES})
    endif()
    if (M_DEPS)
        target_link_libraries(${name} INTERFACE ${M_DEPS})
    endif()
    # lets code check which modules are linked in, e.g. #if LIB_BADHAL_GPIO
    string(TOUPPER "LIB_${name}" _def)
    target_compile_definitions(${name} INTERFACE ${_def}=1)
endfunction()

# badhal_set_linker_script(<target> <path>)
function(badhal_set_linker_script target script)
    get_filename_component(script "${script}" ABSOLUTE)
    set_target_properties(${target} PROPERTIES BADHAL_LINKER_SCRIPT "${script}")
endfunction()

# badhal_set_stack(<target> <D1|DTCM>)
#
# Where the stack goes; D1 (AXI SRAM) if not called. DTCM is faster, but only
# MDMA can reach it: don't pass stack buffers to other DMAs.
function(badhal_set_stack target region)
    if (NOT region MATCHES "^(D1|DTCM)$")
        message(FATAL_ERROR "badhal_set_stack: expected D1 or DTCM, got '${region}'")
    endif()
    set_target_properties(${target} PROPERTIES BADHAL_STACK "${region}")
endfunction()

# _badhal_add_burn_targets(<name> <target> <bin>)
#
# <name> / <name>-reset flash <target>'s .bin with st-flash.
function(_badhal_add_burn_targets name target bin)
    add_custom_target(${name}
        COMMAND st-flash write ${bin} ${BADHAL_FLASH_ADDRESS}
        DEPENDS ${target}
        COMMENT "Flashing ${target}"
        VERBATIM
    )

    add_custom_target(${name}-reset
        COMMAND st-flash --connect-under-reset write ${bin} ${BADHAL_FLASH_ADDRESS}
        DEPENDS ${target}
        COMMENT "Flashing ${target} (connect under reset)"
        VERBATIM
    )
endfunction()

# badhal_add_extra_outputs(<target>)
#
# Produces <target>.bin after every build, prints the size, and adds
# <target>-burn / <target>-burn-reset targets for flashing with st-flash.
#
# One executable also gets the plain `burn` / `burn-reset` targets: the one
# named by BADHAL_BURN_TARGET, or the first one passed here if that's empty.
function(badhal_add_extra_outputs target)
    set(_elf "$<TARGET_FILE:${target}>")
    set(_bin "$<TARGET_FILE_DIR:${target}>/${target}.bin")

    add_custom_command(TARGET ${target} POST_BUILD
        COMMAND ${BADHAL_OBJCOPY} -O binary ${_elf} ${_bin}
        COMMAND ${BADHAL_SIZE} ${_elf}
        BYPRODUCTS ${CMAKE_CURRENT_BINARY_DIR}/${target}.bin
        VERBATIM
    )

    _badhal_add_burn_targets(${target}-burn ${target} ${_bin})

    if (NOT TARGET burn AND (NOT BADHAL_BURN_TARGET OR BADHAL_BURN_TARGET STREQUAL target))
        _badhal_add_burn_targets(burn ${target} ${_bin})
        message(STATUS "BadHAL: `burn` flashes ${target}")
    endif()
endfunction()

# deferred to the end of configure by badhal_init()
function(_badhal_check_burn_target)
    if (BADHAL_BURN_TARGET AND NOT TARGET burn)
        message(WARNING
            "BADHAL_BURN_TARGET is '${BADHAL_BURN_TARGET}', but no such target was "
            "passed to badhal_add_extra_outputs(); there is no `burn` target"
        )
    endif()
endfunction()
