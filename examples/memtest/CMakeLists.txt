add_executable(memtest main.c)

target_link_libraries(memtest
    badhal_hal
    badhal_bsp
    badhal_gpio
    badhal_mpu
    badhal_usart
    badhal_sprintf
    badhal_memtest
)

# the test overwrites all of ITCM and sets up the null page on its own
target_compile_definitions(memtest PRIVATE BAD_RELOCATE_ISR=0 BAD_NULL_PAGE=0)

badhal_add_extra_outputs(memtest)
