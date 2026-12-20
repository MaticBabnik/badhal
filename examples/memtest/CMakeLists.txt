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

badhal_add_extra_outputs(memtest)
