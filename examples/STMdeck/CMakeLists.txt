add_executable(STMdeck main.c)

target_link_libraries(STMdeck
    badhal_hal
    badhal_bsp
    badhal_clock
    badhal_gpio
    badhal_ltdc
    badhal_mpu
    badhal_nvic
    badhal_qspi
    badhal_usart
    badhal_badfs
    badhal_sprintf
    badhal_text
    badhal_loader
)

# build-time config, see src/core/config.h
# target_compile_definitions(STMdeck PRIVATE BAD_RELOCATE_ISR=1)

badhal_add_extra_outputs(STMdeck)
