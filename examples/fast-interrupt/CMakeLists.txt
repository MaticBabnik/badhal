add_executable(fast-interrupt main.c)

target_link_libraries(fast-interrupt
    badhal_hal
    badhal_bsp
    badhal_gpio
    badhal_nvic
    badhal_usart
)

badhal_add_extra_outputs(fast-interrupt)
