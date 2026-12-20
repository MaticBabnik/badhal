#include "hal/badhal.h"
#include "hal/driver/gpio.h"
#include "hal/driver/nvic.h"
#include "hal/driver/usart.h"

#include "bsp/bsp.h"

void entry() {
    bsp_earlyinit();

    bsp_lateinit();  // (sets up 64MHz systick)
    bsp_go_fast();   // (switches to PLL1@480MHz, fixes systick)
    sys_allfaults(); // enable all fault exceptions

    gpio_init_all_ports();

    // STLINK Serial
    usart_use_hsi();
    gpio_init_alt(GPIOB, 10, 7, GP_PullUp, GS_Medium, GO_PushPull);
    gpio_init_alt(GPIOB, 11, 7, GP_None, GS_Medium, GO_PushPull);
    usart_setup_basic(USART3, 921600);

    usart_send_string(USART3, "fast-interrupt\r\n");

    // TODO: time-critical ISR running from ITCM (FAST_CODE)

    for (;;) {
    }
}
