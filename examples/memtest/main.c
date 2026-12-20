/*
    Memtest program ...
    Sets up extmem and runs memory tests...

    Tests ITCM,DTCM, RAM D2 and D3
    D1 is "implicitly" tested by using it as stack/data/bss

    Does not use ITCM/DTCM for interrupts/vector relocation
    Stays in handler mode (privileged)

    Does not setup NULL page (extra kib of ITCM)
*/

#include "hal/badhal.h"
#include "hal/driver/gpio.h"
#include "hal/driver/mpu.h"
#include "hal/driver/usart.h"

#include "bsp/bsp.h"

#include "lib/sprintf/sprintf.h"

// crash handling
static volatile u32 _crash_serial_ready = 0;
static char printbuf[1024];
void _crash_puts(const char *str);
void _crash_printf(const char *fmt, ...);
#define CRASH_PUTS _crash_puts
#define CRASH_PRINTF _crash_printf
#define CRASH_IMPL
#include "bsp/crash.h"

#include "misc/memtest67.h"

#define SDRAM_BASE 0xD0000000
#define SDRAM_SIZE 0x800000 // 8 MiB

extern i32 badld_itcm_wnullpage_start;
extern i32 badld_itcm_start;
extern i32 badld_itcm_end;
extern i32 badld_dtcm_start;
extern i32 badld_dtcm_end;
extern i32 badld_ram_d1_start;
extern i32 badld_ram_d1_end;
extern i32 badld_ram_d2_start;
extern i32 badld_ram_d2_end;
extern i32 badld_ram_d3_start;
extern i32 badld_ram_d3_end;

#define MEM_REGION_PTR(name) ((u32 *) &badld_##name##_start)
#define MEM_REGION_SIZE(name)                                                  \
    ((u32) & badld_##name##_end - (u32) & badld_##name##_start)

void printf(const char *fmt, ...) {
    va_list args;
    va_start(args, fmt);
    stbsp_vsnprintf(printbuf, 1024, fmt, args);
    va_end(args);
    usart_send_string(USART3, printbuf);
}

void _crash_printf(const char *fmt, ...) {
    if (!_crash_serial_ready) return;

    va_list args;
    va_start(args, fmt);
    stbsp_vsnprintf(printbuf, 1024, fmt, args);
    va_end(args);
    usart_send_string(USART3, printbuf);
}

void _crash_puts(const char *str) {
    if (_crash_serial_ready) usart_send_string(USART3, str);
}

void entry() {
    bsp_earlyinit();
    bsp_init_ext_mem();

    // Configure MPU for SDRAM region
    mpu_disable();
    mpu_set_region_hl(0, SDRAM_BASE, SDRAM_SIZE, CT_WB_RWAlloc, MAP_FullAccess);
    mpu_enable_cfg(MPU_CTRL_PRIVDEFENA);

    // Enable caches
    sys_icache_enable();
    sys_dcache_enable();

    bsp_lateinit(); // (sets up 64MHz systick)
    bsp_go_fast();  // (switches to PLL1@480MHz, fixes systick)

    sys_allfaults(); // enable all fault exceptions

    gpio_init_all_ports();

    // STLINK Serial
    usart_use_hsi();
    gpio_init_alt(GPIOB, 10, 7, GP_PullUp, GS_Medium, GO_PushPull);
    gpio_init_alt(GPIOB, 11, 7, GP_None, GS_Medium, GO_PushPull);
    usart_setup_basic(USART3, 921600);
    _crash_serial_ready = 1;

    usart_send_string(USART3, "memtest\r\n");

    if (memtest67((u32 *) SDRAM_BASE, SDRAM_SIZE, nullptr)) {
        usart_send_string(USART3, "SDRAM memtest failed\r\n");
        while (1) {
        }
    }

    usart_send_string(USART3, "ITCM: ");
    if (memtest67(MEM_REGION_PTR(itcm), MEM_REGION_SIZE(itcm), nullptr)) {
        usart_send_string(USART3, "fail\r\n");
        while (1) {
        }
    }
    usart_send_string(USART3, "pass\r\n");

    usart_send_string(USART3, "DTCM: ");
    if (memtest67(MEM_REGION_PTR(dtcm), MEM_REGION_SIZE(dtcm), nullptr)) {
        usart_send_string(USART3, "fail\r\n");
        while (1) {
        }
    }
    usart_send_string(USART3, "pass\r\n");

    usart_send_string(USART3, "RAM D2: ");
    if (memtest67(MEM_REGION_PTR(ram_d2), MEM_REGION_SIZE(ram_d2), nullptr)) {
        usart_send_string(USART3, "fail\r\n");
        while (1) {
        }
    }
    usart_send_string(USART3, "pass\r\n");

    usart_send_string(USART3, "RAM D3: ");
    if (memtest67(MEM_REGION_PTR(ram_d3), MEM_REGION_SIZE(ram_d3), nullptr)) {
        usart_send_string(USART3, "fail\r\n");
        while (1) {
        }
    }
    usart_send_string(USART3, "pass\r\n");

    usart_send_string(
        USART3, "Setting up null page (stealing first KiB of ITCM)\r\n"
    );

    mpu_disable();
    mpu_set_region_hl(0, 0x0000'0000, 1024, CT_None, MAP_NoAccess);
    mpu_set_region_hl(1, SDRAM_BASE, SDRAM_SIZE, CT_WB_RWAlloc, MAP_FullAccess);
    mpu_enable_cfg(MPU_CTRL_PRIVDEFENA);

    usart_send_string(USART3, "ITCM (- nullpage): ");
    if (memtest67(
            MEM_REGION_PTR(itcm_wnullpage), MEM_REGION_SIZE(itcm) - 1024,
            nullptr
        )) {
        usart_send_string(USART3, "fail\r\n");
        while (1) {
        }
    }
    usart_send_string(USART3, "pass\r\n");

    usart_send_string(USART3, "accessing null page; crash expected\r\n");
    memtest67(nullptr, 1024, nullptr);

    usart_send_string(USART3, "didn't crash ???\r\n");

    for (;;) {
    }
}
