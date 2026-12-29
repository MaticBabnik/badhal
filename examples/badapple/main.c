#include "hal/badhal.h"
#include "hal/driver/nvic.h"
#include "hal/driver/gpio.h"
#include "hal/driver/usart.h"
#include "hal/driver/clock.h"
#include "hal/driver/ltdc.h"
#include "hal/driver/mpu.h"
#include "hal/driver/qspi.h"
#include "hal/driver/mdma.h"
#include "hal/driver/jpeg.h"
#include "hal/driver/dma2d.h"

#include "bsp/bsp.h"

#include "lib/mjp/mjp.h"
#include "core/stdbad/string.h"

#define BADFS_STDIO_COMPAT
#include "lib/badfs/badfs.h"
#include "lib/sprintf/sprintf.h"
#include "lib/text/text.h"

static volatile u32 _crash_serial_ready = 0;
static char printbuf[1024];
void _crash_puts(const char *str);
void _crash_printf(const char *fmt, ...);
#define CRASH_PUTS _crash_puts
#define CRASH_PRINTF _crash_printf
#define CRASH_IMPL
#include "bsp/crash.h"

#include "loader/loader.h"

// SDRAM framebuffer base address; uncached
#define SDRAMF_BASE 0xD0000000
// SDRAM cached base address
#define SDRAMC_BASE 0xD0400000
// QSPI flash base address
#define QSPI_BASE 0x90000000

#define FB16_SIZE (2 * 480 * 272)
#define FB8_SIZE (1 * 480 * 272)

// layer 1 buffers are sized for RGB565, L8 just uses the first half
static u8 *const l1fb1 = (u8 *) (SDRAMF_BASE);
static u8 *const l1fb2 = (u8 *) (SDRAMF_BASE + FB16_SIZE);
static u8 *const l2fb = (u8 *) (SDRAMF_BASE + 2 * FB16_SIZE);
static u8 *volatile l1draw = l1fb1;
static u8 *volatile l1disp = l1fb2;
volatile i32 ltdcSwap = 0;
volatile i32 frameWait = 0;

u8 qspi_jedec_ids[2][3];

// whole decoded frame, 4:2:0 480x272 is 195840 bytes
#define JPEG_OUT_SIZE (192 * 1024)
static u8 jpegOut[JPEG_OUT_SIZE] __attribute__((aligned(32)));

#define MDMA_CH_JIN 0
#define MDMA_CH_JOUT 1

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

static void deblock_gray(
    const u8 *src, const JPEG_Info_t *info, u8 *fb, u32 x0, u32 y0
) {
    if (x0 >= 480 || y0 >= 272) return;
    u32 xe = x0 + min(info->width, 480 - x0);
    u32 ye = y0 + min(info->height, 272 - y0);

    for (u32 m = 0; m < info->nMCU; m++, src += 64) {
        u32 bx = x0 + (m % info->mcusPerRow) * 8;
        u32 by = y0 + (m / info->mcusPerRow) * 8;
        if (bx >= xe || by >= ye) continue;

        bool full = bx + 8 <= xe && (bx & 3) == 0;
        for (u32 r = 0; r < 8 && by + r < ye; r++) {
            const u8 *s = src + r * 8;
            u8 *d = fb + (by + r) * 480 + bx;
            if (full) {
                ((u32 *) d)[0] = ((const u32 *) s)[0];
                ((u32 *) d)[1] = ((const u32 *) s)[1];
            } else {
                for (u32 c = 0; bx + c < xe && c < 8; c++) d[c] = s[c];
            }
        }
    }
}

static void blit_frame(const JPEG_Info_t *info, u8 *fb, u32 x0, u32 y0) {
    if (info->subsampling == JSS_Gray) {
        // speculative reads may have pulled lines in during the decode
        sys_dcache_invalidate_range(jpegOut, info->outBytes);
        deblock_gray(jpegOut, info, fb, x0, y0);
        return;
    }

    if (x0 >= 480 || y0 >= 272) return;
    u32 w = min(info->width, 480 - x0);
    u32 h = min(info->height, 272 - y0);

    dma2d_ycbcr_convert(
        jpegOut, info->mcusPerRow * info->mcuW - w,
        (DMA2D_ChromaSS_t) (info->subsampling - JSS_444),
        fb + (y0 * 480 + x0) * 2, 480, D2CM_RGB565, w, h
    );
    u32 err = dma2d_wait();
    if (err) printf("dma2d error %02X\r\n", err);
}

static void set_video_format(JPEG_Subsampling_t ss) {
    ltdc_layer_disable(LTDC_Layer1);
    ltdc_reload_now();

    if (ss == JSS_Gray) {
        ltdc_layer_set_pixel_format(LTDC_Layer1, LPIXF_L8);
        for (u32 i = 0; i < 256; i++) {
            ltdc_layer_clut_set(LTDC_Layer1, i, i * 0x010101);
        }
        ltdc_layer_enable_clut(LTDC_Layer1);
    } else {
        ltdc_layer_set_pixel_format(LTDC_Layer1, LPIXF_RGB565);
        ltdc_layer_disable_clut(LTDC_Layer1);
    }

    ltdc_layer_setup_buffer_auto(LTDC_Layer1, (u32) l1disp);
    ltdc_layer_enable(LTDC_Layer1);
    ltdc_reload_now();
}

static void swap_and_wait() {
    ltdcSwap = 1;
    while (ltdcSwap) {
        // a_wfi();
    }
}

static const MDMA_Config_t jinCfg = {
    .sSize = MSZ_Byte,
    .dSize = MSZ_Word,
    .sInc = MINC_Inc,
    .dInc = MINC_Fixed,
    .sBurst = MBURST_16,
    .dBurst = MBURST_4,
    .tlen = 32,
    .trigger = MTRG_Buffer,
    .request = MRQ_JPEG_InFifoTh,
    .prio = MPL_High,
    .pack = true,
};

static const MDMA_Config_t joutCfg = {
    .sSize = MSZ_Word,
    .dSize = MSZ_Word,
    .sInc = MINC_Fixed,
    .dInc = MINC_Inc,
    .sBurst = MBURST_4,
    .dBurst = MBURST_4,
    .tlen = 32,
    .trigger = MTRG_Buffer,
    .request = MRQ_JPEG_OutFifoTh,
    .prio = MPL_VeryHigh,
};

static bool decode_frame_dma(const MjpFrameInfo *fr, JPEG_Info_t *info) {
    // overreading past the frame is fine, the codec stops at EOI
    u32 inLen = (fr->dataLength + 3) & ~3u;
    u32 inBlock = min(inLen, 65536u);
    u32 inBlocks = (inLen + inBlock - 1) / inBlock;

    // drop dirty lines so nothing gets written back over MDMA output
    sys_dcache_invalidate_range(jpegOut, JPEG_OUT_SIZE);

    jpeg_decode_setup();
    mdma_ch_config(MDMA_CH_JIN, &jinCfg);
    mdma_ch_transfer(MDMA_CH_JIN, fr->dataStart, (void *) &JPEG->DIR, inBlock, inBlocks);
    mdma_ch_config(MDMA_CH_JOUT, &joutCfg);
    mdma_ch_transfer(
        MDMA_CH_JOUT, (const void *) &JPEG->DOR, jpegOut, 65536,
        JPEG_OUT_SIZE / 65536
    );
    mdma_ch_enable(MDMA_CH_JIN);
    mdma_ch_enable(MDMA_CH_JOUT);
    jpeg_dma_enable(true, true);
    jpeg_start();

    bool ok = true, gotInfo = false;
    u32 t0 = sys_get_tick();
    while (!jpeg_conv_done() || (jpeg_status() & JPEG_SR_OFNEF)
           || (mdma_ch_flags(MDMA_CH_JOUT) & MDMA_CxISR_CRQA)) {
        // CONFR reads 0 between EOC and stop, grab it now
        if (!gotInfo && jpeg_header_done()) {
            gotInfo = true;
            if (!jpeg_get_info(info) || info->outBytes > JPEG_OUT_SIZE) {
                ok = false;
                break;
            }
        }
        if (mdma_ch_error(MDMA_CH_JIN) || mdma_ch_error(MDMA_CH_JOUT)
            || sys_get_tick() - t0 > 100) {
            ok = false;
            break;
        }
    }

    if (ok && !gotInfo && jpeg_header_done()) {
        gotInfo = true;
        ok = jpeg_get_info(info) && info->outBytes <= JPEG_OUT_SIZE;
    }

    if (!ok) {
        printf(
            "jpeg dma: FAIL SR=%08X in=%08X out=%08X\r\n", jpeg_status(),
            mdma_ch_error(MDMA_CH_JIN), mdma_ch_error(MDMA_CH_JOUT)
        );
    }

    jpeg_dma_disable();
    mdma_ch_abort(MDMA_CH_JIN);
    mdma_ch_abort(MDMA_CH_JOUT);
    jpeg_stop();
    jpeg_flush();
    jpeg_clear_flags();

    return ok && gotInfo;
}

#define MAX_VIDEOS 8
static char videos[MAX_VIDEOS][64];
static u32 nVideos = 0;

static bool ends_with(const char *s, const char *suffix) {
    size_t n = strlen(s), m = strlen(suffix);
    return n >= m && strcmp(s + n - m, suffix) == 0;
}

static const MjpFile *open_video(u32 idx) {
    BadFILE *f = badfs_open(videos[idx], "r");
    if (!f) {
        printf("can't open %s\r\n", videos[idx]);
        return nullptr;
    }

    // the file is memory mapped, the blob outlives the handle
    const MjpFile *mjp;
    MjpResult r = mjp_init(&mjp, f->blobptr, f->size);
    badfs_close(f);
    if (r != MJP_OK) {
        printf("can't parse %s (%u)\r\n", videos[idx], r);
        return nullptr;
    }

    printf(
        "%s: %ux%u@%u [%u frames]\r\n", videos[idx], mjp->width,
        mjp->height, mjp->fps, mjp->nFrames
    );
    return mjp;
}

static i32 main() {
    badfs_mount((void *) QSPI_BASE);

    usart_send_string(USART3, "\x1b[0mBadHAL\r\n-------------\r\n");
    usart_send_string(USART3, "Hello, World!\r\n");

    u32 nfiles = badfs_nfiles();
    for (u32 i = 0; i < nfiles; i++) {
        BadFsFileInfo_t info;
        badfs_filedesc(i, &info);
        printf("file %s: sz=%u\r\n", info.path, info.size);
    }

    for (u32 i = 0; i < nfiles && nVideos < MAX_VIDEOS; i++) {
        BadFsFileInfo_t info;
        badfs_filedesc(i, &info);
        if (ends_with(info.path, ".mjp")) {
            memcpy(videos[nVideos++], info.path, sizeof(info.path));
        }
    }

    u32 video = 0;
    const MjpFile *mjp = nVideos ? open_video(video) : nullptr;
    if (!mjp) {
        printf("no playable videos\r\n");
        for (;;) {
        }
    }

    mdma_init();
    jpeg_init();
    dma2d_init();

    i32 fmt = -1;
    u32 frame = 0, played = 0, start = sys_get_tick();
    bool prev = gpio_read(GPIOC, 13);

    for (;;) {
        // USER button: next video
        bool now = gpio_read(GPIOC, 13);
        if (now && !prev && nVideos > 1) {
            for (u32 tries = 0; tries < nVideos; tries++) {
                video = (video + 1) % nVideos;
                const MjpFile *next = open_video(video);
                if (next) {
                    mjp = next;
                    break;
                }
            }
            frame = 0;
            played = 0;
            start = sys_get_tick();
        }
        prev = now;

        MjpFrameInfo fr;
        JPEG_Info_t info;
        mjp_framedata(mjp, &fr, frame);

        if (!decode_frame_dma(&fr, &info)) {
            printf("frame %u: decode failed\r\n", frame);
            for (;;) {
            }
        }

        if ((i32) info.subsampling != fmt) {
            fmt = info.subsampling;
            set_video_format(info.subsampling);
        }
        blit_frame(&info, l1draw, 0, 0);

        u32 due = start + played * 1000 / mjp->fps;
        while ((i32) (sys_get_tick() - due) < 0) {
        }
        swap_and_wait();

        played++;
        if (++frame >= mjp->nFrames) {
            frame = 0;
            played = 0;
            start = sys_get_tick();
        }
    }
}

static void qspi_bootloader() {
    char buf[128];
    paint_string(l2fb, 480, 10, 10, 0xff, "BadHAL QSPI Bootloader");

    paint_string(l2fb, 480, 10, 30, 0xff, "Anoterh day naother odla");
    paint_string(l2fb, 480, 10, 40, 0xff, "r");

    paint_string(l2fb, 480, 10, 60, 0xff, "JEDEC IDs:");

    stbsp_snprintf(
        buf, 128, "%02X %02X %02X", qspi_jedec_ids[0][0], qspi_jedec_ids[0][1],
        qspi_jedec_ids[0][2]
    );
    paint_string(l2fb, 480, 20, 70, 0xff, buf);
    stbsp_snprintf(
        buf, 128, "%02X %02X %02X", qspi_jedec_ids[1][0], qspi_jedec_ids[1][1],
        qspi_jedec_ids[1][2]
    );
    paint_string(l2fb, 480, 20, 80, 0xff, buf);

    loader_main(USART3);
}

static void setup_ltdc_v2() {
    gpio_init_alt_mask(GPIOH, 0x0202, 14, GP_None, GS_VeryHigh, GO_PushPull);
    gpio_init_alt_mask(GPIOI, 0xd203, 14, GP_None, GS_VeryHigh, GO_PushPull);
    gpio_init_alt_mask(GPIOJ, 0xfffd, 14, GP_None, GS_VeryHigh, GO_PushPull);
    gpio_init_alt_mask(GPIOK, 0x00fd, 14, GP_None, GS_VeryHigh, GO_PushPull);

    // LCD disp
    gpio_init_output(GPIOD, 7, GP_None, GS_Low, GO_PushPull);
    gpio_put(GPIOD, 7, 1);

    // LCD backlight
    gpio_init_output(GPIOK, 0, GP_None, GS_Low, GO_PushPull);
    gpio_put(GPIOK, 0, 1);

    // enable LTDC
    RCC->APB3RSTR = RCC_APB3ENR_LTDCEN;
    RCC->APB3RSTR = 0;
    RCC->APB3ENR |= RCC_APB3ENR_LTDCEN;

    ltdc_disable();
    ltdc_set_polarity(
        LPOL_ActiveLow, LPOL_ActiveLow, LPOL_ActiveLow, LPOL_ActiveLow
    );
    ltdc_set_size(10, 10, 43, 12, 8, 4, 480, 272);
    ltdc_set_background_color(0x00ff0000);

    ltdc_layer_disable(LTDC_Layer1);
    ltdc_layer_disable(LTDC_Layer2);

    // Layer 1: fullscreen RGB565 framebuffer
    ltdc_layer_setup_fullscreen(LTDC_Layer1);
    ltdc_layer_set_pixel_format(LTDC_Layer1, LPIXF_L8);
    ltdc_layer_setup_buffer_auto(LTDC_Layer1, (u32) l1fb1);
    ltdc_layer_set_blending(LTDC_Layer1, LBF_PixXConst, LBF_PixXConst);

    // Layer 2: fullscren AL44 text buffer
    ltdc_layer_setup_fullscreen(LTDC_Layer2);
    ltdc_layer_set_pixel_format(LTDC_Layer2, LPIXF_AL44);
    ltdc_layer_setup_buffer_auto(LTDC_Layer2, (u32) l2fb);
    ltdc_layer_set_blending(LTDC_Layer2, LBF_PixXConst, LBF_PixXConst);

    // STM will burn in hell for shadowing status registers with bit flags
    // doing |= to set flags on shadowed registers DOESN'T FUCKING WORK
    ltdc_reload_now();
    // unless you do this; the other alternative would be to keep a copy in
    // memory :(

    ltdc_layer_enable(LTDC_Layer1);
    ltdc_layer_enable(LTDC_Layer2);

    // double buffering interrupt for the second layer
    ltdc_set_line_interrupt_active_end();
    ltdc_enable_interrupts(LTDC_INT_LINE | LTDC_INT_RELOAD);
    nvic_enable_irq(NI_LTDC);

    // just in case :)
    ltdc_reload_now();
    ltdc_enable();
}

void LTDC_IRQHandler() {
    u32 i = ltdc_get_interrupts();

    if ((i & LTDC_INT_LINE) && ltdcSwap == 1) {
        // swap buffers
        u8 *tmp = l1disp;
        l1disp = l1draw;
        l1draw = tmp;

        // assign new display buffer and trigger reload
        ltdc_layer_swap_buffer(LTDC_Layer1, (u32) l1disp);
        ltdc_reload_vblank();

        // the old buffer is still scanned out until the reload lands
        ltdcSwap = 2;
    }

    if ((i & LTDC_INT_RELOAD) && ltdcSwap == 2) {
        ltdcSwap = 0;
    }

    if ((i & LTDC_INT_LINE) && frameWait) {
        frameWait = 0;
    }

    ltdc_clear_interrupts(i);
}

static void setup_qspi_common() {
    // QSPI_CLK
    gpio_init_alt(GPIOF, 10, AF9, GP_None, GS_VeryHigh, GO_PushPull);
    // QSPI bank 1 (ncs, io0-3)
    gpio_init_alt(GPIOG, 6, AF10, GP_None, GS_VeryHigh, GO_PushPull);
    gpio_init_alt(GPIOD, 11, AF9, GP_None, GS_VeryHigh, GO_PushPull);
    gpio_init_alt(GPIOF, 9, AF10, GP_None, GS_VeryHigh, GO_PushPull);
    gpio_init_alt(GPIOF, 7, AF9, GP_None, GS_VeryHigh, GO_PushPull);
    gpio_init_alt(GPIOF, 6, AF9, GP_None, GS_VeryHigh, GO_PushPull);
    // QSPI bank 2 (ncs, io0-3)
    gpio_init_alt(GPIOC, 11, AF9, GP_None, GS_VeryHigh, GO_PushPull);
    gpio_init_alt(GPIOH, 2, AF9, GP_None, GS_VeryHigh, GO_PushPull);
    gpio_init_alt(GPIOH, 3, AF9, GP_None, GS_VeryHigh, GO_PushPull);
    gpio_init_alt(GPIOG, 9, AF9, GP_None, GS_VeryHigh, GO_PushPull);
    gpio_init_alt(GPIOG, 14, AF9, GP_None, GS_VeryHigh, GO_PushPull);

    // Clock from PLL2R (80MHz)
    mreg(&RCC->D1CCIPR, RCC_D1CCIPR_QSPISEL_Msk, RCC_D1CCIPR_QSPISEL_PLL2R);

    // Enable QSPI clock
    RCC->AHB3ENR |= RCC_AHB3ENR_QSPIEN;

    // Reset QSPI
    RCC->AHB3RSTR = RCC_AHB3RSTR_QSPIRST;
    RCC->AHB3RSTR = 0;

    // /2 prescaler, dual flash, shift
    qspi_cfg(2, true, true);
    // 2*64MB flash, 4 cycle CS high time, mode 0
    qspi_devcfg(128 * MEGA, 4, false);
    qspi_enable();

    // QuadSPI flash reset sequence

    {
        // assume QuadSPI mode
        qspi_cmd(
            QDD_SDR, QM_IWrite, CM_None, 0, CS_8bit, CM_None, CS_8bit, CM_None,
            CM_4Line, FCMD_RSTEN
        );
        qspi_end_transfer();
        qspi_cmd(
            QDD_SDR, QM_IWrite, CM_None, 0, CS_8bit, CM_None, CS_8bit, CM_None,
            CM_4Line, FCMD_RST
        );
        qspi_end_transfer();
    }
    {
        // also try single SPI mode
        qspi_cmd(
            QDD_SDR, QM_IWrite, CM_None, 0, CS_8bit, CM_None, CS_8bit, CM_None,
            CM_1Line, FCMD_RSTEN
        );
        qspi_end_transfer();
        qspi_cmd(
            QDD_SDR, QM_IWrite, CM_None, 0, CS_8bit, CM_None, CS_8bit, CM_None,
            CM_1Line, FCMD_RST
        );
        qspi_end_transfer();
    }

    // wait a bit for the flash to reset
    sys_delay_ms(1);

    u8 tmp[6];

    qspi_setup_read(6);
    qspi_wait_busy();
    QSPI->CCR = (QM_IRead << QSPI_CCR_FMODE_Pos)
                | (CM_1Line << QSPI_CCR_DMODE_Pos)
                | (CM_1Line << QSPI_CCR_IMODE_Pos) | FCMD_READ_ID;

    qspi_read_bytes(tmp, 6);

    qspi_jedec_ids[0][0] = tmp[0];
    qspi_jedec_ids[0][1] = tmp[2];
    qspi_jedec_ids[0][2] = tmp[4];
    qspi_jedec_ids[1][0] = tmp[1];
    qspi_jedec_ids[1][1] = tmp[3];
    qspi_jedec_ids[1][2] = tmp[5];
}

static void setup_qspi_write() {
    setup_qspi_common();

    qspi_wren();
    qspi_cmd(
        QDD_SDR, QM_IWrite, CM_None, 0, CS_8bit, CM_None, CS_8bit, CM_None,
        CM_1Line, FCMD_EN4B
    );
    qspi_end_transfer();
    qspi_wait_busy();
}

static void setup_qspi_mmap() {
    setup_qspi_common();

    qspi_wren(); // enable writes (apparently needed for EN4B)

    // go 4-byte address mode
    qspi_cmd(
        QDD_SDR, QM_IWrite, CM_None, 0, CS_8bit, CM_None, CS_8bit, CM_None,
        CM_1Line, FCMD_EN4B
    );
    qspi_wait_busy();

    // go QUADSPI
    qspi_cmd(
        QDD_SDR, QM_IWrite, CM_None, 0, CS_8bit, CM_None, CS_8bit, CM_None,
        CM_1Line, FCMD_ENTER_QUAD
    );
    qspi_end_transfer();

    // Set up memory-mapped mode
    qspi_cmd(
        QDD_SDR, QM_MMap, CM_4Line, 10, CS_8bit, CM_None, CS_32bit, CM_4Line,
        CM_4Line, FCMD_QUAD_READ_4B
    );
}

void entry() {
    // don't mess with ordering around here too much
    bsp_earlyinit();
    bsp_init_ext_mem();

    // setup MPU to control caching behavior
    mpu_disable();

    mpu_set_region_hl(0, SDRAMF_BASE, 4 * MEGA, CT_None, MAP_FullAccess);
    mpu_set_region_hl(1, SDRAMC_BASE, 4 * MEGA, CT_WT_RAlloc, MAP_FullAccess);

    mpu_enable_cfg(MPU_CTRL_PRIVDEFENA);

    // enable caches
    sys_icache_enable();
    sys_dcache_enable();

    bsp_lateinit();  // (sets up 64MHz systick)
    bsp_go_fast();   // (switches to PLL1@480MHz, fixes systick)
    sys_allfaults(); // enable all fault exceptions

    gpio_init_all_ports();
    // Red LED
    gpio_init_output(GPIOI, 13, GP_None, GS_Low, GO_PushPull);
    // User BTN
    gpio_init_input(GPIOC, 13, GP_None);

    // STLINK Serial
    usart_use_hsi();
    gpio_init_alt(GPIOB, 10, 7, GP_PullUp, GS_Medium, GO_PushPull);
    gpio_init_alt(GPIOB, 11, 7, GP_None, GS_Medium, GO_PushPull);
    usart_setup_basic(USART3, 921600);
    _crash_serial_ready = 1;

    // clear framebuffers
    memset32(l1fb1, 0, FB16_SIZE / 4);
    memset32(l1fb2, 0, FB16_SIZE / 4);
    memset32(l2fb, 0, FB8_SIZE / 4);

    // setup LTDC for the LCD
    setup_ltdc_v2();

    // USER button pressed at boot; enter QSPI bootloader
    if (gpio_read(GPIOC, 13)) {
        ltdc_layer_disable(LTDC_Layer1);
        ltdc_set_background_color(0x000088);
        ltdc_reload_now();
        setup_qspi_write();
        qspi_bootloader();
        sys_reboot();
        return;
    }

    setup_qspi_mmap();

    main();
}

#pragma region QSPI bootloader callbacks

u32 loader_cb_erase8k(u32 addr) {
    qspi_wren();
    qspi_cmd(
        QDD_SDR, QM_IWrite, CM_None, 0, // no data
        CS_8bit, CM_None,               // no alt bytes
        CS_32bit, CM_1Line,             // 4-byte address, 1-line
        CM_1Line, FCMD_SUBSEC_ER_4B
    );
    qspi_addr(addr); // triggers transfer
    qspi_end_transfer();
    qspi_wait_wip();
    return 0;
}

u32 loader_cb_write(u32 addr, const u8 *data, u32 n) {
    qspi_wren();
    // todo: turns out this should also be qspi_setup_read() but that's an
    // unfortunate name
    QSPI->DLR = n - 1;
    qspi_cmd(
        QDD_SDR, QM_IWrite, CM_4Line, 0, // quad data out
        CS_8bit, CM_None,                // no alt bytes
        CS_32bit, CM_1Line,              // 4-byte address, 1-line
        CM_1Line, FCMD_QUAD_PROG_4B
    );
    qspi_addr(addr);
    qspi_write_bytes(data, n);
    qspi_end_transfer();
    qspi_wait_wip();
    return 0;
}

u32 loader_cb_read(u32 addr, u8 *data, u32 n) {
    qspi_setup_read(n); // sets DLR = n-1
    qspi_cmd(
        QDD_SDR, QM_IRead, CM_4Line, 8, // quad data in, 8 dummy
        CS_8bit, CM_None,               // no alt bytes
        CS_32bit, CM_1Line,             // 4-byte address, 1-line
        CM_1Line, FCMD_QUAD_READ_4B
    );
    qspi_addr(addr);
    qspi_read_bytes(data, n);
    return 0;
}

#pragma endregion QSPI bootloader callbacks