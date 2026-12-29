/*
    All interrupt and fault handlers (SysTick lives in hal/sys.c)
*/

#include "interrupts.h"

#include "hal/driver/dma2d.h"
#include "hal/driver/ltdc.h"
#include "hal/driver/mdma.h"
#include "hal/driver/usart.h"
#include "lib/sprintf/sprintf.h"

// --- faults ---

volatile u32 crashSerialReady = 0;

static void _crash_puts(const char *str) {
    if (crashSerialReady) usart_send_string(USART3, str);
}

static void _crash_printf(const char *fmt, ...) {
    static char buf[256];
    va_list args;
    va_start(args, fmt);
    stbsp_vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    _crash_puts(buf);
}

#define CRASH_PUTS _crash_puts
#define CRASH_PRINTF _crash_printf
#define CRASH_IMPL
#include "bsp/crash.h"

// --- LTDC ---

volatile SwapState_t ltdcSwap = SWAP_Idle;

void LTDC_IRQHandler() {
    u32 i = ltdc_get_interrupts();
    // clear first, so a reload landing while we are in here is not lost
    ltdc_clear_interrupts(i);

    if ((i & LTDC_INT_LINE) && ltdcSwap == SWAP_Requested) {
        // swap buffers
        u8 *tmp = l1disp;
        l1disp = l1draw;
        l1draw = tmp;

        // assign new display buffer and trigger reload
        ltdc_layer_swap_buffer(LTDC_Layer1, (u32) l1disp);
        ltdc_reload_vblank();

        // the old buffer is still scanned out until the reload lands
        ltdcSwap = SWAP_Reloading;
    } else if ((i & LTDC_INT_RELOAD) && ltdcSwap == SWAP_Reloading) {
        ltdcSwap = SWAP_Idle;
    }

    a_dsb(); // make sure the clear lands before we return
}

// --- JPEG + MDMA ---

volatile DecodeState_t decState = DEC_Done;
JPEG_Info_t decInfo;
volatile u32 decInErr = 0;
volatile u32 decOutErr = 0;

static bool gotInfo;
static u32 outCapacity;

void decode_irq_reset(u32 outCap) {
    outCapacity = outCap;
    gotInfo = false;
    decInErr = 0;
    decOutErr = 0;
    decState = DEC_Busy;
}

// first result wins, anything later is a leftover from a dead transfer
static void decode_finish(DecodeState_t result) {
    if (decState == DEC_Busy) decState = result;
}

// The codec is done, but MDMA may still be moving the last few words out of its
// FIFO (64B at most), and there is no interrupt for that. Takes well under a
// microsecond; the limit only matters if MDMA died.
static bool drain_output() {
    for (u32 i = 0; i < 10000; i++) {
        if (!(jpeg_status() & JPEG_SR_OFNEF)
            && !(mdma_ch_flags(MDMA_CH_JOUT) & MDMA_CxISR_CRQA)) {
            return true;
        }
    }
    return false;
}

void JPEG_IRQHandler() {
    u32 sr = jpeg_status() & (JPEG_SR_HPDF | JPEG_SR_EOCF);
    jpeg_clear_interrupts(sr); // only what we've seen, EOC may come any time

    if (sr & JPEG_SR_HPDF) {
        // CONFR reads 0 between EOC and stop, grab it now
        gotInfo = jpeg_get_info(&decInfo) && decInfo.outBytes != 0
                  && decInfo.outBytes <= outCapacity;
        if (!gotInfo) decode_finish(DEC_BadHeader);
    }

    if ((sr & JPEG_SR_EOCF) && decState == DEC_Busy) {
        if (!gotInfo) {
            decode_finish(DEC_BadHeader);
        } else {
            decode_finish(drain_output() ? DEC_Done : DEC_DmaError);
        }
    }

    a_dsb();
}

// only transfer errors are enabled; completion is signaled by the JPEG codec
void MDMA_IRQHandler() {
    u32 in = mdma_ch_error(MDMA_CH_JIN);
    u32 out = mdma_ch_error(MDMA_CH_JOUT);

    if (in) {
        decInErr = in;
        mdma_ch_clear(MDMA_CH_JIN, MDMA_CxIFCR_CTEIF);
    }
    if (out) {
        decOutErr = out;
        mdma_ch_clear(MDMA_CH_JOUT, MDMA_CxIFCR_CTEIF);
    }
    if (in || out) decode_finish(DEC_DmaError);

    a_dsb();
}

// --- DMA2D ---

volatile bool dma2dDone = true;
volatile u32 dma2dErr = 0;

void DMA2D_IRQHandler() {
    u32 i = dma2d_get_interrupts();
    dma2d_clear_interrupts(i);

    dma2dErr |= i & (DMA2D_ISR_TEIF | DMA2D_ISR_CAEIF | DMA2D_ISR_CEIF);
    if (i) dma2dDone = true;

    a_dsb();
}
