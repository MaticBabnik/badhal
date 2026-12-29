/*
    State shared between the interrupt handlers (interrupts.c) and main.c
*/

#pragma once
#include "hal/badhal.h"
#include "hal/driver/jpeg.h"

#define MDMA_CH_JIN 0
#define MDMA_CH_JOUT 1

// Sleep until an interrupt makes `cond` false. The check runs with interrupts
// masked; a pending one still wakes WFI, so it can't slip in between and get
// lost. SysTick wakes us every ms, so timeouts can be a part of `cond`.
// Needs DBGMCU_CR_DBGSLEEP_D1, otherwise the debugger dies while sleeping.
#define SLEEP_WHILE(cond)                                                      \
    for (;;) {                                                                 \
        u32 _primask = a_irq_save();                                           \
        bool _wait = (cond);                                                   \
        if (_wait) {                                                           \
            a_dsb();                                                           \
            a_wfi();                                                           \
        }                                                                      \
        a_irq_restore(_primask);                                               \
        a_isb();                                                               \
        if (!_wait) break;                                                     \
    }

// --- LTDC double buffering ---

typedef enum {
    SWAP_Idle = 0,
    SWAP_Requested = 1, // set by main, picked up on the next line interrupt
    SWAP_Reloading = 2, // old buffer is scanned out until the reload lands
} SwapState_t;

extern u8 *volatile l1draw;
extern u8 *volatile l1disp;
extern volatile SwapState_t ltdcSwap;

// --- JPEG + MDMA decode ---

typedef enum {
    DEC_Busy = 0,
    DEC_Done,
    DEC_BadHeader,
    DEC_DmaError,
} DecodeState_t;

extern volatile DecodeState_t decState;
extern JPEG_Info_t decInfo;    // valid once DEC_Done
extern volatile u32 decInErr;  // mdma_ch_error() of the input channel
extern volatile u32 decOutErr; // mdma_ch_error() of the output channel

// call while the decoder is stopped, before starting a new frame.
// outCap is the size of the output buffer
void decode_irq_reset(u32 outCap);

// --- DMA2D ---

extern volatile bool dma2dDone;
extern volatile u32 dma2dErr; // DMA2D_ISR error flags

// --- crash handlers ---

extern volatile u32 crashSerialReady;
