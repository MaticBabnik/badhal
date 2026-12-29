#pragma once
#include <core/bad.h>
#include "../hwdef/dma2d.h"

typedef enum {
    D2M_M2M = 0,
    D2M_M2M_PFC = 1,
    D2M_M2M_Blend = 2,
    D2M_R2M = 3,
} DMA2D_Mode_t;

typedef enum {
    D2CM_ARGB8888 = 0,
    D2CM_RGB888 = 1,
    D2CM_RGB565 = 2,
    D2CM_ARGB1555 = 3,
    D2CM_ARGB4444 = 4,
    D2CM_L8 = 5,
    D2CM_AL44 = 6,
    D2CM_AL88 = 7,
    D2CM_L4 = 8,
    D2CM_A8 = 9,
    D2CM_A4 = 10,
    D2CM_YCbCr = 11,
} DMA2D_ColorMode_t;

typedef enum {
    D2CSS_444 = 0,
    D2CSS_422 = 1,
    D2CSS_420 = 2,
} DMA2D_ChromaSS_t;

void dma2d_init();

void dma2d_start();

bool dma2d_busy();

// returns DMA2D_ISR error flags, 0 on success
u32 dma2d_wait();

void dma2d_abort();

// mask: DMA2D_CR_xxIE
void dma2d_enable_interrupts(u32 mask);

void dma2d_disable_interrupts(u32 mask);

// flags: DMA2D_ISR_xxIF
u32 dma2d_get_interrupts();

void dma2d_clear_interrupts(u32 flags);

// starts JPEG MCU blocks -> out, w x h pixels; inPad = MCU-padded width - w
void dma2d_ycbcr_convert(
    const void *in,
    u32 inPad,
    DMA2D_ChromaSS_t css,
    void *out,
    u32 outStride,
    DMA2D_ColorMode_t outCm,
    u32 w,
    u32 h
);
