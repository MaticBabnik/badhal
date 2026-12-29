#include "dma2d.h"
#include "../badhal.h"

void dma2d_init() {
    RCC->AHB3ENR |= RCC_AHB3ENR_DMA2DEN;
    RCC->AHB3RSTR = RCC_AHB3RSTR_DMA2DRST;
    RCC->AHB3RSTR = 0;
}

void dma2d_start() {
    DMA2D->IFCR = DMA2D_IFCR_ALL;
    DMA2D->CR |= DMA2D_CR_START;
}

bool dma2d_busy() {
    return (DMA2D->CR & DMA2D_CR_START) != 0;
}

u32 dma2d_wait() {
    while (dma2d_busy()) {
    }
    return DMA2D->ISR & (DMA2D_ISR_TEIF | DMA2D_ISR_CAEIF | DMA2D_ISR_CEIF);
}

void dma2d_abort() {
    if (!dma2d_busy()) return;
    DMA2D->CR |= DMA2D_CR_ABORT;
    while (dma2d_busy()) {
    }
}

void dma2d_enable_interrupts(u32 mask) {
    DMA2D->CR |= mask;
}

void dma2d_disable_interrupts(u32 mask) {
    DMA2D->CR &= ~mask;
}

u32 dma2d_get_interrupts() {
    return DMA2D->ISR;
}

void dma2d_clear_interrupts(u32 flags) {
    DMA2D->IFCR = flags;
}

void dma2d_ycbcr_convert(
    const void *in,
    u32 inPad,
    DMA2D_ChromaSS_t css,
    void *out,
    u32 outStride,
    DMA2D_ColorMode_t outCm,
    u32 w,
    u32 h
) {
    ASSERT_RANGE(w, 1, 0x3fff, "invalid width");
    ASSERT_RANGE(h, 1, 0xffff, "invalid height");
    ASSERT(outStride >= w, "stride < width");

    mreg(&DMA2D->CR, DMA2D_CR_MODE_Msk, D2M_M2M_PFC << DMA2D_CR_MODE_Pos);

    DMA2D->FGMAR = (u32) in;
    DMA2D->FGOR = inPad;
    DMA2D->FGPFCCR = (D2CM_YCbCr << DMA2D_xGPFCCR_CM_Pos)
                     | (css << DMA2D_FGPFCCR_CSS_Pos)
                     | (0xfful << DMA2D_xGPFCCR_ALPHA_Pos)
                     | (1ul << DMA2D_xGPFCCR_AM_Pos);

    DMA2D->OPFCCR = outCm << DMA2D_OPFCCR_CM_Pos;
    DMA2D->OMAR = (u32) out;
    DMA2D->OOR = outStride - w;
    DMA2D->NLR = (w << DMA2D_NLR_PL_Pos) | (h << DMA2D_NLR_NL_Pos);

    dma2d_start();
}
