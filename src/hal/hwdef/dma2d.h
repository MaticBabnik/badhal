#pragma once
#include <core/bad.h>

typedef struct {
    R_RW u32 CR;
    R_RW u32 ISR;
    R_RW u32 IFCR;
    R_RW u32 FGMAR;
    R_RW u32 FGOR;
    R_RW u32 BGMAR;
    R_RW u32 BGOR;
    R_RW u32 FGPFCCR;
    R_RW u32 FGCOLR;
    R_RW u32 BGPFCCR;
    R_RW u32 BGCOLR;
    R_RW u32 FGCMAR;
    R_RW u32 BGCMAR;
    R_RW u32 OPFCCR;
    R_RW u32 OCOLR;
    R_RW u32 OMAR;
    R_RW u32 OOR;
    R_RW u32 NLR;
    R_RW u32 LWR;
    R_RW u32 AMTCR;
    u32 reserved[236];
    R_RW u32 FGCLUT[256];
    R_RW u32 BGCLUT[256];
} DMA2D_t;

#define DMA2D_CR_START (1ul << 0)
#define DMA2D_CR_SUSP (1ul << 1)
#define DMA2D_CR_ABORT (1ul << 2)
#define DMA2D_CR_TEIE (1ul << 8)
#define DMA2D_CR_TCIE (1ul << 9)
#define DMA2D_CR_TWIE (1ul << 10)
#define DMA2D_CR_CAEIE (1ul << 11)
#define DMA2D_CR_CTCIE (1ul << 12)
#define DMA2D_CR_CEIE (1ul << 13)
#define DMA2D_CR_MODE_Pos 16
#define DMA2D_CR_MODE_Msk (0x3ul << DMA2D_CR_MODE_Pos)

#define DMA2D_ISR_TEIF (1ul << 0)
#define DMA2D_ISR_TCIF (1ul << 1)
#define DMA2D_ISR_TWIF (1ul << 2)
#define DMA2D_ISR_CAEIF (1ul << 3)
#define DMA2D_ISR_CTCIF (1ul << 4)
#define DMA2D_ISR_CEIF (1ul << 5)
#define DMA2D_IFCR_ALL 0x3ful

#define DMA2D_xGPFCCR_CM_Pos 0
#define DMA2D_xGPFCCR_CM_Msk (0xful << DMA2D_xGPFCCR_CM_Pos)
#define DMA2D_xGPFCCR_CCM (1ul << 4)
#define DMA2D_xGPFCCR_START (1ul << 5)
#define DMA2D_xGPFCCR_CS_Pos 8
#define DMA2D_xGPFCCR_AM_Pos 16
#define DMA2D_FGPFCCR_CSS_Pos 18
#define DMA2D_FGPFCCR_CSS_Msk (0x3ul << DMA2D_FGPFCCR_CSS_Pos)
#define DMA2D_xGPFCCR_AI (1ul << 20)
#define DMA2D_xGPFCCR_RBS (1ul << 21)
#define DMA2D_xGPFCCR_ALPHA_Pos 24

#define DMA2D_OPFCCR_CM_Pos 0
#define DMA2D_OPFCCR_CM_Msk (0x7ul << DMA2D_OPFCCR_CM_Pos)

#define DMA2D_NLR_NL_Pos 0
#define DMA2D_NLR_PL_Pos 16
