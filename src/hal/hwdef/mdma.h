#pragma once
#include <core/bad.h>

typedef struct {
    R_RO u32 ISR;
    R_WO u32 IFCR;
    R_RO u32 ESR;
    R_RW u32 CR;
    R_RW u32 TCR;
    R_RW u32 BNDTR;
    R_RW u32 SAR;
    R_RW u32 DAR;
    R_RW u32 BRUR;
    R_RW u32 LAR;
    R_RW u32 TBR;
    u32 reserved0;
    R_RW u32 MAR;
    R_RW u32 MDR;
    u32 reserved1[2];
} MDMA_Channel_t;

typedef struct {
    R_RO u32 GISR0;
    u32 reserved[15];
    MDMA_Channel_t CH[16];
} MDMA_t;

static_assert(offsetof(MDMA_t, CH[1]) == 0x80, "MDMA channel layout");

#define MDMA_CxISR_TEIF (1ul << 0)
#define MDMA_CxISR_CTCIF (1ul << 1)
#define MDMA_CxISR_BRTIF (1ul << 2)
#define MDMA_CxISR_BTIF (1ul << 3)
#define MDMA_CxISR_TCIF (1ul << 4)
#define MDMA_CxISR_CRQA (1ul << 16)
#define MDMA_CxISR_ALL 0x1ful

#define MDMA_CxIFCR_CTEIF (1ul << 0)
#define MDMA_CxIFCR_CCTCIF (1ul << 1)
#define MDMA_CxIFCR_CBRTIF (1ul << 2)
#define MDMA_CxIFCR_CBTIF (1ul << 3)
#define MDMA_CxIFCR_CLTCIF (1ul << 4)
#define MDMA_CxIFCR_ALL 0x1ful

#define MDMA_CxESR_TEA_Pos 0
#define MDMA_CxESR_TEA_Msk (0x7ful << MDMA_CxESR_TEA_Pos)
#define MDMA_CxESR_TED (1ul << 7)
#define MDMA_CxESR_TELD (1ul << 8)
#define MDMA_CxESR_TEMD (1ul << 9)
#define MDMA_CxESR_ASE (1ul << 10)
#define MDMA_CxESR_BSE (1ul << 11)

#define MDMA_CxCR_EN (1ul << 0)
#define MDMA_CxCR_TEIE (1ul << 1)
#define MDMA_CxCR_CTCIE (1ul << 2)
#define MDMA_CxCR_BRTIE (1ul << 3)
#define MDMA_CxCR_BTIE (1ul << 4)
#define MDMA_CxCR_TCIE (1ul << 5)
#define MDMA_CxCR_PL_Pos 6
#define MDMA_CxCR_PL_Msk (0x3ul << MDMA_CxCR_PL_Pos)
#define MDMA_CxCR_BEX (1ul << 12)
#define MDMA_CxCR_HEX (1ul << 13)
#define MDMA_CxCR_WEX (1ul << 14)
#define MDMA_CxCR_SWRQ (1ul << 16)

#define MDMA_CxTCR_SINC_Pos 0
#define MDMA_CxTCR_DINC_Pos 2
#define MDMA_CxTCR_SSIZE_Pos 4
#define MDMA_CxTCR_DSIZE_Pos 6
#define MDMA_CxTCR_SINCOS_Pos 8
#define MDMA_CxTCR_DINCOS_Pos 10
#define MDMA_CxTCR_SBURST_Pos 12
#define MDMA_CxTCR_DBURST_Pos 15
#define MDMA_CxTCR_TLEN_Pos 18
#define MDMA_CxTCR_TLEN_Msk (0x7ful << MDMA_CxTCR_TLEN_Pos)
#define MDMA_CxTCR_PKE (1ul << 25)
#define MDMA_CxTCR_PAM_Pos 26
#define MDMA_CxTCR_TRGM_Pos 28
#define MDMA_CxTCR_SWRM (1ul << 30)
#define MDMA_CxTCR_BWM (1ul << 31)

#define MDMA_CxBNDTR_BNDT_Pos 0
#define MDMA_CxBNDTR_BNDT_Msk (0x1fffful << MDMA_CxBNDTR_BNDT_Pos)
#define MDMA_CxBNDTR_BRSUM (1ul << 18)
#define MDMA_CxBNDTR_BRDUM (1ul << 19)
#define MDMA_CxBNDTR_BRC_Pos 20
#define MDMA_CxBNDTR_BRC_Msk (0xffful << MDMA_CxBNDTR_BRC_Pos)

#define MDMA_CxBRUR_SUV_Pos 0
#define MDMA_CxBRUR_DUV_Pos 16

#define MDMA_CxTBR_TSEL_Pos 0
#define MDMA_CxTBR_TSEL_Msk (0x3ful << MDMA_CxTBR_TSEL_Pos)
#define MDMA_CxTBR_SBUS (1ul << 16)
#define MDMA_CxTBR_DBUS (1ul << 17)
