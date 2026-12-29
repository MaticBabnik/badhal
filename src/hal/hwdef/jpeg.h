#pragma once
#include <core/bad.h>

typedef struct {
    R_RW u32 CONFR0;
    R_RW u32 CONFR1;
    R_RW u32 CONFR2;
    R_RW u32 CONFR3;
    R_RW u32 CONFRN[4];
    u32 reserved0[4];
    R_RW u32 CR;
    R_RO u32 SR;
    R_WO u32 CFR;
    u32 reserved1;
    R_WO u32 DIR;
    R_RO u32 DOR;
    u32 reserved2[2];
    R_RW u32 QMEM[4][16];
    R_RW u32 HUFFMIN[16];
    R_RW u32 HUFFBASE[32];
    R_RW u32 HUFFSYMB[84];
    R_RW u32 DHTMEM[103];
    u32 reserved3;
    R_RW u32 HUFFENC_AC0[88];
    R_RW u32 HUFFENC_AC1[88];
    R_RW u32 HUFFENC_DC0[8];
    R_RW u32 HUFFENC_DC1[8];
} JPEG_t;

static_assert(offsetof(JPEG_t, CR) == 0x30, "JPEG layout");
static_assert(offsetof(JPEG_t, QMEM) == 0x50, "JPEG layout");
static_assert(offsetof(JPEG_t, DHTMEM) == 0x360, "JPEG layout");
static_assert(offsetof(JPEG_t, HUFFENC_DC1) == 0x7e0, "JPEG layout");

#define JPEG_CONFR0_START (1ul << 0)

#define JPEG_CONFR1_NF_Pos 0
#define JPEG_CONFR1_NF_Msk (0x3ul << JPEG_CONFR1_NF_Pos)
#define JPEG_CONFR1_DE (1ul << 3)
#define JPEG_CONFR1_COLORSPACE_Pos 4
#define JPEG_CONFR1_COLORSPACE_Msk (0x3ul << JPEG_CONFR1_COLORSPACE_Pos)
#define JPEG_CONFR1_NS_Pos 6
#define JPEG_CONFR1_NS_Msk (0x3ul << JPEG_CONFR1_NS_Pos)
#define JPEG_CONFR1_HDR (1ul << 8)
#define JPEG_CONFR1_YSIZE_Pos 16
#define JPEG_CONFR1_YSIZE_Msk (0xfffful << JPEG_CONFR1_YSIZE_Pos)

#define JPEG_CONFR2_NMCU_Pos 0
#define JPEG_CONFR2_NMCU_Msk (0x3fffffful << JPEG_CONFR2_NMCU_Pos)

#define JPEG_CONFR3_XSIZE_Pos 16
#define JPEG_CONFR3_XSIZE_Msk (0xfffful << JPEG_CONFR3_XSIZE_Pos)

#define JPEG_CONFRN_HD (1ul << 0)
#define JPEG_CONFRN_HA (1ul << 1)
#define JPEG_CONFRN_QT_Pos 2
#define JPEG_CONFRN_QT_Msk (0x3ul << JPEG_CONFRN_QT_Pos)
#define JPEG_CONFRN_NB_Pos 4
#define JPEG_CONFRN_NB_Msk (0xful << JPEG_CONFRN_NB_Pos)
#define JPEG_CONFRN_VSF_Pos 8
#define JPEG_CONFRN_VSF_Msk (0xful << JPEG_CONFRN_VSF_Pos)
#define JPEG_CONFRN_HSF_Pos 12
#define JPEG_CONFRN_HSF_Msk (0xful << JPEG_CONFRN_HSF_Pos)

#define JPEG_CR_JCEN (1ul << 0)
#define JPEG_CR_IFTIE (1ul << 1)
#define JPEG_CR_IFNFIE (1ul << 2)
#define JPEG_CR_OFTIE (1ul << 3)
#define JPEG_CR_OFNEIE (1ul << 4)
#define JPEG_CR_EOCIE (1ul << 5)
#define JPEG_CR_HPDIE (1ul << 6)
#define JPEG_CR_IDMAEN (1ul << 11)
#define JPEG_CR_ODMAEN (1ul << 12)
#define JPEG_CR_IFF (1ul << 13)
#define JPEG_CR_OFF (1ul << 14)
#define JPEG_CR_IE_Msk 0x7eul

#define JPEG_SR_IFTF (1ul << 1)
#define JPEG_SR_IFNFF (1ul << 2)
#define JPEG_SR_OFTF (1ul << 3)
#define JPEG_SR_OFNEF (1ul << 4)
#define JPEG_SR_EOCF (1ul << 5)
#define JPEG_SR_HPDF (1ul << 6)
#define JPEG_SR_COF (1ul << 7)

#define JPEG_CFR_CEOCF (1ul << 5)
#define JPEG_CFR_CHPDF (1ul << 6)
