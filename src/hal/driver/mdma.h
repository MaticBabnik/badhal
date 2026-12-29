#pragma once
#include <core/bad.h>
#include "../hwdef/mdma.h"

typedef enum {
    MSZ_Byte = 0,
    MSZ_Half = 1,
    MSZ_Word = 2,
    MSZ_Double = 3,
} MDMA_Size_t;

typedef enum {
    MINC_Fixed = 0,
    MINC_Inc = 2,
    MINC_Dec = 3,
} MDMA_Inc_t;

typedef enum {
    MBURST_1 = 0,
    MBURST_2 = 1,
    MBURST_4 = 2,
    MBURST_8 = 3,
    MBURST_16 = 4,
    MBURST_32 = 5,
    MBURST_64 = 6,
    MBURST_128 = 7,
} MDMA_Burst_t;

typedef enum {
    MTRG_Buffer = 0,
    MTRG_Block = 1,
    MTRG_RepBlock = 2,
    MTRG_All = 3,
} MDMA_Trigger_t;

typedef enum {
    MPL_Low = 0,
    MPL_Medium = 1,
    MPL_High = 2,
    MPL_VeryHigh = 3,
} MDMA_Priority_t;

typedef enum {
    MRQ_Software = -1,
    MRQ_LTDC_Line = 16,
    MRQ_JPEG_InFifoTh = 17,
    MRQ_JPEG_InFifoNF = 18,
    MRQ_JPEG_OutFifoTh = 19,
    MRQ_JPEG_OutFifoNE = 20,
    MRQ_JPEG_EOC = 21,
    MRQ_QSPI_FifoTh = 22,
    MRQ_QSPI_TC = 23,
    MRQ_DMA2D_CLUT = 24,
    MRQ_DMA2D_TC = 25,
    MRQ_DMA2D_TW = 26,
} MDMA_Request_t;

typedef struct {
    MDMA_Size_t sSize, dSize;
    MDMA_Inc_t sInc, dInc;
    MDMA_Burst_t sBurst, dBurst;
    u32 tlen; // bytes per buffer transfer, 1..128
    MDMA_Trigger_t trigger;
    MDMA_Request_t request;
    MDMA_Priority_t prio;
    bool pack;
} MDMA_Config_t;

void mdma_init();

void mdma_ch_config(u32 ch, const MDMA_Config_t *cfg);

// blockLen bytes, repeated `blocks` times (1..4096), contiguous
void mdma_ch_transfer(u32 ch, const void *src, void *dst, u32 blockLen, u32 blocks);

void mdma_ch_enable(u32 ch);

void mdma_ch_disable(u32 ch);

void mdma_ch_abort(u32 ch);

void mdma_ch_sw_request(u32 ch);

bool mdma_ch_busy(u32 ch);

u32 mdma_ch_flags(u32 ch);

void mdma_ch_clear(u32 ch, u32 flags);

u32 mdma_ch_error(u32 ch);

// returns MDMA_CxESR on error, 0 on success
u32 mdma_ch_wait(u32 ch);

void mdma_ch_enable_interrupts(u32 ch, u32 mask);

void mdma_ch_disable_interrupts(u32 ch, u32 mask);
