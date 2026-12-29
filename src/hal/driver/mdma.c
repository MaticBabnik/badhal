#include "mdma.h"
#include "../badhal.h"

static bool _is_tcm(u32 addr) {
    return addr < 0x00010000 || (addr >= 0x20000000 && addr < 0x20020000);
}

void mdma_init() {
    RCC->AHB3ENR |= RCC_AHB3ENR_MDMAEN;
    RCC->AHB3RSTR = RCC_AHB3RSTR_MDMARST;
    RCC->AHB3RSTR = 0;
}

void mdma_ch_config(u32 ch, const MDMA_Config_t *cfg) {
    ASSERT_RANGE(ch, 0, 15, "invalid mdma channel");
    ASSERT_RANGE(cfg->tlen, 1, 128, "invalid tlen");

    MDMA_Channel_t *c = &MDMA->CH[ch];
    mdma_ch_abort(ch);

    c->CR = cfg->prio << MDMA_CxCR_PL_Pos;
    c->TCR = (cfg->sInc << MDMA_CxTCR_SINC_Pos)
             | (cfg->dInc << MDMA_CxTCR_DINC_Pos)
             | (cfg->sSize << MDMA_CxTCR_SSIZE_Pos)
             | (cfg->dSize << MDMA_CxTCR_DSIZE_Pos)
             | (cfg->sSize << MDMA_CxTCR_SINCOS_Pos)
             | (cfg->dSize << MDMA_CxTCR_DINCOS_Pos)
             | (cfg->sBurst << MDMA_CxTCR_SBURST_Pos)
             | (cfg->dBurst << MDMA_CxTCR_DBURST_Pos)
             | ((cfg->tlen - 1) << MDMA_CxTCR_TLEN_Pos)
             | (cfg->pack ? MDMA_CxTCR_PKE : 0)
             | (cfg->trigger << MDMA_CxTCR_TRGM_Pos)
             | (cfg->request == MRQ_Software ? MDMA_CxTCR_SWRM : 0)
             | MDMA_CxTCR_BWM;
    c->TBR = cfg->request == MRQ_Software ? 0 : (u32) cfg->request;
    c->LAR = 0;
    c->BRUR = 0;
    c->MAR = 0;
    c->MDR = 0;
}

void mdma_ch_transfer(
    u32 ch, const void *src, void *dst, u32 blockLen, u32 blocks
) {
    ASSERT_RANGE(blockLen, 1, 65536, "invalid block length");
    ASSERT_RANGE(blocks, 1, 4096, "invalid block count");

    MDMA_Channel_t *c = &MDMA->CH[ch];

    // 65536 encodes as 0x10000, which fits BNDT's 17 bits
    c->BNDTR = (blockLen << MDMA_CxBNDTR_BNDT_Pos)
               | ((blocks - 1) << MDMA_CxBNDTR_BRC_Pos);
    c->SAR = (u32) src;
    c->DAR = (u32) dst;
    mreg(
        &c->TBR, MDMA_CxTBR_SBUS | MDMA_CxTBR_DBUS,
        (_is_tcm((u32) src) ? MDMA_CxTBR_SBUS : 0)
            | (_is_tcm((u32) dst) ? MDMA_CxTBR_DBUS : 0)
    );
}

void mdma_ch_enable(u32 ch) {
    mdma_ch_clear(ch, MDMA_CxIFCR_ALL);
    a_dsb();
    MDMA->CH[ch].CR |= MDMA_CxCR_EN;
}

void mdma_ch_disable(u32 ch) {
    MDMA->CH[ch].CR &= ~MDMA_CxCR_EN;
}

void mdma_ch_abort(u32 ch) {
    MDMA_Channel_t *c = &MDMA->CH[ch];
    if (!(c->CR & MDMA_CxCR_EN)) return;

    c->CR &= ~MDMA_CxCR_EN;
    while (!(c->ISR & (MDMA_CxISR_CTCIF | MDMA_CxISR_TEIF))) {
    }
    mdma_ch_clear(ch, MDMA_CxIFCR_ALL);
}

void mdma_ch_sw_request(u32 ch) {
    MDMA->CH[ch].CR |= MDMA_CxCR_SWRQ;
}

bool mdma_ch_busy(u32 ch) {
    return (MDMA->CH[ch].CR & MDMA_CxCR_EN) != 0;
}

u32 mdma_ch_flags(u32 ch) {
    return MDMA->CH[ch].ISR;
}

void mdma_ch_clear(u32 ch, u32 flags) {
    MDMA->CH[ch].IFCR = flags;
}

u32 mdma_ch_error(u32 ch) {
    if (!(MDMA->CH[ch].ISR & MDMA_CxISR_TEIF)) return 0;
    // bit 31 marks the error even if ESR is 0
    return MDMA->CH[ch].ESR | (1ul << 31);
}

u32 mdma_ch_wait(u32 ch) {
    while (mdma_ch_busy(ch)) {
    }
    return mdma_ch_error(ch);
}

void mdma_ch_enable_interrupts(u32 ch, u32 mask) {
    MDMA->CH[ch].CR |= mask;
}

void mdma_ch_disable_interrupts(u32 ch, u32 mask) {
    MDMA->CH[ch].CR &= ~mask;
}
