#include "jpeg.h"
#include "../badhal.h"

void jpeg_init() {
    RCC->AHB3ENR |= RCC_AHB3ENR_JPGDECEN;
    RCC->AHB3RSTR = RCC_AHB3RSTR_JPGDECRST;
    RCC->AHB3RSTR = 0;

    JPEG->CR = JPEG_CR_JCEN;
    JPEG->CONFR0 = 0;
    JPEG->CONFR1 = 0;
    JPEG->CONFR2 = 0;
    JPEG->CONFR3 = 0;
    for (u32 i = 0; i < 4; i++) JPEG->CONFRN[i] = 0;

    jpeg_flush();
    jpeg_clear_flags();
}

void jpeg_decode_setup() {
    jpeg_stop();
    jpeg_dma_disable();
    jpeg_disable_interrupts(JPEG_CR_IE_Msk);
    JPEG->CONFR1 = JPEG_CONFR1_DE | JPEG_CONFR1_HDR;
    jpeg_flush();
    jpeg_clear_flags();
}

void jpeg_start() {
    JPEG->CONFR0 = JPEG_CONFR0_START;
}

void jpeg_stop() {
    JPEG->CONFR0 = 0;
}

void jpeg_flush() {
    JPEG->CR |= JPEG_CR_IFF | JPEG_CR_OFF;
}

void jpeg_dma_enable(bool in, bool out) {
    JPEG->CR |= (in ? JPEG_CR_IDMAEN : 0) | (out ? JPEG_CR_ODMAEN : 0);
}

void jpeg_dma_disable() {
    JPEG->CR &= ~(JPEG_CR_IDMAEN | JPEG_CR_ODMAEN);
}

u32 jpeg_status() {
    return JPEG->SR;
}

bool jpeg_header_done() {
    return (JPEG->SR & JPEG_SR_HPDF) != 0;
}

bool jpeg_conv_done() {
    return (JPEG->SR & JPEG_SR_EOCF) != 0;
}

void jpeg_clear_flags() {
    JPEG->CFR = JPEG_CFR_CEOCF | JPEG_CFR_CHPDF;
}

void jpeg_clear_interrupts(u32 flags) {
    // CFR bits match SR
    JPEG->CFR = flags & (JPEG_CFR_CEOCF | JPEG_CFR_CHPDF);
}

void jpeg_enable_interrupts(u32 mask) {
    JPEG->CR |= mask & JPEG_CR_IE_Msk;
}

void jpeg_disable_interrupts(u32 mask) {
    JPEG->CR &= ~(mask & JPEG_CR_IE_Msk);
}

bool jpeg_get_info(JPEG_Info_t *info) {
    u32 c1 = JPEG->CONFR1;
    info->width = (JPEG->CONFR3 & JPEG_CONFR3_XSIZE_Msk) >> JPEG_CONFR3_XSIZE_Pos;
    info->height = (c1 & JPEG_CONFR1_YSIZE_Msk) >> JPEG_CONFR1_YSIZE_Pos;

    // the parser leaves COLORSPACE at 0, go by component count like ST does
    switch ((c1 & JPEG_CONFR1_NF_Msk) >> JPEG_CONFR1_NF_Pos) {
    case 0:
        info->colorspace = JCS_Gray;
        break;
    case 2:
        info->colorspace = JCS_YUV;
        break;
    case 3:
        info->colorspace = JCS_CMYK;
        break;
    default:
        return false;
    }

    if (info->colorspace == JCS_Gray) {
        info->subsampling = JSS_Gray;
        info->mcuW = 8;
        info->mcuH = 8;
        info->mcuBytes = 64;
    } else if (info->colorspace == JCS_YUV) {
        u32 nb = (JPEG->CONFRN[0] & JPEG_CONFRN_NB_Msk) >> JPEG_CONFRN_NB_Pos;
        switch (nb) {
        case 0:
            info->subsampling = JSS_444;
            info->mcuW = 8;
            info->mcuH = 8;
            break;
        case 1:
            info->subsampling = JSS_422;
            info->mcuW = 16;
            info->mcuH = 8;
            break;
        case 3:
            info->subsampling = JSS_420;
            info->mcuW = 16;
            info->mcuH = 16;
            break;
        default:
            return false;
        }
        info->mcuBytes = (nb + 3) * 64;
    } else {
        return false;
    }

    info->mcusPerRow = (info->width + info->mcuW - 1) / info->mcuW;
    info->nMCU = info->mcusPerRow * ((info->height + info->mcuH - 1) / info->mcuH);
    info->outBytes = info->nMCU * info->mcuBytes;
    return true;
}

u32 jpeg_decode_poll(
    const u8 *in, u32 n, u32 *out, u32 outCap, JPEG_Info_t *info
) {
    u32 inPos = 0, outPos = 0;
    bool gotInfo = false;
    outCap /= 4;

    jpeg_decode_setup();
    jpeg_start();

    for (;;) {
        u32 sr = JPEG->SR;

        if (!gotInfo && (sr & JPEG_SR_HPDF)) {
            gotInfo = true;
            if (!jpeg_get_info(info)) break;
        }

        if ((sr & JPEG_SR_IFNFF) && inPos < n) {
            u32 w = 0;
            for (u32 i = 0; i < 4 && inPos < n; i++) w |= in[inPos++] << (8 * i);
            JPEG->DIR = w;
        }

        if (sr & JPEG_SR_OFNEF) {
            if (outPos >= outCap) break;
            out[outPos++] = JPEG->DOR;
        } else if (sr & JPEG_SR_EOCF) {
            break;
        }
    }

    bool overflow = !gotInfo || !(JPEG->SR & JPEG_SR_EOCF)
                    || (JPEG->SR & JPEG_SR_OFNEF);
    jpeg_stop();
    jpeg_flush();
    jpeg_clear_flags();

    return overflow ? 0 : outPos * 4;
}
