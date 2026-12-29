#pragma once
#include <core/bad.h>
#include "../hwdef/jpeg.h"

typedef enum {
    JCS_Gray = 0,
    JCS_YUV = 1,
    JCS_RGB = 2,
    JCS_CMYK = 3,
} JPEG_ColorSpace_t;

typedef enum {
    JSS_Gray = 0,
    JSS_444 = 1,
    JSS_422 = 2,
    JSS_420 = 3,
} JPEG_Subsampling_t;

typedef struct {
    u32 width, height;
    JPEG_ColorSpace_t colorspace;
    JPEG_Subsampling_t subsampling;
    u32 mcuW, mcuH;   // MCU size in pixels
    u32 mcuBytes;     // decoded bytes per MCU
    u32 mcusPerRow;
    u32 nMCU;         // total MCUs output (incl. partial)
    u32 outBytes;     // nMCU * mcuBytes
} JPEG_Info_t;

void jpeg_init();

// decode mode with header parsing; stops any running conversion
void jpeg_decode_setup();

void jpeg_start();

void jpeg_stop();

void jpeg_flush();

void jpeg_dma_enable(bool in, bool out);

void jpeg_dma_disable();

u32 jpeg_status();

bool jpeg_header_done();

bool jpeg_conv_done();

void jpeg_clear_flags();

// clears just the given flags (JPEG_SR_EOCF, JPEG_SR_HPDF)
void jpeg_clear_interrupts(u32 flags);

void jpeg_enable_interrupts(u32 mask);

void jpeg_disable_interrupts(u32 mask);

// read after header parsing (CONFR reads 0 between EOC and stop), false for unsupported formats
bool jpeg_get_info(JPEG_Info_t *info);

// CPU-fed decode, returns bytes written to out (or 0 on failure)
u32 jpeg_decode_poll(
    const u8 *in, u32 n, u32 *out, u32 outCap, JPEG_Info_t *info
);
