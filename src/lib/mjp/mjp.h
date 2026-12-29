#pragma once
#include <core/bad.h>

typedef enum {
    MJP_OK = 0,
    MJP_INVALID_TAG = 1,
    MJP_INVALID_FPS = 2,
    MJP_INVALID_DIMS = 3,
    MJP_FILE_TRUNCATED = 4,
    MJP_FRAME_OOB = 5,
} MjpResult;

typedef struct {
    u32 tag;
    u32 fps;
    u32 nFrames;
    u16 width;
    u16 height;

    u32 frameOffsets[];
} MjpFile;

typedef struct {
    const u8 *dataStart;
    u32 dataLength;
} MjpFrameInfo;

MjpResult mjp_init(const MjpFile **ctx, const void * buf, u32 fileLen);
MjpResult mjp_framedata(const MjpFile *ctx, MjpFrameInfo * info, u32 idx);

