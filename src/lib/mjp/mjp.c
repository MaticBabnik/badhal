#include "./mjp.h"

#define MJP_MAGIC 0x4A4D4D00ul // "\0MMJ"

MjpResult mjp_init(const MjpFile **ctx, const void *buf, u32 fileLen) {
    *ctx = nullptr;

    const MjpFile *mjp = buf;

    if (fileLen < sizeof(MjpFile)) return MJP_FILE_TRUNCATED;
    if (mjp->tag != MJP_MAGIC) return MJP_INVALID_TAG;
    if (mjp->fps == 0) return MJP_INVALID_TAG;
    if (mjp->width == 0 || mjp->height == 0) return MJP_INVALID_DIMS;
    // are offsets in bounds?
    if (fileLen < sizeof(MjpFile) + (mjp->nFrames + 1) * sizeof(u32)) return MJP_FILE_TRUNCATED;
    // are frames in bounds?
    u32 eofOffset = mjp->frameOffsets[mjp->nFrames];
    if (eofOffset > fileLen) return MJP_FILE_TRUNCATED;

    // file seems to be ok
    *ctx = mjp; 
    return MJP_OK;
}

MjpResult mjp_framedata(const MjpFile *ctx, MjpFrameInfo *info, u32 idx) {
    if (idx >= ctx->nFrames) return MJP_FRAME_OOB;

    u32 start = ctx->frameOffsets[idx];
    u32 end = ctx->frameOffsets[idx + 1];

    // if start>end we fuck up... too bad
    info->dataStart = (const u8*)ctx + start;
    info->dataLength = end-start;

    return MJP_OK;
}
