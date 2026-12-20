#pragma once

#include "core/bad.h"

typedef enum {
    C_BLACK = 0,
    C_RED = 1,
    C_ORANGE = 2,
    C_YELLOW = 3,
    C_GREEN = 4,
    C_CYAN = 5,
    C_BLUE = 6,
    C_PINK = 7,
    C_PURPLE = 8,
    C_GRAY = 9,
    C_LTRED = 10,
    C_LTGREEN = 11,
    C_LTBLUE = 12,
    C_LTPURPLE = 13,
    C_LTPINK = 14,
    C_WHITE = 15
} Color_t;

#define C_A(color, alpha) ((u8) (((alpha << 4) & 0xF0) | (color & 0xF)))
#define C_O(color) ((u8) (0xF0 | (color  & 0xF)))
#define C_TRANSPARENT ((u8) 0)

#define CO_BLACK ((u8) 0xf0)
#define CO_RED ((u8) 0xf1)
#define CO_ORANGE ((u8) 0xf2)
#define CO_YELLOW ((u8) 0xf3)
#define CO_GREEN ((u8) 0xf4)
#define CO_CYAN ((u8) 0xf5)
#define CO_BLUE ((u8) 0xf6)
#define CO_PINK ((u8) 0xf7)
#define CO_PURPLE ((u8) 0xf8)
#define CO_GRAY ((u8) 0xf9)
#define CO_LTRED ((u8) 0xfa)
#define CO_LTGREEN ((u8) 0xfb)
#define CO_LTBLUE ((u8) 0xfc)
#define CO_LTPURPLE ((u8) 0xfd)
#define CO_LTPINK ((u8) 0xfe)
#define CO_WHITE ((u8) 0xff)

#ifdef PALETTE_IMPL
// xxRRGGBB
const u32 palette_colors[16] = {
    0x00000000ul, // black
    0x00ff0000ul, // red
    0x00ff8000ul, // orange
    0x00ffff00ul, // yellow
    0x0000ff00ul, // green
    0x0000fffful, // cyan
    0x000000fful, // blue
    0x008000fful, // purple
    0x00ff00c3ul, // pink
    0x00aaaaaaul, // gray
    0x00ff8080ul, // light red
    0x00aaffb3ul, // light green
    0x0088cbfful, // light blue
    0x00ee80fful, // light purple
    0x00ffbce2ul, // light pink
    0x00fffffful  // white
};

#else

extern const u32 palette_colors[16];

#endif