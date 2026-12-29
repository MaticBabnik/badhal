import std.core;
import std.mem;

struct Header {
    char tag[4];
    u32 fps;
    u32 nFrames;
    u16 width;
    u16 height;
};

Header header @ 0x00;

u32 offsets[header.nFrames + 1] @ 0x10;

struct Frame {
    u32 index  = std::core::array_index();
    u32 start  = $;
    u32 length = offsets[index + 1] - offsets[index];
    u16 soi    = std::mem::read_unsigned(start, 2, std::mem::Endian::Big);

    u8 data[length] [[sealed]];
} [[hex::visualize("image", data)]];

Frame frames[header.nFrames] @ offsets[0];
