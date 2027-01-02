// frame.hh: one camera image as the remap reads it, and its colour conversion. No libraries.
#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

namespace cam {

// The decoder's own pixels, valid DURING the on_frame callback only (no copy for a software decoder; a
// hardware decoder's DMA buffers are copied once into cached memory first): consumers remap straight from
// them (fisheye.hh Remap::apply(Frame, ...)) or copy what they keep.
enum class PixFmt : uint8_t { RGB24, YUV_PLANAR, NV12 };
struct Frame {
    uint64_t seq = 0;                 // frames delivered since open
    int w = 0, h = 0;
    PixFmt fmt = PixFmt::RGB24;
    const uint8_t* plane[3] = {};     // RGB24: plane[0]; YUV_PLANAR: Y, U, V; NV12: Y, UV
    int stride[3] = {};
    int cw_shift = 1, ch_shift = 1;   // chroma subsampling (log2): 4:2:0 = 1,1; 4:2:2 = 1,0
    bool full_range = false;          // JPEG range (yuvj*); else limited (video) range
    double cpu_read_ms = 0, cpu_decode_ms = 0, cpu_convert_ms = 0;   // this frame's CPU, per stage
    int64_t  pts_us = 0;              // stream time
    uint64_t recv_ns = 0;             // CLOCK_MONOTONIC when the packet's read returned
    uint64_t decoded_ns = 0;          // CLOCK_MONOTONIC after decode + conversion
    uint64_t capture_ns = 0;          // CLOCK_MONOTONIC of the exposure; 0 = not known: the picture is invalid
    bool     stamp_rtcp = false;      // capture_ns is the camera's own, mapped; false: there is none
    bool     key = false;
};

// BT.601, fixed point; limited (video) or full (JPEG) range
inline void yuv_to_rgb(int Y, int U, int V, bool full, uint8_t* o) {
    auto c = [](int v) { return uint8_t(v < 0 ? 0 : v > 255 ? 255 : v); };
    U -= 128; V -= 128;
    if (full) { Y <<= 8; o[0] = c((Y + 359 * V + 128) >> 8); o[1] = c((Y - 88 * U - 183 * V + 128) >> 8); o[2] = c((Y + 454 * U + 128) >> 8); }
    else { Y = (Y - 16) * 298; o[0] = c((Y + 409 * V + 128) >> 8); o[1] = c((Y - 100 * U - 208 * V + 128) >> 8); o[2] = c((Y + 516 * U + 128) >> 8); }
}

// an RGB24 copy of any Frame (snapshots, tests; not the hot path)
inline std::vector<uint8_t> to_rgb24(const Frame& f) {
    std::vector<uint8_t> out(size_t(f.w) * f.h * 3);
    for (int y = 0; y < f.h; ++y)
        for (int x = 0; x < f.w; ++x) {
            uint8_t* o = &out[(size_t(y) * f.w + x) * 3];
            if (f.fmt == PixFmt::RGB24) { const uint8_t* p = f.plane[0] + size_t(y) * f.stride[0] + x * 3; o[0] = p[0]; o[1] = p[1]; o[2] = p[2]; continue; }
            const int Y = f.plane[0][size_t(y) * f.stride[0] + x];
            int U, V;
            if (f.fmt == PixFmt::NV12) { const uint8_t* c = f.plane[1] + size_t(y >> 1) * f.stride[1] + (x & ~1); U = c[0]; V = c[1]; }
            else { const size_t ci = size_t(y >> f.ch_shift); U = f.plane[1][ci * f.stride[1] + (x >> f.cw_shift)]; V = f.plane[2][ci * f.stride[2] + (x >> f.cw_shift)]; }
            yuv_to_rgb(Y, U, V, f.full_range, o);
        }
    return out;
}

}  // namespace cam
