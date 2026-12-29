// remap_lut.hh: the fast fisheye remap from the decoder's YUV (4:2:0 / 4:2:2 planar, NV12) to RGB24, for the
// A72: a structure-of-arrays LUT per output pixel (luma offset, chroma offset(s), 7-bit bilinear weights),
// rebuilt only when the frame layout changes; a NEON kernel (8 output pixels per step: gathered taps,
// 16-bit blend, Q6 YUV->RGB, saturating narrow, interleaved store) and a scalar kernel with the SAME
// arithmetic (bit-exact: remap_lut_test runs both on aarch64). Luma bilinear, chroma nearest.
// 10 bytes of LUT per output pixel (1.1 MB for 384x288): streamed once per frame.
#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

#include "calib/frame.hh"

namespace cam {

class Remap;   // fisheye.hh: the geometry (the float map this LUT is built from)

class RemapLut {
public:
    // (re)builds for the frame's layout if needed; false: not a YUV / NV12 frame
    bool prepare(const Remap& geo, const Frame& f);
    void apply(const Frame& f, uint8_t* out_rgb) const;          // NEON on aarch64, else scalar
    void apply_scalar(const Frame& f, uint8_t* out_rgb) const;   // the reference
    size_t pixels() const { return yoff_.size(); }
    uint64_t builds() const { return builds_; }   // layout changes seen (should stay 1 per stream)
private:
    // layout key
    int w_ = 0, h_ = 0, ys_ = 0, cs1_ = 0, cs2_ = 0; PixFmt fmt_ = PixFmt::RGB24; int csx_ = 0, csy_ = 0; bool full_ = false;
    int out_w_ = 0, out_h_ = 0;
    std::vector<uint32_t> yoff_;      // top-left luma tap: y * stride + x
    std::vector<uint32_t> uoff_;      // chroma (nearest): planar U (= V) offset / NV12 UV pair offset
    std::vector<uint8_t> wx_, wy_;    // 0..128 (Q7)
    std::vector<uint8_t> valid_;      // 0: outside the lens (black)
    bool any_invalid_ = false;
    uint64_t builds_ = 0;
};

}  // namespace cam
