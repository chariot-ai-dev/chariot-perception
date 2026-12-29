#include "calib/remap_lut.hh"

#include <cstring>

#include "calib/fisheye.hh"

#if defined(__aarch64__)
#include <arm_neon.h>
#endif

namespace cam {

namespace {
// Q6 BT.601: limited range Y' = (Y - 16) * 74.5/64, R = Y' + 102/64 V', G = Y' - 25/64 U' - 52/64 V',
// B = Y' + 129/64 U'; full range: Y * 64/64, 90, 22, 46, 113. The same constants in both kernels.
struct Coef { int16_t yk, yo, rv, gu, gv, bu; };
constexpr Coef kLim{74, 16, 102, 25, 52, 129}, kFull{64, 0, 90, 22, 46, 113};

inline uint8_t sat_u8(int v) { return uint8_t(v < 0 ? 0 : v > 255 ? 255 : v); }
inline int16_t sat16(int v) { return int16_t(v < -32768 ? -32768 : v > 32767 ? 32767 : v); }   // vqaddq / vqsubq

// one pixel, scalar: the reference arithmetic (mirrors the NEON kernel exactly)
inline void px_scalar(const uint8_t* Y, int ys, uint32_t yo, uint8_t wx, uint8_t wy, int U, int V, const Coef& k, uint8_t* o) {
    const uint8_t* p = Y + yo;
    const int top = (p[0] * (128 - wx) + p[1] * wx + 64) >> 7;          // 16-bit stage, rounded to 8 bits
    const int bot = (p[ys] * (128 - wx) + p[ys + 1] * wx + 64) >> 7;
    const int y = (top * (128 - wy) + bot * wy + 64) >> 7;
    const int16_t yy = int16_t((y - k.yo) * k.yk);
    const int16_t u = int16_t(U - 128), v = int16_t(V - 128);
    // every product fits int16 (|129 * 128| = 16512); the sums saturate (yy + 129 u reaches 34069), then the
    // rounding saturating narrow (>> 6): exactly vqaddq / vqsubq + vqrshrun
    const int16_t r = sat16(yy + int16_t(k.rv * v));
    const int16_t g = sat16(sat16(yy - int16_t(k.gu * u)) - int16_t(k.gv * v));
    const int16_t b = sat16(yy + int16_t(k.bu * u));
    o[0] = sat_u8((r + 32) >> 6); o[1] = sat_u8((g + 32) >> 6); o[2] = sat_u8((b + 32) >> 6);
}
}  // namespace

bool RemapLut::prepare(const Remap& geo, const Frame& f) {
    if (f.fmt != PixFmt::YUV_PLANAR && f.fmt != PixFmt::NV12) return false;
    if (f.w != geo.in_width() || f.h != geo.in_height()) return false;     // the map was made for another size
    if (f.fmt == PixFmt::YUV_PLANAR && f.stride[1] != f.stride[2]) return false;   // U and V share the offset
    const bool nv12 = f.fmt == PixFmt::NV12;
    const int csx = nv12 ? 1 : f.cw_shift, csy = nv12 ? 1 : f.ch_shift;
    const int cs2 = nv12 ? 0 : f.stride[2];
    if (f.w == w_ && f.h == h_ && f.stride[0] == ys_ && f.stride[1] == cs1_ && cs2 == cs2_ && f.fmt == fmt_ &&
        csx == csx_ && csy == csy_ && f.full_range == full_ && geo.width() == out_w_ && geo.height() == out_h_ &&
        geo.in_width() == f.w && !yoff_.empty())
        return true;
    ++builds_;
    w_ = f.w; h_ = f.h; ys_ = f.stride[0]; cs1_ = f.stride[1]; cs2_ = cs2; fmt_ = f.fmt; csx_ = csx; csy_ = csy;
    full_ = f.full_range; out_w_ = geo.width(); out_h_ = geo.height();
    const size_t n = size_t(out_w_) * out_h_;
    yoff_.assign(n, 0); uoff_.assign(n, 0); wx_.assign(n, 0); wy_.assign(n, 0); valid_.assign(n, 0);
    any_invalid_ = false;
    const int cw = (f.w + (1 << csx) - 1) >> csx, chh = (f.h + (1 << csy) - 1) >> csy;
    for (size_t i = 0; i < n; ++i) {
        const auto& e = geo.entry(i);
        if (!e.valid) { any_invalid_ = true; continue; }            // offsets 0: a safe tap, painted black
        valid_[i] = 1;
        yoff_[i] = uint32_t(e.y) * uint32_t(ys_) + uint32_t(e.x);
        wx_[i] = uint8_t((e.fx + 1) >> 1); wy_[i] = uint8_t((e.fy + 1) >> 1);   // 8-bit -> Q7 (0..128)
        int cx = (((e.x << 8) + e.fx + (128 << csx)) >> 8) >> csx, cy = (((e.y << 8) + e.fy + (128 << csy)) >> 8) >> csy;
        if (cx > cw - 1) cx = cw - 1;
        if (cy > chh - 1) cy = chh - 1;
        if (nv12) uoff_[i] = uint32_t(cy) * uint32_t(cs1_) + 2u * uint32_t(cx);
        else uoff_[i] = uint32_t(cy) * uint32_t(cs1_) + uint32_t(cx);           // V: the same offset in its plane
    }
    return true;
}

void RemapLut::apply_scalar(const Frame& f, uint8_t* out) const {
    const Coef& k = full_ ? kFull : kLim;
    const bool nv12 = fmt_ == PixFmt::NV12;
    const uint8_t* Y = f.plane[0]; const uint8_t* C1 = f.plane[1]; const uint8_t* C2 = f.plane[2];
    const size_t n = yoff_.size();
    for (size_t i = 0; i < n; ++i) {
        uint8_t* o = out + i * 3;
        const int U = nv12 ? C1[uoff_[i]] : C1[uoff_[i]], V = nv12 ? C1[uoff_[i] + 1] : C2[uoff_[i]];
        px_scalar(Y, ys_, yoff_[i], wx_[i], wy_[i], U, V, k, o);
        if (any_invalid_ && !valid_[i]) o[0] = o[1] = o[2] = 0;
    }
}

void RemapLut::apply(const Frame& f, uint8_t* out) const {
#if defined(__aarch64__)
    const Coef& k = full_ ? kFull : kLim;
    const bool nv12 = fmt_ == PixFmt::NV12;
    const uint8_t* Y = f.plane[0]; const uint8_t* C1 = f.plane[1]; const uint8_t* C2 = f.plane[2];
    const size_t n = yoff_.size(), n8 = n & ~size_t(7);
    const int ys = ys_;
    const uint8x8_t c128 = vdup_n_u8(128);
    const int16x8_t yk = vdupq_n_s16(k.yk), yo = vdupq_n_s16(k.yo), rv = vdupq_n_s16(k.rv), gu = vdupq_n_s16(k.gu),
                    gv = vdupq_n_s16(k.gv), bu = vdupq_n_s16(k.bu), c128s = vdupq_n_s16(128);
    alignas(16) uint8_t t00[8], t01[8], t10[8], t11[8], tu[8], tv[8];
    for (size_t i = 0; i < n8; i += 8) {
        for (int j = 0; j < 8; ++j) {                                  // the gather (scattered by the lens)
            const uint8_t* p = Y + yoff_[i + j];
            t00[j] = p[0]; t01[j] = p[1]; t10[j] = p[ys]; t11[j] = p[ys + 1];
            if (nv12) { const uint8_t* c = C1 + uoff_[i + j]; tu[j] = c[0]; tv[j] = c[1]; }
            else { tu[j] = C1[uoff_[i + j]]; tv[j] = C2[uoff_[i + j]]; }
        }
        const uint8x8_t wx = vld1_u8(&wx_[i]), wy = vld1_u8(&wy_[i]);
        const uint8x8_t iwx = vsub_u8(c128, wx), iwy = vsub_u8(c128, wy);
        // 16-bit horizontal blend, rounded to 8 bits; then vertical
        const uint8x8_t top = vrshrn_n_u16(vmlal_u8(vmull_u8(vld1_u8(t00), iwx), vld1_u8(t01), wx), 7);
        const uint8x8_t bot = vrshrn_n_u16(vmlal_u8(vmull_u8(vld1_u8(t10), iwx), vld1_u8(t11), wx), 7);
        const uint8x8_t yv = vrshrn_n_u16(vmlal_u8(vmull_u8(top, iwy), bot, wy), 7);
        const int16x8_t yy = vmulq_s16(vsubq_s16(vreinterpretq_s16_u16(vmovl_u8(yv)), yo), yk);
        const int16x8_t u = vsubq_s16(vreinterpretq_s16_u16(vmovl_u8(vld1_u8(tu))), c128s);
        const int16x8_t v = vsubq_s16(vreinterpretq_s16_u16(vmovl_u8(vld1_u8(tv))), c128s);
        uint8x8x3_t rgb;
        rgb.val[0] = vqrshrun_n_s16(vqaddq_s16(yy, vmulq_s16(rv, v)), 6);
        rgb.val[1] = vqrshrun_n_s16(vqsubq_s16(vqsubq_s16(yy, vmulq_s16(gu, u)), vmulq_s16(gv, v)), 6);
        rgb.val[2] = vqrshrun_n_s16(vqaddq_s16(yy, vmulq_s16(bu, u)), 6);
        vst3_u8(out + i * 3, rgb);
    }
    for (size_t i = n8; i < n; ++i) {
        const int U = C1[uoff_[i]], V = nv12 ? C1[uoff_[i] + 1] : C2[uoff_[i]];
        px_scalar(Y, ys_, yoff_[i], wx_[i], wy_[i], U, V, k, out + i * 3);
    }
    if (any_invalid_)
        for (size_t i = 0; i < n; ++i) if (!valid_[i]) { uint8_t* o = out + i * 3; o[0] = o[1] = o[2] = 0; }
#else
    apply_scalar(f, out);
#endif
}

}  // namespace cam
