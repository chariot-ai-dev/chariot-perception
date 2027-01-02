#include "meteor/view_maker.hh"

#include <cmath>

#if defined(__aarch64__)
#include <arm_neon.h>
#endif

namespace meteor {
namespace {
// (v / 255 - mean) / std, the training's numbers
constexpr float kMean[3] = {0.485f, 0.456f, 0.406f}, kStd[3] = {0.229f, 0.224f, 0.225f};
constexpr float scale(int c) { return 1.f / (255.f * kStd[c]); }
constexpr float shift(int c) { return -kMean[c] / kStd[c]; }
}  // namespace

ViewMaker::ViewMaker(const cam::Fisheye& lens, const cam::PinholeView& v, double max_theta_deg)
    : geo_(lens, v), rgb_(size_t(v.w) * v.h * 3), seen_(size_t(kCellsW) * kCellsH) {
    const int bw = v.w / kCellsW, bh = v.h / kCellsH; const double lim = std::cos(max_theta_deg * M_PI / 180);
    for (int cy = 0; cy < kCellsH; ++cy)
        for (int cx = 0; cx < kCellsW; ++cx) {
            int n = 0;
            for (int j = cy * bh; j < (cy + 1) * bh; ++j)
                for (int i = cx * bw; i < (cx + 1) * bw; ++i) {
                    const double x = (i + 0.5 - v.cx) / v.fx, y = (j + 0.5 - v.cy) / v.fy, z = v.R[2] * x + v.R[5] * y + v.R[8];
                    n += geo_.entry(size_t(j) * v.w + i).valid && z / std::sqrt(x * x + y * y + 1) >= lim;
                }
            seen_[size_t(cy) * kCellsW + cx] = 2 * n >= bw * bh;
        }
}

int ViewMaker::cells_seen() const { int n = 0; for (uint8_t s : seen_) n += s; return n; }

bool ViewMaker::make(const cam::Frame& f, float* out) {
    if (!lut_.prepare(geo_, f)) return false;
    lut_.apply(f, rgb_.data()); rgb_to_input(rgb_.data(), rgb_.size() / 3, out);
    return true;
}

void rgb_to_input_scalar(const uint8_t* p, size_t n, float* o) {
    for (int c = 0; c < 3; ++c) for (size_t i = 0; i < n; ++i) o[size_t(c) * n + i] = float(p[3 * i + c]) * scale(c) + shift(c);
}

void rgb_to_input(const uint8_t* p, size_t n, float* o) {
#if defined(__aarch64__)
    size_t i = 0;
    for (; i + 16 <= n; i += 16) {
        const uint8x16x3_t v = vld3q_u8(p + 3 * i);
        for (int c = 0; c < 3; ++c) {
            const float32x4_t s = vdupq_n_f32(shift(c)); const float k = scale(c); float* q = o + size_t(c) * n + i;
            const uint16x8_t a = vmovl_u8(vget_low_u8(v.val[c])), b = vmovl_high_u8(v.val[c]);
            vst1q_f32(q, vfmaq_n_f32(s, vcvtq_f32_u32(vmovl_u16(vget_low_u16(a))), k)); vst1q_f32(q + 4, vfmaq_n_f32(s, vcvtq_f32_u32(vmovl_high_u16(a)), k));
            vst1q_f32(q + 8, vfmaq_n_f32(s, vcvtq_f32_u32(vmovl_u16(vget_low_u16(b))), k)); vst1q_f32(q + 12, vfmaq_n_f32(s, vcvtq_f32_u32(vmovl_high_u16(b)), k));
        }
    }
    for (int c = 0; c < 3; ++c) for (size_t j = i; j < n; ++j) o[size_t(c) * n + j] = float(p[3 * j + c]) * scale(c) + shift(c);
#else
    rgb_to_input_scalar(p, n, o);
#endif
}

}  // namespace meteor
