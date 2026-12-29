// fisheye.hh: fisheye (Kannala-Brandt / OpenCV fisheye model) -> pinhole remap, precomputed once per
// camera, applied per frame with bilinear interpolation. No OpenCV needed.
// The output is the network's input geometry: a 4:3 pinhole view (default 384x288) looking along the camera's
// optical axis with the horizontal field of view `hfov` (rad). Images are packed RGB24.
#pragma once
#include <cmath>
#include <cstdint>
#include <vector>

#include "calib/frame.hh"

namespace cam {

struct Fisheye {                       // the camera's calibration at the stream's resolution
    double fx = 0, fy = 0, cx = 0, cy = 0;
    double k1 = 0, k2 = 0, k3 = 0, k4 = 0;     // theta_d = theta (1 + k1 t^2 + k2 t^4 + k3 t^6 + k4 t^8)
    int w = 0, h = 0;
    // a nominal equidistant lens: horizontal field `hfov_rad` over the full width, vertical `vfov_rad` over
    // the full height (0: square pixels). Until a calibration replaces it.
    static Fisheye nominal(int w, int h, double hfov_rad, double vfov_rad = 0) {
        Fisheye f; f.w = w; f.h = h; f.cx = w / 2.0; f.cy = h / 2.0;
        f.fx = (w / 2.0) / (hfov_rad / 2.0);
        f.fy = vfov_rad > 0 ? (h / 2.0) / (vfov_rad / 2.0) : f.fx;
        return f;
    }
    // a ray (camera frame: x right, y down, z forward) -> fisheye pixel; false behind the lens
    bool project(double x, double y, double z, double* u, double* v) const {
        const double r = std::hypot(x, y);
        const double th = std::atan2(r, z);
        if (th > 1.75) return false;                      // > ~100 deg off axis: outside any CS fisheye here
        const double t2 = th * th;
        const double thd = th * (1 + t2 * (k1 + t2 * (k2 + t2 * (k3 + t2 * k4))));
        const double s = r > 1e-12 ? thd / r : 1.0;
        *u = fx * x * s + cx; *v = fy * y * s + cy;
        return true;
    }
};

// A pinhole output view: its size and intrinsics, and R = the rotation from the CAMERA frame to the VIEW frame
// (rows: the view's x right, y down, z forward expressed in the camera frame). Identity = along the optical axis.
struct PinholeView {
    int w = 384, h = 288;
    double fx = 0, fy = 0, cx = 0, cy = 0;
    double R[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    static PinholeView centred(int w, int h, double hfov_rad) {
        PinholeView v; v.w = w; v.h = h; v.fx = v.fy = (w / 2.0) / std::tan(hfov_rad / 2.0); v.cx = w / 2.0; v.cy = h / 2.0;
        return v;
    }
};

class Remap {
public:
    // output w x h pinhole with horizontal field `hfov` (rad), square pixels, centred, along the optical axis
    Remap(const Fisheye& in, int out_w = 384, int out_h = 288, double hfov = 100.0 * M_PI / 180.0)
        : Remap(in, PinholeView::centred(out_w, out_h, hfov)) {}
    // any pinhole view
    Remap(const Fisheye& in, const PinholeView& pv) : in_w_(in.w), in_h_(in.h), w_(pv.w), h_(pv.h), map_(size_t(pv.w) * pv.h) {
        const int out_w = pv.w, out_h = pv.h;
        for (int j = 0; j < out_h; ++j)
            for (int i = 0; i < out_w; ++i) {
                double u, v;
                Entry& e = map_[size_t(j) * out_w + i];
                // the view's ray (x right, y down, z forward), into the camera frame: R^T * ray
                const double xv = (i + 0.5 - pv.cx) / pv.fx, yv = (j + 0.5 - pv.cy) / pv.fy;
                const double xc = pv.R[0] * xv + pv.R[3] * yv + pv.R[6], yc = pv.R[1] * xv + pv.R[4] * yv + pv.R[7],
                             zc = pv.R[2] * xv + pv.R[5] * yv + pv.R[8];
                if (!in.project(xc, yc, zc, &u, &v) ||
                    u < 0 || v < 0 || u > in.w - 1.001 || v > in.h - 1.001) { e.valid = false; ++outside_; continue; }
                e.valid = true; e.x = int32_t(u); e.y = int32_t(v);
                e.fx = uint16_t((u - e.x) * 256); e.fy = uint16_t((v - e.y) * 256);
            }
    }
    // in: in_w x in_h RGB24 (stride bytes per row); out: w x h RGB24, black where the lens sees nothing
    void apply(const uint8_t* in, int stride, uint8_t* out) const {
        for (int j = 0; j < h_; ++j)
            for (int i = 0; i < w_; ++i) {
                const Entry& e = map_[size_t(j) * w_ + i];
                uint8_t* o = out + (size_t(j) * w_ + i) * 3;
                if (!e.valid) { o[0] = o[1] = o[2] = 0; continue; }
                const uint8_t* p = in + size_t(e.y) * stride + size_t(e.x) * 3;
                const uint8_t* q = p + stride;
                for (int c = 0; c < 3; ++c) {
                    const int top = p[c] * (256 - e.fx) + p[c + 3] * e.fx;
                    const int bot = q[c] * (256 - e.fx) + q[c + 3] * e.fx;
                    o[c] = uint8_t((top * (256 - e.fy) + bot * e.fy + (1 << 15)) >> 16);
                }
            }
    }
    // Straight from the decoder's pixels (any Frame format): no full-frame conversion, only the output
    // pixels are interpolated (luma bilinear, chroma bilinear at the subsampled position) and converted.
    void apply(const Frame& f, uint8_t* out) const {
        if (f.fmt == PixFmt::RGB24) { apply(f.plane[0], f.stride[0], out); return; }
        const bool nv12 = f.fmt == PixFmt::NV12;
        const int csx = nv12 ? 1 : f.cw_shift, csy = nv12 ? 1 : f.ch_shift;
        const int cw = (f.w + (1 << csx) - 1) >> csx, chh = (f.h + (1 << csy) - 1) >> csy;
        const uint8_t* Yp = f.plane[0]; const int ys = f.stride[0];
        for (int j = 0; j < h_; ++j)
            for (int i = 0; i < w_; ++i) {
                const Entry& e = map_[size_t(j) * w_ + i];
                uint8_t* o = out + (size_t(j) * w_ + i) * 3;
                if (!e.valid) { o[0] = o[1] = o[2] = 0; continue; }
                const uint8_t* p = Yp + size_t(e.y) * ys + e.x;
                const int top = p[0] * (256 - e.fx) + p[1] * e.fx, bot = p[ys] * (256 - e.fx) + p[ys + 1] * e.fx;
                const int Y = (top * (256 - e.fy) + bot * e.fy + (1 << 15)) >> 16;
                // chroma: the nearest sample at (u, v) / 2^shift (chroma is half resolution already; bilinear
                // chroma doubled the remap's cost for no visible gain at 384x288)
                int cx = (((e.x << 8) + e.fx + (128 << csx)) >> 8) >> csx, cy = (((e.y << 8) + e.fy + (128 << csy)) >> 8) >> csy;
                if (cx > cw - 1) cx = cw - 1;
                if (cy > chh - 1) cy = chh - 1;
                int U, V;
                if (nv12) { const uint8_t* c = f.plane[1] + size_t(cy) * f.stride[1] + 2 * cx; U = c[0]; V = c[1]; }
                else { U = f.plane[1][size_t(cy) * f.stride[1] + cx]; V = f.plane[2][size_t(cy) * f.stride[2] + cx]; }
                yuv_to_rgb(Y, U, V, f.full_range, o);
            }
    }
    int width() const { return w_; }
    int height() const { return h_; }
    int in_width() const { return in_w_; }
    int in_height() const { return in_h_; }
    size_t outside() const { return outside_; }       // output pixels the lens does not cover
    // the float map, quantised: the top-left input tap and the 8-bit fractions (remap_lut.cc builds on it)
    struct Entry { int32_t x = 0, y = 0; uint16_t fx = 0, fy = 0; bool valid = false; };
    const Entry& entry(size_t i) const { return map_[i]; }
private:
    int in_w_, in_h_, w_, h_;
    std::vector<Entry> map_;
    size_t outside_ = 0;
};

}  // namespace cam
