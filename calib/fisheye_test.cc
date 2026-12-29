// fisheye_test: the fisheye model and the remap to the network's 384x288 pinhole geometry.
#include <cstdio>
#include <algorithm>
#include <cstdlib>
#include <vector>

#include "calib/fisheye.hh"

static int fails = 0;
#define CHECK(c) do { if (!(c)) { ++fails; std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } } while (0)
#define NEAR(a, b, e) CHECK(std::fabs(double(a) - double(b)) < (e))

int main() {
    const double D = M_PI / 180;
    // equidistant (k = 0): r = f theta; the image's half width covers half the field
    cam::Fisheye f = cam::Fisheye::nominal(640, 480, 137 * D);
    double u, v;
    CHECK(f.project(0, 0, 1, &u, &v)); NEAR(u, 320, 1e-9); NEAR(v, 240, 1e-9);
    const double th = 137 * D / 2;
    CHECK(f.project(std::sin(th), 0, std::cos(th), &u, &v)); NEAR(u, 640, 1e-6); NEAR(v, 240, 1e-9);
    CHECK(f.project(0, std::sin(30 * D), std::cos(30 * D), &u, &v)); NEAR(v, 240 + f.fy * 30 * D, 1e-6);
    CHECK(!f.project(0, 0, -1, &u, &v));                          // behind the lens
    // distortion terms: theta_d grows with k1
    cam::Fisheye g = f; g.k1 = 0.05;
    double u2, v2; g.project(std::sin(th), 0, std::cos(th), &u2, &v2); CHECK(u2 > 640);

    // the remap: a fisheye image that encodes its own coordinates (R = u/4, G = v/4): bilinear is exact on ramps
    std::vector<uint8_t> img(640 * 480 * 3);
    for (int y = 0; y < 480; ++y)
        for (int x = 0; x < 640; ++x) { uint8_t* p = &img[(y * 640 + x) * 3]; p[0] = uint8_t(x / 4); p[1] = uint8_t(y / 4); p[2] = 128; }
    // (x/4 is a step function: compare against the step of the expected coordinate, within one step)
    cam::Remap r(f, 384, 288, 100 * D);
    CHECK(r.width() == 384 && r.height() == 288);
    std::vector<uint8_t> out(384 * 288 * 3);
    r.apply(img.data(), 640 * 3, out.data());
    const double fp = 192 / std::tan(50 * D);
    int checked = 0, bad = 0;
    for (int j = 0; j < 288; j += 7)
        for (int i = 0; i < 384; i += 7) {
            double eu, ev;
            if (!f.project((i + 0.5 - 192) / fp, (j + 0.5 - 144) / fp, 1, &eu, &ev)) continue;
            const uint8_t* o = &out[(j * 384 + i) * 3];
            ++checked;
            if (std::fabs(o[0] * 4 - eu) > 5 || std::fabs(o[1] * 4 - ev) > 5 || o[2] != 128) ++bad;
        }
    CHECK(checked > 2000); CHECK(bad == 0);
    // a 100 deg pinhole view inside a 137 deg lens: every output pixel is covered
    CHECK(r.outside() == 0);
    // centre of the output = the optical axis
    const uint8_t* c = &out[(144 * 384 + 192) * 3]; NEAR(c[0] * 4, 320, 5); NEAR(c[1] * 4, 240, 5);
    // a wider pinhole view than the lens: the corners are outside (black)
    cam::Remap wide(f, 384, 288, 175 * D);       // the corner rays (88 deg) fall outside the image
    CHECK(wide.outside() > 0);
    std::vector<uint8_t> o2(384 * 288 * 3); wide.apply(img.data(), 640 * 3, o2.data());
    CHECK(o2[0] == 0 && o2[1] == 0 && o2[2] == 0);
    // the fused path: remap straight from YUV 4:2:0 planar / NV12 / 4:2:2 == convert to RGB, then remap (+- 8 with nearest chroma;
    // interpolation commutes with the linear YUV->RGB as long as nothing clamps: in-gamut colours)
    {
        const int W = 640, H = 480;
        std::vector<uint8_t> Y(W * H), U(W / 2 * H / 2), V(W / 2 * H / 2), UV(W * H / 2), U2(W / 2 * H), V2(W / 2 * H);
        for (int y = 0; y < H; ++y) for (int x = 0; x < W; ++x) Y[y * W + x] = uint8_t(60 + x * 80 / W + y * 40 / H);      // in gamut: no RGB clamping
        for (int y = 0; y < H / 2; ++y) for (int x = 0; x < W / 2; ++x) {
            U[y * W / 2 + x] = uint8_t(112 + x / 10); V[y * W / 2 + x] = uint8_t(144 - y / 8);
            UV[y * W + 2 * x] = U[y * W / 2 + x]; UV[y * W + 2 * x + 1] = V[y * W / 2 + x];
        }
        for (int y = 0; y < H; ++y) for (int x = 0; x < W / 2; ++x) { U2[y * W / 2 + x] = U[(y / 2) * W / 2 + x]; V2[y * W / 2 + x] = V[(y / 2) * W / 2 + x]; }
        cam::Frame fp; fp.w = W; fp.h = H; fp.fmt = cam::PixFmt::YUV_PLANAR;
        fp.plane[0] = Y.data(); fp.plane[1] = U.data(); fp.plane[2] = V.data(); fp.stride[0] = W; fp.stride[1] = fp.stride[2] = W / 2;
        cam::Frame fn = fp; fn.fmt = cam::PixFmt::NV12; fn.plane[1] = UV.data(); fn.plane[2] = nullptr; fn.stride[1] = W;
        cam::Frame f2 = fp; f2.ch_shift = 0; f2.plane[1] = U2.data(); f2.plane[2] = V2.data(); f2.full_range = true;
        for (const cam::Frame* fr : {&fp, &fn, &f2}) {
            std::vector<uint8_t> a(384 * 288 * 3), b(384 * 288 * 3);
            r.apply(*fr, a.data());
            const auto rgb = cam::to_rgb24(*fr);
            r.apply(rgb.data(), W * 3, b.data());
            int worst = 0;
            for (size_t i = 0; i < a.size(); ++i) worst = std::max(worst, std::abs(int(a[i]) - int(b[i])));
            CHECK(worst <= 8);
            if (worst > 8) std::printf("  fused vs rgb: worst %d (fmt %d)\n", worst, int(fr->fmt));
        }
    }
    // a rotated view (rig "views": camera -> view R): turned 30 deg to the camera's right and 10 deg down, 640 x 480,
    // its pixel (i, j) must sample the camera ray R^T * ((i + .5 - cx) / fx, (j + .5 - cy) / fy, 1)
    {
        cam::PinholeView pv = cam::PinholeView::centred(640, 480, 80 * D);
        const double ya = 30 * D, pa = 10 * D;           // view = Rx(pitch down) * Ry(yaw right) applied to the camera axes
        const double Ry[9] = {std::cos(ya), 0, -std::sin(ya), 0, 1, 0, std::sin(ya), 0, std::cos(ya)};
        const double Rx[9] = {1, 0, 0, 0, std::cos(pa), -std::sin(pa), 0, std::sin(pa), std::cos(pa)};
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) { double v = 0; for (int k = 0; k < 3; ++k) v += Rx[i * 3 + k] * Ry[k * 3 + j]; pv.R[i * 3 + j] = v; }
        cam::Remap rr(f, pv);
        CHECK(rr.width() == 640 && rr.height() == 480);
        std::vector<uint8_t> o3(640 * 480 * 3); rr.apply(img.data(), 640 * 3, o3.data());
        int n = 0, nbad = 0;
        for (int j = 0; j < 480; j += 11)
            for (int i = 0; i < 640; i += 11) {
                const double xv = (i + 0.5 - pv.cx) / pv.fx, yv = (j + 0.5 - pv.cy) / pv.fy;
                const double xc = pv.R[0] * xv + pv.R[3] * yv + pv.R[6], yc = pv.R[1] * xv + pv.R[4] * yv + pv.R[7], zc = pv.R[2] * xv + pv.R[5] * yv + pv.R[8];
                double eu, ev;
                if (!f.project(xc, yc, zc, &eu, &ev) || eu < 4 || ev < 4 || eu > 636 || ev > 476) continue;
                const uint8_t* o = &o3[(j * 640 + i) * 3]; ++n;
                if (std::fabs(o[0] * 4 - eu) > 5 || std::fabs(o[1] * 4 - ev) > 5) ++nbad;
            }
        CHECK(n > 1500); CHECK(nbad == 0);
        // its centre looks 30 deg right of the camera axis (u > cx) and 10 deg down (v > cy)
        const uint8_t* cc = &o3[(240 * 640 + 320) * 3];
        double eu, ev; f.project(std::sin(ya) * std::cos(pa), std::sin(pa), std::cos(ya) * std::cos(pa), &eu, &ev);
        NEAR(cc[0] * 4, eu, 6); NEAR(cc[1] * 4, ev, 6); CHECK(eu > 400 && ev > 260);
        checked += n;
    }
    std::printf("%s (%d remap samples checked)\n", fails ? "FAIL" : "ok fisheye_test", checked);
    return fails ? 1 : 0;
}
