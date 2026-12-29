// remap_lut_test: the LUT remap (a) NEON == scalar bit-exact (on aarch64 only), (b) close to the
// float reference (Remap::apply(Frame)), (c) its speed (meaningful only natively), for NV12, 4:2:0, 4:2:2.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "calib/fisheye.hh"
#include "calib/remap_lut.hh"

static int fails = 0;
#define CHECK(c) do { if (!(c)) { ++fails; std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } } while (0)

int main(int argc, char** argv) {
    const int iters = argc > 1 ? std::atoi(argv[1]) : 50;
    const int W = 640, H = 480;
    std::vector<uint8_t> Y(W * H), U(W / 2 * H / 2), V(W / 2 * H / 2), UV(W * H / 2), U2(W / 2 * H), V2(W / 2 * H);
    srand(7);
    for (auto& p : Y) p = uint8_t(rand());                         // noise: every tap matters, extremes included
    for (size_t i = 0; i < U.size(); ++i) { U[i] = uint8_t(rand()); V[i] = uint8_t(rand()); }
    for (int y = 0; y < H / 2; ++y) for (int x = 0; x < W / 2; ++x) { UV[y * W + 2 * x] = U[y * W / 2 + x]; UV[y * W + 2 * x + 1] = V[y * W / 2 + x]; }
    for (int y = 0; y < H; ++y) for (int x = 0; x < W / 2; ++x) { U2[y * W / 2 + x] = U[(y / 2) * W / 2 + x]; V2[y * W / 2 + x] = V[(y / 2) * W / 2 + x]; }
    cam::Frame fp; fp.w = W; fp.h = H; fp.fmt = cam::PixFmt::YUV_PLANAR;
    fp.plane[0] = Y.data(); fp.plane[1] = U.data(); fp.plane[2] = V.data(); fp.stride[0] = W; fp.stride[1] = fp.stride[2] = W / 2;
    cam::Frame fn = fp; fn.fmt = cam::PixFmt::NV12; fn.plane[1] = UV.data(); fn.plane[2] = nullptr; fn.stride[1] = W;
    cam::Frame f2 = fp; f2.ch_shift = 0; f2.plane[1] = U2.data(); f2.plane[2] = V2.data(); f2.full_range = true;
    const double D = M_PI / 180;
    for (double out_hfov : {100.0, 175.0}) {                       // 175: with pixels outside the lens
        cam::Remap geo(cam::Fisheye::nominal(W, H, 137 * D, 137 * D), 384, 288, out_hfov * D);
        for (const cam::Frame* f : {&fn, &fp, &f2}) {
            cam::RemapLut lut;
            CHECK(lut.prepare(geo, *f));
            std::vector<uint8_t> a(384 * 288 * 3), b(a.size()), ref(a.size());
            lut.apply(*f, a.data()); lut.apply_scalar(*f, b.data());
            CHECK(a == b);                                          // NEON == scalar, bit for bit
            geo.apply(*f, ref.data());
            int worst = 0; long sum = 0;
            for (size_t i = 0; i < a.size(); ++i) { const int d = std::abs(int(a[i]) - int(ref[i])); worst = std::max(worst, d); sum += d; }
            // noise images are the worst case for the 7-bit weights and Q6 colour: bounded, mean tiny
            CHECK(worst <= 12); CHECK(double(sum) / a.size() < 1.5);
            const auto t0 = std::chrono::steady_clock::now();
            for (int i = 0; i < iters; ++i) lut.apply(*f, a.data());
            const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / iters;
            const auto t1 = std::chrono::steady_clock::now();
            for (int i = 0; i < iters; ++i) geo.apply(*f, ref.data());
            const double ms_ref = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t1).count() / iters;
            std::printf("  fmt %d out %3.0f deg: lut %.3f ms (ref %.3f ms) per 384x288; vs ref worst %d mean %.2f\n",
                        int(f->fmt), out_hfov, ms, ms_ref, worst, double(sum) / a.size());
        }
    }
    // odd sizes and padded strides (decoders pad lines): NEON == scalar, within the reference, no OOB (ASan)
    for (int ow : {383, 385}) {
        const int Wd = 641, Hd = 481, ys = 704, cs = 352, chh = (Hd + 1) / 2;
        std::vector<uint8_t> Yp(size_t(ys) * Hd), Up(size_t(cs) * chh), Vp(size_t(cs) * chh), UVp(size_t(ys) * chh);
        for (auto& v : Yp) { v = uint8_t(rand()); }
        for (auto& v : Up) { v = uint8_t(rand()); }
        for (auto& v : Vp) { v = uint8_t(rand()); }
        for (auto& v : UVp) v = uint8_t(rand());
        cam::Remap geo(cam::Fisheye::nominal(Wd, Hd, 137 * D, 137 * D), ow, 287, 120 * D);
        cam::Frame a3; a3.w = Wd; a3.h = Hd; a3.fmt = cam::PixFmt::YUV_PLANAR;
        a3.plane[0] = Yp.data(); a3.plane[1] = Up.data(); a3.plane[2] = Vp.data(); a3.stride[0] = ys; a3.stride[1] = a3.stride[2] = cs;
        cam::Frame b3 = a3; b3.fmt = cam::PixFmt::NV12; b3.plane[1] = UVp.data(); b3.plane[2] = nullptr; b3.stride[1] = ys;
        for (const cam::Frame* f : {&a3, &b3}) {
            cam::RemapLut lut; CHECK(lut.prepare(geo, *f));
            std::vector<uint8_t> x(size_t(ow) * 287 * 3), y(x.size()), z(x.size());
            lut.apply(*f, x.data()); lut.apply_scalar(*f, y.data()); geo.apply(*f, z.data());
            CHECK(x == y);                                       // the NEON tail (ow*287 % 8 != 0) included
            int worst = 0; for (size_t i = 0; i < x.size(); ++i) worst = std::max(worst, std::abs(int(x[i]) - int(z[i])));
            CHECK(worst <= 12);
        }
        cam::Frame small = a3; small.w = 320; small.h = 240;     // a frame of another size than the map's input
        cam::RemapLut lut; CHECK(!lut.prepare(geo, small));
    }
#if defined(__aarch64__)
    std::printf("kernel: NEON\n");
#else
    std::printf("kernel: scalar\n");
#endif
    std::printf("%s\n", fails ? "FAIL remap_lut_test" : "ok remap_lut_test");
    return fails ? 1 : 0;
}
