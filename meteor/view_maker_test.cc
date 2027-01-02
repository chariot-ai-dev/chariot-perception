// The views: a cell's ray in net_out.hh and the place in the lens picture it was taken from are the same direction; the
// normalisation; what counts as seen.   args: poses.json lenses.json
#include "meteor/view_maker.hh"

#include <chrono>
#include <cstdio>
#include <cstdlib>

#include "meteor/views.hh"

static int bad = 0;
#define CHECK(c) do { if (!(c)) { if (++bad < 20) std::printf("FAILED line %d: %s\n", __LINE__, #c); } } while (0)
using namespace meteor;

int main(int argc, char** argv) {
    if (argc < 3) return 2;
    cam::Rig rig = cam::load_poses(argv[1]); cam::load_lenses(argv[2], rig);
    const ViewTable t = view_table(rig); const int W = rig.cameras[0].lens.w, H = rig.cameras[0].lens.h;
    for (int v = 0; v < kViews; ++v) {
        const auto& c = rig.cameras[t[size_t(v)].camera]; const cam::PinholeView pv = pinhole(t[size_t(v)], c.pose); const NetView n = geometry(uint32_t(v), t[size_t(v)], c.pose);
        const cam::Remap map(c.lens, pv); const auto B = cam::rig_axes(c.pose); double worst = 0; int used = 0;
        for (int iy = 0; iy < kCellsH; ++iy) for (int ix = 0; ix < kCellsW; ++ix) {
            const Ray r = ray(n, ix + 0.5, iy + 0.5); double q[3], a, b;                       // into the lens's own axes, through the lens
            for (int i = 0; i < 3; ++i) q[i] = B[size_t(i)] * r.x + B[size_t(3 + i)] * r.y + B[size_t(6 + i)] * r.z;
            if (!c.lens.project(q[0], q[1], q[2], &a, &b)) continue;
            double u = 0, w = 0; int k = 0;                                                     // the four pixels round the cell's centre
            for (int j : {3, 4}) for (int i : {3, 4}) { const auto& e = map.entry(size_t((iy * 8 + j) * 384 + ix * 8 + i)); if (e.valid) { u += e.x + e.fx / 256.; w += e.y + e.fy / 256.; ++k; } }
            if (k < 4) continue;
            worst = std::max(worst, std::hypot(u / 4 - a, w / 4 - b)); ++used;
        }
        const ViewMaker m(c.lens, pv, c.max_theta_deg), wide(c.lens, pv, 75);
        std::printf("view %d: cell rays and lens picture differ by at most %.3f pixels (%d cells); seen %d of %d cells, without the calibration's limit %d\n", v, worst, used, m.cells_seen(), kCells, wide.cells_seen());
        CHECK(worst < 0.05); CHECK(used > 1000);
        if (v < kStraight) CHECK(m.cells_seen() == kCells); else CHECK(m.cells_seen() < wide.cells_seen() && wide.cells_seen() < kCells && m.cells_seen() > kCells / 4);
    }
    CHECK(geometry(4, t[4], rig.cameras[0].pose).yaw > 1.2f); CHECK(geometry(5, t[5], rig.cameras[1].pose).yaw < -1.2f);
    // numbers: vector = scalar = the training's formula
    std::vector<uint8_t> px(3 * 1003); for (auto& p : px) p = uint8_t(rand()); std::vector<float> a(px.size()), b(px.size());
    rgb_to_input(px.data(), 1003, a.data()); rgb_to_input_scalar(px.data(), 1003, b.data());
    for (size_t i = 0; i < 1003; ++i) for (size_t c = 0; c < 3; ++c) {
        const double mean[3] = {.485, .456, .406}, sd[3] = {.229, .224, .225}; const double w = (px[3 * i + c] / 255. - mean[c]) / sd[c];
        CHECK(std::fabs(a[c * 1003 + i] - w) < 1e-5); CHECK(std::fabs(a[c * 1003 + i] - b[c * 1003 + i]) < 1e-6);
    }
    // a picture of another size is refused; a grey one gives grey where the lens sees and black elsewhere
    std::vector<uint8_t> nv(size_t(W) * H * 3 / 2, 128); cam::Frame f; f.w = W; f.h = H; f.fmt = cam::PixFmt::NV12; f.plane[0] = nv.data(); f.plane[1] = nv.data() + W * H; f.stride[0] = f.stride[1] = W;
    std::vector<float> out(kInputFloats, 99.f); ViewMaker m(rig.cameras[0].lens, pinhole(t[4], rig.cameras[0].pose), 75);
    { auto g = f; g.w = 320; CHECK(!m.make(g, out.data())); CHECK(out[0] == 99.f); }
    CHECK(m.make(f, out.data())); int grey = 0, black = 0; for (size_t i = 0; i < 384 * 288; ++i) { if (std::fabs(out[i] - (130 / 255.f - .485f) / .229f) < .03f) ++grey; else if (std::fabs(out[i] + .485f / .229f) < 1e-5f) ++black; }
    CHECK(grey + black == 384 * 288); CHECK(black > 1000);
    const auto t0 = std::chrono::steady_clock::now(); for (int i = 0; i < 100; ++i) m.make(f, out.data());
    std::printf("one view %.2f ms\n", std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / 100);
    std::printf(bad ? "%d failed\n" : "view_maker: all passed\n", bad); return bad != 0;
}
