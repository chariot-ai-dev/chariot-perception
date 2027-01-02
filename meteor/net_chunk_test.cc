// What goes in comes out; broken blocks give no view and no read outside the block (run it with -fsanitize=address, too).
#include "meteor/net_chunk.hh"

#include <cstdio>
#include <cstdlib>
#include <memory>
#include <vector>

static int bad = 0;
#define CHECK(c) do { if (!(c)) { if (++bad < 20) std::printf("FAILED line %d: %s\n", __LINE__, #c); } } while (0)
using namespace meteor;

int main() {
    std::vector<uint8_t> b(kCells * 5); std::vector<float> d(kCells); for (auto& x : b) x = uint8_t(rand()); for (auto& x : d) x = float(rand() % 800) / 100.f;
    NetView v[4]; for (uint32_t i = 0; i < 4; ++i) { NetView& q = v[i]; q.t_ns = 5 + i; q.view = i; q.seq = 9 + i; q.camera = uint8_t(i); q.cam_x = .4f; q.cam_y = -.3f; q.cam_z = .7f; q.yaw = float(i); q.pitch = -.2f; q.roll = .1f; q.fx = q.fy = 20; q.cx = 24; q.cy = 18; q.w = kCellsW; q.h = kCellsH;
        q.cls = b.data() + i; q.cls_conf = b.data() + kCells; q.use = b.data() + 2 * kCells; q.use_conf = b.data() + 3 * kCells; q.dist_conf = b.data() + 4 * kCells; q.dist_m = d.data(); q.sim_truth = i == 3; }
    alignas(8) static uint8_t buf[kNetChunkMax]; NetView o[4]; NetChunkHeader h{};
    size_t n = pack(v, 4, 77, 123, buf, sizeof buf); CHECK(n == kNetChunkMax); CHECK(unpack(buf, n, o, &h) == 4 && h.seq == 77 && h.pub_ns == 123);
    for (int i = 0; i < 4; ++i) { const NetView &a = v[i], &c = o[i]; CHECK(a.t_ns == c.t_ns && a.view == c.view && a.seq == c.seq && a.camera == c.camera && a.sim_truth == c.sim_truth && a.yaw == c.yaw && a.pitch == c.pitch && a.roll == c.roll && a.cam_y == c.cam_y && a.cx == c.cx && a.fy == c.fy);
        CHECK(!std::memcmp(a.cls, c.cls, kCells) && !std::memcmp(a.cls_conf, c.cls_conf, kCells) && !std::memcmp(a.use, c.use, kCells) && !std::memcmp(a.use_conf, c.use_conf, kCells) && !std::memcmp(a.dist_conf, c.dist_conf, kCells) && !std::memcmp(a.dist_m, c.dist_m, 4 * kCells)); }
    v[1].t_ns = 0; n = pack(v, 4, 1, 1, buf, sizeof buf); CHECK(unpack(buf, n, o) == 3 && o[1].view == 2); CHECK(pack(v, 4, 1, 1, buf, n - 1) == 0);     // a view without a time does not travel
    CHECK(unpack(buf, n - 1, o) == 0); CHECK(unpack(buf, 10, o) == 0); CHECK(unpack(nullptr, n, o) == 0); CHECK(unpack(buf + 1, n - 1, o) == 0);
    for (int t = 0; t < 20000; ++t) {                                     // damaged headers: whatever comes out lies inside the block
        std::unique_ptr<uint64_t[]> own(new uint64_t[(n + 7) / 8]); auto* p = reinterpret_cast<uint8_t*>(own.get()); std::memcpy(p, buf, n);
        for (int k = 0; k < 1 + t % 3; ++k) p[size_t(rand()) % (sizeof(NetChunkHeader) + 3 * sizeof(NetChunkView))] = uint8_t(rand());
        const int m = unpack(p, n, o); for (int i = 0; i < m; ++i) { const size_t c = size_t(o[i].w) * o[i].h; CHECK(o[i].ok() && reinterpret_cast<const uint8_t*>(o[i].dist_m) >= p && o[i].dist_conf + c <= p + n); }
    }
    std::printf(bad ? "%d failed\n" : "net_chunk: all passed\n", bad); return bad != 0;
}
