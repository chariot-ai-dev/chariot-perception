#include "camingest/lens_hub.hh"

#include <atomic>
#include <cstdio>
#include <thread>

static int bad = 0;
#define CHECK(c) do { if (!(c)) { if (++bad < 20) std::printf("FAILED line %d: %s\n", __LINE__, #c); } } while (0)

int main() {
    auto& h = cam::LensHub::instance(); std::atomic<int> woken{0}; h.set_wake([](void* c) { ++*static_cast<std::atomic<int>*>(c); }, &woken);
    std::vector<uint8_t> b(40 * 24, 9); cam::Frame f; f.w = 32; f.h = 16; f.fmt = cam::PixFmt::NV12; f.plane[0] = b.data(); f.plane[1] = b.data() + 40 * 16; f.stride[0] = f.stride[1] = 40;   // rows with gaps
    for (int y = 0; y < 24; ++y) for (int x = 32; x < 40; ++x) b[size_t(y * 40 + x)] = 77;
    cam::LensPicture p; CHECK(!h.take(0, p)); f.seq = 1; CHECK(h.put(0, f, 5)); f.seq = 2; CHECK(h.put(0, f, 6)); CHECK(h.replaced(0) == 1 && woken == 2);
    CHECK(h.take(0, p) && p.seq == 2 && p.t_ns == 6 && p.w == 32 && p.px.size() == 32 * 24); for (uint8_t v : p.px) CHECK(v == 9);
    CHECK(!h.take(0, p) && p.seq == 2); CHECK(p.frame().plane[1] == p.px.data() + 32 * 16);
    { auto g = f; g.fmt = cam::PixFmt::RGB24; CHECK(!h.put(0, g, 1)); g = f; g.w = 31; CHECK(!h.put(0, g, 1)); CHECK(!h.put(4, f, 1)); CHECK(!h.take(0, p)); }
    std::atomic<bool> done{false}; std::thread w([&] { std::vector<uint8_t> c(32 * 24); cam::Frame g; g.w = 32; g.h = 16; g.fmt = cam::PixFmt::NV12; g.plane[0] = c.data(); g.plane[1] = c.data() + 512; g.stride[0] = g.stride[1] = 32;
        for (uint64_t i = 1; i <= 20000; ++i) { std::memset(c.data(), int(i & 255), c.size()); g.seq = i; h.put(1, g, i); } done = true; });
    uint32_t last = 0; for (;;) { const bool end = done; if (h.take(1, p)) { CHECK(p.seq > last && p.t_ns == p.seq); last = p.seq; for (uint8_t v : p.px) CHECK(v == uint8_t(p.seq)); } else if (end) break; }     // never half a picture, never an older one
    w.join(); CHECK(last == 20000); h.set_wake(nullptr, nullptr); const int n = woken; h.put(2, f, 1); CHECK(woken == n);
    std::printf(bad ? "%d failed\n" : "lens_hub: all passed\n", bad); return bad != 0;
}
