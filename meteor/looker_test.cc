// The pipeline with a drawn network: order, newest wins, missing pictures, the turn slot, a network that refuses.
// args: poses.json lenses.json
#include "meteor/looker.hh"

#include <atomic>
#include <chrono>
#include <cstdio>

static int bad = 0;
#define CHECK(c) do { if (!(c)) { if (++bad < 20) std::printf("FAILED line %d: %s\n", __LINE__, #c); } } while (0)
using namespace meteor; using namespace std::chrono_literals;

struct FakeNet : Net {                                     // says "floor, 1.35 m" everywhere, or what the first input value asks
    int n; std::atomic<int>* busy; std::atomic<int> wait; std::atomic<bool> refuse{false}; std::vector<float> in[3], s[3], d[3], u[3];
    FakeNet(int v, std::atomic<int>* b, int w) : n(v), busy(b), wait(w) { for (int i = 0; i < 3; ++i) { in[i].resize(size_t(v) * kInputFloats); s[i].resize(size_t(v) * kSemOut * kCells); d[i].resize(size_t(v) * kDistOut * kCells); u[i].resize(size_t(v) * 9 * kCells); } }
    int views() const override { return n; } int buffers() const override { return 3; }
    float* input(int b, int v) override { return in[b].data() + size_t(v) * kInputFloats; }
    bool run(int b) override {
        CHECK(busy->fetch_add(1) == 0); std::this_thread::sleep_for(std::chrono::milliseconds(wait)); busy->fetch_sub(1); if (refuse) return false;
        for (int v = 0; v < n; ++v) for (int i = 0; i < kCells; ++i) { s[b][size_t((v * kSemOut + 5) * kCells + i)] = 9; d[b][size_t((v * kDistOut + 10) * kCells + i)] = 9; u[b][size_t((v * 9) * kCells + i)] = 9; }
        return true;
    }
    const float* sem(int b, int v) const override { return s[b].data() + size_t(v) * kSemOut * kCells; }
    const float* dist(int b, int v) const override { return d[b].data() + size_t(v) * kDistOut * kCells; }
    const float* use(int b, int v) const override { return u[b].data() + size_t(v) * 9 * kCells; }
    int use_channels() const override { return 9; } std::string error() const override { return "refused"; }
};

int main(int argc, char** argv) {
    if (argc < 3) return 2;
    cam::Rig rig = cam::load_poses(argv[1]); cam::load_lenses(argv[2], rig);
    std::vector<uint8_t> px(640 * 480 * 3 / 2, 128); cam::Frame f; f.w = 640; f.h = 480; f.fmt = cam::PixFmt::NV12; f.plane[0] = px.data(); f.plane[1] = px.data() + 640 * 480; f.stride[0] = f.stride[1] = 640;
    struct Got { int n; std::array<NetView, 4> v; uint8_t cls, use; float d; }; std::mutex m; std::vector<Got> got; std::atomic<int> busy{0};
    auto straight = std::make_unique<FakeNet>(4, &busy, 20); auto side = std::make_unique<FakeNet>(1, &busy, 5); FakeNet* st = straight.get();
    auto wait = [&](size_t n) { for (int i = 0; i < 2000; ++i) { { std::lock_guard<std::mutex> l(m); if (got.size() >= n) return true; } std::this_thread::sleep_for(5ms); } return false; };
    auto count = [&] { std::lock_guard<std::mutex> l(m); return got.size(); };
    auto until = [&](auto f) { for (int i = 0; i < 2000 && !f(); ++i) std::this_thread::sleep_for(5ms); return f(); };      // 10 s: a busy computer is no failure
    {
        Looker k(rig, view_table(rig), std::move(straight), std::move(side), [&](const NetView* v, int n) {
            Got g{}; g.n = n; for (int i = 0; i < n; ++i) { g.v[size_t(i)] = v[i]; if (v[i].ok()) { const size_t c = 18 * 48 + 24; g.cls = v[i].cls[c]; g.use = v[i].use[c]; g.d = v[i].dist_m[c]; } }
            std::lock_guard<std::mutex> l(m); got.push_back(g); }, 0, 0, NearTable{{1.2f, 1.2f, 1.2f, 1.2f, 1.2f, 1.2f}, 3, 5, 1.5f, 2.5f});     // any numbers, no model's
        auto set = [&](uint32_t s) { Pictures p; for (size_t i = 0; i < 4; ++i) p[i] = {&f, 1000ull * s + i, s}; return p; };
        for (uint32_t s = 1; s <= 4; ++s) { k.look(set(s)); CHECK(wait(2 * s)); }              // enough time: four, then a side, in turn
        for (size_t s = 0; s < 4; ++s) {
            const Got &a = got[2 * s], &b = got[2 * s + 1]; CHECK(a.n == 4 && b.n == 1); CHECK(a.cls == 1 && a.use == 1 && a.d < 1.34f && a.d >= .9f);
            for (uint32_t i = 0; i < 4; ++i) CHECK(a.v[i].ok() && a.v[i].view == i && a.v[i].camera == i && a.v[i].seq == s + 1 && a.v[i].t_ns == 1000 * (s + 1) + i);
            CHECK(b.v[0].ok() && b.v[0].view == (s % 2 ? 5u : 4u) && b.v[0].camera == (s % 2) && b.v[0].t_ns == 1000 * (s + 1) + s % 2);      // each view its own camera's time
        }
        size_t n = count(); k.look(set(5), Turn::right); k.look({}, Turn::none); CHECK(wait(n + 2)); CHECK(got[n + 1].v[0].view == 5u);   // empty set: nothing comes
        n = count(); { auto p = set(6); p[1].t_ns = 0; p[2].frame = nullptr; k.look(p, Turn::right); } CHECK(wait(n + 1)); std::this_thread::sleep_for(50ms);
        CHECK(count() == n + 1); CHECK(got[n].v[0].ok() && !got[n].v[1].ok() && !got[n].v[2].ok() && got[n].v[3].ok());      // no time: no view, also no side view from it
        // too fast for the network: the newest is always done, nothing old after something new
        st->wait = 600; { std::lock_guard<std::mutex> l(m); got.clear(); } for (uint32_t s = 10; s < 20; ++s) k.look(set(s));
        st->wait = 20;
        CHECK(until([&] { const auto q = k.stats(); return q.straight + q.dropped_straight == q.sets - 1 && !q.running_since_ns; })); CHECK(until([&] { std::lock_guard<std::mutex> l(m); for (auto& g : got) if (g.n == 4 && g.v[0].seq == 19) return true; return false; }));
        uint32_t last = 0; { std::lock_guard<std::mutex> l(m); for (auto& g : got) if (g.n == 4) { CHECK(g.v[0].seq > last); last = g.v[0].seq; } } CHECK(last == 19); const auto q = k.stats(); CHECK(q.dropped_straight > 0 && q.failed == 0); CHECK(!q.running_since_ns);
        for (size_t was = ~size_t(0), is = 0; was != is; was = is, std::this_thread::sleep_for(200ms)) { std::lock_guard<std::mutex> l(m); is = got.size(); }      // the last side view comes after its straight ones
        n = count(); st->refuse = true; k.look(set(70), Turn::none); CHECK(until([&] { return k.stats().failed == 1; })); CHECK(count() == n); CHECK(k.stats().failed == 1 && k.error() == "refused");   // nothing is handed out
        st->refuse = false; k.look(set(71), Turn::none); CHECK(wait(n + 1));
        k.look(set(72));                                                                         // destroyed while it works
    }
    std::string e; CHECK(!open_tidl("/nowhere", 2, e) && !e.empty()); std::printf("without the board: %s\n", e.c_str());
    std::printf(bad ? "%d failed\n" : "looker: all passed\n", bad); return bad != 0;
}
