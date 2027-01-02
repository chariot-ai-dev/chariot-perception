// A picture's time over the whole way: the sender's stamp, the socket, the source, the hub, the network, the NetView.
// It is the right moment in CLOCK_MONOTONIC to 1 ms or there is none; also when the wall clock is set meanwhile.
// args: poses.json lenses.json
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>

#include "camingest/lens_hub.hh"
#include "camingest/raw_udp.hh"
#include "meteor/looker.hh"

static int bad = 0;
#define CHECK(c) do { if (!(c)) { if (++bad < 20) std::printf("FAILED line %d: %s\n", __LINE__, #c); } } while (0)
using namespace meteor; using namespace std::chrono_literals;

struct Blank : Net {
    std::vector<float> in = std::vector<float>(size_t(4) * kInputFloats), out = std::vector<float>(size_t(4) * 64 * kCells);
    int views() const override { return 4; } int buffers() const override { return 1; }
    float* input(int, int v) override { return in.data() + size_t(v) * kInputFloats; } bool run(int) override { return true; }
    const float* sem(int, int) const override { return out.data(); } const float* dist(int, int) const override { return out.data(); } const float* use(int, int) const override { return out.data(); }
    int use_channels() const override { return 9; } std::string error() const override { return ""; }
};

static std::atomic<int64_t> set_by{0};                               // how far "somebody" has set this computer's wall clock
static cam::Clocks wall() { cam::Clocks c = cam::clocks(); c.real_ns += uint64_t(set_by.load()); return c; }

int main(int argc, char** argv) {
    if (argc < 3) return 2;
    cam::Rig rig = cam::load_poses(argv[1]); cam::load_lenses(argv[2], rig); auto& hub = cam::LensHub::instance();
    std::atomic<uint64_t> t_ns{0}; std::atomic<int> views{0};
    Looker look(rig, view_table(rig), std::make_unique<Blank>(), nullptr, [&](const NetView* v, int) { CHECK(v[0].ok()); t_ns = v[0].t_ns; ++views; });
    const int port = 20000 + int(getpid() % 20000); auto src = cam::make_raw_udp_source("rawudp://127.0.0.1:" + std::to_string(port), 200, wall);
    std::thread th([&] { src->run([&](const cam::Frame& f) { hub.put(0, f, f.capture_ns); }, {}); });
    const int fd = socket(AF_INET, SOCK_DGRAM, 0); sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons(uint16_t(port)); inet_pton(AF_INET, "127.0.0.1", &a.sin_addr);
    const std::vector<uint8_t> px(640 * 480 * 3 / 2, 128); uint32_t seq = 0; cam::LensPicture p;
    // one picture taken `age` ms ago by a sender whose clock stands `sender` from true: the error of its NetView's time in ms, or none
    constexpr double kNone = 1e9;
    auto error = [&](int age, int64_t sender) {
        for (int tries = 0; tries < 200; ++tries) {
            const cam::Clocks c = cam::clocks(); const uint64_t taken = c.mono_ns - uint64_t(age) * 1000000; int i = 0;
            for (auto& d : cam::raw_packetize(++seq, c.real_ns + uint64_t(sender) - uint64_t(age) * 1000000, 640, 480, cam::RAW_NV12, 0, px.data(), px.size())) { sendto(fd, d.data(), d.size(), 0, reinterpret_cast<sockaddr*>(&a), sizeof a); if (++i % 40 == 0) std::this_thread::sleep_for(1ms); }
            for (int w = 0; w < 20; ++w, std::this_thread::sleep_for(5ms)) {
                if (!hub.take(0, p)) continue;
                const cam::Frame f = p.frame(); Pictures s; s[0] = {&f, p.t_ns, p.seq}; const int n = views; look.look(s, Turn::none);
                if (!p.t_ns) { std::this_thread::sleep_for(20ms); CHECK(views == n); return kNone; }
                for (int k = 0; k < 1000 && views == n; ++k) std::this_thread::sleep_for(2ms);
                CHECK(views == n + 1); return double(int64_t(t_ns - taken)) / 1e6;
            }
        }
        CHECK(!"the picture never came"); return kNone;
    };
    auto right = [](double e) { return std::fabs(e) < 1; };
    for (int age : {20, 60, 200}) CHECK(right(error(age, 0)));
    CHECK(error(700, 0) == kNone);
    for (int64_t step : {int64_t(40000000), int64_t(-80000000)}) {
        const int64_t before = set_by; set_by = before + step; const auto t = std::chrono::steady_clock::now(); int none = 0, good = 0;
        while (std::chrono::steady_clock::now() - t < 900ms) {          // some senders follow at once, some not yet: never a wrong time
            const bool follows = std::chrono::steady_clock::now() - t > 300ms || (none & 1); const double e = error(30, follows ? before + step : before);
            if (e == kNone) ++none; else { ++good; CHECK(right(e)); }
        }
        CHECK(none > 2); CHECK(right(error(30, before + step))); CHECK(good > 0);
    }
    src->stop(); th.join(); close(fd);
    std::printf(bad ? "%d failed\n" : "time: all passed\n", bad); return bad != 0;
}
