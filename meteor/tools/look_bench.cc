// look_bench: the whole way from full-lens pictures to cells, at a steady rate, on the board: times, load, what was lost.
//   look_bench POSES LENSES MODEL4 MODEL1|- SETS.nv12|udp:PORT SETS_PER_SECOND SECONDS [CELLS.out]
// udp:PORT: live, camera k at PORT + k, as camingest takes them (camingest/tools/raw_replay sends); SETS_PER_SECOND is then
// only what is expected. PORT + 9 answers the sender's question for this computer's time.
// SETS.nv12: N x 4 pictures in the lens file's size, NV12. CELLS.out: per view handed out a line of
// u32 seq, u32 view, then class, use and distance x 10 (a byte a cell each).
#include <sys/resource.h>
#include <sys/types.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include "camingest/lens_hub.hh"
#include "camingest/source.hh"
#include "meteor/looker.hh"

using namespace meteor;
static uint64_t now() { return uint64_t(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count()); }

static float pct(std::vector<float>& v, double at) { if (v.empty()) return 0; std::sort(v.begin(), v.end()); return v[size_t(at * double(v.size() - 1))]; }

// four camera threads -> whole sets, through the hub and gathered as the node does it
struct Live {
    std::mutex m; std::condition_variable c; bool woken = false; std::vector<std::thread> t; std::atomic<bool> stop{false}; std::unique_ptr<cam::FrameSource> src[4]; cam::LensPicture held[4]; cam::Frame f[4];
    explicit Live(int port) {
        cam::LensHub::instance().set_wake([](void* x) { auto* l = static_cast<Live*>(x); { std::lock_guard<std::mutex> g(l->m); l->woken = true; } l->c.notify_one(); }, this);
        for (int k = 0; k < 4; ++k) { src[k] = cam::make_source("rawudp://:" + std::to_string(port + k)); t.emplace_back([this, k] { src[k]->run([k](const cam::Frame& x) { cam::LensHub::instance().put(k, x, x.capture_ns); }, [](bool) {}); }); }
        t.emplace_back([this, port] { const int fd = socket(AF_INET, SOCK_DGRAM, 0); sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons(uint16_t(port + 9)); if (bind(fd, reinterpret_cast<sockaddr*>(&a), sizeof a)) std::perror("clock port");
            while (!stop) { pollfd p{fd, POLLIN, 0}; if (poll(&p, 1, 100) <= 0) continue; uint64_t q[2]; sockaddr_in from{}; socklen_t l = sizeof from; if (recvfrom(fd, q, 8, 0, reinterpret_cast<sockaddr*>(&from), &l) != 8) continue; q[1] = cam::realtime_ns(); sendto(fd, q, 16, 0, reinterpret_cast<sockaddr*>(&from), l); } close(fd); });
    }
    ~Live() { stop = true; for (auto& x : src) x->stop(); for (auto& x : t) x.join(); cam::LensHub::instance().set_wake(nullptr, nullptr); }
    bool set(Pictures& p) {                                               // false: nothing came for a while
        bool fresh[4] = {}; int have = 0; uint64_t end = now() + 500000000ull;
        for (;;) {
            for (int k = 0; k < 4; ++k) if (cam::LensHub::instance().take(k, held[k])) { if (!have) end = now() + 25000000ull; have += !fresh[k]; fresh[k] = true; }
            if (have == 4) break;
            std::unique_lock<std::mutex> l(m); const bool w = c.wait_until(l, std::chrono::steady_clock::time_point(std::chrono::nanoseconds(end)), [&] { return woken; }); woken = false; if (!w) break;
        }
        for (size_t k = 0; k < 4; ++k) { p[k] = {}; if (fresh[k]) { f[k] = held[k].frame(); p[k] = {&f[k], held[k].t_ns, held[k].seq}; } }
        return have > 0;
    }
};

int main(int argc, char** argv) {
    if (argc < 8) { std::fprintf(stderr, "look_bench POSES LENSES MODEL4 MODEL1|- SETS.nv12 SETS_PER_SECOND SECONDS [CELLS.out]\n"); return 2; }
    cam::Rig rig = cam::load_poses(argv[1]); cam::load_lenses(argv[2], rig); const int W = rig.cameras[0].lens.w, H = rig.cameras[0].lens.h; const size_t P = size_t(W) * H * 3 / 2;
    std::string e; auto a = open_tidl(argv[3], 3, e); if (!a) { std::fprintf(stderr, "%s: %s\n", argv[3], e.c_str()); return 1; }
    std::unique_ptr<Net> b; if (std::strcmp(argv[4], "-")) { b = open_tidl(argv[4], 3, e); if (!b) { std::fprintf(stderr, "%s: %s\n", argv[4], e.c_str()); return 1; } }
    const bool udp = !std::strncmp(argv[5], "udp:", 4); FILE* f = std::fopen(udp ? "/dev/null" : argv[5], "rb"); if (!f) { std::perror(argv[5]); return 1; } std::vector<uint8_t> px; { std::vector<uint8_t> s(4 * P); while (std::fread(s.data(), 1, s.size(), f) == s.size()) px.insert(px.end(), s.begin(), s.end()); } std::fclose(f);
    const size_t N = px.size() / (4 * P); const double rate = std::atof(argv[6]); const int sets = int(rate * std::atof(argv[7])); if ((!N && !udp) || sets < 1) { std::fprintf(stderr, "no pictures\n"); return 1; }
    FILE* out = argc > 8 ? std::fopen(argv[8], "wb") : nullptr; std::mutex m; std::vector<float> lat[2]; lat[0].reserve(size_t(sets)); lat[1].reserve(size_t(sets));
    {
        std::string why; const NearTable near = load_near(std::string(argv[3]) + "/near.txt", why); if (!why.empty()) std::fprintf(stderr, "%s\n", why.c_str());
        Looker look(rig, view_table(rig), std::move(a), std::move(b), [&](const NetView* v, int n) {
            const uint64_t t = now(); uint64_t o = t; for (int i = 0; i < n; ++i) if (v[i].t_ns) o = std::min(o, v[i].t_ns);      // the oldest picture of the call
            std::lock_guard<std::mutex> l(m); lat[n == 1].push_back(float(double(t - o) / 1e6));
            if (out) for (int i = 0; i < n; ++i) { const uint32_t h[2] = {v[i].seq, v[i].view}; uint8_t d[kCells]; for (int c = 0; c < kCells; ++c) d[c] = uint8_t(v[i].dist_m[c] * 10 + .5f); std::fwrite(h, 4, 2, out); std::fwrite(v[i].cls, 1, kCells, out); std::fwrite(v[i].use, 1, kCells, out); std::fwrite(d, 1, kCells, out); } }, 0, 0, near);
        rusage r0; getrusage(RUSAGE_SELF, &r0); const uint64_t t0 = now() + 10000000; std::vector<float> mk, in_ms, wt; double side = 0;
        if (udp) {
            Live in(std::atoi(argv[5] + 4)); std::printf("ready\n"); std::fflush(stdout); Pictures p; int whole = 0, n = 0; uint64_t first = 0, last = 0; const uint64_t end = now() + uint64_t((std::atof(argv[7]) + 6) * 1e9);
            while (now() < end && (!last || now() - last < 2000000000ull)) { if (!in.set(p)) continue; last = now(); if (!first) { first = last; getrusage(RUSAGE_SELF, &r0); } ++n; int h = 0; for (auto& q : p) h += q.frame != nullptr; whole += h == 4; { uint64_t o = ~0ull; for (auto& q : p) if (q.t_ns) o = std::min(o, q.t_ns); if (o != ~0ull) in_ms.push_back(float(double(last) - double(o)) / 1e6f); } look.look(p); const auto q = look.stats(); mk.push_back(q.make_ms); wt.push_back(q.wait_ms); side += q.make_side_ms; }
            std::printf("live: %d sets, %d of them whole, %.2f a second; exposure to all four received median %.1f ms, p99 %.1f\n", n, whole, n > 1 ? (n - 1) * 1e9 / double(last - first) : 0., pct(in_ms, .5), pct(in_ms, .99)); for (int k = 0; k < 4; ++k) { const auto q = in.src[k]->stats(); std::printf("  camera %d: %llu pictures, %llu broken, %llu skipped, %llu stamps refused\n", k, (unsigned long long)q.frames, (unsigned long long)q.decode_errors, (unsigned long long)q.skipped_backlog, (unsigned long long)q.stamps_rejected); }
        } else for (int s = 0; s < sets; ++s) {
            const uint64_t due = t0 + uint64_t(s * 1e9 / rate); std::this_thread::sleep_until(std::chrono::steady_clock::time_point(std::chrono::nanoseconds(due)));
            cam::Frame fr[4]; Pictures p; for (size_t k = 0; k < 4; ++k) { auto& x = fr[k]; x.w = W; x.h = H; x.fmt = cam::PixFmt::NV12; x.plane[0] = px.data() + ((size_t(s) % N) * 4 + k) * P; x.plane[1] = x.plane[0] + W * H; x.stride[0] = x.stride[1] = W; p[k] = {&x, due, uint32_t(s + 1)}; }
            look.look(p); const auto q = look.stats(); mk.push_back(q.make_ms); wt.push_back(q.wait_ms); side += q.make_side_ms;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(300)); rusage r1; getrusage(RUSAGE_SELF, &r1); const auto q = look.stats(); std::lock_guard<std::mutex> l(m);
        auto s = [](const timeval& x, const timeval& y) { return double(y.tv_sec - x.tv_sec) + double(y.tv_usec - x.tv_usec) / 1e6; }; std::printf("sets %llu: straight %llu, side %llu; dropped %llu and %llu; refused %llu; without a view %llu\n", (unsigned long long)q.sets, (unsigned long long)q.straight, (unsigned long long)q.side, (unsigned long long)q.dropped_straight, (unsigned long long)q.dropped_side, (unsigned long long)q.failed, (unsigned long long)q.no_view);
        std::printf("picture to result: straight median %.1f ms, p99 %.1f, worst %.1f; side %.1f, %.1f, %.1f\n", pct(lat[0], .5), pct(lat[0], .99), pct(lat[0], 1), pct(lat[1], .5), pct(lat[1], .99), pct(lat[1], 1));
        std::printf("make 4 views median %.2f ms, p99 %.2f; the side view mean %.2f; waiting for the network median %.1f, p99 %.1f; network %.1f and %.1f ms; decode 4 views %.2f ms (last)\n", pct(mk, .5), pct(mk, .99), side / sets, pct(wt, .5), pct(wt, .99), q.straight_ms, q.side_ms, q.decode_ms);
        std::printf("A72: %.1f %% of one core (user %.1f, system %.1f); memory %ld MB\n", 100 * (s(r0.ru_utime, r1.ru_utime) + s(r0.ru_stime, r1.ru_stime)) / (sets / rate), 100 * s(r0.ru_utime, r1.ru_utime) / (sets / rate), 100 * s(r0.ru_stime, r1.ru_stime) / (sets / rate), r1.ru_maxrss / 1024);
    }
    if (out) std::fclose(out);
    return 0;
}
