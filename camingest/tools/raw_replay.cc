// raw_replay: recorded pictures as four cameras would send them (raw_udp.hh), camera k to PORT + k, all four taken at the same
// moment. Each carries its time in the RECEIVER's wall clock: asked for at PORT + 9 before the start and after the end.
//   raw_replay HOST PORT SETS.nv12 WIDTH HEIGHT SETS_PER_SECOND SECONDS
#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>

#include "camingest/raw_udp.hh"

int main(int argc, char** argv) {
    if (argc < 8) { std::fprintf(stderr, "raw_replay HOST PORT SETS.nv12 WIDTH HEIGHT SETS_PER_SECOND SECONDS\n"); return 2; }
    const int port = std::atoi(argv[2]), w = std::atoi(argv[4]), h = std::atoi(argv[5]); const double rate = std::atof(argv[6]); const int sets = int(rate * std::atof(argv[7]));
    const size_t P = cam::raw_frame_bytes(uint16_t(w), uint16_t(h), cam::RAW_NV12); std::vector<uint8_t> px; { FILE* f = std::fopen(argv[3], "rb"); if (!f) { std::perror(argv[3]); return 1; } std::vector<uint8_t> s(4 * P); while (std::fread(s.data(), 1, s.size(), f) == s.size()) px.insert(px.end(), s.begin(), s.end()); std::fclose(f); }
    const size_t N = px.size() / (4 * P); if (!N) { std::fprintf(stderr, "no pictures\n"); return 1; }
    auto to = [&](int p) { const int fd = socket(AF_INET, SOCK_DGRAM, 0); int b = 4 << 20; setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &b, sizeof b); sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons(uint16_t(p)); if (inet_pton(AF_INET, argv[1], &a.sin_addr) != 1 || connect(fd, reinterpret_cast<sockaddr*>(&a), sizeof a)) { std::perror("connect"); std::exit(1); } return fd; };
    int fd[4]; for (int k = 0; k < 4; ++k) fd[k] = to(port + k); const int clk = to(port + 9);
    double trip = 1e18; auto offset = [&] { int64_t best = 1ll << 62, off = 0; for (int i = 0; i < 200; ++i) { const uint64_t a = cam::realtime_ns(); uint64_t q[2]; if (send(clk, &a, 8, 0) != 8) continue; pollfd p{clk, POLLIN, 0}; if (poll(&p, 1, 100) <= 0 || recv(clk, q, 16, 0) != 16 || q[0] != a) continue; const uint64_t d = cam::realtime_ns(); if (int64_t(d - a) < best) { best = int64_t(d - a); off = int64_t(q[1]) - int64_t(a + (d - a) / 2); } } trip = double(best) / 1e6; return off; };
    const int64_t off = offset(); if (trip > 1e6) { std::fprintf(stderr, "the receiver does not answer at port %d\n", port + 9); return 1; }
    std::printf("the receiver's clock is %.3f ms ahead (fastest answer %.3f ms)\n", double(off) / 1e6, trip);
    const uint32_t base = uint32_t(time(nullptr)) << 6; const auto t0 = std::chrono::steady_clock::now() + std::chrono::milliseconds(20); double late = 0, longest = 0;
    for (int s = 0; s < sets; ++s) {
        std::this_thread::sleep_until(t0 + std::chrono::nanoseconds(int64_t(s * 1e9 / rate))); const auto a = std::chrono::steady_clock::now(); const uint64_t at = uint64_t(int64_t(cam::realtime_ns()) + off);
        std::vector<std::vector<uint8_t>> d[4]; for (int k = 0; k < 4; ++k) d[k] = cam::raw_packetize(base + uint32_t(s), at, uint16_t(w), uint16_t(h), cam::RAW_NV12, uint16_t(k), px.data() + ((size_t(s) % N) * 4 + size_t(k)) * P, P);
        for (size_t c = 0; c < d[0].size(); ++c) for (int k = 0; k < 4; ++k) if (send(fd[k], d[k][c].data(), d[k][c].size(), 0) < 0) std::perror("send");
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - a).count(); longest = ms > longest ? ms : longest; late += ms;
    }
    std::printf("%d sets sent, one took %.1f ms, at most %.1f; the clocks moved %.3f ms meanwhile\n", sets, late / sets, longest, double(offset() - off) / 1e6); return 0;
}
