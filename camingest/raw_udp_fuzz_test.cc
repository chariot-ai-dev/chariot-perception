// Broken and mixed packets against the assembler: it must never crash, and never hand on a picture of another size than its header
// says or with pixels of another picture. Run it with the address and undefined-behaviour checkers too.
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <memory>
#include <random>
#include <vector>

#include "camingest/raw_udp.hh"
using namespace cam;

int main() {
    std::mt19937 r(7); auto upto = [&](uint32_t n) { return uint32_t(r() % n); }; int fails = 0; uint64_t n = 0, whole = 0, hurt = 0;
    const uint16_t sizes[][2] = {{2, 2}, {3, 3}, {33, 25}, {64, 48}, {97, 61}};
    for (int round = 0; round < 400; ++round) {
        RawAssembler a; uint32_t seq = round % 3 ? upto(100) : 0xFFFFFFF0u + upto(16);                      // over the end of the counter too
        for (int k = 0; k < 20; ++k) {
            std::vector<std::vector<uint8_t>> d;
            for (int m = 0, most = 1 + int(upto(3)); m < most; ++m) {                                       // packets of up to three pictures, mixed
                const auto& z = sizes[upto(5)]; const RawFormat f = upto(2) ? RAW_NV12 : RAW_RGB24; const size_t b = raw_frame_bytes(z[0], z[1], f);
                seq += upto(12) ? 1 : uint32_t(-int(upto(40))); std::vector<uint8_t> px(b, uint8_t(seq));   // every byte says which picture it is from
                for (auto& x : raw_packetize(seq, seq, z[0], z[1], f, 0, px.data(), b)) d.push_back(std::move(x));
            }
            if (upto(2)) std::shuffle(d.begin(), d.end(), r);
            for (auto x : d) {
                const int kind = int(upto(16));
                if (kind == 0) continue;                                                                    // lost
                if (kind == 1) { x[upto(uint32_t(kRawHeader))] ^= uint8_t(1u << upto(8)); ++hurt; }         // a bit of the header
                if (kind == 2) { x.resize(upto(uint32_t(x.size()) + 1)); ++hurt; }                          // cut off
                if (kind == 3) { x.resize(x.size() + 1 + upto(600)); ++hurt; }                              // too long
                if (kind == 4) { for (size_t i = 8; i < kRawHeader; ++i) x[i] = uint8_t(r()); ++hurt; }     // right magic, all else chance
                if (kind == 5) { const uint16_t big = 4096; std::memcpy(&x[20], &big, 2); ++hurt; }         // another width
                // exactly as long as the packet: reading past it is seen by the checker
                std::unique_ptr<uint8_t[]> p(new uint8_t[x.size()]); std::copy(x.begin(), x.end(), p.get()); ++n;
                if (!a.push(p.get(), x.size())) continue;
                ++whole; const RawHeader& h = a.header(); const auto& q = a.data();
                if (q.size() != raw_frame_bytes(h.width, h.height, RawFormat(h.format))) { ++fails; std::printf("FAIL size %zu for %u x %u\n", q.size(), h.width, h.height); }
                // a changed bit in frame_seq is the one lie that cannot be seen: then the bytes still are of one picture
                if (std::any_of(q.begin(), q.end(), [&](uint8_t v) { return v != q[0]; })) ++fails;
            }
        }
    }
    std::printf("%s raw_udp_fuzz_test: %llu packets, %llu of them broken, %llu pictures\n", fails ? "FAIL" : "ok", static_cast<unsigned long long>(n), static_cast<unsigned long long>(hurt), static_cast<unsigned long long>(whole));
    return fails || whole < 1000 ? 1 : 0;
}
