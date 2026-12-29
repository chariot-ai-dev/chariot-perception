// raw_udp_test: the WCR1 framing, reassembly under loss / reorder / duplicates / stragglers, NV12 -> RGB.
#include <algorithm>
#include <cstdio>
#include <random>

#include "camingest/raw_udp.hh"

static int fails = 0;
#define CHECK(c) do { if (!(c)) { ++fails; std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } } while (0)

static std::vector<uint8_t> frame(int k, size_t n) { std::vector<uint8_t> f(n); for (size_t i = 0; i < n; ++i) f[i] = uint8_t(i * 7 + k); return f; }

int main() {
    const size_t N = cam::raw_frame_bytes(384, 288, cam::RAW_NV12);
    CHECK(N == 165888);
    auto f0 = frame(0, N);
    auto d = cam::raw_packetize(5, 123456789, 384, 288, cam::RAW_NV12, 2, f0.data(), N);
    CHECK(d.size() == 119);
    for (auto& x : d) CHECK(x.size() <= cam::kRawHeader + cam::kRawPayload);
    cam::RawHeader h; CHECK(cam::raw_unpack(d[3].data(), d[3].size(), &h));
    CHECK(h.frame_seq == 5 && h.capture_ns == 123456789 && h.chunk == 3 && h.chunks == 119 && h.cam_id == 2 && h.offset == 3 * 1400);
    {   cam::RawAssembler a; int done = 0;                         // in order
        for (auto& x : d) done += a.push(x.data(), x.size());
        CHECK(done == 1 && a.data() == f0 && a.header().capture_ns == 123456789 && a.complete() == 1); }
    {   cam::RawAssembler a; std::mt19937 r(3); auto s = d; std::shuffle(s.begin(), s.end(), r);   // reordered + duplicates
        int done = 0;
        for (auto& x : s) { done += a.push(x.data(), x.size()); }
        for (int i = 0; i < 5; ++i) { done += a.push(s[i].data(), s[i].size()); }
        CHECK(done == 1 && a.data() == f0); }
    {   cam::RawAssembler a; auto f1 = frame(1, N);                // a chunk lost, then the next frame complete
        auto d1 = cam::raw_packetize(6, 2, 384, 288, cam::RAW_NV12, 2, f1.data(), N);
        int done = 0; for (size_t i = 0; i < d.size(); ++i) if (i != 50) done += a.push(d[i].data(), d[i].size());
        for (auto& x : d1) done += a.push(x.data(), x.size());
        CHECK(done == 1 && a.data() == f1 && a.incomplete() == 1);
        const uint64_t late0 = a.late();
        CHECK(!a.push(d[50].data(), d[50].size()));             // the old frame's straggler: dropped AS late
        CHECK(a.late() == late0 + 1); CHECK(a.complete() == 1); }
    {   // stragglers / duplicates AFTER a frame completed are never re-assembled into a stale frame (review #6)
        cam::RawAssembler a; auto f6 = frame(6, N);
        auto d6 = cam::raw_packetize(6, 6000, 384, 288, cam::RAW_NV12, 2, f6.data(), N);
        int done = 0;
        for (auto& x : d6) done += a.push(x.data(), x.size());
        for (auto& x : d) done += a.push(x.data(), x.size());   // frame 5, entirely, after 6
        CHECK(done == 1 && a.header().frame_seq == 6 && a.late() == d.size() && a.incomplete() == 0); }
    {   // a sender restart (seq from 0 again) is a new stream, not 2000 frames of stragglers (review #5)
        cam::RawAssembler a; int done = 0;
        for (uint32_t q : {5000u, 5001u}) { auto ff = frame(int(q), N); for (auto& x : cam::raw_packetize(q, 1, 384, 288, cam::RAW_NV12, 0, ff.data(), N)) done += a.push(x.data(), x.size()); }
        for (uint32_t q : {0u, 1u, 2u}) { auto ff = frame(int(q), N); for (auto& x : cam::raw_packetize(q, 1, 384, 288, cam::RAW_NV12, 0, ff.data(), N)) done += a.push(x.data(), x.size()); }
        CHECK(done == 5 && a.restarts() == 1 && a.header().frame_seq == 2); }
    {   // hostile / inconsistent headers: dropped, never a frame of the wrong size (review #1)
        cam::RawAssembler a;
        auto mk = [](cam::RawHeader h, size_t len) { std::vector<uint8_t> d(cam::kRawHeader + len, 7); cam::raw_pack(h, d.data()); return d; };
        cam::RawHeader h; h.frame_seq = 1; h.width = 384; h.height = 288; h.format = 9; h.chunk = 0; h.chunks = 1; h.offset = 0; h.frame_bytes = 64;
        auto x1 = mk(h, 64);                                     // unknown format, tiny frame: the 104-byte crash
        h.format = cam::RAW_RGB24; auto x2 = mk(h, 64);          // RGB24 claiming 64 bytes for 384x288
        h.frame_bytes = 384 * 288 * 3; h.chunks = uint16_t((h.frame_bytes + 1399) / 1400); h.chunk = 3; h.offset = 100; auto x3 = mk(h, 1400);   // offset != chunk*1400
        h.offset = 3 * 1400; auto x4 = mk(h, 1000);              // short payload in the middle
        h.width = 1; auto x5 = mk(h, 1400);                      // a 1-pixel-wide frame
        int done = 0;
        for (auto* x : {&x1, &x2, &x3, &x4, &x5}) done += a.push(x->data(), x->size());
        CHECK(done == 0 && a.bad() == 5 && a.complete() == 0); }
    {   // odd sizes: NV12 needs 2 * ceil(w/2) chroma bytes per row and ceil(h/2) rows (review #2)
        CHECK(cam::raw_frame_bytes(383, 287, cam::RAW_NV12) == size_t(383) * 287 + 2 * 192 * 144);
        cam::RawAssembler a; const size_t n = cam::raw_frame_bytes(383, 287, cam::RAW_NV12); auto fo = frame(9, n);
        int done = 0; for (auto& x : cam::raw_packetize(1, 1, 383, 287, cam::RAW_NV12, 0, fo.data(), n)) done += a.push(x.data(), x.size());
        CHECK(done == 1 && a.data().size() == n); }
    {   cam::RawAssembler a; uint8_t junk[60] = {1, 2, 3}; CHECK(!a.push(junk, sizeof junk)); CHECK(!a.push(junk, 10));
        auto bad = d[0]; bad[36] = 0xFF; bad[37] = 0xFF; bad[38] = 0xFF; bad[39] = 0x7F;   // frame_bytes absurd
        CHECK(!a.push(bad.data(), bad.size())); CHECK(a.bad() == 3); }
    {   uint8_t nv[4 * 2 * 3 / 2]; for (int i = 0; i < 8; ++i) nv[i] = 235; nv[8] = 128; nv[9] = 128; nv[10] = 128; nv[11] = 128;
        uint8_t rgb[4 * 2 * 3]; cam::nv12_to_rgb24(nv, 4, 2, rgb);
        CHECK(rgb[0] == 255 && rgb[1] == 255 && rgb[2] == 255);   // white
        for (int i = 0; i < 8; ++i) { nv[i] = 16; }
        cam::nv12_to_rgb24(nv, 4, 2, rgb);
        CHECK(rgb[0] == 0 && rgb[1] == 0 && rgb[2] == 0); }       // black
    std::printf("%s\n", fails ? "FAIL raw_udp_test" : "ok raw_udp_test");
    return fails ? 1 : 0;
}
