// CamCheck: the reading side's reference (SprMeteor reads the same way): woken by RDS, takes each camera's
// chunks, checks them against their CamFrame headers (seq, stamps, size), measures capture -> read.
#include "lib/CamCheck.hh"

#include <algorithm>
#include <cstring>
#include <ctime>

#include "camingest/cam_chunk.hh"
#include "lib/RdsStreams.hh"

namespace ara::camingest {

namespace {
uint64_t now_ns() { timespec ts{}; clock_gettime(CLOCK_MONOTONIC, &ts); return uint64_t(ts.tv_sec) * 1000000000ull + ts.tv_nsec; }
void keep(std::deque<float>& d, float v) { d.push_back(v); if (d.size() > 2000) d.pop_front(); }
float pct(const std::deque<float>& d, double p) {
    if (d.empty()) return -1;
    std::vector<float> v(d.begin(), d.end()); std::sort(v.begin(), v.end());
    return v[std::min(v.size() - 1, size_t(p * (v.size() - 1) + 0.5))];
}
void trim(std::map<uint64_t, uint64_t>& m) { while (m.size() > 64) m.erase(m.begin()); }
}  // namespace

void CamCheck::init(CamCheckState& s) {
    s.readers.push_back(std::make_unique<::ara::rds::StreamReader>(rds_streams::make_r0_reader()));
    s.readers.push_back(std::make_unique<::ara::rds::StreamReader>(rds_streams::make_r1_reader()));
    s.readers.push_back(std::make_unique<::ara::rds::StreamReader>(rds_streams::make_r2_reader()));
    s.readers.push_back(std::make_unique<::ara::rds::StreamReader>(rds_streams::make_r3_reader()));
    for (auto& r : s.readers) {
        if (r->Connect() != ::ara::rds::RdsError::OK) { std::fprintf(stderr, "[%s] rds reader Connect failed\n", kNodeName); continue; }
        r->OnData([this, &s] { if (!s.pending.exchange(true)) ::theia::runtime::post_info(*this, "rds"); });
    }
    pg_join<CamFrame>();
}

void CamCheck::handle_info(const char* info, CamCheckState& s) {
    if (!info || std::strcmp(info, "rds") != 0) return;
    s.pending = false;
    for (size_t k = 0; k < s.readers.size(); ++k) {
        for (;;) {
            auto r = s.readers[k]->Take();
            if (!r.ok()) break;
            const uint64_t t = now_ns();
            auto& c = s.cam[k];
            ++c.chunks;
            const auto* h = static_cast<const CamChunkHeader*>(r.value.data);
            const bool sane = r.value.size >= sizeof(CamChunkHeader) && h->magic == kCamMagic && h->version == kCamVersion && h->stream == k && h->cam == k &&
                              h->width == uint32_t(kOutW) && h->height == uint32_t(kOutH) &&
                              h->pixel_bytes == h->width * h->height * 3 &&
                              r.value.size >= sizeof(CamChunkHeader) + h->pixel_bytes;
            if (!sane) { ++c.mismatches; s.readers[k]->Release(std::move(r.value)); continue; }
            if (c.last_seq && h->seq > c.last_seq + 1) c.gaps += h->seq - c.last_seq - 1;
            c.last_seq = h->seq; c.w = h->width; c.h = h->height;
            if (h->capture_ns) keep(c.cap_ms, float((double(t) - double(h->capture_ns)) / 1e6));
            keep(c.pub_ms, float((double(t) - double(h->pub_ns)) / 1e6));
            const auto* px = reinterpret_cast<const uint8_t*>(h + 1);
            uint64_t sum = 0;
            for (uint32_t i = 1; i < h->pixel_bytes; i += 3 * 97) sum += px[i];      // G, sparse
            c.luma = uint32_t(sum / (h->pixel_bytes / (3 * 97)));
            auto it = c.header_capture.find(h->seq);
            if (it != c.header_capture.end()) { (it->second == h->capture_ns ? c.matched : c.mismatches)++; c.header_capture.erase(it); }
            else { c.chunk_capture[h->seq] = h->capture_ns; trim(c.chunk_capture); }
            s.readers[k]->Release(std::move(r.value));
        }
    }
}

void CamCheck::handle_cast(const CamFrame& f, CamCheckState& s) {
    if (f.stream >= 4) return;
    auto& c = s.cam[f.stream];
    ++c.headers;
    auto it = c.chunk_capture.find(f.seq);
    if (it != c.chunk_capture.end()) { (it->second == f.capture_ns ? c.matched : c.mismatches)++; c.chunk_capture.erase(it); }
    else { c.header_capture[f.seq] = f.capture_ns; trim(c.header_capture); }
}

CamCheckStats CamCheck::handle_call(const CamEmpty&, CamCheckState& s) {
    CamCheckStats r{};
    r.cams_count = 4;
    for (uint32_t k = 0; k < 4; ++k) {
        const auto& c = s.cam[k];
        auto& o = r.cams[k];
        o.cam = k; o.width = c.w; o.height = c.h; o.chunks = c.chunks; o.headers = c.headers; o.matched = c.matched; o.mismatches = c.mismatches;
        o.seq_gaps = c.gaps; o.capture_to_read_p50_ms = pct(c.cap_ms, .5); o.capture_to_read_p99_ms = pct(c.cap_ms, .99);
        o.publish_to_read_p99_ms = pct(c.pub_ms, .99); o.mean_luma = c.luma;
    }
    return r;
}

}  // namespace ara::camingest
