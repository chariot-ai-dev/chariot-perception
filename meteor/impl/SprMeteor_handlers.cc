// SprMeteor with an empty model slot: it reads the camera views, reports, and publishes no SPR frame. There is no code
// here that could: a map without perception frames knows no floor, which is the truth while no model is fitted.
#include "lib/SprMeteor.hh"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <ctime>

#include "ParamsConfig.hh"
#include "TimerService.hh"
#include "camingest/cam_chunk.hh"
#include "lib/RdsStreams.hh"

namespace ara::meteor {

namespace cc = ::ara::camingest;

namespace {
uint64_t mono_ms() {
    using namespace std::chrono;
    return uint64_t(duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count());
}
uint64_t wall_ns() { timespec t{}; clock_gettime(CLOCK_REALTIME, &t); return uint64_t(t.tv_sec) * 1000000000ull + uint64_t(t.tv_nsec); }

MeteorStat status(const SprMeteorState& s) {
    MeteorStat m{};
    m.ts_ms = mono_ms();
    m.model = s.model_name.empty() ? system_meteor_MeteorModel_MeteorModel_NO_MODEL : system_meteor_MeteorModel_MeteorModel_NO_RUNTIME;
    std::snprintf(m.model_name, sizeof m.model_name, "%s", s.model_name.c_str());
    std::snprintf(m.model_sha256, sizeof m.model_sha256, "%s", s.model_sha256.c_str());
    const uint64_t now = wall_ns();
    for (const uint64_t c : s.capture_ns) m.cams_fresh += c && int64_t(now - c) <= int64_t(s.stale_ms) * 1000000;
    return m;
}
}  // namespace

void SprMeteor::init(SprMeteorState& s) {
    const auto cfg = ::theia::runtime::get_config().node(kNodeName);
    s.model_name = cfg.str("model_name", ""); s.model_sha256 = cfg.str("model_sha256", "");
    s.stale_ms = cfg.u32("stale_ms", 200);
    s.readers.push_back(std::make_unique<::ara::rds::StreamReader>(rds_streams::make_m0_reader()));
    s.readers.push_back(std::make_unique<::ara::rds::StreamReader>(rds_streams::make_m1_reader()));
    s.readers.push_back(std::make_unique<::ara::rds::StreamReader>(rds_streams::make_m2_reader()));
    s.readers.push_back(std::make_unique<::ara::rds::StreamReader>(rds_streams::make_m3_reader()));
    for (auto& r : s.readers) {
        if (r->Connect() != ::ara::rds::RdsError::OK) { std::fprintf(stderr, "[%s] rds reader Connect failed\n", kNodeName); continue; }
        r->OnData([this, &s] { if (!s.pending.exchange(true)) ::theia::runtime::post_info(*this, "rds"); });
    }
    std::fprintf(stderr, "[%s] %s: no SPR frame will be published\n", kNodeName,
                 s.model_name.empty() ? "no model" : "a model is named, but this build has no runtime for one");
    ::theia::runtime::send_after(::theia::runtime::process_timers(), 1000, *this, "stat");
}

void SprMeteor::handle_info(const char* info, SprMeteorState& s) {
    if (!info) return;
    if (std::strcmp(info, "stat") == 0) {
        broadcast_stat_out_stat(status(s));
        ::theia::runtime::send_after(::theia::runtime::process_timers(), 1000, *this, "stat");
        return;
    }
    if (std::strcmp(info, "rds") != 0) return;
    s.pending = false;
    for (size_t k = 0; k < s.readers.size(); ++k)
        for (;;) {
            auto r = s.readers[k]->Take();
            if (!r.ok()) break;
            const auto* h = static_cast<const cc::CamChunkHeader*>(r.value.data);
            if (h->magic == cc::kCamMagic && h->cam == k && h->width == uint32_t(cc::kOutW) && h->height == uint32_t(cc::kOutH))
                s.capture_ns[k] = h->capture_ns;
            s.readers[k]->Release(std::move(r.value));
        }
}

void SprMeteor::handle_cast(const CamFrame&, SprMeteorState&) {}

MeteorStat SprMeteor::handle_call(const MeteorEmpty&, SprMeteorState& s) { return status(s); }

}  // namespace ara::meteor
