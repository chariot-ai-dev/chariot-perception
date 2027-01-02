// CamCtrl: the health of the cameras, at 1 Hz and on request.
#include "lib/CamCtrl.hh"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <ctime>

#include "TimerService.hh"
#include "impl/cam_hub.hh"

namespace ara::camingest {

namespace {
uint64_t mono_ms() {
    using namespace std::chrono;
    return duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}
template <size_t N> void put(char (&d)[N], const std::string& s) { std::snprintf(d, N, "%s", s.c_str()); }

CamHealth fill_health(CamCtrlState& s, bool advance) {
    CamHealth h{};
    const uint64_t now = mono_ms(), ns = cam::mono_ns();
    const double dt = s.last_health_ms ? (now - s.last_health_ms) / 1000.0 : 0;
    h.ts_ms = now; h.cams_count = 4;
    auto& hub = CamHub::instance(); h.loan_failures = hub.loan_failures;
    for (uint32_t k = 0; k < 4; ++k) {
        CamSlot& c = hub.cams[k];
        system_camingest_CamStat& o = h.cams[k];
        std::lock_guard<std::mutex> l(c.mu);
        o.cam = k; put(o.url, c.url); o.configured = !c.url.empty(); o.stalled = c.stalled;
        put(o.decoder, c.stats.decoder); o.width = uint32_t(c.stats.w); o.height = uint32_t(c.stats.h);
        o.frames = c.frames; o.stalls = c.stats.stalls;
        o.published = hub.published[k];
        { std::lock_guard<std::mutex> lo(hub.outs[k].mu); o.overwritten = hub.outs[k].overwritten; }
        o.last_frame_ns = c.last_recv_ns;
        o.age_ms = c.last_recv_ns ? uint32_t(ns > c.last_recv_ns ? (ns - c.last_recv_ns) / 1000000 : 0) : UINT32_MAX;
        o.lens_provisional = c.provisional;
        o.lens = !c.has_lens ? system_camingest_CamLens_CamLens_LENS_NONE
                 : c.lens == cam::LensOrigin::MEASURED ? system_camingest_CamLens_CamLens_LENS_MEASURED : system_camingest_CamLens_CamLens_LENS_BORROWED;
        o.state = c.url.empty() ? system_camingest_CamState_CamState_CAM_OFF
                  : !c.last_recv_ns ? system_camingest_CamState_CamState_CAM_WAITING
                  : c.stalled ? system_camingest_CamState_CamState_CAM_STALLED
                  : c.no_lens ? system_camingest_CamState_CamState_CAM_NO_LENS
                  : c.no_time ? system_camingest_CamState_CamState_CAM_NO_TIME : system_camingest_CamState_CamState_CAM_OK;
        o.opens = c.stats.opens; o.decode_errors = c.stats.decode_errors; put(o.error, c.error);
        if (dt > 0) {
            o.fps = float((c.frames - s.last_frames[k]) / dt);
            o.cpu_pct = float(100.0 * (c.cpu_s - s.last_cpu[k]) / dt);
            o.ms_per_frame = c.frames > s.last_frames[k] ? float(1000.0 * (c.cpu_s - s.last_cpu[k]) / (c.frames - s.last_frames[k])) : 0;
        }
        if (advance) { s.last_frames[k] = c.frames; s.last_cpu[k] = c.cpu_s; }
    }
    if (advance) s.last_health_ms = now;      // only the 1 Hz timer moves the window; a Status call reads it
    return h;
}
}  // namespace

void CamCtrl::init(CamCtrlState& s) {
    ::theia::runtime::send_after(::theia::runtime::process_timers(), 1000, *this, "health");
}

void CamCtrl::handle_info(const char* info, CamCtrlState& s) {
    if (!info) return;
    if (std::strcmp(info, "health") == 0) {
        broadcast_health_out_health(fill_health(s, true));
        ::theia::runtime::send_after(::theia::runtime::process_timers(), 1000, *this, "health");
    }
}

CamHealth CamCtrl::handle_call(const CamEmpty&, CamCtrlState& s) { return fill_health(s, false); }

}  // namespace ara::camingest
