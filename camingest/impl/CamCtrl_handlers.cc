// CamCtrl: publishes the newest frame of each camera on its RDS stream + a CamFrame header; health at 1 Hz.
#include "lib/CamCtrl.hh"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <ctime>

#include "TimerService.hh"
#include "camingest/cam_chunk.hh"
#include "impl/cam_hub.hh"
#include "lib/RdsStreams.hh"

namespace ara::camingest {

namespace {
uint64_t mono_ms() {
    using namespace std::chrono;
    return duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}
template <size_t N> void put(char (&d)[N], const std::string& s) { std::snprintf(d, N, "%s", s.c_str()); }

CamHealth fill_health(CamCtrlState& s, bool advance) {
    CamHealth h{};
    const uint64_t now = mono_ms(), wall = cam::realtime_ns();
    const double dt = s.last_health_ms ? (now - s.last_health_ms) / 1000.0 : 0;
    h.ts_ms = now; h.loan_failures = s.loan_failures; h.cams_count = 4;
    auto& hub = CamHub::instance();
    for (uint32_t k = 0; k < 4; ++k) {
        CamSlot& c = hub.cams[k];
        system_camingest_CamStat& o = h.cams[k];
        std::lock_guard<std::mutex> l(c.mu);
        o.cam = k; put(o.url, c.url); o.configured = !c.url.empty(); o.stalled = c.stalled;
        put(o.decoder, c.stats.decoder); o.width = uint32_t(c.stats.w); o.height = uint32_t(c.stats.h);
        o.frames = c.frames; o.stalls = c.stats.stalls;
        o.published = s.published[k];
        { std::lock_guard<std::mutex> lo(hub.outs[k].mu); o.overwritten = hub.outs[k].overwritten; }
        o.last_frame_ns = c.last_recv_ns;
        o.age_ms = c.last_recv_ns ? uint32_t(wall > c.last_recv_ns ? (wall - c.last_recv_ns) / 1000000 : 0) : UINT32_MAX;
        o.lens_provisional = c.provisional;
        o.lens = !c.has_lens ? system_camingest_CamLens_CamLens_LENS_NONE
                 : c.lens == cam::LensOrigin::MEASURED ? system_camingest_CamLens_CamLens_LENS_MEASURED : system_camingest_CamLens_CamLens_LENS_BORROWED;
        o.state = c.url.empty() ? system_camingest_CamState_CamState_CAM_OFF
                  : !c.last_recv_ns ? system_camingest_CamState_CamState_CAM_WAITING
                  : c.stalled ? system_camingest_CamState_CamState_CAM_STALLED
                  : c.no_lens ? system_camingest_CamState_CamState_CAM_NO_LENS : system_camingest_CamState_CamState_CAM_OK;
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
    s.writers.push_back(std::make_unique<::ara::rds::StreamWriter>(rds_streams::make_cam0_writer()));
    s.writers.push_back(std::make_unique<::ara::rds::StreamWriter>(rds_streams::make_cam1_writer()));
    s.writers.push_back(std::make_unique<::ara::rds::StreamWriter>(rds_streams::make_cam2_writer()));
    s.writers.push_back(std::make_unique<::ara::rds::StreamWriter>(rds_streams::make_cam3_writer()));
    for (auto& w : s.writers) {
        const bool ok = w->Connect() == ::ara::rds::RdsError::OK;
        s.connected.push_back(ok);
        if (!ok) std::fprintf(stderr, "[%s] rds writer Connect failed (is iox-roudi up?)\n", kNodeName);
    }
    { std::lock_guard<std::mutex> l(CamHub::instance().mu); CamHub::instance().emitter = this; }
    ::theia::runtime::send_after(::theia::runtime::process_timers(), 1000, *this, "health");
}

void CamCtrl::handle_info(const char* info, CamCtrlState& s) {
    if (!info) return;
    auto& hub = CamHub::instance();
    if (std::strcmp(info, "frame") == 0) {
        hub.pending = false;
        for (int k = 0; k < kStreams; ++k) {
            OutSlot& c = hub.outs[k];
            if (!s.connected[size_t(k)]) continue;
            // take the newest view out of the slot first: a chunk is loaned ONLY for a view (a loan that is
            // not published would leak the chunk out of the pool)
            CamFrame h{};
            const uint32_t w = kOutW, hh = kOutH;
            {
                std::lock_guard<std::mutex> l(c.mu);
                if (!c.fresh) continue;
                s.buf[k].swap(c.rgb);
                h.cam = uint32_t(k); h.stream = uint32_t(k); h.seq = c.seq; h.capture_ns = c.capture_ns; h.stamp_sender = c.stamp_sender;
                h.recv_ns = c.recv_ns; h.width = w; h.height = hh;
                c.fresh = false;
            }
            const uint32_t px = w * hh * 3;
            if (s.buf[k].size() != px || px == 0) continue;
            h.chunk_bytes = uint32_t(sizeof(CamChunkHeader)) + px;
            auto loan = s.writers[size_t(k)]->Loan(h.chunk_bytes);
            if (!loan.ok()) { ++s.loan_failures; continue; }        // the view is dropped, the next one comes
            auto* base = static_cast<uint8_t*>(loan.value.data);
            auto* ch = reinterpret_cast<CamChunkHeader*>(base);
            std::memset(ch, 0, sizeof *ch);
            ch->magic = kCamMagic; ch->version = 1; ch->cam = uint16_t(h.cam); ch->stream = uint32_t(k); ch->seq = h.seq;
            ch->capture_ns = h.capture_ns; ch->recv_ns = h.recv_ns; ch->width = w; ch->height = hh;
            ch->format = 2; ch->stamp_sender = h.stamp_sender; ch->pixel_bytes = px;
            std::memcpy(base + sizeof(CamChunkHeader), s.buf[k].data(), px);
            timespec ts{}; clock_gettime(CLOCK_REALTIME, &ts);
            ch->pub_ns = h.pub_ns = uint64_t(ts.tv_sec) * 1000000000ull + uint64_t(ts.tv_nsec);
            s.writers[size_t(k)]->Publish(std::move(loan.value));
            ++s.published[k];
            broadcast_frame_out_frame(h);
        }
        return;
    }
    if (std::strcmp(info, "health") == 0) {
        broadcast_health_out_health(fill_health(s, true));
        ::theia::runtime::send_after(::theia::runtime::process_timers(), 1000, *this, "health");
    }
}

CamHealth CamCtrl::handle_call(const CamEmpty&, CamCtrlState& s) { return fill_health(s, false); }

}  // namespace ara::camingest
