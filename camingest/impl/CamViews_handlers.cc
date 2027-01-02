// CamViews: publishes the newest view of each camera on its RDS stream + a CamFrame header. For tests and recordings on a PC: it needs iox-roudi.
#include "lib/CamViews.hh"

#include <cstdio>
#include <cstring>

#include "camingest/cam_chunk.hh"
#include "impl/cam_hub.hh"
#include "lib/RdsStreams.hh"

namespace ara::camingest {

void CamViews::init(CamViewsState& s) {
    s.writers.push_back(std::make_unique<::ara::rds::StreamWriter>(rds_streams::make_cam0_writer()));
    s.writers.push_back(std::make_unique<::ara::rds::StreamWriter>(rds_streams::make_cam1_writer()));
    s.writers.push_back(std::make_unique<::ara::rds::StreamWriter>(rds_streams::make_cam2_writer()));
    s.writers.push_back(std::make_unique<::ara::rds::StreamWriter>(rds_streams::make_cam3_writer()));
    for (auto& w : s.writers) {
        const bool ok = w->Connect() == ::ara::rds::RdsError::OK;
        s.connected.push_back(ok);
        if (!ok) std::fprintf(stderr, "[%s] rds writer Connect failed (is iox-roudi up?)\n", kNodeName);
    }
    std::lock_guard<std::mutex> l(CamHub::instance().mu); CamHub::instance().emitter = this;
}

void CamViews::handle_info(const char* info, CamViewsState& s) {
    if (!info || std::strcmp(info, "frame") != 0) return;
    auto& hub = CamHub::instance();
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
        if (!loan.ok()) { ++hub.loan_failures; continue; }        // the view is dropped, the next one comes
        auto* base = static_cast<uint8_t*>(loan.value.data);
        auto* ch = reinterpret_cast<CamChunkHeader*>(base);
        std::memset(ch, 0, sizeof *ch);
        ch->magic = kCamMagic; ch->version = kCamVersion; ch->cam = uint16_t(h.cam); ch->stream = uint32_t(k); ch->seq = h.seq;
        ch->capture_ns = h.capture_ns; ch->recv_ns = h.recv_ns; ch->width = w; ch->height = hh;
        ch->format = 2; ch->stamp_sender = h.stamp_sender; ch->pixel_bytes = px;
        std::memcpy(base + sizeof(CamChunkHeader), s.buf[k].data(), px);
        ch->pub_ns = h.pub_ns = cam::mono_ns();
        s.writers[size_t(k)]->Publish(std::move(loan.value));
        ++hub.published[k];
        broadcast_frame_out_frame(h);
    }
}

}  // namespace ara::camingest
