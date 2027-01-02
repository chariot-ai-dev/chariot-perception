// cam_hub.hh: CamSource's camera threads -> CamCtrl (their state) and CamViews (the views; one process). The NEWEST frame per camera only: a frame
// not yet published is replaced (counted), never queued.
#pragma once
#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "camingest/source.hh"
#include "calib/rig.hh"

namespace ara::camingest {
class CamViews;

// one output stream (cam0..cam3): the newest view not yet published
struct OutSlot {
    std::mutex mu;
    bool fresh = false;                       // a view waits to be published
    std::vector<uint8_t> rgb;                 // w * h * 3, remapped
    uint64_t seq = 0, capture_ns = 0, recv_ns = 0; bool stamp_sender = false;
    uint64_t overwritten = 0, frames = 0;
};

// one camera's source: its status
struct CamSlot {
    std::mutex mu;
    uint64_t frames = 0;
    bool stalled = false, has_lens = false, no_lens = false;   // no_lens: frames came that no calibration fits
    bool no_time = false;                     // the last frame had no time that can be: it is invalid
    cam::LensOrigin lens = cam::LensOrigin::NOMINAL;
    bool provisional = true;
    uint64_t last_recv_ns = 0;
    double cpu_s = 0;                         // the camera thread's CPU time so far
    cam::SourceStats stats;                   // copied by the camera thread after each frame
    std::string url, error;
};

struct CamHub {
    CamSlot cams[4];
    OutSlot outs[4];                          // kStreams
    std::mutex mu;                            // emitter
    CamViews* emitter = nullptr;              // null: nobody publishes views
    std::atomic<uint64_t> published[4] = {}, loan_failures{0};
    std::atomic<bool> pending{false};
    static CamHub& instance() { static CamHub h; return h; }
};
}  // namespace ara::camingest
