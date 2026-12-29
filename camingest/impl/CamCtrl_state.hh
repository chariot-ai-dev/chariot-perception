#pragma once
#include <cstdint>
#include <memory>
#include <vector>

#include "ara/rds/stream.h"
#include "impl/cam_hub.hh"

namespace ara::camingest {
// Clears the hub's pointer to CamCtrl when CamCtrl's state is destroyed, under the hub's mutex (CamSource
// posts under the same mutex): no camera thread can wake a CamCtrl that is gone, in any shutdown order.
struct EmitterGuard {
    ~EmitterGuard() { auto& h = CamHub::instance(); std::lock_guard<std::mutex> l(h.mu); h.emitter = nullptr; }
};

struct CamCtrlState {
    EmitterGuard emitter_guard;
    std::vector<std::unique_ptr<::ara::rds::StreamWriter>> writers;   // cam0..cam3
    std::vector<bool> connected;
    uint64_t published[4] = {}, last_frames[4] = {}, loan_failures = 0, last_health_ms = 0;
    double last_cpu[4] = {};
    std::vector<uint8_t> buf[4];      // the view being published (swapped out of the hub's slot)
};
}  // namespace ara::camingest
