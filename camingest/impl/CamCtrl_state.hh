#pragma once
#include <cstdint>

namespace ara::camingest {
struct CamCtrlState {
    uint64_t last_frames[4] = {}, last_health_ms = 0;
    double last_cpu[4] = {};
};
}  // namespace ara::camingest
