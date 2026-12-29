#pragma once
#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "ara/rds/stream.h"

namespace ara::meteor {
struct SprMeteorState {
    std::vector<std::unique_ptr<::ara::rds::StreamReader>> readers;   // m0..m3 = camingest's cam0..cam3
    std::atomic<bool> pending{false};
    uint64_t capture_ns[4] = {};                                      // of the newest view per camera; 0 = none
    std::string model_name, model_sha256;
    uint32_t stale_ms = 200;
};
}  // namespace ara::meteor
