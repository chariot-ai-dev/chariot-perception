#pragma once
#include "ara/rds/stream.h"

#include <atomic>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <vector>

namespace ara::camingest {
struct CamCheckState {
    std::vector<std::unique_ptr<::ara::rds::StreamReader>> readers;   // r0..r3 = cam0..cam3
    std::atomic<bool> pending{false};
    struct Cam {
        uint64_t chunks = 0, headers = 0, matched = 0, mismatches = 0, gaps = 0, last_seq = 0;
        uint32_t luma = 0;
        std::map<uint64_t, uint64_t> header_capture;      // seq -> capture_ns from CamFrame (recent)
        std::map<uint64_t, uint64_t> chunk_capture;       // seq -> capture_ns from the chunk, until its header
        std::deque<float> cap_ms, pub_ms;                 // capture -> read, publish -> read (last 2000)
        uint32_t w = 0, h = 0;
    } cam[4];
};
}  // namespace ara::camingest
