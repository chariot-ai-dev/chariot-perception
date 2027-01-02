#pragma once
#include <cstdint>
#include <memory>

#include "ara/rds/stream.h"
#include "meteor/net_sink.hh"

namespace ara::meteor {
void probe_sink(void* state, const ::meteor::NetView* v, int n);      // on the network's thread

struct NetProbeState {
    ~NetProbeState() { ::meteor::remove_sink(probe_sink, this); }
    std::unique_ptr<::ara::rds::StreamWriter> views; uint32_t call = 0;    // the network's thread alone uses them once the sink is in
    alignas(8) uint8_t block[65536];
};
}  // namespace ara::meteor
