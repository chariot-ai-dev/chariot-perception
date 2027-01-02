// NetProbe: the network's answers as chunks on RDS, for recordings on a PC: it needs iox-roudi.
#include "lib/NetProbe.hh"

#include <chrono>
#include <cstdio>
#include <cstring>

#include "lib/RdsStreams.hh"
#include "meteor/net_chunk.hh"

namespace ara::meteor {

void probe_sink(void* state, const ::meteor::NetView* v, int n) {
    auto& s = *static_cast<NetProbeState*>(state); static_assert(sizeof s.block >= ::meteor::kNetChunkMax, "a call fits");
    using namespace std::chrono; const uint64_t now = uint64_t(duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count());
    const size_t b = ::meteor::pack(v, n, ++s.call, now, s.block, sizeof s.block); if (!b) return;      // packed first: a loan that is not published would be lost to the pool
    auto loan = s.views->Loan(uint32_t(b)); if (!loan.ok()) return;
    std::memcpy(loan.value.data, s.block, b); s.views->Publish(std::move(loan.value));
}

void NetProbe::init(NetProbeState& s) {
    s.views = std::make_unique<::ara::rds::StreamWriter>(rds_streams::make_views_writer());
    if (s.views->Connect() != ::ara::rds::RdsError::OK) { std::fprintf(stderr, "[%s] rds writer Connect failed (is iox-roudi up?)\n", kNodeName); return; }
    if (!::meteor::add_sink(probe_sink, &s)) std::fprintf(stderr, "[%s] no place for another reader of the network's answers\n", kNodeName);
}

void NetProbe::handle_info(const char*, NetProbeState&) {}

}  // namespace ara::meteor
