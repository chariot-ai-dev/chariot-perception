#pragma once
#include <atomic>
#include <cstdint>
#include <memory>

#include "ground/map_shelf.hh"
#include "groundmap/keeper.hh"
#include "groundmap/inbox.hh"

namespace ara::groundmap {
struct GroundMapperState {
    std::unique_ptr<::groundmap::Keeper> keep;
    ::ground::MapWriter shelf; std::string shelf_name; bool shelf_ok = false;
    ::groundmap::Inbox inbox; std::unique_ptr<::groundmap::Views> views;
    std::atomic<bool> pending{false}; void* node = nullptr;      // for the sink, which is a plain function
    uint32_t quiet_ms = 100, gap_ms = 40; uint64_t sent_ns = 0, tried_ns = 0, said_ns = 0;
};
}  // namespace ara::groundmap
