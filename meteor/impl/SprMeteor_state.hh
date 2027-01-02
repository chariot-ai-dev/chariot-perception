#pragma once
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "camingest/lens_hub.hh"
#include "meteor/looker.hh"

namespace ara::meteor {
struct SprMeteorState {
    // first nobody wakes the node any more, then the loader ends (it makes the looker), then the looker (its thread hands on)
    ~SprMeteorState() { cam::LensHub::instance().set_wake(nullptr, nullptr); end_loader(); ready.reset(); looker.reset(); }
    std::atomic<bool> pending{false};
    uint64_t t_ns[4] = {};                                            // exposure of the newest picture per camera; 0 = none, or not known
    cam::LensPicture held[4]; bool fresh[4] = {};                     // the set being gathered
    bool gathering = false; uint64_t gather_since = 0;
    std::thread loader; std::unique_ptr<::meteor::Looker> ready; std::unique_ptr<::meteor::Looker> looker;    // ready: from the loader to the node, under mu
    std::atomic<int> model{0};                                        // MeteorModel
    std::atomic<float> latency_ms{0};
    std::mutex mu; std::string error;
    std::string model_name, model_sha256;
    std::atomic<bool> loaded{false}; uint64_t start_ns = 0; uint32_t start_s = 30;
    // a start that waits in TI's library for ever cannot be stopped from outside: then the process ends here, at once, and not never
    void end_loader() {
        if (!loader.joinable()) return;
        for (int i = 0; i < 50 && !loaded; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100));
        if (!loaded) { std::fprintf(stderr, "[spr_meteor] the accelerator never started: the process ends without waiting for it\n"); std::fflush(nullptr); std::_Exit(3); }
        loader.join();
    }
    uint32_t stale_ms = 200, gather_ms = 25;
    ::meteor::Turn turn = ::meteor::Turn::alternate; uint64_t turn_until = 0;
};
}  // namespace ara::meteor
