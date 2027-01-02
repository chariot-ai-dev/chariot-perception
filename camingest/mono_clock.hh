// mono_clock.hh: the one place where a sender's stamps become times of this computer. capture_mono (source.hh) carries one
// stamp over; this notices when the wall clock itself is SET. Then a stamp from before cannot be told from one from after,
// so there is no time until the oldest picture that could still come is through.
#pragma once
#include "camingest/source.hh"

namespace cam {

class MonoClock {
public:
    // Call it often, also while no picture comes: the longer the gap, the larger a step that passes for drift.
    void watch(const Clocks& n) {
        const int64_t off = int64_t(n.real_ns - n.mono_ns);
        if (have_ && n.mono_ns >= last_) {
            const int64_t d = off - off_, drift = 1000000 + int64_t((n.mono_ns - last_) / 1000);       // 1 ms, and 1 per mille of the time since
            if (d > drift || d < -drift) { stepped_ = n.mono_ns; ++steps_; }
        }
        off_ = off; last_ = n.mono_ns; have_ = true;
    }
    uint64_t map(uint64_t sent_real_ns, const Clocks& n) {
        watch(n);
        return steps_ && n.mono_ns - stepped_ < kOldestNs ? 0 : capture_mono(sent_real_ns, n);
    }
    uint64_t steps() const { return steps_; }
private:
    bool have_ = false; int64_t off_ = 0; uint64_t last_ = 0, stepped_ = 0, steps_ = 0;
};

}  // namespace cam
