// lens_hub.hh: the cameras' whole lens pictures inside ONE process, from the camera threads to who cuts views from them
// (the network, later the range from two cameras). The newest picture per camera; nothing is queued, no broker, one copy.
#pragma once
#include <cstdint>
#include <cstring>
#include <mutex>
#include <vector>

#include "calib/frame.hh"

namespace cam {

struct LensPicture {
    std::vector<uint8_t> px; int w = 0, h = 0;        // NV12, rows without gaps
    uint64_t t_ns = 0;                                // Frame::capture_ns: exposure, CLOCK_MONOTONIC; 0 = not known: not to be used for driving
    uint32_t seq = 0;
    Frame frame() const {                             // valid as long as this is
        Frame f; f.seq = seq; f.w = w; f.h = h; f.fmt = PixFmt::NV12; f.plane[0] = px.data(); f.plane[1] = px.data() + size_t(w) * size_t(h); f.stride[0] = f.stride[1] = w; return f;
    }
};

class LensHub {
public:
    static LensHub& instance() { static LensHub h; return h; }
    // false: not NV12 of even size. Called on the camera's thread.
    bool put(int cam, const Frame& f, uint64_t t_ns) {
        if (cam < 0 || cam > 3 || f.fmt != PixFmt::NV12 || f.w < 2 || f.h < 2 || f.w % 2 || f.h % 2) return false;
        Slot& s = s_[cam]; const size_t w = size_t(f.w), h = size_t(f.h);
        {   // filled outside the lock: `fill` is this camera thread's own
            s.fill.px.resize(w * h * 3 / 2);
            for (size_t y = 0; y < h; ++y) std::memcpy(s.fill.px.data() + y * w, f.plane[0] + y * size_t(f.stride[0]), w);
            for (size_t y = 0; y < h / 2; ++y) std::memcpy(s.fill.px.data() + (h + y) * w, f.plane[1] + y * size_t(f.stride[1]), w);
            s.fill.w = f.w; s.fill.h = f.h; s.fill.t_ns = t_ns; s.fill.seq = uint32_t(f.seq);
            std::lock_guard<std::mutex> l(s.m); std::swap(s.fill, s.newest); if (s.fresh) ++s.replaced; s.fresh = true;
        }
        std::lock_guard<std::mutex> l(wm_); if (wake_) wake_(ctx_);
        return true;
    }
    // true: a picture that was not taken before; `p`'s old buffer goes back into use
    bool take(int cam, LensPicture& p) { Slot& s = s_[cam]; std::lock_guard<std::mutex> l(s.m); if (!s.fresh) return false; std::swap(p, s.newest); s.fresh = false; return true; }
    uint64_t replaced(int cam) { Slot& s = s_[cam]; std::lock_guard<std::mutex> l(s.m); return s.replaced; }
    // Called after every put, on the camera's thread: must be short. After set_wake(nullptr, nullptr) returns, it is not called any more.
    void set_wake(void (*wake)(void*), void* ctx) { std::lock_guard<std::mutex> l(wm_); wake_ = wake; ctx_ = ctx; }
private:
    struct Slot { std::mutex m; LensPicture fill, newest; bool fresh = false; uint64_t replaced = 0; } s_[4];
    std::mutex wm_; void (*wake_)(void*) = nullptr; void* ctx_ = nullptr;
};

}  // namespace cam
