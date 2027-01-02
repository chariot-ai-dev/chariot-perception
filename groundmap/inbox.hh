// inbox.hh: the network's views from its thread to the node's. The network answers twice per set of pictures (the straight
// views, then a side view), so the inbox keeps the newest of EACH view, not the newest answer. Nobody waits for anybody.
#pragma once
#include <array>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>

#include "meteor/net_out.hh"

namespace groundmap {

struct Views {
    static constexpr int kMost = 8, kCells = meteor::kCellsW * meteor::kCellsH;
    struct Planes { uint8_t cls[kCells], cc[kCells], use[kCells], uc[kCells], dc[kCells]; float dist[kCells]; };
    int n = 0;
    std::array<meteor::NetView, kMost> view{};                   // their pointers lead into this object
    std::array<Planes, kMost> planes;
    Views() = default;
    Views(const Views&) = delete;
    Views& operator=(const Views&) = delete;
    void put(int i, const meteor::NetView& v) {                  // v.ok(), and no larger than kCells
        const size_t c = size_t(v.w) * v.h; Planes& p = planes[size_t(i)]; meteor::NetView& o = view[size_t(i)];
        std::memcpy(p.cls, v.cls, c); std::memcpy(p.cc, v.cls_conf, c); std::memcpy(p.use, v.use, c); std::memcpy(p.uc, v.use_conf, c);
        std::memcpy(p.dist, v.dist_m, c * sizeof(float)); std::memcpy(p.dc, v.dist_conf, c);
        o = v; o.cls = p.cls; o.cls_conf = p.cc; o.use = p.use; o.use_conf = p.uc; o.dist_m = p.dist; o.dist_conf = p.dc;
    }
};

class Inbox {
public:
    // On the network's thread. What is not ok() is left out: not looked. true: something came in.
    bool give(const meteor::NetView* v, int n) {
        if (!v) return false;
        std::lock_guard<std::mutex> l(mu_); bool any = false;
        for (int i = 0; i < n; ++i) {
            if (!v[i].ok() || v[i].w * v[i].h > Views::kCells) { ++refused_; continue; }
            int at = -1, old = 0;
            for (int k = 0; k < held_->n; ++k) { const auto& h = held_->view[size_t(k)]; if (h.view == v[i].view && h.camera == v[i].camera) at = k; if (h.t_ns < held_->view[size_t(old)].t_ns) old = k; }
            if (at >= 0 && v[i].t_ns <= held_->view[size_t(at)].t_ns) continue;
            if (at < 0) at = held_->n < Views::kMost ? held_->n++ : old;
            held_->put(at, v[i]); any = true;
        }
        return any;
    }
    // What came since the last time; how many.
    int take(Views& out) {
        std::lock_guard<std::mutex> l(mu_);
        out.n = held_->n; for (int i = 0; i < out.n; ++i) out.put(i, held_->view[size_t(i)]);
        held_->n = 0; return out.n;
    }
    uint64_t refused() { std::lock_guard<std::mutex> l(mu_); return refused_; }
private:
    std::mutex mu_; std::unique_ptr<Views> held_ = std::make_unique<Views>(); uint64_t refused_ = 0;
};

}  // namespace groundmap
