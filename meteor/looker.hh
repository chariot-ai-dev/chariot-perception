// looker.hh: pictures in, NetViews out. Two calls of the network per set of pictures: the four straight views, handed out
// at once, then one side view. The caller's thread makes the views, a second runs the network, a third decodes and hands
// out: the C7x gets its next call while the last one is still being read. Newest wins: what waits when something newer comes is dropped.
#pragma once
#include <array>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "meteor/cells.hh"
#include "meteor/net.hh"
#include "meteor/stretch.hh"
#include "meteor/view_maker.hh"
#include "meteor/views.hh"

namespace meteor {

enum class Turn : uint8_t { none, left, right, alternate };    // whose side view this set gets

struct Picture { const cam::Frame* frame = nullptr; uint64_t t_ns = 0; uint32_t seq = 0; };   // t_ns: see NetView; 0 or no frame: this camera gives no view
using Pictures = std::array<Picture, cam::kCams>;

struct LookStats {
    uint64_t sets = 0, straight = 0, side = 0;           // sets given, calls finished
    uint64_t dropped_straight = 0, dropped_side = 0;     // made, but a newer one came before the network was free
    uint64_t failed = 0;                                 // calls the network refused
    uint64_t no_view = 0;                                // pictures without a time or that fit no lens table
    float make_ms = 0, make_side_ms = 0, wait_ms = 0, straight_ms = 0, side_ms = 0, decode_ms = 0;    // the last ones; wait: a finished set of four for the network
    std::array<StretchStat, kViews> stretch{};           // how much too far each view reads. A jump, or 1.5 for long: something is wrong with it
    uint64_t running_since_ns = 0;                       // CLOCK_MONOTONIC; 0: the network is idle. Old: the C7x hangs
};

class Looker {
public:
    // Give the networks three buffers each: one is filled, one runs, one is read.
    // on_views runs on the decoding thread; the views hold until it returns. side may be null: no side views then.
    // max_theta_deg: 0 = as far as each lens was measured. caution: cells.hh. near: stretch.hh; none: no repair.
    Looker(const cam::Rig& rig, const ViewTable& table, std::unique_ptr<Net> straight, std::unique_ptr<Net> side,
           std::function<void(const NetView*, int)> on_views, double max_theta_deg = 0, float caution = 0, const NearTable& near = {});
    ~Looker();
    // Makes the views (some ms) and returns; the pictures may go then. Not from two threads at once.
    void look(const Pictures& p, Turn turn = Turn::alternate);
    LookStats stats() const;
    std::string error() const;
private:
    enum class Use : uint8_t { free, making, waiting, running, done };
    struct Call { Use use = Use::free; uint64_t order = 0, made_ns = 0; int n = 0; std::array<NetView, kStraight> v{}; };
    int take(std::vector<Call>& c, uint64_t& dropped);
    bool make(const Pictures& p, int view, float* to, NetView& n);
    void work();
    void read();
    Net& net(bool side) { return side ? *side_ : *straight_; }

    std::array<std::unique_ptr<ViewMaker>, kViews> makers_; std::array<NetView, kViews> geo_;
    std::unique_ptr<Net> straight_, side_; std::function<void(const NetView*, int)> out_; const float caution_;
    mutable std::mutex m_; std::condition_variable cv_, done_; std::vector<Call> calls_[2]; uint64_t runs_ = 0; bool stop_ = false, left_ = false;
    LookStats st_; std::string error_; std::array<Cells, kStraight> cells_; std::vector<Stretch> stretch_; std::thread t_, r_;
};

}  // namespace meteor
