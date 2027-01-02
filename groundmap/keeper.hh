// keeper.hh: what the GroundMapper node does, without Theia: poses, views and a person's wishes in; the map's header and
// cells and the tracks out.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>

#include "chair/convert.hh"
#include "chair/numbers.hh"
#include "ground/ground_map.hh"
#include "ground/pose_history.hh"
#include "ground/sector_watch.hh"
#include "groundmap/inbox.hh"
#include "tracks/tracker.hh"

namespace groundmap {

// "view,camera,yaw_deg,half_fov_deg;..." : every view the chair should have. false: not such a list, and `w` has none then.
inline bool parse(const std::string& text, ground::SectorWatch& w) {
    w = {};
    size_t at = 0;
    while (at < text.size()) {
        const size_t end = std::min(text.find(';', at), text.size());
        const std::string one = text.substr(at, end - at);
        unsigned view = 0, camera = 0; double yaw = 0, half = 0; int used = 0;
        if (std::sscanf(one.c_str(), "%u,%u,%lf,%lf%n", &view, &camera, &yaw, &half, &used) != 4 || size_t(used) != one.size() || camera > 3 ||
            !w.expect(view, uint8_t(camera), float(yaw * chair::kPi / 180), float(half * chair::kPi / 180))) { w = {}; return false; }
        at = end + 1;
    }
    return w.size() > 0;
}

// A person's word for the ground round the chair that no lens sees (GroundMap::vouch): a wish to go, yes or go on; the parking
// brake opened by a person; or a person who is driving just now. Old, repeated or senseless messages are no word.
class Word {
public:
    void wish(const chair::Wish& w, uint64_t now) {
        const size_t s = w.source < seq_.size() ? w.source : 0;
        if (!w.seq || w.seq == seq_[s]) return;
        seq_[s] = w.seq;
        if (w.kind == chair::WishKind::stop || w.kind == chair::WishKind::no) { until_ = 0; return; }
        if (w.kind != chair::WishKind::go && w.kind != chair::WishKind::yes && w.kind != chair::WishKind::resume) return;
        const uint64_t end = w.t_ns + uint64_t(std::min(w.valid_ms, 5000u)) * 1000000;      // it waits for the first map, not for ever
        if (w.t_ns && w.t_ns <= now + kAhead && end > now) until_ = std::max(until_, end);
    }
    void stick(const chair::Stick& k, uint64_t now) {
        const bool fresh = k.t_ns && k.link && k.t_ns <= now + kAhead && now < k.t_ns + kFresh;
        const bool person = k.driver == chair::Driver::rider || k.driver == chair::Driver::helper;
        if (!fresh) { braked_ = false; return; }
        if (person && ((braked_ && !k.brake_closed) || (!k.brake_closed && (std::fabs(k.ahead) > kMoved || std::fabs(k.right) > kMoved)))) until_ = std::max(until_, k.t_ns + kFresh);
        braked_ = k.brake_closed;
    }
    bool given(uint64_t now) const { return until_ > now; }
    void used() { until_ = 0; }
private:
    static constexpr uint64_t kAhead = 5000000, kFresh = uint64_t(chair::num::command_age_max * 1e9);
    static constexpr float kMoved = 0.05f;
    std::array<uint32_t, 4> seq_{}; uint64_t until_ = 0; bool braked_ = false;
};

class Keeper {
public:
    explicit Keeper(const tracks::TrackerParams& people = {}) : tracks_(people) {}
    ground::SectorWatch watch;
    Word word;
    uint32_t calibration = 0;
    uint64_t taken = 0, no_pose = 0, refused = 0, vouched = 0;   // views; cells given on a word

    void pose(const chair::PoseAt& p) { poses_.add(p); }
    void views(const Views& s) {
        tracks_.look(s.view.data(), s.n, poses_);
        for (int i = 0; i < s.n; ++i)
            switch (map_.add(s.view[size_t(i)], poses_)) {
                case ground::GroundMap::Added::taken: ++taken; watch.seen(s.view[size_t(i)]); break;
                case ground::GroundMap::Added::no_pose: ++no_pose; break;
                default: ++refused;
            }
    }
    // The first map after a start is empty, whatever came first: a reader sees by it that all that was known is gone. So no view
    // goes in before one was sent.
    bool begun() const { return seq_ != 0; }
    // The map as of now. false: there is none, or the chair's pose is not known any more. Then nothing is sent, and the readers'
    // last map grows too old for them.
    bool publish(uint64_t now_ns, system_drive_GroundMapHeader& h) {
        if (!map_.settle(now_ns, poses_)) return false;
        map_.passed(tracks_.at(now_ns));
        // once every view that should be there has looked: what a lens can see is not a person's to answer for
        chair::PoseAt p;
        if (word.given(now_ns) && all_looked() && poses_.at(now_ns, p)) { const chair::Tracks who = tracks_.at(now_ns); const int n = map_.vouch(p, now_ns, &who); if (n >= 0) { vouched += uint64_t(n); word.used(); } }
        const chair::MapView v = map_.view();
        if (!v.valid()) return false;
        h = system_drive_GroundMapHeader_init_zero;
        h.version = 1; h.seq = ++seq_ ? seq_ : ++seq_; h.t_ns = v.t_ns; h.pub_ns = now_ns; h.clock = system_drive_DriveClock_DriveClock_DRIVE_CLOCK_MONO;
        h.epoch = v.epoch; h.sim_truth = map_.sim_truth(); h.x = v.pose.x; h.y = v.pose.y; h.heading = v.pose.heading;
        h.res = v.res; h.nx = v.nx; h.ny = v.ny; h.x0 = v.x0; h.y0 = v.y0; h.chunk_bytes = uint32_t(ground::kCellBytes); h.calibration = calibration;
        h.views_count = decltype(h.views_count)(watch.size());
        for (size_t i = 0; i < watch.size(); ++i) {
            const auto& a = watch.view(i); auto& b = h.views[i];
            b.view = a.view; b.camera = a.camera; b.yaw = a.yaw; b.half_fov = a.half_fov; b.t_ns = a.t_ns; b.ok = watch.ok(i, now_ns);
        }
        return true;
    }
    const uint8_t* cells() const { return map_.cells(); }
    // Always something: a set without a time says "not known", which is not "nobody".
    system_drive_TrackSet tracks(uint64_t now_ns) { return chair::to(tracks_.at(now_ns), ++set_ ? set_ : ++set_, map_.sim_truth()); }
    const tracks::TrackerCounts& counts() const { return tracks_.counts(); }

private:
    bool all_looked() const { for (size_t i = 0; i < watch.size(); ++i) if (!watch.view(i).t_ns) return false; return watch.size() > 0; }
    ground::PoseHistory poses_;
    ground::GroundMap map_;
    tracks::Tracker tracks_;
    uint32_t seq_ = 0, set_ = 0;
};

}  // namespace groundmap
