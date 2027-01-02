// stretch.hh: the network guesses how high its camera stands and is wrong by one factor per view: what is near reads too
// far. The floor tells the factor, because where the floor of a cell must be is known: the lens's height and the cell's
// ray. The ground is taken as flat around the chair: a tilted chair moves the factor a little.
// The repair only shortens, never lengthens. Things and people get all of it up to one distance and none from another on:
// the network knows their size, farther away they read right. Those distances, and the factors to begin with, belong to the
// MODEL and stand in its folder (NearTable, near.txt). Without them nothing is repaired.
// A person whose patch runs off the picture's lower rim has the feet out of sight: nearer than the floor at that rim, so
// nearer than about 0.6 m, or hidden by it. What distance the network then gives is a guess: dist_conf = 1, the lowest.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <vector>

#include "chair/chair.hh"
#include "meteor/cells.hh"
#include "meteor/net_out.hh"
#include "meteor/views.hh"

namespace meteor {

struct StretchStat { float factor = 1, seen = 0; uint32_t cells = 0; };      // applied; this picture's own, not clamped, 0 = none; floor cells it came from

// near.txt in the model's folder, three lines, '#' begins a comment:
//   start F F F F F F      the factor of each view until it has seen its first floor, 1 to kMax
//   things FULL NONE       metres: all of the repair up to FULL, none from NONE on
//   persons FULL NONE
struct NearTable {
    std::array<float, kViews> start{1, 1, 1, 1, 1, 1}; float thing_full = 0, thing_none = 0, person_full = 0, person_none = 0;
    bool on() const { return thing_none > thing_full && person_none > person_full; }
};
// Missing or not sound: `why` says it, and the table is the one that repairs nothing
NearTable load_near(const std::string& file, std::string& why);

class Stretch {
public:
    static constexpr float kFloorM = 2.5f, kMax = 1.5f, kNew = 0.3f; static constexpr size_t kMinCells = 60;
    // start: the factor until the first floor is seen
    // seen: the cells the lens covers (ViewMaker::seen)
    Stretch(const NetView& geo, const NearTable& near, float start, const uint8_t* seen) : near_(near) {
        for (int x = 0; x < kCellsW; ++x) { low_[size_t(x)] = -1; for (int y = 0; y < kCellsH; ++y) if (seen[y * kCellsW + x]) low_[size_t(x)] = y; }
        s_.factor = near.on() ? std::clamp(start, 1.f, kMax) : 1.f; rest_.reserve(kCells);
        for (int i = 0; i < kCells; ++i) { const Ray r = ray(geo, i % kCellsW + .5, i / kCellsW + .5); const float d = r.z < -0.05f ? geo.cam_z / -r.z : 0; floor_[size_t(i)] = d < kFloorM ? d : 0; }
    }
    void repair(Cells& c) {
        rest_.clear();
        for (size_t i = 0; i < size_t(kCells); ++i) if (floor_[i] > 0 && c.cls[i] == uint8_t(chair::Cls::floor) && c.dist_m[i] > 0 && c.dist_m[i] < kFarM) rest_.push_back(c.dist_m[i] / floor_[i]);
        s_.cells = uint32_t(rest_.size()); s_.seen = 0;
        if (rest_.size() >= kMinCells) {
            const auto mid = rest_.begin() + std::ptrdiff_t(rest_.size() / 2); std::nth_element(rest_.begin(), mid, rest_.end());
            s_.seen = *mid; if (near_.on()) s_.factor += kNew * (std::clamp(s_.seen, 1.f, kMax) - s_.factor);
        }
        if (!near_.on()) return;
        for (size_t i = 0; i < size_t(kCells); ++i) {
            const float d = c.dist_m[i]; if (!(d > 0 && d < kFarM)) continue;
            const bool p = c.cls[i] == uint8_t(chair::Cls::person); const float none = p ? near_.person_none : near_.thing_none, w = (none - d) / (none - (p ? near_.person_full : near_.thing_full));
            c.dist_m[i] = d / (1 + (s_.factor - 1) * std::clamp(w, 0.f, 1.f));
        }
    }
    // persons' patches that touch the lower rim
    void feet(Cells& c) {
        open_.clear(); mark_.fill(0); auto add = [&](int x, int y) { if (x < 0 || y < 0 || x >= kCellsW || y >= kCellsH) return; const int i = y * kCellsW + x; if (mark_[size_t(i)] || c.cls[i] != uint8_t(chair::Cls::person)) return; mark_[size_t(i)] = 1; open_.push_back(i); };
        for (int x = 0; x < kCellsW; ++x) if (low_[size_t(x)] >= 0) add(x, low_[size_t(x)]);
        while (!open_.empty()) { const int i = open_.back(); open_.pop_back(); if (c.dist_conf[i]) c.dist_conf[i] = 1; for (int dy = -1; dy < 2; ++dy) for (int dx = -1; dx < 2; ++dx) add(i % kCellsW + dx, i / kCellsW + dy); }
    }
    const StretchStat& stat() const { return s_; }
private:
    NearTable near_;
    std::array<float, kCells> floor_{}; std::vector<float> rest_; std::array<int, kCellsW> low_{}; std::vector<int> open_; std::array<uint8_t, kCells> mark_{}; StretchStat s_;      // floor_: 0 = cannot be near floor
};

}  // namespace meteor
