// cells.hh: the network's raw outputs of one view -> classes, distances and how sure, per cell. No allocation.
#pragma once
#include <array>
#include <cstdint>

#include "meteor/net_out.hh"

namespace meteor {

constexpr int kSemOut = 13, kDistOut = 33, kUseMax = 9;

struct Cells {
    std::array<uint8_t, kCells> cls{}, cls_conf{}, use{}, use_conf{}, dist_conf{};
    std::array<float, kCells> dist_m{};
    void into(NetView& n) const { n.cls = cls.data(); n.cls_conf = cls_conf.data(); n.use = use.data(); n.use_conf = use_conf.data(); n.dist_m = dist_m.data(); n.dist_conf = dist_conf.data(); }
};

// Each output is channels x 36 x 48 floats, before softmax. use: `use_ch` channels, channel c = SprGroundUse c + 1.
// caution: added to every class that is a thing before the best one is taken; belongs to the model. More of it: fewer
// things taken for ground, more ground taken for things. 0 = the network's own opinion.
// seen: per cell, 0 = no picture there: everything of that cell becomes unknown. A cell with a value that is not finite
// becomes unknown, too.
void decode(const float* sem, const float* dist, const float* use, int use_ch, const uint8_t* seen, Cells& out, float caution = 0);

float bin_edge(int i);                // 0..32: 0.3 .. 8 m; bin i = [edge i, edge i + 1), bin 32 = 8 m or farther

}  // namespace meteor
