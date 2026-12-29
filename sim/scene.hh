// scene.hh: a drawn scene (floor and boxes) as one SPR frame of the WC profile. Simulation only: known truth, marked
// SIM_TRUTH, no camera model. It sees every cell within the range, also behind a box, and every cell counts as directly
// observed (POINTS 1). No Theia, no transport: sizes, then bytes into memory the caller has.
#pragma once
#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "system/spr/spr.pb.h"

namespace scene {

using Box = std::array<double, 4>;                       // map frame, m: x0 <= x1, y0 <= y1 (after parse)
struct Pose { double x = 0, y = 0, heading = 0; };       // base_link in the map frame

// "x0,y0,x1,y1;..." -> boxes. false: not such a list (out is untouched). "" is the empty scene.
bool parse(const std::string& text, std::vector<Box>& out);

uint32_t chunk_bytes();
// Writes the chunk (chunk_bytes(), 8-byte aligned) and its header. A cell any part of a box touches is an obstacle.
void render(const std::vector<Box>& boxes, const Pose& pose, double range_m, uint64_t seq, uint64_t stamp_ns,
            uint64_t pub_ns, uint8_t* chunk, system_spr_SprFrameHeader& header);

}  // namespace scene
