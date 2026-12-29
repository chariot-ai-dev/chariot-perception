#pragma once
#include <cstdint>
#include <memory>
#include <vector>

#include "ara/rds/stream.h"
#include "sim/scene.hh"

namespace ara::spr_scene {
struct SprSceneState {
    std::unique_ptr<::ara::rds::StreamWriter> grid;
    bool grid_ok = false;
    std::vector<::scene::Box> boxes;
    ::scene::Pose pose;
    uint64_t pose_ns = 0, drawn_ns = 0;          // the pose's wall time; that of the last frame
    double range = 6.0;
    uint32_t period_ms = 100;
    uint64_t seq = 0, skipped = 0, loan_failures = 0;
};
}  // namespace ara::spr_scene
