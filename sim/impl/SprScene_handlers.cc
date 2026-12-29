// SprScene: the drawn scene at the chair's newest pose, as SPR frames marked SIM_TRUTH. Simulation only.
#include "lib/SprScene.hh"

#include <cstdio>
#include <cstring>

#include "ParamsConfig.hh"
#include "TimerService.hh"
#include "lib/RdsStreams.hh"
#include "spr/spr_wire.hh"

namespace ara::spr_scene {

namespace {
SceneStat status(const SprSceneState& s, bool accepted) {
    SceneStat m{};
    m.accepted = accepted; m.boxes = uint32_t(s.boxes.size()); m.frames = s.seq; m.skipped = s.skipped; m.loan_failures = s.loan_failures;
    return m;
}
}  // namespace

void SprScene::init(SprSceneState& s) {
    const auto cfg = ::theia::runtime::get_config().node(kNodeName);
    const bool ok = ::scene::parse(cfg.str("scene", ""), s.boxes);
    s.range = cfg.f64("range", 6.0);
    const double hz = cfg.f64("rate_hz", 10.0);
    s.period_ms = hz > 0 ? uint32_t(1000.0 / hz) : 100;
    if (!ok) {                                   // an empty scene in its place would be floor where a box was meant
        std::fprintf(stderr, "[%s] the parameter `scene` is not a list of boxes: no frame until SetScene gives one\n", kNodeName);
    }
    s.grid = std::make_unique<::ara::rds::StreamWriter>(rds_streams::make_grid_writer());
    s.grid_ok = ok && s.grid->Connect() == ::ara::rds::RdsError::OK;
    pg_join<EgoState>();
    std::fprintf(stderr, "[%s] SIMULATION: %zu boxes drawn, no camera, no network; writer %s\n", kNodeName, s.boxes.size(), s.grid_ok ? "ok" : "NOT connected");
    ::theia::runtime::send_after(::theia::runtime::process_timers(), s.period_ms, *this, "tick");
}

void SprScene::handle_info(const char* info, SprSceneState& s) {
    if (!info || std::strcmp(info, "tick") != 0) return;
    ::theia::runtime::send_after(::theia::runtime::process_timers(), s.period_ms, *this, "tick");
    if (!s.grid_ok) return;
    if (!s.pose_ns || s.pose_ns == s.drawn_ns) { ++s.skipped; return; }     // no (new) pose: no frame
    auto loan = s.grid->Loan(::scene::chunk_bytes());
    if (!loan.ok()) { ++s.loan_failures; return; }
    SprFrameHeader h{};
    ::scene::render(s.boxes, s.pose, s.range, ++s.seq, s.pose_ns, ::ara::spr::wire::now_ns(), static_cast<uint8_t*>(loan.value.data), h);
    s.drawn_ns = s.pose_ns;
    s.grid->Publish(std::move(loan.value));
    broadcast_header_out_header(h);
}

void SprScene::handle_cast(const EgoState& e, SprSceneState& s) { s.pose = {e.x, e.y, e.heading}; s.pose_ns = e.wall_ns; }

SceneStat SprScene::handle_call(const Scene& sc, SprSceneState& s) {
    const bool ok = ::scene::parse(sc.boxes, s.boxes);
    if (ok && !s.grid_ok) s.grid_ok = s.grid->Connect() == ::ara::rds::RdsError::OK;
    return status(s, ok);
}

SceneStat SprScene::handle_call(const SceneEmpty&, SprSceneState& s) { return status(s, true); }

}  // namespace ara::spr_scene
