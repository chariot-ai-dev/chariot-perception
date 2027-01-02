// SprMeteor: lens pictures in (camingest/lens_hub.hh), what the cells show out (meteor/net_sink.hh). The work is in
// //meteor:looker; here are only the gathering of a set and the report. Without a model it counts the pictures
// and hands on nothing.
#include "lib/SprMeteor.hh"

#include <chrono>
#include <cstdio>
#include <cstring>

#include "ParamsConfig.hh"
#include "TimerService.hh"
#include "meteor/net_sink.hh"
#include "meteor/ti_access.hh"

namespace ara::meteor {

namespace net = ::meteor;

namespace {
uint64_t mono_ns() {
    using namespace std::chrono;
    return uint64_t(duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count());
}
// a value for the log: nothing given must be seen as nothing
const char* shown(const std::string& s) { return s.empty() ? "(none)" : s.c_str(); }
template <size_t N> void put(char (&d)[N], const std::string& s) { std::snprintf(d, N, "%s", s.c_str()); }
constexpr uint64_t kMs = 1000000, kStuckNs = 1000 * kMs, kWishNs = 500 * kMs;

using M = system_meteor_MeteorModel;
constexpr M kNoModel = system_meteor_MeteorModel_MeteorModel_NO_MODEL, kNoRuntime = system_meteor_MeteorModel_MeteorModel_NO_RUNTIME, kLoading = system_meteor_MeteorModel_MeteorModel_LOADING,
            kRunning = system_meteor_MeteorModel_MeteorModel_RUNNING, kStuck = system_meteor_MeteorModel_MeteorModel_STUCK;

MeteorStat status(SprMeteorState& s) {
    MeteorStat m{};
    const uint64_t now = mono_ns();
    m.ts_ms = now / kMs; m.model = M(s.model.load());
    put(m.model_name, s.model_name); put(m.model_sha256, s.model_sha256);
    const uint64_t stale = uint64_t(s.stale_ms) * kMs;
    for (const uint64_t c : s.t_ns) m.cams_fresh += c && c <= now && now - c <= stale;
    { std::lock_guard<std::mutex> l(s.mu); put(m.error, s.error); }
    if (m.model == kLoading && now - s.start_ns > uint64_t(s.start_s) * 1000 * kMs) { m.model = kStuck; put(m.error, "the accelerator has not started within " + std::to_string(s.start_s) + " s"); }
    if (s.looker) {
        const auto q = s.looker->stats();
        m.sets = q.sets; m.straight = q.straight; m.side = q.side; m.dropped = q.dropped_straight + q.dropped_side; m.failed = q.failed; m.no_time = q.no_view;
        m.make_ms = q.make_ms; m.straight_ms = q.straight_ms; m.side_ms = q.side_ms; m.latency_ms = s.latency_ms;
        m.stretch_count = net::kViews; for (size_t i = 0; i < size_t(net::kViews); ++i) { m.stretch[i].factor = q.stretch[i].factor; m.stretch[i].seen = q.stretch[i].seen; m.stretch[i].floor_cells = q.stretch[i].cells; }
        if (q.running_since_ns && now > q.running_since_ns && now - q.running_since_ns > kStuckNs) m.model = kStuck;
        if (q.failed) put(m.error, s.looker->error());
    }
    return m;
}

// on the looker's thread
void hand_on(SprMeteorState& s, const net::NetView* v, int n) {
    net::SinkList::instance().give(v, n);
    if (n > 1) { uint64_t old = ~0ull; for (int i = 0; i < n; ++i) if (v[i].t_ns && v[i].t_ns < old) old = v[i].t_ns; s.latency_ms = float(double(mono_ns() - old) / 1e6); }
}
}  // namespace

void SprMeteor::init(SprMeteorState& s) {
    const auto cfg = ::theia::runtime::get_config().node(kNodeName);
    s.model_name = cfg.str("model_name", ""); s.model_sha256 = cfg.str("model_sha256", "");
    s.stale_ms = cfg.u32("stale_ms", 200); s.gather_ms = cfg.u32("gather_ms", 25);
    if (!s.model_name.empty()) {
        s.model = kLoading; s.start_ns = mono_ns(); s.start_s = cfg.u32("start_s", 30); const std::string lock = cfg.str("lock_file", net::kAcceleratorLock);
        const std::string dir = cfg.str("model_dir", ""), side = cfg.str("side_dir", ""), poses = cfg.str("poses", ""), lenses = cfg.str("lenses", "");
        const double yaw = cfg.u32("side_yaw_deg", 70), theta = cfg.u32("max_theta_deg", 0); const float caution = float(cfg.u32("caution_pct", 0)) / 100;
        std::fprintf(stderr, "[%s] settings in use: model_name %s, model_dir %s, side_dir %s, poses %s, lenses %s, lock_file %s, start_s %u, stale_ms %u, gather_ms %u, side_yaw_deg %g, max_theta_deg %g, caution_pct %g\n", kNodeName, shown(s.model_name),
                     shown(dir), shown(side), shown(poses), shown(lenses), shown(lock), unsigned(s.start_s), unsigned(s.stale_ms), unsigned(s.gather_ms), yaw, theta, double(caution) * 100);
        s.loader = std::thread([this, &s, lock, dir, side, poses, lenses, yaw, theta, caution] {                     // some seconds: the node answers meanwhile
            struct Done { std::atomic<bool>& d; ~Done() { d = true; } } done{s.loaded};
            std::string e;
            try {
                cam::Rig rig = cam::load_poses(poses); cam::load_lenses(lenses, rig);
                auto a = net::open_tidl(dir, 3, e, lock); std::unique_ptr<net::Net> b;
                if (a && !side.empty()) { b = net::open_tidl(side, 3, e, lock); if (!b) a.reset(); }
                if (a) {
                    std::string why; const net::NearTable near = net::load_near(dir + "/near.txt", why); if (!why.empty()) std::fprintf(stderr, "[%s] %s\n", kNodeName, why.c_str());
                    auto l = std::make_unique<net::Looker>(rig, net::view_table(rig, yaw), std::move(a), std::move(b), [&s](const net::NetView* v, int n) { hand_on(s, v, n); }, theta, caution, near);
                    { std::lock_guard<std::mutex> g(s.mu); s.ready = std::move(l); }
                    ::theia::runtime::post_info(*this, "ready"); return;
                }
            } catch (const std::exception& x) { e = x.what(); }
            std::fprintf(stderr, "[%s] the model does not run: %s\n", kNodeName, e.c_str());
            { std::lock_guard<std::mutex> g(s.mu); s.error = e; }
            s.model = kNoRuntime;
        });
    } else {
        std::fprintf(stderr, "[%s] settings in use: model_name (none): no model, nothing will be handed on\n", kNodeName);
    }
    struct Wake { SprMeteor* node; SprMeteorState* s; }; static Wake w; w = {this, &s};
    cam::LensHub::instance().set_wake([](void* c) { auto* x = static_cast<Wake*>(c); if (!x->s->pending.exchange(true)) ::theia::runtime::post_info(*x->node, "lens"); }, &w);
    ::theia::runtime::send_after(::theia::runtime::process_timers(), 1000, *this, "stat");
}

void SprMeteor::handle_info(const char* info, SprMeteorState& s) {
    if (!info) return;
    if (std::strcmp(info, "stat") == 0) {
        broadcast_stat_out_stat(status(s));
        ::theia::runtime::send_after(::theia::runtime::process_timers(), 1000, *this, "stat");
        return;
    }
    if (std::strcmp(info, "ready") == 0) {
        { std::lock_guard<std::mutex> l(s.mu); s.looker = std::move(s.ready); }
        if (s.looker) { s.model = kRunning; std::fprintf(stderr, "[%s] model %s runs\n", kNodeName, s.model_name.c_str()); }
        return;
    }
    const bool late = std::strcmp(info, "gather") == 0;
    if (!late && std::strcmp(info, "lens") != 0) return;
    if (late && (!s.gathering || mono_ns() + 2 * kMs < s.gather_since + uint64_t(s.gather_ms) * kMs)) return;      // that set went complete; the one being gathered has its own timer
    if (!late) s.pending = false;
    int have = 0;
    for (int k = 0; k < 4; ++k) {
        if (cam::LensHub::instance().take(k, s.held[k])) { s.fresh[k] = true; s.t_ns[k] = s.held[k].t_ns; }      // newest wins
        have += s.fresh[k];
    }
    if (!s.looker || !have) { for (bool& f : s.fresh) f = false; s.gathering = false; return; }
    if (have < 4 && !late) {
        if (!s.gathering) { s.gathering = true; s.gather_since = mono_ns(); ::theia::runtime::send_after(::theia::runtime::process_timers(), s.gather_ms, *this, "gather"); }
        return;
    }
    s.gathering = false;
    cam::Frame f[4]; net::Pictures p;
    for (size_t k = 0; k < 4; ++k) if (s.fresh[k]) { f[k] = s.held[k].frame(); p[k] = {&f[k], s.held[k].t_ns, s.held[k].seq}; s.fresh[k] = false; }
    s.looker->look(p, mono_ns() < s.turn_until ? s.turn : net::Turn::alternate);
}

void SprMeteor::handle_cast(const LookWish& w, SprMeteorState& s) {
    s.turn = w.side == system_meteor_LookSide_LookSide_LOOK_LEFT ? net::Turn::left : w.side == system_meteor_LookSide_LookSide_LOOK_RIGHT ? net::Turn::right : net::Turn::alternate;
    s.turn_until = mono_ns() + kWishNs;
}

MeteorStat SprMeteor::handle_call(const MeteorEmpty&, SprMeteorState& s) { return status(s); }

}  // namespace ara::meteor
