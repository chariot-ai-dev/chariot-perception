// GroundMapper: poses and wishes by message, views by the network's sink; map and tracks after every
// set of views.
#include "lib/GroundMapper.hh"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <ctime>

#include "ParamsConfig.hh"
#include "meteor/net_sink.hh"
#include "TimerService.hh"
#include "tracks/person_error.hh"

namespace ara::groundmap {

namespace {
uint64_t mono_ns() { timespec t{}; clock_gettime(CLOCK_MONOTONIC, &t); return uint64_t(t.tv_sec) * 1000000000ull + uint64_t(t.tv_nsec); }

// The tracks, then the cells, then the header that names them.
bool send(GroundMapper& n, GroundMapperState& s) {
    s.tried_ns = mono_ns();
    n.broadcast_tracks_out_set(s.keep->tracks(s.tried_ns));
    if (!s.shelf_ok) s.shelf_ok = s.shelf.open(s.shelf_name.c_str());
    GroundMapHeader h{};
    const uint64_t now = mono_ns();
    if (!s.shelf_ok || !s.keep->publish(now, h) || !s.shelf.put(h.seq, h.t_ns, s.keep->cells(), h.chunk_bytes)) return false;
    s.sent_ns = now;
    n.broadcast_map_out_map(h);
    return true;
}
// On the network's thread: copy, wake, go.
void sink(void* c, const ::meteor::NetView* v, int n) {
    auto& s = *static_cast<GroundMapperState*>(c);
    if (s.inbox.give(v, n) && !s.pending.exchange(true)) ::theia::runtime::post_info(*static_cast<GroundMapper*>(s.node), "views");
}
}  // namespace

void GroundMapper::init(GroundMapperState& s) {
    const auto cfg = ::theia::runtime::get_config().node(kNodeName);
    std::string why; ::tracks::TrackerParams people;
    people.group.error = ::tracks::read_person_error(cfg.str("person_error", "").c_str(), why);
    if (!why.empty()) std::fprintf(stderr, "[%s] people are followed with wide values, `person_error`: %s\n", kNodeName, why.c_str());
    s.keep = std::make_unique<::groundmap::Keeper>(people); s.views = std::make_unique<::groundmap::Views>(); s.node = this;
    if (!::groundmap::parse(cfg.str("views", "0,0,25,50;1,1,-25,50;2,2,140,50;3,3,-140,50"), s.keep->watch))
        std::fprintf(stderr, "[%s] the parameter `views` is not a list of views: the map names none, and nobody may drive by it\n", kNodeName);
    s.keep->calibration = cfg.u32("calibration", 0); s.quiet_ms = cfg.u32("quiet_ms", 100); s.gap_ms = std::min(cfg.u32("gap_ms", 40), 100u); s.shelf_name = cfg.str("shelf", ::ground::kShelf);
    if (s.quiet_ms < 20 || s.quiet_ms > 500) s.quiet_ms = 100;
    const std::string error_file = cfg.str("person_error", ""), views = cfg.str("views", "");
    std::fprintf(stderr, "[%s] settings in use: person_error %s, views %s, calibration %u, quiet_ms %u, gap_ms %u, shelf %s\n", kNodeName, error_file.empty() ? "(none)" : error_file.c_str(),
                 views.empty() ? "(built in)" : views.c_str(), unsigned(s.keep->calibration), unsigned(s.quiet_ms), unsigned(s.gap_ms), s.shelf_name.c_str());
    s.shelf_ok = s.shelf.open(s.shelf_name.c_str());
    if (!s.shelf_ok) std::fprintf(stderr, "[%s] no shared memory %s (another writer?): no map until there is\n", kNodeName, s.shelf_name.c_str());
    pg_join<PoseOdom>();
    pg_join<CamHealth>();
    pg_join<Wish>();
    pg_join<StickState>();
    if (!::meteor::add_sink(sink, &s)) std::fprintf(stderr, "[%s] the network has no place for one more listener: no views\n", kNodeName);
    ::theia::runtime::send_after(::theia::runtime::process_timers(), s.quiet_ms, *this, "quiet");
}

void GroundMapper::handle_info(const char* info, GroundMapperState& s) {
    if (!info || !s.keep) return;
    if (std::strcmp(info, "views") == 0) {
        s.pending = false;
        if (!s.keep->begun() && !send(*this, s)) { s.inbox.take(*s.views); return; }      // no pose yet: these pictures have none either
        if (s.inbox.take(*s.views)) { s.keep->views(*s.views); if (mono_ns() - s.tried_ns >= uint64_t(s.gap_ms) * 1000000) send(*this, s); }
        return;
    }
    if (std::strcmp(info, "quiet") != 0) return;
    ::theia::runtime::send_after(::theia::runtime::process_timers(), s.quiet_ms, *this, "quiet");
    const uint64_t now = mono_ns();
    if (now - s.tried_ns >= uint64_t(s.quiet_ms) * 1000000) send(*this, s);
    if (now - s.said_ns >= 10000000000ull) {
        s.said_ns = now;
        std::fprintf(stderr, "[%s] views in the map %llu, without a pose %llu, refused %llu; last map %s\n", kNodeName, (unsigned long long)s.keep->taken,
                     (unsigned long long)s.keep->no_pose, (unsigned long long)s.keep->refused, s.sent_ns && now - s.sent_ns < 500000000 ? "fresh" : "NONE: no pose, or nothing seen yet");
    }
}

void GroundMapper::handle_cast(const PoseOdom& p, GroundMapperState& s) { if (s.keep) s.keep->pose(chair::from(p)); }

void GroundMapper::handle_cast(const Wish& w, GroundMapperState& s) { if (s.keep) s.keep->word.wish(chair::from(w), mono_ns()); }

void GroundMapper::handle_cast(const StickState& k, GroundMapperState& s) { if (s.keep) s.keep->word.stick(chair::from(k), mono_ns()); }

void GroundMapper::handle_cast(const CamHealth& h, GroundMapperState& s) {
    if (!s.keep) return;
    for (uint32_t i = 0; i < h.cams_count; ++i)
        if (h.cams[i].cam < 4) s.keep->watch.lost(uint8_t(h.cams[i].cam), h.cams[i].state != system_camingest_CamState_CamState_CAM_OK);
}

}  // namespace ara::groundmap
