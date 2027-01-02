// From poses and views to header and cells, as a reader in another process gets them (chair/convert.hh, the shelf).
#include <unistd.h>

#include <cstdio>
#include <memory>
#include <thread>

#include "ground/map_shelf.hh"
#include "groundmap/keeper.hh"

static int bad = 0;
#define CHECK(c) do { if (!(c)) { ++bad; std::printf("%d: %s\n", __LINE__, #c); } } while (0)
constexpr uint64_t ms = 1000000, T0 = 90000 * ms;

// flat ground everywhere, seen by camera `cam`
struct Flat {
    uint8_t cls[1728], conf[1728], use[1728]; float dist[1728]; meteor::NetView v;
    Flat(int cam, uint64_t t) {
        const float deg = float(chair::kPi / 180), yaw[4] = {25, -25, 140, -140};
        v.t_ns = t; v.camera = uint8_t(cam); v.view = uint32_t(cam); v.cam_z = 0.66f; v.cam_x = cam < 2 ? 0.4f : 0.f; v.yaw = yaw[cam] * deg; v.pitch = -15 * deg;
        v.fx = v.fy = 20.14f; v.cx = 24; v.cy = 18; v.w = 48; v.h = 36; v.cls = cls; v.cls_conf = conf; v.use = use; v.use_conf = conf; v.dist_m = dist; v.dist_conf = conf;
        for (int i = 0; i < 1728; ++i) { const auto r = meteor::ray(v, i % 48 + .5, i / 48 + .5); cls[i] = r.z < -0.05 ? 1 : 0; conf[i] = 220; use[i] = 1; dist[i] = r.z < -0.05 ? std::min(8.f, v.cam_z / -r.z) : 0; }
    }
};
chair::PoseAt at(uint64_t t, uint32_t epoch = 3) { chair::PoseAt p; p.t_ns = t; p.epoch = epoch; p.p.x = double(t - T0) * 1e-9; p.v = 1; return p; }

int main() {
    ground::SectorWatch w;
    CHECK(groundmap::parse("0,0,25,50;1,1,-25,50", w)); CHECK(w.size() == 2); CHECK(std::fabs(w.view(1).yaw + 0.436f) < 1e-3f);
    for (const char* t : {"", "x", "0,0,25", "0,9,25,50", "0,0,25,50;0,1,-25,50", "0,0,25,50 ", "0,0,nan,50", "0,0,25,-3"}) { CHECK(!groundmap::parse(t, w)); CHECK(w.size() == 0); }

    auto k = std::make_unique<groundmap::Keeper>(); system_drive_GroundMapHeader h{};
    CHECK(groundmap::parse("0,0,25,50;1,1,-25,50;2,2,140,50;3,3,-140,50", k->watch));
    CHECK(!k->publish(T0, h));                                   // nothing known: no map
    for (int i = 0; i <= 10; ++i) k->pose(at(T0 + uint64_t(i) * 40 * ms));
    // a pose, but nothing seen: the first map is empty, under the chair too, in the pose's frame, and no word fills it
    auto bare = [&](groundmap::Keeper& q) { for (size_t i = 0; i < ground::kCellBytes; ++i) if (q.cells()[i] != (i < 2 * ground::kCellBytes / 3 ? 0 : 255)) return false; return true; };
    { chair::Wish go; go.seq = 9; go.t_ns = T0 + 390 * ms; go.valid_ms = 15; go.kind = chair::WishKind::go; k->word.wish(go, T0 + 390 * ms); }
    CHECK(!k->begun()); CHECK(k->publish(T0 + 400 * ms, h)); CHECK(k->begun()); CHECK(h.seq == 1 && h.epoch == 3 && h.t_ns == T0 + 400 * ms); CHECK(bare(*k)); CHECK(k->vouched == 0);
    for (int i = 0; i < 4; ++i) CHECK(!h.views[i].ok && h.views[i].t_ns == 0);
    CHECK(k->publish(T0 + 410 * ms, h)); CHECK(bare(*k));
    groundmap::Inbox box; auto set = std::make_unique<groundmap::Views>(); CHECK(box.take(*set) == 0);
    {   // the straight views, then one from the side at once: none of them is lost; twice the same is one
        Flat a(0, T0 + 300 * ms), b(1, T0 + 300 * ms), c(2, 0), d(3, T0 + 310 * ms), e(0, T0 + 300 * ms); e.v.view = 5; const meteor::NetView v[4] = {a.v, b.v, c.v, d.v};
        CHECK(box.give(v, 4)); CHECK(!box.give(v, 4)); CHECK(box.give(&e.v, 1)); CHECK(!box.give(nullptr, 3));
    }
    CHECK(box.take(*set) == 4); CHECK(box.refused() == 2);       // one without a time, offered twice; the sender's memory is gone
    CHECK(k->tracks(T0 + 400 * ms).clock == system_drive_DriveClock_DriveClock_DRIVE_CLOCK_NONE);      // nobody looked: not known
    k->views(*set); CHECK(k->taken == 4);
    { const auto t = k->tracks(T0 + 420 * ms); CHECK(t.t_ns == T0 + 420 * ms && t.tracks_count == 0 && t.epoch == 3 && t.clock == system_drive_DriveClock_DriveClock_DRIVE_CLOCK_MONO); }
    CHECK(k->publish(T0 + 420 * ms, h)); CHECK(h.seq == 3 && h.t_ns == T0 + 420 * ms && h.epoch == 3 && h.views_count == 4);
    CHECK(h.views[0].ok && h.views[1].ok && !h.views[2].ok && h.views[2].t_ns == 0 && h.views[3].t_ns == T0 + 310 * ms);

    const std::string name = "/chariot.keeper_test." + std::to_string(getpid());
    {
        ground::MapWriter out; ground::MapReader in(name); std::vector<uint8_t> cells(ground::kCellBytes);
        CHECK(out.open(name.c_str())); CHECK(out.put(h.seq, h.t_ns, k->cells(), h.chunk_bytes)); CHECK(in.take(h.seq, h.t_ns, h.chunk_bytes, cells.data()));
        const chair::MapView m = chair::from(h, cells.data(), cells.size()); uint32_t i = 0;
        CHECK(m.valid()); CHECK(std::fabs(m.pose.x - 0.42) < 1e-6);
        CHECK(m.cell(2, 0, i) && chair::Cls(m.cls[i]) == chair::Cls::floor && chair::Use(m.use[i]) == chair::Use::unknown && m.age[i] == 3);     // ground after one look; sidewalk only at the second, and joined (ground/README.md)
        CHECK(m.cell(-2, 1, i) && m.age[i] == 255);              // the camera without a time saw nothing
    }
    ::shm_unlink(name.c_str());
    CHECK(k->publish(T0 + 560 * ms, h)); CHECK(h.seq == 4); CHECK(!h.views[0].ok);       // older than its limit
    CHECK(!k->publish(T0 + 700 * ms, h));                        // the pose is too old: no map
    CHECK(k->tracks(T0 + 1500 * ms).t_ns == 0);                  // no look for too long: not known, not nobody
    k->watch.lost(1, true); k->pose(at(T0 + 440 * ms)); CHECK(k->publish(T0 + 600 * ms, h)); CHECK(!h.views[1].ok);
    k->pose(at(T0 + 620 * ms, 4)); CHECK(!k->publish(T0 + 640 * ms, h));                // another odometry frame: the old map is none
    {   // a person's word: which messages are one
        using K = chair::WishKind; using D = chair::Driver; const uint64_t now = T0 + 1000 * ms;
        auto wish = [&](K kind, uint64_t t, uint32_t valid = 1000, uint32_t seq = 1) { chair::Wish q; q.seq = seq; q.t_ns = t; q.valid_ms = valid; q.source = 1; q.kind = kind; return q; };
        auto says = [&](const chair::Wish& q) { groundmap::Word o; o.wish(q, now); return o.given(now); };
        for (K y : {K::go, K::yes, K::resume}) CHECK(says(wish(y, now - 100 * ms)));
        for (K y : {K::none, K::stop, K::no, K::faster, K::what, K::goal, K::park}) CHECK(!says(wish(y, now - 100 * ms)));
        CHECK(!says(wish(K::go, 0))); CHECK(!says(wish(K::go, now - 2000 * ms))); CHECK(!says(wish(K::go, now + 900 * ms))); CHECK(!says(wish(K::go, now, 0))); CHECK(!says(wish(K::go, now, 1000, 0)));
        groundmap::Word o; o.wish(wish(K::go, now), now); o.used(); o.wish(wish(K::go, now), now + 200 * ms); CHECK(!o.given(now + 200 * ms));      // the same one again
        o.wish(wish(K::go, now, 1000, 2), now); CHECK(o.given(now)); o.wish(wish(K::stop, now, 1000, 3), now); CHECK(!o.given(now));
        auto stick = [&](D d, bool brake, float ahead, uint64_t t, bool link = true) { chair::Stick q; q.t_ns = t; q.link = link; q.driver = d; q.brake_closed = brake; q.ahead = ahead; return q; };
        auto drives = [&](const chair::Stick& q) { groundmap::Word a; a.stick(q, now); return a.given(now); };
        CHECK(drives(stick(D::rider, false, .5f, now))); CHECK(drives(stick(D::helper, false, -.5f, now)));
        CHECK(!drives(stick(D::rider, false, 0, now))); CHECK(!drives(stick(D::self, false, .5f, now))); CHECK(!drives(stick(D::unknown, false, .5f, now)));
        CHECK(!drives(stick(D::rider, true, .5f, now))); CHECK(!drives(stick(D::rider, false, .5f, now, false))); CHECK(!drives(stick(D::rider, false, .5f, now - 400 * ms))); CHECK(!drives(stick(D::rider, false, .5f, 0)));
        for (D d : {D::rider, D::self}) {   // the brake opens
            groundmap::Word a; a.stick(stick(d, true, 0, now - 50 * ms), now - 50 * ms); CHECK(!a.given(now)); a.stick(stick(d, false, 0, now), now); CHECK(a.given(now) == (d == D::rider));
        }
        groundmap::Word a; a.stick(stick(D::rider, true, 0, now - 50 * ms), now - 50 * ms); a.stick(stick(D::rider, true, 0, now, false), now); a.stick(stick(D::rider, false, 0, now), now); CHECK(!a.given(now));      // the link was away: nobody knows when it opened
    }
    {   // the word waits for all views that should be there, then the ring is given once
        auto q = std::make_unique<groundmap::Keeper>(); CHECK(groundmap::parse("0,0,25,50;1,1,-25,50", q->watch)); auto in = std::make_unique<groundmap::Views>(); groundmap::Inbox b;
        for (int i = 0; i <= 12; ++i) q->pose(at(T0 + uint64_t(i) * 40 * ms));
        chair::Wish go; go.seq = 7; go.t_ns = T0 + 300 * ms; go.valid_ms = 1000; go.kind = chair::WishKind::go; q->word.wish(go, T0 + 310 * ms);
        { Flat f(0, T0 + 320 * ms); b.give(&f.v, 1); b.take(*in); q->views(*in); } CHECK(q->publish(T0 + 400 * ms, h)); CHECK(q->vouched == 0);
        { Flat f(1, T0 + 380 * ms); b.give(&f.v, 1); b.take(*in); q->views(*in); } CHECK(q->publish(T0 + 440 * ms, h)); const uint64_t n = q->vouched; CHECK(n > 0);
        const chair::MapView m = chair::from(h, q->cells(), ground::kCellBytes); uint32_t i = 0; CHECK(m.cell(0.3, 0.6, i) && m.age[i] == 0);
        CHECK(q->publish(T0 + 480 * ms, h)); CHECK(q->vouched == n);
    }
    std::printf(bad ? "%d FAILED\n" : "ok\n", bad);
    return bad != 0;
}
