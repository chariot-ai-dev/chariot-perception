// node_test: GroundMapper as the process runs it (Theia's timer and mailboxes, the network's sink, the shared memory). No
// supervisor and no network: the process-group broadcasts find nobody, so the map is read where another process reads it.
#include <fcntl.h>
#include <sched.h>
#include <sys/mman.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "ParamsConfig.hh"
#include "TimerService.hh"
#include "chair/convert.hh"
#include "ground/map_shelf.hh"
#include "lib/GroundMapper.hh"
#include "meteor/net_sink.hh"

static int bad = 0;
#define CHECK(c) do { if (!(c)) { ++bad; std::printf("%d: %s\n", __LINE__, #c); } } while (0)
static uint64_t now() { return uint64_t(std::chrono::steady_clock::now().time_since_epoch().count()); }
constexpr uint64_t kMs = 1000000;

struct Flat {                                                    // flat ground, seen by camera `cam`
    uint8_t cls[1728], conf[1728], use[1728]; float dist[1728]; meteor::NetView v;
    Flat(int cam, uint64_t t) {
        const float deg = float(chair::kPi / 180), yaw[4] = {25, -25, 140, -140};
        v.t_ns = t; v.camera = uint8_t(cam); v.view = uint32_t(cam); v.cam_z = 0.66f; v.cam_x = cam < 2 ? 0.4f : 0.f; v.yaw = yaw[cam] * deg; v.pitch = -15 * deg;
        v.fx = v.fy = 20.14f; v.cx = 24; v.cy = 18; v.w = 48; v.h = 36; v.cls = cls; v.cls_conf = conf; v.use = use; v.use_conf = conf; v.dist_m = dist; v.dist_conf = conf;
        for (int i = 0; i < 1728; ++i) { const auto r = meteor::ray(v, i % 48 + .5, i / 48 + .5); cls[i] = r.z < -0.05 ? 1 : 0; conf[i] = 220; use[i] = 1; dist[i] = r.z < -0.05 ? std::min(8.f, v.cam_z / -r.z) : 0; }
    }
};
struct Newest { uint32_t seq = 0; uint64_t t_ns = 0; };
Newest newest(const std::string& name) {                         // what the header would have said
    Newest n; const int fd = ::shm_open(name.c_str(), O_RDONLY, 0); if (fd < 0) return n;
    void* p = ::mmap(nullptr, sizeof(ground::shelf::Shelf), PROT_READ, MAP_SHARED, fd, 0); ::close(fd); if (p == MAP_FAILED) return n;
    for (auto& q : static_cast<const ground::shelf::Shelf*>(p)->place) if (q.seq > n.seq) n = {q.seq, q.t_ns};
    ::munmap(p, sizeof(ground::shelf::Shelf)); return n;
}

int main() {
    if (::unshare(CLONE_NEWUSER | CLONE_NEWNET) != 0) std::puts("note: no network namespace of its own");
    ::setenv("THEIA_PG_SUPERVISOR_INSTANCE", "987654", 1);       // nobody: this test never talks to a stack on this host
    ::alarm(60);
    const char* t = std::getenv("TEST_TMPDIR"); char dir[256]; std::snprintf(dir, sizeof dir, "%s/mapXXXXXX", t ? t : "."); CHECK(::mkdtemp(dir) != nullptr);
    const std::string cfg = std::string(dir) + "/params.json", shelf = "/chariot.node_test." + std::to_string(getpid());
    std::ofstream(cfg) << "{\"package\": \"x\", \"nodes\": {\"ground_mapper\": {\"shelf\": \"" << shelf << "\"}}}";
    CHECK(::theia::runtime::get_config().load(cfg));
    {   // what the process before this one left: a whole map, all of it free
        ground::MapWriter old; CHECK(old.open(shelf.c_str())); std::vector<uint8_t> all(ground::shelf::kBytes, 1); for (uint32_t i = 1; i < 9; ++i) CHECK(old.put(1000 + i, now(), all.data(), ground::shelf::kBytes));
    }
    const uint64_t before = newest(shelf).t_ns; CHECK(before);
    {
        ::theia::runtime::TimerService timers; ::theia::runtime::set_process_timers(&timers);
        auto node = std::make_unique<ara::groundmap::GroundMapper>(); node->start();
        std::atomic<bool> poses{false}, looks{true}, run{true};
        std::thread world([&] {                                  // 25 poses and 15 sets a second; the side views 10 ms after the straight ones
            for (uint64_t k = 0, set = 0; run; ++k) {
                if (poses && k % 4 == 0) { chair::PoseAt p; p.t_ns = now(); p.epoch = 1; ::theia::runtime::cast(*node, chair::to(p)); }
                if (looks && now() - set > 66 * kMs) {
                    set = now(); const uint64_t c = set - 50 * kMs; std::vector<std::unique_ptr<Flat>> f; std::vector<meteor::NetView> v;
                    for (int i = 0; i < 4; ++i) { f.push_back(std::make_unique<Flat>(i, c)); v.push_back(f.back()->v); }
                    meteor::SinkList::instance().give(v.data(), 4); std::this_thread::sleep_for(std::chrono::milliseconds(10));
                    v[0].view = 5; meteor::SinkList::instance().give(v.data(), 1);
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
        });
        auto wait = [](int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); };
        ground::MapReader reader(shelf); std::vector<uint8_t> cells(ground::shelf::kBytes);
        auto age = [&](int x10, int y10) -> int {                // of the cell at (x, y), in tenths of a metre; -1: no map
            for (int k = 0; k < 20; ++k) { const Newest n = newest(shelf); if (reader.take(n.seq, n.t_ns, ground::shelf::kBytes, cells.data())) return cells[size_t(2 * 25600 + (y10 * 10 + 795 + 5) / 10 * 160 + (x10 * 10 + 795 + 5) / 10)]; }
            return -1;
        };
        wait(400); CHECK(newest(shelf).seq == 0); CHECK(!reader.take(1008, before, ground::shelf::kBytes, cells.data()));      // pictures, but no pose: no map, and the old one is gone
        looks = false; poses = true; for (int i = 0; i < 300 && !newest(shelf).seq; ++i) wait(10);
        wait(200); CHECK(newest(shelf).seq >= 1); CHECK(age(20, 0) == 255 && age(3, 0) == 255 && age(3, 6) == 255); CHECK(std::all_of(cells.begin() + 2 * 25600, cells.end(), [](uint8_t a) { return a == 255; }));
        CHECK(std::all_of(cells.begin(), cells.begin() + 2 * 25600, [](uint8_t a) { return a == 0; }));
        looks = true; wait(600); const Newest a = newest(shelf); wait(2000); const Newest b = newest(shelf);
        std::printf("%u maps in 2 s\n", b.seq - a.seq); CHECK(b.seq - a.seq >= 15 && b.seq - a.seq <= 40); CHECK(now() - b.t_ns < 500 * kMs);
        CHECK(age(20, 0) >= 0 && age(20, 0) < 20); CHECK(age(3, 0) >= 0 && age(3, 0) < 20); CHECK(age(3, 6) == 255);      // ahead, under the chair, beside it
        chair::Wish w; w.seq = 1; w.t_ns = now(); w.valid_ms = 1000; w.source = 1; w.kind = chair::WishKind::go;
        { system_drive_Wish m = system_drive_Wish_init_zero; m.seq = w.seq; m.t_ns = w.t_ns; m.valid_ms = w.valid_ms; m.source = w.source; m.kind = system_drive_WishKind_WishKind_WISH_GO; ::theia::runtime::cast(*node, m); }
        wait(500); CHECK(age(3, 6) >= 0 && age(3, 6) < 255);     // a person's word
        looks = false; wait(300); const Newest c = newest(shelf); wait(700); const Newest d = newest(shelf);
        CHECK(d.seq - c.seq >= 3); CHECK(age(20, 0) > 8 && age(20, 0) < 255);      // no pictures: the map goes on, its cells age
        poses = false; wait(600); const Newest e = newest(shelf); wait(500); CHECK(newest(shelf).seq == e.seq);      // no pose: no map
        poses = true; looks = true; wait(800); CHECK(newest(shelf).seq > e.seq);
        run = false; world.join(); node->stop("signal");
    }
    ::shm_unlink(shelf.c_str()); ::unlink(cfg.c_str()); ::rmdir(dir);
    std::printf(bad ? "%d FAILED\n" : "ok\n", bad); std::fflush(stdout);
    ::_exit(bad != 0);
}
