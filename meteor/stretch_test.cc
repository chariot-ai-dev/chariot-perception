#include "meteor/stretch.hh"

#include <cstdio>
#include <cstdlib>

#include <fstream>
#include <string>

static int bad = 0;
#define CHECK(c) do { if (!(c)) { if (++bad < 20) std::printf("FAILED line %d: %s\n", __LINE__, #c); } } while (0)
using namespace meteor; using chair::Cls;
static const NearTable kNear{{1, 1, 1, 1, 1, 1}, 3, 5, 1.5f, 2.5f};      // any numbers, no model's

int main() {
    NetView g; g.cam_z = .659f; g.pitch = float(-15 * M_PI / 180); g.fx = g.fy = float(24 / std::tan(50 * M_PI / 180)); g.cx = 24; g.cy = 18; g.w = 48; g.h = 36;
    static uint8_t all[kCells]; for (auto& x : all) x = 1;
    static Cells c; auto at = [](int x, int y) { return size_t(y * 48 + x); };
    auto floor = [&](float f) { for (int i = 0; i < kCells; ++i) { const Ray r = ray(g, i % 48 + .5, i / 48 + .5); const float d = r.z < 0 ? g.cam_z / -r.z * f : 8; c.cls[size_t(i)] = uint8_t(Cls::floor); c.dist_m[size_t(i)] = std::min(d, kFarM); } };
    auto truth = [&](int x, int y) { const Ray r = ray(g, x + .5, y + .5); return g.cam_z / -r.z; };
    {   // settles on the factor; the floor is right then, a far cell stays far
        Stretch s(g, kNear, 1.1f, all); for (int i = 0; i < 20; ++i) { floor(1.3f); s.repair(c); }
        CHECK(std::fabs(s.stat().factor - 1.3f) < .002f && std::fabs(s.stat().seen - 1.3f) < .002f && s.stat().cells > 500); CHECK(std::fabs(c.dist_m[at(24, 30)] / truth(24, 30) - 1) < .005f); CHECK(c.dist_m[at(24, 0)] == kFarM);
        // things and people at each distance: how much they get, and the order of distances never turns round
        for (Cls k : {Cls::person, Cls::furniture}) {
            floor(1.3f); for (int x = 0; x < 48; ++x) { c.cls[at(x, 5)] = uint8_t(k); c.dist_m[at(x, 5)] = .5f + .15f * float(x); } s.repair(c);
            for (int x = 0; x < 48; ++x) { const float was = .5f + .15f * float(x), is = c.dist_m[at(x, 5)], full = k == Cls::person ? 1.5f : 3, none = k == Cls::person ? 2.5f : 5; CHECK(is <= was && is > was / 1.31f); if (was <= full) CHECK(std::fabs(is * 1.3f / was - 1) < .005f); if (was >= none) CHECK(is == was); if (x) CHECK(is > c.dist_m[at(x - 1, 5)]); }
        }
        // no floor: the last factor stays. Unknown and not finite: untouched
        for (auto& k : c.cls) k = uint8_t(Cls::wall);
        c.cls[7] = 0; c.dist_m[7] = 0;
        s.repair(c); CHECK(std::fabs(s.stat().factor - 1.3f) < .002f && s.stat().seen == 0 && s.stat().cells == 0); CHECK(c.dist_m[7] == 0);
        // a third of the floor is something else: the median does not care
        for (int i = 0; i < 10; ++i) { floor(1.3f); for (int y = 20; y < 36; ++y) for (int x = 0; x < 15; ++x) c.dist_m[at(x, y)] *= .5f; s.repair(c); } CHECK(std::fabs(s.stat().factor - 1.3f) < .02f);
    }
    { Stretch s(g, kNear, 1.2f, all); for (int i = 0; i < 30; ++i) { floor(.8f); s.repair(c); } CHECK(s.stat().factor < 1.001f && s.stat().factor >= 1 && std::fabs(s.stat().seen - .8f) < .002f); CHECK(c.dist_m[at(24, 30)] > .99f * .8f * truth(24, 30)); }      // never longer
    { Stretch s(g, kNear, 9, all); CHECK(s.stat().factor == 1.5f); for (int i = 0; i < 30; ++i) { floor(2); s.repair(c); } CHECK(s.stat().factor <= 1.5f && s.stat().factor > 1.499f && s.stat().seen > 1.9f); }
    {   // a person off the lower rim: the whole patch, not the person beside it, not things; the rim is where the lens ends
        static uint8_t part[kCells]; for (int i = 0; i < kCells; ++i) part[i] = i / 48 < 30; Stretch s(g, kNear, 1.1f, part); floor(1.1f);
        for (int i = 0; i < kCells; ++i) c.dist_conf[i] = part[i] ? 200 : 0;
        auto box = [&](int x0, int x1, int y0, int y1, Cls k) { for (int y = y0; y < y1; ++y) for (int x = x0; x < x1; ++x) c.cls[at(x, y)] = uint8_t(k); };
        box(2, 8, 5, 30, Cls::person); box(20, 24, 5, 29, Cls::person); box(40, 44, 5, 30, Cls::furniture); s.feet(c);
        CHECK(c.dist_conf[at(2, 5)] == 1 && c.dist_conf[at(7, 29)] == 1 && c.dist_conf[at(8, 29)] == 200 && c.dist_conf[at(21, 28)] == 200 && c.dist_conf[at(41, 29)] == 200 && c.dist_conf[at(3, 33)] == 0);
        c.dist_conf[at(21, 28)] = 200; c.cls[at(19, 29)] = uint8_t(Cls::person); s.feet(c); CHECK(c.dist_conf[at(23, 5)] == 1);
    }
    {   // no table: nothing is changed, but what the floor says is reported
        Stretch s(g, NearTable{}, 1.3f, all); floor(1.3f); const Cells was = c; for (int i = 0; i < 5; ++i) s.repair(c);
        CHECK(c.dist_m == was.dist_m && s.stat().factor == 1 && std::fabs(s.stat().seen - 1.3f) < .002f);
    }
    {   // the file
        const std::string f = std::string(std::getenv("TEST_TMPDIR") ? std::getenv("TEST_TMPDIR") : "/tmp") + "/near_test.txt"; std::string why;
        auto load = [&](const char* t) { std::ofstream(f) << t; return load_near(f, why); };
        NearTable t = load("# any\nstart 1 1.1 1.2 1.3 1.4 1.5\n\nthings 3 5 # m\npersons 1.5 2.5\n"); CHECK(t.on() && why.empty() && t.start[5] == 1.5f && t.start[1] == 1.1f && t.thing_none == 5 && t.person_full == 1.5f);
        for (const char* x : {"", "start 1 1 1 1 1 1\nthings 3 5\n", "start 1 1 1 1 1\nthings 3 5\npersons 1 2\n", "start 1 1 1 1 1 1 1\nthings 3 5\npersons 1 2\n", "start 1 1 1 1 1 1.6\nthings 3 5\npersons 1 2\n", "start 1 1 1 1 1 nan\nthings 3 5\npersons 1 2\n",
                              "start 1 1 1 1 1 1\nthings 5 3\npersons 1 2\n", "start 1 1 1 1 1 1\nthings 3 5\nthings 3 5\npersons 1 2\n", "start 1 1 1 1 1 1\nthings 3 5\npersons 1 2\nmore 1\n", "start 1 1 1 1 1 1\nthings 3 9\npersons 1 2\n"}) { t = load(x); CHECK(!t.on() && !why.empty() && t.start[5] == 1); }
        std::remove(f.c_str()); t = load_near(f, why); CHECK(!t.on() && why.find("not there") != std::string::npos);
    }
    std::printf(bad ? "%d failed\n" : "stretch: all passed\n", bad); return bad != 0;
}
