// scene_test: the drawn frame passes the public packet check, and its cells are where the boxes are.
#include <cmath>
#include <cstdio>
#include <vector>

#include "sim/scene.hh"
#include "spr/spr_frame.hh"

static int fails = 0;
#define CHECK(c) do { if (!(c)) { ++fails; std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } } while (0)

namespace fr = ::ara::spr::frame;

struct Drawn {
    std::vector<uint64_t> mem;                            // aligned as a chunk
    system_spr_SprFrameHeader h{};
    fr::View v;
    std::string err;
    Drawn(const char* text, scene::Pose p, double range) : mem(scene::chunk_bytes() / 8 + 1) {
        std::vector<scene::Box> b;
        CHECK(scene::parse(text, b));
        auto* c = reinterpret_cast<uint8_t*>(mem.data());
        scene::render(b, p, range, 7, 1000, 2000, c, h);
        err = fr::check_frame(h, {{{c, scene::chunk_bytes(), nullptr}, 0, h.layers_count}}, &v);
        if (!err.empty()) std::printf("%s\n", err.c_str());
    }
    size_t at(double x, double y) const { return size_t(std::lround((y + 7.95) / 0.1)) * 160 + size_t(std::lround((x + 7.95) / 0.1)); }
    // what a map asks for before it clears floor
    bool floor(double x, double y) const {
        const size_t i = at(x, y);
        return v.at(1, i) == 0 && v.at(2, i) == 1 && v.at(3, i) > 0 && v.at(4, i) == 1 && v.at(14, i) >= 1;
    }
    bool obstacle(double x, double y) const { const size_t i = at(x, y); return v.at(1, i) == 0 && v.at(2, i) == 13 && (v.at(4, i) & 6) && v.at(14, i) >= 1; }
    bool unseen(double x, double y) const { const size_t i = at(x, y); return v.at(1, i) == 255 && v.at(2, i) == 0 && v.at(14, i) == 0; }
};

int main() {
    std::vector<scene::Box> b;
    for (const char* bad : {"1,2,3", "1,2,3,x", "1,2,3,4,5", "nan,0,1,1", ";", "1,2,3,4 "}) CHECK(!scene::parse(bad, b));
    CHECK(scene::parse("", b) && b.empty());
    CHECK(scene::parse("3,1,2,-1;0,0,1,1", b) && b.size() == 2 && b[0][0] == 2 && b[0][1] == -1);

    {   // the chair at the origin, a box 2 to 3 m ahead
        Drawn d("2,-0.5,3,0.5", {}, 6);
        CHECK(d.err.empty()); CHECK(d.h.source == system_spr_SprSource_SprSource_SIM_TRUTH);
        CHECK(d.obstacle(2.45, 0.05)); CHECK(d.floor(1.55, 0.05)); CHECK(d.floor(2.45, 0.95)); CHECK(d.unseen(6.45, 0.05));
    }
    {   // turned left by 90 degrees at (10, 5): the box north of the chair is ahead of it
        Drawn d("9.5,7,10.5,8", {10, 5, M_PI / 2}, 6);
        CHECK(d.err.empty()); CHECK(d.obstacle(2.45, 0.05)); CHECK(d.floor(-2.45, 0.05)); CHECK(d.floor(0.05, 2.45));
    }
    {   // a post thinner than a cell, between cell centres, at an angle: not lost
        Drawn d("2.0,0.0,2.001,0.001", {0, 0, 0.3}, 6);
        int n = 0;
        for (size_t i = 0; i < 25600; ++i) n += d.v.at(2, i) == 13;
        CHECK(d.err.empty()); CHECK(n >= 1 && n <= 4);
    }
    std::printf("%s\n", fails ? "FAIL scene_test" : "ok scene_test");
    return fails ? 1 : 0;
}
