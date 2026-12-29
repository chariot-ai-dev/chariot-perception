// rig_test: the poses file, the lens file, and what the provisional lens gives for the network's view.
//   rig_test POSES.json LENSES.json      (POSES may be the master's generated file)
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <stdexcept>
#include <string>

#include "calib/rig.hh"

static int fails = 0;
#define CHECK(c) do { if (!(c)) { ++fails; std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } } while (0)

static std::string tmp(const std::string& s) {
    static int n = 0;
    const char* d = std::getenv("TEST_TMPDIR");
    const std::string p = std::string(d ? d : ".") + "/rig" + std::to_string(n++) + ".json";
    std::ofstream(p) << s;
    return p;
}
static bool refused(const std::function<void()>& f) {
    try { f(); } catch (const std::runtime_error& e) { std::printf("refused: %s\n", e.what()); return true; }
    return false;
}
static std::string slurp(const std::string& p) { std::ifstream in(p); return {std::istreambuf_iterator<char>(in), {}}; }
static std::string with(std::string s, const std::string& a, const std::string& b) {
    const auto i = s.find(a);
    if (i == std::string::npos) { ++fails; std::printf("FAIL nothing to replace: %s\n", a.c_str()); return s; }
    return s.replace(i, a.size(), b);
}

int main(int argc, char** argv) {
    if (argc != 3) { std::printf("usage: rig_test POSES.json LENSES.json\n"); return 2; }
    cam::Rig rig = cam::load_poses(argv[1]);
    CHECK(rig.cameras.size() == 4);
    for (const auto& c : rig.cameras) { CHECK(c.origin == cam::LensOrigin::NOMINAL); CHECK(c.lens.w == 0); }
    cam::load_lenses(argv[2], rig);

    // the axes: orthonormal, right-handed; the front cameras look forward and down, the left ones to the left
    for (int k = 0; k < 4; ++k) {
        const auto R = cam::rig_axes(rig.cameras[size_t(k)].pose);
        for (int a = 0; a < 3; ++a) for (int b = 0; b < 3; ++b) {
            double d = 0; for (int r = 0; r < 3; ++r) d += R[size_t(3 * r + a)] * R[size_t(3 * r + b)];
            CHECK(std::fabs(d - (a == b)) < 1e-12);
        }
        const double det = R[0] * (R[4] * R[8] - R[5] * R[7]) - R[1] * (R[3] * R[8] - R[5] * R[6]) + R[2] * (R[3] * R[7] - R[4] * R[6]);
        CHECK(std::fabs(det - 1) < 1e-12);
        CHECK((R[2] > 0) == (k < 2));                 // z forward, x component
        CHECK((R[5] > 0) == (k % 2 == 0));            // y component: fl and rl look left
        CHECK(R[8] < 0);                              // down
        CHECK(R[7] < 0);                              // image down points down
    }

    // the lens file says what it is: one measured, three borrowed, all provisional
    CHECK(rig.cameras[0].origin == cam::LensOrigin::MEASURED);
    for (int k = 1; k < 4; ++k) CHECK(rig.cameras[size_t(k)].origin == cam::LensOrigin::BORROWED);
    for (const auto& c : rig.cameras) {
        CHECK(c.provisional);
        // every pixel of the network's view lies on the sensor, inside the angle the calibration was measured to, and
        // the model does not fold back there
        const auto pv = cam::PinholeView::centred(cam::kViewW, cam::kViewH, cam::kViewHfovDeg * M_PI / 180);
        CHECK(cam::Remap(c.lens, pv).outside() == 0);
        const double corner = std::atan(std::hypot(pv.cx / pv.fx, pv.cy / pv.fy)) * 180 / M_PI;
        CHECK(corner < c.max_theta_deg);
        double last = -1;
        for (double t = 0; t <= corner; t += 0.1) {
            double u = 0, v = 0; const double a = t * M_PI / 180;
            CHECK(c.lens.project(std::sin(a), 0, std::cos(a), &u, &v));
            CHECK(u > last); last = u;
        }
        if (&c == &rig.cameras[0]) std::printf("view corner %.1f deg off axis, calibrated to %.1f deg\n", corner, c.max_theta_deg);
    }

    // files that must not pass
    const std::string P = slurp(argv[1]), L = slurp(argv[2]);
    CHECK(refused([] { cam::load_poses("/nonexistent"); }));
    CHECK(refused([] { cam::load_poses(tmp("{")); }));
    CHECK(refused([] { cam::load_poses(tmp("[]")); }));
    CHECK(refused([] { cam::load_poses(tmp(R"({"cameras": []})")); }));
    CHECK(refused([&] { cam::load_poses(tmp(with(P, "\"fr\"", "\"rl\""))); }));      // another order
    CHECK(refused([&] { cam::load_poses(tmp(with(P, "\"pitch_deg\"", "\"pitch\""))); }));
    const cam::Rig before = rig;
    for (const auto& bad : {with(L, "\"k3\"", "\"K3\""), with(L, "280.775361906969", "0"), with(L, "\"rr\": {\"lens\": \"unit1", "\"rr\": {\"lens\": \"unit9"),
                            with(L, "\"rr\"", "\"xx\""), with(L, "\"measured\": true", "\"measured\": 1"), with(L, "\"provisional\": true,", "")})
        CHECK(refused([&] { cam::load_lenses(tmp(bad), rig); }));
    CHECK(rig.cameras[3].lens.fx == before.cameras[3].lens.fx);        // a refused file changes nothing
    std::printf("%s\n", fails ? "FAIL rig_test" : "ok rig_test");
    return fails ? 1 : 0;
}
