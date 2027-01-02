// The rays of net_out.hh against the rig's axes, and what ok() refuses.
#include "meteor/net_out.hh"

#include <cstdio>
#include <limits>

#include "calib/rig.hh"

static int bad = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAILED line %d: %s\n", __LINE__, #c); ++bad; } } while (0)

int main() {
    meteor::NetView n;
    CHECK(!n.ok());
    uint8_t b[1] = {}; float d[1] = {};
    n.t_ns = 1; n.w = 48; n.h = 36; n.cam_z = 0.7f; n.fx = n.fy = 20; n.cx = 24; n.cy = 18;
    n.cls = n.cls_conf = n.use = n.use_conf = n.dist_conf = b; n.dist_m = d;
    CHECK(n.ok());
    { auto m = n; m.t_ns = 0; CHECK(!m.ok()); }
    { auto m = n; m.yaw = std::numeric_limits<float>::quiet_NaN(); CHECK(!m.ok()); }
    { auto m = n; m.camera = 4; CHECK(!m.ok()); }
    { auto m = n; m.cam_z = 0; CHECK(!m.ok()); }
    { auto m = n; m.dist_m = nullptr; CHECK(!m.ok()); }
    for (double yaw : {0., 25., -25., 140., -140., 70.})
        for (double pitch : {0., -15., 10.})
            for (double roll : {0., 5., -20.}) {
                n.yaw = float(yaw * M_PI / 180); n.pitch = float(pitch * M_PI / 180); n.roll = float(roll * M_PI / 180);
                const auto R = cam::rig_axes({0, 0, 1, yaw, pitch, roll});
                for (double u : {0.5, 24., 47.5}) for (double v : {0.5, 18., 35.5}) {
                    const double a = (u - 24) / 20, c = (v - 18) / 20, l = std::sqrt(1 + a * a + c * c);
                    const auto q = meteor::ray(n, u, v);
                    CHECK(std::fabs(q.x - (R[0] * a + R[1] * c + R[2]) / l) < 1e-5);
                    CHECK(std::fabs(q.y - (R[3] * a + R[4] * c + R[5]) / l) < 1e-5);
                    CHECK(std::fabs(q.z - (R[6] * a + R[7] * c + R[8]) / l) < 1e-5);
                }
            }
    // by hand: looking ahead, the left half of the picture is to the left (+y), the lower half goes down
    n.yaw = n.pitch = n.roll = 0;
    CHECK(meteor::ray(n, 0.5, 18).y > 0.5); CHECK(meteor::ray(n, 24, 35.5).z < -0.5); CHECK(meteor::ray(n, 24, 18).x > 0.999f);
    std::printf(bad ? "%d failed\n" : "net_out: all passed\n", bad);
    return bad != 0;
}
