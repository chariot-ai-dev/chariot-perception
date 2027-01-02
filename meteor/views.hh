// views.hh: which views the network looks at. A view = a camera, a direction in base_link, a half opening angle.
// Views 0..3 look along the four lenses, in every call (table A). Views 4 and 5 are turned inside the front lenses to
// the chair's left and right; they take turns in the one extra slot (CH-DES-008). The rear lenses give none: the rider
// hides them.
#pragma once
#include <array>
#include <cmath>
#include <vector>

#include "calib/fisheye.hh"
#include "calib/rig.hh"
#include "meteor/net_out.hh"

namespace meteor {

constexpr int kStraight = 4;          // views in the first call
constexpr int kViews = 6;
constexpr int kSideLeft = 4, kSideRight = 5;

struct ViewDef { uint8_t camera = 0; double yaw_deg = 0, pitch_deg = 0, roll_deg = 0, half_fov_deg = cam::kViewHfovDeg / 2; };
using ViewTable = std::array<ViewDef, kViews>;

inline ViewTable view_table(const cam::Rig& rig, double side_yaw_deg = 70) {
    ViewTable t;
    for (int k = 0; k < kStraight; ++k) { const auto& p = rig.cameras.at(size_t(k)).pose; t[size_t(k)] = {uint8_t(k), p.yaw_deg, p.pitch_deg, p.roll_deg}; }
    t[kSideLeft] = {0, side_yaw_deg, t[0].pitch_deg, 0};
    t[kSideRight] = {1, -side_yaw_deg, t[1].pitch_deg, 0};
    return t;
}

// the pinhole of a view and its turn against the lens
inline cam::PinholeView pinhole(const ViewDef& v, const cam::RigPose& lens) {
    auto p = cam::PinholeView::centred(cam::kViewW, cam::kViewH, 2 * v.half_fov_deg * M_PI / 180);
    const cam::M3 a = cam::rig_axes({0, 0, 0, v.yaw_deg, v.pitch_deg, v.roll_deg}), b = cam::rig_axes(lens);   // base <- view, base <- camera
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) { p.R[3 * i + j] = 0; for (int k = 0; k < 3; ++k) p.R[3 * i + j] += a[size_t(3 * k + i)] * b[size_t(3 * k + j)]; }
    return p;
}

// everything of a NetView that does not change from picture to picture
inline NetView geometry(uint32_t number, const ViewDef& v, const cam::RigPose& lens) {
    NetView n; const double r = M_PI / 180, f = (kCellsW / 2.0) / std::tan(v.half_fov_deg * r);
    n.view = number; n.camera = v.camera; n.cam_x = float(lens.x); n.cam_y = float(lens.y); n.cam_z = float(lens.z);
    n.yaw = float(v.yaw_deg * r); n.pitch = float(v.pitch_deg * r); n.roll = float(v.roll_deg * r);
    n.fx = n.fy = float(f); n.cx = kCellsW / 2.f; n.cy = kCellsH / 2.f; n.w = kCellsW; n.h = kCellsH;
    return n;
}

}  // namespace meteor
