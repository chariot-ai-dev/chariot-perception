// rig.hh: the chair's four cameras, read from two files with two owners:
//   poses   the master's generated config/geometry/cameras/rig_poses.json (source: chariot-device). Never copied here.
//   lenses  a lens file of this repository (calib/lenses.json): the fisheye model per camera and how good it is.
// The cameras are always fl, fr, rl, rr, in this order: index 0..3 is the camera number everywhere, and the bit in the
// SPR layer CAMS.
#pragma once
#include <array>
#include <cmath>
#include <string>
#include <vector>

#include "calib/fisheye.hh"

namespace cam {

using M3 = std::array<double, 9>;   // row-major
using V3 = std::array<double, 3>;

constexpr int kCams = 4;
extern const char* const kCamNames[kCams];

// What the network's views look like: 384 x 288 pinhole, 100 deg across, along the optical axis.
constexpr int kViewW = 384, kViewH = 288;
constexpr double kViewHfovDeg = 100.0;

// Metres and degrees; x forward, y left as base_link, z above the GROUND (the poses file's base_footprint). Optical
// axis = (cos p cos y, cos p sin y, sin p); image right before roll = (sin y, -cos y, 0); roll turns right and down
// about the optical axis (positive: right toward down).
struct RigPose { double x = 0, y = 0, z = 0, yaw_deg = 0, pitch_deg = 0, roll_deg = 0; };

enum class LensOrigin : uint8_t {
    NOMINAL,       // no calibration: an ideal equidistant lens from the data sheet's field of view
    BORROWED,      // another camera's calibration: this one was never measured
    MEASURED,      // this camera's own calibration
};
const char* lens_origin_name(LensOrigin o);

struct RigCamera {
    std::string name;
    RigPose pose;
    Fisheye lens;                                  // w = 0: none in the lens file (NOMINAL)
    LensOrigin origin = LensOrigin::NOMINAL;
    bool provisional = true;                       // not accepted for the chair, whatever the origin
    double max_theta_deg = 0;                      // off-axis angle the calibration was measured to; 0 = unknown
};
struct Rig { std::vector<RigCamera> cameras; };    // always kCams

// base <- camera: columns = the camera's x right, y down, z forward in the base frame
M3 rig_axes(const RigPose& p);

// Both throw std::runtime_error with the reason: a file that is missing, malformed, or not these four cameras.
Rig load_poses(const std::string& poses_path);
void load_lenses(const std::string& lenses_path, Rig& rig);

}  // namespace cam
