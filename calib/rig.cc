#include "calib/rig.hh"

#include <fstream>
#include <stdexcept>

#include <nlohmann/json.hpp>

namespace cam {

const char* const kCamNames[kCams] = {"fl", "fr", "rl", "rr"};

const char* lens_origin_name(LensOrigin o) {
    switch (o) {
        case LensOrigin::MEASURED: return "measured";
        case LensOrigin::BORROWED: return "borrowed";
        default: return "nominal";
    }
}

namespace {
V3 cross(const V3& a, const V3& b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }

[[noreturn]] void fail(const std::string& path, const std::string& what) { throw std::runtime_error(path + ": " + what); }

nlohmann::json read(const std::string& path) {
    std::ifstream in(path);
    if (!in) fail(path, "cannot open");
    try { return nlohmann::json::parse(in); } catch (const std::exception& e) { fail(path, e.what()); }
}

double number(const std::string& path, const nlohmann::json& j, const char* key) {
    if (!j.is_object() || !j.contains(key) || !j[key].is_number()) fail(path, std::string("no number '") + key + "'");
    const double v = j[key];
    if (!std::isfinite(v)) fail(path, std::string("'") + key + "' is not finite");
    return v;
}

std::string text(const std::string& path, const nlohmann::json& j, const char* key) {
    if (!j.is_object() || !j.contains(key) || !j[key].is_string()) fail(path, std::string("no string '") + key + "'");
    return j[key];
}

bool flag(const std::string& path, const nlohmann::json& j, const char* key) {
    if (!j.is_object() || !j.contains(key) || !j[key].is_boolean()) fail(path, std::string("no true/false '") + key + "'");
    return j[key];
}
}  // namespace

M3 rig_axes(const RigPose& p) {
    const double y = p.yaw_deg * M_PI / 180, pi = p.pitch_deg * M_PI / 180, r = p.roll_deg * M_PI / 180;
    const V3 f{std::cos(pi) * std::cos(y), std::cos(pi) * std::sin(y), std::sin(pi)};
    const V3 rt0{std::sin(y), -std::cos(y), 0}, dn0 = cross(f, rt0);
    const V3 rt{std::cos(r) * rt0[0] + std::sin(r) * dn0[0], std::cos(r) * rt0[1] + std::sin(r) * dn0[1], std::cos(r) * rt0[2] + std::sin(r) * dn0[2]};
    const V3 dn{-std::sin(r) * rt0[0] + std::cos(r) * dn0[0], -std::sin(r) * rt0[1] + std::cos(r) * dn0[1], -std::sin(r) * rt0[2] + std::cos(r) * dn0[2]};
    return {rt[0], dn[0], f[0], rt[1], dn[1], f[1], rt[2], dn[2], f[2]};
}

Rig load_poses(const std::string& path) {
    const auto j = read(path);
    if (!j.is_object() || !j.contains("cameras") || !j["cameras"].is_array()) fail(path, "no cameras[]");
    if (j["cameras"].size() != size_t(kCams)) fail(path, "not four cameras");
    Rig rig;
    for (int k = 0; k < kCams; ++k) {
        const auto& c = j["cameras"][size_t(k)];
        RigCamera rc;
        rc.name = text(path, c, "name");
        if (rc.name != kCamNames[k]) fail(path, "camera " + std::to_string(k) + " is '" + rc.name + "', not " + kCamNames[k]);
        if (!c.contains("pose")) fail(path, rc.name + " without a pose");
        const auto& p = c["pose"];
        rc.pose = {number(path, p, "x"), number(path, p, "y"), number(path, p, "z"),
                   number(path, p, "yaw_deg"), number(path, p, "pitch_deg"), number(path, p, "roll_deg")};
        if (!(rc.pose.z > 0)) fail(path, rc.name + " is not above the ground");
        rig.cameras.push_back(rc);
    }
    return rig;
}

void load_lenses(const std::string& path, Rig& rig) {
    const auto j = read(path);
    if (!j.is_object() || !j.contains("lenses") || !j["lenses"].is_object()) fail(path, "no lenses{}");
    if (!j.contains("cameras") || !j["cameras"].is_object()) fail(path, "no cameras{}");
    Rig out = rig;
    for (auto& rc : out.cameras) {
        if (!j["cameras"].contains(rc.name)) fail(path, "no entry for camera " + rc.name);
        const auto& c = j["cameras"][rc.name];
        const std::string id = text(path, c, "lens");
        if (!j["lenses"].contains(id)) fail(path, "camera " + rc.name + ": no lens '" + id + "'");
        const auto& l = j["lenses"][id];
        Fisheye f;
        f.w = int(number(path, l, "width")); f.h = int(number(path, l, "height"));
        f.fx = number(path, l, "fx"); f.fy = number(path, l, "fy"); f.cx = number(path, l, "cx"); f.cy = number(path, l, "cy");
        f.k1 = number(path, l, "k1"); f.k2 = number(path, l, "k2"); f.k3 = number(path, l, "k3"); f.k4 = number(path, l, "k4");
        if (f.w < 2 || f.h < 2 || !(f.fx > 0) || !(f.fy > 0)) fail(path, "lens '" + id + "': bad intrinsics");
        rc.lens = f;
        rc.origin = flag(path, c, "measured") ? LensOrigin::MEASURED : LensOrigin::BORROWED;
        rc.provisional = flag(path, l, "provisional");
        rc.max_theta_deg = number(path, l, "max_theta_deg");
    }
    rig = out;
}

}  // namespace cam
