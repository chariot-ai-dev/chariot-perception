// view_maker.hh: one view from a camera's picture as it came (NV12 or planar YUV, full lens), straight into the
// network's input: rectified, RGB, normalised, planar float. Runs on the A72 (the board's rectifier finishes no job on
// our firmware). No allocation after the first picture of a stream.
#pragma once
#include <cstdint>
#include <vector>

#include "calib/fisheye.hh"
#include "calib/remap_lut.hh"
#include "meteor/net_out.hh"

namespace meteor {

constexpr size_t kInputFloats = 3 * 384 * 288;      // of one view

class ViewMaker {
public:
    // max_theta_deg: how far off its axis the lens is measured. What lies beyond is not trusted and counts as not seen.
    ViewMaker(const cam::Fisheye& lens, const cam::PinholeView& view, double max_theta_deg);
    // false: the lens table does not fit this picture; `out` is untouched then
    bool make(const cam::Frame& f, float* out);
    const uint8_t* seen() const { return seen_.data(); }   // per cell, 1: at least half of it is picture from the trusted part of the lens
    int cells_seen() const;
private:
    cam::Remap geo_; cam::RemapLut lut_; std::vector<uint8_t> rgb_, seen_;
};

void rgb_to_input(const uint8_t* rgb, size_t pixels, float* out);          // NEON on aarch64
void rgb_to_input_scalar(const uint8_t* rgb, size_t pixels, float* out);   // the reference

}  // namespace meteor
