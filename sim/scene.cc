#include "sim/scene.hh"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "spr/spr_wire.hh"

namespace scene {

namespace wire = ::ara::spr::wire;

namespace {
constexpr uint32_t kSide = 160, kCells = kSide * kSide;
constexpr float kRes = 0.10f, kOrigin = -0.5f * 160 * 0.10f + 0.5f * 0.10f;
// observed, class, class_conf, height_band, elevation, elevation_conf, step, points
constexpr uint32_t kIds[] = {1, 2, 3, 4, 5, 6, 9, 14};
constexpr uint32_t kN = sizeof kIds / sizeof *kIds;

// Does the cell (centre x, y in the map frame, turned by heading) touch the box? Separating axes of two rectangles.
bool touches(const Box& b, double x, double y, double c, double s) {
    const double h = kRes / 2, r = h * (std::fabs(c) + std::fabs(s));                    // the cell's extent on map axes
    const double cx = (b[0] + b[2]) / 2 - x, cy = (b[1] + b[3]) / 2 - y, hx = (b[2] - b[0]) / 2, hy = (b[3] - b[1]) / 2;
    return std::fabs(cx) <= hx + r && std::fabs(cy) <= hy + r &&
           std::fabs(cx * c + cy * s) <= h + hx * std::fabs(c) + hy * std::fabs(s) &&
           std::fabs(-cx * s + cy * c) <= h + hx * std::fabs(s) + hy * std::fabs(c);
}
}  // namespace

bool parse(const std::string& text, std::vector<Box>& out) {
    std::vector<Box> v;
    for (size_t p = 0; p < text.size();) {
        const size_t e = std::min(text.find(';', p), text.size());
        const std::string item = text.substr(p, e - p);
        double a[4]; int n = 0;
        if (std::sscanf(item.c_str(), "%lf,%lf,%lf,%lf%n", &a[0], &a[1], &a[2], &a[3], &n) != 4 || size_t(n) != item.size()) return false;
        for (double x : a) if (!std::isfinite(x)) return false;
        v.push_back({std::min(a[0], a[2]), std::min(a[1], a[3]), std::max(a[0], a[2]), std::max(a[1], a[3])});
        p = e + 1;
    }
    out = std::move(v);
    return true;
}

uint32_t chunk_bytes() {
    uint32_t n = wire::table_bytes(kN);
    for (uint32_t id : kIds) n = wire::align_up(n + kCells * wire::dtype_size(wire::layer_def(id)->dtype));
    return n;
}

void render(const std::vector<Box>& boxes, const Pose& pose, double range_m, uint64_t seq, uint64_t stamp_ns,
            uint64_t pub_ns, uint8_t* chunk, system_spr_SprFrameHeader& h) {
    const uint32_t total = chunk_bytes();
    std::memset(chunk, 0, total);
    h = system_spr_SprFrameHeader{};
    auto* ch = reinterpret_cast<wire::SprChunkHeader*>(chunk);
    ch->magic = wire::kMagic; ch->version = wire::kVersion; ch->seq = seq; ch->stamp_ns = stamp_ns; ch->pub_ns = pub_ns;
    ch->profile = system_spr_SprProfile_SprProfile_WC; ch->width = ch->height = kSide; ch->resolution_m = kRes;
    ch->origin_x_m = ch->origin_y_m = kOrigin; ch->n_layers = kN; ch->total_bytes = total;
    h.version = wire::kVersion; h.seq = seq; h.stamp_ns = stamp_ns; h.pub_ns = pub_ns; h.capture_wall_ns = stamp_ns;
    h.source = system_spr_SprSource_SprSource_SIM_TRUTH; h.profile = system_spr_SprProfile_SprProfile_WC;
    h.has_grid = true; h.grid.resolution_m = kRes; h.grid.width = h.grid.height = kSide;
    h.grid.origin_x_m = h.grid.origin_y_m = kOrigin; h.layers_count = kN; h.chunk_bytes = total;
    auto* tab = reinterpret_cast<wire::SprChunkLayer*>(ch + 1);
    uint8_t* p[kN];
    uint32_t off = wire::table_bytes(kN);
    for (uint32_t j = 0; j < kN; ++j) {
        const auto* d = wire::layer_def(kIds[j]);
        const uint32_t bytes = kCells * wire::dtype_size(d->dtype);
        tab[j] = {uint16_t(d->layer), uint16_t(d->dtype), d->unknown, off, bytes};
        auto& L = h.layers[j];
        L.layer = static_cast<system_spr_SprLayer>(d->layer); L.dtype = static_cast<system_spr_SprDtype>(d->dtype);
        L.scale = d->scale; L.offset = d->offset; L.unknown = d->unknown; L.offset_bytes = off; L.size_bytes = bytes;
        p[j] = chunk + off;
        off = wire::align_up(off + bytes);
    }
    const double c = std::cos(pose.heading), s = std::sin(pose.heading);
    for (uint32_t i = 0; i < kCells; ++i) {
        const double bx = kOrigin + (i % kSide) * kRes, by = kOrigin + (i / kSide) * kRes;
        const bool seen = bx * bx + by * by <= range_m * range_m;
        const double mx = pose.x + bx * c - by * s, my = pose.y + bx * s + by * c;
        const bool hit = seen && std::any_of(boxes.begin(), boxes.end(), [&](const Box& b) { return touches(b, mx, my, c, s); });
        const bool floor = seen && !hit;
        p[0][i] = seen ? 0 : 255;
        p[1][i] = hit ? 13 : floor ? 1 : 0;              // OTHER_OBSTACLE | FLOOR
        p[2][i] = seen ? 255 : 0;
        p[3][i] = hit ? 1 | 2 | 4 : floor ? 1 : 0;       // the bands: ground, and what a body meets
        const int16_t elevation = floor ? 0 : -32768;    // the ground under a box is not stated
        std::memcpy(p[4] + 2 * i, &elevation, 2);
        p[5][i] = floor ? 255 : 0;
        p[6][i] = floor ? 0 : uint8_t(int8_t(-128));
        p[7][i] = seen ? 1 : 0;
    }
}

}  // namespace scene
