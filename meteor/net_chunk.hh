// net_chunk.hh: the views of one call as ONE block of bytes (an RDS chunk), for readers in other processes. Little
// endian, no pointers inside. Layout: NetChunkHeader | n x NetChunkView | n x planes; a view's planes are
// dist_m (float32), cls, cls_conf, use, use_conf, dist_conf (a byte each), w * h values each.
//   writer: pack(views, n, seq, now, to, capacity) -> bytes used, 0 = does not fit
//   reader: unpack(from, bytes, views) -> how many; the NetViews point INTO the block: keep it until they are used
#pragma once
#include <cstdint>
#include <cstring>
#include <initializer_list>

#include "meteor/net_out.hh"

namespace meteor {

constexpr uint32_t kNetMagic = 0x3154454E;        // 'NET1'
constexpr int kChunkViews = 4;

struct NetChunkHeader { uint32_t magic, version, seq, n; uint64_t pub_ns; uint32_t bytes, reserved; };     // pub_ns: CLOCK_MONOTONIC
struct NetChunkView {
    uint64_t t_ns; uint32_t view, seq, camera, sim_truth, w, h;
    float cam_x, cam_y, cam_z, yaw, pitch, roll, fx, fy, cx, cy; uint32_t planes, reserved;                 // planes: offset of dist_m from the block's start
};
static_assert(sizeof(NetChunkHeader) == 32 && sizeof(NetChunkView) == 80, "the layout is the contract");

constexpr size_t plane_bytes(size_t cells) { return (cells * 9 + 7) / 8 * 8; }
constexpr size_t kNetChunkMax = sizeof(NetChunkHeader) + kChunkViews * (sizeof(NetChunkView) + plane_bytes(kCells));

// Views that are not ok() are left out: a reader gets only what it may use, and misses the rest by its age.
inline size_t pack(const NetView* v, int n, uint32_t seq, uint64_t pub_ns, uint8_t* to, size_t cap) {
    uint32_t k = 0; for (int i = 0; i < n; ++i) k += v[i].ok();
    size_t at = sizeof(NetChunkHeader) + k * sizeof(NetChunkView), rec = sizeof(NetChunkHeader), need = at;
    for (int i = 0; i < n; ++i) if (v[i].ok()) need += plane_bytes(size_t(v[i].w) * v[i].h);
    if (k > uint32_t(kChunkViews) || need > cap) return 0;
    const NetChunkHeader h{kNetMagic, 1, seq, k, pub_ns, uint32_t(need), 0}; std::memcpy(to, &h, sizeof h);
    for (int i = 0; i < n; ++i) {
        const NetView& q = v[i]; if (!q.ok()) continue;
        const NetChunkView r{q.t_ns, q.view, q.seq, q.camera, q.sim_truth, q.w, q.h, q.cam_x, q.cam_y, q.cam_z, q.yaw, q.pitch, q.roll, q.fx, q.fy, q.cx, q.cy, uint32_t(at), 0};
        std::memcpy(to + rec, &r, sizeof r); rec += sizeof r;
        const size_t c = size_t(q.w) * q.h; uint8_t* p = to + at; std::memcpy(p, q.dist_m, 4 * c); p += 4 * c;
        for (const uint8_t* s : {q.cls, q.cls_conf, q.use, q.use_conf, q.dist_conf}) { std::memcpy(p, s, c); p += c; }
        at += plane_bytes(c);
    }
    return need;
}

// 0: nothing usable (another format, cut off, or no valid view in it). `from` must be aligned to 8 bytes.
inline int unpack(const uint8_t* from, size_t bytes, NetView (&out)[kChunkViews], NetChunkHeader* head = nullptr) {
    NetChunkHeader h; if (!from || reinterpret_cast<uintptr_t>(from) % 8 || bytes < sizeof h) return 0;
    std::memcpy(&h, from, sizeof h);
    if (h.magic != kNetMagic || h.version != 1 || h.n > uint32_t(kChunkViews) || h.bytes > bytes || sizeof h + h.n * sizeof(NetChunkView) > h.bytes) return 0;
    if (head) *head = h;
    int k = 0;
    for (uint32_t i = 0; i < h.n; ++i) {
        NetChunkView r; std::memcpy(&r, from + sizeof h + i * sizeof r, sizeof r);
        if (r.w > 1024 || r.h > 1024 || r.camera > 3 || r.planes % 8 || r.planes < sizeof h + h.n * sizeof r) continue;
        const size_t c = size_t(r.w) * r.h; if (r.planes > h.bytes || plane_bytes(c) > h.bytes - r.planes) continue;
        NetView q; q.t_ns = r.t_ns; q.view = r.view; q.seq = r.seq; q.camera = uint8_t(r.camera); q.sim_truth = r.sim_truth; q.w = uint16_t(r.w); q.h = uint16_t(r.h);
        q.cam_x = r.cam_x; q.cam_y = r.cam_y; q.cam_z = r.cam_z; q.yaw = r.yaw; q.pitch = r.pitch; q.roll = r.roll; q.fx = r.fx; q.fy = r.fy; q.cx = r.cx; q.cy = r.cy;
        const uint8_t* p = from + r.planes; q.dist_m = reinterpret_cast<const float*>(p); p += 4 * c;
        q.cls = p; q.cls_conf = p + c; q.use = p + 2 * c; q.use_conf = p + 3 * c; q.dist_conf = p + 4 * c;
        if (q.ok()) out[k++] = q;
    }
    return k;
}

}  // namespace meteor
