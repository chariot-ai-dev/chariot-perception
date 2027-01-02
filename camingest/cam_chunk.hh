// cam_chunk.hh: the RDS chunk of a camera view: this header (64 B) + width * height * 3 (RGB24, packed).
// Streams cam0..cam3 = the views of fl, fr, rl, rr (384 x 288).
// Readers (SprMeteor, CamCheck) include it; the CamFrame header on TIPC carries the same seq and stamps.
#pragma once
#include <cstdint>

namespace ara::camingest {
struct CamChunkHeader {
    uint32_t magic;          // 'CAM1' = 0x314D4143
    uint16_t version;        // 2: the stamps are CLOCK_MONOTONIC (1: CLOCK_REALTIME)
    uint16_t cam;            // the camera the view was cut from
    uint64_t seq;
    uint64_t capture_ns;     // CLOCK_MONOTONIC of the exposure; 0: not known, the picture is invalid
    uint64_t recv_ns;
    uint64_t pub_ns;
    uint32_t width, height;
    uint32_t format;         // 2 = RGB24
    uint32_t stamp_sender;   // 1: capture_ns is known, from the camera's clock
    uint32_t pixel_bytes;
    uint32_t stream;         // = cam
};
static_assert(sizeof(CamChunkHeader) == 64, "the chunk header is 64 bytes");
constexpr uint32_t kCamMagic = 0x314D4143;
constexpr uint16_t kCamVersion = 2;
constexpr int kOutW = 384, kOutH = 288;
constexpr uint32_t kChunkBytes = sizeof(CamChunkHeader) + kOutW * kOutH * 3;
constexpr int kStreams = 4;
}  // namespace ara::camingest
