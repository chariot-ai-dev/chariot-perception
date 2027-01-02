// raw_udp.hh: uncompressed frames over UDP with the capture stamp per frame ("WCR1"), for a camera firmware
// (OpenIPC) that sends network-sized frames without an encoder: no decode cost and no codec latency.
//
// Wire, little endian, one datagram = header (40 B) + payload (<= 1400 B: one Ethernet frame):
//   u32 magic 'WCR1' (0x31524357) | u16 version 1 | u16 header_len 40 | u32 frame_seq | u64 capture_ns
//   (the sender's CLOCK_REALTIME at exposure, synchronised by PTP / chrony) | u16 width | u16 height |
//   u16 format (1 NV12, 2 RGB24) | u16 chunk | u16 chunks | u16 cam_id | u32 offset | u32 frame_bytes
// A frame is complete when all its chunks arrived; a newer frame_seq drops an incomplete older frame.
// Every field must be exactly consistent (frame_bytes = the format's size for width x height, offset = chunk *
// 1400, the payload length exact): anything else is dropped. NV12 384x288 = 165,888 B = 119 datagrams per frame: 33 Mbit/s per camera at 25 fps (fits a 100 Mbit
// camera port; the board's port must be gigabit for 4 cameras).
#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "camingest/source.hh"

namespace cam {

constexpr uint32_t kRawMagic = 0x31524357;        // "WCR1"
constexpr size_t kRawHeader = 40, kRawPayload = 1400;
enum RawFormat : uint16_t { RAW_NV12 = 1, RAW_RGB24 = 2 };

struct RawHeader {
    uint32_t frame_seq = 0; uint64_t capture_ns = 0;
    uint16_t width = 0, height = 0, format = RAW_NV12, chunk = 0, chunks = 0, cam_id = 0;
    uint32_t offset = 0, frame_bytes = 0;
};
void raw_pack(const RawHeader& h, uint8_t* out40);
bool raw_unpack(const uint8_t* in, size_t n, RawHeader* h);   // false: not a WCR1 v1 header

// Splits one frame into datagrams (the sender side: tools, tests, and the firmware's reference).
std::vector<std::vector<uint8_t>> raw_packetize(uint32_t seq, uint64_t capture_ns, uint16_t w, uint16_t h,
                                                RawFormat fmt, uint16_t cam_id, const uint8_t* data, size_t bytes);
size_t raw_frame_bytes(uint16_t w, uint16_t h, RawFormat fmt);
void nv12_to_rgb24(const uint8_t* nv12, int w, int h, uint8_t* rgb);    // BT.601 limited range

// Reassembly (no I/O: unit-testable). push() returns true when a frame completed (then frame() holds it).
class RawAssembler {
public:
    bool push(const uint8_t* dgram, size_t n);
    const RawHeader& header() const { return hdr_; }
    const std::vector<uint8_t>& data() const { return done_; }
    uint64_t complete() const { return complete_; }
    uint64_t incomplete() const { return incomplete_; }   // frames dropped with chunks missing
    uint64_t bad() const { return bad_; }                 // datagrams that are not WCR1 or not exactly consistent
    uint64_t late() const { return late_; }               // stragglers / duplicates of delivered or older frames
    uint64_t restarts() const { return restarts_; }       // the sender's frame_seq jumped back (it restarted)
private:
    RawHeader cur_{}, hdr_{};
    bool have_ = false;
    std::vector<uint8_t> buf_, done_, got_;
    uint32_t got_count_ = 0;
    bool have_done_ = false; uint32_t last_done_ = 0;
    uint64_t complete_ = 0, incomplete_ = 0, bad_ = 0, late_ = 0, restarts_ = 0;
};

std::unique_ptr<FrameSource> make_raw_udp_source(const std::string& url, int stall_ms, Clocks (*now)() = clocks);      // now: for tests

}  // namespace cam
