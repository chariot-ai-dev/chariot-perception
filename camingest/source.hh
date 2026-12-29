// source.hh: one camera's stream -> decoded frames with stamps (libavformat, libavcodec).
// Low latency: RTSP over TCP, no input buffering, frames decoded as they arrive (no reordering: camera
// sub-streams have no B-frames). Software decoding only. A frame the decoder had to conceal errors in is dropped.
// Stamps: capture = the camera's RTCP sender-report clock mapped through the RTP timestamp (when the camera sends
// RTCP with NTP time), else the receive time; both are kept.
#pragma once
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "calib/frame.hh"

namespace cam {

struct SourceStats {
    uint64_t frames = 0, packets = 0, decode_errors = 0, opens = 0, stalls = 0;
    double cpu_read_s = 0, cpu_decode_s = 0, cpu_convert_s = 0;    // cumulative CPU per stage
    uint64_t skipped_to_key = 0;      // packets dropped after an open until the first keyframe
    uint64_t stamps_rejected = 0;     // camera (RTCP / WCR1) stamps implausible against our clock: receive time used
    uint64_t skipped_backlog = 0;     // complete frames skipped because a newer one was already queued (raw UDP)
    std::string decoder;              // "h264", "hevc", "mjpeg" or "raw"
    int w = 0, h = 0;
    double fps_nominal = 0;
};

// Any camera transport: run() delivers frames until stop(); the stamp travels with each frame.
class FrameSource {
public:
    virtual ~FrameSource() = default;
    virtual void run(const std::function<void(const Frame&)>& on_frame, const std::function<void(bool)>& on_stall) = 0;
    virtual void stop() = 0;
    virtual SourceStats stats() const = 0;
    virtual std::string last_error() const = 0;
};

// The source for a URL. THIS BUILD OPENS rawudp:// ONLY; any other URL gives a source that stays stalled and says why.
//   rtsp://...                         RTSP over TCP (H.264 / H.265 / MJPEG)
//   http://... | file path (mjpeg/mkv) anything libavformat opens (an MJPEG HTTP stream, a recording)
//   rawudp://[bind_ip]:port            uncompressed NV12 frames over UDP with the capture stamp (raw_udp.hh)
std::unique_ptr<FrameSource> make_source(const std::string& url, int stall_ms = 200, int threads = 1);

// The URL without its user name and password: what a log or a status message may show.
std::string redact_url(const std::string& url);

// libavformat + libavcodec: RTSP, HTTP MJPEG, files. Declared, not built (rtsp_source.cc).
class RtspSource : public FrameSource {
public:
    struct Options {
        std::string url;
        int timeout_ms = 2000;          // open / read timeout
        int stall_ms = 200;             // no frame for this long: on_stall (the SPR sector = unobserved)
        int threads = 1;                // decoder slice threads (1: lowest latency; frame threads never)
        bool realtime = false;          // a FILE source is paced at its frame rate (as a live camera)
    };
    explicit RtspSource(Options o);
    ~RtspSource();
    // Runs until stop() (on the caller's thread): opens, reads, decodes, calls on_frame; reconnects after
    // errors (after 1 s when the session gave no frame), calls on_stall(true/false) when frames stop / resume.
    void run(const std::function<void(const Frame&)>& on_frame, const std::function<void(bool)>& on_stall = {}) override;
    void stop() override;
    SourceStats stats() const override;
    std::string last_error() const override;
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

uint64_t realtime_ns();
double thread_cpu_ms();                 // CLOCK_THREAD_CPUTIME_ID

}  // namespace cam
