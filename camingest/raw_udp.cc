#include "camingest/raw_udp.hh"

#include "camingest/mono_clock.hh"

#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/uio.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <thread>

namespace cam {

namespace {
template <class T> void put(uint8_t*& p, T v) { std::memcpy(p, &v, sizeof v); p += sizeof v; }
template <class T> T get(const uint8_t*& p) { T v; std::memcpy(&v, p, sizeof v); p += sizeof v; return v; }
uint64_t mono_ms() {
    using namespace std::chrono;
    return duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}
uint8_t clamp8(int v) { return uint8_t(v < 0 ? 0 : v > 255 ? 255 : v); }
}  // namespace

void raw_pack(const RawHeader& h, uint8_t* o) {
    uint8_t* p = o;
    put<uint32_t>(p, kRawMagic); put<uint16_t>(p, 1); put<uint16_t>(p, uint16_t(kRawHeader));
    put(p, h.frame_seq); put(p, h.capture_ns); put(p, h.width); put(p, h.height); put(p, h.format);
    put(p, h.chunk); put(p, h.chunks); put(p, h.cam_id); put(p, h.offset); put(p, h.frame_bytes);
}

bool raw_unpack(const uint8_t* in, size_t n, RawHeader* h) {
    if (n < kRawHeader) return false;
    const uint8_t* p = in;
    if (get<uint32_t>(p) != kRawMagic || get<uint16_t>(p) != 1 || get<uint16_t>(p) != kRawHeader) return false;
    h->frame_seq = get<uint32_t>(p); h->capture_ns = get<uint64_t>(p); h->width = get<uint16_t>(p);
    h->height = get<uint16_t>(p); h->format = get<uint16_t>(p); h->chunk = get<uint16_t>(p);
    h->chunks = get<uint16_t>(p); h->cam_id = get<uint16_t>(p); h->offset = get<uint32_t>(p);
    h->frame_bytes = get<uint32_t>(p);
    return true;
}

size_t raw_frame_bytes(uint16_t w, uint16_t h, RawFormat fmt) {
    // NV12: the luma plane + ceil(h/2) rows of 2 * ceil(w/2) interleaved chroma bytes
    return fmt == RAW_NV12 ? size_t(w) * h + 2 * size_t((w + 1) / 2) * size_t((h + 1) / 2) : size_t(w) * h * 3;
}

std::vector<std::vector<uint8_t>> raw_packetize(uint32_t seq, uint64_t capture_ns, uint16_t w, uint16_t h,
                                                RawFormat fmt, uint16_t cam_id, const uint8_t* data, size_t bytes) {
    std::vector<std::vector<uint8_t>> out;
    const uint16_t chunks = uint16_t((bytes + kRawPayload - 1) / kRawPayload);
    for (uint16_t c = 0; c < chunks; ++c) {
        const size_t off = size_t(c) * kRawPayload, len = std::min(kRawPayload, bytes - off);
        RawHeader hd; hd.frame_seq = seq; hd.capture_ns = capture_ns; hd.width = w; hd.height = h; hd.format = fmt;
        hd.chunk = c; hd.chunks = chunks; hd.cam_id = cam_id; hd.offset = uint32_t(off); hd.frame_bytes = uint32_t(bytes);
        std::vector<uint8_t> d(kRawHeader + len);
        raw_pack(hd, d.data()); std::memcpy(d.data() + kRawHeader, data + off, len);
        out.push_back(std::move(d));
    }
    return out;
}

void nv12_to_rgb24(const uint8_t* nv12, int w, int h, uint8_t* rgb) {
    const uint8_t* uv = nv12 + size_t(w) * h;
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            const int Y = (nv12[size_t(y) * w + x] - 16) * 298;
            const uint8_t* c = uv + size_t(y / 2) * w + (x & ~1);
            const int U = c[0] - 128, V = c[1] - 128;
            uint8_t* o = rgb + (size_t(y) * w + x) * 3;
            o[0] = clamp8((Y + 409 * V + 128) >> 8);
            o[1] = clamp8((Y - 100 * U - 208 * V + 128) >> 8);
            o[2] = clamp8((Y + 516 * U + 128) >> 8);
        }
}

bool RawAssembler::push(const uint8_t* d, size_t n) {
    RawHeader h;
    if (!raw_unpack(d, n, &h)) { ++bad_; return false; }
    const size_t len = n - kRawHeader;
    // everything a header claims must be exactly consistent: a hostile or broken datagram is dropped here,
    // never handed on as a frame of the wrong size
    const bool fmt_ok = h.format == RAW_NV12 || h.format == RAW_RGB24;
    if (!fmt_ok || h.width < 2 || h.height < 2 || h.width > 4096 || h.height > 4096 ||
        h.frame_bytes != raw_frame_bytes(h.width, h.height, RawFormat(h.format)) ||
        h.chunks != uint16_t((h.frame_bytes + kRawPayload - 1) / kRawPayload) || h.chunk >= h.chunks ||
        h.offset != uint32_t(h.chunk) * kRawPayload || len != std::min<size_t>(kRawPayload, h.frame_bytes - h.offset)) {
        ++bad_; return false;
    }
    // a frame at or before the last delivered one: a straggler or a duplicate (dropped, counted) ...
    if (have_done_ && int32_t(h.frame_seq - last_done_) <= 0) {
        if (int32_t(last_done_ - h.frame_seq) > 8) { have_done_ = false; ++restarts_; }   // ... unless the sender restarted
        else { ++late_; return false; }
    }
    if (!have_ || h.frame_seq != cur_.frame_seq) {
        if (have_ && int32_t(h.frame_seq - cur_.frame_seq) < 0 && int32_t(cur_.frame_seq - h.frame_seq) <= 8) { ++late_; return false; }
        if (have_ && got_count_ < cur_.chunks) ++incomplete_;
        cur_ = h; have_ = true; got_count_ = 0;
        buf_.assign(h.frame_bytes, 0); got_.assign(h.chunks, 0);
    }
    if (h.chunks != cur_.chunks || h.frame_bytes != cur_.frame_bytes || h.width != cur_.width || h.height != cur_.height ||
        h.format != cur_.format) { ++bad_; return false; }
    if (got_[h.chunk]) { ++late_; return false; }                             // duplicate
    got_[h.chunk] = 1; ++got_count_;
    std::memcpy(buf_.data() + h.offset, d + kRawHeader, len);
    if (got_count_ < cur_.chunks) return false;
    hdr_ = cur_; done_.swap(buf_); have_ = false; ++complete_;
    have_done_ = true; last_done_ = hdr_.frame_seq;
    return true;
}

namespace {
class RawUdpSource : public FrameSource {
public:
    RawUdpSource(std::string url, int stall_ms, Clocks (*now)()) : url_(std::move(url)), stall_ms_(stall_ms), now_(now) {}
    void run(const std::function<void(const Frame&)>& on_frame, const std::function<void(bool)>& on_stall) override {
        std::string hp = url_.substr(std::strlen("rawudp://"));
        const auto c = hp.rfind(':');
        const std::string ip = c == std::string::npos || c == 0 ? "0.0.0.0" : hp.substr(0, c);
        const int port = std::atoi(c == std::string::npos ? hp.c_str() : hp.c_str() + c + 1);
        // a camera is unobserved until its first frame (and after stall_ms without one)
        bool stalled = true;
        if (on_stall) on_stall(true);
        uint64_t seq = 0, last_frame = mono_ms();
        auto check_stall = [&] {
            const bool st = seq == 0 || mono_ms() - last_frame > uint64_t(stall_ms_);   // no frame yet = stalled
            if (st != stalled) {
                stalled = st;
                if (st) { std::lock_guard<std::mutex> l(mu_); ++st_.stalls; }
                if (on_stall) on_stall(st);
            }
        };
        int fd = -1; bool said_small = false;
        while (!stop_ && fd < 0) {                       // bind, retrying (the interface may not be up yet)
            fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
            int buf = 1 << 20;                            // two lens pictures of 640 x 480: no deep backlog, and none lost
            // the system's own limit (net.core.rmem_max) is less than one picture; going over it takes CAP_NET_ADMIN
            if (setsockopt(fd, SOL_SOCKET, SO_RCVBUFFORCE, &buf, sizeof buf)) setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &buf, sizeof buf);
            int got = 0; socklen_t gl = sizeof got;       // the kernel answers twice what it gives
            if (!said_small && !getsockopt(fd, SOL_SOCKET, SO_RCVBUF, &got, &gl) && got < 2 * buf) { said_small = true; std::fprintf(stderr, "[raw_udp] port %d: receive buffer of %d bytes instead of %d: pictures WILL be lost. Set net.core.rmem_max to %d or more\n", int(port), got / 2, buf, buf); }
            int one = 1; setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
            sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons(uint16_t(port));
            inet_pton(AF_INET, ip.c_str(), &a.sin_addr);
            if (fd >= 0 && bind(fd, reinterpret_cast<sockaddr*>(&a), sizeof a) == 0) break;
            set_err("bind " + url_ + ": " + std::strerror(errno));
            if (fd >= 0) ::close(fd);
            fd = -1;
            for (int i = 0; i < 10 && !stop_; ++i) { check_stall(); std::this_thread::sleep_for(std::chrono::milliseconds(100)); }
        }
        if (fd < 0) return;
        { std::lock_guard<std::mutex> l(mu_); st_.decoder = "raw"; ++st_.opens; err_.clear(); }
        RawAssembler as; MonoClock clock;
        constexpr int kBatch = 64;
        std::vector<uint8_t> pool(size_t(kBatch) * 2048), newest;
        mmsghdr msgs[kBatch]; iovec iov[kBatch];
        for (int i = 0; i < kBatch; ++i) {
            iov[i] = {pool.data() + size_t(i) * 2048, 2048};
            msgs[i] = {}; msgs[i].msg_hdr.msg_iov = &iov[i]; msgs[i].msg_hdr.msg_iovlen = 1;
        }
        while (!stop_) {
            clock.watch(now_());
            pollfd pf{fd, POLLIN, 0};
            if (poll(&pf, 1, 10) > 0) {
                // A picture is some hundred packets within some ms: let them gather instead of waking for each one. At a full
                // gigabit 1 ms is 120 kB, far below the buffer.
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                // drain what is queued; only the NEWEST complete frame is delivered (a backlog is skipped, never
                // remapped late)
                const double c0 = thread_cpu_ms();
                bool have_new = false; RawHeader nh{}; Clocks recv;
                for (;;) {
                    const int got = recvmmsg(fd, msgs, kBatch, MSG_DONTWAIT, nullptr);
                    if (got <= 0) break;
                    recv = now_();
                    { std::lock_guard<std::mutex> l(mu_); st_.packets += uint64_t(got); }
                    for (int i = 0; i < got; ++i)
                        if (as.push(pool.data() + size_t(i) * 2048, msgs[i].msg_len)) {
                            if (have_new) { std::lock_guard<std::mutex> l(mu_); ++st_.skipped_backlog; }
                            newest = as.data(); nh = as.header(); have_new = true;
                        }
                    if (got < kBatch) break;
                }
                if (have_new) {
                    Frame f; f.seq = ++seq; f.w = nh.width; f.h = nh.height; f.recv_ns = recv.mono_ns;
                    f.capture_ns = clock.map(nh.capture_ns, recv); f.stamp_rtcp = f.capture_ns != 0;     // 0: invalid, and it stays so
                    if (!f.capture_ns) { std::lock_guard<std::mutex> l(mu_); ++st_.stamps_rejected; }
                    f.key = true; f.pts_us = int64_t(nh.capture_ns / 1000);
                    const uint8_t* px = newest.data();
                    if (nh.format == RAW_NV12) {
                        f.fmt = PixFmt::NV12; f.plane[0] = px; f.stride[0] = f.w;
                        f.plane[1] = px + size_t(f.w) * f.h; f.stride[1] = 2 * ((f.w + 1) / 2);   // odd widths
                    } else { f.fmt = PixFmt::RGB24; f.plane[0] = px; f.stride[0] = f.w * 3; }
                    f.cpu_read_ms = thread_cpu_ms() - c0;
                    f.decoded_ns = mono_ns();
                    {
                        std::lock_guard<std::mutex> l(mu_);
                        ++st_.frames; st_.w = f.w; st_.h = f.h; st_.decode_errors = as.incomplete() + as.bad();
                        st_.cpu_read_s += f.cpu_read_ms / 1e3;
                    }
                    last_frame = mono_ms();
                    check_stall();
                    on_frame(f);
                }
            }
            check_stall();
        }
        ::close(fd);
    }
    void stop() override { stop_ = true; }
    SourceStats stats() const override { std::lock_guard<std::mutex> l(mu_); return st_; }
    std::string last_error() const override { std::lock_guard<std::mutex> l(mu_); return err_; }
private:
    void set_err(const std::string& e) { std::lock_guard<std::mutex> l(mu_); err_ = e; }
    std::string url_; int stall_ms_; Clocks (*now_)();
    std::atomic<bool> stop_{false};
    mutable std::mutex mu_;
    SourceStats st_; std::string err_;
};
}  // namespace

std::unique_ptr<FrameSource> make_raw_udp_source(const std::string& url, int stall_ms, Clocks (*now)()) {
    return std::make_unique<RawUdpSource>(url, stall_ms, now);
}

}  // namespace cam
