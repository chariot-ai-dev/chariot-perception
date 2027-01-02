// rtsp_source.cc: RtspSource on libavformat / libavcodec.
// NOT PART OF THE BUILD YET: the pinned FFmpeg is still open (README.md), so nothing compiles or tests this file here.
#include "camingest/source.hh"
#include "camingest/raw_udp.hh"

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
}

#include <time.h>

#include <atomic>
#include <cstdlib>
#include <cstring>
#include <map>
#include <chrono>
#include <mutex>
#include <thread>

namespace cam {



namespace {
uint64_t mono_ms() {
    using namespace std::chrono;
    return duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}
std::string av_err(int e) { char b[128]; av_strerror(e, b, sizeof b); return b; }
}  // namespace

struct RtspSource::Impl {
    Options o;
    std::atomic<bool> stop{false};
    std::atomic<uint64_t> deadline_ms{0};
    mutable std::mutex mu;
    SourceStats st;
    std::string err;
    AVFormatContext* fmt = nullptr;
    AVCodecContext* dec = nullptr;
    int vstream = -1;
    AVPacket* pkt = nullptr;
    AVFrame* frm = nullptr;
    bool got_key = false;                    // packets before the first keyframe after an open are dropped
    int stamp_mode = 0;                      // this session: 0 undecided, 1 the camera's RTCP clock, 2 the receive time
    std::map<int64_t, uint64_t> recv_of_pts; // packet pts -> its receive time (a decoder may output frames later)
    bool is_rtsp = false;
    int64_t pace_t0_us = -1, pace_pts0_us = 0;    // file pacing (realtime)
    bool vstream_ok() const { return fmt && dec && vstream >= 0; }

    static int interrupt(void* opaque) {
        auto* p = static_cast<Impl*>(opaque);
        return p->stop.load() || mono_ms() > p->deadline_ms.load();
    }
    void arm() { deadline_ms = mono_ms() + uint64_t(o.timeout_ms); }
    void set_err(const std::string& e) { std::lock_guard<std::mutex> l(mu); err = e; }

    void close() {
        if (dec) avcodec_free_context(&dec);
        if (fmt) avformat_close_input(&fmt);
        if (pkt) av_packet_free(&pkt);
        if (frm) av_frame_free(&frm);
        vstream = -1;
    }

    bool open_decoder(const AVCodecParameters* par) {
        const AVCodec* c = avcodec_find_decoder(par->codec_id);
        if (!c) { set_err("no decoder for this codec"); return false; }
        AVCodecContext* ctx = avcodec_alloc_context3(c);
        if (!ctx) { set_err("decoder: out of memory"); return false; }
        if (avcodec_parameters_to_context(ctx, par) < 0) { avcodec_free_context(&ctx); set_err("decoder parameters"); return false; }
        ctx->flags |= AV_CODEC_FLAG_LOW_DELAY;
        ctx->thread_count = o.threads;            // slice threads only: frame threading adds frames of latency
        ctx->thread_type = FF_THREAD_SLICE;
        if (avcodec_open2(ctx, c, nullptr) < 0) { avcodec_free_context(&ctx); set_err("the decoder does not open"); return false; }
        dec = ctx;
        std::lock_guard<std::mutex> l(mu); st.decoder = c->name;
        return true;
    }

    bool open() {
        close();
        fmt = avformat_alloc_context();
        fmt->interrupt_callback = {&Impl::interrupt, this};
        AVDictionary* opt = nullptr;
        is_rtsp = o.url.rfind("rtsp://", 0) == 0;
        if (is_rtsp) av_dict_set(&opt, "rtsp_transport", "tcp", 0);
        if (is_rtsp) av_dict_set(&opt, "fflags", "nobuffer", 0);      // live: no probe buffer (costs <= 1 GOP at connect)
        av_dict_set(&opt, "flags", "low_delay", 0);
        av_dict_set(&opt, "max_delay", "0", 0);
        av_dict_set(&opt, "reorder_queue_size", "0", 0);
        av_dict_set(&opt, "probesize", "32768", 0);
        av_dict_set(&opt, "analyzeduration", "0", 0);
        arm();
        int r = avformat_open_input(&fmt, o.url.c_str(), nullptr, &opt);
        av_dict_free(&opt);
        if (r < 0) { fmt = nullptr; set_err("open: " + av_err(r)); return false; }
        arm();
        if ((r = avformat_find_stream_info(fmt, nullptr)) < 0) { set_err("stream info: " + av_err(r)); close(); return false; }
        vstream = av_find_best_stream(fmt, AVMEDIA_TYPE_VIDEO, -1, -1, nullptr, 0);
        if (vstream < 0) { set_err("no video stream"); close(); return false; }
        if (!open_decoder(fmt->streams[vstream]->codecpar)) { close(); return false; }
        pkt = av_packet_alloc(); frm = av_frame_alloc();
        got_key = false; stamp_mode = 0; recv_of_pts.clear();
        {
            std::lock_guard<std::mutex> l(mu);
            ++st.opens;
            st.w = dec->width; st.h = dec->height;
            const AVRational fr = fmt->streams[vstream]->avg_frame_rate;
            st.fps_nominal = fr.den ? av_q2d(fr) : 0;
        }
        return true;
    }

    // one decoded frame -> planes + stamps (no copy)
    void deliver(uint64_t recv_ns, double read_ms, double decode_ms, std::atomic<uint64_t>& seq,
                 const std::function<void(const Frame&)>& on_frame) {
        const double c0 = thread_cpu_ms();
        Frame f;
        f.w = frm->width; f.h = frm->height; f.seq = ++seq; f.recv_ns = recv_ns;
        f.key = frm->flags & AV_FRAME_FLAG_KEY;
        const AVStream* s = fmt->streams[vstream];
        const int64_t pts = frm->best_effort_timestamp;
        f.pts_us = pts == AV_NOPTS_VALUE ? 0 : av_rescale_q(pts, s->time_base, AVRational{1, 1000000});
        // the receive time of the packet that made THIS frame (the decoder may output it after later packets)
        if (pts != AV_NOPTS_VALUE) {
            auto it = recv_of_pts.find(frm->pts != AV_NOPTS_VALUE ? frm->pts : pts);
            if (it != recv_of_pts.end()) { recv_ns = it->second; f.recv_ns = recv_ns; recv_of_pts.erase(recv_of_pts.begin(), std::next(it)); }
        }
        // The stamp source is decided ONCE per session and only ever falls back (never flips back and forth):
        // the camera's clock (the RTSP demuxer maps the first RTCP sender report's NTP time to pts 0) while it is
        // plausible against ours (capture_mono), else the picture has no time.
        f.capture_ns = 0;
        if (is_rtsp && stamp_mode != 2 && fmt->start_time_realtime > 0 && pts != AV_NOPTS_VALUE) {
            const int64_t us = fmt->start_time_realtime + av_rescale_q(pts, s->time_base, AVRational{1, 1000000});
            const Clocks now = clocks(); const uint64_t since = now.mono_ns - recv_ns;             // recv_ns: CLOCK_MONOTONIC
            f.capture_ns = capture_mono(uint64_t(us) * 1000ull, {now.real_ns - since, recv_ns});
            if (f.capture_ns) { f.stamp_rtcp = true; stamp_mode = 1; }
            else { stamp_mode = 2; std::lock_guard<std::mutex> l(mu); ++st.stamps_rejected; }
        } else if (is_rtsp && stamp_mode == 0 && st.frames > 25) {
            stamp_mode = 2;                       // no sender report within the first second: no time
        }
        const AVPixelFormat pf = AVPixelFormat(frm->format);
        switch (pf) {
            case AV_PIX_FMT_YUV420P: case AV_PIX_FMT_YUVJ420P: case AV_PIX_FMT_YUV422P: case AV_PIX_FMT_YUVJ422P:
                f.fmt = PixFmt::YUV_PLANAR;
                f.ch_shift = (pf == AV_PIX_FMT_YUV420P || pf == AV_PIX_FMT_YUVJ420P) ? 1 : 0;
                f.full_range = pf == AV_PIX_FMT_YUVJ420P || pf == AV_PIX_FMT_YUVJ422P || frm->color_range == AVCOL_RANGE_JPEG;
                for (int i = 0; i < 3; ++i) { f.plane[i] = frm->data[i]; f.stride[i] = frm->linesize[i]; }
                break;
            case AV_PIX_FMT_NV12:
                f.fmt = PixFmt::NV12; f.full_range = frm->color_range == AVCOL_RANGE_JPEG;
                for (int i = 0; i < 2; ++i) { f.plane[i] = frm->data[i]; f.stride[i] = frm->linesize[i]; }
                break;
            default: {
                std::lock_guard<std::mutex> l(mu); ++st.decode_errors; err = "unsupported pixel format";
                return;
            }
        }
        f.decoded_ns = mono_ns();
        f.cpu_read_ms = read_ms; f.cpu_decode_ms = decode_ms; f.cpu_convert_ms = thread_cpu_ms() - c0;
        {
            std::lock_guard<std::mutex> l(mu);
            ++st.frames; st.cpu_read_s += read_ms / 1e3; st.cpu_decode_s += decode_ms / 1e3; err.clear();
            st.cpu_convert_s += f.cpu_convert_ms / 1e3;
        }
        on_frame(f);
    }
};

RtspSource::RtspSource(Options o) : p_(new Impl) { p_->o = std::move(o); av_log_set_level(AV_LOG_ERROR); }
RtspSource::~RtspSource() { p_->close(); }
void RtspSource::stop() { p_->stop = true; }

SourceStats RtspSource::stats() const { std::lock_guard<std::mutex> l(p_->mu); return p_->st; }
std::string RtspSource::last_error() const { std::lock_guard<std::mutex> l(p_->mu); return p_->err; }

void RtspSource::run(const std::function<void(const Frame&)>& on_frame, const std::function<void(bool)>& on_stall) {
    Impl& p = *p_;
    std::atomic<uint64_t> seq{0};
    std::atomic<uint64_t> last_frame_ms{mono_ms()};
    std::atomic<bool> done{false};
    // the stall watchdog: a read may block up to timeout_ms, a stall must be known within stall_ms
    std::thread wd([&] {
        // a camera is unobserved until its first frame, and after stall_ms without one. (on_stall runs on this
        // watchdog thread, concurrently with on_frame: callers lock.)
        bool stalled = true;
        if (on_stall) on_stall(true);
        while (!done) {
            const bool s = seq == 0 || mono_ms() - last_frame_ms.load() > uint64_t(p.o.stall_ms);   // no frame yet = stalled
            if (s != stalled) {
                stalled = s;
                if (s) { std::lock_guard<std::mutex> l(p.mu); ++p.st.stalls; }
                if (on_stall) on_stall(s);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    });
    uint64_t seq_at_open = 0;
    // 1 s after a session that gave nothing: neither a dead camera nor an empty file is asked in a tight loop
    auto pause = [&] { for (int i = 0; i < 10 && !p.stop; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100)); };
    while (!p.stop) {
        if (!p.vstream_ok()) {
            if (!p.open()) { pause(); continue; }
            seq_at_open = seq;
            p.pace_t0_us = -1;                    // a file's pass (or a new session) is paced from its start
        }
        p.arm();
        const double r0 = thread_cpu_ms();
        int r = av_read_frame(p.fmt, p.pkt);
        const double read_ms = thread_cpu_ms() - r0;
        uint64_t recv = mono_ns();
        if (r < 0) {
            if (r != AVERROR_EOF || p.is_rtsp) p.set_err("read: " + av_err(r));       // a file at its end: loop it
            p.close();
            if (seq == seq_at_open) pause();
            continue;
        }
        if (p.o.realtime && !p.is_rtsp && p.pkt->stream_index == p.vstream && p.pkt->pts != AV_NOPTS_VALUE) {
            const int64_t pts_us = av_rescale_q(p.pkt->pts, p.fmt->streams[p.vstream]->time_base, AVRational{1, 1000000});
            const int64_t now_us = int64_t(mono_ms()) * 1000;
            if (p.pace_t0_us < 0 || pts_us < p.pace_pts0_us) { p.pace_t0_us = now_us; p.pace_pts0_us = pts_us; }
            const int64_t due = p.pace_t0_us + (pts_us - p.pace_pts0_us);
            if (due > now_us) std::this_thread::sleep_for(std::chrono::microseconds(due - now_us));
            recv = mono_ns();                 // a file "arrives" when its pacing releases it
        }
        if (p.pkt->stream_index != p.vstream) { av_packet_unref(p.pkt); continue; }
        // one access unit / NAL to the decoder: the keyframe gate, the receive time of its pts, decode, deliver
        auto feed = [&](AVPacket* pk) {
            if (!p.got_key && !(pk->flags & AV_PKT_FLAG_KEY)) {
                std::lock_guard<std::mutex> l(p.mu); ++p.st.skipped_to_key;   // joined mid-GOP: a P-frame without
                return;                                                       // its reference = a corrupt image
            }
            p.got_key = true;
            if (pk->pts != AV_NOPTS_VALUE && !p.recv_of_pts.count(pk->pts)) {
                p.recv_of_pts[pk->pts] = recv;
                while (p.recv_of_pts.size() > 64) p.recv_of_pts.erase(p.recv_of_pts.begin());
            }
            { std::lock_guard<std::mutex> l(p.mu); ++p.st.packets; }
            const double d0 = thread_cpu_ms();
            if (avcodec_send_packet(p.dec, pk) < 0) { std::lock_guard<std::mutex> l(p.mu); ++p.st.decode_errors; }
            double decode_ms = thread_cpu_ms() - d0;
            for (;;) {
                const double d1 = thread_cpu_ms();
                const int rr = avcodec_receive_frame(p.dec, p.frm);
                decode_ms += thread_cpu_ms() - d1;
                if (rr != 0) break;
                if (p.frm->decode_error_flags || (p.frm->flags & AV_FRAME_FLAG_CORRUPT)) {   // concealed, not seen
                    std::lock_guard<std::mutex> l(p.mu); ++p.st.decode_errors;
                    continue;
                }
                last_frame_ms = mono_ms();        // before on_frame: the watchdog must not call this frame a stall
                p.deliver(recv, read_ms, decode_ms, seq, on_frame);
                decode_ms = 0;
            }
        };
        feed(p.pkt);
        av_packet_unref(p.pkt);
    }
    done = true;
    wd.join();
    p.close();
}

}  // namespace cam
