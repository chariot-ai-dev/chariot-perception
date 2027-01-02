// source.cc: which source a URL gets. This build has raw UDP only (README.md: RTSP and files wait for a pinned FFmpeg).
#include "camingest/source.hh"

#include <ctime>
#include <atomic>
#include <chrono>
#include <thread>

#include "camingest/raw_udp.hh"

namespace cam {

uint64_t realtime_ns() {
    timespec ts{}; clock_gettime(CLOCK_REALTIME, &ts);
    return uint64_t(ts.tv_sec) * 1000000000ull + uint64_t(ts.tv_nsec);
}
uint64_t mono_ns() {
    timespec ts{}; clock_gettime(CLOCK_MONOTONIC, &ts);
    return uint64_t(ts.tv_sec) * 1000000000ull + uint64_t(ts.tv_nsec);
}
Clocks clocks() {
    Clocks best; uint64_t width = UINT64_MAX;
    for (int i = 0; i < 10 && width > 20000; ++i) {                // put aside between two readings: read again
        const uint64_t a = mono_ns(), r = realtime_ns(), b = mono_ns();
        if (b - a < width) { width = b - a; best = {r, a + (b - a) / 2}; }
    }
    return best;
}
uint64_t capture_mono(uint64_t sent, const Clocks& now) {
    if (!sent || sent > uint64_t(INT64_MAX) || now.real_ns > uint64_t(INT64_MAX)) return 0;
    const int64_t age = int64_t(now.real_ns) - int64_t(sent);
    if (age < -5000000 || age > int64_t(kOldestNs)) return 0;
    const uint64_t back = uint64_t(age > 0 ? age : 0);            // the two clocks are not the same to the millisecond: never after now
    return now.mono_ns > back ? now.mono_ns - back : 0;
}
double thread_cpu_ms() {
    timespec ts{}; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
    return ts.tv_sec * 1e3 + ts.tv_nsec * 1e-6;
}

std::string redact_url(const std::string& url) {
    const auto p = url.find("://");
    if (p == std::string::npos) return url;
    const std::string authority = url.substr(p + 3, url.find_first_of("/?#", p + 3) - (p + 3));
    const auto at = authority.rfind('@');
    return at == std::string::npos ? url : url.substr(0, p + 3) + url.substr(p + 3 + at + 1);
}

namespace {
// A URL this build cannot open: never a frame, stalled from the start, and the reason in last_error().
class Unsupported : public FrameSource {
public:
    void run(const std::function<void(const Frame&)>&, const std::function<void(bool)>& on_stall) override {
        if (on_stall) on_stall(true);
        while (!stop_) std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    void stop() override { stop_ = true; }
    SourceStats stats() const override { return {}; }
    std::string last_error() const override { return "no video decoder in this build: rawudp:// only"; }
private:
    std::atomic<bool> stop_{false};
};
}  // namespace

std::unique_ptr<FrameSource> make_source(const std::string& url, int stall_ms, int /*threads*/) {
    if (url.rfind("rawudp://", 0) == 0) return make_raw_udp_source(url, stall_ms);
    return std::make_unique<Unsupported>();
}

}  // namespace cam
