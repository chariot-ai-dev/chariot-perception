// CamSource: one thread per configured camera (CamCtrl's url0..url3): the FrameSource, the fisheye remap straight from
// the source's planes into the camera's hub slot, a wake-up for CamViews. It never speaks Theia.
#include "lib/CamSource.hh"

#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "GenServer.hh"
#include "ParamsConfig.hh"
#include "calib/fisheye.hh"
#include "calib/remap_lut.hh"
#include "calib/rig.hh"
#include "camingest/cam_chunk.hh"
#include "camingest/lens_hub.hh"
#include "camingest/source.hh"
#include "impl/cam_hub.hh"
#include "lib/CamViews.hh"

namespace ara::camingest {

static_assert(kOutW == cam::kViewW && kOutH == cam::kViewH, "the chunk carries the calibrated view");

namespace {
// a value for the log: nothing given must be seen as nothing
const char* shown(const std::string& s) { return s.empty() ? "(none)" : s.c_str(); }

void wake() {
    auto& hub = CamHub::instance();
    // under the hub's mutex: CamViews' EmitterGuard clears the pointer under it at destruction
    std::lock_guard<std::mutex> l(hub.mu);
    if (hub.emitter && !hub.pending.exchange(true)) ::theia::runtime::post_info(*hub.emitter, "frame");
}

// the view of camera k from frame f into its hub slot
struct Viewer {
    int k;
    cam::Fisheye lens;
    std::unique_ptr<cam::Remap> remap;
    cam::RemapLut lut;
    std::vector<uint8_t> out;
    bool whole = false;                       // the lens picture goes to the LensHub, no view is made

    bool make(const cam::Frame& f) {
        if (lens.w != f.w || lens.h != f.h) return false;            // no lens (w = 0), or one for another resolution
        if (whole) return cam::LensHub::instance().put(k, f, f.capture_ns);
        if (!remap) remap = std::make_unique<cam::Remap>(lens, cam::PinholeView::centred(kOutW, kOutH, cam::kViewHfovDeg * M_PI / 180));
        out.resize(size_t(kOutW) * kOutH * 3);
        if (lut.prepare(*remap, f)) lut.apply(f, out.data());
        else remap->apply(f, out.data());
        OutSlot& o = CamHub::instance().outs[k];
        std::lock_guard<std::mutex> l(o.mu);
        if (o.fresh) ++o.overwritten;                                // CamViews did not take the previous one yet
        o.rgb.swap(out);
        o.seq = f.seq; o.capture_ns = f.capture_ns; o.recv_ns = f.recv_ns; o.stamp_sender = f.stamp_rtcp;
        o.fresh = true; ++o.frames;
        return true;
    }
};
}  // namespace

void CamSource::do_start() {}

void CamSource::do_loop() {
    const auto cfg = ::theia::runtime::get_config().node("cam_ctrl");
    const int threads = int(cfg.u32("threads", 1)), stall_ms = int(cfg.u32("stall_ms", 200));
    const std::string pixels = cfg.str("pixels", "lens"); const bool whole = pixels != "view";
    if (whole && pixels != "lens") std::fprintf(stderr, "[%s] pixels: '%s' is neither lens nor view: lens\n", kNodeName, pixels.c_str());
    const auto said = [&](const char* k) { return cam::redact_url(cfg.str(k, "")); };
    std::fprintf(stderr, "[%s] settings in use: poses %s, lenses %s, url0 %s, url1 %s, url2 %s, url3 %s, pixels %s, threads %d, stall_ms %d\n", kNodeName, shown(cfg.str("poses", "")), shown(cfg.str("lenses", "")),
                 shown(said("url0")), shown(said("url1")), shown(said("url2")), shown(said("url3")), whole ? "lens" : "view", threads, stall_ms);
    auto& hub = CamHub::instance();
    cam::Rig rig;
    std::string rig_error;
    try {
        rig = cam::load_poses(cfg.str("poses", ""));
        cam::load_lenses(cfg.str("lenses", ""), rig);
    } catch (const std::exception& e) {
        rig_error = e.what(); rig.cameras.clear();
        std::fprintf(stderr, "[%s] %s: no camera gives a view\n", kNodeName, e.what());
    }
    std::vector<std::unique_ptr<cam::FrameSource>> src;
    std::vector<std::thread> thr;
    for (int k = 0; k < cam::kCams; ++k) {
        const std::string url = cfg.str("url" + std::to_string(k), "");
        CamSlot& c = hub.cams[k];
        Viewer v{};
        v.k = k; v.whole = whole;
        {
            std::lock_guard<std::mutex> l(c.mu);
            c.url = cam::redact_url(url); c.error = rig_error;
            if (!rig.cameras.empty()) {
                const auto& rc = rig.cameras[size_t(k)];
                v.lens = rc.lens; c.has_lens = rc.lens.w > 0; c.lens = rc.origin; c.provisional = rc.provisional;
            }
        }
        if (url.empty()) continue;
        std::fprintf(stderr, "[%s] camera %s: %s\n", kNodeName, cam::kCamNames[k], cam::redact_url(url).c_str());
        src.push_back(cam::make_source(url, stall_ms, threads));
        thr.emplace_back([&c, s = src.back().get(), v = std::move(v), rig_error]() mutable {
            s->run([&](const cam::Frame& f) {
                const bool ok = v.make(f);
                {
                    std::lock_guard<std::mutex> l(c.mu);
                    ++c.frames; c.last_recv_ns = f.recv_ns; c.no_lens = !ok; c.no_time = !f.capture_ns;
                    c.cpu_s = cam::thread_cpu_ms() / 1e3; c.stats = s->stats();
                    c.error = ok ? s->last_error() : !rig_error.empty() ? rig_error : "no calibration for this resolution";
                }
                if (ok && !v.whole) wake();
            }, [&](bool stalled) {
                std::lock_guard<std::mutex> l(c.mu);
                c.stalled = stalled; c.stats = s->stats();
                if (const auto e = s->last_error(); !e.empty()) c.error = e;
            });
        });
    }
    while (!stop_requested()) std::this_thread::sleep_for(std::chrono::milliseconds(100));
    for (auto& s : src) s->stop();
    for (auto& t : thr) t.join();
}

void CamSource::do_stop() {}

}  // namespace ara::camingest
