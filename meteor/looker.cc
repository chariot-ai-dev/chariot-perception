#include "meteor/looker.hh"

#include <algorithm>
#include <chrono>
#include <stdexcept>

namespace meteor {
namespace {
uint64_t now() { return uint64_t(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count()); }
float ms(uint64_t a, uint64_t b) { return float(double(b - a) / 1e6); }
}  // namespace

Looker::Looker(const cam::Rig& rig, const ViewTable& t, std::unique_ptr<Net> a, std::unique_ptr<Net> b, std::function<void(const NetView*, int)> out, double max_theta, float caution, const NearTable& near)
    : straight_(std::move(a)), side_(std::move(b)), out_(std::move(out)), caution_(caution) {
    if (!straight_ || straight_->views() != kStraight || (side_ && side_->views() != 1) || !out_) throw std::invalid_argument("looker: a network for 4 views and, if any, one for 1 view");
    if (rig.cameras.size() != size_t(cam::kCams)) throw std::invalid_argument("looker: not four cameras");
    for (int i = 0; i < (side_ ? kViews : kStraight); ++i) {
        const auto& v = t[size_t(i)]; const auto& c = rig.cameras.at(v.camera);
        geo_[size_t(i)] = geometry(uint32_t(i), v, c.pose);
        if (c.lens.w > 0) makers_[size_t(i)] = std::make_unique<ViewMaker>(c.lens, pinhole(v, c.pose), max_theta > 0 ? max_theta : c.max_theta_deg);
        static const uint8_t none[kCells] = {}; stretch_.emplace_back(geo_[size_t(i)], near, near.start[size_t(i)], makers_[size_t(i)] ? makers_[size_t(i)]->seen() : none); st_.stretch[size_t(i)] = stretch_.back().stat();
    }
    calls_[0].resize(size_t(straight_->buffers())); if (side_) calls_[1].resize(size_t(side_->buffers()));
    t_ = std::thread([this] { work(); }); r_ = std::thread([this] { read(); });
}

Looker::~Looker() { { std::lock_guard<std::mutex> l(m_); stop_ = true; } cv_.notify_all(); done_.notify_all(); t_.join(); r_.join(); }

LookStats Looker::stats() const { std::lock_guard<std::mutex> l(m_); return st_; }
std::string Looker::error() const { std::lock_guard<std::mutex> l(m_); return error_; }

// a buffer to fill. With three there always is one: of the others one runs and one is read.
int Looker::take(std::vector<Call>& c, uint64_t& dropped) {
    std::lock_guard<std::mutex> l(m_); int w = -1;
    // what still waits is older than what comes now: it goes, free buffer or not
    for (size_t i = 0; i < c.size(); ++i) if (c[i].use == Use::waiting) { c[i].use = Use::free; ++dropped; }
    for (size_t i = 0; i < c.size(); ++i) if (c[i].use == Use::free) w = int(i);
    if (w >= 0) c[size_t(w)].use = Use::making;
    return w;
}

bool Looker::make(const Pictures& p, int view, float* to, NetView& n) {
    n = geo_[size_t(view)]; const Picture& q = p[n.camera]; auto& m = makers_[size_t(view)];
    if (!q.frame || !q.t_ns || !m || !m->make(*q.frame, to)) { std::fill(to, to + kInputFloats, 0.f); return false; }
    n.t_ns = q.t_ns; n.seq = q.seq; return true;
}

void Looker::look(const Pictures& p, Turn turn) {
    const uint64_t t0 = now(); int good = 0; uint64_t lost = 0;
    const int b = take(calls_[0], st_.dropped_straight);
    if (b >= 0) {
        Call& c = calls_[0][size_t(b)]; c.n = kStraight;
        for (int i = 0; i < kStraight; ++i) good += make(p, i, straight_->input(b, i), c.v[size_t(i)]);
        lost = uint64_t(kStraight - good);
        { std::lock_guard<std::mutex> l(m_); c.use = good ? Use::waiting : Use::free; c.made_ns = now(); st_.make_ms = ms(t0, c.made_ns); st_.no_view += lost; }
        if (good) cv_.notify_one();
    }
    { std::lock_guard<std::mutex> l(m_); ++st_.sets; }
    if (!side_ || turn == Turn::none) return;
    if (turn == Turn::alternate) left_ = !left_; else left_ = turn == Turn::left;
    const uint64_t t1 = now(); const int s = take(calls_[1], st_.dropped_side);
    if (s < 0) return;
    Call& c = calls_[1][size_t(s)]; c.n = 1; const bool ok = make(p, left_ ? kSideLeft : kSideRight, side_->input(s, 0), c.v[0]);
    { std::lock_guard<std::mutex> l(m_); c.use = ok ? Use::waiting : Use::free; st_.make_side_ms = ms(t1, now()); st_.no_view += !ok; }
    if (ok) cv_.notify_one();
}

// Straight before side, the newest first (only one waits of each).
void Looker::work() {
    for (;;) {
        int kind = 0, b = -1;
        {
            std::unique_lock<std::mutex> l(m_);
            cv_.wait(l, [&] { if (stop_) return true;
                for (kind = 0; kind < 2; ++kind) for (size_t i = 0; i < calls_[kind].size(); ++i) if (calls_[kind][i].use == Use::waiting) { b = int(i); return true; }
                return false; });
            if (stop_) return;
            Call& c = calls_[kind][size_t(b)]; c.use = Use::running; st_.running_since_ns = now(); if (!kind) st_.wait_ms = ms(c.made_ns, st_.running_since_ns);
        }
        Net& n = net(kind); const uint64_t t0 = now(); const bool ok = n.run(b); const uint64_t t1 = now();
        {
            std::lock_guard<std::mutex> l(m_); st_.running_since_ns = 0; Call& c = calls_[kind][size_t(b)];
            if (ok) { ++(kind ? st_.side : st_.straight); (kind ? st_.side_ms : st_.straight_ms) = ms(t0, t1); c.use = Use::done; c.order = ++runs_; }
            else { ++st_.failed; error_ = n.error(); c.use = Use::free; }
        }
        if (ok) done_.notify_one();
    }
}

// Hands out in the order the network finished.
void Looker::read() {
    for (;;) {
        int kind = 0; Call* c = nullptr; int b = 0;
        {
            std::unique_lock<std::mutex> l(m_);
            done_.wait(l, [&] { for (int k = 0; k < 2; ++k) for (size_t i = 0; i < calls_[k].size(); ++i) { Call& x = calls_[k][i]; if (x.use == Use::done && (!c || x.order < c->order)) { c = &x; kind = k; b = int(i); } } return stop_ || c; });
            if (stop_) return;
        }
        const Net& n = net(kind); const uint64_t t0 = now();
        for (int i = 0; i < c->n; ++i) { NetView& v = c->v[size_t(i)]; if (v.t_ns) { decode(n.sem(b, i), n.dist(b, i), n.use(b, i), n.use_channels(), makers_[v.view]->seen(), cells_[size_t(i)], caution_); stretch_[v.view].repair(cells_[size_t(i)]); stretch_[v.view].feet(cells_[size_t(i)]); cells_[size_t(i)].into(v); } }
        const uint64_t t1 = now(); out_(c->v.data(), c->n);
        { std::lock_guard<std::mutex> l(m_); if (!kind) st_.decode_ms = ms(t0, t1); for (size_t i = 0; i < stretch_.size(); ++i) st_.stretch[i] = stretch_[i].stat(); c->use = Use::free; }
    }
}

}  // namespace meteor
