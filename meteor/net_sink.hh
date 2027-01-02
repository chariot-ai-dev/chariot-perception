// net_sink.hh: the network's answers inside ONE process, without a broker: who wants them leaves a function.
// It is called on the network's reading thread, once per call of the network (4 straight views, then 1 side view), with
// views that may fail ok(). The pointers hold only until it returns: copy what you keep, and be quick, the next answer
// waits. After remove_sink returns, it is not called any more.
#pragma once
#include <mutex>

#include "meteor/net_out.hh"

namespace meteor {

using Sink = void (*)(void* ctx, const NetView* views, int n);
constexpr int kSinks = 4;

class SinkList {
public:
    static SinkList& instance() { static SinkList s; return s; }
    bool add(Sink f, void* ctx) { std::lock_guard<std::mutex> l(m_); for (auto& e : e_) if (!e.f) { e = {f, ctx}; return true; } return false; }       // false: full
    void remove(Sink f, void* ctx) { std::lock_guard<std::mutex> l(m_); for (auto& e : e_) if (e.f == f && e.ctx == ctx) e = {}; }
    void give(const NetView* v, int n) { std::lock_guard<std::mutex> l(m_); for (auto& e : e_) if (e.f) e.f(e.ctx, v, n); }
private:
    struct E { Sink f = nullptr; void* ctx = nullptr; } e_[kSinks]; std::mutex m_;
};

inline bool add_sink(Sink f, void* ctx) { return f && SinkList::instance().add(f, ctx); }
inline void remove_sink(Sink f, void* ctx) { SinkList::instance().remove(f, ctx); }

}  // namespace meteor
