// decode() against the plain softmax, and what must come out as unknown.
#include "meteor/cells.hh"

#include <pthread.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <random>
#include <vector>

#include "chair/chair.hh"

static int bad = 0;
#define CHECK(c) do { if (!(c)) { if (++bad < 20) std::printf("FAILED line %d: %s\n", __LINE__, #c); } } while (0)
using namespace meteor;
using chair::Cls; using chair::Use;

static double softmax(const std::vector<float>& o, int ch, int i, int c) { double s = 0; for (int k = 0; k < ch; ++k) s += std::exp(double(o[size_t(k * kCells + i)]) - o[size_t(c * kCells + i)]); return 1 / s; }

// a thread with the smallest stack must start: TI's library has such ones, and thread_local memory is taken from them
static void small_thread() {
    pthread_attr_t a; pthread_t t; pthread_attr_init(&a); CHECK(!pthread_attr_setstacksize(&a, std::max<size_t>(65536, size_t(sysconf(_SC_THREAD_STACK_MIN)))));
    const int e = pthread_create(&t, &a, [](void*) -> void* { return nullptr; }, nullptr); CHECK(e == 0); if (!e) pthread_join(t, nullptr); pthread_attr_destroy(&a);
}

int main() {
    small_thread();
    std::mt19937 g(3); std::normal_distribution<float> N(0, 4);
    std::vector<float> sem(kSemOut * kCells), dist(kDistOut * kCells), use(kUseMax * kCells); std::vector<uint8_t> seen(kCells, 1); static Cells o;
    CHECK(std::fabs(bin_edge(0) - 0.3f) < 1e-6 && std::fabs(bin_edge(17) - 2.f) < 1e-5 && std::fabs(bin_edge(25) - 4.f) < 1e-5 && std::fabs(bin_edge(32) - 8.f) < 1e-5);
    const Cls want[kSemOut] = {Cls::person, Cls::furniture, Cls::wall, Cls::door, Cls::glass, Cls::floor, Cls::stairs_or_drop, Cls::mobility, Cls::other_obstacle, Cls::vehicle, Cls::vegetation, Cls::floor, Cls::unknown};
    for (int uch : {7, 9}) {
        for (auto* v : {&sem, &dist, &use}) for (float& x : *v) x = N(g);
        decode(sem.data(), dist.data(), use.data(), uch, seen.data(), o);
        for (int i = 0; i < kCells; ++i) {
            const size_t k = size_t(i); int m = 0, d = 0, u = 0;
            for (int c = 0; c < kSemOut; ++c) if (sem[size_t(c * kCells + i)] > sem[size_t(m * kCells + i)]) m = c;
            for (int c = 0; c < kDistOut; ++c) if (dist[size_t(c * kCells + i)] > dist[size_t(d * kCells + i)]) d = c;
            for (int c = 0; c < uch; ++c) if (use[size_t(c * kCells + i)] > use[size_t(u * kCells + i)]) u = c;
            CHECK(o.cls[k] == uint8_t(want[m])); CHECK(std::fabs(o.cls_conf[k] - 255 * softmax(sem, kSemOut, i, m)) < 2);
            if (want[m] != Cls::floor) CHECK(o.use[k] == 0 && o.use_conf[k] == 0);
            else if (m == 11) CHECK(o.use[k] == uint8_t(Use::terrain));
            else CHECK(o.use[k] == u + 1);
            if (d == 32) CHECK(o.dist_m[k] == kFarM);
            else CHECK(o.dist_m[k] >= bin_edge(std::max(d - 1, 0)) && o.dist_m[k] <= bin_edge(std::min(d + 2, 32)) && o.dist_m[k] < kFarM && o.dist_conf[k] > 0);
        }
    }
    // one clear peak between two equal neighbours: the middle of its bin
    for (float& x : dist) x = -20;
    for (int c : {9, 11}) for (int i = 0; i < kCells; ++i) dist[size_t(c * kCells + i)] = 1;
    for (int i = 0; i < kCells; ++i) dist[size_t(10 * kCells + i)] = 5;
    {   // caution: as if the network had said so much more for the things, and for nothing else
        auto up = sem; for (int c : {0, 1, 2, 3, 4, 7, 8, 9, 10}) for (int i = 0; i < kCells; ++i) up[size_t(c * kCells + i)] += 1.63f;
        static Cells a, b; decode(up.data(), dist.data(), use.data(), 9, seen.data(), a); decode(sem.data(), dist.data(), use.data(), 9, seen.data(), b, 1.63f); CHECK(a.cls == b.cls && a.cls_conf == b.cls_conf && a.use == b.use && a.cls != o.cls);
    }
    decode(sem.data(), dist.data(), use.data(), 9, seen.data(), o); CHECK(std::fabs(o.dist_m[5] - 1.35f) < 1e-3); CHECK(o.dist_conf[5] > 250);
    // no picture, and values that are no numbers, in any channel of any output: all unknown
    seen[7] = 0; const float nan = std::numeric_limits<float>::quiet_NaN(), inf = std::numeric_limits<float>::infinity();
    sem[size_t(12 * kCells + 8)] = nan; dist[size_t(0 * kCells + 9)] = nan; use[size_t(3 * kCells + 10)] = inf; sem[11] = -inf;
    decode(sem.data(), dist.data(), use.data(), 9, seen.data(), o);
    for (size_t k : {7u, 8u, 9u, 10u, 11u}) CHECK(!o.cls[k] && !o.cls_conf[k] && !o.use[k] && !o.use_conf[k] && o.dist_m[k] == 0 && !o.dist_conf[k]);
    CHECK(o.dist_m[12] > 0);
    const auto t = std::chrono::steady_clock::now(); for (int i = 0; i < 400; ++i) decode(sem.data(), dist.data(), use.data(), 9, seen.data(), o);
    std::printf("decode %.3f ms a view\n", std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count() / 400);
    std::printf(bad ? "%d failed\n" : "cells: all passed\n", bad); return bad != 0;
}
