#include "meteor/cells.hh"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>

#include "chair/chair.hh"

namespace meteor {
namespace {
using chair::Cls; using chair::Use;
// The network's classes in its order -> ours. It has one class for stairs, kerb and ramp: the strictest of them, the
// ground map's step layer may know better. Grass and soil are floor; that they are no pavement is in `use`.
constexpr Cls kCls[kSemOut] = {Cls::person, Cls::furniture, Cls::wall, Cls::door, Cls::glass, Cls::floor, Cls::stairs_or_drop,
                               Cls::mobility, Cls::other_obstacle, Cls::vehicle, Cls::vegetation, Cls::floor /* terrain */, Cls::unknown};
constexpr int kTerrain = 11;
bool is_thing(int c) { return kCls[c] != Cls::floor && kCls[c] != Cls::stairs_or_drop && kCls[c] != Cls::unknown; }

// e^x for x <= 0, relative error below 0.3 %: plain arithmetic the compiler turns into vectors
// What is no number becomes -30 as well: as an integer it would be undefined. Its cell is unknown in any case (odd)
inline float exp_neg(float x) {
    x = x > -30.f ? x : -30.f; const float t = x * 1.44269504f; const int32_t i = int32_t(t) - 1; const float f = t - float(i);   // f in (0, 1]
    const float p = 1.f + f * (0.6931472f + f * (0.2402265f + f * (0.0558011f + f * 0.0096181f))); const int32_t b = (i + 127) << 23; float q; std::memcpy(&q, &b, 4); return q * p;
}

struct Best { float top[kCells], sum[kCells], odd[kCells]; int32_t at[kCells]; };      // odd: 0, or NaN where any value is not finite
void best(const float* o, int ch, Best& b) {
    float *top = b.top, *sum = b.sum, *odd = b.odd; int32_t* at = b.at;
    for (int i = 0; i < kCells; ++i) { top[i] = o[i]; at[i] = 0; sum[i] = 0; odd[i] = o[i] * 0.f; }
    for (int c = 1; c < ch; ++c) { const float* q = o + c * kCells; for (int i = 0; i < kCells; ++i) { const bool m = q[i] > top[i]; top[i] = m ? q[i] : top[i]; at[i] = m ? c : at[i]; odd[i] += q[i] * 0.f; } }
    for (int c = 0; c < ch; ++c) { const float* q = o + c * kCells; for (int i = 0; i < kCells; ++i) sum[i] += exp_neg(q[i] - top[i]); }
}
// at least 1: 0 stays "no answer"
inline uint8_t conf(float p) { return uint8_t(std::clamp(p * 255.f + 0.5f, 1.f, 255.f)); }
}  // namespace

float bin_edge(int i) { return i <= 17 ? 0.3f + 0.1f * float(i) : i <= 25 ? 2.f + 0.25f * float(i - 17) : 4.f + 4.f / 7.f * float(i - 25); }

void decode(const float* sem, const float* dist, const float* use, int use_ch, const uint8_t* seen, Cells& o, float caution) {
    // On the heap: what is thread_local itself is taken from the stack of EVERY thread of the process, and TI's library
    // starts its own with 160 KB. With 172 KB here it could not, and the first run never came back.
    struct Work { Best s, d, u; float up[kSemOut * kCells]; };
    static thread_local const std::unique_ptr<Work> work(new Work);
    Best &s = work->s, &d = work->d, &u = work->u; float* up = work->up;
    if (caution != 0) { for (int c = 0; c < kSemOut; ++c) { const float a = is_thing(c) ? caution : 0; for (int i = c * kCells; i < (c + 1) * kCells; ++i) up[i] = sem[i] + a; } sem = up; }
    best(sem, kSemOut, s); best(dist, kDistOut, d); best(use, use_ch, u);
    for (int i = 0; i < kCells; ++i) {
        const size_t k = size_t(i);
        o.cls[k] = o.cls_conf[k] = o.use[k] = o.use_conf[k] = o.dist_conf[k] = 0; o.dist_m[k] = 0;
        if (!seen[i] || !(s.odd[i] + d.odd[i] + u.odd[i] == 0.f)) continue;
        o.cls[k] = uint8_t(kCls[s.at[k]]); o.cls_conf[k] = conf(1.f / s.sum[k]);
        if (kCls[s.at[k]] == Cls::floor) {
            o.use[k] = uint8_t(u.at[k] + 1); o.use_conf[k] = conf(1.f / u.sum[k]);
            // the two heads disagree about grass: believe the one that says it is no pavement
            if (s.at[k] == kTerrain && o.use[k] != uint8_t(Use::terrain)) { o.use[k] = uint8_t(Use::terrain); o.use_conf[k] = o.cls_conf[k]; }
        }
        const int m = d.at[k];
        if (m == kDistOut - 1) { o.dist_m[k] = kFarM; o.dist_conf[k] = conf(1.f / d.sum[k]); continue; }
        float w = 0, r = 0;                                          // the best bin and its two neighbours: finer than a bin, and one peak only
        for (int c = std::max(m - 1, 0); c <= std::min(m + 1, kDistOut - 2); ++c) { const float e = exp_neg(dist[size_t(c) * kCells + i] - d.top[k]); w += e; r += e * 0.5f * (bin_edge(c) + bin_edge(c + 1)); }
        o.dist_m[k] = r / w; o.dist_conf[k] = conf(w / d.sum[k]);
    }
}

}  // namespace meteor
