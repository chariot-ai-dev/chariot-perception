#include "camingest/mono_clock.hh"

#include <cstdio>

static int bad = 0;
#define CHECK(c) do { if (!(c)) { ++bad; std::printf("FAILED line %d: %s\n", __LINE__, #c); } } while (0)

int main() {
    const uint64_t ms = 1000000; uint64_t m = 50000 * ms, r = 1800000000ull * 1000 * ms;
    cam::MonoClock c; auto go = [&](uint64_t d) { m += d; r += d; }; auto map = [&](uint64_t sent) { return c.map(sent, {r, m}); };
    CHECK(map(r - 20 * ms) == m - 20 * ms); go(66 * ms); CHECK(map(0) == 0); CHECK(map(r - 501 * ms) == 0);
    for (int i = 0; i < 1000; ++i) { go(66 * ms); r += 6000; CHECK(map(r - 30 * ms) == m - 30 * ms); }        // the wall clock slews 0.1 per mille: fine
    CHECK(c.steps() == 0);
    for (int64_t step : {int64_t(40), int64_t(-40), int64_t(3600000), int64_t(-400)}) {                         // it is set: no time for half a second, whatever the stamp
        const uint64_t before = c.steps(); go(10 * ms); const uint64_t old = r - 30 * ms; r += uint64_t(step * int64_t(ms));
        CHECK(map(old) == 0); CHECK(map(r - 30 * ms) == 0); CHECK(c.steps() == before + 1);
        for (int i = 0; i < 49; ++i) { go(10 * ms); CHECK(map(r - 30 * ms) == 0); }
        go(10 * ms); CHECK(map(r - 30 * ms) == m - 30 * ms);
    }
    { const uint64_t before = c.steps(); for (int i = 0; i < 6000; ++i) { go(10 * ms); c.watch({r, m}); } r += 5 * ms; go(10 * ms); CHECK(map(r - 30 * ms) == 0); CHECK(c.steps() == before + 1); }    // a minute without a picture, watched: 5 ms are noticed
    { cam::MonoClock e; for (int i = 0; i < 1000; ++i) e.watch(cam::clocks()); CHECK(e.steps() == 0); }
    std::printf(bad ? "%d failed\n" : "mono_clock: all passed\n", bad); return bad != 0;
}
