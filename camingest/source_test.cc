// source_test: what a URL may show in a log, and a URL this build cannot open.
#include <chrono>
#include <cstdio>
#include <thread>

#include "camingest/source.hh"

static int fails = 0;
#define CHECK(c) do { if (!(c)) { ++fails; std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } } while (0)

int main() {
    CHECK(cam::redact_url("rtsp://user:p@ss@192.0.2.7:554/a@b") == "rtsp://192.0.2.7:554/a@b");
    CHECK(cam::redact_url("rtsp://192.0.2.7/a@b") == "rtsp://192.0.2.7/a@b");
    CHECK(cam::redact_url("rtsp://u:p@192.0.2.7") == "rtsp://192.0.2.7");
    CHECK(cam::redact_url("rawudp://:5000") == "rawudp://:5000");

    auto s = cam::make_source("rtsp://192.0.2.7/live");
    int frames = 0, stalled = 0;
    std::thread t([&] { s->run([&](const cam::Frame&) { ++frames; }, [&](bool x) { stalled += x; }); });
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    s->stop(); t.join();
    CHECK(frames == 0); CHECK(stalled == 1); CHECK(!s->last_error().empty());
    std::printf("%s\n", fails ? "FAIL source_test" : "ok source_test");
    return fails ? 1 : 0;
}
