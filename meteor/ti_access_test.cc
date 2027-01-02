// what may be mapped and what not; alone with the accelerator; leftovers of a process that died
#include <fcntl.h>
#include <semaphore.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <thread>

#include "meteor/ti_access.hh"
using namespace meteor;
extern "C" void* appMemMap(void*, uint32_t);
#define CHECK(x) do { if (!(x)) { std::fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x); return 1; } } while (0)

static void put(const std::string& f, const std::string& s) { std::ofstream(f) << s << "\n"; }

int main() {
    if (geteuid()) {                                                        // a channel that udev gives us a little later; root may always
        const std::string f = std::string(std::getenv("TEST_TMPDIR") ? std::getenv("TEST_TMPDIR") : "/tmp") + "/late"; put(f, "x"); CHECK(!chmod(f.c_str(), 0));
        CHECK(open(f.c_str(), O_RDWR) < 0 && errno == EACCES);                // other files: refused at once
        CHECK(open_when_allowed(f.c_str(), O_RDWR, 0, 20) < 0 && errno == EACCES);
        std::thread t([&] { std::this_thread::sleep_for(std::chrono::milliseconds(50)); chmod(f.c_str(), 0600); }); const int fd = open_when_allowed(f.c_str(), O_RDWR, 0, 5000); t.join(); CHECK(fd >= 0); close(fd);
        CHECK(open_when_allowed((f + "no").c_str(), O_RDWR, 0, 5000) < 0 && errno == ENOENT);
        const int c = open((f + "new").c_str(), O_RDWR | O_CREAT | O_EXCL, 0640); struct stat q{}; CHECK(c >= 0 && !fstat(c, &q) && (q.st_mode & 0777) == (0640 & ~umask(022))); close(c); unlink((f + "new").c_str()); unlink(f.c_str());
    }
    // as TI's library asks for them
    CHECK(ti_range(0xAC000000, 0x40000) == 0 && ti_range(0xAC040000, 0x3FC0000) == 1 && ti_range(0xB0400000, 0x1C00000) == 2 && ti_range(0x30E00000, 0xC00) == 3 && ti_range(0xA90000, 0x200) == 4);
    // one page more, one less, a shifted start, nothing, all, the kernel's memory, sizes that wrap
    for (const TiRange& r : kTiRanges) {
        CHECK(ti_range(r.at, r.size + 1) < 0 && ti_range(r.at, r.size + 4096) < 0 && ti_range(r.at + 4096, r.size) < 0 && ti_range(r.at - 4096, r.size) < 0 && ti_range(r.at + 4, r.size - 4) < 0);
        CHECK(ti_range(r.at, 0) < 0 && ti_range(r.at, ~0u) < 0); if (r.size > 4096) CHECK(ti_range(r.at, r.size - 4096) < 0);
    }
    CHECK(ti_range(0, 4096) < 0 && ti_range(0x80000000, 4096) < 0 && ti_range(0xB8000000, 0x20000000) < 0 && ti_range(~0ull, 4096) < 0 && ti_range(0x1AC000000, 0x40000) < 0);
    CHECK(!appMemMap(reinterpret_cast<void*>(0x80000000), 4096) && ti_maps_given() == 0);

    char t[] = "/tmp/ti_access_XXXXXX"; CHECK(mkdtemp(t)); const std::string d = t, sys = d + "/sys", dev = d + "/dev";
    mkdir(dev.c_str(), 0700); mkdir(sys.c_str(), 0700); put(dev + "/mem", ""); put(dev + "/uio3", "");
    { const TiMemory m = open_ti_memory(sys, dev); CHECK(m.fd >= 0 && !m.uio); close(m.fd); }          // no such device: /dev/mem
    mkdir((sys + "/uio3").c_str(), 0700); mkdir((sys + "/uio3/maps").c_str(), 0700); put(sys + "/uio3/name", "accelerator-memory");
    { const TiMemory m = open_ti_memory(sys, dev); CHECK(m.fd < 0 && !m.error.empty()); }              // no maps: no way back to /dev/mem
    for (int i = 0; i < kTiRangeCount; ++i) { const std::string m = sys + "/uio3/maps/map" + std::to_string(i); mkdir(m.c_str(), 0700); char x[32]; std::snprintf(x, 32, "0x%016llx", static_cast<unsigned long long>(kTiRanges[i].at)); put(m + "/addr", x); std::snprintf(x, 32, "0x%x", kTiRanges[i].size); put(m + "/size", x); }
    { const TiMemory m = open_ti_memory(sys, dev); CHECK(m.fd >= 0 && m.uio); close(m.fd); }
    put(sys + "/uio3/maps/map2/addr", "0x0000000080000000");
    { const TiMemory m = open_ti_memory(sys, dev); CHECK(m.fd < 0 && m.error.find("map 2") != std::string::npos); }

    // alone: a second one is refused while the first lives, and not after it was killed
    const std::string lock = d + "/lock"; int p[2]; CHECK(!pipe(p)); const pid_t c = fork();
    if (!c) { const bool ok = hold_alone(lock).empty(); CHECK(write(p[1], ok ? "y" : "n", 1) == 1); pause(); _exit(0); }
    char y = 0; CHECK(read(p[0], &y, 1) == 1 && y == 'y'); CHECK(hold_alone(lock).find("another process") != std::string::npos);
    kill(c, SIGKILL); waitpid(c, nullptr, 0); CHECK(hold_alone(lock).empty()); CHECK(!hold_alone(d + "/none/lock").empty());

    // a semaphore that a dead process holds
    const std::string name = "/ti_access_test_" + std::to_string(getpid()); const char* names[] = {name.c_str(), "/ti_access_test_never_made"};
    sem_t* s = sem_open(name.c_str(), O_CREAT, 0600, 1); CHECK(s != SEM_FAILED && !sem_trywait(s) && sem_trywait(s)); sem_close(s);
    CHECK(drop_semaphores(names, 2).empty()); s = sem_open(name.c_str(), O_CREAT, 0600, 1); CHECK(s != SEM_FAILED && !sem_trywait(s)); sem_close(s); sem_unlink(name.c_str());

    volatile uint32_t reg = 0; CHECK(spinlock_free(&reg, 50)); reg = 1;
    const auto a = std::chrono::steady_clock::now(); CHECK(!spinlock_free(&reg, 50)); CHECK(std::chrono::steady_clock::now() - a < std::chrono::seconds(2));
    std::thread th([&] { std::this_thread::sleep_for(std::chrono::milliseconds(20)); reg = 0; }); CHECK(spinlock_free(&reg, 2000)); th.join();
    std::puts("ti_access: ok"); return 0;
}
