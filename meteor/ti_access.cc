#include "meteor/ti_access.hh"

#include <dirent.h>
#include <fcntl.h>
#include <semaphore.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <thread>

namespace meteor {
namespace {
constexpr uint64_t kPage = 4096;
std::atomic<int> given{0};
std::string line(const std::string& file) { std::ifstream f(file); std::string s; std::getline(f, s); return s; }
std::string why(const std::string& what) { return what + ": " + std::strerror(errno); }

const TiMemory& memory() { static const TiMemory m = [] { TiMemory x = open_ti_memory(); if (x.fd < 0) std::fprintf(stderr, "[ti_access] %s\n", x.error.c_str()); return x; }(); return m; }

void* map(uint64_t phys, uint32_t size) {
    const int i = ti_range(phys, size);
    if (i < 0) { std::fprintf(stderr, "[ti_access] REFUSED: physical memory 0x%llx, %u bytes\n", static_cast<unsigned long long>(phys), size); return nullptr; }
    const TiMemory& m = memory(); if (m.fd < 0) return nullptr;
    void* p = mmap(nullptr, kTiRanges[i].size, PROT_READ | PROT_WRITE, MAP_SHARED, m.fd, m.uio ? off_t(uint64_t(i) * kPage) : off_t(phys));
    if (p == MAP_FAILED) { std::fprintf(stderr, "[ti_access] %s\n", why(kTiRanges[i].what).c_str()); return nullptr; }
    return p;
}
}  // namespace

int ti_range(uint64_t phys, uint32_t size) {
    for (int i = 0; i < kTiRangeCount; ++i) if (phys == kTiRanges[i].at) return size && (uint64_t(size) + kPage - 1) / kPage * kPage == kTiRanges[i].size ? i : -1;
    return -1;
}

TiMemory open_ti_memory(const std::string& sys, const std::string& dev) {
    TiMemory m; std::string found;
    if (DIR* d = opendir(sys.c_str())) {
        while (const dirent* e = readdir(d)) if (e->d_name[0] != '.' && line(sys + "/" + e->d_name + "/name") == "accelerator-memory") found = e->d_name;
        closedir(d);
    }
    if (!found.empty()) {                       // it must be OUR list, or a map would show other memory than asked for
        for (int i = 0; i < kTiRangeCount; ++i) {
            const std::string at = sys + "/" + found + "/maps/map" + std::to_string(i); const std::string a = line(at + "/addr"), s = line(at + "/size");
            if (a.empty() || s.empty() || std::strtoull(a.c_str(), nullptr, 16) != kTiRanges[i].at || std::strtoull(s.c_str(), nullptr, 16) != kTiRanges[i].size) { m.error = found + ": its map " + std::to_string(i) + " is not the " + kTiRanges[i].what; return m; }
        }
    }
    m.uio = !found.empty(); const std::string file = m.uio ? dev + "/" + found : dev + "/mem";
    m.fd = open(file.c_str(), O_RDWR | O_SYNC | O_CLOEXEC); if (m.fd < 0) m.error = why(file);
    return m;
}

std::string hold_alone(const std::string& file) {
    int fd = open(file.c_str(), O_RDWR | O_CLOEXEC); if (fd < 0 && errno == ENOENT) fd = open(file.c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0660);
    if (fd < 0) return why(file);
    if (flock(fd, LOCK_EX | LOCK_NB)) { const std::string e = errno == EWOULDBLOCK ? "another process uses the accelerator (" + file + ")" : why(file); close(fd); return e; }
    return {};                                  // never closed: the kernel gives it back when the process ends, in whatever way
}

std::string drop_semaphores(const char* const* names, int n) {
    for (int i = 0; i < n; ++i) if (sem_unlink(names[i]) && errno != ENOENT) return why(std::string("semaphore ") + names[i] + " of an earlier start cannot be removed");
    return {};
}

bool spinlock_free(volatile uint32_t* reg, int limit_ms) {
    for (const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(limit_ms);;) {
        if (!*reg) { *reg = 0; return true; }
        if (std::chrono::steady_clock::now() >= end) return false;
        std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
}

std::string take_accelerator(const std::string& lock_file) {
    if (std::string e = hold_alone(lock_file); !e.empty()) return e;
    static constexpr const char* kSem[] = {"/tiovxsem", "/tiovxsem_data_ref", "/tiovxsem_log_mem"};
    if (std::string e = drop_semaphores(kSem, 3); !e.empty()) return e;
    const TiRange& r = kTiRanges[3]; void* p = map(r.at, r.size); if (!p) return memory().fd < 0 ? memory().error : std::string("no access to the ") + r.what;
    std::string e;
    for (int id : {253, 254, 255})              // those TI's library takes, and waits for without end
        if (!spinlock_free(reinterpret_cast<volatile uint32_t*>(static_cast<char*>(p) + 0x800 + 4 * id), 200)) { e = "hardware spinlock " + std::to_string(id) + " is taken and nobody gives it back: only a restart of the board frees it"; break; }
    munmap(p, r.size); return e;
}

int ti_maps_given() { return given; }

}  // namespace meteor

// in the place of the function of the same name in TI's libtivision_apps.so
extern "C" __attribute__((visibility("default"), used)) void* appMemMap(void* phys, uint32_t size) {
    void* p = meteor::map(reinterpret_cast<uintptr_t>(phys), size); if (p) ++meteor::given; return p;
}
