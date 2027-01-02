// ti_access.hh: what this process may touch of the accelerator, and that it is alone with it.
//
// TI's library maps physical memory through one function of its own, appMemMap, on /dev/mem: with the right to open that, a
// process reaches ALL memory. This file brings an appMemMap of ours, which the library calls in its place (the program
// exports it): the five ranges below, whole and nothing else. They come from the UIO device `accelerator-memory` if the
// board has one (meteor/board/README.md), which needs no right beyond its group; without it from /dev/mem.
#pragma once
#include <cstdint>
#include <string>

namespace meteor {

struct TiRange { uint64_t at; uint32_t size; const char* what; };
// BeagleBone AI-64, TI's vision apps 11.02. The order is that of the UIO device's maps
inline constexpr TiRange kTiRanges[] = {
    {0xAC000000, 0x40000, "log of the cores"}, {0xAC040000, 0x3FC0000, "object descriptors"}, {0xB0400000, 0x1C00000, "run-time log"},
    {0x30E00000, 0x1000, "hardware spinlocks"}, {0x00A90000, 0x1000, "GTC timer"}};
inline constexpr int kTiRangeCount = 5;
inline constexpr char kAcceleratorLock[] = "/run/lock/chair-accelerator.lock";

// Which range this is; -1: none. It must begin where the range begins and end in its last page
int ti_range(uint64_t phys, uint32_t size);

// The device to map from. UIO: `uio` true, map i at offset i pages. fd < 0: `error` says why. `sys`, `dev`: for tests
struct TiMemory { int fd = -1; bool uio = false; std::string error; };
TiMemory open_ti_memory(const std::string& sys = "/sys/class/uio", const std::string& dev = "/dev");

// Holds `file` locked until the process ends. Empty: this process is the only one that holds it
std::string hold_alone(const std::string& file);
// TI's library never removes its semaphores: one that a dead process held stays taken, and the next start waits for ever
std::string drop_semaphores(const char* const* names, int n);
// A hardware spinlock: reading 0 takes it (then it is given back), 1: another has it. false: taken for all of `limit_ms`
bool spinlock_free(volatile uint32_t* reg, int limit_ms);

// All of it, once per process, before TI's library starts. Empty, or what is wrong
std::string take_accelerator(const std::string& lock_file);
// how often TI's library has asked our appMemMap: 0 after a start means that the program does not export it
int ti_maps_given();

// open() that tries again for limit_ms while the answer is "not allowed" (ti_open.cc)
int open_when_allowed(const char* file, int flags, unsigned mode, int limit_ms);

}  // namespace meteor
