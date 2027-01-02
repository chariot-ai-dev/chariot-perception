// open() in the place of the C library's, for the whole process. TI's library makes its message channels /dev/rpmsgN while it runs and opens
// each at once; they belong to root until udev has given them to our group, some ms later. As root nobody notices. So: there, and only
// there, "not allowed" is tried again for a while. Every other file is opened as ever.
#undef _FORTIFY_SOURCE                          // its inline open() would be in the way
#include <fcntl.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <cerrno>
#include <cstdarg>
#include <cstring>
#include <ctime>

#include "meteor/ti_access.hh"

namespace meteor {
int open_when_allowed(const char* file, int flags, unsigned mode, int limit_ms) {
    for (int waited = 0;; ++waited) {
        const int fd = int(syscall(SYS_openat, AT_FDCWD, file, flags, mode));
        if (fd >= 0 || errno != EACCES || waited >= limit_ms) return fd;
        const timespec ms{0, 1000000}; nanosleep(&ms, nullptr);
    }
}
}  // namespace meteor

extern "C" __attribute__((visibility("default"), used)) int open(const char* file, int flags, ...) {
    unsigned mode = 0;
    if ((flags & O_CREAT) || (flags & O_TMPFILE) == O_TMPFILE) { va_list a; va_start(a, flags); mode = va_arg(a, unsigned); va_end(a); }
    return meteor::open_when_allowed(file, flags, mode, file && !std::strncmp(file, "/dev/rpmsg", 10) ? 1000 : 0);
}
