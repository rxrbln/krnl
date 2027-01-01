// Standard C99 and POSIX libc extensions (ctype, strto*, time, net, signal)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "internal.h"
#include "common/ipv6.h"
#include "common/ring_client.h"
#include "abi/syscall.h"
#include "abi/vdso.h"
#include "libc/arpa/inet.h"
#include "libc/assert.h"
#include "libc/ctype.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/ifaddrs.h"
#include "libc/math.h"
#include "libc/net/if.h"
#include "libc/netdb.h"
#include "libc/netinet/in.h"
#include "libc/poll.h"
#include "libc/pwd.h"
#include "libc/signal.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/epoll.h"
#include "libc/sys/file.h"
#include "libc/sys/ioctl.h"
#include "libc/sys/random.h"
#include "libc/sys/socket.h"
#include "libc/sys/stat.h"
#include "libc/sys/sysinfo.h"
#include "libc/sys/time.h"
#include "libc/sys/utsname.h"
#include "libc/termios.h"
#include "libc/time.h"
#include "libc/unistd.h"

#include <stdarg.h>
#include <stdint.h>

krnl_libc::Lock krnl_libc::g_clock_lock;

extern "C" {

static __thread int t_errno;
int* __errno_location(void) { return &t_errno; }
int h_errno = 0;

void __krnl_assert_fail(const char* expr, const char* file, int line) {
    fprintf(stderr, "Assertion failed: %s (%s:%d)\n", expr ? expr : "", file ? file : "", line);
    abort();
}

// ctype
int isspace(int c) { return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\v' || c == '\f'; }
int isdigit(int c) { return c >= '0' && c <= '9'; }
int isxdigit(int c) { return isdigit(c) || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'); }
int isupper(int c) { return c >= 'A' && c <= 'Z'; }
int islower(int c) { return c >= 'a' && c <= 'z'; }
int isalpha(int c) { return isupper(c) || islower(c); }
int isalnum(int c) { return isalpha(c) || isdigit(c); }
int isprint(int c) { return c >= 0x20 && c <= 0x7E; }
int isgraph(int c) { return c >= 0x21 && c <= 0x7E; }
int iscntrl(int c) { return (c >= 0 && c < 0x20) || c == 0x7F; }
int ispunct(int c) { return isgraph(c) && !isalnum(c); }
int toupper(int c) { return islower(c) ? (c - 'a' + 'A') : c; }
int tolower(int c) { return isupper(c) ? (c - 'A' + 'a') : c; }

// String extensions
size_t strnlen(const char* s, size_t maxlen) {
    size_t n = 0;
    while (n < maxlen && s[n] != '\0') ++n;
    return n;
}

int strcasecmp(const char* a, const char* b) {
    while (*a && *b) {
        const int ca = tolower(static_cast<unsigned char>(*a));
        const int cb = tolower(static_cast<unsigned char>(*b));
        if (ca != cb) return ca - cb;
        ++a; ++b;
    }
    return tolower(static_cast<unsigned char>(*a)) - tolower(static_cast<unsigned char>(*b));
}

int strncasecmp(const char* a, const char* b, size_t n) {
    for (size_t i = 0; i < n; ++i) {
        const int ca = tolower(static_cast<unsigned char>(a[i]));
        const int cb = tolower(static_cast<unsigned char>(b[i]));
        if (ca != cb) return ca - cb;
        if (ca == 0) return 0;
    }
    return 0;
}

char* strncpy(char* dst, const char* src, size_t n) {
    size_t i = 0;
    for (; i < n && src[i] != '\0'; ++i) dst[i] = src[i];
    for (; i < n; ++i) dst[i] = '\0';
    return dst;
}

char* strcat(char* dst, const char* src) {
    char* p = dst;
    while (*p) ++p;
    while ((*p++ = *src++) != '\0') {}
    return dst;
}

char* strncat(char* dst, const char* src, size_t n) {
    char* p = dst;
    while (*p) ++p;
    size_t i = 0;
    while (i < n && src[i] != '\0') { p[i] = src[i]; ++i; }
    p[i] = '\0';
    return dst;
}

char* strrchr(const char* s, int c) {
    const char* last = nullptr;
    for (;; ++s) {
        if (*s == static_cast<char>(c)) last = s;
        if (*s == '\0') break;
    }
    return const_cast<char*>(last);
}

char* strstr(const char* haystack, const char* needle) {
    if (!*needle) return const_cast<char*>(haystack);
    const size_t nlen = strlen(needle);
    for (; *haystack; ++haystack) {
        if (*haystack == *needle && strncmp(haystack, needle, nlen) == 0) {
            return const_cast<char*>(haystack);
        }
    }
    return nullptr;
}

char* strpbrk(const char* s, const char* accept) {
    for (; *s; ++s) {
        if (strchr(accept, *s)) return const_cast<char*>(s);
    }
    return nullptr;
}

size_t strspn(const char* s, const char* accept) {
    size_t n = 0;
    while (s[n] && strchr(accept, s[n])) ++n;
    return n;
}

size_t strcspn(const char* s, const char* reject) {
    size_t n = 0;
    while (s[n] && !strchr(reject, s[n])) ++n;
    return n;
}

char* strdup(const char* s) {
    const size_t n = strlen(s) + 1;
    auto* p = static_cast<char*>(malloc(n));
    if (p) memcpy(p, s, n);
    return p;
}

char* strndup(const char* s, size_t n) {
    const size_t len = strnlen(s, n);
    auto* p = static_cast<char*>(malloc(len + 1));
    if (p) { memcpy(p, s, len); p[len] = '\0'; }
    return p;
}

void* memchr(const void* s, int c, size_t n) {
    const auto* p = static_cast<const unsigned char*>(s);
    for (size_t i = 0; i < n; ++i) {
        if (p[i] == static_cast<unsigned char>(c)) return const_cast<unsigned char*>(p + i);
    }
    return nullptr;
}

char* strerror(int errnum) {
    switch (errnum) {
    case 0:             return const_cast<char*>("Success");
    case EPERM:         return const_cast<char*>("Operation not permitted");
    case ENOENT:        return const_cast<char*>("No such file or directory");
    case ESRCH:         return const_cast<char*>("No such process");
    case EINTR:         return const_cast<char*>("Interrupted system call");
    case EIO:           return const_cast<char*>("I/O error");
    case ENXIO:         return const_cast<char*>("No such device or address");
    case E2BIG:         return const_cast<char*>("Argument list too long");
    case ENOEXEC:       return const_cast<char*>("Exec format error");
    case EBADF:         return const_cast<char*>("Bad file descriptor");
    case ECHILD:        return const_cast<char*>("No child processes");
    case EAGAIN:        return const_cast<char*>("Resource temporarily unavailable");
    case ENOMEM:        return const_cast<char*>("Out of memory");
    case EACCES:        return const_cast<char*>("Permission denied");
    case EFAULT:        return const_cast<char*>("Bad address");
    case EBUSY:         return const_cast<char*>("Device or resource busy");
    case EEXIST:        return const_cast<char*>("File exists");
    case EXDEV:         return const_cast<char*>("Invalid cross-device link");
    case ENODEV:        return const_cast<char*>("No such device");
    case ENOTDIR:       return const_cast<char*>("Not a directory");
    case EISDIR:        return const_cast<char*>("Is a directory");
    case EINVAL:        return const_cast<char*>("Invalid argument");
    case ENFILE:        return const_cast<char*>("Too many open files in system");
    case EMFILE:        return const_cast<char*>("Too many open files");
    case ENOTTY:        return const_cast<char*>("Inappropriate ioctl for device");
    case ETXTBSY:       return const_cast<char*>("Text file busy");
    case EFBIG:         return const_cast<char*>("File too large");
    case ENOSPC:        return const_cast<char*>("No space left on device");
    case ESPIPE:        return const_cast<char*>("Illegal seek");
    case EROFS:         return const_cast<char*>("Read-only file system");
    case EPIPE:         return const_cast<char*>("Broken pipe");
    case EDOM:          return const_cast<char*>("Numerical argument out of domain");
    case ERANGE:        return const_cast<char*>("Numerical result out of range");
    case EDEADLK:       return const_cast<char*>("Resource deadlock avoided");
    case ENAMETOOLONG:  return const_cast<char*>("File name too long");
    case ENOLCK:        return const_cast<char*>("No locks available");
    case ENOSYS:        return const_cast<char*>("Function not implemented");
    case ENOTEMPTY:     return const_cast<char*>("Directory not empty");
    case ELOOP:         return const_cast<char*>("Too many levels of symbolic links");
    case EOVERFLOW:     return const_cast<char*>("Value too large for defined data type");
    case EILSEQ:        return const_cast<char*>("Invalid or incomplete multibyte or wide character");
    case EMSGSIZE:      return const_cast<char*>("Message too long");
    case EOPNOTSUPP:    return const_cast<char*>("Operation not supported");
    case EAFNOSUPPORT:  return const_cast<char*>("Address family not supported by protocol");
    case EADDRINUSE:    return const_cast<char*>("Address already in use");
    case EADDRNOTAVAIL: return const_cast<char*>("Cannot assign requested address");
    case ENETDOWN:      return const_cast<char*>("Network is down");
    case ENETUNREACH:   return const_cast<char*>("Network is unreachable");
    case ECONNRESET:    return const_cast<char*>("Connection reset by peer");
    case ENOBUFS:       return const_cast<char*>("No buffer space available");
    case EISCONN:       return const_cast<char*>("Transport endpoint is already connected");
    case ENOTCONN:      return const_cast<char*>("Transport endpoint is not connected");
    case ETIMEDOUT:     return const_cast<char*>("Connection timed out");
    case ECONNREFUSED:  return const_cast<char*>("Connection refused");
    case EHOSTUNREACH:  return const_cast<char*>("No route to host");
    case EINPROGRESS:   return const_cast<char*>("Operation now in progress");
    case ENOMEDIUM:     return const_cast<char*>("No medium found");
    default:            return const_cast<char*>("Unknown error");
    }
}

// PRNG & bsearch & atexit
static uint64_t g_rand_state = 1;
void srand(unsigned int seed) { g_rand_state = seed ? seed : 1u; }
// The high 31 bits of a 64-bit linear congruential generator (Knuth's MMIX multiplier): 0 .. RAND_MAX
int rand(void) {
    g_rand_state = g_rand_state * 6364136223846793005ull + 1442695040888963407ull;
    return static_cast<int>(g_rand_state >> 33);
}

void* bsearch(const void* key, const void* base, size_t nmemb, size_t size,
              int (*compar)(const void*, const void*)) {
    size_t lo = 0, hi = nmemb;
    while (lo < hi) {
        const size_t mid = lo + (hi - lo) / 2;
        const void* elem = static_cast<const char*>(base) + mid * size;
        const int cmp = compar(key, elem);
        if (cmp == 0) return const_cast<void*>(elem);
        if (cmp < 0) hi = mid;
        else lo = mid + 1;
    }
    return nullptr;
}


// Time & clock
static uint64_t parse_kv_u64(const char* buf, const char* key) {
    const char* p = buf;
    if (key && key[0]) {
        const char* found = strstr(buf, key);
        if (found) p = found + strlen(key);
    }
    while (*p && (*p < '0' || *p > '9')) ++p;
    uint64_t val = 0;
    while (*p >= '0' && *p <= '9') {
        val = val * 10ULL + static_cast<uint64_t>(*p - '0');
        ++p;
    }
    return val;
}

static uint64_t read_kv_u64_path(const char* path, const char* key) {
    char buf[96]{};
    const ssize_t n = readfile(AT_FDCWD, path, buf, sizeof(buf) - 1, 0);
    if (n <= 0) return 0;
    buf[n] = '\0';
    return parse_kv_u64(buf, key);
}

// Microseconds since 1970: the uptime plus an offset that follows the hardware clock, which counts whole
// seconds, only when it was set. So the time runs evenly, up to a second off.
static uint64_t real_time_us(uint64_t up) {
    constexpr uint64_t kSecond = 1000000u;
    static uint64_t offset = 0, checked = 0;
    const krnl_libc::Guard g(krnl_libc::g_clock_lock);
    if (offset == 0 || up - checked >= kSecond) {
        const uint64_t hw = read_kv_u64_path("/dev/rtc", "epoch=") * kSecond, now = offset + up;
        if (hw && (now + kSecond < hw || now > hw + 2 * kSecond)) offset = hw - up;
        checked = up;
    }
    return offset + up;
}

int clock_gettime(clockid_t clk_id, struct timespec* tp) {
    if (!tp) { errno = EINVAL; return -1; }
    uint64_t sec = 0;
    uint32_t nsec = 0;
    if (!usr::clock_monotonic(krnl_libc::ring(), &sec, &nsec)) {
        const uint64_t up = read_kv_u64_path("/dev/time", "us=");
        sec = up / 1000000u;
        nsec = static_cast<uint32_t>(up % 1000000u) * 1000u;
    }
    if (clk_id != CLOCK_REALTIME) {
        tp->tv_sec = static_cast<time_t>(sec);
        tp->tv_nsec = static_cast<long>(nsec);
        return 0;
    }
    const uint64_t up_us = sec * 1000000ULL + (nsec / 1000u);
    const uint64_t rt_us = real_time_us(up_us);
    tp->tv_sec = static_cast<time_t>(rt_us / 1000000u);
    tp->tv_nsec = static_cast<long>(rt_us % 1000000u) * 1000L + static_cast<long>(nsec % 1000u);
    return 0;
}

int gettimeofday(struct timeval* tv, struct timezone* tz) {
    if (tv) {
        struct timespec ts{};
        clock_gettime(CLOCK_REALTIME, &ts);
        tv->tv_sec = ts.tv_sec;
        tv->tv_usec = static_cast<suseconds_t>(ts.tv_nsec / 1000L);
    }
    if (tz) { tz->tz_minuteswest = 0; tz->tz_dsttime = 0; }
    return 0;
}

time_t time(time_t* tloc) {
    struct timespec ts{};
    clock_gettime(CLOCK_REALTIME, &ts);
    if (tloc) *tloc = ts.tv_sec;
    return ts.tv_sec;
}

// POSIX misc
int select(int nfds, fd_set* readfds, fd_set* writefds, fd_set* exceptfds, struct timeval* timeout) {
    int count = 0;
    if (nfds < 0 || nfds > FD_SETSIZE || (timeout && (timeout->tv_sec < 0 || timeout->tv_usec < 0 || timeout->tv_usec >= 1000000))) {
        errno = EINVAL;
        return -1;
    }
    auto* pfds = static_cast<struct pollfd*>(calloc(nfds > 0 ? static_cast<size_t>(nfds) : 1u, sizeof(struct pollfd)));
    if (!pfds) {
        errno = ENOMEM;
        return -1;
    }
    for (int fd = 0; fd < nfds; ++fd) {
        int16_t ev = 0;
        if (readfds && FD_ISSET(fd, readfds))   ev |= POLLIN;
        if (writefds && FD_ISSET(fd, writefds)) ev |= POLLOUT;
        // There is no urgent-data event yet. Still reject invalid exception-only descriptors.
        if (!ev && exceptfds && FD_ISSET(fd, exceptfds) && fcntl(fd, F_GETFD) < 0) {
            free(pfds);
            errno = EBADF;
            return -1;
        }
        if (ev) { pfds[count].fd = fd; pfds[count].events = ev; pfds[count].revents = 0; ++count; }
    }
    // Split long waits into whole-second chunks before converting to milliseconds.
    time_t seconds = timeout ? timeout->tv_sec : 0;
    constexpr int chunk = INT32_MAX / 1000 - 1;
    int rc;
    do {
        const int part = seconds > chunk ? chunk : static_cast<int>(seconds);
        seconds -= part;
        const int ms = timeout ? part * 1000 + (seconds ? 0 : (timeout->tv_usec + 999) / 1000) : -1;
        rc = poll(pfds, static_cast<nfds_t>(count), ms);
    } while (!rc && seconds);
    int ready = rc < 0 ? -1 : 0;
    for (int i = 0; i < count && rc > 0; ++i) if (pfds[i].revents & POLLNVAL) ready = -1, errno = EBADF;
    if (ready == 0) {
        if (readfds)   FD_ZERO(readfds);
        if (writefds)  FD_ZERO(writefds);
        if (exceptfds) FD_ZERO(exceptfds);
        for (int i = 0; i < count; ++i) { // reading or writing after a hang-up does not wait
            const auto done = [&](short event) { return (pfds[i].events & event) && (pfds[i].revents & (event | POLLHUP)); };
            if (done(POLLIN))  { FD_SET(pfds[i].fd, readfds); ++ready; }
            if (done(POLLOUT)) { FD_SET(pfds[i].fd, writefds); ++ready; }
        }
    }
    free(pfds);
    return ready;
}

static int terminal_error(int32_t status) {
    if (status >= 0) return status;
    if (status == abi::kErrNotImpl) errno = ENOTSUP;
    else if (status == abi::kErrReset) errno = EINTR;
    else errno = krnl_libc::err_to_errno(status, EIO);
    return -1;
}

static int record_lock(int fd, int cmd, struct flock* lock) {
    if (!lock) { errno = EFAULT; return -1; }
    if (lock->l_type < F_RDLCK || lock->l_type > F_UNLCK) { errno = EINVAL; return -1; }
    off_t base = 0;
    if (lock->l_whence == SEEK_CUR) {
        base = lseek(fd, 0, SEEK_CUR);
        if (base < 0) return -1;
    } else if (lock->l_whence == SEEK_END) {
        struct stat st;
        if (fstat(fd, &st)) return -1;
        base = st.st_size;
    } else if (lock->l_whence != SEEK_SET) { errno = EINVAL; return -1; }
    off_t first, last = INT64_MAX;
    const off_t len = lock->l_len;
    if (__builtin_add_overflow(base, lock->l_start, &first)) { errno = EOVERFLOW; return -1; }
    if (first < 0) { errno = EINVAL; return -1; }
    if (len < 0) {
        last = first - 1;
        first += len;
        if (first < 0) { errno = EINVAL; return -1; }
    } else if (len && __builtin_add_overflow(first, len - 1, &last)) { errno = EOVERFLOW; return -1; }
    abi::FileLock q{static_cast<uint64_t>(first), static_cast<uint64_t>(last), static_cast<uint32_t>(lock->l_type), 0};
    const auto op = cmd == F_GETLK ? abi::FileControl::kGetLock : abi::FileControl::kSetLock;
    for (;;) {
        const int32_t r = krnl_libc::file_control(fd, nullptr, op, &q, sizeof(q));
        if (r == 0) break;
        if (r == abi::kErrWouldBlock && cmd == F_SETLKW) {
            if (usleep(10000)) return -1;
            continue;
        }
        errno = r == abi::kErrNoMem ? ENOLCK : r == abi::kErrNotImpl ? ENOTSUP : krnl_libc::err_to_errno(r, EINVAL);
        return -1;
    }
    if (cmd == F_GETLK) {
        lock->l_type = q.type;
        if (q.type != F_UNLCK) {
            lock->l_whence = SEEK_SET;
            lock->l_start = q.first;
            lock->l_len = q.last == INT64_MAX ? 0 : q.last - q.first + 1;
            lock->l_pid = q.pid;
        }
    }
    return 0;
}

int fcntl(int fd, int cmd, ...) {
    static_assert(O_RDWR == (abi::kOpenRead | abi::kOpenWrite) && O_APPEND == abi::kOpenAppend);
    const int32_t status = krnl_libc::file_status(fd, abi::kStatusGet);
    if (status < 0) {
        errno = EBADF;
        return -1;
    }
    va_list ap;
    va_start(ap, cmd);
    if (cmd == F_GETLK || cmd == F_SETLK || cmd == F_SETLKW) {
        auto* lock = va_arg(ap, struct flock*);
        va_end(ap);
        return record_lock(fd, cmd, lock);
    }
    const int arg = cmd == F_SETFL || cmd == F_DUPFD || cmd == F_DUPFD_CLOEXEC || cmd == F_SETFD ? va_arg(ap, int) : 0;
    va_end(ap);
    const int access = krnl_libc::is_sock(fd) ? O_RDWR : status & (O_RDWR | O_APPEND);
    switch (cmd) {
    case F_DUPFD: return krnl_libc::dup_from(fd, arg);
    case F_DUPFD_CLOEXEC: return krnl_libc::dup_from(fd, arg, true);
    case F_GETFD: return static_cast<uint32_t>(status) & abi::kOpenCloseOnExec ? FD_CLOEXEC : 0;
    case F_SETFD:
        (void)krnl_libc::file_status(fd, abi::kStatusSetFd | (arg & FD_CLOEXEC ? abi::kOpenCloseOnExec : 0u)); // is open
        return 0;
    case F_GETFL: return access | (static_cast<uint32_t>(status) & abi::kStatusNonBlock ? O_NONBLOCK : 0);
    case F_SETFL:
        if ((arg ^ access) & O_APPEND) break;
        if (krnl_libc::file_status(fd, abi::kStatusSet | (arg & O_NONBLOCK ? abi::kStatusNonBlock : 0u)) >= 0) return 0;
        errno = ENOMEM;
        return -1;
    default: break;
    }
    errno = EINVAL;
    return -1;
}

int flock(int fd, int operation) {
    const int mode = operation & ~LOCK_NB;
    struct flock fl{};
    fl.l_whence = SEEK_SET;
    fl.l_start = 0;
    fl.l_len = 0;
    if (mode == LOCK_SH) fl.l_type = F_RDLCK;
    else if (mode == LOCK_EX) fl.l_type = F_WRLCK;
    else if (mode == LOCK_UN) fl.l_type = F_UNLCK;
    else {
        errno = EINVAL;
        return -1;
    }
    const int cmd = (operation & LOCK_NB) ? F_SETLK : F_SETLKW;
    const int r = fcntl(fd, cmd, &fl);
    if (r < 0 && errno == EAGAIN) errno = EWOULDBLOCK;
    return r;
}

ssize_t getrandom(void* buf, size_t buflen, unsigned int flags) {
    (void)flags;
    if (!buf && buflen) {
        errno = EFAULT;
        return -1;
    }
    if (buflen == 0) return 0;
    const int fd = open("/dev/urandom", O_RDONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    size_t got = 0;
    while (got < buflen) {
        const ssize_t r = read(fd, static_cast<uint8_t*>(buf) + got, buflen - got);
        if (r < 0) {
            if (errno == EINTR) continue;
            const int err = errno;
            close(fd);
            errno = err;
            return got > 0 ? static_cast<ssize_t>(got) : -1;
        }
        if (r == 0) break;
        got += static_cast<size_t>(r);
    }
    close(fd);
    return static_cast<ssize_t>(got);
}

int ioctl(int fd, unsigned long request, ...) {
    if (request == TIOCSCTTY || request == TIOCNOTTY) {
        const auto cmd = request == TIOCSCTTY ? abi::TtyControl::kSetControlling : abi::TtyControl::kDetachControlling;
        return terminal_error(krnl_libc::tty_control(fd, cmd, nullptr, 0));
    }
    if (request != TIOCGWINSZ && request != TIOCSWINSZ && request != FIONBIO) {
        const int32_t status = krnl_libc::file_status(fd, abi::kStatusGet);
        return terminal_error(status < 0 ? status : abi::kErrNotTty);
    }
    va_list ap;
    va_start(ap, request);
    if (request == FIONBIO) {
        const int* enabled = va_arg(ap, int*);
        va_end(ap);
        if (!enabled) { errno = EFAULT; return -1; }
        const int flags = fcntl(fd, F_GETFL);
        return flags < 0 ? -1 : fcntl(fd, F_SETFL, (flags & ~O_NONBLOCK) | (*enabled ? O_NONBLOCK : 0));
    }
    auto* size = va_arg(ap, struct winsize*);
    va_end(ap);
    if (!size) { errno = EFAULT; return -1; }
    const bool set = request == TIOCSWINSZ;
    abi::TtyWindow window{};
    if (set) window = {size->ws_row, size->ws_col, size->ws_xpixel, size->ws_ypixel};
    const auto cmd = set ? abi::TtyControl::kSetWindow : abi::TtyControl::kGetWindow;
    const int32_t status = krnl_libc::tty_control(fd, cmd, &window, sizeof(window), set);
    if (status == 0 && !set) *size = {window.rows, window.cols, window.xpixel, window.ypixel};
    return terminal_error(status);
}

int isatty(int fd) {
    auto sq = usr::make_sqe(abi::OpCode::kIsatty, static_cast<uint32_t>(fd), 0, 0, abi::kIsattyPosix, 2);
    sq.flags = abi::kSqeFlagWaitReply;
    const int32_t status = usr::ring_call(krnl_libc::ring(), sq);
    if (status == 1) return 1;
    (void)terminal_error(status < 0 ? status : abi::kErrNotTty);
    return 0;
}

// The kernel has one pair of ids for each process.
static uint32_t ids(void) {
    return static_cast<uint32_t>(usr::ring_call(krnl_libc::ring(), usr::make_sqe(abi::OpCode::kSetUid, UINT32_MAX, 0, 0, 0, 2)));
}
static int set_ids(uint32_t uid, uint32_t gid) {
    const int32_t r = uid > 0xFFFFu || gid > 0xFFFFu ? static_cast<int32_t>(abi::kErrInval)
        : usr::ring_call(krnl_libc::ring(), usr::make_sqe(abi::OpCode::kSetUid, uid, 0, 0, gid, 2));
    if (r == 0) return 0;
    errno = krnl_libc::err_to_errno(r, EINVAL);
    return -1;
}
uid_t getuid(void) { return ids() & 0xFFFFu; }
uid_t geteuid(void) { return getuid(); }
gid_t getgid(void) { return ids() >> 16; }
gid_t getegid(void) { return getgid(); }
int setuid(uid_t uid) { return uid == getuid() ? 0 : set_ids(uid, getgid()); }
int setgid(gid_t gid) { return gid == getgid() ? 0 : set_ids(getuid(), gid); }

static int32_t groups_call(uint32_t op, uint16_t* list, uint32_t n) {
    return usr::ring_call(krnl_libc::ring(), usr::make_sqe(abi::OpCode::kGroups, 0, reinterpret_cast<uintptr_t>(list), n, op, 2));
}

int getgroups(int size, gid_t* list) {
    const int32_t n = groups_call(abi::kGroupsGet, nullptr, 0);
    if (size == 0 || n <= 0) return n;
    if (size < n) { errno = EINVAL; return -1; }
    auto* const ids16 = static_cast<uint16_t*>(malloc(static_cast<size_t>(n) * sizeof(uint16_t)));
    if (!ids16) { errno = ENOMEM; return -1; }
    const bool ok = groups_call(abi::kGroupsGet, ids16, static_cast<uint32_t>(n)) == n;
    for (int32_t i = 0; ok && i < n; ++i) list[i] = ids16[i];
    free(ids16);
    if (!ok) errno = EINVAL;
    return ok ? n : -1;
}

int setgroups(size_t size, const gid_t* list) {
    if (size > 0x10000u) { errno = EINVAL; return -1; }
    auto* const ids16 = static_cast<uint16_t*>(malloc(size * sizeof(uint16_t) + 1));
    if (!ids16) { errno = ENOMEM; return -1; }
    int32_t r = 0;
    for (size_t i = 0; i < size; ++i) {
        if (list[i] > 0xFFFFu) r = abi::kErrInval;
        ids16[i] = static_cast<uint16_t>(list[i]);
    }
    if (r == 0) r = groups_call(abi::kGroupsSet, ids16, static_cast<uint32_t>(size));
    free(ids16);
    if (r == 0) return 0;
    errno = krnl_libc::err_to_errno(r, EINVAL);
    return -1;
}

int access(const char* path, int mode) {
    struct stat st{};
    if (!path) { errno = EFAULT; return -1; }
    if (stat(path, &st) != 0) return -1;
    abi::FileAttributes a{};
    if (mode == F_OK || krnl_libc::file_control(-1, path, abi::FileControl::kStat, &a, sizeof(a)) < 0) return 0;
    const uint32_t uid = getuid(), want = static_cast<uint32_t>(mode) & 7u;
    uint32_t bits = a.mode;
    if (uid == 0) bits = 6u | ((a.mode & 0111u) != 0 || S_ISDIR(st.st_mode) ? 1u : 0u);
    else if (uid == a.uid) bits >>= 6;
    else if (usr::ring_call(krnl_libc::ring(), usr::make_sqe(abi::OpCode::kGroups, static_cast<uint32_t>(getpid()), 0, a.gid, abi::kGroupsTest, 2)) > 0) bits >>= 3;
    if ((bits & want) == want) return 0;
    errno = EACCES;
    return -1;
}

int gethostname(char* name, size_t len) {
    abi::SystemName info{};
    if (!name || !len || usr::ring_call(krnl_libc::ring(), usr::make_sqe(abi::OpCode::kUname, 0,
            reinterpret_cast<uintptr_t>(&info), sizeof(info), 0, 0)) < 0) {
        errno = EINVAL;
        return -1;
    }
    strncpy(name, info.nodename, len);
    if (len <= strlen(info.nodename)) {
        errno = ENAMETOOLONG;
        return -1;
    }
    return 0;
}

// Byte order & inet helpers
uint16_t htons(uint16_t v) {
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
    return v;
#else
    return static_cast<uint16_t>((v >> 8) | (v << 8));
#endif
}
uint16_t ntohs(uint16_t v) { return htons(v); }
uint32_t htonl(uint32_t v) {
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
    return v;
#else
    return ((v & 0x000000FFu) << 24) | ((v & 0x0000FF00u) << 8) |
           ((v & 0x00FF0000u) >> 8)  | ((v & 0xFF000000u) >> 24);
#endif
}
uint32_t ntohl(uint32_t v) { return htonl(v); }

int inet_aton(const char* cp, struct in_addr* inp) {
    if (!cp) return 0;
    uint32_t parts[4]{};
    const char* p = cp;
    for (int i = 0; i < 4; ++i) {
        if (!isdigit(static_cast<unsigned char>(*p))) return 0;
        uint32_t v = 0;
        while (isdigit(static_cast<unsigned char>(*p))) {
            v = v * 10u + static_cast<uint32_t>(*p++ - '0');
            if (v > 255u) return 0;
        }
        parts[i] = v;
        if (i < 3) { if (*p++ != '.') return 0; }
    }
    if (*p != '\0') return 0;
    const uint32_t host = (parts[0] << 24) | (parts[1] << 16) | (parts[2] << 8) | parts[3];
    if (inp) inp->s_addr = htonl(host);
    return 1;
}

in_addr_t inet_addr(const char* cp) {
    struct in_addr a{};
    return inet_aton(cp, &a) ? a.s_addr : INADDR_NONE;
}

char* inet_ntoa(struct in_addr in) {
    static char buf[16];
    return const_cast<char*>(inet_ntop(AF_INET, &in, buf, sizeof(buf)));
}

const in6_addr in6addr_any = IN6ADDR_ANY_INIT;
const in6_addr in6addr_loopback = IN6ADDR_LOOPBACK_INIT;

int inet_pton(int af, const char* src, void* dst) {
    if (!src || !dst) return 0;
    if (af == AF_INET) {
        in_addr ip;
        if (!inet_aton(src, &ip)) return 0;
        memcpy(dst, &ip, sizeof(ip));
        return 1;
    }
    if (af != AF_INET6) { errno = EAFNOSUPPORT; return -1; }
    return usr::parse_ip6(src, strlen(src), static_cast<uint8_t*>(dst),
        [](const char* p, size_t n, uint8_t* tail) {
            in_addr addr;
            if (n >= INET_ADDRSTRLEN || !inet_aton(p, &addr)) return false;
            memcpy(tail, &addr, 4);
            return true;
        });
}

const char* inet_ntop(int af, const void* src, char* dst, socklen_t size) {
    if (!src || !dst) return nullptr;
    char text[INET6_ADDRSTRLEN];
    if (af == AF_INET) {
        uint32_t ip;
        memcpy(&ip, src, sizeof(ip));
        const uint32_t h = ntohl(ip);
        snprintf(text, sizeof(text), "%u.%u.%u.%u", h >> 24, (h >> 16) & 255u, (h >> 8) & 255u, h & 255u);
    } else if (af == AF_INET6) {
        char* p = text;
        usr::format_ip6(static_cast<const uint8_t*>(src), [&](char c) { *p++ = c; });
        *p = 0;
    } else { errno = EAFNOSUPPORT; return nullptr; }
    const size_t n = strlen(text) + 1;
    if (n > size) { errno = ENOSPC; return nullptr; }
    memcpy(dst, text, n);
    return dst;
}

struct hostent* gethostbyname(const char* name) {
    static struct hostent he{};
    static char hname[64]{};
    static uint32_t addr_be = 0;
    static char* addr_list[2]{ reinterpret_cast<char*>(&addr_be), nullptr };
    static char* aliases[1]{ nullptr };
    if (!name) return nullptr;
    struct in_addr ia{};
    if (inet_aton(name, &ia)) {
        addr_be = ia.s_addr;
    } else if (strcmp(name, "localhost") == 0 || strcmp(name, "krnl") == 0) {
        addr_be = htonl(0x7F000001u);
    } else if (dns_resolve(name, &addr_be) != 0) {
        return nullptr;
    }
    strncpy(hname, name, sizeof(hname) - 1);
    hname[sizeof(hname) - 1] = '\0';
    he.h_name = hname;
    he.h_aliases = aliases;
    he.h_addrtype = AF_INET;
    he.h_length = 4;
    he.h_addr_list = addr_list;
    return &he;
}

struct hostent* gethostbyaddr(const void* /*addr*/, socklen_t /*len*/, int /*type*/) { return nullptr; }

int getaddrinfo(const char* node, const char* service,
                const struct addrinfo* hints, struct addrinfo** res) {
    if (!res) return EAI_FAIL;
    *res = nullptr;
    const int family = hints ? hints->ai_family : AF_UNSPEC;
    const int socktype = hints ? hints->ai_socktype : 0;
    const int protocol = hints ? hints->ai_protocol : 0;
    const int flags = hints ? hints->ai_flags : 0;
    if (family != AF_UNSPEC && family != AF_INET && family != AF_INET6) return EAI_FAMILY;

    uint16_t port = 0;
    if (service && service[0]) {
        char* end = nullptr;
        unsigned long p = strtoul(service, &end, 10);
        if (end && *end == '\0' && p <= 65535ul) {
            port = static_cast<uint16_t>(p);
        } else if (strcmp(service, "http") == 0) {
            port = 80;
        } else if (strcmp(service, "https") == 0) {
            port = 443;
        } else if (strcmp(service, "ssh") == 0) {
            port = 22;
        } else if (strcmp(service, "dns") == 0 || strcmp(service, "domain") == 0) {
            port = 53;
        } else {
            return EAI_SERVICE;
        }
    }

    struct sockaddr_storage ss{};
    socklen_t alen = 0;
    int out_family = AF_INET;
    if (!node || !node[0]) {
        if (family == AF_INET6) {
            auto* sa6 = reinterpret_cast<struct sockaddr_in6*>(&ss);
            sa6->sin6_family = AF_INET6;
            sa6->sin6_port = htons(port);
            if (!(flags & AI_PASSIVE)) sa6->sin6_addr.s6_addr[15] = 1;
            alen = sizeof(*sa6);
            out_family = AF_INET6;
        } else {
            auto* sa4 = reinterpret_cast<struct sockaddr_in*>(&ss);
            sa4->sin_family = AF_INET;
            sa4->sin_port = htons(port);
            sa4->sin_addr.s_addr = (flags & AI_PASSIVE) ? htonl(INADDR_ANY) : htonl(0x7F000001u);
            alen = sizeof(*sa4);
            out_family = AF_INET;
        }
    } else {
        struct in6_addr ia6{};
        struct in_addr ia4{};
        if (family != AF_INET && inet_pton(AF_INET6, node, &ia6) == 1) {
            auto* sa6 = reinterpret_cast<struct sockaddr_in6*>(&ss);
            sa6->sin6_family = AF_INET6;
            sa6->sin6_port = htons(port);
            sa6->sin6_addr = ia6;
            alen = sizeof(*sa6);
            out_family = AF_INET6;
        } else if (family != AF_INET6 && inet_aton(node, &ia4)) {
            auto* sa4 = reinterpret_cast<struct sockaddr_in*>(&ss);
            sa4->sin_family = AF_INET;
            sa4->sin_port = htons(port);
            sa4->sin_addr = ia4;
            alen = sizeof(*sa4);
            out_family = AF_INET;
        } else if ((flags & AI_NUMERICHOST) != 0) {
            return EAI_NONAME;
        } else if (family != AF_INET6) {
            uint32_t addr_be = 0;
            if (strcmp(node, "localhost") == 0 || strcmp(node, "krnl") == 0) {
                addr_be = htonl(0x7F000001u);
            } else if (dns_resolve(node, &addr_be) != 0) {
                return EAI_NONAME;
            }
            auto* sa4 = reinterpret_cast<struct sockaddr_in*>(&ss);
            sa4->sin_family = AF_INET;
            sa4->sin_port = htons(port);
            sa4->sin_addr.s_addr = addr_be;
            alen = sizeof(*sa4);
            out_family = AF_INET;
        } else {
            return EAI_NONAME;
        }
    }

    auto* ai = static_cast<struct addrinfo*>(calloc(1, sizeof(struct addrinfo)));
    auto* sa = static_cast<struct sockaddr*>(malloc(alen));
    if (!ai || !sa) {
        free(ai);
        free(sa);
        return EAI_MEMORY;
    }
    memcpy(sa, &ss, alen);
    ai->ai_flags = 0;
    ai->ai_family = out_family;
    ai->ai_socktype = socktype ? socktype : SOCK_STREAM;
    ai->ai_protocol = protocol;
    ai->ai_addrlen = alen;
    ai->ai_addr = sa;
    ai->ai_canonname = nullptr;
    ai->ai_next = nullptr;
    *res = ai;
    return 0;
}

void freeaddrinfo(struct addrinfo* res) {
    while (res) {
        struct addrinfo* next = res->ai_next;
        free(res->ai_addr);
        free(res->ai_canonname);
        free(res);
        res = next;
    }
}

const char* gai_strerror(int errcode) {
    switch (errcode) {
        case 0: return "Success";
        case EAI_NONAME: return "Name or service not known";
        case EAI_AGAIN: return "Temporary failure in name resolution";
        case EAI_FAIL: return "Non-recoverable failure in name resolution";
        case EAI_FAMILY: return "Address family not supported";
        case EAI_SOCKTYPE: return "Socket type not supported";
        case EAI_SERVICE: return "Service not supported";
        case EAI_MEMORY: return "Memory allocation failure";
        case EAI_BADFLAGS: return "Invalid flags";
        default: return "Unknown getaddrinfo error";
    }
}

int getnameinfo(const struct sockaddr* sa, socklen_t salen,
                char* host, socklen_t hostlen,
                char* serv, socklen_t servlen, int flags) {
    if (!sa || salen < sizeof(sa->sa_family)) return EAI_FAIL;
    if ((flags & NI_NAMEREQD) != 0) return EAI_NONAME;
    if (sa->sa_family == AF_INET && salen >= sizeof(struct sockaddr_in)) {
        const auto* s4 = reinterpret_cast<const struct sockaddr_in*>(sa);
        if (host && hostlen > 0) {
            if (!inet_ntop(AF_INET, &s4->sin_addr, host, hostlen)) return EAI_MEMORY;
        }
        if (serv && servlen > 0) {
            snprintf(serv, servlen, "%u", static_cast<unsigned>(ntohs(s4->sin_port)));
        }
        return 0;
    }
    if (sa->sa_family == AF_INET6 && salen >= sizeof(struct sockaddr_in6)) {
        const auto* s6 = reinterpret_cast<const struct sockaddr_in6*>(sa);
        if (host && hostlen > 0) {
            if (!inet_ntop(AF_INET6, &s6->sin6_addr, host, hostlen)) return EAI_MEMORY;
        }
        if (serv && servlen > 0) {
            snprintf(serv, servlen, "%u", static_cast<unsigned>(ntohs(s6->sin6_port)));
        }
        return 0;
    }
    return EAI_FAMILY;
}

int truncate(const char* path, off_t length) {
    if (!path) { errno = EFAULT; return -1; }
    const int fd = open(path, O_WRONLY);
    if (fd < 0) return -1;
    const int rc = ftruncate(fd, length);
    const int saved = errno;
    close(fd);
    errno = saved;
    return rc;
}

// Signals & termios
static_assert(sizeof(siginfo_t) == sizeof(abi::SigInfo), "siginfo_t ABI mismatch");
static_assert(sizeof(ucontext_t) == sizeof(abi::SigUContext), "ucontext_t ABI mismatch");
static_assert(offsetof(ucontext_t, uc_mcontext) == offsetof(abi::SigUContext, uc_mcontext), "ucontext_t offset mismatch");

static uintptr_t signal_callbacks[32];
static int signal_flags[32];
static uint32_t signal_masks[32]; // no signal is above 31

#if defined(__x86_64__)
[[noreturn]] static void dispatch_signal(int signum, siginfo_t* info, void* uctx) {
#else
[[noreturn]] static void dispatch_signal(int signum) {
    siginfo_t* info = nullptr;
    void* uctx = nullptr;
#endif
    const int saved_errno = errno;
    const uintptr_t callback = __atomic_load_n(&signal_callbacks[signum], __ATOMIC_ACQUIRE);
    const int flags = __atomic_load_n(&signal_flags[signum], __ATOMIC_ACQUIRE);
    if ((static_cast<uint32_t>(flags) & abi::kSaResethand) != 0 && signum != SIGILL && signum != SIGTRAP) {
        __atomic_store_n(&signal_flags[signum], 0, __ATOMIC_RELEASE);
        __atomic_store_n(&signal_masks[signum], 0, __ATOMIC_RELEASE);
        auto rsq = usr::make_sqe(abi::OpCode::kSigAction, static_cast<uint32_t>(signum),
                                 abi::kSigDfl, 0, 0, 0);
        rsq.aux[1] = reinterpret_cast<uintptr_t>(&signal_callbacks[signum]);
        rsq.offset = static_cast<uint64_t>(abi::kSigDfl);
        abi::IoRing reset_ring;
        usr::ring_init(reset_ring);
        (void)usr::ring_call(reset_ring, rsq);
    }
    if (callback != reinterpret_cast<uintptr_t>(SIG_DFL) && callback != reinterpret_cast<uintptr_t>(SIG_IGN)) {
        if ((flags & SA_RESTART) == 0) krnl_libc::t_self->interrupted = krnl_libc::t_self->interrupted + 1u;
        if ((flags & SA_SIGINFO) != 0) {
            siginfo_t fallback_info{};
            ucontext_t fallback_uctx{};
            if (!info) {
                fallback_info.si_signo = signum;
                info = &fallback_info;
            }
            if (!uctx) {
                uctx = &fallback_uctx;
            }
            const auto action = reinterpret_cast<void (*)(int, siginfo_t*, void*)>(callback);
            action(signum, info, uctx);
        } else {
            reinterpret_cast<sighandler_t>(callback)(signum);
        }
    }
    errno = saved_errno;
    // The interrupted libc operation may have left work in the thread's ring.
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::ring_push(ring, usr::make_sqe(abi::OpCode::kSigReturn, 0, 0, 0, 0, 0));
    abi::sys_ring_enter(&ring, 0);
    for (;;) {}
}

int sigaction(int signum, const struct sigaction* act, struct sigaction* oldact) {
    if (signum <= 0 || signum >= 32 || (act && signum == SIGKILL)) {
        errno = EINVAL;
        return -1;
    }
    if (!act) {
        if (oldact) {
            oldact->sa_handler = reinterpret_cast<sighandler_t>(__atomic_load_n(&signal_callbacks[signum], __ATOMIC_ACQUIRE));
            oldact->sa_flags = __atomic_load_n(&signal_flags[signum], __ATOMIC_ACQUIRE);
            oldact->sa_mask = __atomic_load_n(&signal_masks[signum], __ATOMIC_ACQUIRE);
        }
        return 0;
    }
    const uintptr_t handler = (act->sa_flags & SA_SIGINFO) != 0
        ? reinterpret_cast<uintptr_t>(act->sa_sigaction)
        : reinterpret_cast<uintptr_t>(act->sa_handler);
    if (handler == reinterpret_cast<uintptr_t>(SIG_ERR)) {
        errno = EINVAL;
        return -1;
    }
    const int prev_flags = __atomic_load_n(&signal_flags[signum], __ATOMIC_ACQUIRE);
    const uint32_t prev_mask = __atomic_load_n(&signal_masks[signum], __ATOMIC_ACQUIRE);
    __atomic_store_n(&signal_flags[signum], act->sa_flags, __ATOMIC_RELEASE);
    __atomic_store_n(&signal_masks[signum], static_cast<uint32_t>(act->sa_mask), __ATOMIC_RELEASE);

    uintptr_t previous = 0;
    const uintptr_t entry = (handler == reinterpret_cast<uintptr_t>(SIG_DFL) ||
                             handler == reinterpret_cast<uintptr_t>(SIG_IGN))
        ? handler
        : reinterpret_cast<uintptr_t>(dispatch_signal);
    auto sq = usr::make_sqe(abi::OpCode::kSigAction, static_cast<uint32_t>(signum),
                            entry, 0, 0, 0);
    sq.aux[1] = reinterpret_cast<uintptr_t>(&signal_callbacks[signum]);
    sq.aux[2] = reinterpret_cast<uintptr_t>(&previous);
    sq.offset = handler;
    abi::IoRing ring;
    usr::ring_init(ring);
    if (terminal_error(usr::ring_call(ring, sq)) < 0) {
        __atomic_store_n(&signal_flags[signum], prev_flags, __ATOMIC_RELEASE);
        __atomic_store_n(&signal_masks[signum], prev_mask, __ATOMIC_RELEASE);
        return -1;
    }
    if (oldact) {
        oldact->sa_handler = reinterpret_cast<sighandler_t>(previous);
        oldact->sa_flags = prev_flags;
        oldact->sa_mask = prev_mask;
    }
    return 0;
}

sighandler_t signal(int signum, sighandler_t handler) {
    if (signum <= 0 || signum >= 32 || signum == SIGKILL || handler == SIG_ERR) {
        errno = EINVAL;
        return SIG_ERR;
    }
    struct sigaction act{};
    struct sigaction oldact{};
    act.sa_handler = handler;
    act.sa_flags = SA_RESTART;
    act.sa_mask = 0;
    return sigaction(signum, &act, &oldact) < 0 ? SIG_ERR : oldact.sa_handler;
}

static_assert(ISIG == abi::kTtySignals && ICANON == abi::kTtyCanonical && ECHO == abi::kTtyEcho);

void cfmakeraw(struct termios* t) {
    t->c_iflag = t->c_oflag = t->c_cflag = t->c_lflag = 0;
    t->c_cc[VMIN] = 1;
    t->c_cc[VTIME] = 0;
}

int tcgetattr(int fd, struct termios* t) {
    if (!t) { errno = EFAULT; return -1; }
    abi::TtyAttributes attrs{};
    const int32_t status = krnl_libc::tty_control(fd, abi::TtyControl::kGetAttributes, &attrs, sizeof(attrs));
    if (status == 0) {
        *t = {};
        t->c_lflag = attrs.local_flags;
        t->c_cc[VMIN] = static_cast<cc_t>(attrs.min_bytes);
    }
    return terminal_error(status);
}

int tcsetattr(int fd, int opt, const struct termios* t) {
    if (!t) { errno = EFAULT; return -1; }
    if (opt != TCSANOW && opt != TCSADRAIN && opt != TCSAFLUSH) { errno = EINVAL; return -1; }
    if (t->c_iflag || t->c_oflag || t->c_cflag || (t->c_lflag & ~(ISIG | ICANON | ECHO)) ||
        t->c_cc[VTIME] || t->c_cc[VMIN] > 1) { errno = ENOTSUP; return -1; }
    // cons-srv has already passed earlier output to the UART or master queue.
    const auto cmd = opt == TCSAFLUSH ? abi::TtyControl::kSetAttributesFlush : abi::TtyControl::kSetAttributes;
    abi::TtyAttributes attrs{t->c_lflag, t->c_cc[VMIN]};
    return terminal_error(krnl_libc::tty_control(fd, cmd, &attrs, sizeof(attrs), true));
}

static uint16_t epoll_to_krnl_events(uint32_t ev) {
    uint16_t out = 0;
    if (ev & EPOLLIN)      out |= abi::kPollIn;
    if (ev & EPOLLOUT)     out |= abi::kPollOut;
    if (ev & EPOLLHUP)     out |= abi::kPollHup;
    if (ev & EPOLLET)      out |= abi::kPollEdge;
    if (ev & EPOLLONESHOT) out |= abi::kPollOneShot;
    return out;
}

static uint32_t krnl_to_epoll_events(uint16_t ev) {
    uint32_t out = 0;
    if (ev & abi::kPollIn)   out |= EPOLLIN;
    if (ev & abi::kPollOut)  out |= EPOLLOUT;
    if (ev & abi::kPollHup)  out |= EPOLLHUP;
    if (ev & abi::kPollNval) out |= EPOLLERR;
    return out;
}

static int epoll_fail(int32_t rc) {
    errno = krnl_libc::err_to_errno(rc, EINVAL);
    return -1;
}

int epoll_create1(int flags) {
    if (flags & ~EPOLL_CLOEXEC) { errno = EINVAL; return -1; }
    abi::IoRing& ring = krnl_libc::ring();
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kEventSet, 0, 0, 0, abi::kEventSetCreate, 61);
    sq.aux[0] = (flags & EPOLL_CLOEXEC) ? abi::kOpenCloseOnExec : 0u;
    const int32_t rc = usr::ring_call(ring, sq);
    return rc < 0 ? epoll_fail(rc) : rc;
}

int epoll_create(int size) {
    if (size <= 0) { errno = EINVAL; return -1; }
    return epoll_create1(0);
}

int epoll_ctl(int epfd, int op, int fd, struct epoll_event* event) {
    uint32_t kop = 0;
    if (op == EPOLL_CTL_ADD) kop = abi::kEventSetAdd;
    else if (op == EPOLL_CTL_MOD) kop = abi::kEventSetMod;
    else if (op == EPOLL_CTL_DEL) kop = abi::kEventSetDel;
    else { errno = EINVAL; return -1; }
    if (kop != abi::kEventSetDel && !event) { errno = EFAULT; return -1; }
    abi::IoRing& ring = krnl_libc::ring();
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kEventSet, static_cast<uint32_t>(epfd), 0, 0, kop, 62);
    sq.aux[0] = static_cast<uint64_t>(static_cast<uint32_t>(fd));
    if (event) {
        sq.aux[1] = epoll_to_krnl_events(event->events);
        sq.offset = event->data.u64;
    }
    const int32_t rc = usr::ring_call(ring, sq);
    return rc < 0 ? epoll_fail(rc) : 0;
}

int epoll_wait(int epfd, struct epoll_event* events, int maxevents, int timeout_ms) {
    if (!events || maxevents <= 0) { errno = EINVAL; return -1; }
    abi::EventItem buf[32];
    const uint32_t cap = maxevents > 32 ? 32u : static_cast<uint32_t>(maxevents);
    abi::IoRing& ring = krnl_libc::ring();
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kEventSet, static_cast<uint32_t>(epfd),
                                reinterpret_cast<uintptr_t>(buf), cap, abi::kEventSetWait, 63);
    sq.aux[0] = timeout_ms < 0 ? abi::kPollForever : static_cast<uint32_t>(timeout_ms);
    const int32_t n = usr::ring_call(ring, sq);
    if (n < 0) return epoll_fail(n);
    for (int32_t i = 0; i < n; ++i) {
        events[i].events = krnl_to_epoll_events(buf[i].events);
        events[i].data.u64 = buf[i].user_data;
    }
    return n;
}

struct passwd* getpwuid(uid_t uid) {
    static struct passwd pw{};
    static char name_buf[32];
    static char passwd_buf[] = "x";
    static char dir_buf[32];
    static char shell_buf[] = "/bin/sh";
    static char gecos_buf[] = "";
    if (uid == 0) {
        strcpy(name_buf, "root");
        strcpy(dir_buf, "/");
    } else {
        snprintf(name_buf, sizeof(name_buf), "uid%u", static_cast<unsigned>(uid));
        strcpy(dir_buf, "/tmp");
    }
    pw.pw_name = name_buf;
    pw.pw_passwd = passwd_buf;
    pw.pw_uid = uid;
    pw.pw_gid = uid;
    pw.pw_gecos = gecos_buf;
    pw.pw_dir = dir_buf;
    pw.pw_shell = shell_buf;
    return &pw;
}

struct passwd* getpwnam(const char* name) {
    if (!name) return nullptr;
    if (strcmp(name, "root") == 0) return getpwuid(0);
    return nullptr;
}

int sysinfo(struct sysinfo* info) {
    if (!info) { errno = EFAULT; return -1; }
    memset(info, 0, sizeof(*info));
    struct timespec ts{};
    if (clock_gettime(CLOCK_MONOTONIC, &ts) == 0) info->uptime = static_cast<long>(ts.tv_sec);
    info->mem_unit = 1024u;
    info->totalram = 256u * 1024u;
    info->freeram = 128u * 1024u;
    FILE* f = fopen("/proc/meminfo", "rb");
    if (f) {
        char line[128];
        while (fgets(line, sizeof(line), f)) {
            unsigned long v = 0;
            if (strncmp(line, "MemTotal:", 9) == 0) {
                v = strtoul(line + 9, nullptr, 10);
                if (v) info->totalram = v;
            } else if (strncmp(line, "MemFree:", 8) == 0 || strncmp(line, "MemAvailable:", 13) == 0) {
                const char* p = strchr(line, ':');
                if (p) {
                    v = strtoul(p + 1, nullptr, 10);
                    if (v) info->freeram = v;
                }
            }
        }
        fclose(f);
    }
    info->procs = 16;
    return 0;
}

int uname(struct utsname* buf) {
    if (!buf) { errno = EFAULT; return -1; }
    memset(buf, 0, sizeof(*buf));
    strcpy(buf->sysname, "krnl");
    strcpy(buf->nodename, "krnl");
    strcpy(buf->release, "0.16");
    strcpy(buf->version, "krnl 0.16");
#if defined(__x86_64__)
    strcpy(buf->machine, "x86_64");
#elif defined(__i386__)
    strcpy(buf->machine, "i686");
#elif defined(__aarch64__)
    strcpy(buf->machine, "aarch64");
#elif defined(__riscv)
    strcpy(buf->machine, sizeof(void*) == 8 ? "riscv64" : "riscv32");
#else
    strcpy(buf->machine, "unknown");
#endif
    return 0;
}

} // extern "C"
