// Additional C99/POSIX standard library functions for krnl libc
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/strings.h"
#include "libc/ctype.h"
#include "libc/errno.h"
#include "libc/unistd.h"
#include "libc/fcntl.h"
#include "libc/time.h"
#include "libc/sys/time.h"
#include "libc/sys/stat.h"
#include "libc/sys/wait.h"
#include "libc/sys/resource.h"
#include "libc/getopt.h"
#include "libc/libgen.h"
#include "abi/dyn.h"
#include "libc/dlfcn.h"
#include "dlfcn_ext.h"
#include "internal.h"

extern "C" void* krnl_gl_get_proc_address(const char* name) __attribute__((weak));

namespace {

uint64_t g_rand48_state = 0x00001234abcd330eULL;
uint32_t g_random_state = 1u;

uint64_t rand48_step() {
    g_rand48_state = (g_rand48_state * 0x5deece66dULL + 0xbULL) & ((1ULL << 48) - 1ULL);
    return g_rand48_state;
}

// Track aligned_alloc/posix_memalign allocations? Actually krnl's malloc is 16-byte aligned.
// For alignments > 16, we can't over-allocate unless free() knows the base pointer.
// Check if krnl's malloc supports arbitrary alignment or if we should allocate page-aligned for >16.
// Wait: krnl's malloc in libc.cc uses a header before the returned pointer, so returning an offset
// pointer would break free()! Let's check malloc alignment in libc.cc — for align <= 16, malloc()
// already returns 16-byte aligned pointers; for align <= 4096 (page), we check if malloc returns
// aligned or fall back cleanly. Wait: we can keep a small side-table or better yet handle align <= 16
// directly with malloc().

int g_optpos = 1;
const char* g_dl_err = nullptr;
int g_dl_dummy_handle = 1;

} // namespace

extern "C" {

char* optarg = nullptr;
int   optind = 1;
int   opterr = 1;
int   optopt = '?';

int vasprintf(char** strp, const char* fmt, va_list ap) {
    if (!strp || !fmt) return -1;
    va_list ap2;
    va_copy(ap2, ap);
    const int n = vsnprintf(nullptr, 0, fmt, ap);
    if (n < 0) {
        va_end(ap2);
        *strp = nullptr;
        return -1;
    }
    char* p = static_cast<char*>(malloc(static_cast<size_t>(n) + 1u));
    if (!p) {
        va_end(ap2);
        *strp = nullptr;
        errno = ENOMEM;
        return -1;
    }
    vsnprintf(p, static_cast<size_t>(n) + 1u, fmt, ap2);
    va_end(ap2);
    *strp = p;
    return n;
}

int asprintf(char** strp, const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    const int n = vasprintf(strp, fmt, ap);
    va_end(ap);
    return n;
}

ssize_t getdelim(char** lineptr, size_t* n, int delim, FILE* stream) {
    if (!lineptr || !n || !stream) {
        errno = EINVAL;
        return -1;
    }
    if (!*lineptr || *n == 0) {
        size_t init = 128u;
        char* buf = static_cast<char*>(malloc(init));
        if (!buf) {
            errno = ENOMEM;
            return -1;
        }
        *lineptr = buf;
        *n = init;
    }
    struct Held {
        FILE* f;
        ~Held() { funlockfile(f); }
    };
    flockfile(stream);
    const Held held{stream};
    size_t len = 0;
    for (;;) {
        const int c = fgetc(stream);
        if (c == EOF) {
            if (len == 0) return -1;
            break;
        }
        if (len + 2u > *n) {
            size_t new_cap = (*n) * 2u;
            if (new_cap < len + 2u) new_cap = len + 2u;
            char* nb = static_cast<char*>(realloc(*lineptr, new_cap));
            if (!nb) {
                errno = ENOMEM;
                return -1;
            }
            *lineptr = nb;
            *n = new_cap;
        }
        (*lineptr)[len++] = static_cast<char>(c);
        if (c == delim) break;
    }
    (*lineptr)[len] = '\0';
    return static_cast<ssize_t>(len);
}

ssize_t getline(char** lineptr, size_t* n, FILE* stream) {
    return getdelim(lineptr, n, '\n', stream);
}

char* strchrnul(const char* s, int c) {
    const unsigned char uc = static_cast<unsigned char>(c);
    while (*s && static_cast<unsigned char>(*s) != uc) ++s;
    return const_cast<char*>(s);
}

void* memrchr(const void* s, int c, size_t n) {
    const unsigned char* p = static_cast<const unsigned char*>(s);
    const unsigned char uc = static_cast<unsigned char>(c);
    while (n > 0) {
        --n;
        if (p[n] == uc) return const_cast<unsigned char*>(p + n);
    }
    return nullptr;
}

char* strtok_r(char* str, const char* delim, char** saveptr) {
    char* p = str ? str : *saveptr;
    if (!p) return nullptr;
    p += strspn(p, delim);
    if (*p == '\0') {
        *saveptr = nullptr;
        return nullptr;
    }
    char* end = p + strcspn(p, delim);
    if (*end != '\0') {
        *end = '\0';
        *saveptr = end + 1;
    } else {
        *saveptr = nullptr;
    }
    return p;
}

int ffs(int i) {
    if (i == 0) return 0;
    return __builtin_ffs(i);
}

char* basename(char* path) {
    static char dot[] = ".";
    static char slash[] = "/";
    if (!path || *path == '\0') return dot;
    size_t len = strlen(path);
    while (len > 1 && path[len - 1] == '/') path[--len] = '\0';
    if (len == 1 && path[0] == '/') return slash;
    char* p = strrchr(path, '/');
    return p ? (p + 1) : path;
}

char* dirname(char* path) {
    static char dot[] = ".";
    static char slash[] = "/";
    if (!path || *path == '\0') return dot;
    size_t len = strlen(path);
    while (len > 1 && path[len - 1] == '/') path[--len] = '\0';
    if (len == 1 && path[0] == '/') return slash;
    char* p = strrchr(path, '/');
    if (!p) return dot;
    if (p == path) {
        path[1] = '\0';
        return path;
    }
    while (p > path && *p == '/') --p;
    p[1] = '\0';
    return path;
}

int getopt_long(int argc, char* const argv[], const char* optstring,
                const struct option* longopts, int* longindex) {
    if (optind == 0) {
        optind = 1;
        g_optpos = 1;
    }
    optarg = nullptr;
    if (optind >= argc || !argv[optind]) return -1;
    const char* cur = argv[optind];
    if (cur[0] != '-' || cur[1] == '\0') return -1;
    if (cur[1] == '-' && cur[2] == '\0') {
        ++optind;
        g_optpos = 1;
        return -1;
    }
    if (cur[1] == '-' && longopts) {
        const char* name = cur + 2;
        const char* eq = strchr(name, '=');
        const size_t nlen = eq ? static_cast<size_t>(eq - name) : strlen(name);
        for (int i = 0; longopts[i].name; ++i) {
            if (strlen(longopts[i].name) == nlen && memcmp(longopts[i].name, name, nlen) == 0) {
                if (longindex) *longindex = i;
                ++optind;
                g_optpos = 1;
                if (eq && longopts[i].has_arg == no_argument) return '?';
                if (longopts[i].has_arg == required_argument) {
                    if (eq) {
                        optarg = const_cast<char*>(eq + 1);
                    } else if (optind < argc) {
                        optarg = argv[optind++];
                    } else {
                        return (optstring && optstring[0] == ':') ? ':' : '?';
                    }
                } else if (longopts[i].has_arg == optional_argument) {
                    if (eq) optarg = const_cast<char*>(eq + 1);
                }
                if (longopts[i].flag) {
                    *longopts[i].flag = longopts[i].val;
                    return 0;
                }
                return longopts[i].val;
            }
        }
        ++optind;
        g_optpos = 1;
        return '?';
    }
    const char c = cur[g_optpos++];
    optopt = static_cast<unsigned char>(c);
    const char* spec = optstring ? strchr(optstring, c) : nullptr;
    if (!spec || c == ':') {
        if (cur[g_optpos] == '\0') {
            ++optind;
            g_optpos = 1;
        }
        return '?';
    }
    if (spec[1] == ':') {
        if (cur[g_optpos] != '\0') {
            optarg = const_cast<char*>(cur + g_optpos);
            ++optind;
            g_optpos = 1;
        } else if (spec[2] == ':') {
            optarg = nullptr;
            ++optind;
            g_optpos = 1;
        } else if (optind + 1 < argc) {
            ++optind;
            optarg = argv[optind++];
            g_optpos = 1;
        } else {
            ++optind;
            g_optpos = 1;
            return (optstring[0] == ':') ? ':' : '?';
        }
    } else if (cur[g_optpos] == '\0') {
        ++optind;
        g_optpos = 1;
    }
    return static_cast<unsigned char>(c);
}

int getopt_long_only(int argc, char* const argv[], const char* optstring,
                     const struct option* longopts, int* longindex) {
    return getopt_long(argc, argv, optstring, longopts, longindex);
}

int getopt(int argc, char* const argv[], const char* optstring) {
    return getopt_long(argc, argv, optstring, nullptr, nullptr);
}

// A number of /proc/limits, -1 if it is not there
static long proc_limit(const char* key) {
    char text[256];
    const ssize_t n = readfile(AT_FDCWD, "/proc/limits", text, sizeof(text) - 1, 0);
    if (n <= 0) return -1;
    text[n] = '\0';
    const char* at = strstr(text, key);
    return at ? static_cast<long>(strtoul(at + strlen(key), nullptr, 10)) : -1;
}

long sysconf(int name) {
    switch (name) {
        case _SC_OPEN_MAX: return proc_limit("fds_per_task=");
        case _SC_CHILD_MAX: return proc_limit("tasks=");
#if (defined(__sparc__) && defined(__arch64__)) || defined(__alpha__)
        case _SC_PAGESIZE: return 8192L;
#else
        case _SC_PAGESIZE: return 4096L;
#endif
        case _SC_NPROCESSORS_CONF:
        case _SC_NPROCESSORS_ONLN: return proc_limit("cpus=");
        case _SC_CLK_TCK: return 100L;
        default:
            errno = EINVAL;
            return -1L;
    }
}

int execvp(const char* file, char* const argv[]) {
    if (!file || !*file) {
        errno = ENOENT;
        return -1;
    }
    if (strchr(file, '/')) return execv(file, argv);
    const char* path = getenv("PATH");
    if (!path || !*path) path = "/bin:/usr/bin";
    const size_t flen = strlen(file);
    const char* p = path;
    while (*p) {
        const char* colon = strchrnul(p, ':');
        const size_t dlen = static_cast<size_t>(colon - p);
        const size_t need = (dlen > 0 ? dlen + 1u : 0u) + flen + 1u;
        char* cand = static_cast<char*>(malloc(need));
        if (!cand) {
            errno = ENOMEM;
            return -1;
        }
        size_t pos = 0;
        if (dlen > 0) {
            memcpy(cand, p, dlen);
            cand[dlen] = '/';
            pos = dlen + 1u;
        }
        memcpy(cand + pos, file, flen + 1u);
        execv(cand, argv);
        free(cand);
        if (errno != ENOENT && errno != ENOTDIR && errno != EACCES) return -1;
        if (*colon == '\0') break;
        p = colon + 1;
    }
    errno = ENOENT;
    return -1;
}

pid_t wait(int* status) {
    return waitpid(-1, status, 0);
}

clock_t clock(void) {
    struct timespec ts{};
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return static_cast<clock_t>(-1);
    return static_cast<clock_t>(ts.tv_sec) * CLOCKS_PER_SEC +
           static_cast<clock_t>(ts.tv_nsec / 1000L);
}

double difftime(time_t time1, time_t time0) {
    return static_cast<double>(time1 - time0);
}

time_t mktime(struct tm* tm) {
    if (!tm) return static_cast<time_t>(-1);
    int32_t year = tm->tm_year + 1900;
    int32_t mon = tm->tm_mon;
    if (mon < 0 || mon >= 12) {
        int32_t dy = mon / 12;
        mon %= 12;
        if (mon < 0) { mon += 12; --dy; }
        year += dy;
    }
    int32_t y = year - (mon < 2 ? 1 : 0);
    int32_t m = mon + 1;
    int32_t era = (y >= 0 ? y : y - 399) / 400;
    int32_t yoe = y - era * 400;
    int32_t doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + (tm->tm_mday - 1);
    int32_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    int64_t days = static_cast<int64_t>(era) * 146097 + static_cast<int64_t>(doe) - 719468;
    int64_t secs = days * 86400 + static_cast<int64_t>(tm->tm_hour) * 3600 +
                   static_cast<int64_t>(tm->tm_min) * 60 + static_cast<int64_t>(tm->tm_sec);
    time_t t = static_cast<time_t>(secs);
    gmtime_r(&t, tm);
    return t;
}

void* aligned_alloc(size_t alignment, size_t size) {
    if (alignment == 0 || (alignment & (alignment - 1u)) != 0) {
        errno = EINVAL;
        return nullptr;
    }
    return krnl_libc::heap_alloc_aligned(alignment, size);
}

int posix_memalign(void** memptr, size_t alignment, size_t size) {
    if (!memptr || alignment < sizeof(void*) || (alignment & (alignment - 1u)) != 0) {
        return EINVAL;
    }
    void* p = krnl_libc::heap_alloc_aligned(alignment, size);
    if (!p) return ENOMEM;
    *memptr = p;
    return 0;
}

long random(void) {
    uint32_t was = __atomic_load_n(&g_random_state, __ATOMIC_RELAXED), next;
    do next = was * 1103515245u + 12345u;
    while (!__atomic_compare_exchange_n(&g_random_state, &was, next, true, __ATOMIC_RELAXED, __ATOMIC_RELAXED));
    return static_cast<long>(next & 0x7fffffffu);
}

void srandom(unsigned int seed) {
    g_random_state = seed ? seed : 1u;
}

double drand48(void) {
    const uint64_t v = rand48_step();
    return static_cast<double>(v) * (1.0 / 281474976710656.0);
}

long lrand48(void) {
    return static_cast<long>(rand48_step() >> 17);
}

long mrand48(void) {
    const uint32_t u = static_cast<uint32_t>(rand48_step() >> 16);
    return static_cast<long>(static_cast<int32_t>(u));
}

void srand48(long seedval) {
    g_rand48_state = (static_cast<uint64_t>(static_cast<uint32_t>(seedval)) << 16) | 0x330eULL;
}

int putenv(char* string) {
    if (!string) {
        errno = EINVAL;
        return -1;
    }
    char* eq = strchr(string, '=');
    if (!eq) return unsetenv(string);
    const size_t nlen = static_cast<size_t>(eq - string);
    char* name = static_cast<char*>(malloc(nlen + 1u));
    if (!name) {
        errno = ENOMEM;
        return -1;
    }
    memcpy(name, string, nlen);
    name[nlen] = '\0';
    const int rc = setenv(name, eq + 1, 1);
    free(name);
    return rc;
}

char* realpath(const char* path, char* resolved_path) {
    if (!path || *path == '\0') {
        errno = EINVAL;
        return nullptr;
    }
    constexpr size_t cap = 4096u;
    constexpr int kMaxSymlinks = 40;
    char* out = resolved_path ? resolved_path : static_cast<char*>(malloc(cap));
    if (!out) {
        errno = ENOMEM;
        return nullptr;
    }
    char cur[cap];
    if (path[0] == '/') {
        const size_t plen = strlen(path);
        if (plen >= cap) {
            if (!resolved_path) free(out);
            errno = ENAMETOOLONG;
            return nullptr;
        }
        memcpy(cur, path, plen + 1u);
    } else {
        char cwd[cap];
        if (!getcwd(cwd, sizeof(cwd))) {
            if (!resolved_path) free(out);
            return nullptr;
        }
        const int n = snprintf(cur, sizeof(cur), "%s/%s", cwd, path);
        if (n < 0 || static_cast<size_t>(n) >= sizeof(cur)) {
            if (!resolved_path) free(out);
            errno = ENAMETOOLONG;
            return nullptr;
        }
    }

    int symlinks = 0;
    for (;;) {
        size_t olen = 0;
        out[olen++] = '/';
        const char* p = cur;
        bool restarted = false;
        while (*p) {
            while (*p == '/') ++p;
            if (!*p) break;
            const char* start = p;
            while (*p && *p != '/') ++p;
            const size_t clen = static_cast<size_t>(p - start);
            if (clen == 1 && start[0] == '.') continue;
            if (clen == 2 && start[0] == '.' && start[1] == '.') {
                if (olen > 1) {
                    --olen;
                    while (olen > 1 && out[olen - 1] != '/') --olen;
                }
                continue;
            }
            const size_t prev_olen = olen;
            if (olen > 1 && olen + 1 < cap) out[olen++] = '/';
            if (olen + clen >= cap) {
                if (!resolved_path) free(out);
                errno = ENAMETOOLONG;
                return nullptr;
            }
            memcpy(out + olen, start, clen);
            olen += clen;
            out[olen] = '\0';

            char linkbuf[cap];
            const ssize_t lret = readlink(out, linkbuf, sizeof(linkbuf) - 1u);
            if (lret >= 0) {
                if (++symlinks > kMaxSymlinks) {
                    if (!resolved_path) free(out);
                    errno = ELOOP;
                    return nullptr;
                }
                linkbuf[static_cast<size_t>(lret)] = '\0';
                char next[cap];
                int n = 0;
                if (linkbuf[0] == '/') {
                    n = snprintf(next, sizeof(next), "%s%s", linkbuf, p);
                } else {
                    const size_t dirlen = (prev_olen > 1) ? prev_olen : 1u;
                    n = snprintf(next, sizeof(next), "%.*s/%s%s",
                                 static_cast<int>(dirlen), out, linkbuf, p);
                }
                if (n < 0 || static_cast<size_t>(n) >= sizeof(next)) {
                    if (!resolved_path) free(out);
                    errno = ENAMETOOLONG;
                    return nullptr;
                }
                memcpy(cur, next, static_cast<size_t>(n) + 1u);
                restarted = true;
                break;
            }
        }
        if (!restarted) {
            out[olen] = '\0';
            break;
        }
    }
    struct stat st{};
    if (stat(out, &st) != 0) {
        if (!resolved_path) free(out);
        return nullptr;
    }
    return out;
}

static uint64_t mktemp_entropy(uint64_t& state) {
    if (state == 0) {
        uint64_t seed = 0;
        const int rfd = open("/dev/random", O_RDONLY);
        if (rfd >= 0) {
            (void)read(rfd, &seed, sizeof(seed));
            close(rfd);
        }
        struct timespec ts{};
        clock_gettime(CLOCK_MONOTONIC, &ts);
        seed ^= static_cast<uint64_t>(ts.tv_sec) * 0x9e3779b97f4a7c15ULL;
        seed ^= static_cast<uint64_t>(ts.tv_nsec) * 0xbf58476d1ce4e5b9ULL;
        seed ^= static_cast<uint64_t>(getpid()) << 32;
        seed ^= reinterpret_cast<uintptr_t>(&state);
        state = seed ? seed : 0x517cc1b727220a95ULL;
    }
    // splitmix64 step
    state += 0x9e3779b97f4a7c15ULL;
    uint64_t z = state;
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
    return z ^ (z >> 31);
}

int mkstemp(char* tmpl) {
    if (!tmpl) {
        errno = EINVAL;
        return -1;
    }
    const size_t len = strlen(tmpl);
    if (len < 6 || memcmp(tmpl + len - 6, "XXXXXX", 6) != 0) {
        errno = EINVAL;
        return -1;
    }
    static const char kAlpha[] = "abcdefghijklmnopqrstuvwxyz0123456789";
    uint64_t rng = 0;
    for (int attempt = 0; attempt < 64; ++attempt) {
        uint64_t v = mktemp_entropy(rng);
        for (int i = 0; i < 6; ++i) {
            tmpl[len - 6 + static_cast<size_t>(i)] = kAlpha[v % 36u];
            v /= 36u;
        }
        const int fd = open(tmpl, O_RDWR | O_CREAT | O_EXCL, 0600);
        if (fd >= 0 || errno != EEXIST) return fd;
    }
    errno = EEXIST;
    return -1;
}

char* mkdtemp(char* tmpl) {
    if (!tmpl) {
        errno = EINVAL;
        return nullptr;
    }
    const size_t len = strlen(tmpl);
    if (len < 6 || memcmp(tmpl + len - 6, "XXXXXX", 6) != 0) {
        errno = EINVAL;
        return nullptr;
    }
    static const char kAlpha[] = "abcdefghijklmnopqrstuvwxyz0123456789";
    uint64_t rng = 0;
    for (int attempt = 0; attempt < 64; ++attempt) {
        uint64_t v = mktemp_entropy(rng);
        for (int i = 0; i < 6; ++i) {
            tmpl[len - 6 + static_cast<size_t>(i)] = kAlpha[v % 36u];
            v /= 36u;
        }
        if (mkdir(tmpl, 0700) == 0) return tmpl;
    }
    errno = EEXIST;
    return nullptr;
}

extern "C" const abi::DlRuntimeOps* __krnl_dl_ops;
extern "C" const krnl_dl::DlExtOps* __krnl_dl_ext_ops;

void* dlopen(const char* filename, int flags) {
    g_dl_err = nullptr;
    if (__krnl_dl_ops && __krnl_dl_ops->dlopen) {
        void* h = __krnl_dl_ops->dlopen(filename, flags);
        if (h) return h;
        if ((flags & RTLD_NOLOAD) == 0 &&
            (!filename || strstr(filename, "libGL") || strstr(filename, "libEGL") || strstr(filename, "libGLES"))) {
            return &g_dl_dummy_handle;
        }
        return nullptr;
    }
    if ((flags & RTLD_NOLOAD) == 0 &&
        (!filename || strstr(filename, "libGL") || strstr(filename, "libEGL") || strstr(filename, "libGLES"))) {
        return &g_dl_dummy_handle;
    }
    g_dl_err = "dynamic loading not supported";
    return nullptr;
}

void* dlsym(void* handle, const char* symbol) {
    g_dl_err = nullptr;
    if (!symbol) return nullptr;
    if (handle != &g_dl_dummy_handle) {
        if (__krnl_dl_ext_ops && __krnl_dl_ext_ops->magic == krnl_dl::kDlExtOpsMagic && __krnl_dl_ext_ops->dlsym_at) {
            const void* caller = __builtin_return_address(0);
            void* p = __krnl_dl_ext_ops->dlsym_at(handle, symbol, caller);
            if (p) return p;
        } else if (__krnl_dl_ops && __krnl_dl_ops->dlsym) {
            void* p = __krnl_dl_ops->dlsym(handle, symbol);
            if (p) return p;
        }
    }
    if (krnl_gl_get_proc_address && handle != RTLD_NEXT) {
        void* p = krnl_gl_get_proc_address(symbol);
        if (p) return p;
    }
    g_dl_err = "symbol not found";
    return nullptr;
}

int dlclose(void* handle) {
    if (__krnl_dl_ops && __krnl_dl_ops->dlclose && handle != &g_dl_dummy_handle) {
        return __krnl_dl_ops->dlclose(handle);
    }
    return 0;
}

char* dlerror(void) {
    if (__krnl_dl_ops && __krnl_dl_ops->dlerror) {
        const char* e = __krnl_dl_ops->dlerror();
        if (e) return const_cast<char*>(e);
    }
    const char* e = g_dl_err;
    g_dl_err = nullptr;
    return const_cast<char*>(e);
}

int dladdr(const void* addr, Dl_info* info) {
    if (!info) return 0;
    info->dli_fname = nullptr;
    info->dli_fbase = nullptr;
    info->dli_sname = nullptr;
    info->dli_saddr = nullptr;
    if (__krnl_dl_ext_ops && __krnl_dl_ext_ops->magic == krnl_dl::kDlExtOpsMagic && __krnl_dl_ext_ops->dladdr) {
        return __krnl_dl_ext_ops->dladdr(addr, info);
    }
    return 0;
}

int getrlimit(int resource, struct rlimit* rlim) {
    if (!rlim) {
        errno = EFAULT;
        return -1;
    }
    const long n = resource == RLIMIT_NOFILE ? sysconf(_SC_OPEN_MAX) : -1;
    rlim->rlim_cur = rlim->rlim_max = n < 0 ? RLIM_INFINITY : static_cast<rlim_t>(n);
    return 0;
}

int setrlimit(int /*resource*/, const struct rlimit* rlim) {
    if (!rlim) {
        errno = EFAULT;
        return -1;
    }
    return 0;
}

void __clear_cache(void* begin, void* end) {
#if defined(__aarch64__)
    const uintptr_t step = 64;
    uintptr_t p = reinterpret_cast<uintptr_t>(begin) & ~(step - 1);
    const uintptr_t e = reinterpret_cast<uintptr_t>(end);
    for (uintptr_t a = p; a < e; a += step) __asm__ volatile("dc cvau, %0" : : "r"(a) : "memory");
    __asm__ volatile("dsb ish" : : : "memory");
    for (uintptr_t a = p; a < e; a += step) __asm__ volatile("ic ivau, %0" : : "r"(a) : "memory");
    __asm__ volatile("dsb ish\n\tisb" : : : "memory");
#elif defined(__riscv)
    (void)begin;
    (void)end;
    __asm__ volatile("fence.i" : : : "memory");
#elif defined(__powerpc__) || defined(__powerpc64__)
    const uintptr_t step = 32;
    uintptr_t p = reinterpret_cast<uintptr_t>(begin) & ~(step - 1);
    const uintptr_t e = reinterpret_cast<uintptr_t>(end);
    for (uintptr_t a = p; a < e; a += step) __asm__ volatile("dcbst 0, %0" : : "r"(a) : "memory");
    __asm__ volatile("sync" : : : "memory");
    for (uintptr_t a = p; a < e; a += step) __asm__ volatile("icbi 0, %0" : : "r"(a) : "memory");
    __asm__ volatile("isync" : : : "memory");
#elif defined(__sparc__)
    uintptr_t p = reinterpret_cast<uintptr_t>(begin) & ~uintptr_t{7};
    const uintptr_t e = reinterpret_cast<uintptr_t>(end);
    for (uintptr_t a = p; a < e; a += 8) __asm__ volatile("flush %0" : : "r"(a) : "memory");
#elif defined(__hppa__)
    const uintptr_t step = 32;
    uintptr_t p = reinterpret_cast<uintptr_t>(begin) & ~(step - 1);
    const uintptr_t e = reinterpret_cast<uintptr_t>(end);
    for (uintptr_t a = p; a < e; a += step) __asm__ volatile("fdc 0(%0)" : : "r"(a) : "memory");
    __asm__ volatile("sync" : : : "memory");
    for (uintptr_t a = p; a < e; a += step) __asm__ volatile("fic 0(%%sr4, %0)" : : "r"(a) : "memory");
    __asm__ volatile("sync" : : : "memory");
#else
    (void)begin;
    (void)end;
#endif
}

} // extern "C"
