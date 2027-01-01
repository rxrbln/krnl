// Minimal freestanding POSIX libc implementation over IoRing
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/unistd.h"
#include "libc/fcntl.h"
#include "libc/sys/wait.h"
#include "libc/sys/uio.h"
#include "libc/sys/stat.h"
#include "libc/sys/time.h"
#include "libc/sys/socket.h"
#include "libc/dirent.h"
#include "libc/string.h"
#include "libc/stdlib.h"
#include "libc/stdio.h"
#include "libc/poll.h"
#include "libc/ctype.h"
#include "libc/errno.h"
#include "libc/math.h"
#include "libc/sys/mman.h"
#if defined(__bfin__)
#include "abi/bfin.h"
#endif
#include "abi/dyn.h"
#include "abi/endian.h"
#include "../common/env_text.h"
#include "../common/file_position.h"
#include "../common/memops.h"
#include "../common/ring_client.h"
#include "../common/session.h"
#include "../common/tlsf.h"
#include "fs/volume.h"
#include "usr/usr.h"
#include "fltconv.h"
#include "internal.h"

extern "C" int main(int argc, char** argv);
extern "C" {
using InitFn = void (*)();
extern InitFn __init_array_start[] __attribute__((weak));
extern InitFn __init_array_end[] __attribute__((weak));
}

struct krnl_file {
    int      fd;
    bool     eof;
    bool     err;
    bool     is_std;
    bool     copied;          // by fork: the unread input is the parent's
    int      unget_ch;
    krnl_libc::Thread* owner; // holds the lock `depth` times
    uint32_t depth;
    krnl_libc::Lock lock;
    krnl_file *next, *prev;   // open streams
    // Input up to the position of the file, used up to rbuf_at; grows on sequential refills.
    uint8_t* rbuf;
    uint32_t rbuf_cap, rbuf_len, rbuf_at;
    // Output write buffer (4 KiB; line-buffered on stdout, unbuffered on stderr).
    uint8_t* wbuf;
    uint32_t wbuf_cap, wbuf_len;
    bool     line_buf;
    bool     unbuf;
    uint32_t unread() const { return rbuf_len - rbuf_at; }
};

namespace {

using krnl_libc::FileRef;
using krnl_libc::Guard;
using krnl_libc::Lock;
using krnl_libc::OpenFile;

pid_t g_pid = 0;
struct IoBuffer {
    uint32_t id;
    char* data;
    bool ensure(uint32_t bytes);
};

__thread IoBuffer t_page, t_bulk;

int g_cons_fd = -1;

// Locks in the order they nest; fork takes all of them.
Lock g_env_lock, g_streams_lock, g_files_lock, g_heap_lock;
Lock* const kForkLocks[] = {&krnl_libc::g_exit_list_lock, &krnl_libc::g_clock_lock, &g_env_lock, &g_streams_lock, &g_files_lock, &g_heap_lock};

OpenFile** g_files = nullptr; // by descriptor
int g_file_slots = 0;

void drop_file(OpenFile* f) {
    if (!f) return;
    {
        Guard g(g_files_lock);
        if (--f->refs) return;
    }
    free(f->sock);
    free(f);
}

void set_file(int fd, OpenFile* f) {
    if (fd < 0) return;
    OpenFile* old;
    {
        Guard g(g_files_lock);
        if (fd >= g_file_slots) {
            if (!f) return;
            const int n = fd + 1 > 2 * g_file_slots ? fd + 16 : 2 * g_file_slots;
            auto** bigger = static_cast<OpenFile**>(realloc(g_files, static_cast<size_t>(n) * sizeof(OpenFile*)));
            if (!bigger) return;
            memset(bigger + g_file_slots, 0, static_cast<size_t>(n - g_file_slots) * sizeof(OpenFile*));
            g_files = bigger;
            g_file_slots = n;
        }
        if (f) ++f->refs;
        old = g_files[fd];
        g_files[fd] = f;
    }
    drop_file(old);
}

void track_fd_path(int fd, const char* path) {
    const size_t len = strlen(path);
    auto* f = static_cast<OpenFile*>(calloc(1, sizeof(OpenFile) + len + 1));
    if (f) {
        f->refs = 1;
        memcpy(f->path, path, len + 1);
    }
    set_file(fd, f);
    drop_file(f);
}

bool tracked(const FileRef& f) { return f && f->path[0] != '\0'; }

struct JoinedPath {
    char inline_buf[256];
    char* heap_buf = nullptr;
    const char* ptr = nullptr;

    ~JoinedPath() {
        if (heap_buf) free(heap_buf);
    }

    const char* resolve(int dirfd, const char* pathname) {
        if (!pathname || pathname[0] == '\0') return nullptr;
        if (dirfd == AT_FDCWD || pathname[0] == '/') {
            ptr = pathname;
            return ptr;
        }
        const FileRef dir(dirfd);
        if (!tracked(dir)) return nullptr;
        const char* base = dir->path;
        const size_t blen = strlen(base);
        const size_t plen = strlen(pathname);
        const bool need_slash = (blen > 0 && base[blen - 1] != '/');
        const size_t total = blen + (need_slash ? 1u : 0u) + plen;
        if (total >= abi::kPathMax) return nullptr;
        char* out = inline_buf;
        if (total + 1u > sizeof(inline_buf)) {
            heap_buf = static_cast<char*>(malloc(total + 1u));
            if (!heap_buf) return nullptr;
            out = heap_buf;
        }
        size_t pos = 0;
        memcpy(out, base, blen);
        pos += blen;
        if (need_slash) out[pos++] = '/';
        memcpy(out + pos, pathname, plen);
        pos += plen;
        out[pos] = '\0';
        ptr = out;
        return ptr;
    }
};

uint32_t to_kern_open_flags(int flags) {
    uint32_t kf = 0;
    if (flags & O_RDONLY) kf |= abi::kOpenRead;
    if (flags & O_WRONLY) kf |= abi::kOpenWrite;
    if (flags & O_CREAT)  kf |= abi::kOpenCreate;
    if (flags & O_APPEND) kf |= abi::kOpenAppend;
    if (flags & O_TRUNC)  kf |= abi::kOpenTrunc;
    if (flags & O_EXCL)   kf |= abi::kOpenExclusive;
    if (flags & O_NOFOLLOW) kf |= abi::kOpenNoFollow;
    if (flags & O_CLOEXEC) kf |= abi::kOpenCloseOnExec;
    return kf;
}

bool ring_batch_3(abi::IoRing& ring, const abi::Sqe& s0, const abi::Sqe& s1, const abi::Sqe& s2,
                  int32_t out_res[3]) {
    usr::ring_push(ring, s0);
    usr::ring_push(ring, s1);
    usr::ring_push(ring, s2);
    uint32_t got = 0;
    for (int spins = 0; got < 3 && spins < 4096; ++spins) {
        if (usr::ring_enter(ring) < 0) break;
        abi::Cqe cqe;
        while (got < 3 && usr::ring_pop_cqe(ring, cqe)) {
            out_res[got++] = cqe.result;
        }
    }
    return got == 3;
}

abi::IoRing& libc_ring() { return krnl_libc::ring(); }

int32_t sys_close(int fd) {
    return usr::ring_call(libc_ring(), usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 3));
}

int32_t sys_dup(int oldfd, uint32_t newfd, uint32_t lowest = 0, bool close_on_exec = false) {
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kDup2, static_cast<uint32_t>(oldfd), 0, 0, newfd, 2);
    sq.aux[0] = lowest;
    sq.aux[1] = close_on_exec ? uint32_t{abi::kOpenCloseOnExec} : 0u;
    const int32_t r = usr::ring_call(libc_ring(), sq);
    if (r >= 0 && r != oldfd) set_file(r, FileRef(oldfd).get());
    return r;
}

// Who carries out requests for a file. Servers take the data of reads and of longer writes through shared memory.
auto owner_of(int fd, OpenFile& f) {
    if (f.owner == OpenFile::kNotAsked) {
        const int32_t status = krnl_libc::file_status(fd, abi::kStatusGet);
        if (status < 0) return OpenFile::kKernel;
        f.append = status & abi::kOpenAppend;
        f.owner = !(status & abi::kStatusServer) ? OpenFile::kKernel : status & abi::kStatusTerminal ? OpenFile::kTerminal : OpenFile::kServer;
    }
    return f.owner;
}

// The record of an open descriptor, made now for an inherited one; empty if it is not open.
FileRef need_file(int fd) {
    if (FileRef f(fd); f) return f;
    const int32_t status = krnl_libc::file_status(fd, abi::kStatusGet);
    if (status < 0) return {};
    track_fd_path(fd, "");
    FileRef f(fd);
    if (f) f->pipe = static_cast<uint32_t>(status) & abi::kStatusPipe;
    return f;
}

bool IoBuffer::ensure(uint32_t bytes) {
    if (data) return true;
    const int32_t sid = usr::ring_call(libc_ring(), usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, bytes, 0, 9));
    if (sid <= 0) return false;
    const uintptr_t va = usr::shm_map(libc_ring(), static_cast<uint32_t>(sid), bytes);
    if (va == 0) {
        usr::shm_unmap(libc_ring(), static_cast<uint32_t>(sid));
        return false;
    }
    id = static_cast<uint32_t>(sid);
    data = reinterpret_cast<char*>(va);
    return true;
}

constexpr int kMaxRingRetries = 2000;

int32_t ring_call_retry(abi::IoRing& ring, const abi::Sqe& sq, int max_tries = kMaxRingRetries) {
    int32_t r = abi::kErrAgain;
    for (int i = 0; i < max_tries; ++i) {
        r = usr::ring_call(ring, sq);
        if (r != abi::kErrAgain) return r;
        if (i >= 1) {
            (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 0));
        }
    }
    return abi::kErrAgain;
}

ssize_t io_result(int32_t r) {
    if (r >= 0) return r;
    errno = krnl_libc::err_to_errno(r, EIO);
    return -1;
}

// For calls whose kErrPerm is a refused access.
int access_errno(int32_t r, int other = EIO) { return r == abi::kErrPerm ? EACCES : krnl_libc::err_to_errno(r, other); }

constexpr size_t kMostDirect = size_t{1} << 30; // the length of a request has 32 bits, its result 31

// The kernel copies between the buffer and the pipe itself; kErrAgain means that it has waited.
int32_t pipe_call(abi::OpCode op, int fd, const void* buf, size_t count) {
    abi::Sqe sq = usr::make_sqe(op, static_cast<uint32_t>(fd), reinterpret_cast<uintptr_t>(buf), static_cast<uint32_t>(count < kMostDirect ? count : kMostDirect), 0, 2);
    sq.flags = abi::kSqeFlagWaitReply;
    int32_t r;
    while ((r = usr::ring_call(libc_ring(), sq)) == abi::kErrAgain) {}
    return r;
}

// A blocking write goes on until everything is written; up to PIPE_BUF bytes stay together.
ssize_t pipe_write(int fd, const void* buf, size_t count) {
    const auto* p = static_cast<const uint8_t*>(buf);
    size_t done = 0;
    while (done < count) {
        const int32_t r = pipe_call(abi::OpCode::kWrite, fd, p + done, count - done);
        if (r < 0) return done ? static_cast<ssize_t>(done) : io_result(r);
        done += static_cast<size_t>(r);
    }
    return static_cast<ssize_t>(done);
}

constexpr size_t kBounce = 2048; // of the shared page for reads, the other half for writes

// Only regular files support large requests. Ask once per open file and
// keep the one-page path for devices, terminals and allocation failures.
// File calls wait for the reply, so both directions can reuse the window.
bool bulk_io(int fd, OpenFile& f, size_t count) {
    if (count <= kBounce || f.owner != OpenFile::kServer) return false;
    auto kind = __atomic_load_n(&f.kind, __ATOMIC_RELAXED);
    if (kind == OpenFile::kUnknown) {
        kind = usr::file_size(libc_ring(), fd, UINT64_MAX) == UINT64_MAX ? OpenFile::kOther : OpenFile::kRegular;
        __atomic_store_n(&f.kind, kind, __ATOMIC_RELAXED);
    }
    return kind == OpenFile::kRegular && t_bulk.ensure(usr::kClientShmWindow);
}

// `more`: only what is there already, after a part of the request was read. 0 is the end of the file.
ssize_t read_part(int fd, OpenFile& f, void* buf, size_t count, uint64_t offset, bool more) {
    if (f.pipe) return io_result(pipe_call(abi::OpCode::kRead, fd, buf, count));
    const bool shared = owner_of(fd, f) != OpenFile::kKernel;
    const bool bulk = shared && bulk_io(fd, f, count);
    IoBuffer& buffer = bulk ? t_bulk : t_page;
    if (shared && !bulk && !t_page.ensure(4096)) {
        errno = ENOMEM;
        return -1;
    }
    const size_t most = bulk ? usr::kClientShmWindow : shared ? kBounce : kMostDirect, n = count < most ? count : most;
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd), shared ? 0 : reinterpret_cast<uintptr_t>(buf),
                                static_cast<uint32_t>(n), 0, 2);
    sq.flags = static_cast<uint8_t>((shared ? abi::kSqeFlagShm | abi::kSqeFlagWaitReply : 0u) | abi::kSqeFlagNonBlock);
    sq.aux[0] = shared ? buffer.id : 0;
    sq.aux[1] = offset;
    // Terminals do not say why a read that must not wait for them is empty, so the wait is here.
    const int32_t r = krnl_libc::file_call(sq, !more);
    if (r == abi::kErrReset) return 0; // the end of the stream after a hang-up
    if (r <= 0) return io_result(r);
    const size_t got = static_cast<size_t>(r) < n ? static_cast<size_t>(r) : n;
    if (shared) memcpy(buf, buffer.data, got);
    return static_cast<ssize_t>(got);
}

ssize_t read_at(int fd, void* buf, size_t count, uint64_t offset) {
    const FileRef f = need_file(fd);
    if (!f) {
        errno = EBADF;
        return -1;
    }
    if (count == 0) return 0;
    auto* dst = static_cast<uint8_t*>(buf);
    size_t done = 0;
    while (done < count) {
        const ssize_t r = read_part(fd, *f.get(), dst + done, count - done, offset + done, done != 0);
        if (r < 0 && done == 0) return -1;
        if (r <= 0) break;
        done += static_cast<size_t>(r);
        // Servers of files give less than asked also before the end. Other files have no more now.
        if (f->pipe || f->owner != OpenFile::kServer || (static_cast<size_t>(r) < kBounce - 1u && count <= kBounce)) break;
    }
    return static_cast<ssize_t>(done);
}

// Writes everything unless an error comes after a part.
ssize_t write_at(int fd, const void* buf, size_t count, uint64_t offset) {
    const FileRef f = need_file(fd);
    if (!f) {
        errno = EBADF;
        return -1;
    }
    if (count == 0) return 0;
    if (f->pipe) return pipe_write(fd, buf, count);
    const bool server = owner_of(fd, *f.get()) != OpenFile::kKernel;
    const bool bulk = server && bulk_io(fd, *f.get(), count);
    IoBuffer& buffer = bulk ? t_bulk : t_page;
    const auto* src = static_cast<const uint8_t*>(buf);
    size_t done = 0;
    while (done < count) {
        const bool shared = server && count - done > sizeof(abi::IpcMsg::data) && (bulk || t_page.ensure(4096));
        const size_t most = bulk ? usr::kClientShmWindow : shared ? kBounce : server ? sizeof(abi::IpcMsg::data) : kMostDirect;
        const size_t n = count - done < most ? count - done : most;
        abi::Sqe sq = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd), shared ? 0 : reinterpret_cast<uintptr_t>(src + done),
                                    static_cast<uint32_t>(n), 0, 2);
        sq.flags = static_cast<uint8_t>(abi::kSqeFlagWaitReply | (shared ? abi::kSqeFlagShm : 0u));
        if (shared) {
            sq.offset = bulk ? 0 : kBounce;
            memcpy(buffer.data + sq.offset, src + done, n);
            sq.aux[0] = buffer.id;
        }
        sq.aux[1] = offset + done;
        const int32_t r = krnl_libc::file_call(sq);
        if (r <= 0) return done ? static_cast<ssize_t>(done) : io_result(r);
        done += static_cast<size_t>(r);
    }
    return static_cast<ssize_t>(done);
}

// Pipes, sockets and terminals have no position.
bool is_stream(int fd) {
    const FileRef f = need_file(fd);
    return f && (f->sock || f->pipe || owner_of(fd, *f.get()) == OpenFile::kTerminal);
}

constexpr uint32_t kFileBufMin = 2048, kFileBufMax = 65536;
constexpr uint32_t kWriteBufSize = 4096;

constexpr krnl_file std_stream(int fd) {
    krnl_file f{};
    f.fd = fd;
    f.is_std = true;
    f.unget_ch = -1;
    f.line_buf = (fd == 1);
    f.unbuf = (fd == 2);
    return f;
}
krnl_file g_stdin_obj = std_stream(0), g_stdout_obj = std_stream(1), g_stderr_obj = std_stream(2);
krnl_file* const kStdStreams[] = {&g_stdin_obj, &g_stdout_obj, &g_stderr_obj};
krnl_file* g_streams = nullptr; // the other open ones

// Holds a stream; a thread can do so more than once.
class StreamGuard {
    FILE* f_;

public:
    explicit StreamGuard(FILE* f) : f_(f) { if (f_) flockfile(f_); }
    ~StreamGuard() { if (f_) funlockfile(f_); }
    StreamGuard(const StreamGuard&) = delete;
    StreamGuard& operator=(const StreamGuard&) = delete;
};

char* g_env_buf = nullptr; // NAME=value strings
size_t g_env_len = 0;
bool g_env_cached = false;

// O(1) heap over kMap pools, growing by half the mapped size (at least 64 KiB) per pool.
heap::Tlsf g_heap;
size_t     g_heap_mapped = 0;

bool grow_heap(size_t n) {
    constexpr size_t kMaxHeapMap = 0x7FFFF000u;
    const size_t need = heap::Tlsf::pool_bytes_for(n);
    if (!need || need > kMaxHeapMap - 4095u) return false;
    const size_t exact = (need + 4095u) & ~static_cast<size_t>(4095u);
    size_t step = g_heap_mapped / 2u > 65536u ? g_heap_mapped / 2u : 65536u;
    if (step > kMaxHeapMap) step = kMaxHeapMap;
    size_t total = exact > step ? exact : (step + 4095u) & ~static_cast<size_t>(4095u);
    for (;;) {
        uint64_t va = 0;
        abi::Sqe mp = usr::make_sqe(abi::OpCode::kMap, 0, 0, static_cast<uint32_t>(total),
                                    abi::kProtRead | abi::kProtWrite | abi::kMapLazy, 1);
        mp.aux[0] = reinterpret_cast<uintptr_t>(&va);
        if (usr::ring_call(libc_ring(), mp) == 0 && va != 0) {
            if (!g_heap.add_pool(reinterpret_cast<void*>(static_cast<uintptr_t>(va)), total)) {
                usr::ring_call(libc_ring(), usr::make_sqe(abi::OpCode::kUnmap, 0, static_cast<uintptr_t>(va), static_cast<uint32_t>(total), 0, 1));
                return false;
            }
            g_heap_mapped += total;
            return true;
        }
        if (total == exact) return false;
        total = exact; // fall back to the exact size when memory is short
    }
}

char* read_proc_all(const char* path, size_t* out_len) {
    *out_len = 0;
    const int fd = open(path, O_RDONLY);
    if (fd < 0) return nullptr;
    size_t cap = 256;
    size_t len = 0;
    auto* buf = static_cast<char*>(malloc(cap));
    if (!buf) {
        close(fd);
        return nullptr;
    }
    for (;;) {
        if (cap - len < 256) {
            const size_t ncap = cap * 2;
            if (ncap < cap) {
                free(buf);
                close(fd);
                return nullptr;
            }
            auto* grown = static_cast<char*>(realloc(buf, ncap));
            if (!grown) {
                free(buf);
                close(fd);
                return nullptr;
            }
            buf = grown;
            cap = ncap;
        }
        const ssize_t r = pread(fd, buf + len, cap - len - 1, len);
        if (r <= 0) break;
        len += static_cast<size_t>(r);
    }
    close(fd);
    buf[len] = '\0';
    *out_len = len;
    return buf;
}

// The strings of a list with nothing at its end one after another, each followed by end; malloc'd
char* joined(char* const list[], char end, size_t* len) {
    *len = 0;
    for (size_t i = 0; list && list[i]; ++i) *len += strlen(list[i]) + 1u;
    auto* text = static_cast<char*>(malloc(*len + 1u));
    size_t at = 0;
    for (size_t i = 0; text && list && list[i]; ++i) {
        const size_t n = strlen(list[i]);
        memcpy(text + at, list[i], n);
        text[at + n] = end;
        at += n + 1u;
    }
    return text;
}

int32_t set_env(const char* text, size_t len) {
    const int32_t fd = usr::p9_open(libc_ring(), "/proc/env", abi::kOpenWrite | abi::kOpenCloseOnExec);
    if (fd < 0) return fd;
    const int32_t r = usr::ring_call(libc_ring(), usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd),
                                                                reinterpret_cast<uintptr_t>(text), static_cast<uint32_t>(len), 0, 2));
    (void)sys_close(fd);
    return r;
}

} // namespace

namespace krnl_libc {

int32_t tty_control(int fd, abi::TtyControl cmd, void* data, uint32_t len, bool write) {
    if (fd < 0) return abi::kErrBadFd;
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kTtyControl, static_cast<uint32_t>(fd), 0, len,
                               static_cast<uint32_t>(cmd), 2);
    sq.flags = abi::kSqeFlagWaitReply;
    if (len != 0) {
        if (!t_page.ensure(4096)) return abi::kErrNoMem;
        if (write) memcpy(t_page.data, data, len);
        sq.flags |= abi::kSqeFlagShm;
        sq.aux[0] = t_page.id;
    }
    const int32_t r = ring_call_retry(libc_ring(), sq);
    if (r == 0 && len != 0 && !write) memcpy(data, t_page.data, len);
    return r;
}

__thread Thread* t_self;
bool g_threaded = false;
Thread* g_first = nullptr;
volatile uint32_t g_others = 0;
void (*g_thread_fork)(Fork phase) = nullptr;

void futex_wait(volatile uint32_t* at, uint32_t expected, uint32_t ms) { usr::futex_wait(ring(), at, expected, ms); }
void futex_wake(volatile uint32_t* at, uint32_t count) { usr::futex_wake(ring(), at, count); }

bool word_try_lock(volatile uint32_t* w) {
    uint32_t is = 0;
    return __atomic_compare_exchange_n(w, &is, 1u, false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED);
}

void word_lock(volatile uint32_t* w) {
    if (word_try_lock(w)) return;
    while (__atomic_exchange_n(w, 2u, __ATOMIC_ACQUIRE) != 0) futex_wait(w, 2u);
}

void word_unlock(volatile uint32_t* w) {
    if (__atomic_exchange_n(w, 0u, __ATOMIC_RELEASE) == 2u) futex_wake(w, 1);
}

void release_buffers() {
    if (t_page.data) usr::shm_unmap(ring(), t_page.id);
    if (t_bulk.data) usr::shm_unmap(ring(), t_bulk.id);
    t_page = t_bulk = {};
    sock_release_buffer(true);
}

FileRef::FileRef(int fd) {
    Guard g(g_files_lock);
    if (fd < 0 || fd >= g_file_slots || !g_files[fd]) return;
    f_ = g_files[fd];
    ++f_->refs;
}

FileRef::~FileRef() { drop_file(f_); }

bool is_sock(int fd) {
    const FileRef f(fd);
    return f && f->sock;
}

bool set_sock(int fd, Sock* s) {
    track_fd_path(fd, "");
    const FileRef f(fd);
    if (f) f->sock = s;
    else free(s);
    return static_cast<bool>(f);
}

// The linker places thread-local data below the thread pointer (variant II) or above it (variant I).
extern "C" char __tdata_start[] __attribute__((weak));
extern "C" char __tdata_end[] __attribute__((weak));
extern "C" char __tbss_end[] __attribute__((weak));
extern "C" const abi::DlRuntimeOps* __krnl_dl_ops = nullptr;
extern "C" const void* __krnl_dl_ext_ops = nullptr;
constexpr uintptr_t kTlsAlign = 64; // as in the linker scripts

#if defined(__bfin__)
// Thread-local variables emulated by the compiler: the linker script collects their descriptions, each has a place in a thread's block.
struct EmulatedTls {
    size_t size, align;
    uintptr_t offset;
    const void* image; // or null: zero
};
extern "C" EmulatedTls __emutls_start[], __emutls_end[];

static size_t place_tls() {
    static size_t total = 0;
    if (total) return total;
    for (EmulatedTls* v = __emutls_start; v < __emutls_end; ++v) {
        v->offset = (total + v->align - 1) & ~(v->align - 1);
        total = v->offset + v->size;
    }
    return total;
}

size_t tls_room() { return ((place_tls() + kTlsAlign - 1) & ~(kTlsAlign - 1)) + kTlsAlign; }

uintptr_t make_tls(uintptr_t at) {
    at = (at + kTlsAlign - 1) & ~(kTlsAlign - 1);
    memset(reinterpret_cast<void*>(at), 0, place_tls());
    for (const EmulatedTls* v = __emutls_start; v < __emutls_end; ++v)
        if (v->image) memcpy(reinterpret_cast<void*>(at + v->offset), v->image, v->size);
    return at;
}
#else
size_t tls_room() {
    if (__krnl_dl_ops && __krnl_dl_ops->tls_size) return __krnl_dl_ops->tls_size();
    const size_t all = (__tdata_start && __tbss_end) ? static_cast<size_t>(__tbss_end - __tdata_start) : 0u;
    return ((all + kTlsAlign - 1) & ~(kTlsAlign - 1)) + 3 * kTlsAlign;
}

uintptr_t make_tls(uintptr_t at) {
    if (__krnl_dl_ops && __krnl_dl_ops->tls_init) return __krnl_dl_ops->tls_init(at);
    at = (at + kTlsAlign - 1) & ~(kTlsAlign - 1);
    const size_t image = (__tdata_start && __tdata_end) ? static_cast<size_t>(__tdata_end - __tdata_start) : 0u;
    const size_t all = (__tdata_start && __tbss_end) ? static_cast<size_t>(__tbss_end - __tdata_start) : 0u;
#if defined(__i386__) || defined(__x86_64__) || defined(__sparc__) || defined(__i860__)
    const uintptr_t data = at, tp = at + ((all + kTlsAlign - 1) & ~(kTlsAlign - 1));
    *reinterpret_cast<uintptr_t*>(tp) = tp; // read through the segment on x86
#elif defined(__aarch64__) || defined(__arm__) || defined(__ia64__) || defined(__alpha__) || defined(__hppa__)
    const uintptr_t data = at + kTlsAlign, tp = at; // after two words, aligned
#elif defined(__riscv)
    const uintptr_t data = at, tp = at;
#elif defined(__powerpc__) || defined(__mips__) || defined(__m68k__)
    const uintptr_t data = at, tp = at + 0x7000;
#else
#error "thread-local storage layout of this architecture"
#endif
    if (image > 0) memcpy(reinterpret_cast<void*>(data), __tdata_start, image);
    if (all > image) memset(reinterpret_cast<void*>(data + image), 0, all - image);
    return tp;
}
#endif

int err_to_errno(int32_t r, int default_err) {
    switch (r) {
    case abi::kErrNoEnt:      return ENOENT;
    case abi::kErrTooBig:     return E2BIG;
    case abi::kErrExists:     return EEXIST;
    case abi::kErrBusy:       return EBUSY;
    case abi::kErrXDev:       return EXDEV;
    case abi::kErrNotEmpty:   return ENOTEMPTY;
    case abi::kErrNotDir:     return ENOTDIR;
    case abi::kErrNotTty:     return ENOTTY;
    case abi::kErrWouldBlock: return EAGAIN;
    case abi::kErrAgain:      return EAGAIN;
    case abi::kErrIntr:       return EINTR;
    case abi::kErrBadFd:      return EBADF;
    case abi::kErrPerm:       return EPERM;
    case abi::kErrNoMem:      return ENOMEM;
    case abi::kErrReset:      return EPIPE;
    case abi::kErrInval:      return EINVAL;
    case abi::kErrNotImpl:    return ENOSYS;
    case abi::kErrTimedOut:   return ETIMEDOUT;
    case abi::kErrNoXio:      return ENXIO;
    case abi::kErrNoMedium:   return ENOMEDIUM;
    case abi::kErrTextBusy:   return ETXTBSY;
    case abi::kErrIo:         return EIO;
    default:                  return default_err;
    }
}

void* heap_alloc_aligned(size_t alignment, size_t size) {
    if (alignment == 0 || (alignment & (alignment - 1u)) != 0) {
        errno = EINVAL;
        return nullptr;
    }
    const size_t alloc_sz = size ? size : 1u;
    if (alignment <= heap::Tlsf::kAlign) return malloc(alloc_sz);
    void* p = nullptr;
    void* idle = nullptr;
    size_t idle_bytes = 0;
    {
        Guard g(g_heap_lock);
        p = g_heap.alloc_aligned(alignment, alloc_sz);
        if (!p) {
            const size_t extra = alignment + 64u;
            if (extra >= alignment && alloc_sz <= SIZE_MAX - extra && grow_heap(alloc_sz + extra)) {
                p = g_heap.alloc_aligned(alignment, alloc_sz);
            }
        }
        if (g_heap.take_idle(idle, idle_bytes)) {
            g_heap_mapped -= idle_bytes;
        } else {
            idle = nullptr;
            idle_bytes = 0;
        }
    }
    if (idle) {
        usr::ring_call(libc_ring(), usr::make_sqe(abi::OpCode::kUnmap, 0, reinterpret_cast<uintptr_t>(idle), static_cast<uint32_t>(idle_bytes), 0, 1));
    }
    if (!p) errno = ENOMEM;
    return p;
}

} // namespace krnl_libc

#if defined(__bfin__)
extern "C" void* __emutls_get_address(const krnl_libc::EmulatedTls* v) {
    uintptr_t tp;
    asm("%0 = B3;" : "=d"(tp));
    return reinterpret_cast<void*>(tp + v->offset);
}
#endif

#if defined(__i860__)
// General dynamic TLS model: { module, offset } in the GOT; ld.so knows the module's block.
extern "C" void* __tls_get_addr(const uintptr_t* index) {
    uintptr_t tp;
    asm("mov %%r30,%0" : "=r"(tp));
    const intptr_t block = krnl_libc::__krnl_dl_ops ? krnl_libc::__krnl_dl_ops->tls_offset(index[0]) : 0;
    return reinterpret_cast<void*>(tp + static_cast<uintptr_t>(block) + index[1]);
}
#endif

// Programs with a library that uses the heap of libusr have that heap, too. It takes ring and session of the thread from here.
namespace usr {
[[gnu::weak]] void heap_fork_begin();
[[gnu::weak]] void heap_fork_end(bool child);
}
abi::IoRing* usr::heap_ring() { return &krnl_libc::t_self->ring; }

static __thread usr::Session* t_session;
usr::Session*& usr::heap_session() { return t_session; }

bool krnl_libc::wait_ready(int fd, uint16_t events, uint16_t* now) {
    abi::PollFd p{fd, events, 0};
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kPoll, 0, reinterpret_cast<uintptr_t>(&p), 1, 0, 2);
    const bool waited = usr::ring_call(libc_ring(), sq) == 0;
    sq.op_flags = abi::kPollForever;
    while (waited && usr::ring_call(libc_ring(), sq) == abi::kErrIntr) {}
    if (now) *now = p.revents;
    return waited;
}

int32_t krnl_libc::file_control(int fd, const char* path, abi::FileControl op, void* data, size_t bytes) {
    if (bytes > 4096) return abi::kErrInval;
    if (!t_page.ensure(4096)) return abi::kErrNoMem;
    const bool output = op == abi::FileControl::kStat || op == abi::FileControl::kLstat || op == abi::FileControl::kReadlink;
    if (bytes && !output) memcpy(t_page.data, data, bytes);
    auto sq = usr::make_sqe(abi::OpCode::kFileControl, static_cast<uint32_t>(fd), reinterpret_cast<uintptr_t>(path),
                            path ? static_cast<uint32_t>(strlen(path)) : 0, static_cast<uint32_t>(op), 11);
    sq.aux[0] = t_page.id;
    const int32_t r = ring_call_retry(libc_ring(), sq);
    if (r < 0) return r;
    if (op == abi::FileControl::kReadlink && static_cast<size_t>(r) < bytes) bytes = r;
    if (bytes && (output || op == abi::FileControl::kGetLock)) memcpy(data, t_page.data, bytes);
    return op == abi::FileControl::kReadlink ? static_cast<int32_t>(bytes) : r;
}

int32_t krnl_libc::file_status(int fd, uint32_t flags) {
    if (fd < 0) return abi::kErrBadFd;
    return usr::ring_call(libc_ring(), usr::make_sqe(abi::OpCode::kFileStatus, static_cast<uint32_t>(fd), 0, 0, flags, 2));
}

int32_t krnl_libc::file_call(abi::Sqe sq, bool wait_here) {
    const uint16_t event = sq.opcode == static_cast<uint8_t>(abi::OpCode::kRead) ? abi::kPollIn : abi::kPollOut;
    for (uint32_t idle = 0;; ++idle) {
        const int32_t r = usr::ring_call(libc_ring(), sq);
        if (r != abi::kErrAgain && (r != abi::kErrWouldBlock || !wait_here)) return r;
        if (wait_here) {
            const int32_t status = file_status(static_cast<int>(sq.handle), abi::kStatusGet);
            if (status < 0) return status;
            if (static_cast<uint32_t>(status) & abi::kStatusNonBlock) return abi::kErrWouldBlock;
        } else if (sq.flags & abi::kSqeFlagNonBlock) {
            return abi::kErrWouldBlock;
        }
        if (wait_ready(static_cast<int>(sq.handle), event)) idle = 0;
        if (idle >= 64) usr::sleep_ms(libc_ring(), 10); // only for servers without kServePoll
        else if (idle) (void)usr::ring_call(libc_ring(), usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 2));
    }
}

int krnl_libc::dup_from(int fd, int lowest, bool close_on_exec) {
    const int32_t r = lowest < 0 ? abi::kErrInval : sys_dup(fd, abi::kDupLowest, static_cast<uint32_t>(lowest), close_on_exec);
    if (r >= 0) return r;
    errno = r == abi::kErrNoMem ? EMFILE : err_to_errno(r, EBADF);
    return -1;
}

bool krnl_libc::replace_fd(int fd, int by) {
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kDup2, static_cast<uint32_t>(by), 0, 0, static_cast<uint32_t>(fd), 2);
    const int32_t status = file_status(fd, abi::kStatusGet);
    if (status >= 0) sq.aux[1] = static_cast<uint32_t>(status) & abi::kOpenCloseOnExec;
    const int32_t r = usr::ring_call(libc_ring(), sq);
    close(by);
    return r >= 0;
}

extern "C" {

FILE* stdin  = &g_stdin_obj;
FILE* stdout = &g_stdout_obj;
FILE* stderr = &g_stderr_obj;

[[noreturn]] static void start_with(int (*main_fn)(int, char**),
                                    void (**init_start)(), void (**init_end)());

static krnl_libc::Thread g_main_thread;

// Initialize the main thread's IoRing when libc.so is loaded by ld.so so
// executables without crt1 (e.g. rivr -lc binaries) can call libc directly.
[[gnu::constructor]] static void libc_so_init() {
    if (krnl_libc::g_first) return;
    usr::ring_init(g_main_thread.ring);
    krnl_libc::g_first = &g_main_thread;
    krnl_libc::t_self = &g_main_thread;
}

// Entry point called by crt1.o (_start) for both static and dynamically linked programs.
// Thread-local variables work in functions called from here, not in this one.
[[noreturn]] void __libc_start_main(uintptr_t task_id, int (*main_fn)(int, char**),
                                    void (**init_start)(), void (**init_end)()) {
    g_pid = static_cast<pid_t>(task_id & 0xFFFFFFu);
    g_main_thread.tid = static_cast<uint32_t>(g_pid);
    if (!krnl_libc::g_first) usr::ring_init(g_main_thread.ring);
    if (!krnl_libc::__krnl_dl_ops) {
        const uintptr_t tp = krnl_libc::make_tls(reinterpret_cast<uintptr_t>(__builtin_alloca(krnl_libc::tls_room())));
        usr::ring_call(g_main_thread.ring, usr::make_sqe(abi::OpCode::kSetTls, 0, tp, 0, 0, 0));
    }
    krnl_libc::g_first = &g_main_thread;
    start_with(main_fn, init_start, init_end);
}

[[noreturn, gnu::noinline]] static void start_with(int (*main_fn)(int, char**),
                                                   void (**init_start)(), void (**init_end)()) {
    krnl_libc::t_self = krnl_libc::g_first;
    // Ensure POSIX stdin(0)/stdout(1)/stderr(2) are bound so user open() starts at fd >= 3.
    for (int sfd = 0; sfd < 3; ++sfd) {
        const int32_t probe = usr::ring_call(libc_ring(), usr::make_sqe(abi::OpCode::kWrite,
                                                                   static_cast<uint32_t>(sfd), 0, 0, 0, 1));
        if (probe == abi::kErrBadFd) {
            const int32_t cfd = usr::p9_open(libc_ring(), "/dev/cons",
                                             sfd == 0 ? abi::kOpenRead : abi::kOpenWrite);
            if (cfd >= 0 && cfd != sfd) {
                (void)sys_dup(cfd, static_cast<uint32_t>(sfd));
                (void)sys_close(cfd);
            }
        }
    }
    int argc = 0;
    char* empty_argv[1] = {nullptr};
    char** argv = empty_argv;
    size_t raw_len = 0;
    char* raw = read_proc_all("/proc/argv", &raw_len);
    if (raw && raw_len > 0) {
        size_t count = 0;
        for (size_t i = 0; i < raw_len; ++i) {
            if (raw[i] == '\0') ++count;
        }
        if (raw[raw_len - 1] != '\0') ++count;
        auto** vec = static_cast<char**>(malloc((count + 1) * sizeof(char*)));
        if (vec) {
            size_t idx = 0;
            size_t pos = 0;
            while (pos < raw_len && idx < count) {
                vec[idx++] = raw + pos;
                while (pos < raw_len && raw[pos] != '\0') ++pos;
                if (pos < raw_len) ++pos;
            }
            vec[idx] = nullptr;
            argc = static_cast<int>(idx);
            argv = vec;
        }
    }
    if (init_start && init_end) {
        for (auto* fn = init_start; fn < init_end; ++fn) {
            if (*fn) (*fn)();
        }
    }
    const int rc = main_fn(argc, argv);
    exit(rc);
}

size_t strlen(const char* s) {
    size_t n = 0;
    while (s[n] != '\0') ++n;
    return n;
}

int strcmp(const char* a, const char* b) {
    while (*a && *a == *b) { ++a; ++b; }
    return static_cast<int>(static_cast<unsigned char>(*a)) -
           static_cast<int>(static_cast<unsigned char>(*b));
}

int strncmp(const char* a, const char* b, size_t n) {
    for (size_t i = 0; i < n; ++i) {
        if (a[i] != b[i] || a[i] == '\0') {
            return static_cast<int>(static_cast<unsigned char>(a[i])) -
                   static_cast<int>(static_cast<unsigned char>(b[i]));
        }
    }
    return 0;
}

char* strcpy(char* dst, const char* src) {
    char* d = dst;
    while ((*d++ = *src++) != '\0') {}
    return dst;
}

void* memcpy(void* dst, const void* src, size_t n) {
    usr::memops::copy_up(dst, src, n);
    return dst;
}

void* memset(void* dst, int c, size_t n) {
    usr::memops::fill(dst, static_cast<uint8_t>(c), n);
    return dst;
}

void* memmove(void* dst, const void* src, size_t n) {
    if (dst < src) usr::memops::copy_up(dst, src, n);
    else if (dst > src) usr::memops::copy_down(dst, src, n);
    return dst;
}

int memcmp(const void* a, const void* b, size_t n) { return usr::memops::compare(a, b, n); }

static int finish_open(int32_t r, const char* path, int flags) {
    if (r >= 0) {
        track_fd_path(static_cast<int>(r), path);
        if (flags & O_NONBLOCK) (void)krnl_libc::file_status(r, abi::kStatusSet | abi::kStatusNonBlock);
        return static_cast<int>(r);
    }
    errno = r == abi::kErrAgain ? ETIMEDOUT : r == abi::kErrNoMem ? EMFILE : access_errno(r);
    return -1;
}

static int open_file(const char* path, int flags, mode_t mode) {
    if (!path || !*path) { errno = path ? ENOENT : EINVAL; return -1; }
    uint32_t kf = to_kern_open_flags(flags);
    if (flags & O_NONBLOCK) kf |= abi::kOpenNonBlock;
    if (flags & O_CREAT) kf |= abi::kCreateMode | ((mode & abi::kCreateModeMask) << abi::kCreateModeShift);
    const int32_t r = ring_call_retry(libc_ring(), usr::make_sqe(abi::OpCode::kOpen, 0,
                                                                 reinterpret_cast<uintptr_t>(path),
                                                                 static_cast<uint32_t>(strlen(path)),
                                                                 kf, 1));
    return finish_open(r, path, flags);
}

// Only with O_CREAT there is a mode to read.
#define CREATION_MODE(mode)                              \
    mode_t mode = 0;                                     \
    if (flags & O_CREAT) {                               \
        va_list ap;                                      \
        va_start(ap, flags);                             \
        mode = static_cast<mode_t>(va_arg(ap, int));     \
        va_end(ap);                                      \
    }

int open(const char* path, int flags, ...) {
    CREATION_MODE(mode)
    return open_file(path, flags, mode);
}

int openat(int dirfd, const char* path, int flags, ...) {
    CREATION_MODE(mode)
    JoinedPath jp;
    const char* resolved = jp.resolve(dirfd, path);
    if (!resolved) { errno = ENOENT; return -1; }
    bool native = dirfd != AT_FDCWD && (flags & O_NOFOLLOW) != 0 && path[0] != '\0' && path[0] != '/' &&
                  !((path[0] == '.' && path[1] == '\0') || (path[0] == '.' && path[1] == '.' && path[2] == '\0'));
    for (const char* p = path; *p; ++p) if (*p == '/') native = false;
    if (native) {
        uint32_t kf = to_kern_open_flags(flags);
        if (flags & O_NONBLOCK) kf |= abi::kOpenNonBlock;
        if (flags & O_CREAT) kf |= abi::kCreateMode | ((mode & abi::kCreateModeMask) << abi::kCreateModeShift);
        const int32_t r = ring_call_retry(libc_ring(), usr::make_sqe(abi::OpCode::kOpenAt, static_cast<uint32_t>(dirfd),
                                                                     reinterpret_cast<uintptr_t>(path),
                                                                     static_cast<uint32_t>(strlen(path)), kf, 1));
        if (r != abi::kErrNotImpl) return finish_open(r, resolved, flags);
    }
    return open_file(resolved, flags, mode);
}

ssize_t readfile(int dirfd, const char* pathname, void* buf, size_t count, int flags) {
    if (!buf && count > 0) { errno = EFAULT; return -1; }
    JoinedPath jp;
    const char* path = jp.resolve(dirfd, pathname);
    if (!path) { errno = ENOENT; return -1; }
    const uint32_t kf = to_kern_open_flags(flags) | abi::kOpenRead;
    const uint32_t plen = static_cast<uint32_t>(strlen(path));

    // Native 3-SQE linked batch: kOpen -> kRead(kSqeFlagLastFd) -> kClose(kSqeFlagLastFd).
    abi::Sqe s_open = usr::make_sqe(abi::OpCode::kOpen, 0, reinterpret_cast<uintptr_t>(path), plen, kf, 101);
    s_open.flags = abi::kSqeFlagLink;
    abi::Sqe s_read = usr::make_sqe(abi::OpCode::kRead, 0, reinterpret_cast<uintptr_t>(buf),
                                    static_cast<uint32_t>(count < kMostDirect ? count : kMostDirect), 0, 102);
    s_read.flags = abi::kSqeFlagLink | abi::kSqeFlagLastFd;
    abi::Sqe s_close = usr::make_sqe(abi::OpCode::kClose, 0, 0, 0, 0, 103);
    s_close.flags = abi::kSqeFlagLastFd;

    int32_t res[3]{abi::kErrIo, abi::kErrIo, abi::kErrIo};
    if (!ring_batch_3(libc_ring(), s_open, s_read, s_close, res)) { errno = EIO; return -1; }
    if (res[0] < 0) return io_result(res[0]);
    if (res[1] >= 0 || res[1] != abi::kErrInval || count == 0) return io_result(res[1]);

    // The file of a server: a single batch again, with the data in shared memory, if it fits.
    if (count < kBounce && t_page.ensure(4096)) {
        t_page.data[0] = '\0';
        abi::Sqe s_rshm = usr::make_sqe(abi::OpCode::kRead, 0, 0, static_cast<uint32_t>(count), 0, 104);
        s_rshm.flags = abi::kSqeFlagShm | abi::kSqeFlagLink | abi::kSqeFlagLastFd;
        s_rshm.aux[0] = t_page.id;
        int32_t sres[3]{abi::kErrIo, abi::kErrIo, abi::kErrIo};
        if (!ring_batch_3(libc_ring(), s_open, s_rshm, s_close, sres)) { errno = EIO; return -1; }
        if (sres[0] < 0 || sres[1] < 0) return io_result(sres[0] < 0 ? sres[0] : sres[1]);
        const size_t cp = (static_cast<size_t>(sres[1]) < count) ? static_cast<size_t>(sres[1]) : count;
        if (cp > 0) memcpy(buf, t_page.data, cp);
        return static_cast<ssize_t>(cp);
    }
    const int fd = open(path, (flags & ~O_WRONLY) | O_RDONLY);
    if (fd < 0) return -1;
    size_t total = 0;
    ssize_t n = 0;
    while (total < count && (n = read_at(fd, static_cast<uint8_t*>(buf) + total, count - total, static_cast<uint32_t>(total))) > 0)
        total += static_cast<size_t>(n);
    const int error = errno;
    close(fd);
    errno = error;
    return total ? static_cast<ssize_t>(total) : n;
}

ssize_t writefile(int dirfd, const char* pathname, const void* buf, size_t count, int flags) {
    if (!buf && count > 0) { errno = EFAULT; return -1; }
    JoinedPath jp;
    const char* path = jp.resolve(dirfd, pathname);
    if (!path) { errno = ENOENT; return -1; }
    const int oflags = flags == 0 ? O_WRONLY | O_CREAT | O_TRUNC : flags | O_WRONLY;
    // A single linked batch for what fits into a request: attributes and small files.
    if (count <= sizeof(abi::IpcMsg::data)) {
        abi::Sqe s_open = usr::make_sqe(abi::OpCode::kOpen, 0, reinterpret_cast<uintptr_t>(path),
                                        static_cast<uint32_t>(strlen(path)), to_kern_open_flags(oflags), 111);
        s_open.flags = abi::kSqeFlagLink;
        abi::Sqe s_write = usr::make_sqe(abi::OpCode::kWrite, 0, reinterpret_cast<uintptr_t>(buf),
                                         static_cast<uint32_t>(count), 0, 112);
        s_write.flags = abi::kSqeFlagLink | abi::kSqeFlagLastFd | abi::kSqeFlagWaitReply;
        abi::Sqe s_close = usr::make_sqe(abi::OpCode::kClose, 0, 0, 0, 0, 113);
        s_close.flags = abi::kSqeFlagLastFd;
        int32_t res[3]{abi::kErrIo, abi::kErrIo, abi::kErrIo};
        if (!ring_batch_3(libc_ring(), s_open, s_write, s_close, res)) { errno = EIO; return -1; }
        return io_result(res[0] < 0 ? res[0] : res[1]);
    }
    const int fd = open(path, oflags, 0666);
    if (fd < 0) return -1;
    const ssize_t n = write_at(fd, buf, count, 0);
    const int error = errno;
    close(fd);
    errno = error;
    return n;
}

ssize_t read(int fd, void* buf, size_t count) {
    const FileRef f = need_file(fd);
    if (!f) { errno = EBADF; return -1; }
    if (f->sock) return recv(fd, buf, count, 0);
    usr::FilePosition pos(libc_ring(), fd, !is_stream(fd));
    const ssize_t r = read_at(fd, buf, count, pos.at);
    if (r > 0) pos.at += static_cast<size_t>(r);
    return r;
}

off_t lseek(int fd, off_t offset, int whence) {
    if (!need_file(fd)) { errno = EBADF; return -1; }
    if (is_stream(fd)) { errno = ESPIPE; return -1; }
    if (whence != SEEK_SET && whence != SEEK_CUR && whence != SEEK_END) { errno = EINVAL; return -1; }
    const auto result = [](int64_t to) -> off_t {
        if (to < 0) errno = EINVAL;
        return to < 0 ? -1 : to;
    };
    uint64_t at = 0;
    if (whence == SEEK_CUR && offset == 0) {
        (void)usr::file_position(libc_ring(), fd, abi::kPositionGet, at);
        return result(static_cast<int64_t>(at));
    }
    if (whence == SEEK_SET) {
        at = static_cast<uint64_t>(offset);
        if (offset >= 0) (void)usr::file_position(libc_ring(), fd, abi::kPositionSet, at);
        return result(offset);
    }
    usr::FilePosition pos(libc_ring(), fd);
    const uint64_t base = whence == SEEK_END ? usr::file_size(libc_ring(), fd, pos.at) : pos.at;
    int64_t to;
    if (__builtin_add_overflow(static_cast<int64_t>(base), offset, &to)) { errno = EOVERFLOW; return -1; }
    if (to >= 0) pos.at = static_cast<uint64_t>(to);
    return result(to);
}

int ftruncate(int fd, off_t length) {
    if (!need_file(fd)) { errno = EBADF; return -1; }
    if (length < 0 || is_stream(fd)) { errno = EINVAL; return -1; }
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kFtruncate, static_cast<uint32_t>(fd), 0, 0, 0, 11);
    sq.offset = static_cast<uint64_t>(length);
    const int32_t r = ring_call_retry(libc_ring(), sq);
    return r < 0 ? static_cast<int>(io_result(r)) : 0;
}

int fchmod(int fd, mode_t mode) {
    abi::FileAttributes a{};
    a.mode = mode;
    return static_cast<int>(io_result(krnl_libc::file_control(fd, nullptr, abi::FileControl::kChmod, &a, sizeof(a))));
}

int fchown(int fd, uid_t uid, gid_t gid) {
    abi::FileAttributes a{};
    a.uid = uid;
    a.gid = gid;
    return static_cast<int>(io_result(krnl_libc::file_control(fd, nullptr, abi::FileControl::kChown, &a, sizeof(a))));
}

ssize_t readlink(const char* path, char* buf, size_t size) {
    if (!path || !buf || !size) { errno = EINVAL; return -1; }
    return io_result(krnl_libc::file_control(-1, path, abi::FileControl::kReadlink, buf, size < 4096 ? size : 4096));
}

int utimes(const char* path, const struct timeval times[2]) {
    if (!path) { errno = EINVAL; return -1; }
    abi::FileAttributes a{};
    if (times) {
        for (int i = 0; i < 2; ++i) {
            if (times[i].tv_usec < 0 || times[i].tv_usec >= 1000000) { errno = EINVAL; return -1; }
            if (times[i].tv_sec < 0 || times[i].tv_sec > UINT32_MAX) { errno = EOVERFLOW; return -1; }
        }
        a.atime = times[0].tv_sec;
        a.mtime = times[1].tv_sec;
    } else a.atime = a.mtime = time(nullptr);
    return static_cast<int>(io_result(krnl_libc::file_control(-1, path, abi::FileControl::kSetTimes, &a, sizeof(a))));
}

static int stat_of(const abi::Sqe& sqe, struct stat* st, uint32_t* kind = nullptr) {
    abi::FileAttributes a{};
    const auto op = sqe.op_flags & abi::kStatNoFollow ? abi::FileControl::kLstat : abi::FileControl::kStat;
    const int32_t dev = krnl_libc::file_control(sqe.handle, reinterpret_cast<const char*>(sqe.addr), op, &a, sizeof(a));
    *st = {};
    if (dev > 0) {
        st->st_dev = dev;
        st->st_ino = a.inode;
        st->st_mode = a.mode;
        st->st_size = a.size;
        st->st_blocks = a.blocks;
        st->st_blksize = a.block_size;
        st->st_nlink = a.links;
        st->st_uid = a.uid;
        st->st_gid = a.gid;
        st->st_atime = a.atime;
        st->st_mtime = a.mtime;
        st->st_ctime = a.ctime;
        if (kind) *kind = S_ISDIR(a.mode) ? 2 : 1;
        return 0;
    }
    if (dev != abi::kErrNotImpl && dev != abi::kErrNoMem) {
        errno = access_errno(dev);
        return -1;
    }
    abi::StatInfo ki{};
    abi::Sqe sq = sqe;
    abi::ClockTime mtime{};
    sq.op_flags |= abi::kStatMtime;
    sq.aux[1] = reinterpret_cast<uintptr_t>(&mtime);
    sq.aux[0] = reinterpret_cast<uintptr_t>(&ki);
    const int32_t r = ring_call_retry(libc_ring(), sq);
    if (r < 0) {
        errno = r == abi::kErrAgain ? ETIMEDOUT : access_errno(r);
        return -1;
    }
    st->st_nlink = 1;
    st->st_blksize = 4096;
    st->st_mtim.tv_sec = mtime.sec;
    st->st_mtim.tv_nsec = mtime.nsec;
    st->st_ino = ki.inode;
    st->st_mode = (ki.kind == 2u) ? (S_IFDIR | 0755u) : (S_IFREG | 0644u);
    st->st_size = ki.size;
    st->st_blocks = ki.blocks;
    if (kind) *kind = ki.kind;
    return 0;
}

int fstat(int fd, struct stat* st) {
    const FileRef f = need_file(fd);
    if (!st || !f) {
        errno = EBADF;
        return -1;
    }
    uint32_t kind = 0;
    const int r = stat_of(usr::make_sqe(abi::OpCode::kStat, static_cast<uint32_t>(fd), 0, 0, 0, 11), st, &kind);
    const bool by_path = (r != 0 || kind == 4) && tracked(f) && stat(f->path, st) == 0; // servers of other files know paths only
    if (r != 0 && !by_path) return -1;
    if (f->pipe) st->st_mode = S_IFIFO | 0600u;
    else if (owner_of(fd, *f.get()) == OpenFile::kTerminal) st->st_mode = S_IFCHR | 0620u;
    return 0;
}

int lstat(const char* path, struct stat* st) {
    if (!path || !st || !*path) { errno = path && st ? ENOENT : EINVAL; return -1; }
    return stat_of(usr::make_sqe(abi::OpCode::kStat, 0, reinterpret_cast<uintptr_t>(path),
                                 static_cast<uint32_t>(strlen(path)), abi::kStatNoFollow, 11), st);
}

int fstatat(int dirfd, const char* path, struct stat* st, int flags) {
    if (!path || !st) { errno = EINVAL; return -1; }
    if (flags & ~AT_SYMLINK_NOFOLLOW) { errno = EINVAL; return -1; }
    JoinedPath jp;
    const char* resolved = jp.resolve(dirfd, path);
    if (!resolved) return -1;
    return (flags & AT_SYMLINK_NOFOLLOW) ? lstat(resolved, st) : stat(resolved, st);
}

ssize_t pread(int fd, void* buf, size_t count, off_t offset) {
    if (offset < 0) { errno = EINVAL; return -1; }
    if (is_stream(fd)) { errno = ESPIPE; return -1; }
    return read_at(fd, buf, count, static_cast<uint64_t>(offset));
}

ssize_t pwrite(int fd, const void* buf, size_t count, off_t offset) {
    if (offset < 0) { errno = EINVAL; return -1; }
    if (is_stream(fd)) { errno = ESPIPE; return -1; }
    return write_at(fd, buf, count, static_cast<uint64_t>(offset));
}

// Where output for descriptor 1 or 2 goes when that is not open
static int console_fd() {
    int cons = __atomic_load_n(&g_cons_fd, __ATOMIC_ACQUIRE);
    if (cons >= 0) return cons;
    const int mine = open("/dev/cons", O_WRONLY | O_CLOEXEC);
    if (__atomic_compare_exchange_n(&g_cons_fd, &cons, mine, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return mine;
    if (mine >= 0) close(mine);
    return cons;
}

ssize_t write(int fd, const void* buf, size_t count) {
    const FileRef f = need_file(fd);
    if (!f) return write_at(fd == 1 || fd == 2 ? console_fd() : fd, buf, count, 0);
    if (f->sock) return send(fd, buf, count, 0);
    usr::FilePosition pos(libc_ring(), fd, !is_stream(fd));
    const ssize_t r = write_at(fd, buf, count, pos.at);
    if (r > 0) pos.at += static_cast<size_t>(r);
    if (r > 0 && f->append) pos.at = usr::file_size(libc_ring(), fd, pos.at);
    return r;
}

// Present one operation to the descriptor. In particular a short pipe read
// must not wait for the next vector, and one datagram must stay one datagram.
static ssize_t vector_io(int fd, const iovec* iov, int count, bool writing) {
    if (count < 0 || count > IOV_MAX) { errno = EINVAL; return -1; }
    if (!iov && count) { errno = EFAULT; return -1; }
    size_t size = 0;
    int first = -1;
    for (int i = 0; i < count; ++i) {
        if (!iov[i].iov_len) continue;
        if (iov[i].iov_len > SSIZE_MAX - size) { errno = EINVAL; return -1; }
        if (!iov[i].iov_base) { errno = EFAULT; return -1; }
        if (first < 0) first = i;
        size += iov[i].iov_len;
    }
    if (!size) return 0;
    if (iov[first].iov_len == size)
        return writing ? write(fd, iov[first].iov_base, size) : read(fd, iov[first].iov_base, size);

    unsigned char local[512];
    auto* buf = size <= sizeof(local) ? local : static_cast<unsigned char*>(malloc(size));
    if (!buf) { errno = ENOMEM; return -1; }
    const auto copy = [&](size_t bytes) {
        size_t at = 0;
        for (int i = first; i < count && at < bytes; ++i) {
            const size_t n = iov[i].iov_len < bytes - at ? iov[i].iov_len : bytes - at;
            if (!n) continue;
            if (writing) memcpy(buf + at, iov[i].iov_base, n);
            else memcpy(iov[i].iov_base, buf + at, n);
            at += n;
        }
    };
    if (writing) copy(size);
    const ssize_t result = writing ? write(fd, buf, size) : read(fd, buf, size);
    if (!writing && result > 0) copy(static_cast<size_t>(result));
    if (buf != local) free(buf);
    return result;
}

ssize_t readv(int fd, const iovec* iov, int count) { return vector_io(fd, iov, count, false); }
ssize_t writev(int fd, const iovec* iov, int count) { return vector_io(fd, iov, count, true); }

int close(int fd) {
    set_file(fd, nullptr);
    if (sys_close(fd) >= 0) return 0;
    errno = EBADF;
    return -1;
}

int dup2(int oldfd, int newfd) {
    if (oldfd < 0 || newfd < 0) { errno = EBADF; return -1; }
    const int32_t r = sys_dup(oldfd, static_cast<uint32_t>(newfd));
    if (r >= 0) return static_cast<int>(r);
    errno = r == abi::kErrNoMem ? EMFILE : krnl_libc::err_to_errno(r, EBADF);
    return -1;
}

int dup3(int oldfd, int newfd, int flags) {
    if (oldfd == newfd || (flags & ~O_CLOEXEC)) { errno = EINVAL; return -1; }
    const int32_t r = oldfd < 0 || newfd < 0 ? abi::kErrBadFd : sys_dup(oldfd, static_cast<uint32_t>(newfd), 0, flags & O_CLOEXEC);
    if (r >= 0) return r;
    errno = r == abi::kErrNoMem ? EMFILE : krnl_libc::err_to_errno(r, EBADF);
    return -1;
}

int dup(int oldfd) {
    const int32_t r = oldfd < 0 ? abi::kErrBadFd : sys_dup(oldfd, abi::kDupLowest);
    if (r >= 0) return static_cast<int>(r);
    errno = r == abi::kErrNoMem ? EMFILE : krnl_libc::err_to_errno(r, EBADF);
    return -1;
}

int chdir(const char* path) {
    if (!path || !*path) { errno = path ? ENOENT : EINVAL; return -1; }
    const int32_t r = ring_call_retry(libc_ring(), usr::make_sqe(abi::OpCode::kChdir, 0,
                                                                 reinterpret_cast<uintptr_t>(path),
                                                                 static_cast<uint32_t>(strlen(path)), 0, 2));
    if (r == 0) return 0;
    errno = r == abi::kErrInval ? ENOTDIR : access_errno(r, ENOENT);
    return -1;
}

char* getcwd(char* buf, size_t size) {
    if (!buf || size < 2) return nullptr;
    const ssize_t n = readfile(AT_FDCWD, "/proc/cwd", buf, size - 1, 0);
    if (n <= 0) return nullptr;
    buf[n] = '\0';
    return buf;
}

int execve(const char* path, char* const argv[], char* const envp[]) {
    struct stat st{};
    if (!path || path[0] == '\0') { errno = ENOENT; return -1; }
    if (stat(path, &st) != 0) return -1;
    if (!S_ISREG(st.st_mode)) { errno = EACCES; return -1; }
    if (st.st_size < 52 || static_cast<uint64_t>(st.st_size) > 0xFFFFF000ULL) { errno = ENOEXEC; return -1; }
    size_t args_len = 0, env_len = 0, old_len = 0;
    char* args = joined(argv, '\0', &args_len);
    char* env = joined(envp, '\0', &env_len);
    char* old_env = envp ? read_proc_all("/proc/env", &old_len) : nullptr;
    int32_t r = abi::kErrNoMem;
    if (args && env && (old_env || !envp)) {
        abi::Sqe sq = usr::make_sqe(abi::OpCode::kExec, 0, 0, 0, args_len ? abi::kSpawnArgv : 0u, 2);
        if (args_len) sq.aux[0] = reinterpret_cast<uintptr_t>(args), sq.aux[1] = args_len;
        const int32_t fd = r = usr::open_program(libc_ring(), path, sq);
        if (r >= 0 && envp) r = set_env(env, env_len);
        if (r >= 0) r = usr::ring_call(libc_ring(), sq);
        if (fd >= 0) {
            usr::ring_call(libc_ring(), usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 2));
            if (envp) (void)set_env(old_env, old_len);
        }
    }
    free(old_env), free(env), free(args);
    errno = r < 0 && r != abi::kErrInval ? krnl_libc::err_to_errno(r, EIO) : ENOEXEC;
    return -1;
}

int execv(const char* path, char* const argv[]) {
    return execve(path, argv, nullptr);
}

int poll(struct pollfd* fds, nfds_t nfds, int timeout_ms) {
    static_assert(sizeof(struct pollfd) == sizeof(abi::PollFd));
    if (!fds && nfds) { errno = EFAULT; return -1; }
    const uint32_t ms = timeout_ms < 0 ? abi::kPollForever : static_cast<uint32_t>(timeout_ms);
    const abi::Sqe sq = usr::make_sqe(abi::OpCode::kPoll, 0, reinterpret_cast<uintptr_t>(fds), nfds, ms, 2);
    const int32_t r = usr::ring_call(libc_ring(), sq);
    if (r >= 0) return r;
    errno = r == abi::kErrPerm ? EFAULT : krnl_libc::err_to_errno(r, EINVAL);
    return -1;
}

int stat(const char* path, struct stat* st) {
    if (!path || !st || !*path) { errno = path && st ? ENOENT : EINVAL; return -1; }
    return stat_of(usr::make_sqe(abi::OpCode::kStat, 0, reinterpret_cast<uintptr_t>(path), static_cast<uint32_t>(strlen(path)), 0, 11), st);
}

int mkdir(const char* path, uint32_t mode) {
    if (!path) { errno = EINVAL; return -1; }
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kMkdir, 0, reinterpret_cast<uintptr_t>(path),
                                static_cast<uint32_t>(strlen(path)), 0, 12);
    sq.op_flags = abi::kCreateMode | ((mode & abi::kCreateModeMask) << abi::kCreateModeShift);
    const int32_t r = ring_call_retry(libc_ring(), sq);
    if (r == 0) return 0;
    errno = r == abi::kErrNoMem ? ENOSPC : access_errno(r);
    return -1;
}

static int remove_path(const char* path, uint32_t flags) {
    if (!path) { errno = EINVAL; return -1; }
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kUnlink, 0, reinterpret_cast<uintptr_t>(path),
                                static_cast<uint32_t>(strlen(path)), 0, 13);
    sq.op_flags = flags;
    const int32_t r = ring_call_retry(libc_ring(), sq);
    if (r >= 0) return r;
    errno = access_errno(r);
    return -1;
}

int unlink(const char* path) { return remove_path(path, 0); }
int rmdir(const char* path) { return remove_path(path, abi::kUnlinkDir); }

static int32_t two_paths(abi::OpCode op, const char* oldpath, const char* newpath) {
    abi::Sqe sq = usr::make_sqe(op, 0, reinterpret_cast<uintptr_t>(oldpath),
                                static_cast<uint32_t>(strlen(oldpath)), 0, 14);
    sq.aux[0] = reinterpret_cast<uintptr_t>(newpath);
    sq.aux[1] = strlen(newpath);
    return ring_call_retry(libc_ring(), sq);
}

int rename(const char* oldpath, const char* newpath) {
    if (!oldpath || !newpath) { errno = EINVAL; return -1; }
    return static_cast<int>(io_result(two_paths(abi::OpCode::kRename, oldpath, newpath)));
}

int link(const char* oldpath, const char* newpath) {
    if (!oldpath || !newpath) { errno = EINVAL; return -1; }
    const int32_t r = two_paths(abi::OpCode::kLink, oldpath, newpath);
    if (r == abi::kErrNotImpl) { errno = EPERM; return -1; } // a file system without hard links
    return static_cast<int>(io_result(r));
}

struct krnl_dir {
    char* buf; // the whole listing
    size_t len;
    size_t pos;
    int fd;
    struct dirent ent;
};

DIR* opendir(const char* path) {
    const int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return nullptr;
    struct stat st{};
    if (fstat(fd, &st) == 0 && !S_ISDIR(st.st_mode)) {
        close(fd);
        errno = ENOTDIR;
        return nullptr;
    }
    auto* d = static_cast<krnl_dir*>(calloc(1, sizeof(krnl_dir)));
    if (d) d->fd = fd;
    ssize_t n = d ? 1 : -1;
    for (size_t cap = 0; n > 0; d->len += n > 0 ? static_cast<size_t>(n) : 0u) {
        if (d->len == cap) {
            cap = cap ? cap * 2 : 4096;
            char* const grown = static_cast<char*>(realloc(d->buf, cap));
            if (!grown) {
                n = -1;
                break;
            }
            d->buf = grown;
        }
        n = read(fd, d->buf + d->len, cap - d->len);
    }
    const int error = errno;
    if (n < 0) {
        if (d) (void)closedir(d);
        else close(fd);
        errno = error;
        return nullptr;
    }
    return d;
}

struct dirent* readdir(DIR* d) {
    if (!d) return nullptr;
    while (d->pos < d->len && d->buf[d->pos] == '\0') {
        ++d->pos;
    }
    if (d->pos >= d->len) return nullptr;
    const size_t start = d->pos;
    while (d->pos < d->len && d->buf[d->pos] != '\0') {
        ++d->pos;
    }
    // The listing encodes directories with a trailing slash.
    const bool is_dir = d->buf[d->pos - 1] == '/';
    size_t len = d->pos - start - (is_dir ? 1u : 0u);
    if (len >= sizeof(d->ent.d_name)) len = sizeof(d->ent.d_name) - 1;
    memcpy(d->ent.d_name, d->buf + start, len);
    d->ent.d_name[len] = '\0';
    d->ent.d_type = is_dir ? DT_DIR : DT_REG;
    return &d->ent;
}

void rewinddir(DIR* d) {
    if (d) d->pos = 0;
}

int closedir(DIR* d) {
    if (!d) return -1;
    if (d->fd >= 0) close(d->fd);
    free(d->buf);
    free(d);
    return 0;
}

int dirfd(DIR* d) {
    if (!d || d->fd < 0) { errno = EINVAL; return -1; }
    return d->fd;
}

int pipe(int fds[2]) { return pipe2(fds, 0); }

int pipe2(int fds[2], int flags) {
    if (flags & ~(O_CLOEXEC | O_NONBLOCK)) { errno = EINVAL; return -1; }
    int32_t p[2] = {-1, -1};
    const int32_t r = usr::ring_call(libc_ring(), usr::make_sqe(abi::OpCode::kPipe, 0,
                                                                reinterpret_cast<uintptr_t>(p),
                                                                sizeof(p), flags & O_CLOEXEC ? uint32_t{abi::kOpenCloseOnExec} : 0u, 4));
    if (r != 0) {
        errno = r == abi::kErrNoMem ? EMFILE : r == abi::kErrPerm || r == abi::kErrInval ? EFAULT : krnl_libc::err_to_errno(r);
        return -1;
    }
    for (int i = 0; i < 2; ++i) {
        fds[i] = p[i];
        if (flags & O_NONBLOCK) (void)krnl_libc::file_status(p[i], abi::kStatusSet | abi::kStatusNonBlock);
    }
    return 0;
}

// The child has the calling thread alone; locks the others held are free in it.
pid_t fork(void) {
    using krnl_libc::Fork;
    if (krnl_libc::g_thread_fork) krnl_libc::g_thread_fork(Fork::kPrepare);
    for (Lock* l : kForkLocks) l->lock();
    if (usr::heap_fork_begin) usr::heap_fork_begin();
    const pid_t r = static_cast<pid_t>(usr::ring_call(libc_ring(), usr::make_sqe(abi::OpCode::kFork, 0, 0, 0, 0, 5)));
    if (usr::heap_fork_end) usr::heap_fork_end(r == 0);
    if (r == 0) {
        g_pid = usr::ring_call(libc_ring(), usr::make_sqe(abi::OpCode::kGetId, 0, 0, 0, 0, 5));
        krnl_libc::t_self->tid = static_cast<uint32_t>(g_pid);
        krnl_libc::g_first = krnl_libc::t_self;
        krnl_libc::g_others = 0;
        t_page = t_bulk = {}; // the mappings stayed with the parent
        krnl_libc::sock_release_buffer(false);
        const auto free_stream = [](krnl_file& f) {
            f.copied = f.unread() != 0;
            if (f.owner == krnl_libc::t_self) return;
            f.owner = nullptr;
            f.depth = 0;
            f.lock.reset();
        };
        for (krnl_file* f : kStdStreams) free_stream(*f);
        for (krnl_file* f = g_streams; f; f = f->next) free_stream(*f);
        for (Lock* l : kForkLocks) l->reset();
        if (krnl_libc::g_exiting_thread != krnl_libc::t_self) krnl_libc::g_exiting.reset();
    } else {
        for (size_t i = sizeof(kForkLocks) / sizeof(kForkLocks[0]); i > 0; --i) kForkLocks[i - 1]->unlock();
    }
    if (krnl_libc::g_thread_fork) krnl_libc::g_thread_fork(r == 0 ? Fork::kChild : Fork::kParent);
    if (r < 0) {
        errno = r == abi::kErrNoMem ? EAGAIN : krnl_libc::err_to_errno(r);
        return -1;
    }
    return r;
}

pid_t getpid(void) {
    return g_pid;
}

pid_t waitpid(pid_t pid, int* status, int options) {
    if (pid < -1) { errno = ECHILD; return -1; }
    const bool nohang = (options & WNOHANG) != 0, any = pid <= 0; // all processes are in one group
    uint32_t code = 0, sig = 0;
    abi::Sqe sqe = usr::make_sqe(abi::OpCode::kWait, any ? 0u : static_cast<uint32_t>(pid), 0, 0,
                                 (any ? abi::kWaitChildren : 0u) | (nohang ? abi::kWaitNoHang : 0u), 6);
    if (any) sqe.aux[0] = reinterpret_cast<uintptr_t>(&code);
    sqe.aux[1] = reinterpret_cast<uintptr_t>(&sig);
    const uint32_t before = krnl_libc::t_self->interrupted;
    int32_t rc;
    while ((rc = usr::ring_call(libc_ring(), sqe)) == abi::kErrAgain) {
        if (nohang) return 0;
        if (krnl_libc::t_self->interrupted != before) { errno = EINTR; return -1; }
    }
    if (rc < 0) { errno = ECHILD; return -1; }
    if (!any) code = static_cast<uint32_t>(rc);
    if (status) *status = static_cast<int>(sig ? sig : (code & 0xFFu) << 8);
    return any ? rc : pid;
}

// For functions that a signal handler may call: the ring of the thread can have a request in progress then.
static int32_t call_in_handler(const abi::Sqe& sqe) {
    abi::IoRing ring;
    usr::ring_init(ring);
    return usr::ring_call(ring, sqe);
}

void _exit(int status) {
    (void)call_in_handler(usr::make_sqe(abi::OpCode::kExit, 0, 0, 0, static_cast<uint32_t>(status) & 0xFFu, 7));
    for (;;) {}
}

static void* heap_alloc(size_t size, void*& idle_out, size_t& idle_bytes) {
    void* p = g_heap.alloc(size);
    if (!p && grow_heap(size)) p = g_heap.alloc(size);
    if (g_heap.take_idle(idle_out, idle_bytes)) {
        g_heap_mapped -= idle_bytes;
    } else {
        idle_out = nullptr;
        idle_bytes = 0;
    }
    return p;
}

void* malloc(size_t size) {
    if (size == 0) return nullptr;
    void* p;
    void* idle = nullptr;
    size_t idle_bytes = 0;
    {
        Guard g(g_heap_lock);
        p = heap_alloc(size, idle, idle_bytes);
    }
    if (idle) {
        usr::ring_call(libc_ring(), usr::make_sqe(abi::OpCode::kUnmap, 0, reinterpret_cast<uintptr_t>(idle), static_cast<uint32_t>(idle_bytes), 0, 1));
    }
    if (!p) errno = ENOMEM;
    return p;
}

void* calloc(size_t nmemb, size_t size) {
    if (nmemb == 0u || size == 0u) return malloc(0u);
    if (nmemb > 0x7FFF0000u || size > 0x7FFF0000u || nmemb > 0x7FFF0000u / size) {
        errno = ENOMEM;
        return nullptr;
    }
    const size_t total = nmemb * size;
    auto* const p = static_cast<uint8_t*>(malloc(total));
    if (!p) return nullptr;
    // Whole pages of large blocks become absent ones, which are zero at their first use.
    constexpr size_t kLarge = 128u << 10;
    if (total >= kLarge) {
        const uintptr_t mask = static_cast<uintptr_t>(sysconf(_SC_PAGESIZE)) - 1u;
        uint8_t* const lo = reinterpret_cast<uint8_t*>((reinterpret_cast<uintptr_t>(p) + mask) & ~mask);
        uint8_t* const hi = reinterpret_cast<uint8_t*>(reinterpret_cast<uintptr_t>(p + total) & ~mask);
        const abi::Sqe drop = usr::make_sqe(abi::OpCode::kAdvise, 0, reinterpret_cast<uintptr_t>(lo), static_cast<uint32_t>(hi - lo), abi::kAdvDontNeed, 1);
        if (usr::ring_call(libc_ring(), drop) == 0) {
            memset(p, 0, static_cast<size_t>(lo - p));
            memset(hi, 0, static_cast<size_t>(p + total - hi));
            return p;
        }
    }
    memset(p, 0, total);
    return p;
}

void* realloc(void* ptr, size_t size) {
    if (!ptr) return malloc(size);
    if (size == 0) { free(ptr); return nullptr; }
    void* np = nullptr;
    void* idle = nullptr;
    size_t idle_bytes = 0;
    {
        Guard g(g_heap_lock);
        if (void* p = g_heap.resize(ptr, size)) return p;
        const size_t old = g_heap.usable(ptr);
        if (!old) return nullptr;
        np = g_heap.alloc(size);
        if (!np && grow_heap(size)) np = g_heap.alloc(size);
        if (!np) { errno = ENOMEM; return nullptr; }
        memcpy(np, ptr, old < size ? old : size);
        g_heap.release(ptr);
        if (g_heap.take_idle(idle, idle_bytes)) g_heap_mapped -= idle_bytes;
    }
    while (idle) {
        usr::ring_call(libc_ring(), usr::make_sqe(abi::OpCode::kUnmap, 0, reinterpret_cast<uintptr_t>(idle), static_cast<uint32_t>(idle_bytes), 0, 1));
        idle = nullptr;
        idle_bytes = 0;
        Guard g(g_heap_lock);
        if (g_heap.take_idle(idle, idle_bytes)) g_heap_mapped -= idle_bytes;
    }
    return np;
}

void free(void* ptr) {
    if (!ptr) return;
    void* idle = nullptr;
    size_t idle_bytes = 0;
    {
        Guard g(g_heap_lock);
        g_heap.release(ptr);
        if (g_heap.take_idle(idle, idle_bytes)) g_heap_mapped -= idle_bytes;
    }
    while (idle) {
        usr::ring_call(libc_ring(), usr::make_sqe(abi::OpCode::kUnmap, 0, reinterpret_cast<uintptr_t>(idle), static_cast<uint32_t>(idle_bytes), 0, 1));
        idle = nullptr;
        idle_bytes = 0;
        Guard g(g_heap_lock);
        if (g_heap.take_idle(idle, idle_bytes)) g_heap_mapped -= idle_bytes;
    }
}

static uint64_t u64_divmod(uint64_t n, uint32_t d, uint32_t* rem_out) {
#if __SIZEOF_POINTER__ == 8
    if (rem_out) *rem_out = static_cast<uint32_t>(n % d);
    return n / d;
#else
    uint64_t q = 0, r = 0;
    for (int i = 63; i >= 0; --i) {
        r = (r << 1) | ((n >> i) & 1ULL);
        if (r >= d) { r -= d; q |= (1ULL << i); }
    }
    if (rem_out) *rem_out = static_cast<uint32_t>(r);
    return q;
#endif
}

int vsnprintf(char* buf, size_t cap, const char* fmt, va_list ap) {
    size_t pos = 0;
    auto emit = [&](char c) {
        if (cap > 0 && pos + 1 < cap) buf[pos] = c;
        ++pos;
    };
    auto emit_pad = [&](int count, char ch) {
        for (int k = 0; k < count; ++k) emit(ch);
    };
    for (size_t i = 0; fmt[i] != '\0'; ++i) {
        if (fmt[i] != '%') {
            emit(fmt[i]);
            continue;
        }
        const size_t start = i++;
        if (fmt[i] == '\0') break;
        bool left = false, plus = false, space = false, zero = false, alt = false;
        while (true) {
            if (fmt[i] == '-') { left = true; ++i; }
            else if (fmt[i] == '+') { plus = true; ++i; }
            else if (fmt[i] == ' ') { space = true; ++i; }
            else if (fmt[i] == '0') { zero = true; ++i; }
            else if (fmt[i] == '#') { alt = true; ++i; }
            else break;
        }
        (void)alt;
        int width = 0;
        if (fmt[i] == '*') { width = va_arg(ap, int); if (width < 0) { left = true; width = (width == INT32_MIN) ? INT32_MAX : -width; } ++i; }
        else while (fmt[i] >= '0' && fmt[i] <= '9') { width = width * 10 + (fmt[i++] - '0'); }
        int prec = -1;
        if (fmt[i] == '.') {
            ++i;
            prec = 0;
            if (fmt[i] == '*') { prec = va_arg(ap, int); if (prec < 0) prec = -1; ++i; }
            else while (fmt[i] >= '0' && fmt[i] <= '9') { prec = prec * 10 + (fmt[i++] - '0'); }
        }
        int lmod = 0;
        bool long_double = false;
        if (fmt[i] == 'l') { lmod = 1; ++i; if (fmt[i] == 'l') { lmod = 2; ++i; } }
        else if (fmt[i] == 'h') { lmod = -1; ++i; if (fmt[i] == 'h') { lmod = -2; ++i; } }
        else if (fmt[i] == 'z' || fmt[i] == 't') { lmod = (sizeof(size_t) == 8) ? 2 : 0; ++i; }
        else if (fmt[i] == 'j') { lmod = 2; ++i; }
        else if (fmt[i] == 'L') { long_double = true; ++i; }

        const char spec = fmt[i];
        if (spec == '\0') break;
        if (spec == '%') {
            emit('%');
        } else if (spec == 'n') {
            if (lmod == 2) *va_arg(ap, long long*) = static_cast<long long>(pos);
            else if (lmod == 1) *va_arg(ap, long*) = static_cast<long>(pos);
            else if (lmod == -1) *va_arg(ap, short*) = static_cast<short>(pos);
            else if (lmod == -2) *va_arg(ap, signed char*) = static_cast<signed char>(pos);
            else *va_arg(ap, int*) = static_cast<int>(pos);
        } else if (spec == 'c') {
            const char ch = static_cast<char>(va_arg(ap, int));
            if (!left && width > 1) emit_pad(width - 1, ' ');
            emit(ch);
            if (left && width > 1) emit_pad(width - 1, ' ');
        } else if (spec == 's') {
            const char* s = va_arg(ap, const char*);
            if (!s) s = "(null)";
            size_t len = 0;
            if (prec >= 0) {
                const size_t max_len = static_cast<size_t>(prec);
                while (len < max_len && s[len] != '\0') ++len;
            } else {
                len = strlen(s);
            }
            const int pad = (width > static_cast<int>(len)) ? (width - static_cast<int>(len)) : 0;
            if (!left) emit_pad(pad, ' ');
            for (size_t k = 0; k < len; ++k) emit(s[k]);
            if (left) emit_pad(pad, ' ');
        } else if (spec == 'd' || spec == 'i' || spec == 'u' || spec == 'x' || spec == 'X' || spec == 'o' || spec == 'p') {
            bool is_signed = (spec == 'd' || spec == 'i');
            uint64_t uv = 0;
            bool neg = false;
            const uint64_t orig_uv = [&]() -> uint64_t {
                if (spec == 'p') {
                    return reinterpret_cast<uintptr_t>(va_arg(ap, void*));
                } else if (is_signed) {
                    int64_t sv = (lmod == 2) ? va_arg(ap, long long)
                               : (lmod == 1) ? va_arg(ap, long)
                               : (lmod == -1) ? static_cast<short>(va_arg(ap, int))
                               : (lmod == -2) ? static_cast<signed char>(va_arg(ap, int))
                               : va_arg(ap, int);
                    if (sv < 0) { neg = true; return static_cast<uint64_t>(0) - static_cast<uint64_t>(sv); }
                    return static_cast<uint64_t>(sv);
                } else {
                    return (lmod == 2) ? va_arg(ap, unsigned long long)
                         : (lmod == 1) ? va_arg(ap, unsigned long)
                         : (lmod == -1) ? static_cast<unsigned short>(va_arg(ap, unsigned int))
                         : (lmod == -2) ? static_cast<unsigned char>(va_arg(ap, unsigned int))
                         : va_arg(ap, unsigned int);
                }
            }();
            uv = orig_uv;
            const uint32_t base = (spec == 'x' || spec == 'X' || spec == 'p') ? 16u : (spec == 'o' ? 8u : 10u);
            const char* digs = (spec == 'X') ? "0123456789ABCDEF" : "0123456789abcdef";
            char tmp[32];
            int n = 0;
            if (uv == 0) {
                if (prec != 0 || (alt && spec == 'o')) tmp[n++] = '0';
            } else {
                while (uv > 0) { uint32_t rem = 0; uv = u64_divmod(uv, base, &rem); tmp[n++] = digs[rem]; }
            }
            const char* pfx = "";
            if (spec == 'p') pfx = "0x";
            else if (alt && orig_uv != 0 && spec == 'x') pfx = "0x";
            else if (alt && orig_uv != 0 && spec == 'X') pfx = "0X";
            else if (alt && orig_uv != 0 && spec == 'o') pfx = "0";
            else if (neg) pfx = "-";
            else if (plus && is_signed) pfx = "+";
            else if (space && is_signed) pfx = " ";
            const int plen = static_cast<int>(strlen(pfx));
            const int zpad = (prec > n) ? (prec - n) : 0;
            const int total = plen + zpad + n;
            const int pad = (width > total) ? (width - total) : 0;
            if (!left && (!zero || prec >= 0)) emit_pad(pad, ' ');
            for (int k = 0; k < plen; ++k) emit(pfx[k]);
            if (!left && zero && prec < 0) emit_pad(pad, '0');
            emit_pad(zpad, '0');
            while (n > 0) emit(tmp[--n]);
            if (left) emit_pad(pad, ' ');
        } else if (spec == 'f' || spec == 'F' || spec == 'e' || spec == 'E' || spec == 'g' || spec == 'G' || spec == 'a' || spec == 'A') {
#if defined(__sparc__) && !defined(__arch64__) && __SIZEOF_LONG_DOUBLE__ == 16
            // The V8 ABI passes its address; clang 23's va_arg takes the words there for the value
            const double v = long_double ? static_cast<double>(*va_arg(ap, const long double*)) : va_arg(ap, double);
#else
            const double v = long_double ? static_cast<double>(va_arg(ap, long double)) : va_arg(ap, double);
#endif
            libc_flt::FmtBuf fb;
            size_t pfx_len = 0;
            libc_flt::format_double(fb, v, spec, prec, alt, plus, space, &pfx_len);
            const bool is_special = isnan(v) || isinf(v);
            const int flen = static_cast<int>(fb.len);
            const int pad = (width > flen) ? (width - flen) : 0;
            if (!left && (!zero || is_special)) emit_pad(pad, ' ');
            for (size_t k = 0; k < pfx_len && k < fb.len; ++k) emit(fb.p[k]);
            if (!left && zero && !is_special) emit_pad(pad, '0');
            for (size_t k = pfx_len; k < fb.len; ++k) emit(fb.p[k]);
            if (left) emit_pad(pad, ' ');
        } else { // unknown conversions print as they are, like in glibc
            for (size_t k = start; k <= i; ++k) emit(fmt[k]);
        }
    }
    if (cap > 0) buf[(pos < cap) ? pos : (cap - 1)] = '\0';
    return static_cast<int>(pos);
}

int vsprintf(char* buf, const char* fmt, va_list ap) {
    return vsnprintf(buf, 65536u, fmt, ap);
}

int sprintf(char* buf, const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    const int n = vsnprintf(buf, 65536u, fmt, ap);
    va_end(ap);
    return n;
}

int snprintf(char* buf, size_t cap, const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    const int n = vsnprintf(buf, cap, fmt, ap);
    va_end(ap);
    return n;
}

static char* g_empty_environ[1] = {nullptr};
char** environ = g_empty_environ;

char* getenv(const char* name) {
    if (!name || name[0] == '\0') return nullptr;
    Guard g(g_env_lock);
    if (!g_env_cached) {
        free(g_env_buf);
        g_env_buf = read_proc_all("/proc/env", &g_env_len);
        g_env_cached = true;
    }
    return g_env_buf ? const_cast<char*>(usr::env_value(g_env_buf, g_env_len, name, strlen(name))) : nullptr;
}

// Without a value the variable is removed.
static int change_env(const char* name, const char* value, bool replace) {
    const size_t name_len = name ? strcspn(name, "=") : 0;
    if (name_len == 0 || name[name_len] != '\0') { errno = EINVAL; return -1; }
    Guard g(g_env_lock);
    size_t len = 0;
    char* env = read_proc_all("/proc/env", &len);
    if (!env) { errno = ENOMEM; return -1; }
    if (!replace && usr::env_value(env, len, name, name_len)) { free(env); return 0; }
    len = usr::env_remove(env, len, name, name_len);
    if (value) {
        const size_t value_size = strlen(value) + 1u;
        auto* next = static_cast<char*>(realloc(env, len + name_len + 1u + value_size));
        if (!next) { free(env); errno = ENOMEM; return -1; }
        env = next;
        memcpy(env + len, name, name_len);
        env[len + name_len] = '=';
        memcpy(env + len + name_len + 1u, value, value_size);
        len += name_len + 1u + value_size;
    }
    const int32_t r = set_env(env, len);
    free(env);
    g_env_cached = false;
    return r >= 0 ? 0 : static_cast<int>(io_result(r));
}

int setenv(const char* name, const char* value, int overwrite) {
    if (!value) { errno = EINVAL; return -1; }
    return change_env(name, value, overwrite != 0);
}

int unsetenv(const char* name) { return change_env(name, nullptr, true); }

void flockfile(FILE* f) {
    if (__atomic_load_n(&f->owner, __ATOMIC_RELAXED) != krnl_libc::t_self) {
        f->lock.lock();
        __atomic_store_n(&f->owner, krnl_libc::t_self, __ATOMIC_RELAXED);
    }
    ++f->depth;
}

int ftrylockfile(FILE* f) {
    if (__atomic_load_n(&f->owner, __ATOMIC_RELAXED) != krnl_libc::t_self) {
        if (!krnl_libc::word_try_lock(&f->lock.word)) return -1;
        __atomic_store_n(&f->owner, krnl_libc::t_self, __ATOMIC_RELAXED);
    }
    ++f->depth;
    return 0;
}

void funlockfile(FILE* f) {
    if (--f->depth) return;
    __atomic_store_n(&f->owner, nullptr, __ATOMIC_RELAXED);
    f->lock.unlock();
}

static FILE* new_stream(int fd) {
    auto* f = static_cast<krnl_file*>(calloc(1, sizeof(krnl_file)));
    if (!f) return nullptr;
    f->fd = fd;
    f->unget_ch = -1;
    Guard g(g_streams_lock);
    f->next = g_streams;
    if (g_streams) g_streams->prev = f;
    g_streams = f;
    return f;
}

FILE* fopen(const char* path, const char* mode) {
    if (!path || !mode) return nullptr;
    int flags = strchr(mode, '+') ? O_RDWR : mode[0] == 'r' ? O_RDONLY : O_WRONLY;
    if (mode[0] == 'w') flags |= O_CREAT | O_TRUNC | (strchr(mode, 'x') ? O_EXCL : 0);
    else if (mode[0] == 'a') flags |= O_CREAT | O_APPEND;
    else if (mode[0] != 'r') { errno = EINVAL; return nullptr; }
    if (strchr(mode, 'e')) flags |= O_CLOEXEC;
    const int fd = open(path, flags, 0666);
    if (fd < 0) return nullptr;
    FILE* f = new_stream(fd);
    if (!f) close(fd);
    else if (mode[0] == 'a' && !is_stream(fd)) (void)lseek(fd, 0, SEEK_END);
    return f;
}

FILE* fdopen(int fd, const char* /*mode*/) {
    return fd < 0 ? nullptr : new_stream(fd);
}

static size_t write_all_raw(int fd, const uint8_t* p, size_t n) {
    size_t done = 0;
    while (done < n) {
        const ssize_t w = write(fd, p + done, n - done);
        if (w <= 0) break;
        done += static_cast<size_t>(w);
    }
    return done;
}

static int flush_write(FILE* f) {
    if (!f || f->wbuf_len == 0) return 0;
    const size_t n = f->wbuf_len;
    const size_t done = write_all_raw(f->fd, f->wbuf, n);
    if (done < n) {
        if (done > 0) memmove(f->wbuf, f->wbuf + done, n - done);
        f->wbuf_len = static_cast<uint32_t>(n - done);
        f->err = true;
        return EOF;
    }
    f->wbuf_len = 0;
    return 0;
}

// Ends the buffered input of a file: its position is where the stream is.
static int stop_reading(FILE* f) {
    const uint32_t unread = f->copied ? 0 : f->unread();
    f->rbuf_len = f->rbuf_at = 0;
    if (f->rbuf_cap > kFileBufMin) f->rbuf_cap = kFileBufMin;
    f->unget_ch = -1;
    return unread && lseek(f->fd, -static_cast<off_t>(unread), SEEK_CUR) < 0 ? EOF : 0;
}

int fclose(FILE* stream) {
    if (!stream) return -1;
    if (!stream->is_std) {
        Guard g(g_streams_lock);
        (stream->prev ? stream->prev->next : g_streams) = stream->next;
        if (stream->next) stream->next->prev = stream->prev;
    }
    int rc;
    {
        StreamGuard g(stream);
        const int flush_rc = flush_write(stream);
        if (!is_stream(stream->fd)) (void)stop_reading(stream);
        free(stream->rbuf);
        stream->rbuf = nullptr;
        stream->rbuf_cap = stream->rbuf_len = stream->rbuf_at = 0;
        free(stream->wbuf);
        stream->wbuf = nullptr;
        stream->wbuf_cap = stream->wbuf_len = 0;
        rc = close(stream->fd);
        if (flush_rc != 0) rc = EOF;
    }
    if (!stream->is_std) free(stream);
    return rc;
}

namespace {
// The buffered input at the position, read now if there is none; 0 at the end and after errors.
size_t file_fill(FILE* f, const uint8_t** at) {
    *at = f->rbuf + f->rbuf_at;
    if (f->unread()) return f->unread();
    if (f->eof) return 0;
    const bool sequential = f->rbuf_len != 0;
    uint32_t cap = f->rbuf_cap ? f->rbuf_cap : kFileBufMin;
    if (sequential && cap < kFileBufMax) cap *= 2;
    f->rbuf_len = f->rbuf_at = 0;
    f->copied = false;
    if (cap != f->rbuf_cap || !f->rbuf) {
        auto* bigger = static_cast<uint8_t*>(realloc(f->rbuf, cap));
        if (bigger) f->rbuf = bigger, f->rbuf_cap = cap;
        else if (!f->rbuf) errno = ENOMEM;
    }
    const ssize_t r = f->rbuf ? read(f->fd, f->rbuf, f->rbuf_cap) : -1;
    if (r < 0) f->err = true;
    if (r == 0) f->eof = true;
    if (r <= 0) return 0;
    f->rbuf_len = static_cast<uint32_t>(r);
    *at = f->rbuf;
    return f->rbuf_len;
}

} // namespace

int fflush(FILE* stream) {
    if (!stream) {
        int rc = 0;
        Guard g(g_streams_lock);
        for (FILE* f : kStdStreams) {
            StreamGuard sg(f);
            if (flush_write(f) != 0) rc = EOF;
            if (f->rbuf_len && !is_stream(f->fd) && stop_reading(f) != 0) rc = EOF;
        }
        for (FILE* f = g_streams; f; f = f->next) {
            StreamGuard sg(f);
            if (flush_write(f) != 0) rc = EOF;
            if (f->rbuf_len && !is_stream(f->fd) && stop_reading(f) != 0) rc = EOF;
        }
        return rc;
    }
    StreamGuard g(stream);
    int rc = flush_write(stream);
    if (stream->rbuf_len && !is_stream(stream->fd) && stop_reading(stream) != 0) rc = EOF;
    return rc;
}
int fileno(FILE* stream) { return stream ? stream->fd : -1; }
int setvbuf(FILE* stream, char* /*buf*/, int mode, size_t /*size*/) {
    if (!stream) return -1;
    StreamGuard g(stream);
    if (flush_write(stream) != 0) return -1;
    if (mode == _IONBF) {
        stream->unbuf = true;
        stream->line_buf = false;
    } else if (mode == _IOLBF) {
        stream->unbuf = false;
        stream->line_buf = true;
    } else if (mode == _IOFBF) {
        stream->unbuf = false;
        stream->line_buf = false;
    } else {
        return -1;
    }
    return 0;
}
int feof(FILE* stream) { return (stream && stream->eof) ? 1 : 0; }
int ferror(FILE* stream) { return (stream && stream->err) ? 1 : 0; }
void clearerr(FILE* stream) { if (stream) { stream->eof = false; stream->err = false; } }

int fseeko(FILE* stream, off_t offset, int whence) {
    if (!stream) { errno = EINVAL; return -1; }
    StreamGuard g(stream);
    if (is_stream(stream->fd)) { errno = ESPIPE; return -1; }
    if (stream->wbuf_len && flush_write(stream) != 0) return -1;
    const off_t buffered = static_cast<off_t>(stream->unread()) + (stream->unget_ch >= 0);
    if (whence == SEEK_CUR && __builtin_sub_overflow(offset, buffered, &offset)) { errno = EOVERFLOW; return -1; }
    if (lseek(stream->fd, offset, whence) < 0) return -1;
    stream->rbuf_len = stream->rbuf_at = 0; // lseek counted what was unread
    (void)stop_reading(stream);
    stream->eof = false;
    return 0;
}

off_t ftello(FILE* stream) {
    if (!stream) { errno = EINVAL; return -1; }
    StreamGuard g(stream);
    if (stream->wbuf_len && flush_write(stream) != 0) return -1;
    const off_t at = lseek(stream->fd, 0, SEEK_CUR);
    return at < 0 ? -1 : at - stream->unread() - (stream->unget_ch >= 0);
}

int fseek(FILE* stream, long offset, int whence) { return fseeko(stream, offset, whence); }

long ftell(FILE* stream) {
    const off_t at = ftello(stream);
    if (at > __LONG_MAX__) { errno = EOVERFLOW; return -1; }
    return static_cast<long>(at);
}

// off_t is already 64 bits on all krnl targets.
FILE* fopen64(const char* path, const char* mode) { return fopen(path, mode); }
int fseeko64(FILE* stream, off64_t offset, int whence) { return fseeko(stream, offset, whence); }
off64_t ftello64(FILE* stream) { return ftello(stream); }

void rewind(FILE* stream) {
    StreamGuard g(stream);
    if (stream) { fseek(stream, 0, SEEK_SET); clearerr(stream); }
}

size_t fread(void* ptr, size_t size, size_t nmemb, FILE* stream) {
    if (!ptr || !stream || size == 0 || nmemb == 0) return 0;
    if (nmemb > SIZE_MAX / size) {
        errno = EOVERFLOW;
        return 0;
    }
    if (stream == stdin && g_stdout_obj.wbuf_len) (void)fflush(stdout);
    StreamGuard g(stream);
    if (stream->wbuf_len && flush_write(stream) != 0) return 0;
    const size_t want = size * nmemb;
    auto* dst = static_cast<uint8_t*>(ptr);
    size_t done = 0;
    if (stream->unget_ch >= 0 && done < want) {
        dst[done++] = static_cast<uint8_t>(stream->unget_ch);
        stream->unget_ch = -1;
    }
    while (done < want) {
        const uint8_t* at = nullptr;
        if (!stream->unread() && !stream->eof && want - done >= (stream->rbuf_cap ? stream->rbuf_cap : kFileBufMin)) {
            const ssize_t r = read(stream->fd, dst + done, want - done);
            if (r < 0) stream->err = true;
            if (r == 0) stream->eof = true;
            if (r <= 0) break;
            done += static_cast<size_t>(r);
            continue;
        }
        size_t n = file_fill(stream, &at);
        if (n == 0) break;
        if (n > want - done) n = want - done;
        memcpy(dst + done, at, n);
        done += n;
        stream->rbuf_at += static_cast<uint32_t>(n);
    }
    return done / size;
}

int fgetc(FILE* stream) {
    unsigned char ch = 0;
    return (fread(&ch, 1, 1, stream) == 1) ? static_cast<int>(ch) : EOF;
}
int getc(FILE* stream) { return fgetc(stream); }
int getchar(void) { return fgetc(stdin); }
int ungetc(int c, FILE* stream) {
    if (!stream || c == EOF) return EOF;
    StreamGuard g(stream);
    stream->unget_ch = static_cast<unsigned char>(c);
    stream->eof = false;
    return c;
}
int fputc(int c, FILE* stream) {
    const unsigned char ch = static_cast<unsigned char>(c);
    return (fwrite(&ch, 1, 1, stream) == 1) ? static_cast<int>(ch) : EOF;
}
int putc(int c, FILE* stream) { return fputc(c, stream); }
int putchar(int c) { return fputc(c, stdout); }
int fputs(const char* s, FILE* stream) {
    if (!s || !stream) return EOF;
    const size_t n = strlen(s);
    return (fwrite(s, 1, n, stream) == n) ? static_cast<int>(n) : EOF;
}

size_t fwrite(const void* ptr, size_t size, size_t nmemb, FILE* stream) {
    if (!ptr || !stream || size == 0 || nmemb == 0) return 0;
    if (nmemb > SIZE_MAX / size) {
        errno = EOVERFLOW;
        return 0;
    }
    StreamGuard g(stream);
    const size_t total = size * nmemb;
    const auto* src = static_cast<const uint8_t*>(ptr);
    if (stream->rbuf_len && !is_stream(stream->fd)) (void)stop_reading(stream);

    if (stream->unbuf || (stream->wbuf_len == 0 && total >= kWriteBufSize)) {
        const size_t done = write_all_raw(stream->fd, src, total);
        if (done < total) stream->err = true;
        return done / size;
    }

    if (!stream->wbuf) {
        auto* wb = static_cast<uint8_t*>(malloc(kWriteBufSize));
        if (!wb) {
            const size_t done = write_all_raw(stream->fd, src, total);
            if (done < total) stream->err = true;
            return done / size;
        }
        stream->wbuf = wb;
        stream->wbuf_cap = kWriteBufSize;
        stream->wbuf_len = 0;
    }

    size_t done = 0;
    while (done < total) {
        const size_t space = stream->wbuf_cap - stream->wbuf_len;
        const size_t rem = total - done;
        if (stream->wbuf_len == 0 && rem >= stream->wbuf_cap) {
            const size_t w = write_all_raw(stream->fd, src + done, rem);
            done += w;
            if (w < rem) { stream->err = true; break; }
            break;
        }
        const size_t take = rem < space ? rem : space;
        memcpy(stream->wbuf + stream->wbuf_len, src + done, take);
        stream->wbuf_len += static_cast<uint32_t>(take);
        done += take;
        if (stream->wbuf_len == stream->wbuf_cap) {
            if (flush_write(stream) != 0) {
                return (done >= stream->wbuf_len ? (done - stream->wbuf_len) : 0u) / size;
            }
        }
    }
    if (stream->line_buf && stream->wbuf_len > 0 && memchr(src, '\n', done) != nullptr) {
        if (flush_write(stream) != 0) {
            return (done >= stream->wbuf_len ? (done - stream->wbuf_len) : 0u) / size;
        }
    }
    return done / size;
}

char* fgets(char* s, int size, FILE* stream) {
    if (!s || size <= 0 || !stream) return nullptr;
    if (stream == stdin && g_stdout_obj.wbuf_len) (void)fflush(stdout);
    StreamGuard g(stream);
    if (stream->wbuf_len && flush_write(stream) != 0) return nullptr;
    const size_t most = static_cast<size_t>(size) - 1u;
    size_t n = 0;
    if (stream->unget_ch >= 0 && n < most) {
        s[n++] = static_cast<char>(stream->unget_ch);
        stream->unget_ch = -1;
    }
    while (n < most && (n == 0 || s[n - 1] != '\n')) {
        const uint8_t* at = nullptr;
        size_t part = file_fill(stream, &at);
        if (part == 0) {
            if (n == 0 || !stream->eof) return nullptr;
            break;
        }
        if (part > most - n) part = most - n;
        if (const void* nl = memchr(at, '\n', part)) part = static_cast<size_t>(static_cast<const uint8_t*>(nl) - at) + 1u;
        memcpy(s + n, at, part);
        n += part;
        stream->rbuf_at += static_cast<uint32_t>(part);
    }
    s[n] = '\0';
    return s;
}

int vfprintf(FILE* stream, const char* fmt, va_list ap) {
    char buf[1024];
    va_list ap2;
    va_copy(ap2, ap);
    const int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    if (n <= 0) {
        va_end(ap2);
        return n;
    }
    if (static_cast<size_t>(n) < sizeof(buf)) {
        va_end(ap2);
        return fwrite(buf, 1, static_cast<size_t>(n), stream) == static_cast<size_t>(n) ? n : -1;
    }
    char* dyn = static_cast<char*>(malloc(static_cast<size_t>(n) + 1u));
    if (!dyn) {
        va_end(ap2);
        const size_t fallback = sizeof(buf) - 1u;
        return fwrite(buf, 1, fallback, stream) == fallback ? n : -1;
    }
    vsnprintf(dyn, static_cast<size_t>(n) + 1u, fmt, ap2);
    va_end(ap2);
    const bool ok = fwrite(dyn, 1, static_cast<size_t>(n), stream) == static_cast<size_t>(n);
    free(dyn);
    return ok ? n : -1;
}

int fprintf(FILE* stream, const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    const int n = vfprintf(stream, fmt, ap);
    va_end(ap);
    return n;
}

int vprintf(const char* fmt, va_list ap) {
    return vfprintf(stdout, fmt, ap);
}

int printf(const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    const int n = vfprintf(stdout, fmt, ap);
    va_end(ap);
    return n;
}

int remove(const char* path) { return unlink(path); }

void perror(const char* s) {
    if (s && s[0]) fprintf(stderr, "%s: %s\n", s, strerror(errno));
    else fprintf(stderr, "%s\n", strerror(errno));
}

int puts(const char* s) {
    if (!s) return EOF;
    const size_t n = strlen(s);
    StreamGuard g(stdout);
    if (n > 0 && fwrite(s, 1, n, stdout) != n) return EOF;
    if (fputc('\n', stdout) == EOF) return EOF;
    return n < static_cast<size_t>(__INT_MAX__) ? static_cast<int>(n + 1u) : 1;
}

static bool parse_dotted_ipv4(const char* s, uint32_t* be_out) {
    uint32_t parts[4] = {0, 0, 0, 0};
    int idx = 0;
    bool has_digit = false;
    for (const char* p = s; *p != '\0' && *p != '\n' && *p != '\r'; ++p) {
        if (*p == '.') {
            if (!has_digit || idx >= 3) return false;
            ++idx;
            has_digit = false;
        } else if (*p >= '0' && *p <= '9') {
            parts[idx] = parts[idx] * 10u + static_cast<uint32_t>(*p - '0');
            if (parts[idx] > 255u) return false;
            has_digit = true;
        } else {
            return false;
        }
    }
    if (idx != 3 || !has_digit) return false;
    const uint32_t h = (parts[0] << 24) | (parts[1] << 16) | (parts[2] << 8) | parts[3];
    *be_out = abi::cpu_to_be32(h);
    return true;
}

int dns_resolve(const char* host, uint32_t* ipv4_be_out) {
    if (!host || !ipv4_be_out || host[0] == '\0') return -1;
    if (parse_dotted_ipv4(host, ipv4_be_out)) return 0;
    const int fd = open("/dev/net/dns", O_RDWR);
    if (fd < 0) return -1;
    char q[256]{};
    const int qn = snprintf(q, sizeof(q), "resolve %s", host);
    if (qn <= 0 || static_cast<size_t>(qn) >= sizeof(q)) {
        close(fd);
        return -1;
    }
    write(fd, q, static_cast<size_t>(qn));
    char resp[32]{};
    const ssize_t rn = pread(fd, resp, sizeof(resp) - 1, 0); // the answer starts at 0, not after the query
    close(fd);
    if (rn <= 0) return -1;
    resp[rn] = '\0';
    return parse_dotted_ipv4(resp, ipv4_be_out) ? 0 : -1;
}

int symlink(const char* target, const char* linkpath) {
    if (!target || !linkpath) { errno = EINVAL; return -1; }
    return static_cast<int>(io_result(krnl_libc::file_control(-1, linkpath, abi::FileControl::kSymlink, const_cast<char*>(target), strlen(target) + 1)));
}

int chmod(const char* path, uint32_t mode) {
    if (!path) { errno = EINVAL; return -1; }
    abi::FileAttributes a{};
    a.mode = mode;
    return static_cast<int>(io_result(krnl_libc::file_control(-1, path, abi::FileControl::kChmod, &a, sizeof(a))));
}

mode_t umask(mode_t mask) {
    return static_cast<mode_t>(usr::ring_call(libc_ring(), usr::make_sqe(abi::OpCode::kUmask, mask & 0777u, 0, 0, 0, 2)));
}

int chown(const char* path, uid_t uid, gid_t gid) {
    if (!path) { errno = EINVAL; return -1; }
    abi::FileAttributes a{};
    a.uid = uid;
    a.gid = gid;
    return static_cast<int>(io_result(krnl_libc::file_control(-1, path, abi::FileControl::kChown, &a, sizeof(a))));
}

static int write_ctl_cmd(const char* ctl_path, const char* cmd) {
    const int fd = open(ctl_path, O_WRONLY);
    if (fd < 0) return -1;
    const ssize_t r = write(fd, cmd, strlen(cmd));
    close(fd);
    return r > 0 ? 0 : -1;
}

// Every mounted file system with a .ctl file; false if one reports an error
static bool sync_volumes() {
    const int fd = open("/proc/mounts", O_RDONLY);
    if (fd < 0) return errno != EIO;
    char* text = nullptr;
    size_t len = 0, room = 0;
    for (ssize_t n = 1; n > 0; len += static_cast<size_t>(n)) {
        if (room - len < 512) {
            char* const more = static_cast<char*>(realloc(text, room + 4096));
            if (!more) break;
            text = more, room += 4096;
        }
        n = read(fd, text + len, room - len - 1);
        if (n < 0) n = 0;
    }
    close(fd);
    bool ok = true;
    const char* const end = text + len;
    for (const char *line = text, *next; line < end; line = next) {
        next = static_cast<const char*>(memchr(line, '\n', static_cast<size_t>(end - line)));
        next = next ? next + 1 : end;
        const auto word = [&](const char*& at) {
            const auto* const stop = static_cast<const char*>(memchr(at, ' ', static_cast<size_t>(next - at)));
            const char* const from = at;
            at = stop ? stop + 1 : next;
            return stop ? static_cast<size_t>(stop - from) : size_t{0};
        };
        const char* at = line;
        (void)word(at);
        const char* const dir = at;
        const size_t dir_len = word(at);
        const char* const type = at;
        const size_t type_len = word(at);
        const auto is = [&](const char* name) { return type_len == strlen(name) && !memcmp(type, name, type_len); };
        if (dir_len == 0 || !(is("ext2") || is("btrfs") || is("reiserfs") || is("vfat") || is("exfat"))) continue;
        char* const ctl = static_cast<char*>(malloc(dir_len + sizeof("/.ctl")));
        if (!ctl) { ok = false; break; }
        memcpy(ctl, dir, dir_len);
        strcpy(ctl + (dir_len == 1 ? 0 : dir_len), "/.ctl");
        if (write_ctl_cmd(ctl, "sync") != 0 && errno == EIO) ok = false;
        free(ctl);
    }
    free(text);
    if (write_ctl_cmd("/dev/blk0.ctl", "sync") != 0 && errno == EIO) ok = false;
    return ok;
}

int fsync(int fd) {
    const int32_t r = krnl_libc::file_control(fd, nullptr, abi::FileControl::kSync, nullptr, 0);
    if (r != abi::kErrNotImpl) return io_result(r);
    // Legacy filesystems have a mount-wide sync command only.
    if (sync_volumes()) return 0;
    errno = EIO;
    return -1;
}

void sync(void) {
    (void)sync_volumes();
}

char* strchr(const char* s, int c) {
    const char ch = static_cast<char>(c);
    for (; *s != '\0'; ++s) {
        if (*s == ch) return const_cast<char*>(s);
    }
    return (ch == '\0') ? const_cast<char*>(s) : nullptr;
}

char* strtok(char* str, const char* delim) {
    static char* saved = nullptr;
    char* p = str ? str : saved;
    if (!p) return nullptr;
    while (*p != '\0' && strchr(delim, *p) != nullptr) ++p;
    if (*p == '\0') { saved = nullptr; return nullptr; }
    char* tok = p;
    while (*p != '\0' && strchr(delim, *p) == nullptr) ++p;
    if (*p != '\0') {
        *p = '\0';
        saved = p + 1;
    } else {
        saved = nullptr;
    }
    return tok;
}

void qsort(void* base, size_t nmemb, size_t size, int (*compar)(const void*, const void*)) {
    if (!base || nmemb < 2 || size == 0 || !compar) return;
    auto* bytes = static_cast<uint8_t*>(base);
    auto swap_elem = [&](size_t a, size_t b) {
        uint8_t* pa = bytes + a * size;
        uint8_t* pb = bytes + b * size;
        for (size_t k = 0; k < size; ++k) {
            const uint8_t tmp = pa[k];
            pa[k] = pb[k];
            pb[k] = tmp;
        }
    };
    size_t gap = 1; // as usr::sort
    while (gap < nmemb / 3) gap = 3 * gap + 1;
    for (; gap > 0; gap /= 3) {
        for (size_t i = gap; i < nmemb; ++i) {
            for (size_t j = i; j >= gap && compar(bytes + (j - gap) * size, bytes + j * size) > 0; j -= gap) {
                swap_elem(j - gap, j);
            }
        }
    }
}

int system(const char* command) {
    if (!command) return 1;
    static constexpr char kShMod[] = "sh";
    char* const argv[] = {const_cast<char*>(kShMod), const_cast<char*>("-c"), const_cast<char*>(command), nullptr};
    size_t len = 0;
    char* args = joined(argv, '\0', &len);
    if (!args) { errno = ENOMEM; return -1; }
    auto opened = [](int fd) { return need_file(fd) ? fd : -1; };
    abi::Sqe sp = usr::make_sqe(abi::OpCode::kSpawn, 0, reinterpret_cast<uintptr_t>(kShMod),
                                sizeof(kShMod) - 1, 2u | abi::kSpawnArgv, 240);
    sp.aux[0] = reinterpret_cast<uintptr_t>(args);
    sp.aux[1] = len;
    sp.aux[2] = abi::spawn_stdio(opened(0), opened(1), opened(2));
    const int32_t pid = usr::ring_call(libc_ring(), sp);
    free(args);
    if (pid < 0) return static_cast<int>(io_result(pid));
    int st = 0;
    return waitpid(pid, &st, 0) == pid ? st : -1;
}

int kill(pid_t pid, int sig) {
    if (pid <= 0 || sig <= 0 || sig > 31) { errno = EINVAL; return -1; }
    const int32_t r = call_in_handler(usr::make_sqe(abi::OpCode::kSignal, static_cast<uint32_t>(pid), 0, 0,
                                                    static_cast<uint32_t>(sig), 241));
    if (r < 0) errno = r == abi::kErrNoEnt ? ESRCH : krnl_libc::err_to_errno(r, ESRCH);
    return r < 0 ? -1 : 0;
}

int raise(int sig) {
    const int32_t self = call_in_handler(usr::make_sqe(abi::OpCode::kGetId, 0, 0, 0, 1, 0));
    return kill(self, sig);
}

void abort(void) {
    (void)raise(abi::kSigAbrt); // returns if it is ignored or after a handler
    (void)call_in_handler(usr::make_sqe(abi::OpCode::kSigAction, abi::kSigAbrt, abi::kSigDfl, 0, 0, 0));
    (void)raise(abi::kSigAbrt);
    _exit(127);
}

int usleep(uint32_t usec) {
    const struct timespec t{static_cast<time_t>(usec / 1000000u), static_cast<long>(usec % 1000000u * 1000u)};
    return nanosleep(&t, nullptr);
}

unsigned int sleep(unsigned int seconds) {
    const struct timespec t{static_cast<time_t>(seconds), 0};
    if (seconds > 0) nanosleep(&t, nullptr);
    return 0;
}

int nanosleep(const struct timespec* req, struct timespec* rem) {
    if (!req || req->tv_sec < 0 || req->tv_nsec < 0 || req->tv_nsec >= 1000000000L) {
        errno = EINVAL;
        return -1;
    }
    uint64_t ms = static_cast<uint64_t>(req->tv_sec) * 1000u + (static_cast<uint32_t>(req->tv_nsec) + 999999u) / 1000000u;
    if (ms == 0) usr::ring_call(libc_ring(), usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 242));
    while (ms > 0) { // a request takes 32 bits
        const uint32_t n = ms < UINT32_MAX ? static_cast<uint32_t>(ms) : UINT32_MAX;
        while (usr::ring_call(libc_ring(), usr::make_sqe(abi::OpCode::kSleep, 0, 0, 0, n, 242)) == abi::kErrAgain) {}
        ms -= n;
    }
    if (rem) *rem = {};
    return 0;
}

void* mmap(void* addr, size_t length, int prot, int flags, int fd, off_t offset) {
    const bool file = !(flags & MAP_ANONYMOUS), shared = flags & MAP_SHARED;
    const size_t page = sysconf(_SC_PAGESIZE);
    if (!length || shared == !!(flags & MAP_PRIVATE) || (file && (offset < 0 || (offset & (page - 1))))) {
        errno = EINVAL;
        return MAP_FAILED;
    }
    if (file && ((flags & MAP_FIXED) || !(prot & PROT_READ) || (prot & PROT_EXEC))) {
        errno = ENOTSUP;
        return MAP_FAILED;
    }
    if (length > UINT32_MAX - (page - 1) || (file && static_cast<uint64_t>(offset) + length > (1ull << 32))) {
        errno = EOVERFLOW;
        return MAP_FAILED;
    }
    const size_t aligned = (length + page - 1) & ~(page - 1);
    uint32_t kprot = (prot & PROT_READ ? abi::kProtRead : 0u) | (prot & PROT_WRITE ? abi::kProtWrite : 0u) |
                     (prot & PROT_EXEC ? abi::kProtExec : 0u);
    if (file && !shared) kprot |= abi::kProtWrite;
    kprot |= shared ? abi::kMapShared : abi::kMapLazy;
    if (file && shared) kprot |= abi::kMapFile;
    const uintptr_t hint = (!file && !(flags & MAP_FIXED) && addr) ? (reinterpret_cast<uintptr_t>(addr) & ~(page - 1u)) : 0;
    uint64_t va = 0;
    auto mp = usr::make_sqe(abi::OpCode::kMap, file ? static_cast<uint32_t>(fd) : 0, hint, aligned, kprot, 250);
    mp.aux[0] = reinterpret_cast<uintptr_t>(&va);
    mp.aux[1] = file ? offset : 0;
    int32_t r = ring_call_retry(libc_ring(), mp);
    if ((r == abi::kErrExists || r == abi::kErrInval) && hint) {
        va = 0;
        mp.addr = 0;
        r = ring_call_retry(libc_ring(), mp);
    }
    if (r || !va) {
        errno = r == abi::kErrNotImpl ? ENOTSUP : access_errno(r, ENOMEM);
        return MAP_FAILED;
    }
    auto* result = reinterpret_cast<char*>(static_cast<uintptr_t>(va));
    if (!file && (prot & (PROT_READ | PROT_WRITE | PROT_EXEC)) == 0) {
        if (mprotect(result, aligned, PROT_NONE) != 0) {
            const int e = errno;
            munmap(result, aligned);
            errno = e;
            return MAP_FAILED;
        }
    }
    // Private file mappings start as a snapshot. pread preserves the file position.
    if (file && !shared) {
        size_t done = 0;
        while (done < length) {
            const ssize_t n = pread(fd, result + done, length - done, offset + done);
            if (n <= 0) {
                if (n < 0 || !done || done <= aligned - page) {
                    const int e = n < 0 ? errno : EINVAL;
                    munmap(result, length);
                    errno = e;
                    return MAP_FAILED;
                }
                break;
            }
            done += n;
        }
        if (!(prot & PROT_WRITE) && mprotect(result, length, prot)) {
            const int e = errno;
            munmap(result, length);
            errno = e;
            return MAP_FAILED;
        }
    }
    return result;
}

int msync(void* addr, size_t length, int flags) {
    if (!addr || !length || length > UINT32_MAX || (flags != MS_SYNC && flags != MS_ASYNC)) {
        errno = EINVAL;
        return -1;
    }
    // Both modes can complete synchronously.
    auto sq = usr::make_sqe(abi::OpCode::kAdvise, 0, reinterpret_cast<uintptr_t>(addr), length, abi::kAdvSync, 253);
    return static_cast<int>(io_result(ring_call_retry(libc_ring(), sq)));
}

int munmap(void* addr, size_t length) {
    if (!addr || length == 0) {
        errno = EINVAL;
        return -1;
    }
    const size_t pg = static_cast<size_t>(sysconf(_SC_PAGESIZE));
    const size_t mask = (pg > 0 ? pg : 4096u) - 1u;
    if (length > SIZE_MAX - mask) {
        errno = EINVAL;
        return -1;
    }
    const size_t aligned = (length + mask) & ~mask;
    if (aligned > UINT32_MAX) {
        errno = EINVAL;
        return -1;
    }
    abi::Sqe um = usr::make_sqe(abi::OpCode::kUnmap, 0, reinterpret_cast<uintptr_t>(addr),
                                static_cast<uint32_t>(aligned), 0, 251);
    if (usr::ring_call(libc_ring(), um) != 0) {
        errno = EINVAL;
        return -1;
    }
    return 0;
}

int mprotect(void* addr, size_t len, int prot) {
    if (len == 0) return 0;
    if (len > UINT32_MAX) { errno = ENOMEM; return -1; }
    const uint32_t flags = (prot & PROT_READ ? abi::kProtRead : 0u) | (prot & PROT_WRITE ? abi::kProtWrite : 0u) | (prot & PROT_EXEC ? abi::kProtExec : 0u);
    const int32_t r = usr::ring_call(libc_ring(), usr::make_sqe(abi::OpCode::kProtect, 0, reinterpret_cast<uintptr_t>(addr), static_cast<uint32_t>(len), flags, 252));
    if (r == 0) return 0;
    errno = access_errno(r, EINVAL);
    return -1;
}

int swapon(const char* path, int /*swapflags*/) {
    if (!path || !*path) {
        errno = EINVAL;
        return -1;
    }
    const bool is_blk = strncmp(path, "/dev/blk", 8) == 0 || strncmp(path, "/dev/zram", 9) == 0 ||
                        strncmp(path, "/dev/loop", 9) == 0;
    const int fd = open(path, O_RDWR | (is_blk ? O_EXCL : 0));
    if (fd < 0) return -1;
    uint64_t bytes = 0;
    struct stat st{};
    if (fstat(fd, &st) == 0 && st.st_size > 0) {
        bytes = static_cast<uint64_t>(st.st_size);
    }
    uint8_t* const hdr = static_cast<uint8_t*>(calloc(1, volume::kProbeBytes));
    if (!hdr) {
        close(fd);
        errno = ENOMEM;
        return -1;
    }
    for (size_t at = 0; at < volume::kProbeBytes;) {
        const ssize_t got = pread(fd, hdr + at, volume::kProbeBytes - at, static_cast<off_t>(at));
        if (got <= 0) break;
        at += static_cast<size_t>(got);
    }
    // Linux v1 swap header: version and last page
    if (volume::has_swap_header(hdr)) {
        uint32_t version = 0, last_page = 0;
        memcpy(&version, hdr + 1024, sizeof(version));
        memcpy(&last_page, hdr + 1028, sizeof(last_page));
        if (version == 1u && last_page >= 1u) {
            const uint64_t hdr_bytes = (static_cast<uint64_t>(last_page) + 1u) * 4096u;
            if (bytes == 0 || hdr_bytes < bytes) bytes = hdr_bytes;
        }
    }
    free(hdr);
    if (bytes < 8192u) {
        close(fd);
        errno = EINVAL;
        return -1;
    }
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kSwap, static_cast<uint32_t>(fd),
                                reinterpret_cast<uintptr_t>(path), static_cast<uint32_t>(strlen(path)),
                                abi::kSwapOn, 254);
    sq.offset = bytes;
    const int32_t r = ring_call_retry(libc_ring(), sq);
    close(fd);
    if (r == 0) return 0;
    errno = krnl_libc::err_to_errno(r, EINVAL);
    return -1;
}

int swapoff(const char* /*path*/) {
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kSwap, 0, 0, 0, abi::kSwapOff, 255);
    const int32_t r = ring_call_retry(libc_ring(), sq);
    if (r == 0) return 0;
    errno = r == abi::kErrNoEnt ? EINVAL : krnl_libc::err_to_errno(r);
    return -1;
}

} // extern "C"

void krnl_libc::sync_streams() {
    const auto sync = [](FILE* f) {
        const krnl_libc::Thread* owner = __atomic_load_n(&f->owner, __ATOMIC_RELAXED);
        if (owner && owner != t_self) return; // another thread may wait for input
        if (f->wbuf_len) (void)flush_write(f);
        if (f->unread() && !is_stream(f->fd)) (void)stop_reading(f);
    };
    Guard g(g_streams_lock);
    for (FILE* f : kStdStreams) sync(f);
    for (FILE* f = g_streams; f; f = f->next) sync(f);
}
