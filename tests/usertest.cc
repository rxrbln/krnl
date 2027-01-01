// Guest side of the test of users: what the shell cannot try. Runs as a normal user with a file that has mode 0222.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/ring_client.h"
#include "common/shm_map.h"
#include "libc/errno.h"
#include "libc/signal.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/mman.h"
#include "libc/sys/stat.h"
#include "libc/sys/wait.h"
#include "libc/fcntl.h"
#include "libc/unistd.h"

namespace {

int g_failed = 0;

void check(const char* what, bool ok) {
    if (!ok) ++g_failed, printf("FAIL: %s\n", what);
}

// Opens the file, reads and closes it in one call to the kernel; the result of the read
int32_t read_in_batch(abi::IoRing& ring, uint32_t shm, const char* path, uint32_t flags) {
    abi::Sqe sq[3] = {
        usr::make_sqe(abi::OpCode::kOpen, 0, reinterpret_cast<uintptr_t>(path), static_cast<uint32_t>(strlen(path)), flags, 1),
        usr::make_sqe(abi::OpCode::kRead, 0, 0, 64, 0, 2),
        usr::make_sqe(abi::OpCode::kClose, 0, 0, 0, 0, 3),
    };
    sq[0].flags = abi::kSqeFlagLink;
    sq[1].flags = abi::kSqeFlagShm | abi::kSqeFlagLink | abi::kSqeFlagLastFd;
    sq[1].aux[0] = shm;
    sq[2].flags = abi::kSqeFlagLastFd;
    for (const abi::Sqe& s : sq) usr::ring_push(ring, s);
    int32_t result = abi::kErrIo;
    for (int done = 0; done < 3;) {
        if (const intptr_t r = usr::ring_enter(ring); r < 0) return static_cast<int32_t>(r);
        for (abi::Cqe c; usr::ring_pop_cqe(ring, c); ++done) if (c.user_data == 2) result = c.result;
    }
    return result;
}

void check_openat_rename(const char* base) {
    char old_dir[96], new_dir[96], old_file[96], new_file[96];
    snprintf(old_dir, sizeof(old_dir), "%s/usertest-openat", base);
    snprintf(new_dir, sizeof(new_dir), "%s/usertest-openat-moved", base);
    snprintf(old_file, sizeof(old_file), "%s/data", old_dir);
    snprintf(new_file, sizeof(new_file), "%s/data", new_dir);
    (void)unlink(old_file);
    (void)unlink(new_file);
    (void)rmdir(old_dir);
    (void)rmdir(new_dir);
    check("openat directory setup", mkdir(old_dir, 0700) == 0);
    const int out = open(old_file, O_WRONLY | O_CREAT | O_EXCL, 0600);
    check("openat file setup", out >= 0 && write(out, "x", 1) == 1);
    if (out >= 0) close(out);
    const int dir = open(old_dir, O_RDONLY | O_DIRECTORY);
    check("rename an open directory", dir >= 0 && rename(old_dir, new_dir) == 0);
    const int in = dir < 0 ? -1 : openat(dir, "data", O_RDONLY | O_NOFOLLOW);
    check("openat uses the directory descriptor after rename", in >= 0);
    char value = 0;
    check("openat reads the renamed child", in >= 0 && read(in, &value, 1) == 1 && value == 'x');
    if (in >= 0) close(in);
    check("a removed directory gets no new files", unlink(new_file) == 0 && rmdir(new_dir) == 0 && dir >= 0 &&
          openat(dir, "late", O_WRONLY | O_CREAT | O_NOFOLLOW, 0600) < 0 && errno == ENOENT);
    if (dir >= 0) close(dir);
}

void check_ring_counter_validation() {
    const size_t page_size = static_cast<size_t>(sysconf(_SC_PAGESIZE));
    auto* base = static_cast<char*>(mmap(nullptr, 2 * page_size, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0));
    check("two-page ring mapping", base != MAP_FAILED);
    if (base == MAP_FAILED) return;
    auto* ring = reinterpret_cast<abi::IoRing*>(base + page_size - offsetof(abi::IoRing, cq));
    usr::ring_init(*ring);
    ring->sq_tail = abi::kRingCapacity + 1;
    check("copied ring rejects excess SQ occupancy", usr::ring_enter(*ring) == abi::kErrInval);
    usr::ring_init(*ring);
    ring->cq_tail = abi::kRingCapacity + 1;
    check("copied ring rejects excess CQ occupancy", usr::ring_enter(*ring) == abi::kErrInval);
    munmap(base, 2 * page_size);
}

void check_elf_buffer_errors() {
    static abi::IoRing ring;
    usr::ring_init(ring);
    uint8_t malformed[64]{};
    abi::Sqe sp = usr::make_sqe(abi::OpCode::kSpawn, 0, 1, sizeof(malformed), abi::kSpawnElfBuf, 2);
    check("spawn rejects an unreadable ELF buffer", usr::ring_call(ring, sp) == abi::kErrPerm);
    sp.addr = reinterpret_cast<uintptr_t>(malformed);
    check("spawn distinguishes malformed ELF contents", usr::ring_call(ring, sp) == abi::kErrInval);
    sp.len = 16;
    check("spawn rejects a short ELF buffer", usr::ring_call(ring, sp) == abi::kErrInval);
    abi::Sqe ex = usr::make_sqe(abi::OpCode::kExec, 0, 1, sizeof(malformed), abi::kSpawnElfBuf, 3);
    check("exec rejects an unreadable ELF buffer", usr::ring_call(ring, ex) == abi::kErrPerm);
}

// Whether the status of pid shows the wait fields of a blocked task
bool shows_wait(pid_t pid) {
    char path[32], text[512];
    snprintf(path, sizeof(path), "/proc/%d/status", static_cast<int>(pid));
    const int fd = ::open(path, O_RDONLY);
    const ssize_t n = fd >= 0 ? ::read(fd, text, sizeof(text) - 1) : -1;
    if (fd >= 0) ::close(fd);
    text[n > 0 ? n : 0] = '\0';
    return strstr(text, " wait=") != nullptr;
}

// Constants that a program does not read at its start: several reads of the kernel from the file
struct Table {
    uint32_t v[65536];
    constexpr Table() : v() {
        for (uint32_t i = 0; i < 65536u; ++i) v[i] = i * 2654435761u;
    }
};
constexpr Table kTable;

bool table_ok() {
    for (uint32_t i = 0; i < 65536u; ++i)
        if (const_cast<const volatile uint32_t&>(kTable.v[i]) != i * 2654435761u) return false;
    return true;
}

struct Running {
    pid_t pid;
    int to, from;
};

// Starts the copy of this program at path; it says 'r' once it runs, and goes on after a byte to it.
Running start_copy(const char* path, const char* mode) {
    int in[2], out[2];
    if (pipe(in) != 0 || pipe(out) != 0) return {-1, -1, -1};
    const pid_t pid = fork();
    if (pid == 0) {
        dup2(in[0], 0), dup2(out[1], 1);
        for (int i = 0; i < 2; ++i) ::close(in[i]), ::close(out[i]);
        char* const args[] = {const_cast<char*>("usertest"), const_cast<char*>("program-copy"), const_cast<char*>(mode), nullptr};
        execve(path, args, nullptr);
        _exit(100 + errno);
    }
    ::close(in[0]), ::close(out[1]);
    char c = 0;
    if (pid > 0 && ::read(out[0], &c, 1) == 1 && c == 'r') return {pid, in[1], out[0]};
    int status = 0;
    if (pid > 0) waitpid(pid, &status, 0);
    ::close(in[1]), ::close(out[0]);
    return {-1, WEXITSTATUS(status), -1};
}

int finish(const Running& r) {
    int status = -1;
    if (r.pid < 0 || ::write(r.to, "g", 1) != 1) return -1;
    waitpid(r.pid, &status, 0);
    ::close(r.to), ::close(r.from);
    return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
}

int program_copy(const char* mode) {
    const auto page = reinterpret_cast<uintptr_t>(&kTable.v[20000]) & ~uintptr_t{8191};
    auto* const word = reinterpret_cast<volatile uint32_t*>(page);
    if (!strcmp(mode, "own")) { // a constant page it makes writable is its own
        static abi::IoRing ring;
        usr::ring_init(ring);
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kProtect, 0, page, 8192, abi::kProtRead | abi::kProtWrite, 1)) != 0) return 3;
        *word = 0x12345678u;
    }
    char c = 'r';
    if (::write(1, &c, 1) != 1) return 4;
    if (!strcmp(mode, "operand") && ::write(1, &kTable.v[40000], 16384) != 16384) return 5;
    if (::read(0, &c, 1) != 1) return 6;
    return !strcmp(mode, "own") ? (*word == 0x12345678u ? 0 : 7) : table_ok() ? 0 : 8;
}

// A debugger reads pages of the program that it has not used yet, and changes one for it alone.
bool debug_copy(uint32_t pid) {
    static abi::IoRing ring;
    usr::ring_init(ring);
    const auto call = [&](abi::DebugOp op, void* buf = nullptr, size_t len = 0, uint64_t at = 0) {
        abi::Sqe s = usr::make_sqe(abi::OpCode::kDebug, pid, reinterpret_cast<uintptr_t>(buf), static_cast<uint32_t>(len), static_cast<uint32_t>(op), 1);
        s.offset = at;
        s.aux[0] = op == abi::DebugOp::kWait ? 5000 : 0;
        int32_t r;
        while ((r = usr::ring_call(ring, s)) == abi::kErrAgain) {}
        return r;
    };
    abi::DebugEvent ev{};
    uint32_t words[1024], other = 0;
    const auto at = reinterpret_cast<uintptr_t>(&kTable.v[50000]);
    if (call(abi::DebugOp::kAttach) != 0 || call(abi::DebugOp::kWait, &ev) != 0) return false;
    const bool read = call(abi::DebugOp::kRead, words, sizeof(words), at) == static_cast<int32_t>(sizeof(words)) && memcmp(words, &kTable.v[50000], sizeof(words)) == 0;
    const bool written = call(abi::DebugOp::kWrite, &other, sizeof(other), at) == static_cast<int32_t>(sizeof(other));
    return call(abi::DebugOp::kDetach) == 0 && read && written;
}

// A descriptor that was not opened to run the program: it is loaded whole. more: what the size given has too much. Its exit status
int start_whole(const char* path, uint32_t more) {
    static abi::IoRing ring;
    usr::ring_init(ring);
    static char args[] = "usertest\0program-copy\0hold";
    const int fd = ::open(path, O_RDONLY), none = ::open("/dev/null", O_RDWR);
    struct stat st{};
    fstat(fd, &st);
    abi::Sqe sp = usr::make_sqe(abi::OpCode::kSpawn, ~0u, static_cast<uint32_t>(fd), static_cast<uint32_t>(st.st_size) + more,
                                 abi::kSpawnArgv | abi::kSpawnElfFile, 2);
    sp.aux[0] = reinterpret_cast<uintptr_t>(args), sp.aux[1] = sizeof(args);
    sp.aux[2] = abi::spawn_stdio(static_cast<uint32_t>(none), static_cast<uint32_t>(none), 2);
    const int32_t pid = usr::ring_call(ring, sp);
    int status = 0;
    ::close(fd), ::close(none);
    return pid < 0 ? pid : waitpid(pid, &status, 0) == pid && WIFEXITED(status) ? WEXITSTATUS(status) : -1000;
}

// The program headers behind the pages that a start reads, all but one beyond the end of the file
bool spoil_headers(const char* path) {
    const int fd = ::open(path, O_RDWR);
    uint8_t ident[16]{};
    struct stat st{};
    if (fd < 0 || fstat(fd, &st) != 0 || ::read(fd, ident, sizeof(ident)) != sizeof(ident)) return false;
    const bool wide = ident[4] == 2;
    const uint64_t at = (static_cast<uint64_t>(st.st_size) - (wide ? 56u : 32u)) & ~uint64_t{7};
    const auto at32 = static_cast<uint32_t>(at);
    const bool ok = lseek(fd, wide ? 32 : 28, SEEK_SET) >= 0 && (wide ? ::write(fd, &at, 8) == 8 : ::write(fd, &at32, 4) == 4);
    return ::close(fd) == 0 && ok;
}

bool copy_self(const char* path, bool started = false) {
    char buf[4096];
    const int from = ::open("/bin/usertest", O_RDONLY), to = ::open(path, O_WRONLY | O_CREAT | O_TRUNC, 0755);
    bool ok = from >= 0 && to >= 0;
    for (ssize_t n; ok && (n = ::read(from, buf, sizeof(buf))) > 0;) ok = ::write(to, buf, static_cast<size_t>(n)) == n;
    if (started) check("starts while open for writing", start_copy(path, "hold").to == 100 + ETXTBSY);
    ::close(from), ::close(to);
    return ok;
}

// path: where a copy of this program can be. As root: a program that runs and the file it comes from.
int program_test(const char* path) {
    if (!copy_self(path, true)) return printf("FAIL: copy\n"), 1;

    const Running a = start_copy(path, "hold"), own = start_copy(path, "own"), b = start_copy(path, "hold"), d = start_copy(path, "hold");
    check("start", a.pid > 0 && own.pid > 0 && b.pid > 0 && d.pid > 0);
    errno = 0;
    check("open for writing while it runs", ::open(path, O_WRONLY) < 0 && errno == ETXTBSY);
    errno = 0;
    check("truncate while it runs", ::open(path, O_RDWR | O_TRUNC) < 0 && errno == ETXTBSY);
    const int rd = ::open(path, O_RDONLY);
    check("read while it runs", rd >= 0);
    ::close(rd);
    static abi::IoRing ring;
    usr::ring_init(ring);
    check("open for writing and running", usr::p9_open(ring, path, abi::kOpenRead | abi::kOpenWrite | abi::kOpenExec) == abi::kErrTextBusy);
    check("loaded whole", start_whole(path, 0) == 6);
    check("size beyond the end", start_whole(path, 1) < 0);
    uint64_t moved = 0;
    abi::Sqe remap = usr::make_sqe(abi::OpCode::kRemap, 0, (reinterpret_cast<uintptr_t>(kTable.v) + 0xFFFFu) & ~uintptr_t{0xFFFF}, 0x10000, 0, 1);
    remap.aux[0] = 0x200000, remap.aux[1] = reinterpret_cast<uintptr_t>(&moved);
    check("pages of a program moved", usr::ring_call(ring, remap) < 0 && table_ok());
    check("own page", finish(own) == 0);
    check("debugger", debug_copy(static_cast<uint32_t>(d.pid)) && finish(d) == 8);
    check("page of the others", finish(a) == 0);

    const Running op = start_copy(path, "operand");
    size_t got = 0;
    static uint32_t part[4096];
    for (ssize_t n; op.pid > 0 && got < sizeof(part) && (n = ::read(op.from, reinterpret_cast<char*>(part) + got, sizeof(part) - got)) > 0;) got += static_cast<size_t>(n);
    check("operand of a call", got == sizeof(part) && memcmp(part, &kTable.v[40000], sizeof(part)) == 0 && finish(op) == 0);

    check("unlink while it runs", unlink(path) == 0);
    check("pages of the deleted file", finish(b) == 0);
    check("headers that no start reads", copy_self(path) && spoil_headers(path) && start_copy(path, "hold").to == 100 + ENOEXEC && unlink(path) == 0);
    const pid_t pid = fork();
    if (pid == 0) {
        setenv("PATH", "/bin/usertest:/bin", 1);
        char* const args[] = {const_cast<char*>("usertest"), const_cast<char*>("program-copy"), const_cast<char*>("none"), nullptr};
        const int none = ::open("/dev/null", O_RDWR);
        dup2(none, 0), dup2(none, 1);
        execvp("usertest", args);
        _exit(100);
    }
    int status = 0;
    check("PATH through a file", pid > 0 && waitpid(pid, &status, 0) == pid && WIFEXITED(status) && WEXITSTATUS(status) == 6);
    return printf(g_failed ? "program: %d failed\n" : "program: OK\n", g_failed), g_failed != 0;
}

// A failed call sets this errno.
void check_errno(const char* what, int64_t r, int expected) {
    const int e = errno;
    if (r >= 0 || e != expected) ++g_failed, printf("FAIL: %s: %lld, errno %d instead of %d\n", what, static_cast<long long>(r), e, expected);
    errno = 0;
}

// As a user without the right to look into the directory of `closed`; `file` is a regular file.
int errno_test(const char* file, const char* closed) {
    char below[256];
    snprintf(below, sizeof(below), "%s/x", file);
    struct stat st;
    check_errno("open nothing", ::open("/var/tmp/none", O_RDONLY), ENOENT);
    check_errno("open an empty path", ::open("", O_RDONLY), ENOENT);
    check_errno("open below a file", ::open(below, O_RDONLY), ENOTDIR);
    check_errno("open in a closed directory", ::open(closed, O_RDONLY), EACCES);
    check_errno("open an existing file as new", ::open(file, O_WRONLY | O_CREAT | O_EXCL, 0600), EEXIST);
    check_errno("stat nothing", stat("/var/tmp/none", &st), ENOENT);
    check_errno("stat below a file", stat(below, &st), ENOTDIR);
    check_errno("stat in a closed directory", stat(closed, &st), EACCES);
    check_errno("stat of no file", fstat(99, &st), EBADF);
    check_errno("mkdir of an existing file", mkdir(file, 0700), EEXIST);
    check_errno("mkdir below a file", mkdir(below, 0700), ENOTDIR);
    check_errno("unlink nothing", unlink("/var/tmp/none"), ENOENT);
    check_errno("unlink below a file", unlink(below), ENOTDIR);
    check_errno("rmdir of a file", rmdir(file), ENOTDIR);
    check_errno("chdir to a file", chdir(file), ENOTDIR);
    check_errno("chdir to nothing", chdir("/var/tmp/none"), ENOENT);
    check_errno("dup of no file", dup(99), EBADF);
    check_errno("dup2 of no file", dup2(99, 98), EBADF);
    check_errno("close of no file", ::close(99), EBADF);
    check_errno("wait without a child", waitpid(-1, nullptr, 0), ECHILD);
    check_errno("wait for somebody else's child", waitpid(1, nullptr, 0), ECHILD);
    check_errno("kill nobody", kill(0x3fffffff, SIGTERM), ESRCH);

    struct sigaction act{};
    act.sa_handler = [](int) {}; // without SA_RESTART
    sigaction(SIGUSR1, &act, nullptr);
    int hold[2];
    check("pipe", pipe(hold) == 0);
    const pid_t parent = getpid(), child = fork();
    if (child == 0) {
        char c;
        ::close(hold[1]);
        usleep(200000);
        kill(parent, SIGUSR1);
        (void)::read(hold[0], &c, 1);
        _exit(0);
    }
    check_errno("wait ended by a signal", waitpid(child, nullptr, 0), EINTR);
    ::close(hold[0]), ::close(hold[1]);
    check("wait again", waitpid(child, nullptr, 0) == child);
    return printf(g_failed ? "errno: %d failed\n" : "errno: OK\n", g_failed), g_failed != 0;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    if (argc == 4 && !strcmp(argv[1], "errno")) return errno_test(argv[2], argv[3]); // <file> <path in a closed directory>
    if (argc == 3 && !strcmp(argv[1], "program-copy")) return program_copy(argv[2]);
    if (argc == 3 && !strcmp(argv[1], "program")) return program_test(argv[2]); // <path>
    // By libc, whatever the tools of the shell do
    if (argc == 4 && !strcmp(argv[1], "chmod")) return chmod(argv[3], static_cast<uint32_t>(strtoul(argv[2], nullptr, 8))) != 0;
    if (argc == 4 && !strcmp(argv[1], "rename")) return rename(argv[2], argv[3]) != 0;
    if (argc == 4 && !strcmp(argv[1], "symlink")) return symlink(argv[2], argv[3]) != 0;
    if (argc == 5 && !strcmp(argv[1], "bind")) { // <alias> <target> <file to print then>
        static abi::IoRing ring;
        usr::ring_init(ring);
        abi::Sqe s = usr::make_sqe(abi::OpCode::kBind, 0, reinterpret_cast<uintptr_t>(argv[2]), static_cast<uint32_t>(strlen(argv[2])), 0, 0);
        s.aux[0] = reinterpret_cast<uintptr_t>(argv[3]);
        s.aux[1] = strlen(argv[3]);
        usr::SharedPage page(ring);
        const int32_t rc = usr::ring_call(ring, s), fd = rc == 0 ? usr::p9_open(ring, argv[4], abi::kOpenRead) : rc;
        const int32_t n = fd >= 0 ? page.read(fd, 0) : fd;
        return printf("%.*s", n > 0 ? n : 0, page.data()), n <= 0;
    }
    if (argc == 4 && !strcmp(argv[1], "batch")) { // <path> <times>
        static abi::IoRing ring;
        usr::ring_init(ring);
        usr::SharedPage page(ring);
        const int32_t shm = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 4096, 0, 0));
        for (long i = strtol(argv[3], nullptr, 10); shm > 0 && i > 0; --i)
            if (const int32_t n = read_in_batch(ring, static_cast<uint32_t>(shm), argv[2], abi::kOpenRead); n <= 0) return printf("batch: %d\n", n), 1;
        return shm <= 0;
    }
    if (argc == 4 && !strcmp(argv[1], "status")) { // <pid> <uid>: opened as root, read with that uid
        static abi::IoRing ring;
        usr::ring_init(ring);
        usr::SharedPage page(ring);
        char path[32];
        snprintf(path, sizeof(path), "/proc/%s/status", argv[2]);
        const int32_t fd = usr::p9_open(ring, path, abi::kOpenRead);
        if (fd < 0 || setuid(static_cast<uid_t>(strtoul(argv[3], nullptr, 10))) != 0) return 1;
        const int32_t n = page.read(fd, 0);
        return printf("%.*s\n", n > 0 ? n : 0, page.data()), n <= 0;
    }
    if (argc == 4 && !strcmp(argv[1], "write")) { // <path> <text>: the result of one write that waits for the server
        static abi::IoRing ring;
        usr::ring_init(ring);
        const int32_t fd = usr::p9_open(ring, argv[2], abi::kOpenWrite);
        abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd), reinterpret_cast<uintptr_t>(argv[3]),
                                    static_cast<uint32_t>(strlen(argv[3])), 0, 1);
        wr.flags = abi::kSqeFlagWaitReply;
        const int32_t r = fd < 0 ? fd : usr::ring_call(ring, wr);
        return printf("write: %d\n", r), r < 0;
    }
    if (argc == 3 && !strcmp(argv[1], "ringro")) { // <file>: a ring whose completions fall on a read-only page
        static abi::IoRing ring;
        usr::ring_init(ring);
        const uint32_t page = static_cast<uint32_t>(sysconf(_SC_PAGESIZE));
        uint64_t va = 0;
        abi::Sqe map = usr::make_sqe(abi::OpCode::kMap, 0, 0, 2u * page, abi::kProtRead | abi::kProtWrite | abi::kMapLazy, 1);
        map.aux[0] = reinterpret_cast<uintptr_t>(&va);
        if (usr::ring_call(ring, map) != 0 || !va) return printf("ringro: no map\n"), 1;
        abi::Sqe unmap = usr::make_sqe(abi::OpCode::kUnmap, 0, va + page, page, 0, 2);
        abi::Sqe ro = usr::make_sqe(abi::OpCode::kMap, 0, va + page, page, abi::kProtRead | abi::kMapLazy, 3);
        uint64_t ro_va = 0;
        ro.aux[0] = reinterpret_cast<uintptr_t>(&ro_va);
        if (usr::ring_call(ring, unmap) != 0 || usr::ring_call(ring, ro) != 0 || ro_va != va + page) return printf("ringro: no read-only page\n"), 1;
        auto* odd = reinterpret_cast<abi::IoRing*>(va + page - offsetof(abi::IoRing, cq));
        usr::ring_init(*odd);
        const int fd = ::open(argv[2], O_WRONLY | O_CREAT | O_TRUNC, 0600);
        if (fd < 0) return printf("ringro: no file\n"), 1;
        abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd), reinterpret_cast<uintptr_t>("x"), 1, 0, 4);
        wr.flags = abi::kSqeFlagWaitReply;
        usr::ring_push(*odd, wr);
        intptr_t res[3]{};
        for (intptr_t& r : res) r = abi::sys_ring_enter(odd, 0); // a call that blocks for the server is entered twice
        ::close(fd);
        struct stat st {};
        const bool there = ::stat(argv[2], &st) == 0;
        printf("ringro: enter %d %d %d, the write ran %lld times\n", static_cast<int>(res[0]), static_cast<int>(res[1]), static_cast<int>(res[2]),
               there ? static_cast<long long>(st.st_size) : -1ll);
        return !there || st.st_size != 0;
    }
    if (argc >= 3 && !strcmp(argv[1], "ringwait")) { // <block|signal|ipc> [file]: each entry returns the completions it posted
        static abi::IoRing ring;
        static volatile sig_atomic_t got;
        usr::ring_init(ring);
        const bool sig = !strcmp(argv[2], "signal"), ipc = !strcmp(argv[2], "ipc");
        int p[2] = {-1, -1};
        const int null_fd = ::open("/dev/null", O_WRONLY);
        const int rfd = ipc ? (argc == 4 ? ::open(argv[3], O_WRONLY | O_CREAT | O_TRUNC, 0600) : -1) : (pipe(p) == 0 ? p[0] : -1);
        if (null_fd < 0 || rfd < 0) return printf("ringwait: no files\n"), 1;
        if (sig) signal(SIGALRM, [](int) { got = 1; });
        const pid_t self = getpid();
        if (!ipc && fork() == 0) { // the read waits for this child
            usleep(200000);
            if (sig) kill(self, SIGALRM), usleep(200000);
            _exit(::write(p[1], "z", 1) == 1 ? 0 : 1);
        }
        static char buf[4];
        usr::ring_push(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(null_fd), reinterpret_cast<uintptr_t>("w"), 1, 0, 1));
        // ipc: a write that waits for the file server's reply
        abi::Sqe rd = usr::make_sqe(ipc ? abi::OpCode::kWrite : abi::OpCode::kRead, static_cast<uint32_t>(rfd),
                                    reinterpret_cast<uintptr_t>(ipc ? "x" : buf), 1, 0, 2);
        if (ipc) rd.flags = abi::kSqeFlagWaitReply;
        usr::ring_push(ring, rd);
        int entries = 0, wrong = 0;
        int32_t read_res = abi::kErrAgain;
        while (read_res == abi::kErrAgain && entries < 64) { // a read that has to wait completes with kErrAgain, then is made again
            const uint32_t cq0 = ring.cq_tail;
            const intptr_t r = abi::sys_ring_enter(&ring, 0);
            const uint32_t posted = ring.cq_tail - cq0;
            if (entries < 4) printf("ringwait: enter %d, %u posted%s\n", static_cast<int>(r), posted, got ? ", after the handler" : "");
            wrong += r != static_cast<intptr_t>(posted);
            ++entries;
            for (; ring.cq_head != ring.cq_tail; ++ring.cq_head)
                if (ring.cq[ring.cq_head & abi::kRingMask].user_data == 2) read_res = ring.cq[ring.cq_head & abi::kRingMask].result;
            if (read_res == abi::kErrAgain) usr::ring_push(ring, rd);
        }
        if (!ipc) wait(nullptr);
        printf("ringwait %s: %d entries, %d wrong, read %d%s\n", argv[2], entries, wrong, static_cast<int>(read_res), sig && !got ? ", no signal" : "");
        return wrong != 0 || read_res != 1 || (sig && !got);
    }
    if (argc == 2 && !strcmp(argv[1], "outro")) { // results that go to a read-only page: the call fails before its effect
        static abi::IoRing ring;
        usr::ring_init(ring);
        const uint32_t page = static_cast<uint32_t>(sysconf(_SC_PAGESIZE));
        const auto map = [&](uint64_t at, uint32_t prot, uint64_t out) {
            abi::Sqe m = usr::make_sqe(abi::OpCode::kMap, 0, at, page, prot | abi::kMapLazy, 1);
            m.aux[0] = out;
            return usr::ring_call(ring, m);
        };
        uint64_t ro = 0, fixed = 0, got = 0;
        if (map(0, abi::kProtRead, reinterpret_cast<uintptr_t>(&ro)) != 0 || map(0, abi::kProtRead | abi::kProtWrite, reinterpret_cast<uintptr_t>(&fixed)) != 0 ||
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, fixed, page, 0, 2)) != 0) return printf("outro: no pages\n"), 1;
        // kMap at a fixed address: no mapping stays there
        const int32_t map_bad = map(fixed, abi::kProtRead | abi::kProtWrite, ro);
        const int32_t map_again = map(fixed, abi::kProtRead | abi::kProtWrite, reinterpret_cast<uintptr_t>(&got));
        // kRemap of it: it keeps its size
        abi::Sqe r = usr::make_sqe(abi::OpCode::kRemap, 0, fixed, page, 0, 3);
        r.aux[0] = 2u * page;
        r.aux[1] = ro;
        const int32_t remap_bad = usr::ring_call(ring, r);
        r.aux[1] = reinterpret_cast<uintptr_t>(&got);
        const int32_t remap_again = usr::ring_call(ring, r);
        // a socket read, the id of a passed SHM to the read-only page: the byte stays
        int32_t s[2] = {-1, -1};
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSocketPair, 0, reinterpret_cast<uintptr_t>(s), sizeof(s), 0, 4)) != 0 ||
            ::write(s[0], "x", 1) != 1) return printf("outro: no socket\n"), 1;
        static char c;
        abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(s[1]), reinterpret_cast<uintptr_t>(&c), 1, 0, 5);
        rd.aux[0] = ro;
        const int32_t read_bad = usr::ring_call(ring, rd);
        rd.aux[0] = 0;
        // a second byte, so a lost first one shows as "y" instead of a read that waits
        if (::write(s[0], "y", 1) != 1) return printf("outro: no socket\n"), 1;
        const int32_t read_again = usr::ring_call(ring, rd);
        printf("outro: map %d %d, remap %d %d, read %d %d %c\n", map_bad, map_again, remap_bad, remap_again, read_bad, read_again, c);
        return !(map_bad < 0 && map_again == 0 && remap_bad < 0 && remap_again == 0 && read_bad < 0 && read_again == 1 && c == 'x');
    }
    if (argc == 2 && !strcmp(argv[1], "caps")) { // its own caps, as /proc shows them
        char path[32], text[512];
        snprintf(path, sizeof(path), "/proc/%d/status", static_cast<int>(getpid()));
        const int fd = open(path, O_RDONLY);
        const ssize_t n = fd < 0 ? -1 : read(fd, text, sizeof(text) - 1);
        const char* caps = n > 0 ? (text[n] = '\0', strstr(text, " caps=")) : nullptr;
        return caps ? printf("%.*s\n", static_cast<int>(strcspn(caps + 1, " ")), caps + 1), 0 : 1;
    }
    if (argc >= 3 && !strcmp(argv[1], "noswap")) { // <program> <arguments>...: that program, its pages never swapped out
        static abi::IoRing ring;
        usr::ring_init(ring);
        size_t len = 0;
        for (int i = 2; i < argc; ++i) len += strlen(argv[i]) + 1;
        char* args = static_cast<char*>(malloc(len));
        if (!args) return 1;
        for (int i = 2, at = 0; i < argc; ++i) {
            const size_t n = strlen(argv[i]) + 1;
            memcpy(args + at, argv[i], n);
            at += static_cast<int>(n);
        }
        abi::Sqe sp = usr::make_sqe(abi::OpCode::kSpawn, ~0u, 0, 0, abi::kSpawnArgv | abi::kSpawnNoSwap, 2);
        sp.aux[0] = reinterpret_cast<uintptr_t>(args), sp.aux[1] = len;
        sp.aux[2] = abi::spawn_stdio(0, 1, 2);
        if (const int32_t fd = usr::open_program(ring, argv[2], sp); fd < 0) return printf("%s: %d\n", argv[2], fd), 1;
        const int32_t pid = usr::ring_call(ring, sp);
        int status = 0;
        return pid < 0 ? (printf("spawn: %d\n", pid), 1) : waitpid(pid, &status, 0) == pid ? WEXITSTATUS(status) : 1;
    }
    if (argc >= 4 && !strcmp(argv[1], "mask")) { // <caps> <command of usertest>...: that in a child with at most these caps
        static abi::IoRing ring;
        usr::ring_init(ring);
        char args[256];
        int n = snprintf(args, sizeof(args), "usertest");
        for (int i = 3; i < argc && n + 1 < static_cast<int>(sizeof(args)); ++i)
            n += 1 + snprintf(args + n + 1, sizeof(args) - static_cast<size_t>(n) - 1, "%s", argv[i]);
        abi::Sqe sp = usr::make_sqe(abi::OpCode::kSpawn, static_cast<uint32_t>(strtoul(argv[2], nullptr, 0)) | abi::kCapSpawn, 0, 0, abi::kSpawnArgv, 2);
        sp.aux[0] = reinterpret_cast<uintptr_t>(args), sp.aux[1] = static_cast<uint32_t>(n + 1);
        sp.aux[2] = abi::spawn_stdio(1, 1, 2);
        if (const int32_t fd = usr::open_program(ring, "/bin/usertest", sp); fd < 0) return printf("/bin/usertest: %d\n", fd), 1;
        const int32_t pid = usr::ring_call(ring, sp);
        int status = 0;
        return pid < 0 ? (printf("spawn: %d\n", pid), 1) : waitpid(pid, &status, 0) == pid ? WEXITSTATUS(status) : 1;
    }
    if (argc == 3 && !strcmp(argv[1], "svc")) { // <command>: what init answers, as a kErr code
        static abi::IoRing ring;
        usr::ring_init(ring);
        const int32_t fd = usr::p9_open(ring, "/proc/svc", abi::kOpenWrite);
        abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd), reinterpret_cast<uintptr_t>(argv[2]),
                                    static_cast<uint32_t>(strlen(argv[2])), 0, 1);
        wr.flags = abi::kSqeFlagWaitReply;
        const int32_t r = fd < 0 ? fd : usr::ring_call(ring, wr);
        return printf("svc: %d\n", r), r < 0;
    }
    if (argc == 2 && !strcmp(argv[1], "family")) { // the parent sees the wait fields of its blocked child, a sibling not
        const pid_t a = fork();
        if (a == 0) _exit(sleep(5) != 0);
        if (a < 0) return 1;
        usleep(300000);
        const bool parent = shows_wait(a);
        const pid_t b = fork();
        if (b == 0) _exit(shows_wait(a) ? 1 : 0);
        int st = -1;
        const bool sibling = b > 0 && waitpid(b, &st, 0) == b && WIFEXITED(st) && WEXITSTATUS(st) == 0;
        kill(a, SIGKILL);
        waitpid(a, &st, 0);
        printf("family: parent=%s sibling=%s\n", parent ? "OK" : "FAIL", sibling ? "OK" : "FAIL");
        return !(parent && sibling);
    }
    if (argc == 4 && !strcmp(argv[1], "umask")) {
        umask(static_cast<mode_t>(strtoul(argv[2], nullptr, 8)));
        return mkdir(argv[3], 0777) != 0;
    }
    if (argc == 3 && !strcmp(argv[1], "fsync")) {
        const int fd = open(argv[2], O_RDWR | O_CREAT | O_TRUNC, 0600);
        bool ok = fd >= 0 && write(fd, "a", 1) == 1 && fsync(fd) == 0 && write(fd, "b", 1) == 1 && fsync(fd) == 0;
        if (fd >= 0) ok = close(fd) == 0 && ok;
        const int in = open(argv[2], O_RDONLY);
        char data[2]{};
        ok = in >= 0 && read(in, data, sizeof(data)) == 2 && data[0] == 'a' && data[1] == 'b' && ok;
        if (in >= 0) close(in);
        (void)unlink(argv[2]);
        return puts(ok ? "fsync: OK" : "fsync: FAILED"), !ok;
    }
    if (argc == 2 && !strcmp(argv[1], "openat")) {
        check_openat_rename("/tmp");
        check_openat_rename(access("/ext2/tmp", F_OK) == 0 ? "/ext2/tmp" : "/var/tmp");
        if (!g_failed) puts("usertest: OK");
        return g_failed != 0;
    }
    if (argc == 2 && !strcmp(argv[1], "elfbad")) {
        check_elf_buffer_errors();
        if (!g_failed) puts("usertest: OK");
        return g_failed != 0;
    }
    if (argc != 3 || getuid() == 0) return puts("usage, not as root: usertest <file with mode 0222> <readable file>"), 1;
    static abi::IoRing ring;
    usr::ring_init(ring);
    usr::SharedPage page(ring);
    const int32_t shm = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 4096, 0, 0));
    if (shm <= 0) return puts("no shared memory"), 1;
    const char *drop = argv[1], *readable = argv[2];

    check("a readable file in a batch", read_in_batch(ring, static_cast<uint32_t>(shm), readable, abi::kOpenRead) > 0);
    check("read permission in a batch", read_in_batch(ring, static_cast<uint32_t>(shm), drop, abi::kOpenRead) < 0);
    check("reading a file opened for writing in a batch", read_in_batch(ring, static_cast<uint32_t>(shm), drop, abi::kOpenWrite) < 0);
    check("reading a file opened for nothing in a batch", read_in_batch(ring, static_cast<uint32_t>(shm), drop, 0) < 0);
    const int32_t fd = usr::p9_open(ring, drop, abi::kOpenWrite);
    check("opening for writing", fd >= 0);
    check("reading a file opened for writing", fd >= 0 && page.read(fd, 0) < 0);

    check("opening a file of others for nothing", usr::p9_open(ring, drop, 0) < 0);
    check("opening a device of root for nothing", usr::p9_open(ring, "/dev/blk0", 0) < 0);
    check("ending a process of root", kill(1, SIGKILL) != 0);
    check_openat_rename("/tmp");
    check_openat_rename(access("/ext2/tmp", F_OK) == 0 ? "/ext2/tmp" : "/var/tmp");
    check_ring_counter_validation();
    check_elf_buffer_errors();

    const gid_t group = 0;
    check("uid 0 again", setuid(0) != 0 && getuid() != 0);
    check("gid 0", setgid(0) != 0 && getgid() != 0);
    check("another user", setuid(getuid() + 1) != 0);
    check("supplementary groups", setgroups(1, &group) != 0);
    if (!g_failed) puts("usertest: OK");
    return g_failed != 0;
}
